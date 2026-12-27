#pragma once
// Type-length-value codec shared by every option-carrying protocol in the
// stack. DHCPv4 and DHCPv6 speak the same shape in two dialects, so one
// cursor and one writer serve both - and any future TLV protocol - instead
// of a hand-rolled parser per component:
//
//   DHCPv4: 1-byte code, 1-byte length, plus the Pad(0)/End(255) specials
//   DHCPv6: 2-byte big-endian code, 2-byte big-endian length
//
// The cursor never trusts the wire: a truncated option ends iteration rather
// than reading past the buffer, and every value span is bounded by the
// remaining input. Iteration is range-based:
//
//   for(auto const opt : Dhcpv4Options{buffer}) {
//       if(opt.code == 53) { ... opt.value ... }
//   }

#include "kvasir/Net/Endian.hpp"

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>

namespace Kvasir::Net {

// A dialect reads and writes its header through a span, never a bare pointer:
// the option block is a frame, and a header that runs off the end of it is the
// bug these codecs exist to prevent.
using HeaderBytes         = std::span<std::byte const>;
using WritableHeaderBytes = std::span<std::byte>;

// ---------------------------------------------------------------------------
// Dialects
// ---------------------------------------------------------------------------

// DHCPv4 (RFC 2132): single-byte code and length; code 0 pads, code 255 ends.
struct Dhcpv4Tlv {
    using Code = std::uint8_t;

    static constexpr std::size_t headerSize = 2;
    static constexpr std::size_t maxLength  = 255;   // the length field is one byte
    static constexpr Code        padCode    = 0;
    static constexpr Code        endCode    = 255;
    static constexpr bool        hasPadding = true;

    [[nodiscard]] static constexpr Code readCode(HeaderBytes header) {
        return std::to_integer<Code>(header[0]);
    }

    [[nodiscard]] static constexpr std::size_t readLength(HeaderBytes header) {
        return std::to_integer<std::size_t>(header[1]);
    }

    static constexpr void writeHeader(WritableHeaderBytes header,
                                      Code                code,
                                      std::size_t         length) {
        header[0] = static_cast<std::byte>(code);
        header[1] = static_cast<std::byte>(length);
    }
};

// DHCPv6 (RFC 8415): 16-bit big-endian code and length, no padding or
// terminator - the option block simply ends with the message.
struct Dhcpv6Tlv {
    using Code = std::uint16_t;

    static constexpr std::size_t headerSize = 4;
    static constexpr std::size_t maxLength  = 0xffff;
    static constexpr bool        hasPadding = false;

    [[nodiscard]] static constexpr Code readCode(HeaderBytes header) {
        return loadBigEndian<std::uint16_t>(header, 0);
    }

    [[nodiscard]] static constexpr std::size_t readLength(HeaderBytes header) {
        return loadBigEndian<std::uint16_t>(header, 2);
    }

    static constexpr void writeHeader(WritableHeaderBytes header,
                                      Code                code,
                                      std::size_t         length) {
        storeBigEndian<std::uint16_t>(header, 0, code);
        storeBigEndian<std::uint16_t>(header, 2, static_cast<std::uint16_t>(length));
    }
};

template<typename Dialect>
concept TlvDialect = requires(WritableHeaderBytes writable, HeaderBytes readable) {
    typename Dialect::Code;
    { Dialect::headerSize } -> std::convertible_to<std::size_t>;
    { Dialect::maxLength } -> std::convertible_to<std::size_t>;
    { Dialect::hasPadding } -> std::convertible_to<bool>;
    { Dialect::readCode(readable) } -> std::same_as<typename Dialect::Code>;
    { Dialect::readLength(readable) } -> std::convertible_to<std::size_t>;
    Dialect::writeHeader(writable, typename Dialect::Code{}, std::size_t{});
};

// A dialect with padding must also name its pad and terminator codes.
template<typename Dialect>
concept PaddedTlvDialect = TlvDialect<Dialect> && requires {
    { Dialect::padCode } -> std::convertible_to<typename Dialect::Code>;
    { Dialect::endCode } -> std::convertible_to<typename Dialect::Code>;
};

// ---------------------------------------------------------------------------
// Reading
// ---------------------------------------------------------------------------

template<TlvDialect Dialect>
struct TlvOption {
    using Code = typename Dialect::Code;

    Code                       code{};
    std::span<std::byte const> value{};

    // Fixed-width accessor that keeps endianness inside the codec instead of
    // leaking it to every call site. As everywhere (Endian.hpp), the width is
    // in the type: `as_big_endian<std::uint32_t>()`.
    template<NetworkInteger Value>
    [[nodiscard]] std::optional<Value> asBigEndian() const {
        if(value.size() < sizeof(Value)) { return std::nullopt; }
        return loadBigEndian<Value>(value, 0);
    }

    [[nodiscard]] std::optional<std::uint8_t> asByte() const {
        if(value.empty()) { return std::nullopt; }
        return std::to_integer<std::uint8_t>(value[0]);
    }

    // Copy a fixed-size field (address, identifier) out of the value.
    template<std::size_t N>
    [[nodiscard]] bool copyTo(std::span<std::byte,
                                        N> out) const {
        if(value.size() < N) { return false; }
        std::copy_n(value.begin(), N, out.begin());
        return true;
    }
};

// A forward range over the options in a buffer. Malformed input ends
// iteration; it never reads out of bounds.
template<TlvDialect Dialect>
class TlvRange {
public:
    using Option = TlvOption<Dialect>;

    explicit constexpr TlvRange(std::span<std::byte const> buffer) : buffer_{buffer} {}

    class Iterator {
    public:
        using iterator_category = std::input_iterator_tag;
        using value_type        = Option;
        using difference_type   = std::ptrdiff_t;

        constexpr Iterator() = default;

        explicit constexpr Iterator(std::span<std::byte const> rest) : rest_{rest} { advance(); }

        constexpr Option const& operator*() const { return current_; }

        constexpr Option const* operator->() const { return &current_; }

        constexpr Iterator& operator++() {
            advance();
            return *this;
        }

        constexpr void operator++(int) { advance(); }

        constexpr bool operator==(std::default_sentinel_t) const { return done_; }

    private:
        constexpr void advance() {
            while(true) {
                if(rest_.empty()) { break; }
                // The single-byte Pad/End codes are the only thing that may be
                // read before the full header is known to be present: in a
                // padded dialect the code is one byte, and a lone Pad or End
                // is a legal way for a block to finish. Every other read waits
                // until HeaderSize bytes are available - a dialect with a
                // two-byte code (DHCPv6) would otherwise read past a one-byte
                // remnant.
                if constexpr(PaddedTlvDialect<Dialect>) {
                    auto const marker = Dialect::readCode(rest_);
                    if(marker == Dialect::padCode) {
                        rest_ = rest_.subspan(1);
                        continue;
                    }
                    if(marker == Dialect::endCode) { break; }
                }
                if(rest_.size() < Dialect::headerSize) { break; }
                auto const code   = Dialect::readCode(rest_);
                auto const length = Dialect::readLength(rest_);
                if(rest_.size() < Dialect::headerSize + length) { break; }
                current_ = Option{code, rest_.subspan(Dialect::headerSize, length)};
                rest_    = rest_.subspan(Dialect::headerSize + length);
                return;
            }
            done_ = true;
        }

        std::span<std::byte const> rest_{};
        Option                     current_{};
        bool                       done_{false};
    };

    [[nodiscard]] constexpr Iterator begin() const { return Iterator{buffer_}; }

    [[nodiscard]] constexpr std::default_sentinel_t end() const { return {}; }

private:
    std::span<std::byte const> buffer_;
};

static_assert(PaddedTlvDialect<Dhcpv4Tlv>);
static_assert(TlvDialect<Dhcpv6Tlv>);

using Dhcpv4Options = TlvRange<Dhcpv4Tlv>;
using Dhcpv6Options = TlvRange<Dhcpv6Tlv>;

// ---------------------------------------------------------------------------
// Writing
// ---------------------------------------------------------------------------

// Appends options into a caller-owned buffer, refusing to overflow it. The
// caller checks ok() once at the end instead of testing every put().
template<TlvDialect Dialect>
class TlvWriter {
public:
    using Code = typename Dialect::Code;

    explicit constexpr TlvWriter(std::span<std::byte> buffer) : buffer_{buffer} {}

    bool put(Code                       code,
             std::span<std::byte const> value) {
        // Refuse rather than truncate: a value longer than the length field
        // can express would silently corrupt the whole option block.
        if(value.size() > Dialect::maxLength
           || used_ + Dialect::headerSize + value.size() > buffer_.size())
        {
            overflow_ = true;
            return false;
        }
        Dialect::writeHeader(buffer_.subspan(used_), code, value.size());
        // The bounds check above guarantees this fits, so the narrowing to the
        // iterator's signed difference_type is safe - but it has to be said
        // explicitly rather than left to an implicit conversion.
        std::copy(value.begin(),
                  value.end(),
                  buffer_.begin()
                    + static_cast<typename decltype(buffer_)::difference_type>(
                      used_ + Dialect::headerSize));
        used_ += Dialect::headerSize + value.size();
        return true;
    }

    bool putEmpty(Code code) { return put(code, {}); }

    bool putByte(Code         code,
                 std::uint8_t value) {
        auto const encoded = static_cast<std::byte>(value);
        return put(code, std::span<std::byte const>{&encoded, 1});
    }

    // Width in the type, order in the name: `putBigEndian<std::uint32_t>(...)`.
    template<NetworkInteger Value>
    bool putBigEndian(Code  code,
                      Value value) {
        std::array<std::byte, sizeof(Value)> encoded{};
        storeBigEndian<Value>(encoded, 0, value);
        return put(code, encoded);
    }

    // The same four, taking a protocol's option-code enum directly.
    //
    // Every call site used to spell std::to_underlying, which is noise - and
    // worse, it is a cast: a DHCPv4 code handed to a DHCPv6 writer became a
    // uint16 like any other and went out as an option nobody asked for.
    // Requiring the enum's underlying type to BE this dialect's Code makes that
    // mismatch ill-formed, and there is nothing left to spell.
    template<typename Enum>
        requires std::is_scoped_enum_v<Enum>
              && std::same_as<std::underlying_type_t<Enum>,
                              Code>
    bool put(Enum                       code,
             std::span<std::byte const> value) {
        return put(std::to_underlying(code), value);
    }

    template<typename Enum>
        requires std::is_scoped_enum_v<Enum>
              && std::same_as<std::underlying_type_t<Enum>,
                              Code>
    bool putEmpty(Enum code) {
        return putEmpty(std::to_underlying(code));
    }

    template<typename Enum>
        requires std::is_scoped_enum_v<Enum>
              && std::same_as<std::underlying_type_t<Enum>,
                              Code>
    bool putByte(Enum         code,
                 std::uint8_t value) {
        return putByte(std::to_underlying(code), value);
    }

    template<NetworkInteger Value,
             typename Enum>
        requires std::is_scoped_enum_v<Enum>
              && std::same_as<std::underlying_type_t<Enum>,
                              Code>
    bool putBigEndian(Enum  code,
                      Value value) {
        return putBigEndian<Value>(std::to_underlying(code), value);
    }

    // Terminate the block (DHCPv4 End option); a no-op in dialects without one.
    [[nodiscard]] bool finish() {
        if constexpr(PaddedTlvDialect<Dialect>) {
            if(used_ >= buffer_.size()) {
                overflow_ = true;
                return false;
            }
            buffer_[used_++] = static_cast<std::byte>(Dialect::endCode);
        }
        return !overflow_;
    }

    [[nodiscard]] bool ok() const { return !overflow_; }

    [[nodiscard]] std::size_t size() const { return used_; }

    [[nodiscard]] std::span<std::byte const> written() const { return buffer_.first(used_); }

private:
    std::span<std::byte> buffer_;
    std::size_t          used_{0};
    bool                 overflow_{false};
};

using Dhcpv4OptionWriter = TlvWriter<Dhcpv4Tlv>;
using Dhcpv6OptionWriter = TlvWriter<Dhcpv6Tlv>;

}   // namespace Kvasir::Net

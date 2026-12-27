#pragma once
// TextWriter<N, Reserve> - a fixed-size buffer that assembles a plain-text
// reply and never overruns, never allocates and never formats.
//
// Nothing in here knows about packets, sockets or addresses: it writes text
// into an array. It lives in the library because every application on this
// stack that answers a question over TCP needs exactly this, and the first
// two copied it.
//
// It exists because a device reply is read by a script, so the format is
// `<name> <value>` per line: whitespace separated, no quoting, no escaping,
// one split() per line at the far end. That needs decimal, hex and raw text
// and nothing else, which is a fraction of what a printf-style formatter drags
// in on a part where every KiB of flash is visible.
//
// `Reserve` is the trailer's room. Everything a caller writes is clamped to
// `N - Reserve`, so the last bytes stay available for whatever must ALWAYS be
// sayable - typically the sentinel a reader keys on. A table that outgrew the
// buffer used to drop that sentinel, and the reader then sat there until its
// timeout and blamed the device.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace Kvasir::Net {

template<std::size_t N, std::size_t Reserve = 0>
class TextWriter {
    static_assert(Reserve < N,
                  "the trailer reservation must leave room for a body");

public:
    static constexpr std::size_t capacity = N - Reserve;

    void clear() {
        len_       = 0;
        truncated_ = false;
    }

    [[nodiscard]] std::string_view view() const { return {buf_.data(), len_}; }

    [[nodiscard]] std::size_t size() const { return len_; }

    [[nodiscard]] bool empty() const { return len_ == 0; }

    // Whether anything written was dropped. The trailer is the place to say so
    // - see putTrailer.
    [[nodiscard]] bool truncated() const { return truncated_; }

    void put(std::string_view text) {
        std::size_t const room = capacity > len_ ? capacity - len_ : 0;
        if(text.size() > room) { truncated_ = true; }
        std::size_t const n = std::min(text.size(), room);
        std::copy_n(text.begin(), n, buf_.begin() + static_cast<std::ptrdiff_t>(len_));
        len_ += n;
    }

    void putLine(std::string_view text) {
        put(text);
        put("\n");
    }

    // `<name> <value>\n` - the admin protocol's one line shape. These exist
    // because every command handler was assembling it from three put() calls
    // (and the value's newline was the part that got forgotten).
    void kv(std::string_view name,
            std::string_view value) {
        put(name);
        put(" ");
        putLine(value);
    }

    void kv(std::string_view name,
            std::uint32_t    value) {
        put(name);
        put(" ");
        putUint(value);
        put("\n");
    }

    void putUint(std::uint32_t value) {
        // Longest 32-bit decimal is 10 digits.
        std::array<char, 10> tmp{};
        std::size_t          n = 0;
        do {
            tmp[n++] = static_cast<char>('0' + (value % 10));
            value /= 10;
        } while(value != 0);
        std::array<char, 10> out{};
        for(std::size_t i = 0; i < n; ++i) { out[i] = tmp[n - 1 - i]; }
        put(std::string_view{out.data(), n});
    }

    // Signed, for the few values that genuinely are: a clock offset is
    // meaningless without its sign.
    void putInt(std::int32_t value) {
        if(value < 0) {
            put("-");
            putUint(static_cast<std::uint32_t>(-(value + 1)) + 1U);   // no INT_MIN overflow
        } else {
            putUint(static_cast<std::uint32_t>(value));
        }
    }

    // 64-bit, for the one value that does not fit 32: an SNTP offset from a
    // boot-relative clock is ~4e9 seconds.
    void putInt64(std::int64_t value) {
        std::uint64_t magnitude = value < 0 ? static_cast<std::uint64_t>(-(value + 1)) + 1U
                                            : static_cast<std::uint64_t>(value);
        if(value < 0) { put("-"); }
        std::array<char, 20> tmp{};
        std::size_t          n = 0;
        do {
            tmp[n++] = static_cast<char>('0' + (magnitude % 10));
            magnitude /= 10;
        } while(magnitude != 0);
        std::array<char, 20> out{};
        for(std::size_t i = 0; i < n; ++i) { out[i] = tmp[n - 1 - i]; }
        put(std::string_view{out.data(), n});
    }

    // Two lowercase hex digits - MAC octets, register values.
    void putHex2(std::uint32_t value) {
        constexpr std::string_view digits = "0123456789abcdef";
        std::array<char, 2> const  out{digits[(value >> 4) & 0xFU], digits[value & 0xFU]};
        put(std::string_view{out.data(), out.size()});
    }

    // `<prefix><name> <value>\n`, the shape every counter dump uses.
    void putMetric(std::string_view prefix,
                   std::string_view name,
                   std::uint32_t    value) {
        put(prefix);
        put(name);
        put(" ");
        putUint(value);
        put("\n");
    }

    // Dotted decimal (an IPv4 address) or separated hex (a MAC), from the raw
    // octets either one is stored as.
    void putOctetsDec(std::span<std::byte const> octets,
                      char                       separator = '.') {
        putOctets(octets, separator, false);
    }

    void putOctetsHex(std::span<std::byte const> octets,
                      char                       separator = ':') {
        putOctets(octets, separator, true);
    }

    // Written past the clamp, into the reserved tail: the one thing that is
    // still sayable when the body did not fit.
    void putTrailer(std::string_view text) {
        std::size_t const n = std::min(text.size(), N - len_);
        std::copy_n(text.begin(), n, buf_.begin() + static_cast<std::ptrdiff_t>(len_));
        len_ += n;
    }

private:
    void putOctets(std::span<std::byte const> octets,
                   char                       separator,
                   bool                       hex) {
        std::string_view const sep{&separator, 1};
        bool                   first = true;
        for(std::byte const o : octets) {
            if(!first) { put(sep); }
            first = false;
            if(hex) {
                putHex2(std::to_integer<std::uint32_t>(o));
            } else {
                putUint(std::to_integer<std::uint32_t>(o));
            }
        }
    }

    std::array<char, N> buf_{};
    std::size_t         len_{0};
    bool                truncated_{false};
};

}   // namespace Kvasir::Net

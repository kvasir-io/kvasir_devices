#pragma once
// A cursor for building a frame out of headers and payload.
//
// Every send path in the stack used to do this with a bare pointer:
//
//     std::byte* cursor = frame.data();
//     cursor = EthHeader::write(cursor, ...);
//     cursor = Ipv4Header::write(cursor, ...);
//     cursor = std::copy(payload.begin(), payload.end(), cursor);
//     send(frame.data(), static_cast<std::size_t>(cursor - frame.data()));
//
// which has three problems and no upside: nothing checks that the frame is big
// enough, the length at the end is pointer arithmetic, and a header writer that
// returns "one past what I wrote" is a C interface. This holds the span that is
// still free and counts what has been used, so a header writer hands back the
// remainder and the length falls out of the cursor.
//
//     FrameWriter writer{frame.bytes()};
//     writer.advanceTo(EthHeader::write(writer.remaining(), ...));
//     writer.advanceTo(Ipv4Header::write(writer.remaining(), ...));
//     writer.write(payload);
//     return frame.send(writer.written());
//
// Writing past the end is impossible rather than merely unlikely: `write`
// copies what fits and reports the shortfall through `overflowed()`, which the
// caller checks once instead of bounding every field.

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <ranges>
#include <span>

namespace Kvasir::Net {

class FrameWriter {
public:
    explicit constexpr FrameWriter(std::span<std::byte> frame)
      : frame_{frame}
      , remaining_{frame} {}

    // What is still free. Header writers take this and return what follows
    // their own field.
    [[nodiscard]] constexpr std::span<std::byte> remaining() const { return remaining_; }

    // Accept a header writer's return value as the new cursor. Precondition:
    // `rest` must be a suffix of remaining() - a writer returning an unrelated
    // span silently corrupts written(). Asserted with EQUALITY comparisons
    // only: a suffix ends exactly where the whole ends, and pointer equality
    // is defined across unrelated objects where relational comparison is not.
    constexpr void advanceTo(std::span<std::byte> rest) {
        assert(rest.size() <= remaining_.size());
        assert(rest.data() + rest.size() == remaining_.data() + remaining_.size());
        remaining_ = rest;
    }

    // Copy bytes in. Anything that does not fit is dropped and recorded.
    constexpr void write(std::span<std::byte const> data) {
        if(data.size() > remaining_.size()) {
            overflowed_ = true;
            data        = data.first(remaining_.size());
        }
        std::ranges::copy(data, remaining_.begin());
        remaining_ = remaining_.subspan(data.size());
    }

    // Carve out room for a field the caller fills itself.
    [[nodiscard]] constexpr std::span<std::byte> carve(std::size_t bytes) {
        if(bytes > remaining_.size()) {
            overflowed_ = true;
            bytes       = remaining_.size();
        }
        auto const field = remaining_.first(bytes);
        remaining_       = remaining_.subspan(bytes);
        return field;
    }

    [[nodiscard]] constexpr std::size_t written() const {
        return frame_.size() - remaining_.size();
    }

    [[nodiscard]] constexpr bool overflowed() const { return overflowed_; }

    // Everything written so far, for a checksum over the finished frame.
    [[nodiscard]] constexpr std::span<std::byte> bytes() const { return frame_.first(written()); }

private:
    std::span<std::byte> frame_;
    std::span<std::byte> remaining_;
    bool                 overflowed_{false};
};

}   // namespace Kvasir::Net

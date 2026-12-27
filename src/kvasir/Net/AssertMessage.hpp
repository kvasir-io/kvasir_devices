#pragma once
// A static_assert message that can contain the numbers it is complaining about.
//
// The sizing checks in NetTraits.hpp exist to catch a configuration that will
// not fit, and for a long time none of them could say by how much. The build
// stopped with
//
//     The ring arena cannot honour its own per-connection reservation
//
// and left you to work out, from four separate constants in three aggregates,
// what the arena actually has and what it actually needs. The numbers were all
// right there at the point of the assert - the language just had nowhere to put
// them, because a static_assert message had to be a string literal.
//
// C++26 (P2741) lifts that: the message may be any constant expression of a
// type with `data()` and `size()`. So:
//
//     static_assert(blocks >= needed,
//                   assertMessage("The ring arena has ", blocks,
//                                  " blocks but its own reservation needs ", needed,
//                                  ". Add blocks or cap arenaReservingConnections."));
//
//     error: static assertion failed due to requirement '48 >= 64':
//            The ring arena has 48 blocks but its own reservation needs 64.
//            Add blocks or cap arenaReservingConnections.
//
// It is consteval, so none of this exists at run time: no storage, no code, no
// difference to the image. A message too long for its buffer is a compile error
// rather than a truncation - writing past the end of a std::array is not a
// constant expression, so the consteval call is simply ill-formed and names
// itself in the diagnostic.

#include <array>
#include <charconv>
#include <concepts>
#include <cstddef>
#include <string_view>

namespace Kvasir::Net {

// The result type. It exists only during constant evaluation, and the only
// thing that ever looks at it is the compiler's diagnostic machinery - which
// wants exactly `data()` and `size()`.
template<std::size_t Capacity>
class AssertMessage {
public:
    constexpr void append(std::string_view text) {
        for(char const character : text) { characters_[used_++] = character; }
    }

    // Deliberately not a template over every integral type: the traits are a
    // mix of std::size_t, std::uint16_t and bool-ish counts, and widening them
    // all to one type here keeps a single to_chars call rather than one
    // instantiation per width.
    constexpr void append(std::unsigned_integral auto value) {
        auto const result = std::to_chars(characters_.data() + used_,
                                          characters_.data() + Capacity,
                                          static_cast<unsigned long long>(value));
        used_             = static_cast<std::size_t>(result.ptr - characters_.data());
    }

    constexpr void append(std::signed_integral auto value) {
        auto const result = std::to_chars(characters_.data() + used_,
                                          characters_.data() + Capacity,
                                          static_cast<long long>(value));
        used_             = static_cast<std::size_t>(result.ptr - characters_.data());
    }

    [[nodiscard]] constexpr char const* data() const { return characters_.data(); }

    [[nodiscard]] constexpr std::size_t size() const { return used_; }

private:
    std::array<char, Capacity> characters_{};
    std::size_t                used_{0};
};

// Build one out of alternating prose and numbers.
//
// `Capacity` is a default rather than something every call site states, because
// a message that outgrows it fails the build at the call that outgrew it - so
// the number only has to be plausible, not carefully chosen.
template<std::size_t Capacity = 512,
         typename... Parts>
[[nodiscard]] consteval AssertMessage<Capacity> assertMessage(Parts... parts) {
    AssertMessage<Capacity> message;
    (message.append(parts), ...);
    return message;
}

}   // namespace Kvasir::Net

#pragma once
#include "kvasir/Net/Isn.hpp"

#include <cstdint>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// A place to accumulate whatever unpredictability the platform can offer, and
// turn it into the stack's 128-bit SecretKey (Isn.hpp), which NetStack takes
// as a constructor argument.
//
// The stack cannot generate entropy itself. It has no clock the attacker
// cannot model, no user input, and on a device that boots into the same state
// every time, no history. So this is deliberately a *sink*: the application
// stirs in whatever its hardware provides, and the quality of the result is
// the quality of what it was given.
//
// Reasonable sources, best first:
//   * a hardware RNG (the RP2350's TRNG: "a block of 192 entropy bits" per
//     generation, RP2350 datasheet 12.12.1)
//   * ring-oscillator sample bits (RP2040/RP2350 ROSC RANDOMBIT) - biased and
//     correlated if sampled too fast, and by the datasheets' own words "does
//     not meet the requirements of randomness for security systems" (RP2040
//     datasheet 2.17.5, RP2350 datasheet 8.3.8), but genuinely physical
//   * the fine-grained timing of asynchronous external events. An off-path
//     attacker cannot observe these to microsecond resolution.
//   * device-unique identifiers (MAC, flash UID). These are *not* secret -
//     they only stop two devices from sharing a secret, which matters, but
//     alone they are worthless against an attacker who has seen one packet.
//
// The pool is 128 bits, and each sample is absorbed through SipHash-2-4 keyed
// with the pool itself: the new pool is the PRF of the sample under the old
// pool, once per 64-bit half. So a biased sample spreads over both halves,
// and what was in the pool is never lost to a constant sample. It is a keyed
// hash chain, not a vetted extractor (NIST SP 800-90B): its output carries
// at most the entropy it was given. The pool never leaves the device - only
// the PRF of it is ever seen, through the values the stack draws.
// ---------------------------------------------------------------------------

struct EntropyPool {
    // An arbitrary public start (the first 128 fraction bits of pi): a pool
    // that is never stirred gives a key anybody can compute.
    SecretKey state{.k0 = 0x243f'6a88'85a3'08d3ULL, .k1 = 0x1319'8a2e'0370'7344ULL};

    // Stir in one sample. Two SipHash runs: cheap enough for a boot loop.
    constexpr void stir(std::uint64_t sample) {
        SecretKey const previous = state;
        state.k0                 = sipHash24(previous, littleEndianPair(sample, 0));
        state.k1                 = sipHash24(previous, littleEndianPair(sample, 1));
    }

    // Stir in a run of bits from a 1-bit source (a ring oscillator, say),
    // reading `bits` (at most 64) times through `readBit`.
    template<typename ReadBit>
    constexpr void stirBits(ReadBit&& readBit,
                            unsigned  bits = 64) {
        std::uint64_t word = 0;
        for(unsigned bit = 0; bit < bits; ++bit) {
            word = (word << 1) | (static_cast<std::uint64_t>(readBit()) & 1U);
        }
        stir(word);
    }

    // The key for NetStack.
    [[nodiscard]] constexpr SecretKey key() const { return state; }
};

}   // namespace Kvasir::Net

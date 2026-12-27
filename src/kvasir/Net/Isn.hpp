#pragma once
#include "kvasir/Net/IpAddr.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ratio>
#include <span>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// The stack's one secret, and the keyed function everything unguessable is
// drawn from.
//
// RFC 6528 section 3 asks for initial sequence numbers
//
//     ISN = M + F(localip, localport, remoteip, remoteport, secretkey)
//
// where M is the 4 microsecond timer and F a pseudorandom function (PRF) that
// "MUST NOT be computable from the outside", keyed with a secret of "a
// reasonable length. Key lengths of 128 bits should be adequate." Both halves
// matter, for different reasons:
//
//   * M makes sequence numbers advance monotonically in time, so a segment
//     left over from an earlier incarnation of the same connection cannot be
//     mistaken for a current one.
//   * F makes the ISN of *this* connection unpredictable to someone who has
//     observed the ISNs of *other* connections. Without it, one legitimate
//     connection to the device reveals the whole sequence schedule, and blind
//     spoofing - forging a connection, or injecting data into somebody else's
//     - becomes arithmetic rather than brute force.
//
// F here is SipHash-2-4 (Aumasson and Bernstein, "SipHash: a fast short-input
// PRF", INDOCRYPT 2012; reference code https://github.com/veorq/SipHash), with
// a 128-bit key and a 64-bit output. A keyed PRF is what the RFC asks for, and
// SipHash is one built for exactly this shape - a few dozen bytes in, a word
// out - without multiplications, so it costs the Cortex-M0+ no library calls.
// The same key and function give the other values an off-path attacker must
// not guess: the TCP timestamp offset, ephemeral ports, DNS, DHCP and DHCPv6
// transaction ids, the SNTP request stamp, the IPv4 and IPv6 fragment
// Identifications (keyedPermutation16). Each feeds the PRF a different
// message, so no value says anything about another.
//
// The key is a constructor argument of NetStack (and so of every link driver
// and of Node): there is no stack without one, so nothing derived from it can
// reach the wire unkeyed. Where it comes from is the platform's business -
// EntropyPool.hpp.
// ---------------------------------------------------------------------------

// 128 bits of secret: the SipHash key. `k0` holds key bytes 0..7 read little
// endian, `k1` bytes 8..15 - the reference implementation's U8TO64_LE(k) and
// U8TO64_LE(k + 8).
struct SecretKey {
    std::uint64_t k0{};
    std::uint64_t k1{};

    friend constexpr bool operator==(SecretKey const&,
                                     SecretKey const&) = default;
};

// SipHash-2-4 as a running state: two compression rounds per 8-byte block,
// four finalization rounds, the 64-bit tag (the reference's `siphash()` with
// outlen 8, cROUNDS 2, dROUNDS 4).
class SipHash24 {
public:
    constexpr explicit SipHash24(SecretKey key) noexcept
      : v0_{0x736f'6d65'7073'6575ULL ^ key.k0}
      , v1_{0x646f'7261'6e64'6f6dULL ^ key.k1}
      , v2_{0x6c79'6765'6e65'7261ULL ^ key.k0}
      , v3_{0x7465'6462'7974'6573ULL ^ key.k1} {}

    // One whole block: message bytes [8i, 8i + 8) read little endian.
    constexpr void block(std::uint64_t word) noexcept {
        v3_ ^= word;
        rounds(2);
        v0_ ^= word;
    }

    // The last block: the 0..7 bytes left over, little endian in `tail`, and
    // the length of the whole message in bytes (only its low byte counts).
    [[nodiscard]] constexpr std::uint64_t finish(std::uint64_t tail,
                                                 std::size_t   length) noexcept {
        block((static_cast<std::uint64_t>(length) << 56) | tail);
        v2_ ^= 0xffU;
        rounds(4);
        return v0_ ^ v1_ ^ v2_ ^ v3_;
    }

private:
    // A loop, not four copies: -Oz keeps it one round body.
    constexpr void rounds(int count) noexcept {
        for(int round = 0; round < count; ++round) {
            v0_ += v1_;
            v1_ = std::rotl(v1_, 13);
            v1_ ^= v0_;
            v0_ = std::rotl(v0_, 32);
            v2_ += v3_;
            v3_ = std::rotl(v3_, 16);
            v3_ ^= v2_;
            v0_ += v3_;
            v3_ = std::rotl(v3_, 21);
            v3_ ^= v0_;
            v2_ += v1_;
            v1_ = std::rotl(v1_, 17);
            v1_ ^= v2_;
            v2_ = std::rotl(v2_, 32);
        }
    }

    std::uint64_t v0_;
    std::uint64_t v1_;
    std::uint64_t v2_;
    std::uint64_t v3_;
};

// SipHash-2-4 of a whole message. Out of line on purpose: every caller is a
// connection set-up or a request id, none is per packet, and one copy of the
// rounds is cheaper in flash than one per call site.
[[nodiscard,
  gnu::noinline]] constexpr std::uint64_t
sipHash24(SecretKey                  key,
          std::span<std::byte const> message) noexcept {
    SipHash24         hash{key};
    std::size_t const whole = message.size() - (message.size() % 8U);
    std::size_t       at    = 0;
    for(; at < whole; at += 8) {
        std::uint64_t word = 0;
        for(std::size_t byte = 8; byte-- > 0;) {
            word = (word << 8) | std::to_integer<std::uint64_t>(message[at + byte]);
        }
        hash.block(word);
    }
    std::uint64_t tail = 0;
    for(std::size_t byte = message.size(); byte-- > at;) {
        tail = (tail << 8) | std::to_integer<std::uint64_t>(message[byte]);
    }
    return hash.finish(tail, message.size());
}

// Two 64-bit words as the 16-byte message `a` little endian, then `b`.
[[nodiscard]] constexpr std::array<std::byte,
                                   16>
littleEndianPair(std::uint64_t a,
                 std::uint64_t b) noexcept {
    std::array<std::byte, 16> bytes{};
    for(std::size_t index = 0; index < 8; ++index) {
        bytes[index]     = static_cast<std::byte>(a >> (8 * index));
        bytes[index + 8] = static_cast<std::byte>(b >> (8 * index));
    }
    return bytes;
}

// One unpredictable 64-bit value, for the services that need an unguessable
// number rather than a sequence number: transaction ids, ephemeral ports, the
// SNTP stamp. The message is the clock and the caller's `salt`, so two
// services drawing at the same instant do not draw the same number, and one
// caller drawing twice in an instant varies its salt.
[[nodiscard]] constexpr std::uint64_t keyedDraw(SecretKey                 key,
                                                std::chrono::microseconds clock,
                                                std::uint64_t             salt) noexcept {
    auto const message = littleEndianPair(static_cast<std::uint64_t>(clock.count()), salt);
    return sipHash24(key, message);
}

template<typename TimePoint>
[[nodiscard]] std::uint64_t keyedDraw(SecretKey     key,
                                      TimePoint     now,
                                      std::uint64_t salt) noexcept {
    return keyedDraw(key,
                     std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()),
                     salt);
}

// A keyed permutation of the 16-bit values, for an identifier that must not repeat yet must not tell how many came
// before it: eight Feistel rounds over its two octets, the round function the low octet of SipHash-2-4 of one
// 8-byte block - the six bytes of `tweak`, the round, the octet being mixed. A Feistel network is a permutation
// whatever its round function, so 2^16 different inputs give 2^16 different outputs for every key and tweak; the
// round function is keyed, so without the key an output does not follow from its input. `tweak` names the use and
// so selects the permutation: two tweaks, two unrelated permutations. The fragment Identifications of
// Ipv4Layer and Ipv6Layer (RFC 6864 section 4.3, RFC 8200 section 4.5). Eight SipHash calls a value; out of
// line, as sipHash24, for one copy in flash.
[[nodiscard,
  gnu::noinline]] constexpr std::uint16_t
keyedPermutation16(SecretKey            key,
                   std::array<std::byte,
                              6> const& tweak,
                   std::uint16_t        value) noexcept {
    constexpr std::uint8_t feistelRounds = 8;
    auto                   left          = static_cast<std::uint8_t>(value >> 8);
    auto                   right         = static_cast<std::uint8_t>(value);
    for(std::uint8_t round = 0; round < feistelRounds; ++round) {
        std::array<std::byte, 8> message{};
        std::ranges::copy(tweak, message.begin());
        message[6]       = static_cast<std::byte>(round);
        message[7]       = static_cast<std::byte>(right);
        auto const mixed = static_cast<std::uint8_t>(sipHash24(key, message));
        auto const next  = static_cast<std::uint8_t>(left ^ mixed);
        left             = right;
        right            = next;
    }
    return static_cast<std::uint16_t>((std::uint16_t{left} << 8) | right);
}

struct IsnGenerator {
    // RFC 6528's M: "the 4 microsecond timer", 32 bits of it.
    using Timer = std::chrono::duration<std::uint64_t, std::ratio<4, 1'000'000>>;

    SecretKey key;

    // `clock` is a monotonically increasing time since any fixed epoch.
    [[nodiscard]] constexpr std::uint32_t generate(IpAddr const&             local,
                                                   std::uint16_t             localPort,
                                                   IpAddr const&             remote,
                                                   std::uint16_t             remotePort,
                                                   std::chrono::microseconds clock) const noexcept {
        auto const timer
          = static_cast<std::uint32_t>(std::chrono::duration_cast<Timer>(clock).count());
        auto const message = connectionId(local, localPort, remote, remotePort);
        return timer
             + static_cast<std::uint32_t>(
                 sipHash24(key, std::span<std::byte const>{message}.subspan(tagBytes)));
    }

    // The per-connection offset of our TCP timestamps (RFC 7323 section 5.4:
    // "The same function with a different secret key can be used to generate
    // the per-connection timestamp offset"). Here the same key with a tag in
    // front of the connection id, which for a PRF is as good as a second key.
    // A function of the four-tuple only, not of the time: the offset of a
    // reopened connection is the old one, so its timestamps keep rising
    // across incarnations, which is what lets a peer in TIME-WAIT accept the
    // reopening SYN (RFC 6191 section 3; RFC 7323 appendix H (j): "entirely
    // random offsets for each new connection will conflict with PAWS").
    [[nodiscard]] constexpr std::uint32_t timestampOffset(IpAddr const& local,
                                                          std::uint16_t localPort,
                                                          IpAddr const& remote,
                                                          std::uint16_t remotePort) const noexcept {
        auto const message = connectionId(local, localPort, remote, remotePort);
        return static_cast<std::uint32_t>(sipHash24(key, message));
    }

private:
    static constexpr std::uint64_t timestampTag = 0x4153'5654'5053'4354ULL;   // "TCPSTVSA"
    static constexpr std::size_t   tagBytes     = 8;

    // The connection id RFC 6528 hashes - local address, remote address (all
    // 16 bytes: IpAddr always carries 16), local port, remote port, the ports
    // in network order - behind the 8-byte tag of the key's second use. The
    // ISN hashes it without the tag (from byte 8), the offset with it.
    [[nodiscard]] static constexpr std::array<std::byte,
                                              tagBytes + 16 + 16 + 2 + 2>
    connectionId(IpAddr const& local,
                 std::uint16_t localPort,
                 IpAddr const& remote,
                 std::uint16_t remotePort) {
        std::array<std::byte, tagBytes + 16 + 16 + 2 + 2> message{};
        for(std::size_t index = 0; index < tagBytes; ++index) {
            message[index] = static_cast<std::byte>(timestampTag >> (8 * index));
        }
        std::ranges::copy(local.bytes, message.begin() + tagBytes);
        std::ranges::copy(remote.bytes, message.begin() + tagBytes + 16);
        message[tagBytes + 32] = static_cast<std::byte>(localPort >> 8);
        message[tagBytes + 33] = static_cast<std::byte>(localPort);
        message[tagBytes + 34] = static_cast<std::byte>(remotePort >> 8);
        message[tagBytes + 35] = static_cast<std::byte>(remotePort);
        return message;
    }
};

}   // namespace Kvasir::Net

// The two unpredictability guarantees: TCP initial sequence numbers (RFC 6528)
// and ephemeral UDP source ports - and the keyed function both come from.
//
// Both are keyed hashes of the same 128-bit secret, and both fail the same way
// - not by crashing, but by being *guessable*. A stack whose ISN is a function
// of the clock still looks random in a packet capture; it is invertible from
// two samples, and once it is, an off-path attacker can forge a connection or
// inject into somebody else's. A fixed UDP source port leaves a DNS response
// protected by nothing but the 16-bit transaction ID, which a flood beats in
// seconds.
//
// The function is SipHash-2-4 (Isn.hpp). It is checked first against the 64
// known answers of its reference implementation, then the ISN, the timestamp
// offset and the keyed draw against values the reference code computes for
// their messages - so a change of recipe, not only a broken hash, goes red.
// Then the properties an attacker would try to break:
//
//   * observing one connection's ISN must reveal nothing about another's;
//   * the same connection identity must reproduce its ISN (TIME_WAIT depends
//     on it) while a different one must not;
//   * ports must span the whole dynamic range rather than clustering in a
//     corner of it;
//   * and every one of those must actually depend on all 128 bits of the key.
//
// Testing an unpredictability property is necessarily statistical. What is done
// here is deliberately weak in the right direction: the thresholds are set far
// below what a good PRF achieves, so they catch a generator that is broken
// (constant, clock-only, ignoring an input) without failing on the ordinary
// variance of one that is fine.
#include "HostEnvironment.hpp"
#include "kvasir/Net/EphemeralPort.hpp"
#include "kvasir/Net/Isn.hpp"

#include <array>
#include <bit>
#include <chrono>
#include <cstdio>
#include <set>
#include <string>
#include <type_traits>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) {
        std::printf("    [FAIL] %s\n", what.c_str());
        ++failures;
    }
}

void checkEqual(long               got,
                long               want,
                std::string const& what) {
    ++checks;
    if(got != want) {
        std::printf("    [FAIL] %s (got %ld, want %ld)\n", what.c_str(), got, want);
        ++failures;
    }
}

using namespace Kvasir::Net;

using std::chrono::microseconds;

IpAddr const local{Ipv4Address{"192.0.2.50"}};
IpAddr const remoteA{Ipv4Address{"192.0.2.1"}};
IpAddr const remoteB{Ipv4Address{"192.0.2.2"}};

constexpr SecretKey keyA{.k0 = 0x0123456789abcdefULL, .k1 = 0xfedcba9876543210ULL};

// ---------------------------------------------------------------------------
// SipHash-2-4 against its reference implementation
// ---------------------------------------------------------------------------

// vectors_sip64 of https://github.com/veorq/SipHash vectors.h (commit
// 32d067603b93b47828700880649198e0bfbbcffa), copied, not recomputed: row n is
// the 8-byte tag, little endian, of the n-byte message 00 01 .. n-1 under the
// key 00 01 .. 0f - the reference test.c's loop. Row 15 is the paper's
// appendix A example, a129ca6149be45e5.
constexpr std::array<std::array<std::uint8_t, 8>, 64> referenceTags{
  {
   {0x31, 0x0e, 0x0e, 0xdd, 0x47, 0xdb, 0x6f, 0x72},
   {0xfd, 0x67, 0xdc, 0x93, 0xc5, 0x39, 0xf8, 0x74},
   {0x5a, 0x4f, 0xa9, 0xd9, 0x09, 0x80, 0x6c, 0x0d},
   {0x2d, 0x7e, 0xfb, 0xd7, 0x96, 0x66, 0x67, 0x85},
   {0xb7, 0x87, 0x71, 0x27, 0xe0, 0x94, 0x27, 0xcf},
   {0x8d, 0xa6, 0x99, 0xcd, 0x64, 0x55, 0x76, 0x18},
   {0xce, 0xe3, 0xfe, 0x58, 0x6e, 0x46, 0xc9, 0xcb},
   {0x37, 0xd1, 0x01, 0x8b, 0xf5, 0x00, 0x02, 0xab},
   {0x62, 0x24, 0x93, 0x9a, 0x79, 0xf5, 0xf5, 0x93},
   {0xb0, 0xe4, 0xa9, 0x0b, 0xdf, 0x82, 0x00, 0x9e},
   {0xf3, 0xb9, 0xdd, 0x94, 0xc5, 0xbb, 0x5d, 0x7a},
   {0xa7, 0xad, 0x6b, 0x22, 0x46, 0x2f, 0xb3, 0xf4},
   {0xfb, 0xe5, 0x0e, 0x86, 0xbc, 0x8f, 0x1e, 0x75},
   {0x90, 0x3d, 0x84, 0xc0, 0x27, 0x56, 0xea, 0x14},
   {0xee, 0xf2, 0x7a, 0x8e, 0x90, 0xca, 0x23, 0xf7},
   {0xe5, 0x45, 0xbe, 0x49, 0x61, 0xca, 0x29, 0xa1},
   {0xdb, 0x9b, 0xc2, 0x57, 0x7f, 0xcc, 0x2a, 0x3f},
   {0x94, 0x47, 0xbe, 0x2c, 0xf5, 0xe9, 0x9a, 0x69},
   {0x9c, 0xd3, 0x8d, 0x96, 0xf0, 0xb3, 0xc1, 0x4b},
   {0xbd, 0x61, 0x79, 0xa7, 0x1d, 0xc9, 0x6d, 0xbb},
   {0x98, 0xee, 0xa2, 0x1a, 0xf2, 0x5c, 0xd6, 0xbe},
   {0xc7, 0x67, 0x3b, 0x2e, 0xb0, 0xcb, 0xf2, 0xd0},
   {0x88, 0x3e, 0xa3, 0xe3, 0x95, 0x67, 0x53, 0x93},
   {0xc8, 0xce, 0x5c, 0xcd, 0x8c, 0x03, 0x0c, 0xa8},
   {0x94, 0xaf, 0x49, 0xf6, 0xc6, 0x50, 0xad, 0xb8},
   {0xea, 0xb8, 0x85, 0x8a, 0xde, 0x92, 0xe1, 0xbc},
   {0xf3, 0x15, 0xbb, 0x5b, 0xb8, 0x35, 0xd8, 0x17},
   {0xad, 0xcf, 0x6b, 0x07, 0x63, 0x61, 0x2e, 0x2f},
   {0xa5, 0xc9, 0x1d, 0xa7, 0xac, 0xaa, 0x4d, 0xde},
   {0x71, 0x65, 0x95, 0x87, 0x66, 0x50, 0xa2, 0xa6},
   {0x28, 0xef, 0x49, 0x5c, 0x53, 0xa3, 0x87, 0xad},
   {0x42, 0xc3, 0x41, 0xd8, 0xfa, 0x92, 0xd8, 0x32},
   {0xce, 0x7c, 0xf2, 0x72, 0x2f, 0x51, 0x27, 0x71},
   {0xe3, 0x78, 0x59, 0xf9, 0x46, 0x23, 0xf3, 0xa7},
   {0x38, 0x12, 0x05, 0xbb, 0x1a, 0xb0, 0xe0, 0x12},
   {0xae, 0x97, 0xa1, 0x0f, 0xd4, 0x34, 0xe0, 0x15},
   {0xb4, 0xa3, 0x15, 0x08, 0xbe, 0xff, 0x4d, 0x31},
   {0x81, 0x39, 0x62, 0x29, 0xf0, 0x90, 0x79, 0x02},
   {0x4d, 0x0c, 0xf4, 0x9e, 0xe5, 0xd4, 0xdc, 0xca},
   {0x5c, 0x73, 0x33, 0x6a, 0x76, 0xd8, 0xbf, 0x9a},
   {0xd0, 0xa7, 0x04, 0x53, 0x6b, 0xa9, 0x3e, 0x0e},
   {0x92, 0x59, 0x58, 0xfc, 0xd6, 0x42, 0x0c, 0xad},
   {0xa9, 0x15, 0xc2, 0x9b, 0xc8, 0x06, 0x73, 0x18},
   {0x95, 0x2b, 0x79, 0xf3, 0xbc, 0x0a, 0xa6, 0xd4},
   {0xf2, 0x1d, 0xf2, 0xe4, 0x1d, 0x45, 0x35, 0xf9},
   {0x87, 0x57, 0x75, 0x19, 0x04, 0x8f, 0x53, 0xa9},
   {0x10, 0xa5, 0x6c, 0xf5, 0xdf, 0xcd, 0x9a, 0xdb},
   {0xeb, 0x75, 0x09, 0x5c, 0xcd, 0x98, 0x6c, 0xd0},
   {0x51, 0xa9, 0xcb, 0x9e, 0xcb, 0xa3, 0x12, 0xe6},
   {0x96, 0xaf, 0xad, 0xfc, 0x2c, 0xe6, 0x66, 0xc7},
   {0x72, 0xfe, 0x52, 0x97, 0x5a, 0x43, 0x64, 0xee},
   {0x5a, 0x16, 0x45, 0xb2, 0x76, 0xd5, 0x92, 0xa1},
   {0xb2, 0x74, 0xcb, 0x8e, 0xbf, 0x87, 0x87, 0x0a},
   {0x6f, 0x9b, 0xb4, 0x20, 0x3d, 0xe7, 0xb3, 0x81},
   {0xea, 0xec, 0xb2, 0xa3, 0x0b, 0x22, 0xa8, 0x7f},
   {0x99, 0x24, 0xa4, 0x3c, 0xc1, 0x31, 0x57, 0x24},
   {0xbd, 0x83, 0x8d, 0x3a, 0xaf, 0xbf, 0x8d, 0xb7},
   {0x0b, 0x1a, 0x2a, 0x32, 0x65, 0xd5, 0x1a, 0xea},
   {0x13, 0x50, 0x79, 0xa3, 0x23, 0x1c, 0xe6, 0x60},
   {0x93, 0x2b, 0x28, 0x46, 0xe4, 0xd7, 0x06, 0x66},
   {0xe1, 0x91, 0x5f, 0x5c, 0xb1, 0xec, 0xa4, 0x6c},
   {0xf3, 0x25, 0x96, 0x5c, 0xa1, 0x6d, 0x62, 0x9f},
   {0x57, 0x5f, 0xf2, 0x8e, 0x60, 0x38, 0x1b, 0xe5},
   {0x72, 0x45, 0x06, 0xeb, 0x4c, 0x32, 0x8a, 0x95},
   }
};

// The reference's key: bytes 00 .. 0f, read little endian into the two words.
constexpr SecretKey referenceKey{.k0 = 0x0706'0504'0302'0100ULL, .k1 = 0x0f0e'0d0c'0b0a'0908ULL};

constexpr std::uint64_t referenceTag(std::size_t length) {
    std::uint64_t tag = 0;
    for(std::size_t byte = 8; byte-- > 0;) { tag = (tag << 8) | referenceTags[length][byte]; }
    return tag;
}

constexpr std::uint64_t ourTag(std::size_t length) {
    std::array<std::byte, 64> message{};
    for(std::size_t index = 0; index < message.size(); ++index) {
        message[index] = static_cast<std::byte>(index);
    }
    return sipHash24(referenceKey, std::span<std::byte const>{message}.first(length));
}

// Constant evaluation too: the empty message, one partial block, exactly one
// block, and a block plus the paper's 7-byte tail.
static_assert(ourTag(0) == referenceTag(0));
static_assert(ourTag(7) == referenceTag(7));
static_assert(ourTag(8) == referenceTag(8));
static_assert(ourTag(15) == 0xa129'ca61'49be'45e5ULL);

void testSipHashMatchesTheReferenceVectors() {
    int wrong = 0;
    for(std::size_t length = 0; length < referenceTags.size(); ++length) {
        if(ourTag(length) != referenceTag(length)) {
            std::printf("    length %zu: 0x%016llx, reference 0x%016llx\n",
                        length,
                        static_cast<unsigned long long>(ourTag(length)),
                        static_cast<unsigned long long>(referenceTag(length)));
            ++wrong;
        }
    }
    checkEqual(wrong, 0, "all 64 SipHash-2-4 reference vectors (messages of 0..63 bytes)");
}

// ---------------------------------------------------------------------------
// Initial sequence numbers
// ---------------------------------------------------------------------------

// The values below come from the reference siphash() over the message Isn.hpp
// defines - local address (16 bytes, an IPv4 one zero-padded), remote address,
// local port, remote port (network order) - under keyA, plus RFC 6528's M, the
// 4 microsecond timer: 1 s is 250000 ticks. The old SplitMix64 generator, or
// any other recipe, gives other numbers.
void testTheIsnIsTheReferencePrfPlusTheTimer() {
    IsnGenerator const generator{keyA};
    checkEqual(generator.generate(local, 40000, remoteA, 80, microseconds{1'000'000}),
               0x1ccc'ab06L,
               "ISN = 250000 + low 32 bits of SipHash-2-4(key, connection id)");
    // The key's upper half takes part: a 64-bit secret had no k1 to change.
    IsnGenerator const upperHalf{
      SecretKey{.k0 = keyA.k0, .k1 = keyA.k1 ^ 1U}
    };
    checkEqual(upperHalf.generate(local, 40000, remoteA, 80, microseconds{1'000'000}),
               0x1a12'd972L,
               "flipping one bit of the key's upper half gives the reference's other ISN");
}

void testTheTimestampOffsetIsASecondPrf() {
    IsnGenerator const generator{keyA};
    checkEqual(generator.timestampOffset(local, 40000, remoteA, 80),
               0xf1a7'427aL,
               "offset = SipHash-2-4(key, tag || connection id), the reference's value");
    check(generator.timestampOffset(local, 40000, remoteA, 81)
            != generator.timestampOffset(local, 40000, remoteA, 80),
          "another connection gets another offset");
}

void testTheKeyedDrawIsTheReferencePrf() {
    // DHCP's salt at 1.234567 s: SipHash-2-4 of the clock and the salt, both
    // little endian.
    check(keyedDraw(keyA, microseconds{1'234'567}, 0xD4C9'1E7BULL) == 0x8ced'928f'1a63'e402ULL,
          "keyedDraw = SipHash-2-4(key, LE(clock in us) || LE(salt)), the reference's value");
}

// A stack, and everything that holds one, takes its key at construction: there
// is no unkeyed stack to send anything with. Each of these was default-
// constructible (with a zero key) before.
static_assert(!std::is_default_constructible_v<NetFuzz::NullLink::Stack>);
static_assert(std::is_constructible_v<NetFuzz::NullLink::Stack,
                                      SecretKey>);
static_assert(!std::is_default_constructible_v<HostContext<NetFuzz::FuzzTraits>>);

void testTheSameConnectionReproducesItsIsn() {
    IsnGenerator const generator{keyA};

    auto const first  = generator.generate(local, 40000, remoteA, 80, microseconds{1'000'000});
    auto const second = generator.generate(local, 40000, remoteA, 80, microseconds{1'000'000});
    checkEqual(first, second, "the same four-tuple at the same instant gives the same ISN");
}

void testADifferentConnectionGivesADifferentIsn() {
    IsnGenerator const generator{keyA};
    auto const base = generator.generate(local, 40000, remoteA, 80, microseconds{1'000'000});

    check(generator.generate(local, 40001, remoteA, 80, microseconds{1'000'000}) != base,
          "a different local port gives a different ISN");
    check(generator.generate(local, 40000, remoteA, 81, microseconds{1'000'000}) != base,
          "a different remote port gives a different ISN");
    check(generator.generate(local, 40000, remoteB, 80, microseconds{1'000'000}) != base,
          "a different remote address gives a different ISN");
    check(generator.generate(remoteB, 40000, remoteA, 80, microseconds{1'000'000}) != base,
          "a different local address gives a different ISN");
}

void testTheSecretActuallyKeysIt() {
    // If the key were ignored, an attacker holding this source would compute
    // the same ISNs the device does - the whole construction decorative.
    IsnGenerator const zero{SecretKey{}};
    IsnGenerator const keyed{keyA};

    check(zero.generate(local, 40000, remoteA, 80, microseconds{1'000'000})
            != keyed.generate(local, 40000, remoteA, 80, microseconds{1'000'000}),
          "the key changes the ISN");

    // And a *slightly* different key must not give a slightly different
    // answer: one bit in, in either half, must avalanche.
    auto const a = keyed.generate(local, 40000, remoteA, 80, microseconds{1'000'000});
    for(SecretKey const nearby :
        {
          SecretKey{.k0 = keyA.k0 ^ 1U,                .k1 = keyA.k1},
          SecretKey{     .k0 = keyA.k0, .k1 = keyA.k1 ^ (1ULL << 63)}
    })
    {
        auto const b
          = IsnGenerator{nearby}.generate(local, 40000, remoteA, 80, microseconds{1'000'000});
        auto const differing = static_cast<int>(std::popcount(a ^ b));
        check(differing >= 8,
              "one bit of key changes many bits of ISN (got " + std::to_string(differing)
                + " of 32)");
    }
}

void testIsnAdvancesWithTime() {
    IsnGenerator const generator{keyA};
    // RFC 6528's M ticks every 4 us, so the same connection re-opened later
    // starts higher. That is what stops a segment from a previous incarnation
    // being mistaken for a current one.
    auto const early = generator.generate(local, 40000, remoteA, 80, microseconds{1'000'000});
    auto const later = generator.generate(local, 40000, remoteA, 80, microseconds{5'000'000});
    check(later != early, "the same connection later gets a different ISN");
    check(static_cast<std::uint32_t>(later - early) == 1'000'000,
          "advancing by exactly one tick per 4 us");
}

void testIsnsDoNotLeakEachOther() {
    // The attack this exists to stop: watch the ISNs of connections you are
    // allowed to make, then predict the ISN of one you are not. If the
    // generator were `M + constant` the differences would all be equal.
    IsnGenerator const generator{
      SecretKey{.k0 = 0xa5a5a5a5deadbeefULL, .k1 = 0x5a5a5a5a0badf00dULL}
    };

    std::set<std::uint32_t> deltas;
    std::uint32_t previous = generator.generate(local, 40000, remoteA, 80, microseconds{5'000'000});
    for(std::uint16_t port = 40001; port < 40200; ++port) {
        auto const current = generator.generate(local, port, remoteA, 80, microseconds{5'000'000});
        deltas.insert(current - previous);
        previous = current;
    }
    check(deltas.size() > 150,
          "consecutive local ports give unrelated ISNs (" + std::to_string(deltas.size())
            + " distinct deltas over 199 samples)");
}

void testIsnSpreadsOverTheWholeRange() {
    IsnGenerator const generator{
      SecretKey{.k0 = 0x1234'5678'9abc'def0ULL, .k1 = 0x0fed'cba9'8765'4321ULL}
    };
    // A generator that only varied in its low bits would still pass every test
    // above. Bucket the high byte: all 256 buckets should see traffic.
    std::array<int, 256> buckets{};
    for(std::uint32_t i = 0; i < 20'000; ++i) {
        auto const isn = generator.generate(local,
                                            static_cast<std::uint16_t>(i & 0xffff),
                                            remoteA,
                                            80,
                                            microseconds{1'000'000 + i});
        ++buckets[isn >> 24];
    }
    int empty = 0;
    for(int const count : buckets) {
        if(count == 0) { ++empty; }
    }
    checkEqual(empty, 0, "every one of the 256 high-byte buckets is reached");
}

// ---------------------------------------------------------------------------
// Ephemeral ports
// ---------------------------------------------------------------------------

std::uint16_t portOf(NetFuzz::NullLink& link,
                     std::uint64_t      secret,
                     std::uint32_t      milliseconds,
                     std::uint16_t      salt = 0) {
    link.stack.host.secret = NetFuzz::testKey(secret);
    // The seed is drawn from the stack's clock, so the time goes in there.
    NetFuzz::FuzzClock::current
      = NetFuzz::FuzzClock::time_point{std::chrono::milliseconds{milliseconds}};
    auto const handle = openEphemeralUdp(link.stack, salt);
    if(!handle) { return 0; }
    return handle.localPort();
}

void testPortsAreInTheDynamicRange() {
    NetFuzz::FuzzClock::reset();
    NetFuzz::NullLink link{};

    bool allInRange = true;
    for(std::uint32_t i = 0; i < 200; ++i) {
        auto const port = portOf(link, 0xdeadbeefcafe0000ULL + i, 1000 + i);
        // The shared range, bounded where EphemeralPort.hpp bounds it.
        if(port < ephemeralPortLow || port > ephemeralPortHigh) { allInRange = false; }
    }
    check(allInRange, "every ephemeral port lands in the IANA dynamic range");
}

void testPortsDependOnTheSecret() {
    NetFuzz::FuzzClock::reset();
    NetFuzz::NullLink link{};

    auto const one   = portOf(link, 0, 1000);
    auto const other = portOf(link, 0x0123456789abcdefULL, 1000);
    check(one != other, "the key changes which port a client picks");
}

void testPortsSpreadAcrossTheRange() {
    NetFuzz::FuzzClock::reset();
    NetFuzz::NullLink link{};

    // Bucket the range into sixteenths, from the range constants rather than
    // from literals - narrowing the range must not silently empty the buckets
    // above the new top. A generator that clustered - say by using only the low
    // bits of the hash - would leave buckets empty and hand an attacker a much
    // smaller search.
    constexpr std::size_t bucketCount = 16;
    constexpr std::size_t bucketWidth = (ephemeralPortCount + bucketCount - 1) / bucketCount;

    std::array<int, bucketCount> buckets{};
    std::set<std::uint16_t>      distinct;
    for(std::uint32_t i = 0; i < 2000; ++i) {
        auto const port = portOf(link, 0xabcdef0123456789ULL + i * 7919ULL, 1000 + i * 13);
        if(port < ephemeralPortLow) { continue; }
        ++buckets[static_cast<std::size_t>(port - ephemeralPortLow) / bucketWidth];
        distinct.insert(port);
    }
    int empty = 0;
    for(int const count : buckets) {
        if(count == 0) { ++empty; }
    }
    checkEqual(empty, 0, "every sixteenth of the dynamic range is used");
    check(distinct.size() > 1500,
          "and the ports are mostly distinct (" + std::to_string(distinct.size()) + " of 2000)");
}

void testATakenPortIsRetried() {
    NetFuzz::FuzzClock::reset();
    NetFuzz::NullLink link{};
    link.stack.host.secret = NetFuzz::testKey(0x5555'aaaa'5555'aaaaULL);

    NetFuzz::FuzzClock::current = NetFuzz::FuzzClock::time_point{std::chrono::milliseconds{1234}};

    // Take the port this call would have chosen, then ask again: it must find
    // a different one rather than returning an empty handle.
    auto const first = openEphemeralUdp(link.stack);
    check(static_cast<bool>(first), "the first ephemeral open succeeds");
    auto const taken = first.localPort();

    auto const second = openEphemeralUdp(link.stack);
    check(static_cast<bool>(second), "a second open at the same instant still succeeds");
    check(second.localPort() != taken, "by choosing a different port");
}

void testExhaustionReturnsAnEmptyHandle() {
    NetFuzz::FuzzClock::reset();
    NetFuzz::NullLink link{};
    link.stack.host.secret = NetFuzz::testKey(0x1111'2222'3333'4444ULL);

    NetFuzz::FuzzClock::current = NetFuzz::FuzzClock::time_point{std::chrono::milliseconds{99}};

    // Hold every socket the stack has, so no attempt can succeed. The caller
    // must get an empty handle, not a handle to nothing.
    std::vector<UdpSocket<NetFuzz::NullLink::Stack>> held;
    for(std::size_t i = 0; i < NetFuzz::FuzzTraits::udpSockets + 2; ++i) {
        auto handle = link.stack.openUdp(static_cast<std::uint16_t>(20000U + i));
        if(handle) { held.push_back(std::move(handle)); }
    }

    auto const none = openEphemeralUdp(link.stack);
    check(!none, "with no sockets left, an ephemeral open returns an empty handle");
}

}   // namespace

int main() {
    std::printf("SipHash-2-4 (the reference vectors)\n");
    testSipHashMatchesTheReferenceVectors();

    std::printf("initial sequence numbers (RFC 6528)\n");
    testTheIsnIsTheReferencePrfPlusTheTimer();
    testTheTimestampOffsetIsASecondPrf();
    testTheKeyedDrawIsTheReferencePrf();
    testTheSameConnectionReproducesItsIsn();
    testADifferentConnectionGivesADifferentIsn();
    testTheSecretActuallyKeysIt();
    testIsnAdvancesWithTime();
    testIsnsDoNotLeakEachOther();
    testIsnSpreadsOverTheWholeRange();

    std::printf("ephemeral source ports\n");
    testPortsAreInTheDynamicRange();
    testPortsDependOnTheSecret();
    testPortsSpreadAcrossTheRange();
    testATakenPortIsRetried();
    testExhaustionReturnsAnEmptyHandle();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

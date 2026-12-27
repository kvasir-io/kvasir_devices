// Tests for out-of-order IP fragment reassembly.
//
// This exists because a radio link reorders where a wired one does not.
// Reassembly used to demand fragments in order from offset 0 and drop anything
// else; over the CYW43 radio every two-fragment IPv6 datagram sent
// back-to-back arrived tail-first, and none was reassembled. The same pairs
// spaced 50 ms apart all were - reordering, not loss.
//
// A wired link never produces that order, so the ordering matrix and every
// bounds rule are pinned here, where any order can be made on demand.
// Reassembly is also a classic remote memory-corruption surface, so
// the adversarial cases below matter as much as the happy path: overlap,
// disagreeing final fragments, fragments past a known total, and the rule that
// completion is decided by bitmap coverage rather than a byte count.

#include "HostEnvironment.hpp"
#include "kvasir/Net/FragmentReassembly.hpp"
#include "kvasir/Net/Ipv4.hpp"
#include "kvasir/Net/Ipv6.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <numeric>
#include <optional>
#include <span>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-62s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// What the reassembler counts about the fragments it is offered: the members it writes, as plain numbers.
struct Tally {
    std::uint32_t fragmentsDropped{};
    std::uint32_t fragmentsHeld{};
    std::uint32_t reassemblyEvictions{};
    std::uint32_t reassemblyTimeouts{};
    std::uint32_t reassemblyAbandoned{};
};

// 512-byte buffer, 2 contexts: small enough that exhaustion and eviction are
// reachable, large enough for multi-fragment datagrams.
using Reasm = FragmentReassembler<std::uint32_t, std::uint32_t, FuzzClock, 2, 512, 2000>;

std::vector<std::byte> pattern(std::size_t  n,
                               std::uint8_t seed = 0) {
    std::vector<std::byte> v(n);
    for(std::size_t i = 0; i < n; ++i) {
        v[i] = static_cast<std::byte>((i * 31U + seed * 7UZ + 3U) & 0xFFU);
    }
    return v;
}

// One fragment of `whole`, as the wire would carry it.
struct Frag {
    std::size_t off;
    std::size_t len;
    bool        more;
};

// The TX side of fragmentation: an IPv4 layer whose sink RETAINS every frame,
// so pool slots stay in use and mid-datagram buffer exhaustion is reachable.
struct TxFixture {
    // PacketPool's defaulted constructor leaves the slot storage uninitialized and this fixture has a
    // constructor: only `{}` zero-fills it.
    // value-initialization is not redundant here
    PacketPool<FuzzTraits>             pool{};
    HostContext<FuzzTraits>            host;
    ArpResolver<FuzzClock, FuzzTraits> arp{host};
    Ipv4Layer<FuzzClock, FuzzTraits>   ipv4{host, arp};

    std::vector<Packet<FuzzTraits>> sent;
    // The frame (counted from 1 since the last reset of `offered`) the driver has no room for; 0: none.
    std::size_t refuseFrame{0};
    std::size_t offered{0};

    explicit TxFixture(std::uint64_t secret = 1) : host{NetFuzz::testKey(secret)} {
        host.mac        = "02:00:00:00:00:01"_mac;
        host.ip         = Ipv4Address{"192.0.2.50"};
        host.subnet     = "255.255.255.0"_subnet_mask;
        host.pool       = &pool;
        host.packetSink = PacketSink<FuzzTraits>::template bind<&TxFixture::onSend>(*this);
    }

    TxFixture(TxFixture const&)            = delete;
    TxFixture& operator=(TxFixture const&) = delete;

    bool onSend(Packet<FuzzTraits>&& frame) {
        if(++offered == refuseFrame) { return false; }
        sent.push_back(std::move(frame));
        return true;
    }
};

// Feed a fragment list in the given order; returns the reassembled datagram.
std::vector<std::byte> feed(Reasm&                        r,
                            std::vector<std::byte> const& whole,
                            std::vector<Frag> const&      order,
                            Tally&                        tally,
                            std::uint32_t                 id = 1) {
    std::vector<std::byte> out;
    for(auto const& f : order) {
        std::vector<std::byte> chunk(whole.begin() + static_cast<long>(f.off),
                                     whole.begin() + static_cast<long>(f.off + f.len));
        auto const             done = r.offer(std::uint32_t{0x0A000001},
                                              id,
                                              17,
                                              f.off,
                                              f.more,
                                              std::span<std::byte>{chunk},
                                              FuzzClock::now(),
                                              tally);
        if(!done.empty()) { out.assign(done.begin(), done.end()); }
    }
    return out;
}

// The Identification the fragments of the next datagram to `to` carry (RFC 791 section 3.1: octets 4 and 5 of the
// header), or nothing when it was not sent in fragments.
std::optional<std::uint16_t> fragmentIdentification(TxFixture&  f,
                                                    Ipv4Address to) {
    constexpr std::size_t        mtuPayload = Ipv4Layer<FuzzClock, FuzzTraits>::mtuPayload;
    std::vector<std::byte> const payload(mtuPayload + 64, std::byte{0x5a});
    f.sent.clear();
    (void)f.ipv4.send(to, IpProto::udp, std::span<std::byte const>{payload}, FuzzClock::now());
    std::optional<std::uint16_t> id;
    for(auto& frame : f.sent) {
        auto const bytes = std::span<std::byte const>{frame.data()};
        bool const more  = (loadBigEndian<std::uint16_t>(bytes, 14 + 6) & 0x2000U) != 0;
        if(bytes.size() >= 14 + 20 && more && !id) {
            id = loadBigEndian<std::uint16_t>(bytes, 14 + 4);
        }
    }
    f.sent.clear();
    return id;
}

// RFC 6864 section 4.3: "Sources emitting non-atomic datagrams MUST NOT repeat IPv4 ID values within one MDL for a
// given source address/destination address/protocol tuple." RFC 7739 section 3 (whose IPv4 notes are the IPv6
// case's origin): a predictable value lets anyone who receives two of them count what we sent to others between
// (the idle scan), and an off-path host forge a fragment into our datagram. It was one counter from zero for
// every destination: 0, 1, 2 on every device.
void testFragmentIdentificationsAreNotACounter() {
    TxFixture         board;
    TxFixture         other{42};
    Ipv4Address const peer{"239.9.9.9"};
    Ipv4Address const elsewhere{"239.9.9.10"};
    auto const        first      = fragmentIdentification(board, peer);
    auto const        otherFirst = fragmentIdentification(other, peer);
    auto const        second     = fragmentIdentification(board, peer);
    auto const        third      = fragmentIdentification(board, elsewhere);
    auto const        fourth     = fragmentIdentification(board, peer);
    check(first && otherFirst && second && third && fourth, "each datagram goes out in fragments");
    if(!first || !otherFirst || !second || !third || !fourth) { return; }
    check(*first != *otherFirst,
          "the first identification depends on the stack's secret, not on how many went before");
    check(*second != *first, "two datagrams to one destination carry different identifications");
    check(*third != static_cast<std::uint16_t>(*second + 1U),
          "and one to another destination does not follow from the last one");
    // Behind a fixed offset per destination their differences are the counts, 1 and then 2; behind a fixed mask
    // their XOR is.
    std::uint16_t const firstCount  = 1;
    std::uint16_t const secondCount = 2;
    check(
      static_cast<std::uint16_t>(*fourth - *second) != 2U
        && static_cast<std::uint16_t>(*second - *first) != 1U
        && (*second ^ *first) != (secondCount ^ firstCount),
      "two identifications one destination receives do not tell how many went elsewhere between");

    // A permutation of a 16-bit counter: no value comes twice in 2^16 datagrams in a row.
    // And neither octet of it is a counter in disguise: from one datagram to the next, the step of each octet
    // (mod 256) takes no value much more often than the 1 in 256 of a random permutation. The bare counter steps
    // its low octet by 1 255 times in 256; one Feistel round over the two halves puts the counter's low octet in
    // the high one, stepping by 1 every time.
    TxFixture                    cycle{7};
    std::vector<bool>            seen(1U << 16, false);
    std::array<std::size_t, 256> highSteps{};
    std::array<std::size_t, 256> lowSteps{};
    std::optional<std::uint16_t> previous;
    std::size_t                  repeats = 0;
    std::size_t                  missing = 0;
    for(std::size_t i = 0; i < seen.size(); ++i) {
        auto const id = fragmentIdentification(cycle, peer);
        if(!id) {
            ++missing;
            continue;
        }
        if(seen[*id]) { ++repeats; }
        seen[*id] = true;
        if(previous) {
            ++highSteps[static_cast<std::uint8_t>((*id >> 8) - (*previous >> 8))];
            ++lowSteps[static_cast<std::uint8_t>(*id - *previous)];
        }
        previous = id;
    }
    check(missing == 0 && repeats == 0,
          "65536 fragmented datagrams in a row carry 65536 different identifications");
    // 1 in 256 of 65535 steps is 256; a random permutation stays well under twice that.
    std::printf("  (the most common steps: %zu and %zu of 65535)\n",
                std::ranges::max(highSteps),
                std::ranges::max(lowSteps));
    check(std::ranges::max(highSteps) < 512 && std::ranges::max(lowSteps) < 512,
          "and neither octet steps like a counter");
}

// ---- IPv6: the Identification of a datagram we fragment -----------------

// The TX side of IPv6 fragmentation: an IPv6 layer with one neighbour, whose sink reads the Identification of
// every fragment it is handed and lets the frame go. RFC 8200 section 4.5: the Fragment header is next header 44,
// here right behind the 40-byte IPv6 header; the Identification is its octets 4 to 7.
struct V6TxFixture {
    // value-initialization is not redundant here (TxFixture)
    PacketPool<FuzzTraits>             pool{};
    HostContext<FuzzTraits>            host;
    NdpResolver<FuzzClock, FuzzTraits> ndp{host};
    Ipv6Layer<FuzzClock, FuzzTraits>   ipv6{host, ndp};
    Ipv6Address const                  peer{"fe80::60"};

    std::vector<std::uint32_t> identifications;   // one per fragment, in the order they left
    std::size_t                refuseFrame{0};    // as TxFixture's
    std::size_t                offered{0};

    explicit V6TxFixture(std::uint64_t secret = 1) : host{NetFuzz::testKey(secret)} {
        host.mac         = "02:00:00:00:00:01"_mac;
        host.v6LinkLocal = Ipv6Address{"fe80::50"};
        host.pool        = &pool;
        host.packetSink  = PacketSink<FuzzTraits>::template bind<&V6TxFixture::onSend>(*this);
        ndp.insert(peer, "02:00:00:00:00:02"_mac, FuzzClock::now());
    }

    V6TxFixture(V6TxFixture const&)            = delete;
    V6TxFixture& operator=(V6TxFixture const&) = delete;

    bool onSend(Packet<FuzzTraits>&& frame) {
        if(++offered == refuseFrame) { return false; }
        auto const bytes = std::span<std::byte const>{frame.data()};
        if(bytes.size() >= 14 + 40 + 8 && loadBigEndian<std::uint16_t>(bytes, 12) == 0x86dd
           && std::to_integer<std::uint8_t>(bytes[14 + 6]) == 44)
        {
            identifications.push_back(loadBigEndian<std::uint32_t>(bytes, 14 + 40 + 4));
        }
        return true;
    }
};

// The Identification of the next datagram the fixture sends its peer: 2000 octets, over the 1500 of the link, so
// it leaves in two fragments. Nothing when it did not, or when its fragments disagree.
std::optional<std::uint32_t> fragmentIdentification(V6TxFixture& f) {
    static std::vector<std::byte> const payload(2000, std::byte{0x5a});
    f.identifications.clear();
    (void)f.ipv6.send(f.peer,
                      static_cast<std::uint8_t>(IpProto::udp),
                      std::span<std::byte const>{payload},
                      FuzzClock::now());
    if(f.identifications.size() < 2
       || std::ranges::adjacent_find(f.identifications, std::ranges::not_equal_to{})
            != f.identifications.end())
    {
        return std::nullopt;
    }
    return f.identifications.front();
}

// The low and the high 16 bits of an IPv6 Identification.
constexpr std::uint16_t lowHalf(std::uint32_t id) { return static_cast<std::uint16_t>(id); }

constexpr std::uint16_t highHalf(std::uint32_t id) { return static_cast<std::uint16_t>(id >> 16); }

// How often the most frequent value of `values` occurs.
std::size_t mostRepeated(std::vector<std::uint16_t> values) {
    std::ranges::sort(values);
    std::size_t most = 0;
    for(auto at = values.begin(); at != values.end();) {
        auto const run = std::ranges::upper_bound(at, values.end(), *at);
        most           = std::max(most, static_cast<std::size_t>(run - at));
        at             = run;
    }
    return most;
}

// RFC 8200 section 4.5: the Identification "must be different than that of any other fragmented packet sent
// recently with the same Source Address and Destination Address". RFC 7739 section 4: behind a stateless
// translator only its low-order 16 bits reach the IPv4 host - RFC 7915 section 5.1.1 (RFC 6145's text): the IPv4
// Identification is "Copied from the low-order 16 bits in the Identification field in the Fragment Header" - and
// such a host's address looks like any other. So the low 16 bits must differ on their own: for 2^16 datagrams in
// a row, wherever the row starts. It was a keyed permutation of all 32 bits, whose low halves repeat within a few
// hundred datagrams (24121 of this row's 65536 were repeats).
void testIpv6IdentificationsKeepTheirLow16BitsDistinct() {
    V6TxFixture f{7};
    // The row starts in the middle of a cycle of 2^16 and runs over the counter's wrap: counts 0xffff8001 up to
    // 0x00008000.
    f.ipv6.fragId = 0xffff'8000U;
    std::vector<bool>                           seen(1U << 16, false);
    std::array<std::array<std::size_t, 256>, 4> octetSteps{};
    std::optional<std::uint32_t>                previous;
    std::size_t                                 repeats = 0;
    std::size_t                                 missing = 0;
    for(std::size_t i = 0; i < seen.size(); ++i) {
        auto const id = fragmentIdentification(f);
        if(!id) {
            ++missing;
            continue;
        }
        if(seen[lowHalf(*id)]) { ++repeats; }
        seen[lowHalf(*id)] = true;
        if(previous) {
            for(std::size_t octet = 0; octet < 4; ++octet) {
                ++octetSteps[octet][static_cast<std::uint8_t>((*id >> (8 * octet))
                                                              - (*previous >> (8 * octet)))];
            }
        }
        previous = id;
    }
    std::printf("  (%zu repeated low halves in 65536)\n", repeats);
    check(missing == 0 && repeats == 0,
          "65536 fragmented IPv6 datagrams in a row: 65536 different low halves");
    // No octet is a counter in disguise, nor a constant: from one datagram to the next each octet's step (mod 256)
    // takes no value much more often than the 1 in 256 of a random one (256 of 65535). A high half that is the
    // cycle, a constant or one value per cycle steps by 0 nearly every time.
    std::size_t mostCommon = 0;
    for(auto const& steps : octetSteps) {
        mostCommon = std::max(mostCommon, std::ranges::max(steps));
    }
    std::printf("  (the most common step of an octet: %zu of 65535)\n", mostCommon);
    check(mostCommon < 512,
          "and no octet of the identification steps like a counter or stands still");
}

// The low halves of datagrams 2^16 apart are equal - the row above one datagram later is a row too - so the high
// half is what keeps the 32 bits apart: no Identification comes twice in 2^32 fragmented datagrams. And it is
// not a function of the cycle that one datagram's high half gives away for the next cycle: between two cycles,
// the high halves of different places change by unrelated amounts.
void testIpv6IdentificationsRepeatOnlyAfter2To32Datagrams() {
    V6TxFixture f{9};
    // One place in the cycle, 65536 cycles.
    constexpr std::uint32_t    place = 0x1234;
    std::vector<std::uint32_t> ids;
    ids.reserve(1U << 16);
    for(std::uint32_t cycle = 0; cycle < (1U << 16); ++cycle) {
        f.ipv6.fragId = ((cycle << 16) | place) - 1U;   // the next datagram is count (cycle, place)
        if(auto const id = fragmentIdentification(f)) { ids.push_back(*id); }
    }
    std::ranges::sort(ids);
    check(ids.size() == (1U << 16) && std::ranges::adjacent_find(ids) == ids.end(),
          "the datagrams 2^16 apart: 65536 different identifications");

    // 256 places, each in cycle 4 and cycle 5: how the high half moves between them. A random function of the
    // place gives one step (XOR or difference) to two places now and then; a high half that is the cycle behind a
    // keyed mask or offset per place gives all 256 the same.
    std::vector<std::uint16_t> xorSteps;
    std::vector<std::uint16_t> differences;
    for(std::uint32_t at = 0; at < 256; ++at) {
        f.ipv6.fragId     = ((4U << 16) | (at * 251U)) - 1U;
        auto const before = fragmentIdentification(f);
        f.ipv6.fragId     = ((5U << 16) | (at * 251U)) - 1U;
        auto const after  = fragmentIdentification(f);
        if(!before || !after) { continue; }
        xorSteps.push_back(static_cast<std::uint16_t>(highHalf(*after) ^ highHalf(*before)));
        differences.push_back(static_cast<std::uint16_t>(highHalf(*after) - highHalf(*before)));
    }
    check(xorSteps.size() == 256 && mostRepeated(xorSteps) < 8 && mostRepeated(differences) < 8,
          "and the high halves of one cycle do not tell those of the next");
}

// Keyed in both halves: two stacks with different secrets give unrelated sequences for the same counts, in the low
// half (all a translated host sees) and in the high half. A half without the key is the same function of the count
// on every device - as predictable as the count.
void testIpv6IdentificationsDependOnTheKeyInBothHalves() {
    V6TxFixture a{11};
    V6TxFixture b{12};
    std::size_t sameLow  = 0;
    std::size_t sameHigh = 0;
    std::size_t zeroHigh = 0;
    std::size_t missing  = 0;
    for(int i = 0; i < 256; ++i) {
        auto const first  = fragmentIdentification(a);
        auto const second = fragmentIdentification(b);
        if(!first || !second) {
            ++missing;
            continue;
        }
        sameLow += lowHalf(*first) == lowHalf(*second) ? 1U : 0U;
        sameHigh += highHalf(*first) == highHalf(*second) ? 1U : 0U;
        zeroHigh += highHalf(*first) == 0 ? 1U : 0U;
    }
    check(missing == 0, "256 datagrams from each of two stacks go out in fragments");
    check(sameLow < 8, "two secrets: unrelated low halves for the same counts");
    check(sameHigh < 8, "and unrelated high halves");
    check(zeroHigh < 8, "the high half is no constant zero");
}

// The low half is the IPv4 layer's permutation under a tag of its own: with one secret in both layers, the IPv4
// Identifications a host receives from us tell nothing of the low halves of our IPv6 ones.
void testIpv6LowHalvesAreNotTheIpv4Identifications() {
    TxFixture         v4{13};
    V6TxFixture       v6{13};
    Ipv4Address const peer{"239.9.9.9"};
    std::size_t       same    = 0;
    std::size_t       missing = 0;
    for(int i = 0; i < 256; ++i) {
        auto const ipv4 = fragmentIdentification(v4, peer);
        auto const ipv6 = fragmentIdentification(v6);
        if(!ipv4 || !ipv6) {
            ++missing;
            continue;
        }
        same += *ipv4 == lowHalf(*ipv6) ? 1U : 0U;
    }
    check(missing == 0 && same < 8,
          "the n-th IPv4 identification is not the n-th IPv6 one's low half");
}

// What a datagram sent in fragments became (Dispatch): as far as its worst fragment. A refused fragment in the
// middle makes the datagram refused even though the ones around it left - it can never be put together - and one
// whose fragments all wait for the neighbour's address is parked, as good as sent. Before, a bool: false for both.
void testADatagramInFragmentsIsAsFarAsItsWorstFragment() {
    std::printf("what a datagram in fragments became\n");
    // Two fragments over the 1500 of the link.
    std::vector<std::byte> const payload(2000, std::byte{0x5a});
    {
        TxFixture         f;
        Ipv4Address const group{
          "239.9.9.9"};   // no ARP: every fragment goes straight to the driver
        check(
          f.ipv4.send(group, IpProto::udp, std::span<std::byte const>{payload}, FuzzClock::now())
            == Dispatch::sent,
          "IPv4: both fragments taken - sent");
        for(std::size_t refused = 1; refused <= 2; ++refused) {
            f.sent.clear();
            f.offered     = 0;
            f.refuseFrame = refused;
            check(f.ipv4.send(group,
                              IpProto::udp,
                              std::span<std::byte const>{payload},
                              FuzzClock::now())
                      == Dispatch::refused
                    && f.offered == 2,
                  refused == 1
                    ? "IPv4: the first fragment refused - refused, the second still offered"
                    : "IPv4: the last fragment refused - refused");
        }
        f.refuseFrame = 0;
        f.sent.clear();
        Ipv4Address const unresolved{"192.0.2.60"};   // on the link, never asked about before
        check(f.ipv4.send(unresolved,
                          IpProto::udp,
                          std::span<std::byte const>{payload},
                          FuzzClock::now())
                  == Dispatch::parked
                && f.arp.pendingFor(unresolved),
              "IPv4: both fragments waiting for the neighbour - parked");
    }
    {
        V6TxFixture f;
        check(f.ipv6.send(f.peer, 17, std::span<std::byte const>{payload}, FuzzClock::now())
                == Dispatch::sent,
              "IPv6: both fragments taken - sent");
        for(std::size_t refused = 1; refused <= 2; ++refused) {
            f.offered     = 0;
            f.refuseFrame = refused;
            check(f.ipv6.send(f.peer, 17, std::span<std::byte const>{payload}, FuzzClock::now())
                      == Dispatch::refused
                    && f.offered == 2,
                  refused == 1
                    ? "IPv6: the first fragment refused - refused, the second still offered"
                    : "IPv6: the last fragment refused - refused");
        }
        f.refuseFrame = 0;
        Ipv6Address const unresolved{"fe80::61"};
        check(f.ipv6.send(unresolved, 17, std::span<std::byte const>{payload}, FuzzClock::now())
                  == Dispatch::parked
                && f.ndp.pendingFor(unresolved),
              "IPv6: both fragments waiting for the neighbour - parked");
    }
}

}   // namespace

int main() {
    FuzzClock::reset();

    // ---- the case the radio actually produces ----------------------------
    // Two fragments, tail first. This is the exact shape that scored 0/10 on
    // hardware before the fix.
    {
        Reasm      r{};
        Tally      tally{};
        auto const whole = pattern(360, 1);
        auto const got   = feed(r,
                                whole,
                                {
                                  {200, 160, false},
                                  {  0, 200,  true}
        },
                                tally);
        check(got == whole, "tail-first pair reassembles (the radio's case)");
        check(tally.fragmentsDropped == 0, "and nothing is counted as dropped");
    }

    // In-order still works - the wired path must not regress.
    {
        Reasm      r{};
        Tally      tally{};
        auto const whole = pattern(360, 2);
        auto const got   = feed(r,
                                whole,
                                {
                                  {  0, 200,  true},
                                  {200, 160, false}
        },
                                tally);
        check(got == whole, "in-order pair still reassembles");
        check(tally.fragmentsDropped == 0, "and nothing is dropped");
    }

    // ---- every permutation of three fragments ----------------------------
    {
        std::vector<Frag> const frags{
          {  0, 80,  true},
          { 80, 80,  true},
          {160, 40, false}
        };
        auto const       whole = pattern(200, 3);
        std::vector<int> idx{0, 1, 2};
        int              ok = 0;
        int              n  = 0;
        std::ranges::sort(idx);
        do {
            Reasm             r{};
            Tally             tally{};
            std::vector<Frag> order;
            order.reserve(idx.size());
            for(int const i : idx) { order.push_back(frags[static_cast<std::size_t>(i)]); }
            if(feed(r, whole, order, tally) == whole && tally.fragmentsDropped == 0) { ++ok; }
            ++n;
        } while(std::ranges::next_permutation(idx).found);
        check(n == 6, "six permutations of three fragments were tried");
        check(ok == 6, "all six arrival orders reassemble identically");
    }

    // ---- retransmission is tolerated, overlap is not ---------------------
    {
        Reasm      r{};
        Tally      tally{};
        auto const whole = pattern(240, 4);
        auto const got   = feed(r,
                                whole,
                                {
                                  {  0, 120,  true},
                                  {  0, 120,  true},
                                  {120, 120, false}
        },
                                tally);
        check(got == whole, "an exact duplicate fragment is ignored, not fatal");
        check(tally.fragmentsDropped == 0, "and does not count as a drop");
    }
    {
        // A partial overlap - the shape fragmentation attacks rely on.
        Reasm      r{};
        Tally      tally{};
        auto const whole = pattern(240, 5);
        auto const got   = feed(r,
                                whole,
                                {
                                  { 0, 120,  true},
                                  {64, 176, false}
        },
                                tally);
        check(got.empty(), "a partially overlapping fragment discards the datagram (RFC 5722)");
        check(tally.fragmentsDropped == 1, "and is counted");
    }

    // ---- bounds and forgery ---------------------------------------------
    {
        Reasm                  r{};
        Tally                  tally{};
        std::vector<std::byte> chunk(64);
        // Ends past the buffer.
        auto done
          = r.offer(1U, 7U, 17, 500, false, std::span<std::byte>{chunk}, FuzzClock::now(), tally);
        check(done.empty() && tally.fragmentsDropped == 1,
              "a fragment ending past the buffer is refused");

        // Not on an 8-byte granule.
        done = r.offer(1U, 8U, 17, 4, false, std::span<std::byte>{chunk}, FuzzClock::now(), tally);
        check(done.empty() && tally.fragmentsDropped == 2,
              "a fragment off the 8-byte granule is refused");

        // Empty and non-final: carries nothing, cannot advance anything.
        std::vector<std::byte> none;
        done = r.offer(1U, 9U, 17, 0, true, std::span<std::byte>{none}, FuzzClock::now(), tally);
        check(done.empty() && tally.fragmentsDropped == 3,
              "an empty non-final fragment is refused");
    }
    {
        // Two different "last fragments" cannot both be right.
        Reasm      r{};
        Tally      tally{};
        auto const whole = pattern(240, 6);
        auto const got   = feed(r,
                                whole,
                                {
                                  {  0, 120, false},
                                  {120, 120, false}
        },
                                tally);
        check(got.size() == 120, "the first final fragment completes a 120-byte datagram");
        check(tally.fragmentsDropped == 0, "cleanly");

        // ... and while a datagram is still IN FLIGHT, a fragment reaching past
        // the total its final fragment already established is refused. (Once a
        // datagram completes its context is released, so a later fragment with
        // the same id legitimately starts a new one - ids do get reused.)
        Reasm      r2{};
        Tally      d2{};
        auto const w2 = pattern(240, 7);
        // Tail first: fixes total at 200, still missing 0..119.
        auto const g2 = feed(r2,
                             w2,
                             {
                               {120, 80, false},
                               {160, 80, false}
        },
                             d2);
        check(g2.empty(), "a fragment reaching past an established total is refused");
        check(d2.fragmentsDropped == 1, "and is counted as a drop");
    }

    // ---- several datagrams at once, interleaved and reordered ------------
    {
        Reasm                  r{};
        Tally                  tally{};
        auto const             a = pattern(200, 8);
        auto const             b = pattern(200, 9);
        std::vector<std::byte> gotA;
        std::vector<std::byte> gotB;

        auto const offer = [&](std::vector<std::byte> const& src,
                               std::uint32_t                 id,
                               std::size_t                   off,
                               std::size_t                   len,
                               bool                          more,
                               std::vector<std::byte>&       sink) {
            std::vector<std::byte> chunk(src.begin() + static_cast<long>(off),
                                         src.begin() + static_cast<long>(off + len));
            auto const             done = r.offer(0x0A000001U,
                                                  id,
                                                  17,
                                                  off,
                                                  more,
                                                  std::span<std::byte>{chunk},
                                                  FuzzClock::now(),
                                                  tally);
            if(!done.empty()) { sink.assign(done.begin(), done.end()); }
        };

        // Interleaved AND each one reordered internally.
        offer(a, 100, 120, 80, false, gotA);
        offer(b, 200, 120, 80, false, gotB);
        offer(b, 200, 0, 120, true, gotB);
        offer(a, 100, 0, 120, true, gotA);

        check(gotA == a, "two interleaved datagrams reassemble (first)");
        check(gotB == b, "two interleaved datagrams reassemble (second)");
        check(tally.fragmentsDropped == 0, "with no drops");
    }

    // ---- the TX side: a datagram that cannot be finished is abandoned ----
    // A datagram missing one fragment can never reassemble at the peer, so
    // once a fragment fails to build the tail must not be emitted - it is
    // pure TX waste. The v6 loop has always abandoned; v4 is pinned to the
    // same semantics here.
    {
        TxFixture             f;
        constexpr std::size_t mtuPayload = Ipv4Layer<FuzzClock, FuzzTraits>::mtuPayload;
        // Three fragments; a multicast destination keeps ARP out of the way.
        std::vector<std::byte> payload(mtuPayload * 2 + 64, std::byte{0x5a});
        Ipv4Address const      group{"239.9.9.9"};

        bool const whole
          = f.ipv4.send(group, IpProto::udp, std::span<std::byte const>{payload}, FuzzClock::now())
         == Dispatch::sent;
        check(whole, "with buffers available the whole datagram is sent");
        check(f.sent.size() == 3, "as three fragments");
        f.sent.clear();   // the retained slots go back to the pool

        // Exactly one frame-sized buffer left: fragment one takes it (and the
        // retaining sink keeps it), fragment two cannot be built.
        std::vector<Packet<FuzzTraits>> hoard;
        while(f.pool.availableFor(FuzzTraits::ethMtu) > 1) {
            hoard.push_back(f.pool.allocate(FuzzTraits::ethMtu));
        }
        bool const aborted
          = f.ipv4.send(group, IpProto::udp, std::span<std::byte const>{payload}, FuzzClock::now())
         == Dispatch::refused;
        check(aborted, "a datagram whose second fragment has no buffer reports failure");
        check(f.sent.size() == 1, "and no tail fragment follows the abandoned one");

        // The abandon leaves the layer healthy: with buffers back, the next
        // datagram goes out whole.
        hoard.clear();
        f.sent.clear();
        bool const again
          = f.ipv4.send(group, IpProto::udp, std::span<std::byte const>{payload}, FuzzClock::now())
         == Dispatch::sent;
        check(again && f.sent.size() == 3, "a later datagram is unaffected");
    }

    // ---- what became of each fragment: held, dropped, or the one that completes ----
    {
        // Every fragment offered ends in exactly one of: held (taken into a datagram still being put together),
        // dropped (refused), or it completes its datagram and counts in neither.
        Reasm                  r{};
        Tally                  tally{};
        auto const             whole = pattern(240, 11);
        std::vector<std::byte> head(whole.begin(), whole.begin() + 120);
        std::vector<std::byte> tail(whole.begin() + 120, whole.end());
        auto const             offer
          = [&](std::uint32_t id, std::size_t off, bool more, std::vector<std::byte>& piece) {
                return r.offer(0x0A000001U,
                               id,
                               17,
                               off,
                               more,
                               std::span<std::byte>{piece},
                               FuzzClock::now(),
                               tally);
            };

        check(offer(1, 0, true, head).empty() && tally.fragmentsHeld == 1
                && tally.fragmentsDropped == 0,
              "a first fragment is held");
        check(offer(1, 0, true, head).empty() && tally.fragmentsHeld == 2
                && tally.fragmentsDropped == 0,
              "the same fragment again is held again, not dropped");
        auto const done = offer(1, 120, false, tail);
        check(done.size() == 240 && tally.fragmentsHeld == 2 && tally.fragmentsDropped == 0,
              "the fragment that completes the datagram counts as neither");
        check(tally.reassemblyEvictions == 0, "and nothing was evicted");
    }
    {
        // Two contexts. Two datagrams in flight, then a third: the oldest is given up for it. That is one eviction
        // - and the fragment that caused it is HELD, not dropped: it opened the context it took.
        Reasm                  r{};
        Tally                  tally{};
        auto const             whole = pattern(240, 12);
        std::vector<std::byte> head(whole.begin(), whole.begin() + 120);
        std::vector<std::byte> tail(whole.begin() + 120, whole.end());
        auto const             offer
          = [&](std::uint32_t id, std::size_t off, bool more, std::vector<std::byte>& piece) {
                return r.offer(0x0A000001U,
                               id,
                               17,
                               off,
                               more,
                               std::span<std::byte>{piece},
                               FuzzClock::now(),
                               tally);
            };

        (void)offer(1, 0, true, head);
        FuzzClock::advance(std::chrono::milliseconds{10});
        (void)offer(2, 0, true, head);
        check(tally.fragmentsHeld == 2 && tally.reassemblyEvictions == 0,
              "two datagrams in flight, both held");

        FuzzClock::advance(std::chrono::milliseconds{10});
        check(offer(3, 0, true, head).empty(), "a third datagram's first fragment is taken");
        check(tally.reassemblyEvictions == 1, "at the price of one eviction");
        check(tally.fragmentsHeld == 3 && tally.fragmentsDropped == 0,
              "and that fragment is held, not dropped: one outcome for one fragment");

        // The evicted datagram was the oldest, number 1: its tail finds nothing to complete. Number 2 and 3 do.
        check(offer(2, 120, false, tail).size() == 240, "the second datagram still completes");
        check(offer(3, 120, false, tail).size() == 240, "and so does the third");
        check(
          offer(1, 120, false, tail).empty() && tally.fragmentsHeld == 4,
          "the evicted one's tail completes nothing: it is held as the start of a new datagram");
        check(tally.reassemblyEvictions == 1 && tally.fragmentsDropped == 0,
              "with no further eviction or drop");
    }
    {
        // A context that ran out of time is not an eviction: nothing live was given up.
        Reasm                  r{};
        Tally                  tally{};
        auto const             whole = pattern(240, 13);
        std::vector<std::byte> head(whole.begin(), whole.begin() + 120);
        (void)r.offer(1U, 1U, 17, 0, true, std::span<std::byte>{head}, FuzzClock::now(), tally);
        (void)r.offer(1U, 2U, 17, 0, true, std::span<std::byte>{head}, FuzzClock::now(), tally);
        FuzzClock::advance(std::chrono::milliseconds{2500});
        (void)r.offer(1U, 3U, 17, 0, true, std::span<std::byte>{head}, FuzzClock::now(), tally);
        check(tally.reassemblyEvictions == 0 && tally.fragmentsHeld == 3,
              "a fragment that takes an expired context evicts nothing");
        check(tally.reassemblyTimeouts == 1 && tally.reassemblyAbandoned == 0,
              "the datagram whose time ran out is counted as that, when its context is taken");
    }
    {
        // A fragment that contradicts what is held gives the whole datagram up, and what was held goes with it:
        // one that reaches past the known end, one that overlaps a part of what is there, a second "last" one.
        Reasm                  r{};
        Tally                  tally{};
        auto const             whole = pattern(240, 14);
        std::vector<std::byte> head(whole.begin(), whole.begin() + 120);
        std::vector<std::byte> tail(whole.begin() + 120, whole.end());
        std::vector<std::byte> more(64);
        auto const             offer
          = [&](std::uint32_t id, std::size_t off, bool further, std::vector<std::byte>& piece) {
                return r.offer(1U,
                               id,
                               17,
                               off,
                               further,
                               std::span<std::byte>{piece},
                               FuzzClock::now(),
                               tally);
            };
        (void)offer(7, 120, false, tail);   // the last fragment: the datagram ends at 240
        (void)offer(7, 240, true, more);
        check(tally.reassemblyAbandoned == 1 && tally.fragmentsDropped == 1,
              "a fragment past the known end: the datagram is given up, and counted");
        (void)offer(8, 0, true, head);    // [0, 120)
        (void)offer(8, 64, true, head);   // [64, 184): a part of it is held
        check(tally.reassemblyAbandoned == 2 && tally.fragmentsDropped == 2,
              "a fragment that overlaps a part of what is held: the same");
        (void)offer(9, 120, false, tail);   // ends at 240
        (void)offer(9, 0, false, head);     // and another last fragment, ending at 120
        check(tally.reassemblyAbandoned == 3 && tally.fragmentsDropped == 3,
              "a second last fragment that ends elsewhere: the same");
        check(tally.reassemblyTimeouts == 0 && tally.reassemblyEvictions == 0,
              "and none of them is a timeout or an eviction");
    }

    // ---- timeout still reclaims a stalled context ------------------------
    {
        Reasm                  r{};
        Tally                  tally{};
        auto const             whole = pattern(200, 10);
        std::vector<std::byte> head(whole.begin(), whole.begin() + 120);
        auto                   done = r.offer(0x0A000001U,
                                              42U,
                                              17,
                                              0,
                                              true,
                                              std::span<std::byte>{head},
                                              FuzzClock::now(),
                                              tally);
        check(done.empty(), "a lone head fragment is held");

        FuzzClock::advance(std::chrono::milliseconds{2500});

        // The tail arrives after the context expired: it must not complete a
        // datagram whose head has been reclaimed.
        std::vector<std::byte> tail(whole.begin() + 120, whole.end());
        done = r.offer(0x0A000001U,
                       42U,
                       17,
                       120,
                       false,
                       std::span<std::byte>{tail},
                       FuzzClock::now(),
                       tally);
        check(done.empty(), "the tail cannot complete a timed-out datagram");
    }

    testFragmentIdentificationsAreNotACounter();
    testADatagramInFragmentsIsAsFarAsItsWorstFragment();
    testIpv6IdentificationsKeepTheirLow16BitsDistinct();
    testIpv6IdentificationsRepeatOnlyAfter2To32Datagrams();
    testIpv6IdentificationsDependOnTheKeyInBothHalves();
    testIpv6LowHalvesAreNotTheIpv4Identifications();

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

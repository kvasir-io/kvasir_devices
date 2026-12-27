// The shared half of ARP and Neighbor Discovery: the cache, the parking area
// for frames waiting on a resolution, and the retry budget.
//
// It had no test at all, and it is the one piece of the stack where a *policy*
// decision - which announcements are allowed to change the cache - is the
// whole security story. Get it wrong in the permissive direction and any host
// on the link redirects every frame we send to a peer by sending one packet.
// Get it wrong in the restrictive direction and a peer that legitimately moves
// becomes permanently unreachable. Neither failure produces a crash, a log
// line, or a counter that anyone looks at; the device simply talks to the
// wrong machine, or to nobody.
//
// The other half is resource discipline. Parked frames hold pool packets, the
// pool is small and shared with everything else, and the comment on the
// give-up path in `service()` warns that clearing the `used` flag without
// handing the packet back "is a slow leak of the very resource the queue
// depends on". That is asserted here rather than trusted.
//
// The cache is driven directly rather than through ARP or NDP frames: this is
// where the logic lives, both protocols share it, and a test that went through
// one of them would leave the other's path unexercised while looking like it
// covered both.
#include "HostEnvironment.hpp"
#include "kvasir/Net/NeighborCache.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <string_view>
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
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

// Small enough that eviction and exhaustion are reachable in a few lines, which
// is the whole reason those paths are worth a test.
struct TestPolicy {
    static constexpr std::size_t               cacheEntries  = 4;
    static constexpr std::size_t               pendingFrames = 3;
    static constexpr std::chrono::milliseconds entryTtl{10'000};
    static constexpr std::chrono::milliseconds retryInterval{1'000};
    static constexpr std::uint8_t              maxRetries = 3;
    // Without unreachability detection: test_neighbor_reachability.cpp has the cache with it.
    static constexpr bool                      reachability = false;
    static constexpr std::chrono::milliseconds reachableTime{30'000};
    static constexpr std::chrono::milliseconds delayFirstProbe{5'000};
    static constexpr std::uint8_t              maxProbes = 3;
};

// The derived-class hook the cache calls to ask "who has this address?".
// Recording the questions is how a test tells a solicitation apart from
// silence.
struct TestResolver : NeighborCache<Ipv4Address, FuzzClock, FuzzTraits, TestPolicy> {
    using Base = NeighborCache<Ipv4Address, FuzzClock, FuzzTraits, TestPolicy>;
    using Base::Base;

    std::vector<Ipv4Address> solicited;

    bool solicitNeighbor(Ipv4Address address) {
        solicited.push_back(address);
        return true;
    }
};

// A host context with a pool and a sink, which is all the cache touches.
struct Fixture {
    // PacketPool's defaulted constructor leaves the slot storage uninitialized and this fixture has a
    // constructor: only `{}` zero-fills it.
    // value-initialization is not redundant here
    PacketPool<FuzzTraits>  pool{};
    HostContext<FuzzTraits> host{NetFuzz::testKey()};
    TestResolver            cache{host};

    std::vector<std::vector<std::byte>> sent;
    // A driver without room: it takes no frame (and so does not take the packet either).
    bool refuse{false};

    Fixture() {
        FuzzClock::reset();
        host.mac        = "02:00:00:00:00:01"_mac;
        host.ip         = Ipv4Address{"192.0.2.50"};
        host.pool       = &pool;
        host.packetSink = PacketSink<FuzzTraits>::template bind<&Fixture::onSend>(*this);
    }

    Fixture(Fixture const&)            = delete;
    Fixture& operator=(Fixture const&) = delete;

    bool onSend(Packet<FuzzTraits>&& frame) {
        if(refuse) { return false; }
        auto const bytes = frame.data();
        sent.emplace_back(bytes.begin(), bytes.end());
        return true;
    }

    // A minimal Ethernet frame whose first six bytes are the destination-MAC
    // placeholder the cache fills in.
    [[nodiscard]] std::vector<std::byte> frame(std::byte tag = std::byte{0xaa}) const {
        std::vector<std::byte> out(64, tag);
        return out;
    }

    [[nodiscard]] MacAddress destinationOf(std::size_t index) const {
        MacAddress mac{};
        std::copy_n(sent[index].begin(), 6, mac.octets.begin());
        return mac;
    }

    static FuzzClock::time_point at(std::uint32_t milliseconds) {
        return FuzzClock::time_point{std::chrono::milliseconds{milliseconds}};
    }

    static FuzzClock::time_point at(std::chrono::milliseconds when) {
        return FuzzClock::time_point{when};
    }
};

Ipv4Address const peerA{"192.0.2.10"};
Ipv4Address const peerB{"192.0.2.11"};
MacAddress const  macA = "aa:aa:aa:aa:aa:aa"_mac;
// A station's own address is an individual one (the first octet's low bit clear): learn takes no group address.
MacAddress const macB = "ba:bb:bb:bb:bb:bb"_mac;

// ---------------------------------------------------------------------------

void testLookupAndInsert() {
    Fixture f;
    check(!f.cache.lookup(peerA).has_value(), "an unknown address does not resolve");

    f.cache.insert(peerA, macA, Fixture::at(0));
    auto const found = f.cache.lookup(peerA);
    check(found.has_value() && *found == macA, "an inserted address resolves to its MAC");

    // Re-inserting must update in place rather than consume a second slot,
    // or a peer that answers often evicts everything else.
    f.cache.insert(peerA, macB, Fixture::at(1));
    auto const updated = f.cache.lookup(peerA);
    check(updated.has_value() && *updated == macB, "re-inserting updates the same entry");

    std::size_t used = 0;
    for(auto const& entry : f.cache.cache) {
        if(entry.valid) { ++used; }
    }
    checkEqual(static_cast<long>(used), 1, "and does not consume a second slot");
}

void testExpiry() {
    Fixture f;
    f.cache.insert(peerA, macA, Fixture::at(0));

    f.cache.service(Fixture::at(TestPolicy::entryTtl - std::chrono::milliseconds{1}));
    check(f.cache.lookup(peerA).has_value(), "an entry survives until its TTL");

    f.cache.service(Fixture::at(TestPolicy::entryTtl));
    check(!f.cache.lookup(peerA).has_value(), "and is invalidated at it");
}

void testEvictionPrefersTheEntryClosestToExpiry() {
    Fixture f;
    // Four slots, inserted at increasing times, so the first is the one
    // nearest to expiring.
    f.cache.insert(Ipv4Address{"192.0.2.1"}, macA, Fixture::at(0));
    f.cache.insert(Ipv4Address{"192.0.2.2"}, macA, Fixture::at(10));
    f.cache.insert(Ipv4Address{"192.0.2.3"}, macA, Fixture::at(20));
    f.cache.insert(Ipv4Address{"192.0.2.4"}, macA, Fixture::at(30));

    f.cache.insert(Ipv4Address{"192.0.2.5"}, macB, Fixture::at(40));

    check(!f.cache.lookup(Ipv4Address{"192.0.2.1"}).has_value(),
          "a full cache evicts the entry closest to expiry");
    check(f.cache.lookup(Ipv4Address{"192.0.2.4"}).has_value(), "and keeps the freshest one");
    check(f.cache.lookup(Ipv4Address{"192.0.2.5"}).has_value(), "the new entry is present");
}

// ---------------------------------------------------------------------------
// The policy that matters
// ---------------------------------------------------------------------------

void testUnsolicitedAnnouncementCannotCreateAnEntry() {
    Fixture f;
    // Nothing is parked on this address, so nothing invited this answer.
    f.cache.learn(peerA, macA, Fixture::at(0), /*mayCreate=*/false);
    check(!f.cache.lookup(peerA).has_value(),
          "an uninvited announcement does not create a cache entry");
    checkEqual(f.host.stats.neighborUnsolicitedIgnored, 1, "and is counted");

    // RFC 4861 section 7.2.5 - the reason this rule exists. Without it a
    // handful of forged announcements evict every real neighbour.
    for(int i = 0; i < 20; ++i) {
        std::array<std::byte, 4> const octets{std::byte{203},
                                              std::byte{0},
                                              std::byte{113},
                                              static_cast<std::byte>(i)};
        f.cache.learn(Ipv4Address{std::span<std::byte const, 4>{octets}},
                      macB,
                      Fixture::at(1),
                      false);
    }
    std::size_t used = 0;
    for(auto const& entry : f.cache.cache) {
        if(entry.valid) { ++used; }
    }
    checkEqual(static_cast<long>(used), 0, "a flood of them fills no slots at all");
}

void testUnsolicitedAnnouncementCannotMoveAKnownNeighbour() {
    Fixture f;
    f.cache.insert(peerA, macA, Fixture::at(0));

    // This single packet is the entire ARP/NDP spoofing attack: a different
    // hardware address for a peer we already know, arriving unbidden.
    f.cache.learn(peerA, macB, Fixture::at(1), /*mayCreate=*/false);

    auto const held = f.cache.lookup(peerA);
    check(held.has_value() && *held == macA,
          "an uninvited announcement cannot repoint a known neighbour");
    checkEqual(f.host.stats.neighborUnsolicitedIgnored, 1, "and is counted");
}

void testUnsolicitedRefreshOfTheSameMacIsAccepted() {
    Fixture f;
    f.cache.insert(peerA, macA, Fixture::at(0));

    // Agreeing with what we already believe requires no trust, so it is
    // allowed to extend the entry - otherwise a quiet neighbour that keeps
    // announcing itself would still expire and force a solicitation.
    f.cache.learn(peerA, macA, Fixture::at(5'000), /*mayCreate=*/false);
    f.cache.service(Fixture::at(TestPolicy::entryTtl + std::chrono::milliseconds{1}));

    check(f.cache.lookup(peerA).has_value(),
          "an announcement that agrees with the cache extends the entry");
    checkEqual(f.host.stats.neighborUnsolicitedIgnored, 0, "and is not counted as ignored");
}

void testASolicitedAnswerIsAccepted() {
    Fixture        f;
    auto           frame = f.frame();
    Dispatch const sent  = f.cache.sendResolved(peerA, frame, Fixture::at(0));
    check(sent == Dispatch::parked,
          "an unresolved next hop parks the frame rather than sending it");
    checkEqual(static_cast<long>(f.cache.solicited.size()), 1, "and asks who has it");

    // A frame parked on this address is the evidence that we asked. The same
    // answer that was refused above is accepted here.
    f.cache.learn(peerA, macA, Fixture::at(10), /*mayCreate=*/false);
    auto const found = f.cache.lookup(peerA);
    check(found.has_value() && *found == macA, "the answer to our own question is accepted");
    checkEqual(static_cast<long>(f.sent.size()), 1, "and the parked frame goes out");
    check(f.destinationOf(0) == macA, "with the resolved MAC written into it");
}

// ---------------------------------------------------------------------------
// Parking, retries and the pool
// ---------------------------------------------------------------------------

void testParkedFramesFlushInOrder() {
    Fixture f;
    for(int i = 0; i < 2; ++i) {
        auto frame = f.frame(static_cast<std::byte>(0x10 + i));
        (void)f.cache.sendResolved(peerA, frame, Fixture::at(0));
    }
    checkEqual(static_cast<long>(f.sent.size()), 0, "nothing goes out while unresolved");

    f.cache.insert(peerA, macA, Fixture::at(1));
    f.cache.service(Fixture::at(2));
    checkEqual(static_cast<long>(f.sent.size()), 2, "every parked frame goes out on resolution");
    check(f.sent[0][6] == std::byte{0x10} && f.sent[1][6] == std::byte{0x11},
          "in the order they were parked");
}

// The parking area's places are no queue: a place freed by one neighbour's answer takes the next frame parked, and the
// newer frame then sits ahead of an older one for another neighbour. Released in the order of their places, the newer
// went out first - two SYN-ACKs of one handshake, parked one, two and three seconds apart behind lost ARP answers,
// left with their timestamps going back (fuzz_sim's syn_acks_released_newest_first; RFC 7323 section
// 5.4, PAWS at the peer drops the older as an old duplicate). Linux queues behind an unresolved neighbour in order and
// sends in order: v6.12 net/core/neighbour.c, __neigh_event_send (__skb_queue_tail onto arp_queue) and
// __neigh_update (__skb_dequeue from its head until it is empty).
void testParkedFramesLeaveInTheOrderTheyWereParked() {
    for(bool const byService : {false, true}) {
        Fixture    f;
        auto const via
          = std::string{byService ? " (resolved, then service)" : " (its answer learned)"};
        auto other = f.frame(std::byte{0xb0});
        (void)f.cache.sendResolved(peerB, other, Fixture::at(0));   // the first place
        auto older = f.frame(std::byte{0x10});
        (void)f.cache.sendResolved(peerA, older, Fixture::at(100));   // the second
        f.cache.learn(peerB, macB, Fixture::at(200));                 // the first place free again
        auto newer = f.frame(std::byte{0x11});
        (void)f.cache.sendResolved(peerA, newer, Fixture::at(300));   // into it
        checkEqual(static_cast<long>(f.sent.size()),
                   1,
                   "precondition: only peerB's frame left" + via);
        if(byService) {
            f.cache.insert(peerA, macA, Fixture::at(400));
            f.cache.service(Fixture::at(401));
        } else {
            f.cache.learn(peerA, macA, Fixture::at(400));
        }
        checkEqual(static_cast<long>(f.sent.size()), 3, "both frames for peerA leave" + via);
        check(f.sent.size() == 3 && f.sent[1][6] == std::byte{0x10}
                && f.sent[2][6] == std::byte{0x11},
              "the older first, though the newer sat in the earlier place" + via);
    }
}

// The parking order is counted modulo 2^16 (Pending::order) and compared as a distance: after 65 535 frames parked
// the next one's number is 0, and it is still the newer one. Compared as plain numbers, the frame numbered 0 left
// ahead of the one numbered 65 535 parked before it - the bug above, once every 65 536 frames parked.
void testTheParkingOrderWrapsAround() {
    Fixture f;
    // 65 534 frames parked and dropped again: the next three take the numbers 65 534, 65 535 and 0.
    for(std::uint32_t i = 0; i < 0xfffeU; ++i) {
        auto any = f.frame(std::byte{0xcc});
        (void)f.cache.sendResolved(peerB, any, Fixture::at(0));
        f.cache.clear();
    }
    auto other = f.frame(std::byte{0xb0});
    (void)f.cache.sendResolved(peerB, other, Fixture::at(0));   // 65 534, the first place
    auto older = f.frame(std::byte{0x10});
    (void)f.cache.sendResolved(peerA, older, Fixture::at(100));   // 65 535, the second
    f.cache.learn(peerB, macB, Fixture::at(200));                 // the first place free again
    auto newer = f.frame(std::byte{0x11});
    (void)f.cache.sendResolved(peerA, newer, Fixture::at(300));   // 0, into it
    f.cache.learn(peerA, macA, Fixture::at(400));
    check(f.sent.size() == 3 && f.sent[1][6] == std::byte{0x10} && f.sent[2][6] == std::byte{0x11},
          "the frame numbered 65 535 before the one numbered 0 parked after it");
}

// What waits is read for its source - and dropped when that is no address of ours any more - only as an IP frame of
// the cache's own family (EtherType 0x86dd here, RFC 8200 section 3): a frame of another kind leaves with the answer.
struct TestResolver6 : NeighborCache<Ipv6Address, FuzzClock, FuzzTraits, TestPolicy> {
    using Base = NeighborCache<Ipv6Address, FuzzClock, FuzzTraits, TestPolicy>;
    using Base::Base;

    bool solicitNeighbor(Ipv6Address /* address */) { return true; }
};

void testOnlyAnIpFrameOfTheFamilyIsReadForItsSource() {
    Fixture           f;
    TestResolver6     cache{f.host};
    Ipv6Address const neighbour{"fe80::10"};
    auto              frame = f.frame();
    (void)cache.sendResolved(neighbour, frame, Fixture::at(0));
    cache.insert(neighbour, macA, Fixture::at(1));
    cache.service(Fixture::at(2));
    check(f.sent.size() == 1 && f.host.stats.neighborParkedSourceGone == 0,
          "a frame that is no IPv6 one waits in the IPv6 cache and leaves on resolution");
}

// An IPv6 frame (EtherType 0x86dd, its source at octet 8 of the header: RFC 8200 section 3) from the host's
// link-local address waits and leaves on resolution - the address every frame to an on-link neighbour, a router
// among them, leaves from - by the answer (flushPending) and by the next pass (service). One from a link-local address
// that is not the host's is dropped where it waits, and counted.
[[nodiscard]] std::vector<std::byte> ipv6FrameFrom(Ipv6Address source) {
    std::vector<std::byte> out(14 + 40, std::byte{0});
    storeBigEndian<std::uint16_t>(out, 12, 0x86dd);
    out[14] = std::byte{0x60};
    std::ranges::copy(source.bytes, out.begin() + 14 + 8);
    return out;
}

void testAFrameFromTheLinkLocalAddressLeaves() {
    Fixture           f;
    TestResolver6     cache{f.host};
    Ipv6Address const ours{"fe80::200:ff:fe00:1"};
    Ipv6Address const router{"fe80::1"};
    f.host.v6LinkLocal = ours;
    auto byAnswer      = ipv6FrameFrom(ours);
    (void)cache.sendResolved(router, std::span<std::byte>{byAnswer}, Fixture::at(0));
    cache.learn(router, macA, Fixture::at(1));
    check(f.sent.size() == 1 && f.host.stats.neighborParkedSourceGone == 0,
          "a frame from the link-local address leaves with the answer");
    Ipv6Address const other{"fe80::20"};
    auto              byPass = ipv6FrameFrom(ours);
    (void)cache.sendResolved(other, std::span<std::byte>{byPass}, Fixture::at(2));
    cache.insert(other, macB, Fixture::at(3));
    cache.service(Fixture::at(4));
    check(f.sent.size() == 2 && f.host.stats.neighborParkedSourceGone == 0,
          "  and on the next pass after a resolution");
    Ipv6Address const third{"fe80::30"};
    auto              notOurs = ipv6FrameFrom(Ipv6Address{"fe80::99"});
    (void)cache.sendResolved(third, std::span<std::byte>{notOurs}, Fixture::at(5));
    cache.service(Fixture::at(6));
    check(f.sent.size() == 2 && f.host.stats.neighborParkedSourceGone == 1
            && !cache.pendingFor(third),
          "one from a link-local address not the host's is dropped where it waits, and counted");
}

void testRetriesAreBoundedAndThePoolIsReturned() {
    Fixture    f;
    auto const before = f.pool.available();

    auto frame = f.frame();
    (void)f.cache.sendResolved(peerA, frame, Fixture::at(0));
    check(f.pool.available() < before, "a parked frame holds a pool slot");

    // One solicitation per retry interval, and no more than MaxRetries of them.
    constexpr auto retryMs = static_cast<std::uint32_t>(TestPolicy::retryInterval.count());
    for(std::uint32_t ms = 0; ms <= retryMs * (TestPolicy::maxRetries + 2); ms += retryMs) {
        f.cache.service(Fixture::at(ms));
    }

    // MaxRetries is the TOTAL number of attempts, not the number of retries
    // after the first: `arm()` sets `retries = 1` because the send_resolved()
    // that parked the frame already fired one solicitation. Worth pinning,
    // because the name reads the other way round.
    checkEqual(static_cast<long>(f.cache.solicited.size()),
               TestPolicy::maxRetries,
               "MaxRetries counts every solicitation, including the first");
    checkEqual(static_cast<long>(f.sent.size()), 0, "the frame was never sent");
    // The comment on the give-up path says clearing `used` alone would leak the
    // pool slot until the entry happened to be reused. This is that assertion.
    checkEqual(static_cast<long>(f.pool.available()),
               static_cast<long>(before),
               "and the pool slot is handed back when the attempt budget runs out");
}

void testParkingAreaExhaustionIsSurvivable() {
    Fixture    f;
    auto const before = f.pool.available();

    // One more than there is room for. The surplus must be refused, not
    // written past the end of the array.
    for(std::size_t i = 0; i < TestPolicy::pendingFrames + 3; ++i) {
        auto frame = f.frame();
        (void)f.cache.sendResolved(peerA, frame, Fixture::at(0));
    }
    std::size_t parked = 0;
    for(auto const& entry : f.cache.pending) {
        if(entry.used) { ++parked; }
    }
    checkEqual(static_cast<long>(parked),
               static_cast<long>(TestPolicy::pendingFrames),
               "the parking area holds no more than its capacity");

    f.cache.insert(peerA, macA, Fixture::at(1));
    f.cache.service(Fixture::at(2));
    checkEqual(static_cast<long>(f.sent.size()),
               static_cast<long>(TestPolicy::pendingFrames),
               "and everything it did hold is sent on resolution");
    checkEqual(static_cast<long>(f.pool.available()),
               static_cast<long>(before),
               "leaving the pool as it was found");
}

void testAFullParkingAreaGivesUpTheFrameThatWaitedLongest() {
    // Three places and a frame for a fourth address: one of those waiting has to go. It used to be whichever sat
    // in the first place - the same place every time, so the connection whose frame had landed there lost it
    // again on every retry while the others kept theirs - and no counter said that a frame was gone.
    auto const dropped = [](Fixture const& f) {
        std::uint32_t value = 0;
        f.host.stats.forEach([&](std::string_view name, std::string_view, std::uint32_t v) {
            if(name == "neighbor_parked_dropped") { value = v; }
        });
        return value;
    };
    auto const tagsSent = [](Fixture const& f) {
        std::vector<int> tags;
        tags.reserve(f.sent.size());
        for(auto const& frame : f.sent) { tags.push_back(std::to_integer<int>(frame[20])); }
        std::ranges::sort(tags);
        return tags;
    };
    std::array<Ipv4Address, 5> const peers{Ipv4Address{"192.0.2.10"},
                                           Ipv4Address{"192.0.2.11"},
                                           Ipv4Address{"192.0.2.12"},
                                           Ipv4Address{"192.0.2.13"},
                                           Ipv4Address{"192.0.2.14"}};
    {
        // Parked at 0, 100 and 200 ms; the fourth at 300 ms takes the place of the first.
        Fixture    f;
        auto const before = f.pool.available();
        for(std::size_t i = 0; i < 4; ++i) {
            auto frame = f.frame(static_cast<std::byte>(i + 1));
            (void)f.cache.sendResolved(peers[i],
                                       frame,
                                       Fixture::at(static_cast<std::uint32_t>(100 * i)));
        }
        checkEqual(static_cast<long>(dropped(f)),
                   1L,
                   "a fourth frame into three places: one is given up, and counted");
        for(std::size_t i = 0; i < 4; ++i) { f.cache.insert(peers[i], macA, Fixture::at(400)); }
        f.cache.service(Fixture::at(401));
        check(tagsSent(f) == std::vector<int>{2, 3, 4},
              "the one that had waited longest; the three newer ones are sent");
        checkEqual(static_cast<long>(f.pool.available()),
                   static_cast<long>(before),
                   "and its packet went back to the pool");
    }
    {
        // The longest wait is not always in the first place: the first frame is resolved and sent, a fourth takes
        // its place - the newest now sits first - and a fifth has to push out the second, not that one.
        Fixture f;
        for(std::size_t i = 0; i < 3; ++i) {
            auto frame = f.frame(static_cast<std::byte>(i + 1));
            (void)f.cache.sendResolved(peers[i],
                                       frame,
                                       Fixture::at(static_cast<std::uint32_t>(100 * i)));
        }
        f.cache.insert(peers[0], macA, Fixture::at(250));
        f.cache.service(Fixture::at(251));
        auto fourth = f.frame(std::byte{4});
        (void)f.cache.sendResolved(peers[3], fourth, Fixture::at(300));
        auto fifth = f.frame(std::byte{5});
        (void)f.cache.sendResolved(peers[4], fifth, Fixture::at(350));
        checkEqual(static_cast<long>(dropped(f)),
                   1L,
                   "with the newest frame in the first place, a further one still costs one frame");
        for(std::size_t i = 1; i < 5; ++i) { f.cache.insert(peers[i], macB, Fixture::at(400)); }
        f.cache.service(Fixture::at(401));
        check(tagsSent(f) == std::vector<int>{1, 3, 4, 5},
              "the second frame, which had waited longest - not the newest, which sat in the first "
              "place");
    }
}

// A resolution releases everything that waited for it in one pass - a whole flight, into a driver that may have no
// room. What it does not take is gone (the entry is cleared either way), and nothing counted it.
void testAFrameTheDriverHasNoRoomForAtTheFlushIsCounted() {
    Fixture    f;
    auto const total = f.pool.available();
    for(int i = 0; i < 2; ++i) {
        auto frame = f.frame(static_cast<std::byte>(0x10 + i));
        (void)f.cache.sendResolved(peerA, frame, Fixture::at(0));
    }
    f.refuse = true;
    f.cache.insert(peerA, macA, Fixture::at(1));
    f.cache.service(Fixture::at(2));
    check(f.sent.empty() && f.host.stats.neighborFlushDropped == 2,
          "two frames released into a driver without room: both counted");
    check(f.pool.available() == total, "and their packets are back in the pool");
}

// A frame for an unresolved neighbour is copied into a pool packet to wait. Without a packet it is dropped where
// it stood - "exactly as a full queue would" - and said nothing.
void testAFrameThatCannotBeCopiedToWaitIsCounted() {
    Fixture                         f;
    std::vector<Packet<FuzzTraits>> held;
    while(auto packet = f.pool.allocate(64)) { held.push_back(std::move(packet)); }
    auto const before = f.host.stats.packetPoolExhausted;
    auto       frame  = f.frame();
    (void)f.cache.sendResolved(peerA, frame, Fixture::at(0));
    check(f.host.stats.packetPoolExhausted > before,
          "no packet to park a frame in: the exhausted pool is counted");
}

// The parking area is no queue the application empties, and nobody else empties it while the neighbour is silent:
// a frame waits there only if the pool keeps its receive reserve beside it (PacketPool::receiveReserve) - the slot
// the driver reads the next frame into and the one the answer to it is built in. Parked in the last two, ARP
// requests for our address went unanswered for as long as the application went on sending (test_udp_pool).
void testAFrameDoesNotWaitInTheReceiveReserve() {
    using Pool = PacketPool<FuzzTraits>;
    Fixture                         f;
    std::vector<Packet<FuzzTraits>> held;
    while(f.pool.availableFor(FuzzTraits::ethMtu) > Pool::receiveReserve) {
        held.push_back(f.pool.allocate(FuzzTraits::ethMtu));
    }
    auto const dropped = f.host.stats.neighborParkedDropped;
    auto       frame   = f.frame();
    (void)f.cache.sendResolved(peerA, frame, Fixture::at(0));
    check(!f.cache.pendingFor(peerA)
            && f.pool.availableFor(FuzzTraits::ethMtu) == Pool::receiveReserve,
          "with two frame slots free a frame for an unresolved neighbour is not parked in one");
    check(f.host.stats.neighborParkedDropped == dropped + 1, "counted as a parked frame dropped");
    check(f.cache.solicited.size() == 1, "and the neighbour is asked for all the same");
    auto packet = f.pool.allocate(64);
    std::ranges::fill(packet.data(), std::byte{0xbb});
    (void)f.cache.sendResolved(peerB, std::move(packet), Fixture::at(0));
    check(!f.cache.pendingFor(peerB)
            && f.pool.availableFor(FuzzTraits::ethMtu) == Pool::receiveReserve,
          "nor one handed over in its packet: the packet goes back");
    held.pop_back();
    auto again = f.frame();
    (void)f.cache.sendResolved(peerA, again, Fixture::at(2'000));
    check(f.cache.pendingFor(peerA)
            && f.pool.availableFor(FuzzTraits::ethMtu) == Pool::receiveReserve,
          "with three, it waits in the third");
}

void testACacheHitSendsImmediately() {
    Fixture f;
    f.cache.insert(peerA, macA, Fixture::at(0));

    auto           frame = f.frame();
    Dispatch const sent  = f.cache.sendResolved(peerA, frame, Fixture::at(1));
    check(sent == Dispatch::sent, "a resolved next hop sends immediately");
    checkEqual(static_cast<long>(f.cache.solicited.size()), 0, "without asking anybody");
    check(f.destinationOf(0) == macA, "with the cached MAC in the destination field");
}

// What sendResolved says of a frame, in each of its two forms (a frame to copy, a packet handed over): sent when the
// driver took it; parked when it waits for the address - what the layer above counts as sent (Linux v6.12
// net/core/neighbour.c: neigh_resolve_output returns 0 for a frame __neigh_event_send queued); refused when the
// driver had no room, or there was no packet or place for it to wait in. It used to be one bool, false for both of
// the last two, and TCP took a parked segment for one the driver refused: built again every pass, each copy parked.
void testASendSaysWhetherTheFrameLeftWaitsOrWasRefused() {
    using Pool = PacketPool<FuzzTraits>;
    {
        Fixture f;
        auto    frame = f.frame();
        auto    copy  = f.cache.sendResolved(peerA, frame, Fixture::at(0));
        auto    owned = f.cache.sendResolved(peerA, f.pool.allocate(64), Fixture::at(0));
        check(copy == Dispatch::parked && owned == Dispatch::parked,
              "an unresolved next hop: parked, copied or handed over");
        checkEqual(static_cast<long>(f.sent.size()), 0, "and nothing has left");
        f.cache.insert(peerA, macA, Fixture::at(1));
        auto again = f.frame();
        check(f.cache.sendResolved(peerA, again, Fixture::at(2)) == Dispatch::sent
                && f.cache.sendResolved(peerA, f.pool.allocate(64), Fixture::at(2))
                     == Dispatch::sent,
              "a resolved one the driver takes: sent, in both forms");
        f.refuse   = true;
        auto third = f.frame();
        check(f.cache.sendResolved(peerA, third, Fixture::at(3)) == Dispatch::refused
                && f.cache.sendResolved(peerA, f.pool.allocate(64), Fixture::at(3))
                     == Dispatch::refused,
              "one the driver has no room for: refused, in both forms");
    }
    {
        Fixture                         f;
        std::vector<Packet<FuzzTraits>> held;
        while(auto packet = f.pool.allocate(64)) { held.push_back(std::move(packet)); }
        auto frame = f.frame();
        check(f.cache.sendResolved(peerA, frame, Fixture::at(0)) == Dispatch::refused,
              "no packet to copy a frame into: refused, not parked");
    }
    {
        Fixture                         f;
        std::vector<Packet<FuzzTraits>> held;
        while(f.pool.availableFor(FuzzTraits::ethMtu) > Pool::receiveReserve) {
            held.push_back(f.pool.allocate(FuzzTraits::ethMtu));
        }
        auto frame  = f.frame();
        auto packet = f.pool.allocate(64);
        check(f.cache.sendResolved(peerA, frame, Fixture::at(0)) == Dispatch::refused
                && f.cache.sendResolved(peerB, std::move(packet), Fixture::at(0))
                     == Dispatch::refused,
              "no place outside the receive reserve to wait in: refused, in both forms");
    }
    {
        // A pool-less host (nothing to copy into) refuses the copy - and still parks a packet it is handed.
        Fixture f;
        auto    packet = f.pool.allocate(64);
        f.host.pool    = nullptr;
        auto frame     = f.frame();
        check(f.cache.sendResolved(peerA, frame, Fixture::at(0)) == Dispatch::refused
                && f.cache.sendResolved(peerA, std::move(packet), Fixture::at(0))
                     == Dispatch::parked,
              "without a pool a frame to copy is refused, a packet handed over parked");
    }
}

void testResolutionOnlyFlushesItsOwnAddress() {
    Fixture f;
    auto    frameA = f.frame(std::byte{0xa0});
    auto    frameB = f.frame(std::byte{0xb0});
    (void)f.cache.sendResolved(peerA, frameA, Fixture::at(0));
    (void)f.cache.sendResolved(peerB, frameB, Fixture::at(0));

    f.cache.learn(peerA, macA, Fixture::at(1), /*mayCreate=*/false);
    checkEqual(static_cast<long>(f.sent.size()),
               1,
               "resolving one neighbour releases only its own parked frame");
    check(f.sent[0][6] == std::byte{0xa0}, "and it is the right one");
}

// ---------------------------------------------------------------------------
// The solicitation limit. RFC 1122 section 2.3.2.1: "A mechanism to prevent ARP
// flooding (repeatedly sending an ARP Request for the same IP address, at a high
// rate) MUST be included. The recommended maximum rate is 1 per second per
// destination." RFC 4861 section 7.2.2, of Neighbor Solicitations: "at most one
// solicitation per neighbor every RetransTimer milliseconds". Policy::retryInterval
// is that interval (TestPolicy: 1000 ms). Every send to an unresolved address
// used to ask, and every parked frame retried on its own timer.

long counterOf(HostContext<FuzzTraits> const& host,
               std::string_view               name) {
    long value = -1;   // a counter the stack does not have
    host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

constexpr auto intervalMs = static_cast<std::uint32_t>(TestPolicy::retryInterval.count());

// The smallest gap between two consecutive entries of `times`; a large value
// when there are fewer than two.
std::uint32_t smallestGap(std::vector<std::uint32_t> const& times) {
    std::uint32_t gap = 1'000'000;
    for(std::size_t i = 1; i < times.size(); ++i) { gap = std::min(gap, times[i] - times[i - 1]); }
    return gap;
}

void testABurstToOneAddressAsksOnce() {
    Fixture f;
    for(int i = 0; i < 5; ++i) {
        auto frame = f.frame();
        (void)f.cache.sendResolved(peerA, frame, Fixture::at(0));
    }
    checkEqual(static_cast<long>(f.cache.solicited.size()),
               1,
               "five sends to one unresolved address in one instant ask once");
    checkEqual(counterOf(f.host, "neighbor_solicits_limited"),
               4,
               "the four held back are counted in neighbor_solicits_limited");
}

void testSendsWithinTheIntervalDoNotAskAgain() {
    Fixture                    f;
    std::vector<std::uint32_t> askedAt;
    for(std::uint32_t ms = 0; ms <= 3500; ms += 100) {
        auto const before = f.cache.solicited.size();
        auto       frame  = f.frame();
        (void)f.cache.sendResolved(peerA, frame, Fixture::at(ms));
        f.cache.service(Fixture::at(ms));
        for(auto n = before; n < f.cache.solicited.size(); ++n) { askedAt.push_back(ms); }
    }
    check(smallestGap(askedAt) >= intervalMs,
          "a send every 100 ms for 3.5 s: two questions for the address are never closer than "
          "the interval (closest "
            + std::to_string(smallestGap(askedAt)) + " ms)");
    check(askedAt.size() >= 3, "and it is still asked about, once an interval");
}

void testParkedFramesForOneAddressRetryAsOne() {
    Fixture f;
    for(std::uint32_t const ms : {0U, 10U, 20U}) {
        auto frame = f.frame();
        (void)f.cache.sendResolved(peerA, frame, Fixture::at(ms));
    }
    std::vector<std::uint32_t> askedAt{0};
    std::size_t                seen = f.cache.solicited.size();
    for(std::uint32_t ms = 10; ms <= 2 * intervalMs + 100; ms += 10) {
        f.cache.service(Fixture::at(ms));
        for(; seen < f.cache.solicited.size(); ++seen) { askedAt.push_back(ms); }
    }
    check(smallestGap(askedAt) >= intervalMs,
          "three frames parked for one address 10 ms apart retry as one question per interval");
    checkEqual(static_cast<long>(askedAt.size()), 3, "asked at 0, 1000 and 2000 ms");
}

void testAnUnparkedSendCountsAgainstTheLimitToo() {
    // The pool exhausted: the frame cannot be parked, and that must not make
    // every following send a fresh reason to broadcast.
    Fixture                         f;
    std::vector<Packet<FuzzTraits>> held;
    while(auto packet = f.pool.allocate(64)) { held.push_back(std::move(packet)); }
    for(std::uint32_t ms = 0; ms < 50; ms += 10) {
        auto frame = f.frame();
        (void)f.cache.sendResolved(peerA, frame, Fixture::at(ms));
    }
    checkEqual(static_cast<long>(f.cache.solicited.size()),
               1,
               "five sends that could not be parked asked once");
}

void testAddressesAreLimitedOneByOne() {
    Fixture f;
    auto    frameA = f.frame();
    auto    frameB = f.frame();
    (void)f.cache.sendResolved(peerA, frameA, Fixture::at(0));
    (void)f.cache.sendResolved(peerB, frameB, Fixture::at(0));
    check(f.cache.solicited == std::vector<Ipv4Address>{peerA, peerB},
          "two addresses in one instant are each asked about");
}

void testANewAddressWaitsWhileEveryRecordIsFresh() {
    // One record per parking slot (TestPolicy: three). A fourth address within
    // the interval is not asked about at once; its parked frame asks on its
    // retry, when the records have aged.
    Fixture                          f;
    std::array<Ipv4Address, 4> const addresses{Ipv4Address{"192.0.2.20"},
                                               Ipv4Address{"192.0.2.21"},
                                               Ipv4Address{"192.0.2.22"},
                                               Ipv4Address{"192.0.2.23"}};
    for(auto const& address : addresses) {
        auto frame = f.frame();
        (void)f.cache.sendResolved(address, frame, Fixture::at(0));
    }
    checkEqual(static_cast<long>(f.cache.solicited.size()),
               static_cast<long>(TestPolicy::pendingFrames),
               "four new addresses in one instant: as many asked as there are records");
    f.cache.solicited.clear();
    f.cache.service(Fixture::at(intervalMs));
    check(std::ranges::contains(f.cache.solicited, addresses[3]),
          "the fourth is asked about on its frame's retry");
}

void testALostLinkForgetsTheQuestions() {
    // clear() is the link going down: what was asked on the old link limits nothing on the new one.
    Fixture f;
    auto    first = f.frame();
    (void)f.cache.sendResolved(peerA, first, Fixture::at(0));
    f.cache.clear();
    auto again = f.frame();
    (void)f.cache.sendResolved(peerA, again, Fixture::at(10));
    checkEqual(static_cast<long>(f.cache.solicited.size()),
               2,
               "after clear() the address is asked about at once");
}

// An ARP request for the test link's address (192.0.2.50), from a station at 192.0.2.77: RFC 826's packet - the
// hardware type (1, Ethernet), the protocol (0x0800), the two address lengths, the operation (1), then the sender's
// and the target's addresses - behind an Ethernet header to everybody.
std::vector<std::byte> arpRequestSaying(std::uint8_t hardwareLength,
                                        std::uint8_t protocolLength) {
    std::vector<std::byte> frame(14 + 28, std::byte{0});
    std::fill_n(frame.begin(), 6, std::byte{0xff});
    MacAddress const asker{"02:00:00:00:00:77"};
    std::ranges::copy(asker.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0806);
    storeBigEndian<std::uint16_t>(frame, 14 + 0, 1);
    storeBigEndian<std::uint16_t>(frame, 14 + 2, 0x0800);
    frame[14 + 4] = static_cast<std::byte>(hardwareLength);
    frame[14 + 5] = static_cast<std::byte>(protocolLength);
    storeBigEndian<std::uint16_t>(frame, 14 + 6, 1);
    std::ranges::copy(asker.octets, frame.begin() + 14 + 8);
    std::ranges::copy(Ipv4Address{"192.0.2.77"}.octets, frame.begin() + 14 + 14);
    std::ranges::copy(Ipv4Address{"192.0.2.50"}.octets, frame.begin() + 14 + 24);
    return frame;
}

// RFC 826: the sender's and the target's addresses are "n bytes ... n from the ar$hln field" and "m bytes ... m
// from the ar$pln field". The stack reads them where n = 6 and m = 4 put them, so a packet that names other
// lengths has something else at those offsets - and was answered, and its "sender" learned, all the same.
void testAnArpPacketWithOtherAddressLengthsIsNotRead() {
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto const&       counted = link.stack.host.stats;

    auto asked = arpRequestSaying(6, 4);
    link.receive(std::span<std::byte>{asked});
    check(link.transmitted == 1 && counted.arpReceived == 1 && counted.framesDroppedMalformed == 0,
          "control: a request with lengths six and four is answered");

    auto longHardware = arpRequestSaying(8, 4);
    link.receive(std::span<std::byte>{longHardware});
    check(
      link.transmitted == 1 && counted.arpReceived == 1 && counted.framesDroppedMalformed == 1,
      "a hardware address length of eight: not answered, not taken for ARP, counted as unreadable");

    auto longProtocol = arpRequestSaying(6, 16);
    link.receive(std::span<std::byte>{longProtocol});
    check(link.transmitted == 1 && counted.arpReceived == 1 && counted.framesDroppedMalformed == 2,
          "a protocol address length of sixteen: the same");
}

// A counter by its report name: the stack before the counter has none, and reads -1.
[[nodiscard]] long countedAs(NetFuzz::NullLink const& link,
                             std::string_view         name) {
    long value = -1;
    link.stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

// RFC 1812 section 3.3.2: "A router MUST not believe any ARP reply that claims that the Link Layer address of
// another host or router is a broadcast or multicast address". Nor does this host, from a request or a reply: a
// group address learned for a neighbour sent everything for it to every station of the group, and the answer to the
// request went there too. Linux learns it (arp_process, neigh_update). Not learned, not answered, counted.
void testAnArpSenderWithAGroupAddressIsNoNeighbour() {
    for(MacAddress const group : {MacAddress{"03:00:00:00:00:77"},
                                  MacAddress{"01:00:5e:00:00:77"},
                                  MacAddress{"ff:ff:ff:ff:ff:ff"}})
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto              asked = arpRequestSaying(6, 4);
        std::ranges::copy(group.octets, asked.begin() + 14 + 8);
        link.receive(std::span<std::byte>{asked});
        check(link.transmitted == 0, "a request whose sender is a group address: not answered");
        check(!link.stack.arp.lookup(Ipv4Address{"192.0.2.77"}).has_value(), "  not learned");
        checkEqual(countedAs(link, "neighbor_group_mac_refused"), 1, "  counted once");
    }
    // A reply to a question we asked (a frame waits for it) names a group address: the frame keeps waiting.
    Fixture f;
    auto    parked = f.frame();
    (void)f.cache.sendResolved(peerA, parked, Fixture::at(0));
    f.cache.learn(peerA, MacAddress{"03:00:00:00:00:0a"}, Fixture::at(10));
    check(!f.cache.lookup(peerA).has_value() && f.sent.empty(),
          "an answer to our question naming a group address: not learned, the waiting frame not "
          "sent to it");
    f.cache.learn(peerA, macA, Fixture::at(20));
    check(f.cache.lookup(peerA) == macA && f.sent.size() == 1 && f.destinationOf(0) == macA,
          "  the true answer after it is taken, and the frame goes to it");
    // Control: the request from the station's own address is answered and learned.
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto              asked = arpRequestSaying(6, 4);
    link.receive(std::span<std::byte>{asked});
    check(link.transmitted == 1 && link.stack.arp.lookup(Ipv4Address{"192.0.2.77"}).has_value()
            && countedAs(link, "neighbor_group_mac_refused") == 0,
          "control: a request from the station's own address is answered and learned");
}

// Through the stack, with the library's ARP and NDP defaults: a burst of
// datagrams to an unresolved neighbour is one request on the wire.
std::size_t arpRequestsFor(NetFuzz::NullLink const& link,
                           Ipv4Address              target) {
    std::size_t n = 0;
    for(auto const& f : link.frames) {
        if(f.size() < 42 || loadBigEndian<std::uint16_t>(f, 12) != 0x0806) { continue; }
        // RFC 826: operation at 6 of the body, target protocol address at 24.
        if(loadBigEndian<std::uint16_t>(f, 14 + 6) != 1) { continue; }
        if(std::ranges::equal(std::span{f}.subspan(14 + 24, 4), target.octets)) { ++n; }
    }
    return n;
}

std::size_t neighborSolicitationsFor(NetFuzz::NullLink const& link,
                                     Ipv6Address              target) {
    std::size_t n = 0;
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 40 + 24 || loadBigEndian<std::uint16_t>(f, 12) != 0x86dd) { continue; }
        // RFC 4861 section 4.3: type 135, the target address at 8 of the message.
        if(std::to_integer<std::uint8_t>(f[14 + 6]) != 58
           || std::to_integer<std::uint8_t>(f[14 + 40]) != 135)
        {
            continue;
        }
        if(std::ranges::equal(std::span{f}.subspan(14 + 40 + 8, 16), target.bytes)) { ++n; }
    }
    return n;
}

void testAUdpBurstIsOneArpRequest() {
    FuzzClock::reset();
    NetFuzz::NullLink link;
    link.keepFrames                        = true;
    auto                            socket = link.stack.openUdp(9050);
    Ipv4Address const               unresolved{"192.0.2.77"};
    std::array<std::byte, 16> const payload{};
    for(int i = 0; i < 10; ++i) {
        (void)socket.sendTo(UdpEndpoint{IpAddr{unresolved}, 7},
                            std::span<std::byte const>{payload});
    }
    checkEqual(static_cast<long>(arpRequestsFor(link, unresolved)),
               1,
               "ten datagrams to an unresolved IPv4 neighbour: one ARP request");

    // A datagram every 100 ms for four seconds: at most one request a second.
    std::vector<std::uint32_t> askedAt{0};
    std::size_t                seen = arpRequestsFor(link, unresolved);
    for(std::uint32_t ms = 100; ms <= 4000; ms += 100) {
        link.tick(std::chrono::milliseconds{100});
        (void)socket.sendTo(UdpEndpoint{IpAddr{unresolved}, 7},
                            std::span<std::byte const>{payload});
        for(auto const n = arpRequestsFor(link, unresolved); seen < n; ++seen) {
            askedAt.push_back(ms);
        }
    }
    check(smallestGap(askedAt) >= 1000,
          "RFC 1122 section 2.3.2.1: never two requests for one address within a second (closest "
            + std::to_string(smallestGap(askedAt)) + " ms)");
    check(askedAt.size() >= 4, "and one about every second while the sends go on");
}

void testAUdpBurstIsOneNeighborSolicitation() {
    FuzzClock::reset();
    NetFuzz::NullLink link;
    link.keepFrames                        = true;
    auto                            socket = link.stack.openUdp(9051);
    Ipv6Address const               unresolved{"fe80::77"};
    std::array<std::byte, 16> const payload{};
    for(int i = 0; i < 10; ++i) {
        (void)socket.sendTo(UdpEndpoint{IpAddr{unresolved}, 7},
                            std::span<std::byte const>{payload});
    }
    checkEqual(static_cast<long>(neighborSolicitationsFor(link, unresolved)),
               1,
               "ten datagrams to an unresolved IPv6 neighbour: one Neighbor Solicitation");
}

// ---------------------------------------------------------------------------
// The silent-link watch's question: probeLastHeard asks the neighbour learned or refreshed last, valid or expired,
// and nobody when none was ever learned (LinkSilence.hpp).
// ---------------------------------------------------------------------------

void testNobodyIsAskedBeforeANeighbourWasLearned() {
    Fixture f;
    check(!f.cache.probeLastHeard(Fixture::at(0)), "no neighbour learned: nobody to ask");
    check(f.cache.solicited.empty(), "  ... and nothing is asked");
}

void testTheNeighbourHeardFromLastIsAskedEvenExpired() {
    Fixture f;
    f.cache.insert(peerB, macB, Fixture::at(10));
    f.cache.insert(peerA, macA, Fixture::at(20));
    f.cache.service(Fixture::at(TestPolicy::entryTtl + std::chrono::milliseconds{30}));
    check(!f.cache.lookup(peerA).has_value() && !f.cache.lookup(peerB).has_value(),
          "both entries expired");
    check(f.cache.probeLastHeard(Fixture::at(TestPolicy::entryTtl + std::chrono::milliseconds{30})),
          "the one heard from last is asked");
    check(f.cache.solicited == std::vector<Ipv4Address>{peerA}, "  ... and only that one");
}

// A TTL of zero is a cache that holds an answer until the next service pass. An entry learned at the clock's epoch
// then expires at the epoch - which read as "never learned" while the epoch meant "not set".
struct ZeroTtlPolicy : TestPolicy {
    static constexpr std::chrono::milliseconds entryTtl{0};
};

struct ZeroTtlResolver : NeighborCache<Ipv4Address, FuzzClock, FuzzTraits, ZeroTtlPolicy> {
    using Base = NeighborCache<Ipv4Address, FuzzClock, FuzzTraits, ZeroTtlPolicy>;
    using Base::Base;

    std::vector<Ipv4Address> solicited;

    bool solicitNeighbor(Ipv4Address address) {
        solicited.push_back(address);
        return true;
    }
};

void testANeighbourLearnedAtTheEpochIsOneLearned() {
    FuzzClock::reset();
    HostContext<FuzzTraits> host{NetFuzz::testKey()};
    ZeroTtlResolver         cache{host};
    cache.insert(peerA, macA, Fixture::at(0));
    cache.service(Fixture::at(0));
    check(!cache.lookup(peerA).has_value(),
          "with a TTL of zero the entry expires in the pass it was learned");
    check(cache.probeLastHeard(Fixture::at(0)),
          "  ... and was heard from all the same: it is asked");
    check(cache.solicited == std::vector<Ipv4Address>{peerA}, "  ... by its address");
}

}   // namespace

int main() {
    std::printf("neighbor cache\n");
    testLookupAndInsert();
    testExpiry();
    testEvictionPrefersTheEntryClosestToExpiry();

    std::printf("announcement policy (ARP/NDP spoofing)\n");
    testUnsolicitedAnnouncementCannotCreateAnEntry();
    testUnsolicitedAnnouncementCannotMoveAKnownNeighbour();
    testUnsolicitedRefreshOfTheSameMacIsAccepted();
    testASolicitedAnswerIsAccepted();

    std::printf("parking, retries and the pool\n");
    testParkedFramesFlushInOrder();
    testParkedFramesLeaveInTheOrderTheyWereParked();
    testTheParkingOrderWrapsAround();
    testOnlyAnIpFrameOfTheFamilyIsReadForItsSource();
    testAFrameFromTheLinkLocalAddressLeaves();
    testAFrameTheDriverHasNoRoomForAtTheFlushIsCounted();
    testAFrameThatCannotBeCopiedToWaitIsCounted();
    testAFrameDoesNotWaitInTheReceiveReserve();
    testRetriesAreBoundedAndThePoolIsReturned();
    testParkingAreaExhaustionIsSurvivable();
    testAFullParkingAreaGivesUpTheFrameThatWaitedLongest();
    testACacheHitSendsImmediately();
    testASendSaysWhetherTheFrameLeftWaitsOrWasRefused();
    testResolutionOnlyFlushesItsOwnAddress();

    std::printf("one solicitation per address per interval (RFC 1122 2.3.2.1, RFC 4861 7.2.2)\n");
    testABurstToOneAddressAsksOnce();
    testSendsWithinTheIntervalDoNotAskAgain();
    testParkedFramesForOneAddressRetryAsOne();
    testAnUnparkedSendCountsAgainstTheLimitToo();
    testAddressesAreLimitedOneByOne();
    testANewAddressWaitsWhileEveryRecordIsFresh();
    testALostLinkForgetsTheQuestions();
    testAnArpPacketWithOtherAddressLengthsIsNotRead();
    testAnArpSenderWithAGroupAddressIsNoNeighbour();
    testAUdpBurstIsOneArpRequest();
    testAUdpBurstIsOneNeighborSolicitation();

    std::printf("the last neighbour heard from (probeLastHeard)\n");
    testNobodyIsAskedBeforeANeighbourWasLearned();
    testTheNeighbourHeardFromLastIsAskedEvenExpired();
    testANeighbourLearnedAtTheEpochIsOneLearned();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

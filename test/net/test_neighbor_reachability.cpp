// Neighbour unreachability detection (RFC 4861 section 7.3; for ARP the unicast poll of RFC 1122 section 2.3.2.1).
//
// Without it an entry of the neighbour cache lives for its TTL and is then asked for again by broadcast, with the
// frames of that moment parked: a hiccup a minute for a neighbour that was never away, and a minute of frames to
// one that is. With it (Traits::neighborReachability) a neighbour in use is asked itself, when nothing has
// confirmed it for a while and a frame is sent to it; an acknowledgement from TCP is such a confirmation.
//
// First the cache alone, with a resolver that records what it is asked to send; then a whole stack: what the
// probe is on the wire, for both families, and that TCP's acknowledgements spare it.

#include "HostEnvironment.hpp"
#include "TcpTestHelpers.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/NeighborCache.hpp"
#include "kvasir/Net/NetStack.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// ---- the cache alone ---------------------------------------------------------------------------------------

// RFC 4861 section 10: REACHABLE_TIME 30 s, DELAY_FIRST_PROBE_TIME 5 s, RETRANS_TIMER 1 s, MAX_UNICAST_SOLICIT 3.
struct ReachPolicy {
    static constexpr std::size_t               cacheEntries  = 4;
    static constexpr std::size_t               pendingFrames = 3;
    static constexpr std::chrono::milliseconds entryTtl{60'000};
    static constexpr std::chrono::milliseconds retryInterval{1'000};
    static constexpr std::uint8_t              maxRetries   = 3;
    static constexpr bool                      reachability = true;
    static constexpr std::chrono::milliseconds reachableTime{30'000};
    static constexpr std::chrono::milliseconds delayFirstProbe{5'000};
    static constexpr std::uint8_t              maxProbes = 3;
};

Ipv4Address const neighbour{"192.0.2.60"};
MacAddress const  neighbourMac{"02:00:00:00:00:02"};

struct Resolver : NeighborCache<Ipv4Address, FuzzClock, FuzzTraits, ReachPolicy> {
    using Base = NeighborCache<Ipv4Address, FuzzClock, FuzzTraits, ReachPolicy>;
    using Base::Base;

    // "Who has this address?", to everybody - and "are you still there?", to one hardware address.
    std::vector<Ipv4Address>                        asked;
    std::vector<std::pair<Ipv4Address, MacAddress>> probed;
    // Whether the link takes a probe: a full staging ring refuses it.
    bool takesProbes{true};

    bool solicitNeighbor(Ipv4Address address) {
        asked.push_back(address);
        return true;
    }

    bool probeNeighbor(Ipv4Address       address,
                       MacAddress const& hardwareAddress) {
        if(!takesProbes) { return false; }
        probed.emplace_back(address, hardwareAddress);
        return true;
    }
};

struct Alone {
    PacketPool<FuzzTraits>  pool{};
    HostContext<FuzzTraits> host{NetFuzz::testKey()};
    Resolver                cache{host};
    std::size_t             framesOut{0};

    Alone() {
        FuzzClock::reset();
        FuzzClock::advance(1s);
        host.mac        = "02:00:00:00:00:01"_mac;
        host.ip         = Ipv4Address{"192.0.2.50"};
        host.pool       = &pool;
        host.packetSink = PacketSink<FuzzTraits>::template bind<&Alone::onSend>(*this);
    }

    Alone(Alone const&)            = delete;
    Alone& operator=(Alone const&) = delete;

    bool onSend(Packet<FuzzTraits>&& /* frame */) {
        ++framesOut;
        return true;
    }

    // A frame to the neighbour; whether it went out.
    bool send() {
        std::array<std::byte, 60> frame{};
        return cache.sendResolved(neighbour, std::span<std::byte>{frame}, FuzzClock::now())
            == Dispatch::sent;
    }

    void pass(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 100ms) {
            FuzzClock::advance(100ms);
            cache.service(FuzzClock::now());
        }
    }

    // Asked for, and answered: the answer to our question is the first confirmation.
    void resolve() {
        (void)send();
        cache.learn(neighbour, neighbourMac, FuzzClock::now());
    }

    [[nodiscard]] bool known() const { return cache.lookup(neighbour).has_value(); }

    // `time` as pass() does, with a frame to the neighbour and one to each of `pendingFrames` addresses nobody has
    // in every step - asked before the cache's upkeep, as a flood of forged sources would be: each takes a record
    // of a question the moment its last one is a retry interval old, and none is ever free when service() looks.
    void passFlooded(std::chrono::milliseconds time) {
        static constexpr std::array<Ipv4Address, ReachPolicy::pendingFrames> strangers{
          Ipv4Address{"192.0.2.70"},
          Ipv4Address{"192.0.2.71"},
          Ipv4Address{"192.0.2.72"}};
        for(auto left = time; left.count() > 0; left -= 100ms) {
            FuzzClock::advance(100ms);
            for(auto const& stranger : strangers) {
                std::array<std::byte, 60> frame{};
                (void)cache.sendResolved(stranger, std::span<std::byte>{frame}, FuzzClock::now());
            }
            (void)send();
            cache.service(FuzzClock::now());
        }
    }
};

// RFC 4861 section 7.3.3: "While reasserting a neighbor's reachability, a node continues sending packets to that
// neighbor using the cached link-layer address. If no traffic is sent to a neighbor, no probes are sent."
void testAConfirmedNeighbourIsNotAsked() {
    std::printf("the cache: a neighbour that was confirmed\n");
    Alone alone;
    alone.resolve();
    check(alone.cache.isReachable(neighbour, FuzzClock::now()) && alone.cache.asked.size() == 1,
          "the answer to our question makes the neighbour reachable");
    bool every = true;
    for(int second = 0; second < 29; ++second) {
        every = alone.send() && every;
        alone.pass(1s);
    }
    check(every && alone.cache.probed.empty() && alone.cache.asked.size() == 1,
          "for the reachable time frames go out to it and it is asked nothing");
}

// Section 7.3.3: "The first time a node sends a packet to a neighbor whose entry is STALE, the sender changes the
// state to DELAY and sets a timer to expire in DELAY_FIRST_PROBE_TIME seconds. ... Upon entering the PROBE state,
// a node sends a unicast Neighbor Solicitation message to the neighbor using the cached link-layer address. While
// in the PROBE state, a node retransmits Neighbor Solicitation messages every RetransTimer milliseconds ... If no
// response is received after waiting RetransTimer milliseconds after sending the MAX_UNICAST_SOLICIT
// solicitations, retransmissions cease and the entry SHOULD be deleted."
void testAStaleNeighbourInUseIsProbedAndThenDropped() {
    std::printf("the cache: a neighbour that went away\n");
    Alone alone;
    alone.resolve();
    alone.pass(31s);
    check(
      alone.known() && alone.cache.probed.empty()
        && !alone.cache.isReachable(neighbour, FuzzClock::now()),
      "after the reachable time it is stale - still known, and not probed: nothing is sent to it");
    check(alone.send(), "the first frame after that goes out to the address the cache has");
    alone.pass(4900ms);
    check(alone.cache.probed.empty(), "for five seconds after that frame nothing is asked");
    alone.pass(200ms);
    check(alone.cache.probed.size() == 1 && alone.cache.probed.front().first == neighbour
            && alone.cache.probed.front().second == neighbourMac && alone.cache.asked.size() == 1,
          "then one probe - to the neighbour itself, at its hardware address, not a question to "
          "everybody");
    check(alone.send(), "frames go on to it meanwhile");
    alone.pass(1s);
    check(alone.cache.probed.size() == 2, "a second later the second probe");
    alone.pass(1s);
    check(alone.cache.probed.size() == 3 && alone.known(),
          "and the third; the neighbour is still known");
    alone.pass(1s);
    check(!alone.known() && alone.cache.probed.size() == 3
            && alone.host.stats.neighborUnreachable == 1
            && alone.host.stats.neighborProbesSent == 3,
          "a second after the third it is dropped: three probes sent, one neighbour unreachable, "
          "counted");
    bool const sent = alone.send();
    check(!sent && alone.cache.asked.size() == 2,
          "the next frame waits for a new answer: the neighbour is asked for again, by everybody");
}

void testAnAnswerToAProbeEndsTheProbing() {
    std::printf("the cache: a neighbour that answers its probe\n");
    Alone alone;
    alone.resolve();
    alone.pass(31s);
    (void)alone.send();
    alone.pass(5100ms);
    check(alone.cache.probed.size() == 1, "precondition: the first probe is out");
    alone.cache.learn(neighbour, neighbourMac, FuzzClock::now(), /*mayCreate=*/false);
    check(alone.cache.isReachable(neighbour, FuzzClock::now()),
          "its answer makes the neighbour reachable again");
    for(int second = 0; second < 20; ++second) {
        (void)alone.send();
        alone.pass(1s);
    }
    check(alone.cache.probed.size() == 1 && alone.known()
            && alone.host.stats.neighborUnreachable == 0,
          "and nothing more is asked while that holds");
}

// Section 7.3.1: "receipt of a (new) acknowledgment indicates that previously sent data reached the peer" - and
// "upper-layer advice has no effect on entries in the INCOMPLETE state".
void testAdviceFromAboveSparesTheProbe() {
    std::printf("the cache: advice from the layer above\n");
    Alone alone;
    alone.resolve();
    alone.pass(31s);
    (void)alone.send();
    alone.pass(2s);
    alone.cache.confirm(neighbour, FuzzClock::now());
    alone.pass(10s);
    check(alone.cache.probed.empty() && alone.cache.isReachable(neighbour, FuzzClock::now()),
          "advice during the five seconds: no probe is sent, and the neighbour is reachable");
    Ipv4Address const stranger{"192.0.2.99"};
    alone.cache.confirm(stranger, FuzzClock::now());
    check(!alone.cache.lookup(stranger).has_value()
            && !alone.cache.isReachable(stranger, FuzzClock::now()),
          "advice about a neighbour the cache does not have makes no entry");
}

// Section 7.3.3: "A Neighbor Cache entry enters the STALE state when created as a result of receiving packets other
// than solicited Neighbor Advertisements ... receipt of these link-layer addresses does not confirm reachability of
// the forward-direction path to that node."
void testANeighbourLearnedFromItsOwnQuestionStartsStale() {
    std::printf("the cache: a neighbour learned from its own question\n");
    Alone alone;
    alone.cache.learn(neighbour, neighbourMac, FuzzClock::now(), /*mayCreate=*/true);
    check(alone.known() && !alone.cache.isReachable(neighbour, FuzzClock::now()),
          "its hardware address is known, and nothing has confirmed that frames reach it");
    (void)alone.send();
    alone.pass(5100ms);
    check(alone.cache.probed.size() == 1,
          "so the first frame to it is followed by a probe five seconds later");
    // And hearing its question again is no answer to ours.
    alone.cache.learn(neighbour, neighbourMac, FuzzClock::now() + 2s, /*mayCreate=*/true);
    FuzzClock::advance(2s);
    check(!alone.cache.isReachable(neighbour, FuzzClock::now()),
          "its next question, a moment after our probe has gone unanswered, confirms nothing");
}

// Section 7.3.3: "should a cached link-layer address be modified due to receiving one of the above messages, the
// state SHOULD also be set to STALE to provide prompt verification that the path to the new link-layer address is
// working."
void testANeighbourAtANewHardwareAddressIsStaleAgain() {
    std::printf("the cache: a neighbour that moved\n");
    Alone alone;
    alone.resolve();
    alone.pass(2s);
    check(alone.cache.isReachable(neighbour, FuzzClock::now()),
          "precondition: the neighbour is reachable");
    MacAddress const moved{"02:00:00:00:00:77"};
    alone.cache.learn(neighbour, moved, FuzzClock::now(), /*mayCreate=*/true);
    check(alone.cache.lookup(neighbour) == moved
            && !alone.cache.isReachable(neighbour, FuzzClock::now()),
          "its announcement from another hardware address is taken, and nothing has confirmed that "
          "one");
}

// What the detection replaces: an entry in use no longer ends with its TTL - and the question to everybody that
// followed, with the frames of that moment parked, is gone. An entry nobody uses still ends.
void testANeighbourInUseDoesNotAgeOut() {
    std::printf("the cache: an entry's age\n");
    {
        Alone alone;
        alone.resolve();
        bool every = true;
        for(int second = 0; second < 200; ++second) {
            every = alone.send() && every;
            if(second % 10 == 0) { alone.cache.confirm(neighbour, FuzzClock::now()); }
            alone.pass(1s);
        }
        check(every && alone.cache.asked.size() == 1 && alone.cache.probed.empty(),
              "two hundred seconds of frames to a neighbour that is confirmed: every one sent, one "
              "question ever");
    }
    {
        Alone alone;
        alone.resolve();
        alone.pass(61s);
        check(!alone.known() && alone.cache.probed.empty(),
              "an entry nothing is sent to ends with its TTL, unprobed");
    }
}

// Section 7.3.3: "Upon entering the PROBE state, a node sends a unicast Neighbor Solicitation message to the
// neighbor" - whatever else is being asked. The records of questions are shared by every address; one-a-second to
// this neighbour is the limit, not a free record.
void testAProbeDoesNotWaitForARecord() {
    std::printf("the cache: a probe while every record of a question is taken\n");
    {
        Alone alone;
        alone.resolve();
        alone.pass(31s);
        alone.passFlooded(5100ms);
        check(alone.cache.probed.size() == 1 && alone.cache.probed.front().second == neighbourMac,
              "five seconds after the first frame to a stale neighbour the probe goes out all the "
              "same");
        alone.passFlooded(3s);
        check(
          !alone.known() && alone.cache.probed.size() == 3
            && alone.host.stats.neighborProbesSent == 3
            && alone.host.stats.neighborUnreachable == 1,
          "three probes unanswered: the neighbour is dropped, though frames to it never stopped");
    }
    {
        Alone alone;
        // Another neighbour in the first place of the cache: the probe asked is this one's.
        alone.cache.insert(Ipv4Address{"192.0.2.61"},
                           MacAddress{"02:00:00:00:00:03"},
                           FuzzClock::now());
        alone.resolve();
        alone.pass(31s);
        alone.passFlooded(5100ms);
        check(alone.cache.probed.size() == 1
                && !alone.cache.askedRecently(neighbour, FuzzClock::now()),
              "precondition: the probe is out, and no record says the neighbour was asked");
        alone.cache.learn(neighbour, neighbourMac, FuzzClock::now(), /*mayCreate=*/false);
        alone.passFlooded(10s);
        check(alone.cache.isReachable(neighbour, FuzzClock::now())
                && alone.cache.probed.size() == 1,
              "its answer is the answer to that probe: the neighbour is reachable, nothing more is "
              "asked");
    }
    {
        Alone alone;
        alone.resolve();
        alone.pass(31s);
        (void)alone.send();
        alone.pass(2s);
        alone.cache.learn(neighbour, neighbourMac, FuzzClock::now(), /*mayCreate=*/false);
        check(!alone.cache.isReachable(neighbour, FuzzClock::now()),
              "an announcement while the first probe is still due (DELAY) confirms nothing: nobody "
              "asked");
        alone.pass(3100ms);
        check(alone.cache.probed.size() == 1, "and the probe goes out when it is due");
    }
    {
        Alone alone;
        alone.resolve();
        alone.pass(31s);
        (void)alone.send();
        alone.pass(4900ms);
        (void)alone.cache.probeLastHeard(FuzzClock::now());
        alone.pass(200ms);
        check(alone.cache.asked.size() == 2 && alone.cache.probed.empty(),
              "the silent-link watch asked for the neighbour a moment before the probe was due: it "
              "is held");
        alone.pass(900ms);
        check(alone.cache.probed.size() == 1, "a second after that question the probe goes out");
        auto const limited = alone.host.stats.neighborSolicitsLimited;
        (void)alone.cache.probeLastHeard(FuzzClock::now());
        check(alone.cache.asked.size() == 2
                && alone.host.stats.neighborSolicitsLimited == limited + 1,
              "and it took the record: a question for the neighbour right after it is held back");
        alone.pass(2100ms);
        check(alone.known() && alone.cache.probed.size() == 3,
              "the probe held back was not counted: three still go out before the neighbour is "
              "dropped");
    }
}

// RFC 9293 section 3.8.3 (b): TCP's word that nothing answers. The neighbour is asked at once, whatever confirmed it
// last, and used meanwhile.
void testDoubtFromAboveAsksAtOnce() {
    std::printf("the cache alone: doubt from above\n");
    {
        Alone alone;
        alone.resolve();
        alone.pass(1s);
        alone.cache.doubt(neighbour, FuzzClock::now());
        alone.pass(100ms);
        check(alone.cache.probed == std::vector{std::pair{neighbour, neighbourMac}} && alone.cache.asked.size() == 1,
              "a second after a confirmation: a probe to its own hardware address, no question to everybody");
        check(alone.send(), "a frame to it goes out meanwhile");
        alone.cache.learn(neighbour, neighbourMac, FuzzClock::now());
        alone.pass(29s);
        check(alone.cache.probed.size() == 1 && alone.known()
                && alone.cache.isReachable(neighbour, FuzzClock::now()),
              "its answer is a confirmation like any other: not asked again");
    }
    {
        // Many connections, each with its own timer.
        Alone alone;
        alone.resolve();
        alone.pass(1s);
        std::array<std::size_t, 4> after{};
        for(auto& probes : after) {
            for(int step = 0; step < 10; ++step) {
                alone.cache.doubt(neighbour, FuzzClock::now());
                alone.pass(100ms);
            }
            probes = alone.cache.probed.size();
        }
        check(after == std::array<std::size_t, 4>{1, 2, 3, 3},
              "doubted ten times a second: one probe a second, three of them");
        check(!alone.known() && alone.host.stats.neighborUnreachable == 1,
              "and doubt does not keep it: unanswered, it is dropped after the third");
        alone.cache.doubt(neighbour, FuzzClock::now());
        alone.pass(5s);
        check(alone.cache.probed.size() == 3 && !alone.known(),
              "doubt about one the cache does not have makes no entry");
    }
    {
        // Stale and in use: the five seconds wait for a confirmation from above, and the opposite came.
        Alone alone;
        alone.resolve();
        alone.pass(31s);
        (void)alone.send();
        alone.pass(2s);
        check(alone.cache.probed.empty(),
              "precondition: two of the five seconds before the first probe are over");
        alone.cache.doubt(neighbour, FuzzClock::now());
        alone.pass(100ms);
        check(alone.cache.probed.size() == 1, "doubt then: the first probe goes out at once");
    }
    {
        // Doubted once, the entry stands on probes; none is counted while the link takes none (service()).
        Alone alone;
        alone.resolve();
        alone.pass(20s);
        alone.cache.takesProbes = false;
        alone.cache.doubt(neighbour, FuzzClock::now());
        alone.pass(10900ms);
        bool const kept = alone.known();
        alone.pass(200ms);
        check(kept && !alone.known(),
              "a link that takes no probe: the entry goes eleven seconds after the doubt");
    }
    {
        // The same, and doubted every second meanwhile: what the entry is given up by counts from the first doubt.
        Alone alone;
        alone.resolve();
        alone.pass(20s);
        alone.cache.takesProbes = false;
        for(int second = 0; second < 10; ++second) {
            alone.cache.doubt(neighbour, FuzzClock::now());
            alone.pass(1s);
        }
        alone.cache.doubt(neighbour, FuzzClock::now());
        alone.pass(900ms);
        bool const kept = alone.known();
        alone.pass(200ms);
        check(kept && !alone.known(), "nor does doubt repeated on such a link keep it any longer");
    }
}

// ---- a whole stack -----------------------------------------------------------------------------------------

using ReachTraits = FuzzTraits;

static_assert(ResolvedTraits<BaseNetTraits>::neighborReachability,
              "the detection is on unless a configuration turns it off");

struct ReachConfig {
    using Traits = ReachTraits;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "reach";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

Ipv6Address const neighbour6{"fe80::2"};

struct Board {
    using Stack = NetStack<FuzzClock, ReachConfig>;

    Stack                               stack;
    std::vector<std::vector<std::byte>> frames;

    Board() : stack{NetFuzz::testKey(0x4e0d)} {
        FuzzClock::reset();
        FuzzClock::advance(1s);
        stack.host.packetSink    = PacketSink<ReachTraits>::template bind<&Board::sink>(*this);
        stack.host.ip            = ReachConfig::ipConfig.ownIp;
        stack.host.gateway       = ReachConfig::ipConfig.gateway;
        stack.host.subnet        = ReachConfig::ipConfig.subnetMask;
        stack.host.mac           = ReachConfig::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        // Known, and confirmed by nothing: as a neighbour is whose hardware address came with its own question.
        stack.arp.insert(neighbour, neighbourMac, FuzzClock::now());
        stack.ndp.insert(neighbour6, neighbourMac, FuzzClock::now());
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    bool sink(Packet<ReachTraits>&& frame) {
        auto const data = frame.data();
        frames.emplace_back(data.begin(), data.end());
        return true;
    }

    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 10ms) {
            FuzzClock::advance(10ms);
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
        }
    }

    // The ARP requests among the frames sent (RFC 826: hardware type 1, protocol 0x0800, operation 1 at octet 6
    // of the packet; the target protocol address at octet 24) for `target`, as their Ethernet destinations.
    [[nodiscard]] std::vector<MacAddress> arpRequestsFor(Ipv4Address target) const {
        std::vector<MacAddress> destinations;
        for(auto const& kept : frames) {
            auto const frame = std::span<std::byte const>{kept};
            if(frame.size() < 14 + 28 || loadBigEndian<std::uint16_t>(frame, 12) != 0x0806) {
                continue;
            }
            if(loadBigEndian<std::uint16_t>(frame, 14 + 6) != 1) { continue; }
            if(!std::ranges::equal(frame.subspan(14 + 24, 4), target.octets)) { continue; }
            MacAddress to{};
            std::ranges::copy(frame.first(6), to.octets.begin());
            destinations.push_back(to);
        }
        return destinations;
    }
};

MacAddress const everybody{"ff:ff:ff:ff:ff:ff"};

// RFC 1122 section 2.3.2.1 (2): "Unicast Poll -- Actively poll the remote host by periodically sending a
// point-to-point ARP Request to it, and delete the entry if no ARP Reply is received from N successive polls."
void testTheArpProbeIsARequestToTheNeighbourAlone() {
    std::printf("a stack: the probe over IPv4\n");
    Board                          board;
    auto                           socket = board.stack.openUdp(5000, PortClass::service);
    std::array<std::byte, 8> const datagram{};
    (void)socket.sendTo(UdpEndpoint{IpAddr{neighbour}, 9}, std::span<std::byte const>{datagram});
    board.run(4900ms);
    check(board.arpRequestsFor(neighbour).empty(),
          "a datagram to a stale neighbour: nothing is asked for five seconds");
    board.run(300ms);
    auto const probes = board.arpRequestsFor(neighbour);
    check(probes.size() == 1 && probes.front() == neighbourMac,
          "then an ARP request for it goes to its own hardware address, not to everybody");
    board.run(4s);
    auto const all = board.arpRequestsFor(neighbour);
    check(all.size() == 3
            && std::ranges::none_of(all, [](MacAddress const& to) { return to == everybody; })
            && !board.stack.arp.lookup(neighbour).has_value()
            && board.stack.host.stats.neighborUnreachable == 1,
          "three of them unanswered, a second apart, and the neighbour is dropped");
}

// RFC 4861 section 7.3.3: "a unicast Neighbor Solicitation message to the neighbor using the cached link-layer
// address". Section 4.3: type 135, the target at octet 8 of the message; section 7.1.1: hop limit 255; the source
// link-layer address option (type 1) "SHOULD be included in unicast solicitations".
void testTheProbeOverIpv6IsASolicitationToTheNeighbourAlone() {
    std::printf("a stack: the probe over IPv6\n");
    Board                          board;
    auto                           socket = board.stack.openUdp(5000, PortClass::service);
    std::array<std::byte, 8> const datagram{};
    (void)socket.sendTo(UdpEndpoint{IpAddr{neighbour6}, 9}, std::span<std::byte const>{datagram});
    board.run(5200ms);
    std::size_t probes  = 0;
    bool        unicast = true;
    for(auto const& kept : board.frames) {
        auto const frame = std::span<std::byte const>{kept};
        if(frame.size() < 14 + 40 + 24 || loadBigEndian<std::uint16_t>(frame, 12) != 0x86dd) {
            continue;
        }
        if(frame[14 + 6] != std::byte{58} || frame[14 + 40] != std::byte{135}) { continue; }
        if(!std::ranges::equal(frame.subspan(14 + 40 + 8, 16), neighbour6.bytes)) { continue; }
        ++probes;
        unicast = unicast && std::ranges::equal(frame.first(6), neighbourMac.octets)
               && std::ranges::equal(frame.subspan(14 + 24, 16), neighbour6.bytes)
               && frame[14 + 7] == std::byte{255} && frame.size() >= 14 + 40 + 32
               && frame[14 + 40 + 24] == std::byte{1}
               && std::ranges::equal(frame.subspan(14 + 40 + 26, 6), ReachConfig::mac.octets);
    }
    check(probes == 1 && unicast,
          "five seconds after a datagram to a stale neighbour: one solicitation, to its own "
          "address and hardware "
          "address, hop limit 255, with ours as an option");
}

// An ARP packet of the neighbour (RFC 826: hardware type 1, protocol 0x0800, their lengths, the operation - 1 a
// request, 2 a reply -, the sender's hardware and protocol address, the target's), to our hardware address.
void hearArp(Board&            board,
             std::uint16_t     operation,
             Ipv4Address       target,
             MacAddress const& sender = neighbourMac) {
    std::array<std::byte, 60> frame{};
    auto const                out = std::span<std::byte>{frame};
    std::ranges::copy(ReachConfig::mac.octets, out.begin());
    std::ranges::copy(sender.octets, out.begin() + 6);
    storeBigEndian<std::uint16_t>(out, 12, 0x0806);
    auto const arp = out.subspan(14);
    storeBigEndian<std::uint16_t>(arp, 0, 1);
    storeBigEndian<std::uint16_t>(arp, 2, 0x0800);
    arp[4] = std::byte{6};
    arp[5] = std::byte{4};
    storeBigEndian<std::uint16_t>(arp, 6, operation);
    std::ranges::copy(sender.octets, arp.begin() + 8);
    std::ranges::copy(neighbour.octets, arp.begin() + 14);
    std::ranges::copy(target.octets, arp.begin() + 24);
    NetFuzz::receiveAccounted(board.stack, out, FuzzClock::now());
}

// A neighbour discovery message of the neighbour to our link-local address (RFC 4861 sections 4.3 and 4.4: the flags
// at octet 4, the target at octet 8, one link-layer address option of eight octets).
void hearNdp(Board&             board,
             std::uint8_t       type,
             std::byte          flags,
             Ipv6Address const& target,
             std::uint8_t       option,
             MacAddress const&  sender = neighbourMac) {
    constexpr std::size_t                 size = 32;
    std::array<std::byte, 14 + 40 + size> frame{};
    auto const                            out = std::span<std::byte>{frame};
    std::ranges::copy(ReachConfig::mac.octets, out.begin());
    std::ranges::copy(sender.octets, out.begin() + 6);
    storeBigEndian<std::uint16_t>(out, 12, 0x86dd);
    auto const header = out.subspan(14);
    header[0]         = std::byte{0x60};
    storeBigEndian<std::uint16_t>(header, 4, static_cast<std::uint16_t>(size));
    header[6] = std::byte{58};
    header[7] = std::byte{255};
    std::ranges::copy(neighbour6.bytes, header.begin() + 8);
    std::ranges::copy(board.stack.host.v6LinkLocal.bytes, header.begin() + 24);
    auto const body = header.subspan(40);
    body[0]         = static_cast<std::byte>(type);
    body[4]         = flags;
    std::ranges::copy(target.bytes, body.begin() + 8);
    body[24] = static_cast<std::byte>(option);
    body[25] = std::byte{1};
    std::ranges::copy(sender.octets, body.begin() + 26);
    storeBigEndian<std::uint16_t>(body,
                                  2,
                                  l4ChecksumIp(IpAddr{neighbour6},
                                               IpAddr{board.stack.host.v6LinkLocal},
                                               58,
                                               std::span<std::byte const>{body}));
    NetFuzz::receiveAccounted(board.stack, out, FuzzClock::now());
}

constexpr std::byte solicitedFlag{0x40};
constexpr std::byte overrideFlag{0x20};

// The stale neighbour in use is probed, and says `say` twice a second meanwhile, as a host would that hears us and is
// not reached by us: whether that ends the probing.
template<typename Say>
void whileItIsProbed(std::string const& what,
                     IpAddr const&      to,
                     bool               confirms,
                     Say&&              say) {
    Board                          board;
    auto                           socket = board.stack.openUdp(5000, PortClass::service);
    std::array<std::byte, 8> const datagram{};
    (void)socket.sendTo(UdpEndpoint{to, 9}, std::span<std::byte const>{datagram});
    board.run(5100ms);
    auto const& stats  = board.stack.host.stats;
    bool const  probed = stats.neighborProbesSent == 1;
    for(int i = 0; i < 8; ++i) {
        say(board);
        board.run(500ms);
    }
    // Its next question makes a new entry of it, unconfirmed: what tells is that the old one was given up.
    check(probed && stats.neighborProbesSent == (confirms ? 1U : 3U)
            && stats.neighborUnreachable == (confirms ? 0U : 1U),
          what + (confirms ? " ends the probing" : " does not: three probes, and it is dropped"));
}

// Section 7.3.1: "receipt of unsolicited Neighbor Advertisements and Router Advertisements ... confirms only the
// one-way path from the sender to the recipient node ... Consequently, receipt of such messages MUST NOT be treated
// as a positive reachability confirmation". Whatever is asked at that moment: only the answer to a question tells
// that the question arrived. For ARP that is a reply to our address (Linux v6.12, arp_process: any other packet
// makes the entry stale, NUD_STALE, and a stale one with the same address leaves a probe to run on).
void testOnlyAnAnswerConfirms() {
    std::printf("a stack: what a neighbour says while it is asked\n");
    IpAddr const      v4{neighbour};
    IpAddr const      v6{neighbour6};
    Ipv4Address const ours = ReachConfig::ipConfig.ownIp;
    whileItIsProbed("an ARP request for our address", v4, false, [&](Board& board) {
        hearArp(board, 1, ours);
    });
    whileItIsProbed("an ARP reply that is for another", v4, false, [&](Board& board) {
        hearArp(board, 2, neighbour);
    });
    whileItIsProbed("an ARP reply to us", v4, true, [&](Board& board) { hearArp(board, 2, ours); });
    whileItIsProbed("a Neighbor Solicitation for our address", v6, false, [&](Board& board) {
        hearNdp(board, 135, std::byte{}, board.stack.host.v6LinkLocal, 1);
    });
    whileItIsProbed("an advertisement without the Solicited flag", v6, false, [&](Board& board) {
        hearNdp(board, 136, overrideFlag, neighbour6, 2);
    });
    whileItIsProbed("an advertisement with it", v6, true, [&](Board& board) {
        hearNdp(board, 136, solicitedFlag | overrideFlag, neighbour6, 2);
    });
    Board board;
    hearArp(board, 2, ReachConfig::ipConfig.ownIp);
    hearNdp(board, 136, solicitedFlag | overrideFlag, neighbour6, 2);
    check(!board.stack.arp.isReachable(neighbour, FuzzClock::now())
            && !board.stack.ndp.isReachable(neighbour6, FuzzClock::now()),
          "an answer to a question nobody asked confirms nothing");
}

// Section 7.2.5: "If the Override flag is clear and the supplied link-layer address differs from that in the cache
// ... If the state of the entry is REACHABLE, set it to STALE, but do not update the entry in any other way."
void testAnotherAddressWithoutOverrideAsksAgain() {
    std::printf("a stack: a second hardware address without the Override flag\n");
    MacAddress const               other{"02:00:00:00:00:66"};
    Board                          board;
    auto                           socket = board.stack.openUdp(5000, PortClass::service);
    std::array<std::byte, 8> const datagram{};
    board.stack.ndp.confirm(neighbour6, FuzzClock::now());
    hearNdp(board, 136, overrideFlag, neighbour6, 2);
    check(board.stack.ndp.isReachable(neighbour6, FuzzClock::now()),
          "its own address once more leaves a reachable neighbour reachable");
    hearNdp(board, 136, std::byte{}, neighbour6, 2, other);
    check(board.stack.ndp.lookup(neighbour6) == neighbourMac
            && !board.stack.ndp.isReachable(neighbour6, FuzzClock::now()),
          "another one is not taken, and the one that is there is no longer sure");
    (void)socket.sendTo(UdpEndpoint{IpAddr{neighbour6}, 9}, std::span<std::byte const>{datagram});
    board.run(5100ms);
    check(board.stack.host.stats.neighborProbesSent == 1,
          "so the next frame to it is followed by a probe");
    hearNdp(board, 136, std::byte{}, neighbour6, 2, other);
    board.run(4s);
    check(board.stack.host.stats.neighborProbesSent == 3
            && !board.stack.ndp.lookup(neighbour6).has_value(),
          "and once more while it is probed does not end that");
}

constexpr std::uint16_t listening = 8080;
constexpr std::uint16_t peerPort  = 40000;

// RFC 4861 section 7.3.1: "receipt of a (new) acknowledgment indicates that previously sent data reached the
// peer". A connection whose data is acknowledged asks its neighbour nothing; one whose data is not, does.
void testAcknowledgedDataSparesTheProbe() {
    std::printf("a stack: TCP's acknowledgements\n");
    for(bool const acknowledged : {true, false}) {
        Board board;
        (void)board.stack.tcpListen(listening);
        auto* const connection = establish(board.stack, listening, peerPort);
        if(connection == nullptr) {
            check(false, "the harness has a connection");
            return;
        }
        std::uint32_t const             first = connection->sndNxt.value();
        std::uint32_t                   sent  = 0;
        std::array<std::byte, 10> const data{};
        // Forty seconds: ten octets a second, each acknowledged by the peer - or none of them.
        for(int second = 0; second < 40 && !connection->closed(); ++second) {
            sent += static_cast<std::uint32_t>(connection->send(std::span<std::byte const>{data}));
            board.run(200ms);
            if(acknowledged) {
                auto ack = segment(peerPort, listening, 1001, first + sent, tcp_flag::ack, 65535);
                deliver(board.stack, ack);
            }
            board.run(800ms);
        }
        auto const probes = board.arpRequestsFor(neighbour).size();
        if(acknowledged) {
            check(sent == 400 && probes == 0 && board.stack.host.stats.neighborProbesSent == 0
                    && board.stack.arp.isReachable(neighbour, FuzzClock::now()),
                  "forty seconds of data the peer acknowledges: the neighbour is reachable and was "
                  "asked nothing");
        } else {
            check(probes >= 1,
                  "the control - data the peer does not acknowledge: the neighbour is probed ("
                    + std::to_string(probes) + " requests)");
        }
    }
}

// The advice is about the next hop: for a peer behind the gateway it is the gateway that carried the data.
void testAdviceAboutAPeerBehindTheGatewayIsAboutTheGateway() {
    std::printf("a stack: the next hop\n");
    Board             board;
    Ipv4Address const gateway{"192.0.2.1"};
    Ipv4Address const farAway{"198.51.100.7"};
    board.stack.arp.insert(gateway, MacAddress{"02:00:00:00:00:aa"}, FuzzClock::now());
    board.stack.ipv4.confirmReachable(farAway, FuzzClock::now());
    check(board.stack.arp.isReachable(gateway, FuzzClock::now())
            && !board.stack.arp.isReachable(neighbour, FuzzClock::now()),
          "advice about an address off the link confirms the gateway, and nobody else");
    board.stack.ipv4.confirmReachable(neighbour, FuzzClock::now());
    check(board.stack.arp.isReachable(neighbour, FuzzClock::now()),
          "advice about a neighbour confirms that neighbour");
    check(!board.stack.ndp.isReachable(neighbour6, FuzzClock::now()),
          "precondition: its IPv6 address is unconfirmed");
    board.stack.ipv6.confirmReachable(neighbour6, FuzzClock::now());
    check(board.stack.ndp.isReachable(neighbour6, FuzzClock::now()),
          "and over IPv6 the same, in that family's cache");

    // Doubt goes the same way.
    Ipv6Address const router6{"fe80::1"};
    Ipv6Address const farAway6{"2001:db8:1::7"};
    board.stack.host.v6Router = router6;
    board.stack.ndp.insert(router6, MacAddress{"02:00:00:00:00:aa"}, FuzzClock::now());
    board.stack.ipv6.confirmReachable(farAway6, FuzzClock::now());
    check(board.stack.ndp.isReachable(router6, FuzzClock::now()),
          "precondition: the router is confirmed over IPv6");
    board.stack.ipv4.doubtReachable(farAway, FuzzClock::now());
    board.stack.ipv6.doubtReachable(farAway6, FuzzClock::now());
    check(
      !board.stack.arp.isReachable(gateway, FuzzClock::now())
        && board.stack.arp.isReachable(neighbour, FuzzClock::now())
        && !board.stack.ndp.isReachable(router6, FuzzClock::now())
        && board.stack.ndp.isReachable(neighbour6, FuzzClock::now()),
      "doubt about an address off the link is about the gateway, and over IPv6 about the router");
}

// The peer of one connection, at one hardware address at a time: it takes what is sent there, and acknowledges it, and
// answers the questions about its address that reach it (NeighborResponder). `nextHop` is the station that moves: the
// peer, or the gateway in front of it.
struct Station {
    static constexpr MacAddress newMac{"02:00:00:00:00:77"};

    Board&                     board;
    IpAddr                     nextHop;
    NetFuzz::NeighborResponder answers{};
    MacAddress                 mac{peerMac};
    std::size_t                seen{0};
    std::uint32_t              have{0};         // the next octet the peer expects
    bool                       silent{false};   // takes what comes, and acknowledges nothing
    // Others talk on the link, as on any LAN. Alone on it, the stack takes the silence for its own receive path's and
    // asks for the neighbour it heard from last (LinkSilence.hpp): the peer is found that way, half a minute later.
    bool company{true};

    Station(Board&        board_,
            IpAddr const& nextHop_)
      : board{board_}
      , nextHop{nextHop_} {
        answers.answerFor(nextHop, mac);
        hearAnother();
    }

    // A frame of another station: a question about a third.
    void hearAnother() {
        std::array<std::byte, 60> frame{};
        std::ranges::copy(everybody.octets, frame.begin());
        frame[6]  = std::byte{2};
        frame[11] = std::byte{0x99};
        storeBigEndian<std::uint16_t>(frame, 12, 0x0806);
        auto const arp = std::span<std::byte>{frame}.subspan(14);
        storeBigEndian<std::uint16_t>(arp, 0, 1);
        storeBigEndian<std::uint16_t>(arp, 2, 0x0800);
        arp[4] = std::byte{6};
        arp[5] = std::byte{4};
        storeBigEndian<std::uint16_t>(arp, 6, 1);
        std::ranges::copy(std::span{frame}.subspan(6, 6), arp.begin() + 8);
        std::ranges::copy(Ipv4Address{"192.0.2.99"}.octets, arp.begin() + 14);
        std::ranges::copy(Ipv4Address{"192.0.2.98"}.octets, arp.begin() + 24);
        NetFuzz::receiveAccounted(board.stack, std::span<std::byte>{frame}, FuzzClock::now());
    }

    // Without a word.
    void move() {
        mac = newMac;
        answers.answerFor(nextHop, mac);
    }

    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 10ms) {
            board.run(10ms);
            if(company && FuzzClock::now().time_since_epoch() % 1s < 10ms) { hearAnother(); }
            for(; seen < board.frames.size(); ++seen) {
                auto const& frame = board.frames[seen];
                answers.look(frame);
                if(!std::ranges::equal(std::span{frame}.first(6), mac.octets)) { continue; }
                auto const sent = lastTcpSegment(frame);
                if(!sent || silent) { continue; }
                // A keepalive is one octet behind (RFC 9293 section 3.8.4): answered, like data taken.
                bool const taken = sent->payloadSize != 0 && sent->seq == have;
                if(taken) { have += static_cast<std::uint32_t>(sent->payloadSize); }
                if(taken || sent->seq == have - 1) { acknowledge(); }
            }
            answers.answer(board.stack);
        }
    }

    void acknowledge() {
        auto ack = segment(peerPort, listening, 1001, have, tcp_flag::ack, 65535);
        deliver(board.stack, ack);
    }
};

// A peer whose hardware address changed without a word - its card was swapped, its address went to another machine, a
// corrupted ARP reply was believed (NeighborCache.md) - answers whoever asks for it and gets nothing that is sent to
// the address it had. RFC 9293 section 3.8.3 (b), MUST-20: "When the number of transmissions of the same segment
// reaches or exceeds threshold R1, pass negative advice [...] to the IP layer". Without it nothing asks here: the
// retransmissions of the first 30 s find an entry the last acknowledgement confirmed, the one after them starts the
// five seconds before the first probe, and none is left when the three probes are over. (Nothing else is sent to the
// peer: a frame of another service 30 s after the change begins the detection early enough for the last one.)
void testAConnectionOutlivesANewHardwareAddress() {
    std::printf("a stack: the peer of a connection at a new hardware address\n");
    enum class Way { v4, v6, gateway, alone };
    for(auto const way : {Way::v4, Way::v6, Way::gateway, Way::alone}) {
        for(bool const moves : {false, true}) {
            peerOverIpv6 = way == Way::v6;
            Board board;
            meet(board.stack);
            IpAddr nextHop = inFamily(peerIp);
            if(way == Way::gateway) {
                // 192.0.2.48/29: the peer is not on it, the gateway is.
                Ipv4Address const gateway{"192.0.2.49"};
                board.stack.host.subnet  = "255.255.255.248"_subnet_mask;
                board.stack.host.gateway = Gateway{gateway};
                board.stack.arp.insert(gateway, peerMac, FuzzClock::now());
                nextHop = IpAddr{gateway};
            }
            (void)board.stack.tcpListen(listening);
            auto* const connection = establish(board.stack, listening, peerPort);
            if(connection == nullptr) {
                peerOverIpv6 = false;
                check(false, "the harness has a connection");
                return;
            }
            Station station{board, nextHop};
            station.have              = connection->sndNxt.value();
            station.company           = way != Way::alone;
            std::uint32_t const first = station.have;

            std::array<std::byte, 10> const data{};
            (void)connection->send(std::span<std::byte const>{data});
            station.run(100ms);
            bool const confirmed = station.have == first + 10;
            if(moves) { station.move(); }
            (void)connection->send(std::span<std::byte const>{data});
            std::chrono::milliseconds took{0};
            while(station.have != first + 20 && !connection->closed() && took < 200s) {
                station.run(10ms);
                took += 10ms;
            }
            bool const taken = station.have == first + 20;
            station.run(1s);
            std::string const where = way == Way::v4      ? "IPv4"
                                    : way == Way::v6      ? "IPv6"
                                    : way == Way::gateway ? "a gateway"
                                                          : "alone on the link";
            check(confirmed && taken && !connection->closed()
                    && connection->sndUna == connection->sndNxt && took <= (moves ? 10s : 100ms),
                  where
                    + (moves ? ", moved: found, and the connection goes on ("
                             : ", the control, not moved (")
                    + (taken ? "taken" : "given up") + " after " + std::to_string(took.count())
                    + " ms)");
        }
    }
    peerOverIpv6 = false;
}

// The same with nothing in flight. The keepalive probes (RFC 9293 section 3.8.4) are what a connection asks its peer
// with then, 30 s after it was heard last and four of them 5 s apart; what another connection had acknowledged in
// between keeps the entry unasked for longer than they last.
void testAnIdleConnectionOutlivesANewHardwareAddress() {
    std::printf("a stack: the peer of an idle connection at a new hardware address\n");
    for(bool const moves : {false, true}) {
        Board board;
        meet(board.stack);
        (void)board.stack.tcpListen(listening);
        auto* const connection = establish(board.stack, listening, peerPort);
        if(connection == nullptr) {
            check(false, "the harness has a connection");
            return;
        }
        Station station{board, IpAddr{peerIp}};
        station.have = connection->sndNxt.value();
        station.run(29s);
        // Another connection to the same peer has something acknowledged.
        board.stack.ipv4.confirmReachable(peerIp, FuzzClock::now());
        if(moves) { station.move(); }
        auto const asked = board.arpRequestsFor(peerIp).size();
        station.run(5s);
        if(!moves) {
            check(board.stack.host.stats.tcpKeepaliveProbes == 1
                    && board.arpRequestsFor(peerIp).size() == asked,
                  "the control, not moved: the first probe is answered, nobody is asked about it");
        }
        station.run(35s);
        check(!connection->closed(),
              std::string{moves ? "moved" : "the control, not moved"}
                + ": the connection is there 40 s later ("
                + std::to_string(board.stack.host.stats.tcpKeepaliveProbes) + " keepalive probes)");
    }
}

// A peer that is there and acknowledges nothing - busy, or its acknowledgements are lost: asked, it answers, and stays
// known. Every retransmission leaves for it when it is due, none waits behind a question.
void testAPeerThatIsOnlySlowStaysKnown() {
    std::printf("a stack: a peer that acknowledges late\n");
    Board board;
    meet(board.stack);
    (void)board.stack.tcpListen(listening);
    auto* const connection = establish(board.stack, listening, peerPort);
    if(connection == nullptr) {
        check(false, "the harness has a connection");
        return;
    }
    Station station{board, IpAddr{peerIp}};
    station.have   = connection->sndNxt.value();
    station.silent = true;
    board.stack.ipv4.confirmReachable(peerIp, FuzzClock::now());
    std::array<std::byte, 10> const data{};
    (void)connection->send(std::span<std::byte const>{data});
    auto const& stats = board.stack.host.stats;
    bool        known = true;
    // Two timeouts in a row are over, the third comes 1.4 s after the data left.
    station.run(1300ms);
    check(connection->retries == 2 && board.arpRequestsFor(peerIp).empty(),
          "nothing is asked before the third timeout");
    for(int step = 0; step < 187; ++step) {
        station.run(100ms);
        known = known && board.stack.arp.lookup(peerIp) == std::optional{peerMac};
    }
    std::size_t copies = 0;
    for(auto const& frame : board.frames) {
        auto const sent = lastTcpSegment(frame);
        if(sent && sent->payloadSize == data.size()
           && std::ranges::equal(std::span{frame}.first(6), peerMac.octets))
        {
            ++copies;
        }
    }
    auto const asked = board.arpRequestsFor(peerIp);
    check(
      known && stats.neighborUnreachable == 0
        && std::ranges::all_of(asked, [](MacAddress const& to) { return to == peerMac; }),
      "twenty seconds without an acknowledgement: known all the time, and nobody else was asked");
    check(copies == 7 && connection->retries == 6 && stats.tcpRetransmitsStillParked == 0,
          "the data and six copies of it left for it, none was held back (" + std::to_string(copies)
            + ")");
    check(!asked.empty() && stats.tcpMssTrials == 1,
          "the third timeout asks the neighbour and puts the segment size on trial ("
            + std::to_string(asked.size()) + " questions)");
    station.silent = false;
    station.have += static_cast<std::uint32_t>(data.size());
    station.acknowledge();
    check(!connection->closed() && connection->sndUna == connection->sndNxt,
          "and the acknowledgement that comes in the end is taken");
}

// A peer that is gone, with everything the stack can have open to it: every connection's data and every half-open's
// SYN-ACK times out on a timer of its own, and all of them doubt the one neighbour.
void testManyConnectionsAskOnce() {
    std::printf("a stack: many connections to one peer that is gone\n");
    Board board;
    meet(board.stack);
    (void)board.stack.tcpListen(listening);
    std::array<std::byte, 10> const data{};
    std::size_t                     owners = 0;
    std::uint16_t                   port   = peerPort;
    // Each a little later than the one before: their timers are not in step.
    for(std::size_t i = 0; i < board.stack.tcp.conns.size(); ++i) {
        auto* const connection = establish(board.stack, listening, ++port);
        if(connection == nullptr) { break; }
        (void)connection->send(std::span<std::byte const>{data});
        board.run(30ms);
        ++owners;
    }
    for(std::size_t i = 0; i < board.stack.tcp.backlog.entries.size(); ++i) {
        auto syn = segment(++port, listening, 1000, 0, tcp_flag::syn, 65535);
        deliver(board.stack, syn);
        board.run(30ms);
        owners += findHalfOpen(board.stack, port, listening) != nullptr ? 1U : 0U;
    }
    board.stack.ipv4.confirmReachable(peerIp, FuzzClock::now());
    // Somebody else is there; the peer is not.
    Station others{board, IpAddr{Ipv4Address{"192.0.2.61"}}};
    others.silent         = true;
    auto        questions = board.arpRequestsFor(peerIp).size();
    std::size_t asked     = 0;
    auto        last      = FuzzClock::now() - 1h;
    bool        apart     = true;
    for(int step = 0; step < 3000; ++step) {
        others.run(10ms);
        auto const now = board.arpRequestsFor(peerIp).size();
        if(now == questions) { continue; }
        apart     = apart && now == questions + 1 && FuzzClock::now() - last >= 1s;
        asked     = asked + now - questions;
        questions = now;
        last      = FuzzClock::now();
    }
    check(owners > 4 && asked >= 3 && asked <= 30 && apart,
          std::to_string(owners) + " of them, thirty seconds: " + std::to_string(asked)
            + " questions, never two within a second");
}

// Nothing acknowledged yet: the answer to a peer's SYN goes to the address it had. The backlog sends the SYN-ACK again
// from its own timer (Tcp::retransmitHalfOpen).
void testAHandshakeOutlivesANewHardwareAddress() {
    std::printf("a stack: a SYN from a peer at a new hardware address\n");
    Board board;
    meet(board.stack);
    (void)board.stack.tcpListen(listening);
    board.stack.ipv4.confirmReachable(peerIp, FuzzClock::now());
    Station station{board, IpAddr{peerIp}};
    station.move();
    auto syn = segment(peerPort, listening, 1000, 0, tcp_flag::syn, 65535);
    deliver(board.stack, syn);
    std::chrono::milliseconds took{0};
    bool                      arrived = false;
    std::size_t               looked  = 0;
    while(!arrived && took < 300s && findHalfOpen(board.stack, peerPort, listening) != nullptr) {
        station.run(10ms);
        took += 10ms;
        for(; looked < board.frames.size(); ++looked) {
            auto const& frame = board.frames[looked];
            auto const  sent  = lastTcpSegment(frame);
            arrived           = arrived
                             || (sent && (sent->flags & tcp_flag::syn) != 0
                                 && std::ranges::equal(std::span{frame}.first(6), Station::newMac.octets));
        }
    }
    check(arrived && took <= 20s,
          std::string{arrived ? "the SYN-ACK reaches it" : "no SYN-ACK reached it"} + " after "
            + std::to_string(took.count()) + " ms");
}

}   // namespace

int main() {
    std::printf("neighbour unreachability detection\n");
    testAConfirmedNeighbourIsNotAsked();
    testAStaleNeighbourInUseIsProbedAndThenDropped();
    testAnAnswerToAProbeEndsTheProbing();
    testAdviceFromAboveSparesTheProbe();
    testANeighbourLearnedFromItsOwnQuestionStartsStale();
    testANeighbourAtANewHardwareAddressIsStaleAgain();
    testANeighbourInUseDoesNotAgeOut();
    testAProbeDoesNotWaitForARecord();
    testDoubtFromAboveAsksAtOnce();
    testTheArpProbeIsARequestToTheNeighbourAlone();
    testTheProbeOverIpv6IsASolicitationToTheNeighbourAlone();
    testOnlyAnAnswerConfirms();
    testAnotherAddressWithoutOverrideAsksAgain();
    testAcknowledgedDataSparesTheProbe();
    testAdviceAboutAPeerBehindTheGatewayIsAboutTheGateway();
    testAConnectionOutlivesANewHardwareAddress();
    testAnIdleConnectionOutlivesANewHardwareAddress();
    testAPeerThatIsOnlySlowStaysKnown();
    testManyConnectionsAskOnce();
    testAHandshakeOutlivesANewHardwareAddress();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

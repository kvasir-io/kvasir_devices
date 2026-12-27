// Deterministic tests for the two things that decide how a TCP stack behaves
// on a real, lossy path rather than on a quiet test link:
//
//   * congestion control (RFC 5681) - how much the sender is willing to have
//     in flight before the path has proven it can carry it
//   * out-of-order receive - whether a single lost segment costs one
//     retransmission or everything sent after it
//
// Both are invisible on a link that never drops anything, which is exactly why
// they need tests that create loss on purpose.

#include "HostEnvironment.hpp"
#include "TcpTestHelpers.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <string>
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

constexpr std::uint16_t serverPort = 8080;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};

std::vector<std::byte> segment(std::uint16_t              sport,
                               std::uint16_t              dport,
                               std::uint32_t              seq,
                               std::uint32_t              acknowledgment,
                               std::uint8_t               flags,
                               std::uint16_t              window,
                               std::span<std::byte const> payload = {}) {
    std::vector<std::byte> out(20 + payload.size());
    storeBigEndian<std::uint16_t>(out, 0, sport);
    storeBigEndian<std::uint16_t>(out, 2, dport);
    // The peer's numbers, wherever in the space this round puts them (TcpTestHelpers.hpp, peerShift).
    storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
    storeBigEndian<std::uint32_t>(out, 8, acknowledgment);
    out[12] = static_cast<std::byte>(5 << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, window);
    storeBigEndian<std::uint16_t>(out, 16, 0);
    storeBigEndian<std::uint16_t>(out, 18, 0);
    if(!payload.empty()) { std::memcpy(out.data() + 20, payload.data(), payload.size()); }
    return out;
}

template<typename Stack>
void deliver(Stack&                  stack,
             std::vector<std::byte>& seg) {
    // In the family this round runs in (TcpTestHelpers.hpp).
    IpAddr const src = KvasirTcpTest::inFamily(peerIp);
    IpAddr const dst = KvasirTcpTest::inFamily(ourIp);
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    std::span<std::byte> const view{seg.data(), seg.size()};
    storeBigEndian<std::uint16_t>(
      seg,
      16,
      l4ChecksumIp(src, dst, std::to_underlying(IpProto::tcp), std::span<std::byte const>{view}));
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view}, FuzzClock::now());
}

template<typename Stack>
auto* findConn(Stack&        stack,
               std::uint16_t remotePort) {
    for(auto& c : stack.tcp.conns) {
        if(c.state != TcpState::closed && c.remotePort == remotePort && c.localPort == serverPort) {
            return &c;
        }
    }
    return static_cast<decltype(&stack.tcp.conns[0])>(nullptr);
}

template<typename Stack>
auto* establish(Stack&        stack,
                std::uint16_t sport,
                std::uint32_t peerIss = 1000,
                std::uint16_t window  = 65535) {
    auto syn = segment(sport, serverPort, peerIss, 0, tcp_flag::syn, window);
    deliver(stack, syn);
    auto const next = NetFuzz::halfOpenAck(stack, sport);
    if(next) {
        auto ack = segment(sport, serverPort, peerIss + 1, *next, tcp_flag::ack, window);
        deliver(stack, ack);
    }
    return findConn(stack, sport);
}

std::vector<std::byte> filler(std::size_t n,
                              std::byte   value) {
    return std::vector<std::byte>(n, value);
}

// A SYN-ACK the driver will not take must be COUNTED, not merely logged.
//
// This is the failure `WiredNetTraits` warns about - the staging ring fills and
// "the first casualty is a SYN-ACK, so connections stop establishing at all
// rather than merely slowing down". It happened on a 10BASE-T1S link, and the
// only record was a log line: `report_syn_ack_dropped()`
// wrote to the log and incremented nothing. So the one symptom that says
// "connections are being refused by backpressure rather than by policy" was
// invisible to `metrics`, to the admin port and to every test - visible only
// with a debug probe attached, which is exactly what the admin port exists to
// avoid.
//
// From outside, a dropped SYN-ACK is indistinguishable from a device that is
// not listening. The counter is the difference.
void testASynAckLostToBackpressureIsCounted() {
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(31 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);

    check(stack.host.stats.tcpSynAckDropped == 0, "nothing dropped yet");
    // The refusal is said (Tcp::reportSynAckDropped) in this case only: taken below, a line no test expected
    // before it would be taken with it, and the same line in another case fails the program (the log gate).
    check(UcLogShim::unexpected() == 0,
          "before the refusal, no warning or error line no test expected");

    // The driver stops taking frames, and a client tries to connect.
    link.refuseFrames = true;
    auto syn          = segment(40200, serverPort, 5000, 0, tcp_flag::syn, 65535);
    deliver(stack, syn);
    stack.serviceFast(FuzzClock::now());

    check(link.refused > 0, "the link refused the frame (positive control)");
    check(stack.host.stats.tcpSynAckDropped > 0,
          "a SYN-ACK lost to backpressure is counted, not just logged");
    check(UcLogShim::taken("tcp: SYN-ACK could not be sent") == 1, "and said once");

    // And the counter is specific: once the link takes frames again, a second
    // connection attempt must not add to it.
    auto const dropped = static_cast<std::uint32_t>(stack.host.stats.tcpSynAckDropped);
    link.refuseFrames  = false;
    auto syn2          = segment(40201, serverPort, 6000, 0, tcp_flag::syn, 65535);
    deliver(stack, syn2);
    stack.serviceFast(FuzzClock::now());
    check(stack.host.stats.tcpSynAckDropped == dropped && UcLogShim::unexpected() == 0,
          "and a SYN-ACK that goes out does not count as dropped, nor is said to be");
}

// The TCP segments among the frames a link kept: (flags, payload bytes) each.
struct Sent {
    std::uint8_t flags;
    std::size_t  payload;
};

std::vector<Sent> tcpSegmentsIn(std::vector<std::vector<std::byte>> const& frames) {
    std::vector<Sent> segments;
    for(auto const& frame : frames) {
        if(auto const wire = KvasirTcpTest::lastTcpSegment(frame)) {
            segments.push_back(Sent{wire->flags, wire->payloadSize});
        }
    }
    return segments;
}

// A data segment the driver will not take owes the peer no acknowledgement.
//
// emit() marked an ACK as owed whenever a segment with the ACK flag failed to leave - and every data segment has
// it. So each time the staging ring refused a data segment, the next pass sent a pure ACK that repeated the last
// one: a frame that says nothing, into the very queue that was full, and to the peer a duplicate ACK (RFC 5681
// section 2: the same acknowledgement number and window, no data), three of which while it has data outstanding
// make it retransmit and halve its window. It showed as "TCP Dup ACK" in a capture of eight connections at once on
// a link that lost nothing.
void testADataSegmentHeldBackOwesNoAcknowledgement() {
    FuzzClock::reset();
    FuzzClock::advance(std::chrono::seconds{5});
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(41 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto* c = establish(stack, 40400);
    check(c != nullptr, "connection established");
    if(c == nullptr) { return; }
    stack.serviceFast(FuzzClock::now());
    auto const& stats = stack.host.stats;
    check(stats.tcpDelayedAcksSent == 0, "nothing is owed after the handshake");

    // The application has data; the driver takes no frame.
    auto const data = filler(300, std::byte{0x42});
    check(c->send(std::span<std::byte const>{data}) == data.size(), "300 bytes queued");
    link.refuseFrames = true;
    stack.serviceFast(FuzzClock::now());
    check(link.refused > 0 && stats.tcpSendBackpressure > 0,
          "the data segment was refused (positive control)");

    // The driver takes frames again: what leaves is the data, and nothing before it.
    link.refuseFrames = false;
    link.keepFrames   = true;
    link.frames.clear();
    stack.serviceFast(FuzzClock::now());
    auto const sent = tcpSegmentsIn(link.frames);
    check(!sent.empty() && sent.front().payload == data.size(),
          "the first frame out is the data segment");
    auto const pureAcks = std::ranges::count_if(sent, [](Sent const& one) {
        return one.payload == 0 && one.flags == tcp_flag::ack;
    });
    check(pureAcks == 0, "no pure ACK goes out: none was owed");
    check(stats.tcpDelayedAcksSent == 0, "and none is counted as a delayed ACK come due");
}

// The other half, which the rule above must not break: an acknowledgement that WAS owed and could not leave is
// sent on the next pass - not when the peer's next segment happens to remind us, and not when a delayed-ACK timer
// that was already running comes due.
void testAnAcknowledgementHeldBackIsSentOnTheNextPass() {
    FuzzClock::reset();
    FuzzClock::advance(std::chrono::seconds{5});
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(42 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto* c = establish(stack, 40401);
    check(c != nullptr, "connection established");
    if(c == nullptr) { return; }
    stack.serviceFast(FuzzClock::now());
    link.keepFrames = true;
    link.frames.clear();

    // Half the receive ring: under two segments' worth, so its acknowledgement is delayed (RFC 1122 4.2.3.2) and
    // a timer runs.
    std::size_t const half  = c->rx.freeSpace() / 2;
    auto const        bytes = filler(half, std::byte{0x33});
    auto first = segment(40401, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535, bytes);
    deliver(stack, first);
    check(tcpSegmentsIn(link.frames).empty() && c->ackDueAt != decltype(c->ackDueAt){},
          "the first segment's acknowledgement is delayed");

    // The other half fills the ring: that is acknowledged at once - and the driver takes no frame.
    link.refuseFrames = true;
    auto second       = segment(40401,
                                serverPort,
                                1001 + static_cast<std::uint32_t>(half),
                                c->sndNxt.value(),
                                tcp_flag::ack,
                                65535,
                                bytes);
    deliver(stack, second);
    check(link.refused == 1 && c->rx.freeSpace() == 0,
          "the acknowledgement of a full ring was refused");

    // The driver takes frames again; no time has passed, so the delay of the first segment has not run out.
    link.refuseFrames = false;
    stack.serviceFast(FuzzClock::now());
    auto const sent = tcpSegmentsIn(link.frames);
    check(sent.size() == 1 && sent.front().payload == 0 && sent.front().flags == tcp_flag::ack,
          "one pure ACK goes out on the next pass");
    auto const wire = KvasirTcpTest::lastTcpSegment(link.lastFrame);
    check(wire && wire->ack == 1001 + 2 * half, "acknowledging both segments");

    link.frames.clear();
    stack.serviceFast(FuzzClock::now());
    FuzzClock::advance(std::chrono::milliseconds{100});
    stack.serviceFast(FuzzClock::now());
    check(tcpSegmentsIn(link.frames).empty(),
          "and once it is away nothing more is sent, the old delay included");
}

// The same at the clock's epoch. "No acknowledgement pending" was written as that very instant, so an
// acknowledgement that came due exactly then - a refused one, retried "now", on a clock that has not moved yet -
// was one the stack never sent: the peer waited for its retransmission timer. No device's clock stands at its
// epoch when a frame arrives; every test's does, and the test above was written around that with a five-second
// step. The timers are an Instant now (Instant.hpp), whose "not set" is no instant a clock reaches.
void testAnAcknowledgementOwedAtTheClocksEpochIsSent() {
    FuzzClock::reset();   // and not a step from it
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(44 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto* c = establish(stack, 40403);
    check(c != nullptr, "connection established, with the clock at its epoch");
    if(c == nullptr) { return; }
    stack.serviceFast(FuzzClock::now());
    link.keepFrames = true;
    link.frames.clear();

    // A segment that fills the ring is acknowledged at once - and the driver takes no frame.
    link.refuseFrames = true;
    auto const bytes  = filler(c->rx.freeSpace(), std::byte{0x44});
    auto whole = segment(40403, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535, bytes);
    deliver(stack, whole);
    check(link.refused == 1 && c->rx.freeSpace() == 0,
          "the acknowledgement of a full ring was refused");

    link.refuseFrames = false;
    stack.serviceFast(FuzzClock::now());
    auto const sent = tcpSegmentsIn(link.frames);
    check(sent.size() == 1 && sent.front().payload == 0 && sent.front().flags == tcp_flag::ack,
          "it goes out on the next pass, the clock still at its epoch");
}

// A driver whose staging ring is full, until room() - what the stack sends meanwhile is refused.
template<typename Link>
struct FullRing {
    using Traits = typename std::remove_reference_t<decltype(std::declval<Link&>().stack)>::Traits;

    explicit FullRing(Link& to) : link{to} {
        link.stack.host.stagesInto(ring);
        while(ring.push(Kvasir::Net::Packet<Traits>{})) {}
        link.refuseFrames = true;
        link.refused      = 0;
    }

    // One frame left: the ring takes one again.
    void room() {
        ring.pop();
        link.refuseFrames = false;
        link.keepFrames   = true;
        link.frames.clear();
    }

    Link&                              link;
    Kvasir::Net::TxStagingRing<Traits> ring{};
};

template<typename Link>
FullRing(Link&) -> FullRing<Link>;

template<typename Link>
void passes(Link&                     link,
            std::chrono::milliseconds lasting) {
    for(auto gone = std::chrono::milliseconds{0}; gone < lasting;
        gone += std::chrono::milliseconds{1})
    {
        FuzzClock::advance(std::chrono::milliseconds{1});
        link.stack.serviceFast(FuzzClock::now());
    }
}

// The TCP segments that left with exactly these flags beside PSH.
template<typename Link>
std::ptrdiff_t segmentsWith(Link&        link,
                            std::uint8_t flags) {
    return std::ranges::count_if(tcpSegmentsIn(link.frames), [&](Sent const& one) {
        return (one.flags & ~tcp_flag::psh) == flags;
    });
}

// Our SYN found the staging ring full: it never was on the wire, nothing is lost and nothing to back off from. It goes
// with the first room, once - left to its timer it waited a second for a ring that was full for a millisecond.
void testARefusedSynGoesWithTheFirstRoom() {
    using namespace std::chrono_literals;
    FuzzClock::reset();
    FuzzClock::advance(5s);
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(47 + KvasirTcpTest::keySalt);
    KvasirTcpTest::meet(stack);
    FullRing full{link};
    auto*    c = stack.tcp.connect(KvasirTcpTest::inFamily(peerIp), 4000, FuzzClock::now());
    check(c != nullptr && link.refused == 1,
          "our SYN was refused by a full ring (positive control)");
    if(c == nullptr) { return; }
    passes(link, 200ms);
    check(link.refused == 1, "  while it is full none is built");
    full.room();
    stack.serviceFast(FuzzClock::now());
    check(segmentsWith(link, tcp_flag::syn) == 1, "a refused SYN goes with the first room");
    check(c->retries == 0 && c->rtoDeadline == FuzzClock::now() + c->rto
            && c->rttSentAt == FuzzClock::now(),
          "  it counts no try, and its timer and its round trip start as it leaves");
    passes(link, 500ms);
    check(segmentsWith(link, tcp_flag::syn) == 1, "  and it goes once");
}

// A simultaneous open (RFC 9293 section 3.5, figure 8): the peer's SYN crosses ours, and the SYN-ACK that answers it
// finds the ring full.
void testARefusedSynAckOfASimultaneousOpen() {
    using namespace std::chrono_literals;
    FuzzClock::reset();
    FuzzClock::advance(5s);
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(51 + KvasirTcpTest::keySalt);
    KvasirTcpTest::meet(stack);
    auto* c = stack.tcp.connect(KvasirTcpTest::inFamily(peerIp), 4000, FuzzClock::now());
    check(c != nullptr, "our SYN is out");
    if(c == nullptr) { return; }
    FullRing full{link};
    auto     syn = segment(4000, c->localPort, 1000, 0, tcp_flag::syn, 65535, {});
    deliver(stack, syn);
    check(c->state == TcpState::synReceived && link.refused != 0,
          "the SYN-ACK of a simultaneous open was refused by a full ring (positive control)");
    full.room();
    stack.serviceFast(FuzzClock::now());
    check(segmentsWith(link, tcp_flag::syn | tcp_flag::ack) == 1, "  it goes with the first room");
    passes(link, 500ms);
    check(segmentsWith(link, tcp_flag::syn | tcp_flag::ack) == 1, "  and it goes once");
}

// The timer's copy of a FIN refused, and then the first copy is acknowledged: nothing is owed any more, and no timer
// runs for it.
void testAFinAcknowledgedMeanwhileIsNotOwed() {
    using namespace std::chrono_literals;
    FuzzClock::reset();
    FuzzClock::advance(5s);
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(52 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto* c = establish(stack, 40415);
    check(c != nullptr, "connection established");
    if(c == nullptr) { return; }
    c->close();
    stack.serviceFast(FuzzClock::now());
    FullRing full{link};
    for(int i = 0; i < 5000 && stack.host.stats.tcpRetransmitTimeouts == 0; ++i) {
        passes(link, 1ms);
    }
    check(link.refused != 0, "the timer's copy of the FIN was refused (positive control)");
    auto ofTheFin
      = segment(40415, serverPort, 1001, c->finSeq.value() + 1U, tcp_flag::ack, 65535, {});
    deliver(stack, ofTheFin);
    check(c->state == TcpState::finWait2, "the first copy is acknowledged");
    full.room();
    passes(link, 50ms);
    check(segmentsWith(link, tcp_flag::fin | tcp_flag::ack) == 0 && !c->rtoRunning,
          "a FIN acknowledged meanwhile is not sent again, and no timer runs for it");
}

// Refused while the ring has room - no packet in the pool, a driver that takes none: no frame that leaves changes
// anything, so it is not offered on every pass. The timer's.
void testASynRefusedForAnotherReasonWaitsForItsTimer() {
    using namespace std::chrono_literals;
    FuzzClock::reset();
    FuzzClock::advance(5s);
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(48 + KvasirTcpTest::keySalt);
    KvasirTcpTest::meet(stack);
    link.refuseFrames = true;
    link.refused      = 0;
    auto* c           = stack.tcp.connect(KvasirTcpTest::inFamily(peerIp), 4000, FuzzClock::now());
    check(c != nullptr && link.refused == 1,
          "our SYN was refused, no ring full (positive control)");
    passes(link, 500ms);
    check(link.refused == 1, "it is not offered on every pass");
    link.refuseFrames = false;
    link.keepFrames   = true;
    link.frames.clear();
    passes(link, 600ms);
    check(segmentsWith(link, tcp_flag::syn) == 1, "  its timer sends it");
}

// Refused by the full ring first and owed; then the ring has room, and the driver takes none (or the pool has no
// packet): offered once for the room, not on every pass after that. From there on it is the timer's, as above.
void testAnOwedSynRefusedForAnotherReasonWaitsForItsTimer() {
    using namespace std::chrono_literals;
    FuzzClock::reset();
    FuzzClock::advance(5s);
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(53 + KvasirTcpTest::keySalt);
    KvasirTcpTest::meet(stack);
    FullRing full{link};
    auto*    c = stack.tcp.connect(KvasirTcpTest::inFamily(peerIp), 4000, FuzzClock::now());
    check(c != nullptr && link.refused == 1,
          "our SYN was refused by a full ring (positive control)");
    if(c == nullptr) { return; }
    full.room();
    link.refuseFrames = true;
    passes(link, 500ms);
    check(link.refused == 2,
          "the ring has room, the driver takes none: offered once more, not on every pass");
    link.refuseFrames = false;
    passes(link, 600ms);
    check(segmentsWith(link, tcp_flag::syn) == 1, "  its timer sends it");
}

// Our FIN the same, wherever it was refused: the first copy, alone or behind data on its way; the timer's; behind the
// data that a path-MTU report sends again; behind the data that is repaired after a timeout, made before the timeout -
// the repair's then - or while the repair goes on, which ends below it.
void testARefusedFinGoesWithTheFirstRoom() {
    using namespace std::chrono_literals;
    enum class When : std::uint8_t {
        alone,
        byTheTimer,
        behindData,
        behindDataAgain,
        afterATimeout,
        duringTheRepair
    };
    for(auto const& [when, name] :
        {
          std::pair{          When::alone,                                "alone"},
          std::pair{     When::byTheTimer,              "sent again by the timer"},
          std::pair{     When::behindData,               "behind data on its way"},
          std::pair{When::behindDataAgain,          "behind data that goes again"},
          std::pair{  When::afterATimeout, "behind data repaired after a timeout"},
          std::pair{When::duringTheRepair,          "made while data is repaired"}
    })
    {
        auto const holds = [&](bool ok, char const* what) {
            check(ok, (std::string{"a FIN "} + name + ": " + what).c_str());
        };
        FuzzClock::reset();
        FuzzClock::advance(5s);
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(49 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        KvasirTcpTest::meet(stack);
        auto* c = establish(stack, 40413);
        holds(c != nullptr, "connection established");
        if(c == nullptr) { return; }
        stack.serviceFast(FuzzClock::now());
        bool const withData = when != When::alone && when != When::byTheTimer;
        auto const data     = filler(300, std::byte{0x46});
        if(withData) {
            holds(c->send(std::span<std::byte const>{data}) == data.size(), "300 bytes queued");
            stack.serviceFast(FuzzClock::now());
        }
        bool const  outBefore = when == When::byTheTimer || when == When::afterATimeout;
        auto const& timeouts  = stack.host.stats.tcpRetransmitTimeouts;
        if(outBefore) {
            c->close();
            stack.serviceFast(FuzzClock::now());
        }
        if(when == When::afterATimeout || when == When::duringTheRepair) {
            for(int i = 0; i < 5000 && timeouts == 0; ++i) { passes(link, 1ms); }
        }
        FullRing full{link};
        if(!outBefore) {
            c->close();
            stack.serviceFast(FuzzClock::now());
            holds(c->rtoRecovery == (when == When::duringTheRepair),
                  "a repair goes on, or none (positive control)");
        } else if(when == When::byTheTimer) {
            for(int i = 0; i < 5000 && timeouts == 0; ++i) { passes(link, 1ms); }
        } else {
            // The data acknowledged: the repair has the FIN left.
            auto ofTheData
              = segment(40413, serverPort, 1001, c->finSeq.value(), tcp_flag::ack, 65535, {});
            deliver(stack, ofTheData);
            stack.serviceFast(FuzzClock::now());
            holds(c->rtoRecovery, "the repair goes on (positive control)");
        }
        holds(c->finSent && link.refused != 0, "refused by a full ring (positive control)");
        auto const deadline = c->rtoDeadline;
        auto const tries    = c->retries;
        passes(link, 5ms);
        // What a path-MTU report does.
        if(when == When::behindDataAgain) { c->sndNxt = c->sndUna; }
        full.room();
        stack.serviceFast(FuzzClock::now());
        auto const sent = tcpSegmentsIn(link.frames);
        holds(segmentsWith(link, tcp_flag::fin | tcp_flag::ack) == 1 && c->retries == tries,
              "goes with the first room, no try counted");
        holds(when != When::behindDataAgain
                || (!sent.empty() && sent.front().payload == data.size()),
              "  the data before it");
        holds(when == When::afterATimeout || when == When::behindDataAgain
                || c->rtoDeadline == (withData ? deadline : FuzzClock::now() + c->rto),
              withData ? "  the timer stays the data's" : "  the timer starts as it leaves");
        passes(link, 50ms);
        holds(segmentsWith(link, tcp_flag::fin | tcp_flag::ack) == 1, "  and it goes once");
    }
}

// A window update the driver did not take is a window update still: the next pass sends it again if the room is
// there, and not as an acknowledgement owed - nothing was. Retried as one, it went out whatever the room had become:
// where the rings share an arena, the room another connection took meanwhile, and the frame a pure ACK repeating the
// last one (the scarce size of test_sim_options_board, by FlowCheck).
void testARefusedWindowUpdateOwesNoAcknowledgement() {
    FuzzClock::reset();
    FuzzClock::advance(std::chrono::seconds{5});
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(45 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto* c = establish(stack, 40404);
    check(c != nullptr, "connection established");
    if(c == nullptr) { return; }
    stack.serviceFast(FuzzClock::now());

    // The ring filled, and acknowledged with a window of nothing.
    auto const bytes = filler(c->rx.freeSpace(), std::byte{0x45});
    auto whole = segment(40404, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535, bytes);
    deliver(stack, whole);
    check(c->rx.freeSpace() == 0 && c->ackDueAt == decltype(c->ackDueAt){},
          "a full ring, acknowledged at once");

    // The application empties it; the window update that pass is refused.
    std::vector<std::byte> got(bytes.size());
    check(c->receive(std::span<std::byte>{got}).size() == bytes.size(),
          "the application read it all");
    auto const& stats   = stack.host.stats;
    auto const  updates = stats.tcpWindowUpdatesSent;
    auto const  delayed = stats.tcpDelayedAcksSent;
    link.refuseFrames   = true;
    stack.serviceFast(FuzzClock::now());
    check(link.refused == 1 && stats.tcpWindowUpdatesSent == updates + 1,
          "the window update was refused");
    check(c->ackDueAt == decltype(c->ackDueAt){}, "and no acknowledgement is owed for it");

    link.refuseFrames = false;
    link.keepFrames   = true;
    link.frames.clear();
    stack.serviceFast(FuzzClock::now());
    auto const sent = tcpSegmentsIn(link.frames);
    check(sent.size() == 1 && sent.front().payload == 0, "the next pass sends one pure ACK");
    check(stats.tcpWindowUpdatesSent == updates + 2 && stats.tcpDelayedAcksSent == delayed,
          "the window update again - no delayed acknowledgement come due");
}

// A probe of the window the station shut (RFC 9293 section 3.8.6.1: an octet at RCV.NXT) that finds room - the
// application read less than a window update is sent for - is taken and acknowledged at once: the peer sends nothing
// until it hears the window is open. Held for the delay, the answer came 40 ms late (FlowCheck, ten clients over one
// arena in test_sim_tcp; Linux refuses the octet, its window being the one it offered, and answers at once:
// tcp_data_queue).
void testAProbeThatFindsRoomIsAnsweredAtOnce() {
    FuzzClock::reset();
    FuzzClock::advance(std::chrono::seconds{5});
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(46 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto* c = establish(stack, 40405);
    check(c != nullptr, "connection established");
    if(c == nullptr) { return; }
    stack.serviceFast(FuzzClock::now());

    auto const bytes = filler(c->rx.freeSpace(), std::byte{0x46});
    auto whole = segment(40405, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535, bytes);
    deliver(stack, whole);
    stack.serviceFast(FuzzClock::now());
    check(c->rx.freeSpace() == 0 && c->lastAdvWnd == 0, "a full ring, its window shut on the wire");

    // A hundred octets read: too few for a window update.
    std::array<std::byte, 100> got{};
    check(c->receive(std::span<std::byte>{got}).size() == got.size(),
          "the application read a hundred octets");
    link.keepFrames = true;
    link.frames.clear();
    stack.serviceFast(FuzzClock::now());
    check(tcpSegmentsIn(link.frames).empty(), "precondition: no window update for them");

    auto const at    = 1001 + static_cast<std::uint32_t>(bytes.size());
    auto const octet = filler(1, std::byte{0x47});
    auto probe = segment(40405, serverPort, at, c->sndNxt.value(), tcp_flag::ack, 65535, octet);
    deliver(stack, probe);
    auto const wire = KvasirTcpTest::lastTcpSegment(link.lastFrame);
    check(tcpSegmentsIn(link.frames).size() == 1 && wire && wire->ack == at + 1,
          "the probe's octet is taken and acknowledged at once");
}

// A duplicate of data already received is acknowledged at once.
//
// RFC 9293 section 3.10.7.4: "If an incoming segment is not acceptable, an acknowledgment should be sent in reply"
// - and a segment whose every byte lies behind RCV.NXT is the first kind of not acceptable. The peer sent it again
// because it has not seen our acknowledgement (it was lost, or we were holding it back); the answer it is waiting
// for is where we are, now. It went through the delayed-ACK decision instead, like new data: seen against a real
// server, whose retransmission of the last segment of a flight - sent after 20 ms without an ACK - was answered
// 20 ms later still, when the delay of the original segments ran out.
void testADuplicateOfReceivedDataIsAcknowledgedAtOnce() {
    FuzzClock::reset();
    FuzzClock::advance(std::chrono::seconds{5});   // not at the epoch: see the two tests above
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(43 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto* c = establish(stack, 40402);
    check(c != nullptr, "connection established");
    if(c == nullptr) { return; }
    stack.serviceFast(FuzzClock::now());
    link.keepFrames = true;
    link.frames.clear();

    // Three small segments, as the end of a flight comes in: well under two full segments, so their
    // acknowledgement is delayed.
    auto const    bytes = filler(100, std::byte{0x21});
    std::uint32_t seq   = 1001;
    for(int i = 0; i < 3; ++i) {
        auto data = segment(40402,
                            serverPort,
                            seq,
                            c->sndNxt.value(),
                            tcp_flag::ack | tcp_flag::psh,
                            65535,
                            bytes);
        deliver(stack, data);
        seq += 100;
    }
    check(tcpSegmentsIn(link.frames).empty(),
          "three small segments: their acknowledgement is delayed");

    // The peer has heard nothing and sends the last one again, before the delay has run out.
    FuzzClock::advance(std::chrono::milliseconds{20});
    auto again = segment(40402,
                         serverPort,
                         1201,
                         c->sndNxt.value(),
                         tcp_flag::ack | tcp_flag::psh,
                         65535,
                         bytes);
    deliver(stack, again);
    auto sent = tcpSegmentsIn(link.frames);
    check(sent.size() == 1 && sent.front().payload == 0 && sent.front().flags == tcp_flag::ack,
          "the duplicate is answered at once with a pure ACK");
    auto wire = KvasirTcpTest::lastTcpSegment(link.lastFrame);
    check(wire && wire->ack == 1301, "that says where we are: behind all three segments");
    check(c->available() == 300, "and the duplicate's bytes are not delivered twice");

    // Nothing is owed any more: the old delay does not fire a second ACK.
    link.frames.clear();
    FuzzClock::advance(std::chrono::milliseconds{100});
    stack.serviceFast(FuzzClock::now());
    check(tcpSegmentsIn(link.frames).empty(), "and the delay that was running sends nothing more");

    // The same when nothing was pending at all: the acknowledgement had gone out and was lost.
    link.frames.clear();
    auto old = segment(40402,
                       serverPort,
                       1001,
                       c->sndNxt.value(),
                       tcp_flag::ack | tcp_flag::psh,
                       65535,
                       bytes);
    deliver(stack, old);
    sent = tcpSegmentsIn(link.frames);
    wire = KvasirTcpTest::lastTcpSegment(link.lastFrame);
    check(sent.size() == 1 && wire && wire->ack == 1301 && wire->payloadSize == 0,
          "a duplicate of long acknowledged data is answered at once too");
}

// Every step of a passive open is counted, so a connection that never came up
// says where it stopped: the SYN never arrived (tcp_syns_received still), it was
// refused or its SYN-ACK dropped (their own counters), the peer kept repeating
// its SYN (tcp_duplicate_syns), or the handshake completed
// (tcp_connections_accepted). An admin port that did not answer on hardware
// once left none of these behind: tcp_connections_accepted was listed
// but never incremented, and the other two did not exist.
void testEveryStepOfAPassiveOpenIsCounted() {
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(33 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto const& stats = stack.host.stats;

    auto syn = segment(40300, serverPort, 7000, 0, tcp_flag::syn, 65535);
    deliver(stack, syn);
    stack.serviceFast(FuzzClock::now());
    check(stats.tcpSynsReceived == 1, "a SYN to a listening port is counted");
    check(stats.tcpConnectionsAccepted == 0, "but nothing is accepted before the third leg");
    auto const next = NetFuzz::halfOpenAck(stack, 40300);
    check(next.has_value() && findConn(stack, 40300) == nullptr,
          "the handshake waits in the listen backlog, not in a connection slot");
    if(!next) { return; }

    // The peer repeats its SYN, as a client does when our SYN-ACK is lost.
    auto const sent  = link.transmitted;
    auto       again = segment(40300, serverPort, 7000, 0, tcp_flag::syn, 65535);
    deliver(stack, again);
    stack.serviceFast(FuzzClock::now());
    check(stats.tcpDuplicateSyns == 1, "a repeated SYN in SYN-RECEIVED is counted");
    check(stats.tcpSynsReceived == 1, "and is not a second SYN received");
    auto const answer = KvasirTcpTest::lastTcpSegment(link.lastFrame);
    check(link.transmitted == sent + 1 && answer
            && answer->flags == (tcp_flag::syn | tcp_flag::ack),
          "and answered with the SYN-ACK again (tcp_syn_acks_repeated)");

    auto ack = segment(40300, serverPort, 7001, *next, tcp_flag::ack, 65535);
    deliver(stack, ack);
    auto const* c = findConn(stack, 40300);
    check(c != nullptr && c->state == TcpState::established, "the third leg establishes it");
    check(stats.tcpConnectionsAccepted == 1, "and the established connection is counted");

    // Specific: a SYN nobody listens for is not a SYN received.
    auto closed = segment(40301, serverPort + 1, 8000, 0, tcp_flag::syn, 65535);
    deliver(stack, closed);
    check(stats.tcpSynsReceived == 1, "a SYN to a closed port is not counted as received");
}

// pipe(): the packaged zero-copy echo loop (Handles.hpp). The property worth
// a test is the EXIT with a full send queue: a ReadView consumes what it
// offered when it dies, so a hand-written loop that bailed out with one
// alive threw those bytes away - received, ACKed to the peer, and never
// forwarded, which no retransmission ever heals. pipe() takes the write view
// first so every exit is safe; this is the test that goes red if anyone
// "simplifies" the acquisition order back.
void testPipeMovesBytesAndSurvivesAFullSendQueue() {
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(7 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);

    auto* c = establish(stack, 40300);
    check(c != nullptr, "connection established");
    if(c == nullptr) { return; }

    // Plain echo first: what arrived is moved, all of it.
    auto data = filler(100, std::byte{0x5a});
    auto seg  = segment(40300,
                        serverPort,
                        1001,
                        c->sndNxt.value(),
                        tcp_flag::ack | tcp_flag::psh,
                        65535,
                        data);
    deliver(stack, seg);
    check(pipe(*c, *c) == 100, "pipe moves everything when there is room");

    // Fill the send queue so the next pipe has nowhere to put anything.
    int guard = 0;
    while(c->send(std::span<std::byte const>{data}) != 0 && ++guard < 1000) {}
    check(guard < 1000, "send queue filled (positive control)");

    auto more = filler(60, std::byte{0x77});
    auto seg2 = segment(40300,
                        serverPort,
                        1101,
                        c->sndNxt.value(),
                        tcp_flag::ack | tcp_flag::psh,
                        65535,
                        more);
    deliver(stack, seg2);
    check(pipe(*c, *c) == 0, "a full send queue moves nothing");

    // The bytes pipe could not forward must still be in the receive queue.
    std::array<std::byte, 128> buf{};
    auto const                 got = c->receive(std::span<std::byte>{buf});
    check(got.size() == 60, "the unforwarded bytes are still there");
    check(!got.empty() && got[0] == std::byte{0x77} && got[got.size() - 1] == std::byte{0x77},
          "and intact");
}

// OUR sequence numbers across the wrap (P20). The peer's are moved by the rows of TcpPeerShift.hpp; ours follow
// from the key (RFC 6528: the clock plus a keyed hash of the four-tuple), and a random key puts a few kilobytes of a
// transfer across 2^32 about once in a million connections - the stack's own wrap went untested. Here the key is
// searched until our initial sequence number lies 2 KiB below 2^32 (about: within a kilobyte of it), and six
// kilobytes go out: SND.UNA, SND.NXT, the acknowledgements and the send queue all cross the wrap mid-transfer - with a
// flight across it, acknowledged a segment at a time, so that one from below 2^32 meets SND.NXT already past it.
void testOurSequenceNumbersCrossTheWrap() {
    constexpr std::uint16_t port  = 40500;
    constexpr std::uint64_t base  = 0x5eed'0000;
    constexpr std::size_t   total = 6 * 1024;
    // The ISS of a key, where a trial with the first key put it: the clock and the four-tuple are the same, only
    // the keyed hash differs (IsnGenerator::generate is the timer plus the hash; a clock of 0 gives the hash).
    std::uint32_t         trialIss = 0;
    std::optional<IpAddr> local;
    std::optional<IpAddr> remote;
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{NetFuzz::testKey(base + KvasirTcpTest::keySalt)};
        (void)link.stack.tcpListen(serverPort);
        KvasirTcpTest::meet(link.stack);
        auto const* c = establish(link.stack, port);
        if(c == nullptr) {
            check(false, "precondition: a trial connection");
            return;
        }
        trialIss = c->iss.value();
        local    = c->localIp();
        remote   = c->remoteIp;
    }
    auto const hashOf = [&](std::uint64_t salt) {
        return IsnGenerator{NetFuzz::testKey(base + salt)}.generate(*local,
                                                                    serverPort,
                                                                    *remote,
                                                                    port,
                                                                    std::chrono::microseconds{0});
    };
    std::uint32_t const     timer = trialIss - hashOf(KvasirTcpTest::keySalt);
    std::uint64_t           salt  = KvasirTcpTest::keySalt + 1;
    constexpr std::uint32_t below = 2048;
    for(; salt < KvasirTcpTest::keySalt + (std::uint64_t{1} << 26); ++salt) {
        std::uint32_t const distance = 0U - (timer + hashOf(salt));   // how far below 2^32
        if(distance > below - 1024 && distance <= below + 1024) { break; }
    }

    FuzzClock::reset();
    NetFuzz::NullLink link{NetFuzz::testKey(base + salt)};
    auto&             stack = link.stack;
    (void)stack.tcpListen(serverPort);
    KvasirTcpTest::meet(stack);
    auto* c = establish(stack, port);
    if(c == nullptr || 0U - c->iss.value() <= below - 1024 || 0U - c->iss.value() > below + 1024) {
        check(false, "precondition: our ISS about 2 KiB below 2^32");
        return;
    }
    std::uint32_t const first = (c->iss + 1U).value();
    link.keepFrames           = true;

    // The application writes octet i of the stream as i mod 251; the peer takes what arrives in order, checks it and
    // acknowledges it at once, with a window that takes everything.
    std::size_t                written  = 0;
    std::size_t                received = 0;
    bool                       inOrder  = true;
    bool                       spanned = false;   // a flight that held octets on both sides of 2^32
    std::vector<std::uint32_t> ends;
    for(int round = 0; round < 2000 && received < total; ++round) {
        // As much as the send queue takes: the flight spans several segments, and the wrap lies inside it.
        for(std::size_t took = 1; took != 0 && written < total;) {
            std::array<std::byte, 512> chunk{};
            std::size_t const          room = std::min(chunk.size(), total - written);
            for(std::size_t i = 0; i < room; ++i) {
                chunk[i] = static_cast<std::byte>((written + i) % 251);
            }
            took = c->send(std::span<std::byte const>{chunk}.first(room));
            written += took;
        }
        link.frames.clear();
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
        spanned = spanned || c->sndUna.value() > c->sndNxt.value();
        for(auto const& frame : link.frames) {
            auto const seg = KvasirTcpTest::lastTcpSegment(frame);
            if(!seg || seg->payloadSize == 0) { continue; }
            if(seg->seq != first + static_cast<std::uint32_t>(received)) {
                continue;
            }   // only in order
            for(std::size_t i = 0; i < seg->payloadSize; ++i) {
                inOrder = inOrder
                       && frame[seg->payloadAt + i] == static_cast<std::byte>((received + i) % 251);
            }
            received += seg->payloadSize;
            ends.push_back(first + static_cast<std::uint32_t>(received));
        }
        // One acknowledgement a segment: those from below 2^32 arrive while SND.NXT already lies past it.
        for(std::uint32_t const end : ends) {
            auto ack = segment(port, serverPort, 1001, end, tcp_flag::ack, 65535);
            deliver(stack, ack);
        }
        ends.clear();
        FuzzClock::advance(std::chrono::milliseconds{1});
    }
    check(spanned, "precondition: a flight across 2^32, SND.UNA below it and SND.NXT past it");
    check(received == total && inOrder && c->state == TcpState::established,
          "six kilobytes from an ISS 2 KiB below 2^32 arrive whole and in order");
    check(c->sndUna.value() == first + static_cast<std::uint32_t>(total)
            && c->sndUna.value() < first && c->tx.empty() && !c->rtoRunning,
          "acknowledged across the wrap: SND.UNA past it, the send queue empty, no timer running");
}

// New segments a round trip at a congestion window of one, two and three segments, with Nagle on (B018). The window
// is counted in bytes and is rarely a whole number of segments: its last fraction could only buy a partial segment,
// which Nagle (RFC 896; RFC 9293 section 3.7.4) holds while data is in flight - the flight stayed pinned at the whole
// segments below the window, one segment a round trip less than RFC 5681 section 3.1 allows (a quantisation stall).
// Granted in whole segments (Tcp::usableWindow, like Linux's packet count), a window of k and a fraction sends k + 1
// full segments a round trip, a window of exactly k sends k.
void testAFractionalWindowStillSendsItsSegment() {
    constexpr std::uint16_t port = 40600;
    constexpr std::uint16_t mss  = 240;
    for(std::uint32_t segments = 1; segments <= 3; ++segments) {
        for(std::uint32_t const fraction : {0U, mss / 2U}) {
            FuzzClock::reset();
            NetFuzz::NullLink link{NetFuzz::testKey(0xcf00 + segments + KvasirTcpTest::keySalt)};
            auto&             stack = link.stack;
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);
            auto const options = KvasirTcpTest::mssOption(mss);
            auto       syn = KvasirTcpTest::segmentWithOptions(port,
                                                               serverPort,
                                                               1000,
                                                               0,
                                                               tcp_flag::syn,
                                                               65535,
                                                               std::span<std::byte const>{options});
            deliver(stack, syn);
            if(auto const next = NetFuzz::halfOpenAck(stack, port)) {
                auto ack = segment(port, serverPort, 1001, *next, tcp_flag::ack, 65535);
                deliver(stack, ack);
            }
            auto* c = findConn(stack, port);
            if(c == nullptr || c->mss != mss || c->nodelay) {
                check(false, "precondition: a connection of 240-octet segments, Nagle on");
                return;
            }
            link.keepFrames                         = true;
            std::uint32_t const            window   = segments * mss + fraction;
            std::size_t const              expected = segments + (fraction != 0 ? 1U : 0U);
            bool                           each     = true;
            std::array<std::byte, 4 * mss> data{};
            for(int round = 0; round < 3; ++round) {
                // Plenty queued (more than the window), nothing in flight, the window set for this round trip.
                while(c->tx.size() < data.size() && c->send(std::span<std::byte const>{data}) != 0)
                {}
                c->cwnd     = window;
                c->ssthresh = window;
                link.frames.clear();
                stack.serviceFast(FuzzClock::now());
                std::size_t full    = 0;
                std::size_t partial = 0;
                for(auto const& frame : link.frames) {
                    if(auto const seg = KvasirTcpTest::lastTcpSegment(frame);
                       seg && seg->payloadSize != 0)
                    {
                        ++(seg->payloadSize == mss ? full : partial);
                    }
                }
                each     = each && full == expected && partial == 0;
                auto ack = segment(port, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535);
                deliver(stack, ack);
                FuzzClock::advance(std::chrono::milliseconds{1});
            }
            std::string const what = "a window of " + std::to_string(segments)
                                   + (fraction != 0 ? " and a half" : "") + " segments sends "
                                   + std::to_string(expected) + " full segments a round trip";
            check(each, what.c_str());
        }
    }
}

}   // namespace

int main() {
    std::printf("TCP transfer behaviour tests\n");
    // The whole suite, once for each place in the sequence space the peer may be (TcpTestHelpers.hpp).
    KvasirTcpTest::forEachPeerShiftAndFamily([] {
        testASynAckLostToBackpressureIsCounted();
        testEveryStepOfAPassiveOpenIsCounted();
        testADataSegmentHeldBackOwesNoAcknowledgement();
        testAnAcknowledgementHeldBackIsSentOnTheNextPass();
        testAnAcknowledgementOwedAtTheClocksEpochIsSent();
        testARefusedSynGoesWithTheFirstRoom();
        testARefusedSynAckOfASimultaneousOpen();
        testAFinAcknowledgedMeanwhileIsNotOwed();
        testASynRefusedForAnotherReasonWaitsForItsTimer();
        testAnOwedSynRefusedForAnotherReasonWaitsForItsTimer();
        testARefusedFinGoesWithTheFirstRoom();
        testARefusedWindowUpdateOwesNoAcknowledgement();
        testAProbeThatFindsRoomIsAnsweredAtOnce();
        testADuplicateOfReceivedDataIsAcknowledgedAtOnce();
        testPipeMovesBytesAndSurvivesAFullSendQueue();
        testOurSequenceNumbersCrossTheWrap();
        testAFractionalWindowStillSendsItsSegment();

        // ------------------------------------------------- delayed acknowledgement
        //
        // RFC 1122 section 4.2.3.2. Three properties, and the middle one is the one
        // that shipped broken: the release threshold was "two FULL-SIZED segments",
        // so a sender using anything smaller never reached it and every one of its
        // ACKs waited out the timer - on hardware, roughly half the un-delayed
        // upload rate.
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(12 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto const* c = establish(stack, 40100);
            check(c != nullptr, "connection established");
            if(c == nullptr) { return; }

            auto const acksOut = [&] { return link.transmitted; };

            // A small in-order segment, well under the threshold: held, not sent.
            auto const before = acksOut();
            auto       small  = segment(40100,
                                        serverPort,
                                        1001,
                                        c->sndNxt.value(),
                                        tcp_flag::ack,
                                        65535,
                                        filler(10, std::byte{0xA1}));
            deliver(stack, small);
            check(acksOut() == before, "a small in-order segment does not draw an immediate ACK");
            check(c->ackDueAt != decltype(c->ackDueAt){}, "and the delay timer is armed");

            // The timer expiring releases it.
            FuzzClock::advance(FuzzTraits::tcpDelayedAck + std::chrono::milliseconds{5});
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
            check(acksOut() > before, "the delayed ACK goes out when the timer expires");
            check(c->ackDueAt == decltype(c->ackDueAt){}, "and the timer is disarmed");
        }

        {
            // The debt accumulates in BYTES, and the deadline is not pushed back.
            //
            // Not a test of the 2*MSS release, which cannot be reached in this
            // harness: FuzzTraits gives a 1024-byte receive ring against a 1448-byte
            // MSS, so the ring fills - and the zero-window rule fires - long before
            // two MSS of data has arrived. A "two MSS releases the ACK" test written
            // here passes whatever the threshold is, which a mutation confirmed. The
            // threshold is reachable in the shipped configuration (8 KiB ring), and
            // what IS testable here is the accounting it depends on.
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(13 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto const* c = establish(stack, 40101);
            check(c != nullptr, "connection established");
            if(c == nullptr) { return; }

            auto small = segment(40101,
                                 serverPort,
                                 1001,
                                 c->sndNxt.value(),
                                 tcp_flag::ack,
                                 65535,
                                 filler(10, std::byte{0xB2}));
            deliver(stack, small);
            check(c->unackedBytes == 10, "the debt is counted in bytes, not segments");
            auto const firstDeadline = c->ackDueAt;
            check(firstDeadline != decltype(c->ackDueAt){}, "and the deadline is armed");

            // A second small segment must NOT push the deadline back - re-arming on
            // every arrival is how a delayed ACK becomes an indefinitely deferred
            // one under a steady trickle.
            FuzzClock::advance(std::chrono::milliseconds{5});
            auto more = segment(40101,
                                serverPort,
                                1011,
                                c->sndNxt.value(),
                                tcp_flag::ack,
                                65535,
                                filler(10, std::byte{0xB3}));
            deliver(stack, more);
            check(c->unackedBytes == 20, "the second segment adds to the debt");
            check(c->ackDueAt == firstDeadline, "and the original deadline still stands");
        }

        {
            // Out-of-order data must be acknowledged IMMEDIATELY: the duplicate ACK
            // is the only thing driving the peer's fast retransmit, and delaying it
            // turns a one-RTT repair into an RTO.
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(14 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto const* c = establish(stack, 40102);
            check(c != nullptr, "connection established");
            if(c == nullptr) { return; }
            auto const before = link.transmitted;

            // Skip 100 bytes: this lands ahead of rcv_nxt.
            auto gap = segment(40102,
                               serverPort,
                               1101,
                               c->sndNxt.value(),
                               tcp_flag::ack,
                               65535,
                               filler(50, std::byte{0xC3}));
            deliver(stack, gap);
            check(link.transmitted > before,
                  "out-of-order data draws an immediate duplicate ACK, not a delayed one");
        }

        // ------------------------------------------------------ initial window
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(11 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto* c = establish(stack, 40000);
            check(c != nullptr && c->state == TcpState::established, "connection established");
            if(c == nullptr) { return; }
            check(c->cwnd == FuzzTraits::tcpInitialCwndSegments * c->mss,
                  "the congestion window starts at the configured initial window");
            check(c->ssthresh > c->cwnd, "slow start is in effect until a loss sets a threshold");

            // The peer advertises a huge window, but the path has proven nothing
            // yet: the first burst must be bounded by cwnd, not by the peer.
            auto const payload = filler(64 * 1024, std::byte{0xab});
            auto const queued  = c->send(std::span<std::byte const>{payload});
            check(queued > 0, "data is accepted into the send buffer");

            auto const before = link.transmitted;
            stack.tcp.service(FuzzClock::now());
            auto const inFlight = c->sndNxt - c->sndUna;
            check(inFlight <= FuzzTraits::tcpInitialCwndSegments * c->mss,
                  "the first burst is limited by the congestion window");
            check(link.transmitted > before, "something was actually sent");
            check(inFlight < 60000, "the peer's large advertised window is not filled immediately");
        }

        // ------------------------------------------------- slow start doubling
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(12 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto*      c       = establish(stack, 40001);
            auto const payload = filler(64 * 1024, std::byte{0xcd});
            (void)c->send(std::span<std::byte const>{payload});

            std::uint32_t const startCwnd = c->cwnd;
            // One round trip: send what we may, then acknowledge all of it.
            for(int rtt = 0; rtt < 6; ++rtt) {
                // Refill: the send buffer is deliberately small in the fuzz traits,
                // so without this the sender runs dry and the window has nothing to
                // grow against.
                (void)c->send(std::span<std::byte const>{payload});
                stack.tcp.service(FuzzClock::now());
                FuzzClock::advance(std::chrono::milliseconds{5});
                auto ack
                  = segment(40001, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535);
                deliver(stack, ack);
            }
            check(c->cwnd > startCwnd * 2,
                  "the congestion window grows across successive round trips");
        }

        // ------------------------------------------------- timeout collapses it
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(13 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto*      c       = establish(stack, 40002);
            auto const payload = filler(64 * 1024, std::byte{0xef});
            (void)c->send(std::span<std::byte const>{payload});

            // Grow the window first, so the collapse is visible.
            for(int rtt = 0; rtt < 4; ++rtt) {
                (void)c->send(std::span<std::byte const>{payload});
                stack.tcp.service(FuzzClock::now());
                FuzzClock::advance(std::chrono::milliseconds{5});
                auto ack
                  = segment(40002, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535);
                deliver(stack, ack);
            }
            // Leave data queued and unacknowledged, so there is something to lose.
            (void)c->send(std::span<std::byte const>{payload});
            std::uint32_t const grown = c->cwnd;
            check(grown > c->mss, "the window grew before the loss");

            // Now nothing is acknowledged at all, until the timer fires.
            stack.tcp.service(FuzzClock::now());
            // Just past the first timeout - far short of the retry limit, so the
            // connection is still up and the window can be inspected.
            for(int i = 0; i < 12; ++i) { link.tick(std::chrono::milliseconds{200}); }

            check(c->state == TcpState::established,
                  "the connection is still up after one timeout");
            check(c->cwnd <= c->mss,
                  "a retransmission timeout collapses the window to one segment");
            check(c->ssthresh < grown,
                  "the timeout leaves a threshold below the window that failed");
        }

        // --------------------------------------------- fast recovery, not collapse
        // Three duplicate ACKs mean later segments *did* arrive, so the path is
        // still working. Halving is right; collapsing to one segment is not.
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(14 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto*      c       = establish(stack, 40003);
            auto const payload = filler(64 * 1024, std::byte{0x11});
            (void)c->send(std::span<std::byte const>{payload});

            for(int rtt = 0; rtt < 4; ++rtt) {
                (void)c->send(std::span<std::byte const>{payload});
                stack.tcp.service(FuzzClock::now());
                FuzzClock::advance(std::chrono::milliseconds{5});
                auto ack
                  = segment(40003, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535);
                deliver(stack, ack);
            }
            // Data in flight that will not be acknowledged: the duplicates below
            // are the receiver telling us one segment of it went missing.
            (void)c->send(std::span<std::byte const>{payload});
            stack.tcp.service(FuzzClock::now());
            std::uint32_t const grown = c->cwnd;
            std::uint32_t const stuck = c->sndUna.value();

            for(int i = 0; i < FuzzTraits::tcpDupAckThreshold; ++i) {
                auto dup = segment(40003, serverPort, 1001, stuck, tcp_flag::ack, 65535);
                deliver(stack, dup);
            }

            check(c->fastRecovery, "three duplicate ACKs enter fast recovery");
            check(c->cwnd > c->mss, "fast recovery halves the window rather than collapsing it");
            check(c->ssthresh <= grown / 2 + c->mss,
                  "the threshold is set to about half the window that overflowed");
            check(c->state == TcpState::established, "the connection stays up through recovery");
        }

        // -------------------------------------------------- out-of-order receive
        // A lost segment with more behind it. Without a place to park the later
        // data, all of it has to be sent again.
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(15 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto* c = establish(stack, 40004);
            check(c != nullptr, "connection established");
            if(c == nullptr) { return; }

            std::uint32_t const base = KvasirTcpTest::asPeerCounts(c->rcvNxt);
            auto const          a    = filler(100, std::byte{'A'});
            auto const          b    = filler(100, std::byte{'B'});
            auto const          d    = filler(100, std::byte{'D'});

            // Segment 1 (A) is "lost". Deliver 2 and 3 out of order.
            auto s2 = segment(40004,
                              serverPort,
                              base + 100,
                              c->sndNxt.value(),
                              tcp_flag::ack,
                              65535,
                              std::span<std::byte const>{b});
            deliver(stack, s2);
            auto s3 = segment(40004,
                              serverPort,
                              base + 200,
                              c->sndNxt.value(),
                              tcp_flag::ack,
                              65535,
                              std::span<std::byte const>{d});
            deliver(stack, s3);

            check(KvasirTcpTest::asPeerCounts(c->rcvNxt) == base,
                  "out-of-order data does not advance the sequence");
            check(c->available() == 0, "out-of-order data is not delivered to the application");

            // The hole is repaired: all three segments must become readable at once.
            auto s1 = segment(40004,
                              serverPort,
                              base,
                              c->sndNxt.value(),
                              tcp_flag::ack,
                              65535,
                              std::span<std::byte const>{a});
            deliver(stack, s1);

            check(KvasirTcpTest::asPeerCounts(c->rcvNxt) == base + 300,
                  "filling the hole delivers everything parked behind it");
            check(c->available() == 300, "all three segments are readable");

            std::array<std::byte, 300> got{};
            auto const                 n = c->receive(std::span<std::byte>{got});
            check(n.size() == 300, "the application reads the whole run");
            bool orderOk = true;
            for(std::size_t i = 0; i < 100; ++i) {
                if(got[i] != std::byte{'A'} || got[100 + i] != std::byte{'B'}
                   || got[200 + i] != std::byte{'D'})
                {
                    orderOk = false;
                }
            }
            check(orderOk, "the reassembled bytes are in the order the sender wrote them");
        }

        // ------------------------------------------ overlapping retransmission
        // The sender may resend a segment that partially overlaps what we already
        // have. Taking the overlap twice would corrupt the stream.
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(16 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto const*         c    = establish(stack, 40005);
            std::uint32_t const base = KvasirTcpTest::asPeerCounts(c->rcvNxt);

            auto const first = filler(100, std::byte{'X'});
            auto       s1    = segment(40005,
                                       serverPort,
                                       base,
                                       c->sndNxt.value(),
                                       tcp_flag::ack,
                                       65535,
                                       std::span<std::byte const>{first});
            deliver(stack, s1);
            check(KvasirTcpTest::asPeerCounts(c->rcvNxt) == base + 100,
                  "the first segment is accepted");

            // A retransmission covering the last 50 bytes plus 50 new ones.
            auto overlap = filler(100, std::byte{'Y'});
            auto s2      = segment(40005,
                                   serverPort,
                                   base + 50,
                                   c->sndNxt.value(),
                                   tcp_flag::ack,
                                   65535,
                                   std::span<std::byte const>{overlap});
            deliver(stack, s2);
            check(KvasirTcpTest::asPeerCounts(c->rcvNxt) == base + 150,
                  "an overlapping retransmission advances only by its new bytes");
            check(c->available() == 150, "no byte is counted twice");
        }

        // -------------------------------------------------- block pool exhaustion
        // The pool is shared and finite. Running it dry must cost throughput, never
        // correctness: the stream still has to arrive intact.
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(17 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto const*         c     = establish(stack, 40006);
            std::uint32_t const base  = KvasirTcpTest::asPeerCounts(c->rcvNxt);
            std::size_t const   count = FuzzTraits::tcpOooBlocks * 3;

            // Everything except the first segment, far more than the pool holds.
            for(std::size_t i = count; i >= 1; --i) {
                auto const chunk = filler(50, static_cast<std::byte>('a' + (i % 26)));
                auto       seg   = segment(40006,
                                           serverPort,
                                           base + static_cast<std::uint32_t>(i * 50),
                                           c->sndNxt.value(),
                                           tcp_flag::ack,
                                           65535,
                                           std::span<std::byte const>{chunk});
                deliver(stack, seg);
            }
            check(KvasirTcpTest::asPeerCounts(c->rcvNxt) == base,
                  "nothing is delivered while the first segment is missing");
            check(c->state == TcpState::established, "the connection survives pool exhaustion");

            // Repair the hole; whatever the pool managed to keep is delivered, and
            // the rest is simply re-sent by a real peer.
            auto const first = filler(50, std::byte{'z'});
            auto       s1    = segment(40006,
                                       serverPort,
                                       base,
                                       c->sndNxt.value(),
                                       tcp_flag::ack,
                                       65535,
                                       std::span<std::byte const>{first});
            deliver(stack, s1);
            check(KvasirTcpTest::asPeerCounts(c->rcvNxt) >= base + 50,
                  "the in-order segment is always delivered");
            check(KvasirTcpTest::asPeerCounts(c->rcvNxt)
                    <= base + static_cast<std::uint32_t>((count + 1) * 50),
                  "the sequence never runs past what was actually received");
        }

        // ------------------------------------------------------------ path MTU
        // A router on the path cannot forward our segments and says so. Ignoring
        // it is the classic black hole: the handshake succeeds, then every
        // full-size segment disappears and the connection hangs forever.
        //
        // The numbers here are ICMPv4's (a floor of 576, 40 octets of headers); the IPv6 report has its own
        // test (test_icmpv6), so this block runs in the IPv4 rounds only.
        if(!KvasirTcpTest::peerOverIpv6) {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(18 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto* c = establish(stack, 40007);
            check(c != nullptr, "connection established");
            if(c == nullptr) { return; }
            // The test's SYN carries no MSS option, so the connection would sit at
            // the 536-byte default and there would be nothing to reduce. Set the
            // size a real Ethernet peer would have negotiated.
            c->mss                          = 1460;
            std::uint16_t const originalMss = c->mss;

            auto const payload = filler(4096, std::byte{0x55});
            (void)c->send(std::span<std::byte const>{payload});
            stack.tcp.service(FuzzClock::now());
            check(seqGt(c->sndNxt, c->sndUna), "data is in flight at the original segment size");

            // The quoted sequence number must lie in the outstanding window
            // (RFC 5927 section 7.2); `snd_una` always does.
            Seq const goodSeq = c->sndUna;

            // "Fragmentation needed, next hop MTU 576", quoting our own segment.
            stack.tcp.onPathMtu(IpAddr{peerIp}, serverPort, 40007, 576, 40, goodSeq);
            check(c->mss < originalMss, "the segment size is reduced to fit the path");
            check(c->mss == 536, "the new segment size matches the reported MTU");
            check(c->sndNxt == c->sndUna,
                  "data already in flight is resent, since it can never arrive");

            // A second report claiming a *larger* MTU must not raise it back: a
            // forged or stale report should never be able to undo a real one.
            stack.tcp.onPathMtu(IpAddr{peerIp}, serverPort, 40007, 9000, 40, goodSeq);
            check(c->mss == 536, "a report of a larger MTU does not raise the segment size");

            // Nor should an absurdly small one be obeyed all the way down.
            stack.tcp.onPathMtu(IpAddr{peerIp}, serverPort, 40007, 100, 40, goodSeq);
            check(c->mss >= 216, "a tiny reported MTU is floored, not obeyed");

            // A report quoting a sequence number OUTSIDE the outstanding window is
            // an off-path forgery and must be ignored entirely (RFC 5927 s7.2).
            {
                (void)c->send(std::span<std::byte const>{payload});
                stack.tcp.service(FuzzClock::now());
                auto const mssBefore = c->mss;
                auto const nxtBefore = c->sndNxt;
                stack.tcp
                  .onPathMtu(IpAddr{peerIp}, serverPort, 40007, 300, 40, c->sndNxt + 100000U);
                check(c->mss == mssBefore, "a forged PMTU report does not change the MSS");
                check(c->sndNxt == nxtBefore,
                      "a forged PMTU report does not rewind the send window");
            }

            // Repeating a below-the-floor MTU must not rewind the window each
            // time. The old guard compared the candidate against the MSS while the
            // MSS was floored at 216, so any candidate under the floor passed for
            // ever and re-ran `snd_nxt = snd_una` on every message - a forged-ICMP
            // flood that transferred zero bytes indefinitely.
            {
                stack.tcp.service(FuzzClock::now());
                // The FIRST one is a genuine reduction (the MSS really does fall to
                // the floor) and rewinding is correct. It is every one AFTER that
                // which must be inert.
                stack.tcp.onPathMtu(IpAddr{peerIp}, serverPort, 40007, 100, 40, c->sndUna);
                stack.tcp.service(FuzzClock::now());
                auto const nxtAfterFirst = c->sndNxt;
                auto const mssAfterFirst = c->mss;
                for(int i = 0; i < 5; ++i) {
                    stack.tcp.onPathMtu(IpAddr{peerIp}, serverPort, 40007, 100, 40, c->sndUna);
                }
                check(c->mss == mssAfterFirst,
                      "repeating a below-floor MTU report does not change the MSS again");
                check(c->sndNxt == nxtAfterFirst,
                      "repeating a below-floor MTU report does not rewind the window again");
            }

            // The connection must still work afterwards.
            stack.tcp.service(FuzzClock::now());
            check(c->state == TcpState::established, "the connection survives the reduction");
            check(seqGt(c->sndNxt, c->sndUna), "and resumes sending at the smaller size");
        }

        // ------------------------------------------------- black-holed path
        // The same too-big-segment problem, but with the ICMP message filtered
        // somewhere - which on the open internet is common. Nothing tells the
        // stack what is wrong; it has to work it out from the silence.
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(19 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            auto* c = establish(stack, 40008);
            check(c != nullptr, "connection established");
            if(c == nullptr) { return; }
            c->mss                          = 1460;
            std::uint16_t const originalMss = c->mss;

            auto const payload = filler(8192, std::byte{0x77});
            (void)c->send(std::span<std::byte const>{payload});
            stack.tcp.service(FuzzClock::now());

            // Nothing is ever acknowledged and no ICMP arrives: the segments are
            // simply disappearing.
            for(int i = 0; i < 30; ++i) { link.tick(std::chrono::milliseconds{250}); }

            check(c->mss < originalMss,
                  "repeated timeouts with no progress shrink the segment size");
            check(c->mss >= 216, "the segment size is not shrunk below the floor");
            check(c->state == TcpState::established,
                  "the connection is still trying, not yet given up on");
        }

        // ------------------------------------------------ retransmit into a small window
        // A peer that is reading slowly advertises a small window. A retransmission
        // bigger than that window is not a retransmission - it is a packet the peer
        // must discard, so nothing is acknowledged, the timer fires again, and the
        // same oversized segment goes out forever. That is a permanent deadlock,
        // and it is what a slow reader produces on real hardware.
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(20 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            KvasirTcpTest::meet(stack);

            // A tiny advertised window from the very first segment.
            auto* c = establish(stack, 40009, 1000, /*window=*/200);
            check(c != nullptr, "connection established with a small window");
            c->mss = 1460;

            auto const payload = filler(8192, std::byte{0x33});
            (void)c->send(std::span<std::byte const>{payload});
            stack.tcp.service(FuzzClock::now());

            auto const firstFlight = c->sndNxt - c->sndUna;
            check(firstFlight <= 200, "the first send respects the small advertised window");

            // Nothing is acknowledged: the timer fires and retransmits.
            auto const before = link.bytesTransmitted;
            link.largestFrame = 0;
            for(int i = 0; i < 8; ++i) { link.tick(std::chrono::milliseconds{200}); }
            auto const after = link.bytesTransmitted;
            check(after > before, "a retransmission happened");

            // The retransmitted segment must still fit the window. A frame larger
            // than headers + 200 bytes means we sent something the peer will drop.
            // Judged per frame: the previous byte-count bound allowed ten windows'
            // worth and so could not fail on a single oversized retransmission.
            auto const largestPossible = 14U + KvasirTcpTest::ipHeaderSize() + 20U + 200U;
            check(link.largestFrame <= largestPossible,
                  "every retransmission stays within the advertised window");
            check(c->state == TcpState::established, "the connection is still up");
        }

        // ------------------------------------------------------- zero-window probe
        // When the window shuts completely, one byte must still go out
        // periodically. Without it, a lost window update strands the transfer
        // forever - both sides waiting for the other.
        {
            FuzzClock::reset();
            NetFuzz::NullLink link{};
            auto&             stack = link.stack;
            stack.host.secret       = NetFuzz::testKey(21 + KvasirTcpTest::keySalt);
            (void)stack.tcpListen(serverPort);
            // Forty seconds without a new acknowledgment: unreachability detection asks the peer (RFC 4861
            // section 7.3.3), and a peer that is there answers.
            KvasirTcpTest::meetAnswering(link);

            auto* c = establish(stack, 40010, 1000, /*window=*/1000);
            check(c != nullptr, "connection established");
            if(c == nullptr) { return; }

            auto const payload = filler(8192, std::byte{0x44});
            (void)c->send(std::span<std::byte const>{payload});
            stack.tcp.service(FuzzClock::now());

            // The peer acknowledges what it got and slams the window shut.
            auto shut = segment(40010, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 0);
            deliver(stack, shut);
            check(c->sndWnd == 0, "the peer's window is closed");

            auto const before = link.transmitted;
            // Forty seconds of probes. A connection that counted probes as failures shows it in `retries`
            // (checked below); dead by the end it would not be, R2 being 102.7 s even at the shortest round trip.
            for(int i = 0; i < 200; ++i) { link.tick(std::chrono::milliseconds{200}); }
            check(link.transmitted > before,
                  "the device keeps probing a closed window instead of giving up");
            check(c->state == TcpState::established,
                  "a shut window never closes the connection (RFC 1122 4.2.2.17)");
            check(c->retries == 0, "probes do not count against the retransmission retry budget");

            // And when the peer finally makes room, the transfer resumes. The ACK
            // has to cover the probe byte as well as reopening the window: Nagle
            // holds the remaining partial segment while anything is unacknowledged,
            // which is correct and would otherwise look like a stall here.
            auto reopen = segment(40010, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 4096);
            deliver(stack, reopen);
            auto const beforeResume = link.transmitted;
            stack.tcp.service(FuzzClock::now());
            check(link.transmitted > beforeResume, "the transfer resumes once the window reopens");
        }
    });

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

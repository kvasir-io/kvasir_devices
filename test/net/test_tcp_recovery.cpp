// Deterministic tests for TCP loss recovery: fast retransmit (RFC 5681) and
// the round-trip estimator (RFC 6298).
//
// These run against the real Tcp engine with a manually advanced clock, so
// the assertions are about exact timing - "the retransmission happened after
// three duplicate ACKs and before the timeout would have fired" - rather than
// about wall-clock luck. A device test can only observe that recovery is
// fast; this proves *why*.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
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
    std::printf("  %-58s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// A connection driven directly, with the frames it emits captured. Going
// through NetStack would mean building Ethernet and IP headers for every
// probe; the recovery logic lives entirely in Tcp, so drive that.
struct Harness {
    using Stack = NetFuzz::NullLink::Stack;

    NetFuzz::NullLink link{};

    Stack& stack() { return link.stack; }

    [[nodiscard]] std::size_t framesSent() const { return link.transmitted; }
};

// Build a bare TCP segment for the connection under test.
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

// Every check of this suite; main() runs it once for each place the peer's sequence numbers may lie.
void everyCheck() {
    // ---------------------------------------------------------------- RTT --
    // The estimator is a pure value type, so test it directly: feed known
    // round trips and check the derived timeout tracks them and respects the
    // configured clamps.
    {
        // Deliberately below the production floor: with tcpRtoMin (60 ms) a
        // 20 ms path clamps immediately and convergence is unobservable. The
        // floor itself is checked separately below.
        constexpr Millis32 min{5};
        constexpr Millis32 max{FuzzTraits::tcpRtoMax};
        constexpr Millis32 fallback{FuzzTraits::tcpRtoStart};

        RttEstimator e{};
        check(!e.valid(), "no estimate before the first sample");
        check(e.timeout(min, max, fallback) == fallback,
              "without a sample the configured starting timeout stands");

        // First sample seeds SRTT = R and RTTVAR = R/2, so RTO = R + 4*(R/2) = 3R.
        e.sample(Millis32{20});
        check(e.valid(), "estimator becomes valid after one sample");
        auto const first = e.timeout(min, max, fallback);
        check(first == Millis32{60}, "first sample of 20 ms derives a timeout of 3R = 60 ms");

        // A stable path drives RTTVAR towards zero, so the timeout converges
        // down towards SRTT - but never below the floor.
        for(int i = 0; i < 200; ++i) { e.sample(Millis32{20}); }
        auto const settled = e.timeout(min, max, fallback);
        check(settled < first, "timeout falls as the path proves itself stable");
        check(settled >= min, "timeout never drops below the floor");
        check(settled <= Millis32{40}, "settled timeout stays close to the true round trip");
        constexpr Millis32 productionFloor{FuzzTraits::tcpRtoMin};
        check(e.timeout(productionFloor, max, fallback) >= productionFloor,
              "the production floor (tcpRtoMin) is honoured");
        check(e.smoothed() >= Millis32{19} && e.smoothed() <= Millis32{21},
              "smoothed round trip converges on the real one");

        // A jittery path must widen the timeout, not narrow it.
        auto const beforeJitter = e.timeout(min, max, fallback);
        for(int i = 0; i < 10; ++i) { e.sample(Millis32{i % 2 ? 400U : 20U}); }
        check(e.timeout(min, max, fallback) > beforeJitter, "jitter widens the timeout");

        // Clamped at the top, however wild the samples get.
        for(int i = 0; i < 60; ++i) { e.sample(Millis32{60000}); }
        check(e.timeout(min, max, fallback) == max, "timeout is clamped to tcpRtoMax");

        // A sub-millisecond round trip must not collapse the estimate.
        RttEstimator fast{};
        fast.sample(Millis32{0});
        check(fast.timeout(min, max, fallback) >= min, "a 0 ms sample still yields a sane timeout");

        // reset() returns it to the pre-sample state.
        fast.reset();
        check(!fast.valid(), "reset clears the estimate");
    }

    // ------------------------------------------------------- fast retransmit
    // Establish a connection, send data, then withhold the ACK and deliver
    // three duplicate ACKs. The engine must resend before the RTO expires.
    {
        FuzzClock::reset();
        Harness h{};
        auto&   stack = h.stack();

        (void)stack.tcpListen(8080);

        // Seed the peer's hardware address. Segments are delivered straight to
        // the TCP engine here, so the Ethernet layer never gets a chance to
        // learn it, and every outbound segment would sit parked waiting for
        // ARP instead of going out.
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());

        std::uint16_t const peerPort = 40000;
        std::uint32_t const peerSeq  = 5000;

        IpAddr const src{Ipv4Address{"192.0.2.60"}};
        IpAddr const dst{Ipv4Address{"192.0.2.50"}};

        // on_segment validates the checksum, so fill it in the way the wire
        // would - this also exercises the real acceptance path rather than a
        // back door into the state machine.
        auto const deliver = [&](std::vector<std::byte> seg) {
            storeBigEndian<std::uint16_t>(seg, 16, 0);
            std::span<std::byte> const view{seg.data(), seg.size()};
            storeBigEndian<std::uint16_t>(seg,
                                          16,
                                          l4ChecksumIp(src,
                                                       dst,
                                                       std::to_underlying(IpProto::tcp),
                                                       std::span<std::byte const>{view}));
            stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                FuzzClock::now());
        };

        // Handshake. accept() only hands over an established connection, so
        // the third leg has to arrive first. Our initial sequence number is
        // chosen by the stack, so read it back from the half-open it made.
        deliver(segment(peerPort, 8080, peerSeq, 0, tcp_flag::syn, 4096));
        auto const next = NetFuzz::halfOpenAck(stack, peerPort);
        check(next.has_value(), "SYN created a half-open in the listen backlog");

        deliver(segment(peerPort, 8080, peerSeq + 1, next.value_or(0), tcp_flag::ack, 4096));
        auto const* raw = stack.tcp.conns.data();
        check(raw->state == TcpState::established, "connection reached Established");

        auto conn = stack.accept(8080);
        check(static_cast<bool>(conn), "listener handed over the established connection");

        // Queue enough data for several segments and let the engine send.
        std::vector<std::byte> payload(4000, std::byte{'x'});
        auto const             queued = conn.send(payload);
        check(queued > 0, "application data accepted into the send ring");
        stack.serviceFast(FuzzClock::now());

        std::size_t const afterSend = h.framesSent();
        check(afterSend > 0, "data segments were transmitted");
        check(seqGt(raw->sndNxt, raw->sndUna), "data is genuinely in flight (snd_nxt advanced)");

        std::uint32_t const stuckAck = raw->sndUna.value();
        auto const dup = segment(peerPort, 8080, peerSeq + 1, stuckAck, tcp_flag::ack, 4096);

        // Two duplicates must NOT trigger anything (a single reordered
        // segment is not evidence of loss).
        deliver(dup);
        deliver(dup);
        check(h.framesSent() == afterSend, "two duplicate ACKs do not trigger a resend");
        check(raw->dupAcks == 2, "duplicate ACKs are counted");

        // The third does, and it must happen immediately - long before the
        // retransmission timeout would have fired.
        deliver(dup);
        check(h.framesSent() > afterSend, "the third duplicate ACK triggers a retransmission");
        check(raw->retries == 0, "fast retransmit does not consume a timeout retry");
        check(!raw->rttTiming, "no RTT sample is taken across a retransmission (Karn)");

        // An ACK that actually advances clears the duplicate counter.
        deliver(
          segment(peerPort, 8080, peerSeq + 1, (raw->sndUna + 1).value(), tcp_flag::ack, 4096));
        check(raw->dupAcks == 0, "a fresh ACK resets the duplicate counter");
    }

    // ------------------------------------------------- half-open slot reuse
    // A connection that dies before the application ever accepts it has no
    // owner. If the engine waits for a release that can never come, every
    // abandoned half-open leaks a slot and a SYN flood disables TCP until
    // reboot.
    {
        FuzzClock::reset();
        Harness h{};
        auto&   stack = h.stack();
        (void)stack.tcpListen(8080);
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());

        IpAddr const src{Ipv4Address{"192.0.2.60"}};
        IpAddr const dst{Ipv4Address{"192.0.2.50"}};
        auto const   halfOpen = [&](std::uint16_t sport) {
            auto seg = segment(sport, 8080, 1000, 0, tcp_flag::syn, 4096);
            storeBigEndian<std::uint16_t>(seg, 16, 0);
            std::span<std::byte> const view{seg.data(), seg.size()};
            storeBigEndian<std::uint16_t>(seg,
                                          16,
                                          l4ChecksumIp(src,
                                                       dst,
                                                       std::to_underlying(IpProto::tcp),
                                                       std::span<std::byte const>{view}));
            stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                FuzzClock::now());
        };

        std::size_t const backlog = FuzzTraits::tcpBacklog;

        // Flood with SYNs that are never completed, then let every one of them exhaust its retransmissions: its
        // SYN-ACK goes again tcpMaxRetries times, the timer doubling from tcpRtoStart up to tcpRtoMax, and it is
        // given up at the timeout after the last - 1 + 2 + ... + 32 + 60 + 60 + 60 = 243 s with the default traits.
        constexpr std::chrono::milliseconds halfOpenLifetime = [] {
            std::chrono::milliseconds rto{FuzzTraits::tcpRtoStart};
            std::chrono::milliseconds total{0};
            for(unsigned timeout = 0; timeout <= FuzzTraits::tcpMaxRetries; ++timeout) {
                total += rto;
                rto = std::min(rto * 2, std::chrono::milliseconds{FuzzTraits::tcpRtoMax});
            }
            return total;
        }();
        for(std::size_t round = 0; round < 3; ++round) {
            for(std::size_t i = 0; i < backlog; ++i) {
                halfOpen(static_cast<std::uint16_t>(30000 + round * 100 + i));
            }
            for(std::chrono::milliseconds waited{0}; waited <= halfOpenLifetime;
                waited += std::chrono::milliseconds{1000})
            {
                h.link.tick(std::chrono::milliseconds{1000});
            }
        }

        std::size_t occupied = 0;
        for(auto const& c : stack.tcp.conns) {
            if(c.used || c.state != TcpState::closed) { ++occupied; }
        }
        check(occupied == 0, "abandoned half-opens never took a connection slot");
        check(stack.tcp.backlog.pending() == 0, "and every one left the backlog in the end");

        // And the device must still accept a real connection afterwards.
        halfOpen(45000);
        check(NetFuzz::halfOpenAck(stack, 45000).has_value(),
              "a new SYN is still answered after a flood of abandoned half-opens");
    }

    // ------------------------------------------------- closing states -----
    //
    // FIN_WAIT2 and TIME_WAIT are the two states a connection sits in with
    // nothing left to do but wait, and NOTHING tested either of them - not one
    // file in this suite mentioned them, and `tcp_fin_wait2_timeouts` read zero
    // on hardware after every suite had run.
    //
    // They matter because both hold a connection SLOT, and there are sixteen.
    // A peer that half-closes and vanishes parks one in FinWait2 for ever if
    // the timeout does not fire, and a device that never leaves TimeWait runs
    // out of slots on a busy link. Neither failure looks like a bug: the device
    // simply stops accepting connections after a while.
    //
    // Reaching them means waiting out sixty seconds and ten. That is what the
    // injectable clock is FOR - here on the host, where advancing time is free
    // and safe. On the device the same jump would trip the SPI bus deadline
    // (20 ms) and TxStallTimeout (2 s), restarting the chip and destroying the
    // very state being aged.
    {
        FuzzClock::reset();
        Harness h{};
        auto&   stack     = h.stack();
        stack.host.secret = NetFuzz::testKey(0x51c7 + KvasirTcpTest::keySalt);
        check(stack.tcp.listen(8080), "listener for the closing-state tests");

        IpAddr const src{Ipv4Address{"192.0.2.60"}};
        IpAddr const dst{Ipv4Address{"192.0.2.50"}};

        // Same shape as the deliver above: the checksum is filled in the way
        // the wire would, so this goes through the real acceptance path.
        auto const deliver = [&](std::vector<std::byte> seg) {
            storeBigEndian<std::uint16_t>(seg, 16, 0);
            std::span<std::byte> const view{seg.data(), seg.size()};
            storeBigEndian<std::uint16_t>(seg,
                                          16,
                                          l4ChecksumIp(src,
                                                       dst,
                                                       std::to_underlying(IpProto::tcp),
                                                       std::span<std::byte const>{view}));
            stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                FuzzClock::now());
        };

        // ---- FIN_WAIT2: we closed, they acknowledged, then went silent -----
        std::uint16_t const portA = 40001;
        deliver(segment(portA, 8080, 1000, 0, tcp_flag::syn, 4096));
        deliver(segment(portA,
                        8080,
                        1001,
                        NetFuzz::halfOpenAck(stack, portA).value_or(0),
                        tcp_flag::ack,
                        4096));
        auto const* a     = stack.tcp.conns.data();
        auto        connA = stack.accept(8080);
        check(a->state == TcpState::established, "a connection to half-close is established");

        connA.close();
        stack.serviceFast(FuzzClock::now());
        check(a->state == TcpState::finWait1, "close() sends our FIN");

        // They acknowledge our FIN and then say nothing further - no FIN of
        // their own. This is the state a peer that crashed after reading leaves
        // behind, and it is indistinguishable from one that is merely slow.
        deliver(segment(portA, 8080, 1001, a->sndNxt.value(), tcp_flag::ack, 4096));
        check(a->state == TcpState::finWait2, "their ACK moves us to FinWait2");

        auto const timeoutsBefore = stack.host.stats.tcpFinWait2Timeouts;
        FuzzClock::advance(std::chrono::seconds{61});
        stack.serviceFast(FuzzClock::now());
        check(a->state == TcpState::closed,
              "a peer that never sends its FIN does not hold the slot for ever");
        check(stack.host.stats.tcpFinWait2Timeouts == timeoutsBefore + 1,
              "and the reclaim is counted");

        // ---- TIME_WAIT: a full close, then the quiet period ---------------
        std::uint16_t const portB = 40002;
        deliver(segment(portB, 8080, 2000, 0, tcp_flag::syn, 4096));
        deliver(segment(portB,
                        8080,
                        2001,
                        NetFuzz::halfOpenAck(stack, portB).value_or(0),
                        tcp_flag::ack,
                        4096));
        decltype(stack.tcp.conns.data()) b = nullptr;
        for(auto& c : stack.tcp.conns) {
            if(c.used && c.state == TcpState::established && c.remotePort == portB) { b = &c; }
        }
        check(b != nullptr, "a second connection was created");
        if(b != nullptr) {
            auto connB = stack.accept(8080);
            connB.close();
            stack.serviceFast(FuzzClock::now());
            // They ACK our FIN and send their own, which we acknowledge: the
            // active closer waits out 2*MSL before the slot may be reused.
            deliver(segment(portB, 8080, 2001, b->sndNxt.value(), tcp_flag::ack, 4096));
            deliver(
              segment(portB, 8080, 2001, b->sndNxt.value(), tcp_flag::fin | tcp_flag::ack, 4096));
            check(b->state == TcpState::timeWait, "a full close parks us in TimeWait");

            FuzzClock::advance(std::chrono::seconds{11});
            stack.serviceFast(FuzzClock::now());
            check(b->state == TcpState::closed,
                  "TimeWait is left once the quiet period has passed");
        }

        // ---- FIN_WAIT2 with a peer still sending: a half-close, not a vanished peer ----
        //
        // Our FIN is acknowledged and the peer goes on sending - the half-close of RFC 9293 section 3.6, which the
        // application reads to its end. The deadline is for a peer that went silent: while a handle holds the
        // connection, every segment from it starts the wait again, so only sixty seconds of silence reclaim the slot.
        std::uint16_t const portC = 40003;
        deliver(segment(portC, 8080, 3000, 0, tcp_flag::syn, 4096));
        deliver(segment(portC,
                        8080,
                        3001,
                        NetFuzz::halfOpenAck(stack, portC).value_or(0),
                        tcp_flag::ack,
                        4096));
        decltype(stack.tcp.conns.data()) half = nullptr;
        for(auto& c : stack.tcp.conns) {
            if(c.used && c.state == TcpState::established && c.remotePort == portC) { half = &c; }
        }
        check(half != nullptr, "a third connection was created");
        if(half != nullptr) {
            auto connC = stack.accept(8080);
            connC.close();
            stack.serviceFast(FuzzClock::now());
            deliver(segment(portC, 8080, 3001, half->sndNxt.value(), tcp_flag::ack, 4096));
            check(half->state == TcpState::finWait2, "precondition: the peer acknowledged our FIN");

            auto const                   halfClosedBefore = stack.host.stats.tcpFinWait2Timeouts;
            std::vector<std::byte> const chunk(100, std::byte{0x63});
            std::vector<std::byte>       into(100);
            std::size_t                  read = 0;
            for(std::uint32_t i = 0; i < 9; ++i) {   // ninety seconds, a hundred octets every ten
                FuzzClock::advance(std::chrono::seconds{10});
                stack.serviceFast(FuzzClock::now());
                deliver(segment(portC,
                                8080,
                                3001 + (100 * i),
                                half->sndNxt.value(),
                                tcp_flag::ack,
                                4096,
                                chunk));
                read += connC.receive(into).size();
            }
            check(half->state == TcpState::finWait2
                    && stack.host.stats.tcpFinWait2Timeouts == halfClosedBefore,
                  "a peer still sending ninety seconds after our FIN is not cut off");
            check(read == 900, "and the application reads all of it");

            FuzzClock::advance(std::chrono::seconds{61});
            stack.serviceFast(FuzzClock::now());
            check(half->state == TcpState::closed
                    && stack.host.stats.tcpFinWait2Timeouts == halfClosedBefore + 1,
                  "sixty seconds of silence after its last segment reclaim the slot, handle held "
                  "or not");
            connC.reset();
        }

        // The application's own handle keeps its slot marked `used` for as long
        // as it exists - that is the handle doing its job, not a leak - so give
        // it back before asking whether anything was left behind.
        connA.reset();
        stack.serviceFast(FuzzClock::now());

        std::size_t occupied = 0;
        for(auto const& c : stack.tcp.conns) {
            if(c.used || c.state != TcpState::closed) { ++occupied; }
        }
        check(occupied == 0, "neither closing state leaked a connection slot");
    }
}

}   // namespace

int main() {
    std::printf("TCP recovery tests\n");
    KvasirTcpTest::forEachPeerShift(everyCheck);

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures ? 1 : 0;
}

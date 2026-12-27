// The handshake's round trip: the first RTT sample of a connection, and what may not give one.
//
// RFC 6298 section 2.2: "When the first RTT measurement R is made, the host MUST set SRTT <- R, RTTVAR <- R/2,
// RTO <- SRTT + max (G, K*RTTVAR)" (K = 4), so a first sample of R makes the timeout 3R until the next one. The
// stack took none from the handshake - processSynSent and SYN-RECEIVED set SND.UNA directly and connect() did not
// time the SYN - so the first sample was the first data echo, whatever had delayed it. Linux v6.12 takes it from the
// SYN-ACK (net/ipv4/tcp_input.c, tcp_clean_rtx_queue: FLAG_SYN_ACKED) and from the third step
// (tcp_synack_rtt_meas), by the echoed timestamp where there is one (tcp_ack_update_rtt, RFC 7323 section 4), and
// by the clock only from a SYN-ACK sent once ("!req->num_retrans") - Karn's rule (RFC 6298 section 3).
//
// One more case than Linux's: a SYN or SYN-ACK that waited behind the neighbour's resolution left with the time
// it was built at, in its TSval and in the timer, so its round trip holds the wait - a SYN parked 3 s gave an RTO
// of 9 s. No sample from such a handshake: the guard.
//
// And the estimator: RFC 6298 section 2.3's formula, except that RTTVAR grows at an eighth of the gain when the
// round trip FELL (Linux tcp_rtt_estimator, "m < 0 ... m >>= 3"): by the formula alone a short sample after a long
// one raised the timeout it should lower.

#include "TcpTestHelpers.hpp"

#include <chrono>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;

void check(bool               ok,
           std::string const& what) {
    std::printf("  %-74s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// RFC 6298 (5.7): the timeout after a handshake that timed out, written out here (not the stack's constant).
constexpr Millis32 threeSeconds{3000};

constexpr std::uint16_t peerPort   = 8080;
constexpr std::uint16_t listenPort = 7000;
constexpr std::uint16_t clientPort = 41000;

using Stack = NetFuzz::NullLink::Stack;

// The timestamps option alone (RFC 7323 section 3.2: kind 8, length 10), behind two NOPs.
std::vector<std::byte> timestampOption(std::uint32_t value,
                                       std::uint32_t echo) {
    std::vector<std::byte> o(12);
    o[0] = std::byte{1};
    o[1] = std::byte{1};
    o[2] = std::byte{8};
    o[3] = std::byte{10};
    storeBigEndian<std::uint32_t>(o, 4, value);
    storeBigEndian<std::uint32_t>(o, 8, echo);
    return o;
}

// MSS and, with `echo`, the timestamps option echoing it: a SYN-ACK's or a SYN's options.
std::vector<std::byte> synOptions(std::optional<std::uint32_t> echo,
                                  std::uint32_t                value = 7000) {
    auto options = mssOption(1460);
    if(echo) {
        auto const ts = timestampOption(value, *echo);
        options.insert(options.end(), ts.begin(), ts.end());
    }
    return options;
}

// The last TCP segment among the frames kept.
std::optional<WireSegment> lastTcp(NetFuzz::NullLink const& link) {
    std::optional<WireSegment> last;
    for(auto const& frame : link.frames) {
        if(auto const seg = lastTcpSegment(frame)) { last = seg; }
    }
    return last;
}

std::size_t tcpCount(NetFuzz::NullLink const& link) {
    std::size_t n = 0;
    for(auto const& frame : link.frames) {
        if(lastTcpSegment(frame)) { ++n; }
    }
    return n;
}

// Our own address in this round's family, the neighbour unknown.
void ourAddressOnly(Stack& stack) {
    if(peerOverIpv6) {
        ourIp6                 = linkLocalFromMac(stack.host.mac);
        stack.host.v6LinkLocal = ourIp6;
    }
}

// The neighbour's answer to the question its first frame raised: the frames parked for it leave.
void neighbourAnswers(Stack& stack) {
    if(peerOverIpv6) {
        stack.ndp.learn(inFamily(peerIp).v6(), peerMac, FuzzClock::now());
    } else {
        stack.arp.learn(peerIp, peerMac, FuzzClock::now());
    }
}

struct Board {
    NetFuzz::NullLink link;

    explicit Board(bool known = true) {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(0x7a7 + keySalt);
        link.keepFrames        = true;
        if(known) {
            meet(link.stack);
        } else {
            ourAddressOnly(link.stack);
        }
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    Stack& stack() { return link.stack; }
};

// connect() and the SYN it sent.
auto* openActively(Board&                      board,
                   std::optional<WireSegment>& syn) {
    board.link.frames.clear();
    auto* c = board.stack().tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    syn     = lastTcp(board.link);
    return c;
}

// The peer's SYN-ACK to `syn`, `echo` its timestamp echo (none: no timestamps).
void synAck(Board&                       board,
            WireSegment const&           syn,
            std::optional<std::uint32_t> echo) {
    auto const options = synOptions(echo);
    auto       seg = segmentWithOptions(peerPort,
                                        syn.sport,
                                        5000,
                                        syn.seq + 1,
                                        static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                                        65535,
                                        std::span<std::byte const>{options});
    deliver(board.stack(), seg);
}

// The peer's SYN to our listening port, and the SYN-ACK the backlog answered with.
std::optional<WireSegment> peerSyn(Board& board,
                                   bool   timestamps) {
    board.stack().tcp.listen(listenPort);
    board.link.frames.clear();
    std::vector<std::byte> options;
    if(timestamps) { options = timestampOption(9000, 0); }
    auto syn = segmentWithOptions(clientPort,
                                  listenPort,
                                  1000,
                                  0,
                                  tcp_flag::syn,
                                  65535,
                                  std::span<std::byte const>{options});
    deliver(board.stack(), syn);
    return lastTcp(board.link);
}

// The third step, `echo` its timestamp echo.
auto* thirdStep(Board&                       board,
                std::optional<std::uint32_t> echo) {
    auto const* half = findHalfOpen(board.stack(), clientPort, listenPort);
    if(half == nullptr) { return static_cast<decltype(findConn(board.stack(), 0, 0))>(nullptr); }
    std::vector<std::byte> options;
    if(echo) { options = timestampOption(9100, *echo); }
    auto ack = segmentWithOptions(clientPort,
                                  listenPort,
                                  1001,
                                  (half->iss + 1U).value(),
                                  tcp_flag::ack,
                                  65535,
                                  std::span<std::byte const>{options});
    deliver(board.stack(), ack);
    return findConn(board.stack(), clientPort, listenPort);
}

// ---------------------------------------------------------------- the samples

// RFC 6298 section 2.2 for the SYN-ACK 100 ms after our SYN: SRTT 100 ms, RTTVAR 50 ms, and the timeout of the
// first data 100 + 4 x 50 = 300 ms (3R). Both ways of measuring: by the clock (no timestamps) and by the echo.
void testTheSynAckGivesTheFirstSample() {
    std::printf("the SYN-ACK is the first sample\n");
    for(bool const timestamps : {false, true}) {
        Board                      board;
        std::optional<WireSegment> syn;
        auto*                      c = openActively(board, syn);
        if(c == nullptr || !syn || !syn->hasTimestamps) {
            check(false, "precondition: a SYN, with timestamps");
            continue;
        }
        FuzzClock::advance(100ms);
        synAck(board, *syn, timestamps ? std::optional{syn->tsVal} : std::nullopt);
        std::string const how = timestamps ? " (by the echo)" : " (by the clock)";
        check(c->state == TcpState::established && c->ts.ok == timestamps,
              "precondition: established" + how);
        check(c->rtt.valid() && c->rtt.smoothed() == 100ms && c->rtt.variation() == 50ms,
              "SRTT = R = 100 ms, RTTVAR = R/2" + how);
        std::vector<std::byte> const data(100, std::byte{0x41});
        (void)c->send(std::span<std::byte const>{data});
        board.stack().tcp.service(FuzzClock::now());
        check(c->rtoRunning && c->rto == 300ms,
              "and the first data's timeout is 3R = 300 ms" + how);
    }
}

// The third step 100 ms after the backlog's SYN-ACK: the same first sample, by the clock and by the echo.
void testTheThirdStepGivesTheFirstSample() {
    std::printf("the third step is the first sample\n");
    for(bool const timestamps : {false, true}) {
        Board      board;
        auto const synAckSent = peerSyn(board, timestamps);
        if(!synAckSent || synAckSent->hasTimestamps != timestamps) {
            check(false, "precondition: the SYN-ACK");
            continue;
        }
        FuzzClock::advance(100ms);
        auto* c = thirdStep(board, timestamps ? std::optional{synAckSent->tsVal} : std::nullopt);
        std::string const how = timestamps ? " (by the echo)" : " (by the clock)";
        check(c != nullptr && c->state == TcpState::established, "precondition: established" + how);
        if(c == nullptr) { continue; }
        check(c->rtt.valid() && c->rtt.smoothed() == 100ms && c->rtt.variation() == 50ms,
              "SRTT = R = 100 ms, RTTVAR = R/2" + how);
    }
}

// Karn (RFC 6298 section 3): an acknowledgement of a SYN sent twice does not say which copy it answers - no sample
// by the clock. The echoed timestamp does say (RFC 7323 section 4), and measures from the copy it echoes.
void testASynSentAgainIsMeasuredOnlyByItsEcho() {
    std::printf("a SYN or SYN-ACK sent again\n");
    for(bool const timestamps : {false, true}) {
        std::string const how = timestamps ? " (by the echo)" : " (by the clock)";
        {
            Board                      board;
            std::optional<WireSegment> syn;
            auto*                      c = openActively(board, syn);
            if(c == nullptr || !syn) {
                check(false, "precondition: a SYN");
                continue;
            }
            board.link.frames.clear();
            board.link.tick(FuzzTraits::tcpRtoStart);   // the SYN's timer: it goes again
            auto const again = lastTcp(board.link);
            if(!again || again->flags != tcp_flag::syn) {
                check(false, "precondition: the SYN again");
                continue;
            }
            FuzzClock::advance(100ms);
            synAck(board, *again, timestamps ? std::optional{again->tsVal} : std::nullopt);
            check(c->state == TcpState::established, "precondition: established" + how);
            if(timestamps) {
                check(c->rtt.valid() && c->rtt.smoothed() == 100ms,
                      "SYN-SENT: a SYN sent again is measured from the copy the echo names");
            } else {
                check(!c->rtt.valid(), "SYN-SENT: a SYN sent again gives no sample by the clock");
            }
        }
        {
            Board      board;
            auto const first = peerSyn(board, timestamps);
            if(!first) {
                check(false, "precondition: the SYN-ACK");
                continue;
            }
            board.link.frames.clear();
            board.link.tick(
              FuzzTraits::tcpRtoStart);   // the backlog's timer: the SYN-ACK goes again
            auto const again = lastTcp(board.link);
            if(!again || again->flags != (tcp_flag::syn | tcp_flag::ack)) {
                check(false, "precondition: the SYN-ACK again");
                continue;
            }
            FuzzClock::advance(100ms);
            auto* c = thirdStep(board, timestamps ? std::optional{again->tsVal} : std::nullopt);
            if(c == nullptr) {
                check(false, "precondition: established" + how);
                continue;
            }
            if(timestamps) {
                check(
                  c->rtt.valid() && c->rtt.smoothed() == 100ms,
                  "SYN-RECEIVED: a SYN-ACK sent again is measured from the copy the echo names");
            } else {
                check(!c->rtt.valid(),
                      "SYN-RECEIVED: a SYN-ACK sent again gives no sample by the clock");
            }
        }
    }
    {
        // The SYN sent twice, the SYN-ACK echoing the FIRST copy's TSval - as a server does that keeps the first
        // SYN's timestamp for its handshake (Linux's tcp_check_req, this stack's backlog): the echo does not say
        // which copy was answered, and measured from the first it holds our own timeout. No sample; the first
        // acknowledgement of data gives one.
        Board                      board;
        std::optional<WireSegment> syn;
        auto*                      c = openActively(board, syn);
        if(c == nullptr || !syn || !syn->hasTimestamps) {
            check(false, "precondition: a SYN, with timestamps");
        } else {
            board.link.frames.clear();
            board.link.tick(FuzzTraits::tcpRtoStart);
            auto const again = lastTcp(board.link);
            if(!again || again->flags != tcp_flag::syn || again->tsVal == syn->tsVal) {
                check(false, "precondition: the SYN again, with a newer TSval");
            } else {
                FuzzClock::advance(100ms);
                synAck(board, *again, std::optional{syn->tsVal});
                check(c->state == TcpState::established && c->ts.ok,
                      "precondition: established (by the echo)");
                check(!c->rtt.valid(),
                      "SYN-SENT: an echo of a copy before the last gives no sample");
                std::vector<std::byte> const data(100, std::byte{0x41});
                (void)c->send(std::span<std::byte const>{data});
                board.stack().tcp.service(FuzzClock::now());
                check(c->rtoRunning && c->rto == threeSeconds,
                      "and the first data's timeout is 3 s (RFC 6298 (5.7): the SYN timed out), "
                      "not 3 x the stretched echo");
            }
        }
    }
    for(bool const timestamps : {false, true}) {
        // A SYN repeated to the backlog draws its SYN-ACK again at once, outside the timer (processHalfOpen): two
        // copies are out then as after a timeout, and the third step may be to either. The timer's count stays 0
        // (the schedule is kept), so it is the repeat itself that ends the clock's measure (Linux v6.12:
        // inet_rtx_syn_ack bumps num_retrans, tcp_synack_rtt_meas asks "!req->num_retrans").
        std::string const how = timestamps ? " (by the echo)" : " (by the clock)";
        Board             board;
        auto const        first = peerSyn(board, timestamps);
        if(!first) {
            check(false, "precondition: the SYN-ACK");
            continue;
        }
        FuzzClock::advance(FuzzTraits::tcpOutOfWindowAckInterval);
        board.link.frames.clear();
        std::vector<std::byte> options;
        if(timestamps) { options = timestampOption(9050, 0); }
        auto repeat = segmentWithOptions(clientPort,
                                         listenPort,
                                         1000,
                                         0,
                                         tcp_flag::syn,
                                         65535,
                                         std::span<std::byte const>{options});
        deliver(board.stack(), repeat);
        auto const  again = lastTcp(board.link);
        auto const* half  = findHalfOpen(board.stack(), clientPort, listenPort);
        if(!again || again->flags != (tcp_flag::syn | tcp_flag::ack) || half == nullptr
           || half->retries != 0)
        {
            check(false,
                  "precondition: the repeated SYN drew the SYN-ACK again, the timer's count 0"
                    + how);
            continue;
        }
        FuzzClock::advance(100ms);
        auto* c = thirdStep(board, timestamps ? std::optional{again->tsVal} : std::nullopt);
        if(c == nullptr) {
            check(false, "precondition: established" + how);
            continue;
        }
        if(timestamps) {
            check(c->rtt.valid() && c->rtt.smoothed() == 100ms,
                  "SYN-RECEIVED: a SYN-ACK a repeated SYN drew is measured from the copy the echo "
                  "names");
        } else {
            check(!c->rtt.valid(),
                  "SYN-RECEIVED: a SYN-ACK a repeated SYN drew gives no sample by the clock");
        }
    }
    {
        // A simultaneous open (RFC 9293 section 3.5, figure 7): our SYN goes again as the SYN|ACK, and the peer's
        // SYN-ACK acknowledges ISS + 1 for either copy.
        Board                      board;
        std::optional<WireSegment> syn;
        auto*                      c = openActively(board, syn);
        if(c == nullptr || !syn) {
            check(false, "precondition: a SYN");
            return;
        }
        FuzzClock::advance(50ms);
        auto theirs = segment(peerPort, syn->sport, 5000, 0, tcp_flag::syn, 65535);
        deliver(board.stack(), theirs);
        FuzzClock::advance(50ms);
        auto synAckOfTheirs = segment(peerPort,
                                      syn->sport,
                                      5000,
                                      syn->seq + 1,
                                      static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                                      65535);
        deliver(board.stack(), synAckOfTheirs);
        check(c->state == TcpState::established && !c->rtt.valid(),
              "a simultaneous open's SYN|ACK is our SYN again: no sample by the clock");
    }
}

// RFC 6298 (5.7): "If the timer expires awaiting the ACK of a SYN segment and the TCP implementation is using an
// RTO less than 3 seconds, the RTO MUST be re-initialized to 3 seconds when data transmission begins (i.e., after
// the three-way handshake completes)." The SYN, or the backlog's SYN-ACK, sent again on its timer (1 s), the
// handshake completing 100 ms later with no sample by the clock (Karn): the first data's timeout is 3 s, not the
// start value - which sent the FIN of a LAST-ACK again a second after it, where Linux waits three
// (tcp_init_metrics, net/ipv4/tcp_metrics.c, TCP_TIMEOUT_FALLBACK). A sample (the echo names the copy) decides as
// ever; a SYN-ACK drawn again by a repeated SYN is no timeout - the start value stands (RFC 6298 section 2.1; Linux
// falls back to 3 s whenever the handshake gave no sample).
void testAHandshakeThatTimedOutStartsAtThreeSeconds() {
    std::printf("a handshake that timed out: the timeout starts at 3 s\n");
    std::vector<std::byte> const data(100, std::byte{0x43});
    for(bool const timestamps : {false, true}) {
        std::string const how      = timestamps ? " (by the echo)" : " (by the clock)";
        auto const        expected = timestamps ? Millis32{300} : threeSeconds;
        {
            Board                      board;
            std::optional<WireSegment> syn;
            auto*                      c = openActively(board, syn);
            if(c == nullptr || !syn) {
                check(false, "precondition: a SYN");
                continue;
            }
            board.link.frames.clear();
            board.link.tick(FuzzTraits::tcpRtoStart);
            auto const again = lastTcp(board.link);
            if(!again || again->flags != tcp_flag::syn) {
                check(false, "precondition: the SYN again");
                continue;
            }
            FuzzClock::advance(100ms);
            synAck(board, *again, timestamps ? std::optional{again->tsVal} : std::nullopt);
            (void)c->send(std::span<std::byte const>{data});
            board.stack().tcp.service(FuzzClock::now());
            check(c->state == TcpState::established && c->rtoRunning && c->rto == expected,
                  "SYN-SENT, the SYN timed out: the first data's timeout "
                    + std::to_string(expected.count()) + " ms" + how);
        }
        {
            Board      board;
            auto const first = peerSyn(board, timestamps);
            if(!first) {
                check(false, "precondition: the SYN-ACK");
                continue;
            }
            board.link.frames.clear();
            board.link.tick(FuzzTraits::tcpRtoStart);
            auto const again = lastTcp(board.link);
            if(!again || again->flags != (tcp_flag::syn | tcp_flag::ack)) {
                check(false, "precondition: the SYN-ACK again");
                continue;
            }
            FuzzClock::advance(100ms);
            auto* c = thirdStep(board, timestamps ? std::optional{again->tsVal} : std::nullopt);
            if(c == nullptr) {
                check(false, "precondition: established" + how);
                continue;
            }
            (void)c->send(std::span<std::byte const>{data});
            board.stack().tcp.service(FuzzClock::now());
            check(c->rtoRunning && c->rto == expected,
                  "SYN-RECEIVED, the SYN-ACK timed out: the first data's timeout "
                    + std::to_string(expected.count()) + " ms" + how);
        }
    }
    // A simultaneous open (RFC 9293 section 3.5, figure 7): the timer that expired awaited our SYN, before the
    // peer's SYN came, or our SYN-ACK after it. By the clock, which takes no sample across either.
    for(bool const synAckTimedOut : {false, true}) {
        std::string const          which = synAckTimedOut ? "its SYN-ACK" : "its SYN";
        Board                      board;
        std::optional<WireSegment> syn;
        auto*                      c = openActively(board, syn);
        if(c == nullptr || !syn) {
            check(false, "precondition: a SYN");
            continue;
        }
        if(!synAckTimedOut) { board.link.tick(FuzzTraits::tcpRtoStart); }
        FuzzClock::advance(100ms);
        auto peerSyn = segment(peerPort, syn->sport, 7000, 0, tcp_flag::syn, 65535);
        deliver(board.stack(), peerSyn);
        if(c->state != TcpState::synReceived) {
            check(false, "precondition: a simultaneous open");
            continue;
        }
        if(synAckTimedOut) {
            board.link.frames.clear();
            board.link.tick(FuzzTraits::tcpRtoStart);
            auto const again = lastTcp(board.link);
            if(!again || again->flags != (tcp_flag::syn | tcp_flag::ack)) {
                check(false, "precondition: the SYN-ACK again");
                continue;
            }
        }
        FuzzClock::advance(100ms);
        auto peerSynAck = segment(peerPort,
                                  syn->sport,
                                  7000,
                                  (c->iss + 1U).value(),
                                  tcp_flag::syn | tcp_flag::ack,
                                  65535);
        deliver(board.stack(), peerSynAck);
        (void)c->send(std::span<std::byte const>{data});
        board.stack().tcp.service(FuzzClock::now());
        check(c->state == TcpState::established && !c->rtt.valid() && c->rtoRunning
                && c->rto == threeSeconds,
              "a simultaneous open, " + which + " timed out: the first data's timeout 3000 ms");
    }
    {
        // A repeated SYN drew the SYN-ACK again, no timer: no sample by the clock, and no timeout either.
        Board      board;
        auto const first = peerSyn(board, false);
        if(!first) {
            check(false, "precondition: the SYN-ACK");
            return;
        }
        FuzzClock::advance(FuzzTraits::tcpOutOfWindowAckInterval);
        auto repeat = segment(clientPort, listenPort, 1000, 0, tcp_flag::syn, 65535);
        deliver(board.stack(), repeat);
        FuzzClock::advance(100ms);
        auto* c = thirdStep(board, std::nullopt);
        if(c == nullptr) {
            check(false, "precondition: established");
            return;
        }
        (void)c->send(std::span<std::byte const>{data});
        board.stack().tcp.service(FuzzClock::now());
        check(!c->rtt.valid() && c->rtoRunning && c->rto == FuzzTraits::tcpRtoStart,
              "a SYN-ACK a repeated SYN drew: no timeout, the start value stands");
    }
}

// Our SYN is built when the neighbour's address is there (Tcp::sendOwedControl), with the TSval, the timer and the clock of
// then: the 300 ms before are in no sample. A SYN-ACK - the backlog's, or a simultaneous open's - waits built, and
// leaves with the TSval of before: the handshake gives no sample, by either measure.
void testAHandshakeThatWaitedForTheNeighbourGivesNoSample() {
    std::printf("a SYN or SYN-ACK parked behind the neighbour's resolution\n");
    for(bool const timestamps : {false, true}) {
        std::string const how = timestamps ? " (by the echo)" : " (by the clock)";
        {
            Board                      board{/*known=*/false};
            auto const                 before = board.link.stack.host.stats.tcpSegmentsRefused;
            std::optional<WireSegment> none;
            auto*                      c = openActively(board, none);
            check(c != nullptr && !none && board.link.stack.host.stats.tcpSegmentsRefused == before,
                  "the SYN waits for the neighbour, counted as no refusal" + how);
            if(c == nullptr) { continue; }
            FuzzClock::advance(300ms);
            neighbourAnswers(board.stack());
            board.stack().tcp.service(FuzzClock::now());
            auto const syn = lastTcp(board.link);
            if(!syn || syn->flags != tcp_flag::syn || tcpCount(board.link) != 1) {
                check(false, "precondition: the SYN leaves, once");
                continue;
            }
            FuzzClock::advance(10ms);
            synAck(board, *syn, timestamps ? std::optional{syn->tsVal} : std::nullopt);
            check(c->state == TcpState::established && c->rtt.valid() && c->rtt.smoothed() == 10ms,
                  "SYN-SENT: its SYN-ACK is the first sample, without the wait" + how);
        }
        {
            Board                      board;
            std::optional<WireSegment> syn;
            auto*                      c = openActively(board, syn);
            if(c == nullptr || !syn) {
                check(false, "precondition: a SYN");
                continue;
            }
            board.stack().arp.clear();
            board.stack().ndp.clear();
            board.link.frames.clear();
            auto const theirOptions = synOptions(timestamps ? std::optional{0U} : std::nullopt);
            auto       theirs       = segmentWithOptions(peerPort,
                                                         syn->sport,
                                                         5000,
                                                         0,
                                                         tcp_flag::syn,
                                                         65535,
                                                         std::span<std::byte const>{theirOptions});
            deliver(board.stack(), theirs);
            FuzzClock::advance(300ms);
            neighbourAnswers(board.stack());
            auto const ours = lastTcp(board.link);
            if(!ours || ours->flags != (tcp_flag::syn | tcp_flag::ack)) {
                check(false, "precondition: a simultaneous open's SYN-ACK leaves");
                continue;
            }
            FuzzClock::advance(10ms);
            synAck(board, *syn, timestamps ? std::optional{ours->tsVal} : std::nullopt);
            check(c->state == TcpState::established && !c->rtt.valid(),
                  "a simultaneous open's SYN-ACK gives no sample" + how);
            std::vector<std::byte> const data(100, std::byte{0x42});
            (void)c->send(std::span<std::byte const>{data});
            board.stack().tcp.service(FuzzClock::now());
            auto const             sent = lastTcp(board.link);
            std::vector<std::byte> echo;
            if(timestamps && sent) { echo = timestampOption(7100, sent->tsVal); }
            FuzzClock::advance(20ms);
            auto ack = segmentWithOptions(peerPort,
                                          c->localPort,
                                          5001,
                                          c->sndNxt.value(),
                                          tcp_flag::ack,
                                          65535,
                                          std::span<std::byte const>{echo});
            deliver(board.stack(), ack);
            check(c->rtt.valid() && c->rtt.smoothed() == 20ms,
                  "the first data echo is the first sample" + how);
        }
        {
            Board      board{/*known=*/false};
            auto const before = board.link.stack.host.stats.tcpSynAckDropped;
            auto const none   = peerSyn(board, timestamps);
            check(!none && board.link.stack.host.stats.tcpSynAckDropped == before,
                  "the backlog's SYN-ACK waits for the neighbour, not counted as dropped" + how);
            FuzzClock::advance(300ms);
            neighbourAnswers(board.stack());
            auto const synAckSent = lastTcp(board.link);
            if(!synAckSent || synAckSent->flags != (tcp_flag::syn | tcp_flag::ack)) {
                check(false, "precondition: the SYN-ACK leaves");
                continue;
            }
            FuzzClock::advance(10ms);
            auto* c
              = thirdStep(board, timestamps ? std::optional{synAckSent->tsVal} : std::nullopt);
            check(c != nullptr && c->state == TcpState::established && !c->rtt.valid(),
                  "SYN-RECEIVED: the third step gives no sample" + how);
        }
    }
}

// ------------------------------------------------------------ the estimator

// RFC 6298 section 2.3 (RTTVAR from the old SRTT, then SRTT), with Linux's gain of 1/32 where the round trip fell
// and RTTVAR would grow. Each figure worked out from the formulas, in milliseconds; the estimator truncates to
// whole milliseconds when asked (smoothed, variation).
void testRttvarGrowsSlowlyWhenTheRoundTripFalls() {
    std::printf("RTTVAR when the round trip falls (Linux tcp_rtt_estimator)\n");
    {
        // A first sample of 3 s (a stretched one), then 10 ms. SRTT = 7/8 x 3000 + 1/8 x 10 = 2626.25. RFC 6298
        // alone: RTTVAR = 3/4 x 1500 + 1/4 x 2990 = 1872.5 and the RTO 2626.25 + 7490 = 10116 ms - above the 9000 the
        // first sample gave. Damped: RTTVAR = 1500 + (2990 - 1500) / 32 = 1546.5625, RTO 2626.25 + 6186.25.
        RttEstimator e{};
        e.sample(Millis32{3000});
        Millis32 const first = e.timeout(Millis32{200}, Millis32{60'000}, Millis32{1000});
        e.sample(Millis32{10});
        check(first == Millis32{9000}, "a first sample of 3 s: RTO = 3R = 9 s");
        check(e.smoothed() == Millis32{2626} && e.variation() == Millis32{1546},
              "then 10 ms: SRTT 2626.25, RTTVAR grows by (2990 - 1500) / 32 to 1546.56");
        check(e.timeout(Millis32{200}, Millis32{60'000}, Millis32{1000}) == Millis32{8812},
              "and the RTO falls to 8812 ms, where the formula alone raised it to 10116");
    }
    {
        // Rising: undamped. 100, then 300: RTTVAR = 3/4 x 50 + 1/4 x 200 = 87.5, SRTT = 125.
        RttEstimator e{};
        e.sample(Millis32{100});
        e.sample(Millis32{300});
        check(e.smoothed() == Millis32{125} && e.variation() == Millis32{87},
              "a round trip that rose: RFC 6298 2.3 as it stands (RTTVAR 87.5)");
    }
    {
        // Falling, but by less than RTTVAR: RTTVAR shrinks at the full gain. 100, then 90: RTTVAR = 3/4 x 50 + 1/4 x
        // 10 = 40, SRTT = 98.75.
        RttEstimator e{};
        e.sample(Millis32{100});
        e.sample(Millis32{90});
        check(e.smoothed() == Millis32{98} && e.variation() == Millis32{40},
              "one that fell by less than RTTVAR: RTTVAR shrinks at the full gain (40)");
    }
}

}   // namespace

int main() {
    std::printf("TCP: the handshake's round trip\n");
    forEachPeerShiftAndFamily([] {
        testTheSynAckGivesTheFirstSample();
        testTheThirdStepGivesTheFirstSample();
        testASynSentAgainIsMeasuredOnlyByItsEcho();
        testAHandshakeThatWaitedForTheNeighbourGivesNoSample();
        testAHandshakeThatTimedOutStartsAtThreeSeconds();
    });
    testRttvarGrowsSlowlyWhenTheRoundTripFalls();
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

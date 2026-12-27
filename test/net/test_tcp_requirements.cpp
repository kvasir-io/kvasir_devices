// Requirements of RFC 9293 that no other suite holds the stack to (docs/Net/Conformance.md has the table), each by what
// is on the wire or what the application is told.
//
//   * MUST-49: the TTL is configurable;   * MUST-26, MUST-27: when a keep-alive goes out, and its interval;
//   * MUST-19: congestion avoidance;      * MUST-42: a listen beside an open on the same port;
//   * MUST-11: a reset in SYN-RECEIVED after an active open;
//   * MUST-39: a small window increase is not announced, and the rest of a message gets its room;
//   * SHLD-19: an acknowledgement for every second segment, a full one with timestamps the MSS less the option;
//   * SHLD-29: the first zero-window probe after one retransmission timeout;
//   * section 3.10.7.4, SND.WL1 and SND.WL2: only a segment newer than the one that last set the send window sets
//     it again - "the check here prevents using old segments to update the window" - or one that moves SND.UNA,
//     as Linux's tcp_may_update_window has it ("SND.WND is an offset from SND.UNA"), taken before what the
//     acknowledgement sets off is sent; the duplicate acknowledgements behind such a segment are counted (RFC 5681
//     section 2);
//   * section 3.10.7.4, first, its left edge at RCV.WUP: duplicate acknowledgements the peer's own data overtook
//     still count (RFC 5681 section 3.2);
//   * section 3.10.7.4, first: an acknowledgement sent alone is numbered where the peer accepts it - the highest
//     number sent, or SND.NXT while a shut window is probed - and so is the reset of an abort (section 3.10.4);
//   * MUST-26 again: what the keepalive counts silence from is a segment taken, not one refused.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <ranges>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-96s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// Other values than the defaults, all of them.
struct Own : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 4,
                                      .listeners   = 4,
                                      .rxBytes     = 4096,
                                      .txBytes     = 8192,
                                      .oooBlocks   = 8};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};

    static constexpr std::uint8_t              ipv4DefaultTtl = 17;
    static constexpr std::uint8_t              ipv6HopLimit   = 33;
    static constexpr std::chrono::milliseconds tcpKeepaliveIdle{7000};
    static constexpr std::chrono::milliseconds tcpKeepaliveInterval{2000};
    static constexpr std::uint8_t              tcpKeepaliveProbes = 3;
};

using Board = LossBoard<Own>;

void testTheTtlIsConfigurable() {
    std::printf("MUST-49\n");
    Board board;
    auto* c = board.accepted();
    board.send(c, segment_);
    check(!board.sent.empty() && board.sent.back().hops == (c->remoteIp.isV6() ? 33U : 17U),
          "a segment carries the configured TTL / hop limit");
}

// The acknowledgements without data sent so far.
[[nodiscard]] std::size_t bare(Board const& board) {
    std::size_t count = 0;
    for(auto const& sent : board.sent) { count += sent.payload == 0 ? 1U : 0U; }
    return count;
}

void testWhenAKeepAliveGoesOut() {
    std::printf("MUST-26, MUST-27\n");
    Board board;
    auto* c = board.accepted();
    board.run(3000ms);
    board.data(0, 100, c->sndNxt.value());   // something is received three seconds in
    board.run(50ms);                         // its acknowledgement
    board.sent.clear();
    board.run(6900ms);
    check(bare(board) == 0, "nothing until seven seconds after the last segment that was received");
    board.run(100ms);
    check(bare(board) == 1, "then a probe");
    board.run(1900ms);
    check(bare(board) == 1, "the next one not before two seconds");
    board.run(200ms);
    check(bare(board) == 2, "and then");
    board.run(2000ms);
    check(bare(board) == 3, "three in all");
    board.run(2100ms);
    check(c->state == TcpState::closed && board.stats().tcpKeepaliveGiveups == 1,
          "and the peer is given up");
}

// A pass that comes late - a stall of the loop, a clock that jumped - finds every probe of the schedule due at
// once. One goes, and the next an interval later, as Linux's tcp_keepalive_timer re-arms itself per probe: before,
// every pass of the same instant sent one more and the third gave the peer up, with no time for an answer.
void testAStallSendsOneKeepAliveAnInterval() {
    std::printf("MUST-26, after a stall\n");
    Board board;
    auto* c = board.accepted();
    board.run(50ms);
    board.sent.clear();
    FuzzClock::advance(60000ms);   // no pass for a minute: idle 7 s + 3 probes x 2 s all past
    for(int pass = 0; pass < 5; ++pass) { board.stack.tcp.service(FuzzClock::now()); }
    check(bare(board) == 1 && c->state != TcpState::closed
            && board.stats().tcpKeepaliveGiveups == 0,
          "five passes in the same instant: one probe, and the peer is not given up");
    board.run(1900ms);
    check(bare(board) == 1, "the next one not before the interval");
    board.run(200ms);
    check(bare(board) == 2, "and then");
    board.run(2000ms);
    check(bare(board) == 3 && c->state != TcpState::closed, "the third an interval later");
    board.run(2100ms);
    check(c->state == TcpState::closed && board.stats().tcpKeepaliveGiveups == 1,
          "and the give-up one interval after it");
}

void testCongestionAvoidance() {
    std::printf("MUST-19, congestion avoidance (RFC 5681 section 3.1)\n");
    Board board;
    auto* c     = board.accepted();
    auto  una   = board.measured(c);
    c->cwnd     = static_cast<std::uint32_t>(segments(10));
    c->ssthresh = static_cast<std::uint32_t>(segments(10));
    for(int round = 0; round < 4; ++round) {
        auto const before = c->cwnd;
        board.send(c, segments(10));
        board.run(20ms);
        for(std::uint32_t k = 1; k <= 10; ++k) { board.acknowledge(una + k * segment_); }
        una += static_cast<std::uint32_t>(segments(10));
        check(c->cwnd > before + segment_ / 2 && c->cwnd <= before + segment_,
              "a window of acknowledgements grows the window by about one segment");
    }
}

// What the board sent last, as the number its first octet has.
void testAListenBesideAnOpen() {
    std::printf("MUST-42\n");
    Board board;
    auto* c = board.stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    check(c != nullptr && c->state == TcpState::synSent, "precondition: an open in SYN-SENT");
    if(c == nullptr) { return; }
    check(board.stack.tcpListen(c->localPort), "a listen on its local port is accepted");
    auto syn
      = segmentWithOptions(peerPort, c->localPort, 1000, 0, tcp_flag::syn, 65535, mssOption(300));
    deliver(board.stack, syn);
    check(NetFuzz::halfOpenAck(board.stack, peerPort).has_value(),
          "and takes a SYN of another peer port");
    check(c->state == TcpState::synSent, "the open is where it was");
}

void testAResetAfterASimultaneousOpen() {
    std::printf("MUST-11\n");
    Board board;
    auto* c = board.stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    if(c == nullptr) {
        check(false, "precondition: an open");
        return;
    }
    auto syn
      = segmentWithOptions(9000, c->localPort, 1000, 0, tcp_flag::syn, 65535, mssOption(300));
    deliver(board.stack, syn);
    check(c->state == TcpState::synReceived,
          "precondition: SYN-RECEIVED, reached by an active open");
    auto reset = segment(9000, c->localPort, 1001, 0, tcp_flag::rst, 0);
    deliver(board.stack, reset);
    check(c->state == TcpState::closed && c->aborted(),
          "a reset ends it, and the one who opened it is told");
    check(c->closeReason == TcpCloseReason::peerRst || c->closeReason == TcpCloseReason::refused,
          "as the peer's refusal");
}

void testASmallIncreaseIsNotAnnounced() {
    std::printf("MUST-39\n");
    Board board;
    auto* c = board.accepted();
    for(std::uint32_t at = 0; at < 3000; at += 300) { board.data(at, 300, c->sndNxt.value()); }
    board.run(60ms);
    board.sent.clear();
    std::vector<std::byte> into(100);
    check(c->receive(into).size() == 100, "precondition: the application reads a little");
    board.run(200ms);
    check(board.sent.empty(), "a hundred octets more of window are not announced");
    std::vector<std::byte> more(2500);
    while(!c->receive(more).empty()) {}
    board.run(5ms);
    check(board.sent.size() == 1 && board.sent[0].payload == 0, "a large increase is");
}

// A receive buffer of more than four segments: half of it is no step.
struct Roomy : Own {
    static constexpr TcpSizing tcp{.connections = 4,
                                   .listeners   = 4,
                                   .rxBytes     = 8192,
                                   .txBytes     = 8192,
                                   .oooBlocks   = 8};
};

// The step of a window update: two segments while the peer has a full one left of its window, the one segment of RFC
// 9293 section 3.8.6.2.2 once it has not, and waits. What the application reads after `came` full segments, unread and
// acknowledged until then: an octet less than `step` segments draws nothing, the next octet the update.
void testTheStepOfAWindowUpdate(std::uint32_t came,
                                std::uint32_t step) {
    std::printf("MUST-39, %u segments came\n", static_cast<unsigned>(came));
    LossBoard<Roomy>    board;
    auto*               c    = board.accepted(true, false, 1460);
    std::uint32_t const full = c->mss;
    for(std::uint32_t n = 0; n < came; ++n) { board.data(n * full, full, c->sndNxt.value()); }
    board.run(60ms);
    check((c->rcvAdv - c->rcvNxt < full) == (step == 1),
          "precondition: the peer has " + std::to_string(c->rcvAdv - c->rcvNxt)
            + " octets of its window left");
    board.sent.clear();
    std::vector<std::byte> into(std::size_t{step} * full - 1U);
    check(c->receive(into).size() == into.size(), "precondition: the application reads");
    board.run(200ms);
    check(board.sent.empty(), std::to_string(into.size()) + " octets more are not announced");
    std::array<std::byte, 1> more{};
    check(c->receive(more).size() == 1, "precondition: and an octet more");
    board.run(1ms);
    check(board.sent.size() == 1 && board.sent[0].payload == 0 && c->rcvAdv - c->rcvNxt >= full,
          std::to_string(step) + " segment(s) are");
}

// A queue that is full, whose application has read the header of a message and reads no more before the body is whole:
// the room for the rest is told, however little it is. By the rule RFC 9293 section 3.8.6.2.2 suggests - the right edge
// fixed until it can move by min(half the buffer, one MSS) - 1000 octets of 4096 are no step, nothing was offered, each
// probe was answered with a shut window, and the connection stood still for good. So a segment sent for another reason
// tells all the room there is (Tcp::offeredWindow); only an update of its own waits for a step.
void testTheRestOfAMessageGetsItsRoom() {
    std::printf("MUST-39, a message longer than the room a step leaves\n");
    constexpr std::uint32_t queue  = 4096;
    constexpr std::uint32_t full   = 1460;
    constexpr std::uint32_t header = 1000;
    constexpr std::uint32_t body   = 3500;
    Board                   board;
    auto*                   c = board.accepted(true, false, full);
    for(std::uint32_t at = 0; at < queue; at += full) {
        board.data(at, std::min(full, queue - at), c->sndNxt.value());
    }
    board.run(60ms);
    std::vector<std::byte> into(header);
    check(c->receive(into).size() == header && c->rx.size() == queue - header,
          "precondition: the queue was full, and the header is read");
    board.run(200ms);
    // The peer's probe of a shut window as Linux sends it: no octets, numbered below what is expected.
    auto probe
      = segment(peerPort, listening, 1001 + queue - 1, c->sndNxt.value(), tcp_flag::ack, 65535);
    deliver(board.stack, probe);
    board.run(1ms);
    std::uint32_t const offered = seqGt(c->rcvAdv, c->rcvNxt) ? c->rcvAdv - c->rcvNxt : 0U;
    check(offered >= header + body - queue,
          "a probe is told of room for the rest: " + std::to_string(offered) + " octets");
    board.data(queue, std::min(offered, header + body - queue), c->sndNxt.value());
    check(c->rx.size() == body, "and the message is whole");
}

// Behind the peer's FIN nothing comes any more (RFC 9293 section 3.10.7.4, seventh: "Ignore the segment text"): the
// room its last octets leave as the application reads them is announced to nobody.
void testNoWindowUpdateBehindThePeersFin() {
    std::printf("no window update in CLOSE-WAIT\n");
    LossBoard<Roomy>    board;
    auto*               c    = board.accepted(true, false, 1460);
    std::uint32_t const full = c->mss;
    for(std::uint32_t n = 0; n < 4; ++n) { board.data(n * full, full, c->sndNxt.value()); }
    auto fin = segment(peerPort,
                       listening,
                       1001 + 4 * full,
                       c->sndNxt.value(),
                       static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack),
                       65535);
    deliver(board.stack, fin);
    board.run(60ms);
    check(c->state == TcpState::closeWait && !board.sent.empty()
            && board.sent.back().ack == 4 * full + 1U,
          "precondition: CLOSE-WAIT, the FIN acknowledged");
    board.sent.clear();
    std::vector<std::byte> into(std::size_t{4} * full);
    check(c->receive(into).size() == into.size(), "precondition: the application reads it all");
    board.run(200ms);
    check(board.sent.empty(), "nothing is sent for it");
}

void testEverySecondSegmentIsAcknowledged() {
    std::printf("SHLD-19\n");
    Board board;
    auto* c = board.accepted();
    board.run(5ms);
    board.sent.clear();
    board.data(0, 300, c->sndNxt.value());
    check(board.sent.empty(), "one segment may wait");
    board.data(300, 300, c->sndNxt.value());
    check(bare(board) == 1, "the second is acknowledged at once");
    board.sent.clear();
    board.data(600, 300, c->sndNxt.value());
    check(board.sent.empty(), "and so on");
    board.data(900, 300, c->sndNxt.value());
    check(bare(board) == 1, "with the fourth");
}

// SHLD-19 with timestamps (RFC 9293 section 3.8.6.3: "at least every second full-sized segment or 2*RMSS bytes of new
// data"): a full segment carries the MSS less the ten octets of the option and two of padding (RFC 7323 appendix A),
// 288 of the peer's 300. The RFC takes either count; the stack answers the first of the two to come, as Linux does.
// Counted against two MSS, the two of them were 24 octets short and the acknowledgement came with the third.
void testEverySecondTimestampedSegmentIsAcknowledged() {
    std::printf("SHLD-19, with timestamps\n");
    Board board;
    auto* c = board.accepted(true, true);
    check(c != nullptr && c->ts.ok, "precondition: the connection uses timestamps");
    if(c == nullptr) { return; }
    board.run(5ms);
    constexpr std::size_t full = segment_ - 12;
    auto const            send = [&](std::uint32_t at) {
        std::vector<std::byte> const payload(full, std::byte{0x62});
        std::vector<std::byte>       option;
        board.stamp(option);
        board.peerNext = std::max(board.peerNext, at + static_cast<std::uint32_t>(full));
        auto arriving  = segmentWithOptions(peerPort,
                                            listening,
                                            1001 + at,
                                            c->sndNxt.value(),
                                            tcp_flag::ack,
                                            65535,
                                            option,
                                            payload);
        deliver(board.stack, arriving);
        board.stack.tcp.service(FuzzClock::now());
    };
    board.sent.clear();
    send(0);
    check(board.sent.empty(), "one full segment may wait");
    send(full);
    check(bare(board) == 1, "the second is acknowledged at once");
    board.sent.clear();
    send(2 * full);
    check(board.sent.empty(), "the third may wait");
    send(3 * full);
    check(bare(board) == 1, "the fourth is acknowledged at once");
}

void testTheFirstZeroWindowProbe() {
    std::printf("SHLD-29\n");
    Board      board;
    auto*      c   = board.accepted();
    auto const una = board.measured(c);
    board.send(c, segment_);
    board.acknowledge(una + 300, {}, 0);   // everything taken, no room left
    board.send(c, segments(2));
    board.sent.clear();
    board.run(std::chrono::milliseconds{c->rto} - 1ms);
    check(board.sent.empty(), "nothing for a retransmission timeout");
    board.run(2ms);
    check(board.sent.size() == 1 && board.sent[0].payload == 1 && board.sent[0].seq == una + 300,
          "then a probe of one octet");
}

// RFC 9293 section 3.10.7.4 (ESTABLISHED): "If SND.UNA =< SEG.ACK =< SND.NXT, the send window should be updated. If
// (SND.WL1 < SEG.SEQ or (SND.WL1 = SEG.SEQ and SND.WL2 =< SEG.ACK)), set SND.WND <- SEG.WND". A segment the network
// held back carries the window of its time: taken, it shuts a window that is open or opens one that is shut.
void testOnlyANewerSegmentMovesTheWindow() {
    std::printf("3.10.7.4, SND.WL1 and SND.WL2\n");
    Board      board;
    auto*      c   = board.accepted();
    auto const una = board.measured(c);

    // An acknowledgement behind SND.UNA: the one for the first of two segments arrives after the one for both.
    board.send(c, segments(2));
    board.acknowledge(una + 600, {}, 4000);
    check(c->sndWnd == 4000, "precondition: the acknowledgement of both segments sets the window");
    board.acknowledge(una + 300, {}, 0);
    check(c->sndWnd == 4000, "a late acknowledgement behind SND.UNA does not shut it");

    // A segment older by sequence: the peer's data, held back, arrives behind the window update that followed it.
    std::uint32_t const          ack = c->sndNxt.value();
    std::vector<std::byte> const payload(segment_, std::byte{0x62});
    board.data(0, segment_, ack);
    auto update = segment(peerPort, listening, 1001 + segment_, ack, tcp_flag::ack, 2000);
    deliver(board.stack, update);
    check(c->sndWnd == 2000, "precondition: the window update after the data sets the window");
    auto late = segment(peerPort, listening, 1001, ack, tcp_flag::ack, 65535, payload);
    deliver(board.stack, late);
    check(c->sndWnd == 2000, "the data behind it, arriving late, does not open it again");

    // The same sequence and acknowledgement as the last update: newer by the rule's second half.
    auto again = segment(peerPort, listening, 1001 + segment_, ack, tcp_flag::ack, 3000);
    deliver(board.stack, again);
    check(c->sndWnd == 3000, "a segment as new as the last update moves it");

    // Newer by sequence, older by acknowledgement - the rule's first half alone keeps it out: the peer sent two data
    // segments, lost the first and sent it again with the acknowledgement of everything since; the second, held
    // back, comes after that retransmission with the acknowledgement of its time and a shut window.
    std::uint32_t const una2 = c->sndUna.value();
    board.send(c, segments(2));
    std::uint32_t const          at = 1001 + segment_;   // where the peer's data goes on
    std::vector<std::byte> const more(100, std::byte{0x63});
    auto resent = segment(peerPort, listening, at, una2 + 600, tcp_flag::ack, 5000, more);
    deliver(board.stack, resent);
    check(c->sndWnd == 5000 && c->sndUna.value() == una2 + 600,
          "precondition: the retransmission acknowledges both segments and sets the window");
    auto held = segment(peerPort, listening, at + 100, una2 + 300, tcp_flag::ack, 0, more);
    deliver(board.stack, held);
    check(c->sndWnd == 5000,
          "the segment after it, sent before it with an acknowledgement behind SND.UNA, does not "
          "shut it");

    // Older by sequence and inside the receive window. The data received twice above is no case of the rule any more:
    // the first step of section 3.10.7.4 refuses it whole, its window with it. The segment that fills a hole is one:
    // sent before the segment behind the hole and held back, it carries the window of its time.
    std::uint32_t const          next = asPeerCounts(c->rcvNxt);
    std::vector<std::byte> const fill(segment_, std::byte{0x64});
    auto                         ahead
      = segment(peerPort, listening, next + segment_, c->sndNxt.value(), tcp_flag::ack, 1500, more);
    deliver(board.stack, ahead);
    check(c->sndWnd == 1500 && asPeerCounts(c->rcvNxt) == next,
          "precondition: a segment behind a hole is parked and sets the window");
    auto hole = segment(peerPort, listening, next, c->sndNxt.value(), tcp_flag::ack, 65535, fill);
    deliver(board.stack, hole);
    check(
      asPeerCounts(c->rcvNxt) == next + segment_ + 100 && c->sndWnd == 1500,
      "the segment that fills the hole, held back, is taken and does not open the window again");
}

// RFC 9293 section 3.10.7.4: "Note that SND.WND is an offset from SND.UNA". A segment that fills a hole late - sent
// again behind the segment that set the window, so its SEG.SEQ lies behind SND.WL1 - acknowledges our first segment.
// Not taken for its window (testOnlyANewerSegmentMovesTheWindow asks the SND.WL1 test), SND.WND left as it was moved
// the right edge on by what it acknowledged, past the one the peer offered: the stack sent there, and a peer that asks
// the first step refused it (test_sim_tcp's scarce nodes on a clean wire took twice as long). It is taken for its
// window, as Linux's tcp_may_update_window takes the window of every acknowledgement that moves SND.UNA: it
// acknowledges more than the segment that set the window, so the peer sent it after that one, and the edge is the one
// it offered then. BSD's snd_wnd -= acked kept the older segment's edge instead - behind the one offered, shut where it
// was shut - and the stack waited for a window it had been given, and probed for it.
void testTheRightEdgeStaysWhereThePeerPutIt() {
    std::printf("3.10.7.4, the send window's right edge\n");
    for(std::uint16_t const offered : {std::uint16_t{300}, std::uint16_t{900}}) {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(2));
        check(c->sndNxt.value() == una + 600, "precondition: two segments out");

        // The peer's first 300 octets are lost; the 100 behind them arrive with no new acknowledgement and a window
        // whose edge is where our two segments end.
        std::vector<std::byte> const more(100, std::byte{0x65});
        auto ahead = segment(peerPort, listening, 1001 + segment_, una, tcp_flag::ack, 600, more);
        deliver(board.stack, ahead);
        check(c->sndWnd == 600 && c->sndUna.value() == una,
              "precondition: the segment behind the hole sets the window, its edge at SND.NXT");

        // The hole, sent again: it acknowledges our first segment and offers a window of its time - 300 a peer that
        // did not read what arrived, 900 one that did.
        std::vector<std::byte> const fill(segment_, std::byte{0x66});
        auto hole = segment(peerPort, listening, 1001, una + 300, tcp_flag::ack, offered, fill);
        deliver(board.stack, hole);
        std::string const with = "a late segment offering " + std::to_string(offered);
        check(c->sndUna.value() == una + 300, "precondition: " + with + " moves SND.UNA");
        check(c->sndUna.value() + c->sndWnd == una + 300 + offered,
              with + ": SND.UNA + SND.WND is the edge the peer offered with it");
        board.send(c, segments(4));
        board.stack.tcp.service(FuzzClock::now());
        check(offered == 300 ? c->sndNxt.value() == una + 600 : c->sndNxt.value() == una + 1200,
              with + ": the stack sends up to that edge and not past it");

        // A copy of the segment behind the hole, delivered again: older than the one taken, it moves nothing.
        deliver(board.stack, ahead);
        check(c->sndUna.value() + c->sndWnd == una + 300 + offered,
              with + ": the older segment delivered again leaves the edge");
    }
    {
        // The segment behind the hole shut the window; the late one, which acknowledges what was sent before it
        // shut, opens it again. SND.WND is its window - not 2^32 less what was acknowledged, not the shut one.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(2));
        std::vector<std::byte> const more(100, std::byte{0x65});
        auto ahead = segment(peerPort, listening, 1001 + segment_, una, tcp_flag::ack, 0, more);
        deliver(board.stack, ahead);
        check(c->sndWnd == 0, "precondition: the segment behind the hole shuts the window");
        std::vector<std::byte> const fill(segment_, std::byte{0x66});
        auto hole = segment(peerPort, listening, 1001, una + 300, tcp_flag::ack, 900, fill);
        deliver(board.stack, hole);
        check(c->sndUna.value() == una + 300 && c->sndWnd == 900,
              "a late acknowledgement past the edge of a shut window opens it with its own window");
        board.send(c, segments(4));
        board.stack.tcp.service(FuzzClock::now());
        check(c->sndNxt.value() == una + 1200, "and the stack sends into it");
    }
}

// RFC 9293 section 3.10.7.4: "SND.WND is an offset from SND.UNA" - and a segment that an acknowledgement sends at once
// goes into the window that acknowledgement offers. NewReno's next repair after a partial acknowledgement (RFC 6582
// section 3.2, step 3) went out while SND.UNA had moved and SND.WND was still the window of the segment before: the
// right edge lay on by what was acknowledged, and the repair, a full segment, reached past the edge the peer had
// offered - its octets beyond refused, the acknowledgements numbered behind them refused too
// (test_sim_options_board, timestamps only, scarce, on a clean wire). Linux's tcp_ack takes the window
// (tcp_ack_update_window) before tcp_fastretrans_alert sends; BSD's tcp_newreno_partial_ack sends before snd_una moves.
void testARepairGoesIntoTheWindowOfItsAcknowledgement() {
    std::printf("3.10.7.4, a repair sent by the acknowledgement that offers the window\n");
    Board      board;
    auto*      c   = board.accepted(false);
    auto const una = board.measured(c);
    board.acknowledge(una, {}, 1400);
    // All that is queued, Nagle off: cut out of more, the last 200 would wait (Tcp::windowCutHolds). More behind them,
    // for a repair to reach past the edge with.
    c->nodelay = true;
    board.send(c, 1400);
    board.send(c, segments(7) - 1400);
    check(c->sndNxt.value() == una + 1400, "precondition: the 1400 octets of the window out");
    // The first segment and the last are lost; the three between draw three duplicates.
    auto const fast = board.stats().tcpFastRetransmits;
    for(int i = 0; i < 3; ++i) { board.acknowledge(una, {}, 1400); }
    check(board.stats().tcpFastRetransmits == fast + 1,
          "precondition: the first segment is sent again");
    board.sent.clear();
    // The repair arrived: the peer acknowledges up to the lost last segment, its edge where it was.
    board.acknowledge(una + 1200, {}, 200);
    bool          resent = false;
    std::uint32_t end    = una + 1200;
    for(auto const& sent : board.sent) {
        if(sent.payload == 0) { continue; }
        resent                   = resent || sent.seq == una + 1200;
        std::uint32_t const last = sent.seq + static_cast<std::uint32_t>(sent.payload);
        // Sequence arithmetic (RFC 9293 section 3.4): later by less than half the space.
        if(static_cast<std::int32_t>(last - end) > 0) { end = last; }
    }
    check(resent, "the partial acknowledgement sends the next lost segment at once");
    check(end == una + 1400,
          "and not past the edge it offers: " + std::to_string(end - una) + " octets past SND.UNA");
}

// RFC 5681 section 2: a duplicate acknowledgement is one whose "(e) advertised window in the incoming acknowledgment
// equals the advertised window in the last incoming acknowledgment". Behind a late segment that filled a hole the last
// is that segment's (testTheRightEdgeStaysWhereThePeerPutIt). Kept as the window less what it acknowledged (BSD's
// snd_wnd -= acked), SND.WND was a window nobody advertised: the first duplicate, which advertises what the late
// segment advertised, was taken for a window update, and three duplicates, the last of a flight, counted two and left
// the lost segment to the retransmission timer.
void testDuplicatesBehindALateSegmentAreCounted() {
    std::printf("RFC 5681 section 2 (e), behind a late segment that filled a hole\n");
    for(bool const sack : {false, true}) {
        Board      board;
        auto*      c   = board.accepted(sack);
        auto const una = board.measured(c);
        board.send(c, segments(5));
        check(c->sndNxt.value() == una + 1500 && c->tx.size() == 1500,
              "precondition: five segments out, nothing more waits");
        // The peer's first 300 octets are lost; the 100 behind them arrive, the window's edge at SND.NXT.
        std::vector<std::byte> const more(100, std::byte{0x65});
        auto ahead = segment(peerPort, listening, 1001 + segment_, una, tcp_flag::ack, 1500, more);
        deliver(board.stack, ahead);
        // The hole, sent again: it acknowledges our first segment, its window the peer's buffer as it is.
        std::vector<std::byte> const fill(segment_, std::byte{0x66});
        auto hole = segment(peerPort, listening, 1001, una + 300, tcp_flag::ack, 1500, fill);
        deliver(board.stack, hole);
        board.stack.tcp.service(FuzzClock::now());
        board.peerNext = segment_ + 100;
        check(c->sndUna.value() == una + 300, "precondition: the late segment moves SND.UNA");
        // Our second segment is lost; the three behind it draw three duplicates, each advertising what the last
        // acknowledgement advertised.
        auto const fast = board.stats().tcpFastRetransmits;
        board.sent.clear();
        for(std::uint32_t i = 0; i < 3; ++i) {
            std::pair<std::uint32_t, std::uint32_t> const held{una + 600, una + 900 + 300 * i};
            if(sack) {
                board.acknowledge(una + 300, {held}, 1500);
            } else {
                board.acknowledge(una + 300, {}, 1500);
            }
        }
        bool resent = false;
        for(auto const& sent : board.sent) {
            resent = resent || (sent.seq == una + 300 && sent.payload > 0);
        }
        check(board.stats().tcpFastRetransmits == fast + 1 && resent,
              std::string{sack ? "with SACK" : "without SACK"}
                + ": three duplicates with the window last advertised send the lost segment again");
    }
}

// RFC 5681 section 2, a duplicate acknowledgement: "(e) the advertised window in the incoming acknowledgment equals
// the advertised window in the last incoming acknowledgment" - with the window wide open, where
// testDuplicatesBehindALateSegmentAreCounted has its edge at SND.NXT. The segment that fills a hole late (SEG.SEQ
// behind SND.WL1) acknowledges our first segment and is taken for its window, 65535, as every acknowledgement that
// moves SND.UNA is (testTheRightEdgeStaysWhereThePeerPutIt). The peer's next acknowledgements, our second segment
// lost and the three behind it arrived, carry that window and are duplicates all three: the third starts the fast
// retransmit (RFC 5681 section 3.2), not a fourth. With SND.WND lowered by what the late segment acknowledged (BSD's
// snd_wnd -= acked) the first was taken for a window update.
void testADuplicateAfterALateFillIsADuplicate() {
    std::printf("RFC 5681 section 2 (e), the duplicate after a late acknowledgement\n");
    for(bool const sack : {false, true}) {
        Board      board;
        auto*      c   = board.accepted(sack);
        auto const una = board.measured(c);
        board.send(c, segments(5));
        check(c->sndNxt.value() == una + segments(5), "precondition: five segments out");
        // The peer's first 300 octets are lost; the 100 behind them arrive, acknowledging nothing new.
        board.data(segment_, 100, una);
        check(c->sndWnd == 65535 && c->sndUna.value() == una,
              "precondition: the segment behind the hole sets the window");
        // The hole, sent again, acknowledges our first segment with the same window.
        board.data(0, segment_, una + segment_);
        check(c->sndUna.value() == una + segment_, "precondition: the late fill moves SND.UNA");
        auto const before = board.stats().tcpFastRetransmits;
        board.sent.clear();
        // Our second segment is lost: the peer acknowledges the three behind it, each with the window it offered.
        for(int i = 0; i < 3; ++i) { board.acknowledge(una + segment_, {}, 65535); }
        bool resent = false;
        for(auto const& s : board.sent) {
            if(s.seq == una + segment_ && s.payload != 0) { resent = true; }
        }
        check(board.stats().tcpFastRetransmits == before + 1 && resent,
              std::string{sack ? "with SACK" : "without SACK"}
                + ": the third duplicate starts the fast retransmit");
    }
}

// RFC 5681 section 2: an acknowledgement is a duplicate only if "(e) the advertised window in the incoming
// acknowledgment equals the advertised window in the last incoming acknowledgment" - a window update, the same
// acknowledgement number with another window, is none. processAcknowledgement takes the window before what the
// acknowledgement sets off is sent (testARepairGoesIntoTheWindowOfItsAcknowledgement), so it has to ask (e) of the
// window as it was: asked after the window was taken, every repeat of SND.UNA matched the window it had itself just
// set, and three window updates with data in flight - a peer whose application reads - started a fast retransmit of a
// segment nobody lost. The two tests above see only duplicates that carry the window of the last acknowledgement,
// which are duplicates either way.
void testAWindowUpdateIsNoDuplicate() {
    std::printf("RFC 5681 section 2 (e), window updates\n");
    for(bool const sack : {false, true}) {
        Board      board;
        auto*      c   = board.accepted(sack);
        auto const una = board.measured(c);
        board.send(c, segments(5));
        check(c->sndNxt.value() == una + segments(5) && c->sndWnd == 65535,
              "precondition: five segments out, the window 65535");
        auto const before = board.stats().tcpFastRetransmits;
        board.sent.clear();
        // Three acknowledgements of SND.UNA, no data, each offering another window than the one before it.
        for(std::uint16_t const window :
            {std::uint16_t{4000}, std::uint16_t{5000}, std::uint16_t{6000}})
        {
            board.acknowledge(una, {}, window);
        }
        bool resent = false;
        for(auto const& s : board.sent) {
            if(s.seq == una && s.payload != 0) { resent = true; }
        }
        check(c->sndWnd == 6000, "precondition: each window taken");
        check(board.stats().tcpFastRetransmits == before && !resent,
              std::string{sack ? "with SACK" : "without SACK"}
                + ": three window updates are no duplicates, and nothing is sent again");
    }
}

// RFC 5681 section 3.2: three duplicate acknowledgements start the fast retransmit - the peer's, sent before a
// segment of its own data and overtaken by it on the way (reordering). Each is numbered at the peer's SND.NXT of its
// time, which the data then moved RCV.NXT past: a duplicate acknowledgement wholly behind RCV.NXT. RFC 9293's
// first step does not refuse it while no acknowledgement of that data has gone out - Linux's tcp_sequence asks
// RCV.WUP, the RCV.NXT of the last acknowledgement sent, and BSD's tcp_input processes the acknowledgement of a
// segment it trims away whole. Refused, the duplicates were lost to the sender, and a loss the fast retransmit
// repairs waited for the retransmission timer.
void testDuplicatesOvertakenByThePeersDataStillCount() {
    std::printf("RFC 5681 section 3.2, duplicates overtaken by the peer's data\n");
    for(bool const sack : {false, true}) {
        Board      board;
        auto*      c   = board.accepted(sack);
        auto const una = board.measured(c);
        board.send(c, segments(5));
        check(c->sndNxt.value() == una + segments(5), "precondition: five segments out");
        auto const before = board.stats().tcpFastRetransmits;
        board.sent.clear();
        // Our first segment is lost. The peer's data, sent after its three duplicates, arrives first.
        std::vector<std::byte> const more(100, std::byte{0x65});
        auto ahead = segment(peerPort, listening, 1001, una, tcp_flag::ack, 65535, more);
        deliver(board.stack, ahead);
        check(asPeerCounts(c->rcvNxt) == 1101, "precondition: the peer's data is taken");
        for(int i = 0; i < 3; ++i) {
            auto dup = segment(peerPort, listening, 1001, una, tcp_flag::ack, 65535);
            deliver(board.stack, dup);
        }
        board.stack.tcp.service(FuzzClock::now());
        bool resent = false;
        for(auto const& s : board.sent) {
            if(s.seq == una && s.payload != 0) { resent = true; }
        }
        check(board.stats().tcpFastRetransmits == before + 1 && resent,
              std::string{sack ? "with SACK" : "without SACK"}
                + ": the three duplicates behind it start the fast retransmit");
    }
}

// The number of the last acknowledgement the board sent without data.
[[nodiscard]] std::optional<std::uint32_t> lastBare(Board const& board) {
    for(auto const& segment : std::views::reverse(board.sent)) {
        if(segment.payload == 0 && (segment.flags & (tcp_flag::syn | tcp_flag::fin)) == 0) {
            return segment.seq;
        }
    }
    return std::nullopt;
}

// RFC 9293 section 3.10.7.4, first: a segment is answered <SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>, and a peer that asks
// the first step refuses an acknowledgement numbered behind its RCV.NXT, acknowledgement and window with it. SND.NXT is
// the highest number sent: it moves back for no retransmission. This stack's retransmission timer sends from SND.UNA
// what fits (resendOldest), past SND.NXT when more waits, and moves only its record of the highest (sndMax): numbered
// at SND.NXT, every acknowledgement after it lay inside what the peer had taken, and two such ends refused each other
// until the retransmission limit (test_sim_options_board, timestamps only, scarce, reorder). Numbered as BSD's
// tcp_output numbers an acknowledgement alone: snd_max - except in persist state, where snd_max lies one past the edge
// of a shut window (the probe's octet) and SND.NXT is the number the peer accepts (table 6: "SEG.SEQ = RCV.NXT").
void testAnAcknowledgementAloneIsNumberedWhereThePeerTakesIt() {
    std::printf("3.10.7.4, the number of an acknowledgement sent alone\n");
    {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, 100);
        // Held back behind the first (RFC 896): less than a segment, with data in flight.
        board.send(c, 200);
        check(c->sndNxt.value() == una + 100 && c->tx.size() == 300,
              "precondition: a hundred octets out, two hundred waiting");
        board.sent.clear();
        board.run(rto_ + 1ms);
        check(!board.sent.empty() && board.sent.back().seq == una
                && board.sent.back().payload == 300,
              "precondition: the timeout sends what fits from SND.UNA, the waiting octets with it");
        // The peer took all three hundred; its data crossed that, acknowledging the first hundred only.
        auto crossing = segment(peerPort,
                                listening,
                                1001,
                                una + 100,
                                tcp_flag::ack,
                                65535,
                                std::vector<std::byte>(segments(2), std::byte{0x62}));
        board.sent.clear();
        deliver(board.stack, crossing);
        board.stack.tcp.service(FuzzClock::now());
        auto const seq = lastBare(board);
        check(seq.has_value() && *seq == una + 300,
              "its acknowledgement is numbered past what was sent, not at SND.NXT behind it");
    }
    {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segment_);
        board.acknowledge(una + 300, {}, 0);   // everything taken, no room left
        board.send(c, segments(2));
        board.run(rto_ + 1ms);
        check(!board.sent.empty() && board.sent.back().payload == 1
                && board.sent.back().seq == una + 300,
              "precondition: a probe of one octet into the shut window");
        // The peer did not take it, and sends its own data, its window still shut.
        auto data = segment(peerPort,
                            listening,
                            1001,
                            una + 300,
                            tcp_flag::ack,
                            0,
                            std::vector<std::byte>(segments(2), std::byte{0x62}));
        board.sent.clear();
        deliver(board.stack, data);
        board.stack.tcp.service(FuzzClock::now());
        auto const seq = lastBare(board);
        check(
          seq.has_value() && *seq == una + 300,
          "while the shut window is probed, it is numbered at SND.NXT, not past the probe's octet");
    }
    {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segment_);
        board.acknowledge(una + 300, {}, 0);
        board.send(c, segments(2));
        board.run(rto_ + 1ms);
        check(!board.sent.empty() && board.sent.back().payload == 1
                && board.sent.back().seq == una + 300,
              "precondition: a probe of one octet into the shut window");
        // The peer's data left before the octet came: its window is open again, the octet not acknowledged.
        auto data = segment(peerPort,
                            listening,
                            1001,
                            una + 300,
                            tcp_flag::ack,
                            65535,
                            std::vector<std::byte>(segments(2), std::byte{0x62}));
        board.sent.clear();
        deliver(board.stack, data);
        auto const seq = lastBare(board);
        check(seq.has_value() && *seq == una + 301,
              "with the window open again it is numbered past the probe's octet");
    }
}

// The number of the last reset the board sent.
[[nodiscard]] std::optional<std::uint32_t> lastReset(Board const& board) {
    for(auto const& segment : std::views::reverse(board.sent)) {
        if((segment.flags & tcp_flag::rst) != 0) { return segment.seq; }
    }
    return std::nullopt;
}

// RFC 9293 section 3.10.4, ABORT: <SEQ=SND.NXT><CTL=RST> - and a reset is valid "if its sequence number is in the
// window" (section 3.10.7.4, first; RFC 5961 section 3.2: at RCV.NXT it resets, elsewhere in the window it draws a
// challenge, outside it it is dropped). Numbered as an acknowledgement alone is
// (testAnAcknowledgementAloneIsNumberedWhereThePeerTakesIt): after the retransmission timer sent the waiting octets
// from SND.UNA, SND.NXT lies behind what the peer took, and a reset numbered there is outside its window - dropped,
// the peer left established by an abort that was to end it. BSD's tcp_drop numbers it snd_max (tcp_output: no data,
// no SYN or FIN, not in persist), Linux's tcp_send_active_reset tcp_acceptable_seq(): snd_nxt, which no
// retransmission moves back. While a shut window is probed, SND.NXT: the probe's octet lies past the window.
void testAResetIsNumberedWhereThePeerTakesIt() {
    std::printf("3.10.4, the number of a reset\n");
    for(bool const byTheApplication : {true, false}) {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, 100);
        board.send(c, 200);   // held back behind the first (RFC 896)
        board.sent.clear();
        board.run(rto_ + 1ms);
        check(!board.sent.empty() && board.sent.back().seq == una
                && board.sent.back().payload == 300 && c->sndNxt.value() == una + 100,
              "precondition: the timeout sends what fits from SND.UNA, SND.NXT behind it");
        // The peer took all three hundred; nothing of it comes back.
        board.sent.clear();
        std::string what;
        if(byTheApplication) {
            c->abort();
            board.run(1ms);
            what = "the application's abort";
        } else {
            for(int second = 0; second < 300 && c->state != TcpState::closed; ++second) {
                board.run(1000ms);
            }
            what = "the retransmission limit";
        }
        // Never accepted by the application, the slot is given back when it closes (toClosed): its state is all
        // there is to read.
        check(c->state == TcpState::closed, "precondition: " + what + " ends the connection");
        auto const seq = lastReset(board);
        check(seq.has_value() && *seq == una + 300,
              what + ": its reset is numbered past what was sent, not at SND.NXT behind it");
    }
    {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segment_);
        board.acknowledge(una + 300, {}, 0);   // everything taken, no room left
        board.send(c, segments(2));
        board.run(rto_ + 1ms);
        check(!board.sent.empty() && board.sent.back().payload == 1
                && board.sent.back().seq == una + 300,
              "precondition: a probe of one octet into the shut window");
        board.sent.clear();
        c->abort();
        board.run(1ms);
        auto const seq = lastReset(board);
        check(seq.has_value() && *seq == una + 300,
              "while the shut window is probed, a reset is numbered at SND.NXT, not past the "
              "probe's octet");
    }
}

// RFC 9293 section 3.8.4 (MUST-26): the keepalive goes out after an interval of silence from the peer - from the last
// segment the connection took. A segment the first step refuses (beyond the window), or one whose acknowledgement no
// one sent (RFC 5961 section 5.2), says nothing of the peer: a sender who knows the four-tuple and nothing else kept
// the keepalive of a dead connection quiet with one such segment every few seconds. Linux counts from rcv_tstamp,
// which tcp_ack sets behind tcp_validate_incoming, and from icsk_ack.lrcvtime, set for data it takes.
void testOnlyASegmentTakenKeepsTheKeepaliveQuiet() {
    std::printf("MUST-26, what is heard\n");
    Board board;
    auto* c = board.accepted();
    board.run(1000ms);
    board.data(0, 100, c->sndNxt.value());   // the last segment taken, one second in
    board.run(50ms);
    board.sent.clear();
    auto const probes   = static_cast<std::uint32_t>(board.stats().tcpKeepaliveProbes);
    auto const badFlags = static_cast<std::uint32_t>(board.stats().tcpBadFlagsDropped);
    for(int second = 0; second < 6; ++second) {
        board.run(1000ms);
        auto const next = asPeerCounts(c->rcvNxt);
        auto       beyond
          = segment(peerPort, listening, next + 60'000, c->sndNxt.value(), tcp_flag::ack, 65535);
        auto unsent
          = segment(peerPort, listening, next, c->sndNxt.value() + 70'000, tcp_flag::ack, 65535);
        // At RCV.NXT, inside the window, but without the ACK bit: past the first step, dropped by the fifth
        // check (RFC 9293 section 3.10.7.4, "if the ACK bit is off, drop the segment and return") - not taken.
        auto withoutAck = segment(peerPort, listening, next, 0, 0, 65535);
        deliver(board.stack, beyond);
        deliver(board.stack, unsent);
        deliver(board.stack, withoutAck);
    }
    board.run(1000ms);   // seven seconds and fifty milliseconds since the data
    check(
      board.stats().tcpKeepaliveProbes == probes + 1,
      "refused segments do not hold the probe back: beyond the window, acknowledging the unsent");
    check(board.stats().tcpKeepaliveProbes == probes + 1
            && board.stats().tcpBadFlagsDropped == badFlags + 6,
          "nor one at RCV.NXT without the ACK bit, dropped past the first step");
    // One taken does: an acknowledgement at RCV.NXT.
    auto taken = segment(peerPort,
                         listening,
                         asPeerCounts(c->rcvNxt),
                         c->sndNxt.value(),
                         tcp_flag::ack,
                         65535);
    deliver(board.stack, taken);
    board.run(6900ms);
    check(board.stats().tcpKeepaliveProbes == probes + 1 && c->state == TcpState::established,
          "an acknowledgement taken starts the silence again");
    board.run(200ms);
    check(board.stats().tcpKeepaliveProbes == probes + 2,
          "and seven seconds after it the next probe goes out");
}

}   // namespace

int main() {
    std::printf("requirements of RFC 9293\n");
    forEachPeerShiftAndFamily([] {
        testTheTtlIsConfigurable();
        testWhenAKeepAliveGoesOut();
        testAStallSendsOneKeepAliveAnInterval();
        testCongestionAvoidance();
        testAListenBesideAnOpen();
        testAResetAfterASimultaneousOpen();
        testASmallIncreaseIsNotAnnounced();
        testTheStepOfAWindowUpdate(/*came=*/4, /*step=*/2);
        testTheStepOfAWindowUpdate(/*came=*/5, /*step=*/1);
        testTheRestOfAMessageGetsItsRoom();
        testNoWindowUpdateBehindThePeersFin();
        testEverySecondSegmentIsAcknowledged();
        testEverySecondTimestampedSegmentIsAcknowledged();
        testTheFirstZeroWindowProbe();
        testOnlyANewerSegmentMovesTheWindow();
        testTheRightEdgeStaysWhereThePeerPutIt();
        testDuplicatesBehindALateSegmentAreCounted();
        testADuplicateAfterALateFillIsADuplicate();
        testAWindowUpdateIsNoDuplicate();
        testDuplicatesOvertakenByThePeersDataStillCount();
        testARepairGoesIntoTheWindowOfItsAcknowledgement();
        testAnAcknowledgementAloneIsNumberedWhereThePeerTakesIt();
        testAResetIsNumberedWhereThePeerTakesIt();
        testOnlyASegmentTakenKeepsTheKeepaliveQuiet();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

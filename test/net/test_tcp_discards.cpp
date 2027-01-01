// What TCP throws away, and that it says so.
//
// A segment the stack does not use - a duplicate, one beyond the window, one for no connection, one with flags no
// state accepts, a reset it may not obey - used to move no counter at all: `tcp_segments_checked` went up and
// nothing else did. On a device in the field that is the difference between "the peer retransmits and we drop it"
// and "nothing arrives", and it was not to be had. Each test here provokes one such discard and holds the counters
// that moved against the ones that should have - all of them, so a discard counted twice fails as well.
//
// And one of them was no counting matter: a segment that acknowledges data never sent was answered with a
// challenge ACK and then its payload and its FIN were taken all the same (testASegmentWithAnUnacceptableAck...).
// Nor was the next: a segment outside the receive window had its acknowledgement taken - SND.UNA moved, the send
// window was set - before anything asked whether the segment was acceptable at all
// (testASegmentOutsideTheWindowLeavesTheSendSideAlone).

#include "TcpTestHelpers.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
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
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t listening = 8080;
constexpr std::uint16_t peerPort  = 40000;

using Counts = std::map<std::string, std::uint32_t, std::less<>>;

[[nodiscard]] std::string text(Counts const& counts) {
    std::string out;
    for(auto const& [name, value] : counts) {
        out += (out.empty() ? "" : ", ") + name + " " + std::to_string(value);
    }
    return out.empty() ? "nothing" : out;
}

struct Board {
    NetFuzz::NullLink link;

    Board() {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(0xd15c + keySalt);
        // The peer answers the stack's questions for its address (link.tick): a handshake left to time out runs
        // longer than unreachability detection waits, and its reset has to reach the wire.
        meetAnswering(link);
        (void)link.stack.tcpListen(listening);
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    [[nodiscard]] auto& stack() { return link.stack; }

    void tick(std::chrono::milliseconds by) { link.tick(by); }

    // A connection the peer opened from `port`: its ISS is 1000, so its data begins at 1001.
    [[nodiscard]] auto* accepted(std::uint16_t port = peerPort) {
        return establish(link.stack, listening, port);
    }

    [[nodiscard]] Counts counted() {
        Counts all;
        link.stack.host.stats.forEach([&](std::string_view name, std::uint32_t value) {
            all.emplace(std::string{name}, value);
        });
        return all;
    }

    // What moved since `before` - without the two every segment in and every frame out moves.
    [[nodiscard]] Counts movedSince(Counts const& before) {
        Counts moved;
        for(auto const& [name, value] : counted()) {
            if(name == "tcp_segments_checked" || name == "frames_sent") { continue; }
            if(value != before.at(name)) { moved[name] = value - before.at(name); }
        }
        return moved;
    }

    // Exactly these counters moved, by exactly this much.
    void expect(Counts const&      before,
                Counts const&      wanted,
                std::string const& what) {
        auto const moved = movedSince(before);
        check(moved == wanted, what + (moved == wanted ? "" : " - moved: " + text(moved)));
    }
};

[[nodiscard]] std::vector<std::byte> bytes(std::size_t  count,
                                           std::uint8_t first = 1) {
    std::vector<std::byte> out(count);
    for(std::size_t i = 0; i < count; ++i) { out[i] = static_cast<std::byte>(first + i); }
    return out;
}

constexpr std::uint8_t dataFlags = tcp_flag::ack | tcp_flag::psh;

// How far one counter moved since `before`: an exact count, where Board::expect would have to name every counter a
// step moves.
[[nodiscard]] std::uint32_t moved(Board&             board,
                                  Counts const&      before,
                                  std::string const& name) {
    auto const now = board.counted();
    return now.at(name) - before.at(name);
}

// The one frame a segment drew, and that it is the answer RFC 9293 section 3.10.7.4 gives a segment that is not
// acceptable: <SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>, no data.
template<typename Conn>
[[nodiscard]] bool oneAcknowledgement(Board&      board,
                                      std::size_t sentBefore,
                                      Conn const* c) {
    auto const s = lastTcpSegment(board.link.lastFrame);
    return board.link.transmitted == sentBefore + 1 && s && s->flags == tcp_flag::ack
        && s->payloadSize == 0 && s->seq == c->sndNxt.value() && s->ack == asPeerCounts(c->rcvNxt);
}

// RFC 9293 section 3.10.7.4, first: "There are four cases for the acceptability test for an incoming segment" (table
// 6), and "If an incoming segment is not acceptable, an acknowledgment should be sent in reply (unless the RST bit is
// set ...) ... After sending the acknowledgment, drop the unacceptable segment and return." The ACK field is read in
// the fifth step, behind that. The stack went straight to the fifth: a segment outside the receive window - beyond
// it, wholly behind RCV.NXT, 2^31 away - had its acknowledgement taken, so a sender that guessed the four-tuple and an
// acknowledgement within RFC 5961's range of a window, nothing about RCV.NXT, moved SND.UNA over data the peer never
// had and set the send window. Linux drops such a segment before tcp_ack (tcp_validate_incoming: tcp_sequence, then
// tcp_send_dupack). Its left edge for what a segment says besides its octets is where the segment ends: one that ends
// before RCV.WUP, the RCV.NXT of the last acknowledgement sent, is dropped; this stack asks the same
// (Tcp::acceptability), and one that ends at RCV.NXT is testARepeatThatEndsAtRcvNxtIsTakenForItsAcknowledgement's.
void testASegmentOutsideTheWindowLeavesTheSendSideAlone() {
    std::printf("a segment outside the receive window (RFC 9293 3.10.7.4, table 6)\n");

    // A hundred octets in (the peer's 1001 to 1100), two hundred out and not acknowledged. The receive window is the
    // buffer's kilobyte less the hundred, from RCV.NXT 1101: its right edge is 2025, the edge the handshake offered.
    struct Started {
        std::uint32_t ours;
        std::uint32_t window;
    };

    auto const start = [](Board& board, auto* c) {
        auto const ours  = c->sndNxt.value();
        auto const in    = bytes(100);
        auto       first = segment(peerPort, listening, 1001, ours, dataFlags, 65535, in);
        deliver(board.stack(), first);
        auto const out = bytes(200);
        (void)c->send(out);
        board.stack().tcp.service(FuzzClock::now());
        check(c->available() == 100 && c->sndNxt.value() == ours + 200 && c->sndUna.value() == ours
                && c->rx.freeSpace() == 924 && asPeerCounts(c->rcvAdv) == 2025,
              "precondition: a hundred octets in, two hundred out and not acknowledged, the "
              "window's edge 2025");
        return Started{ours, c->sndWnd};
    };

    // `seq` the peer's, `length` octets of it (and `flags`), acknowledging all that was sent.
    auto const outside = [&](std::string const& what,
                             std::uint32_t      seq,
                             std::size_t        length,
                             std::uint8_t       flags,
                             std::string const& counter) {
        Board      board;
        auto*      c    = board.accepted();
        auto const sent = start(board, c);

        auto const before     = board.counted();
        auto const sentBefore = board.link.transmitted;
        auto const carried    = bytes(length, 0x40);
        auto segmentOut = segment(peerPort, listening, seq, sent.ours + 200, flags, 1000, carried);
        deliver(board.stack(), segmentOut);
        check(c->sndUna.value() == sent.ours && c->sndWnd == sent.window,
              what + ", acknowledging all that was sent: SND.UNA and the send window stay");
        check(oneAcknowledgement(board, sentBefore, c),
              what + ": answered with one ACK at RCV.NXT");
        board.expect(before,
                     {
                       {counter, 1}
        },
                     what + ": counted as such, and nothing else");
        check(c->available() == 100 && asPeerCounts(c->rcvNxt) == 1101 && !c->peerClosed,
              what + ": nothing of it is taken");

        auto inWindow = segment(peerPort, listening, 1101, sent.ours + 200, tcp_flag::ack, 1000);
        deliver(board.stack(), inWindow);
        check(c->sndUna.value() == sent.ours + 200 && c->sndWnd == 1000,
              what + ": the same acknowledgement at RCV.NXT is taken");
    };
    outside("data beyond the window", 71'101, 100, dataFlags, "tcp_rx_out_of_window");
    outside("an acknowledgement beyond the window",
            71'101,
            0,
            tcp_flag::ack,
            "tcp_rx_empty_out_of_window");
    outside("data all received before, ending before RCV.NXT",
            1001,
            99,
            dataFlags,
            "tcp_rx_duplicate_segments");
    outside("an acknowledgement behind RCV.NXT, where a keepalive is sent",
            1100,
            0,
            tcp_flag::ack,
            "tcp_rx_empty_out_of_window");
    outside("a FIN 2^31 away",
            1101U + 0x8000'0000U,
            0,
            tcp_flag::ack | tcp_flag::fin,
            "tcp_rx_empty_out_of_window");
    outside("data at the right edge of the window", 2025, 1, dataFlags, "tcp_rx_out_of_window");
    outside("an acknowledgement one past the right edge of the window",
            2026,
            0,
            tcp_flag::ack,
            "tcp_rx_empty_out_of_window");

    // Outside the window and acknowledging what was never sent: the first step answers it (Tcp::refuse) before the
    // acknowledgement's range is asked, as Linux's tcp_validate_incoming asks tcp_sequence before tcp_ack. Asked the
    // other way round, a sender outside the window drew challenge ACKs (tcp_bad_ack_dropped) under the limit of RFC
    // 5961 section 7, spending the challenges a sender inside the window is to get.
    for(std::size_t const length : {std::size_t{100}, std::size_t{0}}) {
        Board      board;
        auto*      c          = board.accepted();
        auto const sent       = start(board, c);
        auto const before     = board.counted();
        auto const sentBefore = board.link.transmitted;
        auto const carried    = bytes(length, 0x40);
        auto       forged     = segment(peerPort,
                                        listening,
                                        71'101,
                                        sent.ours + 100'000,
                                        length != 0 ? dataFlags : tcp_flag::ack,
                                        1000,
                                        carried);
        deliver(board.stack(), forged);
        std::string const what = std::string{length != 0 ? "data" : "an acknowledgement"}
                               + " beyond the window, of what was never sent";
        check(c->sndUna.value() == sent.ours && c->sndWnd == sent.window
                && oneAcknowledgement(board, sentBefore, c),
              what + ": answered with one ACK, nothing of it taken");
        board.expect(before,
                     {
                       {length != 0 ? "tcp_rx_out_of_window" : "tcp_rx_empty_out_of_window", 1}
        },
                     what + ": refused by the first step, not challenged");
    }

    // And one sequence number inside the edge the acknowledgement is taken: of an octet (parked, out of order) and of
    // a segment without one (table 6: RCV.NXT =< SEG.SEQ < RCV.NXT + RCV.WND). Of a segment without one at the edge
    // itself too - it takes no sequence number, and a sender whose octets filled the window acknowledges from there,
    // as BSD and Linux take it (Tcp::acceptability).
    auto const inside = [&](char const* what, std::uint32_t seq, std::size_t length) {
        Board      board;
        auto*      c       = board.accepted();
        auto const sent    = start(board, c);
        auto const carried = bytes(length, 0x40);
        auto       last    = segment(peerPort,
                                     listening,
                                     seq,
                                     sent.ours + 200,
                                     length != 0 ? dataFlags : tcp_flag::ack,
                                     1000,
                                     carried);
        deliver(board.stack(), last);
        check(c->sndUna.value() == sent.ours + 200 && c->sndWnd == 1000, what);
    };
    inside("an octet at the window's last sequence number: its acknowledgement is taken", 2024, 1);
    inside("an acknowledgement at the window's last sequence number is taken", 2024, 0);
    inside("an acknowledgement at the right edge of the window is taken", 2025, 0);
}

// The left edge for what a segment says besides its octets is where it ends (Tcp::acceptability): a retransmission
// that ends at RCV.NXT repeats only octets received before, and carries the acknowledgement of its time. Table 6
// refuses it whole; refused so, the peer's acknowledgement of our data was lost with its repeat - in a simultaneous
// close its FIN sent again, which acknowledges ours (test_tcp_active_open). Linux takes it (tcp_sequence: dropped only
// when it ends before RCV.WUP), BSD takes it (tcp_do_segment trims the duplicate, sets TF_ACKNOW and goes on to the
// acknowledgement). Its octets are a duplicate, not taken twice, and answered at once: the peer sent them again for
// want of our acknowledgement.
void testARepeatThatEndsAtRcvNxtIsTakenForItsAcknowledgement() {
    std::printf("a repeat that ends at RCV.NXT\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const ours = c->sndNxt.value();
    auto const in   = bytes(100);
    auto       data = segment(peerPort, listening, 1001, ours, dataFlags, 65535, in);
    deliver(board.stack(), data);
    auto const out = bytes(200);
    (void)c->send(out);
    board.stack().tcp.service(FuzzClock::now());
    check(c->available() == 100 && c->sndNxt.value() == ours + 200 && c->sndUna.value() == ours,
          "precondition: a hundred octets in, two hundred out and not acknowledged");

    auto const before     = board.counted();
    auto const sentBefore = board.link.transmitted;
    auto       again      = segment(peerPort, listening, 1001, ours + 200, dataFlags, 3000, in);
    deliver(board.stack(), again);
    check(c->sndUna.value() == ours + 200 && c->sndWnd == 3000,
          "its acknowledgement and its window are taken");
    check(c->available() == 100 && asPeerCounts(c->rcvNxt) == 1101, "its octets are not, twice");
    check(oneAcknowledgement(board, sentBefore, c), "and it is answered at once, with one ACK");
    board.expect(before,
                 {
                   {"tcp_rx_duplicate_segments", 1}
    },
                 "counted as a duplicate, and nothing else");
}

// RCV.WUP is RCV.NXT as the last acknowledgement that left had it: Tcp::emit moves it once the frame is away, as it
// records the window advertised. An acknowledgement the link refused never reached the peer, which still counts from
// the one before, and its retransmission timer sends the first segment that acknowledgement covered again. That repeat
// ends behind RCV.NXT, at RCV.WUP or after it, and is taken for its acknowledgement and window (Linux's tcp_sequence
// drops one that ends before rcv_wup, and rcv_wup is the acknowledgement last put in a segment). Moved as though the
// refused acknowledgement had gone, the left edge refused the repeat, and the acknowledgement of our data with it.
void testAnAcknowledgementTheLinkRefusedLeavesRcvWup() {
    std::printf("an acknowledgement the link refused\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const ours = c->sndNxt.value();
    auto const in   = bytes(100);
    auto       data = segment(peerPort, listening, 1001, ours, dataFlags, 65535, in);
    deliver(board.stack(), data);
    auto const out = bytes(200);
    (void)c->send(out);
    board.stack().tcp.service(FuzzClock::now());
    check(
      asPeerCounts(c->rcvWup) == 1101 && c->sndNxt.value() == ours + 200
        && c->sndUna.value() == ours,
      "precondition: a hundred octets in and acknowledged, two hundred out and not acknowledged");

    // Two hundred more; the acknowledgement of them is due (delayed or not) while the link refuses every frame.
    board.link.refuseFrames = true;
    auto second             = segment(peerPort, listening, 1101, ours, dataFlags, 65535, in);
    deliver(board.stack(), second);
    auto third = segment(peerPort, listening, 1201, ours, dataFlags, 65535, in);
    deliver(board.stack(), third);
    board.tick(FuzzTraits::tcpDelayedAck + 1ms);
    board.link.refuseFrames = false;
    check(asPeerCounts(c->rcvNxt) == 1301 && asPeerCounts(c->rcvWup) == 1101,
          "an acknowledgement the link refused leaves RCV.WUP where the last one that left put it");

    // The peer sends its segment at 1101 again, acknowledging all of ours.
    auto const before     = board.counted();
    auto const sentBefore = board.link.transmitted;
    auto       again      = segment(peerPort, listening, 1101, ours + 200, dataFlags, 3000, in);
    deliver(board.stack(), again);
    check(c->sndUna.value() == ours + 200 && c->sndWnd == 3000,
          "the repeat it draws, ending behind RCV.NXT and after RCV.WUP: its acknowledgement and "
          "window are taken");
    check(c->available() == 300 && asPeerCounts(c->rcvNxt) == 1301, "its octets are not, twice");
    check(oneAcknowledgement(board, sentBefore, c), "and it is answered at once, with one ACK");
    board.expect(before,
                 {
                   {"tcp_rx_duplicate_segments", 1}
    },
                 "counted as a duplicate, and nothing else");
}

// RFC 9293 section 3.10.7.4, first, of SYN-RECEIVED as of every state after it: the sequence number is asked before the
// fifth step's "If SND.UNA < SEG.ACK =< SND.NXT, then enter ESTABLISHED state". The stack established on the exact
// acknowledgement and asked the sequence number of the established connection after: a third step from outside the
// window took a pool slot (the backlog's handshake promoted) and established it. Linux's tcp_check_req asks
// tcp_in_window before it makes the child socket and answers with an ACK, and a simultaneous open's SYN_RECV asks
// tcp_sequence in tcp_validate_incoming before tcp_ack. Of a passive open, where the backlog holds the handshake, and
// of a simultaneous one.
void testAThirdStepOutsideTheWindowEstablishesNothing() {
    std::printf("the third step of a handshake, outside the window\n");
    {
        Board board;
        auto  syn = segment(peerPort, listening, 1000, 0, tcp_flag::syn, 65535);
        deliver(board.stack(), syn);
        auto const* half = findHalfOpen(board.stack(), peerPort, listening);
        check(half != nullptr, "precondition: a handshake in the backlog");
        if(half == nullptr) { return; }
        std::uint32_t const ours = (half->iss + 1U).value();

        // One past the edge offered in the SYN-ACK: an empty segment there is outside (RCV.NXT + RCV.WND is the
        // last number Linux's tcp_sequence and BSD's tcp_input still take of one without octets).
        auto edge
          = segment(peerPort, listening, 1001 + half->window + 1U, ours, tcp_flag::ack, 65535);
        auto const atEdge = board.link.transmitted;
        deliver(board.stack(), edge);
        check(findConn(board.stack(), peerPort, listening) == nullptr
                && board.link.transmitted == atEdge + 1,
              "passive open: an exact acknowledgement one past the window establishes nothing, and "
              "is answered");

        // Each 500 ms on: the handshake answers one such segment an interval
        // (testAHandshakeAnswersOnceAnIntervalOutsideItsWindow).
        board.tick(500ms);
        auto const before     = board.counted();
        auto const sentBefore = board.link.transmitted;
        auto       third = segment(peerPort, listening, 1001 + 70'000, ours, tcp_flag::ack, 65535);
        deliver(board.stack(), third);
        auto const answer = lastTcpSegment(board.link.lastFrame);
        check(findConn(board.stack(), peerPort, listening) == nullptr
                && findHalfOpen(board.stack(), peerPort, listening) != nullptr,
              "passive open: an exact acknowledgement from outside the window establishes nothing");
        check(board.link.transmitted == sentBefore + 1 && answer && answer->flags == tcp_flag::ack
                && answer->seq == ours && answer->ack == 1001,
              "it is answered <SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>");
        board.expect(before,
                     {
                       {"tcp_rx_empty_out_of_window", 1}
        },
                     "counted as an empty segment outside the window, and nothing else");

        // One behind its left edge, RCV.NXT (IRS + 1; no acknowledgement has gone out that RCV.WUP could lag): an
        // empty segment at IRS is not acceptable either (table 6; Linux's tcp_in_window in tcp_check_req).
        board.tick(500ms);
        auto const sentBehind = board.link.transmitted;
        auto       behind     = segment(peerPort, listening, 1000, ours, tcp_flag::ack, 65535);
        deliver(board.stack(), behind);
        check(
          findConn(board.stack(), peerPort, listening) == nullptr
            && board.link.transmitted == sentBehind + 1,
          "passive open: an exact acknowledgement one behind the window establishes nothing, and "
          "is answered");

        auto inside = segment(peerPort, listening, 1001, ours, tcp_flag::ack, 65535);
        deliver(board.stack(), inside);
        auto const* c = findConn(board.stack(), peerPort, listening);
        check(c != nullptr && c->state == TcpState::established, "the third step inside it does");
    }
    {
        Board board;
        auto* c = board.stack().tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
        if(c == nullptr) {
            check(false, "precondition: an open");
            return;
        }
        auto syn = segment(9000, c->localPort, 1000, 0, tcp_flag::syn, 65535);
        deliver(board.stack(), syn);
        check(c->state == TcpState::synReceived,
              "precondition: SYN-RECEIVED, reached by an active open");

        // The sequence number is asked before the ACK bit here too (first step, then the fifth).
        auto before     = board.counted();
        auto sentBefore = board.link.transmitted;
        auto bare       = segment(9000, c->localPort, 1001 + 70'000, 0, 0, 65535);
        deliver(board.stack(), bare);
        check(c->state == TcpState::synReceived && oneAcknowledgement(board, sentBefore, c),
              "simultaneous open: a segment without a flag from outside the window is answered");
        board.expect(before,
                     {
                       {"tcp_rx_empty_out_of_window", 1}
        },
                     "counted as an empty segment outside the window, and nothing else");

        board.tick(500ms);
        before     = board.counted();
        sentBefore = board.link.transmitted;
        auto third
          = segment(9000, c->localPort, 1001 + 70'000, c->sndNxt.value(), tcp_flag::ack, 65535);
        deliver(board.stack(), third);
        check(c->state == TcpState::synReceived && oneAcknowledgement(board, sentBefore, c),
              "simultaneous open: an exact acknowledgement from outside the window establishes "
              "nothing, and is answered");
        board.expect(before,
                     {
                       {"tcp_rx_empty_out_of_window", 1}
        },
                     "counted as an empty segment outside the window, and nothing else");

        auto inside = segment(9000, c->localPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535);
        deliver(board.stack(), inside);
        check(c->state == TcpState::established, "the one inside it does");
    }
}

// What comes before the sequence check keeps its own answer there: a SYN is challenged whatever its sequence number
// (RFC 5961 section 4.2, RFC 9293 section 3.10.7.4's fourth step for an RFC 5961 stack), and a reset outside the
// window is dropped without one (RFC 5961 section 3.2, and RFC 9293's first step: "unless the RST bit is set").
void testASynAndAResetOutsideTheWindowKeepTheirAnswers() {
    std::printf("a SYN and a reset outside the window\n");
    Board board;
    auto* c = board.accepted();
    board.tick(2s);   // the connection has answered nothing yet: its challenge is due
    auto before     = board.counted();
    auto sentBefore = board.link.transmitted;
    auto syn        = segment(peerPort, listening, 71'101, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    board.expect(before,
                 {
                   {"tcp_challenge_acks", 1}
    },
                 "a SYN outside the window: a challenge ACK, counted as that and nothing else");
    check(oneAcknowledgement(board, sentBefore, c) && c->state == TcpState::established,
          "one acknowledgement, and the connection stands");

    before     = board.counted();
    sentBefore = board.link.transmitted;
    auto reset
      = segment(peerPort, listening, 71'101, c->sndNxt.value(), tcp_flag::rst | tcp_flag::ack, 0);
    deliver(board.stack(), reset);
    board.expect(before,
                 {
                   {"tcp_rst_ignored", 1}
    },
                 "a reset outside the window: ignored, counted as that and nothing else");
    check(board.link.transmitted == sentBefore && c->state == TcpState::established,
          "not answered, and the connection stands");
}

// "If the RCV.WND is zero, no segments will be acceptable, but special allowance should be made to accept valid
// ACKs, URGs, and RSTs" (RFC 9293 section 3.10.7.4). A peer sending to a receiver whose window is shut while it is
// sent to acknowledges what it receives on the very segments that probe the shut window: their acknowledgement and
// window are taken, their octets are not. The allowance is for a segment at RCV.NXT - where the peer's probe and its
// acknowledgements stand - as BSD's tcp_input makes it (rcv_wnd == 0 and th_seq == rcv_nxt: the ACK processed, the
// octets trimmed). Linux's tcp_sequence takes octets beyond the edge it offered (rcv_nxt + tcp_max_receive_window)
// only while its receive queue is empty, and drops them with their acknowledgement when it is not - the case of a
// window shut by unread data. And a FIN alone at RCV.NXT goes into the shut window, as in Linux's tcp_data_queue
// ("Some stacks are known to send bare FIN packets in a loop even if we send RWIN 0 in our ACK"): it takes no room.
void testAZeroWindowStillTakesValidAcknowledgements() {
    std::printf(
      "a zero window (RFC 9293 3.10.7.4: \"special allowance ... to accept valid ACKs\")\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const ours = c->sndNxt.value();
    auto const out  = bytes(200);
    (void)c->send(out);
    board.stack().tcp.service(FuzzClock::now());
    // The receive window is the buffer's kilobyte: two segments of 512 shut it.
    for(std::uint32_t const at : {1001U, 1513U}) {
        auto const in   = bytes(512);
        auto       full = segment(peerPort, listening, at, ours, dataFlags, 65535, in);
        deliver(board.stack(), full);
    }
    auto const told = lastTcpSegment(board.link.lastFrame);
    check(c->available() == 1024 && c->rx.freeSpace() == 0 && told && told->window == 0,
          "precondition: the receive window is shut, and the peer was told so");
    auto const next = asPeerCounts(c->rcvNxt);

    auto before     = board.counted();
    auto sentBefore = board.link.transmitted;
    auto octet      = bytes(1, 0x40);
    auto probe      = segment(peerPort, listening, next, ours + 100, dataFlags, 4000, octet);
    deliver(board.stack(), probe);
    check(c->sndUna.value() == ours + 100 && c->sndWnd == 4000,
          "a probe of one octet at RCV.NXT: its acknowledgement and window are taken");
    check(c->available() == 1024 && asPeerCounts(c->rcvNxt) == next, "its octet is not");
    auto const answer = lastTcpSegment(board.link.lastFrame);
    check(oneAcknowledgement(board, sentBefore, c) && answer && answer->window == 0,
          "it is answered with one ACK that shows the window still shut");
    board.expect(
      before,
      {
        {"tcp_rx_out_of_window", 1},
        {"tcp_rx_window_closed", 1}
    },
      "counted as data beyond the window, its answer as a zero window, and nothing else");

    sentBefore = board.link.transmitted;
    auto ack   = segment(peerPort, listening, next, ours + 150, tcp_flag::ack, 4000);
    deliver(board.stack(), ack);
    check(c->sndUna.value() == ours + 150 && board.link.transmitted == sentBefore,
          "an acknowledgement at RCV.NXT is acceptable (table 6: SEG.SEQ = RCV.NXT): taken, not "
          "answered");

    before     = board.counted();
    sentBefore = board.link.transmitted;
    auto past  = segment(peerPort, listening, next + 1, ours + 200, tcp_flag::ack, 5000);
    deliver(board.stack(), past);
    check(c->sndUna.value() == ours + 150 && c->sndWnd == 4000,
          "one octet past RCV.NXT it is not: SND.UNA and the window stay");
    check(oneAcknowledgement(board, sentBefore, c), "and it is answered with one ACK");
    board.expect(before,
                 {
                   {"tcp_rx_empty_out_of_window", 1},
                   {      "tcp_rx_window_closed", 1}
    },
                 "counted as an empty segment outside the window, its answer as a zero window, and "
                 "nothing else");

    // The allowance is for an acknowledgement: an octet at RCV.NXT without the ACK bit is what table 6 says of any
    // octet into a shut window, not acceptable - answered (RFC 9293 section 3.8.6.1: "it must still send an
    // acknowledgment showing its next expected sequence number and current window (zero)"), not dropped silently
    // as an acceptable segment without the ACK bit is (the fifth step).
    before     = board.counted();
    sentBefore = board.link.transmitted;
    auto bare  = segment(peerPort, listening, next, 0, tcp_flag::psh, 4000, octet);
    deliver(board.stack(), bare);
    check(c->available() == 1024 && asPeerCounts(c->rcvNxt) == next
            && oneAcknowledgement(board, sentBefore, c),
          "an octet at RCV.NXT without the ACK bit: not taken, and answered with one ACK");
    board.expect(
      before,
      {
        {"tcp_rx_out_of_window", 1},
        {"tcp_rx_window_closed", 1}
    },
      "counted as data beyond the window, its answer as a zero window, and nothing else");

    // Nor one behind it: the peer's keepalive (section 3.8.4, at SND.NXT - 1), which an end that has nothing to send
    // into a shut window still sends. Taken, it went unanswered, and the peer's keepalive gave up on a live
    // connection. Half a second on: the answer before was given just now (Tcp::refuse's limit).
    board.tick(600ms);
    before         = board.counted();
    sentBefore     = board.link.transmitted;
    auto keepalive = segment(peerPort, listening, next - 1U, ours + 200, tcp_flag::ack, 5000);
    deliver(board.stack(), keepalive);
    check(c->sndUna.value() == ours + 150 && c->sndWnd == 4000
            && oneAcknowledgement(board, sentBefore, c),
          "a keepalive behind RCV.NXT is answered with one ACK, its acknowledgement and window not "
          "taken");
    board.expect(before,
                 {
                   {"tcp_rx_empty_out_of_window", 1},
                   {      "tcp_rx_window_closed", 1}
    },
                 "counted as an empty segment outside the window, its answer as a zero window");

    auto fin = segment(peerPort, listening, next, ours + 150, tcp_flag::ack | tcp_flag::fin, 4000);
    deliver(board.stack(), fin);
    check(c->peerClosed && asPeerCounts(c->rcvNxt) == next + 1 && c->state == TcpState::closeWait,
          "a FIN alone at RCV.NXT is taken into the shut window");
}

// The special allowance of a shut window (RFC 9293 section 3.10.7.4) for a segment that begins behind RCV.NXT and
// reaches past it: a repeat of the last octet taken with a new one behind it, the peer's acknowledgement on it. BSD's
// tcp_input trims the repeated octet first (todrop), th_seq is rcv_nxt then and the allowance holds; table 6 asks
// "RCV.NXT =< SEG.SEQ+SEG.LEN-1" of a window that is open. Its acknowledgement and window are taken, its octets not.
void testAZeroWindowTakesTheAcknowledgementOfARepeatReachingIntoIt() {
    std::printf("a zero window: a repeat that reaches into it\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const ours = c->sndNxt.value();
    auto const out  = bytes(200);
    (void)c->send(out);
    board.stack().tcp.service(FuzzClock::now());
    for(std::uint32_t const at : {1001U, 1513U}) {
        auto const in   = bytes(512);
        auto       full = segment(peerPort, listening, at, ours, dataFlags, 65535, in);
        deliver(board.stack(), full);
    }
    check(c->available() == 1024 && c->rx.freeSpace() == 0,
          "precondition: the receive window is shut");
    auto const next       = asPeerCounts(c->rcvNxt);
    auto const sentBefore = board.link.transmitted;
    auto const two        = bytes(2, 0x40);
    auto       overlap = segment(peerPort, listening, next - 1U, ours + 100, dataFlags, 4000, two);
    deliver(board.stack(), overlap);
    check(c->sndUna.value() == ours + 100 && c->sndWnd == 4000,
          "the last octet again and one past RCV.NXT: its acknowledgement and window are taken");
    check(c->available() == 1024 && asPeerCounts(c->rcvNxt) == next
            && oneAcknowledgement(board, sentBefore, c),
          "its octets are not, and it is answered with one ACK");
}

// Both windows shut: the peer probes ours, and its probe carries the window it opens again. The acknowledgement and
// window of a probe into a shut window are taken (the special allowance of RFC 9293 section 3.10.7.4), its octet is
// not - and a send window that reopens is progress (lastProgress, where the user timeout counts from; the timer the
// persist state backed off armed afresh) on that path as on every other.
void testAProbeIntoAShutWindowThatReopensOursIsProgress() {
    std::printf("a probe into a shut window reopens the send window\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const ours = c->sndNxt.value();
    auto       shut = segment(peerPort, listening, 1001, ours, tcp_flag::ack, 0);
    deliver(board.stack(), shut);
    auto const out = bytes(200);
    (void)c->send(out);
    board.stack().tcp.service(FuzzClock::now());
    for(std::uint32_t const at : {1001U, 1513U}) {
        auto const in   = bytes(512);
        auto       full = segment(peerPort, listening, at, ours, dataFlags, 0, in);
        deliver(board.stack(), full);
    }
    board.tick(3000ms);
    check(c->sndWnd == 0 && c->tx.size() == 200 && c->rx.freeSpace() == 0
            && c->lastProgress < FuzzClock::now(),
          "precondition: both windows shut, our data waiting, nothing moved for a while");
    auto const next  = asPeerCounts(c->rcvNxt);
    auto const octet = bytes(1, 0x40);
    auto       probe = segment(peerPort, listening, next, ours, dataFlags, 4000, octet);
    deliver(board.stack(), probe);
    check(c->sndWnd == 4000 && asPeerCounts(c->rcvNxt) == next,
          "its window is taken, its octet is not");
    check(c->lastProgress == FuzzClock::now(), "and the window it reopens is progress");
}

// The acknowledgement for a segment outside the window that carries nothing - no octet, no FIN - is rate limited:
// one a connection every half second, as Linux's tcp_oow_rate_limited does it (tcp_invalid_ratelimit, 500 ms by
// default). Two ends that each find the other's acknowledgement unacceptable - desynchronised, or behind a box that
// rewrites sequence numbers - would otherwise answer each other at line rate, and a sender that knows the four-tuple
// gets one frame sent for every one it forges. A segment with data, or with a FIN, is answered every time
// (tcp_oow_rate_limited: "Data packets without SYNs are not likely part of an ACK loop"): the peer resends it until it
// hears the acknowledgement, and with D-SACK (RFC 2883) the acknowledgement reports it. The time is the connection's,
// shared with its challenge ACKs as Linux shares last_oow_ack_time (test_tcp_side_channel).
void testTheAnswerToAnEmptySegmentOutsideTheWindowIsRateLimited() {
    std::printf("the acknowledgement of an empty segment outside the window, rate limited\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const data = bytes(100);
    auto       in   = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
    deliver(board.stack(), in);
    board.tick(1s);   // its acknowledgement is out
    auto const keepalive = [&] {
        auto       probe      = segment(peerPort,
                                        listening,
                                        asPeerCounts(c->rcvNxt) - 1U,
                                        c->sndNxt.value(),
                                        tcp_flag::ack,
                                        65535);
        auto const sentBefore = board.link.transmitted;
        deliver(board.stack(), probe);
        return board.link.transmitted - sentBefore;
    };

    auto const before = board.counted();
    check(keepalive() == 1, "a keepalive behind RCV.NXT is answered");
    board.tick(100ms);
    check(keepalive() == 0, "a second one 100 ms later is not");
    board.tick(399ms);
    check(keepalive() == 0, "nor one 499 ms after the answer");
    board.tick(1ms);
    check(keepalive() == 1, "half a second after it, the next one is");
    board.expect(before,
                 {
                   {"tcp_rx_empty_out_of_window", 4},
                   { "tcp_out_of_window_limited", 2}
    },
                 "all four counted, the two answers held back as well - and no challenge ACK");

    auto sentBefore = board.link.transmitted;
    for(int i = 0; i < 3; ++i) {
        auto again = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
        deliver(board.stack(), again);
    }
    check(board.link.transmitted == sentBefore + 3,
          "three duplicates of data at once: each is answered");

    // A FIN beyond the right edge is not acceptable (table 6) and refused - answered each time as well. The peer's
    // own FIN sent again is acceptable (it ends at RCV.NXT) and answered as a FIN past the end of the stream (below).
    auto beyond = segment(peerPort,
                          listening,
                          1101 + 70000,
                          c->sndNxt.value(),
                          tcp_flag::ack | tcp_flag::fin,
                          65535);
    sentBefore  = board.link.transmitted;
    for(int i = 0; i < 3; ++i) { deliver(board.stack(), beyond); }
    check(board.link.transmitted == sentBefore + 3,
          "three FINs beyond the window at once: each is answered");

    auto fin
      = segment(peerPort, listening, 1101, c->sndNxt.value(), tcp_flag::ack | tcp_flag::fin, 65535);
    deliver(board.stack(), fin);
    check(c->peerClosed, "precondition: the peer's FIN is in");
    sentBefore = board.link.transmitted;
    for(int i = 0; i < 3; ++i) { deliver(board.stack(), fin); }
    check(board.link.transmitted == sentBefore + 3,
          "and three repeats of it at once: each is answered");
}

// A segment that is not acceptable is answered whether or not it has the ACK bit: RFC 9293 section 3.10.7.4 asks the
// sequence number first ("If an incoming segment is not acceptable, an acknowledgment should be sent in reply (unless
// the RST bit is set ...)") and the ACK bit fifth, in every synchronized state. Under the connection's one limit, the
// time its other answers keep: octets and a FIN always, what carries nothing once each tcpOutOfWindowAckInterval. Linux
// answers one only from its time-wait socket (tcp_timewait_state_process); tcp_rcv_established and
// tcp_rcv_state_process drop a segment with none of ACK, RST and SYN before tcp_validate_incoming asks its sequence
// number. An acceptable one is dropped unanswered (testFlagsNoStateAcceptsAreCounted).
void testASegmentOutsideTheWindowWithoutTheAckBitIsAnswered() {
    std::printf("a segment outside the window without the ACK bit\n");
    auto const octets = bytes(10);
    // To a connection `reach` has brought into `state`: one beyond the window, one wholly behind it.
    auto const answered = [&](TcpState state, std::string const& what, auto const& reach) {
        Board board;
        auto* c = board.accepted();
        reach(board, c);
        board.tick(1s);
        check(c->state == state, "precondition: " + what);
        std::uint32_t const next = asPeerCounts(c->rcvNxt);
        auto const          sends
          = [&](std::uint32_t seq, std::uint8_t flags, std::span<std::byte const> payload = {}) {
                auto       in         = segment(peerPort, listening, seq, 0, flags, 65535, payload);
                auto const sentBefore = board.link.transmitted;
                deliver(board.stack(), in);
                return oneAcknowledgement(board, sentBefore, c) ? 1
                     : board.link.transmitted == sentBefore     ? 0
                                                                : -1;
            };
        auto before = board.counted();
        check(sends(next + 70'000U, 0) == 1,
              what + ": one without a flag beyond the window, an ACK");
        check(sends(next - 1U, tcp_flag::psh) == 0,
              what + ": one at RCV.NXT - 1 in the same instant, held back");
        board.expect(before,
                     {
                       {"tcp_rx_empty_out_of_window", 2},
                       { "tcp_out_of_window_limited", 1}
        },
                     what + ": counted as empty segments outside the window, not for their flags");
        check(sends(next + 70'000U, tcp_flag::psh, octets) == 1
                && sends(next + 70'000U, tcp_flag::fin) == 1,
              what + ": ten octets there, and a FIN, in that instant: each an ACK");
        before                = board.counted();
        auto       reset      = segment(peerPort, listening, next + 70'000U, 0, tcp_flag::rst, 0);
        auto const sentBefore = board.link.transmitted;
        deliver(board.stack(), reset);
        check(board.link.transmitted == sentBefore, what + ": a reset there, no answer");
        board.tick(500ms);
        check(sends(next - 1U, tcp_flag::psh) == 1,
              what + ": 500 ms on, one at RCV.NXT - 1, an ACK");
        check(c->state == state && asPeerCounts(c->rcvNxt) == next && c->available() == 0,
              what + ": none of them changed the connection");
    };
    auto const fromPeer = [](Board& board, auto* c, std::uint8_t flags) {
        auto in
          = segment(peerPort, listening, asPeerCounts(c->rcvNxt), c->sndNxt.value(), flags, 65535);
        deliver(board.stack(), in);
    };
    constexpr std::uint8_t finAck  = tcp_flag::fin | tcp_flag::ack;
    auto const             closing = [](Board& board, auto* c) {
        c->close();
        board.tick(1ms);
    };
    answered(TcpState::established, "ESTABLISHED", [](Board&, auto*) {});
    answered(TcpState::finWait1, "FIN-WAIT-1", [&](Board& board, auto* c) { closing(board, c); });
    answered(TcpState::finWait2, "FIN-WAIT-2", [&](Board& board, auto* c) {
        closing(board, c);
        fromPeer(board, c, tcp_flag::ack);
    });
    answered(TcpState::closeWait, "CLOSE-WAIT", [&](Board& board, auto* c) {
        fromPeer(board, c, finAck);
    });
    answered(TcpState::lastAck, "LAST-ACK", [&](Board& board, auto* c) {
        fromPeer(board, c, finAck);
        closing(board, c);
    });
    answered(TcpState::closing, "CLOSING", [&](Board& board, auto* c) {
        // The peer's FIN crosses ours: it acknowledges everything but that.
        std::uint32_t const beforeOurs = c->sndNxt.value();
        closing(board, c);
        auto in = segment(peerPort, listening, asPeerCounts(c->rcvNxt), beforeOurs, finAck, 65535);
        deliver(board.stack(), in);
    });
    answered(TcpState::timeWait, "TIME-WAIT", [&](Board& board, auto* c) {
        closing(board, c);
        fromPeer(board, c, finAck);
    });
}

void testADuplicateAndASegmentBeyondTheWindowAreCounted() {
    std::printf("data that is not wanted\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const data = bytes(100);
    auto first      = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
    deliver(board.stack(), first);
    check(c->available() == 100, "precondition: a hundred octets are in");

    auto before = board.counted();
    auto again  = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
    deliver(board.stack(), again);
    board.expect(before,
                 {
                   {"tcp_rx_duplicate_segments", 1}
    },
                 "the same segment again: a duplicate, and nothing else");
    check(c->available() == 100, "and nothing of it is taken");

    // The window is the buffer's kilobyte: a hundred thousand octets on is far outside it.
    before   = board.counted();
    auto far = segment(peerPort, listening, 101'101, c->sndNxt.value(), dataFlags, 65535, data);
    deliver(board.stack(), far);
    board.expect(before,
                 {
                   {"tcp_rx_out_of_window", 1}
    },
                 "a segment that begins beyond the window: out of window, and nothing else");

    // Half of it old, half new: the new half is taken.
    before       = board.counted();
    auto overlap = segment(peerPort, listening, 1051, c->sndNxt.value(), dataFlags, 65535, data);
    deliver(board.stack(), overlap);
    auto const moved = board.movedSince(before);
    check(
      moved.contains("tcp_rx_overlap_trimmed") && moved.at("tcp_rx_overlap_trimmed") == 1
        && !moved.contains("tcp_rx_duplicate_segments") && c->available() == 150,
      "a segment that begins in what was received: its beginning is cut off and counted, the rest "
      "taken - moved: "
        + text(moved));
}

// RFC 9293 section 3.10.7.4, the fifth check: "If the ACK acks something not yet sent (SEG.ACK > SND.NXT), then
// send an ACK, drop the segment, and return." RFC 5961 section 5.2 adds the other side - an acknowledgement more
// than a window behind SND.UNA - and says of both: "MUST be discarded and an ACK sent back".
//
// The check is what a sender who cannot see the connection does not pass: it has to guess SND.NXT as well as
// RCV.NXT. The challenge ACK went out - and then the data and the FIN of the very segment were processed as if
// nothing had been found. So the check protected nothing: a forged segment with any acknowledgement number put
// its payload into the stream, or closed it.
void testASegmentWithAnUnacceptableAckIsDroppedWithAllItCarries() {
    std::printf("an acknowledgement of data never sent (RFC 9293 3.10.7.4, RFC 5961 5.2)\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const data = bytes(100);
    auto const ours = c->sndNxt.value();

    auto before = board.counted();
    auto forged = segment(peerPort, listening, 1001, ours + 5000, dataFlags, 65535, data);
    deliver(board.stack(), forged);
    check(c->available() == 0 && asPeerCounts(c->rcvNxt) == 1001,
          "data behind an acknowledgement of what was never sent is not taken");
    board.expect(before,
                 {
                   {"tcp_bad_ack_dropped", 1},
                   { "tcp_challenge_acks", 1}
    },
                 "the segment is dropped, counted, and answered with a challenge ACK");

    auto fin
      = segment(peerPort, listening, 1001, ours + 5000, tcp_flag::ack | tcp_flag::fin, 65535);
    deliver(board.stack(), fin);
    check(c->state == TcpState::established && !c->peerClosed,
          "a FIN behind such an acknowledgement closes nothing");

    // More than the largest window behind SND.UNA.
    before     = board.counted();
    auto stale = segment(peerPort, listening, 1001, ours - 200'000, dataFlags, 65535, data);
    deliver(board.stack(), stale);
    check(c->available() == 0, "nor is data behind an acknowledgement from long ago");
    check(board.movedSince(before).contains("tcp_bad_ack_dropped"), "which is counted the same");

    auto good = segment(peerPort, listening, 1001, ours, dataFlags, 65535, data);
    deliver(board.stack(), good);
    check(c->available() == 100 && asPeerCounts(c->rcvNxt) == 1101,
          "the same data behind the right acknowledgement is taken");
}

// The other side of that check, and where its edge lies: RFC 9293 section 3.10.7.4 has an RFC 5961 stack accept an
// acknowledgement in "(SND.UNA - MAX.SND.WND) =< SEG.ACK =< SND.NXT", MAX.SND.WND being "the largest window that the
// local sender has ever received from its peer", and process the segment then. Bounded by the window the peer
// offers NOW, a peer that shut its window had every older acknowledgement refused - and with it the data of its own
// segments that the network delivered out of order. fuzz_tcp found it: 96 new octets dropped behind an
// acknowledgement 80 octets old, the window shut.
void testAnAcknowledgementWithinTheLargestWindowIsAcceptable() {
    std::printf(
      "an older acknowledgement after the peer shut its window (RFC 9293 3.10.7.4: MAX.SND.WND)\n");
    Board board;
    auto* c    = board.accepted();
    auto  ours = c->sndNxt.value();
    auto  sent = bytes(200);
    check(c->send(sent) == 200, "precondition: two hundred octets are queued");
    board.stack().tcp.service(FuzzClock::now());
    check(c->sndNxt.value() == ours + 200, "precondition: and sent");

    // All of it acknowledged, and the window shut: the peer's application stopped reading.
    auto shut = segment(peerPort, listening, 1001, ours + 200, tcp_flag::ack, 0);
    deliver(board.stack(), shut);
    check(c->sndUna.value() == ours + 200 && c->sndWnd == 0,
          "precondition: everything acknowledged, window 0");

    // A data segment the peer sent before that, when it had acknowledged half: late, out of order.
    auto const data   = bytes(100);
    auto const before = board.counted();
    auto       late   = segment(peerPort, listening, 1001, ours + 100, dataFlags, 65535, data);
    deliver(board.stack(), late);
    check(c->available() == 100 && asPeerCounts(c->rcvNxt) == 1101,
          "its data is taken: the acknowledgement lies within the largest window the peer offered");
    check(!board.movedSince(before).contains("tcp_bad_ack_dropped"),
          "and nothing is counted as a bad ACK");

    // More than that largest window behind is outside still.
    auto const held  = c->available();
    auto const more  = bytes(50, 101);
    auto const again = board.counted();
    auto       stale = segment(peerPort,
                               listening,
                               asPeerCounts(c->rcvNxt),
                               ours + 200 - 70'000,
                               dataFlags,
                               65535,
                               more);
    deliver(board.stack(), stale);
    check(c->available() == held && board.movedSince(again).contains("tcp_bad_ack_dropped"),
          "behind more than the largest window, the data is not taken");
}

void testFlagsNoStateAcceptsAreCounted() {
    std::printf("flags no state accepts\n");
    {
        Board      board;
        auto const sent   = board.link.transmitted;
        auto       before = board.counted();
        auto       probe  = segment(41000, listening, 500, 0, tcp_flag::syn | tcp_flag::fin, 4096);
        deliver(board.stack(), probe);
        board.expect(before,
                     {
                       {"tcp_bad_flags_dropped", 1}
        },
                     "SYN and FIN together to a listening port: dropped, counted");
        check(board.link.transmitted == sent && !NetFuzz::halfOpenAck(board.stack(), 41000),
              "not answered, and no handshake begun");

        before    = board.counted();
        auto none = segment(41001, listening, 500, 0, tcp_flag::fin | tcp_flag::psh, 4096);
        deliver(board.stack(), none);
        board.expect(before,
                     {
                       {"tcp_bad_flags_dropped", 1}
        },
                     "neither SYN, RST nor ACK to a listening port: dropped, counted");
    }
    {
        // A handshake waits for its third leg, and what comes has no ACK.
        Board board;
        auto  syn = segment(41002, listening, 700, 0, tcp_flag::syn, 4096);
        deliver(board.stack(), syn);
        check(NetFuzz::halfOpenAck(board.stack(), 41002).has_value(),
              "precondition: a handshake waits");
        auto const before = board.counted();
        auto       bare   = segment(41002, listening, 701, 0, tcp_flag::psh, 4096);
        deliver(board.stack(), bare);
        board.expect(before,
                     {
                       {"tcp_bad_flags_dropped", 1}
        },
                     "a segment without ACK for a handshake that waits for one: dropped, counted");
    }
    {
        // We opened; the answer has an acceptable ACK and no SYN.
        Board board;
        auto* c = board.stack().tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
        check(c != nullptr && c->state == TcpState::synSent, "precondition: our SYN is out");
        if(c == nullptr) { return; }
        auto before = board.counted();
        auto ack    = segment(9000, c->localPort, 300, c->sndNxt.value(), tcp_flag::ack, 4096);
        deliver(board.stack(), ack);
        board.expect(before,
                     {
                       {"tcp_bad_flags_dropped", 1}
        },
                     "an ACK without SYN in answer to our SYN: dropped, counted");
        before     = board.counted();
        auto wrong = segment(9000,
                             c->localPort,
                             300,
                             c->sndNxt.value() + 77,
                             tcp_flag::syn | tcp_flag::ack,
                             4096);
        // RFC 9293 section 3.10.7.3: "If SEG.ACK =< ISS or SEG.ACK > SND.NXT, send a reset ... <SEQ=SEG.ACK><CTL=RST>
        // and discard the segment" (test_tcp_active_open: testAnUnacceptableAckInSynSentIsAnsweredWithAReset).
        deliver(board.stack(), wrong);
        board.expect(before,
                     {
                       {"tcp_bad_ack_dropped", 1},
                       {    "tcp_resets_sent", 1}
        },
                     "a SYN-ACK that acknowledges another sequence number than our SYN's: dropped, "
                     "counted, answered with a reset");
        check(c->state == TcpState::synSent,
              "and the connection goes on waiting for the right one");
    }
    {
        // An established connection, and what comes has no ACK: RFC 9293 section 3.10.7.4, fifth, "if the ACK bit
        // is off, drop the segment and return" - before its text (seventh) and its FIN (eighth). Taken, a sender
        // who guessed RCV.NXT within a window and no acknowledgement at all - RFC 5961 section 5.2 asks one of a
        // segment that has it - put its octets into the stream or closed it. Linux drops it before
        // tcp_validate_incoming (tcp_rcv_established: "!th->ack && !th->rst && !th->syn").
        Board      board;
        auto*      c          = board.accepted();
        auto const data       = bytes(100);
        auto       before     = board.counted();
        auto       sentBefore = board.link.transmitted;
        auto       bare       = segment(peerPort, listening, 1001, 0, tcp_flag::psh, 65535, data);
        deliver(board.stack(), bare);
        auto fin = segment(peerPort, listening, 1001, 0, tcp_flag::fin, 65535);
        deliver(board.stack(), fin);
        board.expect(before,
                     {
                       {"tcp_bad_flags_dropped", 2}
        },
                     "data and a FIN at RCV.NXT without the ACK bit: dropped, counted as such");
        check(c->available() == 0 && !c->peerClosed && c->state == TcpState::established
                && asPeerCounts(c->rcvNxt) == 1001 && board.link.transmitted == sentBefore,
              "nothing of them taken, nothing answered, and the connection stands");
        auto real = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
        deliver(board.stack(), real);
        check(c->available() == 100, "the same octets with the ACK bit are taken");
    }
}

// A segment with its checksum, handed to the TCP engine between any two addresses - past the helper that knows only
// "the peer" and "us".
void handOver(Board&                  board,
              std::vector<std::byte>& seg,
              IpAddr const&           from,
              IpAddr const&           to) {
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    std::span<std::byte> const view{seg.data(), seg.size()};
    storeBigEndian<std::uint16_t>(
      seg,
      16,
      l4ChecksumIp(from, to, std::to_underlying(IpProto::tcp), std::span<std::byte const>{view}));
    board.stack().tcp.onSegment(L4In{from, to, std::to_underlying(IpProto::tcp), view},
                                FuzzClock::now());
}

// A SYN with its checksum, between any two addresses.
void deliverBetween(Board&        board,
                    IpAddr const& from,
                    IpAddr const& to) {
    auto syn = segment(peerPort, listening, 1000, 0, tcp_flag::syn, 4096);
    handOver(board, syn, from, to);
}

// The same SYN in a whole frame, through the IP layer of its family: Ethernet to our hardware address, then IPv4
// (RFC 791) or IPv6 (RFC 8200) around the segment.
[[nodiscard]] std::vector<std::byte> synFrame(Board&        board,
                                              IpAddr const& from,
                                              IpAddr const& to) {
    auto syn = segment(peerPort, listening, 1000, 0, tcp_flag::syn, 4096);
    storeBigEndian<std::uint16_t>(syn, 16, 0);
    storeBigEndian<std::uint16_t>(
      syn,
      16,
      l4ChecksumIp(from, to, std::to_underlying(IpProto::tcp), std::span<std::byte const>{syn}));
    std::size_t const      header = from.isV4() ? 20 : 40;
    std::vector<std::byte> frame(14 + header + syn.size());
    std::ranges::copy(board.stack().host.mac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    auto const ip = std::span<std::byte>{frame}.subspan(14);
    if(from.isV4()) {
        storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
        ip[0] = std::byte{0x45};
        storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(header + syn.size()));
        ip[8] = std::byte{64};
        ip[9] = static_cast<std::byte>(std::to_underlying(IpProto::tcp));
        std::ranges::copy(from.v4().octets, ip.begin() + 12);
        std::ranges::copy(to.v4().octets, ip.begin() + 16);
        storeBigEndian<std::uint16_t>(ip,
                                      10,
                                      ipChecksum(std::span<std::byte const>{ip}.first(header)));
    } else {
        storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
        ip[0] = std::byte{0x60};
        storeBigEndian<std::uint16_t>(ip, 4, static_cast<std::uint16_t>(syn.size()));
        ip[6] = static_cast<std::byte>(std::to_underlying(IpProto::tcp));
        ip[7] = std::byte{64};
        std::ranges::copy(from.v6().bytes, ip.begin() + 8);
        std::ranges::copy(to.v6().bytes, ip.begin() + 24);
    }
    std::ranges::copy(syn, ip.begin() + static_cast<std::ptrdiff_t>(header));
    return frame;
}

[[nodiscard]] bool anyHandshake(Board& board) {
    return std::ranges::any_of(board.stack().tcp.backlog.entries,
                               [](auto const& half) { return half.active; });
}

// RFC 1122 section 3.2.1.3 (a): 0.0.0.0 "MUST NOT be sent, except as a source address"; RFC 4291 section 2.5.2: "The
// unspecified address must not be used as the destination address of IPv6 packets". While the host has no address
// in the family - a lease run out, the link-local address under its test after a link change - `host.ip` or
// `v6LinkLocal` IS the unspecified address, and a SYN to it was taken as one to us: over IPv6 it took a handshake.
void testASynToTheUnspecifiedAddressIsDiscarded() {
    std::printf("a SYN to the unspecified address\n");
    IpAddr const nowhere = peerOverIpv6 ? IpAddr{Ipv6Address{}} : IpAddr{Ipv4Address{}};
    {
        Board board;
        auto  frame = synFrame(board, inFamily(peerIp), inFamily(ourIp));
        board.link.receive(std::span<std::byte>{frame});
        check(
          board.link.transmitted == 1 && anyHandshake(board),
          "control: a SYN to our address through the IP layer is answered, a handshake under way");
    }
    Board board;
    if(peerOverIpv6) {
        board.stack().host.v6LinkLocal = Ipv6Address{};
    } else {
        board.stack().host.ip = Ipv4Address{};
    }
    auto before = board.counted();
    auto frame  = synFrame(board, inFamily(peerIp), nowhere);
    board.link.receive(std::span<std::byte>{frame});
    board.expect(before,
                 {
                   {          "frames_received", 1},
                   {"frames_dropped_not_for_us", 1}
    },
                 "no address: a SYN to the unspecified address, through the IP layer: not for us");
    before = board.counted();
    deliverBetween(board, inFamily(peerIp), nowhere);
    board.expect(before,
                 {
                   {"frames_dropped_not_for_us", 1}
    },
                 "handed straight to TCP: not for us either");
    check(board.link.transmitted == 0 && !anyHandshake(board), "no answer, no handshake");
}

// Port 0 is reserved (RFC 6335 section 6): no listener, connection or handshake has it, and every answer to a segment
// from it - a SYN-ACK, a reset for no connection - went to port 0. Linux answers both (tcp_v4_rcv looks at no port
// before its socket lookup, tcp_v4_send_reset swaps them); this stack drops the segment unanswered and counts it
// (tcp_port_zero_dropped), whatever its flags, and opens no connection to port 0. A fuzz run found the SYN-ACK to
// port 0 by WireCheck (regressions/fuzz_frame/syn_from_port_0).
void testASegmentFromOrToPortZeroIsDropped() {
    std::printf("port 0\n");

    struct Case {
        char const*   what;
        std::uint16_t from;
        std::uint16_t to;
        std::uint8_t  flags;
    };

    for(Case const& one :
        {
          Case{    "a SYN from port 0 to a listener",        0, listening, tcp_flag::syn},
          Case{        "a SYN from a port to port 0", peerPort,         0, tcp_flag::syn},
          Case{"an ACK from port 0 to a closed port",        0,         9, tcp_flag::ack},
          Case{       "an ACK from a port to port 0", peerPort,         0, tcp_flag::ack},
          Case{                "a reset from port 0",        0, listening, tcp_flag::rst},
    })
    {
        Board      board;
        auto const before = board.counted();
        auto       stray  = segment(one.from, one.to, 1000, 0, one.flags, 4096);
        deliver(board.stack(), stray);
        board.expect(before,
                     {
                       {"tcp_port_zero_dropped", 1}
        },
                     std::string{one.what} + ": counted, nothing else");
        check(board.link.transmitted == 0 && !anyHandshake(board),
              std::string{one.what} + ": not answered, no handshake");
    }
    // And a connection on port 0 never was: its port takes segments from port 0 no longer.
    Board      board;
    auto const before = board.counted();
    auto*      c      = board.stack().tcp.connect(inFamily(peerIp), 0, FuzzClock::now());
    check(c == nullptr && board.link.transmitted == 0, "an open to port 0: refused, no SYN sent");
    board.expect(before, {}, "an open to port 0: nothing counted");
    // Control: a SYN from a port of the peer is answered (the cases above are not refused by something else).
    auto syn = segment(peerPort, listening, 1000, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    check(board.link.transmitted == 1 && anyHandshake(board),
          "control: a SYN from port 40000 is answered");
}

// Off the host's subnet: 192.0.2.200 under the /25 the reset tests give the host, an address of a prefix that is
// not the host's over IPv6.
[[nodiscard]] IpAddr farPeer() {
    return peerOverIpv6 ? IpAddr{Ipv6Address{"2001:db8::7"}} : IpAddr{Ipv4Address{"192.0.2.200"}};
}

// No gateway, no router: nothing reaches farPeer().
void cutRoute(Board& board) {
    auto& host  = board.stack().host;
    host.subnet = SubnetMask{Ipv4Address{"255.255.255.128"}};
    if(peerOverIpv6) {
        host.v6Router = Ipv6Address{};
    } else {
        host.gateway = Gateway{};
    }
}

// A gateway or a router, its hardware address known.
void giveRoute(Board& board) {
    auto&            stack = board.stack();
    MacAddress const mac{"02:00:00:00:00:aa"};
    if(peerOverIpv6) {
        stack.host.v6Router = Ipv6Address{"fe80::1"};
        stack.ndp.insert(stack.host.v6Router, mac, FuzzClock::now());
    } else {
        stack.host.gateway = Gateway{Ipv4Address{"192.0.2.1"}};
        stack.arp.insert(stack.host.gateway, mac, FuzzClock::now());
    }
}

// A reset spends a token of its budget (tcpResetRate) and counts itself sent - and was refused after that, with no
// route to the peer: N segments drew no reset and took the budget of N, and the next peer, one there is a route
// to, got none. The layer is asked first now (Tcp::resetBudgeted, sendRawRst): a refusal is counted once, as the
// layer's.
void testAResetThatCannotLeaveCostsNothing() {
    std::printf("a reset that cannot leave\n");
    constexpr std::uint32_t budget = FuzzTraits::tcpResetRate.count;
    {
        Board board;
        board.tick(2s);   // a full budget
        cutRoute(board);
        auto              before = board.counted();
        std::size_t const sent   = board.link.transmitted;
        for(std::uint32_t i = 0; i < budget; ++i) {
            auto stray
              = segment(static_cast<std::uint16_t>(43000 + i), 9, 100, 200, tcp_flag::ack, 4096);
            handOver(board, stray, farPeer(), inFamily(ourIp));
        }
        board.expect(before,
                     {
                       {"tcp_dropped_no_connection", budget},
                       {              "ip_no_route", budget}
        },
                     "a closed port, a budget of segments from a peer with no route to it: no "
                     "reset, no token");
        check(board.link.transmitted == sent, "and nothing sent");
        before     = board.counted();
        auto stray = segment(42000, 9, 100, 200, tcp_flag::ack, 4096);
        deliver(board.stack(), stray);
        board.expect(before,
                     {
                       {"tcp_dropped_no_connection", 1},
                       {          "tcp_resets_sent", 1}
        },
                     "the next from a peer there is a route to: answered, the budget whole");
    }
    {
        Board board;
        board.tick(2s);
        cutRoute(board);
        giveRoute(board);
        auto* c = board.stack().tcp.connect(farPeer(), 9000, FuzzClock::now());
        if(c == nullptr) {
            check(false, "precondition: our SYN is out");
            return;
        }
        cutRoute(board);
        auto const badAck = [&] {
            auto seg = segment(9000, c->localPort, 5000, c->iss.value(), tcp_flag::ack, 4096);
            handOver(board, seg, farPeer(), c->localIp());
        };
        auto before = board.counted();
        for(std::uint32_t i = 0; i < budget; ++i) { badAck(); }
        board.expect(
          before,
          {
            {"tcp_bad_ack_dropped", budget},
            {        "ip_no_route", budget}
        },
          "SYN-SENT, a budget of unacceptable ACKs with the route gone: no reset, no token");
        giveRoute(board);
        before = board.counted();
        badAck();
        board.expect(before,
                     {
                       {"tcp_bad_ack_dropped", 1},
                       {    "tcp_resets_sent", 1}
        },
                     "the route back: the next is answered with a reset, the budget whole");
    }
    {
        Board board;
        cutRoute(board);
        giveRoute(board);
        deliverBetween(board, farPeer(), inFamily(ourIp));
        auto const* half
          = board.stack().tcp.backlog.find(inFamily(ourIp), listening, farPeer(), peerPort);
        if(half == nullptr) {
            check(false, "precondition: a handshake waits");
            return;
        }
        cutRoute(board);
        auto const before = board.counted();
        auto       third
          = segment(peerPort, listening, 1001, (half->iss + 2U).value(), tcp_flag::ack, 4096);
        handOver(board, third, farPeer(), inFamily(ourIp));
        board.expect(
          before,
          {
            {"ip_no_route", 1}
        },
          "a handshake's third step acknowledging what was never sent, the route gone: refused "
          "once, no reset counted");
    }
}

// RFC 9293 section 3.9.2.3: a TCP "MUST silently discard an incoming SYN segment that is addressed to a broadcast
// or multicast address" (MUST-57), and "An incoming SYN with an invalid source address MUST be ignored either by
// TCP or by the IP layer" (MUST-63). One broadcast SYN otherwise costs every station of the link a handshake and
// draws a SYN-ACK from each.
void testASynThatIsNotBetweenTwoHostsIsDiscarded() {
    std::printf("a SYN that is not between two hosts\n");
    Board        board;
    IpAddr const peer4{peerIp};
    IpAddr const ours4{board.stack().host.ip};
    IpAddr const peer6{Ipv6Address{"fe80::2"}};
    IpAddr const ours6{board.stack().host.v6LinkLocal};

    auto before = board.counted();
    deliverBetween(board, peer4, ours4);
    check(board.link.transmitted == 1
            && findHalfOpen(board.stack(), peerPort, listening) != nullptr,
          "control: a SYN from a host to this one is answered, and a handshake is under way");

    struct Case {
        IpAddr      from;
        IpAddr      to;
        char const* counter;
        char const* what;
    };

    Case const cases[]{
      {peer4,
       IpAddr{Ipv4Address{"255.255.255.255"}},
       "frames_dropped_not_for_us",  "to the limited broadcast address"                                         },
      {peer4,
       IpAddr{Ipv4Address{"192.0.2.255"}},
       "frames_dropped_not_for_us", "to the subnet's broadcast address"                                         },
      {peer4, IpAddr{Ipv4Address{"224.0.0.1"}}, "frames_dropped_not_for_us",                        "to a group"},
      {peer6,   IpAddr{Ipv6Address{"ff02::1"}}, "frames_dropped_not_for_us",                  "to an IPv6 group"},
    };
    for(auto const& one : cases) {
        Board fresh;
        before = fresh.counted();
        deliverBetween(fresh, one.from, one.to);
        check(fresh.link.transmitted == 0
                && findHalfOpen(fresh.stack(), peerPort, listening) == nullptr,
              std::string{"a SYN "} + one.what + ": no answer, no handshake");
        fresh.expect(before,
                     {
                       {one.counter, 1}
        },
                     std::string{"and counted as that, once"});
    }
    // MUST-63 by the IP layer: from the unspecified address only to the limited broadcast or a group (IPv4,
    // Linux's ip_route_input_slow) or to a group (IPv6) - TCP takes neither (above), and a SYN to our address from
    // there never reaches it.
    for(auto const& [from, to, what] :
        {
          std::tuple{IpAddr{Ipv4Address{}}, ours4,      "from the unspecified address"},
          std::tuple{IpAddr{Ipv6Address{}}, ours6, "from the unspecified IPv6 address"}
    })
    {
        Board fresh;
        before     = fresh.counted();
        auto frame = synFrame(fresh, from, to);
        fresh.link.receive(std::span<std::byte>{frame});
        check(fresh.link.transmitted == 0
                && findHalfOpen(fresh.stack(), peerPort, listening) == nullptr,
              std::string{"a SYN "} + what + ": no answer, no handshake");
        fresh.expect(before,
                     {
                       {       "frames_received", 1},
                       {"frames_dropped_martian", 1}
        },
                     std::string{"and dropped by the IP layer as a martian, once"});
    }
}

void testASegmentForNoConnectionIsCounted() {
    std::printf("no connection, no handshake, no listener\n");
    {
        Board board;
        auto  before = board.counted();
        auto  stray  = segment(42000, 9, 100, 200, tcp_flag::ack, 4096);
        deliver(board.stack(), stray);
        board.expect(before,
                     {
                       {"tcp_dropped_no_connection", 1},
                       {          "tcp_resets_sent", 1}
        },
                     "an ACK to a port nothing listens on: counted, and answered with a reset");
        before     = board.counted();
        auto reset = segment(42000, 9, 100, 0, tcp_flag::rst, 0);
        deliver(board.stack(), reset);
        board.expect(before,
                     {
                       {"tcp_dropped_no_connection", 1}
        },
                     "a reset to such a port: counted, and not answered");
    }
    {
        // More of them in one instant than the budget of resets holds.
        Board                   board;
        constexpr std::uint32_t budget = FuzzTraits::tcpResetRate.count;
        board.tick(2s);   // a full budget
        auto const before = board.counted();
        for(std::uint32_t i = 0; i < budget + 7; ++i) {
            auto stray
              = segment(static_cast<std::uint16_t>(43000 + i), 9, 100, 200, tcp_flag::ack, 4096);
            deliver(board.stack(), stray);
        }
        board.expect(before,
                     {
                       {"tcp_dropped_no_connection", budget + 7},
                       {          "tcp_resets_sent",     budget},
                       {  "tcp_resets_rate_limited",          7}
        },
                     "seven more than the budget at once: seven resets not sent, and counted so");
    }
}

void testAResetThatIsNotObeyedIsCounted() {
    std::printf("resets that are ignored, and challenges that are not sent\n");
    {
        Board board;
        auto* c      = board.accepted();
        auto  before = board.counted();
        auto  far    = segment(peerPort, listening, 201'001, 0, tcp_flag::rst, 0);
        deliver(board.stack(), far);
        board.expect(before,
                     {
                       {"tcp_rst_ignored", 1}
        },
                     "a reset outside the window: ignored, counted");
        check(c->state == TcpState::established, "and the connection stands");

        // In the window and not at RCV.NXT: challenged - once each tcpOutOfWindowAckInterval (500 ms, Linux's
        // tcp_invalid_ratelimit) for this connection (RFC 5961 section 7).
        board.tick(2s);
        before               = board.counted();
        auto const resetNear = [&] {
            auto near = segment(peerPort, listening, 1011, 0, tcp_flag::rst, 0);
            deliver(board.stack(), near);
        };
        for(int i = 0; i < 4; ++i) { resetNear(); }
        board.expect(
          before,
          {
            {        "tcp_challenge_acks", 1},
            {"tcp_challenge_acks_skipped", 3}
        },
          "four in-window resets in one instant: the first challenged, three not answered, "
          "counted");
        board.tick(499ms);
        before = board.counted();
        resetNear();
        board.expect(before,
                     {
                       {"tcp_challenge_acks_skipped", 1}
        },
                     "one 499 ms after the challenge: not answered");
        board.tick(1ms);
        before = board.counted();
        resetNear();
        board.expect(before,
                     {
                       {"tcp_challenge_acks", 1}
        },
                     "one 500 ms after it: challenged again");
    }
    {
        Board board;
        auto* c = board.stack().tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
        if(c == nullptr) {
            check(false, "precondition: our SYN is out");
            return;
        }
        auto const before = board.counted();
        auto       blind  = segment(9000, c->localPort, 0, 0, tcp_flag::rst, 0);
        deliver(board.stack(), blind);
        board.expect(before,
                     {
                       {"tcp_rst_ignored", 1}
        },
                     "a reset that does not acknowledge our SYN: ignored, counted");
        check(c->state == TcpState::synSent, "and the open goes on");
    }
    {
        Board board;
        auto  syn = segment(41010, listening, 700, 0, tcp_flag::syn, 4096);
        deliver(board.stack(), syn);
        auto const before = board.counted();
        auto       far    = segment(41010, listening, 300'000, 0, tcp_flag::rst, 0);
        deliver(board.stack(), far);
        board.expect(before,
                     {
                       {"tcp_rst_ignored", 1}
        },
                     "a reset outside the window of a handshake that waits: ignored, counted");
        check(NetFuzz::halfOpenAck(board.stack(), 41010).has_value(), "and the handshake waits on");
    }
}

void testAHandshakeNobodyCompletesIsCounted() {
    std::printf("a handshake given up\n");
    Board board;
    auto  syn = segment(41020, listening, 700, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    auto const before = board.counted();
    for(int i = 0; i < 4000 && NetFuzz::halfOpenAck(board.stack(), 41020); ++i) {
        board.tick(100ms);
    }
    auto const moved = board.movedSince(before);
    check(
      !NetFuzz::halfOpenAck(board.stack(), 41020) && moved.contains("tcp_half_open_timeouts")
        && moved.at("tcp_half_open_timeouts") == 1 && moved.contains("tcp_resets_sent")
        && moved.at("tcp_resets_sent") == 1,
      "the SYN-ACK is never acknowledged: the handshake is given up, once, with a reset - moved: "
        + text(moved));
    auto const last = lastTcpSegment(board.link.lastFrame);
    check(last && (last->flags & tcp_flag::rst) != 0 && last->dport == 41020
            && !moved.contains("neighbor_unreachable"),
          "and the reset reaches the peer, which is still there");
}

void testAPathMtuReportThatChangesNothingIsCounted() {
    std::printf("a path-MTU report that changes nothing\n");
    Board      board;
    auto*      c      = board.accepted();
    auto const before = board.counted();
    // Nothing is in flight: no sequence number can be one of a segment the report quotes. Refused, the report
    // teaches the IP layer nothing either (Icmp.hpp, onPathMtuReport: it learns only what TCP takes).
    check(!board.stack()
             .tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 600, 40, c->sndNxt + 500U),
          "a report quoting past SND.NXT is refused");
    board.expect(before,
                 {
                   {"tcp_path_mtu_ignored", 1}
    },
                 "a report that quotes a sequence number of nothing in flight: ignored, counted");
    // RFC 5927 section 4.1: SND.UNA =< SEG.SEQ < SND.NXT - SND.NXT itself names no segment sent.
    auto atNext = board.counted();
    check(!board.stack().tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 600, 40, c->sndNxt),
          "a report quoting SND.NXT itself is refused");
    board.expect(atNext,
                 {
                   {"tcp_path_mtu_ignored", 1}
    },
                 "and counted");
    // The same with data in flight, so that a report can quote a segment of ours. The numbers below are IPv4's
    // (IPv6 holds a report at 1280 octets, and its own test is test_icmpv6).
    if(peerOverIpv6) { return; }
    auto const data = bytes(600);
    (void)c->send(std::span<std::byte const>{data});
    board.stack().tcp.service(FuzzClock::now());
    auto counted = board.counted();
    check(board.stack().tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 9000, 40, c->sndUna),
          "a report quoting the segment in flight is taken, even one that asks nothing of it");
    board.expect(counted,
                 {
                   {"tcp_path_mtu_ignored", 1}
    },
                 "a report of a path wider than the segments we send: ignored, counted");
    counted = board.counted();
    check(board.stack().tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 600, 2000, c->sndUna),
          "taken: the IP layer clamps the MTU to its own floor");
    board.expect(counted,
                 {
                   {"tcp_path_mtu_ignored", 1}
    },
                 "a report whose MTU does not even hold the headers: ignored, counted");
    // One that is taken, down to the floor - and then the same floor again.
    check(board.stack().tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 100, 40, c->sndUna),
          "a report below the floor is taken");
    board.stack().tcp.service(FuzzClock::now());   // what was taken back goes out again
    check(seqGt(c->sndNxt, c->sndUna),
          "precondition: after a report that was taken, data is in flight again");
    counted = board.counted();
    check(board.stack().tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 120, 40, c->sndUna),
          "the floor again: taken, though it changes nothing here");
    board.expect(
      counted,
      {
        {"tcp_path_mtu_ignored", 1}
    },
      "a report that would go below the floor a second time: nothing new, ignored, counted");
}

void testAFinAheadAndDataAfterTheEndAreCounted() {
    std::printf("the end of the stream\n");
    {
        Board board;
        auto* c      = board.accepted();
        auto  before = board.counted();
        // The FIN is where a hundred octets we never saw would end.
        auto early = segment(peerPort,
                             listening,
                             1101,
                             c->sndNxt.value(),
                             tcp_flag::ack | tcp_flag::fin,
                             65535);
        deliver(board.stack(), early);
        board.expect(before,
                     {
                       {"tcp_rx_fin_out_of_order", 1}
        },
                     "a FIN ahead of data that is missing: not taken, counted");
        check(c->state == TcpState::established && !c->peerClosed,
              "and the stream is not at its end");
    }
    {
        Board      board;
        auto*      c    = board.accepted();
        auto const data = bytes(100);
        auto first = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
        deliver(board.stack(), first);
        auto fin = segment(peerPort,
                           listening,
                           1101,
                           c->sndNxt.value(),
                           tcp_flag::ack | tcp_flag::fin,
                           65535);
        deliver(board.stack(), fin);
        check(c->peerClosed, "precondition: the peer's FIN is in");

        auto before = board.counted();
        auto more   = segment(peerPort, listening, 1102, c->sndNxt.value(), dataFlags, 65535, data);
        deliver(board.stack(), more);
        board.expect(before,
                     {
                       {"tcp_rx_after_fin", 1}
        },
                     "data behind the peer's FIN: not taken, counted");
        before     = board.counted();
        auto again = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
        deliver(board.stack(), again);
        board.expect(before,
                     {
                       {"tcp_rx_duplicate_segments", 1}
        },
                     "data from before it, again: a duplicate like any other");
    }
}

// Data the peer sent past the end of its own stream, parked out of order before the FIN came: a peer that
// contradicts itself, but what the stack makes of it is its own. The FIN at RCV.NXT was taken - the stream ends
// there - and then the parked octet one past the FIN's sequence number went into the receive queue behind the data
// before it, as if it had been sent where the FIN was: the application read an octet out of place, and RCV.NXT
// acknowledged a number past the end. fuzz_tcp found it. Linux drops what is parked once the FIN is in (tcp_fin:
// "we have something out-of-order _after_ FIN ... drop them"), and so does this stack now, counting it.
void testDataParkedBehindTheFinIsNotDelivered() {
    std::printf("data parked past the end of the stream\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const data = bytes(100);
    auto first      = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
    deliver(board.stack(), first);
    auto const late = bytes(1, 0xee);
    auto beyond     = segment(peerPort, listening, 1102, c->sndNxt.value(), dataFlags, 65535, late);
    deliver(board.stack(), beyond);
    check(c->available() == 100 && asPeerCounts(c->rcvNxt) == 1101,
          "precondition: one octet parked at 1102");

    auto const before = board.counted();
    auto       fin
      = segment(peerPort, listening, 1101, c->sndNxt.value(), tcp_flag::ack | tcp_flag::fin, 65535);
    deliver(board.stack(), fin);
    board.stack().tcp.service(FuzzClock::now());
    check(c->peerClosed && asPeerCounts(c->rcvNxt) == 1102,
          "the FIN at 1101 is the end of the stream");
    check(c->available() == 100, "and nothing parked behind it reaches the application");
    check(board.movedSince(before).contains("tcp_rx_after_fin"),
          "what was parked behind it is counted as such");
    check(moved(board, before, "tcp_rx_after_fin") == 1, "once: one block was parked");
}

// A second FIN, one past the first: the peer ends a stream that has ended. RFC 9293 section 3.10.7.4 has CLOSE-WAIT,
// CLOSING, LAST-ACK and TIME-WAIT "remain" on a FIN, and its seventh step ignores the text of a segment there; Linux
// takes nothing at or past RCV.NXT in those states. This stack took every such FIN as the end of the stream again
// and moved RCV.NXT over it - acknowledging, FIN by FIN, sequence numbers the peer's stream does not have. fuzz_tcp
// found it from the receive queue: RCV.NXT less what the queue held was no longer where the data began.
void testASecondFinIsNotTaken() {
    std::printf("a second FIN past the first\n");
    Board board;
    auto* c = board.accepted();
    auto  fin
      = segment(peerPort, listening, 1001, c->sndNxt.value(), tcp_flag::ack | tcp_flag::fin, 65535);
    deliver(board.stack(), fin);
    check(c->peerClosed && asPeerCounts(c->rcvNxt) == 1002, "precondition: the FIN at 1001 is in");

    auto const before = board.counted();
    auto       second
      = segment(peerPort, listening, 1002, c->sndNxt.value(), tcp_flag::ack | tcp_flag::fin, 65535);
    deliver(board.stack(), second);
    check(asPeerCounts(c->rcvNxt) == 1002 && c->state == TcpState::closeWait,
          "a FIN at 1002 moves RCV.NXT no further, and the state stays");
    check(board.movedSince(before).contains("tcp_rx_after_fin"),
          "and it is counted as behind the peer's FIN");
    check(moved(board, before, "tcp_rx_after_fin") == 1, "once");

    // With data past the end as well: one segment, counted once.
    auto const again = board.counted();
    auto const tail  = bytes(10);
    auto       third = segment(peerPort,
                               listening,
                               1002,
                               c->sndNxt.value(),
                               tcp_flag::ack | tcp_flag::fin | tcp_flag::psh,
                               65535,
                               tail);
    deliver(board.stack(), third);
    check(asPeerCounts(c->rcvNxt) == 1002 && moved(board, again, "tcp_rx_after_fin") == 1,
          "data and a FIN past the end: not taken, one segment counted once");
}

// The acknowledgement of our FIN in LAST-ACK, in a segment that also repeats what the peer sent: "If our FIN is now
// acknowledged, delete the TCB, enter the CLOSED state, and return" (RFC 9293 section 3.10.7.4, fifth). Nothing of it is
// read any further, and a connection that is gone answers nothing: the peer heard our acknowledgement of its FIN with
// our own. The repeat was answered from the closed slot, and the frame could take the place of the connection's last
// acknowledgement in the staging ring (fuzz_tcp_staging).
void testTheAcknowledgementOfOurFinInLastAckEndsTheSegment() {
    std::printf("the acknowledgement of our FIN in LAST-ACK, with a repeat\n");
    for(bool const withFin : {false, true}) {
        Board      board;
        auto*      c    = board.accepted();
        auto const data = bytes(100);
        auto       last = segment(peerPort,
                                  listening,
                                  1001,
                                  c->sndNxt.value(),
                                  tcp_flag::ack | tcp_flag::fin | tcp_flag::psh,
                                  65535,
                                  data);
        deliver(board.stack(), last);
        c->close();
        board.tick(600ms);
        check(c->state == TcpState::lastAck && asPeerCounts(c->rcvNxt) == 1102,
              "precondition: both FINs are out, and ours is not acknowledged");

        auto const before     = board.counted();
        auto const sentBefore = board.link.transmitted;
        auto       repeat     = segment(peerPort,
                                        listening,
                                        withFin ? 1001 : 1002,
                                        c->sndNxt.value(),
                                        withFin ? dataFlags | tcp_flag::fin : dataFlags,
                                        65535,
                                        data);
        deliver(board.stack(), repeat);
        std::string const what{withFin ? "its data and FIN again" : "its data again"};
        check(c->state == TcpState::closed && c->reason() == TcpCloseReason::peerFin,
              what + ": the connection is over");
        check(board.link.transmitted == sentBefore, what + ": nothing is sent for it any more");
        check(moved(board, before, "tcp_rx_duplicate_segments") == 0,
              what + ": nothing of the segment is read behind its acknowledgement");
    }
}

// The other way round: the data again, now with the FIN behind it. The FIN is at RCV.NXT, so the segment is
// acceptable (RFC 9293 section 3.10.7.4, table 6: its last sequence number is in the window); the octets before it
// are a duplicate, and the FIN ends the stream.
void testOldDataWithAFinInSequenceIsADuplicateAndTheEnd() {
    std::printf("the data once more, and the FIN with it\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const data = bytes(100);
    auto first      = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
    deliver(board.stack(), first);
    auto const before = board.counted();
    auto       again  = segment(peerPort,
                                listening,
                                1001,
                                c->sndNxt.value(),
                                tcp_flag::ack | tcp_flag::fin | tcp_flag::psh,
                                65535,
                                data);
    deliver(board.stack(), again);
    check(c->peerClosed && asPeerCounts(c->rcvNxt) == 1102 && c->available() == 100,
          "the FIN is taken, and nothing of the data twice");
    board.expect(before,
                 {
                   {"tcp_rx_duplicate_segments", 1}
    },
                 "its data counted as a duplicate, and nothing else");
}

// The first FIN once more: the peer did not hear our acknowledgement of it. That is a duplicate (RFC 9293 section
// 3.10.7.4: not acceptable, acknowledged), and no FIN past the end of the stream - counted as one, every
// retransmitted FIN on a lossy link read on a board as a peer sending after its FIN.
void testARepeatedFinIsADuplicateNotAFinPastTheEnd() {
    std::printf("the peer's FIN once more\n");
    for(bool const withData : {false, true}) {
        Board      board;
        auto*      c    = board.accepted();
        auto const data = bytes(100);
        auto       last = segment(peerPort,
                                  listening,
                                  1001,
                                  c->sndNxt.value(),
                                  tcp_flag::ack | tcp_flag::fin | tcp_flag::psh,
                                  65535,
                                  data);
        deliver(board.stack(), last);
        check(c->peerClosed && asPeerCounts(c->rcvNxt) == 1102,
              "precondition: a hundred octets and the FIN are in");

        board.tick(600ms);   // the acknowledgement of the FIN is out
        auto const before     = board.counted();
        auto const sentBefore = board.link.transmitted;
        auto       repeat     = withData ? last
                                         : segment(peerPort,
                                                   listening,
                                                   1101,
                                                   c->sndNxt.value(),
                                                   tcp_flag::ack | tcp_flag::fin,
                                                   65535);
        deliver(board.stack(), repeat);
        check(asPeerCounts(c->rcvNxt) == 1102 && c->available() == 100,
              "the repeat changes nothing");
        check(oneAcknowledgement(board, sentBefore, c),
              std::string{withData ? "with its data" : "alone"}
                + ": answered at once with one ACK");
        check(moved(board, before, "tcp_rx_after_fin") == 0,
              std::string{withData ? "with its data" : "alone"}
                + ": not counted as behind the end of the stream");
        check(moved(board, before, "tcp_rx_duplicate_segments") == (withData ? 1U : 0U),
              "its data, if any, is a duplicate");
        check(moved(board, before, "tcp_rx_empty_out_of_window") == (withData ? 0U : 1U),
              "alone, it is counted as the empty segment outside the window table 6 makes it");
    }
}

// A FIN on the last octet received, before any FIN of the peer's was taken: the stream has data there, so it ends
// nothing - a FIN out of sequence. It ends at RCV.NXT, so the first step takes it (Tcp::acceptability, Linux's left
// edge) and its acknowledgement is used; the FIN is not. BSD's tcp_do_segment drops such a FIN with TF_ACKNOW ("the FIN
// must be a duplicate or out of sequence"), Linux's tcp_data_queue acknowledges it at once as a retransmit: answered
// at once here too, and counted as the empty segment outside the window table 6 makes it.
void testAFinOnTheLastOctetReceivedEndsNothing() {
    std::printf("a FIN on the last octet received\n");
    for(bool const withData : {false, true}) {
        Board      board;
        auto*      c    = board.accepted();
        auto const data = bytes(100);
        auto in = segment(peerPort, listening, 1001, c->sndNxt.value(), dataFlags, 65535, data);
        deliver(board.stack(), in);
        board.tick(600ms);   // its acknowledgement is out
        auto const before     = board.counted();
        auto const sentBefore = board.link.transmitted;
        auto const tail       = std::span<std::byte const>{data}.subspan(50);
        auto       fin        = withData ? segment(peerPort,
                                                   listening,
                                                   1051,
                                                   c->sndNxt.value(),
                                                   tcp_flag::ack | tcp_flag::fin | tcp_flag::psh,
                                                   65535,
                                                   tail.first(49))
                                         : segment(peerPort,
                                                   listening,
                                                   1100,
                                                   c->sndNxt.value(),
                                                   tcp_flag::ack | tcp_flag::fin,
                                                   65535);
        deliver(board.stack(), fin);
        std::string const what{withData ? "with data before it" : "alone"};
        check(!c->peerClosed && c->state == TcpState::established && asPeerCounts(c->rcvNxt) == 1101
                && c->available() == 100,
              what + ": the stream has not ended, and nothing of the data twice");
        check(oneAcknowledgement(board, sentBefore, c), what + ": answered at once with one ACK");
        check(moved(board, before, "tcp_rx_empty_out_of_window") == (withData ? 0U : 1U)
                && moved(board, before, "tcp_rx_duplicate_segments") == (withData ? 1U : 0U),
              what
                + ": counted as the empty segment outside the window, or its data as a duplicate");
    }
}

// After the peer's FIN, data repeated up to RCV.NXT: it ends there, so the first step takes it for its acknowledgement
// (Tcp::acceptability, Linux's left edge); its data is not taken - the stream has ended - and it is answered at once,
// as a repeat before the FIN is. Linux's tcp_data_queue acknowledges such a retransmit at once in CLOSE-WAIT too, BSD's
// tcp_do_segment trims it with TF_ACKNOW. Table 6 had refused it, and answered; let through and not answered, the
// peer heard nothing until it sent something else.
void testARepeatUpToRcvNxtAfterTheFinIsAnswered() {
    std::printf("data repeated up to RCV.NXT after the peer's FIN\n");
    Board      board;
    auto*      c    = board.accepted();
    auto const data = bytes(100);
    auto       last = segment(peerPort,
                              listening,
                              1001,
                              c->sndNxt.value(),
                              tcp_flag::ack | tcp_flag::fin | tcp_flag::psh,
                              65535,
                              data);
    deliver(board.stack(), last);
    check(c->peerClosed && asPeerCounts(c->rcvNxt) == 1102,
          "precondition: a hundred octets and the FIN are in");
    board.tick(600ms);   // the acknowledgement of the FIN is out
    auto const before     = board.counted();
    auto const sentBefore = board.link.transmitted;
    auto       repeat     = segment(peerPort,
                                    listening,
                                    1092,
                                    c->sndNxt.value(),
                                    tcp_flag::ack,
                                    65535,
                                    std::span<std::byte const>{data}.subspan(90));
    deliver(board.stack(), repeat);
    check(c->state == TcpState::closeWait && asPeerCounts(c->rcvNxt) == 1102
            && c->available() == 100,
          "nothing of it is taken");
    check(oneAcknowledgement(board, sentBefore, c), "answered at once with one ACK");
    check(moved(board, before, "tcp_rx_duplicate_segments") == 1
            && moved(board, before, "tcp_rx_after_fin") == 0,
          "counted as a duplicate");
}

// The FIN rides on the segment that fills the hole, and the peer had sent data at and past the FIN's number before
// (a peer that contradicts itself, as in testDataParkedBehindTheFinIsNotDelivered). The segment's own FIN ends the
// stream where it says; what is parked lies past it. Linux's tcp_data_queue takes the FIN (tcp_fin, which purges the
// out-of-order queue) before it looks at that queue (tcp_ofo_queue). Drained first, the parked octets went into the
// receive queue in the FIN's place, RCV.NXT moved past it, and the FIN was lost uncounted: the application never saw
// the end of the stream.
void testTheFinOfTheSegmentThatFillsTheHoleComesFirst() {
    std::printf("a FIN on the segment that fills the hole\n");

    struct Parked {
        std::uint32_t from;
        std::uint32_t to;   // one past its last octet
        std::uint32_t pastTheEnd;
    };

    // At the FIN's number (one octet, and more), across it, and wholly inside the segment's data (a copy of it,
    // past nothing).
    constexpr std::array cases{
      Parked{.from = 1101, .to = 1102, .pastTheEnd = 1},
      Parked{.from = 1101, .to = 1151, .pastTheEnd = 1},
      Parked{.from = 1050, .to = 1151, .pastTheEnd = 1},
      Parked{.from = 1040, .to = 1090, .pastTheEnd = 0}
    };
    for(auto const parked : cases) {
        Board      board;
        auto*      c      = board.accepted();
        auto const beyond = bytes(parked.to - parked.from, 0x80);
        auto       ahead
          = segment(peerPort, listening, parked.from, c->sndNxt.value(), dataFlags, 65535, beyond);
        deliver(board.stack(), ahead);
        check(c->available() == 0 && asPeerCounts(c->rcvNxt) == 1001,
              "precondition: octets from " + std::to_string(parked.from) + " to "
                + std::to_string(parked.to) + " are parked");

        auto const before = board.counted();
        auto const data   = bytes(100);
        auto       last   = segment(peerPort,
                                    listening,
                                    1001,
                                    c->sndNxt.value(),
                                    tcp_flag::ack | tcp_flag::fin | tcp_flag::psh,
                                    65535,
                                    data);
        deliver(board.stack(), last);
        board.stack().tcp.service(FuzzClock::now());
        check(c->peerClosed && asPeerCounts(c->rcvNxt) == 1102,
              "the FIN at 1101 is the end of the stream");
        check(c->available() == 100,
              "and the application has the hundred octets before it, no more");
        check(moved(board, before, "tcp_rx_after_fin") == parked.pastTheEnd,
              "what was parked is given up, counted once if it lay past the FIN");
    }
}

// ----- a segment that waits for the neighbour ------------------------------------------------------------------

// The neighbour's hardware address gone (an expired entry, a link that came back) and the next one not known yet.
template<typename Stack>
void forgetTheNeighbour(Stack& stack) {
    if(peerOverIpv6) {
        stack.ndp.clear();
    } else {
        stack.arp.clear();
    }
}

template<typename Stack>
void theNeighbourAnswers(Stack& stack) {
    if(peerOverIpv6) {
        stack.ndp.learn(inFamily(peerIp).v6(), peerMac, FuzzClock::now());
    } else {
        stack.arp.learn(peerIp, peerMac, FuzzClock::now());
    }
}

// How many frames wait in the neighbour cache for the peer.
template<typename Stack>
std::size_t parkedForThePeer(Stack const& stack) {
    std::size_t n     = 0;
    auto const  count = [&](auto const& cache, auto const& address) {
        for(auto const& parked : cache.pending) {
            if(parked.used && parked.nexthop == address) { ++n; }
        }
    };
    if(peerOverIpv6) {
        count(stack.ndp, inFamily(peerIp).v6());
    } else {
        count(stack.arp, peerIp);
    }
    return n;
}

// The data segments among the frames kept, by sequence number as the stack counts.
std::vector<std::uint32_t> dataSequenceNumbers(NetFuzz::NullLink const& link) {
    std::vector<std::uint32_t> out;
    for(auto const& frame : link.frames) {
        if(auto const seg = lastTcpSegment(frame); seg && seg->payloadSize != 0) {
            out.push_back(seg->seq);
        }
    }
    return out;
}

// A segment that waits for the neighbour's address is sent (Dispatch::parked): it leaves with the answer, and the
// retransmission timer covers it should it be dropped there. It used to be refused - tcp_send_backpressure and
// tcp_segments_refused on every pass, the same segment built again and parked beside its copies, all of them let go
// at once by the answer (and the oldest dropped from a full parking area). And one parked ends the pass: every
// segment more would wait beside it, and a full parking area gives up the one that waited longest.
void testASegmentThatWaitsForTheNeighbourIsSentOnce() {
    std::printf("segments that wait for the neighbour\n");
    // A peer whose segments take 300 octets: 900 to send (of a send queue of 1024) are three full ones, none for
    // Nagle to hold back.
    auto const open = [](Board& board) {
        auto const options = mssOption(300);
        auto       syn     = segmentWithOptions(peerPort,
                                                listening,
                                                1000,
                                                0,
                                                tcp_flag::syn,
                                                65535,
                                                std::span<std::byte const>{options});
        deliver(board.stack(), syn);
        auto const* half = findHalfOpen(board.stack(), peerPort, listening);
        if(half == nullptr) {
            return static_cast<decltype(findConn(board.stack(), 0, 0))>(nullptr);
        }
        auto ack
          = segment(peerPort, listening, 1001, (half->iss + 1U).value(), tcp_flag::ack, 65535);
        deliver(board.stack(), ack);
        return findConn(board.stack(), peerPort, listening);
    };
    {
        Board board;
        auto* c = open(board);
        if(c == nullptr || c->mss != 300) {
            check(false, "precondition: a connection whose segments take 300 octets");
            return;
        }
        auto& stack = board.stack();
        forgetTheNeighbour(stack);
        board.link.keepFrames = true;
        board.link.frames.clear();
        auto const first = c->sndNxt.value();
        auto const data  = bytes(900);
        (void)c->send(std::span<std::byte const>{data});
        auto const before = board.counted();
        stack.tcp.service(FuzzClock::now());
        check(parkedForThePeer(stack) == 1 && c->sndNxt.value() == first + 300 && c->rtoRunning,
              "one pass: the first segment waits for the neighbour, sent as far as TCP goes, and "
              "the pass ends");
        for(int pass = 0; pass < 4; ++pass) { stack.tcp.service(FuzzClock::now()); }
        check(parkedForThePeer(stack) == 1 && c->sndNxt.value() == first + 300,
              "four passes more: the rest stays while the first waits");
        auto const moved = board.movedSince(before);
        check(!moved.contains("tcp_send_backpressure") && !moved.contains("tcp_segments_refused")
                && !moved.contains("neighbor_parked_dropped"),
              "nothing refused, nothing dropped - moved: " + text(moved));
        check(dataSequenceNumbers(board.link).empty(), "and nothing has left yet");
        theNeighbourAnswers(stack);
        check(dataSequenceNumbers(board.link) == std::vector<std::uint32_t>{first},
              "the answer lets the first go");
        stack.tcp.service(FuzzClock::now());
        auto const left = dataSequenceNumbers(board.link);
        check(left == std::vector<std::uint32_t>{first, first + 300, first + 600},
              "and the next pass the rest: each once, in order");
    }
    {
        // Dropped where it waited: the retransmission timer sends it again.
        Board board;
        auto* c = open(board);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto& stack = board.stack();
        forgetTheNeighbour(stack);
        board.link.keepFrames = true;
        board.link.frames.clear();
        auto const first = c->sndNxt.value();
        auto const data  = bytes(300);
        (void)c->send(std::span<std::byte const>{data});
        stack.tcp.service(FuzzClock::now());
        forgetTheNeighbour(stack);   // the parked segment goes with the entry
        check(parkedForThePeer(stack) == 0 && c->sndNxt.value() == first + 300,
              "precondition: dropped where it waited");
        auto const before = board.counted();
        FuzzClock::advance(c->rto);
        stack.tcp.service(FuzzClock::now());
        check(parkedForThePeer(stack) == 1 && moved(board, before, "tcp_retransmit_timeouts") == 1
                && moved(board, before, "tcp_segments_sent") == 1
                && moved(board, before, "tcp_segments_refused") == 0,
              "its timer sends it again, counted as sent, and it waits again");
        stack.tcp.service(FuzzClock::now());
        check(parkedForThePeer(stack) == 1 && moved(board, before, "tcp_segments_sent") == 1,
              "once");
        theNeighbourAnswers(stack);
        check(dataSequenceNumbers(board.link) == std::vector<std::uint32_t>{first},
              "and leaves with the answer");
    }
    {
        // A reset (Tcp::sendRawSegment) the same: sent, not refused.
        Board board;
        forgetTheNeighbour(board.stack());
        auto const before = board.counted();
        auto       stray  = segment(peerPort, 9, 100, 200, tcp_flag::ack, 4096);
        deliver(board.stack(), stray);
        check(moved(board, before, "tcp_resets_sent") == 1
                && moved(board, before, "tcp_segments_refused") == 0
                && parkedForThePeer(board.stack()) == 1,
              "a reset for no connection waits for the neighbour: sent, not refused");
    }
}

// The SYN and SYN-ACK segments among a link's frames, by the flags they carry.
[[nodiscard]] std::size_t handshakeSegments(NetFuzz::NullLink const& link,
                                            std::uint8_t             flags) {
    return static_cast<std::size_t>(std::ranges::count_if(link.frames, [&](auto const& frame) {
        auto const seg = lastTcpSegment(frame);
        return seg && (seg->flags & (tcp_flag::syn | tcp_flag::ack)) == flags;
    }));
}

// A timeout whose segment still waits for the neighbour's address sends no copy beside it: the copies left together
// once the neighbour answered, twin SYNs at once that drew a challenge ACK from the server (a simulated board at 20 %
// loss). As Linux's __tcp_retransmit_skb skips a segment whose clone is still in a host queue
// (skb_still_in_host_queue, tcp_output.c, v6.12). The timeout still counts - the timer backs off, and a neighbour
// that never answers ends the open by the retransmission limit.
void testATimeoutLeavesAParkedCopyAlone() {
    std::printf("a timeout beside a copy that waits for the neighbour\n");
    {
        Board board;
        auto& stack = board.stack();
        forgetTheNeighbour(stack);
        board.link.keepFrames = true;
        board.link.frames.clear();
        auto const before = board.counted();
        auto*      c      = stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        for(int timeout = 0; timeout < 3; ++timeout) {
            FuzzClock::advance(c->rtoDeadline - FuzzClock::now());
            stack.tcp.service(FuzzClock::now());
        }
        check(parkedForThePeer(stack) == 0 && c->state == TcpState::synSent && c->retries == 3
                && moved(board, before, "tcp_segments_sent") == 0
                && moved(board, before, "tcp_segments_refused") == 0,
              "three SYN timeouts: none was built, sent or refused, and each timeout counted");
        check(moved(board, before, "neighbor_resolution_failed") == 3
                && moved(board, before, "tcp_retransmit_timeouts") == 3
                && moved(board, before, "tcp_retransmits_still_parked") == 0,
              "counted as tries that ended with the neighbour unknown");
        theNeighbourAnswers(stack);
        stack.tcp.service(FuzzClock::now());
        stack.tcp.service(FuzzClock::now());
        check(handshakeSegments(board.link, tcp_flag::syn) == 1,
              "the answer lets one SYN go, not four at once");
        FuzzClock::advance(c->rtoDeadline - FuzzClock::now());
        stack.tcp.service(FuzzClock::now());
        check(handshakeSegments(board.link, tcp_flag::syn) == 2
                && moved(board, before, "neighbor_resolution_failed") == 3,
              "gone from there: the next timeout sends it again");
    }
    {
        // The SYN-ACK of a simultaneous open, whose neighbour went in between.
        Board board;
        auto& stack = board.stack();
        auto* c     = stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        forgetTheNeighbour(stack);
        board.link.keepFrames = true;
        board.link.frames.clear();
        auto theirs = segment(9000, c->localPort, 5000, 0, tcp_flag::syn, 65535);
        deliver(stack, theirs);
        if(c->state != TcpState::synReceived || parkedForThePeer(stack) != 1) {
            check(false, "precondition: our SYN-ACK waits for the neighbour");
            return;
        }
        auto const before = board.counted();
        for(int timeout = 0; timeout < 3; ++timeout) {
            FuzzClock::advance(c->rtoDeadline - FuzzClock::now());
            stack.tcp.service(FuzzClock::now());
        }
        check(parkedForThePeer(stack) == 1 && c->state == TcpState::synReceived && c->retries == 3,
              "three SYN-ACK timeouts: one copy waits, and each timeout counted");
        check(moved(board, before, "tcp_retransmits_still_parked") == 3
                && moved(board, before, "tcp_retransmit_timeouts") == 3,
              "counted as timeouts whose segment still waited");
        theNeighbourAnswers(stack);
        check(handshakeSegments(board.link, tcp_flag::syn | tcp_flag::ack) == 1,
              "the answer lets one SYN-ACK go, not four at once");
        FuzzClock::advance(c->rtoDeadline - FuzzClock::now());
        stack.tcp.service(FuzzClock::now());
        check(handshakeSegments(board.link, tcp_flag::syn | tcp_flag::ack) == 2
                && moved(board, before, "tcp_retransmits_still_parked") == 3,
              "gone from there: the next timeout sends it again");
    }
    {
        // Data: the timer finds the segment still parked.
        Board board;
        auto& stack  = board.stack();
        auto* c      = stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
        auto  synAck = segment(9000,
                               c == nullptr ? 0 : c->localPort,
                               5000,
                               c == nullptr ? 0 : (c->iss + 1U).value(),
                               tcp_flag::syn | tcp_flag::ack,
                               65535);
        if(c != nullptr) { deliver(stack, synAck); }
        if(c == nullptr || c->state != TcpState::established) {
            check(false, "precondition: an open connection");
            return;
        }
        forgetTheNeighbour(stack);
        board.link.keepFrames = true;
        board.link.frames.clear();
        auto const first = c->sndNxt.value();
        auto const data  = bytes(100);
        (void)c->send(std::span<std::byte const>{data});
        stack.tcp.service(FuzzClock::now());
        auto const before = board.counted();
        FuzzClock::advance(c->rtoDeadline - FuzzClock::now());
        stack.tcp.service(FuzzClock::now());
        check(parkedForThePeer(stack) == 1 && moved(board, before, "tcp_retransmit_timeouts") == 1
                && moved(board, before, "tcp_retransmits_still_parked") == 1,
              "a data segment's timeout beside its parked copy: none more");
        theNeighbourAnswers(stack);
        check(dataSequenceNumbers(board.link) == std::vector<std::uint32_t>{first},
              "and it leaves once");
    }
    {
        // A listener's SYN-ACK (the backlog's timer).
        Board board;
        auto& stack = board.stack();
        forgetTheNeighbour(stack);
        board.link.keepFrames = true;
        board.link.frames.clear();
        auto syn = segment(peerPort, listening, 1000, 0, tcp_flag::syn, 65535);
        deliver(stack, syn);
        auto const* half = findHalfOpen(stack, peerPort, listening);
        if(half == nullptr || parkedForThePeer(stack) != 1) {
            check(false, "precondition: our SYN-ACK waits for the neighbour");
            return;
        }
        auto const before = board.counted();
        for(int timeout = 0; timeout < 2; ++timeout) {
            FuzzClock::advance(half->rtoDeadline - FuzzClock::now());
            stack.tcp.service(FuzzClock::now());
        }
        check(parkedForThePeer(stack) == 1 && half->active
                && moved(board, before, "tcp_retransmits_still_parked") == 2,
              "two SYN-ACK timeouts: one copy waits");
        theNeighbourAnswers(stack);
        check(handshakeSegments(board.link, tcp_flag::syn | tcp_flag::ack) == 1,
              "and one SYN-ACK leaves");
        FuzzClock::advance(half->rtoDeadline - FuzzClock::now());
        stack.tcp.service(FuzzClock::now());
        check(half->active && handshakeSegments(board.link, tcp_flag::syn | tcp_flag::ack) == 2
                && moved(board, before, "tcp_retransmits_still_parked") == 2,
              "gone from there: the next SYN-ACK timeout sends it again");
    }
    {
        // Our FIN alone (everything before it acknowledged): the timer finds it still parked.
        Board board;
        auto& stack  = board.stack();
        auto* c      = stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
        auto  synAck = segment(9000,
                               c == nullptr ? 0 : c->localPort,
                               5000,
                               c == nullptr ? 0 : (c->iss + 1U).value(),
                               tcp_flag::syn | tcp_flag::ack,
                               65535);
        if(c != nullptr) { deliver(stack, synAck); }
        if(c == nullptr || c->state != TcpState::established) {
            check(false, "precondition: an open connection");
            return;
        }
        forgetTheNeighbour(stack);
        board.link.keepFrames = true;
        board.link.frames.clear();
        c->close();
        stack.tcp.service(FuzzClock::now());
        if(c->state != TcpState::finWait1 || parkedForThePeer(stack) != 1) {
            check(false, "precondition: our FIN waits for the neighbour");
            return;
        }
        auto const before = board.counted();
        FuzzClock::advance(c->rtoDeadline - FuzzClock::now());
        stack.tcp.service(FuzzClock::now());
        check(parkedForThePeer(stack) == 1
                && moved(board, before, "tcp_retransmits_still_parked") == 1,
              "a FIN's timeout beside its parked copy: none more");
        theNeighbourAnswers(stack);
        auto const fins = std::ranges::count_if(board.link.frames, [](auto const& frame) {
            auto const seg = lastTcpSegment(frame);
            return seg && (seg->flags & tcp_flag::fin) != 0;
        });
        check(fins == 1, "and one FIN leaves");
    }
}

void testWhatTheLayersBelowDoNotTakeIsCounted() {
    std::printf("segments that do not leave\n");
    {
        Board board;
        board.link.refuseFrames = true;
        auto const before       = board.counted();
        auto       stray        = segment(42000, 9, 100, 200, tcp_flag::ack, 4096);
        deliver(board.stack(), stray);
        board.expect(before,
                     {
                       {"tcp_dropped_no_connection", 1},
                       {     "tcp_segments_refused", 1}
        },
                     "a reset the driver has no room for: a segment refused, not a reset sent");
    }
    {
        Board      board;
        auto*      c            = board.accepted();
        auto const data         = bytes(100);
        board.link.refuseFrames = true;
        auto const before       = board.counted();
        (void)c->send(std::span<std::byte const>{data});
        board.stack().tcp.service(FuzzClock::now());
        board.expect(before,
                     {
                       {"tcp_send_backpressure", 1},
                       { "tcp_segments_refused", 1}
        },
                     "a data segment the driver has no room for: the same, beside the sender's "
                     "backpressure");
    }
}

// A handshake in the backlog challenges a reset in its window once each tcpOutOfWindowAckInterval, as Linux's
// tcp_reqsk_send_challenge_ack does with the request's own last_oow_ack_time - and its own: another handshake's
// challenge holds nothing back.
void testAHandshakeChallengesOnceAnInterval() {
    std::printf("a handshake that is sent resets\n");
    Board board;
    auto  syn = segment(41030, listening, 700, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    auto other = segment(41031, listening, 900, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), other);
    auto const resetNear = [&](std::uint16_t port, std::uint32_t seq) {
        auto near = segment(port, listening, seq, 0, tcp_flag::rst, 0);
        deliver(board.stack(), near);
    };
    auto before = board.counted();
    for(int i = 0; i < 3; ++i) { resetNear(41030, 706); }
    board.expect(before,
                 {
                   {        "tcp_challenge_acks", 1},
                   {"tcp_challenge_acks_skipped", 2}
    },
                 "three in-window resets for a handshake that waits: one challenged, two not "
                 "answered, counted");
    before = board.counted();
    resetNear(41031, 906);
    board.expect(
      before,
      {
        {"tcp_challenge_acks", 1}
    },
      "the other handshake's reset in the same instant: challenged, its limit is its own");
    board.tick(499ms);
    before = board.counted();
    resetNear(41030, 706);
    board.expect(before,
                 {
                   {"tcp_challenge_acks_skipped", 1}
    },
                 "499 ms on: not answered");
    board.tick(1ms);
    before = board.counted();
    resetNear(41030, 706);
    board.expect(before,
                 {
                   {"tcp_challenge_acks", 1}
    },
                 "500 ms on: challenged again");
    check(findHalfOpen(board.stack(), 41030, listening) != nullptr
            && findHalfOpen(board.stack(), 41031, listening) != nullptr,
          "and both handshakes still wait");
}

// A handshake in the backlog answers the peer's SYN repeated - its ISN again, no ACK - with its SYN-ACK again, at once,
// as Linux's tcp_check_req does for a "pure retransmitted SYN" (tcp_minisocks.c: inet_rtx_syn_ack, under
// tcp_oow_rate_limited with the request's last_oow_ack_time): a client repeats its SYN when our SYN-ACK was lost, and
// left to the handshake's own timer, which backs off as the client's does, a lost SYN-ACK cost the client its SYN's
// next interval and more. At most one answer each tcpOutOfWindowAckInterval, on the time the handshake's other
// answers keep (TcpHalfOpen::answeredAt) - a SYN is never exempt from that limit (tcp_oow_rate_limited) - held back
// counted as theirs are (tcp_out_of_window_limited). The answer restarts the handshake's retransmission timer
// (testARepeatedSynRestartsTheHandshakesTimer); a SYN at another ISN is no repeat of this one
// (testASynAtAnotherIsnIsAcknowledged).
void testAHandshakeAnswersARepeatedSynWithItsSynAck() {
    std::printf("a handshake that is sent its SYN again\n");
    Board board;
    auto  syn = segment(41060, listening, 700, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    auto const first = board.link.lastFrame;
    auto       other = segment(41061, listening, 900, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), other);
    auto const* half      = findHalfOpen(board.stack(), 41060, listening);
    auto const* otherHalf = findHalfOpen(board.stack(), 41061, listening);
    check(half != nullptr && otherHalf != nullptr, "precondition: two handshakes in the backlog");
    if(half == nullptr || otherHalf == nullptr) { return; }
    auto const retries = half->retries;
    // The TCP segment of a frame: everything behind the IP header (IPv4 here has no options).
    std::size_t const tcpAt = peerOverIpv6 ? 14U + 40U : 14U + 20U;
    auto const        segOf = [&](std::vector<std::byte> const& frame) {
        return frame.size() > tcpAt
               ? std::vector<std::byte>(frame.begin() + static_cast<std::ptrdiff_t>(tcpAt),
                                        frame.end())
               : std::vector<std::byte>{};
    };
    // Frames sent for a segment from the peer on `port`.
    auto const answers = [&](std::uint16_t              port,
                             std::uint32_t              seq,
                             std::uint8_t               flags,
                             std::span<std::byte const> payload = {}) {
        auto       s          = segment(port, listening, seq, 0, flags, 4096, payload);
        auto const sentBefore = board.link.transmitted;
        board.link.lastFrame.clear();
        deliver(board.stack(), s);
        return board.link.transmitted - sentBefore;
    };

    auto before = board.counted();
    check(answers(41060, 700, tcp_flag::syn) == 1, "the SYN again: answered at once");
    auto const answer = lastTcpSegment(board.link.lastFrame);
    check(answer && answer->flags == (tcp_flag::syn | tcp_flag::ack)
            && answer->seq == half->iss.value() && answer->ack == 701
            && segOf(board.link.lastFrame) == segOf(first),
          "with the SYN-ACK the first SYN drew: <SEQ=ISS><ACK=RCV.NXT><CTL=SYN,ACK>, its options, "
          "its window");
    board.expect(before,
                 {
                   {   "tcp_duplicate_syns", 1},
                   {"tcp_syn_acks_repeated", 1}
    },
                 "counted as a repeated SYN and a SYN-ACK sent again");
    check(half->rtoDeadline == FuzzClock::now() + half->rto && half->retries == retries,
          "the handshake's timer restarted from the answer, its count of timeouts as it was");
    auto const restarted = half->rtoDeadline;
    before               = board.counted();
    check(answers(41060, 700, tcp_flag::syn) == 0,
          "the SYN a third time in the same instant: not answered");
    board.expect(before,
                 {
                   {       "tcp_duplicate_syns", 1},
                   {"tcp_out_of_window_limited", 1}
    },
                 "counted, held back");
    before = board.counted();
    check(answers(41061, 900, tcp_flag::syn) == 1,
          "the other handshake's SYN again in the same instant: answered, its limit is its own");
    before = board.counted();
    check(answers(41060, 706, tcp_flag::rst) == 0,
          "a reset in the first one's window in the same instant: not challenged");
    board.expect(before,
                 {
                   {"tcp_challenge_acks_skipped", 1}
    },
                 "the SYN-ACK spent the time of the handshake's other answers");
    board.tick(499ms);
    before = board.counted();
    check(answers(41060, 700, tcp_flag::syn | tcp_flag::psh, bytes(10)) == 0,
          "499 ms on, the SYN again with ten octets: not answered, a SYN buys no exemption");
    check(half->rtoDeadline == restarted, "and neither moved the timer");
    board.tick(1ms);
    before = board.counted();
    check(answers(41060, 700, tcp_flag::syn) == 1, "500 ms on, the SYN again: answered");
    board.expect(before,
                 {
                   {   "tcp_duplicate_syns", 1},
                   {"tcp_syn_acks_repeated", 1}
    },
                 "a SYN-ACK sent again");
    // The other handshake answered 500 ms ago: its limit lets one more go.
    auto const otherDeadline = otherHalf->rtoDeadline;
    // The refused SYN-ACK is said (Tcp::reportSynAckDropped) in this step only: taken below, a line no test
    // expected before it would be taken with it, and the same line elsewhere fails the program (the log gate).
    check(UcLogShim::unexpected() == 0,
          "before the refusal, no warning or error line no test expected");
    board.link.refuseFrames = true;
    before                  = board.counted();
    check(answers(41061, 900, tcp_flag::syn) == 0,
          "the other handshake's SYN again into a link that refuses the frame");
    board.link.refuseFrames = false;
    check(UcLogShim::taken("tcp: SYN-ACK could not be sent") == 1,
          "and its SYN-ACK said refused, once");
    board.expect(before,
                 {
                   {  "tcp_duplicate_syns", 1},
                   { "tcp_syn_ack_dropped", 1},
                   {"tcp_segments_refused", 1}
    },
                 "the SYN-ACK counted as dropped, not as sent again");
    check(otherHalf->rtoDeadline == otherDeadline, "and its timer not restarted: nothing left");
    check(findHalfOpen(board.stack(), 41060, listening) == half
            && half->rtoDeadline == FuzzClock::now() + half->rto && half->retries == retries,
          "and the handshake waits on, its timer restarted by the last SYN-ACK that left");
}

// A handshake in the backlog answers a segment outside the window its SYN-ACK offered - one that acknowledges our
// SYN-ACK exactly - with an acknowledgement, at most one each tcpOutOfWindowAckInterval, as Linux's tcp_check_req
// answers it under tcp_oow_rate_limited with the request's own last_oow_ack_time (tcp_minisocks.c; mib
// TCPACKSKIPPEDSYNRECV): the time the request's challenge to a reset in its window keeps too
// (tcp_reqsk_send_challenge_ack). The answer was unlimited, on the grounds that only a sender who saw our SYN-ACK
// gets that far. Octets or a FIN without a SYN are answered each time and spend nothing ("Data packets without SYNs
// are not likely part of an ACK loop", tcp_oow_rate_limited); octets or a FIN on a SYN buy nothing. Held back is
// counted as a connection's is (tcp_out_of_window_limited): Linux's split by state is not this table's.
void testAHandshakeAnswersOnceAnIntervalOutsideItsWindow() {
    std::printf("a handshake that is sent segments outside its window\n");
    Board board;
    auto  syn = segment(41050, listening, 700, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    auto other = segment(41051, listening, 900, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), other);
    auto const* half      = findHalfOpen(board.stack(), 41050, listening);
    auto const* otherHalf = findHalfOpen(board.stack(), 41051, listening);
    check(half != nullptr && otherHalf != nullptr, "precondition: two handshakes in the backlog");
    if(half == nullptr || otherHalf == nullptr) { return; }
    std::uint32_t const ours   = (half->iss + 1U).value();
    std::uint32_t const theirs = (otherHalf->iss + 1U).value();
    auto const          octets = bytes(10);
    // Frames sent for a segment from the peer on `port`, acknowledging `acknowledged`.
    auto const answers = [&](std::uint16_t              port,
                             std::uint32_t              seq,
                             std::uint32_t              acknowledged,
                             std::uint8_t               flags,
                             std::span<std::byte const> payload = {}) {
        auto       s          = segment(port, listening, seq, acknowledged, flags, 4096, payload);
        auto const sentBefore = board.link.transmitted;
        deliver(board.stack(), s);
        return board.link.transmitted - sentBefore;
    };
    // Past the edge of any window a SYN-ACK offers (65535 at most).
    std::uint32_t const beyond = 701 + 70'000;

    auto before = board.counted();
    check(answers(41050, beyond, ours, tcp_flag::ack) == 1, "an empty segment outside: answered");
    board.expect(before,
                 {
                   {"tcp_rx_empty_out_of_window", 1}
    },
                 "counted as that and nothing else");
    before = board.counted();
    check(answers(41050, beyond, ours, tcp_flag::ack) == 0,
          "another in the same instant: not answered");
    board.expect(before,
                 {
                   {"tcp_rx_empty_out_of_window", 1},
                   { "tcp_out_of_window_limited", 1}
    },
                 "counted, held back as well");
    before = board.counted();
    check(answers(41051, 900 + 1 + 70'000, theirs, tcp_flag::ack) == 1,
          "the other handshake's in the same instant: answered, its limit is its own");
    before = board.counted();
    check(answers(41050, 706, 0, tcp_flag::rst) == 0,
          "a reset in the first one's window in the same instant: not challenged");
    board.expect(before,
                 {
                   {"tcp_challenge_acks_skipped", 1}
    },
                 "the answer outside the window spent the challenge's time");
    before = board.counted();
    check(answers(41050, beyond, ours, dataFlags, octets) == 1
            && answers(41050, beyond, ours, tcp_flag::ack | tcp_flag::fin) == 1,
          "ten octets outside, and a FIN alone: each answered in that instant");
    board.expect(before,
                 {
                   {      "tcp_rx_out_of_window", 1},
                   {"tcp_rx_empty_out_of_window", 1}
    },
                 "neither held back");
    before = board.counted();
    check(answers(41050, beyond, ours, tcp_flag::syn | tcp_flag::ack, octets) == 0,
          "ten octets on a SYN outside: not answered");
    board.expect(before,
                 {
                   {     "tcp_rx_out_of_window", 1},
                   {"tcp_out_of_window_limited", 1}
    },
                 "held back, counted");
    before = board.counted();
    check(answers(41050, beyond, ours, tcp_flag::syn | tcp_flag::ack | tcp_flag::fin) == 0,
          "a FIN on a SYN outside: not answered either");
    board.expect(before,
                 {
                   {"tcp_rx_empty_out_of_window", 1},
                   { "tcp_out_of_window_limited", 1}
    },
                 "held back too, counted");
    board.tick(499ms);
    before = board.counted();
    check(answers(41050, beyond, ours, tcp_flag::ack) == 0
            && moved(board, before, "tcp_out_of_window_limited") == 1,
          "499 ms after the answer: not yet");
    board.tick(1ms);
    before = board.counted();
    check(answers(41050, beyond, ours, tcp_flag::ack) == 1
            && moved(board, before, "tcp_out_of_window_limited") == 0,
          "500 ms after it: answered");
    board.tick(500ms);
    before = board.counted();
    check(answers(41050, beyond, ours, dataFlags, octets) == 1
            && answers(41050, beyond, ours, tcp_flag::ack) == 1
            && moved(board, before, "tcp_out_of_window_limited") == 0,
          "500 ms on, ten octets outside and an empty segment: both answered, the octets spent "
          "nothing");
    board.tick(500ms);
    before = board.counted();
    check(
      answers(41050, 706, 0, tcp_flag::rst) == 1
        && answers(41050, beyond, ours, tcp_flag::ack) == 0,
      "500 ms on, a reset in the window challenged, then an empty segment outside: not answered");
    board.expect(before,
                 {
                   {        "tcp_challenge_acks", 1},
                   {"tcp_rx_empty_out_of_window", 1},
                   { "tcp_out_of_window_limited", 1}
    },
                 "the challenge spent the answer's time");
    before = board.counted();
    check(
      answers(41050, 701, ours, tcp_flag::ack) == 0
        && findConn(board.stack(), 41050, listening) != nullptr
        && answers(41050, beyond, ours, tcp_flag::ack) == 1,
      "the third step in the window establishes, and its connection answers a segment outside in "
      "that instant: a limit of its own");
}

// A segment without the ACK bit to a handshake: the sequence number is asked first (RFC 9293 section 3.10.7.4, first),
// the ACK bit fifth, as Linux's tcp_check_req asks tcp_in_window before "If ACK not set, just silently drop the
// packet". Outside the window it draws <SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK> under the handshake's limit, in the window it
// is dropped unanswered. Neither changes the handshake.
void testAHandshakeAnswersASegmentOutsideItsWindowWithoutTheAckBit() {
    std::printf("a handshake that is sent segments without the ACK bit\n");
    Board board;
    auto  syn = segment(41052, listening, 700, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    auto const* half = findHalfOpen(board.stack(), 41052, listening);
    check(half != nullptr, "precondition: a handshake in the backlog");
    if(half == nullptr) { return; }
    std::uint32_t const ours     = (half->iss + 1U).value();
    auto const          deadline = half->rtoDeadline;
    auto const          octets   = bytes(10);
    // Whether a segment without the ACK bit drew the handshake's ACK (1), nothing (0) or anything else (-1).
    auto const answer
      = [&](std::uint32_t seq, std::uint8_t flags, std::span<std::byte const> payload = {}) {
            auto       in         = segment(41052, listening, seq, 0, flags, 4096, payload);
            auto const sentBefore = board.link.transmitted;
            deliver(board.stack(), in);
            if(board.link.transmitted == sentBefore) { return 0; }
            auto const s = lastTcpSegment(board.link.lastFrame);
            return board.link.transmitted == sentBefore + 1 && s && s->flags == tcp_flag::ack
                    && s->seq == ours && s->ack == 701 && s->payloadSize == 0
                   ? 1
                   : -1;
        };
    std::uint32_t const beyond = 701 + 70'000;
    auto                before = board.counted();
    check(answer(beyond, 0) == 1, "an empty one outside the window: the ACK");
    check(answer(beyond, 0) == 0, "another in the same instant: held back");
    check(answer(beyond, tcp_flag::psh, octets) == 1 && answer(beyond, tcp_flag::fin) == 1,
          "ten octets outside, and a FIN, in that instant: each the ACK");
    board.expect(before,
                 {
                   {"tcp_rx_empty_out_of_window", 3},
                   {      "tcp_rx_out_of_window", 1},
                   { "tcp_out_of_window_limited", 1}
    },
                 "counted as outside the window, not for their flags");
    board.tick(500ms);
    before = board.counted();
    check(answer(701, 0) == 0 && answer(701, tcp_flag::psh, octets) == 0,
          "at RCV.NXT, empty or with ten octets: no answer");
    board.expect(before,
                 {
                   {"tcp_bad_flags_dropped", 2}
    },
                 "dropped for the missing ACK bit");
    check(findHalfOpen(board.stack(), 41052, listening) == half && half->rtoDeadline == deadline
            && findConn(board.stack(), 41052, listening) == nullptr,
          "and the handshake waits as it was");
}

// A handshake whose SYN offered timestamps is answered with them, and so is whatever else goes out for it before
// it completes: the challenge ACK for a reset in its window carries the option and echoes the SYN's value (RFC
// 7323 section 3.2). Nothing had ever made the stack send that segment - the coverage of all tests, fuzz seeds
// and a live run together showed its lines unreached.
void testAChallengeForAHandshakeCarriesItsTimestamp() {
    std::printf("a challenge ACK for a handshake that offered timestamps\n");
    Board board;
    // MSS 1460 (kind 2, length 4), two NOPs, timestamps (kind 8, length 10): TSval 12345, TSecr 0.
    std::array<std::byte, 16> const offer{std::byte{2},
                                          std::byte{4},
                                          std::byte{0x05},
                                          std::byte{0xb4},
                                          std::byte{1},
                                          std::byte{1},
                                          std::byte{8},
                                          std::byte{10},
                                          std::byte{0},
                                          std::byte{0},
                                          std::byte{0x30},
                                          std::byte{0x39},
                                          std::byte{0},
                                          std::byte{0},
                                          std::byte{0},
                                          std::byte{0}};
    auto syn = segmentWithOptions(41040, listening, 700, 0, tcp_flag::syn, 4096, offer);
    deliver(board.stack(), syn);
    auto const synAck = lastTcpSegment(board.link.lastFrame);
    check(synAck.has_value() && synAck->hasTimestamps,
          "precondition: our SYN-ACK takes the offer up");
    board.link.lastFrame.clear();
    auto near = segment(41040, listening, 706, 0, tcp_flag::rst, 0);
    deliver(board.stack(), near);
    auto const challenge = lastTcpSegment(board.link.lastFrame);
    check(challenge.has_value() && challenge->flags == tcp_flag::ack && challenge->hasTimestamps,
          "the challenge ACK for an in-window reset carries the timestamp option");
    // Two NOPs, kind, length, TSval, TSecr: the echo is the last four octets of the twelve.
    std::size_t const echo = 14 + ipHeaderSize() + 20 + 8;
    check(board.link.lastFrame.size() >= echo + 4
            && loadBigEndian<std::uint32_t>(std::span<std::byte const>{board.link.lastFrame}, echo)
                 == 12345,
          "and echoes the value the SYN carried");
}

// The SYN-ACK sent again for a repeated SYN echoes the first SYN's TSval, not the repeat's: Linux's tcp_check_req
// answers a "pure retransmitted SYN" before it writes req->ts_recent (tcp_minisocks.c), so the echo stays the one the
// handshake took up.
void testARepeatedSynIsAnsweredWithTheFirstEcho() {
    std::printf("a SYN repeated with a newer timestamp\n");
    Board board;
    // MSS 1460, two NOPs, timestamps: TSval 12345 (0x3039), then 12346 (0x303a), TSecr 0.
    auto const offer = [](std::byte low) {
        return std::array<std::byte, 16>{std::byte{2},
                                         std::byte{4},
                                         std::byte{0x05},
                                         std::byte{0xb4},
                                         std::byte{1},
                                         std::byte{1},
                                         std::byte{8},
                                         std::byte{10},
                                         std::byte{0},
                                         std::byte{0},
                                         std::byte{0x30},
                                         low,
                                         std::byte{0},
                                         std::byte{0},
                                         std::byte{0},
                                         std::byte{0}};
    };
    auto syn
      = segmentWithOptions(41042, listening, 700, 0, tcp_flag::syn, 4096, offer(std::byte{0x39}));
    deliver(board.stack(), syn);
    board.link.lastFrame.clear();
    board.tick(500ms);
    auto again
      = segmentWithOptions(41042, listening, 700, 0, tcp_flag::syn, 4096, offer(std::byte{0x3a}));
    deliver(board.stack(), again);
    auto const answer = lastTcpSegment(board.link.lastFrame);
    check(answer.has_value() && answer->flags == (tcp_flag::syn | tcp_flag::ack)
            && answer->hasTimestamps && answer->tsEcr == 12345,
          "the SYN-ACK sent again echoes the first SYN's TSval");
}

// The peer's SYN, or a repeat of it, offering timestamps: MSS 1460, two NOPs, TSval `tsVal`, TSecr 0.
[[nodiscard]] std::vector<std::byte> synWithTimestamp(std::uint16_t port,
                                                      std::uint32_t seq,
                                                      std::uint32_t tsVal) {
    std::array<std::byte, 16> offer{std::byte{2},
                                    std::byte{4},
                                    std::byte{0x05},
                                    std::byte{0xb4},
                                    std::byte{1},
                                    std::byte{1},
                                    std::byte{8},
                                    std::byte{10}};
    storeBigEndian<std::uint32_t>(offer, 8, tsVal);
    return segmentWithOptions(port, listening, seq, 0, tcp_flag::syn, 4096, offer);
}

// A SYN repeated to a handshake in the backlog and answered with the SYN-ACK restarts the handshake's own
// retransmission timer from that answer, with the interval the timer waits now: Linux v6.12's tcp_check_req, after
// inet_rtx_syn_ack for a "pure retransmitted SYN", calls mod_timer_pending(&req->rsk_timer, jiffies +
// reqsk_timeout(req, TCP_RTO_MAX)) (tcp_minisocks.c), and reqsk_timeout is req->timeout << req->num_timeout
// (inet_connection_sock.h) - num_timeout counts the timer's firings (reqsk_timer_handler), which the answer leaves
// alone (inet_rtx_syn_ack raises num_retrans). Left on its old deadline the timer sent its own copy soon after the
// answer, and a client the answer had established challenged that second SYN-ACK. Held back or refused by the link,
// the timer stays where it was.
void testARepeatedSynRestartsTheHandshakesTimer() {
    std::printf("a handshake whose SYN-ACK a repeated SYN drew\n");
    Board board;
    auto  syn = segment(41070, listening, 700, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    auto const* half = findHalfOpen(board.stack(), 41070, listening);
    check(half != nullptr, "precondition: the handshake waits");
    if(half == nullptr) { return; }
    auto const repeat = [&] {
        auto       again = segment(41070, listening, 700, 0, tcp_flag::syn, 4096);
        auto const sent  = board.link.transmitted;
        deliver(board.stack(), again);
        return board.link.transmitted - sent;
    };
    // When, from now, the handshake's timer fired in the next `span`, a millisecond at a time.
    auto const firings = [&](std::chrono::milliseconds span) {
        std::vector<std::chrono::milliseconds> at;
        for(std::chrono::milliseconds t{1}; t <= span; t += 1ms) {
            auto const fired = board.stack().host.stats.tcpRetransmitTimeouts;
            board.tick(1ms);
            if(board.stack().host.stats.tcpRetransmitTimeouts != fired) { at.push_back(t); }
        }
        return at;
    };
    using Times                   = std::vector<std::chrono::milliseconds>;
    std::chrono::milliseconds rto = FuzzTraits::tcpRtoStart;
    check(firings(600ms).empty(), "precondition: the timer waits one RTO, 1 s");
    check(repeat() == 1, "the SYN again 600 ms after the first: the SYN-ACK again");
    check(half->rtoDeadline == FuzzClock::now() + rto && half->retries == 0,
          "the timer restarted: one RTO from the answer");
    check(firings(rto) == Times{rto},
          "its copy leaves one RTO after the answer - not 400 ms after it, at the old deadline");
    check(half->retries == 1, "precondition: the timer fired once, its interval doubled");
    board.tick(700ms);
    check(repeat() == 1, "the SYN again 700 ms after the timer's copy: the SYN-ACK again");
    check(half->rtoDeadline == FuzzClock::now() + 2 * rto && half->retries == 1,
          "restarted with the interval the timer waits now, 2 s - not the first, not doubled, not "
          "a firing");
    check(firings(2 * rto) == Times{2 * rto}, "its copy leaves 2 s after the answer, not 1.3 s");
    check(half->retries == 2, "precondition: the timer fired twice");
    board.tick(100ms);
    check(repeat() == 1,
          "the SYN again 100 ms after the timer's copy: answered, the copy spent no limit");
    auto const restarted = half->rtoDeadline;
    check(restarted == FuzzClock::now() + 4 * rto, "the timer restarted: 4 s");
    board.tick(200ms);
    check(repeat() == 0 && half->rtoDeadline == restarted,
          "the SYN again 200 ms after the answer: held back, the timer stays");
    board.tick(400ms);
    // As above (testAHandshakeAnswersARepeatedSynWithItsSynAck): the refusal said here only.
    check(UcLogShim::unexpected() == 0,
          "before the refusal, no warning or error line no test expected");
    board.link.refuseFrames = true;
    check(repeat() == 0 && half->rtoDeadline == restarted,
          "600 ms after the answer into a link that refuses the SYN-ACK: nothing left, the timer "
          "stays");
    board.link.refuseFrames = false;
    check(UcLogShim::taken("tcp: SYN-ACK could not be sent") == 1,
          "and the SYN-ACK said refused, once");
    check(firings(4 * rto) == Times{4 * rto - 600ms},
          "and fires 4 s after the last SYN-ACK that left");
    check(half->retries == 3 && half->rtoDeadline == FuzzClock::now() + 8 * rto - 600ms,
          "counting only its own firings");
}

// With timestamps agreed, a SYN repeated to a handshake is judged by PAWS against the first SYN's TSval, as Linux's
// tcp_check_req judges it (tcp_paws_reject on req->ts_recent, before it asks whether the SYN is a "pure
// retransmitted" one): one older than the first is no repeat of it but an old duplicate, and gets what a segment
// outside the window gets - an ACK under the handshake's limit (send_ack under tcp_oow_rate_limited,
// TCPACKSKIPPEDSYNRECV) - counted as PAWS refusals are (PAWSESTABREJECTED; tcp_paws_dropped), the handshake and its
// timer as they were. An equal or newer TSval is a repeat (tcp_paws_check: (s32)(ts_recent - rcv_tsval) <= 0, the
// difference taken modulo 2^32); a SYN without the option, or a handshake whose SYN said TSval 0 ("Some OSes send
// SYN and SYNACK messages with tsval=0", tcp_paws_check), is not judged.
void testARepeatedSynWithAnOlderTimestampIsAcknowledged() {
    std::printf("a SYN repeated with an older timestamp\n");
    {
        Board board;
        auto  syn = synWithTimestamp(41080, 700, 12345);
        deliver(board.stack(), syn);
        auto const* half = findHalfOpen(board.stack(), 41080, listening);
        check(half != nullptr && half->tsOk, "precondition: a handshake with timestamps agreed");
        if(half == nullptr) { return; }
        // The flags of the one frame a SYN from the peer drew, or 0 for none.
        auto const answer
          = [&](std::uint32_t seq, std::optional<std::uint32_t> tsVal) -> std::uint8_t {
            auto       again = tsVal ? synWithTimestamp(41080, seq, *tsVal)
                                     : segment(41080, listening, seq, 0, tcp_flag::syn, 4096);
            auto const sent  = board.link.transmitted;
            board.link.lastFrame.clear();
            deliver(board.stack(), again);
            auto const s = lastTcpSegment(board.link.lastFrame);
            return board.link.transmitted == sent + 1 && s ? s->flags : std::uint8_t{0};
        };
        constexpr std::uint8_t synAck = tcp_flag::syn | tcp_flag::ack;
        board.tick(600ms);
        auto const deadline = half->rtoDeadline;
        auto       before   = board.counted();
        check(answer(700, 12344) == tcp_flag::ack,
              "the SYN again with a TSval one older than the first: an ACK");
        auto const ack = lastTcpSegment(board.link.lastFrame);
        check(ack && ack->seq == (half->iss + 1U).value() && ack->ack == 701
                && ack->payloadSize == 0 && ack->hasTimestamps && ack->tsEcr == 12345,
              "<SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK>, echoing the first SYN's TSval");
        board.expect(before,
                     {
                       {"tcp_duplicate_syns", 1},
                       {  "tcp_paws_dropped", 1}
        },
                     "counted as a SYN in SYN-RECEIVED that PAWS refused");
        check(half->rtoDeadline == deadline && !half->synAckRepeated,
              "the timer stays, and the handshake is still timed by the clock");
        before = board.counted();
        check(answer(700, 12344) == 0, "again in the same instant: held back");
        board.expect(before,
                     {
                       {       "tcp_duplicate_syns", 1},
                       {         "tcp_paws_dropped", 1},
                       {"tcp_out_of_window_limited", 1}
        },
                     "counted, refused and held back");
        board.tick(500ms);
        before = board.counted();
        check(answer(700, 12345U + 0x80000001U) == tcp_flag::ack,
              "500 ms on, a TSval 2^31 + 1 ahead - behind it, modulo 2^32: an ACK");
        board.expect(before,
                     {
                       {"tcp_duplicate_syns", 1},
                       {  "tcp_paws_dropped", 1}
        },
                     "refused by PAWS");
        board.tick(500ms);
        before = board.counted();
        check(answer(700, 12345) == synAck,
              "500 ms on, the first SYN's TSval again: a repeat, the SYN-ACK");
        board.expect(before,
                     {
                       {   "tcp_duplicate_syns", 1},
                       {"tcp_syn_acks_repeated", 1}
        },
                     "not refused");
        board.tick(500ms);
        check(answer(700, 12345U + 0x7fffffffU) == synAck,
              "500 ms on, a TSval 2^31 - 1 ahead: newer, the SYN-ACK");
        board.tick(500ms);
        check(answer(700, std::nullopt) == synAck,
              "500 ms on, the SYN again without the option: the SYN-ACK");
        board.tick(500ms);
        before = board.counted();
        check(answer(701, 12000) == tcp_flag::ack,
              "500 ms on, a SYN at another ISN with an older TSval: an ACK");
        board.expect(before,
                     {
                       {"tcp_duplicate_syns", 1},
                       {  "tcp_paws_dropped", 1}
        },
                     "the refusal counted too");
    }
    {
        Board board;
        auto  syn = synWithTimestamp(41081, 700, 0);
        deliver(board.stack(), syn);
        auto const* half = findHalfOpen(board.stack(), 41081, listening);
        check(half != nullptr && half->tsOk, "precondition: a handshake whose SYN said TSval 0");
        board.tick(600ms);
        auto       again  = synWithTimestamp(41081, 700, 0xfffffff0U);
        auto const before = board.counted();
        board.link.lastFrame.clear();
        deliver(board.stack(), again);
        auto const s = lastTcpSegment(board.link.lastFrame);
        check(s && s->flags == (tcp_flag::syn | tcp_flag::ack),
              "its SYN again with a TSval 16 behind 0: not judged, the SYN-ACK");
        board.expect(before,
                     {
                       {   "tcp_duplicate_syns", 1},
                       {"tcp_syn_acks_repeated", 1}
        },
                     "a repeat");
    }
}

// A segment from the peer of a handshake whose SYN agreed timestamps: NOP, NOP, TSval `tsVal`, TSecr 0 (the echo is
// not asked of a segment to a handshake), and `payload`.
[[nodiscard]] std::vector<std::byte> stampedSegment(std::uint16_t              port,
                                                    std::uint32_t              seq,
                                                    std::uint32_t              acknowledgment,
                                                    std::uint8_t               flags,
                                                    std::uint32_t              tsVal,
                                                    std::span<std::byte const> payload = {}) {
    std::array<std::byte, 12> option{std::byte{1}, std::byte{1}, std::byte{8}, std::byte{10}};
    storeBigEndian<std::uint32_t>(option, 4, tsVal);
    return segmentWithOptions(port, listening, seq, acknowledgment, flags, 4096, option, payload);
}

// A handshake from `port` whose SYN (ISN 700) agreed timestamps with TSval 12345, 600 ms old: what a segment to it
// drew, and whether it still waits as it did - its timer where it was, no connection made.
struct StampedHandshake {
    using HalfOpen
      = std::remove_cvref_t<decltype(std::declval<Board&>().stack().tcp.backlog)>::Entry;

    Board                 board;
    std::uint16_t         port;
    HalfOpen const*       half;
    FuzzClock::time_point deadline{};
    std::uint32_t         iss1{};

    // The peer's SYN from `from` delivered, the handshake it opened.
    [[nodiscard]] static HalfOpen const* opened(Board&        on,
                                                std::uint16_t from) {
        auto syn = synWithTimestamp(from, 700, 12345);
        deliver(on.stack(), syn);
        return findHalfOpen(on.stack(), from, listening);
    }

    explicit StampedHandshake(std::uint16_t from)
      : port{from}
      , half{opened(board,
                    from)} {
        check(half != nullptr && half->tsOk, "precondition: a handshake with timestamps agreed");
        if(half == nullptr) { return; }
        iss1 = (half->iss + 1U).value();
        board.tick(600ms);
        deadline = half->rtoDeadline;
    }

    // The flags of the one frame `in` drew, or 0 for none.
    [[nodiscard]] std::uint8_t answer(std::vector<std::byte> in) {
        auto const sent = board.link.transmitted;
        board.link.lastFrame.clear();
        deliver(board.stack(), in);
        auto const s = lastTcpSegment(board.link.lastFrame);
        return board.link.transmitted == sent + 1 && s ? s->flags : std::uint8_t{0};
    }

    // The ACK it was: <SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK>, echoing the SYN's TSval.
    [[nodiscard]] bool acknowledged() const {
        auto const s = lastTcpSegment(board.link.lastFrame);
        return s && s->flags == tcp_flag::ack && s->seq == iss1 && s->ack == 701
            && s->payloadSize == 0 && s->hasTimestamps && s->tsEcr == 12345;
    }

    [[nodiscard]] bool waiting() {
        return half != nullptr && findHalfOpen(board.stack(), port, listening) == half
            && half->rtoDeadline == deadline && findConn(board.stack(), port, listening) == nullptr;
    }
};

// PAWS judges every segment but a reset (testAResetToAHandshakeIsNotJudgedByPaws) to a handshake whose SYN agreed
// timestamps, not only a repeated SYN: Linux v6.12's tcp_check_req asks tcp_paws_reject of the request's ts_recent
// for any segment with the option (tcp_minisocks.c),
// and one it refuses - once an acknowledgement number other than ISS+1 has been left to the listener's reset - takes
// the branch of a segment outside the window: "Out of window: send ACK and drop", send_ack under
// tcp_oow_rate_limited, PAWSESTABREJECTED (tcp_paws_dropped). RFC 7323 section 5.3, R1: "Send an acknowledgment in
// reply ... and drop the segment". So a third step with a TSval older than the SYN's establishes nothing: the ACK
// <SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK> under the handshake's limit, the handshake and its timer as they were. Octets or
// a FIN are answered whatever the limit ("Data packets without SYNs are not likely part of an ACK loop"), and so is
// a segment without the ACK bit (Linux asks for the ACK bit only behind PAWS and the window). A third step without
// the option is not judged (tcp_paws_check asks only a segment that has one).
void testEverySegmentToAHandshakeIsJudgedByPaws() {
    std::printf("PAWS on every segment to a handshake\n");
    auto const piece = bytes(100);
    // Each kind on a handshake of its own, the answer limit unspent.
    auto const refused = [](std::uint16_t              port,
                            std::uint32_t              ack,
                            std::uint8_t               flags,
                            std::span<std::byte const> payload,
                            std::string const&         what) {
        StampedHandshake h{port};
        if(h.half == nullptr) { return; }
        auto const before = h.board.counted();
        check(h.answer(stampedSegment(port, 701, ack ? h.iss1 : 0, flags, 12344, payload)) == tcp_flag::ack
                && h.acknowledged(),
              what + " with a TSval one older than the SYN's: <SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK>, the SYN's echo");
        h.board.expect(before,
                       {
                         {"tcp_paws_dropped", 1}
        },
                       what + ": counted as a PAWS refusal, and nothing else");
        check(h.waiting(), what + ": no connection, the handshake waits, its timer as it was");
    };
    refused(41090, 1, tcp_flag::ack, {}, "the third step");
    refused(41091, 1, dataFlags, piece, "a hundred octets acknowledging the SYN-ACK");
    refused(41092, 1, tcp_flag::ack | tcp_flag::fin, {}, "a FIN acknowledging the SYN-ACK");
    refused(41093, 0, tcp_flag::psh, piece, "a hundred octets without the ACK bit");
    refused(41094, 0, 0, {}, "a segment without a flag");
    // Outside the window too: PAWS is asked first and the segment counted once, as a PAWS refusal (Linux's
    // tcp_check_req counts PAWSESTABREJECTED for a segment that fails both, nothing for the window).
    StampedHandshake outside{41089};
    if(outside.half == nullptr) { return; }
    auto const beforeOutside = outside.board.counted();
    check(outside.answer(
            stampedSegment(41089, 701U + 0x10000U + 100U, outside.iss1, tcp_flag::ack, 12344))
              == tcp_flag::ack
            && outside.acknowledged() && outside.waiting(),
          "a stale third step outside the window: the ACK, the handshake waits");
    outside.board.expect(
      beforeOutside,
      {
        {"tcp_paws_dropped", 1}
    },
      "a stale third step outside the window: a PAWS refusal, not one outside the window");

    // The limit: what carries nothing is answered once each tcpOutOfWindowAckInterval, octets and a FIN always.
    StampedHandshake h{41095};
    if(h.half == nullptr) { return; }
    check(h.answer(stampedSegment(41095, 701, h.iss1, tcp_flag::ack, 12344)) == tcp_flag::ack,
          "a stale third step: an ACK");
    auto before = h.board.counted();
    check(h.answer(stampedSegment(41095, 701, h.iss1, tcp_flag::ack, 12344)) == 0,
          "again in the same instant: held back");
    h.board.expect(before,
                   {
                     {         "tcp_paws_dropped", 1},
                     {"tcp_out_of_window_limited", 1}
    },
                   "refused, and held back");
    before = h.board.counted();
    check(h.answer(stampedSegment(41095, 701, 0, 0, 12344)) == 0,
          "a segment without a flag with that TSval, in the same instant: held back");
    h.board.expect(before,
                   {
                     {         "tcp_paws_dropped", 1},
                     {"tcp_out_of_window_limited", 1}
    },
                   "refused by PAWS and held back, not dropped for its flags");
    before = h.board.counted();
    check(h.answer(stampedSegment(41095, 701, h.iss1, dataFlags, 12344, piece)) == tcp_flag::ack,
          "a hundred octets with that TSval, in the same instant: an ACK all the same");
    check(h.answer(stampedSegment(41095, 701, h.iss1, tcp_flag::ack | tcp_flag::fin, 12344))
            == tcp_flag::ack,
          "and a FIN");
    h.board.expect(before,
                   {
                     {"tcp_paws_dropped", 2}
    },
                   "both refused, neither held back");
    h.board.tick(500ms);
    before = h.board.counted();
    check(h.answer(stampedSegment(41095, 701, h.iss1, tcp_flag::ack, 12345U + 0x80000001U))
            == tcp_flag::ack,
          "500 ms on, a third step with a TSval 2^31 + 1 ahead - behind it, modulo 2^32: an ACK");
    h.board.expect(before,
                   {
                     {"tcp_paws_dropped", 1}
    },
                   "refused by PAWS");
    h.board.tick(500ms);
    before = h.board.counted();
    check(h.answer(stampedSegment(41095, 701, h.iss1 + 1U, tcp_flag::ack, 12344)) == tcp_flag::rst,
          "an older TSval acknowledging what was never sent: the reset <SEQ=SEG.ACK>, asked first");
    h.board.expect(before,
                   {
                     {"tcp_resets_sent", 1}
    },
                   "not counted as a PAWS refusal");
    check(findHalfOpen(h.board.stack(), 41095, listening) == h.half
            && findConn(h.board.stack(), 41095, listening) == nullptr,
          "none of them made a connection: the handshake waits");
    auto third = stampedSegment(41095, 701, h.iss1, tcp_flag::ack, 12345U + 0x7fffffffU);
    deliver(h.board.stack(), third);
    auto const* c = findConn(h.board.stack(), 41095, listening);
    check(c != nullptr && c->state == TcpState::established
            && findHalfOpen(h.board.stack(), 41095, listening) == nullptr,
          "the third step with a TSval 2^31 - 1 ahead, newer: established");

    StampedHandshake bare{41096};
    if(bare.half == nullptr) { return; }
    auto plain = segment(41096, listening, 701, bare.iss1, tcp_flag::ack, 4096);
    deliver(bare.board.stack(), plain);
    auto const* d = findConn(bare.board.stack(), 41096, listening);
    check(d != nullptr && d->state == TcpState::established,
          "a third step without the option: not judged, established");
}

// A reset to a handshake is never judged by PAWS, as a connection's is not: RFC 7323 section 5.2, "When an <RST>
// segment is received, it MUST NOT be subjected to the PAWS check by verifying an acceptable value in SEG.TSval". Its
// sequence number alone decides: at RCV.NXT it ends the handshake, elsewhere in the window - the right edge included -
// it is challenged, outside it is ignored. The same section RECOMMENDs that a reset sent in answer to a segment carry
// SEG.TSval 0, which is older than the SYN's for half of all clocks: judged, the reset of a peer that follows it ended
// nothing. Linux's request socket does judge it (tcp_check_req: tcp_paws_reject(&tmp_opt, th->rst)).
void testAResetToAHandshakeIsNotJudgedByPaws() {
    std::printf("a reset to a handshake with an older timestamp\n");
    auto const ends = [](std::uint16_t port, std::uint32_t tsVal, std::string const& what) {
        StampedHandshake h{port};
        if(h.half == nullptr) { return; }
        auto const before = h.board.counted();
        check(h.answer(stampedSegment(port, 701, 0, tcp_flag::rst, tsVal)) == 0
                && findHalfOpen(h.board.stack(), port, listening) == nullptr
                && findConn(h.board.stack(), port, listening) == nullptr,
              what + ": the handshake ends, unanswered");
        h.board.expect(before, {}, what + ": no PAWS refusal counted");
    };
    ends(41097, 12344, "a reset at RCV.NXT with a TSval one older than the SYN's");
    ends(41098, 0, "one with TSval 0, as section 5.2 recommends");
    ends(41099, 12345U + 0x80000001U, "one with a TSval 2^31 + 1 ahead - behind, modulo 2^32");

    StampedHandshake h{41089};
    if(h.half == nullptr) { return; }
    std::uint32_t const edge   = 701U + h.half->window;
    auto                before = h.board.counted();
    check(h.answer(stampedSegment(41089, 750, 0, tcp_flag::rst, 12344)) == tcp_flag::ack
            && h.acknowledged() && h.waiting(),
          "a reset in the window with an older TSval: challenged, the handshake waits");
    h.board.expect(before,
                   {
                     {"tcp_challenge_acks", 1}
    },
                   "counted as a challenge, and nothing else");
    before = h.board.counted();
    check(h.answer(stampedSegment(41089, 750, 0, tcp_flag::rst, 12344)) == 0 && h.waiting(),
          "again in the same instant: not challenged");
    h.board.expect(before,
                   {
                     {"tcp_challenge_acks_skipped", 1}
    },
                   "held back by the handshake's limit");
    before = h.board.counted();
    check(h.answer(stampedSegment(41089, edge + 1U, 0, tcp_flag::rst, 12344)) == 0 && h.waiting(),
          "one past the window's right edge: ignored");
    h.board.expect(before,
                   {
                     {"tcp_rst_ignored", 1}
    },
                   "counted as a reset outside the window");
    h.board.tick(500ms);
    before = h.board.counted();
    check(h.answer(stampedSegment(41089, edge, 0, tcp_flag::rst, 12344)) == tcp_flag::ack
            && h.acknowledged(),
          "500 ms on, one at the window's right edge: challenged");
    h.board.expect(before,
                   {
                     {"tcp_challenge_acks", 1}
    },
                   "counted as a challenge too");
}

// A SYN at another ISN to a handshake in the backlog - a peer that started over with a new ISN, or a forger - is
// answered with the ACK the handshake gives a segment it does not take, <SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK>, under its
// limit: Linux's tcp_check_req sends that ACK to one outside the window (tcp_in_window fails: send_ack under
// tcp_oow_rate_limited), RFC 5961 section 4.2 sends it "irrespective of the sequence number". A peer that did start
// over answers it from SYN-SENT with <SEQ=SEG.ACK><CTL=RST> (RFC 9293 section 3.10.7.3) - exactly RCV.NXT, which
// ends the handshake - and its next SYN opens a new one; dropped, its SYNs went unanswered until the old handshake
// gave up (243 s). In the window this stack answers the same where Linux resets and drops the request
// (embryonic_reset) and RFC 9293 section 3.10.7.4 returns to LISTEN: a forger who hits the window ends nothing.
void testASynAtAnotherIsnIsAcknowledged() {
    std::printf("a SYN at another ISN to a handshake\n");
    Board board;
    auto  syn = segment(41090, listening, 700, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    auto const* half = findHalfOpen(board.stack(), 41090, listening);
    check(half != nullptr, "precondition: the handshake waits");
    if(half == nullptr) { return; }
    std::uint32_t const window = half->window;
    std::uint32_t const ours   = (half->iss + 1U).value();
    // Whether a SYN at `seq` drew exactly one frame, the ACK <SEQ=ISS+1><ACK=RCV.NXT>; -1 for no frame at all.
    auto const answer = [&](std::uint32_t seq) {
        auto       other = segment(41090, listening, seq, 0, tcp_flag::syn, 4096);
        auto const sent  = board.link.transmitted;
        board.link.lastFrame.clear();
        deliver(board.stack(), other);
        if(board.link.transmitted == sent) { return -1; }
        auto const s = lastTcpSegment(board.link.lastFrame);
        return board.link.transmitted == sent + 1 && s && s->flags == tcp_flag::ack
                && s->seq == ours && s->ack == 701 && s->payloadSize == 0
               ? 1
               : 0;
    };
    board.tick(600ms);
    auto const deadline = half->rtoDeadline;
    auto       before   = board.counted();
    check(answer(701) == 1, "a SYN at RCV.NXT, in the window: <SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK>");
    board.expect(before,
                 {
                   {"tcp_duplicate_syns", 1}
    },
                 "counted as a SYN in SYN-RECEIVED");
    check(findHalfOpen(board.stack(), 41090, listening) == half && half->rtoDeadline == deadline
            && half->retries == 0 && !half->synAckRepeated,
          "the handshake waits on as it was, its timer too");
    before = board.counted();
    check(answer(5000) == -1, "another, outside the window, in the same instant: held back");
    board.expect(before,
                 {
                   {       "tcp_duplicate_syns", 1},
                   {"tcp_out_of_window_limited", 1}
    },
                 "counted");
    board.tick(500ms);
    check(answer(699) == 1, "500 ms on, one behind the first SYN's ISN: the ACK");
    board.tick(500ms);
    check(answer(701 + window) == 1, "500 ms on, one at the window's right edge: the ACK");
    board.tick(500ms);
    check(answer(400'000) == 1, "500 ms on, one far ahead: the ACK");
    // The peer that started over answers the ACK from SYN-SENT: its reset is numbered by our acknowledgement.
    auto reset = segment(41090, listening, 701, 0, tcp_flag::rst, 0);
    deliver(board.stack(), reset);
    check(findHalfOpen(board.stack(), 41090, listening) == nullptr,
          "its reset at RCV.NXT ends the handshake");
    before = board.counted();
    board.link.lastFrame.clear();
    auto again = segment(41090, listening, 400'000, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), again);
    auto const fresh = lastTcpSegment(board.link.lastFrame);
    check(fresh && fresh->flags == (tcp_flag::syn | tcp_flag::ack) && fresh->ack == 400'001
            && findHalfOpen(board.stack(), 41090, listening) != nullptr,
          "and its SYN at the new ISN opens a new one");
    board.expect(before,
                 {
                   {"tcp_syns_received", 1}
    },
                 "an ordinary SYN to a listener");
}

// A reset at the right edge of a handshake's window, RCV.NXT plus the window its SYN-ACK offered, is in that window:
// challenged, as one inside it is. Linux's tcp_check_req asks tcp_in_window(seq, end_seq, rcv_nxt, rcv_nxt +
// tcp_synack_window(req)), which takes a segment without octets at the right edge ("seq == e_win && seq ==
// end_seq", tcp_minisocks.c), and mainline then challenges a RST not at rcv_nxt (tcp_reqsk_send_challenge_ack,
// "RFC 5961 section 3.2, as clarified by RFC 9293 section 3.10.7.4"); RFC 5961's own RCV.NXT + RCV.WND bound, which
// left it out, ignored it. A reset at the edge that occupies a sequence number (an octet, a FIN, a SYN: Linux's
// end_seq counts all three, tcp_v4_fill_cb), or one past it, is not in the window: ignored.
void testAResetAtTheRightEdgeOfAHandshakesWindowIsChallenged() {
    std::printf("a reset at the right edge of a handshake's window\n");
    Board board;
    auto  syn = segment(41100, listening, 700, 0, tcp_flag::syn, 4096);
    deliver(board.stack(), syn);
    auto const* half = findHalfOpen(board.stack(), 41100, listening);
    check(half != nullptr && half->window > 1, "precondition: a handshake that offered a window");
    if(half == nullptr) { return; }
    std::uint32_t const edge = 701U + half->window;
    auto const          reset =
      [&](std::uint32_t seq, std::size_t octets = 0, std::uint8_t flags = tcp_flag::rst) {
          auto const payload = bytes(octets);
          auto r = segment(41100, listening, seq, 0, flags, 0, std::span<std::byte const>{payload});
          deliver(board.stack(), r);
      };
    auto before = board.counted();
    reset(edge);
    board.expect(before,
                 {
                   {"tcp_challenge_acks", 1}
    },
                 "a reset at RCV.NXT + the window: challenged");
    check(findHalfOpen(board.stack(), 41100, listening) == half, "and the handshake waits on");
    board.tick(500ms);
    before = board.counted();
    reset(edge + 1U);
    board.expect(before,
                 {
                   {"tcp_rst_ignored", 1}
    },
                 "one past it: ignored");
    before = board.counted();
    reset(edge, 1);
    board.expect(before,
                 {
                   {"tcp_rst_ignored", 1}
    },
                 "one at the edge with an octet: ignored");
    before = board.counted();
    reset(edge, 0, tcp_flag::rst | tcp_flag::fin);
    board.expect(before,
                 {
                   {"tcp_rst_ignored", 1}
    },
                 "one at the edge with a FIN, which occupies a sequence number: ignored");
    before = board.counted();
    reset(edge, 0, tcp_flag::rst | tcp_flag::syn);
    board.expect(before,
                 {
                   {"tcp_rst_ignored", 1}
    },
                 "one at the edge with a SYN: ignored");
    before = board.counted();
    reset(edge - 1U);
    board.expect(before,
                 {
                   {"tcp_challenge_acks", 1}
    },
                 "one just inside it: challenged");
    board.tick(500ms);
    before = board.counted();
    auto withAck
      = segment(41100, listening, edge, (half->iss + 1U).value(), tcp_flag::rst | tcp_flag::ack, 0);
    deliver(board.stack(), withAck);
    board.expect(before,
                 {
                   {"tcp_challenge_acks", 1}
    },
                 "one at the edge with an ACK, which occupies no sequence number: challenged");
    check(findHalfOpen(board.stack(), 41100, listening) == half, "and the handshake still waits");
}

void testASegmentThereIsNoPacketForIsCounted() {
    std::printf("no packet for a segment\n");
    Board                           board;
    auto*                           c    = board.accepted();
    auto const                      data = bytes(100);
    std::vector<Packet<FuzzTraits>> held;
    while(auto packet = board.stack().pool.allocate(200)) { held.push_back(std::move(packet)); }
    auto const before = board.counted();
    (void)c->send(std::span<std::byte const>{data});
    board.stack().tcp.service(FuzzClock::now());
    board.expect(
      before,
      {
        {"packet_pool_exhausted", 1},
        {"tcp_send_backpressure", 1},
        { "tcp_segments_refused", 1}
    },
      "a data segment with the pool empty: the pool, the sender's backpressure and the segment "
      "that did not leave");
}

// "Data segments transmitted, retransmits included" - and neither the timer's retransmission nor the repair of a
// hole was counted. Here the peer permits selective acknowledgement, the first segment of a flight is lost, and
// the peer says so: the hole is repaired out of the scoreboard.
void testARepairOfAHoleIsASegmentSent() {
    std::printf("repairs are segments sent\n");
    Board board;
    auto& stack = board.stack();
    // MSS 300 (RFC 9293 section 3.7.1: kind 2, length 4), SACK permitted (RFC 2018 section 2: kind 4, length 2).
    std::array<std::byte, 6> const offer{std::byte{2},
                                         std::byte{4},
                                         std::byte{0x01},
                                         std::byte{0x2c},
                                         std::byte{4},
                                         std::byte{2}};
    auto syn = segmentWithOptions(41500, listening, 1000, 0, tcp_flag::syn, 65535, offer);
    deliver(stack, syn);
    auto const next = NetFuzz::halfOpenAck(stack, 41500);
    if(!next) {
        check(false, "precondition: the handshake waits");
        return;
    }
    auto third = segment(41500, listening, 1001, *next, tcp_flag::ack, 65535);
    deliver(stack, third);
    auto* c = findConn(stack, 41500, listening);
    if(c == nullptr || c->mss != 300) {
        check(false, "precondition: a connection with segments of 300 octets");
        return;
    }
    auto const data = bytes(1200);
    (void)c->send(std::span<std::byte const>{data});
    stack.tcp.service(FuzzClock::now());
    auto const una    = c->sndUna.value();
    auto const flight = c->sndNxt.value() - una;
    check(flight >= 600 && flight % 300 == 0, "precondition: two segments or more are in flight");

    // RFC 2018 section 3: kind 5, length 10 for one block - its left edge and the one past its right edge.
    std::vector<std::byte> option{std::byte{5}, std::byte{10}};
    for(std::uint32_t const edge : {una + 300, una + flight}) {
        for(int shift = 24; shift >= 0; shift -= 8) {
            option.push_back(static_cast<std::byte>((edge >> shift) & 0xff));
        }
    }
    auto const before = board.counted();
    // The first segment is lost; everything behind it arrived, and the peer says so three times.
    for(int i = 0; i < 3; ++i) {
        auto duplicate
          = segmentWithOptions(41500, listening, 1001, una, tcp_flag::ack, 65535, option);
        deliver(stack, duplicate);
        stack.tcp.service(FuzzClock::now());
    }
    auto const moved = board.movedSince(before);
    auto const of    = [&](std::string_view name) {
        auto const found = moved.find(name);
        return found == moved.end() ? 0U : found->second;
    };
    check(of("tcp_fast_retransmits") == 1 && of("tcp_sack_retransmits") == 1,
          "precondition: the hole is repaired once, out of the scoreboard - moved: " + text(moved));
    check(of("tcp_segments_sent") == 1, "and that repair is a segment sent");
}

void testARetransmissionIsASegmentSent() {
    std::printf("segments sent\n");
    Board      board;
    auto*      c      = board.accepted();
    auto const data   = bytes(100);
    auto       before = board.counted();
    (void)c->send(std::span<std::byte const>{data});
    board.stack().tcp.service(FuzzClock::now());
    board.expect(before,
                 {
                   {"tcp_segments_sent", 1}
    },
                 "a data segment: one sent");
    // Nobody acknowledges it.
    before = board.counted();
    for(int i = 0; i < 40 && board.movedSince(before).empty(); ++i) { board.tick(100ms); }
    board.expect(before,
                 {
                   {"tcp_retransmit_timeouts", 1},
                   {      "tcp_segments_sent", 1}
    },
                 "the timer sends it again: a timeout, and one more segment sent");
}

}   // namespace

int main() {
    std::printf("what TCP discards, counted\n");
    // Once for each place the peer's sequence numbers may lie, over IPv4 and over IPv6 (TcpPeerShift.hpp).
    forEachPeerShiftAndFamily([] {
        testADuplicateAndASegmentBeyondTheWindowAreCounted();
        testASegmentWithAnUnacceptableAckIsDroppedWithAllItCarries();
        testAnAcknowledgementWithinTheLargestWindowIsAcceptable();
        testASegmentOutsideTheWindowLeavesTheSendSideAlone();
        testARepeatThatEndsAtRcvNxtIsTakenForItsAcknowledgement();
        testAnAcknowledgementTheLinkRefusedLeavesRcvWup();
        testAThirdStepOutsideTheWindowEstablishesNothing();
        testASynAndAResetOutsideTheWindowKeepTheirAnswers();
        testAZeroWindowStillTakesValidAcknowledgements();
        testAZeroWindowTakesTheAcknowledgementOfARepeatReachingIntoIt();
        testAProbeIntoAShutWindowThatReopensOursIsProgress();
        testTheAnswerToAnEmptySegmentOutsideTheWindowIsRateLimited();
        testASegmentOutsideTheWindowWithoutTheAckBitIsAnswered();
        testFlagsNoStateAcceptsAreCounted();
        testASegmentForNoConnectionIsCounted();
        testASegmentFromOrToPortZeroIsDropped();
        testAResetThatIsNotObeyedIsCounted();
        testAHandshakeNobodyCompletesIsCounted();
        testAPathMtuReportThatChangesNothingIsCounted();
        testAFinAheadAndDataAfterTheEndAreCounted();
        testDataParkedBehindTheFinIsNotDelivered();
        testASecondFinIsNotTaken();
        testARepeatedFinIsADuplicateNotAFinPastTheEnd();
        testAFinOnTheLastOctetReceivedEndsNothing();
        testARepeatUpToRcvNxtAfterTheFinIsAnswered();
        testTheAcknowledgementOfOurFinInLastAckEndsTheSegment();
        testOldDataWithAFinInSequenceIsADuplicateAndTheEnd();
        testTheFinOfTheSegmentThatFillsTheHoleComesFirst();
        testWhatTheLayersBelowDoNotTakeIsCounted();
        testASegmentThatWaitsForTheNeighbourIsSentOnce();
        testATimeoutLeavesAParkedCopyAlone();
        testARetransmissionIsASegmentSent();
        testAHandshakeChallengesOnceAnInterval();
        testAHandshakeAnswersOnceAnIntervalOutsideItsWindow();
        testAHandshakeAnswersASegmentOutsideItsWindowWithoutTheAckBit();
        testAHandshakeAnswersARepeatedSynWithItsSynAck();
        testASegmentThereIsNoPacketForIsCounted();
        testAChallengeForAHandshakeCarriesItsTimestamp();
        testARepeatedSynIsAnsweredWithTheFirstEcho();
        testARepeatedSynRestartsTheHandshakesTimer();
        testARepeatedSynWithAnOlderTimestampIsAcknowledged();
        testEverySegmentToAHandshakeIsJudgedByPaws();
        testAResetToAHandshakeIsNotJudgedByPaws();
        testASynAtAnotherIsnIsAcknowledged();
        testAResetAtTheRightEdgeOfAHandshakesWindowIsChallenged();
        testARepairOfAHoleIsASegmentSent();
        testASynToTheUnspecifiedAddressIsDiscarded();
        testAResetThatCannotLeaveCostsNothing();
    });
    testASynThatIsNotBetweenTwoHostsIsDiscarded();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

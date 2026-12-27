// A reset at the right edge of the right-most SACK block resets the connection, as one at RCV.NXT does.
//
// RFC 5961 section 3.2 resets at RCV.NXT alone, challenges a reset anywhere else in the window and drops one outside
// it. Linux resets at one more number (tcp_validate_incoming, "RFC 5961 3.2 (extend to match against (RCV.NXT - 1)
// after a FIN and SACK too if available)"): the furthest end of the SACK blocks it keeps, where SACK is agreed - once
// its first step (tcp_sequence) has taken the segment, which a reset at RCV.NXT + RCV.WND passes and one beyond it
// does not. The number matters to a sender that gives up: it resets at the highest it sent (Tcp::sendRstFor,
// SND.MAX), and a receiver that has SACKed all of that but a hole finds the reset at the end of its right-most block -
// with its ring out of room, at the right edge of the window, where this stack dropped it unanswered
// (tcp_rst_ignored): the sender had given up, and the receiver's connection stayed open until its own retransmission
// limit, user timeout or keepalive ended it.
//
// Where no rule resets, a reset is challenged in the window Linux's tcp_sequence has - from RCV.WUP to RCV.NXT +
// RCV.WND, both ends in - and ignored outside it (testTheRightEdgeOfTheWindow and the tests after it).
//
// The peer is the test (TcpLossBoard.hpp); the board's ring holds 1200 octets, so its window is 1200 until data waits
// in it unread.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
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
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// A ring of 1200 octets, and room in the out-of-order table and the pool for every segment here.
struct Edge : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 2,
                                      .listeners   = 2,
                                      .rxBytes     = 1200,
                                      .txBytes     = 1024,
                                      .oooBlocks   = 8};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// The same stack built without SACK (RFC 2018): it offers none, reports none.
struct EdgeWithoutSack : Edge {
    static constexpr TcpFeatures features{.sack = false};
};

constexpr std::uint32_t ring = 1200;

// The peer's `size` octets from octet `at` of its stream on, acknowledging `ack` of ours, with `flags`.
template<typename Board>
void peer(Board&        board,
          std::uint32_t at,
          std::size_t   size,
          std::uint32_t ack,
          std::uint8_t  flags = tcp_flag::ack) {
    std::vector<std::byte> const payload(size, std::byte{0x5a});
    board.peerNext
      = std::max(board.peerNext,
                 at + static_cast<std::uint32_t>(size) + ((flags & tcp_flag::fin) != 0 ? 1U : 0U));
    auto arriving = segment(peerPort, listening, 1001 + at, ack, flags, 65535, payload);
    deliver(board.stack, arriving);
    board.stack.tcp.service(FuzzClock::now());
}

// What the board did with a reset numbered at octet `at` of the peer's stream (RST alone, as a sender that gives up
// without anything to acknowledge sends it; Tcp::sendRstFor adds the ACK, which changes nothing here).
enum class Answer : std::uint8_t {
    reset,        // closed, as the peer asked, and nothing sent
    challenged,   // open, one challenge ACK at RCV.NXT (RFC 5961 section 3.2)
    ignored,      // open, nothing sent, tcp_rst_ignored
    other,
};

template<typename Board,
         typename Conn>
[[nodiscard]] Answer resetAt(Board&        board,
                             Conn*         c,
                             std::uint32_t at) {
    // A challenge ACK a connection every tcpOutOfWindowAckInterval: the last one lies that far back.
    FuzzClock::advance(Board::Traits::tcpOutOfWindowAckInterval);
    auto const ignored    = board.stats().tcpRstIgnored;
    auto const challenges = board.stats().tcpChallengeAcks;
    auto const state      = c->state;
    auto const next       = asPeerCounts(c->rcvNxt);
    board.sent.clear();
    auto rst = segment(peerPort, listening, 1001 + at, 0, tcp_flag::rst, 0);
    // Judged as it arrives: the service that would follow could send what a timer has due by then.
    deliver(board.stack, rst);
    bool const quiet = board.sent.empty() && board.stats().tcpChallengeAcks == challenges;
    if(c->state == TcpState::closed && c->reason() == TcpCloseReason::peerRst && quiet
       && board.stats().tcpRstIgnored == ignored)
    {
        return Answer::reset;
    }
    if(c->state != state) { return Answer::other; }
    if(quiet && board.stats().tcpRstIgnored == ignored + 1) { return Answer::ignored; }
    if(board.stats().tcpChallengeAcks == challenges + 1 && board.stats().tcpRstIgnored == ignored
       && board.sent.size() == 1 && board.sent.back().flags == tcp_flag::ack
       && board.sent.back().ack == next - 1001U)
    {
        return Answer::challenged;
    }
    return Answer::other;
}

[[nodiscard]] char const* named(Answer answer) {
    switch(answer) {
    case Answer::reset:      return "reset";
    case Answer::challenged: return "challenged";
    case Answer::ignored:    return "ignored";
    case Answer::other:      return "something else";
    }
    return "?";
}

void expect(Answer             got,
            Answer             wanted,
            std::string const& what) {
    check(got == wanted, what + " (" + named(got) + ")");
}

using Blocks = std::vector<std::pair<std::uint32_t, std::uint32_t>>;

// The SACK blocks of the board's last segment, as octets of the peer's stream.
template<typename Board>
[[nodiscard]] Blocks lastBlocks(Board const& board) {
    if(board.sent.empty()) { return {}; }
    return board.sent.back().blocks;
}

// A second peer's connection, from `port`, offering SACK as the first: its SYN, then the third step.
template<typename Board>
[[nodiscard]] auto* acceptedFrom(Board&        board,
                                 std::uint16_t port) {
    // The MSS (RFC 9293 section 3.7.1: kind 2, length 4), SACK permitted (RFC 2018 section 2: kind 4, length 2).
    std::vector<std::byte> const offer{std::byte{2},
                                       std::byte{4},
                                       std::byte{segment_ >> 8},
                                       std::byte{segment_ & 0xff},
                                       std::byte{4},
                                       std::byte{2}};
    auto syn = segmentWithOptions(port, listening, 1000, 0, tcp_flag::syn, 65535, offer);
    deliver(board.stack, syn);
    auto const next  = NetFuzz::halfOpenAck(board.stack, port);
    auto       third = segment(port, listening, 1001, next.value_or(0), tcp_flag::ack, 65535);
    deliver(board.stack, third);
    return findConn(board.stack, port, listening);
}

// One block parked behind a hole, well inside the window: its right edge resets, one octet either side of it is a
// reset in the window like any other - challenged.
template<typename Board>
void testTheEdgeOfTheOnlyBlock() {
    std::printf("one block, inside the window\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();
    peer(board, 300, 300, ours);
    check(lastBlocks(board) == Blocks{{300, 600}}, "precondition: octets 300 to 600 reported (RFC 2018)");
    expect(resetAt(board, c, 599),
           Answer::challenged,
           "a reset one octet short of the block's end is challenged");
    expect(resetAt(board, c, 601),
           Answer::challenged,
           "a reset one octet past the block's end is challenged");
    expect(resetAt(board, c, 600),
           Answer::reset,
           "a reset at the block's right edge resets the connection");
}

// Two connections, each with a block of its own: one's block is no edge of the other's.
template<typename Board>
void testAnotherConnectionsBlock() {
    std::printf("another connection's block\n");
    Board board;
    auto* c     = board.accepted();
    auto* other = acceptedFrom(board, peerPort + 1);
    if(c == nullptr || other == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    std::vector<std::byte> const payload(300, std::byte{0x5a});
    auto                         far = segment(peerPort + 1,
                                               listening,
                                               1001 + 600,
                                               other->sndNxt.value(),
                                               tcp_flag::ack,
                                               65535,
                                               payload);
    deliver(board.stack, far);
    peer(board, 300, 300, c->sndNxt.value());
    check(lastBlocks(board) == Blocks{{300, 600}}, "precondition: octets 300 to 600 reported");
    expect(resetAt(board, c, 900),
           Answer::challenged,
           "a reset at the end of the other connection's block is challenged");
    expect(resetAt(board, c, 600),
           Answer::reset,
           "a reset at its own block's end resets the connection");
}

// Two blocks, the nearer one the newer: the option names it first (RFC 2018 section 4), and its end is a number in
// the window like any other. The right-most block's end resets.
template<typename Board>
void testTheRightmostBlockNotTheNewest() {
    std::printf("two blocks, the right-most one older\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();
    peer(board, 600, 150, ours);
    peer(board, 150, 150, ours);
    check(lastBlocks(board) == Blocks{{150, 300}, {600, 750}},
          "precondition: 150 to 300 reported first, then 600 to 750");
    expect(resetAt(board, c, 300),
           Answer::challenged,
           "a reset at the newer, nearer block's end is challenged");
    expect(resetAt(board, c, 750),
           Answer::reset,
           "a reset at the right-most block's end resets the connection");
}

// More blocks than the option carries: three a segment beside room for timestamps, the newest first
// (TcpOutOfOrder::collectSackBlocks). The right-most block, the oldest, was reported when it came and is held still;
// its edge resets though the last acknowledgement no longer names it.
template<typename Board>
void testTheRightmostBlockTheOptionNoLongerCarries() {
    std::printf("four blocks, the option carries three\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();
    peer(board, 1000, 100, ours);
    for(std::uint32_t const at : {300U, 500U, 700U}) { peer(board, at, 100, ours); }
    check(lastBlocks(board) == Blocks{{700, 800}, {500, 600}, {300, 400}},
          "precondition: the three newest blocks reported, 1000 to 1100 not");
    expect(resetAt(board, c, 800),
           Answer::challenged,
           "a reset at the end of the furthest block reported is challenged");
    expect(resetAt(board, c, 1100),
           Answer::reset,
           "a reset at the end of the furthest block held resets the connection");
}

// The shape a sender that gives up meets: the ring holds 600 octets the application has not read, the window is the
// other 600, and the peer's last 300 wait behind a hole of 300 - SACKed. The block's end is the window's right edge,
// RCV.NXT + RCV.WND, and there the peer's reset is (SND.MAX).
template<typename Board>
void testTheRightEdgeOfAFullWindow() {
    std::printf("the block ends at the window's right edge\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();
    peer(board, 0, 300, ours);
    peer(board, 300, 300, ours);
    peer(board, 900, 300, ours);
    check(lastBlocks(board) == Blocks{{900, ring}} && asPeerCounts(c->rcvAdv) == 1001 + ring,
          "precondition: 900 to 1200 reported, and 1200 is the window's right edge");
    expect(resetAt(board, c, ring + 1),
           Answer::ignored,
           "a reset one octet past the right edge is ignored");
    expect(resetAt(board, c, ring - 1),
           Answer::challenged,
           "a reset one octet short of the right edge is challenged");
    expect(resetAt(board, c, ring),
           Answer::reset,
           "a reset at the right edge, the block's end, resets the connection");
}

// The peer's FIN on the segment parked behind the hole, kept with it (TcpOutOfOrder::keepFin). A FIN takes a sequence
// number, and Linux's SACK block runs past it: tcp_data_queue_ofo takes the block's end from the segment's end_seq,
// which counts the FIN (tcp_v4_fill_cb). A peer that closed and then gave up resets at the highest it sent, one past
// its FIN (sendRstFor: SND.NXT counts the FIN) - that number resets; the FIN's own, inside Linux's block, is
// challenged.
template<typename Board>
void testTheEdgeOfABlockThatEndsWithTheFin() {
    std::printf("the right-most block ends with the peer's FIN\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();
    peer(board, 300, 300, ours, tcp_flag::ack | tcp_flag::fin);
    bool kept = false;
    for(auto const& block : board.stack.tcp.outOfOrder().blocks()) {
        kept = kept
            || (block.owner == c && block.fin && asPeerCounts(block.seq + block.len) == 1001 + 600);
    }
    check(lastBlocks(board) == Blocks{{300, 600}} && kept,
          "precondition: octets 300 to 600 reported, the FIN at 600 kept with them");
    expect(resetAt(board, c, 599),
           Answer::challenged,
           "a reset one octet short of the FIN is challenged");
    expect(resetAt(board, c, 600),
           Answer::challenged,
           "a reset at the FIN's own number is challenged");
    expect(resetAt(board, c, 601),
           Answer::reset,
           "a reset one past the FIN, the peer's SND.NXT, resets the connection");
}

// A segment whose first octet is in the window and whose last lie past its right edge is parked whole. Its end is
// no number the first step takes a segment without octets at (Linux's tcp_sequence asks before the reset rule): a
// reset there is outside the window, ignored.
template<typename Board>
void testABlockPastTheRightEdge() {
    std::printf("a block that runs past the window's right edge\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();
    peer(board, 0, 300, ours);
    peer(board, 300, 300, ours);
    peer(board, 1000, 300, ours);
    check(lastBlocks(board) == Blocks{{1000, 1300}} && asPeerCounts(c->rcvAdv) == 1001 + ring,
          "precondition: 1000 to 1300 reported, the window's right edge at 1200");
    expect(resetAt(board, c, 1300),
           Answer::ignored,
           "a reset at the end of a block past the window is ignored");
    expect(resetAt(board, c, ring),
           Answer::challenged,
           "a reset at the window's right edge, no block's end, is challenged");
    // The application reads 100 octets: the ring's room, 700, reaches past the edge last offered, which is not
    // offered again for less than a segment (RFC 9293 section 3.8.6.2.2). The first step takes a segment without
    // octets up to RCV.NXT plus that room (Tcp::receiveWindow, Tcp::acceptability), and the reset rule asks the same
    // window: the block's end is inside it now.
    std::vector<std::byte> read(100);
    bool const             took = stream.receive(std::span<std::byte>{read}).size() == read.size();
    board.stack.tcp.service(FuzzClock::now());
    check(took && asPeerCounts(c->rcvAdv) == 1001 + ring && c->rx.freeSpace() == 700,
          "precondition: 100 octets read, the edge last offered still at 1200, the room 700");
    expect(resetAt(board, c, 1300),
           Answer::reset,
           "a reset at the block's end, inside the room taken now, resets the connection");
}

// No SACK agreed - the peer did not permit it, or the stack has none: the parked data is reported by no block, and
// a reset at its end is one in the window like any other - at the window's right edge too (tcp_sequence takes it).
template<typename Board>
void testNoSackNoEdge(bool peerPermits) {
    std::printf("no SACK agreed (%s)\n",
                peerPermits ? "the stack has none" : "the peer did not permit it");
    {
        Board board;
        auto* c = board.accepted(peerPermits);
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        std::uint32_t const ours = c->sndNxt.value();
        peer(board, 300, 300, ours);
        check(!board.sent.empty() && board.sent.back().ack == 0 && lastBlocks(board).empty(),
              "precondition: the hole acknowledged, no block reported");
        expect(resetAt(board, c, 600),
               Answer::challenged,
               "a reset at the parked data's end is challenged");
    }
    {
        Board board;
        auto* c = board.accepted(peerPermits);
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        std::uint32_t const ours = c->sndNxt.value();
        peer(board, 0, 300, ours);
        peer(board, 300, 300, ours);
        peer(board, 900, 300, ours);
        check(asPeerCounts(c->rcvAdv) == 1001 + ring,
              "precondition: 1200 is the window's right edge");
        expect(resetAt(board, c, ring),
               Answer::challenged,
               "a reset at the right edge, where the parked data ends, is challenged");
    }
}

// Our FIN is out and not acknowledged (FIN-WAIT-1), or acknowledged (FIN-WAIT-2): the peer still sends, and what it
// sends behind a hole is parked and reported as in ESTABLISHED.
template<typename Board>
void testTheEdgeAfterOurFin(bool finAcknowledged) {
    std::printf("%s\n", finAcknowledged ? "FIN-WAIT-2" : "FIN-WAIT-1");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    stream.close();
    board.stack.tcp.service(FuzzClock::now());
    std::uint32_t const ours = finAcknowledged ? c->sndNxt.value() : c->sndNxt.value() - 1U;
    if(finAcknowledged) { board.acknowledge(ours); }
    check(c->state == (finAcknowledged ? TcpState::finWait2 : TcpState::finWait1),
          finAcknowledged ? "precondition: FIN-WAIT-2" : "precondition: FIN-WAIT-1");
    peer(board, 300, 300, ours);
    check(lastBlocks(board) == Blocks{{300, 600}}, "precondition: octets 300 to 600 reported");
    expect(resetAt(board, c, 599),
           Answer::challenged,
           "a reset one octet short of the block's end is challenged");
    expect(resetAt(board, c, 600),
           Answer::reset,
           "a reset at the block's right edge resets the connection");
}

// The window a reset is judged in, with no data parked: the first step's for a segment without octets (Linux's
// tcp_sequence, asked before tcp_validate_incoming's reset rule) - from RCV.WUP to RCV.NXT + RCV.WND, both ends in.
// RFC 5961 section 3.2 drops a reset at RCV.NXT + RCV.WND ("RCV.NXT < SEG.SEQ < RCV.NXT+RCV.WND" is challenged); Linux
// challenges it, and so does this stack: a sender whose last octets filled the window resets at its SND.MAX, the
// right edge, and the challenge it draws is answered with a reset at RCV.NXT (RFC 9293 section 3.10.7.1), which ends
// the connection. Dropped, the connection stayed open until its own retransmission limit or user timeout.
template<typename Board>
void testTheRightEdgeOfTheWindow(bool peerPermits) {
    std::printf("the window's right edge (%s)\n", peerPermits ? "SACK agreed" : "no SACK");
    Board board;
    auto* c = board.accepted(peerPermits);
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    check(asPeerCounts(c->rcvAdv) == 1001 + ring && asPeerCounts(c->rcvWup) == 1001,
          "precondition: nothing received, 1200 the window's right edge");
    expect(resetAt(board, c, ring + 1),
           Answer::ignored,
           "a reset one octet past the right edge is ignored");
    expect(resetAt(board, c, ring),
           Answer::challenged,
           "a reset at the right edge, RCV.NXT + RCV.WND, is challenged");
    expect(resetAt(board, c, ring - 1),
           Answer::challenged,
           "a reset one octet short of it is challenged");
    expect(resetAt(board, c, 0), Answer::reset, "a reset at RCV.NXT resets the connection");
}

// The right edge after data that fills the ring: the window is shut, its right edge RCV.NXT, and a reset one past it
// is ignored (tcp_receive_window 0: tcp_sequence drops anything after RCV.NXT).
template<typename Board>
void testTheRightEdgeOfAShutWindow() {
    std::printf("the right edge of a shut window\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();
    for(std::uint32_t at = 0; at < ring; at += segment_) { peer(board, at, segment_, ours); }
    check(asPeerCounts(c->rcvNxt) == 1001 + ring && asPeerCounts(c->rcvAdv) == 1001 + ring
            && c->rx.freeSpace() == 0,
          "precondition: 1200 octets unread, the window shut at RCV.NXT");
    expect(resetAt(board, c, ring + 1),
           Answer::ignored,
           "a reset one octet past RCV.NXT is ignored");
    expect(resetAt(board, c, ring), Answer::reset, "a reset at RCV.NXT resets the connection");
}

// Behind RCV.NXT: octets taken whose acknowledgement waits (a delayed ACK), so RCV.WUP - the RCV.NXT of the last
// acknowledgement sent - lies behind RCV.NXT. A reset from RCV.WUP on is in the window Linux's tcp_sequence has (it
// drops only what ends before rcv_wup) and is challenged, as the first step takes the peer's other segments from
// there (Tcp::acceptability); one behind RCV.WUP is ignored. RFC 5961 section 3.2 drops each one behind RCV.NXT.
template<typename Board>
void testBehindRcvNxt(std::uint32_t      at,
                      Answer             wanted,
                      std::string const& what) {
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    peer(board, 0, segment_, c->sndNxt.value());
    check(asPeerCounts(c->rcvNxt) == 1001 + segment_ && asPeerCounts(c->rcvWup) == 1001,
          "precondition: 300 octets taken, their acknowledgement delayed: RCV.WUP 0, RCV.NXT 300");
    expect(resetAt(board, c, at), wanted, what);
}

// A reset at the right edge is challenged under the connection's limit, as every challenge is
// (Tcp::sendChallengeAck): one each tcpOutOfWindowAckInterval, the rest counted and not sent.
template<typename Board>
void testTheRightEdgeIsChallengedUnderTheLimit() {
    std::printf("the right edge, under the limit\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    expect(resetAt(board, c, ring), Answer::challenged, "a reset at the right edge is challenged");
    auto const challenges = board.stats().tcpChallengeAcks;
    auto const skipped    = board.stats().tcpChallengeAcksSkipped;
    board.sent.clear();
    FuzzClock::advance(Board::Traits::tcpOutOfWindowAckInterval - 1ms);
    auto again = segment(peerPort, listening, 1001 + ring, 0, tcp_flag::rst, 0);
    deliver(board.stack, again);
    check(board.sent.empty() && board.stats().tcpChallengeAcks == challenges
            && board.stats().tcpChallengeAcksSkipped == skipped + 1
            && c->state == TcpState::established,
          "another one a millisecond short of the interval: not answered, counted, the connection "
          "open");
    FuzzClock::advance(1ms);
    auto later = segment(peerPort, listening, 1001 + ring, 0, tcp_flag::rst, 0);
    deliver(board.stack, later);
    check(board.sent.size() == 1 && board.stats().tcpChallengeAcks == challenges + 1
            && board.stats().tcpChallengeAcksSkipped == skipped + 1,
          "one the interval after the first: challenged");
}

}   // namespace

int main() {
    std::printf("TCP takes a reset at the right edge of its right-most SACK block\n");
    forEachPeerShiftAndFamily([] {
        testTheEdgeOfTheOnlyBlock<LossBoard<Edge>>();
        testTheRightmostBlockNotTheNewest<LossBoard<Edge>>();
        testAnotherConnectionsBlock<LossBoard<Edge>>();
        testTheRightmostBlockTheOptionNoLongerCarries<LossBoard<Edge>>();
        testTheRightEdgeOfAFullWindow<LossBoard<Edge>>();
        testTheEdgeOfABlockThatEndsWithTheFin<LossBoard<Edge>>();
        testABlockPastTheRightEdge<LossBoard<Edge>>();
        testNoSackNoEdge<LossBoard<Edge>>(false);
        testNoSackNoEdge<LossBoard<EdgeWithoutSack>>(true);
        testTheEdgeAfterOurFin<LossBoard<Edge>>(false);
        testTheEdgeAfterOurFin<LossBoard<Edge>>(true);
        testTheRightEdgeOfTheWindow<LossBoard<Edge>>(true);
        testTheRightEdgeOfTheWindow<LossBoard<Edge>>(false);
        testTheRightEdgeOfTheWindow<LossBoard<EdgeWithoutSack>>(true);
        testTheRightEdgeOfAShutWindow<LossBoard<Edge>>();
        std::printf("behind RCV.NXT\n");
        testBehindRcvNxt<LossBoard<Edge>>(0,
                                          Answer::challenged,
                                          "a reset at RCV.WUP is challenged");
        testBehindRcvNxt<LossBoard<Edge>>(150,
                                          Answer::challenged,
                                          "a reset between RCV.WUP and RCV.NXT is challenged");
        testBehindRcvNxt<LossBoard<Edge>>(segment_ - 1,
                                          Answer::challenged,
                                          "a reset one octet short of RCV.NXT is challenged");
        testBehindRcvNxt<LossBoard<Edge>>(0xffffffffU,
                                          Answer::ignored,
                                          "a reset one octet behind RCV.WUP is ignored");
        // The right edge is RCV.NXT + RCV.WND, not RCV.WUP + RCV.WND: 300 taken, 900 of room, the edge at 1200.
        testBehindRcvNxt<LossBoard<Edge>>(
          ring,
          Answer::challenged,
          "a reset at RCV.NXT + RCV.WND, its ACK delayed, is challenged");
        testBehindRcvNxt<LossBoard<Edge>>(
          ring + 1,
          Answer::ignored,
          "a reset one past RCV.NXT + RCV.WND, its ACK delayed, is ignored");
        testTheRightEdgeIsChallengedUnderTheLimit<LossBoard<Edge>>();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

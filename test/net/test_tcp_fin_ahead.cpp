// A FIN that comes ahead of data still missing is kept with the data of its segment, and taken when the hole before
// it is filled.
//
// RFC 9293 section 3.10.7.4 holds a segment that begins beyond RCV.NXT for later processing (SHLD-31) - all of it.
// The stack held the data in the out-of-order table and dropped the FIN (tcp_rx_fin_out_of_order: "the peer sends it
// again"). The peer does, but only when its timer runs out: the hole is filled, the acknowledgement stops one octet
// short of the end, and nothing else is in flight - Linux sends the FIN again some 200 ms later (its tail loss probe
// for a lone segment), a peer with RFC 6298's floor of one second after a second, and the connection's end waits that
// long. A wire that holds a fifth of the frames back for 3 ms did it to a fifth of the closes; the loss of the
// segment before the FIN does it as well. Linux keeps a FIN in its out-of-order queue (tcp_ofo_queue). Now the
// parked block that ends at it keeps it (TcpOutOfOrder::keepFin), and the drain that delivers the block's last
// octet hands it on.
//
// The peer is the test (TcpLossBoard.hpp), its segments 300 octets.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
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

// A ring of its own, roomy enough for every segment here.
struct Roomy : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 2,
                                      .listeners   = 2,
                                      .rxBytes     = 4096,
                                      .txBytes     = 4096,
                                      .oooBlocks   = 4};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// The receive and the transmit ring of a connection draw on one arena of eight blocks: what one holds the other
// cannot have (as in test_tcp_no_renege).
struct Shared : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                = 2,
                                      .listeners                  = 2,
                                      .rxBytes                    = 4096,
                                      .txBytes                    = 4096,
                                      .oooBlocks                  = 4,
                                      .arenaBlocks                = 8,
                                      .arenaBlockBytes            = 512,
                                      .arenaReservedBlocksPerConn = 1,
                                      .arenaReservingConnections  = 2,
                                      .arenaFloorBlocks           = 0};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

constexpr std::uint8_t withFin = tcp_flag::ack | tcp_flag::fin;

// The octet at `at` of the peer's stream: what the application has to read there.
[[nodiscard]] constexpr std::byte octet(std::uint32_t at) {
    return static_cast<std::byte>((at * 7U + 3U) & 0xffU);
}

// The peer's `size` octets from octet `at` on, acknowledging `ack` of ours, with `flags`.
template<typename Board>
void peer(Board&        board,
          std::uint32_t at,
          std::size_t   size,
          std::uint32_t ack,
          std::uint8_t  flags = tcp_flag::ack) {
    std::vector<std::byte> payload(size);
    for(std::size_t index = 0; index < size; ++index) {
        payload[index] = octet(at + static_cast<std::uint32_t>(index));
    }
    // Its SND.NXT, where its acknowledgements go out from (LossBoard::acknowledge).
    board.peerNext
      = std::max(board.peerNext,
                 at + static_cast<std::uint32_t>(size) + ((flags & tcp_flag::fin) != 0 ? 1U : 0U));
    auto arriving = segment(peerPort, listening, 1001 + at, ack, flags, 65535, payload);
    deliver(board.stack, arriving);
    board.stack.tcp.service(FuzzClock::now());
}

// What the application reads: exactly `count` octets, in order, and then the end of the stream.
template<typename Stream>
[[nodiscard]] bool readsInOrderToTheEnd(Stream&     stream,
                                        std::size_t count) {
    std::vector<std::byte> read(count + 600);
    std::size_t            got = 0;
    for(int round = 0; round < 10; ++round) {
        got += stream.receive(std::span<std::byte>{read}.subspan(got)).size();
    }
    bool intact = got == count;
    for(std::size_t index = 0; intact && index < got; ++index) {
        intact = read[index] == octet(static_cast<std::uint32_t>(index));
    }
    return intact && stream.peerClosed();
}

// The peer acknowledges all that was sent: the arena has its blocks again.
template<typename Board,
         typename Connection>
[[nodiscard]] bool allAcknowledged(Board&      board,
                                   Connection* c) {
    for(int round = 0; round < 100 && c->tx.size() != 0; ++round) {
        board.acknowledge(c->sndNxt.value());
        board.run(5ms);
    }
    return c->tx.size() == 0;
}

template<typename Board>
void testAFinBehindAHoleIsTakenWithTheHole() {
    std::printf("data and a FIN behind a hole\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    // Octets 300 to 600 and the FIN arrive, 0 to 300 do not.
    auto const ahead = board.stats().tcpRxFinOutOfOrder;
    board.sent.clear();
    peer(board, 300, 300, ours, withFin);
    check(!board.sent.empty() && board.sent.back().ack == 0 && board.sent.back().blocks.size() == 1
            && board.sent.back().blocks[0].first == 300
            && board.sent.back().blocks[0].second == 600,
          "the segment with the FIN ahead of a hole: acknowledged at the hole, its data reported");
    check(c->state == TcpState::established && !c->peerClosed,
          "and the stream is not at its end yet");
    check(board.stats().tcpRxFinOutOfOrder == ahead + 1,
          "a FIN ahead of data still missing, counted");

    board.sent.clear();
    peer(board, 0, 300, ours);
    check(!board.sent.empty() && board.sent.front().ack == 601,
          "the hole comes: at once the acknowledgement covers the data and the FIN");
    check(c->state == TcpState::closeWait && c->peerClosed, "the stream is at its end: CLOSE-WAIT");
    check(readsInOrderToTheEnd(stream, 600), "the application reads the 600 octets, then the end");
}

// The ring cannot take the data behind the hole when it is filled (the transmit ring has the arena's blocks): the
// FIN waits in its block with the data, and goes in with it when room comes - no segment of the peer's brings it.
template<typename Board>
void testAFinBehindAHoleWaitsForRoomInTheRing() {
    std::printf("data and a FIN behind a hole, the ring short when it is filled\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    (void)board.measured(c);
    std::uint32_t const una = c->sndUna.value();

    peer(board, 300, 300, una);
    peer(board, 600, 300, una, withFin);
    board.send(c, 3584);
    check(c->rx.freeSpace() >= 300 && c->rx.freeSpace() < 900,
          "precondition: the ring takes the hole, not the data behind it");

    board.sent.clear();
    peer(board, 0, 300, una);
    check(!board.sent.empty() && board.sent.back().ack < 300 && c->state == TcpState::established,
          "the hole comes, no room for what lies behind: the acknowledgement stays short of it");

    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!board.sent.empty() && board.sent.back().ack == 901,
          "room back: the data goes in, and the FIN behind it, without the peer sending anything "
          "again");
    check(c->state == TcpState::closeWait && c->peerClosed, "the stream is at its end: CLOSE-WAIT");
    check(readsInOrderToTheEnd(stream, 900), "the application reads the 900 octets, then the end");
}

// A peer that sends data behind its own FIN: the stream ends at the FIN (RFC 9293 section 3.10.7.4, eighth step),
// and what was parked behind it is dropped with the FIN taken - as Linux's tcp_fin() purges its out-of-order queue.
template<typename Board>
void testWhatLiesBehindTheFinIsNoData() {
    std::printf("data parked behind a FIN\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    peer(board, 600, 300, ours);
    peer(board, 300, 300, ours, withFin);
    board.sent.clear();
    peer(board, 0, 300, ours);
    check(
      !board.sent.empty() && board.sent.front().ack == 601 && board.sent.front().blocks.empty(),
      "the hole comes: the acknowledgement ends at the FIN and reports nothing parked behind it");
    check(c->state == TcpState::closeWait, "the stream is at its end: CLOSE-WAIT");
    board.run(10ms);
    check(readsInOrderToTheEnd(stream, 600),
          "the application reads the 600 octets before the FIN, and no more");
}

// The same for a FIN that comes in order: what is parked behind the end of the stream is given up with the FIN,
// not held - and reported - until the application closes.
template<typename Board>
void testAFinInOrderGivesUpWhatIsParkedBehindIt() {
    std::printf("data parked behind a FIN that comes in order\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    peer(board, 600, 300, ours);
    board.sent.clear();
    peer(board, 0, 300, ours, withFin);
    check(!board.sent.empty() && board.sent.front().ack == 301 && board.sent.front().blocks.empty(),
          "the FIN in order: acknowledged, and nothing parked behind it reported");
    check(c->state == TcpState::closeWait, "the stream is at its end: CLOSE-WAIT");
    check(readsInOrderToTheEnd(stream, 300),
          "the application reads the 300 octets before the FIN, and no more");
}

// A segment longer than the segment size the stack parks (Traits::tcpMss) is parked cut short: its FIN does not lie
// behind the block's last octet, and is not kept. The peer sends the rest again, the FIN with it.
template<typename Board>
void testASegmentCutToTheSegmentSizeKeepsNoFin() {
    std::printf("a FIN behind a hole on a segment longer than the segment size\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();
    std::uint32_t const mss  = Board::Traits::tcpMss;

    peer(board, 300, mss + 1, ours, withFin);
    board.sent.clear();
    peer(board, 0, 300, ours);
    check(!board.sent.empty() && board.sent.back().ack == 300 + mss,
          "the hole comes: the acknowledgement ends where the parked part of the segment ends");
    check(c->state == TcpState::established && !c->peerClosed, "and the stream is not at its end");

    board.sent.clear();
    peer(board, 300 + mss, 1, ours, withFin);
    check(!board.sent.empty() && board.sent.back().ack == 300 + mss + 2,
          "the rest and the FIN again: both taken");
    check(c->state == TcpState::closeWait, "the stream is at its end: CLOSE-WAIT");
}

// Without SACK no block is reported, and a full table gives up the block furthest ahead for a nearer segment: the
// one with the FIN here. The slot it leaves keeps no FIN for the segment parked in it - and that FIN is lost, so the
// peer sends it again, as before.
template<typename Board>
void testABlockGivenUpTakesItsFinAlong() {
    std::printf("a block with a FIN given up for a nearer segment, no SACK\n");
    Board board;
    auto* c      = board.accepted(false);
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    peer(board, 1200, 300, ours, withFin);
    for(std::uint32_t at = 300; at < 1200; at += 300) { peer(board, at, 300, ours); }
    auto const evicted = board.stats().tcpOutOfOrderEvicted;
    peer(board, 150, 150, ours);
    check(
      board.stats().tcpOutOfOrderEvicted == evicted + 1,
      "precondition: the table is full, the block with the FIN given up for the nearer segment");

    board.sent.clear();
    peer(board, 0, 150, ours);
    check(!board.sent.empty() && board.sent.back().ack == 1200 && c->state == TcpState::established,
          "the hole comes: the run up to the given-up block is taken, no FIN in the slot it left");

    board.sent.clear();
    peer(board, 1200, 300, ours, withFin);
    check(!board.sent.empty() && board.sent.back().ack == 1501,
          "the last segment and its FIN again: taken");
    check(c->state == TcpState::closeWait, "the stream is at its end: CLOSE-WAIT");
    check(readsInOrderToTheEnd(stream, 1500),
          "the application reads the 1500 octets, then the end");
}

// The ring takes the run before the FIN in steps, as the peer acknowledges what the transmit ring holds. With SACK,
// rcvNxt stops one octet short of the reported data until all of it fits (TcpOutOfOrder::storable); without, the
// drain takes as far as the ring has room. Either way the FIN goes in with the last octet before it - never while
// rcvNxt is short of it, and never lost on the way (an acknowledgement of 900, the data in and the FIN not).
template<typename Board>
void testTheFinWaitsForTheLastOctetBeforeIt(bool sack) {
    std::printf("data and a FIN behind a hole, the ring's room back in steps, %s\n",
                sack ? "SACK" : "no SACK");
    Board board;
    auto* c      = board.accepted(sack);
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    (void)board.measured(c);
    std::uint32_t const una = c->sndUna.value();

    peer(board, 300, 300, una);
    peer(board, 600, 300, una, withFin);
    board.send(c, 3584);
    check(c->rx.freeSpace() >= 300 && c->rx.freeSpace() < 900,
          "precondition: the ring takes the hole, not the data behind it");
    board.sent.clear();
    peer(board, 0, 300, una);

    bool          ends    = true;    // the end of the stream taken exactly when it is acknowledged
    bool          partway = false;   // an acknowledgement inside the run before the FIN
    std::uint32_t highest = 0;
    for(std::uint32_t acked = una; acked != c->sndNxt.value() && !c->peerClosed;) {
        acked = std::min(acked + 256U, c->sndNxt.value());
        board.acknowledge(acked);
        board.run(2ms);
        for(auto const& sent : board.sent) {
            if(sent.ack > 300 && sent.ack < 900) { partway = true; }
            highest = std::max(highest, sent.ack);
        }
        board.sent.clear();
        if(c->peerClosed != (highest == 901)) { ends = false; }
    }
    if(!sack) { check(partway, "precondition: the ring took the run before the FIN in steps"); }
    check(ends && highest == 901,
          "the FIN taken, and acknowledged, with the last octet before it and not before");
    check(c->state == TcpState::closeWait, "the stream is at its end: CLOSE-WAIT");
    check(readsInOrderToTheEnd(stream, 900), "the application reads the 900 octets, then the end");
}

// The hold ends when the peer, told, sends the held octet again with the rest of the run and its FIN (a
// retransmission of all of it; the arena at its floor, no ring can grow: at once, Tcp::holdEnds): what fits goes in,
// the acknowledgement stops inside the reported data this once - and the FIN, short of room for the data before it,
// waits in its parked block, taken when the room comes.
template<typename Board>
void testAFinWaitsThroughTheEndOfAHold() {
    std::printf("data and a FIN behind a hole, the hold given up\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    (void)board.measured(c);
    std::uint32_t const una = c->sndUna.value();

    peer(board, 300, 300, una);
    peer(board, 600, 300, una, withFin);
    board.send(c, 3584);
    std::size_t const room = c->rx.freeSpace();
    peer(board, 0, 300, una);
    check(!board.sent.empty() && board.sent.back().ack == 299,
          "precondition: held one octet short");

    FuzzClock::advance(1ms);
    auto const abandoned = board.stats().tcpRxHoldAbandoned;
    auto const after     = board.stats().tcpRxAfterFin;
    board.sent.clear();
    peer(board, 299, 601, una, withFin);
    check(board.stats().tcpRxHoldAbandoned == abandoned + 1 && !board.sent.empty()
            && board.sent.back().ack == room,
          "precondition: the hold given up, as far as the ring has room taken");
    check(c->state == TcpState::established && !c->peerClosed,
          "the FIN of that segment, short of the data before it, not taken");

    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!board.sent.empty() && board.sent.back().ack == 901 && c->state == TcpState::closeWait,
          "room back: the rest goes in and the FIN with it, from the parked block");
    check(board.stats().tcpRxAfterFin == after, "and nothing counted as behind the FIN");
    check(readsInOrderToTheEnd(stream, 900), "the application reads the 900 octets, then the end");
}

// A block the segment that fills the hole covers already, left in the table when the drain stops at the FIN of the
// block after it: given up with the FIN taken - and it is no data behind the end of the stream, only data that came
// twice.
template<typename Board>
void testAStaleBlockIsNoDataBehindTheFin() {
    std::printf("a block delivered twice, left parked when the FIN is taken\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    peer(board, 600, 300, ours, withFin);   // the first free slot
    peer(board, 300, 300, ours);            // the one after it
    auto const after = board.stats().tcpRxAfterFin;
    board.sent.clear();
    peer(board, 0, 600, ours);   // the hole and the block behind it, in one segment
    check(!board.sent.empty() && board.sent.back().ack == 901 && c->state == TcpState::closeWait,
          "the hole comes: the data and the FIN taken");
    check(board.stats().tcpRxAfterFin == after,
          "nothing counted as behind the FIN: the block left was data before it, delivered");
    check(readsInOrderToTheEnd(stream, 900), "the application reads the 900 octets, then the end");
}

// Data parked right behind a FIN that comes in order: the stream ends at the FIN (RFC 9293 section 3.10.7.4, eighth
// step) - the drain must not hand the application what lies behind it first. Linux's tcp_data_queue takes the FIN
// before its out-of-order queue, and tcp_fin() purges that.
// `behind` octets: a single one sits on the FIN's own sequence number.
template<typename Board>
void testDataRightBehindAnInOrderFinIsNoData(std::size_t behind) {
    std::printf("%zu octets parked right behind a FIN that comes in order\n", behind);
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    peer(board, 300, behind, ours);
    auto const after = board.stats().tcpRxAfterFin;
    board.sent.clear();
    peer(board, 0, 300, ours, withFin);
    check(!board.sent.empty() && board.sent.front().ack == 301 && board.sent.front().blocks.empty(),
          "the FIN in order: acknowledged, and the data behind it neither taken nor reported");
    check(c->state == TcpState::closeWait, "the stream is at its end: CLOSE-WAIT");
    check(board.stats().tcpRxAfterFin == after + 1, "what was parked behind it counted");
    check(readsInOrderToTheEnd(stream, 300),
          "the application reads the 300 octets before the FIN, and no more");
}

// A FIN alone, ahead of a hole, right behind data parked before it - Linux sends a FIN alone whenever its
// application closes after the last data went out (tcp_send_fin): kept with the block that ends at it, and taken when
// the drain delivers that block. The same for a FIN that comes on a repeat of a parked segment.
template<typename Board>
void testALoneFinBehindParkedDataIsKept(bool alone) {
    std::printf("a FIN %s, behind data parked ahead of a hole\n",
                alone ? "alone" : "on a repeat of a parked segment");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    peer(board, 300, 300, ours);
    if(alone) {
        peer(board, 600, 0, ours, withFin);
    } else {
        peer(board, 300, 300, ours, withFin);
    }
    check(c->state == TcpState::established && !c->peerClosed, "the stream is not at its end yet");
    board.sent.clear();
    peer(board, 0, 300, ours);
    check(!board.sent.empty() && board.sent.front().ack == 601,
          "the hole comes: at once the acknowledgement covers the data and the FIN");
    check(c->state == TcpState::closeWait, "the stream is at its end: CLOSE-WAIT");
    check(readsInOrderToTheEnd(stream, 600), "the application reads the 600 octets, then the end");
}

// A FIN alone ahead of a hole is a segment out of order like any other: "A TCP receiver SHOULD send an immediate
// duplicate ACK when an out-of-order segment arrives" (RFC 5681 section 3.2) - and beyond the window it is one that is
// not acceptable, answered all the same (RFC 9293 section 3.10.7.4). It drew no acknowledgement at all, kept or not:
// the data phase answers data, and the FIN phase only the FIN it takes. One ACK a segment and no more ("A TCP receiver
// MUST NOT generate more than one ACK for every incoming segment", RFC 5681 section 4.2), as for data out of order.
template<typename Board>
void testALoneFinAheadOfAHoleIsAcknowledgedAtOnce() {
    std::printf("a FIN alone ahead of a hole\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours  = c->sndNxt.value();
    auto const          ahead = board.stats().tcpRxFinOutOfOrder;
    auto const          pure  = [&](std::size_t index) {
        return board.sent.size() > index && board.sent[index].ack == 0
            && board.sent[index].payload == 0 && board.sent[index].flags == tcp_flag::ack;
    };

    board.sent.clear();
    peer(board, 300, 0, ours, withFin);
    check(board.sent.size() == 1 && pure(0),
          "nothing parked: one duplicate ACK at once, at the hole");
    check(c->state == TcpState::established && !c->peerClosed
            && board.stats().tcpRxFinOutOfOrder == ahead + 1,
          "and the stream is not at its end; the FIN counted out of order");

    peer(board, 300, 300, ours);
    board.sent.clear();
    peer(board, 700, 0, ours, withFin);
    check(
      board.sent.size() == 1 && pure(0) && board.sent[0].blocks.size() == 1
        && board.sent[0].blocks[0].first == 300 && board.sent[0].blocks[0].second == 600,
      "behind parked data that ends short of it: one duplicate ACK at once, the block reported");

    board.sent.clear();
    peer(board, 700, 0, ours, withFin);
    peer(board, 700, 0, ours, withFin);
    board.run(500ms);
    check(board.sent.size() == 2 && pure(0) && pure(1),
          "the same FIN twice more: one ACK for each, and none after them");

    board.sent.clear();
    peer(board, 600, 0, ours, withFin);
    check(board.sent.size() == 1 && pure(0),
          "behind the block that ends at it, kept: one duplicate ACK at once");

    board.sent.clear();
    peer(board, 100000, 0, ours, withFin);
    check(board.sent.size() == 1 && pure(0), "beyond the window, not acceptable: one ACK at once");

    board.sent.clear();
    peer(board, 0, 300, ours);
    check(!board.sent.empty() && board.sent.front().ack == 601 && c->state == TcpState::closeWait,
          "the hole comes: the FIN kept at the block's end is taken");
    check(readsInOrderToTheEnd(stream, 600), "the application reads the 600 octets, then the end");
}

// A block that carried the FIN, wholly delivered by a segment that brings its data again without the FIN: the FIN
// lies at rcvNxt then, in sequence, and is taken (Linux's tcp_ofo_queue keeps such a segment for its FIN: its end
// counts the FIN). Dropped as stale, it came again only when the peer's timer ran out.
template<typename Board>
void testAFinOnAStaleBlockIsTaken() {
    std::printf("a block with the FIN, its data brought again without it\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    peer(board, 300, 300, ours, withFin);
    board.sent.clear();
    peer(board, 0, 600, ours);
    check(!board.sent.empty() && board.sent.back().ack == 601,
          "the hole and the data again: the FIN parked with it taken");
    check(c->state == TcpState::closeWait, "the stream is at its end: CLOSE-WAIT");
    check(readsInOrderToTheEnd(stream, 600), "the application reads the 600 octets, then the end");
}

// Our FIN went first and is acknowledged (FIN-WAIT-2); the peer's last data and FIN come ahead of a hole. Filling it
// takes the FIN, and the connection goes on to TIME-WAIT (RFC 9293 section 3.10.7.4, eighth step).
template<typename Board>
void testAParkedFinEndsFinWait2() {
    std::printf("a FIN behind a hole, our FIN acknowledged before\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    stream.close();
    board.stack.tcp.service(FuzzClock::now());
    board.acknowledge(c->sndNxt.value());
    check(c->state == TcpState::finWait2, "precondition: FIN-WAIT-2");
    std::uint32_t const ours = c->sndNxt.value();

    peer(board, 300, 300, ours, withFin);
    board.sent.clear();
    peer(board, 0, 300, ours);
    check(!board.sent.empty() && board.sent.back().ack == 601 && c->state == TcpState::timeWait,
          "the hole comes: the FIN taken, TIME-WAIT");
}

}   // namespace

int main() {
    std::printf("TCP keeps a FIN that comes ahead of data still missing\n");
    forEachPeerShiftAndFamily([] {
        testAFinBehindAHoleIsTakenWithTheHole<LossBoard<Roomy>>();
        testAFinBehindAHoleWaitsForRoomInTheRing<LossBoard<Shared>>();
        testWhatLiesBehindTheFinIsNoData<LossBoard<Roomy>>();
        testAFinInOrderGivesUpWhatIsParkedBehindIt<LossBoard<Roomy>>();
        testASegmentCutToTheSegmentSizeKeepsNoFin<LossBoard<Roomy>>();
        testABlockGivenUpTakesItsFinAlong<LossBoard<Roomy>>();
        testTheFinWaitsForTheLastOctetBeforeIt<LossBoard<Shared>>(true);
        testTheFinWaitsForTheLastOctetBeforeIt<LossBoard<Shared>>(false);
        testAFinWaitsThroughTheEndOfAHold<LossBoard<Shared>>();
        testAStaleBlockIsNoDataBehindTheFin<LossBoard<Roomy>>();
        testDataRightBehindAnInOrderFinIsNoData<LossBoard<Roomy>>(300);
        testDataRightBehindAnInOrderFinIsNoData<LossBoard<Roomy>>(1);
        testALoneFinBehindParkedDataIsKept<LossBoard<Roomy>>(true);
        testALoneFinBehindParkedDataIsKept<LossBoard<Roomy>>(false);
        testALoneFinAheadOfAHoleIsAcknowledgedAtOnce<LossBoard<Roomy>>();
        testAFinOnAStaleBlockIsTaken<LossBoard<Roomy>>();
        testAParkedFinEndsFinWait2<LossBoard<Roomy>>();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

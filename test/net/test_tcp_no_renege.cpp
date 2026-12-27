// What a SACK block reported is acknowledged when the acknowledgement gets there, and not before it is all held.
//
// RFC 2018 section 8 lets a receiver give up data it reported ("discouraged, but may be used if the receiver runs
// out of buffer space"); this stack promises never to (TcpOutOfOrder.hpp, OooBlock::told), because the peer pays
// for it: Linux sees the acknowledgement stop at data it was told arrived (TcpExt.TCPSACKReneging), takes everything
// it sent as lost and sends it all again after a short timeout.
//
// It happened without anything being given up. The ring that has to take the reported data when the hole before it
// is filled can be shorter at that moment than the window that let the peer send it: the arena is shared, and its
// blocks went elsewhere in between - to other connections (eight at a board's size, 9 % loss: 9 renegings a run of
// the kernel matrix), or, as here, to the connection's own transmit ring. The hole went in, rcvNxt stopped at the
// first reported octet or inside the reported data, and the rest waited for room, no longer reported (a block at the
// acknowledgement is no block). Now rcvNxt stops one octet short until the reported data fits whole, the block stays
// reported behind its gap, and what was held back waits parked at rcvNxt, unreported: room back, it goes in with all
// the reported data, without the peer sending anything again (TcpOutOfOrder::storable).
//
// The hold has a bound (Tcp::holdEnds): the peer, told where rcvNxt is, sends the held octet again - and no ring of the
// arena can grow, or four smoothed round trips have passed since the holding acknowledgement. The peer is told when
// that acknowledgement leaves the driver's staging ring, not when it is made (StagedBoard).
//
// A D-SACK block (RFC 2883) reports data held as well: the peer marks every block above its SND.UNA, the first one
// too. So the block for a repeat longer than what is parked is what is parked of it, not the repeat
// (testARepeatLongerThanWhatIsParked).
//
// The peer is the test (TcpLossBoard.hpp), its segments 300 octets.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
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

// The receive and the transmit ring of a connection draw on one arena of eight blocks: what one holds the other
// cannot have.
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

// The same with D-SACK (RFC 2883): a duplicate of what waits parked at rcvNxt must not be reported as one.
struct SharedDuplicate : Shared {
    static constexpr TcpFeatures features{.duplicateSack = true};
};

// The same arena with a floor of two blocks: a ring that holds one does not grow while two or fewer are free beside
// what the arena owes to the other connection's reservation (BufferArena::owed) - it is at its floor with blocks left.
struct SharedFloor : Shared {
    static constexpr TcpSizing tcp{.connections                = 2,
                                   .listeners                  = 2,
                                   .rxBytes                    = 4096,
                                   .txBytes                    = 4096,
                                   .oooBlocks                  = 4,
                                   .arenaBlocks                = 8,
                                   .arenaBlockBytes            = 512,
                                   .arenaReservedBlocksPerConn = 1,
                                   .arenaReservingConnections  = 2,
                                   .arenaFloorBlocks           = 2};
};

// The same on a link that keeps a receive ring of its own (linkRxBytes), one roomy enough to offer every connection
// all of its queue. There a segment that fills part of a gap is acknowledged by the turn's rules, not at once (Tcp,
// the drain): what answers a hold at once is the hold's own acknowledgement.
struct SharedOnALinkRing : Shared {
    static constexpr TcpSizing tcp{.connections                = 2,
                                   .listeners                  = 2,
                                   .rxBytes                    = 4096,
                                   .txBytes                    = 4096,
                                   .oooBlocks                  = 4,
                                   .arenaBlocks                = 8,
                                   .arenaBlockBytes            = 512,
                                   .arenaReservedBlocksPerConn = 1,
                                   .arenaReservingConnections  = 2,
                                   .arenaFloorBlocks           = 0,
                                   .linkRxBytes                = 8192};
};

// Two frames of the staging ring kept from TCP's new data: there a plain acknowledgement takes the place of an older
// one (Tcp::takeOlderAcksPlace).
struct SharedReserve : Shared {
    static constexpr ServiceSizing services{.txStagingFrames = 8, .txStagingReserve = 2};
};

// A link whose driver takes a frame only now and then: while it `waits`, what the stack sends stays in the staging
// ring until leave().
template<typename Sizing>
struct StagedBoard : LossBoard<Sizing> {
    using Traits = typename LossBoard<Sizing>::Traits;

    TxStagingRing<Traits> ring{};
    bool                  waits{false};

    StagedBoard() {
        this->stack.host.packetSink = PacketSink<Traits>::template bind<&StagedBoard::stage>(*this);
        this->stack.host.stagesInto(ring);
    }

    bool stage(Packet<Traits>&& frame) {
        if(!ring.push(std::move(frame))) { return false; }
        if(!waits) { leave(); }
        return true;
    }

    // The oldest `count` frames go to the wire.
    void leave(std::size_t count = std::numeric_limits<std::size_t>::max()) {
        for(; count != 0 && !ring.empty(); --count) {
            (void)this->sink(std::move(*ring.front()));
            ring.pop();
        }
    }
};

// The octet at `at` of the peer's stream: what the application has to read there.
[[nodiscard]] constexpr std::byte octet(std::uint32_t at) {
    return static_cast<std::byte>((at * 7U + 3U) & 0xffU);
}

// The peer's data from octet `at` on, acknowledging `ack` of ours.
template<typename Board>
void peer(Board&        board,
          std::uint32_t at,
          std::size_t   size,
          std::uint32_t ack) {
    std::vector<std::byte> payload(size);
    for(std::size_t index = 0; index < size; ++index) {
        payload[index] = octet(at + static_cast<std::uint32_t>(index));
    }
    // Its SND.NXT, where its acknowledgements go out from (LossBoard::acknowledge).
    board.peerNext = std::max(board.peerNext, at + static_cast<std::uint32_t>(size));
    auto arriving  = segment(peerPort, listening, 1001 + at, ack, tcp_flag::ack, 65535, payload);
    deliver(board.stack, arriving);
    board.stack.tcp.service(FuzzClock::now());
}

// The same as a link driver hands it over: in a packet of the pool, which the stack may keep instead of copying its
// data into the ring (HybridRxQueue, a segment of rxKeepPacketBytes or more).
template<typename Board>
void peerInPacket(Board&        board,
                  std::uint32_t at,
                  std::size_t   size,
                  std::uint32_t ack) {
    std::vector<std::byte> payload(size);
    for(std::size_t index = 0; index < size; ++index) {
        payload[index] = octet(at + static_cast<std::uint32_t>(index));
    }
    board.peerNext    = std::max(board.peerNext, at + static_cast<std::uint32_t>(size));
    auto arriving     = segment(peerPort, listening, 1001 + at, ack, tcp_flag::ack, 65535, payload);
    IpAddr const from = inFamily(peerIp);
    IpAddr const to   = inFamily(ourIp);
    auto const   tcp  = std::to_underlying(IpProto::tcp);
    storeBigEndian<std::uint16_t>(arriving, 16, 0);
    storeBigEndian<std::uint16_t>(
      arriving,
      16,
      l4ChecksumIp(from, to, tcp, std::span<std::byte const>{arriving}));
    auto packet = board.stack.pool.allocate(arriving.size());
    if(!packet) { return; }
    std::ranges::copy(arriving, packet.data().begin());
    board.stack.tcp.onSegment(L4In{from, to, tcp, packet.data()}, FuzzClock::now(), &packet);
    board.stack.tcp.service(FuzzClock::now());
}

// The arena's blocks no ring holds.
template<typename Board>
[[nodiscard]] std::size_t arenaFree(Board const& board) {
    std::size_t held = 0;
    for(auto const& connection : board.stack.tcp.conns) {
        held += connection.rx.blocksHeld() + connection.tx.blocksHeld();
    }
    return Board::Traits::tcpArenaBlocks - held;
}

// Down to this many free blocks no ring that holds a block grows: the floor, and what the arena owes to reservations.
template<typename Board>
[[nodiscard]] std::size_t noRingGrowsAt(Board const& board) {
    return Board::Traits::tcpArenaFloor + board.stack.tcp.arenaUsage().owed;
}

// Whether a block sent since the last clear began at the acknowledgement or below it: no block (RFC 2018 section 3,
// "isolated"), and Linux discards it, or takes one at the acknowledgement as reported data it later sees given up.
// Not a D-SACK, with D-SACK on: the first block, below the acknowledgement or inside the second block (RFC 2883
// section 4; Linux's tcp_check_dsack tells it so).
template<typename Sizing>
[[nodiscard]] bool blockAtTheAcknowledgement(LossBoard<Sizing> const& board) {
    for(auto const& sent : board.sent) {
        for(std::size_t index = 0; index < sent.blocks.size(); ++index) {
            auto const& block = sent.blocks[index];
            bool const  duplicate
              = ResolvedTraits<Sizing>::tcpDuplicateSack && index == 0
             && (block.first < sent.ack
                 || (sent.blocks.size() > 1 && block.first >= sent.blocks[1].first
                     && block.second <= sent.blocks[1].second));
            if(!duplicate && block.first <= sent.ack) { return true; }
        }
    }
    return false;
}

// What the application reads, `count` octets at most.
template<typename Stream>
[[nodiscard]] bool readsInOrder(Stream&     stream,
                                std::size_t count) {
    std::vector<std::byte> read(count + 300);
    std::size_t            got = 0;
    for(int round = 0; round < 10 && got < count; ++round) {
        got += stream.receive(std::span<std::byte>{read}.subspan(got)).size();
    }
    bool intact = got == count;
    for(std::size_t index = 0; intact && index < got; ++index) {
        intact = read[index] == octet(static_cast<std::uint32_t>(index));
    }
    return intact;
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

// Whether an acknowledgement sent since the last clear stopped at the first octet of [left, right) or inside it.
template<typename Board>
[[nodiscard]] bool stoppedInside(Board const&  board,
                                 std::uint32_t left,
                                 std::uint32_t right) {
    for(auto const& sent : board.sent) {
        if((sent.flags & tcp_flag::ack) != 0 && sent.ack >= left && sent.ack < right) {
            return true;
        }
    }
    return false;
}

template<typename Board>
void testTheAcknowledgementDoesNotStopAtReportedData() {
    std::printf("the ring cannot take the reported data when the hole is filled\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    (void)board.measured(c);
    std::uint32_t const una = c->sndUna.value();

    // Octets 300 to 900 arrive, 0 to 300 do not: the acknowledgement says 0, the SACK block 300 to 900.
    peer(board, 300, 300, una);
    peer(board, 600, 300, una);
    bool reported = false;
    for(auto const& sent : board.sent) {
        reported = reported
                || (sent.ack == 0 && sent.blocks.size() == 1 && sent.blocks[0].first == 300
                    && sent.blocks[0].second == 900);
    }
    check(reported, "precondition: the two segments behind the hole are reported");

    // The application queues data of its own, nothing of it acknowledged: the transmit ring takes the blocks.
    board.send(c, 3584);
    std::size_t const room = c->rx.freeSpace();
    check(room >= 300 && room < 900,
          "precondition: the ring takes the hole, not the reported data behind it (room "
            + std::to_string(room) + ")");

    board.sent.clear();
    auto const heldBefore = board.stats().tcpRxHeldBack;
    peer(board, 0, 300, una);
    check(!stoppedInside(board, 300, 900),
          "the hole comes: no acknowledgement stops at the reported data or inside it");
    check(!blockAtTheAcknowledgement(board), "and no block begins at the acknowledgement");
    check(!board.sent.empty() && board.sent.back().ack < 300 && board.sent.back().blocks.size() == 1
            && board.sent.back().blocks[0].first == 300
            && board.sent.back().blocks[0].second == 900,
          "the acknowledgement stays short of it, and the block is still reported, behind its gap");
    check(board.stats().tcpRxHeldBack == heldBefore + 1, "that is counted");

    // The peer acknowledges what was sent, a round at a time: the arena has its blocks again, some, then all.
    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!stoppedInside(board, 300, 900) && !blockAtTheAcknowledgement(board),
          "while room comes back no acknowledgement stops inside the reported data");
    check(!board.sent.empty() && board.sent.back().ack == 900,
          "and with room for all, all goes in, without the peer sending anything again");
    board.sent.clear();
    peer(board, 0, 300, c->sndNxt.value());
    check(!board.sent.empty() && board.sent.back().ack == 900,
          "the hole sent again late changes nothing");
    check(readsInOrder(stream, 900), "the application reads the 900 octets in order");
}

// A peer that re-segments its retransmission (Linux does): the hole and the start of the reported data in one
// segment. Cut where the reported data begins; then, the acknowledgement partial, it trims what is acknowledged and
// sends the one octet left of its segment - already parked, and still waiting for room.
template<typename Board>
void testARetransmissionOverlappingTheReportedData() {
    std::printf("a retransmission reaching into the reported data\n");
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
    peer(board, 600, 300, una);
    board.send(c, 3584);
    check(c->rx.freeSpace() >= 300 && c->rx.freeSpace() < 900,
          "precondition: the ring takes the hole, not the reported data behind it");

    board.sent.clear();
    auto const heldBefore = board.stats().tcpRxHeldBack;
    peer(board, 0, 600, una);
    check(!stoppedInside(board, 300, 900) && !blockAtTheAcknowledgement(board),
          "0 to 600 in one segment: the acknowledgement stops short of the reported data");
    check(!board.sent.empty() && board.sent.back().ack == 299,
          "one octet short of it: as much as may go in, goes in");

    board.sent.clear();
    peer(board, 299, 1, una);
    check(!board.sent.empty() && board.sent.back().ack == 299 && !stoppedInside(board, 300, 900),
          "the one octet again, still no room: held, and answered at once");
    check(!blockAtTheAcknowledgement(board),
          "without a D-SACK for it: the parked octet lies at the acknowledgement");
    check(board.stats().tcpRxHeldBack == heldBefore + 2, "both times counted");

    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!stoppedInside(board, 300, 900) && !board.sent.empty() && board.sent.back().ack == 900,
          "room back: the parked octet goes in with all behind it");
    check(readsInOrder(stream, 900), "the application reads the 900 octets in order");
}

// The hold has a bound: room may never come - the arena's blocks can be held by rings that wait for this very
// connection - and the peer, told where rcvNxt is, sends the held octet again. With the arena at its floor no ring that
// holds a block can grow, and the first such resend ends the hold: it is taken, and the reported data behind it as far
// as the ring has room. The acknowledgement stops inside the reported data this once (RFC 6675 section 5.1 allows a
// receiver short of memory even to discard such data; nothing is discarded here). A copy that arrives in the same
// instant as the acknowledgement that held back was on its way before the peer knew: held. The peer sends the held
// octet alone or with the reported data behind it (a retransmission of the whole segment): what fits goes in either
// way, from what is parked or from the copy.
template<typename Board>
void testTheHoldEndsWhenNoRingCanGrow(std::size_t resent) {
    std::printf("the peer, told, sends the held octet again, %zu octets, the arena at its floor\n",
                resent);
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
    peer(board, 600, 300, una);
    board.send(c, 3584);
    std::size_t const room = c->rx.freeSpace();
    check(room >= 300 && room < 900,
          "precondition: the ring takes the hole, not the reported data behind it");
    check(arenaFree(board) == noRingGrowsAt(board),
          "precondition: the arena at its floor (" + std::to_string(arenaFree(board)) + " free)");

    board.sent.clear();
    peer(board, 0, 300, una);
    check(!board.sent.empty() && board.sent.back().ack == 299 && !stoppedInside(board, 300, 900),
          "the hole: held one octet short of the reported data");

    auto const heldBefore      = board.stats().tcpRxHeldBack;
    auto const abandonedBefore = board.stats().tcpRxHoldAbandoned;
    board.sent.clear();
    peer(board, 299, 1, una);
    check(!board.sent.empty() && board.sent.back().ack == 299 && !stoppedInside(board, 300, 900),
          "the octet again in the same instant - sent before the peer heard: still held");
    check(board.stats().tcpRxHoldAbandoned == abandonedBefore, "nothing given in");

    FuzzClock::advance(1ms);
    board.sent.clear();
    peer(board, 299, resent, una);
    check(board.stats().tcpRxHoldAbandoned == abandonedBefore + 1,
          "the octet again a millisecond later: the hold ends, counted");
    check(board.stats().tcpRxHeldBack == heldBefore + 1, "and not counted as held again");
    check(!board.sent.empty() && board.sent.back().ack == room && stoppedInside(board, 300, 900),
          "as far as the ring has room goes in, at once acknowledged: into the reported data");
    check(!blockAtTheAcknowledgement(board),
          "what stays parked is still reported behind the acknowledgement");

    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!board.sent.empty() && board.sent.back().ack == 900,
          "room back: the rest of the reported data goes in");
    check(readsInOrder(stream, 900), "the application reads the 900 octets in order");
}

// The peer is told when the holding acknowledgement leaves, not when it is made. Before that, frames of the driver's
// staging ring in front of it, a copy of the held octet was on its way already, however much later it arrives - and the
// arena at its floor or four round trips gone by do not make it a resend. Taken for one, the acknowledgement stopped
// inside the reported data without the peer having been asked for anything.
template<typename Board>
void testTheHoldLastsUntilItsAcknowledgementHasLeft() {
    std::printf(
      "the held octet again while the acknowledgement that held it back is still staged\n");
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
    peer(board, 600, 300, una);
    board.send(c, 3584);
    check(arenaFree(board) == noRingGrowsAt(board), "precondition: the arena at its floor");

    // One frame in front: the answer to a repeat.
    board.waits = true;
    board.sent.clear();
    peer(board, 600, 300, una);
    check(board.ring.size() == 1, "precondition: a frame waits in the staging ring");
    peer(board, 0, 300, una);
    check(c->rxHeldBack && board.ring.size() == 2 && board.sent.empty(),
          "the hole: held, the acknowledgement that says so behind that frame");

    auto const abandoned = board.stats().tcpRxHoldAbandoned;
    for(auto const wait : {1ms, 99ms}) {
        FuzzClock::advance(wait);
        peer(board, 299, 1, una);
        check(board.stats().tcpRxHoldAbandoned == abandoned && c->rxHeldBack,
              "the octet again " + std::to_string(wait.count())
                + " ms later, nothing on the wire yet: still held");
    }
    board.leave(1);
    FuzzClock::advance(1ms);
    peer(board, 299, 1, una);
    check(board.stats().tcpRxHoldAbandoned == abandoned && c->rxHeldBack,
          "the frame in front has left, the holding acknowledgement not: still held");

    board.leave(1);
    check(!board.sent.empty() && board.sent.back().ack == 299 && !stoppedInside(board, 300, 900),
          "the holding acknowledgement leaves: one octet short of the reported data");
    FuzzClock::advance(1ms);
    peer(board, 299, 1, una);
    check(board.stats().tcpRxHoldAbandoned == abandoned + 1,
          "the octet again after that, sent by a peer that was told: the hold ends");
    board.waits = false;
    board.leave();
    check(stoppedInside(board, 300, 900) && !blockAtTheAcknowledgement(board),
          "what the ring takes goes in, acknowledged into the reported data");

    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!board.sent.empty() && board.sent.back().ack == 900,
          "room back: the rest of the reported data goes in");
    check(readsInOrder(stream, 900), "the application reads the 900 octets in order");
}

// A link lost with the holding acknowledgement in the ring: the driver empties the ring, that frame never leaves. It
// counts as left all the same - waited for, it held the octet back for as long as the numbers took to catch up.
template<typename Board>
void testTheHoldEndsThoughItsAcknowledgementWasDropped() {
    std::printf("the held octet again after the staging ring was emptied\n");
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
    peer(board, 600, 300, una);
    board.send(c, 3584);
    board.waits = true;
    peer(board, 0, 300, una);
    check(c->rxHeldBack && board.ring.size() == 1,
          "precondition: held, the acknowledgement that says so staged");

    auto const abandoned = board.stats().tcpRxHoldAbandoned;
    check(board.ring.clear() == 1, "the ring is emptied, the acknowledgement dropped");
    board.waits = false;
    FuzzClock::advance(1ms);
    board.sent.clear();
    peer(board, 299, 1, una);
    check(board.stats().tcpRxHoldAbandoned == abandoned + 1 && stoppedInside(board, 300, 900),
          "the octet again: the hold ends");
}

// A block above the floor, a ring may still grow - another ring's blocks come back, the application reads - and a
// resend soon after the holding acknowledgement is the peer's ordinary repair: its fast retransmit answering the
// duplicate acknowledgements the hold itself sent. The hold ends on a resend four smoothed round trips after the
// holding acknowledgement left, not before: 80 ms here, measured() leaving a round trip of 20 ms.
template<typename Board>
void testTheHoldWaitsOutTheOrdinaryRepair() {
    std::printf("the peer, told, sends the held octet again, a ring may still grow\n");
    using Traits = typename Board::Traits;
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    (void)board.measured(c);
    check(c->rtt.smoothed() == 20ms, "precondition: a smoothed round trip of 20 ms");
    std::uint32_t const una = c->sndUna.value();

    // Three segments behind the hole; the application's data takes the arena down to one block above its floor:
    // the receive ring can have two blocks, not the 1200 octets.
    peer(board, 300, 300, una);
    peer(board, 600, 300, una);
    peer(board, 900, 300, una);
    board.send(c, (Traits::tcpArenaBlocks - 2 - noRingGrowsAt(board)) * Traits::tcpArenaBlockBytes);
    check(arenaFree(board) == noRingGrowsAt(board) + 1,
          "precondition: one block above the floor (" + std::to_string(arenaFree(board))
            + " free)");
    check(c->rx.freeSpace() >= 900 && c->rx.freeSpace() < 1200,
          "precondition: the ring can grow, but not to all the reported data");

    board.sent.clear();
    peer(board, 0, 300, una);
    check(!board.sent.empty() && board.sent.back().ack == 299 && !stoppedInside(board, 300, 1200),
          "the hole: held one octet short of the reported data");

    auto const abandonedBefore = board.stats().tcpRxHoldAbandoned;
    for(auto const wait : {1ms, 78ms}) {
        FuzzClock::advance(wait);
        board.sent.clear();
        peer(board, 299, 1, una);
        check(!board.sent.empty() && board.sent.back().ack == 299
                && !stoppedInside(board, 300, 1200)
                && board.stats().tcpRxHoldAbandoned == abandonedBefore,
              "the octet again, sooner than 80 ms after the holding acknowledgement: still held");
    }
    FuzzClock::advance(1ms);
    board.sent.clear();
    peer(board, 299, 1, una);
    check(board.stats().tcpRxHoldAbandoned == abandonedBefore + 1,
          "80 ms after it, four smoothed round trips: the hold ends, counted");
    check(!board.sent.empty() && board.sent.back().ack > 299 && stoppedInside(board, 300, 1200),
          "what the ring takes goes in, at once acknowledged: into the reported data");
    check(!blockAtTheAcknowledgement(board),
          "what stays parked is still reported behind the acknowledgement");

    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!board.sent.empty() && board.sent.back().ack == 1200,
          "room back: the rest of the reported data goes in");
    check(readsInOrder(stream, 1200), "the application reads the 1200 octets in order");
}

// A hold the drain resolves leaves nothing behind. A segment kept in the packet it came in takes no room of the ring
// (HybridRxQueue): the hole goes in one octet short of the reported data, held - and the drain right behind it finds
// room for the held octet and the reported run, and takes them in. Nothing is held back then. Noted as held all the
// same, the acknowledgement that took everything in would count as the one that held back, and the next hole's hold
// would end at its first arrival, before the peer heard of it.
template<typename Board>
void testAHoldTheDrainResolvesLeavesNothingHeld() {
    std::printf("a hold the drain resolves in the same segment\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    (void)board.measured(c);
    std::uint32_t const una = c->sndUna.value();

    peer(board, 600, 300, una);
    peer(board, 900, 300, una);
    board.send(c, 3072);
    check(c->rx.freeSpace() >= 600 && c->rx.freeSpace() < 1200,
          "precondition: the ring has room for the hole or the reported data, not both");

    auto const kept      = board.stats().tcpRxSegmentsKept;
    auto const abandoned = board.stats().tcpRxHoldAbandoned;
    board.sent.clear();
    peerInPacket(board, 0, 600, una);
    check(board.stats().tcpRxSegmentsKept == kept + 1,
          "precondition: the hole is kept in its packet");
    check(!board.sent.empty() && board.sent.back().ack == 1200,
          "the drain takes the held octet and the reported run in, acknowledged at once");
    check(!c->rxHeldBack, "and nothing is noted as held back");

    // The next hole, the arena at its floor: held at its first arrival, nothing given in.
    peer(board, 1500, 300, una);
    FuzzClock::advance(1ms);
    board.sent.clear();
    peer(board, 1200, 300, una);
    check(!board.sent.empty() && board.sent.back().ack == 1499
            && board.stats().tcpRxHoldAbandoned == abandoned,
          "the next hole is held one octet short of its reported data: no hold ends before the "
          "peer heard of it");

    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!board.sent.empty() && board.sent.back().ack == 1800, "room back: all of it goes in");
    check(readsInOrder(stream, 1800), "the application reads the 1800 octets in order");
}

// The end of one hold may be the start of the next. The held octet comes again and goes in, the drain takes what was
// reported right behind it, and stops one octet short of the next reported data the ring has no room for: held back by
// the drain, the segment itself went in whole. That is a hold like any other - the peer, told where RCV.NXT is, ends
// it with a resend. Not noted as one, the time of its acknowledgement was not kept and the first resend was held too.
template<typename Board>
void testAHoldTheDrainMakesEndsLikeAnyOther() {
    std::printf("a hold ends, and the drain holds in front of the next reported data\n");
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
    peer(board, 600, 300, una);
    peer(board, 900, 300, una);
    board.send(c, 3072);
    std::size_t const room = c->rx.freeSpace();
    check(room > 900 && room < 1200,
          "precondition: the ring has no room for all three reported segments");
    peer(board, 0, 300, una);
    check(!board.sent.empty() && board.sent.back().ack == 299 && c->rxHeldBack,
          "the hole: held one octet short of the reported data");

    auto const abandoned = board.stats().tcpRxHoldAbandoned;
    FuzzClock::advance(80ms);
    board.sent.clear();
    peer(board, 299, 1, una);
    check(board.stats().tcpRxHoldAbandoned == abandoned + 1,
          "the octet again after four smoothed round trips: the hold ends");
    check(!board.sent.empty() && board.sent.back().ack == 599 && c->rxHeldBack,
          "the first segment goes in, and the next hold starts, one octet short of the second");
    check(arenaFree(board) == noRingGrowsAt(board), "precondition: no ring can grow now");

    FuzzClock::advance(1ms);
    board.sent.clear();
    peer(board, 599, 1, una);
    check(board.stats().tcpRxHoldAbandoned == abandoned + 2,
          "that octet again a millisecond later: this hold ends as well");
    check(!board.sent.empty() && board.sent.back().ack == 899, "and the second segment goes in");

    board.sent.clear();
    check(allAcknowledged(board, c), "precondition: everything of ours is acknowledged");
    check(!board.sent.empty() && board.sent.back().ack == 1200, "room back: all of it goes in");
    check(readsInOrder(stream, 1200), "the application reads the 1200 octets in order");
}

// Whether an acknowledgement sent since the last clear stopped at the first octet of a range an earlier one reported,
// or inside it, as the peer reads the reports: every block whose left edge lies above the acknowledgement it rode on
// reports data held - a D-SACK (RFC 2883) as well, whose octets above SND.UNA Linux marks as held like any other
// (tcp_sacktag_one) - and none at or below it (tcp_is_sackblock_valid). An acknowledgement that then stops in front
// of such data or inside it is reneging to the peer (TcpExt.TCPSACKReneging).
template<typename Sizing>
[[nodiscard]] bool renegedAsThePeerReadsIt(LossBoard<Sizing> const& board) {
    std::vector<std::pair<std::uint32_t, std::uint32_t>> reported;
    for(auto const& sent : board.sent) {
        if((sent.flags & tcp_flag::ack) == 0) { continue; }
        for(auto const& [left, right] : reported) {
            if(sent.ack >= left && sent.ack < right) { return true; }
        }
        std::erase_if(reported, [&](auto const& range) { return range.second <= sent.ack; });
        for(auto const& block : sent.blocks) {
            if(block.first > sent.ack) { reported.push_back(block); }
        }
    }
    return false;
}

// A repeat of parked data that carries more than is parked. A peer re-segments what it sends again - Linux cuts a
// retransmission to the receive window and later joins it to the segment behind it (tcp_retrans_try_collapse) - so
// what is parked short may come again a full segment long, beginning where a parked block begins. The octets behind
// what is parked are new: they are parked with it. With D-SACK the octets that arrived twice are reported - what is
// parked from there on, two blocks here, inside the block holding them (RFC 2883 section 4) - not the whole repeat:
// reported whole, the first block ran past the data held, and the peer took it for data held (a block above its
// SND.UNA, D-SACK or not); the acknowledgement that then stopped at the end of what was parked reneged on it.
template<typename Board>
void testARepeatLongerThanWhatIsParked() {
    std::printf("a repeat of parked data that carries more than is parked\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    (void)board.measured(c);
    std::uint32_t const una = c->sndUna.value();

    // Octets 300 to 400 arrive, then 400 to 450; 0 to 300 do not: parked, reported.
    using Blocks = std::vector<std::pair<std::uint32_t, std::uint32_t>>;
    peer(board, 300, 100, una);
    peer(board, 400, 50, una);
    check(!board.sent.empty() && board.sent.back().ack == 0
            && board.sent.back().blocks == Blocks{{300, 450}},
          "precondition: 300 to 450 parked and reported");

    // 300 to 600 in one segment: 300 to 450 for the second time, 450 to 600 for the first.
    board.sent.clear();
    auto const duplicates = board.stats().tcpRxDuplicateSegments;
    peer(board, 300, 300, una);
    check(board.stats().tcpRxDuplicateSegments == duplicates + 1,
          "counted once as a duplicate, over two parked blocks");
    if constexpr(Board::Traits::tcpDuplicateSack) {
        check(!board.sent.empty() && board.sent.back().blocks == Blocks{{300, 450}, {300, 600}},
              "the D-SACK block is the octets that came twice, inside the block that holds them");
    } else {
        check(!board.sent.empty() && board.sent.back().blocks == Blocks{{300, 600}},
              "what came for the first time is parked behind what came twice");
    }
    peer(board, 0, 300, una);
    check(!renegedAsThePeerReadsIt(board),
          "no acknowledgement stops at or inside a range the peer was told is held");
    check(!board.sent.empty() && board.sent.back().ack == 600,
          "the hole comes: all 600 octets acknowledged, without the peer sending any again");
    check(readsInOrder(stream, 600), "the application reads the 600 octets in order");
}

// The queue has room for the hole and for all that is reported behind it: nothing is held back, with a place left in
// the table of parked segments and with none. Held back all the same, the octet before the reported data waits in a
// free place and the drain takes everything in the same pass - only the count tells; without a place the
// acknowledgement stops one octet short.
template<typename Board>
void testNothingIsHeldBackWithRoomForAll(std::uint32_t reported) {
    std::printf("room for the hole and the %u segments reported behind it\n",
                static_cast<unsigned>(reported));
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream) {
        check(false, "precondition: a connection the application holds");
        return;
    }
    (void)board.measured(c);
    std::uint32_t const una = c->sndUna.value();
    std::uint32_t const all = 300 * (reported + 1);
    for(std::uint32_t at = 300; at != all; at += 300) { peer(board, at, 300, una); }
    check(!board.sent.empty() && board.sent.back().blocks.size() == 1
            && board.sent.back().blocks[0].first == 300 && board.sent.back().blocks[0].second == all
            && c->rx.freeSpace() >= all,
          "precondition: all behind the hole is reported, and the queue has room for everything");

    board.sent.clear();
    auto const heldBefore = board.stats().tcpRxHeldBack;
    peer(board, 0, 300, una);
    check(!board.sent.empty() && board.sent.back().ack == all,
          "the hole comes: all is acknowledged");
    check(board.stats().tcpRxHeldBack == heldBefore, "and nothing was held back");
    check(readsInOrder(stream, all), "the application reads it in order");
}

}   // namespace

int main() {
    std::printf("TCP never stops its acknowledgement at data it reported\n");
    forEachPeerShiftAndFamily([] {
        testTheAcknowledgementDoesNotStopAtReportedData<LossBoard<Shared>>();
        testARetransmissionOverlappingTheReportedData<LossBoard<Shared>>();
        testTheHoldEndsWhenNoRingCanGrow<LossBoard<Shared>>(1);
        testTheHoldEndsWhenNoRingCanGrow<LossBoard<Shared>>(601);
        testTheHoldWaitsOutTheOrdinaryRepair<LossBoard<Shared>>();
        testAHoldTheDrainResolvesLeavesNothingHeld<LossBoard<Shared>>();
        testAHoldTheDrainMakesEndsLikeAnyOther<LossBoard<Shared>>();
        testARepeatLongerThanWhatIsParked<LossBoard<Shared>>();
        testNothingIsHeldBackWithRoomForAll<LossBoard<Shared>>(Shared::tcp.oooBlocks - 2);
        testNothingIsHeldBackWithRoomForAll<LossBoard<Shared>>(Shared::tcp.oooBlocks);
        std::printf("behind a staging ring\n");
        testTheHoldEndsWhenNoRingCanGrow<StagedBoard<Shared>>(1);
        testTheHoldWaitsOutTheOrdinaryRepair<StagedBoard<Shared>>();
        testTheHoldLastsUntilItsAcknowledgementHasLeft<StagedBoard<Shared>>();
        testTheHoldLastsUntilItsAcknowledgementHasLeft<StagedBoard<SharedReserve>>();
        testTheHoldLastsUntilItsAcknowledgementHasLeft<StagedBoard<SharedOnALinkRing>>();
        testTheHoldEndsThoughItsAcknowledgementWasDropped<StagedBoard<Shared>>();
        testTheHoldEndsThoughItsAcknowledgementWasDropped<StagedBoard<SharedReserve>>();
        std::printf("with D-SACK\n");
        testTheAcknowledgementDoesNotStopAtReportedData<LossBoard<SharedDuplicate>>();
        testARetransmissionOverlappingTheReportedData<LossBoard<SharedDuplicate>>();
        testTheHoldEndsWhenNoRingCanGrow<LossBoard<SharedDuplicate>>(1);
        testTheHoldEndsWhenNoRingCanGrow<LossBoard<SharedDuplicate>>(601);
        testARepeatLongerThanWhatIsParked<LossBoard<SharedDuplicate>>();
        std::printf("with a floor of two blocks\n");
        testTheHoldEndsWhenNoRingCanGrow<LossBoard<SharedFloor>>(1);
        testTheHoldWaitsOutTheOrdinaryRepair<LossBoard<SharedFloor>>();
        std::printf("on a link with a receive ring of its own\n");
        testTheHoldEndsWhenNoRingCanGrow<LossBoard<SharedOnALinkRing>>(1);
        testTheHoldWaitsOutTheOrdinaryRepair<LossBoard<SharedOnALinkRing>>();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

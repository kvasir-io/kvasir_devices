// Only a taken reservation counts among the reserving connections.
//
// A shared arena lets `tcp.arenaReservingConnections` connections keep a block a ring (Tcp::mayReserve): the cap is
// what lets the arena be smaller than every connection's reservation together. A connection takes its reservation when
// it becomes established (TcpConnection::reserveBuffers), or on a later service pass when there was no place then
// (Tcp::restoreReservation). The count used to take every connection whose receive ring had a reservation set - and a
// slot's rings started with one before it had taken anything. So an open in SYN-SENT, which holds no block and may wait
// 243 s for an answer that never comes, and a simultaneous open in SYN-RECEIVED took places among the reserving: with
// the cap at two, two unanswered opens left an established connection without a reservation for as long as they lasted,
// and a connection that queued into the whole arena left it unable to queue one octet. And the connection being
// established counted itself, so at its third leg it found one place fewer than the service pass after it did. Now a
// slot's rings start with no reservation (TcpConnection::resetState). Linux charges a socket for what it holds: a
// request sock (SYN-RECEIVED) has no memory accounting at all (net/ipv4/tcp_output.c, tcp_make_synack ->
// net/core/sock.c, skb_set_owner_w: a socket that is not a full one takes no sk_wmem_alloc), an open in SYN-SENT the
// one SYN in its queue (net/ipv4/tcp_output.c, tcp_connect: tcp_stream_alloc_skb, forced), and a child starts with
// nothing reserved (net/core/sock.c, sk_clone_lock: sk_forward_alloc and sk_reserved_mem zero).
//
// The peer is the test (TcpLossBoard.hpp). Six connections over sixteen blocks of 512 octets, no floor; two of them
// may hold a reservation of a block a ring, and a send queue of 8192 octets can take every block of the arena
// while the peer's window admits it (TcpConnection::sendGrowth).

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <type_traits>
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

struct Reserving : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                = 6,
                                      .listeners                  = 2,
                                      .rxBytes                    = 4096,
                                      .txBytes                    = 8192,
                                      .oooBlocks                  = 4,
                                      .arenaBlocks                = 16,
                                      .arenaBlockBytes            = 512,
                                      .arenaReservedBlocksPerConn = 1,
                                      .arenaReservingConnections  = 2,
                                      .arenaFloorBlocks           = 0};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

using Board      = LossBoard<Reserving>;
using Connection = std::remove_cvref_t<decltype(std::declval<Board&>().stack.tcp.conns.front())>;

constexpr std::size_t arenaBlocks = Board::Traits::tcpArenaBlocks;

// The arena's blocks no ring holds.
[[nodiscard]] std::size_t arenaFree(Board const& board) {
    std::size_t held = 0;
    for(auto const& connection : board.stack.tcp.conns) { held += connection.arenaBlocksHeld(); }
    return arenaBlocks - held;
}

// An open to the peer's `port`, nobody answering yet.
[[nodiscard]] Connection* open(Board&        board,
                               std::uint16_t port) {
    return board.stack.tcp.connect(inFamily(peerIp), port, FuzzClock::now());
}

// The peer's SYN-ACK to an open: the connection is established when it returns, its third leg sent.
void answer(Board&        board,
            Connection*   connection,
            std::uint16_t port) {
    auto synAck = segment(port,
                          connection->localPort,
                          5000,
                          (connection->iss + 1U).value(),
                          static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                          65535);
    deliver(board.stack, synAck);
}

// The peer's own SYN crossing ours (RFC 9293 section 3.5, figure 8): the open goes to SYN-RECEIVED and stays there
// until the peer acknowledges our SYN.
void crossingSyn(Board&        board,
                 Connection*   connection,
                 std::uint16_t port) {
    auto syn = segment(port, connection->localPort, 7000, 0, tcp_flag::syn, 65535);
    deliver(board.stack, syn);
}

// An open answered: established, holding its reservation - a block a ring - and nothing else.
[[nodiscard]] bool reserving(Connection const* connection) {
    return connection != nullptr && connection->established() && connection->holdsReservation()
        && connection->tx.blocksHeld() == 1 && connection->rx.blocksHeld() == 1;
}

// Two opens in SYN-SENT that nobody answers. They hold no block and take no place: the next two connections
// established get theirs at the third leg, and keep them while the opens retry - and the first one can queue into
// its reserved block while another connection has queued into every other block of the arena.
void testUnansweredOpensTakeNoPlace() {
    Board board;
    auto* b = open(board, 9001);
    auto* c = open(board, 9002);
    check(b != nullptr && c != nullptr && b->state == TcpState::synSent
            && c->state == TcpState::synSent && b->arenaBlocksHeld() == 0
            && c->arenaBlocksHeld() == 0,
          "unanswered opens: precondition - two in SYN-SENT, no block held");
    if(b == nullptr || c == nullptr) { return; }
    check(!b->holdsReservation() && !c->holdsReservation() && b->rx.reserved() == 0
            && b->tx.reserved() == 0,
          "  neither has taken a reservation, and neither ring has one "
          "(TcpConnection::holdsReservation)");

    auto* a = open(board, 9000);
    if(a == nullptr) {
        check(false, "  precondition - a third open");
        return;
    }
    answer(board, a, 9000);
    check(reserving(a), "  the first connection established reserves at its third leg");
    auto* f = open(board, 9003);
    if(f == nullptr) {
        check(false, "  precondition - a fourth open");
        return;
    }
    answer(board, f, 9003);
    check(reserving(f), "  and so does the second: the two places are theirs");
    board.run(3000ms);
    check(
      b->state == TcpState::synSent && c->state == TcpState::synSent && reserving(a)
        && reserving(f),
      "  three seconds of service passes later the opens still retry, and both keep their places");

    std::vector<std::byte> const stream(8192, std::byte{0x5a});
    std::size_t const            queued = f->send(std::span<std::byte const>{stream});
    check(queued == (arenaBlocks - 3) * 512 && arenaFree(board) == 0,
          "  the second queues into every block left - all but the first one's two and its own "
          "receive block ("
            + std::to_string(queued) + " octets, " + std::to_string(arenaFree(board))
            + " blocks free)");
    check(a->sendSpace() == 512 && a->send(std::span<std::byte const>{stream}.first(512)) == 512,
          "  the first still queues 512 octets: its reserved block");
}

// Two opens in SYN-RECEIVED, each met by the peer's own SYN. They take no place either.
void testCrossingOpensTakeNoPlace() {
    Board board;
    auto* b = open(board, 9001);
    auto* c = open(board, 9002);
    if(b == nullptr || c == nullptr) {
        check(false, "crossing opens: precondition - two opens");
        return;
    }
    crossingSyn(board, b, 9001);
    crossingSyn(board, c, 9002);
    check(b->state == TcpState::synReceived && c->state == TcpState::synReceived
            && b->arenaBlocksHeld() == 0 && c->arenaBlocksHeld() == 0,
          "crossing opens: precondition - two in SYN-RECEIVED, no block held");
    check(!b->holdsReservation() && !c->holdsReservation(), "  neither has taken a reservation");
    auto* a = open(board, 9000);
    auto* f = open(board, 9003);
    if(a == nullptr || f == nullptr) {
        check(false, "  precondition - two more opens");
        return;
    }
    answer(board, a, 9000);
    answer(board, f, 9003);
    check(reserving(a) && reserving(f),
          "  the two connections established take both places at their third legs");
    board.run(500ms);
    check(reserving(a) && reserving(f), "  and keep them");
}

// The place is the same at the third leg as on the service pass: a connection being established is not one of
// the reserving connections yet. With one connection holding a place, the next takes the other at once - one the
// peer opened (Tcp::promote) as well as one of ours.
void testTheThirdLegCountsTheOthers() {
    Board board;
    auto* a = open(board, 9000);
    if(a == nullptr) {
        check(false, "third leg: precondition - an open");
        return;
    }
    answer(board, a, 9000);
    check(reserving(a), "third leg: the first connection reserves");
    auto* f = establish(board.stack, listening, peerPort);
    check(reserving(f),
          "  the peer's connection takes the last place at its third leg, before any service pass");
}

// A slot reused after an orderly close starts as a slot never used: the open the slot takes next holds no place while
// it waits.
void testAReusedSlotTakesNoPlace() {
    Board board;
    auto* a = open(board, 9000);
    auto* f = open(board, 9001);
    if(a == nullptr || f == nullptr) {
        check(false, "reused slot: precondition - two opens");
        return;
    }
    answer(board, a, 9000);
    answer(board, f, 9001);
    check(reserving(a) && reserving(f), "reused slot: two connections hold both places");
    // The peer closes first; we close behind it (CLOSE-WAIT, LAST-ACK), and the peer acknowledges our FIN.
    auto const ourNext = (a->iss + 1U).value();
    auto       fin     = segment(9000,
                                 a->localPort,
                                 5001,
                                 ourNext,
                                 static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack),
                                 65535);
    deliver(board.stack, fin);
    a->close();
    board.run(1ms);
    auto last = segment(9000, a->localPort, 5002, ourNext + 1U, tcp_flag::ack, 65535);
    deliver(board.stack, last);
    check(a->closed() && !a->aborted() && !a->holdsReservation() && a->arenaBlocksHeld() == 0,
          "  the first is closed in order, its reservation gone with both directions "
          "(TcpConnection::finishReservations)");
    board.stack.tcp.release(a);
    auto* b = open(board, 9002);
    check(b == a && b->state == TcpState::synSent && !b->holdsReservation() && b->rx.reserved() == 0
            && b->tx.reserved() == 0,
          "  an open takes the slot without the reservation the connection before it held");
    auto* e = open(board, 9003);
    if(b != a || e == nullptr) {
        check(false, "  precondition - an open in the slot, and one more");
        return;
    }
    answer(board, e, 9003);
    check(
      reserving(e) && b->state == TcpState::synSent,
      "  the next connection established takes the place the first gave back, at its third leg");
}

// The cap still binds: with both places taken a third connection reserves nothing - at its third leg or on a
// service pass, with an open in the handshake beside it - and takes the place an aborted one gave up on the next
// service pass.
void testTheCapStillBinds() {
    Board board;
    auto* waiting = open(board, 9009);
    auto* a       = open(board, 9000);
    auto* f       = open(board, 9001);
    auto* e       = open(board, 9002);
    if(waiting == nullptr || a == nullptr || f == nullptr || e == nullptr) {
        check(false, "cap: precondition - four opens");
        return;
    }
    answer(board, a, 9000);
    answer(board, f, 9001);
    answer(board, e, 9002);
    board.run(10ms);
    check(reserving(a) && reserving(f), "cap: two connections hold both places");
    check(e->established() && !e->holdsReservation() && e->arenaBlocksHeld() == 0
            && e->rx.reserved() == 0 && e->tx.reserved() == 0,
          "  the third is established without a reservation, holding nothing");
    auto* passive = establish(board.stack, listening, peerPort);
    check(passive != nullptr && passive->established() && !passive->holdsReservation()
            && passive->arenaBlocksHeld() == 0,
          "  and so is one the peer opens, at its third leg");
    auto reset = segment(9000, a->localPort, 5001, 0, tcp_flag::rst, 0);
    deliver(board.stack, reset);
    check(a->closed() && a->aborted() && !a->holdsReservation(),
          "  the peer resets the first: it gives its place up (TcpConnection::abortBuffers)");
    board.run(1ms);
    check(reserving(e) && waiting->state == TcpState::synSent,
          "  the next service pass gives the place to the third, the open still in SYN-SENT");
}

// A reserved block that was lent when its ring asked for it - the arena empty at that moment - is claimed in the first
// pass after one is free, whichever of the two rings lacks it (TcpConnection::reservationInHand).
void testAMissingBlockIsClaimed() {
    for(bool const receiving : {true, false}) {
        std::string const which = receiving ? "receive" : "send";
        Board             board;
        auto*             a    = open(board, 9000);
        auto*             most = open(board, 9001);
        if(a == nullptr || most == nullptr) {
            check(false, "missing: precondition - two opens");
            return;
        }
        answer(board, a, 9000);
        answer(board, most, 9001);
        auto const reserve = [&](std::size_t blocks) {
            if(receiving) {
                a->rx.setReserved(blocks);
            } else {
                a->tx.setReserved(blocks);
            }
        };
        reserve(0);
        std::vector<std::byte> const all(arenaBlocks * Reserving::tcp.arenaBlockBytes);
        (void)most->tx.push_back(std::span<std::byte const>{all});
        reserve(1);
        board.stack.tcp.service(FuzzClock::now());
        check(arenaFree(board) == 0 && a->holdsReservation() && a->arenaBlocksHeld() == 1,
              "missing: no block is left for the " + which + " ring's reservation");
        most->tx.clear();
        board.stack.tcp.service(FuzzClock::now());
        check(reserving(a), "  the first pass after some came back takes it");
    }
}

// A handshake in the listen backlog that the peer keeps alive by repeating its SYN - each SYN-ACK the repeat draws
// restarts the handshake's timer (Tcp::processHalfOpen) - holds no place however long it waits: it is no connection
// yet. Two connections established meanwhile take both places, and at its third leg it takes the place one of them
// gave up, counting only the others.
void testAHandshakeKeptAliveTakesNoPlace() {
    Board               board;
    std::uint16_t const port = 41080;
    auto                syn  = segment(port, listening, 1000, 0, tcp_flag::syn, 65535);
    deliver(board.stack, syn);
    auto const* half = findHalfOpen(board.stack, port, listening);
    check(half != nullptr,
          "kept-alive handshake: precondition - a handshake in the listen backlog");
    if(half == nullptr) { return; }
    auto const iss   = half->iss;
    auto const fired = board.stats().tcpRetransmitTimeouts;
    board.run(600ms);
    auto again = segment(port, listening, 1000, 0, tcp_flag::syn, 65535);
    deliver(board.stack, again);
    auto* a = open(board, 9000);
    auto* f = open(board, 9001);
    if(a == nullptr || f == nullptr) {
        check(false, "  precondition - two opens");
        return;
    }
    answer(board, a, 9000);
    answer(board, f, 9001);
    check(reserving(a) && reserving(f),
          "  two connections established while it waits take both places");
    // 1.5 s: past the deadline the first SYN-ACK set (1 s), short of the one the repeat at 600 ms set (1.6 s).
    board.run(900ms);
    check(
      board.stats().tcpRetransmitTimeouts == fired
        && findHalfOpen(board.stack, port, listening) != nullptr && reserving(a) && reserving(f),
      "  1.5 s in, the repeat has restarted the handshake's timer: not fired, still waiting, no "
      "place taken");
    auto reset = segment(9000, a->localPort, 5001, 0, tcp_flag::rst, 0);
    deliver(board.stack, reset);
    check(a->closed() && a->aborted() && !a->holdsReservation(),
          "  the peer resets the first: its place is free");
    auto third = segment(port, listening, 1001, (iss + 1U).value(), tcp_flag::ack, 65535);
    deliver(board.stack, third);
    check(reserving(findConn(board.stack, port, listening)),
          "  the handshake's third leg takes that place at once, counting only the others");
}

// The same places, two blocks a ring: the other shape of an arena (a 10BASE-T1S board's 32 blocks as 2 x 6 instead of
// 1 x 8).
struct ReservingTwo : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                = 6,
                                      .listeners                  = 2,
                                      .rxBytes                    = 4096,
                                      .txBytes                    = 8192,
                                      .oooBlocks                  = 4,
                                      .arenaBlocks                = 16,
                                      .arenaBlockBytes            = 512,
                                      .arenaReservedBlocksPerConn = 2,
                                      .arenaReservingConnections  = 2,
                                      .arenaFloorBlocks           = 0};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// The same places, one block to send with and two to receive with.
struct ReservingMoreToReceive : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                  = 6,
                                      .listeners                    = 2,
                                      .rxBytes                      = 4096,
                                      .txBytes                      = 8192,
                                      .oooBlocks                    = 4,
                                      .arenaBlocks                  = 16,
                                      .arenaBlockBytes              = 512,
                                      .arenaReservedBlocksPerConn   = 1,
                                      .arenaReservedRxBlocksPerConn = 2,
                                      .arenaReservingConnections    = 2,
                                      .arenaFloorBlocks             = 0};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// The arena owes a place what both its rings are promised, and only where a floor keeps it (BufferArena::owed).
template<std::size_t Send, std::size_t Receive, std::size_t Floor>
struct Promising : ReservingMoreToReceive {
    static constexpr TcpSizing tcp = [] {
        TcpSizing sizing                    = ReservingMoreToReceive::tcp;
        sizing.arenaReservedBlocksPerConn   = Send;
        sizing.arenaReservedRxBlocksPerConn = Receive;
        sizing.arenaFloorBlocks             = Floor;
        return sizing;
    }();
};

static_assert(ResolvedTraits<Promising<1,
                                       1,
                                       1>>::tcpArenaPromised
              == 4);
static_assert(ResolvedTraits<Promising<1,
                                       2,
                                       1>>::tcpArenaPromised
              == 6);
static_assert(ResolvedTraits<Promising<2,
                                       1,
                                       1>>::tcpArenaPromised
              == 6);
static_assert(ResolvedTraits<Promising<1,
                                       2,
                                       0>>::tcpArenaPromised
              == 0);
// Not set, it is the send ring's.
static_assert(ResolvedTraits<ReservingTwo>::tcpArenaReservedRx == 2);

// A ring's reservation, and nothing beyond it, held.
template<typename Ring>
[[nodiscard]] bool keepsReserved(Ring const& ring,
                                 std::size_t blocks) {
    return ring.reserved() == blocks && ring.blocksHeld() == blocks;
}

// Three connections to the peer's ports 9000 to 9002, established: the first two hold both places, the third none.
template<typename B>
[[nodiscard]] auto threeEstablished(B&                 board,
                                    std::string const& shape) {
    using C = std::remove_cvref_t<
      decltype(*board.stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now()))>;
    std::array<C*, 3> on = {};
    for(std::uint16_t k = 0; k < 3; ++k) {
        on[k] = board.stack.tcp.connect(inFamily(peerIp),
                                        static_cast<std::uint16_t>(9000 + k),
                                        FuzzClock::now());
        if(on[k] == nullptr) { return on; }
        auto synAck = segment(static_cast<std::uint16_t>(9000 + k),
                              on[k]->localPort,
                              5000,
                              (on[k]->iss + 1U).value(),
                              static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                              65535);
        deliver(board.stack, synAck);
    }
    board.run(10ms);
    constexpr std::size_t reserved   = B::Traits::tcpArenaReserved;
    constexpr std::size_t reservedRx = B::Traits::tcpArenaReservedRx;
    check(on[0]->holdsReservation() && keepsReserved(on[0]->tx, reserved)
            && keepsReserved(on[0]->rx, reservedRx) && on[1]->holdsReservation()
            && on[2]->established() && !on[2]->holdsReservation(),
          shape + ": precondition - two connections hold both places, " + std::to_string(reserved)
            + " block(s) to send with and " + std::to_string(reservedRx)
            + " to receive with, the third none");
    return on;
}

// The peer closes first, with octets the application has not read yet behind its FIN: nothing more arrives, so the
// receive ring's reservation goes at once (CLOSE-WAIT), its blocks as the octets are read; the send ring keeps its
// own for what the application still sends. The application closes: LAST-ACK holds nothing, and the third connection
// - in CLOSE-WAIT itself by then - takes the place on the next service pass, not once the peer has acknowledged the
// FIN: a reservation for its send ring only.
template<typename Sizing>
void testThePeerClosesFirst(std::string const& shape) {
    LossBoard<Sizing>     board;
    constexpr std::size_t reserved = LossBoard<Sizing>::Traits::tcpArenaReserved;
    auto const            on       = threeEstablished(board, shape + ", the peer closes first");
    auto* const           a        = on[0];
    auto* const           e        = on[2];
    if(a == nullptr || e == nullptr) { return; }
    std::vector<std::byte> const text(700, std::byte{0x33});
    auto const                   ourNext = (a->iss + 1U).value();
    auto finned = segment(9000,
                          a->localPort,
                          5001,
                          ourNext,
                          static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack | tcp_flag::psh),
                          65535,
                          std::span<std::byte const>{text});
    deliver(board.stack, finned);
    check(a->state == TcpState::closeWait && a->rx.reserved() == 0 && a->rx.size() == text.size()
            && keepsReserved(a->tx, reserved) && a->holdsReservation(),
          "  CLOSE-WAIT: the receive ring keeps the 700 unread octets but no reservation; the send "
          "ring keeps "
            + std::to_string(reserved) + " block(s), and the place");
    std::array<std::byte, 1024> into{};
    check(a->receive(std::span<std::byte>{into}).size() == text.size() && a->rx.blocksHeld() == 0,
          "  read, the receive ring holds no block");
    auto finE = segment(9002,
                        e->localPort,
                        5001,
                        (e->iss + 1U).value(),
                        static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack),
                        65535);
    deliver(board.stack, finE);
    check(e->state == TcpState::closeWait && !e->holdsReservation(),
          "  the third, without a place, is in CLOSE-WAIT too");
    a->close();
    board.run(1ms);
    check(
      a->state == TcpState::lastAck && a->arenaBlocksHeld() == 0 && !a->holdsReservation(),
      "  LAST-ACK: the application closed, both directions have ended - no block held, no place");
    board.run(1ms);
    check(e->holdsReservation() && keepsReserved(e->tx, reserved) && e->rx.reserved() == 0
            && e->rx.blocksHeld() == 0,
          "  the next service pass gives the place to the third, the FIN still unacknowledged: "
            + std::to_string(reserved) + " block(s) for its send ring, none for the receive ring");
    auto last = segment(9000,
                        a->localPort,
                        5001 + static_cast<std::uint32_t>(text.size()) + 1U,
                        ourNext + 1U,
                        tcp_flag::ack,
                        65535);
    deliver(board.stack, last);
    check(a->closed() && !a->aborted() && a->arenaBlocksHeld() == 0,
          "  closed in order, holding nothing");
}

// We close first, with octets still queued: the send ring's reservation goes at the close, its blocks as the peer
// acknowledges them; the receive ring keeps its own while the peer may still send (FIN-WAIT-1, FIN-WAIT-2: a
// half-close), and the connection its place. The peer's FIN ends that too: TIME-WAIT holds nothing for its linger,
// and the third connection takes the place.
template<typename Sizing>
void testWeCloseFirst(std::string const& shape) {
    LossBoard<Sizing>     board;
    constexpr std::size_t reserved   = LossBoard<Sizing>::Traits::tcpArenaReserved;
    constexpr std::size_t reservedRx = LossBoard<Sizing>::Traits::tcpArenaReservedRx;
    auto const            on         = threeEstablished(board, shape + ", we close first");
    auto* const           a          = on[0];
    auto* const           e          = on[2];
    if(a == nullptr || e == nullptr) { return; }
    std::vector<std::byte> const stream(1500, std::byte{0x44});
    check(a->send(std::span<std::byte const>{stream}) == stream.size(), "  1500 octets queued");
    a->close();
    check(a->tx.reserved() == 0 && keepsReserved(a->rx, reservedRx) && a->holdsReservation(),
          "  closed: the send ring has no reservation left, the receive ring keeps "
            + std::to_string(reservedRx) + " block(s), and the place");
    board.run(200ms);
    check(a->state == TcpState::finWait1 && a->tx.size() == stream.size(),
          "  FIN-WAIT-1: the octets and the FIN out, nothing acknowledged");
    auto const ourNext = (a->iss + 1U).value();
    auto       acked   = segment(9000,
                                 a->localPort,
                                 5001,
                                 ourNext + static_cast<std::uint32_t>(stream.size()) + 1U,
                                 tcp_flag::ack,
                                 65535);
    deliver(board.stack, acked);
    check(a->state == TcpState::finWait2 && a->tx.blocksHeld() == 0
            && keepsReserved(a->rx, reservedRx) && a->holdsReservation() && !e->holdsReservation(),
          "  FIN-WAIT-2: all acknowledged, the send ring holds no block; the receive ring and the "
          "place stay");
    auto fin = segment(9000,
                       a->localPort,
                       5001,
                       ourNext + static_cast<std::uint32_t>(stream.size()) + 1U,
                       static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack),
                       65535);
    deliver(board.stack, fin);
    check(a->state == TcpState::timeWait && a->arenaBlocksHeld() == 0 && !a->holdsReservation(),
          "  TIME-WAIT: no block held, no place");
    board.run(1ms);
    check(e->holdsReservation() && keepsReserved(e->tx, reserved)
            && keepsReserved(e->rx, reservedRx),
          "  the next service pass gives the place to the third, the first still lingering");
}

// The application lets go of an established connection: the stack closes it (FIN-WAIT-1) and nobody reads or
// writes through it again. It holds no block from then on - a connection whose handle is gone is not counted among
// the reserving ones (holdsReservation), so a reservation it kept would be one beyond what the cap bounds the arena
// for: the third connection takes the place it gave up.
template<typename Sizing>
void testALetGoConnectionHoldsNothing(std::string const& shape) {
    LossBoard<Sizing> board;
    auto const        on = threeEstablished(board, shape + ", let go");
    auto* const       a  = on[0];
    auto* const       e  = on[2];
    if(a == nullptr || e == nullptr) { return; }
    board.stack.tcp.release(a);
    check(a->arenaBlocksHeld() == 0 && a->rx.reserved() == 0 && a->tx.reserved() == 0,
          "  released: no block held, no reservation");
    board.run(1ms);
    std::size_t reservedHeld = 0;
    for(auto const& connection : board.stack.tcp.conns) {
        reservedHeld += connection.rx.reserved() + connection.tx.reserved();
    }
    check(a->state == TcpState::finWait1 && e->holdsReservation()
            && reservedHeld == LossBoard<Sizing>::Traits::tcpArenaReservations,
          "  FIN-WAIT-1 without a handle; the third holds the place, and the reservations held are "
          "the cap's: "
            + std::to_string(reservedHeld) + " blocks");
}

// The application lets go of an open still in its handshake: the stack aborts it on the next service pass
// (Tcp::release). The peer's SYN-ACK before that pass establishes it without a handle - nothing is written through it
// again, so its send ring takes no reservation either (TcpConnection::sendsMore). Taken, it was a block beside the
// cap's until that pass: a connection whose handle is gone is not counted among the reserving ones, and the next two
// connections established took both places beside it.
template<typename Sizing>
void testAnOpenLetGoInItsHandshakeReservesNothing(std::string const& shape) {
    LossBoard<Sizing>     board;
    constexpr std::size_t reserved   = LossBoard<Sizing>::Traits::tcpArenaReserved;
    constexpr std::size_t reservedRx = LossBoard<Sizing>::Traits::tcpArenaReservedRx;
    auto&                 tcp        = board.stack.tcp;
    auto const            answered   = [&](auto* connection, std::uint16_t port) {
        auto synAck = segment(port,
                              connection->localPort,
                              5000,
                              (connection->iss + 1U).value(),
                              static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                              65535);
        deliver(board.stack, synAck);
    };
    auto* const b = tcp.connect(inFamily(peerIp), 9005, FuzzClock::now());
    if(b == nullptr) {
        check(false, shape + ", let go in the handshake: precondition - an open");
        return;
    }
    tcp.release(b);
    answered(b, 9005);
    check(b->established() && !b->used && b->tx.reserved() == 0 && b->rx.reserved() == 0
            && b->arenaBlocksHeld() == 0,
          shape
            + ", let go in the handshake: answered before the next service pass, established "
              "without its handle - no reservation, no block");
    auto* const a = tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    auto* const f = tcp.connect(inFamily(peerIp), 9001, FuzzClock::now());
    if(a == nullptr || f == nullptr) {
        check(false, "  precondition - two more opens");
        return;
    }
    answered(a, 9000);
    answered(f, 9001);
    std::size_t reservedHeld = 0;
    for(auto const& connection : tcp.conns) {
        reservedHeld += connection.rx.reserved() + connection.tx.reserved();
    }
    check(a->holdsReservation() && f->holdsReservation()
            && reservedHeld == 2 * (reserved + reservedRx),
          "  the next two established take both places, and the reservations held are the cap's: "
            + std::to_string(reservedHeld) + " blocks");
    board.run(1ms);
    check(b->closed() && b->arenaBlocksHeld() == 0, "  the service pass aborts the one let go");
}

// With a floor, a connection without a place takes that of one whose peer has stopped (Tcp::yieldPlace).
struct Floored : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                = 6,
                                      .listeners                  = 2,
                                      .rxBytes                    = 4096,
                                      .txBytes                    = 8192,
                                      .oooBlocks                  = 4,
                                      .arenaBlocks                = 16,
                                      .arenaBlockBytes            = 512,
                                      .arenaReservedBlocksPerConn = 1,
                                      .arenaReservingConnections  = 2,
                                      .arenaFloorBlocks           = 1};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// What has ended of the third connection, its octets waiting for the peer's window.
struct Ended {
    char const* what;
    bool        peersFin;
    bool        closed;
    bool        letGo;
};

// Every place taken by two connections whose peers have stopped, and a third with octets the peer's window holds back:
// closed or let go, it stays ESTABLISHED (CLOSE-WAIT) until its FIN can leave. While one direction goes on it takes a
// place, for that ring, and keeps it. With both ended it can hold no reservation (TcpConnection::reserveBuffers) and
// asks for none: asking all the same, it took the place of a stopped one in every pass, whose blocks went back to the
// arena, and that one took them again in the next. The arena had two blocks more when the receivers of a link's ring
// were counted than when they were told of their parts: two connections counted that were never told of a segment, and
// an upload beside them was offered one segment of a ring of four for as long as the third waited
// (fuzz_tcp_ring_of_four).
void testWithBothDirectionsEndedNoPlaceIsTaken(Ended const& ended) {
    LossBoard<Floored> board;
    auto const         on = threeEstablished(board, ended.what);
    auto* const        e  = on[2];
    if(e == nullptr) { return; }
    auto const                   ourNext = (e->iss + 1U).value();
    std::vector<std::byte> const stream(700, std::byte{0x66});
    auto shut = segment(9002, e->localPort, 5001, ourNext, tcp_flag::ack, 0);
    deliver(board.stack, shut);
    check(e->sndWnd == 0 && e->send(std::span<std::byte const>{stream}) == stream.size(),
          "  700 octets of the third wait for the peer's window");
    if(ended.peersFin) {
        auto fin = segment(9002,
                           e->localPort,
                           5001,
                           ourNext,
                           static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack),
                           0);
        deliver(board.stack, fin);
    }
    if(ended.closed) { e->close(); }
    if(ended.letGo) { board.stack.tcp.release(e); }

    bool const both    = ended.letGo || (ended.peersFin && ended.closed);
    unsigned   without = 0;   // passes that left one of the first two without its place
    unsigned   held    = 0;   // passes in which the third had one
    unsigned   lost    = 0;   // times it had one no more
    for(int pass = 0; pass < 2000; ++pass) {
        bool const before = e->holdsReservation();
        board.run(1ms);
        bool const now = e->holdsReservation();
        if(!on[0]->holdsReservation() || !on[1]->holdsReservation()) { ++without; }
        if(now) { ++held; }
        if(before && !now) { ++lost; }
    }
    check(e->state == (ended.peersFin ? TcpState::closeWait : TcpState::established)
            && e->tx.size() == stream.size(),
          "  its octets still wait two seconds later");
    if(both) {
        check(without == 0 && held == 0,
              "  both directions ended: the first two keep their places in every pass ("
                + std::to_string(without) + " without)");
        auto* const next = establish(board.stack, listening, peerPort);
        board.run(1ms);
        auto const reservations = std::ranges::count_if(board.stack.tcp.conns, [](auto const& one) {
            return one.holdsReservation();
        });
        check(next != nullptr && next->holdsReservation() && reservations == 2,
              "  one more is let in and has a place: the ended one counts for none");
    } else {
        check(held != 0 && lost == 0 && on[0]->holdsReservation() != on[1]->holdsReservation()
                && e->tx.reserved() == (ended.closed ? 0U : 1U)
                && e->rx.reserved() == (ended.peersFin ? 0U : 1U),
              "  one direction goes on: it has the place of one that stopped, for that ring, and "
              "keeps it");
    }
}

// The peer's window bounds what the send ring takes of the arena (TcpConnection::sendGrowth): new blocks only for
// octets up to a segment past the peer's right edge; past that the application queues only into blocks the ring
// holds. Its window closed at the handshake, the connection takes 1460 octets in three blocks of 512; the window
// opened to 2048, the 1536 queued go out and the ring takes what reaches 3508 octets past SND.UNA, seven blocks; open
// wide, it takes every block the arena has spare. Unbounded, it took all 15 at once - octets that cannot leave
// before the peer reads, in blocks given back no sooner than they are acknowledged.
void testThePeersWindowBoundsTheSendRing() {
    Board board;
    auto* a = open(board, 9000);
    if(a == nullptr) {
        check(false, "a closed window: precondition - an open");
        return;
    }
    auto synAck = segment(9000,
                          a->localPort,
                          5000,
                          (a->iss + 1U).value(),
                          static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                          0);
    deliver(board.stack, synAck);
    std::vector<std::byte> const stream(8192, std::byte{0x55});
    check(a->established() && a->sndWnd == 0 && a->sendSpace() == 3 * 512,
          "a closed window: the send ring may take blocks for a segment past the right edge, 1536 "
          "octets ("
            + std::to_string(a->sendSpace()) + ")");
    check(a->send(std::span<std::byte const>{stream}) == 3 * 512 && a->tx.blocksHeld() == 3,
          "  and the application queues that much, in three blocks");
    auto opened = segment(9000, a->localPort, 5001, (a->iss + 1U).value(), tcp_flag::ack, 2048);
    deliver(board.stack, opened);
    board.run(1ms);
    check(a->sndWnd == 2048 && a->sendSpace() == 7 * 512 - 3 * 512,
          "  the window opened to 2048: blocks up to 3508 octets past SND.UNA, seven in all ("
            + std::to_string(a->sendSpace()) + " more octets)");
    check(a->send(std::span<std::byte const>{stream}) == 4 * 512 && a->tx.blocksHeld() == 7,
          "  and the application queues that much");
    auto wide = segment(9000, a->localPort, 5001, (a->iss + 1U).value(), tcp_flag::ack, 65535);
    deliver(board.stack, wide);
    std::size_t const spare = arenaFree(board);
    check(spare != 0 && a->sendSpace() == spare * 512,
          "  open wide: every spare block of the arena (" + std::to_string(spare) + ")");
}

// A link whose receive ring holds two frames, blocks of 1 KiB, two of them promised to each of eight connections to
// receive with.
struct TwoFrames : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                  = 10,
                                      .listeners                    = 2,
                                      .rxBytes                      = 16384,
                                      .txBytes                      = 16384,
                                      .rxKeepPacketBytes            = 512,
                                      .oooBlocks                    = 4,
                                      .arenaBlocks                  = 52,
                                      .arenaBlockBytes              = 1024,
                                      .arenaReservedBlocksPerConn   = 1,
                                      .arenaReservedRxBlocksPerConn = 2,
                                      .arenaReservingConnections    = 8,
                                      .arenaFloorBlocks             = 4,
                                      .linkRxBytes                  = 2 * 1448,
                                      .linkRxFills = std::chrono::microseconds{2458}};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// The handshake offers two segments also where the arena lends less, or a Linux sender cuts its segments in half for
// good (Tcp::handshakeRoom). A first flight of two that the device reads in one pass is then cut to what the arena
// lends, and the rest comes on the sender's timer. That is the opening's alone: from the first acknowledgement on the
// window is what the ring has room for, and a peer that fills it loses nothing.
void testOnlyTheFirstFlightIsCut() {
    LossBoard<TwoFrames> board;
    auto&                tcp   = board.stack.tcp;
    auto&                stats = board.stack.host.stats;
    auto const           opens = [&](std::uint16_t port) {
        auto* connection = tcp.connect(inFamily(peerIp), port, FuzzClock::now());
        return connection;
    };
    auto const answered = [&](auto* connection, std::uint16_t port) {
        std::array<std::byte, 4> const mss{std::byte{2},
                                           std::byte{4},
                                           std::byte{0x05},
                                           std::byte{0xb4}};
        auto synAck = segmentWithOptions(port,
                                         connection->localPort,
                                         5000,
                                         (connection->iss + 1U).value(),
                                         static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                                         65535,
                                         mss);
        deliver(board.stack, synAck);
    };
    // Seven whose send rings take what the arena lends.
    std::vector<std::byte> const stream(16384, std::byte{0x55});
    for(std::uint16_t port = 9000; port < 9007; ++port) {
        auto* const connection = opens(port);
        if(connection == nullptr) {
            check(false, "the first flight: precondition - an open");
            return;
        }
        answered(connection, port);
        (void)connection->send(std::span<std::byte const>{stream});
    }
    auto* const upload = opens(9100);
    if(upload == nullptr) {
        check(false, "the first flight: precondition - the upload");
        return;
    }
    std::size_t const offered = board.sent.back().window;
    answered(upload, 9100);
    std::size_t const room = upload->rx.freeSpace();
    check(offered >= 2 * 1448 && room == 2048,
          "the first flight: " + std::to_string(offered) + " octets offered, the arena lends "
            + std::to_string(room));

    std::uint32_t at   = 5001;
    auto const    send = [&](std::size_t octets) {
        while(octets != 0) {
            std::size_t const one  = std::min<std::size_t>(octets, 1448);
            auto              data = segment(9100,
                                             upload->localPort,
                                             at,
                                             (upload->iss + 1U).value(),
                                             tcp_flag::ack,
                                             65535,
                                             std::span<std::byte const>{stream}.first(one));
            deliver(board.stack, data);
            at += static_cast<std::uint32_t>(one);
            octets -= one;
        }
    };
    auto const read = [&] {
        std::array<std::byte, 4096> into{};
        std::size_t                 all = 0;
        while(auto const got = upload->receive(std::span<std::byte>{into}).size()) { all += got; }
        return all;
    };
    auto const cutBefore = stats.tcpRxShortAccept;
    send(2 * 1448);
    std::size_t taken = read();
    check(taken == room && stats.tcpRxShortAccept == cutBefore + 1,
          "  of two segments in one pass it takes those " + std::to_string(taken)
            + ", the second one cut");
    // From here on the peer sends all it is offered, each time in one pass.
    std::size_t moved  = 0;
    unsigned    offers = 0;
    for(int i = 0; i < 50; ++i) {
        board.run(5ms);
        at                     = 5001 + static_cast<std::uint32_t>(taken + moved);
        std::size_t const more = upload->rcvAdv - upload->rcvNxt;
        if(more == 0) { continue; }
        ++offers;
        send(more);
        moved += read();
    }
    check(offers > 40 && moved >= offers * std::size_t{1448}
            && stats.tcpRxShortAccept == cutBefore + 1,
          "  and no segment after it is cut: " + std::to_string(moved) + " octets in "
            + std::to_string(offers) + " windows, each filled");
}

// What a receive ring holding less may take from the floor (ResolvedTraits::tcpArenaRxFirst): one segment of 1460
// octets rounded up to whole blocks, one where a block holds it, at most what the ring or the slab holds.
template<std::size_t BlockBytes, std::size_t RxBytes, std::size_t Blocks = 32>
struct FirstTake : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections               = 4,
                                   .listeners                 = 2,
                                   .rxBytes                   = RxBytes,
                                   .txBytes                   = 4096,
                                   .oooBlocks                 = 4,
                                   .arenaBlocks               = Blocks,
                                   .arenaBlockBytes           = BlockBytes,
                                   .arenaReservingConnections = 1};
};

template<typename Sizing>
constexpr std::size_t firstTakeOf = ResolvedTraits<Sizing>::tcpArenaRxFirst;

static_assert(firstTakeOf<FirstTake<2048,
                                    14'480>>
              == 1);
static_assert(firstTakeOf<FirstTake<1460,
                                    14'600>>
              == 1);
static_assert(firstTakeOf<FirstTake<1459,
                                    14'600>>
              == 2);
static_assert(firstTakeOf<FirstTake<1024,
                                    8192>>
              == 2);
static_assert(firstTakeOf<FirstTake<512,
                                    8192>>
              == 3);
static_assert(firstTakeOf<FirstTake<512,
                                    1024>>
              == 2);
static_assert(firstTakeOf<FirstTake<512,
                                    8192,
                                    2>>
              == 2);
static_assert(firstTakeOf<NetFuzz::FuzzSizing> == 1);
static_assert(!ResolvedTraits<NetFuzz::FuzzSizing>::tcpSharedArena);

}   // namespace

int main() {
    std::printf("Only a taken reservation counts among the reserving connections\n");
    forEachPeerShift([] {
        testUnansweredOpensTakeNoPlace();
        testCrossingOpensTakeNoPlace();
        testTheThirdLegCountsTheOthers();
        testAReusedSlotTakesNoPlace();
        testTheCapStillBinds();
        testAMissingBlockIsClaimed();
        testAHandshakeKeptAliveTakesNoPlace();
        testThePeersWindowBoundsTheSendRing();
        testOnlyTheFirstFlightIsCut();
    });
    std::printf("\nA direction that has ended gives its ring's reservation back\n");
    forEachPeerShift([] {
        testThePeerClosesFirst<Reserving>("1 block a ring");
        testThePeerClosesFirst<ReservingTwo>("2 blocks a ring");
        testThePeerClosesFirst<ReservingMoreToReceive>("1 block to send with, 2 to receive");
        testWeCloseFirst<Reserving>("1 block a ring");
        testWeCloseFirst<ReservingTwo>("2 blocks a ring");
        testWeCloseFirst<ReservingMoreToReceive>("1 block to send with, 2 to receive");
        testALetGoConnectionHoldsNothing<Reserving>("1 block a ring");
        testALetGoConnectionHoldsNothing<ReservingTwo>("2 blocks a ring");
        testALetGoConnectionHoldsNothing<ReservingMoreToReceive>(
          "1 block to send with, 2 to receive");
        testAnOpenLetGoInItsHandshakeReservesNothing<Reserving>("1 block a ring");
        testAnOpenLetGoInItsHandshakeReservesNothing<ReservingTwo>("2 blocks a ring");
        testAnOpenLetGoInItsHandshakeReservesNothing<ReservingMoreToReceive>(
          "1 block to send with, 2 to receive");
    });
    std::printf("\nWith both directions ended a connection takes nobody's place\n");
    forEachPeerShift([] {
        testWithBothDirectionsEndedNoPlaceIsTaken(
          {.what = "let go", .peersFin = false, .closed = false, .letGo = true});
        testWithBothDirectionsEndedNoPlaceIsTaken({.what     = "closed behind the peer's FIN",
                                                   .peersFin = true,
                                                   .closed   = true,
                                                   .letGo    = false});
        testWithBothDirectionsEndedNoPlaceIsTaken(
          {.what = "closed", .peersFin = false, .closed = true, .letGo = false});
        testWithBothDirectionsEndedNoPlaceIsTaken(
          {.what = "the peer's FIN came", .peersFin = true, .closed = false, .letGo = false});
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

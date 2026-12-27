// A connection that ends in any way but in order gives its send queue back at once; what it received stays to be read.
//
// The send queue of a connection the stack gave up on - at its retransmission limit, at the user timeout, by
// keep-alive or FIN-WAIT-2's deadline, by a reset from the peer, the application's abort, the link or its address
// gone - held its blocks until the application released the handle: in seed 98 of test_sim_tcp's 'scarce, late
// reader' (5 % loss) a client connection the server reset at its retransmission limit kept 13 of the client's 32
// arena blocks, 10976 octets it would never send. Its rings kept their reservation as well, and with it the
// connection's place among the reserving connections (TcpConnection::holdsReservation). RFC 9293 section 3.10.4
// (ABORT) flushes "all segments queued for transmission (except for the RST formed above) or retransmission", and
// Linux purges the write queue when it ends a connection (tcp_input.c, tcp_done_with_error: tcp_write_queue_purge,
// then tcp_done; tcp_reset and tcp_timer.c's tcp_write_err end one through it) and leaves the receive queue to the
// reader. So does the stack now: Tcp::abort -> TcpConnection::abortBuffers, on every way to CLOSED but the orderly
// close - whose send queue is empty by then, and whose rings gave their reservations up as their directions ended
// (TcpConnection::finishReservations, test_tcp_reserving) - and from every state, FIN-WAIT-1, CLOSING and LAST-ACK too,
// where data still waits before our FIN.
//
// The peer is the test (TcpLossBoard.hpp: it offers a segment of 300 octets). The arena has sixteen blocks of 512
// octets and no floor, so every count is exact: the 700 octets the peer sends fill two blocks, a full send queue of
// 4096 octets eight.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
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

// Four connections over sixteen blocks of 512 octets; two of them may hold a reservation of a block a ring at once.
struct Purge : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                = 4,
                                      .listeners                  = 2,
                                      .rxBytes                    = 4096,
                                      .txBytes                    = 4096,
                                      .oooBlocks                  = 4,
                                      .arenaBlocks                = 16,
                                      .arenaBlockBytes            = 512,
                                      .arenaReservedBlocksPerConn = 1,
                                      .arenaReservingConnections  = 2,
                                      .arenaFloorBlocks           = 0};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

using Board = LossBoard<Purge>;

constexpr std::size_t arenaBlocks = Board::Traits::tcpArenaBlocks;
constexpr std::size_t received    = 700;    // what the peer sends: two blocks
constexpr std::size_t queueBytes  = 4096;   // a full send queue: eight blocks

// The octet the peer sends at `at` of its stream: no two neighbours alike, so a lost or doubled octet shows.
[[nodiscard]] std::byte patternAt(std::size_t at) {
    return static_cast<std::byte>((at * 7U + 3U) & 0xffU);
}

// The arena's blocks no ring holds.
template<typename Stack>
[[nodiscard]] std::size_t arenaFree(Stack const& stack) {
    std::size_t held = 0;
    for(auto const& connection : stack.tcp.conns) { held += connection.arenaBlocksHeld(); }
    return arenaBlocks - held;
}

// The peer sends `count` octets of the pattern from `from` on, at most 300 a segment, acknowledging `ack`.
template<typename Stack>
void peerSends(Stack&        stack,
               std::uint16_t port,
               std::uint32_t peerIss,
               std::size_t   from,
               std::size_t   count,
               std::uint32_t ack) {
    for(std::size_t done = 0; done < count;) {
        std::size_t const      size = std::min<std::size_t>(segment_, count - done);
        std::vector<std::byte> payload(size);
        for(std::size_t i = 0; i < size; ++i) { payload[i] = patternAt(from + done + i); }
        auto arriving = segment(port,
                                listening,
                                peerIss + 1 + static_cast<std::uint32_t>(from + done),
                                ack,
                                tcp_flag::ack,
                                65535,
                                payload);
        deliver(stack, arriving);
        stack.tcp.service(FuzzClock::now());
        done += size;
    }
}

// Whether the application reads exactly `count` octets of the pattern, and nothing after them.
template<typename Connection>
[[nodiscard]] bool readsThePattern(Connection* connection,
                                   std::size_t count) {
    std::vector<std::byte>     read;
    std::array<std::byte, 128> buffer{};
    while(true) {
        auto const got = connection->receive(std::span<std::byte>{buffer});
        if(got.empty()) { break; }
        read.insert(read.end(), got.begin(), got.end());
    }
    if(read.size() != count) { return false; }
    for(std::size_t i = 0; i < count; ++i) {
        if(read[i] != patternAt(i)) { return false; }
    }
    return true;
}

// The board's connection, taken by the application (accept: its handle holds the slot), the peer's 700 octets
// received and unread, and - unless `queue` is false - a full send queue: what the window lets out in flight, the
// rest waiting. `measured`: a round trip of data first, so that the retransmission timer is at its floor;
// `handshake`: the handshake's round trip, the first sample (RFC 6298 section 2.2).
template<typename B>
[[nodiscard]] auto* held(B&                        board,
                         bool                      queue     = true,
                         bool                      measured  = false,
                         std::chrono::milliseconds handshake = roundTrip_) {
    auto* connection = board.accepted(true, false, segment_, handshake);
    auto* handle     = board.stack.tcp.accept(listening);
    if(connection == nullptr || handle != connection) {
        return static_cast<decltype(connection)>(nullptr);
    }
    if(measured) { (void)board.measured(connection); }
    peerSends(board.stack, peerPort, 1000, 0, received, connection->sndUna.value());
    board.peerNext = received;
    if(queue) { board.send(connection, queueBytes); }
    return connection;
}

// What every abort leaves while the application still holds the handle: the send queue gone with its blocks, the
// reservations gone, the 700 octets received readable in their two blocks, nothing more to be queued.
template<typename Connection>
void checkGivenBack(Board const&       board,
                    Connection*        connection,
                    TcpCloseReason     why,
                    std::string const& how) {
    check(connection->closed() && connection->aborted() && connection->reason() == why,
          how + ": the connection ended, aborted, with that reason");
    check(connection->used, "  the application still holds the handle");
    check(connection->tx.empty() && connection->tx.blocksHeld() == 0,
          "  its send queue is gone at once: no octet and no block of it left");
    check(connection->available() == received && connection->rx.blocksHeld() == 2,
          "  what it received stays: 700 octets in two blocks");
    check(arenaFree(board.stack) == arenaBlocks - 2,
          "  the arena has every other block back (" + std::to_string(arenaFree(board.stack))
            + " of 16 free)");
    check(!connection->holdsReservation(), "  it no longer counts among the reserving connections");
    std::array<std::byte, 64> more{};
    auto const                view = connection->sendView();
    check(connection->sendSpace() == 0 && !view
            && connection->send(std::span<std::byte const>{more}) == 0,
          "  nothing more can be queued, and sendSpace() says none can");
    check(connection->sendDebug().queued == 0, "  and sendDebug() reports nothing queued");
}

// Then the application reads them, and their blocks come back as it does.
template<typename Connection>
void checkReadThenFree(Board const& board,
                       Connection*  connection) {
    check(readsThePattern(connection, received),
          "  the application reads the 700 octets it was sent, in order");
    check(
      connection->rx.blocksHeld() == 0 && arenaFree(board.stack) == arenaBlocks,
      "  and with the last octet read the last block is back: all 16 free, the handle still held");
}

// A reused slot starts as a new one: after the application lets go, the slot holds no block and no reservation - as
// a slot never used (the last of the four here) - and the next connection the slot takes reserves its block a ring
// at its third leg (TcpConnection::holdsReservation, Tcp::mayReserve: only a taken reservation counts) and holds
// nothing of the one before.
void checkTheSlotStartsClean(Board& board,
                             auto*  before) {
    board.stack.tcp.release(before);
    auto const& unused = board.stack.tcp.conns.back();
    check(before != &unused && before->arenaBlocksHeld() == 0 && before->rx.reserved() == 0
            && before->tx.reserved() == 0 && unused.rx.reserved() == 0 && unused.tx.reserved() == 0,
          "  released, the slot holds no block and no reservation, as a slot never used");
    auto* next   = board.accepted();
    auto* handle = board.stack.tcp.accept(listening);
    check(next == before && handle == next, "  the next connection takes the same slot");
    if(next != before || handle != next) { return; }
    check(next->established() && !next->aborted() && next->reason() == TcpCloseReason::none,
          "  established, not aborted, no reason");
    check(next->tx.blocksHeld() == 1 && next->rx.blocksHeld() == 1 && next->holdsReservation()
            && next->tx.empty() && next->available() == 0,
          "  holding its reservation - a block a ring - and nothing else");
    std::array<std::byte, 300> data{};
    check(next->send(std::span<std::byte const>{data}) == data.size(), "  and it sends");
}

// How long `connection` retransmits before it gives up: tcpMaxRetries times, and the timer doubles each time - 511 of
// the first (NetTraits::tcpMaxRetries), 112.4 s at the board's round trip of 20 ms. A tick of the board on top.
template<typename Connection>
[[nodiscard]] std::chrono::milliseconds retransmissionLimit(Connection const& connection) {
    return ((2 << Board::Traits::tcpMaxRetries) - 1) * connection.rto + 1ms;
}

// The retransmission limit: a round trip measured, nothing acknowledged after it.
void testTheRetransmissionLimit() {
    Board board;
    auto* connection = held(board, true, true);
    check(connection != nullptr && connection->tx.blocksHeld() == 8
            && connection->rx.blocksHeld() == 2,
          "retransmission limit: precondition - eight blocks of send queue, two received");
    if(connection == nullptr) { return; }
    board.run(retransmissionLimit(*connection));
    checkGivenBack(board, connection, TcpCloseReason::retransmitLimit, "retransmission limit");
    checkReadThenFree(board, connection);
    checkTheSlotStartsClean(board, connection);
}

// The user timeout: a handshake of 900 ms, so the timer starts at 3R = 2.7 s (RFC 6298 section 2.2) and doubles -
// timeouts at 2.7, 8.1, 18.9, 40.5 and 83.7 s, the sixth - its backoff cut to tcpRtoMax, 60 s - would come at
// 143.7 s: the user timeout (120 s without progress) comes first, long before the retransmission limit.
void testTheUserTimeout() {
    Board board;
    auto* connection = held(board, true, false, std::chrono::milliseconds{900});
    check(connection != nullptr && connection->tx.blocksHeld() == 8,
          "user timeout: precondition - a full send queue");
    if(connection == nullptr) { return; }
    board.run(121s);
    checkGivenBack(board, connection, TcpCloseReason::userTimeout, "user timeout");
    checkReadThenFree(board, connection);
}

// Keep-alive: the peer takes what was in flight and shuts its window, then goes silent. Nothing is in flight - the
// window probe sends from SND.UNA without moving SND.NXT - so keep-alive gives up after 30 s of silence and four
// probes 5 s apart, with the rest of the data still queued.
void testKeepAlive() {
    Board board;
    auto* connection = held(board);
    if(connection == nullptr) {
        check(false, "keep-alive: precondition - a connection");
        return;
    }
    board.acknowledge(connection->sndNxt.value(), {}, 0);
    check(connection->sndWnd == 0 && !connection->tx.empty() && connection->tx.blocksHeld() != 0,
          "keep-alive: precondition - a shut window with data queued behind it ("
            + std::to_string(connection->tx.blocksHeld()) + " blocks)");
    board.run(51s);
    checkGivenBack(board, connection, TcpCloseReason::keepalive, "keep-alive");
    checkReadThenFree(board, connection);
}

// FIN-WAIT-2's deadline: our FIN acknowledged, the peer's never sent, 60 s of silence. The send queue is empty then
// and holds no block - its reservation went with the close (TcpConnection::finishReservations); what goes is the
// receive ring's reservation.
void testFinWait2() {
    Board board;
    auto* connection = held(board, false);
    if(connection == nullptr) {
        check(false, "FIN-WAIT-2: precondition - a connection");
        return;
    }
    connection->close();
    board.stack.tcp.service(FuzzClock::now());
    board.acknowledge(connection->sndNxt.value());
    check(
      connection->state == TcpState::finWait2 && connection->tx.empty()
        && connection->tx.blocksHeld() == 0 && connection->holdsReservation(),
      "FIN-WAIT-2: precondition - our FIN acked, the send queue empty on no block, a place kept");
    board.run(61s);
    checkGivenBack(board, connection, TcpCloseReason::finWait2, "FIN-WAIT-2's deadline");
    checkReadThenFree(board, connection);
}

// Our FIN goes out behind the last data, not after its acknowledgement (Tcp::maybeSendFin), so the states after a
// close hold a send queue too: 1200 octets (three blocks) and the FIN in flight, nothing of them acknowledged.
constexpr std::size_t inFlightAtClose = 1200;

// FIN-WAIT-1: the user timeout ends it (RFC 9293 section 3.8.3 - the FIN and the data before it undelivered). The
// handshake's 900 ms keep the retransmission limit past it, as in testTheUserTimeout.
void testFinWait1() {
    Board board;
    auto* connection = held(board, false, false, std::chrono::milliseconds{900});
    if(connection == nullptr) {
        check(false, "FIN-WAIT-1: precondition - a connection");
        return;
    }
    board.send(connection, inFlightAtClose);
    connection->close();
    board.stack.tcp.service(FuzzClock::now());
    check(connection->state == TcpState::finWait1 && connection->tx.size() == inFlightAtClose
            && connection->tx.blocksHeld() == 3,
          "FIN-WAIT-1: precondition - 1200 octets and the FIN in flight, three blocks");
    board.run(121s);
    checkGivenBack(board, connection, TcpCloseReason::userTimeout, "FIN-WAIT-1, the user timeout");
    checkReadThenFree(board, connection);
}

// LAST-ACK: the peer's FIN came first; ours goes behind the data, and the peer resets.
void testLastAck() {
    Board board;
    auto* connection = held(board, false);
    if(connection == nullptr) {
        check(false, "LAST-ACK: precondition - a connection");
        return;
    }
    auto fin = segment(peerPort,
                       listening,
                       1001 + board.peerNext,
                       connection->sndNxt.value(),
                       static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack),
                       65535);
    deliver(board.stack, fin);
    board.peerNext += 1;
    board.send(connection, inFlightAtClose);
    connection->close();
    board.stack.tcp.service(FuzzClock::now());
    check(connection->state == TcpState::lastAck && connection->tx.size() == inFlightAtClose
            && connection->tx.blocksHeld() == 3,
          "LAST-ACK: precondition - 1200 octets and the FIN in flight, three blocks");
    auto reset = segment(peerPort, listening, 1001 + board.peerNext, 0, tcp_flag::rst, 0);
    deliver(board.stack, reset);
    board.stack.tcp.service(FuzzClock::now());
    checkGivenBack(board, connection, TcpCloseReason::peerRst, "LAST-ACK, a reset from the peer");
    checkReadThenFree(board, connection);
}

// CLOSING: the FINs crossed, ours and the data before it never acknowledged - the retransmission limit ends it
// (the user timeout does not count there).
void testClosing() {
    Board board;
    auto* connection = held(board, false, true);
    if(connection == nullptr) {
        check(false, "CLOSING: precondition - a connection");
        return;
    }
    std::uint32_t const una = connection->sndUna.value();
    board.send(connection, inFlightAtClose);
    connection->close();
    board.stack.tcp.service(FuzzClock::now());
    auto fin = segment(peerPort,
                       listening,
                       1001 + board.peerNext,
                       una,
                       static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack),
                       65535);
    deliver(board.stack, fin);
    board.peerNext += 1;
    board.stack.tcp.service(FuzzClock::now());
    check(connection->state == TcpState::closing && connection->tx.size() == inFlightAtClose
            && connection->tx.blocksHeld() == 3,
          "CLOSING: precondition - the FINs crossed, 1200 octets unacknowledged in three blocks");
    board.run(retransmissionLimit(*connection));
    checkGivenBack(board, connection, TcpCloseReason::retransmitLimit, "CLOSING, the limit");
    checkReadThenFree(board, connection);
}

// A reset from the peer, exactly at RCV.NXT (RFC 9293 section 3.10.7.4; RFC 5961 section 3.2).
void testAResetFromThePeer() {
    Board board;
    auto* connection = held(board);
    if(connection == nullptr) {
        check(false, "reset: precondition - a connection");
        return;
    }
    auto reset = segment(peerPort, listening, 1001 + board.peerNext, 0, tcp_flag::rst, 0);
    deliver(board.stack, reset);
    board.stack.tcp.service(FuzzClock::now());
    checkGivenBack(board, connection, TcpCloseReason::peerRst, "a reset from the peer");
    checkReadThenFree(board, connection);
    checkTheSlotStartsClean(board, connection);
}

// The application's abort(): acted on at the next pass.
void testTheApplicationsAbort() {
    Board board;
    auto* connection = held(board);
    if(connection == nullptr) {
        check(false, "abort(): precondition - a connection");
        return;
    }
    connection->abort();
    board.stack.tcp.service(FuzzClock::now());
    checkGivenBack(board, connection, TcpCloseReason::userAbort, "the application's abort()");
    checkReadThenFree(board, connection);
}

// The link gone (NetStack::onLinkLost: every connection with it).
void testTheLinkLost() {
    Board board;
    auto* connection = held(board);
    if(connection == nullptr) {
        check(false, "link lost: precondition - a connection");
        return;
    }
    board.stack.onLinkLost(FuzzClock::now());
    checkGivenBack(board, connection, TcpCloseReason::linkLost, "the link lost");
    checkReadThenFree(board, connection);
}

// The connection's address gone (Tcp::followAddress, a DHCP lease over).
void testTheAddressLost() {
    Board board;
    auto* connection = held(board);
    if(connection == nullptr) {
        check(false, "address lost: precondition - a connection");
        return;
    }
    board.stack.host.ip = Ipv4Address{"192.0.2.51"};
    board.stack.tcp.service(FuzzClock::now());
    checkGivenBack(board, connection, TcpCloseReason::addressLost, "the address lost");
    checkReadThenFree(board, connection);
}

// An orderly close is no abort: the peer's FIN, then ours from LAST-ACK, acknowledged. The send queue is empty by then,
// and each ring gave its reservation up as its direction ended - the receive ring's with the peer's FIN, the send
// ring's with the close (TcpConnection::finishReservations): what is left is the blocks of the unread octets.
void testAnOrderlyClose() {
    Board board;
    auto* connection = held(board, false);
    if(connection == nullptr) {
        check(false, "orderly close: precondition - a connection");
        return;
    }
    auto fin = segment(peerPort,
                       listening,
                       1001 + board.peerNext,
                       connection->sndNxt.value(),
                       static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack),
                       65535);
    deliver(board.stack, fin);
    board.peerNext += 1;
    connection->close();
    std::array<std::byte, 64> more{};
    check(
      connection->state == TcpState::closeWait && connection->sendSpace() == 0
        && connection->send(std::span<std::byte const>{more}) == 0,
      "orderly close: from close() on, the FIN not yet out, sendSpace() is 0 as send() takes 0");
    board.stack.tcp.service(FuzzClock::now());
    check(connection->state == TcpState::lastAck && connection->tx.blocksHeld() == 0,
          "orderly close: precondition - LAST-ACK, the send queue empty, holding no block");
    board.acknowledge(connection->sndNxt.value());
    check(connection->closed() && !connection->aborted()
            && connection->reason() == TcpCloseReason::peerFin,
          "orderly close: the connection ended in order");
    check(connection->tx.empty() && connection->tx.blocksHeld() == 0
            && connection->rx.blocksHeld() == 2 && connection->available() == received
            && !connection->holdsReservation(),
          "  the send queue empty and holding no block, 700 octets readable, no reservation");
    board.stack.tcp.release(connection);
    check(arenaFree(board.stack) == arenaBlocks && connection->rx.blocksHeld() == 0,
          "  released with the 700 octets unread, the slot gives their blocks back: all 16 free");
}

// An open that never completes ends holding nothing and reserving nothing; nothing can be queued before it is
// established, nor after - sendSpace() says so too.
template<typename End>
void testAnOpenThatEnds(TcpCloseReason     why,
                        std::string const& how,
                        End&&              end) {
    Board board;
    auto* connection = board.stack.tcp.connect(inFamily(peerIp),
                                               9000,
                                               FuzzClock::now(),
                                               PortClass::bulk,
                                               std::chrono::milliseconds{1000});
    if(connection == nullptr) {
        check(false, how + ": precondition - an open");
        return;
    }
    check(connection->state == TcpState::synSent && connection->arenaBlocksHeld() == 0
            && connection->sendSpace() == 0,
          how + ": SYN-SENT holds no block and has no room to send");
    end(board, connection);
    check(connection->closed() && connection->aborted() && connection->reason() == why,
          "  the open ended with that reason");
    check(connection->arenaBlocksHeld() == 0 && arenaFree(board.stack) == arenaBlocks
            && !connection->holdsReservation() && connection->sendSpace() == 0,
          "  holding nothing, the arena whole, no place among the reserving, no room to send");
}

// The blocks come back to the other connections at once. A holds a full send queue and 700 received octets, B fills
// the rest of the arena with its own queue; the peer resets A, whose application has not looked yet. B queues the
// rest of its window at once, and a third connection takes A's place among the reserving ones.
void testTheBlocksGoToTheOthers() {
    Board board;
    auto& stack = board.stack;
    auto* a     = held(board);
    auto* b     = establish(stack, listening, 40001, 5000);
    auto* bh    = stack.tcp.accept(listening);
    if(a == nullptr || b == nullptr || bh != b) {
        check(false, "others: precondition - two connections the application holds");
        return;
    }
    stack.tcp.service(FuzzClock::now());
    check(a->holdsReservation() && b->holdsReservation() && a->arenaBlocksHeld() == 10
            && b->arenaBlocksHeld() == 2 && arenaFree(stack) == 4,
          "others: precondition - both reserving; A holds ten blocks, B its two, four free");
    std::vector<std::byte> const stream(queueBytes, std::byte{0x42});
    std::size_t const            first = b->send(std::span<std::byte const>{stream});
    check(first == 5 * 512,
          "B queues what the arena has: its reserved block and the four free (2560 octets)");

    auto reset = segment(peerPort, listening, 1001 + board.peerNext, 0, tcp_flag::rst, 0);
    deliver(stack, reset);
    check(a->closed() && a->reason() == TcpCloseReason::peerRst && a->used,
          "the peer resets A; its application still holds the handle");
    check(b->send(std::span<std::byte const>{stream}.subspan(first)) == queueBytes - first,
          "B queues the other 1536 octets at once, in the blocks A's send queue gave back");

    // A connection being established has taken no reservation yet, so it does not count itself (Tcp::mayReserve):
    // it finds the place A left at its third leg.
    auto* c  = establish(stack, listening, 40002, 7000);
    auto* ch = stack.tcp.accept(listening);
    check(c != nullptr && ch == c && c->holdsReservation() && c->arenaBlocksHeld() == 2,
          "a new connection reserves at its third leg: A, aborted, holds no place among the two");
    check(readsThePattern(a, received), "A's application reads the 700 octets A received");
}

// Without an arena the send queue is a ring of the connection's own: nothing goes back to anyone, and still nothing
// stays queued for a connection that will never send it.
void testWithoutAnArena() {
    LossBoard<NetFuzz::FuzzSizing> board;
    auto*                          connection = board.accepted();
    auto*                          handle     = board.stack.tcp.accept(listening);
    if(connection == nullptr || handle != connection) {
        check(false, "without an arena: precondition - a connection");
        return;
    }
    peerSends(board.stack, peerPort, 1000, 0, 300, connection->sndUna.value());
    board.peerNext = 300;
    board.send(connection, 1024);
    check(connection->tx.size() == 1024, "without an arena: precondition - 1024 octets queued");
    auto reset = segment(peerPort, listening, 1001 + board.peerNext, 0, tcp_flag::rst, 0);
    deliver(board.stack, reset);
    check(connection->closed() && connection->reason() == TcpCloseReason::peerRst,
          "  the peer resets the connection");
    check(connection->tx.empty() && connection->sendDebug().queued == 0
            && connection->sendSpace() == 0,
          "  nothing stays queued, and sendSpace() and sendDebug() say so");
    check(readsThePattern(connection, 300), "  the 300 octets it received are read, in order");
}

}   // namespace

int main() {
    std::printf("A connection that ends abnormally gives its send queue back at once\n");
    forEachPeerShift([] {
        testTheRetransmissionLimit();
        testTheUserTimeout();
        testKeepAlive();
        testFinWait2();
        testFinWait1();
        testLastAck();
        testClosing();
        testAResetFromThePeer();
        testTheApplicationsAbort();
        testTheLinkLost();
        testTheAddressLost();
        testAnOrderlyClose();
        testAnOpenThatEnds(TcpCloseReason::connectTimeout,
                           "connect timeout",
                           [](Board& board, auto*) { board.run(1100ms); });
        testAnOpenThatEnds(TcpCloseReason::refused, "refused", [](Board& board, auto* connection) {
            auto refusal = segment(9000,
                                   connection->localPort,
                                   0,
                                   (connection->iss + 1U).value(),
                                   static_cast<std::uint8_t>(tcp_flag::rst | tcp_flag::ack),
                                   0);
            deliver(board.stack, refusal);
        });
        testTheBlocksGoToTheOthers();
        testWithoutAnArena();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

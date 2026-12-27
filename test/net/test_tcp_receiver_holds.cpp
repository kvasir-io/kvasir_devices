// What the receiver holds for the peer once it has said so.
//
//   * a segment parked out of order and reported in a SACK block stays until it is delivered: the peer takes
//     SACKed data as arrived (RFC 2018 section 8 allows taking it back, and the sender then waits out its
//     retransmission timer - Linux counts it as TCPSACKReneging). A full cache gives up one the peer has not been
//     told about, or refuses the newcomer;
//   * parked data that has become contiguous while the receive queue had no room is delivered when room comes back
//     (the application reads, or another ring of the arena gives blocks back), not only when the peer's next
//     segment arrives;
//   * a probe of a shut window (or a keepalive) - nothing in it, one octet behind RCV.NXT - is answered: it is the
//     only repair of a window update that was lost.
//
// The peer is the test (TcpLossBoard.hpp): segments of 300 octets.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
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

// Four blocks for twenty segments of window: the cache is smaller than what the peer may send.
struct Small : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 4,
                                      .listeners   = 2,
                                      .rxBytes     = 6000,
                                      .txBytes     = 4096,
                                      .oooBlocks   = 4};
    static constexpr PacketSizing packets{.count = 64, .largeSlots = 2};
};

// The receive and send rings of every connection in one arena of eight blocks of 512: what one ring takes after a
// window was advertised, the other no longer has - as on the boards, whose rings live in such an arena.
struct Arena : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections     = 4,
                                      .listeners       = 2,
                                      .rxBytes         = 6000,
                                      .txBytes         = 6000,
                                      .oooBlocks       = 8,
                                      .arenaBlocks     = 8,
                                      .arenaBlockBytes = 512};
    static constexpr PacketSizing packets{.count = 64, .largeSlots = 2};
};

// SACK blocks as places in the peer's stream (in segments; the board keeps them as octets of that stream), of every
// segment the board sent.
// The same arena with no block kept back for a connection: the window the handshake offers is all eight blocks, and
// a block the receive ring gives back is the send ring's to take.
struct ArenaUnreserved : Arena {
    static constexpr TcpSizing tcp{.connections                = 4,
                                   .listeners                  = 2,
                                   .rxBytes                    = 6000,
                                   .txBytes                    = 6000,
                                   .oooBlocks                  = 8,
                                   .arenaBlocks                = 8,
                                   .arenaBlockBytes            = 512,
                                   .arenaReservedBlocksPerConn = 0};
};

template<typename Board>
[[nodiscard]] std::vector<std::pair<std::uint32_t,
                                    std::uint32_t>>
blocksSent(Board const& board) {
    std::vector<std::pair<std::uint32_t, std::uint32_t>> out;
    for(auto const& sent : board.sent) {
        for(auto const& [left, right] : sent.blocks) {
            out.emplace_back(left / segment_, right / segment_);
        }
    }
    return out;
}

[[nodiscard]] bool covers(std::vector<std::pair<std::uint32_t,
                                                std::uint32_t>> const& blocks,
                          std::uint32_t                                place) {
    for(auto const& [left, right] : blocks) {
        if(place >= left && place < right) { return true; }
    }
    return false;
}

void testWhatWasSackedIsNotGivenUp() {
    LossBoard<Small> board;
    auto*            connection = board.accepted();
    check(connection != nullptr, "precondition: the peer's connection is accepted");
    if(connection == nullptr) { return; }
    std::uint32_t const ack = connection->sndNxt.value();

    // Segment 0 is lost; 2, 4, 6 and 8 arrive and are reported, filling the four blocks.
    for(std::uint32_t const place : {2U, 4U, 6U, 8U}) {
        board.data(place * segment_, segment_, ack);
    }
    auto const told = blocksSent(board);
    check(covers(told, 2) && covers(told, 4) && covers(told, 6) && covers(told, 8),
          "precondition: the parked segments are reported in SACK blocks");
    check(board.stats().tcpOutOfOrderParked == 4,
          "precondition: four segments are parked, the cache is full");

    // 1 is nearer the hole than any of them: before, 8 - already reported - was given up for it.
    board.data(1 * segment_, segment_, ack);
    check(board.stats().tcpOutOfOrderEvicted == 0,
          "a reported block is not given up for a nearer segment");

    // The holes are repaired - 1 was refused, so it comes again with 0, 3, 5 and 7: every segment that was
    // reported is still held, and nothing of it has to come again.
    for(std::uint32_t const place : {0U, 1U, 3U, 5U, 7U}) {
        board.data(place * segment_, segment_, ack);
    }
    auto const delivered = (connection->rcvNxt.value() - 1001) / segment_;
    check(delivered == 9,
          "repaired, 0 to 8 are delivered: 2, 4, 6 and 8 were kept (delivered "
            + std::to_string(delivered) + " segments)");
}

void testAFullCacheStillTakesAnUntoldBlocksPlace() {
    LossBoard<Small> board;
    auto*            connection = board.accepted();
    if(connection == nullptr) {
        check(false, "precondition: the peer's connection is accepted");
        return;
    }
    std::uint32_t const ack = connection->sndNxt.value();
    // Four parked and reported, then nothing nearer - and a fifth further away: refused, nothing given up.
    for(std::uint32_t const place : {2U, 4U, 6U, 8U}) {
        board.data(place * segment_, segment_, ack);
    }
    auto const dropped = board.stats().tcpOutOfOrderDropped;
    board.data(12 * segment_, segment_, ack);
    check(board.stats().tcpOutOfOrderDropped == dropped + 1
            && board.stats().tcpOutOfOrderEvicted == 0,
          "one further away than every block is refused, and counted");
}

void testParkedDataIsDeliveredWhenRoomComesBack() {
    LossBoard<Arena> board;
    auto*            connection = board.accepted();
    if(connection == nullptr) {
        check(false, "precondition: the peer's connection is accepted");
        return;
    }
    std::uint32_t const ack = connection->sndNxt.value();

    // 1 to 4 arrive ahead of 0, inside the window just advertised.
    for(std::uint32_t const place : {1U, 2U, 3U, 4U}) {
        board.data(place * segment_, segment_, ack);
    }
    // The application sends, all of it in flight at once: its ring takes blocks of the arena the window was counted
    // on.
    std::vector<std::byte> const payload(2700, std::byte{0x41});
    (void)connection->send(payload);
    board.run(1ms);
    // 0 comes: the queue takes it, and of what was parked behind it only what is left room for.
    board.data(0, segment_, ack);
    auto const before = connection->rcvNxt.value() - 1001;
    check(before < 5 * segment_,
          "precondition: some of 1 to 4 wait parked though nothing is missing before them");

    // The peer acknowledges what it was sent: the send ring gives its blocks back. No data comes from the peer.
    board.sent.clear();
    board.acknowledge(connection->sndNxt.value());
    board.run(1ms);

    auto const after = connection->rcvNxt.value() - 1001;
    check(after == 5 * segment_,
          "room back, all of 1 to 4 is delivered without the peer's next segment (RCV.NXT "
            + std::to_string(after) + ")");
    // All the board had to send is acknowledged: nothing else goes out that could carry it.
    bool told = false;
    for(auto const& sent : board.sent) {
        if(sent.payload == 0 && sent.blocks.empty()) { told = true; }
    }
    check(told, "and the peer is told at once: an acknowledgement without SACK blocks goes out");
}

// The window was shut and the update that reopened it was lost: the peer probes at SND.UNA - 1, nothing in it,
// and only the answer to that probe tells it the window is open again. A keepalive has the same shape. Behind
// RCV.WUP - our acknowledgement went out, and was lost - it is refused and answered at once; while an acknowledgement
// is still delayed (RCV.WUP behind RCV.NXT) it is taken, as Linux's tcp_sequence takes it, and that one answers it.
void testAProbeOfAShutWindowIsAnswered() {
    LossBoard<Small> board;
    auto*            connection = board.accepted();
    if(connection == nullptr) {
        check(false, "precondition: the peer's connection is accepted");
        return;
    }
    std::uint32_t const ack = connection->sndNxt.value();
    board.data(0, segment_, ack);
    board.run(1ms);
    std::uint32_t const received = connection->rcvNxt.value() - 1001;
    check(received == segment_, "precondition: the first segment is delivered");
    board.run(100ms);   // past the delayed acknowledgement: it goes out (and is lost)
    check(connection->rcvWup == connection->rcvNxt, "precondition: its acknowledgement went out");

    board.sent.clear();
    board.data(received - 1, 0, ack);   // the probe: one octet behind RCV.NXT, no data
    bool answered = false;
    for(auto const& sent : board.sent) {
        if(sent.payload == 0 && (sent.flags & tcp_flag::ack) != 0) { answered = true; }
    }
    check(answered,
          "a zero-length segment behind RCV.NXT (window probe, keepalive) is answered at once");

    board.sent.clear();
    board.data(received, 0, ack);   // a pure ACK at RCV.NXT
    check(board.sent.empty(), "a pure ACK at RCV.NXT is not answered: no ping-pong");
}

// The window is shut because the arena's blocks are in the send ring, and the peer's zero-window probe (RFC 9293
// section 3.8.6.1: one octet of new data at RCV.NXT) acknowledges what that ring holds. Section 3.10.7.4 takes the
// probe's acknowledgement first; what its octet finds then is the room the acknowledgement gave back. Judged by the
// window as it was before the acknowledgement, the octet was refused - and nothing tells the peer that the window
// is open now (a window update goes out when the application reads), so it waited for its next probe, the persist
// timer backed off: seconds a probe on the simulated wire of ten clients over one arena (test_sim_tcp).
void testAProbeWhoseAcknowledgementMakesRoomIsTaken() {
    LossBoard<ArenaUnreserved> board;
    auto*                      connection = board.accepted();
    if(connection == nullptr) {
        check(false, "precondition: the peer's connection is accepted");
        return;
    }
    auto const window = [&] {
        std::uint32_t const room = static_cast<std::uint32_t>(connection->rx.freeSpace());
        std::uint32_t const edge = connection->rcvAdv - connection->rcvNxt;
        return std::max(room, seqGt(connection->rcvAdv, connection->rcvNxt) ? edge : 0U);
    };
    std::uint32_t const ours = connection->sndNxt.value();
    // The peer fills the window it was offered; the application reads nothing yet.
    for(int segmentsSent = 0; window() != 0 && segmentsSent < 64; ++segmentsSent) {
        board.data(board.peerNext, std::min<std::size_t>(segment_, window()), ours);
    }
    // Now it reads a kilobyte and sends one at once: the blocks the read gave back go to the send ring.
    std::array<std::byte, 1024>  buffer{};
    auto const                   read = connection->receive(buffer);
    std::vector<std::byte> const out(read.size(), std::byte{0x41});
    (void)connection->send(out);
    board.run(1ms);
    check(read.size() == buffer.size() && connection->tx.size() == out.size()
            && connection->sndNxt.value() - ours >= segment_ && window() == 0,
          "precondition: a kilobyte queued in the blocks of the kilobyte read, some of it sent, "
          "and the window shut");

    // The probe: one octet at RCV.NXT, acknowledging all that was sent - a block of the send ring and more.
    auto const received = connection->rcvNxt.value();
    auto const sent     = connection->sndNxt.value();
    board.data(board.peerNext, 1, sent);
    check(connection->sndUna.value() == sent, "the probe's acknowledgement is taken");
    check(connection->rcvNxt.value() == received + 1,
          "and its octet with it: the acknowledgement gave the room back (RCV.NXT "
            + std::to_string(connection->rcvNxt.value() - received) + " on)");
}

}   // namespace

int main() {
    std::printf("what was reported stays\n");
    testWhatWasSackedIsNotGivenUp();
    testAFullCacheStillTakesAnUntoldBlocksPlace();
    std::printf("contiguous data waits for nobody\n");
    testParkedDataIsDeliveredWhenRoomComesBack();
    std::printf("the peer learns where we are\n");
    testAProbeOfAShutWindowIsAnswered();
    testAProbeWhoseAcknowledgementMakesRoomIsTaken();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

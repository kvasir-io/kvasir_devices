// Data in order that fills part of a hole - data of the peer's is parked behind it still - is acknowledged at once.
//
// RFC 5681 section 4.2: "Out-of-order data segments SHOULD be acknowledged immediately, in order to accelerate loss
// recovery. To trigger the fast retransmit algorithm, the receiver SHOULD send an immediate duplicate ACK when it
// receives a data segment above a gap in the sequence space. To provide feedback to senders recovering from losses,
// the receiver SHOULD send an immediate ACK when it receives a data segment that fills in all or part of a gap in
// the sequence space." The stack answered at once when the gap closed (its drain moved RCV.NXT on) and when the data
// was out of order, but a segment that filled the front of the hole only waited for the delayed acknowledgement:
// the peer in recovery, its SACK scoreboard waiting for word of the resend, learnt it a delay later. Linux sends
// it at once: __tcp_ack_snd_check (net/ipv4/tcp_input.c) acknowledges now while its out-of-order queue holds data
// (the first TCP_FASTRETRANS_THRESH at each RCV.NXT; compressed after that by sysctl_tcp_comp_sack_delay_ns).
// Seen by the wire observer (FlowCheck's owed-ACK rule) on the simulated wire.
//
// So is one in order that carries the parked data along with the hole before it (the parked copy let go of, nothing
// left behind RCV.NXT): Linux's tcp_data_queue acknowledges at once when tcp_ofo_queue empties its out-of-order
// queue so.
//
// The peer is the test (TcpLossBoard.hpp); its segments here are 100 octets, short of the two full-sized ones that
// are acknowledged at once anyway (RFC 9293 section 3.8.6.3, "at least every second full-sized segment").

#include "TcpLossBoard.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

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

struct Roomy : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 2,
                                      .listeners   = 2,
                                      .rxBytes     = 4096,
                                      .txBytes     = 4096,
                                      .oooBlocks   = 4};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

constexpr std::size_t piece = 100;

// The acknowledgements put on the wire since the last clear, as octets of the peer's stream.
template<typename Board>
[[nodiscard]] bool oneAckAt(Board const&  board,
                            std::uint32_t ack,
                            std::size_t   blocks) {
    return board.sent.size() == 1 && board.sent[0].payload == 0 && board.sent[0].ack == ack
        && board.sent[0].blocks.size() == blocks;
}

template<typename Board>
void testPartOfAHoleIsAcknowledgedAtOnce() {
    std::printf("data in order that fills part of a hole\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    std::uint32_t const ours = c->sndNxt.value();

    // Without a hole: one short segment in order waits for the delayed acknowledgement.
    board.sent.clear();
    board.data(0, piece, ours);
    check(board.sent.empty(), "in order, nothing parked: the acknowledgement waits");
    board.run(Board::Traits::tcpDelayedAck + 5ms);
    check(oneAckAt(board, piece, 0), "and comes with the delay");

    // Octets 400 to 500 arrive ahead, 100 to 400 do not: a duplicate acknowledgement at once (RFC 5681 section 3.2).
    board.sent.clear();
    board.data(4 * piece, piece, ours);
    check(oneAckAt(board, piece, 1), "data ahead of a hole: a duplicate acknowledgement at once");

    // 100 to 200 come, the front of the hole: 200 to 400 are missing still.
    board.sent.clear();
    board.data(piece, piece, ours);
    check(oneAckAt(board, 2 * piece, 1),
          "the front of the hole filled: acknowledged at once, the block reported");

    // 300 to 400: the back of the hole, out of order still - at once as well.
    board.sent.clear();
    board.data(3 * piece, piece, ours);
    check(oneAckAt(board, 2 * piece, 1),
          "the back of the hole: a duplicate acknowledgement at once");

    // 200 to 300: the hole is closed.
    board.sent.clear();
    board.data(2 * piece, piece, ours);
    check(oneAckAt(board, 5 * piece, 0),
          "the hole closed: acknowledged at once, to the end of the parked data");

    // In order again, nothing parked: the delay as before.
    board.sent.clear();
    board.data(5 * piece, piece, ours);
    check(board.sent.empty(), "in order again, nothing parked: the acknowledgement waits");
    board.run(Board::Traits::tcpDelayedAck + 5ms);

    // 700 to 800 ahead, then 600 to 800 again in one segment: it carries the parked octets too and closes the hole
    // by itself - the drain moves nothing on, it lets the parked copy go.
    board.sent.clear();
    board.data(7 * piece, piece, ours);
    check(oneAckAt(board, 6 * piece, 1),
          "data ahead of a second hole: a duplicate acknowledgement at once");
    board.sent.clear();
    board.data(6 * piece, 2 * piece, ours);
    check(oneAckAt(board, 8 * piece, 0),
          "a segment that carries the parked data too: acknowledged at once");
}

}   // namespace

int main() {
    std::printf("TCP acknowledges data that fills part of a hole at once\n");
    forEachPeerShiftAndFamily([] { testPartOfAHoleIsAcknowledgedAtOnce<LossBoard<Roomy>>(); });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

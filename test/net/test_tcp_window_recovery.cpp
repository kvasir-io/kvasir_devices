// What happens to a connection's window and to its flight when something is lost, or only seems to be.
//
//   * a retransmission timeout: what was in flight goes again in slow start (RFC 5681 section 3.1) - with nothing
//     switched on;
//   * proportional rate reduction (RFC 9937, features.proportionalRate);
//   * F-RTO (RFC 5682 section 3) and its response (RFC 4015 section 3.4; features.forwardRto): a timeout a delay
//     caused;
//   * duplicates (features.duplicateSack): reported as RFC 2883 section 4 has it, and what the peer reports of ours
//     (RFC 3708 section 3).
//
// The peer is the test (TcpLossBoard.hpp): segments of 300 octets, a round trip of 20 ms.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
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

// A send buffer of twenty segments and more.
struct Plain : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 4,
                                      .listeners   = 2,
                                      .rxBytes     = 8192,
                                      .txBytes     = 16384,
                                      .oooBlocks   = 8};
    static constexpr PacketSizing packets{.count = 64, .largeSlots = 2};
};

struct Rack : Plain {
    static constexpr TcpFeatures features{.lossProbe = true};
};

struct Proportional : Plain {
    static constexpr TcpFeatures features{.proportionalRate = true};
};

struct ProportionalRack : Plain {
    static constexpr TcpFeatures features{.lossProbe = true, .proportionalRate = true};
};

struct Forward : Plain {
    static constexpr TcpFeatures features{.forwardRto = true};
};

// F-RTO with the fault injector compiled in: a frame the staging ring of the sink refuses (stage_overflow), as a
// driver's full ring does.
struct ForwardRefusing : Forward {
    static constexpr bool faultInjection = true;
};

// SACK recovery with the fault injector compiled in: a repair the staging ring of the sink refuses (stage_overflow).
struct PlainRefusing : Plain {
    static constexpr bool faultInjection = true;
};

struct Duplicate : Plain {
    static constexpr TcpFeatures features{.duplicateSack = true};
};

struct NoSack : Plain {
    static constexpr TcpFeatures features{.sack             = false,
                                          .proportionalRate = true,
                                          .forwardRto       = true,
                                          .duplicateSack    = true};
};

// Off unless a configuration turns them on, and without SACK they read as off.
static_assert(!NetFuzz::FuzzTraits::tcpRecoveryExtras);
static_assert(!ResolvedTraits<NoSack>::tcpRecoveryExtras);

// A connection with a round trip of 20 ms known and a window of `window` segments, in congestion avoidance, with
// `flight` segments just sent. SND.UNA is returned; what was sent is forgotten.
template<typename Board,
         typename Connection>
[[nodiscard]] std::uint32_t flight(Board&      board,
                                   Connection* connection,
                                   std::size_t count,
                                   std::size_t window,
                                   std::size_t queued) {
    auto const una       = board.measured(connection);
    connection->cwnd     = static_cast<std::uint32_t>(segments(window));
    connection->ssthresh = connection->cwnd;
    board.send(connection, segments(queued));
    check(board.sent.size() == count,
          "precondition: " + std::to_string(count) + " segments are in flight");
    board.sent.clear();
    return una;
}

// The segments sent since, as their place in the stream, in segments.
template<typename Board>
[[nodiscard]] std::vector<std::uint32_t> places(Board const&  board,
                                                std::uint32_t una) {
    std::vector<std::uint32_t> out;
    for(auto const& sent : board.sent) {
        if(sent.payload != 0) { out.push_back((sent.seq - una) / segment_); }
    }
    return out;
}

using Places = std::vector<std::uint32_t>;

// ----- a retransmission timeout ----------------------------------------------------------------------------------

void testATimeoutRepairsTheFlightInSlowStart() {
    std::printf("a retransmission timeout, the whole flight lost (RFC 5681 section 3.1)\n");
    for(bool const sack : {true, false}) {
        LossBoard<Plain> board;
        auto*            c   = board.accepted(sack);
        auto const       una = flight(board, c, 10, 10, 10);
        board.run(rto_);
        check(places(board, una) == Places{0} && board.stats().tcpRetransmitTimeouts == 1,
              "the timeout sends the oldest segment");
        board.sent.clear();
        board.run(20ms);
        board.acknowledge(una + 300);
        check(places(board, una) == Places{1, 2}, "its acknowledgement two");
        board.sent.clear();
        board.run(20ms);
        board.acknowledge(una + 600);
        board.acknowledge(una + 900);
        check(places(board, una) == Places{3, 4, 5, 6}, "theirs four");
        board.sent.clear();
        board.run(20ms);
        for(std::uint32_t k = 4; k <= 7; ++k) { board.acknowledge(una + k * 300); }
        check(places(board, una) == Places{7, 8, 9}, "theirs the rest, each once");
        board.run(20ms);
        board.acknowledge(una + 3000);
        check(board.stats().tcpRetransmitTimeouts == 1 && board.stats().tcpTimeoutRepairs == 9
                && c->sndUna.value() == una + 3000 && !c->rtoRecovery,
              "one timeout, nine repairs, and the repair is over");
    }
}

void testTheRepairLeavesOutWhatThePeerHolds() {
    std::printf("... with a part of it arrived after all\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 10, 10, 10);
    board.run(rto_);
    board.sent.clear();
    board.run(20ms);
    // The peer holds segments 2 .. 4 as well.
    board.acknowledge(una + 300,
                      {
                        {una + 600, una + 1500}
    });
    check(places(board, una) == Places{1, 5}, "what it reports holding is left out");
    board.sent.clear();
    board.acknowledge(una + 1500);
    check(places(board, una).front() == 6, "and the repair goes on behind it");
    {
        LossBoard<Plain> other;
        auto*            connection = other.accepted();
        auto const       start      = flight(other, connection, 10, 10, 10);
        other.run(rto_);
        other.sent.clear();
        other.run(20ms);
        other.acknowledge(start + 300,
                          {
                            {start + 450, start + 1500}
        });
        check(!other.sent.empty() && other.sent[0].seq == start + 300
                && other.sent[0].payload == 150,
              "a hole that ends inside a segment is repaired to its end and not beyond");
    }
}

void testTheRepairFitsThePeersWindow() {
    std::printf("... into a window that has shrunk\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 10, 10, 10);
    board.run(rto_);
    board.sent.clear();
    board.run(20ms);
    board.acknowledge(una + 300, {}, 450);
    check(board.sent.size() == 2 && board.sent[0].payload == 300 && board.sent[1].payload == 150,
          "450 octets of window: a segment and a half");
    board.run(19ms);
    check(board.sent.size() == 2, "and no more");
}

void testTheFinGoesAgainBehindTheData() {
    std::printf("... with our FIN behind it\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 3, 10, 3);
    c->close();
    board.run(1ms);
    check(board.sent.size() == 1 && (board.sent[0].flags & tcp_flag::fin) != 0,
          "precondition: the FIN is out");
    board.sent.clear();
    board.run(rto_);
    board.run(20ms);
    board.acknowledge(una + 300);
    board.run(20ms);
    board.acknowledge(una + 900);
    auto const fins = std::ranges::count_if(board.sent, [&](Sent const& s) {
        return (s.flags & tcp_flag::fin) != 0 && s.seq == una + 900;
    });
    check(fins == 1 && board.stats().tcpRetransmitTimeouts == 1,
          "the FIN goes again without a timeout of its own");
}

// A repair that waits for the neighbour's address (an entry that expired, a link that came back) is sent
// (Dispatch::parked): counted, and the repair goes on behind it - not built again on the next acknowledgement.
void testARepairThatWaitsForTheNeighbourIsSent() {
    std::printf("... and the neighbour's address not known meanwhile\n");
    {
        LossBoard<Plain> board;
        auto*            c   = board.accepted();
        auto const       una = flight(board, c, 10, 10, 10);
        board.run(rto_);
        board.run(20ms);
        board.sent.clear();
        board.forgetTheNeighbour();
        board.acknowledge(una + 300);
        check(
          board.stats().tcpTimeoutRepairs == 2 && board.stats().tcpSegmentsRefused == 0
            && board.parked() == 2 && c->repairNext.value() == una + 900 && board.sent.empty(),
          "the acknowledgement's two repairs wait for the neighbour: counted, the repair goes on "
          "behind them");
        board.theNeighbourAnswers();
        check(places(board, una) == Places{1, 2}, "and the answer lets them go, each once");
    }
    {
        LossBoard<Plain> board;
        auto*            c   = board.accepted();
        auto const       una = flight(board, c, 3, 10, 3);
        c->close();
        board.run(1ms);
        board.run(rto_);
        board.run(20ms);
        board.acknowledge(una + 300);
        board.run(20ms);
        board.sent.clear();
        board.forgetTheNeighbour();
        board.acknowledge(una + 900);
        check(c->finSent && c->repairNext == c->finSeq + 1U && board.parked() == 1
                && board.stats().tcpSegmentsRefused == 0 && board.sent.empty(),
              "the FIN's repair waits for the neighbour: the repair is past it");
        board.theNeighbourAnswers();
        check(board.sent.size() == 1 && (board.sent[0].flags & tcp_flag::fin) != 0,
              "and the answer lets it go");
    }
}

void testDuplicatesDuringTheRepairStartNoFastRetransmit() {
    std::printf("... and duplicates meanwhile (RFC 6582 section 3.2)\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 10, 10, 10);
    board.run(rto_);
    board.run(20ms);
    board.acknowledge(una + 300);
    board.sent.clear();
    for(int i = 0; i < 5; ++i) { board.acknowledge(una + 300); }
    check(!c->fastRecovery && board.stats().tcpFastRetransmits == 0 && board.sent.empty(),
          "five duplicates start no fast retransmit");
}

// A delay ran the timer out, and the whole flight went again. The originals' acknowledgements end the repair at once -
// SND.UNA is `recover` - and the copies' answers follow, duplicates all of them: no loss. RFC 6582 section 3.2, step 2,
// takes no third duplicate for one unless the acknowledgement "covers more than recover"; and where the peer reports
// what came twice (RFC 2883), RFC 6675 section 2 has no duplicate in an ACK without "previously un-SACKed octets".
void testTheAnswersToCopiesStartNoFastRetransmit() {
    std::printf("the answers to the copies after a needless timeout\n");
    enum class Peer : std::uint8_t { reports, permitsSack, plain };
    for(auto const kind : {Peer::reports, Peer::permitsSack, Peer::plain}) {
        std::string const name = kind == Peer::reports     ? "a peer that reports what came twice: "
                               : kind == Peer::permitsSack ? "one that only permits SACK: "
                                                           : "one without SACK: ";
        LossBoard<Plain>  board;
        auto*             c   = board.accepted(kind != Peer::plain);
        auto const        una = flight(board, c, 6, 6, 20);
        board.run(rto_);
        for(std::uint32_t k = 1; k <= 6; ++k) { board.acknowledge(una + k * 300); }
        check(!c->rtoRecovery && c->sndUna.value() == una + 1800 && c->sndNxt.value() > una + 1800,
              name + "precondition: the repair is over, new data in flight");
        auto const threshold = c->ssthresh;
        board.sent.clear();
        for(std::uint32_t k = 0; k < 5; ++k) {
            if(kind == Peer::reports) {
                board.acknowledge(una + 1800,
                                  {
                                    {una + k * 300, una + (k + 1) * 300}
                });
            } else {
                board.acknowledge(una + 1800);
            }
        }
        check(board.stats().tcpFastRetransmits == 0 && !c->fastRecovery && c->ssthresh == threshold
                && std::ranges::none_of(places(board, una), [](std::uint32_t p) { return p <= 6; }),
              name + "five of them are no loss");

        // The first of the new data lost: what follows it draws duplicates again, with what the peer holds.
        auto const next = c->sndUna.value();
        if(kind == Peer::plain) {
            board.acknowledge(next + 300);
            for(int k = 0; k < 3; ++k) { board.acknowledge(next + 300); }
        } else {
            for(std::uint32_t k = 2; k <= 4; ++k) {
                board.acknowledge(next,
                                  {
                                    {next + 300, next + k * 300}
                });
            }
        }
        check(board.stats().tcpFastRetransmits == 1 && c->fastRecovery,
              name + "three behind a loss are one");
    }
}

// Behind a fast recovery nothing came twice: it sends again what is missing. The first segment behind it lost, the
// duplicates of the next ones say so, without SACK too.
void testALossRightBehindAFastRecoveryIsRepairedAtOnce() {
    std::printf("a loss right behind a fast recovery, a peer without SACK\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted(false);
    auto const       una = flight(board, c, 8, 8, 30);
    for(int k = 0; k < 7; ++k) { board.acknowledge(una); }
    check(board.stats().tcpFastRetransmits == 1 && c->fastRecovery,
          "precondition: the first is lost");
    board.acknowledge(una + 8 * 300);
    check(!c->fastRecovery && c->sndNxt.value() > una + 8 * 300,
          "precondition: repaired, new data in flight");
    for(int k = 0; k < 3; ++k) { board.acknowledge(una + 8 * 300); }
    check(board.stats().tcpFastRetransmits == 2 && c->fastRecovery,
          "three duplicates are the next loss");
}

// With SACK a loss draws blocks. Duplicates without one answer what the recovery sent although it was only late - or
// come from a peer with no room for what is out of order: the two look the same here, and neither counts (RFC 6675
// section 2); that peer's loss is left to the loss probe or the timer.
void testTheAnswersToAFastRecoverysCopiesStartNoNext() {
    std::printf("a flight overtaken, a peer that permits SACK and reports no copies\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 8, 8, 30);
    for(std::uint32_t k = 5; k <= 8; ++k) {
        board.acknowledge(una,
                          {
                            {una + 1200, una + k * 300}
        });
    }
    check(board.stats().tcpFastRetransmits == 1 && c->fastRecovery,
          "precondition: four are taken for lost");
    board.acknowledge(una + 8 * 300);
    check(!c->fastRecovery && c->sndNxt.value() > una + 8 * 300,
          "precondition: they were late, new data in flight");
    auto const threshold = c->ssthresh;
    for(int k = 0; k < 4; ++k) { board.acknowledge(una + 8 * 300); }
    check(board.stats().tcpFastRetransmits == 1 && !c->fastRecovery && c->ssthresh == threshold,
          "the answers to the copies are no loss");
}

// The same with nothing repaired before: a segment the network delivered twice, reported each time.
void testReportsAloneAreNoLoss() {
    std::printf("... and reports of what came twice, no timeout before\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 6, 6, 20);
    board.acknowledge(una + 600);
    for(int k = 0; k < 4; ++k) {
        board.acknowledge(una + 600,
                          {
                            {una + 300, una + 600}
        });
    }
    check(board.stats().tcpFastRetransmits == 0 && !c->fastRecovery, "four of them are no loss");
}

// A peer that did not permit SACK may report all the same (RFC 2018 section 4: "If the data receiver has received a
// SACK-Permitted option on the SYN for this connection, the data receiver MAY elect to generate SACK options" - every
// SYN of this end offers it). Its blocks go on no scoreboard, and say that something is missing.
void testBlocksOfAPeerThatOfferedNoSackAreDuplicates() {
    std::printf("... and blocks of a peer that did not offer SACK itself, a loss\n");
    LossBoard<Plain> board;
    auto*            c = board.stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr || board.sent.empty()) {
        check(false, "precondition: a SYN");
        return;
    }
    auto const answer = [&](std::uint8_t                  flags,
                            std::uint32_t                 seq,
                            std::uint32_t                 upTo,
                            std::vector<std::byte> const& options) {
        auto reply = segmentWithOptions(peerPort, c->localPort, seq, upTo, flags, 65535, options);
        deliver(board.stack, reply);
        board.stack.tcp.service(FuzzClock::now());
    };
    auto const una = board.sent.back().seq + 1;
    answer(static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
           1000,
           una,
           {std::byte{2}, std::byte{4}, std::byte{1}, std::byte{44}});   // MSS 300, nothing else
    c->cwnd = static_cast<std::uint32_t>(segments(6));
    board.send(c, segments(6));
    check(c->state == TcpState::established && !c->sack.ok && c->sndNxt.value() == una + 1800,
          "precondition: established, six segments out");
    for(std::uint32_t k = 2; k <= 4; ++k) {
        std::vector<std::byte> report{std::byte{1}, std::byte{1}, std::byte{5}, std::byte{10}};
        for(std::uint32_t const edge : {una + 300, una + k * 300}) {
            for(int shift = 24; shift >= 0; shift -= 8) {
                report.push_back(static_cast<std::byte>((edge >> shift) & 0xffU));
            }
        }
        answer(tcp_flag::ack, 1001, una, report);
    }
    check(board.stats().tcpFastRetransmits == 1 && c->fastRecovery, "three of them are one");
}

// A path-MTU report takes SND.NXT back to SND.UNA: what the peer holds of the flight lies above it for a while, on no
// scoreboard either. Over IPv4: no path carries less than 1280 octets of IPv6 (RFC 8200 section 5), and the board's
// segments are smaller.
void testBlocksAboveARewoundSendNextAreDuplicates() {
    if(peerOverIpv6) { return; }
    std::printf("... and blocks above SND.NXT behind a path-MTU report, a loss\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 6, 6, 6);
    bool const       taken
      = board.stack.tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 280, 40, Seq{una});
    board.stack.tcp.service(FuzzClock::now());
    check(taken && c->sndNxt.value() != una && seqLt(c->sndNxt, Seq{una + 600}),
          "precondition: taken back, one segment out again");
    for(std::uint32_t k = 2; k <= 4; ++k) {
        board.acknowledge(una,
                          {
                            {una + 300, una + k * 300}
        });
    }
    check(board.stats().tcpFastRetransmits == 1 && c->fastRecovery, "three of them are one");
}

void testNewDataFollowsTheRepair() {
    std::printf("... and new data waits behind it\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 4, 4, 12);
    board.run(rto_);
    board.run(20ms);
    board.acknowledge(una + 300);
    board.sent.clear();
    board.run(20ms);
    board.acknowledge(una + 600);
    board.acknowledge(una + 900);
    check(places(board, una) == Places{3, 4, 5, 6} || places(board, una) == Places{3, 4, 5},
          "the last of the flight, then data that had not been sent");
    board.run(20ms);
    board.acknowledge(una + 1200);
    check(!c->rtoRecovery, "the repair is over when the flight of the timeout is acknowledged");
}

void testASecondTimeoutBeginsAgain() {
    std::printf("... a repair that is lost itself\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 10, 10, 10);
    board.run(rto_);
    board.run(20ms);
    board.acknowledge(una + 300);   // two repairs leave, both lost
    board.sent.clear();
    board.run(rto_ - 1ms);
    check(board.sent.empty(), "nothing before the timer");
    board.run(2ms);
    check(places(board, una) == Places{1} && board.stats().tcpRetransmitTimeouts == 2
            && c->cwnd == c->mss,
          "then the oldest again, the window one segment");
    board.sent.clear();
    board.run(20ms);
    board.acknowledge(una + 600);
    check(places(board, una) == Places{2, 3}, "and slow start from there");
}

// RFC 8985 section 6.3 (with RACK, features.lossProbe): at the timeout "RACK marks the first outstanding segment as
// lost (since it was sent an RTO ago); for all the other segments, RACK only marks the segment as lost if the time
// elapsed since the segment was transmitted is at least the sum of the recent RTT and the reordering window" -
// section 3.5's example: "the application writes more data, causing a second and third segment to be sent right
// before the RTO of the first segment expires ... Upon receiving the ACK for the RTO retransmission, the RACK
// sender would not yet retransmit the second or third segment".
void testWhatLeftJustBeforeATimeoutIsNotLost() {
    std::printf(
      "... with RACK, what left just before the timeout (RFC 8985 sections 3.5 and 6.3)\n");
    {
        LossBoard<Rack> board;
        auto*           c   = board.accepted();
        auto const      una = board.measured(c);
        board.send(c, segment_);
        // The loss probe goes first, and the timer starts afresh behind it.
        for(int ms = 0; ms < 600 && board.stats().tcpLossProbes == 0; ++ms) { board.run(1ms); }
        check(board.stats().tcpLossProbes == 1, "precondition: the loss probe went");
        while(FuzzClock::now() + 5ms < c->rtoDeadline) { board.run(1ms); }
        board.send(c, segments(2));
        check(c->sndNxt.value() == una + 900,
              "precondition: two segments more, 5 ms before the timeout");
        board.sent.clear();
        for(int ms = 0; ms < 10 && board.stats().tcpRetransmitTimeouts == 0; ++ms) {
            board.run(1ms);
        }
        check(board.stats().tcpRetransmitTimeouts == 1 && places(board, una) == Places{0},
              "the timeout sends the first segment, alone");
        board.sent.clear();
        board.run(10ms);
        board.acknowledge(una + 300);
        check(board.sent.empty(),
              "its acknowledgement sends neither the second nor the third: they left 15 ms ago, "
              "under a "
              "round trip and a reordering window");
        board.run(4ms);
        board.acknowledge(una + 900);
        check(board.sent.empty() && !c->rtoRecovery && board.stats().tcpTimeoutRepairs == 0,
              "they arrive: nothing was sent twice");
        board.run(30ms);
        check(!c->probe.reorderAt.set() && !c->probe.reorderingSeen,
              "and the wait ends with the repair: no reordering is read into it");
    }
    {
        // The same, and their acknowledgement does not come: they are lost once they are as old.
        LossBoard<Rack> board;
        auto*           c   = board.accepted();
        auto const      una = board.measured(c);
        board.send(c, segment_);
        for(int ms = 0; ms < 600 && board.stats().tcpLossProbes == 0; ++ms) { board.run(1ms); }
        while(FuzzClock::now() + 5ms < c->rtoDeadline) { board.run(1ms); }
        board.send(c, segments(2));
        auto const left = FuzzClock::now();
        // A round trip, and a quarter of it as the reordering window (none was seen; RFC 8985 section 6.2 step 4).
        auto const old = c->rtt.smoothed() + (c->rtt.smoothed() / 4);
        for(int ms = 0; ms < 10 && board.stats().tcpRetransmitTimeouts == 0; ++ms) {
            board.run(1ms);
        }
        board.sent.clear();
        board.run(10ms);
        board.acknowledge(una + 300);
        while(FuzzClock::now() + 1ms < left + old) { board.run(1ms); }
        check(board.sent.empty(),
              "not before a round trip and a reordering window since they left");
        board.run(1ms);
        check(places(board, una) == Places{1, 2},
              "then both go, in the pass that finds them so old");
    }
    {
        // Nothing left recently: the whole flight is lost at the timeout, as without RACK.
        LossBoard<Rack> board;
        auto*           c   = board.accepted();
        auto const      una = flight(board, c, 4, 4, 4);
        for(int ms = 0; ms < 400 && board.stats().tcpRetransmitTimeouts == 0; ++ms) {
            board.run(1ms);
        }
        board.sent.clear();
        board.run(20ms);
        board.acknowledge(una + 300);
        check(places(board, una) == Places{1, 2},
              "a flight that left long ago: slow start over all of it");
    }
}

// RFC 5681 section 3.1: after a timeout the window is "no more than the loss window, LW, which equals 1 full-sized
// segment" - and a full-sized segment is the sender's SMSS, which "does not include the TCP/IP headers and options"
// (section 2): RFC 9293 section 3.7.1's Eff.snd.MSS, the option bytes taken off. With timestamps a segment of this
// peer's 300 carries 288 octets (RFC 7323: 12 option bytes on every data segment); a window of 300 had room for a
// second one beside the first - two segments at the timeout, three after its acknowledgement. F-RTO's step 3a
// (RFC 5682 section 3.1, "no more than 3 * MSS") counts in the same segments.
void testTheLossWindowIsOneSegmentAsSent() {
    std::printf("... one segment as it is sent, with timestamps (RFC 5681 sections 2 and 3.1)\n");
    auto const carried = static_cast<std::uint32_t>(segment_ - 12U);
    // Ten full segments in flight, in congestion avoidance, after a first exchange of one (the round trip of
    // 20 ms known); what was sent is forgotten.
    auto const tenInFlight = [&](auto& board, auto* connection, std::size_t queued) {
        board.send(connection, carried);
        board.run(roundTrip_);
        board.acknowledge(connection->sndNxt.value());
        board.sent.clear();
        auto const una       = connection->sndUna.value();
        connection->cwnd     = 10U * carried;
        connection->ssthresh = connection->cwnd;
        board.send(connection, queued);
        check(board.sent.size() == 10 && connection->sndNxt.value() == una + 10U * carried,
              "precondition: ten segments of 288 octets are in flight");
        board.sent.clear();
        return una;
    };
    {
        LossBoard<Plain> board;
        auto*            c   = board.accepted(/*sack=*/true, /*withTimestamps=*/true);
        auto const       una = tenInFlight(board, c, std::size_t{10} * carried);
        board.run(rto_);
        check(board.stats().tcpRetransmitTimeouts == 1, "precondition: the timer ran out");
        board.run(19ms);
        check(
          board.sent.size() == 1 && board.sent[0].seq == una && board.sent[0].payload == carried
            && c->cwnd == carried,
          "the timeout sends one segment of 288 octets and nothing beside it: the window is that "
          "segment");
        board.sent.clear();
        board.run(1ms);
        board.acknowledge(una + carried);
        check(board.sent.size() == 2, "its acknowledgement two");
    }
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted(/*sack=*/true, /*withTimestamps=*/true);
        auto const         una = tenInFlight(board, c, std::size_t{20} * carried);
        board.run(rto_);
        board.acknowledge(una + carried);   // step 2b: two new segments
        board.sent.clear();
        board.acknowledge(una + carried);   // step 3a: a duplicate that reports nothing
        check(c->cwnd == 3U * carried,
              "F-RTO's conventional recovery (RFC 5682 step 3a): three segments as they are sent");
        check(places(board, una).size() <= 3, "and no more than three of them leave");
    }
    {
        // The threshold the timeout leaves, RFC 5681 equation (4): max (FlightSize / 2, 2*SMSS) - for a flight of
        // two, two segments as they are sent.
        LossBoard<Plain> board;
        auto*            c = board.accepted(/*sack=*/true, /*withTimestamps=*/true);
        board.send(c, carried);
        board.run(roundTrip_);
        board.acknowledge(c->sndNxt.value());
        board.send(c, std::size_t{2} * carried);
        board.run(rto_);
        check(board.stats().tcpRetransmitTimeouts == 1 && c->ssthresh == 2U * carried,
              "a flight of two: the threshold is two segments of 288 octets");
    }
}

// A path-MTU report rewinds the flight to send it again at the new size (Tcp::onPathMtu) and starts the window
// from one segment: one as it is sent at that size, the timestamps' 12 octets taken off - a window of the new MSS
// had room for a second segment beside the first, as the timeout's had.
void testAPathMtuRewindStartsFromOneSegmentAsSent() {
    std::printf("... and after a path-MTU report\n");
    LossBoard<Plain> board;
    auto*            c       = board.accepted(/*sack=*/true, /*withTimestamps=*/true, /*mss=*/600);
    auto const       carried = 600U - 12U;
    board.send(c, carried);
    board.run(roundTrip_);
    board.acknowledge(c->sndNxt.value());
    board.sent.clear();
    auto const una = c->sndUna.value();
    c->cwnd        = 10U * carried;
    c->ssthresh    = c->cwnd;
    board.send(c, std::size_t{10} * carried);
    check(board.sent.size() == 10, "precondition: ten segments of 588 octets are in flight");
    board.sent.clear();
    // A path that carries segments of 300: the MTU of 1280 (valid in both families) less the overhead given.
    board.stack.tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 1280, 980, c->sndUna);
    check(c->mss == 300, "precondition: the report took effect");
    board.run(1ms);
    check(board.sent.size() == 1 && board.sent[0].seq == una && board.sent[0].payload == 288
            && c->cwnd == 288,
          "the rewind sends one segment of 288 octets and nothing beside it: the window is that "
          "segment");
}

// What a repair overtook (RFC 8985 section 6.2, step 5) is loss for the reduction too: the acknowledgement that shows
// it is no SafeACK (RFC 9937 section 6.2), so what was delivered since the recovery began may be sent, not a segment
// more.
void testWhatARepairOvertookIsFurtherLoss() {
    std::printf("proportional reduction with RACK: a repair shows more of the flight lost\n");
    LossBoard<ProportionalRack> board;
    auto*                       c   = board.accepted();
    auto const                  una = flight(board, c, 20, 20, 20);
    board.acknowledge(una,
                      {
                        {una + 300, una + 1200}
    });
    check(c->fastRecovery && std::ranges::count(places(board, una), 0U) == 1,
          "precondition: a recovery, the first segment sent again");
    board.sent.clear();
    board.run(roundTrip_);
    // Of the twenty the first (the repair) and the three reported arrived; nothing of the other sixteen did.
    board.acknowledge(una + 1200);
    check(places(board, una) == Places{4, 5, 6},
          "four were delivered since it began, one was sent: three go");
    board.sent.clear();
    board.run(roundTrip_);
    board.acknowledge(una + 1500);
    check(places(board, una) == Places{7, 8}, "the next one is a SafeACK: two go for one");
}

// The same report in a SACK recovery ends it: the flight goes again from SND.UNA in slow start, as after a timeout.
// Left standing, the recovery counted its repairs of the old size as in the network, more than the window of one
// segment of the new one, and nothing went until the retransmission timer ran out.
template<typename Sizing>
void testAPathMtuReportEndsARecovery() {
    LossBoard<Sizing> board;
    auto*             c   = board.accepted();
    auto const        una = flight(board, c, 10, 10, 10);
    for(std::uint32_t const held : {600U, 900U, 1200U}) {
        board.acknowledge(una,
                          {
                            {una + 300, una + held}
        });
    }
    check(c->fastRecovery, "precondition: a recovery is under way");
    board.sent.clear();
    // A path that carries segments of 240: the MTU of 1280 (valid in both families) less the overhead given.
    board.stack.tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 1280, 1040, c->sndUna);
    check(c->mss == 240, "precondition: the report took effect");
    board.run(1ms);
    check(board.sent.size() == 1 && board.sent[0].seq == una && board.sent[0].payload == 240
            && !c->fastRecovery,
          "the first segment goes at once at the new size, alone");
    board.sent.clear();
    board.run(roundTrip_);
    board.acknowledge(una + 240);
    check(board.sent.size() == 2, "its acknowledgement sends two: slow start");
    for(int i = 0; i < 10 && c->sndUna.value() != una + 3000; ++i) {
        board.run(roundTrip_);
        board.acknowledge(c->sndNxt.value());
    }
    check(c->sndUna.value() == una + 3000 && board.stats().tcpRetransmitTimeouts == 0,
          "all of it arrives without a timeout");
}

// ----- proportional rate reduction -------------------------------------------------------------------------------

// Twenty segments in flight, the first lost; nineteen duplicates come back one by one (RFC 9937 section 8, the first
// example, without its limited transmit). How many segments each of them sends.
template<typename Sizing>
[[nodiscard]] std::vector<std::size_t> sentPerDuplicate(std::size_t lost) {
    LossBoard<Sizing>        board;
    auto*                    c   = board.accepted();
    auto const               una = flight(board, c, 20, 20, 50);
    std::vector<std::size_t> out;
    for(std::uint32_t k = static_cast<std::uint32_t>(lost) + 1; k <= 20; ++k) {
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + static_cast<std::uint32_t>(lost) * 300, una + k * 300}
        });
        out.push_back(board.sent.size());
    }
    check(c->fastRecovery && c->ssthresh == 3000,
          "precondition: in recovery, the threshold ten segments");
    board.sent.clear();
    board.acknowledge(una + 6000);
    check(!c->fastRecovery && c->cwnd >= 3000 && c->cwnd <= 3300,
          "it ends with the window at the threshold");
    return out;
}

[[nodiscard]] std::size_t longestSilence(std::vector<std::size_t> const& sent) {
    std::size_t run     = 0;
    std::size_t longest = 0;
    for(std::size_t i = 3; i < sent.size(); ++i) {
        run     = sent[i] == 0 ? run + 1 : 0;
        longest = std::max(longest, run);
    }
    return longest;
}

void testTheWindowComesDownInProportion() {
    std::printf("proportional rate reduction (RFC 9937 section 8, one loss)\n");
    auto const plain = sentPerDuplicate<Plain>(1);
    auto const prr   = sentPerDuplicate<Proportional>(1);
    auto const total = [](std::vector<std::size_t> const& v) {
        std::size_t sum = 0;
        for(auto const n : v) { sum += n; }
        return sum;
    };
    std::string pattern;
    for(auto const n : prr) { pattern += ' ' + std::to_string(n); }
    check(longestSilence(plain) >= 5, "without it: half a window of silence");
    check(prr[0] == 0 && prr[1] == 0 && prr[2] == 1,
          "with it: the third duplicate sends the repair");
    check(longestSilence(prr) <= 2,
          "and then about every second acknowledgement sends one (the window is granted in whole "
          "segments):"
            + pattern);
    check(*std::ranges::max_element(prr) == 1, "never more than one at a time");
    check(total(prr) >= 9 && total(prr) <= 11, "ten segments in all: the threshold");
}

void testABurstOfLossesIsNotAnsweredWithABurst() {
    std::printf("proportional rate reduction (RFC 9937 section 8, fifteen losses)\n");
    auto const plain = sentPerDuplicate<Plain>(15);
    auto const prr   = sentPerDuplicate<Proportional>(15);
    check(*std::ranges::max_element(plain) >= 4, "without it: a burst on one acknowledgement");
    check(*std::ranges::max_element(prr) <= 2,
          "with it: what an acknowledgement delivered, and not more");
    check(prr[2] >= 1, "the third duplicate sends the repair");
}

// ----- F-RTO -----------------------------------------------------------------------------------------------------

void testATimeoutThatADelayCausedIsTakenBack() {
    std::printf("F-RTO (RFC 5682 section 3.1), a delay\n");
    LossBoard<Forward> board;
    auto*              c   = board.accepted();
    auto const         una = flight(board, c, 6, 6, 20);
    board.run(rto_);
    check(places(board, una) == Places{0} && c->cwnd == c->mss,
          "step 1: the oldest again, the window one segment");
    board.sent.clear();
    board.acknowledge(una + 300);
    check(places(board, una) == Places{6, 7},
          "step 2b: two segments that were not sent before, and none again");
    board.sent.clear();
    board.acknowledge(una + 600);
    check(board.stats().tcpSpuriousTimeouts == 1 && !c->rtoRecovery,
          "step 3b: the timeout is spurious");
    check(c->ssthresh == 1800, "RFC 4015: the threshold is what was in flight before the timeout");
    check(c->cwnd == c->sndNxt - c->sndUna + 300U || c->cwnd >= 1800 + 300,
          "and the window what is in flight and what was acknowledged");
    check(std::ranges::none_of(places(board, una), [](std::uint32_t p) { return p < 8; }),
          "nothing goes again");
    board.sent.clear();
    for(std::uint32_t k = 3; k <= 8; ++k) { board.acknowledge(una + k * 300); }
    check(board.stats().tcpTimeoutRepairs == 0 && board.stats().tcpSegmentsSent >= 8
            && std::ranges::none_of(places(board, una), [](std::uint32_t p) { return p < 8; }),
          "nor later");
}

// A box on the path that shifts the sequence numbers and the acknowledgements, and leaves the blocks as they are: they
// lie anywhere, half of the time below the acknowledgement. The scoreboard takes none of them; the duplicates are real.
void testBlocksOfNothingSentAreDuplicates() {
    std::printf("... and blocks of octets this end never sent, a loss\n");
    for(std::uint32_t const shift : {0x100'0000U, 0xff00'0000U}) {
        LossBoard<Plain> board;
        auto*            c   = board.accepted();
        auto const       una = flight(board, c, 6, 6, 6);
        for(std::uint32_t k = 2; k <= 4; ++k) {
            board.acknowledge(una,
                              {
                                {una + shift + 300, una + shift + k * 300}
            });
        }
        check(board.stats().tcpFastRetransmits == 1 && c->fastRecovery,
              std::string{shift < 0x8000'0000U ? "above" : "below"}
                + " the acknowledgement: three of them are one");
    }
}

// "Set the value of the "recover" variable to SND.UNA in order to allow fast retransmit" (section 3.1, step 3b): the
// flight goes on where it was, and a loss in it shows itself by duplicates as before. Asked of a peer that keeps
// nothing out of order and so reports nothing, where `recover` is all there is to go by.
void testALossBehindATimeoutTakenBackIsRepairedAtOnce() {
    std::printf("F-RTO, a delay and then a loss, a peer that keeps nothing out of order\n");
    LossBoard<Forward> board;
    auto*              c   = board.accepted();
    auto const         una = flight(board, c, 6, 6, 20);
    board.run(rto_);
    board.acknowledge(una + 300);
    board.acknowledge(una + 600);
    check(board.stats().tcpSpuriousTimeouts == 1 && !c->rtoRecovery, "precondition: taken back");
    board.sent.clear();
    for(int k = 0; k < 3; ++k) { board.acknowledge(una + 600); }
    check(board.stats().tcpFastRetransmits == 1 && c->fastRecovery && !places(board, una).empty()
            && places(board, una).front() == 2,
          "three duplicates: the segment they ask for goes again");
}

void testALossIsRepairedAllTheSame() {
    std::printf("F-RTO, a loss\n");
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        board.run(rto_);
        board.acknowledge(una + 300);
        board.sent.clear();
        board.run(20ms);
        // The two new segments arrive behind the hole.
        board.acknowledge(una + 300,
                          {
                            {una + 1800, una + 2100}
        });
        check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery && c->cwnd <= 3U * c->mss,
              "step 3a, the report lies beyond the flight: conventional, at most three segments");
        check(!places(board, una).empty() && places(board, una).front() == 1,
              "and the flight is repaired");
    }
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        board.run(rto_);
        board.acknowledge(una + 300);
        board.sent.clear();
        board.acknowledge(una + 300);
        check(board.stats().tcpSpuriousTimeouts == 0 && !places(board, una).empty()
                && places(board, una).front() == 1,
              "step 3a, a duplicate that reports nothing: the same");
    }
    {
        // The report beyond the flight comes with another window: no duplicate by RFC 5681 section 2, one by RFC
        // 6675 section 2 ("even if it ... changes the advertised window"), the one F-RTO's SACK version reads.
        // Ignored, the hole waited for the next timeout (test_sim_options_board, all of it, by
        // RtoAudit).
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        board.run(rto_);
        board.acknowledge(una + 300);
        board.sent.clear();
        board.run(20ms);
        board.acknowledge(una + 300,
                          {
                            {una + 1800, una + 2100}
        },
                          32768);
        check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery && c->cwnd <= 3U * c->mss
                && !places(board, una).empty() && places(board, una).front() == 1,
              "step 3a, the report beyond the flight with another window: the flight is repaired");
    }
}

// RFC 5682 section 3.1, step 3: "Either a duplicate ACK or a new cumulative ACK (advancing the window) applies in this
// step. Other types of ACKs are ignored without any action." A window update that reports nothing new is neither
// (Linux's tcp_process_loss: not FLAG_DATA_SACKED, and a window update is no duplicate): the verdict is the next
// acknowledgement's.
void testAWindowUpdateIsNoVerdict() {
    std::printf("F-RTO, a window update in step 3\n");
    LossBoard<Forward> board;
    auto*              c   = board.accepted();
    auto const         una = flight(board, c, 6, 6, 20);
    board.run(rto_);
    board.acknowledge(una + 300);
    board.sent.clear();
    board.acknowledge(una + 300, {}, 32768);
    check(c->rtoRecovery && places(board, una).empty(), "step 3 waits: nothing goes again");
    board.acknowledge(una + 600);
    check(board.stats().tcpSpuriousTimeouts == 1 && !c->rtoRecovery,
          "and the next acknowledgement, of data sent before the timeout, finds it spurious");
}

// RFC 5682 section 3.1, step 2b: "transmit up to two new (previously unsent) segments" - also where what is left is
// shorter than a segment and the flight is not acknowledged: Nagle (RFC 896) held it, step 3 waited for an
// acknowledgement nothing would draw, and the hole for the next timeout (test_sim_options_recovery, forward RTO, by
// RtoAudit). Linux's tcp_xmit_recovery sends them with TCP_NAGLE_OFF.
void testTheNewDataOfStepTwoIsNotHeldBack() {
    std::printf("F-RTO, a short tail\n");
    LossBoard<Forward> board;
    auto*              c   = board.accepted();
    auto const         una = flight(board, c, 6, 6, 6);
    board.send(c, 100);
    board.sent.clear();
    board.run(rto_);
    board.acknowledge(una + 300);
    bool const tail = std::ranges::any_of(board.sent, [&](Sent const& one) {
        return one.seq == una + segments(6) && one.payload == 100;
    });
    check(tail, "step 2b: the hundred octets that were not sent before go");
}

// RFC 5682 section 3.1, step 2b: "If the TCP sender is not able to transmit any previously unsent data [...] the
// recommended action is to refrain from entering step 3 of this algorithm. Rather, continue with slow-start
// retransmissions following the conventional RTO recovery algorithm." The window and the queue are asked before step
// 3 is entered; the driver is not. Linux (v6.12, tcp_input.c, tcp_xmit_recovery) tries the new data (REXMIT_NEW,
// TCP_NAGLE_OFF) and, where SND.NXT did not move, sets frto = 0 and retransmits (tcp_xmit_retransmit_queue). Without
// that, step 3 waited for an acknowledgement nothing had drawn, and the acknowledgement of the flight that came was
// taken for a verdict (3b: spurious) on data that never left.
void testNewDataThatCannotGoFallsBackToTheRepair() {
    std::printf("F-RTO, the new data of step 2b refused by the driver\n");
    auto&                      injector = FaultInjectorT<true>::instance();
    LossBoard<ForwardRefusing> board;
    auto*                      c   = board.accepted();
    auto const                 una = flight(board, c, 6, 6, 20);
    board.run(rto_);
    check(places(board, una) == Places{0}, "precondition: the timeout sends the oldest");
    board.sent.clear();
    injector.arm(FaultKind::stageOverflow, 1);
    board.acknowledge(una + 300);
    bool const refused = injector.fired == 1;
    injector.disarm();
    check(refused, "precondition: the first frame after the acknowledgement was refused");
    check(places(board, una) == Places{1, 2},
          "nothing new went: the conventional repair goes at once (tcp_xmit_recovery)");
    board.sent.clear();
    board.acknowledge(una + 600);
    check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery,
          "and the next acknowledgement of the flight is no verdict: the repair goes on");
}

// The same with nothing to try: the peer's window shut, or no data queued beyond the flight while the timeout's segment
// waits for the peer's hardware address. The sender sends nothing in either (Tcp::sendData), so what it finds unsent
// does not end step 3: asked before the step is entered, as Linux asks (v6.12 tcp_input.c, tcp_process_loss:
// "!tcp_write_queue_empty(sk) && after(tcp_wnd_end(tp), tp->snd_nxt)"). Entered, the next acknowledgement of the flight
// was taken for a verdict on new data that never was.
void testWithoutNewDataThereIsNoStepThree() {
    std::printf("F-RTO, no new data may go\n");
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        board.run(rto_);
        board.sent.clear();
        board.acknowledge(una + 300, {}, 0);
        board.acknowledge(una + 600, {}, 0);
        check(places(board, una).empty() && board.stats().tcpSpuriousTimeouts == 0
                && c->rtoRecovery,
              "step 2b, the window shut: the next acknowledgement is no verdict");
        board.acknowledge(una + 600);
        // Slow start from the loss window, a segment for each of the two acknowledgements: three.
        check(places(board, una) == Places{2, 3, 4}, "and as it opens the repair goes on");
    }
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 6);
        board.forgetTheNeighbour();
        board.run(rto_);
        check(board.parked() == 1 && board.stats().tcpRetransmitTimeouts == 1,
              "precondition: the timeout's segment waits for the peer's hardware address");
        board.acknowledge(una + 300);
        board.acknowledge(una + 600);
        check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery,
              "step 2b, nothing more queued: the next acknowledgement is no verdict");
    }
}

// RFC 5682 section 3.1, step 3b: spurious where the acknowledgement "acknowledges data that was not acknowledged
// earlier (either with cumulative acknowledgment or using SACK information)". What the peer had reported before the
// timeout was: step 1 empties the scoreboard, and the same report again - the acknowledgement of the timeout's segment
// came with data, without a block, the duplicate behind it - looked like news. The timeout was called spurious, the
// repair called off, and the hole waited for the next timeout (test_sim_options_recovery, forward RTO, everything,
// IPv6 seed 1279, by RtoAudit). Linux keeps the marks over a timeout (v6.12 tcp_input.c, tcp_timeout_mark_lost), and
// only what was not marked counts (FLAG_ORIG_SACK_ACKED).
void testWhatWasReportedBeforeTheTimeoutIsNoNews() {
    std::printf("F-RTO, a report from before the timeout again\n");
    // Six in flight, `held` of them reported (two reports are no fast retransmit), and the timer runs out.
    auto const timedOut
      = [](auto& board, auto* c, std::uint32_t una, std::uint32_t from, std::uint32_t to) {
            board.acknowledge(una,
                              {
                                {una + from, una + from + 300}
            });
            board.acknowledge(una,
                              {
                                {una + from, una + to}
            });
            board.run(rto_);
            check(!c->fastRecovery && c->rtoRecovery && c->sack.count == 0
                    && board.stats().tcpRetransmitTimeouts == 1,
                  "precondition: two reports, a timeout, the scoreboard empty");
            board.sent.clear();
        };
    // The first and the second lost, the third and the fourth reported.
    for(bool const twice : {false, true}) {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        timedOut(board, c, una, 600, 1200);
        if(twice) {
            board.run(2 * rto_);
            check(board.stats().tcpRetransmitTimeouts == 2, "precondition: and once more");
        }
        board.acknowledge(una + 300);
        board.sent.clear();
        board.acknowledge(una + 300,
                          {
                            {una + 600, una + 1200}
        });
        check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery,
              std::string{twice ? "the timer ran out twice: " : ""}
                + "the same two segments reported again are no news");
        auto const sent = places(board, una);
        check(!sent.empty() && sent.front() == 1, "the hole below them goes again");
    }
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        timedOut(board, c, una, 600, 900);
        board.acknowledge(una + 300);
        board.acknowledge(una + 300,
                          {
                            {una + 600, una + 1200}
        });
        check(board.stats().tcpSpuriousTimeouts == 1 && !c->rtoRecovery,
              "one more reported beside them was sent before the timeout, and late: spurious");
    }
    {
        // The first lost, the second and the third reported; the peer, short of memory, holds the acknowledgement of
        // them back (tcp_rx_held_back).
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        timedOut(board, c, una, 300, 900);
        board.acknowledge(una + 300);
        board.sent.clear();
        board.acknowledge(una + 900);
        check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery,
              "acknowledged later, what had been reported is no news either");
        auto const sent = places(board, una);
        check(!sent.empty() && sent.front() == 3, "the fourth, not reported, goes again");
    }
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        timedOut(board, c, una, 300, 900);
        board.acknowledge(una + 900);
        board.acknowledge(una + 1200);
        check(board.stats().tcpSpuriousTimeouts == 1 && !c->rtoRecovery,
              "passed by the first acknowledgement, they are not counted against the fourth, which "
              "was late: spurious");
    }
    // The third and the fifth reported; the second came late, and the first acknowledgement passes it and the third.
    // What it passed was not all reported: the fifth still was, and says nothing new. `twice`: the timer runs out
    // again, the third alone reported in between.
    for(bool const twice : {false, true}) {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        board.acknowledge(una,
                          {
                            {una + 600, una + 900}
        });
        board.acknowledge(una,
                          {
                            {una + 1200, una + 1500},
                            { una + 600,  una + 900}
        });
        board.run(rto_);
        if(twice) {
            board.acknowledge(una,
                              {
                                {una + 600, una + 900}
            });
            board.run(2 * rto_);
        }
        check(board.stats().tcpRetransmitTimeouts == (twice ? 2U : 1U) && c->rtoRecovery,
              "precondition: two holes reported, a timeout, or two");
        board.acknowledge(una + 900);
        board.sent.clear();
        board.acknowledge(una + 900,
                          {
                            {una + 1200, una + 1500}
        });
        check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery,
              std::string{twice ? "the timer ran out twice: " : ""}
                + "a report behind a second hole is no news either");
        auto const sent = places(board, una);
        check(!sent.empty() && sent.front() == 3, "the second hole goes again");
    }
    {
        // Reported by step 2's acknowledgement, not before the timeout: step 3 asks for more than that.
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        board.run(rto_);
        for(int time = 0; time < 2; ++time) {
            board.acknowledge(una + 300,
                              {
                                {una + 600, una + 900}
            });
        }
        check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery,
              "the first acknowledgement's report, repeated by the second, is no news");
    }
    {
        // A timeout of its own: what was reported before an earlier one, long repaired - two segments -, is not this
        // flight's, of which one was.
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 6);
        timedOut(board, c, una, 600, 1200);
        board.acknowledge(una + 1800);
        check(!c->rtoRecovery && c->sndUna == c->sndNxt,
              "precondition: the first flight is repaired");
        c->cwnd = static_cast<std::uint32_t>(segments(6));
        board.send(c, segments(20));
        auto const next = c->sndUna.value();
        board.acknowledge(next,
                          {
                            {next + 600, next + 900}
        });
        board.run(std::chrono::milliseconds{c->rto});
        check(board.stats().tcpRetransmitTimeouts == 2 && c->rtoRecovery,
              "precondition: a second flight, a second timeout");
        board.acknowledge(next + 300);
        board.acknowledge(next + 300,
                          {
                            {next + 600, next + 1200}
        });
        check(board.stats().tcpSpuriousTimeouts == 1 && !c->rtoRecovery,
              "its fourth segment was late: spurious, whatever was reported in the first flight");
    }
}

// A path of a steady 200 ms: RTTVAR decays to nothing, and SRTT + 4 * RTTVAR to the round trip itself. The peer holds
// the acknowledgement of a lone segment back (RFC 9293 section 3.8.6.3: by less than 0.5 s; tcpDelayedAck, 40 ms,
// here), and it is no loss. RFC 6298 (2.4) wants a second for that; Linux adds its 200 ms to SRTT (v6.12
// net/ipv4/tcp_input.c, tcp_rtt_estimator: rttvar_us is never below tcp_rto_min_us; include/net/tcp.h, __tcp_set_rto:
// SRTT + rttvar_us).
void testASteadyLongRoundTripLeavesRoomForADelayedAcknowledgement() {
    std::printf("the retransmission timeout on a steady long path\n");
    LossBoard<Plain> board;
    auto*            c = board.accepted(true, false, segment_, 200ms);
    for(int exchange = 0; exchange < 30; ++exchange) {
        board.send(c, segment_);
        board.run(200ms);
        board.acknowledge(c->sndNxt.value());
    }
    check(c->rtt.smoothed() == 200ms && c->rtt.variation() == 0ms
            && board.stats().tcpRetransmitTimeouts == 0,
          "precondition: thirty round trips of 200 ms, the deviation gone");
    board.sent.clear();
    board.send(c, segment_);
    board.run(240ms);
    check(board.stats().tcpRetransmitTimeouts == 0 && board.sent.size() == 1,
          "an acknowledgement 40 ms late is waited for");
    board.run(159ms);
    check(board.stats().tcpRetransmitTimeouts == 0, "no timeout for 399 ms");
    board.run(2ms);
    check(board.stats().tcpRetransmitTimeouts == 1 && board.sent.size() == 2,
          "none by then: lost, SRTT and tcpRtoMin after it left");
}

// RFC 5681 section 3.1: after a timeout the window is one SMSS, which "does not include the TCP/IP headers and
// options". With timestamps a segment carries twelve octets fewer than the MSS, and a window of the MSS let the next
// segment of the flight follow the oldest at once.
void testATimeoutSendsOneSegmentWithTimestampsToo() {
    std::printf("the loss window, with timestamps\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted(true, true);
    auto const       una = board.measured(c);
    c->cwnd              = static_cast<std::uint32_t>(segments(6));
    c->ssthresh          = c->cwnd;
    board.send(c, segments(20));
    board.sent.clear();
    board.run(rto_ + 5ms);
    auto const again
      = std::ranges::count_if(board.sent, [](Sent const& one) { return one.payload != 0; });
    check(board.stats().tcpRetransmitTimeouts == 1 && again == 1 && !board.sent.empty()
            && board.sent.front().seq == una,
          "one segment, the oldest (" + std::to_string(again) + " sent)");
}

// RFC 5682 section 2.1, step 2a: "the acknowledgment does not acknowledge all of the data that was retransmitted in
// step 1" - the conventional repair. Where the timeout sent more than the oldest segment, an acknowledgement of that
// one alone made new data go out (2b), and the next one, of the second segment sent again, was taken for one of data
// sent before the timeout (3b): spurious, the repair stopped, and the hole waited for the next timeout
// (test_sim_options_recovery, forward RTO, by RtoAudit).
void testAnAcknowledgementOfPartOfTheRepairIsNoVerdict() {
    std::printf("F-RTO, the repair acknowledged in part\n");
    LossBoard<Forward> board;
    auto*              c   = board.accepted();
    auto const         una = flight(board, c, 6, 6, 20);
    board.run(rto_);
    // A window that lets a second segment follow the first: the repair that the timeout began has two.
    c->cwnd = 2U * c->mss;
    board.run(5ms);
    check(places(board, una) == Places{0, 1}, "precondition: the timeout's repair is two segments");
    board.sent.clear();
    board.acknowledge(una + 300);
    check(std::ranges::none_of(places(board, una), [](std::uint32_t p) { return p >= 6; }),
          "step 2a: no new data for the first of them");
    board.acknowledge(una + 600);
    check(board.stats().tcpSpuriousTimeouts == 0 && c->rtoRecovery,
          "and the second's acknowledgement is no verdict: the repair goes on");
    auto const sent = places(board, una);
    check(std::ranges::find(sent, 2U) != sent.end(), "with the third segment");
}

// RFC 6675 step (C) sends only "If cwnd - pipe >= 1 SMSS"; the engine rounds the window's last fraction up to a
// segment in a SACK recovery as outside one (usableWindow, sackRecovery) - new data (NextSeg rule 2) too. Held to a
// whole segment's room, a simulated transfer at 5 % loss took 8 to 14 % longer (Tcp::sackRecovery).
void testInARecoveryAFractionOfTheWindowSendsASegment() {
    std::printf("SACK recovery, the window's last fraction\n");
    LossBoard<Plain> board;
    auto*            c   = board.accepted();
    auto const       una = flight(board, c, 7, 7, 20);
    for(std::uint32_t held = 1; held <= 3; ++held) {
        board.acknowledge(una,
                          {
                            {una + 300, una + 300 + held * 300}
        });
    }
    check(c->fastRecovery && c->cwnd == 1050 && places(board, una) == Places{0},
          "precondition: a recovery, the window three segments and a half, the hole sent again");
    board.sent.clear();
    board.acknowledge(una,
                      {
                        {una + 300, una + 1500}
    });
    check(places(board, una) == Places{7}, "half a segment of room: one new segment");
    board.sent.clear();
    board.acknowledge(una,
                      {
                        {una + 300, una + 1800}
    });
    check(places(board, una) == Places{8}, "and half a segment again: the next one");
}

// The hole at SND.UNA sent again in a SACK recovery restarts the retransmission timer, as the hole sent on entering
// the recovery, fast retransmit and a lost retransmission sent again do (Linux v6.12 tcp_output.c,
// tcp_xmit_retransmit_queue: "skb == rtx_head" re-arms it at icsk_rto). A partial acknowledgement restarts the timer
// and leaves a hole with nothing reported above it; data above it reported a while later sends the hole (NextSeg rule
// 3). Without the restart the timer ran out a millisecond after that repair left, the repair on its way: a timeout,
// slow start from one segment, and the repair sent twice (test_sim_tcp's 'small writes, burst, scarce' at 5 % loss,
// RtoAudit: a timeout with nothing lost that it waited for).
template<typename Sizing>
void testTheHoleAtTheFrontSentAgainRestartsTheTimer() {
    std::printf("SACK recovery, the hole at SND.UNA sent again%s\n",
                ResolvedTraits<Sizing>::tcpLossProbe ? ", with RACK" : "");
    LossBoard<Sizing> board;
    auto*             c   = board.accepted();
    auto const        una = flight(board, c, 8, 8, 8);
    for(std::uint32_t held = 1; held <= 3; ++held) {
        board.acknowledge(una,
                          {
                            {una + 300, una + 300 + held * 300}
        });
    }
    check(c->fastRecovery && std::ranges::count(places(board, una), 0U) == 1,
          "precondition: a recovery, the first segment sent again");
    // With RACK sooner than half a round trip: the original was late, and nothing says yet that the last three are lost
    // (RFC 8985 section 6.2, step 2).
    board.run(ResolvedTraits<Sizing>::tcpLossProbe ? 5ms : 20ms);
    board.sent.clear();
    // The first segment and the four reported arrived; the last three did not.
    board.acknowledge(una + 1500);
    auto const restarted = FuzzClock::now();
    check(c->fastRecovery && c->rtoDeadline == restarted + c->rto,
          "precondition: a partial acknowledgement restarts the timer");
    board.run(c->rto - 10ms);
    board.sent.clear();
    // The last segment arrived (sent again as the recovery's rescue, or the original late): the hole before it goes.
    board.acknowledge(una + 1500,
                      {
                        {una + 2100, una + 2400}
    });
    check(std::ranges::count(places(board, una), 5U) == 1,
          "precondition: the hole at SND.UNA is sent again");
    check(c->rtoDeadline == FuzzClock::now() + c->rto,
          "the timer is restarted as the hole at SND.UNA leaves again");
    board.run(20ms);
    check(board.stats().tcpRetransmitTimeouts == 0,
          "and does not run out while that repair is on its way");
}

// Only a copy that left: a repair of the hole at SND.UNA the driver refused leaves the timer as it was (Linux v6.12
// tcp_xmit_retransmit_queue stops at a tcp_retransmit_skb that failed, before "rearm_timer = true"). Re-armed on a
// refusal, a driver that kept refusing while the peer's acknowledgements came put the timeout off for as long.
void testAHoleAtTheFrontTheDriverRefusedLeavesTheTimer() {
    std::printf("SACK recovery, the hole at SND.UNA refused by the driver\n");
    auto&                    injector = FaultInjectorT<true>::instance();
    LossBoard<PlainRefusing> board;
    auto*                    c   = board.accepted();
    auto const               una = flight(board, c, 8, 8, 8);
    for(std::uint32_t held = 1; held <= 3; ++held) {
        board.acknowledge(una,
                          {
                            {una + 300, una + 300 + held * 300}
        });
    }
    board.run(20ms);
    board.sent.clear();
    board.acknowledge(una + 1500);
    auto const deadline = c->rtoDeadline;
    check(c->fastRecovery && deadline == FuzzClock::now() + c->rto,
          "precondition: a partial acknowledgement restarts the timer");
    board.run(c->rto - 10ms);
    board.sent.clear();
    injector.arm(FaultKind::stageOverflow, 100);
    board.acknowledge(una + 1500,
                      {
                        {una + 2100, una + 2400}
    });
    bool const refused = injector.fired != 0;
    injector.disarm();
    check(refused && std::ranges::count(places(board, una), 5U) == 0,
          "precondition: the driver refused the hole at SND.UNA");
    check(c->rtoDeadline == deadline, "the timer is left as it was");
}

// A repair the driver refused goes with the next pass: at the entry into the recovery, and behind a partial
// acknowledgement, with SACK and without. No acknowledgement need come that asks for it again, and the timer took it.
template<bool Sack>
void testARepairTheDriverRefusedGoesWithTheNextPass() {
    std::printf("a repair the driver refuses once, a peer %s SACK\n", Sack ? "with" : "without");
    auto&                    injector = FaultInjectorT<true>::instance();
    LossBoard<PlainRefusing> board;
    auto*                    c      = board.accepted(Sack);
    auto const               una    = flight(board, c, 8, 8, 8);
    auto const               report = [&](std::uint32_t acked, std::uint32_t held) {
        if(Sack) {
            board.acknowledge(una + acked * segment_,
                              {
                                {una + (acked + 1) * segment_, una + held * segment_}
            });
        } else {
            board.acknowledge(una + acked * segment_);
        }
    };
    // The first and the fifth are lost, and the driver takes nothing as the third duplicate comes.
    report(0, 2);
    report(0, 3);
    injector.arm(FaultKind::stageOverflow, 1);
    report(0, 4);
    check(injector.fired == 1 && c->fastRecovery, "precondition: the first repair is refused");
    injector.disarm();
    board.run(1ms);
    check(std::ranges::count(places(board, una), 0U) == 1, "it goes with the next pass");
    board.run(roundTrip_);
    board.sent.clear();
    injector.arm(FaultKind::stageOverflow, 1);
    report(4, 8);
    check(injector.fired == 1 && c->fastRecovery,
          "precondition: the second repair, behind a partial acknowledgement, is refused");
    injector.disarm();
    board.run(1ms);
    check(places(board, una) == Places{4}, "it goes with the next pass, alone and once");
    board.run(5ms);
    check(places(board, una) == Places{4}, "and not again");
    board.run(roundTrip_);
    board.acknowledge(una + 8 * segment_);
    check(!c->fastRecovery && board.stats().tcpRetransmitTimeouts == 0,
          "the recovery ends without a timeout");
}

// The rescue of a lost tail (RFC 6675 NextSeg rule 4) as well: behind it nothing is under way that could ask again.
void testARescueTheDriverRefusedGoesWithTheNextPass() {
    std::printf("a rescue the driver refuses once\n");
    auto&                    injector = FaultInjectorT<true>::instance();
    LossBoard<PlainRefusing> board;
    auto*                    c   = board.accepted();
    auto const               una = flight(board, c, 8, 8, 8);
    // The first and the last are lost.
    for(std::uint32_t held = 2; held <= 7; ++held) {
        board.acknowledge(una,
                          {
                            {una + segment_, una + held * segment_}
        });
    }
    board.run(roundTrip_);
    check(places(board, una) == Places{0}, "precondition: the first is sent again");
    board.sent.clear();
    injector.arm(FaultKind::stageOverflow, 1);
    board.acknowledge(una + 7 * segment_);
    check(injector.fired == 1 && c->fastRecovery, "precondition: the rescue is refused");
    injector.disarm();
    board.run(1ms);
    check(places(board, una) == Places{7}, "it goes with the next pass, once");
}

// Only the hole at SND.UNA: one above it sent again leaves the timer as it was (Linux v6.12 re-arms for rtx_head
// alone) - the timer waits for the oldest octet, and a repair of a later one says nothing of it.
template<typename Sizing>
void testAHoleAboveTheFrontSentAgainLeavesTheTimer() {
    std::printf("SACK recovery, a hole above SND.UNA sent again%s\n",
                ResolvedTraits<Sizing>::tcpLossProbe ? ", with RACK" : "");
    LossBoard<Sizing> board;
    auto*             c   = board.accepted();
    auto const        una = flight(board, c, 8, 8, 8);
    // The first and the fifth are lost.
    for(std::uint32_t held = 1; held <= 3; ++held) {
        board.acknowledge(una,
                          {
                            {una + 300, una + 300 + held * 300}
        });
    }
    auto const deadline = c->rtoDeadline;
    check(c->fastRecovery && places(board, una) == Places{0},
          "precondition: a recovery, the first segment sent again and nothing else");
    board.sent.clear();
    board.run(10ms);
    for(auto const right : {una + 1800, una + 2100}) {
        board.acknowledge(una,
                          {
                            { una + 300, una + 1200},
                            {una + 1500,      right}
        });
    }
    check(std::ranges::count(places(board, una), 4U) == 1,
          "precondition: the fifth segment, a hole above SND.UNA, is sent again");
    check(c->rtoDeadline == deadline, "the timer is left as it was");
}

void testWhereForwardRtoIsNotTried() {
    std::printf("F-RTO, where it is not tried\n");
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 6);
        board.run(rto_);
        board.sent.clear();
        board.acknowledge(una + 300);
        check(places(board, una) == Places{1, 2}, "no new data to send: the conventional repair");
        board.acknowledge(una + 900);
        check(board.stats().tcpSpuriousTimeouts == 0, "and no verdict");
    }
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        board.run(rto_);
        board.acknowledge(una + 1800);
        check(!c->rtoRecovery && board.stats().tcpSpuriousTimeouts == 0 && c->cwnd <= 2U * c->mss,
              "step 2a, everything acknowledged at once: it says nothing");
    }
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        for(int i = 0; i < 3; ++i) {
            board.acknowledge(una,
                              {
                                {una + 300, una + 600}
            });
        }
        check(c->fastRecovery, "precondition: in fast recovery");
        board.run(220ms);
        check(board.stats().tcpRetransmitTimeouts == 1, "precondition: and then a timeout");
        board.sent.clear();
        board.acknowledge(una + 600);
        board.acknowledge(una + 900);
        check(board.stats().tcpSpuriousTimeouts == 0, "a recovery was under way: not tried");
    }
    {
        LossBoard<Forward> board;
        auto*              c   = board.accepted();
        auto const         una = flight(board, c, 6, 6, 20);
        board.run(3 * rto_ + 2ms);
        check(board.stats().tcpRetransmitTimeouts == 2, "precondition: the timer ran out twice");
        board.acknowledge(una + 300);
        board.acknowledge(una + 600);
        check(board.stats().tcpSpuriousTimeouts == 1 && c->ssthresh == 1800,
              "twice for one segment (section 3.2): tried again, the threshold that of the first");
    }
}

// ----- duplicates ------------------------------------------------------------------------------------------------

using Blocks = std::vector<std::pair<std::uint32_t, std::uint32_t>>;

// The last acknowledgement without data, as its blocks.
template<typename Board>
[[nodiscard]] Blocks lastBlocks(Board const& board) {
    for(auto at = board.sent.rbegin(); at != board.sent.rend(); ++at) {
        if(at->payload == 0) { return at->blocks; }
    }
    return {
      {9, 9}
    };
}

void testASegmentThatArrivesTwiceIsReported() {
    std::printf("a duplicate is reported (RFC 2883 section 4.1, its three examples)\n");
    {
        LossBoard<Duplicate> board;
        auto*                c = board.accepted();
        for(std::uint32_t at = 0; at < 1000; at += 500) { board.data(at, 500, c->sndNxt.value()); }
        board.run(50ms);
        check(lastBlocks(board).empty(),
              "precondition: eight hundred octets and nothing to report");
        board.sent.clear();
        board.data(500, 500, c->sndNxt.value());
        check(lastBlocks(board) == Blocks{{500, 1000}}, "example 1: a duplicate segment");
        check(board.stats().tcpDuplicatesReported == 1, "counted");
        board.sent.clear();
        board.data(1500, 500, c->sndNxt.value());
        check(lastBlocks(board) == Blocks{{1500, 2000}}, "the next report is without it (guideline 2)");
        board.sent.clear();
        board.data(0, 500, c->sndNxt.value());
        check(lastBlocks(board)
                == (Blocks{
                  {   0,  500},
                  {1500, 2000}
        }),
              "example 2: with a block out of order behind it");
        board.sent.clear();
        board.data(2000, 500, c->sndNxt.value());
        board.sent.clear();
        board.data(2000, 500, c->sndNxt.value());
        check(
          lastBlocks(board)
            == (Blocks{
              {2000, 2500},
              {1500, 2500}
        }),
          "example 3: a duplicate of data out of order, the block it lies in second (guideline 4)");
        board.sent.clear();
        board.data(3000, 500, c->sndNxt.value());
        board.sent.clear();
        board.data(1500, 500, c->sndNxt.value());
        check(lastBlocks(board)
                == (Blocks{
                  {1500, 2000},
                  {1500, 2500},
                  {3000, 3500}
        }),
              "... also where another block was received later");
    }
    {
        LossBoard<Duplicate> board;
        auto*                c = board.accepted();
        board.data(0, 500, c->sndNxt.value());
        board.sent.clear();
        board.data(250, 500, c->sndNxt.value());
        board.run(50ms);
        check(lastBlocks(board) == Blocks{{250, 500}}, "a segment that overlaps: the octets that came twice");
        // An acknowledgement no segment drew: the application has read, the window opens.
        for(std::uint32_t at = 750; at < 8000; at += 500) {
            board.data(at, 500, c->sndNxt.value());
        }
        board.data(0, 500, c->sndNxt.value());
        board.sent.clear();
        std::vector<std::byte> into(4000);
        while(!c->receive(into).empty()) {}
        board.run(5ms);
        check(!board.sent.empty() && lastBlocks(board).empty(),
              "a later acknowledgement does not say it again");
    }
    {
        LossBoard<Plain> board;
        auto*            c = board.accepted();
        board.data(0, 500, c->sndNxt.value());
        board.sent.clear();
        board.data(0, 500, c->sndNxt.value());
        check(lastBlocks(board).empty(), "without the switch there is no such block");
    }
    {
        LossBoard<Duplicate> board;
        auto*                c = board.accepted(/*sack=*/false);
        board.data(0, 500, c->sndNxt.value());
        board.sent.clear();
        board.data(0, 500, c->sndNxt.value());
        check(lastBlocks(board).empty(), "nor for a peer without SACK");
    }
}

// Ten segments in flight, the first late by three duplicates: it is sent again, for nothing.
template<typename Board,
         typename Connection>
[[nodiscard]] std::uint32_t repaired(Board&      board,
                                     Connection* c) {
    auto const una = flight(board, c, 10, 10, 30);
    for(std::uint32_t k = 2; k <= 4; ++k) {
        board.acknowledge(una,
                          {
                            {una + 300, una + k * 300}
        });
    }
    check(c->fastRecovery && c->ssthresh == 1500 && board.stats().tcpFastRetransmits == 1,
          "precondition: three duplicates began a recovery");
    return una;
}

void testARecoveryThatWasNoneIsTakenBack() {
    std::printf("the peer reports our duplicates (RFC 3708 section 3)\n");
    {
        LossBoard<Duplicate> board;
        auto*                c   = board.accepted();
        auto const           una = repaired(board, c);
        board.acknowledge(una + 3000);   // the late original, and all behind it
        check(c->ssthresh == 1500 && !c->fastRecovery, "the window is halved");
        board.acknowledge(una + 3000,
                          {
                            {una, una + 300}
        });
        check(board.stats().tcpSpuriousRecoveries == 1 && c->ssthresh == 3000,
              "B.1: the one segment sent again arrived twice - the threshold is what it was");
        check(board.stats().tcpDuplicatesHeardOf == 1, "counted");
    }
    {
        LossBoard<Plain> board;
        auto*            c   = board.accepted();
        auto const       una = repaired(board, c);
        board.acknowledge(una + 3000);
        board.acknowledge(una + 3000,
                          {
                            {una, una + 300}
        });
        check(c->ssthresh == 1500, "without the switch it stays halved");
    }
    {
        // Two segments sent again, one of them really lost.
        LossBoard<Duplicate> board;
        auto*                c   = board.accepted();
        auto const           una = flight(board, c, 10, 10, 30);
        for(std::uint32_t k = 0; k < 3; ++k) {
            board.acknowledge(una,
                              {
                                {una + 300,            una + 600},
                                {una + 900, una + 1800 + k * 300}
            });
        }
        board.acknowledge(una,
                          {
                            {una + 300,  una + 600},
                            {una + 900, una + 3000}
        });
        board.acknowledge(una + 3000);
        auto const halved = c->ssthresh;
        board.acknowledge(una + 3000,
                          {
                            {una, una + 300}
        });
        check(board.stats().tcpSpuriousRecoveries == 0 && c->ssthresh == halved,
              "B.2: one of two reported: there was a loss, nothing is taken back");
        board.acknowledge(una + 3000,
                          {
                            {una + 600, una + 900}
        });
        check(board.stats().tcpSpuriousRecoveries == 1,
              "... and with the second report there was none");
    }
    {
        // A.4: the report of a segment that was never sent again.
        LossBoard<Duplicate> board;
        auto*                c   = board.accepted();
        auto const           una = repaired(board, c);
        board.acknowledge(una + 3000);
        board.acknowledge(una + 3000,
                          {
                            {una + 1200, una + 1500}
        });
        board.acknowledge(una + 3000,
                          {
                            {una, una + 300}
        });
        check(board.stats().tcpSpuriousRecoveries == 0 && c->ssthresh == 1500,
              "A.4: the network doubled a segment: not used on this connection any more");
        // The next recovery is as needless as the first, and stays.
        auto const next = c->sndUna.value();
        c->cwnd         = static_cast<std::uint32_t>(segments(10));
        c->ssthresh     = c->cwnd;
        board.run(1ms);
        for(std::uint32_t k = 2; k <= 4; ++k) {
            board.acknowledge(next,
                              {
                                {next + 300, next + k * 300}
            });
        }
        check(c->fastRecovery, "precondition: another recovery");
        auto const halved = c->ssthresh;
        auto const all    = c->sndNxt.value();
        board.acknowledge(all);
        board.acknowledge(all,
                          {
                            {next, next + 300}
        });
        check(board.stats().tcpSpuriousRecoveries == 0 && c->ssthresh == halved,
              "... nor in a later recovery");
    }
}

// One test in a frame of its own. Inlined into the one function that calls them all, every board of every test had
// its place on the stack at once - with AddressSanitizer's redzones and the packet pool's guard tails, more than the
// 8 MiB a test gets (a stack overflow in the last of them).
template<void (*Test)()>
[[gnu::noinline]] void alone() {
    Test();
}

}   // namespace

int main() {
    std::printf("the window and the flight when something is lost\n");
    forEachPeerShiftAndFamily([] {
        alone<testATimeoutRepairsTheFlightInSlowStart>();
        alone<testTheRepairLeavesOutWhatThePeerHolds>();
        alone<testTheRepairFitsThePeersWindow>();
        alone<testTheFinGoesAgainBehindTheData>();
        alone<testARepairThatWaitsForTheNeighbourIsSent>();
        alone<testDuplicatesDuringTheRepairStartNoFastRetransmit>();
        alone<testTheAnswersToCopiesStartNoFastRetransmit>();
        alone<testALossRightBehindAFastRecoveryIsRepairedAtOnce>();
        alone<testTheAnswersToAFastRecoverysCopiesStartNoNext>();
        alone<testReportsAloneAreNoLoss>();
        alone<testBlocksOfAPeerThatOfferedNoSackAreDuplicates>();
        alone<testBlocksAboveARewoundSendNextAreDuplicates>();
        alone<testBlocksOfNothingSentAreDuplicates>();
        alone<testNewDataFollowsTheRepair>();
        alone<testASecondTimeoutBeginsAgain>();
        alone<testWhatLeftJustBeforeATimeoutIsNotLost>();
        alone<testTheLossWindowIsOneSegmentAsSent>();
        alone<testAPathMtuRewindStartsFromOneSegmentAsSent>();
        alone<testWhatARepairOvertookIsFurtherLoss>();
        std::printf("... and in a recovery\n");
        alone<testAPathMtuReportEndsARecovery<Plain>>();
        alone<testAPathMtuReportEndsARecovery<Rack>>();
        alone<testAPathMtuReportEndsARecovery<Proportional>>();
        alone<testAPathMtuReportEndsARecovery<Duplicate>>();
        alone<testTheWindowComesDownInProportion>();
        alone<testABurstOfLossesIsNotAnsweredWithABurst>();
        alone<testATimeoutThatADelayCausedIsTakenBack>();
        alone<testALossBehindATimeoutTakenBackIsRepairedAtOnce>();
        alone<testALossIsRepairedAllTheSame>();
        alone<testWhereForwardRtoIsNotTried>();
        alone<testInARecoveryAFractionOfTheWindowSendsASegment>();
        alone<testTheHoleAtTheFrontSentAgainRestartsTheTimer<Plain>>();
        alone<testTheHoleAtTheFrontSentAgainRestartsTheTimer<Rack>>();
        alone<testAHoleAtTheFrontTheDriverRefusedLeavesTheTimer>();
        alone<testARepairTheDriverRefusedGoesWithTheNextPass<true>>();
        alone<testARepairTheDriverRefusedGoesWithTheNextPass<false>>();
        alone<testARescueTheDriverRefusedGoesWithTheNextPass>();
        alone<testAHoleAboveTheFrontSentAgainLeavesTheTimer<Plain>>();
        alone<testAHoleAboveTheFrontSentAgainLeavesTheTimer<Rack>>();
        alone<testAnAcknowledgementOfPartOfTheRepairIsNoVerdict>();
        alone<testTheNewDataOfStepTwoIsNotHeldBack>();
        alone<testNewDataThatCannotGoFallsBackToTheRepair>();
        alone<testASteadyLongRoundTripLeavesRoomForADelayedAcknowledgement>();
        alone<testWithoutNewDataThereIsNoStepThree>();
        alone<testWhatWasReportedBeforeTheTimeoutIsNoNews>();
        alone<testAWindowUpdateIsNoVerdict>();
        alone<testATimeoutSendsOneSegmentWithTimestampsToo>();
        alone<testASegmentThatArrivesTwiceIsReported>();
        alone<testARecoveryThatWasNoneIsTakenBack>();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

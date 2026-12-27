// The tail loss probe (RFC 8985 section 7), case by case as the RFC has them.
//
// When the last segments of a flight are lost, nothing comes back to say so: no later segment arrives at the peer
// to make it send a duplicate acknowledgement, and the retransmission timer - 200 ms at least, a hundred round
// trips of a wired link - is all that is left. On a small window that is every loss, because two or three
// segments in flight never draw three duplicates. The probe resends the last segment after about two round
// trips, and the acknowledgement it draws either completes the flight or shows what is missing.
//
// The peer here is the test: it offers selective acknowledgement (the mechanism needs it, section 4) and a
// segment size of 300, so that four segments are in flight and their numbers are easy to follow.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <string_view>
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

// The test stack with the probe switched on. Everything else as the other suites have it.
struct ProbeSizing : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 4,
                                      .listeners   = 2,
                                      .rxBytes     = 4096,
                                      .txBytes     = 4096,
                                      .oooBlocks   = 8};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
    static constexpr TcpFeatures  features{.lossProbe = true};
};

using ProbeTraits = ResolvedTraits<ProbeSizing>;

static_assert(ProbeTraits::tcpLossProbe);
static_assert(!NetFuzz::FuzzTraits::tcpLossProbe,
              "the switch is off unless a configuration turns it on");

// What the switch costs a connection is what footprint() says it costs.
struct ProbeOffSizing : ProbeSizing {
    static constexpr TcpFeatures features{.lossProbe = false};
};

static_assert(footprint<ProbeTraits>().tcpState
                  - footprint<ResolvedTraits<ProbeOffSizing>>().tcpState
                == ProbeTraits::tcpConnections * sizeof(TcpLossProbeState<NetFuzz::FuzzClock>),
              "footprint() counts the loss probe's state at its size");

// It needs selective acknowledgement: without that the switch reads as off.
struct NoSackSizing : ProbeSizing {
    static constexpr TcpFeatures features{.sack = false, .lossProbe = true};
};

static_assert(!ResolvedTraits<NoSackSizing>::tcpLossProbe);

using Board = LossBoard<ProbeSizing>;
using Sack  = TcpSack<NetFuzz::FuzzClock, ProbeTraits>;

// Room for a flight of fourteen segments.
struct WideProbeSizing : ProbeSizing {
    static constexpr TcpSizing tcp{.connections = 4,
                                   .listeners   = 2,
                                   .rxBytes     = 4096,
                                   .txBytes     = 8192,
                                   .oooBlocks   = 8};
};

void testATailLossIsProbedAfterTwoRoundTrips() {
    std::printf("the probe timeout (section 7.2) and the probe (section 7.3)\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr || c->mss != segment_) {
        check(false, "precondition: a connection with segments of 300 octets");
        return;
    }
    auto const una = board.measured(c);
    check(c->rtt.valid() && c->rtt.smoothed().count() == 20,
          "precondition: a round trip of 20 ms is known");

    // Three segments; nothing comes back.
    board.send(c, segments(3));
    check(board.sent.size() == 3 && c->sndNxt.value() == una + 900, "three segments are in flight");
    auto const window = c->cwnd;
    board.sent.clear();

    board.run(39ms);
    check(board.sent.empty(), "39 ms on - under two round trips - nothing has been sent again");
    board.run(1ms);
    check(board.sent.size() == 1 && board.sent[0].seq == una + 600
            && board.sent[0].payload == segment_,
          "at two round trips the LAST segment goes again: the highest-sequence one sent (\"SHOULD "
          "retransmit the highest-sequence segment\")");
    check(board.stats().tcpLossProbes == 1 && board.stats().tcpRetransmitTimeouts == 0,
          "counted as a loss probe, and not as a retransmission timeout");
    check(c->cwnd == window, "the congestion window is as it was: a probe is no timeout");

    // "at most one additional packet in flight": no second probe while this one is unacknowledged. What comes
    // next is the retransmission timer, a whole timeout after the probe.
    board.sent.clear();
    board.run(std::chrono::milliseconds{c->rto} - 1ms);
    check(board.sent.empty() && board.stats().tcpLossProbes == 1,
          "no second probe while the first is out, and no timeout for a whole RTO after it");
    board.run(2ms);
    check(board.stats().tcpRetransmitTimeouts == 1 && !board.sent.empty()
            && board.sent[0].seq == una,
          "then the retransmission timer, as the last resort: the oldest segment");
}

void testOneSegmentInFlightAllowsForADelayedAcknowledgement() {
    std::printf(
      "one segment in flight (section 7.2: \"MAY inflate the PTO by TLP.max_ack_delay\")\n");
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const una = board.measured(c);
    board.send(c, segment_);
    auto const window = c->cwnd;
    board.sent.clear();
    // Two round trips are 40 ms; the peer may hold the acknowledgement of a lone segment back for 200 more.
    board.run(190ms);
    check(board.sent.empty(), "190 ms on, nothing is sent again: the peer may be delaying its ACK");
    // 240 ms would be later than the retransmission timer (rto_): "the sender schedules a TLP to be sent at
    // that RTO time".
    board.run(rto_ + 1ms - 190ms);
    check(board.sent.size() == 1 && board.sent[0].seq == una && board.stats().tcpLossProbes == 1
            && board.stats().tcpRetransmitTimeouts == 0,
          "where the retransmission timer would have fired, a probe goes instead");
    check(c->cwnd == window && c->retries == 0,
          "with the window as it was and no back-off: what a timeout would have cost");
}

void testWhatTheAcknowledgementOfTheProbeSays() {
    std::printf("the acknowledgement of a probe (section 7.4.2)\n");
    {
        // Only the last segment was lost: the probe repairs it, and the ACK looks like any other.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(3));
        board.run(40ms);
        check(board.stats().tcpLossProbes == 1, "precondition: the probe is out");
        board.acknowledge(una + 900);
        check(c->sndUna.value() == una + 900 && c->probe.out,
              "everything is acknowledged - by the original or by the probe? Not known yet");
        auto const window = c->cwnd;
        // More data, acknowledged: by now a DSACK or a duplicate ACK would have said that both arrived.
        board.send(c, segment_);
        board.acknowledge(una + 1200);
        check(!c->probe.out && c->cwnd < window && c->cwnd == c->ssthresh
                && board.stats().tcpLossProbeRepairs == 1,
              "an ACK beyond the probe, and nothing said both arrived: a loss was repaired - the "
              "window "
              "is halved (\"congestion control response equivalent to a fast recovery\")");
    }
    {
        // Nothing was lost; the peer reports the duplicate (RFC 2883: the first block lies below the ACK).
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(3));
        board.run(40ms);
        board.acknowledge(una + 900,
                          {
                            {una + 600, una + 900}
        });
        check(!c->probe.out, "a DSACK of the probe: both arrived, the episode is over");
        auto const window = c->cwnd;
        board.send(c, segment_);
        board.acknowledge(una + 1200);
        check(c->cwnd >= window && board.stats().tcpLossProbeRepairs == 0,
              "and the window is not reduced: nothing was lost");
    }
    {
        // Nothing was lost; the peer has no DSACK and acknowledges the duplicate with a plain duplicate ACK.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(3));
        board.run(40ms);
        board.acknowledge(una + 900);
        board.acknowledge(una + 900);
        check(!c->probe.out, "a duplicate ACK without a SACK option: both arrived");
        auto const window = c->cwnd;
        board.send(c, segment_);
        board.acknowledge(una + 1200);
        check(c->cwnd >= window && board.stats().tcpLossProbeRepairs == 0,
              "and the window is not reduced");
    }
}

void testAProbeThatShowsOlderDataMissingStartsRecoveryAtOnce() {
    std::printf("the probe's SACK and what was sent before it (section 7.4.1)\n");
    Board      board;
    auto*      c   = board.accepted();
    auto const una = board.measured(c);
    board.send(c, segments(3));
    board.run(40ms);
    check(board.stats().tcpLossProbes == 1, "precondition: the probe (the third segment) is out");
    board.sent.clear();
    // The peer got the probe and nothing before it.
    board.acknowledge(una,
                      {
                        {una + 600, una + 900}
    });
    bool first = false;
    for(auto const& segment : board.sent) {
        first = first || (segment.seq == una && segment.payload != 0);
    }
    check(first,
          "one SACK of the probe, the data before it unacknowledged: it is sent again at once");
    check(board.stats().tcpLossProbeRecoveries == 1 && board.stats().tcpDupAcks == 1
            && board.stats().tcpRetransmitTimeouts == 0,
          "after ONE duplicate acknowledgement - not three, and not a timeout - counted as a "
          "recovery the "
          "probe began");
    check(c->fastRecovery && !c->probe.out,
          "in fast recovery, the probe's episode closed (section 7.1)");
    board.acknowledge(una + 900);
    check(c->sndUna.value() == una + 900 && !c->fastRecovery, "and the flight completes");
}

// "First, there is no other previous loss probe still in flight. This ensures that, at any given time, the sender
// has at most one additional packet in flight beyond the congestion window limit."
//
// With timestamps, because only then can the second condition - a round trip measured since the last probe - hold
// while a probe is still out: an acknowledgement of part of the flight echoes a timestamp and is a sample.
void testOnlyOneProbeIsOutAtATime() {
    std::printf("one probe at a time (section 7.3)\n");
    Board board;
    auto* c = board.accepted(/*sack=*/true, /*withTimestamps=*/true);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    // Twelve octets of every segment are the timestamp option.
    constexpr std::uint32_t carried = segment_ - 12;
    board.send(c, carried);
    board.run(20ms);
    board.acknowledge(c->sndNxt.value());
    board.sent.clear();
    auto const una = c->sndUna.value();
    board.send(c, std::size_t{3} * carried);
    check(board.sent.size() == 3 && board.sent[0].payload == carried,
          "precondition: three segments in flight, each with its timestamp");
    board.run(60ms);
    check(board.stats().tcpLossProbes == 1 && c->probe.out, "precondition: a probe is out");
    // The first segment is acknowledged - a round trip measured, and two segments still in flight.
    board.acknowledge(una + carried);
    check(c->probe.out && c->probe.rttSince && c->sndUna.value() == una + carried,
          "part of the flight is acknowledged: a round trip was measured, the probe is still out");
    board.run(150ms);
    check(board.stats().tcpLossProbes == 1,
          "and no second probe follows while the first is unacknowledged");
}

// RFC 8985 section 6.2, step 5: "RACK considers that segment lost if another segment that was sent later has been
// delivered and the reordering window has passed." A flight of three segments with the first one lost draws two
// duplicate acknowledgements at most - never three - and used to wait for the retransmission timer.
void testAHoleBelowSackedDataIsRepairedAReorderingWindowLater() {
    std::printf("loss detection by time (section 6.2)\n");
    {
        Board      board;
        auto*      c = board.accepted();
        auto const una
          = board.measured(c);   // a round trip of 20 ms: the reordering window is a quarter of it
        board.send(c, segments(3));
        board.sent.clear();
        // The second segment arrived; the first did not.
        board.acknowledge(una,
                          {
                            {una + 300, una + 600}
        });
        check(board.sent.empty() && !c->fastRecovery,
              "one segment SACKed behind a hole: nothing is sent again yet - it may only be late");
        board.run(4ms);
        check(board.sent.empty(),
              "nor 4 ms later: the window is a quarter of the round trip, 5 ms");
        board.run(1ms);
        check(!board.sent.empty() && board.sent[0].seq == una && board.sent[0].payload == segment_,
              "at 5 ms the hole is taken as lost and sent again");
        check(board.stats().tcpRackRecoveries == 1 && board.stats().tcpDupAcks == 1
                && board.stats().tcpRetransmitTimeouts == 0 && c->fastRecovery,
              "a fast recovery after ONE duplicate acknowledgement and five milliseconds - where "
              "there were "
              "a retransmission timeout and two hundred");
    }
    {
        // "when the number of SACKed segments matches or exceeds DupThresh": no wait.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(4));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 1200}
        });
        check(!board.sent.empty() && board.sent[0].seq == una
                && board.stats().tcpRackRecoveries == 1,
              "three segments SACKed behind a hole: it is sent again at once");
    }
    {
        // The window runs from the first report - and a later one that makes it three segments ends the wait.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(4));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 600}
        });
        board.run(1ms);
        check(board.sent.empty(),
              "one segment SACKed, a millisecond on: the hole still has its time");
        board.acknowledge(una,
                          {
                            {una + 300, una + 1200}
        });
        check(!board.sent.empty() && board.sent[0].seq == una,
              "then two more are reported: three behind the hole, and it is sent again at once");
    }
}

// A recovery that time began has seen ONE duplicate acknowledgement. Its third used to be taken for RFC 5681's
// three - a second fast retransmit inside the first: the hole sent again although its retransmission was on
// its way, and the count of what was out again forgotten.
void testDuplicatesInsideARecoveryThatTimeBeganStartNoSecondOne() {
    std::printf("duplicates inside a recovery begun by time\\n");
    Board      board;
    auto*      c   = board.accepted();
    auto const una = board.measured(c);
    board.send(c, segments(3));
    board.sent.clear();
    board.acknowledge(una,
                      {
                        {una + 300, una + 600}
    });
    board.run(5ms);
    check(c->fastRecovery && board.sent.size() == 1 && board.stats().tcpFastRetransmits == 1,
          "one duplicate and a reordering window: the recovery has begun, the hole is out again");
    board.sent.clear();
    for(int duplicate = 2; duplicate <= 4; ++duplicate) {
        board.acknowledge(una,
                          {
                            {una + 300, una + 600}
        });
    }
    check(
      board.sent.empty() && board.stats().tcpFastRetransmits == 1,
      "its second, third and fourth duplicate start nothing: the hole is not sent again for them");
}

// RFC 6675, IsLost and SetPipe: a hole is lost when "more than (DupThresh - 1) * SMSS bytes" are held above it,
// or "DupThresh discontiguous SACKed sequences"; and of what the peer does not hold, what is lost is not in the
// network - only what was sent again of it is. So every hole that is lost can be repaired in the same round
// trip, as far as the halved window goes. (The engine counted every hole as still on its way, and a second
// hole waited for the first one's acknowledgement.)
void testWhatIsLostIsNotInTheNetwork() {
    std::printf("what is lost is not in the network (RFC 6675, SetPipe)\n");
    {
        // Five segments, the first two lost, three held: more than two segments' worth above both holes.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(5));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 600, una + 1500}
        });
        check(c->fastRecovery && board.sent.size() == 2 && board.sent[0].seq == una
                && board.sent[1].seq == una + 300,
              "two holes with three segments held above them: both are lost, both are sent again "
              "at once");
    }
    {
        // The same, but only two segments are held above: not MORE than two segments' worth. The holes are
        // not lost yet - they count as on their way, and with the first sent again the window is full.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(5));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 600, una + 1200}
        });
        // RFC 6675 section 2, IsLost: "more than (DupThresh - 1) * SMSS bytes": two segments' worth is not more.
        check(c->mss == segment_ && !Sack::holeIsLost(*c, 0),
              "IsLost: one block of two segments above the holes does not make them lost");
        board.run(5ms);
        check(c->fastRecovery && board.sent.size() == 1 && board.sent[0].seq == una,
              "two segments held above: the holes are not lost by the rule, and one retransmission "
              "fills the window");
    }
    {
        // Three blocks above a hole, 400 octets in all - not more than two segments' worth: lost by their
        // NUMBER, not by their size. The hole of 300 is sent again, and it is out of the count: `pipe` is its
        // retransmission and the two holes of 100 above it, 500 - not 800. With the halved window of 600 that
        // leaves 100, under a segment, rounded up to one (Tcp::sackRecovery; RFC 6675 step (C) would wait for a
        // whole segment's room): the next hole goes too, and `pipe` is 600.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(3));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 400},
                            {una + 500, una + 600},
                            {una + 700, una + 900}
        });
        board.run(5ms);
        check(c->fastRecovery && board.sent.size() == 2 && board.sent[0].seq == una
                && board.sent[0].payload == 300 && board.sent[1].seq == una + 400
                && board.sent[1].payload == 100 && c->cwnd == 600
                && TcpSack<NetFuzz::FuzzClock, ProbeTraits>::pipe(*c) == 600,
              "three blocks above a hole make it lost whatever they hold: it leaves the count; the "
              "window's last fraction buys the next hole");
    }
    {
        // What was sent again IS in the network: five holes, all lost, and the halved window takes four.
        Board board;
        auto* c   = board.accepted();
        auto  una = board.measured(c);
        for(int round = 0; round < 4; ++round) { una = board.measured(c); }
        board.send(c, segments(8));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 1500, una + 2400}
        });
        check(
          c->fastRecovery && board.sent.size() == 4 && board.sent[3].seq == una + 900,
          "five lost segments and a window of four: four are sent again, the fifth waits for room");
        board.sent.clear();
        // The first two arrive: the acknowledgement moves, and there is room for the fifth.
        board.run(20ms);
        board.acknowledge(una + 600,
                          {
                            {una + 1500, una + 2400}
        });
        check(board.sent.size() == 1 && board.sent[0].seq == una + 1200,
              "what was sent again and is acknowledged leaves the count: the fifth goes");
    }
}

// How often the segment at `seq` has gone out among what was recorded.
template<typename AnyBoard>
std::size_t timesSent(AnyBoard const& board,
                      std::uint32_t   seq) {
    return static_cast<std::size_t>(std::ranges::count_if(board.sent, [seq](Sent const& segment) {
        return segment.seq == seq && segment.payload != 0;
    }));
}

// RFC 6675, NextSeg: what is sent again is a hole BELOW "the highest octet covered by any received SACK"; what
// lies above every block is not known to be lost. For a tail that is lost there is rule (4): "a single 'rescue'
// retransmission per entry into loss recovery ... one segment of up to SMSS octets that MUST include the highest
// outstanding unSACKed sequence number" - "If HighACK is greater than RescueRxt", which step (4.3) sets to the end
// of the first retransmission "to prevent ... a premature rescue retransmission": the rescue waits for that
// hole's acknowledgement. And rule (2), new data, comes before it.
void testTheTailIsRescuedOnceAndNotTakenForAHole() {
    std::printf("the tail above every block (RFC 6675, NextSeg rules 2 and 4)\n");
    auto const grown = [](Board& board, auto* c) {
        auto una = board.measured(c);
        for(int round = 0; round < 4; ++round) { una = board.measured(c); }
        return una;
    };
    {
        // Eight segments: the first lost, five held, the last two not heard of.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = grown(board, c);
        board.send(c, segments(8));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 1800}
        });
        check(c->fastRecovery && board.sent.size() == 1 && board.sent[0].seq == una,
              "the hole is sent again, and nothing beside it: no rescue before the hole's "
              "acknowledgement (step 4.3)");
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 1800}
        });
        check(board.sent.empty(), "a further duplicate sends nothing either");
        board.acknowledge(una + 1800);
        check(board.sent.size() == 1 && board.sent[0].seq == una + 2100
                && board.sent[0].payload == segment_,
              "the hole's acknowledgement: the rescue, the LAST segment in flight - not the first "
              "above the block");
        board.sent.clear();
        board.acknowledge(una + 1800);
        check(board.sent.empty(), "a further duplicate sends no second rescue: one a recovery");
    }
    {
        // Nine segments: the first two lost, five held, the last two not heard of. Both holes go at the entry;
        // RescueRxt is the end of the first one's retransmission, and "If HighACK is greater than RescueRxt" asks
        // for an acknowledgement BEYOND it - one that stops right there, at the second hole, sends no rescue yet.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = grown(board, c);
        board.send(c, segments(9));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 600, una + 2100}
        });
        check(c->fastRecovery && board.sent.size() == 2 && board.sent[0].seq == una
                && board.sent[1].seq == una + 300,
              "precondition: both holes are sent again at the entry");
        board.sent.clear();
        board.acknowledge(una + 300,
                          {
                            {una + 600, una + 2100}
        });
        check(
          board.sent.empty(),
          "an acknowledgement up to the end of the first retransmission and no further: no rescue "
          "(HighACK is not greater than RescueRxt)");
        board.acknowledge(una + 2100);
        check(board.sent.size() == 1 && board.sent[0].seq == una + 2400,
              "the next one passes it: the rescue of the tail");
    }
    {
        // The same with a tenth segment waiting for room: new data goes before a rescue.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = grown(board, c);
        board.send(c, segments(9));
        board.send(c, segment_);
        check(c->sndNxt.value() == una + 2700, "nine segments fill the window, the tenth waits");
        board.sent.clear();
        // The peer's window ends behind the tenth: an eleventh will wait for it.
        board.acknowledge(una,
                          {
                            {una + 300, una + 2100}
        },
                          3000);
        check(c->fastRecovery && board.sent.size() == 2 && board.sent[0].seq == una
                && board.sent[1].seq == una + 2700,
              "with new data waiting, the hole and the NEW segment leave - no rescue of the tail");
        board.send(c, segment_);
        check(c->sndNxt.value() == una + 3000,
              "precondition: an eleventh waits for the peer's window");
        board.sent.clear();
        // The hole's acknowledgement opens the window: the rescue may go now (4.3) - but the eleventh waits, and
        // rule (2) comes first. Sooner than half a round trip: later, the tail is known to be lost (RFC 8985 section
        // 6.2).
        board.run(5ms);
        board.acknowledge(una + 2100);
        check(
          c->fastRecovery && timesSent(board, una + 2400) == 0 && timesSent(board, una + 3000) == 1,
          "the hole's acknowledgement with new data waiting: the new segment goes, not the rescue");
    }
}

// Figure 1, events 5c-7b: "Retransmit P1, P2 [P1 retransmission dropped by network] ... Receive P2, SACK P2 & P3
// ... RACK: marks P1 retransmission lost ... Retransmit P1". And of that figure: "the loss of a retransmission
// must be taken as two indications of congestion". The round trip here is 20 ms: the reordering window 5 ms,
// and what is reported less than 10 ms after a retransmission cannot be its answer.
void testARetransmissionThatIsLostIsSentAgain() {
    std::printf("a lost retransmission (figure 1, events 5c-7b)\n");
    // A window of `segments` and more: one round trip of slow start for each segment beyond the first five.
    auto const grown = [](Board& board, auto* c, int rounds) {
        auto una = board.measured(c);
        for(int round = 0; round < rounds; ++round) { una = board.measured(c); }
        return una;
    };
    // Eight segments, the first two lost, six held: recovery at once, and - with a quarter of the flight
    // missing - both holes sent again in it.
    auto const twoHolesSentAgain = [](Board& board, auto* c, std::uint32_t una) {
        board.send(c, segments(8));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 600, una + 2400}
        });
    };
    {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = grown(board, c, 4);
        twoHolesSentAgain(board, c, una);
        check(c->fastRecovery && board.sent.size() == 2 && board.sent[0].seq == una
                && board.sent[1].seq == una + 300,
              "two holes below six held segments: both are sent again at once");
        board.sent.clear();
        auto const windowInRecovery = c->cwnd;
        // The retransmission of P1 is lost; the one of P2 arrives a round trip later.
        board.run(20ms);
        check(board.sent.empty() && board.stats().tcpRackRetransmitsLost == 0,
              "while both are on their way nothing more is sent");
        // A duplicate that reports nothing new - a segment of the peer's own, say - is no sign either.
        board.acknowledge(una,
                          {
                            {una + 600, una + 2400}
        });
        check(board.sent.empty() && board.stats().tcpRackRetransmitsLost == 0,
              "nor for an acknowledgement that reports no more than was held when they left");
        board.acknowledge(una,
                          {
                            {una + 300, una + 2400}
        });
        check(board.sent.size() == 1 && board.sent[0].seq == una
                && board.sent[0].payload == segment_,
              "P2 is reported held - sent after P1, and delivered: P1 is sent a third time");
        check(board.stats().tcpRackRetransmitsLost == 1 && board.stats().tcpRetransmitTimeouts == 0,
              "counted, and without a retransmission timeout - which was all there was for it");
        check(c->cwnd == std::max<std::uint32_t>(windowInRecovery / 2, 2U * c->mss)
                && c->cwnd < windowInRecovery,
              "the window is halved a second time: a second sign of congestion");
        board.sent.clear();
        // The retransmission timer was started when the recovery began, 20 ms before this third sending.
        board.run(190ms);
        check(board.sent.empty() && board.stats().tcpRetransmitTimeouts == 0,
              "and the retransmission timer starts afresh behind it: 210 ms into the recovery it "
              "has not fired");
        board.acknowledge(una + 2400);
        check(!c->fastRecovery && c->sndUna.value() == una + 2400,
              "and its acknowledgement ends the recovery");
    }
    {
        // The same with timestamps, a segment carrying 288 octets: the second halving stops at two segments as
        // they are sent (RFC 5681 equation (4), SMSS without the options), not at two of the peer's MSS.
        Board               board;
        auto*               c       = board.accepted(/*sack=*/true, /*withTimestamps=*/true);
        std::uint32_t const carried = segment_ - 12U;
        // A first exchange of one segment as it is sent, so that the round trip is known.
        board.send(c, carried);
        board.run(roundTrip_);
        board.acknowledge(c->sndNxt.value());
        board.sent.clear();
        auto const una = c->sndUna.value();
        c->cwnd        = 8U * carried;
        c->ssthresh    = c->cwnd;
        board.send(c, std::size_t{8} * carried);
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 2U * carried, una + 8U * carried}
        });
        check(c->fastRecovery && board.sent.size() == 2 && c->cwnd == 4U * carried,
              "precondition: with timestamps both holes go again, the window four segments of 288");
        board.run(20ms);
        board.acknowledge(una,
                          {
                            {una + carried, una + 8U * carried}
        });
        check(board.stats().tcpRackRetransmitsLost == 1 && c->cwnd == 2U * carried,
              "the first hole's retransmission is lost: the window halves to two segments of 288");
    }
    {
        // The same report 4 ms after the retransmissions left: no answer to them can be back - an original
        // that was late. Nothing is sent a third time for it, then or later.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = grown(board, c, 4);
        twoHolesSentAgain(board, c, una);
        board.sent.clear();
        board.run(4ms);
        board.acknowledge(una,
                          {
                            {una + 300, una + 2400}
        });
        board.run(30ms);
        check(board.sent.empty() && board.stats().tcpRackRetransmitsLost == 0,
              "what is reported sooner than half a round trip after the retransmissions is no sign "
              "of a loss");
        board.acknowledge(una,
                          {
                            {una + 300, una + 2400}
        });
        check(board.sent.empty() && board.stats().tcpRackRetransmitsLost == 0,
              "and does not become one when it is reported again later");
    }
    {
        // 12 ms after: more than half a round trip, and the path has shown no reordering.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = grown(board, c, 4);
        twoHolesSentAgain(board, c, una);
        board.sent.clear();
        board.run(12ms);
        board.acknowledge(una,
                          {
                            {una + 300, una + 2400}
        });
        check(board.sent.size() == 1 && board.sent[0].seq == una
                && board.stats().tcpRackRetransmitsLost == 1,
              "from half a round trip on it is");
    }
    // On a path that has reordered, a late original is likelier: a whole round trip is asked for, and the hole
    // gets its reordering window like any other.
    auto const twoHolesOnAPathThatReorders = [&](Board& board, auto* c) {
        auto una = board.measured(c);
        board.send(c, segments(3));
        board.acknowledge(una,
                          {
                            {una + 300, una + 600}
        });
        board.run(2ms);
        board.acknowledge(una + 900);
        check(c->probe.reorderingSeen && !c->fastRecovery, "a path that has shown reordering");
        una = grown(board, c, 4);
        twoHolesSentAgain(board, c, una);
        board.run(5ms);
        check(c->fastRecovery && board.sent.size() == 2,
              "there the two holes are sent again a reordering window after the report");
        board.sent.clear();
        return una;
    };
    {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = twoHolesOnAPathThatReorders(board, c);
        board.run(12ms);
        board.acknowledge(una,
                          {
                            {una + 300, una + 2400}
        });
        board.run(30ms);
        check(board.sent.empty() && board.stats().tcpRackRetransmitsLost == 0,
              "12 ms after them a report is too soon there: more than half a round trip, less than "
              "a whole");
    }
    {
        Board      board;
        auto*      c   = board.accepted();
        auto const una = twoHolesOnAPathThatReorders(board, c);
        board.run(20ms);
        // This recovery began on the timer, not on an acknowledgement: what was held when the holes left is
        // what counts, and a duplicate that reports no more is no sign.
        board.acknowledge(una,
                          {
                            {una + 600, una + 2400}
        });
        board.run(6ms);
        check(board.sent.empty() && board.stats().tcpRackRetransmitsLost == 0,
              "a round trip after them, an acknowledgement that reports nothing new sends nothing");
        board.acknowledge(una,
                          {
                            {una + 300, una + 2400}
        });
        check(board.sent.empty(),
              "one that reports P2 counts - and P1 has a reordering window yet");
        // A quarter of the smoothed round trip, which the 2 ms of the reordered flight pulled a little under
        // 20 ms: between 3 and 5 ms.
        board.run(3ms);
        check(board.sent.empty(), "nor 3 ms later");
        board.run(2ms);
        check(board.sent.size() == 1 && board.sent[0].seq == una
                && board.stats().tcpRackRetransmitsLost == 1
                && board.stats().tcpRetransmitTimeouts == 0,
              "by 5 ms it is sent a third time, by the timer of the hole and no acknowledgement");
    }
    {
        // Three holes; the retransmission of the first is lost, the third's arrives, the second's is not heard
        // of. Only the first is sent again - nothing says the second is lost.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = grown(board, c, 7);
        board.send(c, segments(11));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 900, una + 3300}
        });
        check(c->fastRecovery && board.sent.size() == 3 && c->sack.retxPtr.value() == una + 900,
              "three holes below eight held segments: all three are sent again at once");
        board.sent.clear();
        board.run(20ms);
        board.acknowledge(una,
                          {
                            {una + 600, una + 3300}
        });
        check(board.sent.size() == 1 && board.sent[0].seq == una
                && board.stats().tcpRackRetransmitsLost == 1,
              "the third hole's retransmission is held: the first is sent again, alone");
        check(
          c->sack.retxPtr.value() == una + 900,
          "and the second is not up for sending again: it was sent once, and may be on its way");
    }
    {
        // A partial acknowledgement makes another hole the first one. What the peer held at that moment says
        // nothing about that hole; what it reports afterwards does.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = grown(board, c, 4);
        board.send(c, segments(8));
        board.sent.clear();
        // P1 and P3 are lost; P2 and P4..P8 are held.
        board.acknowledge(una,
                          {
                            {una + 300,  una + 600},
                            {una + 900, una + 2400}
        });
        check(c->fastRecovery && board.sent.size() == 2 && board.sent[0].seq == una
                && board.sent[1].seq == una + 600,
              "two holes with held data between them: both are sent again");
        board.sent.clear();
        // One more segment: both holes are lost and out of the count, so there is room for it at once.
        board.send(c, segment_);
        check(board.sent.size() == 1 && board.sent[0].seq == una + 2400,
              "new data leaves behind the retransmissions");
        board.sent.clear();
        board.run(20ms);
        // P1's retransmission arrived: the acknowledgement moves to P3, whose retransmission was lost.
        board.acknowledge(una + 600,
                          {
                            {una + 900, una + 2400}
        });
        check(
          board.stats().tcpRackRetransmitsLost == 0 && board.sent.empty(),
          "a partial acknowledgement alone says nothing about the hole it stops at; and the new "
          "segment is no tail to rescue - it left in the recovery, a round trip ago");
        board.sent.clear();
        // The new segment arrives: sent after P3's retransmission, and delivered.
        board.acknowledge(una + 600,
                          {
                            {una + 900, una + 2700}
        });
        check(board.sent.size() == 1 && board.sent[0].seq == una + 600
                && board.stats().tcpRackRetransmitsLost == 1,
              "that data is held: the hole that is the first one now is sent again");
    }
}

// Where a case of the lost retransmission's evidence runs: at a round trip under a millisecond (the estimator takes
// such a sample as one, RttEstimator, and half of it is nothing) or of 20 ms; with our sequence numbers where the
// stack chose them, or moved so that 2^32 falls `wrapAt` octets into the flight.
struct Case {
    std::chrono::milliseconds    roundTrip;
    std::optional<std::uint32_t> wrapAt;
};

std::array<Case,
           4>
cases(std::uint32_t wrapAt) {
    return {
      {{0ms, {}}, {20ms, {}}, {0ms, wrapAt}, {20ms, wrapAt}}
    };
}

// A window of `segments` segments, grown at the case's round trip - the handshake's too (accepted's roundTrip): four
// to begin with (the initial window at a segment size of 300), one more with every acknowledged exchange. Then, for
// a case across the wrap, our sequence numbers moved there with nothing in flight - the initial one comes from a
// keyed hash, and the engine does not care how a connection got its numbers (test_tcp_active_open moves them the
// same way). Returns SND.UNA.
template<typename AnyBoard,
         typename Connection>
std::uint32_t grownAt(AnyBoard&   board,
                      Connection* c,
                      Case const& where,
                      int         segments) {
    std::printf(" a round trip of %s%s\n",
                where.roundTrip == 0ms ? "under a millisecond" : "20 ms",
                where.wrapAt ? ", our sequence numbers across 2^32 in the flight" : "");
    for(int window = 4; window < segments; ++window) {
        board.send(c, segment_);
        board.run(where.roundTrip);
        board.acknowledge(c->sndNxt.value());
    }
    if(where.wrapAt) {
        std::uint32_t const by = (0U - *where.wrapAt) - c->sndUna.value();
        for(Seq* const at : {&c->iss,
                             &c->sndUna,
                             &c->sndNxt,
                             &c->sndMax,
                             &c->sndWl2,
                             &c->rttSeq,
                             &c->recover,
                             &c->repairNext,
                             &c->mssProbeSeq,
                             &c->finSeq,
                             &c->sack.retxPtr,
                             &c->probe.end,
                             &c->probe.dsackRound})
        {
            *at = *at + by;
        }
    }
    board.sent.clear();
    return c->sndUna.value();
}

// RFC 8985 section 6.2, step 2: what proves a retransmission lost is the delivery of a segment SENT AFTER it. The
// rest of the original flight above the hole left before the hole's retransmission, and its reports keep coming for
// up to a round trip after it - the acknowledgement clock spread that flight over the round trip before. They say
// nothing about the retransmission. Taken for its loss, they sent the hole a third time while the retransmission
// was on its way: the peer received it twice (Linux counts TCPDSACKOldSent), and the window was halved again for
// nothing. Half a round trip was the only guard, and it is nothing at a round trip under a millisecond.
void testWhatWasSentBeforeTheRetransmissionSaysNothingOfIt() {
    std::printf("reports of what left before a retransmission (section 6.2, step 2)\n");
    for(auto const& where : cases(1500)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 12);
        check(c->rtt.valid() && c->rtt.smoothed() == std::max(where.roundTrip, 1ms),
              "precondition: the round trip is known");
        board.send(c, segments(10));
        check(c->sndNxt.value() == una + 3000, "ten segments are in flight");
        board.sent.clear();
        // The first is lost; the next three are reported held: the hole is sent again at once.
        board.acknowledge(una,
                          {
                            {una + 300, una + 1200}
        });
        check(c->fastRecovery && timesSent(board, una) == 1, "the hole at SND.UNA is sent again");
        auto const windowInRecovery = c->cwnd;
        // The other six arrive behind the three, spread over the round trip that follows - from a sixth of it on
        // to almost all of it. Every report holds more than the last.
        auto const step = where.roundTrip / 7;
        for(std::uint32_t held = 5; held <= 10; ++held) {
            board.run(step);
            board.acknowledge(una,
                              {
                                {una + 300, una + held * 300}
            });
        }
        check(board.stats().tcpRackRetransmitsLost == 0 && timesSent(board, una) == 1,
              "six reports of segments that left before the retransmission: the hole is not sent a "
              "third "
              "time");
        check(c->cwnd == windowInRecovery, "nor is the window halved again");
        // The retransmission's own answer, a round trip after it left.
        board.run(where.roundTrip - 6 * step);
        board.acknowledge(una + 3000);
        check(!c->fastRecovery && c->sndUna.value() == una + 3000
                && board.stats().tcpRetransmitTimeouts == 0,
              "it arrives, and its acknowledgement ends the recovery");
    }
}

// What left after the retransmission for the first time is proof whenever its report comes: no late original can
// stand behind it. At a round trip under a millisecond as at 20.
void testWhatWasSentAfterTheRetransmissionIsProof() {
    std::printf("reports of what left after a retransmission (section 6.2, step 2)\n");
    for(auto const& where : cases(3100)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 12);
        board.send(c, segments(10));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 1200}
        });
        // A segment more waits for room in the recovery.
        board.send(c, segment_);
        check(c->fastRecovery && timesSent(board, una) == 1 && c->sndNxt.value() == una + 3000,
              "the hole is sent again; a new segment waits for room");
        board.run(where.roundTrip / 2);
        // The rest of the flight is reported held: room, and the new segment leaves - after the retransmission.
        board.acknowledge(una,
                          {
                            {una + 300, una + 3000}
        });
        check(c->sndNxt.value() == una + 3300 && timesSent(board, una) == 1
                && board.stats().tcpRackRetransmitsLost == 0,
              "the rest of the flight is held: the new segment leaves, the hole is not sent again");
        // The new segment arrives a round trip later; the retransmission does not.
        board.run(where.roundTrip);
        board.acknowledge(una,
                          {
                            {una + 300, una + 3300}
        });
        check(timesSent(board, una) == 2 && board.stats().tcpRackRetransmitsLost == 1,
              "the new segment is held and the hole is not: the hole is sent a third time");
    }
}

// The segments sent since, as their place in the stream, in segments: data only.
[[nodiscard]] std::vector<std::uint32_t> placesSent(Board const&  board,
                                                    std::uint32_t una) {
    std::vector<std::uint32_t> out;
    for(auto const& sent : board.sent) {
        if(sent.payload != 0) { out.push_back((sent.seq - una) / segment_); }
    }
    return out;
}

using Places = std::vector<std::uint32_t>;

// Ten segments in flight, the first lost, the next three reported, the hole sent again.
template<typename Connection>
[[nodiscard]] std::uint32_t holeSentAgain(Board&      board,
                                          Connection* c,
                                          Case const& where) {
    auto const una = grownAt(board, c, where, 12);
    board.send(c, segments(10));
    board.sent.clear();
    board.acknowledge(una,
                      {
                        {una + 300, una + 1200}
    });
    check(c->fastRecovery && timesSent(board, una) == 1, "precondition: the hole is sent again");
    board.sent.clear();
    return una;
}

// RFC 8985 section 6.2, step 5: a segment is lost "if another segment that was sent later has been delivered" - a
// retransmission is one: what left before it and is not reported when it is acknowledged was lost with the hole, by a
// burst, or dropped by a receiver that had no memory left for what came out of order. No block lies above it, so by RFC
// 6675 (IsLost) it is in the network for ever: `pipe` stood at the halved window and above, nothing went, and the
// retransmission timer ran out.
void testWhatARepairOvertookIsLost() {
    std::printf(
      "a repair arrives, and what left before it was never reported (section 6.2, step 5)\n");
    for(auto const& where : cases(2000)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = holeSentAgain(board, c, where);
        board.run(where.roundTrip);
        board.acknowledge(una + 1200);
        check(placesSent(board, una) == Places{4, 5, 6, 7, 8},
              "the window's five segments go at once, from the first one missing");
        board.sent.clear();
        board.run(where.roundTrip);
        board.acknowledge(una + 2700);
        check(placesSent(board, una) == Places{9}, "and the last behind them, once");
        board.run(where.roundTrip);
        board.acknowledge(una + 3000);
        check(!c->fastRecovery && board.stats().tcpRetransmitTimeouts == 0,
              "the recovery ends without a timeout");
    }
}

// A hole further up, with too little reported above it to be lost by RFC 6675's count, is lost by the same rule.
void testAHoleWithLittleAboveItIsLostWithTheRepair() {
    std::printf("... and a second hole with one segment reported above it\n");
    for(auto const& where : cases(2000)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = holeSentAgain(board, c, where);
        board.run(where.roundTrip);
        board.acknowledge(una + 1200,
                          {
                            {una + 2700, una + 3000}
        });
        check(placesSent(board, una) == Places{4, 5, 6, 7, 8},
              "all five of the hole go at once, and the one reported does not");
    }
}

// The tail above the last block as well: nothing is ever reported above it, and RFC 6675's rules leave it to the
// rescue.
void testTheTailAboveABlockIsLostWithTheRepair() {
    std::printf("... and the tail above a reported block\n");
    for(auto const& where : cases(2000)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = holeSentAgain(board, c, where);
        board.run(where.roundTrip);
        board.acknowledge(una + 1200,
                          {
                            {una + 1800, una + 2400}
        });
        check(placesSent(board, una) == Places{4, 5, 8, 9},
              "the hole and the tail go at once, and the two reported do not");
        board.run(where.roundTrip);
        board.acknowledge(una + 3000);
        check(!c->fastRecovery && board.stats().tcpRetransmitTimeouts == 0,
              "the recovery ends without a timeout");
    }
}

// The verdict is this recovery's: in the next one a new flight left behind every repair, and is judged anew.
void testTheNextRecoveryOvertakesNothingYet() {
    std::printf("... and nothing of it is left in the next recovery\n");
    for(auto const& where : cases(2000)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = holeSentAgain(board, c, where);
        board.run(where.roundTrip);
        board.acknowledge(una + 1200);
        board.run(where.roundTrip);
        board.acknowledge(una + 3000);
        board.sent.clear();
        board.send(c, segments(5));
        check(!c->fastRecovery && placesSent(board, una) == Places{10, 11, 12, 13, 14},
              "precondition: the recovery is over, and five new segments leave");
        board.sent.clear();
        board.run(where.roundTrip);
        board.acknowledge(una + 3000,
                          {
                            {una + 3300, una + 4200}
        });
        check(c->fastRecovery && placesSent(board, una) == Places{10},
              "the hole alone goes again, the last segment does not");
    }
}

// Step 2: "The segment was last retransmitted less than RACK.min_rtt ago" - the acknowledgement answers the original,
// which was late, and says nothing of what was sent beside it. A whole round trip where reordering was seen.
void testALateOriginalOvertakesNothing() {
    std::printf("... but not where the acknowledgement comes too soon for the repair (step 2)\n");
    for(bool const reordered : {false, true}) {
        Board      board;
        auto const where        = cases(2000)[1];
        auto*      c            = board.accepted(true, false, segment_, where.roundTrip);
        auto const una          = holeSentAgain(board, c, where);
        c->probe.reorderingSeen = reordered;
        board.run(reordered ? where.roundTrip * 3 / 4 : where.roundTrip / 4);
        board.acknowledge(una + 1200);
        check(placesSent(board, una).empty(), "nothing goes again");
        board.acknowledge(una + 3000);
        check(!c->fastRecovery && placesSent(board, una).empty(), "and the rest arrives");
    }
}

// What was sent for the first time in the recovery left behind the first repair: nothing says that it is lost.
void testNewDataBehindTheRepairIsNotOvertaken() {
    std::printf("... nor new data that left behind the repair\n");
    for(auto const& where : cases(3100)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = holeSentAgain(board, c, where);
        board.send(c, segments(3));
        board.acknowledge(una,
                          {
                            {una + 300, una + 2700}
        });
        check(placesSent(board, una) == Places{10, 11, 12},
              "precondition: eight are reported, and three new ones leave");
        board.sent.clear();
        board.run(where.roundTrip);
        board.acknowledge(una + 2700);
        board.send(c, segments(8));
        check(placesSent(board, una) == Places{9, 13},
              "the tenth goes again, and one more in the window of five: the three count in it");
        board.acknowledge(una + 3900);
        check(!c->fastRecovery, "they arrive");
    }
}

// A link that refuses every frame while `refuse` is set (its staging full, a neighbour not yet resolved) and hands the
// rest to the board.
struct RefusingLink {
    Board* board{};
    bool   refuse{false};

    bool sink(Packet<ProbeTraits>&& frame) {
        if(refuse) { return false; }
        return board->sink(std::move(frame));
    }
};

// A third sending the driver refuses is tried again on the next pass - the verdict it carries out is not taken again:
// one lost retransmission, counted once, the window halved once (it was counted and halved on every pass).
void testAThirdSendingTheDriverRefusesIsDecidedOnce() {
    std::printf("a third sending the driver refuses for a while\n");
    for(auto const& where : cases(3100)) {
        Board        board;
        RefusingLink link{&board};
        board.stack.host.packetSink
          = PacketSink<ProbeTraits>::template bind<&RefusingLink::sink>(link);
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 12);
        board.send(c, segments(10));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 1200}
        });
        board.send(c, segment_);
        board.run(where.roundTrip / 2);
        board.acknowledge(una,
                          {
                            {una + 300, una + 3000}
        });
        board.run(where.roundTrip);
        auto const window = c->cwnd;
        link.refuse       = true;
        board.acknowledge(una,
                          {
                            {una + 300, una + 3300}
        });
        board.run(5ms);
        check(timesSent(board, una) == 1,
              "precondition: the driver takes nothing, the hole has left once again");
        link.refuse = false;
        board.run(1ms);
        check(timesSent(board, una) == 2,
              "the driver takes frames again: the hole leaves a third time");
        check(board.stats().tcpRackRetransmitsLost == 1, "one lost retransmission, counted once");
        check(c->cwnd == std::max<std::uint32_t>(window / 2, 2U * c->mss),
              "and the window is halved once for it");
    }
}

// The time to take data for lost comes, and nothing leaves for it: the pass goes on with what else is due. It ended
// there, and an acknowledgement owed since the driver had taken nothing went with the next one.
void testAPassInWhichNothingLeftForAVerdictGoesOn() {
    std::printf("the time to take data for lost comes and nothing leaves for it\n");
    Board        board;
    RefusingLink link{&board};
    board.stack.host.packetSink = PacketSink<ProbeTraits>::template bind<&RefusingLink::sink>(link);
    auto*      c                = board.accepted();
    auto const una              = board.measured(c);
    board.send(c, segment_);
    for(int ms = 0; ms < 600 && board.stats().tcpLossProbes == 0; ++ms) { board.run(1ms); }
    while(FuzzClock::now() + 5ms < c->rtoDeadline) { board.run(1ms); }
    // Two more just before the timeout: taken for lost a round trip and a quarter after they left (section 6.3).
    board.send(c, segments(2));
    auto const old = FuzzClock::now() + c->rtt.smoothed() + (c->rtt.smoothed() / 4);
    for(int ms = 0; ms < 10 && board.stats().tcpRetransmitTimeouts == 0; ++ms) { board.run(1ms); }
    check(c->rtoRecovery && c->probe.reorderAt.set() && c->probe.reorderAt.at() == old,
          "precondition: a timeout, and two segments too young to be lost with it");
    while(FuzzClock::now() + 2ms < old) { board.run(1ms); }
    // Octets that came twice are answered at once (RFC 9293 section 3.10.7.4): the driver takes no frame.
    link.refuse = true;
    board.data(0, 10, una);
    board.data(0, 10, una);
    board.run(1ms);
    board.sent.clear();
    link.refuse = false;
    check(c->ackDueAt.set() && c->ackDueAt.reached(FuzzClock::now()),
          "precondition: an acknowledgement is owed");
    board.run(1ms);
    check(FuzzClock::now() == old && !c->probe.reorderAt.set() && timesSent(board, una + 300) == 0,
          "precondition: the two are old enough now, and the window has no room for them");
    check(board.sent.size() == 1 && board.sent.front().payload == 0 && board.sent.front().ack == 10,
          "the acknowledgement leaves in that pass");
}

// A retransmission is known to be lost and its next sending refused for longer than the retransmission timer runs. Each
// pass tried that sending first and ended there: the timer, long over, was not looked at, nor the user timeout.
void testTheTimerRunsWhileAThirdSendingIsRefused() {
    std::printf("a third sending the driver refuses for longer than the timer runs\n");
    auto const   where = cases(3100).back();
    Board        board;
    RefusingLink link{&board};
    board.stack.host.packetSink = PacketSink<ProbeTraits>::template bind<&RefusingLink::sink>(link);
    auto*      c                = board.accepted(true, false, segment_, where.roundTrip);
    auto const una              = grownAt(board, c, where, 12);
    board.send(c, segments(10));
    board.acknowledge(una,
                      {
                        {una + 300, una + 1200}
    });
    board.send(c, segment_);
    board.run(where.roundTrip / 2);
    board.acknowledge(una,
                      {
                        {una + 300, una + 3000}
    });
    board.run(where.roundTrip);
    link.refuse = true;
    board.acknowledge(una,
                      {
                        {una + 300, una + 3300}
    });
    board.run(5ms);
    check(c->fastRecovery && c->probe.holeLostAt.set(),
          "precondition: the hole's retransmission is lost, the next one refused");
    check(board.stats().tcpRetransmitTimeouts == 0, "precondition: the timer has not run out yet");
    auto const due = c->rtoDeadline;
    while(FuzzClock::now() < due) { board.run(1ms); }
    check(board.stats().tcpRetransmitTimeouts == 1 && c->retries == 1,
          "the timer runs out in its time, and is counted");
}

// The same verdict stands, refused, as a path-MTU report rewinds SND.NXT to SND.UNA: no hole is left, all of the flight
// goes again from there. The verdict goes with the hole - kept, it sent the segment at SND.UNA a second time as soon as
// the flight was out.
void testAPathMtuReportLeavesNoVerdict() {
    std::printf("a path-MTU report while a third sending waits\n");
    for(auto const& where : cases(3100)) {
        Board        board;
        RefusingLink link{&board};
        board.stack.host.packetSink
          = PacketSink<ProbeTraits>::template bind<&RefusingLink::sink>(link);
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 12);
        // The first is a small one: its repair leaves room in the window of one segment the report starts with.
        board.send(c, 100);
        board.send(c, segments(9));
        board.acknowledge(una,
                          {
                            {una + 100, una + 1000}
        });
        board.send(c, segment_);
        board.run(where.roundTrip / 2);
        board.acknowledge(una,
                          {
                            {una + 100, una + 2800}
        });
        board.run(where.roundTrip);
        link.refuse = true;
        board.acknowledge(una,
                          {
                            {una + 100, una + 3100}
        });
        check(c->fastRecovery && c->probe.holeLostAt.set(),
              "precondition: the hole's retransmission is lost, the next one refused");
        // A path that carries segments of 240: the MTU of 1280 (valid in both families) less the overhead given.
        board.stack.tcp.onPathMtu(inFamily(peerIp), listening, peerPort, 1280, 1040, c->sndUna);
        check(c->mss == 240 && c->sndNxt == c->sndUna, "precondition: the report took effect");
        board.run(1ms);
        board.sent.clear();
        link.refuse = false;
        board.run(3ms);
        check(timesSent(board, una) == 1,
              "the driver takes frames again: the segment at SND.UNA goes once");
    }
}

// The same verdict stands, refused, as the acknowledgement passes the hole: its retransmission was only late. The
// verdict was about that hole, not about the next one.
void testAPartialAcknowledgementTakesTheVerdictAlong() {
    std::printf("a partial acknowledgement while a third sending waits\n");
    for(auto const& where : cases(3100)) {
        Board        board;
        RefusingLink link{&board};
        board.stack.host.packetSink
          = PacketSink<ProbeTraits>::template bind<&RefusingLink::sink>(link);
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = holeSentAgain(board, c, where);
        board.send(c, segment_);
        board.run(where.roundTrip / 2);
        board.acknowledge(una,
                          {
                            {una + 300, una + 2700}
        });
        board.run(where.roundTrip);
        link.refuse = true;
        board.acknowledge(una,
                          {
                            {una + 3000, una + 3300},
                            { una + 300, una + 2700}
        });
        check(c->fastRecovery && c->probe.holeLostAt.set() && c->probe.lostTaken,
              "precondition: the hole's retransmission is lost, the next one refused");
        board.acknowledge(una + 2700,
                          {
                            {una + 3000, una + 3300}
        });
        check(c->fastRecovery && !c->probe.holeLostAt.set() && !c->probe.lostTaken,
              "the verdict goes with the hole it was about");
    }
}

// New data that left after every repair lies above the last hole: with a second hole standing below it, the peer
// reports it in a block of its own, the highest - Linux puts it first, the block that holds the most recent segment.
// Both retransmissions lost, it is the only proof there is.
void testNewDataAboveASecondHoleIsProof() {
    std::printf("new data reported above a second hole (section 6.2, step 2)\n");
    for(auto const& where : cases(1900)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 12);
        board.send(c, segments(13));
        check(c->sndNxt.value() == una + 3600, "twelve segments are in flight, one waits");
        board.sent.clear();
        // The first and the sixth are lost; the others are reported one by one, the newest block first.
        auto const step = where.roundTrip / 12;
        for(std::uint32_t held = 2; held <= 5; ++held) {
            board.acknowledge(una,
                              {
                                {una + 300, una + held * 300}
            });
            board.run(step);
        }
        for(std::uint32_t held = 7; held <= 12; ++held) {
            board.acknowledge(una,
                              {
                                {una + 1800, una + held * 300},
                                { una + 300,       una + 1500}
            });
            board.run(step);
        }
        auto const leftAt = [&board](std::uint32_t seq) {
            return std::ranges::find_if(board.sent,
                                        [seq](Sent const& segment) {
                                            return segment.seq == seq && segment.payload != 0;
                                        })
                 - board.sent.begin();
        };
        // (The new segment, the tail above the last block, leaves once more as RFC 6675's rescue retransmission -
        // NextSeg rule 4. It left after both repairs too.)
        check(timesSent(board, una) == 1 && timesSent(board, una + 1500) == 1
                && leftAt(una) < leftAt(una + 1500) && leftAt(una + 1500) < leftAt(una + 3600)
                && board.stats().tcpRackRetransmitsLost == 0,
              "both holes are sent again, then the new segment; nothing proves a loss yet");
        // A round trip on, the new segment is reported held, above the second hole; neither retransmission is.
        board.run(where.roundTrip);
        board.acknowledge(una,
                          {
                            {una + 1800, una + 3900},
                            { una + 300, una + 1500}
        });
        check(timesSent(board, una) == 2 && board.stats().tcpRackRetransmitsLost == 1,
              "the new segment is held in the highest block and the first hole is not: it goes a "
              "third time");
    }
}

// A partial acknowledgement that covers every block empties the scoreboard. What is left of the flight below
// `recover` is the walk's (nextHole); what went out after the recovery began lies above it, and nothing says it is
// lost - RFC 6675's NextSeg sends again only below "the highest octet covered by any received SACK", and rule (2)
// sent that data as new a moment ago. Sent again at once, every such segment reached the peer twice (a live run at
// 10 Mbit/s with a queue of 32: the kernel's TCPDSACKOldSent).
void testNewDataOfTheRecoveryIsNoHoleWhenTheBlocksAreGone() {
    std::printf("new data of the recovery, after a partial acknowledgement covers every block\n");
    Board board;
    auto* c   = board.accepted();
    auto  una = board.measured(c);
    for(int round = 0; round < 8; ++round) { una = board.measured(c); }
    board.send(c, segments(10));
    board.sent.clear();
    // The first is lost, the next eight are held; the tenth is not heard of yet.
    board.acknowledge(una,
                      {
                        {una + 300, una + 2700}
    });
    std::uint32_t const recover = c->recover.value();
    // New data while the recovery runs: NextSeg's rule (2) sends it.
    board.send(c, segments(1));
    check(c->fastRecovery && recover == una + 3000 && c->sndNxt.value() > recover,
          "precondition: recovery, and new data has gone out above the recovery point");
    board.sent.clear();
    // The hole's retransmission arrives: everything up to the tenth is acknowledged, no block is left.
    board.run(1ms);
    board.acknowledge(una + 2700);
    check(c->fastRecovery && c->sack.count == 0,
          "precondition: a partial acknowledgement above every block, the scoreboard empty");
    // Asked of the walk itself: whether the window has room for more than the hole depends on the recovery's
    // arithmetic, which says nothing of what the walk takes for a hole.
    check(!Sack::nextHole(*c, c->recover),
          "NextSeg: nothing at or above the recovery point is a hole");
    bool const aboveAgain = std::ranges::any_of(board.sent, [&](Sent const& s) {
        return s.payload != 0 && s.seq - recover < 0x80000000U;   // at or above it, modulo 2^32
    });
    check(!aboveAgain, "nothing at or above the recovery point is sent again: it is no hole");
    check(timesSent(board, una + 2700) == 1,
          "what lies below it and was not reported is sent again (the flight up to the recovery "
          "point is the hole)");
}

// Figure 1's P2 after a partial acknowledgement: another hole is the first one, and of the holes sent again after
// the old first one, those above the new one still count.
void testAPartialAcknowledgementKeepsTheLaterHoles() {
    std::printf("a partial acknowledgement and the holes sent again behind it\n");
    for(auto const& where : cases(1000)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 12);
        board.send(c, segments(10));
        board.sent.clear();
        // The first, third and fifth are lost.
        board.acknowledge(una,
                          {
                            { una + 300,  una + 600},
                            { una + 900, una + 1200},
                            {una + 1500, una + 3000}
        });
        check(c->fastRecovery && board.sent.size() == 3 && timesSent(board, una) == 1
                && timesSent(board, una + 600) == 1 && timesSent(board, una + 1200) == 1,
              "three holes: all three are sent again");
        board.sent.clear();
        // The first one's retransmission arrives: the third is the first hole now.
        board.run(where.roundTrip);
        board.acknowledge(una + 600,
                          {
                            { una + 900, una + 1200},
                            {una + 1500, una + 3000}
        });
        check(board.sent.empty() && board.stats().tcpRackRetransmitsLost == 0,
              "a partial acknowledgement: nothing is sent again for it");
        // The fifth one's retransmission - sent after the third one's - arrives; the third's does not.
        board.run(1ms);
        board.acknowledge(una + 600,
                          {
                            {una + 900, una + 3000}
        });
        check(timesSent(board, una + 600) == 1 && board.stats().tcpRackRetransmitsLost == 1,
              "the fifth hole's retransmission is held: the third is sent a third time");
    }
}

// The third sending of a hole has its own "after": the retransmissions of the holes above it went out BEFORE it, and
// their reports, which follow, say nothing about it either.
void testWhatLeftBeforeAThirdSendingSaysNothingOfIt() {
    std::printf("reports of what left before a third sending\n");
    for(auto const& where : cases(600)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 12);
        board.send(c, segments(11));
        board.sent.clear();
        // Three holes below eight held segments: all three are sent again at once.
        board.acknowledge(una,
                          {
                            {una + 900, una + 3300}
        });
        check(c->fastRecovery && board.sent.size() == 3,
              "three holes below eight held segments: all three are sent again");
        board.sent.clear();
        // A round trip on, the third hole's retransmission is reported held - it left after the first's: the
        // first is sent a third time.
        board.run(where.roundTrip);
        board.acknowledge(una,
                          {
                            {una + 600, una + 3300}
        });
        check(timesSent(board, una) == 1 && board.stats().tcpRackRetransmitsLost == 1,
              "the third hole's retransmission is held: the first goes a third time");
        board.sent.clear();
        // Then the second hole's retransmission is reported - late, three quarters of a round trip after the
        // third sending. It left with the first retransmissions, before the third sending.
        board.run(where.roundTrip * 3 / 4);
        board.acknowledge(una,
                          {
                            {una + 300, una + 3300}
        });
        check(board.sent.empty() && board.stats().tcpRackRetransmitsLost == 1,
              "the second hole's retransmission says nothing about the third sending: no fourth");
    }
}

// ... and a hole sent again AFTER the third sending does: when its retransmission is held and the first hole is
// not, the third sending was lost too.
void testAHoleSentAfterAThirdSendingCounts() {
    std::printf("a hole sent again after a third sending\n");
    for(auto const& where : cases(2800)) {
        LossBoard<WideProbeSizing> board;
        auto*                      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const                 una = grownAt(board, c, where, 14);
        board.send(c, segments(14));
        board.sent.clear();
        // The first three are lost; the next seven are held; the last four are not heard of yet. (The halved
        // window, 2100, has a segment's room for the third hole beside the tail's 1200 and the first two holes -
        // RFC 6675 step (C), "cwnd - pipe >= 1 SMSS".)
        board.acknowledge(una,
                          {
                            {una + 900, una + 3000}
        });
        check(c->fastRecovery && board.sent.size() == 3, "three holes: all three are sent again");
        board.sent.clear();
        board.run(where.roundTrip);
        board.acknowledge(una,
                          {
                            {una + 600, una + 3000}
        });
        check(timesSent(board, una) == 1 && board.stats().tcpRackRetransmitsLost == 1,
              "the third hole's retransmission is held: the first goes a third time");
        board.sent.clear();
        // The eleventh segment was lost too; the last three are held: a hole, sent again after the third
        // sending.
        board.run(1ms);
        board.acknowledge(una,
                          {
                            { una + 600, una + 3000},
                            {una + 3300, una + 4200}
        });
        check(timesSent(board, una + 3000) == 1 && board.stats().tcpRackRetransmitsLost == 1,
              "the eleventh segment is a hole: it is sent again");
        board.sent.clear();
        // Its retransmission arrives a round trip later; the second hole's and the first's third sending do not.
        board.run(where.roundTrip);
        board.acknowledge(una,
                          {
                            {una + 600, una + 4200}
        });
        check(timesSent(board, una) == 1 && board.stats().tcpRackRetransmitsLost == 2,
              "a hole sent again after the third sending is held: the first goes a fourth time");
    }
}

// A partial acknowledgement makes a hole the first one that was sent again LATER than the old first one: data that
// left between the two is no proof against it.
void testANewSegmentThatLeftBeforeAHolesRepairSaysNothingOfIt() {
    std::printf("new data that left before the repair of the hole that is the first one now\n");
    for(auto const& where : cases(2500)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 8);
        // Eight segments fill the window; a ninth waits.
        board.send(c, segments(8));
        board.send(c, segment_);
        board.sent.clear();
        // The first is lost, the next five are held: it is sent again, and the window has room for the new one.
        board.acknowledge(una,
                          {
                            {una + 300, una + 1800}
        });
        check(c->fastRecovery && board.sent.size() == 2 && board.sent[0].seq == una
                && board.sent[1].seq == una + 2400,
              "the hole is sent again, then the new segment");
        board.sent.clear();
        // The seventh was lost too: it is sent again - after the new segment.
        board.run(1ms);
        board.acknowledge(una,
                          {
                            { una + 300, una + 1800},
                            {una + 2100, una + 2400}
        });
        check(timesSent(board, una + 1800) == 1, "the seventh is a hole: it is sent again");
        board.sent.clear();
        // The first one's retransmission arrives, and then the new segment; the seventh's retransmission is
        // still on its way.
        board.run(where.roundTrip);
        board.acknowledge(una + 1800,
                          {
                            {una + 2100, una + 2400}
        });
        board.acknowledge(una + 1800,
                          {
                            {una + 2100, una + 2700}
        });
        // (The tail above the last block, the new segment, may leave once more as RFC 6675's rescue
        // retransmission - NextSeg rule 4 - between the two reports. That is not this.)
        check(
          timesSent(board, una + 1800) == 0 && board.stats().tcpRackRetransmitsLost == 0,
          "the new segment left before the seventh's repair: its delivery says nothing about it");
        board.run(1ms);
        board.acknowledge(una + 2700);
        check(!c->fastRecovery && board.stats().tcpRetransmitTimeouts == 0,
              "the repair arrives and ends the recovery");
    }
}

// ... while the hole that left before it stays the first one, the same new segment IS proof against that hole: it
// left after its repair. With the seventh's repair lost as well it is the only one there is - nothing else that left
// after the first repair is delivered - and without it the recovery ends in the retransmission timer.
void testANewSegmentThatLeftAfterTheFirstRepairIsProofForIt() {
    std::printf("new data that left between the first hole's repair and a later one's\n");
    for(auto const& where : cases(2500)) {
        Board      board;
        auto*      c   = board.accepted(true, false, segment_, where.roundTrip);
        auto const una = grownAt(board, c, where, 8);
        board.send(c, segments(8));
        board.send(c, segment_);
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 1800}
        });
        check(c->fastRecovery && board.sent.size() == 2 && board.sent[0].seq == una
                && board.sent[1].seq == una + 2400,
              "the hole is sent again, then the new segment");
        board.sent.clear();
        board.run(1ms);
        board.acknowledge(una,
                          {
                            { una + 300, una + 1800},
                            {una + 2100, una + 2400}
        });
        check(timesSent(board, una + 1800) == 1,
              "the seventh is a hole: it is sent again - after the new segment");
        board.sent.clear();
        // A round trip on, the new segment is held; neither repair is.
        board.run(where.roundTrip);
        board.acknowledge(una,
                          {
                            { una + 300, una + 1800},
                            {una + 2100, una + 2700}
        });
        check(timesSent(board, una) == 1 && board.stats().tcpRackRetransmitsLost == 1,
              "the new segment left after the first hole's repair and is held: that hole goes a "
              "third time");
        board.run(where.roundTrip);
        board.acknowledge(una + 1800,
                          {
                            {una + 2100, una + 2700}
        });
        check(board.stats().tcpRackRetransmitsLost == 1 && board.stats().tcpRetransmitTimeouts == 0,
              "its third sending arrives; the seventh, the first hole now, left after the new "
              "segment: no "
              "verdict on it");
    }
}

// A verdict that waits for the reordering window is about the hole that was first when it was reached. A partial
// acknowledgement in that window shows the retransmission it was about arrived after all; the hole that is first
// now was sent again AFTER the one whose delivery was the evidence, so that delivery says nothing about it.
void testAPartialAcknowledgementEndsAVerdictThatWaits() {
    std::printf("a partial acknowledgement inside the reordering window\n");
    for(auto const& where :
        {
          Case{20ms,   {}},
          Case{20ms, 1500}
    })
    {
        Board board;
        auto* c = board.accepted(true, false, segment_, where.roundTrip);
        (void)grownAt(board, c, where, 12);
        // The path is seen to reorder: the first of three was only late.
        auto const before = c->sndUna.value();
        board.send(c, segments(3));
        board.acknowledge(before,
                          {
                            {before + 300, before + 600}
        });
        board.run(2ms);
        board.acknowledge(before + 900);
        check(c->probe.reorderingSeen && !c->fastRecovery,
              "precondition: the path has been seen to reorder");
        auto const una = c->sndUna.value();
        board.send(c, segments(10));
        board.sent.clear();
        // The first, third and fifth are missing; the reordering window later all three are sent again, in order.
        board.acknowledge(una,
                          {
                            { una + 300,  una + 600},
                            { una + 900, una + 1200},
                            {una + 1500, una + 3000}
        });
        board.run(5ms);
        check(c->fastRecovery && timesSent(board, una) == 1 && timesSent(board, una + 600) == 1
                && timesSent(board, una + 1200) == 1,
              "three holes, sent again first to last");
        board.sent.clear();
        // A round trip later the third one's retransmission is reported held, the first one's is not: a verdict on
        // the first, which waits for the reordering window.
        board.run(where.roundTrip);
        board.acknowledge(una,
                          {
                            { una + 300, una + 1200},
                            {una + 1500, una + 3000}
        });
        check(
          board.sent.empty() && board.stats().tcpRackRetransmitsLost == 0,
          "the third hole's retransmission is held: the first one's verdict waits for the window");
        // Inside the window the first one's retransmission arrives: the fifth is the first hole now. It was sent
        // again after the third, so the third's delivery is no evidence against it.
        board.run(2ms);
        board.acknowledge(una + 1200,
                          {
                            {una + 1500, una + 3000}
        });
        board.run(4ms);
        check(timesSent(board, una + 1200) == 0 && board.stats().tcpRackRetransmitsLost == 0,
              "the verdict ends with the hole it was about: the fifth is not sent a third time");
        board.run(1ms);
        board.acknowledge(una + 3000);
        check(!c->fastRecovery && board.stats().tcpRetransmitTimeouts == 0,
              "its retransmission arrives and ends the recovery");
    }
}

// Step 3: "If a never-retransmitted segment that's below RACK.fack is (selectively or cumulatively) acknowledged,
// it has been delivered out of order." And step 4: then "RACK does not trigger fast recovery based on DupThresh".
void testReorderingIsSeenAndThenThreeDuplicatesStartNothing() {
    std::printf("reordering (section 6.2, steps 3 and 4)\n");
    Board      board;
    auto*      c   = board.accepted();
    auto const una = board.measured(c);
    board.send(c, segments(3));
    board.sent.clear();
    board.acknowledge(una,
                      {
                        {una + 300, una + 600}
    });
    board.run(2ms);
    // The first segment was only late: everything is acknowledged before the window has passed.
    board.acknowledge(una + 900);
    check(board.sent.empty() && board.stats().tcpRackRecoveries == 0 && !c->fastRecovery,
          "the hole fills within the window: nothing was sent again");
    check(c->probe.reorderingSeen, "and the connection has seen reordering");

    // The next flight: three duplicates, each with one more segment SACKed. That was a fast retransmit.
    auto const next = c->sndUna.value();
    board.send(c, segments(4));
    board.sent.clear();
    for(std::uint32_t held = 2; held <= 4; ++held) {
        board.acknowledge(next,
                          {
                            {next + 300, next + held * 300}
        });
    }
    check(
      board.stats().tcpDupAcks == 4 && board.sent.empty() && !c->fastRecovery,
      "three duplicate acknowledgements on a path that reorders start no recovery by themselves");
    board.run(5ms);
    check(c->fastRecovery && !board.sent.empty() && board.sent[0].seq == next
            && board.stats().tcpRackRecoveries == 1,
          "the reordering window does: 5 ms after the first of them the hole is taken as lost");
}

// Step 4: "after N round trips in which a DSACK is received, the RACK.reo_wnd becomes (N+1) * min_RTT / 4".
void testADsackWidensTheReorderingWindow() {
    std::printf("the reordering window grows with a DSACK (section 6.2, step 4)\n");
    Board      board;
    auto*      c   = board.accepted();
    auto const una = board.measured(c);
    // The peer reports that it received something twice (RFC 2883: a first block below the acknowledgement).
    board.acknowledge(una,
                      {
                        {una - 300, una}
    });
    check(c->probe.reorderMultiplier == 2, "a DSACK: something was sent again that had arrived");
    board.send(c, segments(3));
    board.sent.clear();
    board.acknowledge(una,
                      {
                        {una + 300, una + 600}
    });
    board.run(9ms);
    check(board.sent.empty(),
          "a hole is now given two quarters of the round trip: nothing after 9 ms");
    board.run(1ms);
    check(!board.sent.empty() && board.sent[0].seq == una, "and sent again at 10 ms");
}

// A probe or a recovery's retransmission that waits for the neighbour's address (an entry that expired, a link
// that came back) is sent (Dispatch::parked): counted once and out, not built again on the next pass. Each sender
// on its own: the probe of data, the probe of a FIN, the hole and the rescue of RFC 6675.
void testWhatWaitsForTheNeighbourIsSent() {
    std::printf("what waits for the neighbour's address is sent\n");
    {
        Board board;
        auto* c = board.accepted();
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        auto const una = board.measured(c);
        board.send(c, segments(3));
        board.sent.clear();
        board.run(39ms);
        board.forgetTheNeighbour();
        board.run(1ms);
        check(board.stats().tcpLossProbes == 1 && c->probe.out && board.parked() == 1
                && board.stats().tcpSegmentsRefused == 0 && board.sent.empty(),
              "the probe of the last segment waits for the neighbour: counted, and out");
        board.run(10ms);
        check(board.stats().tcpLossProbes == 1 && board.parked() == 1, "and is not built again");
        board.theNeighbourAnswers();
        check(board.sent.size() == 1 && board.sent[0].seq == una + 600, "the answer lets it go");
    }
    {
        Board board;
        auto* c = board.accepted();
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        // A segment and our FIN behind it; the peer takes the segment: the probe timer is set again by that
        // acknowledgement (section 7.2), with the FIN all there is in flight.
        auto const una = board.measured(c);
        board.send(c, segment_);
        c->close();
        board.run(1ms);
        check(c->finSent && c->finSeq.value() == una + segment_,
              "precondition: a segment and our FIN behind it are in flight");
        board.forgetTheNeighbour();
        board.acknowledge(una + segment_);
        board.sent.clear();
        for(int ms = 0; ms < 300 && board.stats().tcpLossProbes == 0; ++ms) { board.run(1ms); }
        check(board.stats().tcpLossProbes == 1 && board.stats().tcpRetransmitTimeouts == 0
                && board.parked() == 1 && board.stats().tcpSegmentsRefused == 0,
              "the FIN's probe waits for the neighbour: counted, before any timeout");
        board.run(10ms);
        check(board.stats().tcpLossProbes == 1 && board.parked() == 1, "and is not built again");
    }
    {
        // The same eight segments, the neighbour forgotten before the first report: the hole's retransmission
        // waits for it (the rescue waits for the hole's acknowledgement, step 4.3).
        Board board;
        auto* c = board.accepted();
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        auto una = board.measured(c);
        for(int round = 0; round < 4; ++round) { una = board.measured(c); }
        board.send(c, segments(8));
        board.sent.clear();
        board.forgetTheNeighbour();
        board.acknowledge(una,
                          {
                            {una + 300, una + 1800}
        });
        check(c->fastRecovery && board.stats().tcpSackRetransmits == 1 && board.parked() == 1
                && board.stats().tcpSegmentsRefused == 0 && board.sent.empty(),
              "the hole waits for the neighbour: counted, and out");
        board.acknowledge(una,
                          {
                            {una + 300, una + 1800}
        });
        check(board.stats().tcpSackRetransmits == 1 && board.parked() == 1,
              "a further duplicate does not build it again");
        board.theNeighbourAnswers();
        check(board.sent.size() == 1 && board.sent[0].seq == una, "the answer lets it go, once");
    }
    {
        // Eight segments: the first lost, five held, the last two not heard of - the hole, and after its
        // acknowledgement the rescue.
        Board board;
        auto* c = board.accepted();
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        auto una = board.measured(c);
        for(int round = 0; round < 4; ++round) { una = board.measured(c); }
        board.send(c, segments(8));
        board.sent.clear();
        board.acknowledge(una,
                          {
                            {una + 300, una + 1800}
        });
        board.sent.clear();
        board.forgetTheNeighbour();
        board.acknowledge(una + 1800);
        check(c->fastRecovery && board.stats().tcpSackRetransmits == 2
                && c->sack.rescueAfter == c->recover && board.parked() == 1
                && board.stats().tcpSegmentsRefused == 0 && board.sent.empty(),
              "the rescue waits for the neighbour: counted, spent");
        board.acknowledge(una + 1800);
        check(board.stats().tcpSackRetransmits == 2 && board.parked() == 1,
              "a further duplicate does not build it again");
        board.theNeighbourAnswers();
        check(board.sent.size() == 1 && board.sent[0].seq == una + 2100,
              "the answer lets it go, once");
    }
}

void testAFlightThatWaitsForTheNeighbourKeepsItsHead() {
    std::printf("a flight that waits for the neighbour keeps its first segment\n");
    // A window of nine segments and a parking area of four (arpPending, ndpPending): what would fill the area
    // pushes out what has waited longest (NeighborCache::freeSlot), the first of the flight.
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    auto una = board.measured(c);
    for(int round = 0; round < 4; ++round) { una = board.measured(c); }
    if(c->cwnd < segments(8)) {
        check(false, "precondition: a window of eight segments at least");
        return;
    }
    board.sent.clear();
    board.forgetTheNeighbour();
    auto const dropped = board.stats().neighborParkedDropped;
    board.send(c, segments(8));
    board.run(5ms);
    check(board.parked() == 1 && c->sndNxt.value() == una + segment_
            && board.stats().neighborParkedDropped == dropped
            && board.stats().tcpSendBackpressure == 0,
          "five passes: the first segment waits, the rest stays, nothing pushed out");
    board.theNeighbourAnswers();
    board.run(1ms);
    std::vector<std::uint32_t> left;
    for(auto const& out : board.sent) {
        if(out.payload != 0) { left.push_back(out.seq); }
    }
    std::vector<std::uint32_t> expected(8);
    for(std::uint32_t n = 0; n < 8; ++n) { expected[n] = una + n * segment_; }
    check(left == expected,
          "the answer lets the first go, and the rest follows, each once, in order");
}

void testWhereNoProbeIsSent() {
    std::printf("where there is no probe\n");
    {
        // "The connection MUST use selective acknowledgment" (section 4).
        Board board;
        auto* c = board.accepted(/*sack=*/false);
        (void)board.measured(c);
        board.send(c, segments(3));
        board.run(150ms);
        check(board.stats().tcpLossProbes == 0, "a peer without SACK: no probe");
        board.run(rto_ + 10ms - 150ms);
        check(board.stats().tcpRetransmitTimeouts == 1, "the retransmission timer, as before");
    }
    {
        // "the sender has obtained an RTT measurement since the last loss probe transmission or the start of
        // the connection".
        Board board;
        auto* c = board.accepted();
        board.send(c, segments(3));
        board.run(1100ms);
        check(board.stats().tcpLossProbes == 0 && board.stats().tcpRetransmitTimeouts >= 1,
              "no round trip measured yet: no probe, the timer does it");
    }
    {
        // "unless ... segments have been SACKed": the peer is reporting holes, other mechanisms are at work.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(3));
        board.acknowledge(una,
                          {
                            {una + 300, una + 600}
        });
        board.run(150ms);
        check(board.stats().tcpLossProbes == 0, "segments are SACKed: no probe is scheduled");
    }
    {
        // Everything acknowledged: nothing to probe for.
        Board      board;
        auto*      c   = board.accepted();
        auto const una = board.measured(c);
        board.send(c, segments(3));
        board.acknowledge(una + 900);
        board.run(500ms);
        check(board.stats().tcpLossProbes == 0 && board.stats().tcpRetransmitTimeouts == 0,
              "nothing in flight: neither a probe nor a timeout");
    }
}

}   // namespace

int main() {
    std::printf("the tail loss probe (RFC 8985 section 7)\n");
    // Once for each place the peer's sequence numbers may lie, over IPv4 and over IPv6 (TcpPeerShift.hpp).
    forEachPeerShiftAndFamily([] {
        testATailLossIsProbedAfterTwoRoundTrips();
        testOneSegmentInFlightAllowsForADelayedAcknowledgement();
        testWhatTheAcknowledgementOfTheProbeSays();
        testAProbeThatShowsOlderDataMissingStartsRecoveryAtOnce();
        testOnlyOneProbeIsOutAtATime();
        testAHoleBelowSackedDataIsRepairedAReorderingWindowLater();
        testDuplicatesInsideARecoveryThatTimeBeganStartNoSecondOne();
        testWhatIsLostIsNotInTheNetwork();
        testTheTailIsRescuedOnceAndNotTakenForAHole();
        testNewDataOfTheRecoveryIsNoHoleWhenTheBlocksAreGone();
        testARetransmissionThatIsLostIsSentAgain();
        testWhatWasSentBeforeTheRetransmissionSaysNothingOfIt();
        testWhatWasSentAfterTheRetransmissionIsProof();
        testNewDataAboveASecondHoleIsProof();
        testAPartialAcknowledgementKeepsTheLaterHoles();
        testWhatLeftBeforeAThirdSendingSaysNothingOfIt();
        testAHoleSentAfterAThirdSendingCounts();
        testANewSegmentThatLeftBeforeAHolesRepairSaysNothingOfIt();
        testANewSegmentThatLeftAfterTheFirstRepairIsProofForIt();
        testWhatARepairOvertookIsLost();
        testAHoleWithLittleAboveItIsLostWithTheRepair();
        testTheTailAboveABlockIsLostWithTheRepair();
        testTheNextRecoveryOvertakesNothingYet();
        testALateOriginalOvertakesNothing();
        testNewDataBehindTheRepairIsNotOvertaken();
        testAThirdSendingTheDriverRefusesIsDecidedOnce();
        testAPassInWhichNothingLeftForAVerdictGoesOn();
        testTheTimerRunsWhileAThirdSendingIsRefused();
        testAPathMtuReportLeavesNoVerdict();
        testAPartialAcknowledgementTakesTheVerdictAlong();
        testAPartialAcknowledgementEndsAVerdictThatWaits();
        testReorderingIsSeenAndThenThreeDuplicatesStartNothing();
        testADsackWidensTheReorderingWindow();
        testWhatWaitsForTheNeighbourIsSent();
        testAFlightThatWaitsForTheNeighbourKeepsItsHead();
        testWhereNoProbeIsSent();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

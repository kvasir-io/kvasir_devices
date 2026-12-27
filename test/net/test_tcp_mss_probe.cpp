// Black-hole detection: the segment size is halved only on evidence that the size is what the path refuses.
//
// Three timeouts in a row with no word from the path (no Packet Too Big) put the size on trial: what goes again
// goes at half the size, and once that got through a full-size segment is tried again. Only when the full size has
// timed out blackHoleRetries times in a row, each try after the smaller size got through, is the halving kept and
// counted - RFC 8899 section 4.3 (successive loss of probes; MAX_PROBES 3, section 5.1.2, "robustness to isolated
// packet loss"), Linux v6.12's tcp_mtup_probe_failed (tcp_input.c: the probe lost while what went before it
// arrived). Random loss and an outage look like the first three timeouts; they do not refuse the full size for good:
//
//   * an outage: the full size is tried once the smaller one got through, acknowledged, and nothing is halved;
//   * two tries lost (random loss), the third acknowledged: nothing is halved either;
//   * a path that drops every segment over a size: halved after the third lost try, every octet through;
//   * a kept halving: the full size is tried again an interval later (Traits::tcpMssProbeInterval, Linux's
//     tcp_probe_interval) - acknowledged, it stays; lost, the smaller size is back at once;
//   * never over a size a router reported (a Packet Too Big after the halving, or during the trial).
//
// The peer is the test (TcpLossBoard.hpp): it takes segments of 300 octets, halved to the floor of 216.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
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

struct Probing : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 4,
                                      .listeners   = 2,
                                      .rxBytes     = 4096,
                                      .txBytes     = 4096,
                                      .oooBlocks   = 4};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};

    static constexpr std::chrono::milliseconds tcpMssProbeInterval{20 * 1000};
};

using Board = LossBoard<Probing>;

constexpr std::uint32_t everything = 65535;   // a path that carries every size
constexpr std::uint32_t floorSize  = 216;     // the peer's 300 halved, to the floor

// The path for `time`: a segment with more than `largest` octets of data vanishes, a smaller one arrives, and the
// peer acknowledges at once what arrived in order (a segment behind a gap is dropped). `largest` 0: an outage.
// `feed`: the application keeps data queued, so that there is always something to send. Until `time` is up or
// `done` says so.
template<typename Connection,
         typename Done>
void path(Board&                    board,
          Connection*               c,
          std::uint32_t             largest,
          std::chrono::milliseconds time,
          bool                      feed,
          Done&&                    done) {
    std::size_t seen = board.sent.size();
    Seq         next = c->sndUna;
    for(auto left = time; left.count() > 0 && !done(); left -= 1ms) {
        if(feed && c->tx.size() < segments(4)) { board.send(c, segments(4)); }
        board.run(1ms);
        bool moved = false;
        for(; seen < board.sent.size(); ++seen) {
            auto const& segment = board.sent[seen];
            Seq const   start{segment.seq};
            Seq const   end = start + static_cast<std::uint32_t>(segment.payload);
            if(segment.payload == 0 || segment.payload > largest) { continue; }
            if(seqLeq(start, next) && seqGt(end, next)) {
                next  = end;
                moved = true;
            }
        }
        if(moved) { board.acknowledge(next.value()); }
    }
}

template<typename Connection>
void path(Board&                    board,
          Connection*               c,
          std::uint32_t             largest,
          std::chrono::milliseconds time,
          bool                      feed = false) {
    path(board, c, largest, time, feed, [] { return false; });
}

// Every octet queued is acknowledged.
template<typename Connection>
[[nodiscard]] bool through(Connection* c) {
    return c->tx.empty() && c->sndUna == c->sndNxt;
}

// A connection with a round-trip estimate and data that timed out three times in a row: its size on trial.
template<typename Connection>
[[nodiscard]] bool onTrial(Board&        board,
                           Connection*   c,
                           std::uint16_t full = segment_) {
    (void)board.measured(c);
    check(c->mss == full && board.stats().tcpMssProbes == 0,
          "precondition: the peer's size, and nothing tried on a connection never halved");
    board.send(c, std::size_t{4} * full);
    path(board, c, 0, 2s);   // nothing gets through: timeouts at 0.22, 0.66 and 1.54 s
    bool const trial
      = c->mss == std::max<std::uint16_t>(full / 2, floorSize) && board.stats().tcpMssTrials == 1;
    check(trial,
          "precondition: three timeouts in a row put the size on trial: what goes again is halved");
    return trial;
}

// A path that drops every segment over `largest`: the halving kept, every octet through.
template<typename Connection>
[[nodiscard]] bool halved(Board&        board,
                          Connection*   c,
                          std::uint32_t largest = floorSize,
                          std::uint16_t full    = segment_) {
    if(!onTrial(board, c, full)) { return false; }
    path(board, c, largest, 6s, true);
    path(board, c, largest, 2s);
    bool const kept = through(c) && c->mss == largest && board.stats().tcpPathMtuReductions == 1;
    check(kept,
          "precondition: a path that refuses the full size has it halved, and every octet through");
    return kept;
}

// A connection whose segments time out three times in a row once more, after a trial ended: its size on trial
// again. A trial left running (the size kept, or a report) would leave the next black hole unseen.
template<typename Connection>
[[nodiscard]] bool onTrialAgain(Board&      board,
                                Connection* c) {
    std::uint16_t const before = c->mss;
    board.send(c, std::size_t{4} * before);
    path(board, c, 0, 3s);
    return c->mss == std::max<std::uint16_t>(before / 2, floorSize)
        && board.stats().tcpMssTrials == 2;
}

// A peer two milliseconds away that carries the smaller size, until the full size is tried (tcp_mss_probes past
// `probes`): what was sent in the last millisecond is in flight when the try begins, whichever millisecond that is -
// the application writes on as soon as an acknowledgement makes room, before the clock moves.
template<typename Connection>
void untilTriedWithSmallerInFlight(Board&        board,
                                   Connection*   c,
                                   std::uint32_t probes) {
    std::size_t seen = board.sent.size();
    std::size_t lag  = seen;
    Seq         next = c->sndUna;
    for(int i = 0; i < 25000 && board.stats().tcpMssProbes == probes; ++i) {
        bool moved = false;
        for(; seen < lag; ++seen) {
            auto const& segment = board.sent[seen];
            Seq const   start{segment.seq};
            if(segment.payload != 0 && segment.payload <= floorSize && seqLeq(start, next)
               && seqGt(start + static_cast<std::uint32_t>(segment.payload), next))
            {
                next  = start + static_cast<std::uint32_t>(segment.payload);
                moved = true;
            }
        }
        if(moved) { board.acknowledge(next.value()); }
        if(c->tx.size() < std::size_t{8} * floorSize) { board.send(c, std::size_t{8} * floorSize); }
        lag = board.sent.size();
        board.run(1ms);
    }
}

void testAnOutageHalvesNothing() {
    std::printf("an outage: three timeouts, then a path that carries everything\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !onTrial(board, c)) { return; }
    check(board.stats().tcpPathMtuReductions == 0, "the trial itself is no halving");
    path(board, c, everything, 3s, true);
    path(board, c, everything, 1s);
    check(through(c), "every octet gets through");
    check(board.stats().tcpMssProbes == 1 && board.stats().tcpMssRestored == 1,
          "once the smaller size got through the full size is tried, and acknowledged");
    check(c->mss == segment_ && board.stats().tcpPathMtuReductions == 0,
          "the full size is back and nothing was halved");
    board.send(c, segments(2));
    path(board, c, everything, 1s);
    check(board.sent.back().payload == segment_ && board.stats().tcpMssProbes == 1,
          "what follows goes at the full size, and nothing more is tried");
    check(onTrialAgain(board, c), "a second outage puts the size on trial again");
    path(board, c, everything, 6s, true, [&] { return board.stats().tcpMssRestored == 2; });
    path(board, c, everything, 1s);
    check(through(c) && c->mss == segment_ && board.stats().tcpMssRestored == 2
            && board.stats().tcpPathMtuReductions == 0,
          "and that trial ends as the first did");
}

void testTwoLostTriesAreNoBlackHole() {
    std::printf("random loss: the trial's first two full-size tries lost, the third arrives\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !onTrial(board, c)) { return; }
    // The full size lost, the smaller one carried, until a try timed out and the smaller size is back.
    for(std::uint32_t tries = 1; tries <= 2; ++tries) {
        path(board, c, floorSize, 5s, true, [&] {
            return board.stats().tcpMssProbes >= tries && c->mss == floorSize;
        });
        check(board.stats().tcpMssProbes == tries && c->mss == floorSize,
              "try " + std::to_string(tries)
                + " of the full size timed out: the smaller size again");
        check(board.stats().tcpPathMtuReductions == 0, "and nothing is halved yet");
    }
    path(board, c, everything, 3s, true);
    path(board, c, everything, 1s);
    check(through(c), "every octet gets through");
    check(board.stats().tcpMssProbes == 3 && board.stats().tcpMssRestored == 1,
          "the third try is acknowledged");
    check(c->mss == segment_ && board.stats().tcpPathMtuReductions == 0,
          "the full size is back: two lost tries are no black hole");
}

// The trial's full-size try: its first segment lost, the next one reported held (RFC 2018). That one crossed the
// path at the full size: the trial ends there, without waiting for the timer (RFC 4821 section 6.1: the scoreboard
// tells an isolated loss from a size the path refuses).
void testASackedFullSizeEndsTheTrial() {
    std::printf(
      "random loss: the try's first full-size segment lost, the next one reported held\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !onTrial(board, c)) { return; }
    path(board, c, floorSize, 3s, true, [&] { return board.stats().tcpMssProbes == 1; });
    check(board.stats().tcpMssProbes == 1 && c->mss == segment_,
          "precondition: the full size is tried");
    board.send(c, segments(4));
    std::size_t first = board.sent.size();
    for(std::size_t i = 0; i < board.sent.size(); ++i) {
        if(board.sent[i].seq == c->mssProbeSeq.value() && board.sent[i].payload == segment_) {
            first = i;
            break;
        }
    }
    if(first + 1 >= board.sent.size()) {
        check(false, "precondition: two full-size segments go out");
        return;
    }
    auto const lost   = board.sent[first];
    auto const second = board.sent[first + 1];
    check(second.payload == segment_ && second.seq == lost.seq + segment_,
          "precondition: two full-size segments go out, one after the other");
    auto const timeouts = board.stats().tcpRetransmitTimeouts;
    // A block shorter than a smaller segment (a tail) says nothing about the full size.
    board.acknowledge(lost.seq,
                      {
                        {second.seq, second.seq + 100}
    });
    check(board.stats().tcpMssRestored == 0, "a block of 100 octets is no evidence");
    board.acknowledge(lost.seq,
                      {
                        {second.seq, second.seq + segment_}
    });
    check(board.stats().tcpMssRestored == 1 && c->mss == segment_
            && board.stats().tcpPathMtuReductions == 0
            && board.stats().tcpRetransmitTimeouts == timeouts,
          "the second reported held: the full size is kept at once, no timeout waited for");
    path(board, c, everything, 3s);
    check(through(c), "and every octet gets through");
}

// The full size tried while smaller segments are still in flight (a kept halving's try an interval later, in the
// middle of a transfer): the full-size segments lost, smaller ones sent before them reported held. Those say nothing
// about the full size: only a block from where the full-size segments began counts (fullSizeSacked).
void testASackedSmallerSegmentIsNoEvidence() {
    std::printf("the full size lost, smaller segments sent before it reported held\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !halved(board, c)) { return; }
    auto const probes = board.stats().tcpMssProbes;
    untilTriedWithSmallerInFlight(board, c, probes);
    std::vector<Sent> small;
    for(auto const& segment : board.sent) {
        if(segment.payload == floorSize && seqGeq(Seq{segment.seq}, c->sndUna)
           && seqLt(Seq{segment.seq}, c->mssProbeSeq))
        {
            small.push_back(segment);
        }
    }
    if(small.size() < 3 || c->mss != segment_) {
        check(false, "precondition: the full size tried with three smaller segments in flight");
        return;
    }
    // The first of them lost, the next two held; everything at the full size lost.
    auto const timeouts = board.stats().tcpRetransmitTimeouts;
    board.acknowledge(small[0].seq,
                      {
                        {small[1].seq, small[2].seq + floorSize}
    });
    check(c->mss == segment_ && board.stats().tcpMssRestored == 0,
          "a block of two smaller segments is no evidence for the full size");
    path(board, c, floorSize, 2s, false, [&] {
        return board.stats().tcpRetransmitTimeouts != timeouts;
    });
    check(c->mss == floorSize && board.stats().tcpMssRestored == 0,
          "the try times out: the smaller size again, nothing restored");
}

// A kept halving's try an interval later, in the middle of a transfer: what was in flight when the full size was tried
// is lost (the peer drops what follows the gap), and the timer runs out with SND.UNA short of the try. That timeout is
// no word on the full size (Linux v6.12, tcp_fastretrans_alert: a probe failed only where "snd_una ==
// probe_seq_start"; on trial it would count as a lost try): the smaller size back, and the full size tried again
// once the repair is through - not an interval on.
void testALossBeforeAnIntervalTryIsNoEvidence() {
    std::printf(
      "a halving kept, the path carries every size again, a smaller segment before the try lost\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !halved(board, c)) { return; }
    auto const probes = board.stats().tcpMssProbes;
    untilTriedWithSmallerInFlight(board, c, probes);
    bool const before = c->mssProbing && seqLt(c->sndUna, c->mssProbeSeq);
    check(before, "precondition: the try begins with smaller segments in flight");
    if(!before) { return; }
    auto const timeouts = board.stats().tcpRetransmitTimeouts;
    path(board, c, everything, 3s, true, [&] {
        return board.stats().tcpRetransmitTimeouts != timeouts;
    });
    check(c->mss == floorSize && !c->mssProbing, "the timeout takes the smaller size back");
    path(board, c, everything, 3s, true, [&] { return board.stats().tcpMssRestored == 1; });
    check(board.stats().tcpMssProbes == probes + 2 && board.stats().tcpMssRestored == 1
            && c->mss == segment_,
          "the full size is tried again once the repair is through, and acknowledged");
}

void testABlackHoleIsFound() {
    std::printf("a path that drops every segment over the floor\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !halved(board, c)) { return; }
    check(board.stats().tcpMssProbes == 3 && board.stats().tcpMssRestored == 0,
          "three full-size tries, each after the smaller size got through, none acknowledged");
    auto const probes = board.stats().tcpMssProbes;
    board.send(c, segments(4));
    path(board, c, floorSize, 5s);
    check(through(c) && board.stats().tcpMssProbes == probes && c->mss == floorSize,
          "the halving is kept: nothing is tried before the interval");
}

void testTheFullSizeComesBack() {
    std::printf("a halving kept, then a path that carries the full size again\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !halved(board, c)) { return; }
    auto const probes = board.stats().tcpMssProbes;

    board.run(21s);
    check(board.stats().tcpMssProbes == probes + 1,
          "an interval after the halving, the full size is tried");
    board.sent.clear();
    board.send(c, segments(2));
    check(!board.sent.empty() && board.sent.front().payload == segment_,
          "the next segment goes out at the full size");
    board.acknowledge(c->sndNxt.value());
    check(c->mss == segment_ && board.stats().tcpMssRestored == 1,
          "acknowledged: the full size is back, and that is counted");
    board.run(30s);
    check(board.stats().tcpMssProbes == probes + 1 && c->mss == segment_,
          "and nothing more is tried");
}

void testALostFullSegmentTakesItBack() {
    std::printf("a halving kept, and the path still drops the full size\n");
    Board board;
    auto* c      = board.accepted();
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !halved(board, c)) { return; }
    auto const probes = board.stats().tcpMssProbes;

    board.run(21s);
    board.sent.clear();
    board.send(c, segments(2));
    check(!board.sent.empty() && board.sent.front().payload == segment_,
          "precondition: the full size is tried");
    path(board, c, floorSize, 1s);   // not acknowledged: the retransmission timer runs out
    check(c->mss == floorSize,
          "it times out: the smaller size is back at once, not after three more timeouts");
    path(board, c, floorSize, 3s);
    check(through(c) && board.stats().tcpMssRestored == 0,
          "and the data gets through at that size; nothing counts as restored");
    check(board.stats().tcpPathMtuReductions == 1, "the kept halving is not counted again");
    board.run(22s);
    check(board.stats().tcpMssProbes == probes + 2,
          "an interval later the full size is tried again");
}

// After the halving the path says how much it carries after all: a Packet Too Big (RFC 1191) is the path's own word,
// and no full-size segment is tried over it. Over IPv4 only: an IPv6 report says 1280 at least (RFC 8201 section 4),
// more than any size here.
void testThePathsOwnWordStands() {
    if(peerOverIpv6) { return; }
    std::printf("a router reports the size after the halving\n");
    Board board;
    auto* c      = board.accepted(true, false, 1200);
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !halved(board, c, 600, 1200)) { return; }
    auto const probes = board.stats().tcpMssProbes;
    board.send(c, std::size_t{2} * 600);   // in flight: what the report quotes
    board.stack.tcp.onPathMtu(c->remoteIp, listening, peerPort, 540, 40, c->sndUna);
    check(c->mss == 500, "precondition: a Packet Too Big for 540 octets takes it to 500");
    path(board, c, 600, 2s);
    board.run(25s);
    check(c->mss == 500 && board.stats().tcpMssProbes == probes,
          "an interval later nothing larger is tried: the report is no outage");
    // An outage after the report: its trial ends, and what was the size before the report is no size to go back to.
    std::size_t const reported = board.sent.size();
    board.send(c, std::size_t{4} * 500);
    path(board, c, 0, 3s);
    check(board.stats().tcpMssTrials == 2 && c->mss == 250,
          "precondition: an outage puts 500 on trial");
    path(board, c, 500, 4s, true);
    path(board, c, 500, 2s);
    board.run(25s);
    check(through(c) && c->mss == 500
            && std::none_of(board.sent.begin() + static_cast<std::ptrdiff_t>(reported),
                            board.sent.end(),
                            [](auto const& segment) { return segment.payload > 500; }),
          "the trial after it ends at 500: nothing over the report is ever tried");
}

// A Packet Too Big while the size is on trial: the path's word ends the trial, and nothing is tried over it.
void testAReportEndsTheTrial() {
    if(peerOverIpv6) { return; }
    std::printf("a router reports the size while it is on trial\n");
    Board board;
    auto* c      = board.accepted(true, false, 1200);
    auto  stream = board.stack.accept(listening);
    if(c == nullptr || !stream || !onTrial(board, c, 1200)) { return; }
    board.stack.tcp.onPathMtu(c->remoteIp, listening, peerPort, 540, 40, c->sndUna);
    check(c->mss == 500, "a Packet Too Big for 540 octets takes 600 to 500");
    path(board, c, 500, 3s, true);
    path(board, c, 500, 2s);
    check(through(c) && c->mss == 500 && board.stats().tcpMssProbes == 0,
          "and the size on trial is not tried over it");
    check(onTrialAgain(board, c), "an outage after the report puts the new size on trial");
}

}   // namespace

int main() {
    std::printf("black-hole detection and the segment size\n");
    forEachPeerShiftAndFamily([] {
        testAnOutageHalvesNothing();
        testTwoLostTriesAreNoBlackHole();
        testASackedFullSizeEndsTheTrial();
        testASackedSmallerSegmentIsNoEvidence();
        testALossBeforeAnIntervalTryIsNoEvidence();
        testABlackHoleIsFound();
        testTheFullSizeComesBack();
        testALostFullSegmentTakesItBack();
        testThePathsOwnWordStands();
        testAReportEndsTheTrial();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

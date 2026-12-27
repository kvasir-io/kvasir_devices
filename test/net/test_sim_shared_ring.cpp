// Several uploads into one link's receive ring (SimSharedRing.hpp), the ring by itself: the wire's queue towards the
// server, ten frames, drained at the speed a small controller reads them over its bus (40 Mbit/s), on the simulation's
// clock in steps of 100 us - a millisecond is three frames there.
//
// Beside the uploads: echoes, which answer every segment with one of their own, and downloads, which receive
// acknowledgements only. Four echoes also run on a wired chip, the CH390 (SimChips.hpp).
//
// And a burst: uploads whose SYNs all arrive at once, into a listen backlog of fewer half-opens than SYNs.
//
//   test_sim_shared_ring                    the checks
//   test_sim_shared_ring --table [SEEDS] [LOAD]   what 1 to 16 uploads, 1 to 8 echoes, 8 downloads and four downloads
//                                                 beside four uploads do with the ring shared and not, and how many
//                                                 frames the server sends for it: pure acknowledgements, window
//                                                 updates; LOAD: only the rows whose name begins so ("echo",
//                                                 "down4"); "burst": SYNs at once, also into a backlog of eight

#include "SimSharedRing.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>

namespace {

using namespace NetSim;
using namespace NetSim::SharedRing;

using NetSim::SharedRing::ringFrames;   // not Kvasir::Net::ringFrames

// The board: each connection may fill the ring by itself.
struct UnsharedSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 20,
                                       .listeners   = 4,
                                       .backlog     = 16,
                                       .rxBytes     = ringFrames * segmentPayload,
                                       .txBytes     = 4096,
                                       .oooBlocks   = 16};
    static constexpr PacketSizing  packets{.count = 64, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 32};
};

struct SharedSizing : UnsharedSizing {
    static constexpr TcpSizing tcp{.connections = 20,
                                   .listeners   = 4,
                                   .backlog     = 16,
                                   .rxBytes     = ringFrames * segmentPayload,
                                   .txBytes     = 4096,
                                   .oooBlocks   = 16,
                                   .linkRxBytes = ringFrames * segmentPayload};
};

// The shared ring with the library's backlog of eight half-opens: fewer than the uploads that open at once.
struct SmallBacklogSizing : UnsharedSizing {
    static constexpr TcpSizing tcp{.connections = 20,
                                   .listeners   = 4,
                                   .backlog     = 8,
                                   .rxBytes     = ringFrames * segmentPayload,
                                   .txBytes     = 4096,
                                   .oooBlocks   = 16,
                                   .linkRxBytes = ringFrames * segmentPayload};
};

// A peer behind a link of IPv6's minimum MTU, 1280 octets (RFC 8200 section 5): its segments of 1228 octets take a
// frame of a ring of frames each, as a full one does, and a window of one full segment of ours is two of them.
struct SmallSegmentPeerSizing : RoomyPeerSizing {
    static constexpr PacketSizing packets{.count = 256, .largeSlots = 4, .ipMtu = 1280};
};

void table(std::uint64_t    seeds,
           std::string_view only) {
    std::printf(
      "load           ring | Mbit/s up  echo  down slowest  longest pause  dropped  timeouts  "
      "frames sent  pure ACKs  window updates   (10 s, worst or mean of %u seeds)\n",
      static_cast<unsigned>(seeds));
    auto const row = [&](std::string const& load, std::string_view name, auto&& once) {
        Result sum;
        sum.slowest = 1.0;
        for(std::uint64_t seed = 1; seed <= seeds; ++seed) {
            Result const one  = once(seed);
            auto const   part = static_cast<double>(seeds);
            sum.megabits += one.megabits / part;
            sum.echoMegabits += one.echoMegabits / part;
            sum.downMegabits += one.downMegabits / part;
            sum.slowest = std::min(sum.slowest, one.slowest);
            sum.pause   = std::max(sum.pause, one.pause);
            sum.dropped += one.dropped;
            sum.timeouts += one.timeouts;
            sum.frames += one.frames;
            sum.pureAcks += one.pureAcks;
            sum.windowUpdates += one.windowUpdates;
            sum.exact = sum.exact && one.exact;
            if(sum.finding.empty()) { sum.finding = one.finding; }
        }
        auto const n = static_cast<std::uint32_t>(std::max<std::uint64_t>(seeds, 1));
        std::printf("%-10s %8s | %9.1f %5.1f %5.1f %7.2f %11lld ms %8u %9u %12u %10u %15u %s%s\n",
                    load.c_str(),
                    std::string{name}.c_str(),
                    sum.megabits,
                    sum.echoMegabits,
                    sum.downMegabits,
                    sum.slowest,
                    static_cast<long long>(sum.pause.count()),
                    sum.dropped / n,
                    sum.timeouts / n,
                    sum.frames / n,
                    sum.pureAcks / n,
                    sum.windowUpdates / n,
                    sum.exact ? "" : "WRONG BYTES ",
                    sum.finding.c_str());
    };
    auto const both = [&](std::string const& load, Load what) {
        if(!load.starts_with(only)) { return; }
        row(load, "to each", [&](std::uint64_t seed) {
            return run<UnsharedSizing>(what, 10s, seed);
        });
        row(load, "shared", [&](std::uint64_t seed) { return run<SharedSizing>(what, 10s, seed); });
    };
    for(std::size_t const uploads : std::array<std::size_t, 10>{1, 2, 3, 4, 5, 6, 8, 10, 12, 16}) {
        both("up " + std::to_string(uploads), {.uploads = uploads});
    }
    for(std::size_t const echoes : std::array<std::size_t, 3>{1, 4, 8}) {
        both("echo " + std::to_string(echoes), {.echoes = echoes});
    }
    both("down 8", {.downloads = 8});
    both("down4+up4", {.uploads = 4, .downloads = 4});
    for(std::size_t const uploads : std::array<std::size_t, 3>{8, 12, 16}) {
        auto const load = "burst " + std::to_string(uploads);
        Load const what{.uploads = uploads, .together = true};
        both(load, what);
        if(load.starts_with(only)) {
            row(load, "small", [&](std::uint64_t seed) {
                return run<SharedSizing, SmallSegmentPeerSizing>(what, 10s, seed);
            });
            row(load, "backlog8", [&](std::uint64_t seed) {
                return run<SmallBacklogSizing>(what, 10s, seed);
            });
        }
    }
}

// Opened at once, each upload sends the two segments its handshake offered it, whatever the others were offered: five
// fill a ring of ten frames, and one whose whole flight is dropped sends again when its timer runs out, after 200 ms,
// and one that loses that too after 400 ms more (one of sixteen does). A third timer would end at 1400 ms. Were the
// handshakes of one round trip offered no more than the ring has room for, none would wait for a timer at all.
constexpr std::chrono::milliseconds twoTimers{700};

void theUploadsShareTheRing() {
    std::printf("uploads into one ring of ten frames\n");
    for(std::size_t const uploads : std::array<std::size_t, 3>{2, 5, 8}) {
        auto const result = upload<SharedSizing>(uploads, 0, 5s, 1);
        auto const name   = std::to_string(uploads) + " uploads: ";
        check(result.exact && result.finding.empty(),
              name + "every byte in order" + result.finding);
        // While they open, the parts change with every one that comes: the first has the whole ring.
        check(result.dropped <= 3 * ringFrames, name + "the ring hardly overflows" + said(result));
        // One that waited out a timer comes back to a part the others were using: a frame or two.
        check(result.droppedLater <= 5, name + "and next to never once they run" + said(result));
        check(result.pauseMoving < 200ms,
              name + "none waits for a retransmission timer once it moves" + said(result));
        check(result.timeouts == result.flightsLost,
              name + "every timer is a whole first flight's" + said(result));
        check(result.firstOctet < twoTimers,
              name + "and at most two of them in a row to move at all" + said(result));
        check(result.slowest > 0.8, name + "each has its part" + said(result));
        check(result.megabits > 33.0, name + "and the ring is kept busy" + said(result));
        // Nothing goes back on an upload for an acknowledgement to ride on: held, the sender waits for it.
        check(result.acksUnprompted * 50 < result.pureAcks,
              name + "its acknowledgements are not held (" + std::to_string(result.acksUnprompted)
                + " of " + std::to_string(result.pureAcks) + ")");
        // A Linux sender sends no segment larger than half the largest window it was offered.
        check(result.smallestSynWindow >= 2 * segmentPayload,
              name + "each handshake offers two segments at least ("
                + std::to_string(result.smallestSynWindow) + ")");
    }
}

// More uploads than the ring has frames: one segment each would overflow it, so they take turns - and none of them
// waits out its sender's retransmission backoff, as one did for seven seconds when each was offered a segment.
void moreUploadsThanFramesTakeTurns() {
    std::printf("more uploads than the ring has frames\n");
    for(std::size_t const uploads : std::array<std::size_t, 2>{12, 16}) {
        auto const result = upload<SharedSizing>(uploads, 0, 5s, 1);
        auto const name   = std::to_string(uploads) + " uploads: ";
        check(result.exact && result.finding.empty(),
              name + "every byte in order" + result.finding);
        check(result.droppedLater <= 5, name + "the ring next to never overflows" + said(result));
        check(result.timeoutsLater <= 2,
              name + "no retransmission timer runs out once they run" + said(result));
        // The first second is the handshakes': two segments each, and the first flights overflow the ring.
        check(result.pause < 300ms, name + "none waits long" + said(result));
        check(result.firstOctet < twoTimers,
              name + "at most two timers in a row to move at all" + said(result));
        check(result.pauseLater < 250ms, name + "nor for its turn once they run" + said(result));
        check(result.slowest > 0.6, name + "each has its turns" + said(result));
        check(result.slowestLater > 0.9,
              name + "and as many as the others once they run" + said(result));
        check(result.megabits > 30.0, name + "and the ring is kept busy" + said(result));
    }
}

// The windows were shut, and the part each may be offered when they open is less than the two segments a window
// update otherwise waits for.
void theUploadsGoOnWhenTheReaderDoes() {
    std::printf("a reader that stops for a second\n");
    auto const result = upload<SharedSizing>(8, 0, 5s, 1, true);
    check(result.exact && result.finding.empty(), "every byte in order" + result.finding);
    check(result.pauseMoving < 100ms, "all go on at once, not at a window probe" + said(result));
    check(result.droppedLater == 0,
          "and the windows that open again bring no more than the ring holds" + said(result));
    check(result.timeouts == result.flightsLost,
          "every timer is a whole first flight's" + said(result));
}

// Which octets the full ring drops while eight uploads open is decided by who comes when: another seed, another place
// in the ring. Whole first flights are lost with every one, and each waits for its sender's timer; what else is lost
// - in the middle of a flight, acknowledgements coming on, or at its end - is repaired without one.
void onlyWholeFirstFlightsWaitForATimer() {
    std::printf("eight uploads open, ten times\n");
    std::uint32_t lost     = 0;
    std::uint32_t cut      = 0;
    std::uint32_t timeouts = 0;
    for(std::uint64_t seed = 1; seed <= 10; ++seed) {
        auto const result = upload<SharedSizing>(8, 0, 1s, seed);
        auto const name   = "seed " + std::to_string(seed) + ": ";
        check(result.exact && result.finding.empty(),
              name + "every byte in order" + result.finding);
        check(result.pauseMoving < 200ms && result.timeouts == result.flightsLost,
              name + "no timer but for a first flight lost whole" + said(result));
        lost += result.flightsLost;
        cut += result.flightsCut;
        timeouts += result.timeouts;
    }
    check(lost != 0 && timeouts == lost,
          std::to_string(timeouts) + " timers, " + std::to_string(lost)
            + " first flights lost whole, " + std::to_string(cut) + " without their last segment");
}

// Eight echoes: a part of one segment each, used up by every segment that comes. Its acknowledgement waits for the
// application's turn, whose echo takes it along - sent at once, it was a frame of its own ahead of nearly every echo.
void theEchoesCarryTheAcknowledgements() {
    std::printf("eight echoes\n");
    auto const result = run<SharedSizing>({.echoes = 8}, 5s, 1);
    check(result.exact && result.finding.empty(), "every byte in order" + result.finding);
    check(result.dropped <= 3 * ringFrames, "the ring hardly overflows" + said(result));
    check(result.droppedLater <= 5, "and next to never once they run" + said(result));
    // While they open, one waits out a timer (seed 1, as without the held acknowledgements); never two in a row.
    check(result.pause < 250ms, "none waits for a second retransmission timer" + said(result));
    check(result.slowest > 0.8, "each has its part" + said(result));
    check(result.echoMegabits > 33.0, "and the ring is kept busy" + said(result));
    check(result.pureAcks * 20 < result.frames,
          "an acknowledgement goes along with the echo, not ahead of it ("
            + std::to_string(result.pureAcks) + " of " + std::to_string(result.frames)
            + " frames)");
}

// Four echoes: parts of two segments, the second of which uses the part up. Its acknowledgement waits for the echo as
// the one of a part of one segment does; sent at once, as for every second segment, each pair drew a frame of its own
// and the peer's next pair came ahead of the echo: more than a quarter of the frames. While one of them waits out a
// timer it does not answer, and the others' acknowledgements go at once: here for 0.2 s in the opening, 133 of 7587
// frames in all on the chip, 11 in 10 s where one that ever answered counts for good.
void fourEchoesCarryTheAcknowledgements() {
    std::printf("four echoes\n");
    using Ch390Like = ChipSizing<13312, 8, true>;
    for(bool const onAChip : {false, true}) {
        auto const result = onAChip ? run<Ch390Like>({.echoes = 4, .device = ch390.bus}, 5s, 1)
                                    : run<SharedSizing>({.echoes = 4}, 5s, 1);
        std::string const where = onAChip ? "on a chip: " : "";
        check(result.exact && result.finding.empty(),
              where + "every byte in order" + result.finding);
        check(result.pureAcks * 40 < result.frames,
              where + "an acknowledgement goes along with the echo, not ahead of it ("
                + std::to_string(result.pureAcks) + " of " + std::to_string(result.frames)
                + " frames)" + said(result));
    }
}

// More echoes than the ring has frames take turns like uploads, and the acknowledgement of a turn's segment goes at
// once: the next turn waits for it, and held for the application's turn, one of them went without for seconds.
void moreEchoesThanFramesTakeTurns() {
    std::printf("twelve echoes\n");
    auto const result = run<SharedSizing>({.echoes = 12}, 5s, 1);
    check(result.exact && result.finding.empty(), "every byte in order" + result.finding);
    check(result.timeoutsLater <= 2,
          "no retransmission timer runs out once they run" + said(result));
    check(result.pause < 300ms, "none waits for a second retransmission timer" + said(result));
    check(result.slowest > 0.6, "each has its turns" + said(result));
    check(result.echoMegabits > 30.0, "and the ring is kept busy" + said(result));
}

// Uploads that were answered once (a reply, a greeting) and then receive a long stream answered with nothing: their
// acknowledgement is held for the application's turn, and then it goes - not the delayed one's 40 ms later, a wait
// for every segment of a part of one.
void answeredUploadsGoOn() {
    std::printf("eight uploads answered once\n");
    auto const result = run<SharedSizing>({.answered = 8}, 5s, 1);
    check(result.exact && result.finding.empty(), "every byte in order" + result.finding);
    check(result.answeredMegabits > 33.0,
          "the ring is kept busy (" + std::to_string(result.answeredMegabits) + " Mbit/s)"
            + said(result));
    check(result.pause < 250ms, "none waits for a retransmission timer" + said(result));
}

// Four uploads and four downloads: the downloads receive acknowledgements only and have no part after a while. Their
// acknowledgements take places of the ring all the same, one for every second segment, and with ten places the uploads'
// parts leave none for them: some frames are dropped, and one upload waits out two timers in a row. While a peer with
// timestamps acknowledged only every third segment, the downloads - a send queue of 4096 octets, under three segments -
// waited for its delayed acknowledgement each time: 4.7 Mbit/s, few acknowledgements, 13 frames dropped and no second
// timer. Without timestamps the ring overflowed as it does now (228 frames in 10 s and 602 ms, the mean and the worst
// of 5 seeds; with them 155 and 602 ms).
//
// Several seeds: who waits out a timer while they open, and how often, is the seed's. Over the whole run the slowest
// has any part up to 0.96 of an even one (72 seeds), and after the first two seconds 0.89 at least. One to six runs
// of 40 wait for a third timer in a row, on five versions of the stack's rules, and no rule made it more: the median of
// five seeds was a draw of the seeds - three of the six among seeds 1 to 5 on one version, none of the six on another.
// Of 15 seeds in a row at most four were such runs; the check allows a third.
void uploadsBesideDownloads() {
    std::printf("four uploads beside four downloads\n");
    constexpr std::uint64_t seeds       = 15;
    std::uint64_t           thirdTimers = 0;
    for(std::uint64_t seed = 1; seed <= seeds; ++seed) {
        auto const result = run<SharedSizing>({.uploads = 4, .downloads = 4}, 5s, seed);
        auto const name   = "seed " + std::to_string(seed) + ": ";
        check(result.exact && result.finding.empty(),
              name + "every byte in order" + result.finding);
        check(result.dropped * 200 <= result.framesIn,
              name + "the ring drops less than one frame in 200 (of "
                + std::to_string(result.framesIn) + ")" + said(result));
        check(result.slowestLater > 0.8, name + "each has its part once they run" + said(result));
        check(result.megabits > 33.0, name + "the uploads move" + said(result));
        check(result.downMegabits > 33.0,
              name + "and the downloads do not wait for the peer's delayed acknowledgements"
                + said(result));
        if(result.pause >= 650ms) { ++thirdTimers; }
    }
    check(thirdTimers * 3 <= seeds,
          "in two runs of three at least none waits for a third retransmission timer ("
            + std::to_string(thirdTimers) + " of " + std::to_string(seeds) + " do)");
}

void aLoneUploadHasTheWholeRing() {
    std::printf("one upload\n");
    auto const alone  = upload<SharedSizing>(1, 0, 5s, 1);
    auto const before = upload<UnsharedSizing>(1, 0, 5s, 1);
    check(alone.megabits > before.megabits * 0.99, "as fast as without sharing" + said(alone));
    auto const beside = upload<SharedSizing>(1, 7, 5s, 1);
    check(beside.megabits > before.megabits * 0.95,
          "beside seven connections that are open and send nothing, too" + said(beside));
}

// Sixteen uploads whose SYNs all arrive at once into a ring of ten frames: six SYNs are dropped and come again after a
// second, into a ring the first flights fill. The turns leave room for two segments beside what is offered and given
// (giveTurns): what those that wait send - SYNs, zero-window probes, a first flight repeated after its timer as the
// two segments of handshakeOffer at once - finds the ring free. With no room kept, one of the sixteen moved nothing in
// ten seconds (seed 1); with one segment of room, as with seed 2 - its repeats dropped at every step of its backoff.
// With two, each has at least a quarter of an even share (seeds 1 to 3: 0.28 to 0.31; in the first five seconds one
// of them may still have moved nothing).
void sixteenOpenedAtOnce() {
    std::printf("sixteen uploads whose SYNs arrive at once\n");
    for(std::uint64_t const seed : {1U, 2U}) {
        auto const result = run<SharedSizing>({.uploads = 16, .together = true}, 10s, seed);
        auto const name   = "seed " + std::to_string(seed) + ": ";
        check(result.exact && result.finding.empty(),
              name + "every byte in order" + result.finding);
        check(result.slowest > 0.15,
              name + "every one of them moves, none left without a byte" + said(result));
    }
}

// Uploads from a peer of smaller segments than ours (SmallSegmentPeerSizing): a turn of one full segment of ours is
// two of its frames in a ring of frames, and giveTurns counts a turn in the frames the peer fills it with
// (ringTurn.largest). That rule itself is judged directly (test_tcp_ring_offer): what a run loses without it is the
// seed's, so this one says only that twelve such uploads run with next to no loss, seed after seed (24 of 24 seeds).
// Six to ten of them do not: a ring that counts frames drops some of theirs all the time (six and eight uploads: every
// one of 24 seeds, ten: 15 of them).
void aPeerOfSmallSegmentsTakesTurnsOfAsManyFrames() {
    std::printf("twelve uploads from a peer of 1228-octet segments\n");
    for(std::uint64_t seed = 1; seed <= 4; ++seed) {
        auto const result = run<SharedSizing, SmallSegmentPeerSizing>({.uploads = 12}, 5s, seed);
        auto const name   = "seed " + std::to_string(seed) + ": ";
        check(result.exact && result.finding.empty(),
              name + "every byte in order" + result.finding);
        check(result.droppedLater <= 5,
              name + "the ring next to never overflows once they run" + said(result));
        check(result.timeoutsLater <= 10,
              name + "and next to no retransmission timer runs out" + said(result));
    }
}

// Twelve uploads whose SYNs arrive together, into a backlog of eight. Its oldest half-opens, taken over by the newer
// SYNs while their ACKs were on the way, got a reset for those ACKs: four of twelve uploads ended at once on a board.
// The SYNs that do not fit are dropped, and come again.
void aBurstLargerThanTheBacklog() {
    std::printf("twelve SYNs at once into a backlog of eight\n");
    auto const result = run<SmallBacklogSizing>({.uploads = 12, .together = true}, 5s, 1);
    auto const counts = " (" + std::to_string(result.synsDropped) + " SYNs dropped, "
                      + std::to_string(result.halfOpensRecycled) + " half-opens taken over, "
                      + std::to_string(result.resetsSent) + " resets)";
    check(result.synsDropped != 0, "the SYNs that do not fit are dropped" + counts);
    check(result.halfOpensRecycled == 0 && result.resetsSent == 0,
          "no handshake under way is taken over, and none is reset" + counts);
    check(result.slowestLater > 0.5 && result.exact,
          "after the first two seconds every upload moves" + said(result));
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    if(argc > 1 && std::string_view{argv[1]} == "--table") {
        table(argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 5, argc > 3 ? argv[3] : "");
        return 0;
    }
    theUploadsShareTheRing();
    moreUploadsThanFramesTakeTurns();
    onlyWholeFirstFlightsWaitForATimer();
    theUploadsGoOnWhenTheReaderDoes();
    theEchoesCarryTheAcknowledgements();
    fourEchoesCarryTheAcknowledgements();
    moreEchoesThanFramesTakeTurns();
    uploadsBesideDownloads();
    answeredUploadsGoOn();
    aLoneUploadHasTheWholeRing();
    aBurstLargerThanTheBacklog();
    sixteenOpenedAtOnce();
    aPeerOfSmallSegmentsTakesTurnsOfAsManyFrames();
    return finish();
}

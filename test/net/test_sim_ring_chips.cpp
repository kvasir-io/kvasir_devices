// Several connections into the receive ring of a wired link chip (SimSharedRing.hpp): a W5500 or a CH390 behind its
// bus, with the loop its driver runs around it (SimChips.hpp, DeviceTime.hpp). First what the shared ring's rules do
// there, then the model by itself - the transmit memory, the wait for SEND_OK, the budgets, the command queue's cut
// chains - and against what the boards measured.
//
//   test_sim_ring_chips                                  the checks
//   test_sim_ring_chips --device [SEEDS] [LOAD] [CHIP]   1 to 20 uploads, downloads, echoes, the mixed load, the ring
//                                                 shared and not; the frames the server received and sent, pure
//                                                 acknowledgements, window updates, how far each echo's acknowledgement
//                                                 moved, the client's own acknowledgements; LOAD: only the rows whose
//                                                 name begins so; CHIP: one of them only (w5500, ch390)

#include "SimSharedRing.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace {

using namespace NetSim;
using namespace NetSim::SharedRing;

// The device table's rows: each chip with its ring shared and with a whole window to each.
void chipTable(std::uint64_t    seeds,
               std::string_view only,
               std::string_view chipOnly) {
    deviceTable(seeds, only, [&](NamedLoad const& load) {
        if(chipOnly.empty() || chipOnly == w5500.name) {
            deviceRow<ChipSizing<16384, 2, true>>(w5500, "shared", load, seeds);
            deviceRow<ChipSizing<16384, 2, false>>(w5500, "to each", load, seeds);
        }
        if(chipOnly.empty() || chipOnly == ch390.name) {
            deviceRow<ChipSizing<13312, 8, true>>(ch390, "shared", load, seeds);
            deviceRow<ChipSizing<13312, 8, false>>(ch390, "to each", load, seeds);
        }
    });
}

// Echoes beside connections that only take, uploads or ones greeted once: an echo whose acknowledgement waits has one
// pair of segments under way, not a second one while the first comes back, and what it gives up goes to those that
// never wait. So none waits beside them. The echoes together in Mbit/s, 10 s, mean of three seeds, as it is and with
// every echo waiting, whoever is beside it: three and an upload 14.1 and 12.2 on a CH390, 14.5 and 12.3 on a W5500; one
// and three uploads 6.9 and 6.8, 6.8 and 3.7. Beside ones greeted once, also where one that ever answered counts as one
// that answers: 14.8 and 12.9, 14.6 and 12.4; one beside three 7.3 and 6.8, 6.2 and 4.8.
void echoesKeepTheirPlaceBesideUploads() {
    std::printf("echoes beside connections that only take\n");
    using Ch390Like = ChipSizing<13312, 8, true>;
    using W5500Like = ChipSizing<16384, 2, true>;

    struct Case {
        char const* name;
        Load        load;
        double      ch390Least;
        double      w5500Least;
    };

    std::array<Case, 4> const cases{
      {
       {"three echoes, an upload", {.uploads = 1, .echoes = 3}, 13.1, 13.4},
       {"an echo, three uploads", {.uploads = 3, .echoes = 1}, 6.3, 5.6},
       {"three echoes, one greeted once", {.echoes = 3, .answered = 1}, 13.8, 13.5},
       {"an echo, three greeted once", {.echoes = 1, .answered = 3}, 6.7, 5.6},
       }
    };
    for(Case const& one : cases) {
        for(bool const largeRing : {false, true}) {
            Load what                = one.load;
            what.device              = largeRing ? w5500.bus : ch390.bus;
            auto const        result = largeRing ? run<W5500Like, RoomyPeerSizing>(what, 5s, 1)
                                                 : run<Ch390Like, RoomyPeerSizing>(what, 5s, 1);
            std::string const name
              = std::string{one.name} + (largeRing ? ", a W5500: " : ", a CH390: ");
            check(result.exact && result.finding.empty(),
                  name + "every byte in order" + result.finding);
            check(result.echoMegabits > (largeRing ? one.w5500Least : one.ch390Least),
                  name + "the echoes keep what they move" + said(result));
        }
    }
}

// While an acknowledgement waits nothing new is offered, and what goes with the answer is the part it was: once they
// run, the echoes, or an upload and an echo, are promised seven of a CH390's eight frames, never the last.
void theWaitPromisesNoMore() {
    std::printf("what is promised while acknowledgements wait\n");
    using Ch390Like = ChipSizing<13312, 8, true>;
    for(bool const mixed : {false, true}) {
        for(std::uint64_t seed = 1; seed <= 3; ++seed) {
            Load const        load   = mixed ? Load{.uploads = 1, .echoes = 1, .device = ch390.bus}
                                             : Load{.echoes = 4, .device = ch390.bus};
            auto const        result = run<Ch390Like>(load, 5s, seed);
            std::string const name   = (mixed ? "an upload and an echo" : "four echoes")
                                     + (", seed " + std::to_string(seed) + ": ");
            check(result.offeredLater <= 7 * segmentPayload,
                  name + "seven frames at most (" + std::to_string(result.offeredLater) + " octets)"
                    + said(result));
            check(result.droppedLater == 0, name + "none lost once they run" + said(result));
        }
    }
}

// Four uploads in requests of 64 KiB, each answered with an octet once it is whole: of a request's pairs one waits for
// an answer. Waiting for all of them, or for a while after each answer, they would stand still for passes of the
// device's own where nothing comes to take the acknowledgement along.
void longRequestsGoOn() {
    std::printf("four uploads, each 64 KiB answered\n");
    using Ch390Like = ChipSizing<13312, 8, true>;
    auto const once = run<Ch390Like>({.answered = 4, .device = ch390.bus}, 5s, 1);
    auto const each
      = run<Ch390Like>({.answered = 4, .answerEvery = 65536, .device = ch390.bus}, 5s, 1);
    check(each.exact && each.finding.empty(), "every byte in order" + each.finding);
    check(each.answeredMegabits > once.answeredMegabits * 0.97,
          "they move as much as those answered once (" + std::to_string(each.answeredMegabits)
            + " and " + std::to_string(once.answeredMegabits) + " Mbit/s)" + said(each));
}

// Where what they answer cannot take an acknowledgement along: requests of four segments, answered when they are whole,
// and uploads that send an octet every millisecond - nothing the connection sees tells that from an answer. The rule
// costs them 2 % at most; with it and without, 10 s, mean of three seeds: requests 30.93 and 30.90 Mbit/s on a CH390,
// 32.33 and 32.96 on a W5500, statuses 30.38 and 30.58, 32.65 and 32.71.
void whatNoAnswerCarriesGoesOn() {
    std::printf("four senders whose answers carry little\n");
    using Ch390Like = ChipSizing<13312, 8, true>;
    using W5500Like = ChipSizing<16384, 2, true>;
    for(bool const statuses : {false, true}) {
        for(bool const largeRing : {false, true}) {
            Load what   = statuses
                          ? Load{.answered = 4, .statusEvery = 1ms}
                          : Load{.answered = 4, .answerEvery = 4 * segmentPayload, .asks = true};
            what.device = largeRing ? w5500.bus : ch390.bus;
            auto const result
              = largeRing ? run<W5500Like>(what, 5s, 1) : run<Ch390Like>(what, 5s, 1);
            std::string const name
              = std::string{statuses ? "a status a millisecond" : "requests of four segments"}
              + (largeRing ? ", a W5500: " : ", a CH390: ");
            check(result.exact && result.finding.empty(),
                  name + "every byte in order" + result.finding);
            double const least = largeRing ? 31.7 : 29.7;
            check(result.megabits + result.answeredMegabits > least,
                  name + "they go on (" + std::to_string(result.megabits + result.answeredMegabits)
                    + " Mbit/s)" + said(result));
        }
    }
}

// On a simulated chip (DeviceTime.hpp), where the device's own time counts: an acknowledgement held for the
// application's turn on an upload made its sender wait - on the boards four uploads beside four downloads moved a
// third less (-36 % on both chips; their part of the bus 38 % not held, 25 % held). Here, the downloads' client
// acknowledging every segment as the boards' PC does, the uploads' part is 34 % when not held, and 31 % held (they
// move -7 %, on the CH390 -16 %; -21 and -25 % while a device acknowledged only every third segment with timestamps; a
// second opinion, the boards judge it). The hold alone no longer shows here: one that waits for no turn goes with the
// next pass (Tcp::heldForNoTurn); the CH390's ring then overflows (theOffersOutlastTheHandshakesRoundTrip). Where the
// connections answer, the same hold is what lets eight echoes move as one does: without it each segment drew an
// acknowledgement of its own, a frame more on the bus (+17 % on the W5500 board for holding).
void onAChip() {
    std::printf("on a chip with a bus of its own\n");
    using W5500Like = ChipSizing<16384, 2, true>;
    auto const beside
      = run<W5500Like, AckEachPeerSizing>({.uploads = 4, .downloads = 4, .device = w5500.bus},
                                          5s,
                                          1);
    auto const upShare = beside.megabits / (beside.megabits + beside.downMegabits);
    check(upShare > 0.3,
          "four uploads beside four downloads keep their part of the bus ("
            + std::to_string(static_cast<int>(upShare * 100)) + " % of it)" + said(beside));
    auto const one   = run<W5500Like>({.echoes = 1, .device = w5500.bus}, 5s, 1);
    auto const eight = run<W5500Like>({.echoes = 8, .device = w5500.bus}, 5s, 1);
    check(eight.echoMegabits > one.echoMegabits * 0.9,
          "eight echoes move as much as one" + said(eight) + " against" + said(one));
    // Twelve uploads into a ring of ten frames take turns. The acknowledgement of a turn's segment rides on the next
    // turn's window update: sent at once, it was a frame of its own beside every turn's, two frames for each segment,
    // and twelve uploads moved a fifth less than eight (on the boards too, both chips).
    auto const eightUp = run<W5500Like>({.uploads = 8, .device = w5500.bus}, 5s, 1);
    auto const twelveUp
      = run<W5500Like>({.uploads = 12, .together = true, .device = w5500.bus}, 5s, 1);
    auto const sentFor = " (" + std::to_string(twelveUp.frames) + " frames sent for "
                       + std::to_string(twelveUp.framesIn) + " received)";
    check(twelveUp.frames * 10 < twelveUp.framesIn * 11,
          "twelve uploads taking turns: a frame sent for each segment, not two" + sentFor);
    check(twelveUp.megabits > eightUp.megabits * 0.92,
          "and they move as much as eight" + said(twelveUp) + " against" + said(eightUp));
}

// On a ring of ten frames (a W5500's) four uploads have parts of two segments, and keep the ring busy between them:
// each part acknowledged every second segment, as RFC 5681 section 4.2 has it - one by one, the bus carried twice the
// acknowledgements and the uploads moved a tenth less.
void aRingOfTenFramesIsAcknowledgedEverySecondSegment() {
    std::printf("four uploads into a W5500's ring\n");
    using W5500Like  = ChipSizing<16384, 2, true>;
    auto const wired = run<W5500Like>({.uploads = 4, .together = true, .device = w5500.bus}, 5s, 1);
    check(wired.frames * 10 < wired.framesIn * 6,
          "four uploads into a ring of ten frames: an acknowledgement for every second segment ("
            + std::to_string(wired.frames) + " frames sent for " + std::to_string(wired.framesIn)
            + " received)");
}

// Room offered again to a connection that had used up its part counts until its octets come, for a round trip's
// timeout and tcpDelayedAck at least (Tcp::offeredAgain). A connection that only receives knows the round trip of its
// handshake, before the load: with no floor, the offers to four uploads beside four downloads ran out before their
// octets came, the others were given larger parts in their place, and the ring overflowed - on a CH390 whose downloads'
// client acknowledges every segment 228 frames dropped in three runs of 10 s instead of 27. Three runs: one alone says
// little (seed 2: 46 instead of 8, seed 3: 127 instead of 6). What is left is not offers but the downloads'
// acknowledgements: each takes room of the ring that no window counts.
void theOffersOutlastTheHandshakesRoundTrip() {
    std::printf("room offered again counts longer than the handshake's round trip\n");
    using Ch390Like       = ChipSizing<13312, 8, true>;
    std::uint32_t dropped = 0;
    std::string   runs;
    for(std::uint64_t seed = 1; seed <= 3; ++seed) {
        auto const beside = run<Ch390Like, AckEachPeerSizing>(
          {.uploads = 4, .downloads = 4, .device = ch390.bus, .segment = ch390.segment},
          10s,
          seed);
        dropped += beside.dropped;
        runs += said(beside);
    }
    check(dropped <= 120,
          "four uploads beside four downloads on a CH390: the ring drops 120 frames in three runs "
          "of 10 s at most ("
            + std::to_string(dropped) + ")" + runs);
}

// The chip's transmit memory (DeviceTime.hpp, DeviceSpec::txFrames): two frames, the one on the line and one written
// behind it; a third waits on the bus until the first is out, and the driver looks at the chip's status meanwhile.
// On the chips of SimChips.hpp full frames never fill it: their buses are slower than their lines (128 and 160 ns an
// octet against 80 at 100 Mbit/s), so a frame is out before the next is written. Only a short frame written behind a
// full one can find both places taken (the device table's "tx waits": about one frame in a hundred on two-way loads).
void theTransmitMemory() {
    std::printf("the chip's transmit memory\n");
    std::vector<std::byte> const full(1514);
    FineClock::reset();
    auto const start = FineClock::now();
    // A bus of 1 ns an octet in front of a 100 Mbit/s line: a full frame is written in 1 us (the clock's grain) and
    // takes 123 us on the line with its preamble, check sequence and gap.
    Device<FineClock> fast{
      DeviceSpec{.byteTime = 1ns, .txFrames = 2, .lineByteTime = 80ns, .perTxPoll = 7us}
    };
    for(int i = 0; i < 3; ++i) { fast.write(start, full); }
    auto const outBy = [&](std::chrono::microseconds at) {
        std::size_t count = 0;
        fast.flush(start + at, [&](std::span<std::byte const>) { ++count; });
        return count;
    };
    auto const first  = outBy(123us);
    auto const second = outBy(124us);
    check(
      first == 1 && second == 1,
      "the first frame is on the line at once, the second when the first is out (123 us of line)");
    check(outBy(246us) == 0 && outBy(247us) == 1,
          "the third behind the second, on the line one frame later");
    check(
      fast.txWaits() == 1 && fast.txWaited() == 122us && fast.freeAt() - start == 132us,
      "the third waited on the bus for room until the first was out, and the status read after ("
        + std::to_string(fast.txWaits()) + " waits, "
        + std::to_string(
          std::chrono::duration_cast<std::chrono::microseconds>(fast.txWaited()).count())
        + " us; the bus free after "
        + std::to_string(
          std::chrono::duration_cast<std::chrono::microseconds>(fast.freeAt() - start).count())
        + " us)");
    for(auto const& chip : {w5500, ch390}) {
        Device<FineClock> device{chip.bus};
        for(int i = 0; i < 32; ++i) { device.write(start, full); }
        check(chip.bus.byteTime > chip.bus.lineByteTime && device.txWaits() == 0,
              std::string{chip.name}
                + ": 32 full frames written at once never wait for the transmit memory");
    }
}

// The microseconds from `start` to `at`, as text for a check's message.
std::string microsAfter(FineClock::time_point start,
                        FineClock::time_point at) {
    return std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(at - start).count())
         + " us";
}

// The W5500 sends a frame only once the SEND before it is complete (datasheet Sn_CR SEND, Sn_IR SEND_OK): its driver
// writes the next frame's octets behind the one on the line, then reads Sn_TX_RD until that one is out (W5500_raw.hpp
// txCheckSent) - bus time spent waiting (DeviceSpec::sendWait, SendWait::spin). A full frame takes longer on a bus of
// 128 ns an octet than on the line (80), so only a short frame behind a full one - an acknowledgement behind data -
// waits.
void theSendOkWait() {
    std::printf("the SEND_OK wait\n");
    std::vector<std::byte> const full(1514);
    std::vector<std::byte> const shortFrame(60);
    FineClock::reset();
    auto const        start = FineClock::now();
    DeviceSpec const  fastBus{.byteTime     = 1ns,
                              .lineByteTime = 80ns,
                              .perTxPoll    = 7us,
                              .sendWait     = SendWait::spin};
    Device<FineClock> waits{fastBus};
    waits.write(start, full);
    waits.write(start, shortFrame);
    // The full frame: written in 1 us, then 123 us on the line (preamble, check sequence and gap with it).
    check(waits.sendOkWaits() == 1 && waits.sendOkWaited() == 123us
            && waits.freeAt() - start == 131us,
          "a frame written behind one on the line waits on the bus for its SEND_OK, then a status "
          "read ("
            + std::to_string(waits.sendOkWaits()) + " waits, the bus free after "
            + microsAfter(start, waits.freeAt()) + ")");
    std::size_t out = 0;
    waits.flush(start + 130us, [&](std::span<std::byte const>) { ++out; });
    std::size_t const byTheWait = out;
    waits.flush(start + 131us, [&](std::span<std::byte const>) { ++out; });
    check(byTheWait == 1 && out == 2, "and it is sent when its wait is over, not before");
    waits.write(start + 500us, shortFrame);
    check(waits.sendOkWaits() == 1, "a frame written when the one before is out does not wait");
    DeviceSpec noWait = fastBus;
    noWait.sendWait   = SendWait::none;
    Device<FineClock> pipelined{noWait};
    pipelined.write(start, full);
    pipelined.write(start, shortFrame);
    check(pipelined.sendOkWaits() == 0 && pipelined.freeAt() - start == 1us,
          "without it the frame is taken at once (the bus free after "
            + microsAfter(start, pipelined.freeAt()) + ")");
    // The CH390's driver reads TCR after writing a frame, and while TXREQ is set (the one before still going out)
    // leaves the frame's chain for the next pass (Ch390Raw.hpp txCheckRequest): no bus time waiting, but the pass
    // starts nothing more, and the frame goes out only from a later pass.
    DeviceSpec heldSpec = fastBus;
    heldSpec.sendWait   = SendWait::nextPass;
    Device<FineClock> held{heldSpec};
    (void)held.begin(start);
    held.write(start, full);
    held.write(start, shortFrame);
    check(held.sendOkWaits() == 1 && held.freeAt() - start == 1us && !held.mayStart(),
          "a frame held for the next pass costs no bus time, and the pass starts nothing more (the "
          "bus free "
          "after "
            + microsAfter(start, held.freeAt()) + ")");
    check(held.refuseWrite(), "and refuses the next write: it stays staged with the driver");
    held.passed(start + 1us);
    std::size_t sent  = 0;
    auto const  count = [&](std::span<std::byte const>) { ++sent; };
    (void)held.begin(start + 50us);
    held.flush(start + 200us, count);
    check(sent == 1 && !held.mayStart(),
          "a pass that finds the one before still going out sends nothing and starts nothing");
    held.passed(start + 57us);
    (void)held.begin(start + 130us);
    held.flush(start + 136us, count);
    std::size_t const beforeItsTime = sent;
    held.flush(start + 137us, count);
    check(beforeItsTime == 1 && sent == 2 && held.mayStart(),
          "the first pass after it is out sends it, after its status read");
    Device<FineClock> chip{w5500.bus};
    for(int i = 0; i < 8; ++i) { chip.write(start, full); }
    check(chip.sendOkWaits() == 0,
          "w5500: full frames never wait, the bus is slower than the line");
    chip.write(start, shortFrame);
    check(chip.sendOkWaits() == 1 && chip.sendOkWaited() > 30us,
          "w5500: a short frame behind a full one waits for it ("
            + std::to_string(
              std::chrono::duration_cast<std::chrono::microseconds>(chip.sendOkWaited()).count())
            + " us)");
}

// A frame for the budget checks: an Ethernet header's worth of octets.
struct StagedLink {
    struct Frame {
        std::vector<std::byte> octets;

        [[nodiscard]] std::span<std::byte const> data() const { return octets; }
    };

    struct Stage {
        std::vector<Frame> frames;

        [[nodiscard]] Frame* front() { return frames.empty() ? nullptr : &frames.front(); }

        void pop() { frames.erase(frames.begin()); }
    };

    Stage       txStage{};
    std::size_t shown{};

    void observer(std::span<std::byte const> /* frame */,
                  bool /* out */) {
        ++shown;
    }
};

// The board's loop around the chip (W5500_raw.hpp and Ch390Raw.hpp poll()): frames staged before the pass are sent
// first, then the ring is read in batches, while the pass's chip work is under its budget (2 ms there); what is left
// waits for the next pass, behind the application's turn. The W5500 gives the ring's room back once a batch, when
// its driver writes Sn_RX_RD and RECV (datasheet Sn_CR RECV).
void theLoopAroundTheChip() {
    std::printf("the loop around the chip\n");
    std::vector<std::byte> const frame(100);
    std::array<std::byte, 2048>  into{};
    FineClock::reset();
    auto const       start = FineClock::now();
    DeviceSpec const slow{.perRead = 300us, .perWrite = 600us, .readBatch = 2, .passBudget = 1ms};
    {
        Device<FineClock> device{slow};
        for(int i = 0; i < 8; ++i) { device.arrive(frame); }
        check(device.take(start, into) == std::nullopt, "nothing is read outside a pass");
        (void)device.begin(start);
        int first = 0;
        while(device.take(start, into)) { ++first; }
        check(first == 4 && device.leftToNext() == 1,
              "a pass reads batch after batch until its budget is spent: 4 frames of 300 us under "
              "1 ms ("
                + std::to_string(first) + ")");
        check(device.refuseWrite() && device.leftToNext() == 2,
              "and starts no write after it: the frame stays with the driver");
        device.passed(start);
        check(!device.refuseWrite(), "outside a pass a write is taken");
        auto const next = device.freeAt();
        check(next - start == 1200us && device.begin(next),
              "the next pass begins when the bus is free (" + microsAfter(start, next) + ")");
        int second = 0;
        while(device.take(next, into)) { ++second; }
        check(second == 4, "and reads the rest (" + std::to_string(second) + ")");
    }
    {
        DeviceSpec unbounded = slow;
        unbounded.passBudget = {};
        Device<FineClock> device{unbounded};
        for(int i = 0; i < 8; ++i) { device.arrive(frame); }
        (void)device.begin(start);
        int read = 0;
        while(device.take(start, into)) { ++read; }
        check(read == 2 && !device.refuseWrite(),
              "without a budget a pass reads one batch, and writes what it has ("
                + std::to_string(read) + " read)");
    }
    {
        DeviceSpec first = slow;
        first.sendFirst  = true;
        Device<FineClock> device{first};
        constexpr int     descriptor
          = -2;   // no descriptor of the wire's: sendFirst writes only to the device
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
        StagedLink link;
        link.txStage.frames.resize(3, StagedLink::Frame{frame});
        (void)device.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        check(
          device.sentFirst() == 2 && link.shown == 2 && link.txStage.frames.size() == 1,
          "staged frames go out before the pass reads, while the budget lasts: 2 of 3 at 600 us ("
            + std::to_string(device.sentFirst()) + ")");
        device.arrive(frame);
        check(device.take(start, into) == std::nullopt && device.leftToNext() == 2,
              "and the pass, its budget spent on them, reads nothing");
        errno            = 0;
        auto const wrote = DeviceIo<FineClock, MemoryIo>::write(descriptor, frame);
        check(wrote == -1 && errno == EAGAIN && device.leftToNext() == 3,
              "and refuses the link's write for now (EAGAIN): the frame stays staged");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
        Device<FineClock> later{slow};
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, later);
        (void)later.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        check(later.sentFirst() == 0 && link.txStage.frames.size() == 1,
              "a device that does not send first leaves them to the link");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
    }
    {
        // A ring of three frames' room, read in batches of two.
        DeviceSpec batch     = slow;
        batch.passBudget     = {};
        batch.ringBytes      = 3 * frame.size();
        DeviceSpec atEnd     = batch;
        atEnd.freeAtBatchEnd = true;
        Device<FineClock> perFrame{batch};
        Device<FineClock> perBatch{atEnd};
        for(auto* device : {&perFrame, &perBatch}) {
            for(int i = 0; i < 3; ++i) { device->arrive(frame); }
            (void)device->begin(start);
            (void)device->take(start, into);
            device->arrive(frame);
        }
        check(perFrame.ringDrops() == 0 && perBatch.ringDrops() == 1,
              "the W5500's ring has the room of a frame read back only when its batch is over ("
                + std::to_string(perBatch.ringDrops()) + " dropped; per frame "
                + std::to_string(perFrame.ringDrops()) + ")");
        (void)perBatch.take(start, into);
        perBatch.arrive(frame);
        check(perBatch.ringDrops() == 1 && perBatch.ringHeld() == 2 * frame.size(),
              "and has it back after the batch: the next frame fits");
    }
    {
        // A batch of six the budget cuts after four goes on in the next pass for its last two, and only then gives
        // the room of all six back.
        DeviceSpec cut     = slow;
        cut.readBatch      = 6;
        cut.ringBytes      = 8 * frame.size();
        cut.freeAtBatchEnd = true;
        Device<FineClock> device{cut};
        for(int i = 0; i < 8; ++i) { device.arrive(frame); }
        (void)device.begin(start);
        int first = 0;
        while(device.take(start, into)) { ++first; }
        device.passed(start);
        auto const next = device.freeAt();
        (void)device.begin(next);
        (void)device.take(next, into);
        auto const heldWithin = device.ringHeld();
        (void)device.take(next, into);
        check(
          first == 4 && heldWithin == 8 * frame.size() && device.ringHeld() == 2 * frame.size(),
          "a batch cut by the budget goes on in the next pass, and its room comes back at its end ("
            + std::to_string(device.ringHeld() / frame.size()) + " frames held after it)");
    }
    {
        // A batch that finds the ring empty is over there: the driver commits what it read (W5500_raw.hpp
        // rxHaveFrame, the received size used up).
        DeviceSpec early     = slow;
        early.passBudget     = {};
        early.readBatch      = 4;
        early.freeAtBatchEnd = true;
        Device<FineClock> device{early};
        device.arrive(frame);
        (void)device.begin(start);
        (void)device.take(start, into);
        auto const heldWithin = device.ringHeld();
        auto const none       = device.take(start, into);
        check(heldWithin == frame.size() && !none && device.ringHeld() == 0,
              "a batch that empties the ring ends there, and its room is back");
    }
}

// The drivers' command queue (W5500_raw.hpp and Ch390Raw.hpp processCommandQ): the chip's work comes in chains - a
// receive batch, a transmit chain of a few frames - and one call of the queue works on a chain for 1 ms at most; the
// pass's 2 ms are asked only before a chain starts (their poll()'s `while`). A chain cut goes on first in the next
// pass, after the application's turn, and the pass that cut it starts nothing more (DeviceSpec::chainCut, txChain).
void theChainCut() {
    std::printf("the chain cut\n");
    std::vector<std::byte> const frame(100);
    std::array<std::byte, 2048>  into{};
    FineClock::reset();
    auto const       start = FineClock::now();
    DeviceSpec const chained{.perRead        = 300us,
                             .perWrite       = 300us,
                             .ringBytes      = 10 * 100,
                             .readBatch      = 8,
                             .passBudget     = 2ms,
                             .sendFirst      = true,
                             .freeAtBatchEnd = true,
                             .chainCut       = 1ms};
    {
        Device<FineClock> device{chained};
        for(int i = 0; i < 8; ++i) { device.arrive(frame); }
        (void)device.begin(start);
        int first = 0;
        while(device.take(start, into)) { ++first; }
        check(
          first == 4 && device.chainsCut() == 1 && device.ringHeld() == 8 * frame.size(),
          "a batch of 8 frames of 300 us is cut after 1 ms, 4 frames, and keeps the room it read ("
            + std::to_string(first) + " read)");
        check(device.refuseWrite() && !device.mayStart(),
              "and the pass, its driver busy with the chain, starts no write under its 2 ms");
        device.passed(start);
        auto const next = device.freeAt();
        (void)device.begin(next);
        check(device.refuseWrite(),
              "the next pass goes on with the batch before it writes what is staged");
        // The fourth frame's last 200 us were past the call's 1 ms: the next call does them first, and has 800 us
        // left for the chain (the drivers cut between steps, not between frames).
        int second = 0;
        while(device.take(next, into)) { ++second; }
        check(second == 3 && device.ringHeld() == 8 * frame.size() && device.chainsCut() == 2
                && device.driverChainCuts() == 2,
              "it has only what the fourth frame left of its 1 ms: 3 frames, cut again, the room "
              "still held ("
                + std::to_string(second) + " read, " + std::to_string(device.driverChainCuts())
                + " cut)");
        device.passed(next);
        auto const third = device.freeAt();
        (void)device.begin(third);
        int last = 0;
        while(device.take(third, into)) { ++last; }
        check(
          last == 1 && device.ringHeld() == 0 && device.driverChainCuts() == 2,
          "the third reads the batch's last inside its 1 ms (100 us carried, 300 us its own) and "
          "has the room back ("
            + std::to_string(last) + " read, " + std::to_string(device.driverChainCuts())
            + " cut)");
        check(!device.refuseWrite(), "then a chain of writes may start, under the pass's budget");
    }
    {
        // A chain the cut does not stop - its frames are over - but whose last frame ends past it: the drivers' call
        // ends there with the chain's last steps queued, a cut as they count them; one inside the cut is none.
        DeviceSpec four = chained;
        four.readBatch  = 4;
        for(int const frames : {3, 4}) {
            Device<FineClock> device{four};
            for(int i = 0; i < frames; ++i) { device.arrive(frame); }
            (void)device.begin(start);
            int read = 0;
            while(device.take(start, into)) { ++read; }
            // The call that crossed its 1 ms left the batch's last steps queued: its pass starts nothing more.
            bool const passOver = device.refuseWrite();
            device.passed(start);
            auto const want = frames == 4 ? 1U : 0U;
            check(read == frames && device.chainsCut() == 0 && device.driverChainCuts() == want
                    && passOver == (frames == 4),
                  "a batch of " + std::to_string(frames) + " frames of 300 us runs to its end: "
                    + std::to_string(device.driverChainCuts())
                    + " cut as the drivers count, and a pass that crossed the 1 ms writes nothing after it");
        }
    }
    {
        // A ring freed as it is read (the CH390's) carries the batch's count, not its room. Twelve frames: a batch that
        // started over would go on with its chain and be cut in the third pass before the last.
        DeviceSpec perFrame     = chained;
        perFrame.ringBytes      = 12 * frame.size();
        perFrame.freeAtBatchEnd = false;
        Device<FineClock> device{perFrame};
        for(int i = 0; i < 12; ++i) { device.arrive(frame); }
        (void)device.begin(start);
        while(device.take(start, into)) {}
        device.passed(start);
        auto const next = device.freeAt();
        (void)device.begin(next);
        int second = 0;
        while(device.take(next, into)) {
            if(++second > 8) { break; }
        }
        device.passed(next);
        auto const third = device.freeAt();
        (void)device.begin(third);
        int last = 0;
        while(device.take(third, into)) {
            if(++last > 8) { break; }
        }
        check(second == 3 && last == 5 && device.ringHeld() == 0,
              "a batch cut after 4 reads 3 more in the next pass, its last in the one after, then "
              "the last 4 as a new batch ("
                + std::to_string(second) + ", " + std::to_string(last) + " read)");
    }
    {
        // The 1 ms ends a call in a frame's octets: the master goes on with them while the application has its turn
        // (perPass, 150 us here) and the next call waits only for what is left of them, then does the frame's own
        // steps. Frames of 400 us of octets and 50 us of steps: the third crosses 300 us into its octets, 150 + 50 us
        // are carried; the fifth 50 us into its octets, only its 50 us of steps.
        // With 80 us of steps the fifth carries 20 + 80 us, and the seventh, the batch's last, ends its steps past
        // the third call's 1 ms: a cut more.
        for(auto const steps : {50us, 80us}) {
            unsigned const cuts   = steps == 50us ? 2U : 3U;
            DeviceSpec     octets = chained;
            octets.byteTime       = 4us;
            octets.perRead        = steps;
            octets.perPass        = 150us;
            Device<FineClock> device{octets};
            for(int i = 0; i < 7; ++i) { device.arrive(frame); }
            std::vector<int> reads;
            auto             at = start;
            for(int pass = 0; pass < 4 && device.ringHeld() != 0; ++pass) {
                (void)device.begin(at);
                int read = 0;
                while(device.take(at, into)) { ++read; }
                reads.push_back(read);
                device.passed(at);
                at = device.freeAt();
            }
            check(reads == std::vector<int>{3, 2, 2} && device.driverChainCuts() == cuts,
                  "a batch of 7 frames of 400 us of octets and " + std::to_string(steps.count())
                    + " us of steps: 3, 2 and 2 a pass, " + std::to_string(cuts) + " cuts ("
                    + std::to_string(reads.size()) + " passes, "
                    + std::to_string(device.driverChainCuts()) + " cut)");
        }
    }
    {
        // A frame's steps longer than 1 ms fill the next call whole: a cut as the drivers count them, and that pass
        // starts nothing. Two frames of 2.4 ms: the queue's calls end at 1, 2, 3 and 4 ms with the chain open. Of 3.4
        // ms: a call filled leaves the rest to the one after (2.4, 1.4, 0.4 ms), the second frame starts in the
        // fourth pass, 6 cuts.
        struct Slow {
            std::chrono::microseconds steps;
            std::vector<int>          reads;
            std::uint32_t             cuts;
        };

        for(auto const& want :
            {
              Slow{2400us, {1, 0, 1, 0, 0, 0, 0}, 4},
              Slow{3400us, {1, 0, 0, 1, 0, 0, 0}, 6}
        })
        {
            DeviceSpec slow = chained;
            slow.perRead    = want.steps;
            slow.readBatch  = 2;
            Device<FineClock> device{slow};
            for(int i = 0; i < 2; ++i) { device.arrive(frame); }
            std::vector<int> reads;
            auto             at = start;
            for(int pass = 0; pass < 7; ++pass) {
                (void)device.begin(at);
                int read = 0;
                while(device.take(at, into)) { ++read; }
                reads.push_back(read);
                device.passed(at);
                at = device.freeAt();
            }
            check(reads == want.reads && device.driverChainCuts() == want.cuts,
                  "two frames of " + std::to_string(want.steps.count())
                    + " us of steps: the second read in pass "
                    + std::to_string(want.reads[2] == 1 ? 3 : 4) + ", " + std::to_string(want.cuts)
                    + " cuts (" + std::to_string(device.driverChainCuts()) + ")");
        }
    }
    {
        // The same when the frame that crossed was its chain's last: the chain is over, but its last steps fill the
        // next call, and a frame that came meanwhile waits for the pass after.
        DeviceSpec slow = chained;
        slow.perRead    = 2400us;
        slow.readBatch  = 1;
        Device<FineClock> device{slow};
        device.arrive(frame);
        std::vector<int> reads;
        auto             at = start;
        for(int pass = 0; pass < 3; ++pass) {
            (void)device.begin(at);
            int read = 0;
            while(device.take(at, into)) { ++read; }
            reads.push_back(read);
            device.passed(at);
            if(pass == 0) { device.arrive(frame); }
            at = device.freeAt();
        }
        check(
          reads == std::vector<int>{1, 0, 1},
          "a chain's last frame of 2.4 ms: the next pass starts no new chain, the one after reads ("
            + std::to_string(reads[1]) + " read in the second pass)");
    }
    {
        // Without the cut a chain started under the budget runs on to its end; the next waits for the next pass.
        DeviceSpec whole = chained;
        whole.chainCut   = std::chrono::hours{1};
        whole.passBudget = 1ms;
        Device<FineClock> device{whole};
        for(int i = 0; i < 10; ++i) { device.arrive(frame); }
        (void)device.begin(start);
        int read = 0;
        while(device.take(start, into)) { ++read; }
        check(read == 8 && device.leftToNext() == 1 && device.chainsCut() == 0,
              "the budget is asked before a chain, not before each frame: a batch started at 0 "
              "reads its 8 "
              "frames, 2.4 ms ("
                + std::to_string(read) + ")");
    }
    constexpr int descriptor
      = -4;   // no descriptor of the wire's: sendFirst writes only to the device
    {
        DeviceSpec writes = chained;
        writes.readBatch  = 1;
        Device<FineClock> device{writes};
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
        StagedLink link;
        link.txStage.frames.resize(6, StagedLink::Frame{frame});
        (void)device.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        device.arrive(frame);
        check(device.sentFirst() == 4 && device.chainsCut() == 1 && !device.take(start, into),
              "a transmit chain is cut after 1 ms too, and the pass reads nothing after it ("
                + std::to_string(device.sentFirst()) + " sent)");
        check(link.txStage.frames.size() == 3 && link.shown == 3,
              "the frame the 1 ms ended in stays staged with the two behind it ("
                + std::to_string(link.txStage.frames.size()) + " staged)");
        device.passed(start);
        auto const next = device.freeAt();
        (void)device.begin(next);
        auto const before = device.take(next, into);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        auto const after = device.take(next, into);
        check(!before && device.sentFirst() == 6 && after,
              "the next pass writes the chain's last two before it reads");
        check(link.txStage.frames.empty() && link.shown == 6,
              "and each frame leaves the staging once (" + std::to_string(link.shown) + " shown)");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
    }
    {
        DeviceSpec shortChains = chained;
        shortChains.chainCut   = std::chrono::hours{1};
        shortChains.passBudget = 1ms;
        shortChains.txChain    = 2;
        Device<FineClock> device{shortChains};
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
        StagedLink link;
        link.txStage.frames.resize(6, StagedLink::Frame{frame});
        (void)device.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        check(device.sentFirst() == 4,
              "a transmit chain ends after its txChain frames: two chains of 2 start under 1 ms, "
              "the third not ("
                + std::to_string(device.sentFirst()) + " sent)");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
    }
    {
        // The CH390's frame held behind TXREQ holds its chain: the next pass sends it, and its chain goes on before
        // anything is read.
        DeviceSpec held   = chained;
        held.byteTime     = 1ns;
        held.perRead      = 1us;
        held.perWrite     = 1us;
        held.lineByteTime = 80ns;
        held.sendWait     = SendWait::nextPass;
        Device<FineClock> device{held};
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
        StagedLink link;
        link.txStage.frames.resize(2, StagedLink::Frame{std::vector<std::byte>(1514)});
        (void)device.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        check(link.txStage.frames.size() == 1 && link.shown == 1,
              "a frame written behind the one on the line is staged until it is sent ("
                + std::to_string(link.txStage.frames.size()) + " staged)");
        device.passed(start);
        device.arrive(frame);
        // A pass while the frame before is still on the line sends nothing, and its chain stays.
        (void)device.begin(start + 50us);
        device.passed(start + 50us);
        auto const later = start + 200us;
        (void)device.begin(later);
        auto const before = device.take(later, into);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        auto const after = device.take(later, into);
        check(device.sendOkWaits() == 1 && !before && after,
              "a frame held for TXREQ carries its chain: the next pass reads only once the chain "
              "is over");
        check(link.txStage.frames.empty() && link.shown == 2, "and leaves the staging then, once");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
    }
    {
        // Staged frames that outlast the pass's budget, as a source's do: nothing is read but in the status turn, one
        // batch every 500 ms.
        DeviceSpec status  = chained;
        status.readBatch   = 2;
        status.statusEvery = 500ms;
        for(auto const at : {499ms, 500ms}) {
            Device<FineClock> device{status};
            DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
            StagedLink link;
            link.txStage.frames.resize(20, StagedLink::Frame{frame});
            for(int i = 0; i < 8; ++i) { device.arrive(frame); }
            FineClock::advance(at);
            auto const now = FineClock::now();
            (void)device.begin(now);
            DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
            int read = 0;
            while(device.take(now, into)) { ++read; }
            check(read == (at < status.statusEvery ? 0 : 2) && device.sentFirst() != 0,
                  std::to_string(at.count()) + " ms after the last status turn a pass reads "
                    + std::to_string(read) + " frames beside more staged ones than it can send ("
                    + std::to_string(device.sentFirst()) + " sent)");
            DeviceIo<FineClock, MemoryIo>::detach(descriptor);
            FineClock::reset();
        }
    }
    {
        // The stack's work on a datagram is the pass's, by the octet; another frame has none.
        DeviceSpec octets       = chained;
        octets.perDatagramOctet = 1us;
        std::vector<std::byte> datagram(100);
        datagram[12] = std::byte{0x08};
        datagram[23] = std::byte{17};
        for(bool const udp : {true, false}) {
            Device<FineClock> device{octets};
            DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
            StagedLink link;
            link.txStage.frames.resize(2, StagedLink::Frame{udp ? datagram : frame});
            (void)device.begin(start);
            DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
            device.passed(start);
            check(device.freeAt() - start == (udp ? 800us : 600us),
                  std::string{udp ? "two datagrams" : "two other frames"} + " of 100 octets take "
                    + microsAfter(start, device.freeAt()));
            DeviceIo<FineClock, MemoryIo>::detach(descriptor);
        }
    }
    {
        // The drivers' ladder: what is staged goes before every new receive chain of a pass, not only before the
        // pass's first - and never into a batch under way. Frames of 225 us: the fifth crosses the 1 ms, 125 us of it
        // carried, and the next pass ends the batch's last 3 inside its 1 ms.
        DeviceSpec even = chained;
        even.perRead    = 225us;
        Device<FineClock> device{even};
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
        StagedLink link;
        for(int i = 0; i < 10; ++i) { device.arrive(frame); }
        (void)device.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        (void)device.take(start, into);
        link.txStage.frames.resize(2, StagedLink::Frame{frame});
        int first = 1;
        while(device.take(start, into)) { ++first; }
        check(first == 5 && device.sentFirst() == 0,
              "a frame staged while a batch is read waits for the batch's end ("
                + std::to_string(device.sentFirst()) + " sent)");
        device.passed(start);
        auto const next = device.freeAt();
        (void)device.begin(next);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        int second = 0;
        while(second < 3 && device.take(next, into)) { ++second; }
        auto const sentAfterBatch = device.sentFirst();
        bool const readOn         = device.take(next, into).has_value();
        check(
          second == 3 && sentAfterBatch == 0 && device.sentFirst() == 2 && readOn,
          "the batch carried over ends first; the staged frames go before the next batch, which "
          "then reads ("
            + std::to_string(device.sentFirst()) + " sent)");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
    }
    {
        // A frame whose write crosses the 1 ms and then waits on the bus for the one before it (SendWait::spin): one
        // cut as the drivers count them, however much of the chain's time comes after.
        DeviceSpec spin = chained;
        spin.lineByteTime
          = 4us;   // a 100-octet frame on the line, 496 us: longer than its 300 us on the bus
        spin.sendWait = SendWait::spin;
        Device<FineClock> device{spin};
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
        StagedLink link;
        link.txStage.frames.resize(6, StagedLink::Frame{frame});
        (void)device.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        check(device.sentFirst() == 3 && device.sendOkWaits() == 2 && device.chainsCut() == 1
                && device.driverChainCuts() == 1,
              "a chain that crosses its 1 ms in a write and waits on after it is one cut ("
                + std::to_string(device.sentFirst()) + " sent, "
                + std::to_string(device.driverChainCuts()) + " cut)");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
    }
    // A full IPv4 TCP segment: what the stack's work on a segment is charged for (Device::carriesOctets).
    auto const fullSegment = [] {
        std::vector<std::byte> segment(1514);
        segment[12]           = std::byte{0x08};
        segment[14]           = std::byte{0x45};
        segment[16]           = std::byte{0x05};
        segment[17]           = std::byte{0xDC};   // 1500 octets of IP
        segment[23]           = std::byte{6};
        segment[14 + 20 + 12] = std::byte{0x50};
        return segment;
    }();
    {
        // The stack built a segment before it staged it: its work there is the pass's, not the transmit chain's.
        DeviceSpec built     = chained;
        built.perSegmentSent = 300us;
        Device<FineClock> device{built};
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
        StagedLink link;
        link.txStage.frames.resize(6, StagedLink::Frame{fullSegment});
        (void)device.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        check(
          device.sentFirst() == 4 && device.chainsCut() == 1,
          "a transmit chain's 1 ms counts its bus work, not the stack's on the segments: 4 of 300 "
          "us on the bus and 300 us of the stack each ("
            + std::to_string(device.sentFirst()) + " sent)");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
        Device<FineClock> perFrame{[&] {
            DeviceSpec single = built;
            single.chainCut   = std::chrono::hours{1};
            single.txChain    = 1;
            return single;
        }()};
        DeviceIo<FineClock, MemoryIo>::attach(descriptor, perFrame);
        link.txStage.frames.resize(6, StagedLink::Frame{fullSegment});
        (void)perFrame.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
        check(perFrame.sentFirst() == 4,
              "but the pass's 2 ms count both: chains of one segment, 4 start ("
                + std::to_string(perFrame.sentFirst()) + " sent)");
        DeviceIo<FineClock, MemoryIo>::detach(descriptor);
    }
    {
        // A segment received costs in both places: what the driver's delivery of it takes (perSegmentDelivered) is
        // the receive chain's, what the application's turn on it takes (perSegmentReceived) the pass's. A frame
        // without octets costs neither.
        DeviceSpec delivered          = chained;
        delivered.ringBytes           = 8 * fullSegment.size();
        delivered.perRead             = 100us;
        delivered.perSegmentDelivered = 200us;
        delivered.perSegmentReceived  = 400us;
        for(bool const octets : {true, false}) {
            Device<FineClock>            device{delivered};
            std::vector<std::byte> const plain(1514);
            for(int i = 0; i < 8; ++i) { device.arrive(octets ? fullSegment : plain); }
            (void)device.begin(start);
            int read = 0;
            while(device.take(start, into)) { ++read; }
            device.passed(start);
            auto const spent = device.freeAt() - start;
            check(read == (octets ? 4 : 8) && device.chainsCut() == (octets ? 1U : 0U)
                    && spent == (octets ? 2800us : 800us),
                  octets ? "a segment's delivery is the receive chain's, the application's turn on "
                           "it the pass's: 4 "
                           "of 300 us of chain and 400 us of the pass each ("
                             + std::to_string(read) + " read, "
                             + microsAfter(start, device.freeAt()) + ")"
                         : "and a frame without octets costs neither (" + std::to_string(read)
                             + " read, " + microsAfter(start, device.freeAt()) + ")");
        }
    }
    {
        // The master goes on with a transfer the 1 ms cut while the application has its turn - on the segments of the
        // pass too, not only perPass. Seven segments of 330 us of octets: the fourth crosses, 320 us of it left.
        // With 4 x 100 us of the application's turn and 50 us of the pass all of it moves, and the last three end
        // inside the next call's 1 ms; with the pass's 50 us alone 270 us are left to that call, a cut more.
        for(auto const turn : {100us, 0us}) {
            DeviceSpec moves         = chained;
            moves.ringBytes          = 8 * fullSegment.size();
            moves.byteTime           = 218ns;
            moves.perRead            = 0us;
            moves.perPass            = 50us;
            moves.perSegmentReceived = turn;
            Device<FineClock> device{moves};
            for(int i = 0; i < 7; ++i) { device.arrive(fullSegment); }
            std::vector<int> reads;
            auto             at = start;
            for(int pass = 0; pass < 3 && device.ringHeld() != 0; ++pass) {
                (void)device.begin(at);
                int read = 0;
                while(device.take(at, into)) { ++read; }
                reads.push_back(read);
                device.passed(at);
                at = device.freeAt();
            }
            check(
              reads == std::vector<int>{4, 3}
                && device.driverChainCuts() == (turn == 0us ? 2U : 1U),
              "what a cut leaves of a segment's octets moves while the application has its turn, "
                + std::to_string(turn.count())
                + " us a segment: " + std::to_string(device.driverChainCuts()) + " cut");
        }
    }
}

// The boards' peer by itself (LinuxSender), at a window that ends inside a segment.
void theLinuxSender() {
    std::printf("the boards' peer, a Linux sender\n");
    constexpr std::uint32_t first   = 0xffff'ff00;   // the numbers wrap in the first segment
    constexpr std::uint32_t segment = segmentPayload;
    constexpr std::uint32_t three   = 3 * segment;
    constexpr std::uint32_t five    = 5 * segment;
    FineClock::reset();
    auto const  now = FineClock::now();
    LinuxSender sender;
    check(sender.letsGo(0, now) == 0, "not connected: nothing is written");
    sender.acknowledged(first, three);
    check(sender.letsGo(0, now) == 0, "nothing written: nothing goes");
    check(sender.letsGo(0, now) == 4096,
          "the first write into a window of three segments: two of them and a rest");
    check(sender.letsGo(4096, now) == 0, "  248 octets of the window left: not sent alone");
    sender.acknowledged(first + 2 * segment, three);
    sender.acknowledged(first + segment, three);
    check(sender.letsGo(4096, now) == five - 4096,
          "  two segments acknowledged: two more, and the window's rest behind them");
    sender.acknowledged(first + five, 1000);
    check(sender.letsGo(five, now) == 0 && sender.letsGo(five, now + 199ms) == 0,
          "all acknowledged, less than a segment offered: it waits");
    check(sender.letsGo(five, now + 200ms) == 1000, "  until the timer sends into what is open");
}

// While a driver's chain is on the bus its peer sends on (Device::meanwhile): each look at the ring comes when the bus
// is done with the frame before, and finds what arrived until then. The CH390's driver looks after every frame
// (Ch390Raw.hpp rxHaveFrame), so frames that come faster than it reads make its chain longer until the queue's 1 ms
// cuts it; the W5500's counts the ring once a batch (W5500_raw.hpp, Sn_RX_RSR), and what comes meanwhile is the next
// batch's. A device that sees only what its pass began with reads one frame here, and no chain of its is ever cut.
void theFramesThatArriveMeanwhile() {
    std::printf("the frames that arrive while the device reads\n");
    DeviceSpec const chained{.perRead            = 300us,
                             .perWrite           = 100us,
                             .perPass            = 50us,
                             .perSegmentReceived = 100us,
                             .readBatch          = 8,
                             .passBudget         = 2ms,
                             .sendFirst          = true,
                             .chainCut           = 1ms};
    // An IPv4 TCP segment with octets (Device::carriesOctets).
    std::vector<std::byte> segment(100);
    segment[12]           = std::byte{0x08};
    segment[14]           = std::byte{0x45};
    segment[17]           = std::byte{86};
    segment[23]           = std::byte{6};
    segment[14 + 20 + 12] = std::byte{0x50};

    struct Pass {
        int                      read{};
        std::uint32_t            cuts{};
        std::uint32_t            sent{};
        std::chrono::nanoseconds chip{};   // when the link had read its last
        std::chrono::nanoseconds bus{};    // when the next pass may begin
    };

    // One pass of a device its peer's segments reach at `arrivals`; the stack answers the first at once.
    auto const pass = [&](DeviceSpec const&                          spec,
                          bool                                       goesOn,
                          std::span<std::chrono::microseconds const> arrivals) {
        FineClock::reset();
        auto const         start = FineClock::now();
        std::array<int, 2> ends{};
        (void)MemoryIo::pair(ends);
        auto const arrive = [&](FineClock::time_point until) {
            while(!arrivals.empty() && start + arrivals.front() <= until) {
                (void)MemoryIo::write(ends[0], segment);
                arrivals = arrivals.subspan(1);
            }
        };
        Device<FineClock> device{spec};
        if(goesOn) {
            device.meanwhile([&](FineClock::time_point until) {
                arrive(until);
                FineClock::advance(until - FineClock::now());
            });
        }
        DeviceIo<FineClock, MemoryIo>::attach(ends[1], device);
        StagedLink              link;
        StagedLink::Frame const answer{std::vector<std::byte>(60)};
        arrive(start);
        (void)device.begin(start);
        DeviceIo<FineClock, MemoryIo>::sendFirst(ends[1], link, true);
        Pass                        result;
        std::array<std::byte, 2048> into{};
        while(DeviceIo<FineClock, MemoryIo>::read(ends[1], into) > 0) {
            if(++result.read == 1) { link.txStage.frames.push_back(answer); }
        }
        result.cuts = device.driverChainCuts();
        result.sent = device.sentFirst();
        result.chip = FineClock::now() - start;
        device.passed(FineClock::now());
        result.bus = device.freeAt() - start;
        DeviceIo<FineClock, MemoryIo>::close(ends[1]);
        MemoryIo::close(ends[0]);
        return result;
    };
    auto const said = [](Pass const& one) {
        return " (" + std::to_string(one.read) + " read, " + std::to_string(one.cuts) + " cut, "
             + std::to_string(one.sent) + " sent)";
    };
    constexpr std::array<std::chrono::microseconds, 7>
      steady{0us, 200us, 400us, 600us, 800us, 1000us, 1200us};
    constexpr std::array<std::chrono::microseconds, 2> two{0us, 350us};
    DeviceSpec                                         counted = chained;
    counted.batchOfItsStart                                    = true;
    auto const still                                           = pass(chained, false, steady);
    check(still.read == 1 && still.cuts == 0,
          "at one time a pass reads what was there" + said(still));
    auto const longer = pass(chained, true, steady);
    check(longer.read == 4 && longer.cuts == 1,
          "with the time going on, those that arrive are the chain's, and it is cut"
            + said(longer));
    check(longer.chip == 1200us && longer.bus == 1650us,
          "the application's turn on them comes behind the chain, not between two frames");
    auto const batches = pass(counted, true, steady);
    check(batches.read == 7 && batches.cuts == 0,
          "counted at its start a batch leaves them to the next, and none is cut" + said(batches));
    auto const behind = pass(chained, true, two);
    check(behind.read == 2 && behind.sent == 1,
          "what the chain staged goes out at its end, and the ring is looked at again"
            + said(behind));
}

// The chips of SimChips.hpp against what their boards measured (10 s a cell, the median of the rounds, a PC's Linux
// as the peer; the CH390 on its PIO bus): how often the drivers' command queue cut a chain (`drv.chain_cuts`,
// Device::driverChainCuts) and the Mbit/s, in the cells the bench measures both. A count of the board's over 1000 is
// met within a factor of 1.4, one under 100 - a cell whose chains end inside the 1 ms - by fewer than 2 % of the
// cell's frames; the Mbit/s of each direction within its bound, 5 % but where noted; and the counts as this model
// gave them, within 10 %, so that a cost changed is seen. The CH390's upload/8 is wider: its board moves 29.0 to
// 31.8 Mbit/s by where the build puts its code in flash.
//
// The W5500's cells of several connections have two states here, the seed chooses: upload/8 with 6900 cuts and with
// 3500, echo/8 with a handful and with 4000, the Mbit/s the same in both; mixed-up4 moves 14.1 or 11.9 Mbit/s up.
// The board showed one of each pair in every round: the first. So several seeds there, and one of them has to meet
// the board in everything. The board's mixed-up4 is of a stack that served its downloads in one order: the last of the
// four had 0.17 of an even part, with the order moving on 0.92 or more, for 0.1 Mbit/s less down in the model. Hence
// 9 % there. A lone upload is offered nine of the ten frames (Tcp::chooseWhoHasLess): fewer chains are cut than with
// ten, 2644 instead of 3137, and it moves as much.
//
// The uploads' counts are what the ring takes in while a chain is on the bus (Device::meanwhile). Read as of the
// pass's start, with a peer that stood still meanwhile, the CH390 found the two segments its last acknowledgement
// had let go and cut 262 chains in upload/1 where the board cut 5728: on the board the next ones arrive during the
// chain, and it goes on past its millisecond.
void theBoardsChainCuts() {
    std::printf("the boards' chain cuts\n");

    struct Cell {
        Chip const*   chip;
        char const*   name;
        Load          what;
        std::uint32_t cuts;   // the board's
        double        up;     // its Mbit/s, each way it moves
        double        down;
        double        upBound;   // how far the model's Mbit/s may be off, a fraction, each way
        double        downBound;
        std::uint32_t pinned;   // the model's cuts: within 10 % where over 1000
        std::uint64_t seeds{1};
    };

    static constexpr double    cutsFactor = 1.4;   // the model's cuts off the board's, over 1000
    static constexpr double    none       = 0.0;
    std::array<Cell, 10> const cells{
      {{&w5500, "upload/8", {.uploads = 8}, 7155, 33.64, none, 0.05, none, 6910, 3},
       {&w5500, "upload/1", {.uploads = 1}, 2972, 34.45, none, 0.05, none, 2644},
       {&w5500,
        "mixed-up4",
        {.uploads = 4, .downloads = 4},
        2480,
        13.99,
        20.47,
        0.05,
        0.09,
        2240,
        3},
       {&w5500, "echo/8", {.echoes = 8}, 52, 19.81, none, 0.05, none, 15, 3},
       {&w5500, "download/1", {.downloads = 1}, 5, none, 33.76, none, 0.05, 0},
       {&ch390, "upload/8", {.uploads = 8}, 6461, 29.38, none, 0.08, none, 6715},
       {&ch390, "upload/1", {.uploads = 1}, 5728, 30.75, none, 0.05, none, 4491},
       {&ch390, "mixed-up4", {.uploads = 4, .downloads = 4}, 5363, 10.59, 19.61, 0.07, 0.05, 4448},
       {&ch390, "echo/8", {.echoes = 8}, 5740, 17.54, none, 0.05, none, 7545},
       // A known error of the model, no tolerance that fits: 29.2 to 29.3 Mbit/s here against the board's 30.95, 5.2 to
       // 5.7 % slow, since a frame of the CH390 costs what lets ten of 1024 octets outlast a pass (SimChips.hpp).
       {&ch390, "download/1", {.downloads = 1}, 5347, none, 30.95, none, 0.06, 4979}}
    };
    auto const within = [](double model, double board, double bound) {
        return board == none || (model >= board * (1 - bound) && model <= board * (1 + bound));
    };
    for(auto const& cell : cells) {
        Load what          = cell.what;
        what.device        = cell.chip->bus;
        auto const measure = [&]<typename Peer>(std::uint64_t seed) {
            return cell.chip == &w5500 ? run<ChipSizing<16384, 2, true>, Peer>(what, 10s, seed)
                                       : run<ChipSizing<13312, 8, true>, Peer>(what, 10s, seed);
        };
        auto const  board  = static_cast<double>(cell.cuts);
        auto const  pinned = static_cast<double>(cell.pinned);
        bool        met    = false;
        std::string seen;
        for(std::uint64_t seed = 1; seed <= cell.seeds && !met; ++seed) {
            // The downloads' client acknowledges every segment, as the boards' did.
            Result const one    = what.downloads != 0 ? measure.operator()<AckEachPeerSizing>(seed)
                                                      : measure.operator()<RoomyPeerSizing>(seed);
            auto const   cuts   = static_cast<double>(one.chainCuts);
            bool const   cutsOk = cell.cuts > 1000
                                  ? cuts >= board / cutsFactor && cuts <= board * cutsFactor
                                      && cuts >= pinned * 0.9 && cuts <= pinned * 1.1
                                  : cuts < 0.02 * static_cast<double>(one.frames + one.framesIn);
            double const up     = cell.what.echoes != 0 ? one.echoMegabits : one.megabits;
            met                 = cutsOk && within(up, cell.up, cell.upBound)
                               && within(one.downMegabits, cell.down, cell.downBound);
            seen += (seen.empty() ? "" : "; ") + std::to_string(one.chainCuts) + " chains cut, "
                  + std::to_string(up) + " / " + std::to_string(one.downMegabits) + " Mbit/s";
        }
        check(met,
              std::string{cell.chip->name} + " " + cell.name + ": " + seen + "; the board "
                + std::to_string(cell.cuts) + ", " + std::to_string(cell.up) + " / "
                + std::to_string(cell.down) + ", pinned " + std::to_string(cell.pinned));
    }
}

// What a frame costs in the drivers' command queue, against the boards' cycle counter over processCommandQ (the runs
// that measured the costs outside it, SimChips.hpp): its mean a pass by the segments a pass took in. With upload/8 each
// full segment in draws an acknowledgement of 66 octets out, with echo/8 a full segment out. Not a second opinion on
// the fit: a device that is never idle spends a segment's time in the chain or outside it, so with the outside
// measured, the Mbit/s fixes the chain's sum. It holds that sum to the counter's, without a run; how it splits
// (perRead, perSegmentDelivered) it does not see.
void theBoardsChainTimes() {
    std::printf("the boards' time in the command queue\n");

    struct Measured {
        Chip const* chip;
        double      uploadChain;   // us a pass, upload/8
        double      uploadIn;      // segments received a pass
        double      echoChain;     // echo/8
        double      echoIn;
    };

    for(auto const& board :
        {
          Measured{&w5500, 1465, 4.70, 2004, 4.08},
          Measured{&ch390, 1351, 4.11, 1240, 2.29}
    })
    {
        DeviceSpec const& bus = board.chip->bus;
        auto const        in  = bus.byteTime * (1514 + static_cast<std::int64_t>(bus.recordBytes))
                              + bus.perRead + bus.perSegmentDelivered;
        auto const out = [&](std::int64_t octets) { return bus.byteTime * octets + bus.perWrite; };
        auto const within5
          = [&](char const* load, std::chrono::nanoseconds model, double measured) {
                double const us = std::chrono::duration<double, std::micro>(model).count();
                check(us > measured * 0.95 && us < measured * 1.05,
                      std::string{board.chip->name} + " " + load + ": " + std::to_string(us)
                        + " us of the chain a segment, the board " + std::to_string(measured));
            };
        within5("upload/8", in + out(66), board.uploadChain / board.uploadIn);
        within5("echo/8", in + out(1514), board.echoChain / board.echoIn);
    }
}

// What a pass costs outside the command queue, against the same counter: the pass less its chain, the mean by the
// segments a pass took in and sent out. The three costs are one fit over these loads (SimChips.hpp), no window further
// off than 7.7 us.
void theBoardsTimeOutsideTheChain() {
    std::printf("the boards' time outside the command queue\n");

    struct Window {
        char const* name;
        double      us;   // outside the chain, a pass
        double      in;   // segments a pass
        double      out;
    };

    struct Measured {
        Chip const*           chip;
        std::array<Window, 4> windows;
    };

    for(auto const& board :
        {
          Measured{&w5500,
                   {{{"idle", 33, 0, 0},
                   {"upload/1", 78, 2.36, 0},
                   {"upload/8", 135, 4.70, 0},
                   {"echo/8", 312, 4.08, 4.08}}}},
          Measured{&ch390,
                   {{{"idle", 35, 0, 0},
                   {"upload/1", 61, 1.07, 0},
                   {"upload/8", 121, 4.11, 0},
                   {"echo/8", 212, 2.29, 2.30}}}}
    })
    {
        auto const us = [](std::chrono::nanoseconds cost) {
            return std::chrono::duration<double, std::micro>(cost).count();
        };
        DeviceSpec const& bus = board.chip->bus;
        for(auto const& load : board.windows) {
            double const model = us(bus.perPass) + load.in * us(bus.perSegmentReceived)
                               + load.out * us(bus.perSegmentSent);
            check(std::abs(model - load.us) < 8,
                  std::string{board.chip->name} + " " + load.name + ": " + std::to_string(model)
                    + " us of a pass outside the chain, the board " + std::to_string(load.us));
        }
    }
}

// The chips of SimChips.hpp run their drivers' loops: a pass starts no chain more after 2 ms (both drivers'
// chipBudget: W5500_raw.hpp poll(), Ch390Raw.hpp Timings), sends what is staged before it reads (txDue before
// pumpRx), the W5500 waits on the bus for its end (txCheckSent) and gives the ring's room back once a batch (Sn_RX_RD,
// then RECV), the CH390 leaves a frame whose predecessor is still going out to the next pass (txCheckRequest) and
// frees its ring as it reads (MRCMD, CH390 datasheet 5.44).
void theChipsLoops() {
    std::printf("the chips' loops\n");
    std::vector<std::byte> const full(1514);
    std::vector<std::byte> const shortFrame(60);
    std::array<std::byte, 2048>  into{};
    FineClock::reset();
    auto const start = FineClock::now();
    for(auto const& chip : {w5500, ch390}) {
        std::string const name{chip.name};
        auto const        oneRead
          = chip.bus.perRead
          + chip.bus.byteTime * static_cast<std::int64_t>(shortFrame.size() + chip.bus.recordBytes);
        {
            Device<FineClock> device{chip.bus};
            for(int i = 0; i < 100; ++i) { device.arrive(shortFrame); }
            (void)device.begin(start);
            std::size_t read = 0;
            while(device.take(start, into)) { ++read; }
            // The chip work as the device counts it: this clock keeps whole microseconds of each frame's cost.
            auto const spent = oneRead * static_cast<std::int64_t>(read);
            check(read > chip.bus.readBatch && spent >= 2ms
                    && spent < 2ms + oneRead * static_cast<std::int64_t>(chip.bus.readBatch),
                  name
                    + ": a pass reads batch after batch until 2 ms are spent, the last to its end ("
                    + std::to_string(read) + " short frames, " + microsAfter(start, device.freeAt())
                    + ")");
        }
        {
            // A batch of full frames is more than a millisecond of bus on both chips: the command queue cuts it.
            Device<FineClock> device{chip.bus};
            for(int i = 0; i < 8; ++i) { device.arrive(full); }
            (void)device.begin(start);
            std::size_t read = 0;
            while(device.take(start, into)) { ++read; }
            check(read < chip.bus.readBatch && device.chainsCut() == 1
                    && device.freeAt() - start >= 1ms,
                  name + ": a batch of 8 full frames is cut after 1 ms (" + std::to_string(read)
                    + " read)");
        }
        if(chip.name == std::string_view{"w5500"}) {
            // Its transmit chains end after 4 SENDs (W5500_raw.hpp txBatchMaxSends), 4 full frames in 0.9 ms (225 us a
            // frame, as the driver's `tx done` measures it): each inside the cut, and the second starts under the
            // pass's 2 ms.
            Device<FineClock> device{chip.bus};
            constexpr int     descriptor = -5;
            DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
            StagedLink link;
            link.txStage.frames.resize(8, StagedLink::Frame{full});
            (void)device.begin(start);
            DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
            DeviceIo<FineClock, MemoryIo>::detach(descriptor);
            check(device.sentFirst() == 8 && device.chainsCut() == 0,
                  name + ": 8 staged full frames go out in two chains of 4, none cut ("
                    + std::to_string(device.sentFirst()) + " sent)");
            check(device.driverChainCuts() == 0,
                  name + ": and each chain's fourth frame ends inside 1 ms: no cut as the driver counts them ("
                    + std::to_string(device.driverChainCuts()) + ")");
        }
        {
            Device<FineClock> device{chip.bus};
            device.arrive(shortFrame);
            device.arrive(shortFrame);
            (void)device.begin(start);
            (void)device.take(start, into);
            std::size_t const frameRoom = shortFrame.size() + chip.bus.recordBytes;
            bool const        perBatch  = chip.name == std::string_view{"w5500"};
            check(device.ringHeld() == (perBatch ? 2 : 1) * frameRoom,
                  name
                    + (perBatch ? ": the room of a frame read comes back at its batch's end"
                                : ": the room of a frame read comes back as it is read"));
        }
        {
            Device<FineClock> device{chip.bus};
            constexpr int     descriptor = -3;
            DeviceIo<FineClock, MemoryIo>::attach(descriptor, device);
            StagedLink link;
            link.txStage.frames.resize(1, StagedLink::Frame{full});
            (void)device.begin(start);
            DeviceIo<FineClock, MemoryIo>::sendFirst(descriptor, link, true);
            device.write(start, shortFrame);
            DeviceIo<FineClock, MemoryIo>::detach(descriptor);
            bool const spins = chip.name == std::string_view{"w5500"};
            check(device.sentFirst() == 1 && device.sendOkWaits() == 1 && device.mayStart() == spins
                    && (device.sendOkWaited() > 0ns) == spins,
                  name + ": the staged frame goes first, and a short one behind it "
                    + (spins ? "waits on the bus for SEND_OK"
                             : "is held for the next pass, and the pass with it"));
        }
    }
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    if(argc > 1 && std::string_view{argv[1]} == "--device") {
        chipTable(argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 3,
                  argc > 3 ? argv[3] : "",
                  argc > 4 ? argv[4] : "");
        return 0;
    }
    echoesKeepTheirPlaceBesideUploads();
    theWaitPromisesNoMore();
    longRequestsGoOn();
    whatNoAnswerCarriesGoesOn();
    onAChip();
    aRingOfTenFramesIsAcknowledgedEverySecondSegment();
    theOffersOutlastTheHandshakesRoundTrip();
    theTransmitMemory();
    theSendOkWait();
    theLoopAroundTheChip();
    theChainCut();
    theFramesThatArriveMeanwhile();
    theLinuxSender();
    theChipsLoops();
    theBoardsChainTimes();
    theBoardsTimeOutsideTheChain();
    theBoardsChainCuts();
    return finish();
}

// Several connections over the CYW43's radio (SimSharedRing.hpp; SimChips.hpp, `radio`): its bus credit, on a line of
// its own and on the air, and the staging ring in front of it, which the chip drains slower than TCP fills it.
//
//   test_sim_ring_radio                          the checks
//   test_sim_ring_radio --radio [SEEDS] [LOAD]   the loads of a mixed run through a staging ring of 16, 24 and 32
//                                                 frames, and of 16 with 4 kept from TCP's new data, at a bus credit
//                                                 of 4, 8 and 16 frames; LOAD: only the rows whose name begins so

#include "SimSharedRing.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <utility>

namespace {

using namespace NetSim;
using namespace NetSim::SharedRing;

// The radio (SimChips.hpp `radio`): its staging ring of 16, 24 and 32 frames, and of 16 with 4 kept from TCP's new data
// (ServiceSizing::txStagingReserve), in front of the chip's bus credit of 4, 8 and 16 frames, under the loads of a
// mixed run: what the ring refused (tx_drops), what TCP could not hand on, of it new data held back (backpressure),
// and what moved.
void radioTable(std::uint64_t    seeds,
                std::string_view only) {
    std::printf(
      "load        staged kept credit | Mbit/s up  echo  down  tx_drops  refused  backpressure  "
      "credit waits  "
      "credit reads  pool empty  timeouts  frames out   (10 s, sum or mean of %u seeds)\n",
      static_cast<unsigned>(seeds));
    auto const row = [&]<typename Sizing>(char const* name, Load what, std::size_t credit) {
        DeviceSpec spec   = radio.bus;
        spec.creditFrames = credit;
        what.device       = spec;
        what.segment      = radio.segment;
        what.delay        = 2ms;
        Result sum;
        for(std::uint64_t seed = 1; seed <= seeds; ++seed) {
            Result const one  = run<Sizing>(what, 10s, seed);
            auto const   part = static_cast<double>(seeds);
            sum.megabits += one.megabits / part;
            sum.echoMegabits += one.echoMegabits / part;
            sum.downMegabits += one.downMegabits / part;
            sum.stageDrops += one.stageDrops;
            sum.segmentsRefused += one.segmentsRefused;
            sum.sendBackpressure += one.sendBackpressure;
            sum.creditWaits += one.creditWaits;
            sum.creditReads += one.creditReads;
            sum.poolExhausted += one.poolExhausted;
            sum.timeouts += one.timeouts;
            sum.frames += one.frames;
            sum.exact = sum.exact && one.exact;
            if(sum.finding.empty()) { sum.finding = one.finding; }
        }
        std::printf(
          "%-11s %6zu %4zu %6zu | %9.2f %5.2f %5.2f %9u %8u %13u %13u %13u %11u %9u %11u%s%s\n",
          name,
          Sizing::services.txStagingFrames,
          Sizing::services.txStagingReserve,
          credit,
          sum.megabits,
          sum.echoMegabits,
          sum.downMegabits,
          sum.stageDrops,
          sum.segmentsRefused,
          sum.sendBackpressure,
          sum.creditWaits,
          sum.creditReads,
          sum.poolExhausted,
          sum.timeouts,
          sum.frames,
          sum.exact ? "" : "  NOT EXACT",
          sum.finding.empty() ? "" : ("  " + sum.finding).c_str());
    };

    std::array<NamedLoad, 5> const loads{
      {{"mixed", {.uploads = 1, .echoes = 1, .downloads = 1}},
       {"up+down", {.uploads = 1, .downloads = 1}},
       {"download/1", {.downloads = 1}},
       {"download/2", {.downloads = 2}},
       {"upload/1", {.uploads = 1}}}
    };
    for(auto const& load : loads) {
        if(!std::string_view{load.name}.starts_with(only)) { continue; }
        for(std::size_t const credit : {std::size_t{4}, std::size_t{8}, std::size_t{16}}) {
            row.template operator()<RadioSizing<16>>(load.name, load.what, credit);
            row.template operator()<RadioSizing<24>>(load.name, load.what, credit);
            row.template operator()<RadioSizing<32>>(load.name, load.what, credit);
            row.template operator()<RadioSizing<16, 4>>(load.name, load.what, credit);
        }
    }
}

// The radio's bus credit (DeviceSpec::creditFrames): the chip takes a frame only against credit the host was told of,
// in a frame it read from the chip. Two frames of credit on a line of its own (1 ns an octet over the bus, 80 ns on
// the line: a full frame is out after 123 us): the third write waits however long the line has been free - until a
// frame read tells the host the chip has room again; with nothing to read, a frame of the header alone tells it.
void theRadiosCredit() {
    std::printf("the radio's bus credit\n");
    std::vector<std::byte> const full(1514);
    FineClock::reset();
    auto const                  start = FineClock::now();
    DeviceSpec const            spec{.byteTime = 1ns, .lineByteTime = 80ns, .creditFrames = 2};
    Device<FineClock>           radioBus{spec};
    std::array<std::byte, 2048> into{};
    auto const                  pass = [&](std::chrono::microseconds at) {
        check(radioBus.begin(start + at),
              "  the bus is free at " + std::to_string(at.count()) + " us");
        auto const read = radioBus.take(start + at, std::span<std::byte>{into});
        radioBus.passed(start + at);
        return read;
    };
    check(!radioBus.refuseWrite(start), "the first frame finds credit");
    radioBus.write(start, full);
    check(!radioBus.refuseWrite(start), "  and the second");
    radioBus.write(start, full);
    check(radioBus.refuseWrite(start) && radioBus.creditWaits() == 1, "  the third does not");
    check(radioBus.refuseWrite(start + 1ms) && radioBus.creditWaits() == 2,
          "  nor a millisecond later, both frames long out: the host was not told");
    radioBus.arrive(full);
    check(pass(1ms).has_value() && !radioBus.refuseWrite(start + 1ms),
          "a frame read from the chip carries the credit: the third goes");
    radioBus.write(start + 1ms, full);
    radioBus.write(start + 1ms, full);
    check(radioBus.refuseWrite(start + 2ms), "  and a fourth, and no fifth");
    check(radioBus.creditReads() == 0 && !pass(2ms).has_value() && radioBus.creditReads() == 1
            && !radioBus.refuseWrite(start + 2ms),
          "with nothing to read, a frame of the header alone brings the credit ("
            + std::to_string(radioBus.creditReads()) + " read)");
    radioBus.write(start + 2ms, full);
    radioBus.write(start + 2ms, full);
    (void)pass(2ms + 50us);
    check(radioBus.creditReads() == 1,
          "  but not before the chip has sent a frame on: it has no credit to give");
}

// And on a medium (the radio's air, DeviceSpec::medium) the credit is for frames the air has taken: the chip frees a
// transmit buffer when its frame is through, not when the host wrote it. The access point's three frames hold the air
// (80 ns an octet, 121 us a full frame, the two sides in turn): at 100 us both of the device's wait, and a frame read
// then brings no credit; at 600 us both are through, and one read does. A read costs the bus 40 us, the frame of the
// header alone too.
void theRadiosCreditOnAMedium() {
    std::printf("the radio's bus credit on a medium\n");
    std::vector<std::byte> const full(1514);
    FineClock::reset();
    auto const start = FineClock::now();
    Medium     air{80ns, 0};
    for(int i = 0; i < 3; ++i) { air.submit(0, start.time_since_epoch(), full); }
    DeviceSpec const            spec{.byteTime     = 1ns,
                                     .perRead      = 40us,
                                     .medium       = &air,
                                     .mediumSide   = 1,
                                     .creditFrames = 2};
    Device<FineClock>           radioBus{spec};
    std::array<std::byte, 2048> into{};
    auto const                  pass = [&](std::chrono::microseconds at) {
        check(radioBus.begin(start + at),
              "  the bus is free at " + std::to_string(at.count()) + " us");
        auto const read = radioBus.take(start + at, std::span<std::byte>{into});
        radioBus.passed(start + at);
        return read;
    };
    radioBus.write(start, full);
    radioBus.write(start, full);
    check(radioBus.refuseWrite(start), "two frames written, no third");
    radioBus.arrive(full);
    check(pass(100us).has_value() && air.pending(1, 100us) == 2
            && radioBus.refuseWrite(start + 100us),
          "  a frame read while both wait for the air brings no credit");
    radioBus.arrive(full);
    check(pass(600us).has_value() && air.pending(1, 600us) == 0
            && !radioBus.refuseWrite(start + 600us),
          "  one read once both are through does");
    radioBus.write(start + 600us, full);
    radioBus.write(start + 600us, full);
    check(!pass(1200us).has_value() && radioBus.creditReads() == 1
            && !radioBus.refuseWrite(start + 1200us) && !radioBus.begin(start + 1220us)
            && radioBus.begin(start + 1250us),
          "  both through, nothing to read: the header alone, and a read's time on the bus");
    radioBus.passed(start + 1250us);
}

// The reserve's edge (ServiceSizing::txStagingReserve): of a ring of 16 frames, 4 kept - new data finds room while 5
// are free, none once 4 are; and none needed, a stack whose driver stages into no ring of its own.
void theReserveIsKept() {
    std::printf("the staging ring's reserve\n");
    using Traits = ServerConfig<RadioSizing<16, 4>>::Traits;
    Kvasir::Net::HostContext<Traits> host{NetFuzz::testKey()};
    check(host.roomForNewData(), "no ring bound: room");
    Kvasir::Net::TxStagingRing<Traits> ring;
    host.stagesInto(ring);
    for(int i = 0; i < 11; ++i) { (void)ring.push(Kvasir::Net::Packet<Traits>{}); }
    check(host.roomForNewData(), "11 of 16 staged, 5 free: room for new data");
    (void)ring.push(Kvasir::Net::Packet<Traits>{});
    check(!host.roomForNewData(), "12 staged, 4 free: none - they are kept");
    ring.pop();
    check(host.roomForNewData(), "one sent: room again");
}

// The radio's staging ring of 16 frames in front of its credit of 8 (SimChips.hpp `radio`), the mixed load - an
// upload into the device, a download from it and an echo, at once -, the ring without a reserve and with 4 frames
// kept from TCP's new data (ServiceSizing::txStagingReserve). Without, the ring fills: TCP built one segment after
// another that it refused, and the acknowledgements and echoes queued behind them were refused with them (5 s: 5 800
// refusals); with, new data waits in its send queue, more of the frames that cannot wait find room (1 400: the driver
// reads for up to 2 ms before it sends, and what a pass answers can be more than four frames), and as much moves. A
// deeper ring instead refused 12 200 (24 frames) and 8 700 (32) where 16 refused 12 800 (--radio, 10 s, seed 1) and
// moved less, the upload's acknowledgements queued behind more data - and each frame more of it is a packet of the
// pool more.
void theRadiosStagingRing() {
    std::printf("the radio's staging ring\n");
    Load       what{.uploads   = 1,
                    .echoes    = 1,
                    .downloads = 1,
                    .device    = radio.bus,
                    .segment   = radio.segment,
                    .delay     = 2ms};
    auto const moved = [](Result const& r) { return r.megabits + r.echoMegabits + r.downMegabits; };
    // Five runs of each: the client's acknowledgements, overtaken on the way, are refused as old there (seed 3: 83 in
    // 5 s, 21 answered, the others held back by the connection's limit), and an answer (RFC 7323 section 5.3, R1)
    // leaves behind a window update or an acknowledgement still in the staging ring - on seed 3 with the same
    // acknowledgement and window, as Linux answers too (FlowCheck, refusalsOwed).
    std::uint32_t timeouts = 0;
    for(std::uint64_t seed = 1; seed <= 5; ++seed) {
        Result const      filled = run<RadioSizing<16>>(what, 5s, seed);
        Result const      kept   = run<RadioSizing<16, 4>>(what, 5s, seed);
        std::string const label  = "seed " + std::to_string(seed) + ": ";
        check(filled.exact && filled.finding.empty() && kept.exact && kept.finding.empty(),
              label + "every byte in order" + filled.finding + kept.finding);
        check(filled.stageDrops > 1000 && filled.segmentsRefused > 1000,
              label + "without a reserve the ring refuses TCP's segments ("
                + std::to_string(filled.stageDrops) + " refused)" + said(filled));
        check(kept.stageDrops * 3 < filled.stageDrops
                && kept.segmentsRefused * 3 < filled.segmentsRefused,
              label + "  with 4 frames kept, a third of that at most ("
                + std::to_string(kept.stageDrops) + ")" + said(kept));
        check(kept.sendBackpressure * 2 > filled.sendBackpressure,
              label + "  new data held back instead, and counted as backpressure ("
                + std::to_string(kept.sendBackpressure) + " against "
                + std::to_string(filled.sendBackpressure) + ")");
        check(moved(kept) > 0.97 * moved(filled) && kept.poolExhausted == 0,
              label + "  and as much moves (" + std::to_string(moved(kept)) + " against "
                + std::to_string(moved(filled)) + " Mbit/s)");
        timeouts += kept.timeouts;
    }
    // A few runs in a hundred have a timer run out, with the reserve and without it.
    check(timeouts <= 1,
          "a timer runs out in one of the five runs at most (" + std::to_string(timeouts) + ")");
}

// Uploads through the same ring, and beside them a small echo every half a second: a connection opened, 64 octets
// there and back, closed. The reserve keeps data out of the ring, and nothing kept the uploads' acknowledgements out:
// they filled it, 2400 a second were built and refused, the SYN-ACKs found no room and their SYNs came again a second
// later - one small echo of sixteen came back in 8 s, the slowest after 7.5 s. A connection has one plain
// acknowledgement in the ring, the newest, and a SYN's answer the first room there is (Tcp::takeOlderAcksPlace,
// Tcp::sendOwedSynAcks). Its price: the uploads move 27.9 Mbit/s instead of 28.9. As many acknowledgements leave, but
// none waits as long, so that the segments come in smaller groups: 15 300 passes of the loop for 11 700, 50 us each
// (DeviceSpec::perPass) - and the model charges nothing for the acknowledgements that were built and refused, which a
// device pays for.
//
// Our FIN goes with the first room too (Tcp::sendOwedControl): the small echo's, left to its timer, held the slot, and
// with fifteen uploads the next echo found the pool full - in one of the seeds 1 to 4 it came back after 0.7 s.
void theRadiosAcknowledgements() {
    std::printf("uploads' acknowledgements in the radio's staging ring\n");
    for(auto const& [uploads, seeds] :
        {
          std::pair{ std::size_t{8}, 3U},
          std::pair{std::size_t{15}, 4U}
    })
    {
        Load const what{.uploads        = uploads,
                        .device         = radio.bus,
                        .segment        = radio.segment,
                        .delay          = 2ms,
                        .smallEchoEvery = 500ms};
        for(std::uint64_t seed = 1; seed <= seeds; ++seed) {
            Result const      result = run<RadioSizing<16, 4>>(what, 8s, seed);
            std::string const label
              = std::to_string(uploads) + " uploads, seed " + std::to_string(seed) + ": ";
            check(result.exact && result.finding.empty(),
                  label + "every byte in order" + result.finding);
            check(result.segmentsRefused * 100 < result.framesIn && result.synAcksDropped == 0,
                  label + "next to nothing is refused, no SYN-ACK is dropped ("
                    + std::to_string(result.segmentsRefused) + " and "
                    + std::to_string(result.synAcksDropped) + ")" + said(result));
            check(result.smallEchoes >= 14 && result.smallEchoLongest < 500ms,
                  label + "a small echo beside them comes back at once ("
                    + std::to_string(result.smallEchoes) + ", the slowest after "
                    + std::to_string(result.smallEchoLongest.count()) + " ms)");
        }
    }
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    if(argc > 1 && std::string_view{argv[1]} == "--radio") {
        radioTable(argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 3, argc > 3 ? argv[3] : "");
        return 0;
    }
    theRadiosCredit();
    theRadiosCreditOnAMedium();
    theReserveIsKept();
    theRadiosStagingRing();
    theRadiosAcknowledgements();
    return finish();
}

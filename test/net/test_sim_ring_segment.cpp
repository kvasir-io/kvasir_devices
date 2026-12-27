// Several connections into the receive buffer of a 10BASE-T1S device (SimSharedRing.hpp): two full frames, on a
// half-duplex segment whose medium the peer's frames share with the device's own (Impairment.hpp, Medium; SimChips.hpp,
// `tc6`).
//
//   test_sim_ring_segment                           the checks
//   test_sim_ring_segment --device [SEEDS] [LOAD]   1 to 20 uploads, downloads, echoes, the mixed load, on a buffer of
//                                                 two frames, of three, and with a whole window to each; the echoes
//                                                 also against a client that acknowledges as Linux with TCP_QUICKACK;
//                                                 the frames the server received and sent, pure acknowledgements,
//                                                 window updates, how far each echo's acknowledgement moved, the
//                                                 client's own acknowledgements; LOAD: only the rows whose name begins
//                                                 so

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
#include <vector>

namespace {

using namespace NetSim;
using namespace NetSim::SharedRing;

// A peer that acknowledges as a Linux echo client that sets TCP_QUICKACK after every read (as throughput tools that
// time round trips do): Linux then sends an acknowledgement still owed at once when the read emptied the receive queue
// (v6.12 tcp.c, __tcp_sock_set_quickack -> __tcp_cleanup_rbuf, ICSK_ACK_PUSHED), unless data it sent took it along
// first (tcp_input.c tcp_rcv_established: tcp_data_snd_check before tcp_ack_snd_check). Modelled as a delayed
// acknowledgement of 1 ms: one that a segment of the peer's own does not take along goes out on its own.
struct QuickAckPeerSizing : RoomyPeerSizing {
    static constexpr std::chrono::milliseconds tcpDelayedAck{1};
};

// The device table's rows: the buffer's two frames shared, three (one past what the buffer holds), and each connection
// offered its whole window. The echoes also with the two frames against a peer that acknowledges as a Linux echo client
// with TCP_QUICKACK (QuickAckPeerSizing): its acknowledgements the board counts as frames received beyond the segments
// with octets.
void segmentTable(std::uint64_t    seeds,
                  std::string_view only) {
    // Twenty SYNs at once fill the staging ring in front of the transmit memory of two frames: some SYN-ACKs are not
    // sent (tcpSynAckDropped) and their SYNs come again.
    UcLogShim::allow("tcp: SYN-ACK could not be sent (link backpressure)");
    deviceTable(seeds, only, [&](NamedLoad const& load) {
        deviceRow<T1sSizing<2 * 1448>>(tc6, "2 frames", load, seeds);
        deviceRow<T1sSizing<3 * 1448>>(tc6, "3 frames", load, seeds);
        deviceRow<T1sSizing<0>>(tc6, "to each", load, seeds);
        if(load.what.echoes != 0) {
            deviceRow<T1sSizing<2 * 1448>, QuickAckPeerSizing>(tc6, "quick", load, seeds);
        }
    });
}

// The medium of a half-duplex segment (Impairment.hpp, Medium): a frame goes on in the order the frames are ready,
// one ready later does not hold up one ready earlier, and two that wait go in turn, one of each side.
void theMediumTakesTurns() {
    std::printf("a medium two sides take turns on\n");
    using namespace std::chrono;
    Medium                 medium{100ns, 0};   // 10 octets: 1 us each
    std::vector<std::byte> frame(10);
    // Side 1 is ready at 5 us (a device's bus still writing it), side 0 at 1 us: side 0's goes first, at once.
    medium.submit(1, 5us, frame);
    medium.submit(0, 1us, frame);
    // Every frame through by `now`: its side and when.
    auto const collect = [&](nanoseconds now) {
        std::vector<std::pair<std::size_t, nanoseconds>> through;
        for(std::size_t const side : {std::size_t{0}, std::size_t{1}}) {
            medium.through(side, now, [&](std::span<std::byte const>, nanoseconds end) {
                through.emplace_back(side, end);
            });
        }
        std::ranges::sort(through, {}, &std::pair<std::size_t, nanoseconds>::second);
        return through;
    };
    auto const first = collect(20us);
    check(first.size() == 2 && first[0] == std::pair{std::size_t{0}, nanoseconds{2us}}
            && first[1] == std::pair{std::size_t{1}, nanoseconds{6us}},
          "each in the order it is ready, the one ready later not in front");
    // Three of side 0 and two of side 1 waiting from 30 us: 0, 1, 0, 1, 0 - the one that did not send last first.
    for(int k = 0; k < 3; ++k) { medium.submit(0, 30us, frame); }
    for(int k = 0; k < 2; ++k) { medium.submit(1, 30us, frame); }
    check(medium.pending(0, 30us) == 3 && medium.pending(1, 30us) == 2, "five frames wait");
    auto const               waited = collect(40us);
    std::vector<std::size_t> order;
    order.reserve(waited.size());
    for(auto const& [side, end] : waited) { order.push_back(side); }
    check(order == std::vector<std::size_t>{0, 1, 0, 1, 0} && !waited.empty()
            && waited.back().second == 35us,
          "those that wait go in turn, one of each side, back to back");
}

// The transmit memory of the MAC-PHY on it, 48 buffers of 64 octets (LAN8650/1 data sheet DS60001734F 11.1.8): a frame
// takes whole ones until it is through, a full one 24. The driver writes on while there is room for a full one more.
void theTransmitMemoryIsBuffers() {
    std::printf("the transmit memory of a device on a medium\n");
    FineClock::reset();
    auto const start = FineClock::now();
    // `count` frames of `octets`, written at once: refused behind that many, and how long until there is room again.
    auto const written = [&](std::size_t octets) {
        Medium                       medium{800ns, 0};
        DeviceSpec                   spec = tc6.bus;
        std::vector<std::byte> const frame(octets);
        spec.medium   = &medium;
        spec.byteTime = 0ns;
        spec.perWrite = 0ns;
        Device<FineClock> bus{spec};
        check(bus.begin(start), "  the bus is free");
        std::size_t count = 0;
        while(count < 100 && !bus.refuseWrite(start)) {
            bus.write(start, frame);
            ++count;
        }
        auto room = start;
        while(bus.refuseWrite(room) && room < start + 100ms) { room += 100us; }
        return std::pair{count,
                         std::chrono::duration_cast<std::chrono::microseconds>(room - start)};
    };
    for(auto const& [octets, frames, room] :
        {
          std::tuple{1514U,  2U, 1300us}, // 24 buffers each
          std::tuple{ 142U,  9U,  200us}, // 3 each: the ninth leaves 21
          std::tuple{  60U, 25U,  100us}
    })
    {
        auto const [count, until] = written(octets);
        check(count == frames && until == room,
              "  " + std::to_string(count) + " frames of " + std::to_string(octets)
                + " octets, then none for " + std::to_string(until.count()) + " us");
    }
}

// A 10BASE-T1S segment (SimChips.hpp, `tc6`): a medium of 10 Mbit/s both sides take turns on, and a MAC-PHY whose
// receive buffer holds two full frames, shared by the connections (linkRxBytes). The device reads a frame out faster
// than the segment brings one, so the buffer fills only while the device is busy with something else - and what the
// uploads move is what the windows offered at once let them, never more than the buffer together.
//
// One upload is offered the whole buffer, two segments: held for the second, its acknowledgement left the sender
// with nothing to send while the pair was read, a round trip for every pair (6.2 Mbit/s). Four take turns: with two
// segments of the buffer kept free beside the turns, a turn went only while nothing was held, one segment for all
// four at a time (4.6 Mbit/s). Beside four downloads, whose send queues hold the arena, the uploads' queues had a
// block of it each, less than a segment, and never had a turn (0.06 Mbit/s): they take a segment's from the floor.
void onASegment() {
    std::printf("on a 10BASE-T1S segment, a receive buffer of two frames\n");
    using Shared                 = T1sSizing<2 * 1448>;
    constexpr std::size_t buffer = 2 * 1448;
    static_assert(Shared::tcp.rxBytes <= 0xffff, "an unscaled window field (Result::offeredLater)");
    Load const device{.device = tc6.bus, .segment = true};
    auto const with = [&](Load load) {
        load.device  = device.device;
        load.segment = true;
        return load;
    };
    auto const one   = run<Shared>(with({.uploads = 1}), 5s, 1);
    auto const four  = run<Shared>(with({.uploads = 4, .together = true}), 5s, 1);
    auto const mixed = run<Shared>(with({.uploads = 4, .downloads = 4}), 5s, 1);
    for(auto const& [name, result] :
        std::array<std::pair<char const*, Result const*>, 3>{
          {{"one upload: ", &one},
           {"four uploads: ", &four},
           {"four beside four downloads: ", &mixed}}
    })
    {
        check(result->exact && result->finding.empty(),
              std::string{name} + "every byte in order" + result->finding);
        check(result->dropped == 0,
              std::string{name} + "the buffer never overflows" + said(*result));
        // Beside downloads an upload's segment waits for the line their frames hold. Its offer stops counting meanwhile
        // (Tcp::offerCountsFor), and one more is told: its segment has to wait for the line as well, and by then the
        // buffer is read. One more at most, and none of the frames is lost.
        std::size_t const oneMore = result == &mixed ? segmentPayload : 0;
        check(result->offeredLater <= buffer + oneMore,
              std::string{name} + "the windows offered at once fit the buffer"
                + (oneMore != 0 ? ", but for one that waits for the line (" : " (")
                + std::to_string(result->offeredLater) + " octets)");
    }
    check(one.largestWindowLater == buffer,
          "one upload is offered the whole buffer (" + std::to_string(one.largestWindowLater)
            + " octets)");
    check(one.megabits > 7.5,
          "and moves most of the segment: its segments acknowledged one by one" + said(one));
    check(four.megabits > 7.5, "four uploads move as much as one: two turns at once" + said(four));
    check(four.slowestLater > 0.8, "each its part" + said(four));
    // Beside downloads whose send queues hold the arena an upload's queue takes a segment's blocks from the floor
    // (ResolvedTraits::tcpArenaRxFirst). With its reservation alone, one block of 1024 octets, it had less than a
    // segment and no turn until it had more: 0.1 Mbit/s of uploads beside 8.7 of downloads.
    check(mixed.downMegabits > 5.5 && mixed.megabits > 1.0
            && mixed.downMegabits + mixed.megabits > 8.0,
          "four uploads beside four downloads: the segment stays full, the uploads have their part"
            + said(mixed));
    // A window of three segments moves less than one of two, on the boards (6 %) as here: the peer's first write puts
    // its segments out of step with the window's edge, and every third frame is a cut one (LinuxSender). A peer of this
    // stack comes back into step and moves 6 % more.
    auto const three = run<T1sSizing<3 * 1448>>(with({.uploads = 1}), 5s, 1);
    check(three.megabits < one.megabits * 0.96,
          "one upload offered three segments moves less, a cut one in each window" + said(three));
    // An echo answers every segment it receives, the acknowledgement along with the answer: one acknowledged at
    // once beside it, the server sent a frame more for each it received and the echo moved less.
    auto const echo = run<Shared>(with({.echoes = 1}), 5s, 1);
    check(echo.exact && echo.finding.empty(), "one echo: every byte in order" + echo.finding);
    check(echo.pureAcks * 20 < echo.framesIn,
          "one echo: its acknowledgements go with the answers (" + std::to_string(echo.pureAcks)
            + " pure ACKs for " + std::to_string(echo.framesIn) + " frames received)");
    // Against a client that acknowledges as Linux with TCP_QUICKACK (QuickAckPeerSizing) the device answers each
    // segment by itself, one acknowledged by each answer. A pass that takes both segments of the window at once answers
    // in pairs, the client then sends an acknowledgement of its own for each pair and its segments go in pairs too - on
    // the board that mode (host pure ACKs half its segments) moved 3.0 Mbit/s of echo against 4.1, and the model
    // reaches it only with a pass of ~2 ms.
    auto const quick = run<Shared, QuickAckPeerSizing>(with({.echoes = 1}), 5s, 1);
    check(quick.echoAckSteps[2] * 20 < quick.echoAckSteps[1]
            && quick.clientPureAcks * 20 < quick.framesIn,
          "one echo against a Linux-like client: answered segment by segment, not in pairs ("
            + std::to_string(quick.echoAckSteps[1]) + " by one, "
            + std::to_string(quick.echoAckSteps[2]) + " by two; "
            + std::to_string(quick.clientPureAcks) + " acknowledgements of the client's)");
    // The mode itself, with a pass of 2 ms: answered in pairs. The client acknowledges each segment of the answers, two
    // for a pair; one that waits for a second segment sends one. (The board's 3.0 Mbit/s runs, before the second
    // segment of a pair was acknowledged at once: one for a pair, 1376 for 2715 segments.)
    DeviceSpec slow = tc6.bus;
    slow.perPass    = 2ms;
    for(std::uint64_t const seed : {1U, 2U, 3U}) {
        auto const paired
          = run<Shared, QuickAckPeerSizing>({.echoes = 1, .device = slow, .segment = true},
                                            5s,
                                            seed);
        check(paired.echoAckSteps[2] > paired.echoAckSteps[1]
                && paired.clientPureAcks * 2 > paired.echoAckSteps[2] * 3,
              "one echo on a device of 2 ms a pass, seed " + std::to_string(seed)
                + ": answered in pairs, two acknowledgements of the client's for each ("
                + std::to_string(paired.echoAckSteps[1]) + " by one, "
                + std::to_string(paired.echoAckSteps[2]) + " by two; "
                + std::to_string(paired.clientPureAcks) + " of the client's for "
                + std::to_string(paired.framesIn) + " frames received)");
    }
    // In between, a device that takes 500 us for a segment it received: the two modes from one seed to the next while
    // the acknowledgement of both segments waited for the answers (two segments with timestamps counted less than two
    // MSS, Tcp::acknowledge): over ten seeds 3.00 to 4.31 Mbit/s, 3 to 87 % of the answers by two. Sent at once with
    // the second segment, it lets the client go on, and no pair forms - whatever the client's own rule.
    DeviceSpec busy         = tc6.bus;
    busy.perSegmentReceived = 500us;
    for(std::uint64_t const seed : {1U, 2U, 3U}) {
        auto const between
          = run<Shared, QuickAckPeerSizing>({.echoes = 1, .device = busy, .segment = true},
                                            5s,
                                            seed);
        check(between.echoAckSteps[2] * 20 < between.echoAckSteps[1] && between.echoMegabits > 4.4,
              "one echo on a device of 500 us a segment, seed " + std::to_string(seed)
                + ": answered segment by segment (" + std::to_string(between.echoAckSteps[1])
                + " by one, " + std::to_string(between.echoAckSteps[2]) + " by two; "
                + std::to_string(between.echoMegabits) + " Mbit/s)");
    }
    // A buffer of three frames keeps one segment free beside the turns (turnReserve): two turns fit at once.
    auto const threeFrames
      = run<T1sSizing<3 * 1448>>(with({.uploads = 4, .together = true}), 5s, 1);
    check(threeFrames.dropped == 0 && threeFrames.megabits > 7.5,
          "four uploads into a buffer of three frames: two turns at once" + said(threeFrames));
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    if(argc > 1 && std::string_view{argv[1]} == "--device") {
        segmentTable(argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 3, argc > 3 ? argv[3] : "");
        return 0;
    }
    theMediumTakesTurns();
    theTransmitMemoryIsBuffers();
    onASegment();
    return finish();
}

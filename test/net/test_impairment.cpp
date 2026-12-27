// Impairment (Impairment.hpp): the bad wire of the simulation and of host_node.
//
// What is checked is what the simulation's results rest on: a wire without settings changes nothing; every setting
// does what its name says and is counted; and the whole is a function of the seed - the same seed gives the same
// wire, another seed another, and one changed setting leaves the other decisions where they were.

#include "Impairment.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

using namespace NetSim;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-86s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// A clock of the test's own, in microseconds: the wire takes its time from the caller.
struct WireClock {
    using duration   = std::chrono::microseconds;
    using time_point = std::chrono::time_point<WireClock, duration>;
};

using Wire  = Impairment<WireClock>;
using Bytes = std::vector<std::byte>;

[[nodiscard]] WireClock::time_point at(std::chrono::microseconds since) {
    return WireClock::time_point{since};
}

// Frame number `index`: its number in the first four bytes, then a filling of `size` bytes in all.
[[nodiscard]] Bytes frame(std::uint32_t index,
                          std::size_t   size = 64) {
    Bytes bytes(size, std::byte{0x5a});
    for(unsigned i = 0; i < 4; ++i) {
        bytes[i] = static_cast<std::byte>((index >> (8 * i)) & 0xff);
    }
    return bytes;
}

[[nodiscard]] std::uint32_t indexOf(std::span<std::byte const> bytes) {
    std::uint32_t index = 0;
    for(unsigned i = 0; i < 4; ++i) {
        index |= std::to_integer<std::uint32_t>(bytes[i]) << (8 * i);
    }
    return index;
}

// One arrival: which frame, when, and what it carried.
struct Arrival {
    std::uint32_t             index{};
    std::chrono::microseconds when{};
    Bytes                     bytes{};

    [[nodiscard]] bool operator==(Arrival const&) const = default;
};

// `count` frames, one every `spacing`, through a wire of `spec` with the dice of `seed`; then time runs on until
// nothing is under way. What arrived, in order.
struct Run {
    std::vector<Arrival> arrivals{};
    Wire::Tally          tally{};
};

[[nodiscard]] Run run(ImpairmentSpec const&     spec,
                      std::uint64_t             seed,
                      std::uint32_t             count,
                      std::chrono::microseconds spacing = 100us,
                      std::size_t               size    = 64) {
    Wire                      wire{spec};
    Dice                      dice{seed};
    Run                       result;
    std::chrono::microseconds now{0};
    auto const                take = [&] {
        wire.deliver(at(now), [&](std::span<std::byte const> bytes) {
            result.arrivals.push_back(Arrival{
              .index = indexOf(bytes),
              .when  = now,
              .bytes = Bytes{bytes.begin(), bytes.end()}
            });
        });
    };
    for(std::uint32_t i = 0; i < count; ++i) {
        wire.offer(frame(i, size), at(now), dice);
        take();
        now += spacing;
    }
    for(int i = 0; i < 2'000'000 && wire.inFlight() != 0; ++i) {
        take();
        now += 10us;
    }
    take();
    result.tally = wire.tally();
    return result;
}

[[nodiscard]] bool inOrder(std::vector<Arrival> const& arrivals) {
    return std::ranges::is_sorted(arrivals, {}, &Arrival::index);
}

// --------------------------------------------------------------------------------------------------------------

void testAWireWithoutSettingsChangesNothing() {
    std::printf("no settings\n");
    auto const result = run(ImpairmentSpec{}, 1, 1000);
    bool       same   = result.arrivals.size() == 1000;
    for(std::uint32_t i = 0; same && i < 1000; ++i) {
        same = result.arrivals[i].index == i && result.arrivals[i].bytes == frame(i)
            && result.arrivals[i].when == i * 100us;
    }
    check(same, "every frame arrives once, unchanged, in order, at the instant it was sent");
    check(result.tally == Wire::Tally{.offered = 1000, .delivered = 1000},
          "and the tally says 1000 offered, 1000 delivered, nothing else");
}

void testEachSettingDoesWhatItSays() {
    std::printf("each setting, at its extreme\n");
    {
        auto const result = run(ImpairmentSpec{.loss = Chance::always()}, 1, 100);
        check(result.arrivals.empty() && result.tally.lost == 100 && result.tally.delivered == 0,
              "loss always: nothing arrives, 100 counted lost");
    }
    {
        auto const result = run(ImpairmentSpec{.duplicate = Chance::always()}, 1, 100);
        bool       pairs  = result.arrivals.size() == 200;
        for(std::uint32_t i = 0; pairs && i < 100; ++i) {
            auto const& first  = result.arrivals[std::size_t{2} * i];
            auto const& second = result.arrivals[std::size_t{2} * i + 1];
            pairs              = first.index == i && second.index == i && first.bytes == frame(i)
                              && second.bytes == frame(i);
        }
        check(pairs && result.tally.duplicated == 100 && result.tally.delivered == 200,
              "duplicate always: every frame arrives twice, the same bytes, counted");
    }
    {
        auto const result = run(ImpairmentSpec{.corrupt = Chance::always()}, 7, 200, 100us, 200);
        bool       oneBit = result.arrivals.size() == 200;
        std::vector<bool> touched(200 * 8, false);
        for(std::uint32_t i = 0; oneBit && i < 200; ++i) {
            // The frame's number may itself be the corrupted part: compare against what was sent in order.
            auto const  sent    = frame(i, 200);
            auto const& got     = result.arrivals[i].bytes;
            unsigned    flipped = 0;
            for(std::size_t b = 0; b < sent.size(); ++b) {
                auto const difference = std::to_integer<unsigned>(sent[b] ^ got[b]);
                for(unsigned bit = 0; bit < 8; ++bit) {
                    if((difference >> bit) & 1U) {
                        ++flipped;
                        touched[b * 8 + bit] = true;
                    }
                }
            }
            oneBit = got.size() == sent.size() && flipped == 1;
        }
        check(oneBit && result.tally.corrupted == 200,
              "corrupt always: every frame arrives with exactly one bit flipped, counted");
        auto const places = std::ranges::count(touched, true);
        check(places > 150,
              "and the bit is not always the same one (" + std::to_string(places)
                + " different places in 200 frames)");
        bool const firstHalf
          = std::ranges::count(touched.begin(), touched.begin() + 800, true) > 50;
        bool const lastHalf = std::ranges::count(touched.begin() + 800, touched.end(), true) > 50;
        check(firstHalf && lastHalf, "nor only in one half of the frame");
    }
    {
        auto const result = run(ImpairmentSpec{.delay = 2500us}, 1, 50);
        bool       late   = result.arrivals.size() == 50;
        for(std::uint32_t i = 0; late && i < 50; ++i) {
            late = result.arrivals[i].index == i && result.arrivals[i].when == i * 100us + 2500us;
        }
        check(late, "delay: every frame arrives exactly that much later, in order");
    }
    {
        auto const result = run(ImpairmentSpec{.largestFrame = 99}, 1, 10, 100us, 100);
        auto const fits   = run(ImpairmentSpec{.largestFrame = 100}, 1, 10, 100us, 100);
        check(result.arrivals.empty() && result.tally.oversize == 10 && fits.arrivals.size() == 10
                && fits.tally.oversize == 0,
              "largestFrame: a frame one byte longer is dropped and counted, one that fits is not");
    }
}

void testJitterAndReorderLetFramesOvertake() {
    std::printf("jitter, reorder\n");
    {
        auto const result = run(ImpairmentSpec{.delay = 1000us, .jitter = 3000us}, 3, 2000);
        bool       within = result.arrivals.size() == 2000;
        std::chrono::microseconds least{1'000'000};
        std::chrono::microseconds most{0};
        for(auto const& arrival : result.arrivals) {
            // The loop that takes frames off turns every 100 us while frames are sent: a frame is seen at the
            // first turn at or after its time.
            auto const took = arrival.when - arrival.index * 100us;
            within          = within && took >= 1000us && took <= 4100us;
            least           = std::min(least, took);
            most            = std::max(most, took);
        }
        check(within, "jitter: every frame takes between the delay and the delay plus the jitter");
        check(least < 1400us && most > 3600us,
              "and the whole of that range is used (" + std::to_string(least.count()) + " to "
                + std::to_string(most.count()) + " us)");
        check(!inOrder(result.arrivals), "so frames overtake each other");
        auto sorted = result.arrivals;
        std::ranges::sort(sorted, {}, &Arrival::index);
        bool all = true;
        for(std::uint32_t i = 0; all && i < 2000; ++i) { all = sorted[i].index == i; }
        check(all, "and none is lost or doubled by it");
        auto const cable
          = run(ImpairmentSpec{.delay = 1000us, .jitter = 3000us, .inOrder = true}, 3, 2000);
        check(cable.arrivals.size() == 2000 && inOrder(cable.arrivals),
              "on a cable a late frame holds up those behind it, and none overtakes");
    }
    {
        // One frame in ten is held back by 1 ms: the nine that follow within that millisecond arrive before it.
        auto const result
          = run(ImpairmentSpec{.reorder = Chance::percent(10), .reorderHold = 1000us}, 5, 5000);
        check(result.arrivals.size() == 5000 && !inOrder(result.arrivals),
              "reorder: frames arrive out of order");
        check(result.tally.reordered > 400 && result.tally.reordered < 600,
              "about one in ten was held back (" + std::to_string(result.tally.reordered)
                + " of 5000)");
        std::uint32_t displaced = 0;
        for(auto const& arrival : result.arrivals) {
            if(arrival.when - arrival.index * 100us >= 1000us) { ++displaced; }
        }
        check(displaced == result.tally.reordered,
              "exactly those arrive late, by the hold, and every other frame at once");
        auto const none
          = run(ImpairmentSpec{.reorder = Chance::always(), .reorderHold = 0us}, 5, 500);
        check(inOrder(none.arrivals), "a hold of zero reorders nothing");
    }
}

void testAWireOfLimitedSpeed() {
    std::printf("speed and queue\n");
    {
        // 1 Mbit/s: 8 us a byte, 10 ms for a frame of 1250 bytes. Ten frames at the same instant.
        auto const result = run(ImpairmentSpec{.byteTime = megabits(1)}, 1, 10, 0us, 1250);
        bool       paced  = result.arrivals.size() == 10;
        for(std::uint32_t i = 0; paced && i < 10; ++i) {
            paced = result.arrivals[i].index == i && result.arrivals[i].when == (i + 1) * 10'000us;
        }
        check(megabits(1) == 8000ns && megabits(10) == 800ns && megabits(100) == 80ns,
              "megabits(): 1 Mbit/s is 8 us a byte, 10 is 800 ns, 100 is 80 ns");
        check(paced,
              "ten frames of 1250 bytes sent at once over 1 Mbit/s arrive 10 ms apart, in order");
    }
    {
        // The same with room for four frames to wait: the first four are taken, the rest dropped.
        auto const result
          = run(ImpairmentSpec{.byteTime = megabits(1), .queueFrames = 4}, 1, 10, 0us, 1250);
        check(result.arrivals.size() == 4 && result.tally.queueDrops == 6
                && result.arrivals.back().index == 3,
              "with a queue of four, the first four of ten at once go through and six are dropped");
    }
    {
        // Sent no faster than the wire carries: nothing waits, nothing is dropped, however small the queue.
        auto const result
          = run(ImpairmentSpec{.byteTime = megabits(1), .queueFrames = 1}, 1, 50, 10'000us, 1250);
        bool steady = result.arrivals.size() == 50;
        for(std::uint32_t i = 0; steady && i < 50; ++i) {
            steady = result.arrivals[i].when == (i + 1) * 10'000us;
        }
        check(steady && result.tally.queueDrops == 0,
              "frames sent as fast as the wire carries them all go through a queue of one");
    }
    {
        // A lost frame has still taken its time on the wire: the next one is not early.
        Wire wire{
          ImpairmentSpec{.loss = Chance::always(), .byteTime = megabits(1)}
        };
        Dice dice{1};
        wire.offer(frame(0, 1250), at(0us), dice);
        wire.set(ImpairmentSpec{.byteTime = megabits(1)});
        wire.offer(frame(1, 1250), at(0us), dice);
        std::vector<std::uint32_t> early;
        wire.deliver(at(19'999us), [&](auto bytes) { early.push_back(indexOf(bytes)); });
        std::vector<std::uint32_t> onTime;
        wire.deliver(at(20'000us), [&](auto bytes) { onTime.push_back(indexOf(bytes)); });
        check(early.empty() && onTime == std::vector<std::uint32_t>{1},
              "a frame lost on the wire has still used the wire: the next arrives after both");
    }
}

void testTheRatesAreTheRatesAsked() {
    std::printf("rates\n");
    ImpairmentSpec const spec{.loss      = Chance::percent(10),
                              .corrupt   = Chance::percent(1),
                              .duplicate = Chance::percent(5),
                              .reorder   = Chance::percent(0, 50)};
    auto const           result = run(spec, 11, 200'000, 10us);
    auto const&          tally  = result.tally;
    auto const           near   = [](std::uint32_t got, double expected) {
        return got > expected * 0.93 && got < expected * 1.07;
    };
    check(near(tally.lost, 20'000), "10 % loss: " + std::to_string(tally.lost) + " of 200000 lost");
    check(near(tally.corrupted, 1800),
          "1 % corruption of those that arrive: " + std::to_string(tally.corrupted));
    check(near(tally.duplicated, 9000),
          "5 % duplication of those that arrive: " + std::to_string(tally.duplicated));
    check(near(tally.reordered, 900), "0.5 % held back: " + std::to_string(tally.reordered));
    check(tally.delivered == tally.offered - tally.lost + tally.duplicated
            && result.arrivals.size() == tally.delivered,
          "delivered = offered - lost + duplicated, and that many arrived");

    // Losses come one at a time as often as independent ones do: no runs, no rhythm. With 10 % loss, one lost
    // frame in ten is followed by another.
    std::vector<bool> arrived(200'000, false);
    for(auto const& arrival : result.arrivals) {
        if(arrival.index < arrived.size()) { arrived[arrival.index] = true; }
    }
    std::uint32_t pairs = 0;
    for(std::size_t i = 1; i < arrived.size(); ++i) {
        if(!arrived[i] && !arrived[i - 1]) { ++pairs; }
    }
    check(pairs > 1700 && pairs < 2300,
          "two losses in a row as often as chance has it: " + std::to_string(pairs)
            + " (2000 expected)");
}

void testTheWireIsAFunctionOfTheSeed() {
    std::printf("the seed\n");
    ImpairmentSpec const spec{.loss        = Chance::percent(5),
                              .corrupt     = Chance::percent(2),
                              .duplicate   = Chance::percent(3),
                              .reorder     = Chance::percent(4),
                              .delay       = 500us,
                              .jitter      = 700us,
                              .reorderHold = 2000us};
    auto const           first = run(spec, 42, 5000);
    auto const           again = run(spec, 42, 5000);
    auto const           other = run(spec, 43, 5000);
    check(first.arrivals == again.arrivals && first.tally == again.tally,
          "the same seed: the same frames, the same bytes, at the same instants");
    check(first.arrivals != other.arrivals && !(first.tally == other.tally),
          "another seed: another wire");

    // One setting changed, the others' decisions stay: of the frames that were doubled without loss, those that
    // still arrive with 20 % loss are doubled still, and no other is.
    auto const doubledIn = [](Run const& r) {
        std::vector<std::uint32_t> seen;
        std::vector<std::uint32_t> twice;
        for(auto const& arrival : r.arrivals) {
            // The number may be the corrupted part; such a frame is told apart by not counting it.
            if(arrival.bytes.size() >= 5 && arrival.bytes[4] != std::byte{0x5a}) { continue; }
            if(std::ranges::find(seen, arrival.index) != seen.end()) {
                twice.push_back(arrival.index);
            }
            seen.push_back(arrival.index);
        }
        std::ranges::sort(twice);
        return twice;
    };
    ImpairmentSpec noCorruption = spec;
    noCorruption.corrupt        = Chance::never();
    noCorruption.loss           = Chance::never();
    ImpairmentSpec moreLoss     = noCorruption;
    moreLoss.loss               = Chance::percent(20);
    auto const base             = run(noCorruption, 42, 5000);
    auto const lossy            = run(moreLoss, 42, 5000);
    auto const baseTwice        = doubledIn(base);
    auto const lossyTwice       = doubledIn(lossy);
    check(!lossyTwice.empty() && std::ranges::includes(baseTwice, lossyTwice),
          "loss switched on, same seed: every frame doubled then was doubled before ("
            + std::to_string(lossyTwice.size()) + " of " + std::to_string(baseTwice.size()) + ")");
    std::vector<bool> inBase(5000, false);
    std::vector<bool> inLossy(5000, false);
    for(auto const& arrival : base.arrivals) { inBase[arrival.index] = true; }
    for(auto const& arrival : lossy.arrivals) { inLossy[arrival.index] = true; }
    bool subset = true;
    for(std::size_t i = 0; i < 5000; ++i) { subset = subset && (inBase[i] || !inLossy[i]); }
    std::vector<std::uint32_t> survivors;
    for(auto const index : baseTwice) {
        if(inLossy[index]) { survivors.push_back(index); }
    }
    check(subset && base.tally.lost == 0 && lossy.tally.lost > 800 && survivors == lossyTwice,
          "and every doubled frame the loss spared is doubled still: the loss came, nothing else "
          "moved");
}

void testAScriptDecides() {
    std::printf("scripted dice\n");
    ImpairmentSpec const spec{.loss = Chance::percent(50), .duplicate = Chance::percent(50)};
    {
        // No script at all: every draw is zero, and zero is "no" to every question.
        Wire wire{spec};
        Dice dice{std::span<std::byte const>{}};
        int  arrived = 0;
        for(std::uint32_t i = 0; i < 100; ++i) { wire.offer(frame(i), at(0us), dice); }
        wire.deliver(at(0us), [&](auto) { ++arrived; });
        check(arrived == 100 && wire.tally().lost == 0 && wire.tally().duplicated == 0,
              "an empty script: nothing happens to any frame");
    }
    {
        // Six values a frame, four bytes each, low byte first. Frame 0: lost. Frame 1: doubled. Frame 2 on: the
        // script has ended.
        Bytes script(48, std::byte{0});
        for(std::size_t i = 0; i < 4; ++i) {
            script[i] = std::byte{0xff};
        }   // frame 0, the loss draw
        for(std::size_t i = 36; i < 40; ++i) {
            script[i] = std::byte{0xff};
        }   // frame 1, the duplicate draw
        Wire                       wire{spec};
        Dice                       dice{std::span<std::byte const>{script}};
        std::vector<std::uint32_t> order;
        for(std::uint32_t i = 0; i < 5; ++i) { wire.offer(frame(i), at(0us), dice); }
        wire.deliver(at(0us), [&](auto bytes) { order.push_back(indexOf(bytes)); });
        check(order == std::vector<std::uint32_t>{1, 1, 2, 3, 4},
              "a script: frame 0 lost, frame 1 doubled, and the frames after its end untouched");
    }
    {
        Dice all{std::span<std::byte const>{}};
        check(all.roll(Chance::always()) && !all.roll(Chance::percent(99, 99))
                && all.below(1000) == 0,
              "a drawn zero is yes to `always` only, and the least of any range");
        Bytes const top(4, std::byte{0xff});
        Dice        high{std::span<std::byte const>{top}};
        check(!high.roll(Chance::never()), "and the highest draw is still no to `never`");
        Dice high2{std::span<std::byte const>{top}};
        check(high2.roll(Chance{1}), "but yes to a chance of one in a million");
    }
    check(Chance::percent(2).millionths == 20'000 && Chance::percent(0, 25).millionths == 2500
            && Chance::percent(250) == Chance::always(),
          "percent(2) is 20000 millionths, percent(0, 25) 2500, and more than all is all");
}

}   // namespace

int main() {
    std::printf("Impairment\n");
    testAWireWithoutSettingsChangesNothing();
    testEachSettingDoesWhatItSays();
    testJitterAndReorderLetFramesOvertake();
    testAWireOfLimitedSpeed();
    testTheRatesAreTheRatesAsked();
    testTheWireIsAFunctionOfTheSeed();
    testAScriptDecides();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

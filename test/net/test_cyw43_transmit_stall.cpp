// The radio's transmit drain and its bound (Kvasir::CYW43::drainStaged, Cyw43Raw::drainTx): frames leave while the
// firmware grants bus credit, and a staged frame that cannot leave for 2 s is a stall the driver answers with a
// chip restart - the firmware stopped granting credit and only an inbound frame reopens it.
//
// And the fault injector's `send_ok_lost`, which withholds that credit: it counts EVENTS, as on every link driver -
// one count is one stall, held until the bound answers it. It used to count looks (one per poll with a frame
// waiting), so the count had to span 2 s at the loop's speed and was re-sized three times as the loop got faster
// (20000, 70000, 150000), each time after the fault suite failed with "tx_credit_stalls did not move".
//
// The drain is a function of its own for this test; the driver around it, chip restart included, is
// test_cyw43_association's.
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp"

#include <chrono>
#include <cstdio>
#include <deque>
#include <string>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using namespace std::chrono_literals;
using Kvasir::CYW43::TxDrain;
using Kvasir::Net::FaultKind;

// A time line of the test's own: nothing here reads a clock.
struct Timeline {
    using time_point = std::chrono::time_point<Timeline, std::chrono::milliseconds>;
};

using TimePoint = Timeline::time_point;
using Progress  = Kvasir::Net::Instant<Timeline>;

constexpr auto bound = 2000ms;   // Cyw43Raw::txStallTimeout

struct Frame {
    int id;
};

// The transmit staging ring's two calls.
struct Stage {
    std::deque<Frame> frames;

    Frame* front() { return frames.empty() ? nullptr : &frames.front(); }

    void pop() { frames.pop_front(); }
};

// The radio's bus: takes a frame while it has credit.
struct Radio {
    bool            credit{true};
    std::deque<int> sent;

    bool send(Frame const& frame) {
        if(!credit) { return false; }
        sent.push_back(frame.id);
        return true;
    }
};

auto& faults() { return Kvasir::Net::FaultInjectorT<true>::instance(); }

// One pass every `step` for `span` - the driver's loop, at the pace the test chooses - counting the stalls.
int passes(Stage&                    stage,
           Radio&                    radio,
           Progress&                 progressAt,
           TimePoint&                now,
           std::chrono::milliseconds span,
           std::chrono::milliseconds step = 1ms) {
    int        stalls = 0;
    auto const end    = now + span;
    while(now < end) {
        auto const drained = Kvasir::CYW43::drainStaged(
          stage,
          [&](Frame& f) { return radio.send(f); },
          faults(),
          progressAt,
          now,
          bound);
        if(drained == TxDrain::stalled) { ++stalls; }
        now += step;
    }
    return stalls;
}

// Passes until the first stall, at most `limit`: how long it took, or `limit` when none came.
std::chrono::milliseconds untilStall(Stage&                    stage,
                                     Radio&                    radio,
                                     Progress&                 progressAt,
                                     TimePoint&                now,
                                     std::chrono::milliseconds limit,
                                     std::chrono::milliseconds step = 1ms) {
    auto const start = now;
    while(now - start < limit) {
        auto const drained = Kvasir::CYW43::drainStaged(
          stage,
          [&](Frame& f) { return radio.send(f); },
          faults(),
          progressAt,
          now,
          bound);
        now += step;
        if(drained == TxDrain::stalled) { break; }
    }
    return now - start;
}

void framesLeaveWhileTheRadioTakesThem() {
    std::printf("frames and credit\n");
    faults().disarm();
    Stage stage{
      {{1}, {2}, {3}}
    };
    Radio     radio{};
    Progress  progressAt{};
    TimePoint now{1s};
    check(passes(stage, radio, progressAt, now, 1ms) == 0 && radio.sent.size() == 3,
          "three staged frames leave in one pass");

    radio.credit = false;
    stage.frames.push_back({4});
    check(passes(stage, radio, progressAt, now, 1900ms) == 0,
          "no credit for 1.9 s: backpressure, not a stall");
    radio.credit = true;
    check(passes(stage, radio, progressAt, now, 1ms) == 0 && radio.sent.back() == 4,
          "credit again: the frame leaves");

    radio.credit = false;
    stage.frames.push_back({5});
    check(passes(stage, radio, progressAt, now, 2100ms) == 1, "no credit past 2 s: one stall");
    check(passes(stage, radio, progressAt, now, 1900ms) == 0, "the bound starts again after it");
}

// The cases above start a second in. Here the last progress is at the time line's epoch, where a board's clock
// stands right after boot and every test clock starts: the bound runs from it all the same.
void theBoundRunsFromProgressAtTheEpoch() {
    std::printf("progress at the epoch\n");
    faults().disarm();
    Stage    stage{{{1}}};
    Radio    radio{};
    Progress progressAt{};
    auto     drain = [&](TimePoint now) {
        return Kvasir::CYW43::drainStaged(
          stage,
          [&](Frame& f) { return radio.send(f); },
          faults(),
          progressAt,
          now,
          bound);
    };
    check(drain(TimePoint{}) == TxDrain::progress && radio.sent.size() == 1,
          "a frame leaves at the epoch");
    radio.credit = false;
    stage.frames.push_back({2});
    check(drain(TimePoint{1000ms}) == TxDrain::waiting, "no credit a second later: waiting");
    check(drain(TimePoint{bound}) == TxDrain::waiting,
          "  ... and 2 s after the frame left, still waiting");
    check(drain(TimePoint{bound + 1ms}) == TxDrain::stalled,
          "  ... and one past it, a stall: the bound ran from the epoch");
}

void anInjectedLostCompletionIsOneStall() {
    std::printf("send_ok_lost\n");
    faults().disarm();
    Stage     stage{};
    Radio     radio{};   // the radio has credit all along: only the fault withholds it
    Progress  progressAt{};
    TimePoint now{1s};
    // At 1 ms a pass, 2 s is 2000 looks - a count that were looks would be gone after the first of them.
    faults().arm(FaultKind::sendOkLost, 1);
    stage.frames.push_back({1});
    auto const took = untilStall(stage, radio, progressAt, now, 3000ms);
    check(took > bound && took < bound + 10ms, "a withheld frame is a stall at the bound");
    check(radio.sent.empty(), "  ... the frame never left while it was withheld");
    check(faults().fired == 1, "  ... which used the one count up");
    check(!faults().armed(FaultKind::sendOkLost), "  ... so the fault is over by itself");
    check(passes(stage, radio, progressAt, now, 1ms) == 0 && radio.sent.size() == 1,
          "the next pass sends it");
    stage.frames.push_back({2});
    check(passes(stage, radio, progressAt, now, 3000ms) == 0 && radio.sent.size() == 2,
          "and the next frame, with no second stall");
}

void twoCountsAreTwoStalls() {
    faults().disarm();
    Stage     stage{{{1}}};
    Radio     radio{};
    Progress  progressAt{};
    TimePoint now{1s};
    faults().arm(FaultKind::sendOkLost, 2);
    // A slower loop changes nothing: the count is stalls, not passes.
    check(untilStall(stage, radio, progressAt, now, 3000ms, 10ms) < 3000ms,
          "two counts: a first stall");
    check(faults().armed(FaultKind::sendOkLost) && radio.sent.empty(),
          "  ... a count left, the frame still held");
    check(untilStall(stage, radio, progressAt, now, 3000ms, 10ms) < 3000ms,
          "  ... and a second stall");
    check(!faults().armed(FaultKind::sendOkLost) && radio.sent.empty(),
          "  ... and then the count is used up");
    check(passes(stage, radio, progressAt, now, 10ms, 10ms) == 0 && radio.sent.size() == 1,
          "  ... and the frame leaves");
}

void anArmedFaultWaitsForAFrame() {
    faults().disarm();
    Stage     stage{};
    Radio     radio{};
    Progress  progressAt{};
    TimePoint now{1s};
    faults().arm(FaultKind::sendOkLost, 1);
    check(passes(stage, radio, progressAt, now, 5000ms) == 0,
          "nothing to withhold while nothing is staged");
    check(faults().armed(FaultKind::sendOkLost), "  ... and the count is still there");
    faults().disarm();
}

}   // namespace

int main() {
    framesLeaveWhileTheRadioTakesThem();
    theBoundRunsFromProgressAtTheEpoch();
    anInjectedLostCompletionIsOneStall();
    twoCountsAreTwoStalls();
    anArmedFaultWaitsForAFrame();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

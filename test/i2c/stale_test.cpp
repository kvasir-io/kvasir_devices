/// A part that answers and delivers nothing new (`staleAfter` of a cyclic read group): it does not stay valid for
/// ever, it is brought up again, and that is said once. Three ways to deliver nothing: a check step that is never
/// ready, a decode that says `unchanged` every time, and a read that fails after a command the part acknowledged
/// (each acknowledge clears the engine's count of faults in a row, so that one never comes to a new bring-up either).
#include "Harness.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <kvasir/Devices/I2C/Bus.hpp>
#include <kvasir/Devices/I2C/Device.hpp>
#include <span>
#include <string_view>
#include <vector>

using namespace std::chrono_literals;
using namespace Kvasir::Test;
using namespace Kvasir::I2C;
using Kvasir::Link;

namespace {

/// A sensor as the cases need it: register 0x10 starts it (written by the Init, so a bring-up is seen on the wire),
/// 0x00 is its data-ready flag, 0x01 the reading.
struct Sensor {
    static constexpr std::uint8_t start  = 0x10;
    static constexpr std::uint8_t status = 0x00;
    static constexpr std::uint8_t data   = 0x01;

    RegisterModel<1> regs{0x31};
    bool             measuring{true};   ///< false: started or not, it has nothing new
    bool             startHelps{};      ///< a start command makes it measure again
    std::vector<FakeClock::time_point> starts;

    Sensor() {
        regs.set(status, {0x01});
        regs.set(data, {0x2A});
        regs.onWrite = [this](std::uint32_t reg, std::array<std::uint8_t, 1> const&) {
            if(reg != start) { return; }
            starts.push_back(FakeClock::now());
            if(startHelps) { measuring = true; }
        };
    }

    FakeBusResult operator()(std::uint8_t               address,
                             std::span<std::byte const> sent,
                             std::span<std::byte>       recv) {
        regs.set(status, {static_cast<std::uint8_t>(measuring ? 0x01 : 0x00)});
        return regs(address, sent, recv);
    }

    Sensor(Sensor const&)            = delete;
    Sensor& operator=(Sensor const&) = delete;
};

struct Part {
    static constexpr std::string_view name          = "PART";
    static constexpr Address7         address       = 0x31;
    static constexpr std::size_t      registerBytes = 1;
    static constexpr std::array       init{
      Kvasir::Engine::Step::write({.reg = Sensor::start, .payload = {0x01}})};
};

/// Says `unchanged` while the data-ready flag is clear: a motion sensor.
struct Reading {
    static constexpr auto       period = std::chrono::milliseconds{100};
    static constexpr std::array steps{
      Kvasir::Engine::Step::read({.reg = Sensor::status, .count = 2, .offset = 0})};
    using Sample = std::uint8_t;

    [[nodiscard]] static constexpr Kvasir::Engine::Outcome<Sample> decode(Kvasir::Bytes data) {
        if((data.u8(0) & 1U) == 0) { return Kvasir::Engine::Outcome<Sample>::unchanged(); }
        return Kvasir::Engine::Outcome<Sample>::ok(data.u8(1));
    }
};

struct Watched : Reading {
    static constexpr auto staleAfter = std::chrono::seconds{1};
};

struct WatchedChip : Part {
    using Reads = Kvasir::Engine::List<Watched>;
};

/// The same without the limit: a GNSS receiver, a touch controller.
struct FreeChip : Part {
    using Reads = Kvasir::Engine::List<Reading>;
};

struct OtherChip : FreeChip {
    static constexpr Address7 address = 0x32;
};

/// Asks for the data-ready flag in a step of its own and again 10 ms later: a CO2 sensor.
struct Polled {
    static constexpr auto       period     = std::chrono::milliseconds{200};
    static constexpr auto       staleAfter = std::chrono::seconds{1};
    static constexpr std::array steps{
      Kvasir::Engine::Step::read({.reg = Sensor::status, .count = 1, .offset = 0}),
      Kvasir::Engine::Step::check(std::chrono::milliseconds{10}),
      Kvasir::Engine::Step::read({.reg = Sensor::data, .count = 1, .offset = 1})};
    using Sample = std::uint8_t;

    [[nodiscard]] static constexpr bool ready(Kvasir::Bytes data) { return (data.u8(0) & 1U) != 0; }

    [[nodiscard]] static constexpr Sample decode(Kvasir::Bytes data) { return data.u8(1); }
};

struct PolledChip : Part {
    using Reads = Kvasir::Engine::List<Polled>;
};

/// A read behind a command: the command is acknowledged, the read may not be.
struct Commanded {
    static constexpr auto       period     = std::chrono::milliseconds{100};
    static constexpr auto       staleAfter = std::chrono::seconds{1};
    static constexpr std::array steps{
      Kvasir::Engine::Step::write({.reg = 0x20, .payload = {0x01}}),
      Kvasir::Engine::Step::read({.reg = Sensor::data, .count = 1, .offset = 0})};
    using Sample = std::uint8_t;

    [[nodiscard]] static constexpr Sample decode(Kvasir::Bytes data) { return data.u8(0); }
};

struct CommandedChip : Part {
    using Reads = Kvasir::Engine::List<Commanded>;
};

/// Two groups: the one with the limit goes quiet, the other goes on.
struct TwoChip : Part {
    struct Temperature {
        static constexpr auto       period = std::chrono::milliseconds{100};
        static constexpr std::array steps{
          Kvasir::Engine::Step::read({.reg = Sensor::data, .count = 1, .offset = 0})};
        using Sample = std::uint8_t;

        [[nodiscard]] static constexpr Sample decode(Kvasir::Bytes data) { return data.u8(0); }
    };

    using Reads = Kvasir::Engine::List<Temperature, Watched>;
};

/// The gaps between the starts from entry @p from on.
std::vector<std::chrono::milliseconds> gaps(std::vector<FakeClock::time_point> const& at,
                                            std::size_t                               from) {
    std::vector<std::chrono::milliseconds> g;
    for(std::size_t i = from + 1; i < at.size(); ++i) {
        g.push_back(std::chrono::duration_cast<std::chrono::milliseconds>(at[i] - at[i - 1]));
    }
    return g;
}

/// @p gap is @p limit and what the bring-up and the period put around it.
bool about(std::chrono::milliseconds gap,
           std::chrono::milliseconds limit) {
    return gap >= limit && gap < limit + 350ms;
}

/// A device of @p Chip that has delivered, and then has nothing new: what each of the three ways has in common.
/// @p quiet makes the part deliver nothing, @p speak undoes it.
template<typename Chip,
         typename Quiet,
         typename Speak>
void goesStale(I2cCase& testcase,
               Sensor&  part,
               Quiet    quiet,
               Speak    speak) {
    Dev<Chip> d{};
    check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
    auto const    first    = part.starts.size();
    std::uint16_t bringUps = d.bringUps();
    Log::reset();

    quiet();
    auto const from = FakeClock::now();
    runFor(d, 900ms);
    check(d.valid(), "within the limit the last sample stands");
    checkEq(part.starts.size(), first, "and the part is left alone");

    check(runUntil(d, [&] { return !d.valid(); }, 500ms), "past it the device is not valid");
    check(FakeClock::now() - from < 1300ms, "one limit after the last sample, and a period");
    checkEq(d.link(), Link::starting, "it is being brought up, not answering");
    checkEq(Log::warnings, 1, "and says so");
    check(runUntil(
            d,
            [&] { return part.starts.size() == first + 1; },
            100ms),
          "the Init is run again: the part is started");
    check(runUntil(d, [&] { return d.broughtUp(bringUps); }, 100ms), "counted by bringUps()");

    bool answered = false;
    for(int i = 0; i < 30000; ++i) {
        turn(d);
        answered = answered || d.answering() || d.valid();
    }
    check(!answered, "neither answering nor valid until there is a sample");
    auto const pauses = gaps(part.starts, first);
    check(pauses.size() >= 4 && about(pauses[0], 2s) && about(pauses[1], 4s) && about(pauses[2], 8s)
            && about(pauses[3], 8s),
          "brought up again and again, twice as late each time up to eight limits");
    checkEq(Log::warnings, 1, "said once for all of them");

    speak();
    check(runUntil(d, [&] { return d.valid(); }, 500ms), "valid with the next sample");
    checkEq(d.link(), Link::answering, "and answering");

    testcase.step("stale: the next spell is judged and said again");
    auto const before = part.starts.size();
    Log::reset();
    quiet();
    check(runUntil(d, [&] { return !d.valid(); }, 1300ms), "after one limit, not eight");
    check(runUntil(d, [&] { return part.starts.size() == before + 1; }, 100ms), "brought up");
    checkEq(Log::warnings, 1, "said again");
    speak();
    check(runUntil(d, [&] { return d.valid(); }, 500ms), "and back");
}

void ways() {
    I2cCase testcase{"stale: a check step that is never ready again"};
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        goesStale<PolledChip>(
          testcase,
          part,
          [&] { part.measuring = false; },
          [&] { part.measuring = true; });
    }
    testcase.next("stale: a decode that says unchanged every time");
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        goesStale<WatchedChip>(
          testcase,
          part,
          [&] { part.measuring = false; },
          [&] { part.measuring = true; });
    }
    testcase.next("stale: a command that is acknowledged and a read that is not");
    {
        Sensor           part;
        bool             deaf = false;
        ScopedHook const answering{
          FakeBus::respond,
          [&](std::uint8_t address, std::span<std::byte const> sent, std::span<std::byte> recv) {
              if(deaf && !recv.empty()) { return FakeBusResult::nack; }
              return part(address, sent, recv);
          }};
        goesStale<CommandedChip>(testcase, part, [&] { deaf = true; }, [&] { deaf = false; });
    }
}

/// What the bring-up is for: a part that lost its mode measures again after it.
void recovers() {
    I2cCase const testcase{"stale: the bring-up starts the part again, and it is valid by itself"};
    Sensor        part;
    ScopedHook const answering{FakeBus::respond, std::ref(part)};
    Dev<PolledChip>  d{};
    check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
    auto const samples = d.samples();
    part.measuring     = false;
    part.startHelps    = true;
    check(runUntil(d, [&] { return !d.valid(); }, 1300ms), "the part stopped: noticed");
    check(runUntil(d, [&] { return d.valid(); }, 300ms), "and it is back without anybody's help");
    checkEq(part.starts.size(), std::size_t{2}, "one new start was enough");
    check(d.samples() > samples, "new samples");
    runFor(d, 5s);
    check(d.valid() && part.starts.size() == 2, "and it stays");
}

/// A part that never delivers its first sample.
void never() {
    I2cCase const testcase{"stale: a part that comes up and never measures is started again too"};
    Sensor        part;
    part.measuring = false;
    ScopedHook const answering{FakeBus::respond, std::ref(part)};
    Dev<WatchedChip> d{};
    check(runUntil(d, [&] { return d.answering(); }, 100ms), "up");
    check(runUntil(d, [&] { return part.starts.size() == 2; }, 1300ms), "started again");
    checkEq(Log::warnings, 1, "and said");
}

/// What must not be taken for a part that is stuck.
void leftAlone() {
    I2cCase testcase{"stale: a group that states no limit may have nothing new for ever"};
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        Dev<FreeChip>    d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        part.measuring = false;
        Log::reset();
        runFor(d, 60s);
        check(d.valid() && d.answering(), "valid throughout");
        checkEq(part.starts.size(), std::size_t{1}, "one bring-up");
        checkEq(d.bringUps(), 1U, "as counted");
        checkEq(Log::warnings, 0, "nothing to say");
    }

    testcase.next("stale: now and then a new sample is enough");
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        Dev<WatchedChip> d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        for(int i = 0; i < 20; ++i) {   // one sample in 900 ms
            part.measuring = false;
            runFor(d, 800ms);
            part.measuring = true;
            runFor(d, 100ms);
        }
        check(d.valid(), "valid");
        checkEq(part.starts.size(), std::size_t{1}, "one bring-up");
        checkEq(Log::warnings, 0, "nothing to say");
    }

    testcase.next("stale: a parked group is not judged, and period<G>() starts over");
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        Dev<WatchedChip> d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        part.measuring = false;   // put into power-down by its user ...
        d.period<Watched>(0ms);   // ... who parks the group
        runFor(d, 10s);
        d.request<Watched>();
        runFor(d, 10s);
        d.request<Watched>();
        runFor(d, 10s);
        checkEq(part.starts.size(), std::size_t{1}, "left in power-down, asked twice or not");
        checkEq(Log::warnings, 0, "nothing to say");
        d.period<Watched>(100ms);
        runFor(d, 900ms);
        checkEq(part.starts.size(), std::size_t{1}, "back at a period: a whole limit from now");
        check(runUntil(d, [&] { return part.starts.size() == 2; }, 400ms), "then it is judged");
    }

    testcase.next("stale: a group that is stale already is parked, and that is the end of it");
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        Dev<WatchedChip> d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        part.measuring = false;
        check(runUntil(d, [&] { return part.starts.size() == 2; }, 1300ms), "brought up again");
        runFor(d, 500ms);
        checkEq(d.link(), Link::starting, "stale");
        d.period<Watched>(0ms);
        runFor(d, 10ms);
        checkEq(d.link(), Link::answering, "parked: nothing is expected of it any more");
        check(!d.valid(), "and it has no reading of now");
        Log::reset();
        runFor(d, 60s);
        checkEq(d.link(), Link::answering, "still answering");
        checkEq(part.starts.size(), std::size_t{2}, "and not started again");
        checkEq(Log::warnings, 0, "nothing to say");
    }

    testcase.next("stale: a group slower than its limit is judged by two runs, never by one");
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        Dev<WatchedChip> d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        d.period<Watched>(10s);
        part.measuring = false;
        runFor(d, 15s);
        check(d.valid(), "one run without a sample says nothing about the part");
        part.measuring = true;
        runFor(d, 10s);
        part.measuring = false;
        runFor(d, 10s);
        check(d.valid(), "nor does one now and then");
        checkEq(part.starts.size(), std::size_t{1}, "one bring-up");
        check(runUntil(d, [&] { return !d.valid(); }, 10s), "two in a row do");
    }

    testcase.next("stale: a part that is gone is absent, not stale");
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        Dev<WatchedChip> d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        Log::reset();
        FakeBus::respond = alwaysNak;
        check(runUntil(d, [&] { return d.absent(); }, 1s), "parked");
        runFor(d, 20s);
        check(d.absent(), "still parked");
        checkEq(Log::warnings, 1, "the one line that it is absent");
    }

    testcase.next("stale: the time a part was away does not count against it");
    {
        Sensor                part;
        bool                  gone = false;
        FakeClock::time_point back = FakeClock::time_point::max();
        ScopedHook const      answering{
          FakeBus::respond,
          [&](std::uint8_t address, std::span<std::byte const> sent, std::span<std::byte> recv) {
              if(gone) { return FakeBusResult::nack; }
              // from then on it needs 300 ms from its start to its first sample
              if(FakeClock::now() >= back) {
                  part.measuring
                    = part.starts.back() >= back && FakeClock::now() - part.starts.back() >= 300ms;
              }
              return part(address, sent, recv);
          }};
        Dev<WatchedChip> d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        part.measuring = false;
        runFor(d, 150ms);   // one run without a sample at least: the time counts
        gone = true;
        check(runUntil(d, [&] { return d.absent(); }, 1s), "then it is gone");
        runFor(d, 20s);
        Log::reset();
        gone = false;
        back = FakeClock::now();
        check(runUntil(d, [&] { return d.valid(); }, 90s), "back and valid");
        checkEq(part.starts.size(), std::size_t{2}, "started once for it");
        checkEq(Log::warnings, 0, "and not taken for stuck");
    }
}

/// An application that sets the rate again and again, the same one or another: the time goes on.
void periodSetAgain() {
    I2cCase testcase{"stale: a period that is set again does not start the time over"};
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        Dev<WatchedChip> d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        part.measuring = false;
        for(int i = 0; i < 3; ++i) {
            d.period<Watched>(100ms);
            runFor(d, 900ms);
        }
        check(!d.valid(), "the same period every 900 ms: judged all the same");
        checkEq(part.starts.size(), std::size_t{2}, "and brought up again");
    }

    testcase.next("stale: nor does a changed one");
    {
        Sensor           part;
        ScopedHook const answering{FakeBus::respond, std::ref(part)};
        Dev<WatchedChip> d{};
        check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
        part.measuring = false;
        for(int i = 0; i < 3; ++i) {
            d.period<Watched>(i % 2 == 0 ? 50ms : 100ms);
            runFor(d, 900ms);
        }
        check(!d.valid(), "50 ms and 100 ms in turn: judged");
        checkEq(d.link(), Link::starting, "and a new period does not make it a good part");
    }
}

/// One group with the limit stops, another goes on: the device is not valid, and which group it is can be asked.
void twoGroups() {
    I2cCase const    testcase{"stale: one quiet group is enough, whatever the others deliver"};
    Sensor           part;
    ScopedHook const answering{FakeBus::respond, std::ref(part)};
    Dev<TwoChip>     d{};
    check(runUntil(d, [&] { return d.valid(); }, 500ms), "up and valid");
    part.measuring = false;
    check(runUntil(d, [&] { return part.starts.size() == 2; }, 1300ms), "brought up again");
    runFor(d, 500ms);
    check(d.seq<TwoChip::Temperature>() > 0 && !d.valid(),
          "the other group's samples do not hide it");
    part.measuring = true;
    check(runUntil(d, [&] { return d.valid<Watched>(); }, 300ms), "and it is back");
}

/// Through a Bus: the engine's calls go through the set's own dispatch (SetOps), not through the chip's table.
void onABus() {
    I2cCase const testcase{"stale: the same behind a Bus, beside a part without the limit"};

    Sensor           part;
    RegisterModel<1> other{0x32};
    other.set(0x00, {0x00, 0x00});
    ScopedHook const answering{
      FakeBus::respond,
      [&](std::uint8_t address, std::span<std::byte const> sent, std::span<std::byte> recv) {
          return address == 0x32 ? other(address, sent, recv) : part(address, sent, recv);
      }};
    Kvasir::I2C::Bus<FakeBus, FakeClock, Dev<WatchedChip>, Dev<OtherChip>> bus{};
    auto& d = bus.get<Dev<WatchedChip>>();
    check(runUntil(bus, [&] { return d.valid(); }, 500ms), "up and valid");
    part.measuring = false;
    check(runUntil(bus, [&] { return part.starts.size() == 2; }, 1300ms), "brought up again");
    runFor(bus, 5s);
    check(!d.valid(), "not valid");
    checkEq(bus.get<Dev<OtherChip>>().bringUps(), 1U, "the other part is left alone");
}

}   // namespace

int main() {
    ways();
    recovers();
    never();
    leftAlone();
    periodSetAgain();
    twoGroups();
    onABus();
    return finish();
}

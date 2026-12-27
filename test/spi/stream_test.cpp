/// The SPI drivers that are not chip descriptions - NOR flash, ADS131M0x, ADS8675 - against models of
/// their parts.
#include "Harness.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <kd/Check.hpp>
#include <kvasir/Devices/SPI/chips/Ads131m0X.hpp>
#include <kvasir/Devices/SPI/chips/Ads8675.hpp>
#include <kvasir/Devices/SPI/chips/NorFlash.hpp>
#include <map>
#include <optional>
#include <support/FakeClock.hpp>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
using namespace Kvasir::Test;
using Kvasir::Test::Spi::Pins;
namespace A = Kvasir::SPI;

namespace {

struct Tag {};

using Bus = QueuedSpi::Bus<Tag>;

void fresh() { Spi::Harness::fresh<Bus>(); }

/// 100 us turns, the clock first; `turn` runs the device (and whatever its case drives with it).
template<typename BusTurn>
void run(std::chrono::microseconds span,
         BusTurn                   turn) {
    Spi::Harness::runFor<Bus>(turn,
                              span,
                              Spi::Loop{.step = 100us, .order = Spi::ClockOrder::first});
}

/// A W25Q-like flash: JEDEC EF 40 18, status BUSY for `busyFor` after a program or erase, WEL gating.
struct Flash {
    std::map<std::uint32_t, std::uint8_t> mem;
    std::uint32_t                         seenRises{};
    std::vector<std::uint8_t>             frame;
    bool                                  wel{};
    FakeClock::time_point                 busyUntil;
    std::chrono::milliseconds             busyFor{2};

    [[nodiscard]] bool busy() const { return FakeClock::now() < busyUntil; }

    [[nodiscard]] std::uint8_t read(std::uint32_t a) const {
        auto const it = mem.find(a);
        return it == mem.end() ? 0xFF : it->second;
    }

    void end() {
        if(frame.empty()) { return; }
        auto const cmd  = frame[0];
        auto const addr = frame.size() >= 4 ? (std::uint32_t{frame[1]} << 16U)
                                                | (std::uint32_t{frame[2]} << 8U) | frame[3]
                                            : 0U;
        if(busy() && cmd != 0x05) {
            frame.clear();
            return;   // everything but Read Status ignored while busy
        }
        switch(cmd) {
        case 0x06: wel = true; break;
        case 0x20:
            if(wel) {
                for(std::uint32_t i = 0; i < 4096; ++i) { mem.erase(addr + i); }
                busyUntil = FakeClock::now() + busyFor;
                wel       = false;
            }
            break;
        case 0x02:
            if(wel) {
                for(std::size_t i = 4; i < frame.size(); ++i) {
                    mem[addr + static_cast<std::uint32_t>(i - 4)] = static_cast<std::uint8_t>(
                      read(addr + static_cast<std::uint32_t>(i - 4)) & frame[i]);
                }
                busyUntil = FakeClock::now() + busyFor;
                wel       = false;
            }
            break;
        default: break;
        }
        frame.clear();
    }

    std::uint8_t exchange(std::uint8_t mosi) {
        if(Pins::rises[Spi::Cs::id] != seenRises) {
            seenRises = Pins::rises[Spi::Cs::id];
            end();
        }
        auto const i = frame.size();
        frame.push_back(mosi);
        if(i == 0) { return 0xFF; }
        switch(frame[0]) {
        case 0x9F:
            return std::array<std::uint8_t, 3>{0xEF, 0x40, 0x18}[std::min<std::size_t>(i - 1, 2)];
        case 0x05: return static_cast<std::uint8_t>((busy() ? 0x01 : 0x00) | (wel ? 0x02 : 0x00));
        case 0x03:
            if(i >= 4) {
                auto const addr
                  = (std::uint32_t{frame[1]} << 16U) | (std::uint32_t{frame[2]} << 8U) | frame[3];
                return read(addr + static_cast<std::uint32_t>(i - 4));
            }
            return 0xFF;
        default: return 0xFF;
        }
    }
};

Flash flash{};

void norFlash() {
    testCase("NOR flash: JEDEC, sector erase, page program, read back");
    fresh();
    flash         = Flash{};
    Bus::exchange = [](std::uint8_t m) { return flash.exchange(m); };
    A::NorFlash<Bus, FakeClock, Spi::Cs> f{};
    Spi::BusScope<Bus> const             fScope{};
    auto const                           until = [&](auto pred) {
        run(2s, [&] {
            f.turn();
            if(pred()) { return; }
        });
    };
    check(f.readJedec(), "readJedec started");
    until([&] { return f.finished(); });
    check(f.takeDone() && f.lastOk() && f.answering(), "answering");
    check(f.jedec().manufacturer == 0xEF && f.jedec().bytes() == (16U << 20), "Winbond, 16 MB");
    flash.mem[0x1000] = 0x12;
    check(f.eraseSector(0x1000), "erase started");
    run(100ms, [&] { f.turn(); });
    check(f.takeDone() && f.lastOk(), "erased");
    check(flash.read(0x1000) == 0xFF, "the byte is erased");
    std::array<std::byte, 16> page{};
    for(std::size_t i = 0; i < page.size(); ++i) {
        page[i] = std::byte{static_cast<std::uint8_t>(i * 3U)};
    }
    check(f.program(0x1000, page), "program started");
    run(100ms, [&] { f.turn(); });
    check(f.takeDone() && f.lastOk(), "programmed");
    std::array<std::byte, 16> back{};
    check(f.read(0x1000, back), "read started");
    run(20ms, [&] { f.turn(); });
    check(f.takeDone() && f.lastOk() && back == page, "the same bytes back");

    testCase("NOR flash: a part that stays busy past the timeout");
    flash.busyFor = 5s;
    check(f.eraseSector(0x2000), "erase started");
    run(2s, [&] { f.turn(); });
    check(f.takeDone() && f.result() == decltype(f)::Result::timedOut, "timedOut");
    checkEq(f.timeouts(), 1U, "counted");
}

/// An ADS131M02: a RESET answered by FF22h in the next frame's response word; data frames carry
/// channel words 0x123400 and 0xFEDC00.
struct M0x {
    std::uint32_t                seenRises{};
    std::size_t                  at{};
    bool                         resetSeen{};
    std::vector<std::uint8_t>    cmd;
    std::array<std::uint8_t, 12> out{};

    std::uint8_t exchange(std::uint8_t mosi) {
        if(Pins::rises[Spi::Cs::id] != seenRises) {
            seenRises = Pins::rises[Spi::Cs::id];
            if(cmd.size() >= 2 && cmd[0] == 0x00 && cmd[1] == 0x11) { resetSeen = true; }
            out
              = resetSeen
                ? std::array<std::uint8_t, 12>{0xFF, 0x22, 0, 0x12, 0x34, 0, 0xFE, 0xDC, 0, 0, 0, 0}
                : std::array<std::uint8_t, 12>{};
            if(resetSeen && cmd.size() >= 2 && cmd[0] == 0x00 && cmd[1] == 0x00) {
                out[0] = 0x05;   // a status word after the acknowledge
                out[1] = 0x00;
            }
            cmd.clear();
            at = 0;
        }
        cmd.push_back(mosi);
        return out[at++ % out.size()];
    }
};

M0x m0x{};

struct M02 {
    static constexpr std::size_t channels     = 2;
    static constexpr auto        startupDelay = std::chrono::milliseconds{10};
};

void ads131m0x() {
    testCase("ADS131M02: reset acknowledged, two frames a reading, channel codes");
    fresh();
    m0x           = M0x{};
    Bus::exchange = [](std::uint8_t m) { return m0x.exchange(m); };
    A::Ads131m0X<Bus, FakeClock, Spi::Cs, Spi::Drdy, M02> adc{};
    Spi::BusScope<Bus> const                              adcScope{};
    Pins::level[Spi::Drdy::id] = false;
    check(adc.link() == Kvasir::Link::starting, "starting");
    // reset at 10 ms, the acknowledge a millisecond on, then a reading every 5 ms: the first
    // two are the fast-settling filter's (ADS131M04.md:1331-1334) and read off the part unkept
    run(19ms, [&] { adc.turn(); });
    check(adc.answering() && adc.link() == Kvasir::Link::answering,
          "present after the acknowledge");
    checkEq(adc.discarded(), 2U, "the first two readings dropped");
    check(adc.samples() == 0 && !adc.valid(), "nothing published yet");
    run(6ms, [&] { adc.turn(); });
    checkEq(adc.samples(), 1U, "the third reading is the first one kept");
    run(175ms, [&] { adc.turn(); });
    check(adc.valid() && adc.samples() >= 5, "readings");
    checkEq(adc.discarded(), 2U, "and no more dropped");
    checkEq(adc.latest()[0], static_cast<std::int16_t>(0x1234), "channel 0");
    checkEq(adc.latest()[1], static_cast<std::int16_t>(0xFEDC), "channel 1");
    bool mode1 = true;
    for(auto const& f : Bus::frames) { mode1 = mode1 && f.setup.mode == 1 && f.mosi.size() == 12; }
    check(mode1, "mode 1, full frames of 4 words");
}

void ads131m0xQuiet() {
    testCase(
      "ADS131M02: DRDY that stays high ends the readings, and the part is reset until it converts");
    fresh();
    m0x           = M0x{};
    Bus::exchange = [](std::uint8_t m) { return m0x.exchange(m); };
    A::Ads131m0X<Bus, FakeClock, Spi::Cs, Spi::Drdy, M02> adc{};
    Spi::BusScope<Bus> const                              adcScope{};
    Pins::level[Spi::Drdy::id] = false;
    run(200ms, [&] { adc.turn(); });
    check(adc.valid(), "readings");
    Pins::level[Spi::Drdy::id] = true;
    run(20ms, [&] { adc.turn(); });
    Pins::level[Spi::Drdy::id] = false;
    run(10ms, [&] { adc.turn(); });
    check(adc.valid() && adc.discarded() == 2 && adc.errors() == 0, "a short pause is none");
    Pins::level[Spi::Drdy::id] = true;
    Log::reset();
    auto const n = adc.samples();
    check(Spi::Harness::runUntil<Bus>(
            adc,
            [&] { return !adc.answering(); },
            200ms),
          "noticed within drdyTimeout");
    check(!adc.valid() && !adc.voltage(0), "no reading is handed out as a new one");
    check(adc.link() != Kvasir::Link::answering, "and link() says so");
    run(1s, [&] { adc.turn(); });
    check(adc.link() == Kvasir::Link::absent, "absent: it acknowledges, but it does not convert");
    check(adc.errors() >= 3, "counted");
    check(Log::warnings >= 1 && Log::warnings <= 6, "logged, and not every time");
    Pins::level[Spi::Drdy::id] = false;
    run(200ms, [&] { adc.turn(); });
    check(adc.link() == Kvasir::Link::answering && adc.valid() && adc.samples() > n,
          "readings again once DRDY falls");
    checkEq(adc.latest()[0], static_cast<std::int16_t>(0x1234), "the right one");
}

/// An ADS8675 with a steady input: the commands on RANGE_SEL (14h) and DATAOUT_CTL (10h), a register word in the
/// frame after its read, conversions in the range the part really has, the range behind them when DATAOUT_CTL's
/// RANGE_INCL asks for it (ADS8675.md 7.5.3, 7.6.1.5, 7.6.1.6), both registers back at 0 after a reset.
struct Sar {
    static constexpr std::int32_t inputMicroVolt = 80'000;

    std::uint32_t               resets{};
    std::vector<std::uint8_t>   cmd;
    std::uint16_t               rangeSel{};
    std::uint16_t               dataOut{};
    std::optional<std::uint8_t> readPending{};
    /// Turned over in the next frame's output word.
    std::uint32_t flipMiso{};
    /// It does not hold DATAOUT_CTL.
    bool                        noDataOut{};
    std::array<std::uint8_t, 4> out{};
    std::size_t                 at{};

    void powerLoss() {
        rangeSel = 0;
        dataOut  = 0;
        readPending.reset();
    }

    /// Offset binary, bipolar: RANGE_SEL 0100b is +-0.625 x VREF, the 0000b of a reset +-3 x VREF (Table 7-16).
    [[nodiscard]] std::uint32_t word() const {
        if(readPending) { return std::uint32_t{*readPending == 0x10 ? dataOut : rangeSel} << 16U; }
        auto const range = rangeSel & 0x0FU;
        auto const code
          = static_cast<std::uint32_t>(8192 + inputMicroVolt * 2 / (range == 4 ? 625 : 3000));
        return (code << 18U) | ((dataOut & 0x0100U) != 0 ? range << 14U : 0U);
    }

    std::uint8_t exchange(std::uint8_t mosi) {
        if(Pins::rises[Spi::Rst::id] != resets) {
            resets = Pins::rises[Spi::Rst::id];
            powerLoss();
        }
        if(at == 0) {
            // the frame's output is decided when it starts
            auto const w = word() ^ std::exchange(flipMiso, 0U);
            readPending.reset();
            out = {static_cast<std::uint8_t>(w >> 24U),
                   static_cast<std::uint8_t>(w >> 16U),
                   static_cast<std::uint8_t>(w >> 8U),
                   static_cast<std::uint8_t>(w)};
        }
        cmd.push_back(mosi);
        auto const v = out[at++];
        if(cmd.size() == 4) {
            auto const data = static_cast<std::uint16_t>((cmd[2] << 8U) | cmd[3]);
            if(cmd[0] == 0xD0 && cmd[1] == 0x14) { rangeSel = data; }
            if(cmd[0] == 0xD0 && cmd[1] == 0x10 && !noDataOut) { dataOut = data; }
            if(cmd[0] == 0xC8) { readPending = cmd[1]; }
            cmd.clear();
            at = 0;
        }
        return v;
    }
};

Sar sar{};

using Ads8675 = A::Ads8675<Bus, FakeClock, Spi::Cs, Spi::Rvs, Spi::Rst>;

/// The driver on the model, with the values it handed out. `scope` last: the bus empties while the driver lives.
struct SarBench {
    std::vector<std::int32_t> got{};
    Ads8675 adc{[this](Kvasir::Units::MicroVolt v) { got.push_back(Kvasir::Units::value(v)); }};
    Spi::BusScope<Bus> const scope{};

    void run(std::chrono::microseconds span) {
        ::run(span, [&] {
            adc.turn();
            // the part is never reset under a frame that is still on the wire
            if(adc.inFlight() && !Pins::level[Spi::Rst::id]) { resetUnderFrame = true; }
        });
    }

    /// The sample timer: a conversion starts at CS's rising edge only, and its end is one RVS edge.
    void sample(bool edgeSeen = true) {
        auto const before = Pins::rises[Spi::Cs::id];
        adc.sampleCallback();
        if(Pins::rises[Spi::Cs::id] != before && edgeSeen) { adc.pinInterrupt(); }
    }

    void sampleFor(std::chrono::milliseconds span) {
        for(auto const until = FakeClock::now() + span; FakeClock::now() < until;) {
            sample();
            run(1ms);
        }
    }

    [[nodiscard]] bool onlyTheInput() const {
        return std::ranges::all_of(got, [](auto v) { return v == Sar::inputMicroVolt; });
    }

    bool resetUnderFrame{};
};

void freshSar() {
    fresh();
    sar           = Sar{};
    Bus::exchange = [](std::uint8_t m) { return sar.exchange(m); };
}

void ads8675() {
    testCase("ADS8675: RANGE_SEL written and read back, samples through the callback");
    freshSar();
    SarBench b{};
    auto&    adc = b.adc;
    b.run(1s);
    check(adc.ready(), "ready after the read-back");
    checkEq(sar.rangeSel, 0x0004U, "RANGE_SEL 0x04");
    checkEq(sar.dataOut, 0x0100U, "DATAOUT_CTL: RANGE_INCL and nothing else");
    for(int i = 0; i < 10; ++i) {
        b.sample();
        b.run(1ms);
    }
    checkEq(b.got.size(), 10U, "ten samples");
    check(b.onlyTheInput(), "+256 counts at 312.5 uV each");
    checkEq(adc.errors(), 0U, "no errors");
    check(adc.link() == Kvasir::Link::answering, "answering");

    testCase("ADS8675: a sample due while the frame is still on the wire is skipped and logged");
    Log::reset();
    adc.sampleCallback();   // CS high: a conversion
    adc.pinInterrupt();     // RVS: the frame is submitted, on the wire until the next tick
    adc.sampleCallback();   // the next sample already: skipped, CS left alone
    checkEq(adc.skipped(), 1U, "skipped");
    checkEq(adc.errors(), 1U, "in errors() too");
    b.run(1ms);
    checkEq(b.got.size(), 11U, "the frame on the wire still delivered its sample");
    check(Log::warnings >= 1, "turn() logged it");

    testCase("ADS8675: a frame the master refuses puts CS back low so the next sample can start");
    static std::array<std::byte, 1> const one{std::byte{0xA5}};
    Bus::stall   = true;   // nothing completes: fill the master's queue
    int accepted = 0;
    for(int i = 0; i < 12; ++i) {
        if(Bus::submit(Bus::Request{.lines = {}, .tx = one})) { ++accepted; }
    }
    check(accepted < 12, "the queue is full");
    adc.sampleCallback();   // CS high
    check(Pins::level[Spi::Cs::id], "CS high for the conversion");
    adc.pinInterrupt();   // RVS: the frame is refused
    check(!Pins::level[Spi::Cs::id], "CS back low: the next sample makes an edge again");
    checkEq(adc.errors(), 2U, "the lost sample counted");
    check(!adc.inFlight(), "nothing in flight");
    Bus::stall = false;
    b.run(Ads8675::sampleTimeout + 5ms);
    checkEq(adc.restarts(), 0U, "one lost sample, and no reset for it");
}

void ads8675NoRvs() {
    testCase("ADS8675: RVS that never rises is a failed bring-up, tried again until it does");
    freshSar();
    Pins::level[Spi::Rvs::id] = false;
    SarBench b{};
    b.run(400ms);
    check(b.adc.link() == Kvasir::Link::starting, "starting");
    b.run(5s);
    check(b.adc.link() == Kvasir::Link::absent, "absent after three bring-ups");
    check(b.adc.errors() >= 3 && Pins::rises[Spi::Rst::id] >= 3, "each counted, each from reset");
    check(Log::warnings >= 1 && Log::warnings <= 6, "logged, and not every time");
    Pins::level[Spi::Rvs::id] = true;
    b.run(1500ms);
    check(b.adc.link() == Kvasir::Link::answering, "up as soon as RVS works");
    b.sampleFor(20ms);
    check(b.got.size() >= 19 && b.onlyTheInput(), "and samples come");
}

void ads8675SlowRvs() {
    testCase("ADS8675: RVS that takes 5 ms in the bring-up is waited for");
    freshSar();
    SarBench b{};
    auto     csHighSince = FakeClock::now();
    auto     seenRises   = Pins::rises[Spi::Cs::id];
    ::run(1s, [&] {
        b.adc.turn();
        if(Pins::rises[Spi::Cs::id] != seenRises) {
            seenRises   = Pins::rises[Spi::Cs::id];
            csHighSince = FakeClock::now();
        }
        Pins::level[Spi::Rvs::id] = FakeClock::now() - csHighSince >= 5ms;
    });
    check(b.adc.ready() && b.adc.errors() == 0, "up at the first try");
    checkEq(Pins::rises[Spi::Rst::id], 1U, "one reset");
}

void ads8675HalfConfigured() {
    testCase("ADS8675: a part that holds RANGE_SEL but not DATAOUT_CTL is not ready");
    freshSar();
    sar.noDataOut = true;
    SarBench b{};
    bool     ready = false;
    ::run(3s, [&] {
        b.adc.turn();
        ready = ready || b.adc.ready();
    });
    check(!ready && b.adc.link() == Kvasir::Link::absent, "never");
    check(Log::warnings >= 1, "logged");
    sar.noDataOut = false;
    b.run(1500ms);
    check(b.adc.ready() && b.adc.link() == Kvasir::Link::answering, "up once it does");
}

void ads8675NoEdges() {
    testCase("ADS8675: a part that comes up and never delivers a sample is absent, not answering");
    freshSar();
    SarBench b{};
    b.run(1s);
    check(b.adc.link() == Kvasir::Link::answering, "answering: nothing was asked for yet");
    b.sample(false);
    b.run(Ads8675::sampleTimeout + 1ms);
    int answering = 0;
    for(auto const until = FakeClock::now() + 5s; FakeClock::now() < until;) {
        b.sample(false);
        b.run(1ms);
        answering += b.adc.link() == Kvasir::Link::answering || b.adc.answering() ? 1 : 0;
    }
    checkEq(answering, 0, "never answering from the first restart on");
    check(b.adc.link() == Kvasir::Link::absent, "absent");
    check(b.adc.restarts() >= 3 && b.got.empty(), "started over again and again");
    b.sampleFor(1500ms);
    check(b.adc.link() == Kvasir::Link::answering && b.got.size() > 100, "until samples come");

    testCase("ADS8675: the same for samples that are always in a wrong range");
    auto const n = b.got.size();
    for(auto const until = FakeClock::now() + 5s; FakeClock::now() < until;) {
        sar.flipMiso = b.adc.ready() ? 1U << 16U : 0U;
        b.sample();
        b.run(1ms);
    }
    check(b.adc.link() == Kvasir::Link::absent && b.got.size() == n, "absent");
    sar.flipMiso = 0;
    b.run(1s);   // nobody asks: at most the restart that was due
    auto const restarts = b.adc.restarts();
    b.run(2s);
    checkEq(b.adc.restarts(), restarts, "no restart while nobody asks");
    b.sampleFor(1500ms);
    check(b.adc.link() == Kvasir::Link::answering && b.onlyTheInput(), "until good ones come");
}

void ads8675Slow() {
    testCase(
      "ADS8675: a sample every 250 ms: a disturbed frame or two cost their sample, no reset");
    freshSar();
    SarBench   b{};
    auto const every250ms = [&](int count, bool edgeSeen = true) {
        for(int i = 0; i < count; ++i) {
            b.sample(edgeSeen);
            b.run(250ms);
        }
    };
    b.run(1s);
    every250ms(4);
    sar.flipMiso = 1U << 16U;
    every250ms(4);
    Bus::overrunNext = true;
    every250ms(1);
    sar.flipMiso = 1U << 16U;
    every250ms(3);
    checkEq(b.got.size(), 9U, "nine of twelve");
    checkEq(b.adc.restarts(), 0U, "no reset");
    check(b.adc.wrongRange() == 2 && b.adc.errors() == 3, "each counted");

    testCase("ADS8675: the same rate: a lost edge and a lost range still start the part over");
    b.sample(false);
    b.run(Ads8675::sampleTimeout + 1ms);
    checkEq(b.adc.restarts(), 1U, "a lost edge: after sampleTimeout, not after the next sample");
    every250ms(8);
    check(b.adc.link() == Kvasir::Link::answering && b.onlyTheInput(), "samples again");
    sar.powerLoss();
    every250ms(8);
    check(b.adc.restarts() == 2 && sar.rangeSel == 4, "a lost range: started over");
    auto const n = b.got.size();
    every250ms(4);
    check(b.got.size() == n + 4 && b.onlyTheInput(), "samples again, with the right value");
}

void ads8675LostEdge() {
    testCase("ADS8675: after a lost RVS edge the part is started over and samples come again");
    freshSar();
    SarBench b{};
    b.run(1s);
    b.sampleFor(20ms);
    auto const before = b.got.size();
    auto const resets = Pins::rises[Spi::Rst::id];
    Log::reset();
    b.sample(false);   // CS stays high, so no later sample makes an edge
    b.sampleFor(300ms);
    checkEq(b.got.size(), before, "the samples stopped");
    check(b.adc.link() != Kvasir::Link::answering, "and link() says so");
    check(Log::warnings == 1, "logged once");
    check(b.adc.errors() >= 1, "counted");
    b.sampleFor(700ms);
    checkEq(Pins::rises[Spi::Rst::id], resets + 1, "one reset");
    checkEq(b.adc.restarts(), 1U, "one gap in the stream, reported");
    checkEq(b.adc.wrongRange(), 0U, "not for the range");
    check(b.adc.link() == Kvasir::Link::answering, "answering again");
    check(b.got.size() > before + 100 && b.onlyTheInput(), "samples again, with the right value");
}

void ads8675SupplyDip() {
    testCase("ADS8675: a part that lost its range hands out no wrong value and is started over");
    freshSar();
    SarBench b{};
    b.run(1s);
    b.sampleFor(20ms);
    auto const before = b.got.size();
    sar.powerLoss();   // RANGE_SEL 0: every value would be too small by 4.8
    b.sampleFor(200ms);
    checkEq(b.got.size(), before, "no value in the wrong range");
    check(b.adc.errors() >= 1, "counted");
    b.sampleFor(800ms);
    check(b.adc.wrongRange() >= 1 && b.adc.restarts() == 1, "both reported");
    checkEq(sar.rangeSel, 0x0004U, "the range written again");
    check(b.got.size() > before + 100 && b.onlyTheInput(), "samples again, with the right value");

    testCase("ADS8675: the same at 10 kHz, some hundred bad frames until the time is up");
    sar.powerLoss();
    for(auto const until = FakeClock::now() + 1s; FakeClock::now() < until;) {
        b.sample();
        b.run(100us);
    }
    check(b.adc.restarts() == 2 && b.adc.link() == Kvasir::Link::answering, "started over once");
    check(b.onlyTheInput(), "and no value in the wrong range");

    testCase("ADS8675: one disturbed range field costs one sample and no reset");
    auto const resets = Pins::rises[Spi::Rst::id];
    auto const n      = b.got.size();
    auto const errors = b.adc.errors();
    sar.flipMiso      = 1U << 16U;   // the third of the range's four bits, D[17:14]
    b.sampleFor(10ms);
    b.sampleFor(500ms);
    checkEq(b.got.size(), n + 509U, "one sample of 510 dropped");
    checkEq(b.adc.errors(), errors + 1U, "and counted");
    checkEq(b.adc.restarts(), 2U, "no gap but those");
    checkEq(Pins::rises[Spi::Rst::id], resets, "no reset");
}

void ads8675Unhurried() {
    testCase("ADS8675: nobody asking for samples, or a loop that stalls, is no fault");
    freshSar();
    SarBench b{};
    b.run(1s);
    auto const resets = Pins::rises[Spi::Rst::id];
    b.run(5s);
    checkEq(Pins::rises[Spi::Rst::id], resets, "5 s with no sample asked for");
    check(b.adc.link() == Kvasir::Link::answering, "still answering");
    for(int i = 0; i < 20; ++i) {
        FakeClock::advance(1s);   // the loop is away, nobody asks
        b.sample(false);          // CS high ...
        b.run(100us);             // ... the loop sees a sample that is still to come
        b.adc.pinInterrupt();     // it comes
        Bus::tick();
        FakeClock::advance(1s);   // while the loop is away
        b.adc.sampleCallback();   // and the next one has just started
        b.run(100us);
        b.adc.pinInterrupt();
        b.run(1ms);
    }
    checkEq(b.got.size(), 40U, "every sample came");
    checkEq(Pins::rises[Spi::Rst::id], resets, "no reset");
    b.sample(false);
    b.run(100us);   // the loop sees this one ...
    sar.flipMiso = 1U << 16U;
    b.adc.pinInterrupt();   // ... it is disturbed ...
    Bus::tick();
    FakeClock::advance(1s);   // ... while the loop is away again
    b.adc.sampleCallback();
    b.run(100us);
    b.adc.pinInterrupt();
    b.run(1ms);
    checkEq(b.got.size(), 41U, "one disturbed meanwhile: only that one is lost");
    checkEq(Pins::rises[Spi::Rst::id], resets, "no reset");

    testCase("ADS8675: a frame the master holds on to is waited for, then the part starts over");
    b.sample(false);
    b.run(Ads8675::sampleTimeout - 500us);
    Bus::stall = true;
    b.adc
      .pinInterrupt();   // the edge after all, and a frame that does not end before the time is up
    b.run(1ms);
    check(b.adc.inFlight() && b.adc.restarts() == 1, "the time is up with the frame on the wire");
    b.run(10ms);
    Bus::stall = false;
    b.run(1s);
    check(!b.resetUnderFrame, "never reset under the frame");
    b.sampleFor(20ms);
    check(b.adc.link() == Kvasir::Link::answering && b.got.size() >= 59, "samples again");

    testCase("ADS8675: a sample asked for the moment the part is up again gets its time");
    b.sample(false);
    b.run(Ads8675::sampleTimeout + 1ms);
    checkEq(b.adc.restarts(), 2U, "started over once more");
    auto const n = b.got.size();
    check(Spi::Harness::runUntil<Bus>(b.adc, [&] { return b.adc.ready(); }, 2s), "up again");
    b.sample(false);   // before the loop has looked at a running part
    b.run(1ms);
    b.adc.pinInterrupt();
    b.run(1ms);
    checkEq(b.got.size(), n + 1U, "it comes");
    checkEq(b.adc.restarts(), 2U, "no restart for it");
}

}   // namespace

int main() {
    norFlash();
    ads131m0x();
    ads131m0xQuiet();
    ads8675();
    ads8675NoRvs();
    ads8675SlowRvs();
    ads8675HalfConfigured();
    ads8675NoEdges();
    ads8675Slow();
    ads8675LostEdge();
    ads8675SupplyDip();
    ads8675Unhurried();
    return finish();
}

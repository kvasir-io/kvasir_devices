// The CYW43's PIO bus on its wire: the driver's transport (Cyw43PioSpi.hpp) and the programs it loads
// (Cyw43PioSpiProgram.hpp), under the driver's register access (Cyw43Ll.hpp), run cycle by cycle on a simulated PIO
// block (chip_rp_common tests/PioSim.hpp, pio_shims/) against a CYW43439 that sees only its pins (Cyw43GspiWire.hpp,
// from the chip's datasheet). Nothing of the driver is replaced but the state machine's registers.
//
// At each clock the programs' pinned variants are made for - 150 MHz / 4, 250 MHz / 6 and the RP2040's 125 MHz / 4 -:
//   - every transaction the driver makes comes out right: the test pattern in the chip's 16-bit word mode, the switch
//     to 32-bit words, registers, backplane reads behind their response delay, a 64-byte block, frames of 2048 bytes
//     both ways, back to back in every order;
//   - the wire obeys the datasheet's numbers (GspiWire::Limits), one bit takes exactly 2 * Half cycles while nothing
//     stalls, the clock's high half never stretches;
//   - the line changes hands without both ends driving it: at the turnaround, at chip select, with the interrupt on it;
//     the interrupt neither spoils a transaction nor is missed after it, and none is seen that the chip did not raise;
//   - whoever feeds and drains the FIFOs may stay away at any word: only the clock's low half stretches. The program
//     that pushed with its sample (autopush) fails the same check, by the last bit of the word in the shift register:
//     the defect this program replaced, kept here so that the check is known to see it;
//   - a processor away for longer than the time a phase may stand still loses no transaction; a machine that does stand
//     still has its phase given up, which leaves the line to the chip and nothing to the next one;
//   - the round trips the sample point reads right are the ones its place in the bit gives, for either edge the chip
//     may put its bits out on, and the transport's own figure is among them.
#include "Cyw43GspiWire.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43PioSpi.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <random>
#include <span>
#include <string>
#include <tuple>
#include <vector>

namespace {

namespace C = Kvasir::CYW43;
using GspiWire::Bytes;
using GspiWire::Chip;
using GspiWire::Picoseconds;
using PioShim::host;

int failures = 0;

void check(bool               ok,
           std::string const& what) {
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// ---- the board: pins, clock, the processor's pace ----------------------------------------------------------------
struct DataPin {
    static constexpr unsigned gpio = 24;
};

struct ClockPin {
    static constexpr unsigned gpio = 29;
};

struct SelectPin {};

struct Board {
    Chip          chip{};
    Picoseconds   cycle{};
    std::uint64_t now{};   // cycles since the start
    bool          selected{};
    bool          line{};   // the data line, as the PIO's input register took it in the last cycle

    // The processor: `pace` cycles from one access to the next, and away for `awayCycles` before the access that takes
    // its (`awayAfter` + 1)-th word to or from a FIFO, or for a time the seeded generator picks (`restless`).
    // `awayBeyond` goes on top of `awayCycles` for the transport's clock only: a machine that waits for the processor
    // does nothing in it.
    unsigned     pace{4};
    std::int64_t awayAfter{-1};
    unsigned     awayCycles{};
    Picoseconds  awayBeyond{};
    Picoseconds  skipped{};   // what the transport's clock is ahead of the cycles
    // Away for `awayBeyond` before the reading of the transport's clock that comes after `awayAtLook` others: between
    // its look at a FIFO and the time.
    std::int64_t awayAtLook{-1};
    // The machine stands still from the access on that takes its (`haltAfter` + 1)-th word, until somebody forces an
    // instruction on it. Each look at the transport's clock is then `haltedLook` later than the last.
    std::int64_t                 haltAfter{-1};
    bool                         halted{};
    static constexpr Picoseconds haltedLook{std::chrono::milliseconds{3}};
    std::int64_t                 awayAgain{-1};   // and again after so many words more
    bool                         restless{};
    std::mt19937                 random{1};
    // The cycle from which on the chip's interrupt is `interruptTo`.
    std::uint64_t interruptAt{~std::uint64_t{0}};
    bool          interruptTo{};

    [[nodiscard]] Picoseconds time() const { return cycle * static_cast<std::int64_t>(now); }

    std::uint32_t pads(PioSim::Block const& block) {
        auto const at = [](std::uint32_t word, unsigned bit) { return ((word >> bit) & 1U) != 0; };
        line          = chip.cycle(time(),
                                   cycle,
                                   {.clock      = at(block.levels, ClockPin::gpio),
                                    .data       = at(block.levels, DataPin::gpio),
                                    .drivesData = at(block.dirs, DataPin::gpio),
                                    .selected   = selected});
        if(
          halted) {   // a delay that does not end: nothing else in the block holds an enabled machine
            auto& machine = host.sm();
            if(machine.delayLeft == 0) {
                halted = false;
            } else {
                machine.delayLeft = 2;
            }
        }
        // until the instruction forced on it has let go of the line
        chip.hostStandsStill
          = halted || (chip.hostStandsStill && ((block.dirs >> DataPin::gpio) & 1U) != 0);
        auto const& m    = block.machines[PioShim::Host::machine];
        auto const  word = block.memory[m.pc];
        // `in pins` runs in this cycle
        if(m.enabled && m.delayLeft == 0 && (word >> 13U) == 2 && ((word >> 5U) & 7U) == 0) {
            chip.sampled();
        }
        ++now;
        if(now >= interruptAt) {
            chip.interrupt = interruptTo;
            interruptAt    = ~std::uint64_t{0};
        }
        return line ? 1U << DataPin::gpio : 0U;
    }

    unsigned accessCycles(bool fifo) {
        if(fifo && haltAfter >= 0) {
            --haltAfter;
            if(haltAfter < 0) {
                halted              = true;
                host.sm().delayLeft = 2;
            }
        }
        if(fifo && awayAfter >= 0) {
            --awayAfter;
            if(awayAfter < 0) {
                skipped += awayBeyond;
                awayAfter = awayAgain;
                return pace + awayCycles;
            }
        }
        if(restless && random() % 16 == 0) { return pace + static_cast<unsigned>(random() % 400); }
        return pace;
    }
};

Board board;

struct Clock {
    using duration   = std::chrono::nanoseconds;
    using time_point = std::chrono::time_point<Clock, duration>;

    static time_point now() {
        host.access();
        if(board.halted) { board.skipped += Board::haltedLook; }
        if(board.awayAtLook >= 0) {
            --board.awayAtLook;
            if(board.awayAtLook < 0) {
                board.skipped += board.awayBeyond;
                host.run(board.awayCycles);
            }
        }
        return time_point{std::chrono::duration_cast<duration>(board.time() + board.skipped)};
    }

    template<typename Duration,
             int Count>
    static void delay() {
        auto const until = board.time() + Duration{Count};
        while(board.time() < until) { host.step(); }
    }
};

template<typename Pin>
struct Level {
    bool high;
};

template<typename Pin>
struct Read {};

[[nodiscard]] constexpr Level<SelectPin> set(SelectPin) { return {true}; }

[[nodiscard]] constexpr Level<SelectPin> clear(SelectPin) { return {false}; }

[[nodiscard]] constexpr Read<DataPin> read(DataPin) { return {}; }

void apply(Level<SelectPin> action) {
    host.access();
    board.selected = !action.high;
}

std::tuple<bool> apply(Read<DataPin>) {
    host.access();
    return {board.line};
}

// ---- the configurations ------------------------------------------------------------------------------------------
template<int ClockSpeed, int BaudRate>
struct BusConfig {
    static constexpr auto clockSpeed      = ClockSpeed;
    static constexpr auto baudRate        = BaudRate;
    static constexpr auto dataPinLocation = DataPin{};
    static constexpr auto sclkPinLocation = ClockPin{};
    static constexpr auto pioInstance     = 0;
    static constexpr auto smInstance      = 0;
};

using At150 = BusConfig<150'000'000, 37'500'000>;
using At250 = BusConfig<250'000'000, 41'666'667>;
using At125 = BusConfig<125'000'000, 31'250'000>;

// The program before the push was an instruction of its own: `in` with autopush, on the instruction that drives the
// falling edge. A word of padding keeps the loader where the transport looks for it.
template<unsigned Half>
inline constexpr auto autopushProgram = Kvasir::Pio::assemble([](Kvasir::Pio::Asm& a) {
    using namespace Kvasir::Pio;
    a.sideSet(1);
    a.outConfig(1, false, true, 32);
    a.inConfig(32, false, true, 32);
    a.label("tx");
    a.out(Out::pins, 1).side(0).delay(Half - 1);
    a.jmp(Cond::xDec, "tx").side(1).delay(Half - 1);
    a.label("lp1End");
    a.set(Set::pindirs, 0).side(0).delay(Half - 1);
    a.nop().side(1).delay(Half - 1);
    a.label("rx");
    a.in(In::pins, 1).side(0).delay(Half - 1);
    a.jmp(Cond::yDec, "rx").side(1).delay(Half - 1);
    a.jmp("tx").side(0);
    a.nop().side(0);
    a.label("loader");
    a.out(Out::x, 32).side(0);
    a.out(Out::y, 32).side(0);
    a.jmp("tx").side(0);
});

template<unsigned Half>
struct AutopushProgram : Kvasir::Pio::Program<autopushProgram<Half>> {};

template<typename Base>
struct WithAutopush : Base {};

// The program that samples at the next falling edge, at a clock where the transport picks the other one.
template<typename Base>
struct WithFastPhase : Base {};

using At100 = BusConfig<100'000'000, 25'000'000>;

}   // namespace

namespace Kvasir { namespace CYW43 { namespace Detail {
    template<typename Base>
    struct PioSpiTiming<WithAutopush<Base>> : PioSpiTiming<Base> {
        static constexpr bool highSpeedSampling = true;   // it samples where the fast program does
        using Program                           = AutopushProgram<PioSpiTiming<Base>::programHalf>;
    };

    template<typename Base>
    struct PioSpiTiming<WithFastPhase<Base>> : PioSpiTiming<Base> {
        static constexpr bool highSpeedSampling = true;
        using Program = Cyw43GapProgramFast<PioSpiTiming<Base>::programHalf>;
    };
}}}   // namespace Kvasir::CYW43::Detail

namespace {

template<typename Config>
struct Bus {
    using Spi    = C::PioSpi<Clock, Config>;
    using Timing = typename Spi::Timing;
    using Ll     = C::Ll<Clock, Spi, SelectPin, DataPin>;

    static constexpr unsigned half = Timing::half;

    Ll ll{};

    Bus() {
        board             = {};
        board.cycle       = Picoseconds{1'000'000'000'000 / Config::clockSpeed};
        host.pads         = [](PioSim::Block const& block) { return board.pads(block); };
        host.accessCycles = [](bool fifo) { return board.accessCycles(fifo); };
        Spi::Sm::startup();
        host.run(20);
    }

    /// The first steps of the driver's bring-up (Cyw43Raw.hpp, testPattern and busCfg): true when the pattern came.
    bool bringUp() {
        bool const answered = ll.readTestRegSwap() == C::testPattern;
        Spi::releaseData();
        ll.writeRegSwap(C::GspiReg::busControl,
                        C::busWordLength32 | C::busEndianBig | C::busHighSpeed | C::busIntPolHigh
                          | C::busWakeUp | (0x4U << 8) | (0x2U << 16));
        ll.template writeReg<std::uint8_t>(C::Func::bus,
                                           C::GspiReg::respDelayF1,
                                           C::backplaneReadPad);
        return answered;
    }

    [[nodiscard]] std::string name() const {
        return std::to_string(Config::clockSpeed / 1'000'000) + " MHz / "
             + std::to_string(2 * half);
    }

    void checkWire(std::string const& what) {
        std::string found;
        for(auto const& f : board.chip.findings) { found += "\n      broken: " + f; }
        check(found.empty() && board.chip.unknownSamples == 0 && !host.txOverflow
                && !host.rxUnderflow,
              name() + ": " + what + found);
        if(board.chip.unknownSamples != 0) {
            std::printf("      %llu samples while the line changed\n",
                        static_cast<unsigned long long>(board.chip.unknownSamples));
        }
    }
};

Bytes pattern(std::size_t   size,
              std::uint32_t seed) {
    std::mt19937 random{seed};
    Bytes        out(size);
    std::ranges::generate(out, [&] { return static_cast<std::uint8_t>(random()); });
    return out;
}

/// One transaction of kind `kind` made by the driver's calls and compared with what the chip holds: 0 a register read,
/// 1 a register written, 2 a backplane block written, 3 a backplane block read, 4 a frame sent, 5 a frame received.
template<typename Config>
bool transact(Bus<Config>&  bus,
              unsigned      kind,
              std::size_t   size,
              std::uint32_t seed) {
    auto&       ll     = bus.ll;
    auto&       chip   = board.chip;
    auto const  data   = pattern(size, seed);
    auto const  word   = std::uint32_t{seed} * 0x9E37'79B9U;
    std::size_t before = chip.transactions.size();
    switch(kind) {
    case 0:
        return ll.template readReg<std::uint32_t>(C::Func::bus, C::GspiReg::test) == C::testPattern;
    case 1:
        return ll.template writeReg<std::uint32_t>(C::Func::bus, std::uint32_t{0x18}, word)
            && ll.template readReg<std::uint32_t>(C::Func::bus, std::uint32_t{0x18}) == word;
    case 2:
        {
            auto const n = std::min<std::size_t>(size, C::backplaneMaxBlock);
            std::copy_n(data.begin(), n, ll.payload());
            return ll.writeBytes(C::Func::backplane, 0x8000, n)
                && std::equal(data.begin(),
                              data.begin() + static_cast<std::ptrdiff_t>(n),
                              chip.f1.begin() + 0x8000);
        }
    case 3:
        {
            auto const n = std::min<std::size_t>(size, C::backplaneMaxBlock);
            std::copy_n(data.begin(), n, chip.f1.begin() + 0x8000);
            auto const got = ll.readBytes(C::Func::backplane, 0x8000, n);
            return std::equal(got.begin(), got.end(), data.begin()) && got.size() == n;
        }
    case 4:
        {
            chip.f0[8] = static_cast<std::uint8_t>(C::statusF2RxReady);
            std::ranges::copy(data, ll.payload());
            return ll.writeBytes(C::Func::wlan, 0, size) && chip.transactions.size() > before
                && chip.transactions.back().written == data;
        }
    default:
        {
            chip.toHost.push_back(data);
            auto const got = ll.readBytes(C::Func::wlan, 0, size);
            return got.size() == size && std::ranges::equal(got, data);
        }
    }
}

constexpr std::array<char const*, 6> kinds{"register read",
                                           "register write and read back",
                                           "backplane block written",
                                           "backplane block read",
                                           "frame sent",
                                           "frame received"};

// ---- every transaction, back to back, at the clock's own rate ----------------------------------------------------
template<typename Config>
void testTransactions() {
    Bus<Config> bus;
    bool const  answered = bus.bringUp();
    check(answered, bus.name() + ": the test pattern in the chip's 16-bit mode");
    if(!answered) { return; }
    for(unsigned kind = 0; kind < kinds.size(); ++kind) {
        bool right = true;
        for(std::size_t const size : {1U, 2U, 4U, 5U, 63U, 64U, 1514U, 2048U}) {
            right = transact(bus, kind, size, static_cast<std::uint32_t>(size + kind)) && right;
        }
        check(right, bus.name() + ": " + kinds[kind]);
        if(!right) { return; }
    }
    bool right = true;
    for(unsigned first = 0; first < kinds.size(); ++first) {
        for(unsigned second = 0; second < kinds.size(); ++second) {
            right = transact(bus, first, 60, first * 8 + second) && right;
            right = transact(bus, second, 60, first * 8 + second + 100) && right;
        }
    }
    check(right, bus.name() + ": every kind of transaction straight after every other");
    check(board.chip.shortestPeriod == board.cycle * (2 * Bus<Config>::half)
            && board.chip.longestHigh == board.cycle * Bus<Config>::half,
          bus.name() + ": one bit in 2 * Half cycles, half of them high");
    // the fast program reads one clock behind the bit it samples: a read has one rising edge more than bits
    auto const&         t     = board.chip.transactions.back();
    std::uint64_t const extra = Bus<Config>::Timing::highSpeedSampling ? 1 : 0;
    check((t.command >> 31U) == 0 && t.risingEdges == 32 + 8 * 60 + extra,
          bus.name() + ": a read's clocks: command and data, and the turnaround's one");
    bus.checkWire("the wire by the datasheet");
}

// ---- whoever serves the FIFOs stays away -------------------------------------------------------------------------
/// A frame each way with the processor away at every word; the words that came back wrong, over all of it.
template<typename Config>
std::size_t awayAtEveryWord(Bus<Config>& bus,
                            bool         read,
                            bool&        onlyLastBits) {
    // the counts, the command and a send's look at the status register pass the FIFOs as well
    constexpr std::size_t size  = 128;
    std::size_t           wrong = 0;
    onlyLastBits                = true;
    for(int word = 0; word < static_cast<int>(size / 4 + 8); ++word) {
        for(unsigned const away : {0U, 1U, 2U, 3U, 5U, 7U, 11U}) {
            // long enough for the FIFO's four words and the one in the shift register, and then every phase of a bit
            auto const data  = pattern(size, static_cast<std::uint32_t>(word) * 16 + away);
            board.chip.f0[8] = static_cast<std::uint8_t>(C::statusF2RxReady);
            if(read) { board.chip.toHost.push_back(data); }
            board.awayAfter  = word;
            board.awayCycles = 6 * 32 * 2 * Bus<Config>::half + away;
            Bytes got;
            if(read) {
                auto const in = bus.ll.readBytes(C::Func::wlan, 0, size);
                got.assign(in.begin(), in.end());
            } else {
                std::ranges::copy(data, bus.ll.payload());
                bus.ll.writeBytes(C::Func::wlan, 0, size);
                got = board.chip.transactions.back().written;
            }
            for(std::size_t i = 0; i < size; ++i) {
                if(got.size() != size) {
                    ++wrong;
                    onlyLastBits = false;
                } else if(got[i] != data[i]) {
                    ++wrong;
                    // the last bit of a word: its fourth byte's lowest
                    if(i % 4 != 3 || (got[i] ^ data[i]) != 1) { onlyLastBits = false; }
                }
            }
        }
    }
    return wrong;
}

template<typename Config>
void testAway() {
    Bus<Config> bus;
    bus.bringUp();
    bool onlyLastBits = false;
    check(awayAtEveryWord(bus, true, onlyLastBits) == 0,
          bus.name() + ": a frame received with its reader away at every word");
    check(awayAtEveryWord(bus, false, onlyLastBits) == 0,
          bus.name() + ": a frame sent with its writer away at every word");
    check(board.chip.longestHigh == board.cycle * Bus<Config>::half,
          bus.name() + ": a stall stretches the clock's low half only");
    board.restless = true;
    bool right     = true;
    for(std::uint32_t i = 0; i < 200; ++i) {
        right = transact(bus, i % 6, 1 + (i * 37) % 600, i) && right;
    }
    check(right, bus.name() + ": 200 transactions with a processor away at random");
    bus.checkWire("the wire by the datasheet, stalls and all");
}

/// The processor away for longer than a phase may stand still (20 ms), at every word of a frame each way and at every
/// look at the clock: the bus waited for it, or went on without it, and nothing is lost.
template<typename Config>
void testAwayForLong() {
    constexpr std::size_t size = 64;
    Bus<Config>           bus;
    bus.bringUp();
    unsigned lost  = 0;
    unsigned wrong = 0;
    for(auto const beyond : {std::chrono::milliseconds{21}, std::chrono::milliseconds{200}}) {
        for(int at = 0; at < 2 * static_cast<int>(size / 4 + 8); ++at) {
            for(bool const read : {true, false}) {
                auto const data  = pattern(size, static_cast<std::uint32_t>(at));
                board.chip.f0[8] = static_cast<std::uint8_t>(C::statusF2RxReady);
                board.awayCycles = 8 * 32 * 2 * Bus<Config>::half;
                board.awayBeyond = beyond;
                board.pace       = 2 + static_cast<unsigned>(at) % 9;
                (at % 2 == 0 ? board.awayAfter : board.awayAtLook) = at / 2;
                Bytes got;
                bool  done = false;
                if(read) {
                    board.chip.toHost.push_back(data);
                    auto const in = bus.ll.readBytes(C::Func::wlan, 0, size);
                    done          = !in.empty();
                    got.assign(in.begin(), in.end());
                } else {
                    std::ranges::copy(data, bus.ll.payload());
                    done = bus.ll.writeBytes(C::Func::wlan, 0, size);
                    got  = board.chip.transactions.back().written;
                }
                board.awayAfter  = -1;
                board.awayAtLook = -1;
                board.chip.toHost.clear();
                if(!done) { ++lost; }
                if(done && got != data) { ++wrong; }
            }
        }
    }
    // again and again in one frame: progress between two absences is progress, whichever way the words go
    for(bool const read : {true, false}) {
        auto const data  = pattern(size, 99);
        board.chip.f0[8] = static_cast<std::uint8_t>(C::statusF2RxReady);
        board.awayBeyond = std::chrono::milliseconds{21};
        board.awayCycles
          = 0;   // nothing gathers meanwhile, so that the driver looks at the clock after each
        board.awayAfter = 1;
        board.awayAgain = 1;
        Bytes got;
        if(read) {
            board.chip.toHost.push_back(data);
            auto const in = bus.ll.readBytes(C::Func::wlan, 0, size);
            got.assign(in.begin(), in.end());
        } else {
            std::ranges::copy(data, bus.ll.payload());
            if(!bus.ll.writeBytes(C::Func::wlan, 0, size)) { ++lost; }
            got = board.chip.transactions.back().written;
        }
        board.awayAgain = -1;
        board.awayAfter = -1;
        board.chip.toHost.clear();
        if(got != data) { ++wrong; }
    }
    check(lost == 0 && wrong == 0,
          bus.name() + ": a processor away for 21 and 200 ms, " + std::to_string(lost)
            + " transactions given up and " + std::to_string(wrong) + " wrong");
    bus.checkWire("the wire by the datasheet, long absences and all");
}

/// A machine that stands still, at every word of a frame each way: the frame is given up, the bus is the chip's again
/// at once and the next transaction is right.
template<typename Config>
void testGivenUp() {
    UcLogShim::allow("pio tx stuck");
    UcLogShim::allow("pio tx no stall");
    UcLogShim::allow("pio txrx timeout");
    constexpr std::size_t size = 64;
    Bus<Config>           bus;
    bus.bringUp();
    board.chip.mayBeCutShort   = true;
    unsigned        readsLost  = 0;
    unsigned        writesLost = 0;
    bool            seen       = true;
    bool            right      = true;
    Clock::duration longest{};
    for(int word = 0; word < static_cast<int>(size / 4 + 8); ++word) {
        for(bool const read : {true, false}) {
            // Not at the word that ends a read - of the frame, or of the status word ahead of a write -: the phase is over
            // with it, whatever becomes of the machine.
            constexpr int first = 3;   // the two counts and the command come before it
            if(word == (read ? first + static_cast<int>(size / 4) - 1 : first)) { continue; }
            auto const data  = pattern(size, static_cast<std::uint32_t>(word));
            board.chip.f0[8] = static_cast<std::uint8_t>(C::statusF2RxReady);
            board.haltAfter  = word;
            board.pace = 2 + static_cast<unsigned>(word) % 9;   // given up in every phase of a bit
            auto const began = Clock::now();
            if(read) {
                board.chip.toHost.push_back(data);
                if(bus.ll.readBytes(C::Func::wlan, 0, size).empty()) { ++readsLost; }
            } else {
                std::ranges::copy(data, bus.ll.payload());
                if(!bus.ll.writeBytes(C::Func::wlan, 0, size)) { ++writesLost; }
            }
            longest         = std::max(longest, Clock::now() - began);
            board.haltAfter = -1;
            board.chip.toHost.clear();
            for(bool const raised : {true, false}) {
                board.chip.interrupt = raised;
                host.run(20);
                seen = bus.ll.irqAsserted() == raised && seen;
            }
            right = transact(bus, static_cast<unsigned>(word) % 6, size, 7) && right;
        }
    }
    check(readsLost != 0 && writesLost != 0,
          bus.name() + ": a machine that stands still, " + std::to_string(readsLost) + " reads and "
            + std::to_string(writesLost) + " writes given up");
    // twice the time: the words moved before it stood still are progress once
    check(longest < std::chrono::milliseconds{50}, bus.name() + ": within 50 ms");
    check(seen, bus.name() + ": the interrupt seen straight after a transaction given up");
    check(right, bus.name() + ": the next transaction right after one given up");
    bus.checkWire("the wire by the datasheet, transactions given up and all");
}

template<typename Config>
void testAutopushIsSeen() {
    Bus<WithAutopush<Config>> bus;
    check(bus.bringUp() && transact(bus, 5, 2048, 1),
          bus.name() + ", sample and push in one: right while nothing stalls");
    bool       onlyLastBits = false;
    auto const wrong        = awayAtEveryWord(bus, true, onlyLastBits);
    check(wrong != 0 && onlyLastBits,
          bus.name() + ", sample and push in one: a late reader costs a word its last bit ("
            + std::to_string(wrong) + " bytes wrong)");
}

// ---- the processor's pace ----------------------------------------------------------------------------------------
template<typename Config>
void testPace() {
    unsigned    slowest = 0;
    unsigned    fastest = 0;
    Bus<Config> bus;
    for(unsigned pace = 1; pace <= 64; ++pace) {
        Bus<Config> paced;
        board.pace = pace;
        bool right = paced.bringUp();
        for(unsigned i = 0; i < 24; ++i) {
            right = transact(paced, (i * 5) % 6, 4 + i * 4, i) && right;
        }
        if(right && board.chip.findings.empty()) {
            if(fastest == 0) { fastest = pace; }
            slowest = pace;
        } else if(fastest != 0) {
            check(false, paced.name() + ": pace " + std::to_string(pace));
        }
    }
    std::printf("  %s: right with %u .. %u cycles between two register accesses\n",
                bus.name().c_str(),
                fastest,
                slowest);
    // the transport stops the machine once it has the last word, and the next phase starts it again before it sends it
    // to its loader: stopped ahead of the `jmp` behind the last push, Half - 1 cycles after the word, it would clock
    // the chip once more at the start of the next command
    check(fastest == 1 && slowest == 64,
          bus.name() + ": the pace of the processor does not matter");
}

// ---- the interrupt on the data line ------------------------------------------------------------------------------
template<typename Config>
void testInterrupt() {
    Bus<Config> bus;
    // the strap: DATA driven low from the Startup on, until the chip has answered
    check(((host.block.dirs >> DataPin::gpio) & 1U) != 0 && !board.line,
          bus.name() + ": the data line driven low before the first transaction");
    bus.bringUp();
    bool quiet = true;
    bool seen  = true;
    bool right = true;
    for(unsigned kind = 0; kind < kinds.size(); ++kind) {
        auto const before = board.now;
        right             = transact(bus, kind, 32, kind) && right;
        auto const length = board.now - before;
        quiet             = !bus.ll.irqAsserted() && quiet;
        // raised, and taken back, at every eleventh cycle from before the transaction to after its chip select
        for(std::uint64_t at = 0; at < length + 22; at += 11) {
            for(bool const raised : {true, false}) {
                board.chip.interrupt = !raised;
                board.interruptAt    = board.now + at;
                board.interruptTo    = raised;
                right = transact(bus, kind, 32, static_cast<std::uint32_t>(at)) && right;
                while(board.interruptAt != ~std::uint64_t{0}) { host.step(); }
                host.run(20);
                seen = bus.ll.irqAsserted() == raised && seen;
            }
        }
    }
    check(quiet, bus.name() + ": no interrupt seen after a transaction when the chip raised none");
    check(right, bus.name() + ": transactions with the interrupt changing at any moment");
    check(seen, bus.name() + ": the interrupt seen after them as the chip has it");
    bus.checkWire("the wire with the interrupt on it");
}

// ---- the round trip ----------------------------------------------------------------------------------------------
using std::chrono::nanoseconds;

/// Round trips in whole nanoseconds, both ends in it; none when the last is before the first.
struct Window {
    nanoseconds first{0};
    nanoseconds last{-1};

    bool operator==(Window const&) const = default;
};

/// The round trips at which a read comes back right.
template<typename Config>
Window readable(bool highSpeed) {
    Window window{};
    for(nanoseconds roundTrip{1}; roundTrip <= nanoseconds{70}; ++roundTrip) {
        Bus<Config> bus;
        board.chip.roundTrip = roundTrip;
        if(!highSpeed) { board.chip.f0[0] &= static_cast<std::uint8_t>(~C::busHighSpeed); }
        if(bus.ll.readTestRegSwap() == C::testPattern && board.chip.unknownSamples == 0) {
            if(window.last < window.first) { window.first = roundTrip; }
            window.last = roundTrip;
        }
    }
    return window;
}

/// The first and the last whole nanosecond at which the sample point, `sampleAt` half bits after the edge that takes
/// the command's last bit, lies inside the first response bit with the chip's margin on both sides: the bit shows a
/// round trip after that edge (or after the falling edge behind it) and for one clock period.
template<typename Config>
Window expected(bool highSpeed) {
    auto const half     = board.cycle * std::int64_t{Bus<Config>::half};
    int const  sampleAt = Bus<Config>::Timing::highSpeedSampling ? 3 : 2;
    int const  launch   = highSpeed ? 0 : 1;
    auto const latest   = half * (sampleAt - launch) - board.chip.margin;
    auto const earliest = half * (sampleAt - launch - 2) + board.chip.margin;
    return {std::max(std::chrono::ceil<nanoseconds>(earliest), nanoseconds{1}),
            std::chrono::floor<nanoseconds>(latest)};
}

template<typename Config>
void testRoundTrip(bool atOwnFigure) {
    Bus<Config> bus;
    auto const  own = Bus<Config>::Timing::chipClockToOut;
    for(bool const highSpeed : {true, false}) {
        auto const        window = readable<Config>(highSpeed);
        std::string const what
          = bus.name() + (Bus<Config>::Timing::highSpeedSampling ? ", fast phase" : ", slow phase")
          + ", bits on the " + (highSpeed ? "rising" : "falling") + " edge: ";
        check(window == expected<Config>(highSpeed),
              what + "round trips of " + std::to_string(window.first.count()) + " .. "
                + std::to_string(window.last.count()) + " ns are read right");
        if(atOwnFigure) {
            check(window.first <= own && own <= window.last,
                  what + "the transport's "
                    + std::to_string(std::chrono::floor<nanoseconds>(own).count())
                    + " ns are among them");
        }
    }
}

}   // namespace

int main() {
    testTransactions<At150>();
    testTransactions<At250>();
    testTransactions<At125>();
    if(failures != 0) { return 1; }   // the rest would only wait out one deadline after the other
    testAway<At150>();
    testAway<At250>();
    testAway<At125>();
    testAwayForLong<At150>();
    testAwayForLong<At250>();
    testAwayForLong<At125>();
    testGivenUp<At150>();
    testGivenUp<At250>();
    testGivenUp<At125>();
    testAutopushIsSeen<At150>();
    testAutopushIsSeen<At250>();
    testAutopushIsSeen<At125>();
    testPace<At150>();
    testPace<At250>();
    testPace<At125>();
    testInterrupt<At150>();
    testInterrupt<At250>();
    testInterrupt<At125>();
    testRoundTrip<At150>(true);
    testRoundTrip<At250>(true);
    testRoundTrip<At125>(true);
    testRoundTrip<At100>(true);
    testRoundTrip<WithFastPhase<At100>>(false);
    std::printf(failures == 0 ? "all passed\n" : "%d FAILED\n", failures);
    return failures == 0 ? 0 : 1;
}

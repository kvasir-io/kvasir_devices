// Kvasir::Swd::Dap (src/kvasir/Swd/Dap.hpp) against the simulated target (SimTarget.hpp): the attach in every state a
// port can be met in, single accesses and runs, and each answer that is not OK - a busy target, a failed access, data
// damaged on the line, a write a buffering port threw away, a port that stopped answering, a Phy that lost its samples.
#include "SimTarget.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <kd/Check.hpp>
#include <kvasir/Swd/Dap.hpp>
#include <vector>

namespace {

using Kvasir::Swd::Ack;
using Kvasir::Swd::Answer;
using Kvasir::Swd::Dap;
using Kvasir::Swd::Error;
using Kvasir::Swd::Transfer;
using Kvasir::Test::check;
using Kvasir::Test::checkEq;
using Kvasir::Test::testCase;
namespace Dp  = Kvasir::Swd::Dp;
namespace Reg = Kvasir::Swd::MemApRegister;

constexpr std::uint32_t apBase      = 0x0000'2000;
constexpr std::uint32_t ramBase     = 0x2000'0000;
constexpr std::uint32_t wordInc     = 0xA300'0040U | Reg::Csw::sizeWord | Reg::Csw::addrIncSingle;
constexpr std::uint32_t wordInPlace = 0xA300'0040U | Reg::Csw::sizeWord;

// A target with one memory access port in front of 4 KiB of memory, attached.
struct Bench {
    SwdSim::Ram                           ram{ramBase, 0x1000};
    SwdSim::MemoryAccessPort<SwdSim::Ram> port{ram};
    SwdSim::Target                        target{};
    Dap<SwdSim::Target>                   dap{target};

    Bench() {
        target.add(apBase, port);
        for(std::uint32_t i = 0; i < 0x400; ++i) {
            ram.setWord(ramBase + (4U * i), 0x1000'0000U + i);
        }
    }

    void attach() { check(dap.attach(true).has_value(), "the attach"); }

    void pointAt(std::uint32_t address) {
        check(dap.writeAp(apBase + Reg::csw, wordInc).has_value(), "CSW written");
        check(dap.writeAp(apBase + Reg::tar, address).has_value(), "TAR written");
    }
};

void attaches() {
    testCase("attach: a dormant port");
    {
        Bench      b;
        auto const id = b.dap.attach(true);
        check(id.has_value() && *id == b.target.dpidr, "DPIDR comes back");
        checkEq(b.target.wakeUps, 1, "woken once");
        checkEq(b.target.lineResets, 1, "one line reset");
        check(b.target.orunDetect && b.target.answering(),
              "overrun detection on, the port in step");
        checkEq(b.target.protocolErrors, 0, "nothing the port could not take");
        auto const status = b.dap.readDp(Dp::ctrlStat);
        check(status.has_value()
                && (*status & (Dp::CtrlStat::cdbgPwrUpAck | Dp::CtrlStat::csysPwrUpAck))
                     == (Dp::CtrlStat::cdbgPwrUpAck | Dp::CtrlStat::csysPwrUpAck),
              "both power-up requests acknowledged");
    }
    testCase("attach: without the wake-up a dormant port stays silent");
    {
        Bench      b;
        auto const id = b.dap.attach(false);
        check(!id && id.error() == Error::noAnswer, "noAnswer");
    }
    testCase("attach: a port that is awake, with and without the wake-up");
    {
        Bench b;
        b.target.dormantAtPowerOn = false;
        b.target.powerOn();
        check(b.dap.attach(false).has_value(), "line reset alone");
        check(b.dap.attach(true).has_value(), "the wake-up sequence in front does no harm");
        check(b.dap.attach(true).has_value(), "and again, in step with overrun detection on");
        checkEq(b.target.protocolErrors, 0, "the port saw no slip");
        check(!b.target.stickyOrun, "the overrun flag a line reset sets is cleared");
    }
    testCase(
      "CTRL/STAT as the port was left: no power-up asked for by the look, the one before shown");
    {
        constexpr std::uint32_t power = Dp::CtrlStat::cdbgPwrUpReq | Dp::CtrlStat::csysPwrUpReq;
        Bench                   b;
        unsigned                writes{};
        b.target.onCtrlWrite = [&writes](std::uint32_t) { ++writes; };
        auto const fresh     = b.dap.controlFound(true);
        check(fresh.has_value() && (*fresh & power) == 0, "nobody used it since its power-up");
        checkEq(b.target.wakeUps, 1, "the dormant port woken");
        auto const again = b.dap.controlFound(true);
        check(again.has_value() && (*again & power) == 0, "the look left no request behind");
        checkEq(writes, 0U, "CTRL/STAT never written");
        b.attach();
        checkEq(writes, 1U, "the attach asks for the power");
        Dap<SwdSim::Target> next{b.target};   // whoever drives the port after that one
        auto const          left = next.controlFound(true);
        check(left.has_value() && (*left & power) == power, "its requests stand");
        checkEq(writes, 1U, "looked at, not written");
        check(next.attach(true).has_value(), "and the attach goes on from there");
        b.target.powerOn();
        auto const reset = next.controlFound(true);
        check(reset.has_value() && (*reset & power) == 0, "gone with the port's own reset");
        checkEq(b.target.protocolErrors, 0, "nothing the port could not take");
        b.target.absent = true;
        auto const none = next.controlFound(true);
        check(!none && none.error() == Error::noAnswer, "nobody there: noAnswer");
    }
    testCase("attach: no DP architecture version 3, no power, nobody there");
    {
        Bench b;
        b.target.dpidr = 0x2BA0'1477;   // version 1 in bits 15:12
        auto const id  = b.dap.attach(true);
        check(!id && id.error() == Error::unsupported, "unsupported");
    }
    {
        Bench b;
        b.target.powerAcknowledged = false;
        auto const id              = b.dap.attach(true);
        check(!id && id.error() == Error::noPower, "noPower");
    }
    {
        Bench b;
        b.target.absent = true;
        auto const id   = b.dap.attach(true);
        check(!id && id.error() == Error::noAnswer, "noAnswer");
    }
}

void accesses() {
    testCase("an access port register, read and written");
    Bench b;
    b.attach();
    check(b.dap.writeAp(apBase + Reg::tar, 0x1234'5678).has_value(), "TAR written");
    auto const tar = b.dap.readAp(apBase + Reg::tar);
    check(tar.has_value() && *tar == 0x1234'5678, "TAR reads back");
    checkEq(b.target.select, apBase + 0xD00U, "SELECT holds the register bank");
    auto const before = b.target.transfers;
    check(b.dap.readAp(apBase + Reg::csw).has_value(), "CSW read");
    checkEq(b.target.transfers - before, 2, "the same bank: the read and RDBUFF, no SELECT");
    static_cast<void>(b.dap.raw());
    check(b.dap.readAp(apBase + Reg::csw).has_value(), "CSW read behind raw()");
    checkEq(b.target.transfers - before,
            5,
            "SELECT written again: what raw transfers did to it is not known");

    testCase("a run of reads: posted, the last from RDBUFF");
    b.pointAt(ramBase + 0x40);
    std::array<std::uint32_t, 16> words{};
    auto const                    start = b.target.transfers;
    check(b.dap.readApRun(apBase + Reg::drw, words).has_value(), "the run");
    bool right = true;
    for(std::uint32_t i = 0; i < words.size(); ++i) {
        right = right && words[i] == 0x1000'0010U + i;
    }
    check(right, "16 words in order");
    checkEq(b.target.transfers - start, 17, "one read more than words, RDBUFF among them");

    testCase("a run of writes, checked behind it");
    b.pointAt(ramBase + 0x100);
    std::array<std::uint32_t, 8> const out{1, 2, 3, 4, 5, 6, 7, 0x8000'0001U};
    check(b.dap.writeApRun(apBase + Reg::drw, out).has_value(), "the run");
    right = true;
    for(std::uint32_t i = 0; i < out.size(); ++i) {
        right = right && b.ram.word(ramBase + 0x100 + (4U * i)) == out[i];
    }
    check(right, "8 words in memory");
    check(!b.port.cswDamaged, "CSW's other bits as the test wrote them");
}

void busyTarget() {
    testCase("a busy target: WAIT, idle cycles, the access again");
    {
        Bench b;
        b.attach();
        check(b.dap.writeAp(apBase + Reg::tar, 0x1234'5678).has_value(), "TAR written");
        b.target.accessTime
          = 50;   // an access is not over when the transfer behind it asks for its result
        auto const tar = b.dap.readAp(apBase + Reg::tar);
        check(tar.has_value() && *tar == 0x1234'5678U, "the register, after all");
        checkEq(b.target.waits, 1, "it was answered WAIT once");
        checkEq(b.dap.counters().waits, 1, "and counted");
        checkEq(b.dap.idleCycles(),
                8,
                "8 idle cycles in front of what the port may refuse, from now on");
        check(!b.target.stickyOrun, "the sticky overrun is cleared");
        auto const again = b.dap.readAp(apBase + Reg::tar);
        check(again.has_value() && *again == 0x1234'5678U, "the next access");
        checkEq(b.target.waits, 1, "no WAIT any more");
        checkEq(b.target.clockSteps, 0, "the clock as fast as before");
    }
    testCase("a busy target in a run: the run reports how far it got, the clock stays");
    {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        b.target.accessTime = 60;   // longer than a transfer
        std::array<std::uint32_t, 8> words{};
        auto const                   run = b.dap.readApRun(apBase + Reg::drw, words);
        check(!run && run.error().error == Error::wait, "wait");
        check(!run && run.error().done < words.size(), "not all of it");
        bool right = true;
        for(std::uint32_t i = 0; !run && i < run.error().done; ++i) {
            right = right && words[i] == 0x1000'0000U + i;
        }
        check(right, "what it delivered is right");
        checkEq(b.target.clockSteps, 0, "the run itself makes the clock no slower");
        checkEq(b.dap.idleCycles(), 8, "idle cycles in front of what takes it up");
        check(b.dap.tooSlowForRuns(), "a taker-up that got nowhere twice: a slower clock");
        b.pointAt(ramBase);
        check(b.dap.readApRun(apBase + Reg::drw, words).has_value(), "the run again, whole");
        check(words[7] == 0x1000'0007U, "its last word");
    }
    testCase("a target that stays busy: busy, and the port still in step");
    {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        b.target.accessTime  = 100'000;
        b.target.slowerSteps = 2;
        auto const word      = b.dap.readAp(apBase + Reg::drw);
        // the first read is asked for, and the access never ends in time for RDBUFF
        check(!word && word.error() == Error::busy, "busy");
        checkEq(b.dap.idleCycles(), Dap<SwdSim::Target>::maxIdle, "every idle step taken");
        checkEq(b.target.clockSteps, 0, "and no clock step: the port never took the access again");
        checkEq(b.dap.counters().gaveUp, 1, "given up once");
        check(b.target.answering() && !b.target.stickyOrun, "in step, flags clear");
        b.target.accessTime = 0;
        check(b.dap.readAp(apBase + Reg::csw).has_value(),
              "the access port was told to drop the access: the next one is answered");
    }
}

// A clock for a Dap from the simulated link's own time: one period of its fastest clock is 20 ns (50 MHz, the fastest
// SWCLK an RP2350 takes, datasheet Table 1677).
struct LinkClock {
    SwdSim::Target const& target;
    bool                  standsStill{};

    [[nodiscard]] std::chrono::nanoseconds now() const {
        return standsStill ? std::chrono::nanoseconds{}
                           : std::chrono::nanoseconds{20 * target.elapsed()};
    }
};

using TimedDap = Dap<SwdSim::Target, LinkClock>;

// The bench with a Dap that has the link's clock.
struct TimedBench {
    SwdSim::Ram                           ram{ramBase, 0x1000};
    SwdSim::MemoryAccessPort<SwdSim::Ram> port{ram};
    SwdSim::Target                        target{};
    LinkClock                             clock{target};
    TimedDap                              dap{target, clock};

    TimedBench() {
        target.add(apBase, port);
        check(dap.attach(true).has_value(), "the attach");
    }
};

// An access of 250 us: an RP2350's 8-byte XIP line read with 03h at clk_sys / 12 on its slowest boot clock, 4.6 MHz
// (datasheet 5.4.8.6, 8.1.2.2, 4.4.1.1), in 20 ns periods.
constexpr unsigned slowestXipMiss = 12'500;

void slowTarget() {
    testCase(
      "a slow access (an XIP miss in the boot ROM's serial mode): a Dap with a clock waits for it");
    {
        TimedBench b;
        b.ram.setWord(ramBase, 0xC0FF'EE00U);
        check(b.dap.writeAp(apBase + Reg::csw, wordInPlace).has_value(), "CSW written");
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        // the first read of the word misses, the read again hits
        unsigned accesses     = 0;
        b.target.accessTimeOf = [&accesses] { return accesses++ == 0 ? slowestXipMiss : 0U; };
        auto const start      = b.target.elapsed();
        auto const word       = b.dap.readAp(apBase + Reg::drw);
        check(word.has_value() && *word == 0xC0FF'EE00U, "the word, after 250 us of WAIT");
        check(b.target.waits > TimedDap::accessAttempts,
              "more WAITs than the tries without a clock");
        checkEq(b.target.clockSteps, 0, "the clock as it was");
        checkEq(b.dap.counters().gaveUp, 0, "never given up");
        check(b.target.elapsed() - start >= slowestXipMiss, "it took the access's time");
    }
    testCase("the same access without a clock: busy after accessAttempts tries");
    {
        Bench b;
        b.attach();
        check(b.dap.writeAp(apBase + Reg::csw, wordInPlace).has_value(), "CSW written");
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        unsigned accesses     = 0;
        b.target.accessTimeOf = [&accesses] { return accesses++ == 0 ? slowestXipMiss : 0U; };
        auto const word       = b.dap.readAp(apBase + Reg::drw);
        check(!word && word.error() == Error::busy, "busy");
        checkEq(b.target.clockSteps, 0, "and no clock step");
    }
    testCase("a target that never ends its access: busy after the patience, the port in step");
    {
        TimedBench b;
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        b.target.accessTime = 1'000'000'000;
        auto const start    = b.target.elapsed();
        auto const word     = b.dap.readAp(apBase + Reg::drw);
        auto const took     = std::chrono::nanoseconds{20 * (b.target.elapsed() - start)};
        check(!word && word.error() == Error::busy, "busy");
        check(took >= TimedDap::waitPatience, "not before the patience is over");
        check(took < 2 * TimedDap::waitPatience, "and not much later");
        checkEq(b.dap.counters().gaveUp, 1, "given up once");
        b.target.accessTime = 0;
        check(b.dap.readAp(apBase + Reg::csw).has_value(), "the port answers the next access");
    }
    testCase(
      "a target that keeps every access waiting: one waitBudget per turn, then the tries alone");
    {
        TimedBench b;
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        b.target.accessTime = 1'000'000'000;
        auto const waited   = [&b] {
            auto const start = b.target.elapsed();
            static_cast<void>(b.dap.readAp(apBase + Reg::drw));
            return std::chrono::nanoseconds{20 * (b.target.elapsed() - start)};
        };
        std::chrono::nanoseconds turn{};
        unsigned                 accesses = 0;
        while(waited() >= TimedDap::waitPatience) {
            turn += TimedDap::waitPatience;
            ++accesses;
            if(accesses > 1000) { break; }
        }
        check(accesses <= 1 + (TimedDap::waitBudget / TimedDap::waitPatience),
              "the budget ends the patience");
        check(accesses >= TimedDap::waitBudget / TimedDap::waitPatience - 1,
              "and not before it is spent");
        check(waited() < TimedDap::waitPatience, "past it: the tries alone");
        b.dap.newTurn();
        check(waited() >= TimedDap::waitPatience, "a new turn: the patience again");
    }
    testCase(
      "a port whose access never ends: busy, then the debug reset frees it (CDBGRSTREQ, B2.4)");
    {
        TimedBench b;
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        b.target.accessTime   = 1'000'000'000;
        bool reset            = false;
        b.target.onDebugReset = [&b, &reset] {
            reset               = true;
            b.target.accessTime = 0;   // the chip reset: its bus works again
        };
        check(!b.dap.readAp(apBase + Reg::drw).has_value(), "busy first");
        check(b.dap.debugReset().has_value(), "the reset requested and acknowledged");
        check(reset, "the target saw the request");
        checkEq(b.target.debugResets, 1, "once");
        auto const status = b.dap.readDp(Kvasir::Swd::Dp::ctrlStat);
        check(status && (*status & Kvasir::Swd::Dp::CtrlStat::cdbgRstReq) == 0,
              "and the request taken back");
        check(b.dap.readAp(apBase + Reg::drw).has_value(), "the port works again");
    }
    testCase("the debug reset on a port without the control: unsupported, the port as it was");
    {
        TimedBench b;
        b.target.debugResetControl = false;
        auto const r               = b.dap.debugReset();
        check(!r && r.error() == Error::unsupported, "unsupported");
        check(b.dap.readAp(apBase + Reg::csw).has_value(), "the port works");
    }
    testCase(
      "the debug reset on a chip that resets without the acknowledge (CDBGRSTACK RAZ): "
      "unsupported, reset all "
      "the same, the request taken back");
    {
        TimedBench b;
        b.target.debugResetAcknowledged = false;
        auto const r                    = b.dap.debugReset();
        check(!r && r.error() == Error::unsupported, "unsupported");
        checkEq(b.target.debugResets, 1, "the request reached the chip");
        auto const status = b.dap.readDp(Kvasir::Swd::Dp::ctrlStat);
        check(status && (*status & Kvasir::Swd::Dp::CtrlStat::cdbgRstReq) == 0,
              "and was taken back");
        check(b.dap.readAp(apBase + Reg::csw).has_value(), "the port works");
    }
    testCase("the debug reset whose acknowledge never goes: protocol, the request taken back");
    {
        TimedBench b;
        b.target.stuckAcknowledge = true;
        auto const r              = b.dap.debugReset();
        check(!r && r.error() == Error::protocol, "protocol");
        checkEq(b.target.debugResets, 1, "the chip reset once");
        auto const status = b.dap.readDp(Kvasir::Swd::Dp::ctrlStat);
        check(status && (*status & Kvasir::Swd::Dp::CtrlStat::cdbgRstReq) == 0,
              "the request taken back");
        check(b.dap.readAp(apBase + Reg::csw).has_value(), "the port works");
    }
    testCase(
      "the debug reset behind an access no DAPABORT ends: the request write held up - busy, no "
      "reset");
    {
        TimedBench b;
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        b.target.abortEndsAccess = false;
        b.target.accessTime      = 1'000'000'000;
        check(!b.dap.readAp(apBase + Reg::drw).has_value(), "busy first");
        auto const r = b.dap.debugReset();
        check(!r && r.error() == Error::busy,
              "busy: CTRL/STAT's write is refused WAIT like any but three (B4.2.3)");
        checkEq(b.target.debugResets, 0, "no reset");
        check(b.target.answering(), "the port still in step");
    }
    testCase("a clock that stands still: busy after waitAttemptsMost tries");
    {
        TimedBench b;
        b.clock.standsStill = true;
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        b.target.accessTime = 1'000'000'000;
        auto const before   = b.target.waits;
        auto const word     = b.dap.readAp(apBase + Reg::drw);
        check(!word && word.error() == Error::busy, "busy");
        checkEq(b.target.waits - before, TimedDap::waitAttemptsMost, "every try, no more");
    }
    testCase("the idle cycles a busy target needed: dropped by relax() and by the next attach");
    {
        TimedBench b;
        check(b.dap.writeAp(apBase + Reg::csw, wordInPlace).has_value(), "CSW written");
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        unsigned accesses     = 0;
        b.target.accessTimeOf = [&accesses] { return accesses++ % 2 == 0 ? 5000U : 0U; };
        check(b.dap.readAp(apBase + Reg::drw).has_value(), "a slow read");
        check(b.dap.idleCycles() == TimedDap::maxIdle, "idle cycles at their most");
        b.dap.relax();
        checkEq(b.dap.idleCycles(), 0, "relaxed");
        check(b.dap.readAp(apBase + Reg::drw).has_value(), "slow again");
        check(b.dap.idleCycles() != 0, "the idle cycles back");
        b.target.accessTimeOf = {};
        check(b.dap.attach(true).has_value(), "attached again");
        checkEq(b.dap.idleCycles(), 0, "none after the attach");
    }
    testCase("the idle cycles slow writes needed in front of their proof: dropped the same way");
    {
        TimedBench b;
        check(b.dap.writeAp(apBase + Reg::csw, wordInPlace).has_value(), "CSW written");
        b.target.accessTime = 5000;
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "a slow write");
        checkEq(b.dap.settleIdle(), std::uint8_t{TimedDap::maxIdle}, "idle cycles at their most");
        checkEq(b.dap.idleCycles(), 0, "in front of the proof alone");
        b.dap.relax();
        checkEq(b.dap.settleIdle(), std::uint8_t{0}, "relaxed");
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "slow again");
        check(b.dap.settleIdle() != 0, "the idle cycles back");
        b.target.accessTime = 0;
        check(b.dap.attach(true).has_value(), "attached again");
        checkEq(b.dap.settleIdle(), std::uint8_t{0}, "none after the attach");
    }
    testCase(
      "readAp of a register slow now and then (every other access a 100 us miss): the clock stays");
    {
        TimedBench b;
        check(b.dap.writeAp(apBase + Reg::csw, wordInPlace).has_value(), "CSW written");
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        unsigned accesses     = 0;
        b.target.accessTimeOf = [&accesses] { return accesses++ % 2 == 0 ? 5000U : 0U; };
        for(unsigned i = 0; i < 4; ++i) {
            check(b.dap.readAp(apBase + Reg::drw).has_value(), "a read with a miss in it");
        }
        checkEq(b.dap.idleCycles(), TimedDap::maxIdle, "idle cycles at their most");
        checkEq(b.target.clockSteps, 0, "no clock step: each access made again hit");
        checkEq(b.dap.counters().gaveUp, 0, "never given up");
    }
    testCase(
      "readAp of a register slower than the line every time: the clock slower until a fetch comes "
      "late enough");
    {
        TimedBench b;
        check(b.dap.writeAp(apBase + Reg::csw, wordInPlace).has_value(), "CSW written");
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "TAR written");
        b.ram.setWord(ramBase, 0x0102'0304U);
        b.target.accessTime
          = 150;   // longer than a transfer and the most idle cycles at the fastest clock
        auto const word = b.dap.readAp(apBase + Reg::drw);
        check(word.has_value() && *word == 0x0102'0304U, "the word");
        check(b.target.clockSteps >= 1U, "a slower clock");
        checkEq(b.dap.counters().gaveUp, 0, "never given up");
    }
}

void faults() {
    testCase("an access that fails: accessFault, and the port usable behind it");
    {
        Bench b;
        b.attach();
        b.pointAt(0x3000'0000);   // no memory there
        auto const word = b.dap.readAp(apBase + Reg::drw);
        check(!word && word.error() == Error::accessFault, "a read: accessFault");
        check(!b.target.stickyErr, "STICKYERR cleared");
        auto const write = b.dap.writeAp(apBase + Reg::drw, 1);
        check(!write && write.error() == Error::accessFault,
              "a write: accessFault, found in CTRL/STAT");
        std::array<std::uint32_t, 4> const words{1, 2, 3, 4};
        auto const                         run = b.dap.writeApRun(apBase + Reg::drw, words);
        check(!run && run.error().error == Error::accessFault && run.error().done == 0,
              "a run of writes: accessFault, none counted as taken");
        checkEq(b.dap.counters().accessFaults, 3, "three counted");
        b.pointAt(ramBase);
        auto const good = b.dap.readAp(apBase + Reg::drw);
        check(good.has_value() && *good == 0x1000'0000U, "a good address works");
    }
    testCase("data damaged on the line: parity, a slower clock");
    {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        b.target.damageRead = 1;   // the RDBUFF read behind the DRW read
        auto const word     = b.dap.readAp(apBase + Reg::drw);
        check(!word && word.error() == Error::parity, "a read: parity");
        checkEq(b.target.clockSteps, 1, "one step slower");
        b.target.damageWrite = 0;
        auto const write     = b.dap.writeAp(apBase + Reg::tar, ramBase);
        check(!write && write.error() == Error::parity, "a write: parity, from WDATAERR");
        check(!b.target.wdataErr, "WDATAERR cleared");
        checkEq(b.dap.counters().parityErrors, 2, "two counted");
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "the write again");
    }
    testCase("the port stops answering: noAnswer, attached again by itself");
    {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        b.target.powerOn();   // dormant again
        auto const word = b.dap.readAp(apBase + Reg::drw);
        check(!word && word.error() == Error::noAnswer, "noAnswer");
        checkEq(b.dap.counters().reattaches, 1, "one attach more");
        check(b.target.answering() && b.target.orunDetect, "the port is up again");
        b.pointAt(ramBase + 4);
        auto const again = b.dap.readAp(apBase + Reg::drw);
        check(again.has_value() && *again == 0x1000'0001U, "and read");
    }
    testCase("a target that is gone: noAnswer every time, no loop");
    {
        Bench b;
        b.attach();
        b.target.absent = true;
        for(unsigned i = 0; i < 3; ++i) {
            auto const word = b.dap.readAp(apBase + Reg::csw);
            check(!word && word.error() == Error::noAnswer, "noAnswer");
        }
        checkEq(b.dap.counters().reattaches, 3, "one attempt to attach per access");
        b.target.absent = false;
        b.target.powerOn();
        static_cast<void>(b.dap.readAp(apBase + Reg::csw));
        check(b.dap.readAp(apBase + Reg::csw).has_value(), "back when the target is");
    }
    testCase("the Phy loses its samples: phy");
    {
        Bench b;
        b.attach();
        b.target.loseSamples = true;
        auto const word      = b.dap.readAp(apBase + Reg::csw);
        check(!word && word.error() == Error::phy, "phy");
        check(b.dap.readAp(apBase + Reg::csw).has_value(), "the next access works");
    }
}

// The data phase of a WAIT or FAULT with overrun detection off (IHI 0074E B4.1.1): left out by a Phy in
// DataPhase::afterOk, a protocol error when clocked (B4.2.5) - for a read as for a write.
void dataPhases() {
    using Kvasir::Swd::DataPhase;
    using Kvasir::Swd::Port;
    using Kvasir::Swd::request;
    std::uint32_t const powerUp = Dp::CtrlStat::cdbgPwrUpReq | Dp::CtrlStat::csysPwrUpReq;
    // Attached, then CTRL/STAT without ORUNDETECT and SELECT at the memory access port, as a CMSIS-DAP host leaves it.
    auto const plainPort = [&](Bench& b) {
        b.attach();
        std::array<Transfer, 3> const setup{
          Transfer{request(Port::debug, false,    Dp::abort),         Dp::Abort::everyFlag},
          Transfer{request(Port::debug, false, Dp::ctrlStat),                      powerUp},
          Transfer{request(Port::debug, false,   Dp::select), apBase | (Reg::csw & 0xFF0U)}
        };
        std::array<Answer, 3> answers{};
        check(b.target.transfer(setup, answers).has_value() && answers[0].ok() && answers[1].ok()
                && answers[2].ok() && !b.target.orunDetect,
              "overrun detection off");
    };
    auto const one = [](Bench& b, Transfer const& t) {
        std::array<Transfer, 1> const list{t};
        std::array<Answer, 1>         answer{};
        check(b.target.transfer(list, answer).has_value(), "the Phy call");
        return answer[0];
    };
    constexpr auto cswAt
      = static_cast<std::uint8_t>(Reg::csw & 0xFU);   // its bank in SELECT (IHI 0074E B2.2.11)
    Transfer const cswRead{request(Port::access, true, cswAt), 0};
    Transfer const cswWrite{request(Port::access, false, cswAt), wordInc};
    Transfer const status{request(Port::debug, true, Dp::ctrlStat), 0};

    testCase(
      "data phase: a WAIT or FAULT clocked in full without overrun detection is a protocol error");
    for(bool const read : {true, false}) {
        for(bool const busy : {true, false}) {
            Bench b;
            plainPort(b);
            check(b.target.dataPhase() == DataPhase::always, "the Phy's own data phase: always");
            if(busy) {
                b.target.accessTime = 1000;
                check(one(b, cswRead).ok(), "an access the port is busy behind");
            } else {
                b.target.stickyErr = true;
            }
            auto const a = one(b, read ? cswRead : cswWrite);
            check(a.is(busy ? Ack::wait : Ack::fault), busy ? "WAIT" : "FAULT");
            checkEq(b.target.protocolErrors,
                    1,
                    read ? "the read's 33 released periods" : "the write's data");
            check(!b.target.answering() && !one(b, status).ok(),
                  "the port out of step: no answer behind it");
        }
    }

    testCase(
      "data phase after an OK only: WAIT and FAULT end behind the ACK, the port stays in step");
    for(bool const read : {true, false}) {
        for(bool const busy : {true, false}) {
            Bench b;
            plainPort(b);
            check(b.target.dataPhase(DataPhase::afterOk)
                    && b.target.dataPhase() == DataPhase::afterOk,
                  "switched");
            if(busy) {
                b.target.accessTime = 1000;
                check(one(b, cswRead).ok(), "an access the port is busy behind");
            } else {
                b.target.stickyErr = true;
            }
            auto const before = b.target.elapsed();
            auto const a      = one(b, read ? cswRead : cswWrite);
            check(a.is(busy ? Ack::wait : Ack::fault), busy ? "WAIT" : "FAULT");
            checkEq(b.target.elapsed() - before,
                    13U,
                    "13 periods: request, turnaround, ACK, turnaround (B4.2.3)");
            checkEq(b.target.protocolErrors, 0, "no protocol error");
            auto const s = one(b, status);
            check(s.ok() && (s.data & Dp::CtrlStat::stickyOrun) == 0
                    && ((s.data & Dp::CtrlStat::stickyErr) != 0) == !busy,
                  "CTRL/STAT behind it: in step, no sticky overrun");
        }
    }

    testCase("data phase after an OK only while overrun detection is on: out of step (B4.2.6)");
    {
        Bench b;
        b.attach();
        check(b.target.orunDetect, "the debug port layer's attach: overrun detection on");
        std::array<Transfer, 1> const bank{
          Transfer{request(Port::debug, false, Dp::select), apBase | (Reg::csw & 0xFF0U)}
        };
        std::array<Answer, 1> answer{};
        check(b.target.transfer(bank, answer).has_value() && answer[0].ok(), "SELECT");
        check(b.target.dataPhase(DataPhase::afterOk), "switched");
        b.target.stickyErr = true;
        check(one(b, cswRead).is(Ack::fault), "FAULT");
        checkEq(b.target.protocolErrors, 1, "the data phase the port expected was left out");
        check(!one(b, status).ok(), "no answer behind it");
    }

    testCase("the debug port layer on a Phy whose data phase is always: unchanged");
    {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        auto const word = b.dap.readAp(apBase + Reg::drw);
        check(word.has_value() && *word == 0x1000'0000U, "the memory's first word");
        checkEq(b.target.protocolErrors, 0, "no protocol error");
    }
}

// A read whose value must not be lost (readOnce()): the port as it was found behind it, whatever happened in it.
void readsOnce() {
    auto const clean = [](Bench const& b) {
        return b.target.orunDetect && !b.target.stickyOrun && !b.target.stickyErr
            && b.target.dataPhase() == Kvasir::Swd::DataPhase::always
            && b.target.protocolErrors == 0;
    };
    testCase("a read made once: its value behind any number of WAITs, the access made one time");
    for(unsigned time : {0U, 40U, 60U, 100U, 300U, 600U}) {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        auto const reads    = b.port.memoryReads;
        b.target.accessTime = time;
        auto const value    = b.dap.readOnce(apBase + Reg::drw);
        b.target.accessTime = 0;
        check(value.has_value() && *value == 0x1000'0000U, "the first word");
        checkEq(b.port.memoryReads - reads, 1U, "read one time");
        checkEq(b.dap.counters().lateFetches,
                time >= 60U ? 1U : 0U,
                "counted once, and only if late");
        check(clean(b), "overrun detection on, the data phase always");
        auto const next = b.dap.readAp(apBase + Reg::drw);
        check(next.has_value() && *next == 0x1000'0001U, "the next word behind it");
    }

    testCase("a read made once: the other bits of CTRL/STAT as they are");
    {
        Bench                      b;
        std::vector<std::uint32_t> attached{};
        b.target.onCtrlWrite = [&](std::uint32_t value) { attached.push_back(value); };
        b.attach();
        b.pointAt(ramBase);
        check(attached.size() == 1U, "the attach's write");
        check(b.dap.readOnce(apBase + Reg::drw).has_value(), "read");
        check(attached.size() == 3U && attached[1] == (attached[0] & ~Dp::CtrlStat::orunDetect)
                && attached[2] == attached[0],
              "the attach's value, ORUNDETECT alone changed");
        // somebody else's value (a debugger's on the same port): without system power
        std::uint32_t const        theirs = Dp::CtrlStat::orunDetect | Dp::CtrlStat::cdbgPwrUpReq;
        std::vector<std::uint32_t> written{};
        b.target.onCtrlWrite = [&](std::uint32_t value) { written.push_back(value); };
        check(b.dap.writeDp(Dp::ctrlStat, theirs).has_value(), "written");
        check(b.dap.readOnce(apBase + Reg::drw).has_value(), "read");
        check(written
                == std::vector<std::uint32_t>{theirs, theirs & ~Dp::CtrlStat::orunDetect, theirs},
              "ORUNDETECT alone changes");
        written.clear();
        std::uint32_t const past = theirs | Dp::CtrlStat::csysPwrUpReq;
        b.dap.controlIs(past);
        check(b.dap.readOnce(apBase + Reg::drw).has_value(), "read");
        check(written == std::vector<std::uint32_t>{past & ~Dp::CtrlStat::orunDetect, past},
              "what was written past the class");
    }

    testCase("a read made once that never ends: given up as busy, the port goes on");
    {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        b.target.accessTime = 100'000'000U;
        auto const resets   = b.target.lineResets;
        auto const value    = b.dap.readOnce(apBase + Reg::drw);
        check(!value && value.error() == Error::busy, "busy");
        checkEq(b.dap.counters().gaveUp, 1U, "given up once");
        checkEq(b.target.lineResets, resets, "without the port brought up again");
        b.target.accessTime = 0;
        check(clean(b), "overrun detection on again");
        b.pointAt(ramBase + 8U);
        auto const next = b.dap.readAp(apBase + Reg::drw);
        check(next.has_value() && *next == 0x1000'0002U, "a word behind it");
    }

    testCase("a read made once that the target fails: the fault said and cleared");
    {
        Bench b;
        b.attach();
        b.pointAt(0x7000'0000U);
        auto const value = b.dap.readOnce(apBase + Reg::drw);
        check(!value && value.error() == Error::accessFault, "accessFault");
        check(clean(b), "nothing left set");
        b.pointAt(ramBase);
        check(b.dap.readOnce(apBase + Reg::drw).value_or(0) == 0x1000'0000U, "read behind it");
    }

    testCase("a read made once with data damaged: sent again, not read again");
    for(std::size_t n = 0; n != 6; ++n) {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        auto const reads    = b.port.memoryReads;
        b.target.damageRead = n;
        auto const value    = b.dap.readOnce(apBase + Reg::drw);
        b.target.damageRead.reset();
        check(value.has_value() && *value == 0x1000'0000U, "the value");
        checkEq(b.port.memoryReads - reads, 1U, "read one time");
        check(clean(b), "as it was");
    }

    testCase("a read made once with any request of it refused: the value all the same");
    for(std::size_t n = 0; n != 10; ++n) {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        auto const reads       = b.port.memoryReads;
        b.target.refuseRequest = n;
        auto const value       = b.dap.readOnce(apBase + Reg::drw);
        b.target.refuseRequest.reset();
        check(value.value_or(0) == 0x1000'0000U, "the value");
        checkEq(b.port.memoryReads - reads, 1U, "read one time");
        // (a WAIT to the write that switches it on again, which a port at rest never gives, costs a line reset)
        check(b.target.orunDetect && !b.target.stickyOrun
                && b.target.dataPhase() == Kvasir::Swd::DataPhase::always,
              "as it was");
    }

    testCase(
      "a read made once, the Phy losing its samples at any call: the port is back on behind it");
    unsigned failed = 0;
    for(std::size_t n = 0; n != 8; ++n) {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        b.target.loseCall = n;
        if(!b.dap.readOnce(apBase + Reg::drw)) { ++failed; }
        b.target.loseCall.reset();
        check(clean(b), "overrun detection on, the data phase always");
        b.pointAt(ramBase + 4U);
        check(b.dap.readAp(apBase + Reg::drw).value_or(0) == 0x1000'0001U, "the port goes on");
    }
    check(failed >= 2U, "the read failed with some of them");
}

// The write buffer a port may have (IHI 0074E B4.2.7): a write behind a slow access is answered OK and carried out
// later - or thrown away, with WDATAERR, by a look at CTRL/STAT or a write of ABORT that comes before. The same flag as
// a word damaged on the line, and another cause.
void bufferedWrites() {
    for(std::size_t const depth : {std::size_t{0}, std::size_t{1}, std::size_t{2}}) {
        for(bool const late : {false, true}) {
            for(unsigned const time : {20U, 90U, 400U}) {
                testCase(
                  "writes behind slow accesses, whether the port buffers them or not: each carried "
                  "out once, no damage counted, the clock as it was");
                Bench b;
                b.attach();
                b.pointAt(ramBase + 0x200);
                b.target.writeBuffer      = depth;
                b.target.abandonShowsLate = late;
                b.target.accessTime       = time;
                auto const writes         = b.port.memoryWrites;
                bool       taken          = true;
                for(std::uint32_t i = 0; i != 4; ++i) {
                    taken = b.dap.writeAp(apBase + Reg::drw, 0xA000'0000U + i).has_value() && taken;
                    taken
                      = b.dap.writeAp(apBase + Reg::tar, ramBase + 0x204U + (4U * i)).has_value()
                     && taken;
                }
                check(taken, "every write");
                bool right = true;
                for(std::uint32_t i = 0; i != 4; ++i) {
                    right = right && b.ram.word(ramBase + 0x200 + (4U * i)) == 0xA000'0000U + i;
                }
                check(right, "all in memory, each at its address");
                checkEq(b.port.memoryWrites - writes, 4U, "each once");
                checkEq(b.dap.counters().parityErrors, 0U, "nothing taken for damage on the line");
                checkEq(b.target.clockSteps, 0U, "the clock as it was");
                check(!b.target.wdataErr && !b.target.stickyOrun && b.target.answering(),
                      "the port in step, no flag left");
            }
        }
    }
    testCase("a write is over when it comes back: a write that fails late fails itself");
    {
        Bench b;
        b.attach();
        b.pointAt(0x3000'0000);   // no memory there
        b.target.writeBuffer = 1;
        b.target.accessTime  = 400;
        check(b.dap.writeAp(apBase + Reg::csw, wordInc).has_value(), "a slow write in front");
        auto const write = b.dap.writeAp(apBase + Reg::drw, 1);
        check(!write && write.error() == Error::accessFault, "accessFault, of this write");
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "the next one good");
        checkEq(b.dap.counters().parityErrors, 0U, "no damage on the line");
    }
    testCase("a run of writes on a port that buffers: whole, or none of it said to be written");
    for(std::size_t const depth : {std::size_t{1}, std::size_t{3}}) {
        for(bool const late : {false, true}) {
            Bench b;
            b.attach();
            b.pointAt(ramBase);
            b.target.writeBuffer      = depth;
            b.target.abandonShowsLate = late;
            unsigned access{};
            // the third word outlasts what follows it
            b.target.accessTimeOf = [&] { return access++ == 2U ? 600U : 0U; };
            std::array<std::uint32_t, 8> const words{11, 12, 13, 14, 15, 16, 17, 18};
            auto const                         run  = b.dap.writeApRun(apBase + Reg::drw, words);
            std::size_t const                  done = run ? words.size() : run.error().done;
            check(b.target.abandoned != 0, "(the port threw writes away)");
            check(!run && run.error().error == Error::wait, "a busy port, no damaged line");
            b.target.accessTimeOf = {};
            bool there            = true;
            for(std::uint32_t i = 0; i != done; ++i) {
                there = there && b.ram.word(ramBase + (4U * i)) == words[i];
            }
            check(there, "what it says is written is in memory");
            checkEq(b.dap.counters().parityErrors, 0U, "no damage counted");
            checkEq(b.target.clockSteps, 0U, "the clock as it was");
            check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value()
                    && b.dap.writeApRun(apBase + Reg::drw, words).has_value()
                    && b.ram.word(ramBase + 28) == 18U,
                  "taken up again, whole");
        }
    }
    testCase("a word damaged on the line: parity and a slower clock, on a port that buffers too");
    for(std::size_t const depth : {std::size_t{0}, std::size_t{2}}) {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        b.target.writeBuffer = depth;
        b.target.damageWrite = 0;
        auto const write     = b.dap.writeAp(apBase + Reg::drw, 7);
        check(!write && write.error() == Error::parity, "a write: parity");
        checkEq(b.dap.counters().parityErrors, 1U, "one counted");
        checkEq(b.target.clockSteps, 1U, "a slower clock");
        check(b.dap.writeAp(apBase + Reg::drw, 7).has_value() && b.ram.word(ramBase) == 7U,
              "the write again");
        std::array<std::uint32_t, 8> const words{11, 12, 13, 14, 15, 16, 17, 18};
        b.pointAt(ramBase);
        b.target.damageWrite = 3;
        auto const run       = b.dap.writeApRun(apBase + Reg::drw, words);
        check(!run && run.error().error == Error::parity, "a run: parity");
        bool there = true;
        for(std::uint32_t i = 0; !run && i != run.error().done; ++i) {
            there = there && b.ram.word(ramBase + (4U * i)) == words[i];
        }
        check(there, "what it says is written is in memory");
        checkEq(b.target.clockSteps, 2U, "slower again");
    }
    testCase("a write whose access never ends: busy, told to drop it, the port goes on");
    {
        Bench b;
        b.attach();
        b.pointAt(ramBase);
        b.target.accessTime = 100'000;
        auto const write    = b.dap.writeAp(apBase + Reg::drw, 7);
        check(!write && write.error() == Error::busy, "busy");
        checkEq(b.dap.counters().gaveUp, 1U, "given up once");
        b.target.accessTime = 0;
        check(b.dap.writeAp(apBase + Reg::tar, ramBase).has_value(), "the next one");
        checkEq(b.target.clockSteps, 0U, "the clock as it was");
    }
}

}   // namespace

int main() {
    readsOnce();
    attaches();
    accesses();
    busyTarget();
    slowTarget();
    faults();
    bufferedWrites();
    dataPhases();
    return Kvasir::Test::finish();
}

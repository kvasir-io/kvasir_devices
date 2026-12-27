// Kvasir::Swd::CortexM (src/kvasir/Swd/CortexM.hpp) and the RP2350's own access port (targets/Rp2350.hpp) against a
// simulated core (SimCore.hpp) behind the simulated target: halt and go, the core registers, a reset that runs and one
// that halts at the vector, the reset flag that every DHCSR read clears, the breakpoint unit, the sampled program
// counter; halting debug and the trace enable held and given back; the rescue restart and the debug key.
#include "SimCore.hpp"
#include "SimTarget.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <kd/Check.hpp>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir/Swd/Dap.hpp>
#include <kvasir/Swd/MemAp.hpp>
#include <kvasir/Swd/targets/Rp2350.hpp>
#include <span>

namespace {

using Kvasir::Swd::CoreRegister;
using Kvasir::Swd::CortexM;
using Kvasir::Swd::Dap;
using Kvasir::Swd::Error;
using Kvasir::Swd::MemAp;
using Kvasir::Swd::Result;
using Kvasir::Test::check;
using Kvasir::Test::checkEq;
using Kvasir::Test::testCase;
namespace Scs    = Kvasir::Swd::Scs;
namespace Rp2350 = Kvasir::Swd::Rp2350;

// the RP2350's layout (datasheet Figure 10): a core's Mem-AP at 0x2000, the RP-AP at 0x80000
static_assert(Rp2350::Ap::core0 == 0x2000 && Rp2350::Ap::core1 == 0x4000
              && Rp2350::Ap::rp == 0x80000 && Rp2350::RpAp::ctrl == 0x80000
              && Rp2350::RpAp::dbgKey == 0x80004);
static_assert(Scs::breakpointCount(0x0000'0080) == 8 && Scs::breakpointCount(0x0000'1020) == 18,
              "FP_CTRL.NUM_CODE is bits [14:12,7:4]");
static_assert(Scs::aircrSysResetReq == 0x05FA'0004U && Scs::Dhcsr::dbgKey == 0xA05F'0000U);
// DDI0553B.y D1.2.39 (C_STEP bit 2, C_MASKINTS bit 3), D1.2.58 (DWT_CTRL at 0xE0001000), D1.2.160 (ITM_TCR at
// 0xE0000E80)
static_assert(Scs::Dhcsr::cStep == 4U && Scs::Dhcsr::cMaskInts == 8U && Scs::dwtCtrl == 0xE000'1000U
              && Scs::itmTcr == 0xE000'0E80U && Scs::dwtCtrlCycCntEna == 1U
              && Scs::itmTcrItmEna == 1U);

constexpr std::uint32_t ramBase = 0x2000'0000;

struct Bench {
    using Memory = MemAp<Dap<SwdSim::Target>>;

    SwdSim::Ram                            ram{ramBase, 0x1000};
    SwdSim::Core                           core{ram};
    SwdSim::MemoryAccessPort<SwdSim::Core> port{core};
    SwdSim::RpAccessPort                   rp{};
    SwdSim::Target                         target{};
    Dap<SwdSim::Target>                    dap{target};
    Memory                                 memory{dap, Rp2350::Ap::core0};
    CortexM<Memory>                        cpu{memory};

    Bench() {
        target.add(Rp2350::Ap::core0, port);
        target.add(Rp2350::Ap::rp, rp);
        check(dap.attach(true).has_value(), "the attach");
    }
};

void haltAndGo() {
    testCase("a running core: its state, halt, go");
    Bench b;
    auto  s = b.cpu.status();
    check(s.has_value() && !s->halted && !s->sleeping && !s->lockedUp, "running");
    auto const id = b.cpu.cpuid();
    check(id.has_value() && *id == b.core.cpuid, "CPUID");
    b.core.haltAfterPolls = 5;
    check(b.cpu.halt().has_value(), "halt");
    check(b.core.halted && b.core.debugEnabled, "the core stopped, halting debug enabled");
    s = b.cpu.status();
    check(s.has_value() && s->halted, "and says so");
    check(b.cpu.go().has_value() && !b.core.halted && b.core.debugEnabled,
          "go: running, debug still enabled");
    checkEq(b.core.keylessWrites, 0, "every DHCSR write had its key");

    testCase("a core that does not stop: timeout");
    b.core.haltAfterPolls = 100'000;
    auto const r          = b.cpu.halt();
    check(!r && r.error() == Error::timeout, "timeout");

    testCase("asleep, locked up");
    b.core.sleeping = true;
    b.core.lockedUp = true;
    s               = b.cpu.status();
    check(s.has_value() && s->sleeping && s->lockedUp, "both shown");
}

void registers() {
    testCase("core registers of a halted core");
    Bench b;
    b.core.transferPolls = 3;
    check(b.cpu.halt().has_value(), "halt");
    b.core.registers[0]  = 0x1111'1111;
    b.core.registers[13] = 0x2000'0FF0;
    b.core.registers[15] = 0x1000'0456;
    b.core.registers[16] = 0x6100'0000;
    b.core.registers[20] = 0x0200'0001;
    auto const r0        = b.cpu.readRegister(CoreRegister::r0);
    auto const sp        = b.cpu.readRegister(CoreRegister::sp);
    auto const pc        = b.cpu.readRegister(CoreRegister::pc);
    auto const xpsr      = b.cpu.readRegister(CoreRegister::xpsr);
    auto const ctl       = b.cpu.readRegister(CoreRegister::control);
    check(r0.has_value() && *r0 == 0x1111'1111U && sp.has_value() && *sp == 0x2000'0FF0U
            && pc.has_value() && *pc == 0x1000'0456U && xpsr.has_value() && *xpsr == 0x6100'0000U
            && ctl.has_value() && *ctl == 0x0200'0001U,
          "R0, SP, the return address, XPSR, CONTROL and the masks");
    check(b.cpu.writeRegister(CoreRegister::pc, 0x1000'0801).has_value()
            && b.cpu.writeRegister(CoreRegister::lr, 0xFFFF'FFFF).has_value()
            && b.cpu.writeRegister(CoreRegister::r12, 12).has_value(),
          "three written");
    check(b.core.registers[15] == 0x1000'0801U && b.core.registers[14] == 0xFFFF'FFFFU
            && b.core.registers[12] == 12,
          "and in the core");

    testCase("a core register of a running core: timeout");
    check(b.cpu.go().has_value(), "go");
    auto const running = b.cpu.readRegister(CoreRegister::r0);
    check(!running && running.error() == Error::timeout, "timeout");
}

using Kvasir::Swd::RegisterWrite;

// The registers of a call: seven writes, each with its own value.
constexpr std::array<RegisterWrite, 7> callRegisters{
  RegisterWrite{  CoreRegister::r0, 0x0000'1000},
  RegisterWrite{  CoreRegister::r1, 0x0000'2000},
  RegisterWrite{  CoreRegister::r2, 0x0000'3000},
  RegisterWrite{  CoreRegister::lr, 0x2000'0101},
  RegisterWrite{ CoreRegister::msp, 0x2000'0FF0},
  RegisterWrite{CoreRegister::xpsr, 0x0100'0000},
  RegisterWrite{  CoreRegister::pc, 0x0000'0456}
};

bool hold(SwdSim::Core const&            core,
          std::span<RegisterWrite const> list) {
    return std::ranges::all_of(list, [&](RegisterWrite const& w) {
        return core.registers[static_cast<std::size_t>(w.which)] == w.value;
    });
}

void registerLists() {
    testCase("several registers written and read: as lists, not a burst an access");
    {
        Bench b;
        check(b.cpu.halt().has_value(), "halt");
        auto calls = b.target.calls;
        check(b.cpu.writeRegisters(callRegisters).has_value(), "seven written");
        // a look at DHCSR behind each is a burst of its own (Dap::takeOnce), and the list goes on behind it
        checkEq(b.target.calls - calls, 1U + (2U * 7U), "a burst a transfer and one a look");
        check(hold(b.core, callRegisters), "and in the core");
        calls           = b.target.calls;
        auto const read = b.cpu.readRegisters(std::array{CoreRegister::pc, CoreRegister::r0});
        check(read.has_value() && (*read)[0] == 0x456U && (*read)[1] == 0x1000U,
              "two read, in their order");
        checkEq(b.target.calls - calls, 1U + (2U * 2U), "a burst a transfer and one a look");
        check(b.cpu.writeRegisters({}).has_value(), "none: nothing to do");
        checkEq(b.core.unpredictableTransfers, 0U, "no transfer overtaken");
    }
    testCase("a transfer that is not done when the list looks: one register at a time");
    {
        Bench b;
        check(b.cpu.halt().has_value(), "halt");
        b.core.transferPolls = 2;
        check(b.cpu.writeRegisters(callRegisters).has_value(), "seven written");
        check(hold(b.core, callRegisters), "every one has its own value");
        unsigned const overtaken = b.core.unpredictableTransfers;
        check(overtaken != 0, "the list did overtake a transfer");
        b.core.registers[15] = 0x1234;
        b.core.registers[0]  = 0x5678;
        auto const read      = b.cpu.readRegisters(std::array{CoreRegister::pc, CoreRegister::r0});
        check(read.has_value() && (*read)[0] == 0x1234U && (*read)[1] == 0x5678U, "two read");
        unsigned const before = b.core.unpredictableTransfers;
        check(b.cpu.writeRegister(CoreRegister::r5, 5).has_value() && b.core.registers[5] == 5,
              "one written");
        checkEq(b.core.unpredictableTransfers,
                before,
                "the list's own transfer waited for before it is made again");
    }
    testCase("a list the target did not take whole: one register at a time");
    {
        Bench b;
        check(b.cpu.halt().has_value(), "halt");
        unsigned refusals = 0;
        b.core.refuses    = [&](std::uint32_t address, bool write) {
            return write && address == Scs::dcrsr && ++refusals == 3;
        };
        check(b.cpu.writeRegisters(callRegisters).has_value(), "seven written");
        check(refusals > 3U && hold(b.core, callRegisters), "every one has its value");
    }
    testCase("a reset that shows in a list's DHCSR is kept");
    {
        Bench b;
        check(b.cpu.halt().has_value(), "halt");
        static_cast<void>(b.cpu.takeResetSeen());
        b.core.demcr = Scs::demcrVcCoreReset;
        b.core.reset();
        check(b.cpu.writeRegisters(callRegisters).has_value(), "written behind the reset");
        check(b.cpu.takeResetSeen(), "the reset seen");
    }
    testCase("a running core: timeout, nothing written; more than a list holds: unsupported");
    {
        Bench      b;
        auto const calls = b.target.calls;
        auto const r     = b.cpu.writeRegisters(callRegisters);
        check(!r && r.error() == Error::timeout, "timeout");
        check(b.target.calls - calls <= 10U + (2U * 7U), "at once: nothing to wait for");
        check(b.core.registers == std::array<std::uint32_t, 32>{}, "nothing written");
        auto const read = b.cpu.readRegisters(std::array{CoreRegister::pc, CoreRegister::r0});
        check(!read && read.error() == Error::timeout, "timeout");
        check(b.cpu.halt().has_value(), "halt");
        std::array<RegisterWrite, CortexM<Bench::Memory>::registersAtOnce + 1> const many{};
        auto const tooMany = b.cpu.writeRegisters(many);
        check(!tooMany && tooMany.error() == Error::unsupported, "unsupported");
    }
}

void resets() {
    testCase("a reset somebody else made: seen once, whoever read DHCSR in between");
    {
        Bench b;
        check(b.cpu.status().has_value() && !b.cpu.takeResetSeen(), "none yet");
        b.core.reset();
        check(b.cpu.halt().has_value(), "halt: it reads DHCSR, and the flag with it");
        check(b.cpu.status().has_value(), "state");
        check(b.cpu.takeResetSeen(), "the reset is still known");
        check(!b.cpu.takeResetSeen(), "once");
    }
    testCase(
      "a reset that lasts, looked at again and again: one, whatever its bit does behind the first "
      "look");
    for(auto const bit :
        {SwdSim::ResetBit::again, SwdSim::ResetBit::whileHeld, SwdSim::ResetBit::once})
    {
        Bench b;
        b.core.resetBit = bit;
        check(b.cpu.status().has_value() && !b.cpu.takeResetSeen() && !b.cpu.takeResetShown()
                && !b.cpu.mayBeInReset(),
              "none yet");
        unsigned seen = 0;
        b.core.holdInReset();
        for(int look = 0; look != 5; ++look) {
            check(b.cpu.status().has_value(), "a look");
            if(look == 0) { check(b.cpu.mayBeInReset(), "in it, as far as anybody knows"); }
            check(b.cpu.takeResetShown() == (look == 0 || bit != SwdSim::ResetBit::once),
                  "every look that shows it says so");
            if(b.cpu.takeResetSeen()) { ++seen; }
        }
        b.core.releaseReset();
        for(int look = 0; look != 3; ++look) {
            check(b.cpu.status().has_value(), "a look behind it");
            if(b.cpu.takeResetSeen()) { ++seen; }
        }
        checkEq(seen, 1U, "one reset");
        check(!b.cpu.mayBeInReset(), "over");
        b.core.reset();
        check(b.cpu.status().has_value() && b.cpu.takeResetSeen(), "the next one is another");
        b.core.reset();
        b.cpu.lookedAway();
        check(b.cpu.status().has_value() && b.cpu.takeResetSeen(),
              "and one behind a time nobody looked");
        check(b.cpu.reset(false).has_value() && b.cpu.takeResetSeen(),
              "and one of the probe's own right behind it");
    }
    testCase("two looks, the first shows a reset and the second none: shown since asked last");
    {
        Bench b;
        b.core.reset();
        check(b.cpu.status().has_value() && b.cpu.status().has_value(), "two looks");
        check(b.cpu.takeResetShown() && !b.cpu.takeResetShown(), "told, once");
    }
    testCase(
      "a reset that takes the debug state with it, right behind another one: no vector catch, "
      "known by its flag");
    {
        Bench b;
        b.core.reset();
        auto const r = b.cpu.resetBy(
          [&b] {
              b.core.coldReset();
              return Result<void>{};
          },
          false,
          100);
        check(r.has_value(), "no timeout");
        checkEq(b.core.resets, 2, "two resets");
        check(b.cpu.takeResetSeen(), "seen");
    }
    testCase("reset, the core running on");
    {
        Bench b;
        b.core.resetAccesses = 7;   // the first accesses behind it fail
        check(b.cpu.reset(false).has_value(), "reset");
        checkEq(b.core.resets, 1, "one reset");
        check(!b.core.halted, "running");
        check(b.cpu.takeResetSeen(), "and seen");
        check(!b.target.stickyErr, "the failed accesses left no flag behind");
        auto const word = b.memory.read32(ramBase);
        check(word.has_value(), "memory reads again");
    }
    testCase("reset, halted at the vector");
    {
        Bench b;
        check(b.cpu.enableTrace().has_value(), "trace enabled before");
        b.core.resetAccesses = 3;
        check(b.cpu.reset(true).has_value(), "reset");
        check(b.core.halted && b.core.resets == 1, "halted, after one reset");
        auto const pc = b.cpu.readRegister(CoreRegister::pc);
        check(pc.has_value() && *pc == b.core.resetVector, "at the reset vector");
        checkEq(b.core.demcr,
                Scs::demcrTrcEna,
                "the vector catch taken back, the trace enable kept");
        check(b.cpu.go().has_value() && !b.core.halted, "go");
    }
    for(bool const atVector : {false, true}) {
        testCase(atVector ? "a reset whose S_RESET_ST a read took, halted at the vector: known by "
                            "the vector catch"
                          : "a reset whose S_RESET_ST a read took, the core running on: known by "
                            "the vector catch");
        Bench b;
        b.core.resetFlagLost = true;
        auto const r         = b.cpu.reset(atVector);
        check(r.has_value(), "no timeout");
        checkEq(b.core.resets, 1, "one reset");
        check(b.core.halted == atVector, atVector ? "halted at the vector" : "running");
        checkEq(b.core.demcr, 0U, "the vector catch taken back");
        check(b.cpu.takeResetSeen(), "seen");
    }
    testCase(
      "the reset flag before the catch holds the core: let go once held, not left at the vector");
    {
        Bench b;
        b.core.vectorCatchPolls = 5;
        check(b.cpu.reset(false).has_value(), "reset");
        checkEq(b.core.resets, 1, "one reset");
        check(!b.core.halted && !b.core.catchPending(), "running");
        checkEq(b.core.demcr, 0U, "the vector catch taken back");
    }
    testCase(
      "a vector catch from before, a reset request that does nothing, a core that halts again at "
      "once (a "
      "BKPT where it stood): timeout, not the old catch");
    {
        Bench b;
        check(b.cpu.halt().has_value(), "halted before");
        b.core.onRun               = [&b] { b.core.halted = true; };
        b.core.dfsr                = Scs::dfsrVcatch;   // an earlier catch's flag, never cleared
        b.core.ignoresResetRequest = true;
        auto const r               = b.cpu.reset(false);
        check(!r && r.error() == Error::timeout, "timeout");
        checkEq(b.core.resets, 0, "no reset");
    }
    testCase(
      "the vector catch's restore fails behind a caught reset: the core let go all the same, the "
      "error told, "
      "the catch cleared by the next reset");
    {
        Bench b;
        bool  broken = false;
        b.core.refuses
          = [&broken](std::uint32_t address, bool) { return broken && address == Scs::demcr; };
        b.core.onReset = [&broken] { broken = true; };   // DEMCR refused from the reset on
        auto const r   = b.cpu.reset(false);
        check(!r, "the restore's error");
        check(!b.core.halted, "running: not left at the vector");
        check((b.core.demcr & Scs::demcrVcCoreReset) != 0, "the catch still set");
        b.core.onReset = {};
        broken         = false;
        check(b.cpu.reset(false).has_value(), "the next reset");
        check(!b.core.halted, "running");
        checkEq(b.core.demcr,
                0U,
                "the catch left set before cleared now: it was this one's, not another debugger's");
    }
    testCase(
      "another debugger's vector catch (VC_CORERESET set before): the core left at the vector, the "
      "catch kept");
    {
        Bench b;
        b.core.demcr = Scs::demcrVcCoreReset | Scs::demcrTrcEna;
        check(b.cpu.reset(false).has_value(), "reset");
        checkEq(b.core.resets, 1, "one reset");
        check(b.core.halted, "held at the vector, as the other debugger asked");
        checkEq(b.core.demcr, Scs::demcrVcCoreReset | Scs::demcrTrcEna, "DEMCR as it was");
    }
    testCase(
      "a fault's vector catch armed by another debugger (VC_HARDERR), the reset's catch not "
      "holding: a "
      "HardFault caught behind the reset stays halted for it");
    {
        Bench b;
        b.core.demcr            = 1U << 10U;   // VC_HARDERR (D1.2.37)
        b.core.vectorCatchPolls = 0;
        // the reset took the core's debug state, and with it the catch: the core runs from the vector
        b.core.onReset = [&b] {
            b.core.halted = false;
            b.core.dfsr   = 0;
        };
        bool faulted  = false;
        b.core.onPoll = [&b, &faulted] {
            // the firmware runs and faults once the reset's catch is taken back: halted on entry to HardFault
            if(!faulted && b.core.resets == 1 && (b.core.demcr & Scs::demcrVcCoreReset) == 0) {
                faulted       = true;
                b.core.halted = true;
                b.core.dfsr |= Scs::dfsrVcatch;
                b.core.registers[16] = 3;   // IPSR: HardFault
            }
        };
        check(b.cpu.reset(false).has_value(), "reset");
        check(faulted, "the fault happened behind the reset");
        check(b.core.halted,
              "still halted in the HardFault handler's entry: not taken for the reset's catch");
        checkEq(b.core.demcr, 1U << 10U, "DEMCR as it was");
    }
    testCase(
      "C_HALT read with C_DEBUGEN 0 (UNKNOWN), a reset request that does nothing: the core not "
      "halted by it");
    {
        Bench b;
        b.core.haltReadsUnknown    = true;
        b.core.ignoresResetRequest = true;
        auto const r               = b.cpu.reset(false);
        check(!r && r.error() == Error::timeout, "timeout");
        check(!b.core.halted, "the core runs on, as before");
    }
    testCase("a reset that does not come: timeout, the vector catch taken back");
    {
        Bench b;
        b.core.resetAccesses = 1'000'000;
        auto const r         = b.cpu.reset(true);
        check(!r && r.error() == Error::timeout, "timeout");
        b.core.endReset();
        auto const s = b.cpu.status();
        check(s.has_value(), "the core answers again afterwards");
        check(!b.target.stickyErr && b.target.answering(), "no flag left, the port in step");
    }
}

void breakpointsAndSamples() {
    testCase("the breakpoint unit cleared");
    Bench b;
    for(auto& c : b.core.comparators) { c = 0x1000'0001; }
    check(b.cpu.clearBreakpoints().has_value(), "clear");
    bool cleared = true;
    for(unsigned i = 0; i < b.core.breakpoints; ++i) {
        cleared = cleared && b.core.comparators[i] == 0;
    }
    check(cleared, "the 8 comparators it has are zero");
    check(b.core.comparators[8] == 0x1000'0001U, "nothing written behind them");

    testCase("the program counter sampled");
    std::array<std::uint32_t, 64> pcs{};
    check(b.cpu.samplePc(pcs).has_value() && pcs[0] == 0xFFFF'FFFFU && pcs[63] == 0xFFFF'FFFFU,
          "without the trace enable: no sample");
    check(b.cpu.enableTrace().has_value(), "trace enabled");
    check(b.cpu.samplePc(pcs).has_value(), "64 samples");
    bool moving = true;
    for(std::size_t i = 1; i < pcs.size(); ++i) { moving = moving && pcs[i] == pcs[i - 1] + 2U; }
    check(moving, "each access one sample");
    b.core.pcLoop = SwdSim::Core::Loop{.first = 0x1000'0200U, .last = 0x1000'0206U};
    check(b.cpu.samplePc(pcs).has_value() && pcs[0] == 0x1000'0200U && pcs[3] == 0x1000'0206U
            && pcs[4] == 0x1000'0200U && pcs[63] == 0x1000'0206U,
          "a core in a loop: its four instructions, round and round");
    check(b.cpu.halt().has_value() && b.cpu.samplePc(pcs).has_value() && pcs[0] == 0xFFFF'FFFFU,
          "a halted core: no sample");
}

void rp2350() {
    testCase("RP2350: the rescue restart");
    {
        Bench b;
        bool  inReset = false;
        b.rp.onRescue = [&] { inReset = true; };
        check(Rp2350::rescue(b.dap).has_value(), "rescue");
        checkEq(b.rp.rescues, 1, "set, then cleared: one restart");
        check(inReset, "the chip restarted");
        checkEq(b.rp.ctrl, 0x0000'0123U, "CTRL's other bits as found");
    }
    testCase("RP2350: the debug key, 128 bits, the lowest row's bit 0 first");
    {
        Bench                  b;
        Rp2350::DebugKey const key{0x8001, 0x1234, 0xFFFF, 0x0000, 0xA5A5, 0x5A5A, 0x0F0F, 0x7FFE};
        b.rp.key = key;
        check(Rp2350::enterDebugKey(b.dap, key).has_value(), "entered");
        checkEq(b.rp.pushed(), 128, "128 pushes");
        check(b.rp.unlocked(), "it matches");
        Rp2350::DebugKey wrong = key;
        wrong[3]               = 1;
        check(Rp2350::enterDebugKey(b.dap, wrong).has_value() && !b.rp.unlocked(),
              "another key: entered from the start, and no match");
    }
    testCase(
      "RP2350: a chip locked by a debug key - CSW.DeviceEn 0, the core's memory refused until the "
      "key is entered");
    {
        Bench                  b;
        Rp2350::DebugKey const key{0x0001, 0x0203, 0x0405, 0x0607, 0x0809, 0x0A0B, 0x0C0D, 0x0E0F};
        b.rp.key          = key;
        b.rp.keyInstalled = true;
        b.port.enabled    = [&] { return b.rp.debugEnabled(); };
        auto enabled      = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && !*enabled, "locked: DeviceEn 0, read through the AP register");
        auto const refused = b.cpu.cpuid();
        check(!refused && refused.error() == Error::accessFault,
              "a memory read: refused by the access port");
        auto wrong = key;
        wrong[7]   = 0x8E0F;   // the last bit pushed differs
        check(Rp2350::enterDebugKey(b.dap, wrong).has_value(), "another key entered");
        enabled = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && !*enabled, "still locked");
        check(Rp2350::enterDebugKey(b.dap, key).has_value(), "its key entered");
        enabled = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && *enabled, "open: DeviceEn 1");
        auto const id = b.cpu.cpuid();
        check(id.has_value() && *id == b.core.cpuid, "and the core's memory answers");
        check(!b.port.cswDamaged, "CSW written back as found, its read-only DeviceEn aside");
        b.rp.powerOn();
        enabled = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && !*enabled, "a power-on locks it again");
    }
    testCase(
      "RP2350: Secure debug locked - key 6 of keys 5 and 6 entered, or SECURE_DEBUG_DISABLE: "
      "DeviceEn 1, SDeviceEn 0, the Secure accesses refused");
    {
        Bench                  b;
        Rp2350::DebugKey const key5{0x0001, 0x0203, 0x0405, 0x0607, 0x0809, 0x0A0B, 0x0C0D, 0x0E0F};
        Rp2350::DebugKey const key6{0x1001, 0x1203, 0x1405, 0x1607, 0x1809, 0x1A0B, 0x1C0D, 0x1E0F};
        b.rp.key             = key5;
        b.rp.keyInstalled    = true;
        b.rp.nonSecureKey    = key6;
        b.port.enabled       = [&] { return b.rp.debugEnabled(); };
        b.port.secureEnabled = [&] { return b.rp.secureDebugEnabled(); };
        check(Rp2350::enterDebugKey(b.dap, key6).has_value(), "key 6 entered");
        auto const csw = b.dap.readAp(Rp2350::Ap::core0 + Kvasir::Swd::MemApRegister::csw);
        check(csw.has_value() && (*csw & Kvasir::Swd::MemApRegister::Csw::deviceEn) != 0
                && (*csw & Kvasir::Swd::MemApRegister::Csw::sDeviceEn) == 0,
              "DeviceEn 1, SDeviceEn 0");
        auto enabled = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && !*enabled, "not enabled for the Secure accesses it makes");
        auto const refused = b.cpu.cpuid();
        check(!refused && refused.error() == Error::accessFault, "a memory read: refused");
        // "these bits must be set to 1 to generate Non-Secure bus accesses" (datasheet 3.5.9.1, Note)
        auto changed = Rp2350::matchSecurity(b.dap, Rp2350::Ap::core0);
        check(changed.has_value() && *changed, "matchSecurity: HNONSEC set");
        b.memory.forget();
        enabled = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && *enabled, "enabled for the Non-secure accesses it makes now");
        auto const nonSecure = b.cpu.cpuid();
        check(nonSecure.has_value() && *nonSecure == b.core.cpuid,
              "and the core's memory answers them");
        changed = Rp2350::matchSecurity(b.dap, Rp2350::Ap::core0);
        check(changed.has_value() && !*changed, "again: nothing to change");
        check(Rp2350::enterDebugKey(b.dap, key5).has_value(), "key 5 entered");
        changed = Rp2350::matchSecurity(b.dap, Rp2350::Ap::core0);
        check(changed.has_value() && *changed, "key 5: HNONSEC cleared, Secure accesses again");
        b.memory.forget();
        enabled = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && *enabled, "key 5: Secure too");
        auto const id = b.cpu.cpuid();
        check(id.has_value() && *id == b.core.cpuid, "and the core's memory answers");
        check(!b.port.cswDamaged, "CSW written back as found, its read-only bits aside");
        b.rp.secureDebugDisabled = true;
        enabled                  = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && !*enabled, "SECURE_DEBUG_DISABLE: not enabled, key 5 or not");
        changed = Rp2350::matchSecurity(b.dap, Rp2350::Ap::core0);
        check(changed.has_value() && *changed, "SECURE_DEBUG_DISABLE: HNONSEC set");
        b.memory.forget();
        auto const again = b.cpu.cpuid();
        check(again.has_value() && *again == b.core.cpuid,
              "the memory answers the Non-secure accesses");
    }
    {
        Bench b;
        b.rp.secureDebugDisabled = true;
        b.port.enabled           = [&] { return b.rp.debugEnabled(); };
        b.port.secureEnabled     = [&] { return b.rp.secureDebugEnabled(); };
        b.port.fixedCsw |= Rp2350::cswHNonSec;   // a port that makes Non-secure accesses
        auto const enabled = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && *enabled, "HNONSEC 1: its Non-secure accesses are permitted");
    }
    testCase("RP2350: a chip without a key - DeviceEn 1 with nothing entered");
    {
        Bench      b;
        auto const enabled = Rp2350::deviceEnabled(b.dap, Rp2350::Ap::core0);
        check(enabled.has_value() && *enabled, "open");
    }
}

void debugEnable() {
    using Kvasir::Swd::Release;
    testCase("halting debug enabled on a running core: no halt, no step, interrupts not masked");
    {
        Bench      b;
        auto const was = b.cpu.enableDebug();
        check(was.has_value() && (*was & Scs::Dhcsr::cDebugEn) == 0, "it found the bit clear");
        check(b.core.debugEnabled && !b.core.halted && !b.core.stepping && !b.core.maskingInts,
              "set, the core running on");
        checkEq(b.core.dhcsrWrites, 1, "one write");
        checkEq(b.core.unpredictableWrites, 0, "C_MASKINTS written 0 with it (D1.2.39)");
        auto const again = b.cpu.enableDebug();
        check(again.has_value() && (*again & Scs::Dhcsr::cDebugEn) != 0, "found set the next time");
        checkEq(b.core.dhcsrWrites, 1, "and not written again");
    }
    testCase(
      "a C_HALT that reads 1 while C_DEBUGEN is 0 (UNKNOWN) is not copied: the core is not halted");
    {
        Bench b;
        b.core.haltReadsUnknown = true;
        check(b.cpu.enableDebug().has_value(), "enabled");
        check(b.core.debugEnabled && !b.core.halted && !b.core.catchPending(), "running");
        auto const s = b.cpu.status();
        check(s.has_value() && !s->halted, "and says so");
    }
    testCase("a core somebody halted keeps its halt: a set bit is not written");
    {
        Bench b;
        check(b.cpu.halt().has_value() && b.core.halted, "halted");
        auto const writes = b.core.dhcsrWrites;
        auto const was    = b.cpu.enableDebug();
        check(was.has_value() && (*was & Scs::Dhcsr::sHalt) != 0, "found halted");
        check(b.core.halted, "still halted");
        checkEq(b.core.dhcsrWrites, writes, "no write");
    }
    testCase(
      "halting debug given back: cleared on a running core, a clear one left, a halted one left");
    {
        Bench b;
        check(b.cpu.enableDebug().has_value() && b.core.debugEnabled, "held");
        auto r = b.cpu.disableDebug();
        check(r.has_value() && *r == Release::cleared, "cleared");
        check(!b.core.debugEnabled && !b.core.halted, "the core runs without it");
        checkEq(b.core.unpredictableWrites, 0, "nothing UNPREDICTABLE");
        auto const writes = b.core.dhcsrWrites;
        r                 = b.cpu.disableDebug();
        check(r.has_value() && *r == Release::wasClear, "clear already");
        checkEq(b.core.dhcsrWrites, writes, "no write");
        check(b.cpu.halt().has_value(), "halted by somebody");
        r = b.cpu.disableDebug();
        check(r.has_value() && *r == Release::kept, "kept");
        check(b.core.halted && b.core.debugEnabled,
              "the halt stays: clearing C_DEBUGEN would end it");
        check(b.cpu.go().has_value(), "let go");
        b.core.stepping = true;
        r               = b.cpu.disableDebug();
        check(r.has_value() && *r == Release::kept && b.core.debugEnabled, "a stepping core: kept");
        b.core.stepping = false;
        checkEq(b.core.unpredictableWrites, 0, "still nothing UNPREDICTABLE");
    }
    testCase(
      "halting debug given back on a running core whose interrupts a debugger left masked: "
      "cleared, "
      "C_MASKINTS written as it stands (no change of it, so not UNPREDICTABLE), the core unmasked");
    {
        Bench b;
        check(b.cpu.enableDebug().has_value() && b.core.debugEnabled, "held");
        b.core.maskingInts = true;   // a guest's `cortex_m maskisr on`, resumed and gone
        check(b.core.interruptsMasked(), "masked while halting debug is on");
        auto const r = b.cpu.disableDebug();
        check(r.has_value() && *r == Release::cleared, "cleared");
        check(!b.core.debugEnabled && !b.core.halted, "the core runs without it");
        check(!b.core.interruptsMasked(),
              "C_MASKINTS ignored with C_DEBUGEN 0: interrupts taken again");
        checkEq(b.core.unpredictableWrites, 0, "nothing UNPREDICTABLE");
        check(b.cpu.enableDebug().has_value() && b.core.debugEnabled && !b.core.maskingInts,
              "set again: C_MASKINTS written 0 with it");
        checkEq(b.core.unpredictableWrites, 0, "still nothing UNPREDICTABLE");
    }
    testCase("a Cold reset clears it; enabled again behind it");
    {
        Bench b;
        check(b.cpu.enableDebug().has_value(), "held");
        b.core.coldReset();
        b.core.endReset();
        auto const s = b.cpu.status();
        check(s.has_value() && (s->dhcsr & Scs::Dhcsr::cDebugEn) == 0,
              "clear behind the Cold reset");
        check(b.cpu.takeResetSeen(), "the reset seen");
        auto const was = b.cpu.enableDebug();
        check(was.has_value() && (*was & Scs::Dhcsr::cDebugEn) == 0 && b.core.debugEnabled,
              "found clear, set again");
    }
    testCase(
      "the trace enable: set where clear, given back only where nothing uses the trace units");
    {
        Bench b;
        auto  set = b.cpu.enableTrace();
        check(set.has_value() && *set && (b.core.demcr & Scs::demcrTrcEna) != 0, "set by this");
        set = b.cpu.enableTrace();
        check(set.has_value() && !*set, "found set the next time");
        b.core.dwtCtrl = Scs::dwtCtrlCycCntEna;
        auto r         = b.cpu.disableTrace();
        check(r.has_value() && *r == Release::kept && (b.core.demcr & Scs::demcrTrcEna) != 0,
              "the cycle counter runs (a firmware's): kept");
        b.core.dwtCtrl = 0;
        b.core.itmTcr  = Scs::itmTcrItmEna;
        r              = b.cpu.disableTrace();
        check(r.has_value() && *r == Release::kept, "the ITM enabled: kept");
        b.core.itmTcr = 0;
        b.core.demcr |= Scs::demcrVcCoreReset;
        r = b.cpu.disableTrace();
        check(r.has_value() && *r == Release::cleared && (b.core.demcr & Scs::demcrTrcEna) == 0,
              "nothing uses them: cleared");
        check((b.core.demcr & Scs::demcrVcCoreReset) != 0, "DEMCR's other bits as they were");
        r = b.cpu.disableTrace();
        check(r.has_value() && *r == Release::wasClear, "clear already");
    }
}

// DHCSR.S_RESET_ST "clears to zero when read" (DDI0553B.y D1.2.39): a read that reached the core and whose value did
// not reach the host loses a reset. Every way to read DHCSR here, with one access after another outlasting the
// transfer behind it, and one transfer after another damaged on the line.
struct Way {
    char const* name;
    bool        halted;
    bool (*run)(Bench&);
};

constexpr std::array<Way, 7> waysToRead{
  Way{                                        "status()",false,                                   [](Bench& b) { return b.cpu.status().has_value(); }                                                                },
  Way{                                   "enableDebug()", false,                                     [](Bench& b) { return b.cpu.enableDebug().has_value(); }},
  Way{                                  "disableDebug()", false,                                    [](Bench& b) { return b.cpu.disableDebug().has_value(); }},
  Way{                                     "awaitHalt()",  true,                                      [](Bench& b) { return b.cpu.awaitHalt(4).has_value(); }},
  Way{                                 "readRegisters()",
      true,                                                                                       [](Bench& b) {
                                                                                       return b.cpu.readRegisters(std::array{CoreRegister::pc, CoreRegister::r0}).has_value();
                                                                                       }                                                          },
  Way{                                "writeRegisters()",
      true, [](Bench& b) { return b.cpu.writeRegisters(std::span{callRegisters}.first(2)).has_value(); }                                                     },
  Way{"a list of one look and a word (the probe's pass)", false,                                                                                              [](Bench& b) {
          std::array<std::byte, 4>                    look{};
          std::array<std::byte, 8>                    data{};
          std::array<Kvasir::Swd::MemAccess, 2> const list{
            Kvasir::Swd::MemAccess{                                                                                              .address      = Scs::dhcsr,
      .out          = look,
      .value        = 0,
      .clearsOnRead = true},
            Kvasir::Swd::MemAccess{                                                                                              .address = ramBase,                                                                                              .out = data,                                                                                       .value = 0}};
                                                                                       if(b.memory.batch(list) != 0) {
                                                                                       b.cpu.statusOf(std::bit_cast<std::uint32_t>(look));
                                                                                       return true;
                                                                                       }
                                                                                       return b.cpu.status().has_value();
                                                                                       }                                                                                             }
};

// A core reset from outside: halted at its vector again where the way needs a halted core.
void resetUnseen(Bench&     b,
                 Way const& way) {
    b.core.demcr = way.halted ? Scs::demcrVcCoreReset : 0U;
    check(b.cpu.status().has_value() && (!way.halted || b.cpu.halt().has_value()), "as it begins");
    static_cast<void>(b.cpu.takeResetSeen());
    b.core.reset();
}

void resetFlagKept() {
    testCase("a reset's flag survives an access that outlasts the transfer behind it");
    for(auto const& way : waysToRead) {
        unsigned lost     = 0;
        unsigned invented = 0;
        unsigned failed   = 0;
        unsigned met      = 0;
        unsigned late     = 0;
        for(unsigned time : {40U, 60U, 200U, 600U}) {
            for(unsigned slow = 0; slow != 60; ++slow) {
                Bench b;
                resetUnseen(b, way);
                unsigned access       = 0;
                b.target.accessTimeOf = [&] { return access++ == slow ? time : 0U; };
                auto const waits      = b.target.waits;
                auto const before     = b.dap.counters().lateFetches;
                if(!way.run(b)) { ++failed; }
                b.target.accessTimeOf = {};
                if(b.target.waits != waits) { ++met; }
                if(b.dap.counters().lateFetches != before) { ++late; }
                if(!b.cpu.takeResetSeen()) { ++lost; }
                check(b.cpu.status().has_value(), "the port goes on");
                if(b.cpu.takeResetSeen()) { ++invented; }
                check(b.target.orunDetect && !b.target.stickyOrun,
                      "overrun detection on again, no flag left");
                checkEq(b.target.protocolErrors, 0U, "no protocol error");
            }
        }
        check(met != 0 && late != 0, way.name);
        checkEq(failed, 0U, way.name);
        checkEq(lost, 0U, way.name);
        checkEq(invented, 0U, way.name);
    }

    testCase(
      "a reset's flag survives a WAIT to any request, the switches of overrun detection among "
      "them");
    for(auto const& way : waysToRead) {
        unsigned lost   = 0;
        unsigned failed = 0;
        for(std::size_t n = 0; n != 60; ++n) {
            Bench b;
            resetUnseen(b, way);
            b.target.refuseRequest = n;
            if(!way.run(b)) { ++failed; }
            b.target.refuseRequest.reset();
            check(b.target.orunDetect && !b.target.stickyOrun,
                  "overrun detection on again, no flag left");
            check(b.cpu.status().has_value(), "the port goes on");
            if(!b.cpu.takeResetSeen()) { ++lost; }
        }
        checkEq(failed, 0U, way.name);
        checkEq(lost, 0U, way.name);
    }

    testCase(
      "a target whose every access is slow: the flag there, and the port fast again behind it");
    for(auto const& way : waysToRead) {
        for(unsigned time : {40U, 100U, 400U}) {
            Bench b;
            resetUnseen(b, way);
            b.target.accessTime = time;
            check(way.run(b) && b.cpu.takeResetSeen(), way.name);
            b.target.accessTime = 0;
            check(b.cpu.status().has_value() && !b.cpu.takeResetSeen(), "once");
        }
    }

    testCase(
      "a reset's flag survives data damaged on the line, and a request the port did not take");
    for(auto const& way : waysToRead) {
        unsigned lostToParity  = 0;
        unsigned lostToSilence = 0;
        unsigned damaged       = 0;
        unsigned silent        = 0;
        for(std::size_t n = 0; n != 60; ++n) {
            {
                Bench b;
                resetUnseen(b, way);
                auto const errors   = b.dap.counters().parityErrors;
                b.target.damageRead = n;
                static_cast<void>(way.run(b));
                b.target.damageRead.reset();
                if(b.dap.counters().parityErrors != errors) { ++damaged; }
                check(b.cpu.status().has_value(), "the port goes on");
                if(!b.cpu.takeResetSeen()) { ++lostToParity; }
            }
            {
                Bench b;
                resetUnseen(b, way);
                auto const errors    = b.dap.counters().noAnswers;
                b.target.loseRequest = n;
                static_cast<void>(way.run(b));
                b.target.loseRequest.reset();
                if(b.dap.counters().noAnswers != errors) { ++silent; }
                check(b.cpu.status().has_value(), "the port goes on");
                if(!b.cpu.takeResetSeen()) { ++lostToSilence; }
            }
        }
        check(damaged != 0 && silent != 0, way.name);
        checkEq(lostToParity, 0U, way.name);
        checkEq(lostToSilence, 0U, way.name);
    }
}

}   // namespace

int main() {
    resetFlagKept();
    debugEnable();
    haltAndGo();
    registers();
    registerLists();
    resets();
    breakpointsAndSamples();
    rp2350();
    return Kvasir::Test::finish();
}

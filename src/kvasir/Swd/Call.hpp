#pragma once
// A routine of the target's own code (a boot ROM's flash routine, say) called from the debugger: arguments in R0-R3,
// a return address at which the core halts, a stack in the target's RAM, and the wait for the return. Armv8-M
// Architecture Reference Manual (DDI 0553B.y); Armv6-M and Armv7-M have the same registers and instructions.
//
//   - The return: LR holds the address of a BKPT instruction in the target's RAM, Thumb bit set. "Breakpoint causes a
//     DebugMonitor exception or a debug halt to occur depending on the configuration of the debug support" (C2.4.25):
//     with DHCSR.C_DEBUGEN set the core halts on it, and that the PC it halted at is the BKPT's tells a return from any
//     other halt. A BKPT that cannot halt escalates to HardFault (rule RDVCR): the core never halts there, and the
//     wait ends in Error::timeout. Rejected: an FPB comparator on the return address - it costs one of the target's
//     breakpoints and its own set-up and clean-up, and the caller has RAM for the stack anyway.
//   - The registers go in through DCRSR/DCRDR (D1.2.34): R0-R3, LR, the main stack pointer (SP_main of the current
//     Security state, "accessible only when privileged debug is permitted"), XPSR and the DebugReturnAddress. XPSR is
//     written as EPSR.T alone: a core halted inside an IT block or with flags set starts the routine with neither,
//     and a cleared T bit would fault at the first instruction ("the EPSR.T bit has a value of 0", INVSTATE). The
//     entry point's own bit 0 is not a valid instruction address bit: it is cleared on the way into the PC.
//   - What the routine needs besides - interrupts kept out (PRIMASK), the stack limit, a security state, clocks - is
//     the target driver's: it is set once, not before every call (CallFrame's comment).
//   - The wait is a number of DHCSR polls: this library has no clock (CortexM.hpp) - or a caller's predicate asked
//     before every poll, for a caller that bounds it by its own clock. A routine that runs longer, or one that never
//     returns, leaves the core running; the caller resets the target or calls again after its own halt.
#include "CortexM.hpp"
#include "Dap.hpp"

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>

namespace Kvasir { namespace Swd {

    /// Thumb encodings the debugger puts into the target's RAM (C2.4.25 BKPT T1, C2.4.19 B T2).
    namespace Thumb {
        inline constexpr std::uint16_t bkpt = 0xBE00;   // BKPT #0: 1011 1110 imm8
        /// B to itself: 11100 imm11, the target "PC plus 4" (rule RJPCB) + SignExtend(imm11:'0') = -4, imm11 0x7FE.
        inline constexpr std::uint16_t branchToSelf = 0xE7FE;
        inline constexpr std::uint32_t epsrT        = 1U << 24U;   // XPSR's T bit
    }   // namespace Thumb

    /// What the routine runs on, in the target's RAM, set aside by the caller: `returnTo` holds a BKPT (Thumb::bkpt,
    /// halfword aligned), `stackTop` is the first byte above the stack (8-byte aligned, as the procedure call standard
    /// wants it at a public interface). The routine's frame grows below it and must not reach anything the caller keeps
    /// there.
    struct CallFrame {
        std::uint32_t returnTo{};
        std::uint32_t stackTop{};
    };

    /// At most four arguments: R0-R3.
    inline constexpr std::size_t maxCallArguments = 4;

    /// The routine at `entry` (its address, bit 0 the Thumb bit or not) started on a halted core with `arguments` in
    /// R0.. (the other argument registers keep what they held). Error::timeout: the core does not halt / is not
    /// halted; Error::unsupported: more than four arguments.
    template<typename C>
    Result<void> startCall(C&                             cpu,
                           CallFrame const&               frame,
                           std::uint32_t                  entry,
                           std::span<std::uint32_t const> arguments) {
        if(arguments.size() > maxCallArguments) { return std::unexpected{Error::unsupported}; }
        auto const s = cpu.status();
        if(!s) { return std::unexpected{s.error()}; }
        if(!s->halted) { return std::unexpected{Error::timeout}; }
        static constexpr std::array<CoreRegister, maxCallArguments> argumentRegister{
          CoreRegister::r0,
          CoreRegister::r1,
          CoreRegister::r2,
          CoreRegister::r3};
        std::array<RegisterWrite, maxCallArguments + 4> writes{};
        std::size_t                                     count = 0;
        for(std::uint32_t const argument : arguments) {
            writes[count] = {.which = argumentRegister[count], .value = argument};
            ++count;
        }
        for(auto const& write :
            {
              RegisterWrite{  .which = CoreRegister::lr, .value = frame.returnTo | 1U},
              RegisterWrite{ .which = CoreRegister::msp,      .value = frame.stackTop},
              RegisterWrite{.which = CoreRegister::xpsr,        .value = Thumb::epsrT},
              RegisterWrite{  .which = CoreRegister::pc,         .value = entry & ~1U}
        })
        {
            writes[count] = write;
            ++count;
        }
        if(auto const r = cpu.writeRegisters(std::span{writes}.first(count)); !r) { return r; }
        return cpu.go();
    }

    /// The wait for the routine's return: the core halted, at `frame.returnTo`, with DHCSR read as long as `going()`
    /// says so before each read. R0, the routine's result. Error::timeout: still running, or halted elsewhere (a
    /// fault's handler, another breakpoint).
    template<typename C,
             std::predicate Going>
    Result<std::uint32_t> finishCall(C&               cpu,
                                     CallFrame const& frame,
                                     Going            going) {
        if(auto const r = cpu.awaitHalt(going); !r) { return std::unexpected{r.error()}; }
        auto const read = cpu.readRegisters(std::array{CoreRegister::pc, CoreRegister::r0});
        if(!read) { return std::unexpected{read.error()}; }
        auto const [pc, r0] = *read;
        if(pc != (frame.returnTo & ~1U)) { return std::unexpected{Error::timeout}; }
        return r0;
    }

    /// The same within `polls` reads of DHCSR.
    template<typename C>
    Result<std::uint32_t> finishCall(C&               cpu,
                                     CallFrame const& frame,
                                     unsigned         polls) {
        return finishCall(cpu, frame, PollBudget{polls});
    }

    /// startCall() and finishCall() in one, the wait as long as `going()` says so.
    template<typename C,
             std::predicate Going>
    Result<std::uint32_t> call(C&                             cpu,
                               CallFrame const&               frame,
                               std::uint32_t                  entry,
                               std::span<std::uint32_t const> arguments,
                               Going                          going) {
        if(auto const r = startCall(cpu, frame, entry, arguments); !r) {
            return std::unexpected{r.error()};
        }
        return finishCall(cpu, frame, going);
    }

    /// The same within `polls` reads of DHCSR.
    template<typename C>
    Result<std::uint32_t> call(C&                             cpu,
                               CallFrame const&               frame,
                               std::uint32_t                  entry,
                               std::span<std::uint32_t const> arguments,
                               unsigned                       polls) {
        return call(cpu, frame, entry, arguments, PollBudget{polls});
    }

}}   // namespace Kvasir::Swd

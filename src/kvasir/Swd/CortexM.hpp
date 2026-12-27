#pragma once
// A Cortex-M processor through its memory access port: halt and go, the core registers, reset with and without a halt
// at the reset vector, the breakpoint unit cleared, the program counter sampled, halting debug and the trace enable held
// and given back. The registers are the Debug Control
// Block's and the System Control Block's of the Armv8-M Architecture Reference Manual (DDI 0553B.y, D1.2); Armv6-M and
// Armv7-M have the ones used here at the same addresses with the same bits.
//
// DHCSR.S_RESET_ST says "the PE has been reset since the last read of DHCSR": every read of DHCSR clears it. So DHCSR is
// read only here, and what it said about a reset is kept until somebody takes it (takeResetSeen()) - and every read of
// it here is one whose value a busy target does not lose (MemAp::readOnce, MemAccess::clearsOnRead): made again, it
// would show the bit clear and the reset unseen.
//
// There is no clock in this library: a wait is a number of polls, each a read through the debug port - or, where the
// caller has a clock, a predicate asked before every poll whether the wait goes on (PollBudget is the number as one).
#include "Dap.hpp"
#include "MemAp.hpp"

#include <array>
#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>

namespace Kvasir { namespace Swd {

    /// DCRSR.REGSEL (D1.2.34).
    enum class CoreRegister : std::uint8_t {
        r0      = 0,
        r1      = 1,
        r2      = 2,
        r3      = 3,
        r4      = 4,
        r5      = 5,
        r6      = 6,
        r7      = 7,
        r8      = 8,
        r9      = 9,
        r10     = 10,
        r11     = 11,
        r12     = 12,
        sp      = 13,   // the current stack pointer
        lr      = 14,
        pc      = 15,   // DebugReturnAddress: where the core goes on
        xpsr    = 16,
        msp     = 17,
        psp     = 18,
        control = 20,   // {CONTROL, FAULTMASK, BASEPRI, PRIMASK}, a byte each
        mspLimitSecure = 28   // MSPLIM_S, with the Security Extension: "accessible only when DHCSR.S_SDE == 1"
    };

    /// The addresses and bits used here (D1.1: the System Control Space; D1.2: the registers).
    namespace Scs {
        inline constexpr std::uint32_t cpuid   = 0xE000'ED00;   // D1.2.16
        inline constexpr std::uint32_t aircr   = 0xE000'ED0C;   // D1.2.3
        inline constexpr std::uint32_t dfsr    = 0xE000'ED30;   // D1.2.38
        inline constexpr std::uint32_t dhcsr   = 0xE000'EDF0;   // D1.2.39
        inline constexpr std::uint32_t dcrsr   = 0xE000'EDF4;   // D1.2.34
        inline constexpr std::uint32_t dcrdr   = 0xE000'EDF8;   // D1.2.33
        inline constexpr std::uint32_t demcr   = 0xE000'EDFC;   // D1.2.37
        inline constexpr std::uint32_t dscsr   = 0xE000'EE08;   // D1.2.51 (Security Extension)
        inline constexpr std::uint32_t dwtPcsr = 0xE000'101C;   // D1.2.68
        inline constexpr std::uint32_t dwtCtrl = 0xE000'1000;   // D1.2.58
        inline constexpr std::uint32_t itmTcr  = 0xE000'0E80;   // D1.2.160
        inline constexpr std::uint32_t fpCtrl  = 0xE000'2000;   // D1.2.109
        inline constexpr std::uint32_t fpComp0 = 0xE000'2008;   // D1.1.5: FP_COMPn

        namespace Dhcsr {
            inline constexpr std::uint32_t dbgKey
              = 0xA05FU << 16U;   // "a debugger must write 0xA05F to this field"
            inline constexpr std::uint32_t cDebugEn  = 1U << 0U;
            inline constexpr std::uint32_t cHalt     = 1U << 1U;
            inline constexpr std::uint32_t cStep     = 1U << 2U;
            inline constexpr std::uint32_t cMaskInts = 1U << 3U;
            inline constexpr std::uint32_t sRegRdy   = 1U << 16U;
            inline constexpr std::uint32_t sHalt     = 1U << 17U;
            inline constexpr std::uint32_t sSleep    = 1U << 18U;
            inline constexpr std::uint32_t sLockup   = 1U << 19U;
            inline constexpr std::uint32_t sSde      = 1U << 20U;   // Secure invasive debug allowed
            inline constexpr std::uint32_t sRetireSt
              = 1U << 24U;   // instructions retired since the last read
            inline constexpr std::uint32_t sResetSt = 1U << 25U;
        }   // namespace Dhcsr

        inline constexpr std::uint32_t dcrsrWrite       = 1U << 16U;   // DCRSR.REGWnR
        inline constexpr std::uint32_t dscsrCds         = 1U << 16U;   // "Current domain Secure"
        inline constexpr std::uint32_t demcrVcCoreReset = 1U << 0U;
        /// DEMCR.VC_MMERR (bit 4) .. VC_SFERR (bit 11): the faults' vector catches (D1.2.37).
        inline constexpr std::uint32_t demcrVcFaults = 0xFF0U;
        /// XPSR.Exception (IPSR, bits [8:0]): the exception being handled, 0 in Thread mode (D1.2.142, D1.2.273).
        inline constexpr std::uint32_t ipsrMask    = 0x1FFU;
        inline constexpr std::uint32_t dfsrVcatch  = 1U
                                                  << 3U;   // D1.2.38, a vector catch halted the core
        inline constexpr std::uint32_t demcrTrcEna = 1U << 24U;
        /// DWT_CTRL's enables (D1.2.58): CYCCNTENA (bit 0), PCSAMPLENA (12), EXCTRCENA (16), CPIEVTENA .. CYCEVTENA
        /// (17 .. 22) - each a use of the DWT that needs DEMCR.TRCENA ("global enable for all DWT, PMU, and ITM
        /// features", D1.2.37).
        inline constexpr std::uint32_t dwtCtrlCycCntEna = 1U << 0U;
        inline constexpr std::uint32_t dwtCtrlEnables
          = dwtCtrlCycCntEna | (1U << 12U) | (1U << 16U) | (0x3FU << 17U);
        inline constexpr std::uint32_t itmTcrItmEna = 1U << 0U;   // D1.2.160
        inline constexpr std::uint32_t aircrSysResetReq
          = (0x05FAU << 16U) | (1U << 2U);   // with VECTKEY
        inline constexpr std::uint32_t fpCtrlEnable = 1U << 0U;
        inline constexpr std::uint32_t fpCtrlKey    = 1U << 1U;

        /// FP_CTRL.NUM_CODE, bits [14:12,7:4]: the instruction address comparators.
        constexpr unsigned breakpointCount(std::uint32_t fpCtrlValue) {
            return ((fpCtrlValue >> 4U) & 0xFU) | (((fpCtrlValue >> 12U) & 0x7U) << 4U);
        }
    }   // namespace Scs

    /// What DHCSR said at its last read.
    struct CoreStatus {
        bool          halted{};
        bool          sleeping{};
        bool          lockedUp{};
        std::uint32_t dhcsr{};
    };

    /// One core register and what goes into it (CortexM::writeRegisters()).
    struct RegisterWrite {
        CoreRegister  which{};
        std::uint32_t value{};
    };

    /// What giving back a debug enable did (CortexM::disableDebug, disableTrace).
    enum class Release : std::uint8_t {
        cleared,    // it was set: cleared now
        wasClear,   // nothing to give back
        kept        // left set: something depends on it (a halted core, a trace unit in use)
    };

    /// A wait's go-on predicate of `polls` polls: true that many times, then false.
    class PollBudget {
    public:
        explicit constexpr PollBudget(unsigned polls) : left_{polls} {}

        constexpr bool operator()() {
            if(left_ == 0) { return false; }
            --left_;
            return true;
        }

    private:
        unsigned left_;
    };

    template<typename M>
    class CortexM {
    public:
        static constexpr unsigned haltPolls     = 200;
        static constexpr unsigned registerPolls = 200;
        static constexpr unsigned resetPolls    = 2000;
        /// Tries of the vector catch's restore behind a reset (resetBy).
        static constexpr unsigned restoreAttempts = 3;
        static constexpr unsigned maxBreakpoints  = 127;
        /// The most registers of one writeRegisters() or readRegisters().
        static constexpr std::size_t registersAtOnce = 8;

        /// `memory`: the core's memory access port (a MemAp).
        explicit constexpr CortexM(M& memory) : memory_{memory} {}

        Result<CoreStatus> status() {
            return readDhcsr().transform([](std::uint32_t dhcsr) { return statusIn(dhcsr); });
        }

        /// status() for a DHCSR of this core that the caller read itself (as one word of a list it had to read
        /// anyway, with MemAccess::clearsOnRead): the reset bit that read cleared in the core is this class's to report (takeResetSeen()).
        constexpr CoreStatus statusOf(std::uint32_t dhcsr) {
            looked(dhcsr);
            return statusIn(dhcsr);
        }

        /// Whether the core was reset since this was asked last. Call status() to learn of one.
        ///
        /// One reset is reported once, however many reads showed S_RESET_ST for it: while a core is held in its reset
        /// a read does not clear the bit for good, so reads that show it one behind the other are one reset - until
        /// one shows it clear, which no read in a reset does. Two resets with no such read between them are one here,
        /// as two with no read at all between them are for the core ("at least one reset since last DHCSR read",
        /// DDI0553B.y D1.2.39).
        [[nodiscard]] constexpr bool takeResetSeen() {
            bool const seen = resetSeen_;
            resetSeen_      = false;
            return seen;
        }

        /// Whether any read of DHCSR since this was asked last showed S_RESET_ST, the first of a reset or a later one:
        /// what was read of the target since is not to be believed.
        [[nodiscard]] constexpr bool takeResetShown() {
            bool const shown = resetShown_;
            resetShown_      = false;
            return shown;
        }

        /// The last read of DHCSR showed S_RESET_ST: the core may be in that reset still. One more read says whether
        /// it is - and lets the next reset be told from this one.
        [[nodiscard]] constexpr bool mayBeInReset() const { return inReset_; }

        /// The core is not looked at any more: the next read that shows S_RESET_ST is a reset of its own.
        constexpr void lookedAway() { inReset_ = false; }

        Result<std::uint32_t> cpuid() { return memory_.read32(Scs::cpuid); }

        /// The core stopped: Error::timeout if it does not within haltPolls reads.
        Result<void> halt() {
            if(auto const r
               = memory_.write32(Scs::dhcsr,
                                 Scs::Dhcsr::dbgKey | Scs::Dhcsr::cHalt | Scs::Dhcsr::cDebugEn);
               !r)
            {
                return r;
            }
            return until(PollBudget{haltPolls}, Scs::Dhcsr::sHalt);
        }

        /// The core running again, halting debug still enabled.
        Result<void> go() {
            return memory_.write32(Scs::dhcsr, Scs::Dhcsr::dbgKey | Scs::Dhcsr::cDebugEn);
        }

        /// Core registers of a halted core, in the order of `which` (the transfer through DCRSR and DCRDR).
        /// Error::timeout: the core runs, or a transfer does not get done.
        ///
        /// As one list (MemAp::batch()), with a read of DHCSR behind every DCRSR write that shows the transfer done
        /// (S_REGRDY, D1.2.34): a processor makes it in a few of its cycles, long before the debug port gets to the
        /// next access. A list in which one of them was not done yet, or that the target did not take whole, is worth
        /// nothing - a DCRDR read then is UNKNOWN, a write behind it UNPREDICTABLE (RVLVD) -, so the registers are
        /// then transferred again one at a time, each waited for; a register read or written twice is the same.
        template<std::size_t Count>
            requires(Count != 0 && Count <= registersAtOnce)
        Result<std::array<std::uint32_t,
                          Count>>
        readRegisters(std::array<CoreRegister,
                                 Count> const& which) {
            std::array<std::array<std::byte, 4>, Count> looks{};
            std::array<std::array<std::byte, 4>, Count> values{};
            std::array<MemAccess, 3 * Count>            list{};
            for(std::size_t i = 0; i != Count; ++i) {
                list[3 * i]
                  = MemAccess{.address = Scs::dcrsr, .value = static_cast<std::uint32_t>(which[i])};
                list[(3 * i) + 1]
                  = MemAccess{.address = Scs::dhcsr, .out = looks[i], .clearsOnRead = true};
                list[(3 * i) + 2] = MemAccess{.address = Scs::dcrdr, .out = values[i]};
            }
            std::array<std::uint32_t, Count> read{};
            switch(transferred(list, looks)) {
            case Transferred::all:
                for(std::size_t i = 0; i != Count; ++i) { read[i] = wordOf(values[i]); }
                return read;
            case Transferred::running: return std::unexpected{Error::timeout};
            case Transferred::unknown: break;
            }
            settleTransfer();
            for(std::size_t i = 0; i != Count; ++i) {
                if(auto const r = memory_.write32(Scs::dcrsr, static_cast<std::uint32_t>(which[i]));
                   !r)
                {
                    return std::unexpected{r.error()};
                }
                if(auto const r = awaitTransfer(); !r) { return std::unexpected{r.error()}; }
                auto const value = memory_.read32(Scs::dcrdr);
                if(!value) { return std::unexpected{value.error()}; }
                read[i] = *value;
            }
            return read;
        }

        /// Core registers of a halted core written, in the order of `writes`, as readRegisters() reads them.
        /// Error::unsupported: more than registersAtOnce.
        Result<void> writeRegisters(std::span<RegisterWrite const> writes) {
            if(writes.size() > registersAtOnce) { return std::unexpected{Error::unsupported}; }
            if(writes.empty()) { return {}; }
            std::array<std::array<std::byte, 4>, registersAtOnce> looks{};
            std::array<MemAccess, 3 * registersAtOnce>            list{};
            for(std::size_t i = 0; i != writes.size(); ++i) {
                list[3 * i] = MemAccess{.address = Scs::dcrdr, .value = writes[i].value};
                list[(3 * i) + 1]
                  = MemAccess{.address = Scs::dcrsr, .value = selectsWrite(writes[i].which)};
                list[(3 * i) + 2]
                  = MemAccess{.address = Scs::dhcsr, .out = looks[i], .clearsOnRead = true};
            }
            switch(transferred(std::span<MemAccess const>{list}.first(3 * writes.size()),
                               std::span{looks}.first(writes.size())))
            {
            case Transferred::all:     return {};
            case Transferred::running: return std::unexpected{Error::timeout};
            case Transferred::unknown: break;
            }
            settleTransfer();
            for(auto const& write : writes) {
                if(auto const r = memory_.write32(Scs::dcrdr, write.value); !r) { return r; }
                if(auto const r = memory_.write32(Scs::dcrsr, selectsWrite(write.which)); !r) {
                    return r;
                }
                if(auto const r = awaitTransfer(); !r) { return r; }
            }
            return {};
        }

        /// One of them.
        Result<std::uint32_t> readRegister(CoreRegister which) {
            return readRegisters(std::array{which}).transform([](auto const& read) {
                return read[0];
            });
        }

        Result<void> writeRegister(CoreRegister  which,
                                   std::uint32_t value) {
            return writeRegisters(std::array{
              RegisterWrite{.which = which, .value = value}
            });
        }

        /// AIRCR.SYSRESETREQ. With `haltAtVector` the core stops before its first instruction (DEMCR.VC_CORERESET,
        /// put back as it was afterwards). While the reset lasts the port may not answer or the access may fail: such a poll
        /// just counts. What the memory access port was set up for is forgotten. How the reset is known: resetBy.
        Result<void> reset(bool haltAtVector) {
            return resetBy([this] { return memory_.write32(Scs::aircr, Scs::aircrSysResetReq); },
                           haltAtVector,
                           resetPolls);
        }

        /// A reset `trigger()` makes - SYSRESETREQ, or a chip's own reset (its watchdog) - and the wait for it: DHCSR
        /// polled `polls` times at most, with what the memory access port believed forgotten before each, until it
        /// shows the reset, and with `haltAtVector` the core halted at the vector. A reset flag from before the trigger
        /// is kept for takeResetSeen() and does not count as this reset.
        template<typename Trigger>
        Result<void> resetBy(Trigger  trigger,
                             bool     haltAtVector,
                             unsigned polls) {
            return resetBy(trigger, haltAtVector, PollBudget{polls});
        }

        /// The same, DHCSR polled as long as `going()` says so before each poll.
        ///
        /// How the reset is known: DHCSR.S_RESET_ST, or the core held at its vector by the vector catch, which is
        /// always armed for the reset (DEMCR.VC_CORERESET, DFSR.VCATCH cleared before the trigger; both reset by a
        /// Cold reset only, D1.2.37, D1.2.38) - without `haltAtVector` the core is let go from the vector again. The
        /// flag alone is no proof: "this bit clears to zero when read" (D1.2.39), and a read that falls into the reset
        /// can clear it unseen (seen on an RP2350, whose SYSRESETREQ resets the core alone); a core that then runs never
        /// sets it again. A core held at the vector shows the reset whatever DHCSR showed; one whose debug state the
        /// reset took (no catch then) is known by the flag as before.
        ///
        /// What another debugger set is left as it was: VC_CORERESET goes back to what it was before (one this left set
        /// itself, behind a restore that failed, counts as not set), and a catch that was armed before is the other
        /// debugger's - the core stays where it holds it, at the vector, `haltAtVector` or not. DFSR.VCATCH is set by
        /// every vector catch (D1.2.38): with a fault's catch armed beside it (DEMCR.VC_HARDERR .. VC_SFERR) a halt
        /// with VCATCH is this reset's only in Thread mode, IPSR 0 - a fault's catch halts "before executing the first
        /// instruction of the exception handler" (B13.4.3, RPBVX). The restore is tried restoreAttempts times; the core
        /// is let go whether it succeeded or not, and its error comes back behind that.
        template<typename Trigger,
                 std::predicate Going>
        Result<void> resetBy(Trigger trigger,
                             bool    haltAtVector,
                             Going   going) {
            auto const was = status();   // an earlier reset's flag: kept
            if(!was) { return std::unexpected{was.error()}; }
            // halting debug on, as the vector catch needs it; a halt asked for is kept: a halted core is not let go
            // before the reset by this write. C_HALT reads UNKNOWN while C_DEBUGEN is 0 (D1.2.39): kept only from a
            // DHCSR whose C_DEBUGEN is 1, or the write could halt a core that runs
            std::uint32_t const halt
              = (was->dhcsr & Scs::Dhcsr::cDebugEn) != 0 ? was->dhcsr & Scs::Dhcsr::cHalt : 0U;
            if(auto const r
               = memory_.write32(Scs::dhcsr, Scs::Dhcsr::dbgKey | Scs::Dhcsr::cDebugEn | halt);
               !r)
            {
                return r;
            }
            auto const demcr = memory_.read32(Scs::demcr);
            if(!demcr) { return std::unexpected{demcr.error()}; }
            bool const          theirs       = (*demcr & Scs::demcrVcCoreReset) != 0
                                            && !catchLeftArmed_;   // another debugger's catch
            std::uint32_t const faultCatches = *demcr & Scs::demcrVcFaults;
            if(auto const r = memory_.write32(Scs::demcr, *demcr | Scs::demcrVcCoreReset); !r) {
                return r;
            }
            // write-one-to-clear: set from here on, it is this reset's catch
            if(auto const r = memory_.write32(Scs::dfsr, Scs::dfsrVcatch); !r) { return r; }
            // busy: the write was taken and its access did not end (Dap::writeAp) - as the reset it makes can do to it
            if(Result<void> const r = trigger(); !r && r.error() != Error::busy) { return r; }
            bool const before = resetSeen_;
            resetSeen_        = false;
            inReset_          = false;   // what shows from here on is this reset
            bool done         = false;
            bool caught       = false;   // held at the vector by the catch
            while(!done && going()) {
                memory_.forget();
                auto const s = status();
                if(!s) { continue; }
                if(s->halted && !caught) { caught = atVector(faultCatches).value_or(false); }
                done = haltAtVector ? s->halted && (resetSeen_ || caught) : resetSeen_ || caught;
            }
            resetSeen_                  = resetSeen_ || caught || before;
            Result<void> const restored = theirs ? Result<void>{} : disarmCatch();
            if(!done) { return std::unexpected{Error::timeout}; }
            if(haltAtVector || theirs) { return restored; }
            // The flag may come before the catch holds the core: until it is held (let go then) or runs (S_RETIRE_ST:
            // its debug state went with the reset, no catch) - a core still in its reset does neither. Halted by
            // something else (a fault's catch armed beside it): it ran, the reset is over.
            bool settled = false;
            while(!caught && !settled && going()) {
                memory_.forget();
                auto const s = status();
                if(!s) { continue; }
                if(!s->halted) {
                    settled = (s->dhcsr & Scs::Dhcsr::sRetireSt) != 0 || s->sleeping || s->lockedUp;
                    continue;
                }
                auto const ours = atVector(faultCatches);
                if(!ours) { continue; }
                caught  = *ours;
                settled = !*ours;
            }
            if(caught) {
                auto const let = go();
                if(!restored) { return restored; }
                return let;
            }
            if(!settled) { return std::unexpected{Error::timeout}; }
            return restored;
        }

        /// The core halted by itself (a BKPT, a breakpoint, a vector catch): DHCSR polled `polls` times at most.
        Result<void> awaitHalt(unsigned polls) {
            return until(PollBudget{polls}, Scs::Dhcsr::sHalt);
        }

        /// The same, DHCSR polled as long as `going()` says so before each poll.
        template<std::predicate Going>
        Result<void> awaitHalt(Going going) {
            return until(going, Scs::Dhcsr::sHalt);
        }

        /// Every instruction address comparator of the breakpoint unit cleared.
        Result<void> clearBreakpoints() {
            auto const control = memory_.read32(Scs::fpCtrl);
            if(!control) { return std::unexpected{control.error()}; }
            std::array<std::uint32_t, maxBreakpoints> const zeros{};
            return memory_.write(Scs::fpComp0,
                                 std::span{zeros}.first(Scs::breakpointCount(*control)));
        }

        /// Halting debug enabled (DHCSR.C_DEBUGEN) while the core goes on as it is: DHCSR read, and only where C_DEBUGEN
        /// reads 0, DBGKEY | C_DEBUGEN written - C_HALT, C_STEP and C_MASKINTS 0 with it: a debugger that sets C_DEBUGEN
        /// "must also write 0 to the C_MASKINTS bit", and while it was 0 "the PE behaves as if DHCSR.{C_MASKINTS,
        /// C_STEP, C_HALT} are all set to 0" (D1.2.39) - the write neither halts nor steps the core. A DHCSR that reads
        /// it set is not written (its C_HALT may be somebody's halt). What DHCSR read before the write: the caller sees
        /// whether it was set already.
        Result<std::uint32_t> enableDebug() {
            auto const was = readDhcsr();
            if(!was || (*was & Scs::Dhcsr::cDebugEn) != 0) { return was; }
            if(auto const r
               = memory_.write32(Scs::dhcsr, Scs::Dhcsr::dbgKey | Scs::Dhcsr::cDebugEn);
               !r)
            {
                return std::unexpected{r.error()};
            }
            return was;
        }

        /// Halting debug disabled again, the core running on: DBGKEY written with C_DEBUGEN 0 and C_MASKINTS as it
        /// reads. A write that changes C_MASKINTS of a core that runs with C_DEBUGEN 1 is UNPREDICTABLE, one that keeps
        /// it is not, and with C_DEBUGEN 0 "the PE ignores this bit and behaves as if it is set to 0" (D1.2.39): a core
        /// whose interrupts a debugger left masked takes them again. Release::kept where something depends on it: a
        /// halted core (S_HALT or C_HALT - with C_DEBUGEN 0 "the PE behaves as if C_HALT is 0", the halt would end), or
        /// one stepping (a write that changes C_STEP of a core that runs is UNPREDICTABLE, D1.2.39; a stepping core is
        /// somebody's).
        Result<Release> disableDebug() {
            auto const was = readDhcsr();
            if(!was) { return std::unexpected{was.error()}; }
            if((*was & Scs::Dhcsr::cDebugEn) == 0) { return Release::wasClear; }
            if((*was & (Scs::Dhcsr::sHalt | Scs::Dhcsr::cHalt | Scs::Dhcsr::cStep)) != 0) {
                return Release::kept;
            }
            if(auto const r
               = memory_.write32(Scs::dhcsr, Scs::Dhcsr::dbgKey | (*was & Scs::Dhcsr::cMaskInts));
               !r)
            {
                return std::unexpected{r.error()};
            }
            return Release::cleared;
        }

        /// DEMCR.TRCENA: the DWT, and with it DWT_PCSR, enabled. True: it was clear, set by this.
        Result<bool> enableTrace() {
            auto const value = memory_.read32(Scs::demcr);
            if(!value) { return std::unexpected{value.error()}; }
            if((*value & Scs::demcrTrcEna) != 0) { return false; }
            if(auto const r = memory_.write32(Scs::demcr, *value | Scs::demcrTrcEna); !r) {
                return std::unexpected{r.error()};
            }
            return true;
        }

        /// DEMCR.TRCENA cleared again, DEMCR's other bits as they are - Release::kept where the trace units are in use
        /// (a firmware's cycle counter): any of DWT_CTRL's enables, or ITM_TCR.ITMENA.
        Result<Release> disableTrace() {
            auto const demcr = memory_.read32(Scs::demcr);
            if(!demcr) { return std::unexpected{demcr.error()}; }
            if((*demcr & Scs::demcrTrcEna) == 0) { return Release::wasClear; }
            auto const dwt = memory_.read32(Scs::dwtCtrl);
            if(!dwt) { return std::unexpected{dwt.error()}; }
            auto const itm = memory_.read32(Scs::itmTcr);
            if(!itm) { return std::unexpected{itm.error()}; }
            if((*dwt & Scs::dwtCtrlEnables) != 0 || (*itm & Scs::itmTcrItmEna) != 0) {
                return Release::kept;
            }
            if(auto const r = memory_.write32(Scs::demcr, *demcr & ~Scs::demcrTrcEna); !r) {
                return std::unexpected{r.error()};
            }
            return Release::cleared;
        }

        /// The program counter sampled out.size() times, as fast as the port reads it (0xFFFFFFFF: no sample - the
        /// core halted or asleep, or DEMCR.TRCENA 0: D1.2.68 and B14.2.10, rule RYPHZ).
        Result<void> samplePc(std::span<std::uint32_t> out) {
            return memory_.sample(Scs::dwtPcsr, out);
        }

        [[nodiscard]] constexpr M& memory() { return memory_; }

    private:
        // DHCSR, and what it says of a reset kept: the one place it is read.
        static constexpr CoreStatus statusIn(std::uint32_t dhcsr) {
            return CoreStatus{(dhcsr & Scs::Dhcsr::sHalt) != 0,
                              (dhcsr & Scs::Dhcsr::sSleep) != 0,
                              (dhcsr & Scs::Dhcsr::sLockup) != 0,
                              dhcsr};
        }

        // What a list of register transfers came to.
        enum class Transferred : std::uint8_t {
            all,       // every one done, the core halted
            running,   // the core was not halted: none of them happened
            unknown    // the list ended early, or looked before a transfer was done
        };

        // `list` carried out; `looks`: where its reads of DHCSR go, one a transfer.
        Transferred transferred(std::span<MemAccess const>     list,
                                std::span<std::array<std::byte,
                                                     4> const> looks) {
            bool const whole  = memory_.batch(list) == list.size();
            bool       ready  = true;
            bool       halted = true;
            for(auto const& look : looks) {
                // one that did not arrive reads 0: neither halted nor done, no reset
                CoreStatus const s = statusOf(wordOf(look));
                halted             = halted && s.halted;
                ready              = ready && (s.dhcsr & Scs::Dhcsr::sRegRdy) != 0;
            }
            if(!whole) { return Transferred::unknown; }
            if(!halted) { return Transferred::running; }
            return ready ? Transferred::all : Transferred::unknown;
        }

        [[nodiscard]] static constexpr std::uint32_t wordOf(std::array<std::byte,
                                                                       4> const& bytes) {
            static_assert(std::endian::native == std::endian::little,
                          "a word's bytes in memory are the target's: the lowest first");
            return std::bit_cast<std::uint32_t>(bytes);
        }

        [[nodiscard]] static constexpr std::uint32_t selectsWrite(CoreRegister which) {
            return Scs::dcrsrWrite | static_cast<std::uint32_t>(which);
        }

        // The register transfer under way done.
        Result<void> awaitTransfer() {
            return until(PollBudget{registerPolls}, Scs::Dhcsr::sRegRdy);
        }

        // What a list that ended early may have left under way, done before the next DCRDR or DCRSR write. No failure
        // when the flag does not come: with no transfer since the core halted it need not be set (entering Debug state
        // sets it on an Armv8-M only), and one that hangs shows in the transfers behind this.
        void settleTransfer() { [[maybe_unused]] auto const settled = awaitTransfer(); }

        Result<std::uint32_t> readDhcsr() {
            auto const value = memory_.readOnce(Scs::dhcsr);
            if(value) { looked(*value); }
            return value;
        }

        // What a read of DHCSR says of a reset (takeResetSeen()).
        constexpr void looked(std::uint32_t dhcsr) {
            bool const shown = (dhcsr & Scs::Dhcsr::sResetSt) != 0;
            if(shown && !inReset_) { resetSeen_ = true; }
            resetShown_ = resetShown_ || shown;
            inReset_    = shown;
        }

        // Polls DHCSR until `bit` is set, as long as `going()` says so before each poll.
        template<std::predicate Going>
        Result<void> until(Going         going,
                           std::uint32_t bit) {
            while(going()) {
                auto const value = readDhcsr();
                if(!value) { return std::unexpected{value.error()}; }
                if((*value & bit) != 0) { return {}; }
            }
            return std::unexpected{Error::timeout};
        }

        // A halted core held by this reset's catch: DFSR.VCATCH, and in Thread mode when a fault's catch is armed too
        // (resetBy).
        Result<bool> atVector(std::uint32_t faultCatches) {
            auto const dfsr = memory_.read32(Scs::dfsr);
            if(!dfsr) { return std::unexpected{dfsr.error()}; }
            if((*dfsr & Scs::dfsrVcatch) == 0) { return false; }
            if(faultCatches == 0) { return true; }
            auto const xpsr = readRegister(CoreRegister::xpsr);
            if(!xpsr) { return std::unexpected{xpsr.error()}; }
            return (*xpsr & Scs::ipsrMask) == 0;
        }

        // VC_CORERESET cleared again, as many tries as restoreAttempts; whether it is still set is kept (resetBy).
        Result<void> disarmCatch() {
            Result<void> r{};
            for(unsigned attempt = 0; attempt < restoreAttempts; ++attempt) {
                memory_.forget();
                r = modifyDemcr(0, Scs::demcrVcCoreReset);
                if(r) { break; }
            }
            catchLeftArmed_ = !r;
            return r;
        }

        Result<void> modifyDemcr(std::uint32_t set,
                                 std::uint32_t clear) {
            auto const value = memory_.read32(Scs::demcr);
            if(!value) { return std::unexpected{value.error()}; }
            return memory_.write32(Scs::demcr, (*value & ~clear) | set);
        }

        M&   memory_;
        bool resetSeen_{};    // takeResetSeen()
        bool resetShown_{};   // takeResetShown()
        bool inReset_{};      // mayBeInReset()
        bool
          catchLeftArmed_{};   // VC_CORERESET set by resetBy and not cleared again (its restore failed)
    };

}}   // namespace Kvasir::Swd

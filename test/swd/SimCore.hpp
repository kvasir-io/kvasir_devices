#pragma once
// What sits behind the simulated target's access ports (SimTarget.hpp) for the tests of CortexM.hpp and
// targets/Rp2350.hpp:
//   - Core: a Cortex-M as its memory access port sees it - memory, and the debug registers of the Armv8-M Architecture
//     Reference Manual (DDI 0553B.y, D1.2) with the behaviour a host must get right: DHCSR takes a write only with its
//     key and clears S_RESET_ST when read; a register transfer needs a halted core and shows in S_REGRDY some polls
//     later; SYSRESETREQ resets, halts at the vector under DEMCR.VC_CORERESET (DFSR.VCATCH set, write-one-to-clear),
//     and fails accesses while it lasts; a reset may lose its S_RESET_ST to a read (resetFlagLost); a Cold reset
//     (coldReset(): the chip's power-on, its RUN pin, its debug reset request) clears C_DEBUGEN, DEMCR, DWT_CTRL's
//     enables and ITM_TCR as well; a DHCSR write that changes C_STEP or C_MASKINTS where D1.2.39 calls it UNPREDICTABLE
//     is counted (unpredictableWrites);
//     what the core does when it runs is the business of whoever sits around it (onRun, onPoll, onReset: SimRp2350.hpp);
//   - RpAccessPort: the RP2350's own access port (datasheet 3.5.10): the rescue restart and the debug key.
#include "SimTarget.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <kvasir/Swd/CortexM.hpp>
#include <optional>
#include <utility>

namespace SwdSim {

/// What DHCSR.S_RESET_ST shows of a reset that lasts (holdInReset()): the manual says that a reset sets it and a
/// read clears it, not what it does while the reset goes on.
enum class ResetBit : std::uint8_t {
    again,       // at every read while the reset lasts, and at the first one behind it
    whileHeld,   // at every read while it lasts; behind it only where none was made in it
    once         // at one read, whatever the reset does behind that
};

class Core {
public:
    explicit Core(Ram& ram) : ram_{ram} {}

    // ---- what a test sets up
    unsigned      haltAfterPolls{};   // DHCSR reads until a requested halt shows
    unsigned      transferPolls{};    // DHCSR reads until a register transfer is done
    unsigned      resetAccesses{};    // accesses that fail while a reset lasts
    bool          sleeping{};
    bool          lockedUp{};
    std::uint32_t resetVector{0x1000'0201};
    std::uint32_t cpuid{0x411F'D210};
    unsigned      breakpoints{8};
    bool          secureDebug{true};    // DHCSR.S_SDE
    std::uint32_t dscsr{0x0001'0000};   // DSCSR: CDS, the core in Secure state
    /// A reset whose S_RESET_ST no read shows: a read that fell into the reset took it (seen on an RP2350's
    /// SYSRESETREQ; CortexM.hpp reset()).
    bool resetFlagLost{};
    /// DHCSR reads after a reset before the vector catch holds the core (the core still in its reset meanwhile: not
    /// halted, retiring nothing): S_RESET_ST shows before the halt does.
    unsigned vectorCatchPolls{};
    /// While the core is held in its reset the memory behind the port answers reads with 0 and takes no write, every
    /// access acknowledged, and holds its old content again behind it (seen on an RP2350 whose watchdog resets the
    /// memory's side of the chip too).
    bool zeroInReset{};
    /// AIRCR.SYSRESETREQ written and nothing happens.
    bool ignoresResetRequest{};
    /// DHCSR.C_HALT reads 1 while C_DEBUGEN is 0: "UNKNOWN" then (DDI0553B.y D1.2.39), what a host must not copy.
    bool haltReadsUnknown{};
    /// When set: an access to that word fails if it says so (the address; true: a write).
    std::function<bool(std::uint32_t, bool)> refuses{};

    /// The core let run from a halt (C_HALT cleared): what it does then, from its registers.
    std::function<void()> onRun{};
    /// Every read of DHCSR, before it is answered: the time that passes for a core that runs.
    std::function<void()> onPoll{};
    /// The end of every reset of the core (SYSRESETREQ, or a reset() of whoever sits around it).
    std::function<void()> onReset{};
    /// DWT_CYCCNT (DDI0553B.y D1.2.59, 0xE0001004) as whoever sits around the core counts it (its clock is the
    /// chip's): asked at every read of the register. Not set: the register reads 0.
    std::function<std::uint32_t()> cycleCount{};

    /// The loop the program runs in, as its sampled program counter tells it: the instruction behind `last` is
    /// `first` again. Not set: every sample is of an address not sampled before.
    struct Loop {
        std::uint32_t first{};
        std::uint32_t last{};
    };

    std::optional<Loop> pcLoop{};

    static constexpr std::uint32_t dwtCyccnt = 0xE000'1004;   // DWT_CYCCNT (D1.2.59)

    // ---- what it is in
    bool                          halted{};
    bool                          debugEnabled{};
    std::array<std::uint32_t, 32> registers{};
    std::uint32_t                 demcr{};
    std::array<std::uint32_t, 16> comparators{};
    unsigned                      resets{};
    unsigned                      keylessWrites{};   // writes to DHCSR without 0xA05F: ignored
    std::uint32_t                 pcSample{0x1000'0100};
    std::uint32_t dfsr{};       // DFSR (D1.2.38): VCATCH set by a vector catch, write-one-to-clear
    bool          stepping{};   // DHCSR.C_STEP as written
    bool          maskingInts{};   // DHCSR.C_MASKINTS as written

    /// Whether PendSV, SysTick and external interrupts are masked: C_MASKINTS counts only with C_DEBUGEN 1 ("If
    /// DHCSR.C_DEBUGEN == 0 ... the PE ignores this bit and behaves as if it is set to 0", DDI0553B.y D1.2.39).
    [[nodiscard]] bool interruptsMasked() const { return maskingInts && debugEnabled; }

    std::uint32_t dwtCtrl{};       // DWT_CTRL (D1.2.58): its enables, all 0 after a Cold reset
    std::uint32_t itmTcr{};        // ITM_TCR (D1.2.160): ITMENA bit 0, 0 after a Cold reset
    unsigned      dhcsrWrites{};   // writes to DHCSR with its key
    unsigned      coldResets{};
    /// DHCSR writes that change C_STEP or C_MASKINTS where D1.2.39 makes their effect UNPREDICTABLE, or that set
    /// C_DEBUGEN from 0 without writing C_MASKINTS 0.
    unsigned unpredictableWrites{};
    /// Writes of DCRDR or DCRSR while a register transfer had not shown in S_REGRDY yet: UNPREDICTABLE (RVLVD). Here
    /// the transfer then takes what the registers hold when it is done.
    unsigned unpredictableTransfers{};

    std::optional<std::uint8_t> readByte(std::uint32_t address) {
        if(address < 0xE000'0000U) {
            if(zeroInReset && heldInReset_) { return std::uint8_t{}; }
            return ram_.readByte(address);
        }
        if((address & 3U) == 0) { latched_ = readWord(address); }
        if(!latched_) { return std::nullopt; }
        return static_cast<std::uint8_t>(*latched_ >> (8U * (address & 3U)));
    }

    bool writeByte(std::uint32_t address,
                   std::uint8_t  value) {
        if(address < 0xE000'0000U) {
            return (zeroInReset && heldInReset_) || ram_.writeByte(address, value);
        }
        if((address & 3U) == 0) { pending_ = 0; }
        pending_ |= std::uint32_t{value} << (8U * (address & 3U));
        return (address & 3U) != 3U || writeWord(address & ~3U, pending_);
    }

    /// A vector catch that will hold the core, not yet there (vectorCatchPolls).
    [[nodiscard]] bool catchPending() const { return catchPending_; }

    /// The reset is over: accesses work again.
    void endReset() { failing_ = 0; }

    ResetBit resetBit{ResetBit::again};

    /// The core held in its reset by the system (an RP2350 A2's PSM with a FRCE_OFF bit set, RP2350-E19): it does not
    /// run, a halt or a vector catch does not take, DHCSR shows S_RESET_ST and no S_HALT; the debug port still reaches
    /// memory. let go by releaseReset(): the reset ends there, its vector catch with it.
    void holdInReset() {
        heldInReset_   = true;
        lookedInHold_  = false;
        halted         = false;
        haltPending_   = false;
        catchPending_  = false;
        catchLeft_     = 0;
        transferReady_ = false;
    }

    void releaseReset() {
        if(!std::exchange(heldInReset_, false)) { return; }
        reset();
        if(resetBit != ResetBit::again && lookedInHold_) { resetSeen_ = false; }
    }

    /// The hold gone with a reset that comes now anyway (the chip's).
    void endHold() { heldInReset_ = false; }

    [[nodiscard]] bool heldInReset() const { return heldInReset_; }

    void reset() {
        ++resets;
        resetSeen_     = !resetFlagLost;
        failing_       = resetAccesses;
        registers      = {};
        registers[15]  = resetVector;
        haltPending_   = false;
        transferReady_ = false;
        // C_DEBUGEN and the vector catch outlast this reset (they are reset by a power-on only)
        bool const caught = debugEnabled && (demcr & Kvasir::Swd::Scs::demcrVcCoreReset) != 0;
        catchLeft_        = caught ? vectorCatchPolls : 0U;
        catchPending_     = caught && vectorCatchPolls != 0;
        halted            = caught && !catchPending_;
        // C_HALT "resets to zero on a Warm reset", and "the PE sets C_HALT to 1 when a debug event pends an entry
        // to Debug state" (DDI0553B.y D1.2.39): a halt asked for before the reset is gone, the catch's is there
        haltRequested_ = halted;
        if(halted) { dfsr |= Kvasir::Swd::Scs::dfsrVcatch; }
        if(onReset) { onReset(); }
    }

    /// A Cold reset (DDI0553B.y: C_DEBUGEN, DEMCR, the DWT's enables and ITM_TCR "reset to zero on a Cold reset";
    /// the RP2350's power-on, RUN pin and debug reset request reset its processors' cold domain, datasheet 7.3.1), and
    /// the Warm reset in it.
    void coldReset() {
        loseColdState();
        reset();
    }

    /// What a Cold reset clears and a Warm one keeps, cleared: for a chip whose own reset sequence runs the Warm reset
    /// (SimRp2350.hpp's watchdogReset).
    void loseColdState() {
        ++coldResets;
        debugEnabled   = false;
        demcr          = 0;
        dwtCtrl        = 0;
        itmTcr         = 0;
        stepping       = false;
        maskingInts    = false;
        haltRequested_ = false;
    }

private:
    Ram&                         ram_;
    std::optional<std::uint32_t> latched_{};
    std::uint32_t                pending_{};
    bool                         haltRequested_{};
    bool                         haltPending_{};
    unsigned                     haltCountdown_{};
    bool                         transferPending_{};
    bool                         transferReady_{};
    unsigned                     transferCountdown_{};
    std::uint32_t                selected_{};
    bool                         transferIsWrite_{};
    std::uint32_t                dcrdr_{};
    bool                         resetSeen_{};
    bool                         heldInReset_{};
    bool                         lookedInHold_{};
    bool                         catchPending_{};
    unsigned                     catchLeft_{};
    unsigned                     failing_{};
    bool                         breakpointsEnabled_{};

    std::optional<std::uint32_t> readWord(std::uint32_t address) {
        namespace Scs = Kvasir::Swd::Scs;
        if(failing_ != 0) {
            --failing_;
            return std::nullopt;
        }
        if(refuses && refuses(address, false)) { return std::nullopt; }
        if(address == Scs::dhcsr && heldInReset_) {
            resetSeen_       = false;
            bool const shown = !std::exchange(lookedInHold_, true) || resetBit != ResetBit::once;
            return (debugEnabled ? Scs::Dhcsr::cDebugEn : 0U)
                 | (haltRequested_ ? Scs::Dhcsr::cHalt : 0U) | (shown ? Scs::Dhcsr::sResetSt : 0U)
                 | (secureDebug ? Scs::Dhcsr::sSde : 0U);
        }
        if(address == Scs::dhcsr) {
            if(onPoll) { onPoll(); }
            if(catchPending_ && --catchLeft_ == 0) {
                catchPending_  = false;
                halted         = true;
                haltRequested_ = true;
                dfsr |= Scs::dfsrVcatch;
            }
            if(haltPending_) {
                if(haltCountdown_ == 0) {
                    halted       = true;
                    haltPending_ = false;
                } else {
                    --haltCountdown_;
                }
            }
            if(transferPending_) {
                if(transferCountdown_ == 0) {
                    if(transferIsWrite_) {
                        registers[selected_ & 31U] = dcrdr_;
                    } else {
                        dcrdr_ = registers[selected_ & 31U];
                    }
                    transferPending_ = false;
                    transferReady_   = true;
                } else {
                    --transferCountdown_;
                }
            }
            std::uint32_t const value
              = (debugEnabled ? Scs::Dhcsr::cDebugEn : 0U)
              | (haltRequested_ || (haltReadsUnknown && !debugEnabled) ? Scs::Dhcsr::cHalt : 0U)
              | (transferReady_ ? Scs::Dhcsr::sRegRdy : 0U) | (halted ? Scs::Dhcsr::sHalt : 0U)
              | (sleeping ? Scs::Dhcsr::sSleep : 0U) | (lockedUp ? Scs::Dhcsr::sLockup : 0U)
              | (resetSeen_ ? Scs::Dhcsr::sResetSt : 0U) | (secureDebug ? Scs::Dhcsr::sSde : 0U)
              | (halted || catchPending_
                   ? 0U
                   : Scs::Dhcsr::sRetireSt)   // a core that runs retires instructions
              | (stepping ? Scs::Dhcsr::cStep : 0U) | (maskingInts ? Scs::Dhcsr::cMaskInts : 0U);
            resetSeen_ = false;   // "since the last read of DHCSR"
            return value;
        }
        if(address == Scs::dcrdr) { return dcrdr_; }
        if(address == Scs::demcr) { return demcr; }
        if(address == Scs::dwtCtrl) { return dwtCtrl; }
        if(address == dwtCyccnt) { return cycleCount ? cycleCount() : 0U; }
        if(address == Scs::itmTcr) { return itmTcr; }
        if(address == Scs::dfsr) { return dfsr; }
        if(address == Scs::dscsr) { return dscsr; }
        if(address == Scs::cpuid) { return cpuid; }
        if(address == Scs::fpCtrl) {
            return ((breakpoints & 0xFU) << 4U) | (((breakpoints >> 4U) & 7U) << 12U)
                 | (breakpointsEnabled_ ? Scs::fpCtrlEnable : 0U);
        }
        if(address >= Scs::fpComp0 && address < Scs::fpComp0 + (4U * comparators.size())) {
            return comparators[(address - Scs::fpComp0) / 4U];
        }
        if(address == Scs::dwtPcsr) {
            // no address to give: the trace unit off, or the core in Debug state (DDI0553B.y B14.2.10, RYPHZ)
            if((demcr & Scs::demcrTrcEna) == 0 || halted) { return 0xFFFF'FFFFU; }
            pcSample += 2U;
            if(pcLoop && (pcSample < pcLoop->first || pcSample > pcLoop->last)) {
                pcSample = pcLoop->first;
            }
            return pcSample;
        }
        return 0U;
    }

    bool writeWord(std::uint32_t address,
                   std::uint32_t value) {
        namespace Scs = Kvasir::Swd::Scs;
        if(failing_ != 0) {
            --failing_;
            return false;
        }
        if(refuses && refuses(address, true)) { return false; }
        if(address == Scs::dhcsr) {
            if((value & 0xFFFF'0000U) != Scs::Dhcsr::dbgKey) {
                ++keylessWrites;
                return true;
            }
            ++dhcsrWrites;
            judge(value);
            debugEnabled   = (value & Scs::Dhcsr::cDebugEn) != 0;
            haltRequested_ = (value & Scs::Dhcsr::cHalt) != 0;
            stepping       = (value & Scs::Dhcsr::cStep) != 0;
            maskingInts    = (value & Scs::Dhcsr::cMaskInts) != 0;
            if(haltRequested_ && debugEnabled && !halted && !heldInReset_) {
                haltPending_   = true;
                haltCountdown_ = haltAfterPolls;
            }
            if(!haltRequested_) {
                bool const wasHalted = halted;
                halted               = false;
                haltPending_         = false;
                if(wasHalted && onRun) { onRun(); }
            }
        } else if(address == Scs::dcrsr) {
            if(transferPending_) { ++unpredictableTransfers; }
            transferReady_ = false;
            if(halted) {   // on a running core the transfer never happens
                transferPending_   = true;
                transferCountdown_ = transferPolls;
                selected_          = value & 0xFFU;
                transferIsWrite_   = (value & Scs::dcrsrWrite) != 0;
            }
        } else if(address == Scs::dcrdr) {
            if(transferPending_) { ++unpredictableTransfers; }
            dcrdr_ = value;
        } else if(address == Scs::demcr) {
            demcr = value;
        } else if(address == Scs::dwtCtrl) {
            dwtCtrl = value;
        } else if(address == Scs::itmTcr) {
            itmTcr = value;
        } else if(address == Scs::dfsr) {
            dfsr &= ~value;
        } else if(address == Scs::aircr) {
            if(value == Scs::aircrSysResetReq && !ignoresResetRequest) { reset(); }
        } else if(address == Scs::fpCtrl) {
            if((value & Scs::fpCtrlKey) != 0) {
                breakpointsEnabled_ = (value & Scs::fpCtrlEnable) != 0;
            }
        } else if(address >= Scs::fpComp0 && address < Scs::fpComp0 + (4U * comparators.size())) {
            comparators[(address - Scs::fpComp0) / 4U] = value;
        }
        return true;
    }

    // A DHCSR write (with its key) against D1.2.39's rules for C_DEBUGEN, C_MASKINTS and C_STEP, as the register stands
    // before it.
    void judge(std::uint32_t value) {
        namespace D            = Kvasir::Swd::Scs::Dhcsr;
        bool const haltedByUs  = halted && haltRequested_;   // {S_HALT, C_HALT} both 1
        bool const enables     = !debugEnabled && (value & D::cDebugEn) != 0;
        bool const writesMask  = (value & D::cMaskInts) != 0;
        bool const writesStep  = (value & D::cStep) != 0;
        bool const maskAllowed = writesMask == maskingInts
                              || (haltedByUs && (value & D::cHalt) != 0)
                              || (!debugEnabled && !writesMask);
        bool const stepAllowed
          = writesStep == stepping || haltedByUs || ((!debugEnabled || !stepping) && !writesStep);
        if((enables && writesMask) || !maskAllowed || !stepAllowed) { ++unpredictableWrites; }
    }
};

/// The RP2350's RP-AP (datasheet Table 99): CTRL with the rescue restart, the debug key's serial interface.
class RpAccessPort {
public:
    std::uint32_t                ctrl{0x0000'0123};   // bits a host has to leave alone
    unsigned                     rescues{};
    std::array<std::uint16_t, 8> key{};
    std::function<void()>        onRescue{};
    /// `key` is installed in OTP and valid: debug is locked until it is entered (3.5.9.2) - what the core ports'
    /// `enabled` asks (debugEnabled). With `nonSecureKey` beside it, `key` is key 5 and `nonSecureKey` key 6: "key 5
    /// provides both Secure and Non-secure debug access, and key 6 provides Non-secure debug access only" (3.5.9.2) -
    /// what `secureEnabled` asks (secureDebugEnabled).
    bool                                        keyInstalled{};
    std::optional<std::array<std::uint16_t, 8>> nonSecureKey{};
    /// CRIT1.SECURE_DEBUG_DISABLE (3.5.9.1): no Secure access, whatever key.
    bool secureDebugDisabled{};

    [[nodiscard]] bool unlocked() const { return pushed_ == 128 && entered_ == key; }

    [[nodiscard]] bool debugEnabled() const {
        if(!keyInstalled && !nonSecureKey) { return true; }
        bool const nonSecureEntered = nonSecureKey && pushed_ == 128 && entered_ == *nonSecureKey;
        return (keyInstalled && unlocked()) || nonSecureEntered;
    }

    // "If key 5 is valid, and no matching key (key 5 specifically) has been entered through the RP-AP, Secure debug
    // is disabled"; a single key installed gives both (3.5.9.2)
    [[nodiscard]] bool secureDebugEnabled() const {
        if(secureDebugDisabled || !debugEnabled()) { return false; }
        return !(keyInstalled && nonSecureKey) || unlocked();
    }

    [[nodiscard]] unsigned pushed() const { return pushed_; }

    /// The chip powered on or reset by its RUN pin: no key entered. (Whether RUN clears a key entered before is not
    /// in the datasheet's 3.5.9; this model takes the stricter way, and a host enters the key at every attach.)
    void powerOn() {
        pushed_  = 0;
        entered_ = {};
    }

    bool read(std::uint32_t  offset,
              std::uint32_t& value) const {
        value = offset == 0x000 ? ctrl : 0U;
        return true;
    }

    bool write(std::uint32_t offset,
               std::uint32_t value) {
        if(offset == 0x000) {
            bool const held = (ctrl >> 31U) != 0;
            ctrl            = value;
            if(held
               && (value >> 31U)
                    == 0) {   // "write to 1 to put the chip in reset then write to 0 to restart"
                ++rescues;
                if(onRescue) { onRescue(); }
            }
        } else if(offset == 0x004) {
            if((value & 4U) != 0) {
                pushed_  = 0;
                entered_ = {};
            }
            if((value & 2U) != 0 && pushed_ < 128) {
                if((value & 1U) != 0) {
                    entered_[pushed_ / 16U] = static_cast<std::uint16_t>(entered_[pushed_ / 16U]
                                                                         | (1U << (pushed_ % 16U)));
                }
                ++pushed_;
            }
        }
        return true;
    }

private:
    unsigned                     pushed_{};
    std::array<std::uint16_t, 8> entered_{};
};

}   // namespace SwdSim

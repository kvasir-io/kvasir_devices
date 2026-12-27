#pragma once
// A Serial Wire Debug target for the host tests of src/kvasir/Swd: it is the Phy (Kvasir::Swd::Phy) and everything
// behind it - an SW-DP of DP architecture version 3 with access ports in its debug address space, by the Arm Debug
// Interface v6 specification (IHI 0074E). It takes whole transfers, not clock edges (the wire itself is chip_rp_common's
// tests/swd_program_test.cpp), and is strict where the specification leaves a target free, so that a host's slip
// fails a test:
//   - dormant at power-on; it wakes on the Selection Alert sequence, four cycles and the SWD activation code only
//     (B5.3.4), and wants a line reset then, two idle cycles and a DPIDR read first (B4.3.3);
//   - without CTRL/STAT.ORUNDETECT a WAIT or FAULT has no data phase (B4.2.3): the Phy's fixed transfer runs past it,
//     and for a write that is a protocol error - the port stops answering until a line reset;
//   - a read's result that was asked for and not fetched is lost with the next write (B4.2.2), the ABORT write that
//     clears a WAIT's STICKYORUN among them: poisoned here. Any number of WAITs and of debug port reads other than
//     RDBUFF's leaves it there; the read of RDBUFF takes it - "the result of a second read of the DP Read Buffer is
//     UNKNOWN" (B2.2.9) - and RESEND (B2.2.10) gives what was sent last again, until the next access port access or
//     RDBUFF read;
//   - the address increments on its low 10 bits only (C2.2.2): a run across a 1 KiB boundary wraps.
// Time is counted in clock periods of the fastest clock: an access port's access takes `accessTime` of them and the
// port answers WAIT to what comes before it is over - idle cycles and slower() both give it that time.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <functional>
#include <kvasir/Swd/Phy.hpp>
#include <kvasir/Swd/Protocol.hpp>
#include <map>
#include <optional>
#include <span>
#include <vector>

namespace SwdSim {

using Kvasir::Swd::Ack;
using Kvasir::Swd::Answer;
using Kvasir::Swd::DataPhase;
using Kvasir::Swd::PhyFault;
using Kvasir::Swd::RunResult;
using Kvasir::Swd::Transfer;

/// What a memory access port reaches is any class with these two (a Bus): an access the bus refuses returns nullopt /
/// false.
///     std::optional<std::uint8_t> readByte(std::uint32_t address);
///     bool                        writeByte(std::uint32_t address, std::uint8_t value);

/// Memory at one place; everything else faults.
class Ram {
public:
    Ram(std::uint32_t base,
        std::size_t   size)
      : base_{base}
      , bytes_(size) {}

    std::optional<std::uint8_t> readByte(std::uint32_t address) {
        if(address < base_ || address - base_ >= bytes_.size()) { return std::nullopt; }
        return bytes_[address - base_];
    }

    bool writeByte(std::uint32_t address,
                   std::uint8_t  value) {
        if(address < base_ || address - base_ >= bytes_.size()) { return false; }
        bytes_[address - base_] = value;
        return true;
    }

    [[nodiscard]] std::uint32_t word(std::uint32_t address) const {
        std::uint32_t v = 0;
        for(unsigned b = 0; b < 4; ++b) {
            v |= std::uint32_t{bytes_[address - base_ + b]} << (8U * b);
        }
        return v;
    }

    void setWord(std::uint32_t address,
                 std::uint32_t value) {
        for(unsigned b = 0; b < 4; ++b) {
            bytes_[address - base_ + b] = static_cast<std::uint8_t>(value >> (8U * b));
        }
    }

    [[nodiscard]] std::vector<std::uint8_t>& bytes() { return bytes_; }

private:
    std::uint32_t             base_;
    std::vector<std::uint8_t> bytes_;
};

/// An access port is a 4 KiB block of registers in the debug address space: any class with
///     bool read(std::uint32_t offset, std::uint32_t& value);    // false: the access failed (CTRL/STAT.STICKYERR)
///     bool write(std::uint32_t offset, std::uint32_t value);

/// A MEM-AP (APv2, Table C2-9) in front of a Bus.
template<typename BusT>
class MemoryAccessPort {
public:
    explicit MemoryAccessPort(BusT& bus) : bus_{bus} {}

    /// CSW bits the host has to leave as it finds them (here: DeviceEn, SDeviceEn, a protection pattern with HNONSEC 0
    /// - Secure accesses -, DbgSwEnable).
    std::uint32_t fixedCsw{0xA380'0040};
    std::uint32_t csw{0x0000'0002};   // the size and increment bits
    std::uint32_t tar{};
    unsigned      cswWrites{};
    unsigned      tarWrites{};
    unsigned      memoryReads{};
    unsigned      memoryWrites{};
    bool          cswDamaged{};   // the host wrote the fixed bits differently
    /// The port's DEVICEEN signal (C2.2, "Authentication using a DEVICEEN signal"); none: always enabled. Without it
    /// CSW.DeviceEn reads 0 and DRW refuses every access, as the RP2350's core ports do on a chip locked by a debug key.
    std::function<bool()> enabled{};
    /// The port's Secure enable (CSW.SDeviceEn, IHI 0074E Table C2-7); none: as `enabled`. Without it SDeviceEn reads
    /// 0 and DRW refuses an access while CSW.HNONSEC (bit 30) is 0, as the RP2350's core ports do with Secure debug
    /// disabled (datasheet 3.5.9.1).
    std::function<bool()> secureEnabled{};
    /// The memory behind refuses Non-secure accesses (STICKYERR), as an RP2350's did behind its port's HNONSEC 1.
    bool refusesNonSecure{};
    /// The bus behind refuses every memory access (STICKYERR) while this says so, DeviceEn still 1: as an RP2350's core
    /// port did on a board, for good until the chip was reset, behind an access that never ended and was given up.
    std::function<bool()> refusesAll{};
    /// The port's own registers (CSW, TAR) refused too (STICKYERR) while this says so: what a host learns of its
    /// DeviceEn then is nothing - no lock read, none ruled out.
    std::function<bool()> refusesRegisters{};

    /// The port's own reset (a chip reset that reaches the debug domain): CSW at its reset value, fixedCsw's security.
    void reset() {
        nonSecure_.reset();
        csw = 0x0000'0002;
    }

    bool read(std::uint32_t  offset,
              std::uint32_t& value) {
        if(registersRefused(offset)) { return false; }
        if(offset == Kvasir::Swd::MemApRegister::csw) {
            value = (fixedCsw & ~hNonSec_) | nonSecure() | csw;
            if(!isEnabled()) { value &= ~Kvasir::Swd::MemApRegister::Csw::deviceEn; }
            if(!isSecureEnabled()) { value &= ~Kvasir::Swd::MemApRegister::Csw::sDeviceEn; }
        } else if(offset == Kvasir::Swd::MemApRegister::tar) {
            value = tar;
        } else if(offset == Kvasir::Swd::MemApRegister::drw) {
            if(!permitted()) { return false; }
            return access(false, value);
        } else if(isBanked(offset)) {
            if(!permitted()) { return false; }
            return banked(offset, false, value);
        } else if(offset == Kvasir::Swd::MemApRegister::idr) {
            value = 0x3477'0008;   // an AHB5 MEM-AP of designer Arm (C2.6.16)
        } else {
            value = 0;
        }
        return true;
    }

    bool write(std::uint32_t offset,
               std::uint32_t value) {
        if(registersRefused(offset)) { return false; }
        if(offset == Kvasir::Swd::MemApRegister::csw) {
            ++cswWrites;
            // DeviceEn and SDeviceEn are read-only: what a host found on a locked port and writes back is no damage
            if(((value ^ fixedCsw) & ~0x37U & ~Kvasir::Swd::MemApRegister::Csw::deviceEn
                & ~Kvasir::Swd::MemApRegister::Csw::sDeviceEn & ~hNonSec_)
               != 0)
            {
                cswDamaged = true;
            }
            csw        = value & 0x37U;
            nonSecure_ = value & hNonSec_;
        } else if(offset == Kvasir::Swd::MemApRegister::tar) {
            ++tarWrites;
            tar = value;
        } else if(offset == Kvasir::Swd::MemApRegister::drw) {
            if(!permitted()) { return false; }
            return access(true, value);
        } else if(isBanked(offset)) {
            if(!permitted()) { return false; }
            return banked(offset, true, value);
        }
        return true;
    }

    unsigned bankedAccesses{};

private:
    static constexpr std::uint32_t hNonSec_ = 1U << 30U;   // AHB5 CSW.HNONSEC (IHI 0031 E1.6)

    [[nodiscard]] bool isEnabled() const { return !enabled || enabled(); }

    [[nodiscard]] bool registersRefused(std::uint32_t offset) const {
        return (offset == Kvasir::Swd::MemApRegister::csw
                || offset == Kvasir::Swd::MemApRegister::tar)
            && refusesRegisters && refusesRegisters();
    }

    [[nodiscard]] bool isSecureEnabled() const {
        return isEnabled() && (secureEnabled ? secureEnabled() : true);
    }

    // HNONSEC as written last, else as the port has it
    [[nodiscard]] std::uint32_t nonSecure() const {
        return nonSecure_.value_or(fixedCsw & hNonSec_);
    }

    // IHI 0074E Table C2-7: a Secure access needs SDeviceEn too
    [[nodiscard]] bool permitted() const {
        return isEnabled() && (nonSecure() != 0 || isSecureEnabled())
            && !(refusesNonSecure && nonSecure() != 0) && !(refusesAll && refusesAll());
    }

    static constexpr bool isBanked(std::uint32_t offset) {
        return offset >= Kvasir::Swd::MemApRegister::bd0
            && offset < Kvasir::Swd::MemApRegister::bd0 + 0x10U;
    }

    // BD0-BD3 (C2.6.3): the word at (TAR[31:4] << 4) + n x 4, TAR not moved; "if a Banked Data Register is accessed
    // with CSW.Size set to any size other than word or doubleword, behavior is UNPREDICTABLE" - refused here, so that a
    // host's slip fails a test.
    bool banked(std::uint32_t  offset,
                bool           isWrite,
                std::uint32_t& value) {
        if((csw & 7U) != 2U) { return false; }
        std::uint32_t const at   = (tar & ~0xFU) | (offset - Kvasir::Swd::MemApRegister::bd0);
        std::uint32_t       word = 0;
        for(unsigned b = 0; b < 4; ++b) {
            if(isWrite) {
                if(!bus_.writeByte(at + b, static_cast<std::uint8_t>(value >> (8U * b)))) {
                    return false;
                }
            } else {
                auto const byte = bus_.readByte(at + b);
                if(!byte) { return false; }
                word |= std::uint32_t{*byte} << (8U * b);
            }
        }
        ++bankedAccesses;
        ++(isWrite ? memoryWrites : memoryReads);
        if(!isWrite) { value = word; }
        return true;
    }

    // Table C2-3 (sizes), Table C2-4 (byte lanes), C2.2.2 (the increment). With AddrInc 0b10 a byte or halfword DRW
    // access is four or two memory accesses in increasing address order, each in its address's byte lanes, TAR moved
    // behind each (C2.2.8, "Packed transfers") - which this port must have: "an implementation that supports transfers
    // smaller than a word must support packed transfers" (C2.2.2, "Increment packed").
    bool access(bool           isWrite,
                std::uint32_t& value) {
        unsigned const size  = (csw & 7U) == 0 ? 1U : (csw & 7U) == 1 ? 2U : 4U;
        unsigned const inc   = (csw >> 4U) & 3U;
        unsigned const count = inc == 2U ? 4U / size : 1U;
        std::uint32_t  word  = 0;
        for(unsigned n = 0; n < count; ++n) {
            std::uint32_t const from = tar & ~(size - 1U);
            unsigned const      lane = (tar & 3U) & ~(size - 1U);
            for(unsigned b = 0; b < size; ++b) {
                if(isWrite) {
                    if(!bus_.writeByte(from + b,
                                       static_cast<std::uint8_t>(value >> (8U * (lane + b)))))
                    {
                        return false;
                    }
                } else {
                    auto const byte = bus_.readByte(from + b);
                    if(!byte) { return false; }
                    word |= std::uint32_t{*byte} << (8U * (lane + b));
                }
            }
            ++(isWrite ? memoryWrites : memoryReads);
            if(inc == 1U || inc == 2U) {
                tar = (tar & ~0x3FFU)
                    | ((tar + size) & 0x3FFU);   // only the low 10 bits are guaranteed to count
            }
        }
        if(!isWrite) { value = word; }
        return true;
    }

    BusT&                        bus_;
    std::optional<std::uint32_t> nonSecure_{};
};

class Target {
public:
    // ---- what a test sets up
    bool          dormantAtPowerOn{true};
    std::uint32_t dpidr{0x4C01'3477};   // a DPv3 minimal DP of designer Arm (B2.2.6)
    unsigned accessTime{};   // clock periods of the fastest clock an access port's access takes
    /// When set: the time of the access just made instead of accessTime, asked behind it - a memory whose accesses
    /// differ (a cache: a miss slow, a hit fast).
    std::function<unsigned()> accessTimeOf{};
    /// Writes of access port registers the port takes while an access is under way (B4.2.7, "SW-DP write buffering"):
    /// answered OK, carried out in order behind it. 0: none, such a write is answered WAIT. A buffered write is
    /// abandoned, and WDATAERR set, by a sticky flag of an access in front of it, a read of DPIDR or CTRL/STAT and a
    /// write of ABORT; every other transfer but an access port write is answered WAIT until the buffer is empty.
    std::size_t writeBuffer{};
    /// The read of CTRL/STAT that abandons a buffered write still shows WDATAERR 0: "perform the ... register access
    /// immediately", then "discard any buffered writes", then "set the WDATAERR flag" (B4.2.7).
    bool     abandonShowsLate{};
    unsigned abandoned{};   // buffered writes thrown away so
    /// CTRL/STAT.CDBGRSTREQ (IHI 0074E B2.4): with the control, the access ports' state reset (an access under way
    /// dropped) and onDebugReset called when it is set, CDBGRSTACK following it; without, both read 0.
    /// Every transfer answered WAIT, DPIDR's read too (which "must not" be, B4.2.3): a port broken for good, as an
    /// RP2350's was behind a reset a debugger sent in the middle of an access. Cleared by powerOn().
    bool garbled{};
    bool debugResetControl{true};
    /// With the control: false - the request still resets, but CDBGRSTACK reads 0 ("RAZ", allowed without the control,
    /// B2.4.1: a chip whose reset is not acknowledged). stuckAcknowledge: the acknowledge stays up after the request is
    /// taken back.
    bool debugResetAcknowledged{true};
    bool stuckAcknowledge{};
    /// CDBGRSTACK reads 1 while this says so, with no request: a reset of the debug domain the system holds and does
    /// not end - as an RP2350 showed on a board, its cores' ports DeviceEn 0 beside it, until its reset line was pulsed.
    std::function<bool()> resetHeld{};
    /// ABORT.DAPABORT ends the access under way (false: an access port that "might be unable to terminate a transfer
    /// on its SoC interface", B4.2.3 - every transfer but the three never refused stays WAIT).
    bool                  abortEndsAccess{true};
    std::function<void()> onDebugReset{};
    unsigned              debugResets{};

    /// CTRL/STAT.CDBGRSTREQ as the host left it: a request not taken back holds the reset it asks for.
    [[nodiscard]] bool debugResetRequested() const { return debugResetRequested_; }

    unsigned slowerSteps{3};   // how often the clock can be halved
    bool     powerAcknowledged{true};
    bool     absent{};   // nothing drives the line

    // ---- faults to inject: the n-th transfer of that kind from now (0 = the next)
    std::optional<std::size_t> damageRead{};    // comes back with a flipped bit: parity wrong
    std::optional<std::size_t> damageWrite{};   // arrives with a flipped bit: WDATAERR
    std::optional<std::size_t>
      loseRequest{};   // a request damaged on its way: not taken, no answer (B4.2.5)
    std::optional<std::size_t>
         refuseRequest{};   // a request answered WAIT whatever the access port does
    bool loseSamples{};     // the next Phy call fails
    std::optional<std::size_t> loseCall{};   // the n-th Phy call from now fails (0 = the next)
    std::function<void(std::uint32_t)> onCtrlWrite{};   // each write of CTRL/STAT the port took

    // ---- what it counts
    unsigned calls{};   // of the Phy: drive, transfer, read, write - what a burst of the line is
    unsigned
      idleInLists{};   // idle cycles that were part of a transfer() call (Transfer::idleBefore)
    unsigned transfers{};
    unsigned waits{};
    unsigned faults{};
    unsigned resends{};   // reads of RESEND answered
    unsigned protocolErrors{};
    unsigned lineResets{};
    unsigned wakeUps{};
    unsigned idleCycles{};
    unsigned clockSteps{};   // slower() that took effect

    // ---- registers a test may look at
    bool          orunDetect{};
    bool          stickyOrun{};
    bool          stickyErr{};
    bool          wdataErr{};
    std::uint32_t select{};
    /// The last TARGETSEL write taken (B2.2.13): right after a line reset, its data phase clocked in full.
    std::optional<std::uint32_t> targetSelected{};

    Target() { powerOn(); }

    /// `base`: a multiple of 0x1000 in the debug address space.
    template<typename PortT>
    void add(std::uint32_t base,
             PortT&        port) {
        ports_[base] = Registers{
          [&port](std::uint32_t offset, std::uint32_t& value) { return port.read(offset, value); },
          [&port](std::uint32_t offset, std::uint32_t value) { return port.write(offset, value); }};
    }

    void powerOn() {
        state_     = dormantAtPowerOn ? State::dormant : State::lockout;
        orunDetect = false;
        stickyOrun = false;
        stickyErr  = false;
        wdataErr   = false;
        buffered_.clear();
        powerRequested_      = 0;
        debugResetRequested_ = false;
        debugResetAckLeft_   = false;
        garbled              = false;
        ones_                = 0;
        requestBits_         = 0;
        requestHadZero_      = false;
        windowLow_           = 0;
        windowHigh_          = 0;
        period_              = 1;
        clockSteps           = 0;
    }

    [[nodiscard]] bool answering() const { return state_ == State::ready; }

    [[nodiscard]] unsigned period() const { return period_; }

    /// Clock periods of the fastest clock the link has taken so far (transfers, driven bits): its time.
    [[nodiscard]] std::uint64_t elapsed() const { return now_; }

    // ---- the Phy ----------------------------------------------------------------------------------------------
    std::expected<void,
                  PhyFault>
    drive(std::span<std::uint32_t const> words,
          std::size_t                    bits) {
        ++calls;
        if(lost()) { return std::unexpected{PhyFault::samplesLost}; }
        for(std::size_t i = 0; i < bits; ++i) { bit(((words[i / 32U] >> (i % 32U)) & 1U) != 0); }
        return {};
    }

    std::expected<void,
                  PhyFault>
    transfer(std::span<Transfer const> list,
             std::span<Answer>         answers) {
        ++calls;
        if(lost()) { return std::unexpected{PhyFault::samplesLost}; }
        for(std::size_t i = 0; i < list.size(); ++i) {
            for(unsigned idle = 0; idle != list[i].idleBefore; ++idle) { bit(false); }
            idleInLists += list[i].idleBefore;
            answers[i] = one(list[i]);
        }
        return {};
    }

    std::expected<RunResult,
                  PhyFault>
    read(std::uint8_t             request,
         std::span<std::uint32_t> data) {
        ++calls;
        if(lost()) { return std::unexpected{PhyFault::samplesLost}; }
        RunResult result{data.size(), {}};
        for(std::size_t i = 0; i < data.size(); ++i) {
            auto const a = one({request, 0});
            data[i]      = a.data;
            if(result.good == data.size() && (!a.ok() || !a.parityOk)) {
                result.good = i;
                result.stop = a;
            }
        }
        return result;
    }

    std::expected<RunResult,
                  PhyFault>
    write(std::uint8_t                   request,
          std::span<std::uint32_t const> words) {
        ++calls;
        if(lost()) { return std::unexpected{PhyFault::samplesLost}; }
        RunResult result{words.size(), {}};
        for(std::size_t i = 0; i < words.size(); ++i) {
            auto const a = one({request, words[i]});
            if(result.good == words.size() && !a.ok()) {
                result.good = i;
                result.stop = a;
            }
        }
        return result;
    }

    /// DataPhase::afterOk: a WAIT or FAULT ends behind the ACK's turnaround, 13 periods (B4.2.3, B4.2.4); always:
    /// its 33 data periods are clocked as well - right while ORUNDETECT is set (B4.2.6), a protocol error otherwise.
    bool dataPhase(DataPhase phase) {
        dataPhase_ = phase;
        return true;
    }

    [[nodiscard]] DataPhase dataPhase() const { return dataPhase_; }

    /// What a Phy that looks for its sample point would say of it (SampledPhy): a test's to set.
    std::optional<Kvasir::Swd::SampleWindow> window{};

    [[nodiscard]] std::optional<Kvasir::Swd::SampleWindow> sampleWindow() const { return window; }

    /// The clock set again to the fastest (a Phy's limit(): what slower() halved is undone).
    void fastest() {
        clockSteps = 0;
        period_    = 1;
    }

    bool slower() {
        if(clockSteps == slowerSteps) { return false; }
        ++clockSteps;
        period_ *= 2U;
        return true;
    }

private:
    enum class State : std::uint8_t { dormant, activation, lockout, reset, ready };

    static constexpr std::uint8_t  noAnswer = 0b111;   // nobody drives: the pull-up
    static constexpr std::uint32_t poison   = 0xDEAD'DEADU;
    static constexpr std::uint64_t alertLow
      = 0x8685'2D95'6209'F392ULL;   // B5.3.4, bit 0 first on the wire
    static constexpr std::uint64_t alertHigh  = 0x19BC'0EA2'E3DD'AFE9ULL;
    static constexpr std::uint8_t  activation = 0x1A;

    struct Registers {
        std::function<bool(std::uint32_t, std::uint32_t&)> read;
        std::function<bool(std::uint32_t, std::uint32_t)>  write;
    };

    // A write in the buffer: carried out as soon as the access in front of it is over.
    struct Buffered {
        std::uint32_t select{};
        std::uint32_t address{};
        std::uint32_t data{};
        std::uint64_t taken{};
    };

    std::map<std::uint32_t, Registers> ports_{};
    std::vector<Buffered>              buffered_{};
    State                              state_{State::dormant};
    std::uint64_t                      now_{};
    std::uint64_t                      busyUntil_{};
    unsigned                           period_{1};
    unsigned                           ones_{};
    unsigned                           idleAfterReset_{};
    unsigned                           requestBits_{};   // of a start bit met in a driven sequence
    bool                               requestHadZero_{};
    std::uint64_t                      windowLow_{};
    std::uint64_t                      windowHigh_{};
    unsigned                           activationBits_{};
    std::uint8_t                       activationCode_{};
    std::uint32_t                      rdbuff_{};
    std::uint32_t                      resend_{};   // what an access port or RDBUFF read sent last
    std::uint32_t                      powerRequested_{};
    bool                               debugResetRequested_{};
    bool                               debugResetAckLeft_{};
    DataPhase                          dataPhase_{DataPhase::always};

    bool lost() {
        bool const was = loseSamples;
        loseSamples    = false;
        return countDown(loseCall) || was;
    }

    static bool countDown(std::optional<std::size_t>& counter) {
        if(!counter) { return false; }
        if(*counter != 0) {
            --*counter;
            return false;
        }
        counter.reset();
        return true;
    }

    void lockOut() {
        ++protocolErrors;
        if(orunDetect) { stickyOrun = true; }
        state_ = State::lockout;
    }

    // One bit of a driven sequence, as the port takes it between transfers.
    void bit(bool level) {
        now_ += period_;
        if(absent) { return; }
        if(state_ == State::dormant) {
            windowLow_  = (windowLow_ >> 1U) | ((windowHigh_ & 1U) << 63U);
            windowHigh_ = (windowHigh_ >> 1U) | (std::uint64_t{level ? 1U : 0U} << 63U);
            if(windowLow_ == alertLow && windowHigh_ == alertHigh) {
                state_          = State::activation;
                activationBits_ = 0;
                activationCode_ = 0;
            }
            return;
        }
        if(state_ == State::activation) {
            ++activationBits_;
            if(activationBits_ <= 4) { return; }
            activationCode_
              = static_cast<std::uint8_t>((activationCode_ >> 1U) | (level ? 0x80U : 0U));
            if(activationBits_ < 12) { return; }
            if(activationCode_ == activation) {
                ++wakeUps;
                state_ = State::lockout;   // "the target is in the protocol error state" (B5.3.4)
                ones_  = 0;
            } else {
                state_      = State::dormant;
                windowLow_  = 0;
                windowHigh_ = 0;
            }
            return;
        }
        if(level) {
            ++ones_;
            // in step, a one is a start bit and the seven bits behind it a request - which a driven sequence is not.
            // Eight ones are the start of a line reset: no slip of the host's, the port is just out of step until then.
            if(state_ == State::ready || state_ == State::reset) {
                if(++requestBits_ == 8) {
                    requestBits_ = 0;
                    if(requestHadZero_) {
                        lockOut();
                    } else {
                        state_ = State::lockout;
                    }
                    requestHadZero_ = false;
                }
            }
            return;
        }
        bool const lineReset = ones_ >= 50;
        ones_                = 0;
        if(lineReset) {
            ++lineResets;
            state_          = State::reset;
            idleAfterReset_ = 1;
            requestBits_    = 0;
            select &= ~0xFU;   // "SELECT.DPBANKSEL must be reset to 0x0" (B4.3.3)
            if(orunDetect) { stickyOrun = true; }
            return;
        }
        if(requestBits_ != 0) {
            requestHadZero_ = true;
            if(++requestBits_ == 8) {
                requestBits_    = 0;
                requestHadZero_ = false;
                lockOut();
            }
            return;
        }
        ++idleCycles;
        if(state_ == State::reset && idleAfterReset_ < 2) { ++idleAfterReset_; }
    }

    [[nodiscard]] std::uint32_t ctrlStat() const {
        std::uint32_t const acknowledged = powerAcknowledged ? powerRequested_ << 1U : 0U;
        return (orunDetect ? orunDetect_ : 0U) | (stickyOrun ? stickyOrun_ : 0U)
             | (stickyErr ? stickyErr_ : 0U) | (wdataErr ? wdataErr_ : 0U) | powerRequested_
             | acknowledged | (debugResetRequested_ ? Kvasir::Swd::Dp::CtrlStat::cdbgRstReq : 0U)
             | (((debugResetRequested_ || debugResetAckLeft_) && debugResetAcknowledged)
                    || (resetHeld && resetHeld())
                  ? Kvasir::Swd::Dp::CtrlStat::cdbgRstAck
                  : 0U);
    }

    static constexpr std::uint32_t orunDetect_ = Kvasir::Swd::Dp::CtrlStat::orunDetect;
    static constexpr std::uint32_t stickyOrun_ = Kvasir::Swd::Dp::CtrlStat::stickyOrun;
    static constexpr std::uint32_t stickyErr_  = Kvasir::Swd::Dp::CtrlStat::stickyErr;
    static constexpr std::uint32_t wdataErr_   = Kvasir::Swd::Dp::CtrlStat::wdataErr;

    [[nodiscard]] unsigned thisAccessTime() const {
        return accessTimeOf ? accessTimeOf() : accessTime;
    }

    Registers* port(std::uint32_t address) {
        auto const found = ports_.find(address & ~0xFFFU);
        return found == ports_.end() ? nullptr : &found->second;
    }

    // A write of an access port register reaches the port at `from`.
    void carryOut(std::uint32_t selected,
                  std::uint32_t address,
                  std::uint32_t data,
                  std::uint64_t from) {
        auto* const p = port(selected);
        if(p != nullptr && !p->write((selected & 0xFF0U) | address, data)) { stickyErr = true; }
        busyUntil_ = from + thisAccessTime();
    }

    // The buffered writes whose turn came by `now`: each behind the access in front of it, none behind a sticky flag.
    void drain(std::uint64_t now) {
        while(!buffered_.empty() && busyUntil_ <= now) {
            if(stickyErr) {
                abandon();
                return;
            }
            Buffered const b = buffered_.front();
            buffered_.erase(buffered_.begin());
            carryOut(b.select, b.address, b.data, std::max(busyUntil_, b.taken));
        }
    }

    void abandon() {
        if(buffered_.empty()) { return; }
        abandoned += static_cast<unsigned>(buffered_.size());
        buffered_.clear();
        wdataErr = true;
    }

    // One transfer: 46 clock periods, 13 for a WAIT or FAULT in DataPhase::afterOk.
    Answer one(Transfer const& t) {
        ++transfers;
        std::uint64_t const decided = now_ + (8U * std::uint64_t{period_});   // the request is in
        now_ += 46U * std::uint64_t{period_};
        ones_           = 0;
        requestBits_    = 0;
        requestHadZero_ = false;
        Answer silent{noAnswer, true, 0xFFFF'FFFFU};
        if(garbled) { return Answer{static_cast<std::uint8_t>(Ack::wait), true, 0}; }
        if(absent || state_ == State::dormant || state_ == State::activation
           || state_ == State::lockout)
        {
            return silent;
        }
        if(countDown(loseRequest)) {
            lockOut();   // parity, Stop or Park wrong on arrival (B4.2.5)
            return silent;
        }
        bool const     access = t.isAccessPort();
        bool const     isRead = t.isRead();
        unsigned const address
          = (((t.request >> 3U) & 1U) << 2U) | (((t.request >> 4U) & 1U) << 3U);
        if(t.request
           != Kvasir::Swd::request(access ? Kvasir::Swd::Port::access : Kvasir::Swd::Port::debug,
                                   isRead,
                                   static_cast<std::uint8_t>(address)))
        {
            lockOut();   // parity, Stop or Park wrong (B4.2.5)
            return silent;
        }
        bool const idRead     = !access && isRead && address == 0x0;
        bool const statusRead = !access && isRead && address == 0x4 && (select & 0xFU) == 0;
        bool const abortWrite = !access && !isRead && address == 0x0;
        if(state_ == State::reset && !access && !isRead && address == 0xC && idleAfterReset_ >= 2) {
            // TARGETSEL: "the target does not drive the line" in its response, and stays in the reset state when it is
            // selected (B2.2.13, B4.3.3). Its data is taken only when the host clocks it whatever the ACK said: with
            // the data phase after an OK only the line is released there and the pull-up's ones arrive, a parity
            // error - "treated as a protocol error" (B4.3.4).
            if(dataPhase_ == DataPhase::afterOk) {
                now_ -= 33U * std::uint64_t{period_};
                lockOut();
            } else {
                targetSelected = t.data;
            }
            return silent;
        }
        if(state_ == State::reset) {
            if(!idRead || idleAfterReset_ < 2) {
                lockOut();
                return silent;
            }
            state_ = State::ready;
        }
        Answer a{static_cast<std::uint8_t>(Ack::ok), true, 0};
        drain(decided);
        bool const working = decided < busyUntil_ || !buffered_.empty();
        bool const buffers = working && access && !isRead && buffered_.size() < writeBuffer;
        if(!idRead && !statusRead && !abortWrite) {
            if(stickyOrun || stickyErr || wdataErr) {
                a.ack = static_cast<std::uint8_t>(Ack::fault);
            } else if((working && !buffers) || countDown(refuseRequest)) {
                a.ack = static_cast<std::uint8_t>(Ack::wait);
            }
        } else if(idRead || (statusRead && !abandonShowsLate)) {
            abandon();   // (CTRL/STAT's late: behind its value; ABORT's: behind the flags it clears - below)
        }
        if(!a.ok()) {
            ++(a.is(Ack::wait) ? waits : faults);
            if(orunDetect) {
                stickyOrun
                  = true;   // the data phase follows (B4.2.6), whichever DataPhase the host has
                if(dataPhase_ == DataPhase::afterOk) {
                    now_ -= 33U * std::uint64_t{period_};
                    lockOut();   // the host's next request lands in the data phase the port expects
                }
            } else if(dataPhase_ == DataPhase::afterOk) {
                now_ -= 33U
                      * std::uint64_t{period_};   // in step: no data phase on either side (B4.1.1)
            } else {
                // no data phase, and the host clocks 33 periods: a write's data bits, or a read's released line that
                // the pull-up holds high, are taken for a start bit and a request - a protocol error (B4.2.5)
                lockOut();
            }
            return a;
        }
        if(isRead) {
            if(access) {
                a.data  = rdbuff_;   // posted: what the access before this one read
                resend_ = a.data;
                std::uint32_t value{};
                auto* const   p = port(select);
                if(p != nullptr && !p->read((select & 0xFF0U) | address, value)) {
                    stickyErr = true;
                } else {
                    rdbuff_ = p != nullptr ? value : 0U;
                }
                busyUntil_ = decided + thisAccessTime();
            } else if(address == 0x0) {
                a.data = (select & 0xFU) == 0 ? dpidr : 0U;
            } else if(address == 0x4) {
                a.data = (select & 0xFU) == 0 ? ctrlStat() : 0U;
                if(statusRead) { abandon(); }
            } else if(address == 0x8) {
                a.data = resend_;
                ++resends;
            } else if(address == 0xC) {
                a.data  = rdbuff_;
                resend_ = a.data;
                rdbuff_ = poison;   // "its contents are no longer valid" (B2.2.9)
            }
            if(countDown(damageRead)) {
                a.data ^= 0x0000'0100U;
                a.parityOk = false;
            }
            return a;
        }
        rdbuff_ = poison;   // "the result of the first AP register read is lost" (B4.2.2)
        if(countDown(damageWrite)) {
            wdataErr = true;   // "the transaction is discarded" (B4.1.6)
            return a;
        }
        if(buffers) {
            buffered_.push_back({select, address, t.data, now_});
        } else if(access) {
            carryOut(select, address, t.data, now_);
        } else if(address == 0x0) {
            using namespace Kvasir::Swd::Dp::Abort;
            if((t.data & dapAbort) != 0 && abortEndsAccess) {
                busyUntil_ = 0;   // the access port drops its access
            }
            if((t.data & orunErrClr) != 0) { stickyOrun = false; }
            if((t.data & wdErrClr) != 0) { wdataErr = false; }
            if((t.data & stkErrClr) != 0) { stickyErr = false; }
            abandon();
        } else if(address == 0x4) {
            if((select & 0xFU) == 0) {
                if(onCtrlWrite) { onCtrlWrite(t.data); }
                orunDetect      = (t.data & orunDetect_) != 0;
                powerRequested_ = t.data
                                & (Kvasir::Swd::Dp::CtrlStat::cdbgPwrUpReq
                                   | Kvasir::Swd::Dp::CtrlStat::csysPwrUpReq);
                bool const request
                  = debugResetControl && (t.data & Kvasir::Swd::Dp::CtrlStat::cdbgRstReq) != 0;
                if(request && !debugResetRequested_) {
                    ++debugResets;
                    busyUntil_ = 0;   // "resets the AP registers and other AP state" (B2.4)
                    if(onDebugReset) { onDebugReset(); }
                }
                debugResetAckLeft_   = stuckAcknowledge && (request || debugResetRequested_);
                debugResetRequested_ = request;
            }
        } else if(address == 0x8) {
            select = t.data;
        }
        return a;
    }
};

static_assert(Kvasir::Swd::DataPhasePhy<Target>);

}   // namespace SwdSim

#pragma once
// The debug port of a Serial Wire Debug target, on a Phy: attach, register accesses of the debug port and of access
// ports, runs of equal accesses - and what to do when the answer is not OK. Arm Debug Interface v6 (IHI 0074E), a debug
// port of DP architecture version 3: an access port register is named by its address in the debug address space
// (SELECT.ADDR, B2.2.11).
//
// The port's overrun detection stays on from the attach (the Phy's fixed transfers need it, Phy.hpp). So a target that
// is not ready answers WAIT once and FAULT from then on (B4.2.6): after any answer that is not OK the flags are read
// (CTRL/STAT is always answered, B4.2.3), cleared through ABORT, and the cause is told apart:
//   - STICKYERR: the access port's access failed - Error::accessFault, nothing to repeat;
//   - WDATAERR behind a FAULT, or a read's parity wrong: the line damaged data - a slower clock, Error::parity;
//   - WDATAERR behind a WAIT: the port threw writes away that it had taken into its buffer - they are made again, on
//     the clock as it is (below);
//   - the overrun alone: the target was busy - idle cycles in front of every transfer it may refuse from now on
//     (8, 16, .. 64), and the access asked again until the patience below is over; then ABORT.DAPABORT and
//     Error::busy. A WAIT says that the access port's access before is not over (B4.2.3) - a slow bus or memory,
//     nothing the line did - so it never makes the clock slower: "when a debugger receives a WAIT response it retries
//     the same operation ... if several retries have been attempted, with a wait that is long enough for a slow
//     interconnection and memory system to respond, the debugger might write to ABORT.DAPABORT" (B4.2.3). An abort
//     before that is harmful: "an AP implementation might be unable to terminate a transfer on its SoC interface"
//     (B4.2.3) - the access goes on in the target while the port takes the next one.
//   The patience of one access: at least accessAttempts tries, and with a caller's clock (the constructor) at least
//     waitPatience by that clock, at most waitAttemptsMost tries (a clock that stands still). The slowest access this
//     knows of is an RP2350's XIP read in the boot ROM's serial mode - 03h at clk_sys/12 (RP2350 datasheet 5.4.8.6,
//     "CLKDIV=12") on the ring oscillator, 4.6 to 19.6 MHz during boot (8.1.2.2): 96 SCK periods for an 8-byte cache
//     line (4.4.1.1), 250 us at the slowest; waitPatience is four times that. What all accesses together wait past
//     their tries is bounded too, by waitBudget from one newTurn() to the next: a caller that bounds its own time (a
//     probe's watchdog) counts one budget per turn, not one patience per access - past it an access has its tries
//     alone. A run that meets a WAIT reports how far it
//     got (Error::wait): there is no room for idle cycles between its transfers, and who called it takes it up again.
//   A slower clock is for a target whose every access is slower than a transfer (its bus on a slow clock): there no
//     run gets past its first word and no posted read's fetch comes late enough, whatever the patience. So the clock
//     is made slower when a fetch WAITs behind the most idle cycles for a second time in a row within one access
//     (readAp(): the access made again was as slow), and when a run taken up again gets nowhere again
//     (tooSlowForRuns(), MemAp; a run of one word: behind the most idle cycles) - not for an access that is slow now
//     and then (a cache miss), which a slower clock would only make every later transfer pay for.
// A write to an access port answered OK has been taken, no more: a port may buffer writes, and "a DP read of the DPIDR,
// DPIDR1 or CTRL/STAT register" or "a DP write of the ABORT register" throws the buffered ones away and sets WDATAERR
// (B4.2.7). So nothing looks at CTRL/STAT behind a write before "an access that the DP is able to stall" was answered
// (B4.2.7): the read of RDBUFF, which is answered OK only with no sticky flag set and the access port ready (Table
// B4-2) - the write is over then, and did not fail. Where that access is answered WAIT, the look at the flags that has
// to follow may throw writes away itself, and WDATAERR says that it did; where it is answered FAULT, the flag was
// there before any look, and "a parity or framing error on the data phase of a write" (B2.2.2) is what is left. Whether
// a port has a buffer and how many writes it holds is IMPLEMENTATION DEFINED (B4.2.7; the RP2350 datasheet says neither,
// 3.5): with WDATAERR set, no write behind the last transfer of another kind is known to be done.
// What was answered WAIT was not done and is sent again. One thing cannot be: the read of RDBUFF that fetches a posted
// read's value - the write to ABORT loses that value ("the result of the first AP register read is lost", B4.2.2), and
// the access that produced it has been made. So readAp() repeats access and fetch together, which is right for a
// register whose read changes nothing, and a run reports how far it got: who knows what the access did (MemAp: the
// address moved on) takes it up from there.
// A read that clears what it reads (a Cortex-M's DHCSR with its S_RESET_ST) must not lose its value so: readOnce() and
// takeOnce() make it with overrun detection off. Then a WAIT sets no sticky flag and has no data phase (B4.2.3), there
// is nothing to clear, no write comes between the access and its value - and "when a debugger receives a WAIT response
// it retries the same operation" (B4.2.3): the fetch alone is asked again until the value is there. A value that
// arrived damaged is sent again by RESEND ("without having to ... generate a new access", B2.2.10), and behind a fetch
// nobody answered it is still there after a line reset and the read of DPIDR ("so that a debugger can recover from line
// errors, the next transaction after an AP register read can be any DP register read", B4.2.2). It needs a Phy whose
// data phase follows an OK only (DataPhasePhy); on another one such a read is made as any other.
// No answer at all: a line reset and the attach again, once; Error::noAnswer for the access that met it.
#include "Hot.hpp"
#include "Phy.hpp"
#include "Protocol.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>

namespace Kvasir { namespace Swd {

    enum class Error : std::uint8_t {
        noAnswer,   // the port does not acknowledge: not there, unpowered, dormant, or out of step
        unsupported,   // not what this drives: no DP version 3; a ROM, core state refused
        noPower,       // the power-up requests were not acknowledged
        wait,          // a run met a busy target: the rest can be tried again
        busy,   // WAIT for longer than an access's patience (Dap.hpp): the access port was told to drop it
        accessFault,   // the access port could not make the access (a memory address that faults)
        parity,        // data damaged on the line; the clock is slower now, if it can be
        protocol,      // an answer the protocol does not explain
        phy,           // the Phy could not run the transfers (PhyFault)
        timeout,   // the target did not get where it was asked to within the polls given (CortexM.hpp)
        flashMismatch,   // the flash does not hold what was programmed into it (read back afterwards)
        badArgument   // a request this does not take (a flash address off a sector or outside the flash)
    };

    template<typename T>
    using Result = std::expected<T, Error>;

    /// A run that stopped: `done` of its values are delivered (read) or taken (written).
    struct RunError {
        std::size_t done{};
        Error       error{};
    };

    /// What happened on the way, for whoever watches the link.
    struct DapCounters {
        std::uint32_t waits{};
        std::uint32_t accessFaults{};
        std::uint32_t parityErrors{};
        std::uint32_t noAnswers{};
        std::uint32_t reattaches{};
        std::uint32_t slowerSteps{};
        std::uint32_t gaveUp{};   // accesses that stayed busy past their patience (Error::busy)
        /// Reads that clear what they read (readOnce(), takeOnce()) whose value was not there yet at its first fetch
        /// and was fetched again: each a value lost if the read were made anew.
        std::uint32_t lateFetches{};
    };

    /// A Dap without a clock: an access's patience is its tries alone (accessAttempts).
    struct NoClock {};

    /// What a Dap's clock is: `clock.now()` a std::chrono::duration that never goes back.
    template<typename C>
    concept DapClock
      = requires(C& clock) { std::chrono::duration_cast<std::chrono::microseconds>(clock.now()); };

    template<Phy P, typename Clock = NoClock>
        requires std::same_as<Clock, NoClock> || DapClock<Clock>
    class Dap {
    public:
        static constexpr bool timed = !std::same_as<Clock, NoClock>;

        static constexpr unsigned maxIdle
          = 64;   // idle cycles in front of an access-port transfer, at most
        // A power-up can be sequenced by a slow oscillator (the RP2350's by its 32 kHz one, datasheet 3.5.4), and the
        // polls of CTRL/STAT are the wait.
        static constexpr unsigned powerUpPolls = 20'000;
        /// Tries of one access against WAIT at least (the idle steps among them), and all of them without a clock.
        static constexpr unsigned accessAttempts = 12;
        /// With a clock: how long one access is asked again at least while the port answers WAIT (the top of this
        /// header), and the tries it is asked at most whatever the clock says.
        static constexpr std::chrono::microseconds waitPatience{1000};
        static constexpr unsigned                  waitAttemptsMost = 4096;
        /// With a clock: what the accesses between two newTurn() wait past their tries at most together - a 4 KiB
        /// sector of that slowest XIP read compared twice (512 lines of 250 us each) and room to spare.
        static constexpr std::chrono::microseconds waitBudget{500'000};
        static constexpr unsigned                  attachAttempts = 3;
        /// Whether a read can be made whose value no WAIT loses (takeOnce()).
        static constexpr bool keepsPosted = DataPhasePhy<P>;
        /// takeOnce(): the times a value that arrived damaged is asked for again (RESEND), and the line resets behind
        /// fetches nobody answered.
        static constexpr unsigned recoveries = 3;

        explicit constexpr Dap(P& phy)
            requires(!timed)
          : phy_{phy} {}

        constexpr Dap(P&     phy,
                      Clock& clock)
            requires timed
          : phy_{phy}
          , clock_{&clock} {}

        /// Words of one run between the wire and the bytes of the layer above that takes it apart (MemAp: a run of
        /// a list, the words of readBytes / writeBytes) - at most a span of the address increment (C2.2.2). One for
        /// the wire, not one for each access port on it: the wire carries one run at a time, and each user holds them
        /// within one call of its own only.
        static constexpr std::size_t runWords = addressIncrementSpan / 4U;

        [[nodiscard]] constexpr std::span<std::uint32_t,
                                          runWords>
        runBuffer() {
            return run_;
        }

        /// The idle cycles a busy target made necessary dropped again (they cost every access-port transfer): the target
        /// was reset, or runs faster now. The next WAIT brings them back.
        constexpr void relax() {
            idle_       = 0;
            settleIdle_ = 0;
        }

        /// The debug domain reset through CTRL/STAT.CDBGRSTREQ and its acknowledge (IHI 0074E B2.4): "this operation
        /// resets the AP registers and other AP state", the debug port's own state stays; a chip may reset more with it
        /// (the RP2350 the whole chip but its SW-DP: datasheet 7.3.1, Table 560, "DEBUGGER RESET REQ"). Arm keeps it
        /// for "a last resort to unblock a locked up system" (B1.5): an access port whose access never ends, which no
        /// DAPABORT ends (B4.2.3). The request is written as an access is (a busy port holds it up, B4.2.3), taken back
        /// once acknowledged, and the acknowledge seen gone. Error::unsupported: no acknowledge within powerUpPolls
        /// polls ("CDBGRSTACK is RAZ" without the control, B2.4.1) - the request is taken back all the same.
        Result<void> debugReset() {
            std::uint32_t const up
              = Dp::CtrlStat::orunDetect | Dp::CtrlStat::cdbgPwrUpReq | Dp::CtrlStat::csysPwrUpReq;
            if(auto const r = writeDp(Dp::ctrlStat, up | Dp::CtrlStat::cdbgRstReq); !r) {
                return r;
            }
            auto const acknowledge = [this](bool wanted) -> Result<bool> {
                for(unsigned poll = 0; poll < powerUpPolls; ++poll) {
                    auto const status = plain({request(Port::debug, true, Dp::ctrlStat), 0});
                    if(!status) { return std::unexpected{status.error()}; }
                    if(((*status & Dp::CtrlStat::cdbgRstAck) != 0) == wanted) { return true; }
                }
                return false;
            };
            auto const acknowledged = acknowledge(true);
            if(!acknowledged) { return std::unexpected{acknowledged.error()}; }
            if(auto const r = writeDp(Dp::ctrlStat, up); !r) { return r; }
            relax();   // the port's state is new
            if(!*acknowledged) { return std::unexpected{Error::unsupported}; }
            auto const gone = acknowledge(false);
            if(!gone) { return std::unexpected{gone.error()}; }
            if(!*gone) { return std::unexpected{Error::protocol}; }
            return {};
        }

        /// The caller's turn starts again: waitBudget is there whole again.
        constexpr void newTurn() { spent_ = {}; }

        /// Brings the port up: the dormant wake-up if asked for (harmless for a port that is awake: the line reset behind
        /// it ends whatever the sequence was taken for), line reset, DPIDR, every sticky flag cleared, overrun detection
        /// on, debug and system power requested and acknowledged. The DPIDR.
        Result<std::uint32_t> attach(bool wakeUp) {
            // A port met in the middle of an access can answer the first writes WAIT, and is out of step then (no
            // overrun detection yet): the line reset of the next try puts that right.
            Result<std::uint32_t> id{std::unexpected{Error::noAnswer}};
            for(unsigned attempt = 0; attempt < attachAttempts; ++attempt) {
                id = attachOnce(wakeUp);
                if(id || id.error() != Error::protocol) { break; }
            }
            return id;
        }

        /// CTRL/STAT as whoever used this port last left it: the port connected as attach() connects it, and nothing
        /// asked of the target. No power-up request is written, so a target that sleeps is not woken (the RP2350's
        /// SW-DP is "in the always-on power domain" and answers without one, datasheet 3.5.4). The requests a debugger
        /// made stand until the port's own reset ("value after powerup reset 0b0", IHI 0074E B2.2.3), and debuggers
        /// leave them when they go: none there says that nobody used the port since. Not ready for any access behind
        /// it: attach() first.
        Result<std::uint32_t> controlFound(bool wakeUp) {
            if(auto const id = connect(wakeUp); !id) { return id; }
            // DPBANKSEL is 0 after the line reset (B4.3.3), and CTRL/STAT is always answered (B4.2.3)
            return plain({request(Port::debug, true, Dp::ctrlStat), 0});
        }

        Result<std::uint32_t> readDp(std::uint8_t address) {
            return checked({request(Port::debug, true, address), 0});
        }

        Result<void> writeDp(std::uint8_t  address,
                             std::uint32_t value) {
            auto const r = discard(checked({request(Port::debug, false, address), value}));
            if(address == Dp::select) {
                select_.reset();
                if(r) { select_ = value; }
            } else if(address == Dp::ctrlStat && r) {
                control_ = value;
            }
            return r;
        }

        /// CTRL/STAT was written past this class (raw()): what it holds now. takeOnce() leaves it so but for
        /// ORUNDETECT.
        constexpr void controlIs(std::uint32_t value) { control_ = value; }

        /// An access port register, by its address in the debug address space. A read is posted (B4.2.2): the value comes
        /// with the read of RDBUFF behind it, and so does a FAULT if the access failed. For a register whose read changes
        /// nothing: against a busy target the access is made again (memory behind DRW: readApRun()).
        Result<std::uint32_t> readAp(std::uint32_t address) {
            if(auto const r = select(address); !r) { return std::unexpected{r.error()}; }
            Patience patience{*this};   // access and fetch share it
            bool lateBefore = false;    // the fetch before came too early behind every idle cycle
            while(true) {
                if(auto const r = checked({request(Port::access, true, low(address)), 0}, patience);
                   !r)
                {
                    return std::unexpected{r.error()};
                }
                bool const atMost = idle_ == maxIdle;   // what went in front of this fetch
                auto const value  = once({request(Port::debug, true, Dp::rdbuff), 0});
                if(value || value.error() != Error::wait) { return value; }
                if(patience.over()) { return std::unexpected{giveUp()}; }
                // the fetch came too early although every idle cycle went in front of it, a second time in a row in
                // this access: the access made again is as slow - slower than the line, and only a slower clock gives
                // it more time before its fetch. Once is an access slow now and then (a cache miss: the access made
                // again hits), which a slower clock would only make every later transfer pay for.
                if(atMost && lateBefore) { slower(); }
                lateBefore = atMost;
            }
        }

        /// readAp() for a register whose read changes it, made once: takeOnce() between a write that switches overrun
        /// detection off and one that switches it on, each waited for. Error::busy: the value did not come within the
        /// patience, and the access port was told to drop the access.
        [[SWD_HOT]] Result<std::uint32_t> readOnce(std::uint32_t address) {
            if constexpr(!keepsPosted) {
                return readAp(address);
            } else {
                if(auto const r = select(address); !r) { return std::unexpected{r.error()}; }
                if(auto const r = checked(overrunOff()); !r) { return r; }
                auto const value = takeOnce(address);
                if(!value) { return value; }
                // the value came: no access is under way and no flag is set - this write is not refused
                Answer         on{};
                Transfer const t = overrunOn();
                if(phy_.transfer(std::span{&t, 1}, std::span{&on, 1}) && on.ok()) {
                    overrunOff_ = false;
                } else {
                    overrunLeftOff();
                }
                return value;
            }
        }

        /// The two writes of CTRL/STAT around a takeOnce() that is part of a list (MemAp::batch()): overrunOff() the
        /// last transfer of the burst() in front of it, overrunOn() the first of the next one. The first waits in the
        /// port for the access in front of it, so the read behind it begins on a port at rest.
        [[nodiscard,
          SWD_HOT]] constexpr Transfer
        overrunOff() const {
            return Transfer{.request = request(Port::debug, false, Dp::ctrlStat),
                            .data    = control_ & ~Dp::CtrlStat::orunDetect};
        }

        [[nodiscard,
          SWD_HOT]] constexpr Transfer
        overrunOn() const {
            return Transfer{.request = request(Port::debug, false, Dp::ctrlStat),
                            .data    = control_ | Dp::CtrlStat::orunDetect};
        }

        /// One read of the access port register at `address` (its bank selected) with overrun detection off
        /// (overrunOff() acknowledged): the access made once, its value asked for until it is there (the top of this
        /// header). With the value overrun detection is still off, and the next transfer of any kind has to be
        /// overrunOn(); with an error it is on again and the port was looked into as behind any other.
        [[SWD_HOT,
          gnu::noinline]] Result<std::uint32_t>
        takeOnce(std::uint32_t address)
            requires keepsPosted
        {
            overrunOff_ = true;
            static_cast<void>(phy_.dataPhase(DataPhase::afterOk));
            auto const value = taken(address);
            if(!value) { backFromOff(); }
            static_cast<void>(phy_.dataPhase(DataPhase::always));
            if(!value && overrunOff_) { overrunLeftOff(); }
            return value;
        }

        /// The write, then the read of RDBUFF: a failed access or a damaged word shows there, not in the write's own
        /// answer, and an access still under way is waited for (the top of this header). Error::busy: it did not end
        /// within the patience - the write was taken, whether it is done is not known.
        Result<void> writeAp(std::uint32_t address,
                             std::uint32_t value) {
            if(auto const r = select(address); !r) { return r; }
            Patience patience{*this};   // the write and what waits for it share it
            while(true) {
                if(auto const r
                   = checked({request(Port::access, false, low(address)), value}, patience);
                   !r)
                {
                    return std::unexpected{r.error()};
                }
                auto const over = settle(patience);
                if(over || over.error() != Error::wait) { return over; }
                // thrown away by the port, not made: again
            }
        }

        /// out.size() reads of one access port register back to back: a memory access port's DRW with the address
        /// incrementing, or the same word again and again. On an error the first `done` values are in `out` and the
        /// accesses for them, and maybe more, have been made.
        std::expected<void,
                      RunError>
        readApRun(std::uint32_t            address,
                  std::span<std::uint32_t> out) {
            if(out.empty()) { return {}; }
            if(auto const r = select(address); !r) {
                return std::unexpected{
                  RunError{0, r.error()}
                };
            }
            auto const read = request(Port::access, true, low(address));
            // the first read returns what the access before it left: asked for, not taken
            if(auto const r = checked({read, 0}); !r) {
                return std::unexpected{
                  RunError{0, r.error()}
                };
            }
            auto const run = phy_.read(read, out.first(out.size() - 1));
            if(!run) {
                return std::unexpected{
                  RunError{0, Error::phy}
                };
            }
            if(run->good != out.size() - 1) {
                return std::unexpected{
                  RunError{run->good, afterNotOk(run->stop)}
                };
            }
            auto const last = once({request(Port::debug, true, Dp::rdbuff), 0});
            if(!last) {
                return std::unexpected{
                  RunError{out.size() - 1, last.error()}
                };
            }
            out.back() = *last;
            return {};
        }

        /// One write of an access port register per word. On an error `done` words are written: a failed access shows in
        /// the answer to the write behind it (that one is not counted), or only behind the run, which does not say
        /// which word it was (`done` is 0 then, as where the port threw writes away: how many is not known).
        std::expected<void,
                      RunError>
        writeApRun(std::uint32_t                  address,
                   std::span<std::uint32_t const> words) {
            if(words.empty()) { return {}; }
            if(auto const r = select(address); !r) {
                return std::unexpected{
                  RunError{0, r.error()}
                };
            }
            if(auto const r = idle(); !r) {
                return std::unexpected{
                  RunError{0, r.error()}
                };
            }
            auto const run = phy_.write(request(Port::access, false, low(address)), words);
            if(!run) {
                return std::unexpected{
                  RunError{0, Error::phy}
                };
            }
            if(run->good != words.size()) {
                auto const error = afterNotOk(run->stop, Refused::behindWrite);
                if(writesLost_) {
                    return std::unexpected{
                      RunError{0, error}
                    };
                }
                // a failed access is acknowledged itself; the transfer behind it is not
                bool const lastFailed = error == Error::accessFault && run->good != 0;
                return std::unexpected{
                  RunError{lastFailed ? run->good - 1 : run->good, error}
                };
            }
            Patience patience{*this};
            if(auto const r = settle(patience); !r) {
                return std::unexpected{
                  RunError{0, r.error()}
                };
            }
            return {};
        }

        /// What burst() and readRun() made of their transfers.
        struct Burst {
            /// Transfers answered OK from the first on, a read's data with its parity right.
            std::size_t good{};
            /// With `good` short of all: what the first other answer was - looked into as behind any transfer (the
            /// flags cleared, the counters, the idle cycles a busy port asks for).
            Error error{};
        };

        /// `list` as it stands, as one burst of the line where the Phy makes one of it: for accesses that belong
        /// together, on a target that is expected to keep up. No idle cycle goes in front or between but those the list
        /// names (Transfer::idleBefore), and nothing is
        /// sent again - a busy target ends the list, and what is left is the caller's to ask for again by the accesses
        /// above, which wait. What the list did is its first `good` transfers: overrun detection is on (attach()), so
        /// a transfer that was not taken leaves a sticky flag (IHI 0074E B1.2: "If the response to any transaction is
        /// not OK, the Sticky Overrun flag ... is set"), and from then on "the SW-DP issues a FAULT response if any
        /// sticky flag is set" to every access but the three never refused (B4.2.4, which names this use: "A debugger
        /// might stream a block of data and then check the CTRL/STAT register at the end of the block"). The exception
        /// is a read whose data arrived damaged (parity): the port knows nothing of it and carried out what stood
        /// behind - a list in which a later transfer may only happen if an earlier read was good is two lists.
        /// A list that ends with a write to an access port says nothing about that write, nor about the writes in front
        /// of it that a port may hold in its buffer: the read of RDBUFF behind them does (the top of this header), in
        /// this list - what the next one meets says nothing of this one's `good`. Where the port threw writes away, or
        /// one arrived damaged, `good` ends in front of the writes behind the last transfer of another kind.
        /// A list that ends with a read of CTRL/STAT is judged by that too: a sticky flag there is cleared and makes
        /// the list one short, `good` = size - 1.
        /// A posted read's value comes with the answer of the next access port read or of a read of RDBUFF (B4.2.2):
        /// the list has to hold that fetch before anything else follows the read. `apAddress`: the access port
        /// register bank the list's access port transfers mean (SELECT is written first if it holds another).
        [[SWD_HOT]] Burst burst(std::uint32_t             apAddress,
                                std::span<Transfer const> list,
                                std::span<Answer>         answers) {
            if(auto const r = select(apAddress); !r) {
                return Burst{.good = 0, .error = r.error()};
            }
            if(list.empty()) { return {}; }
            if(!phy_.transfer(list, answers.first(list.size()))) {
                if(overrunOff_) { overrunLeftOff(); }
                return Burst{.good = 0, .error = Error::phy};
            }
            if(overrunOff_) {   // behind a takeOnce(): the list begins with overrunOn()
                if(!answers[0].ok()) {
                    overrunLeftOff();
                    return Burst{.good = 0, .error = Error::noAnswer};
                }
                overrunOff_ = false;
            }
            for(std::size_t i = 0; i != list.size(); ++i) {
                auto const& a = answers[i];
                if(!a.ok() || (list[i].isRead() && !a.parityOk)) {
                    // (the first transfer: what the list before this one ended with is not known here)
                    bool const behindWrite = i == 0 || accessPortWrite(list[i - 1]);
                    bool const proof       = i != 0 && behindWrite
                                          && list[i].request == request(Port::debug, true, Dp::rdbuff);
                    if(proof && a.is(Ack::wait)) { settledTooEarly(list[i].idleBefore); }
                    auto const error = afterNotOk(a,
                                                  proof         ? Refused::proof
                                                  : behindWrite ? Refused::behindWrite
                                                                : Refused::other);
                    if(writesLost_) {
                        while(i != 0 && accessPortWrite(list[i - 1])) { --i; }
                    }
                    return Burst{.good = i, .error = error};
                }
            }
            if(list.back().request == request(Port::debug, true, Dp::ctrlStat)
               && (answers[list.size() - 1].data & Dp::CtrlStat::everySticky) != 0)
            {
                return Burst{.good  = list.size() - 1,
                             .error = clear(answers[list.size() - 1].data,
                                            Answer{.ack = static_cast<std::uint8_t>(Ack::fault)})};
            }
            return Burst{.good = list.size(), .error = {}};
        }

        /// The middle of a run of reads of one access port register (a memory access port's DRW with the address
        /// incrementing): out.size() reads back to back, each answered with the value of the read before it. The read
        /// in front of them was posted by the caller's burst(), and the value of the last is the caller's to fetch
        /// (RDBUFF, B4.2.2) with its next one. Like burst(): no idle cycle, nothing sent again, SELECT as the burst
        /// before left it.
        [[SWD_HOT]] Burst readRun(std::uint32_t            address,
                                  std::span<std::uint32_t> out) {
            if(out.empty()) { return {}; }
            auto const run = phy_.read(request(Port::access, true, low(address)), out);
            if(!run) { return Burst{.good = 0, .error = Error::phy}; }
            if(run->good != out.size()) {
                return Burst{.good = run->good, .error = afterNotOk(run->stop)};
            }
            return Burst{.good = out.size(), .error = {}};
        }

        /// The Phy itself, for transfers this class has no name for. What it does to SELECT is not known here afterwards.
        [[nodiscard]] P& raw() {
            select_.reset();
            return phy_;
        }

        [[nodiscard]] DapCounters const& counters() const { return counters_; }

        /// For whoever takes up runs (MemAp): a run was taken up again and got nowhere again, behind an access that was
        /// waited for - every access is slower than a transfer at this clock, and only a slower clock lets a run move.
        /// False: there is no slower one.
        bool tooSlowForRuns() { return slower(); }

        /// Idle cycles this target has turned out to need in front of an access-port transfer.
        [[nodiscard]] unsigned idleCycles() const { return idle_; }

        /// Idle cycles in front of the read of RDBUFF that follows a write (the top of this header), as slow writes
        /// have made necessary: a count of its own, no other transfer pays for them.
        [[SWD_HOT,
          nodiscard]] constexpr std::uint8_t
        settleIdle() const {
            return static_cast<std::uint8_t>(settleIdle_);
        }

    private:
        // Bits into words, bit 0 of the first word first.
        class BitWriter {
        public:
            explicit constexpr BitWriter(std::span<std::uint32_t> words) : words_{words} {}

            constexpr void add(std::uint32_t value,
                               unsigned      count) {
                for(unsigned i = 0; i < count; ++i) {
                    if(((value >> i) & 1U) != 0) { words_[count_ / 32U] |= 1U << (count_ % 32U); }
                    ++count_;
                }
            }

            constexpr void ones(unsigned count) {
                for(; count >= 32; count -= 32) { add(0xFFFF'FFFFU, 32); }
                add(0xFFFF'FFFFU, count);
            }

            constexpr void zeros(unsigned count) { count_ += count; }

            [[nodiscard]] constexpr std::size_t count() const { return count_; }

            [[nodiscard]] constexpr std::size_t words() const { return (count_ + 31U) / 32U; }

        private:
            std::span<std::uint32_t> words_;
            std::size_t              count_{};
        };

        // One access's patience against WAIT (the top of this header): over() is asked behind every WAIT.
        class Patience {
        public:
            explicit constexpr Patience(Dap& dap) : dap_{dap} {}

            constexpr bool over() {
                ++tries_;
                if(tries_ < accessAttempts) { return false; }
                if constexpr(timed) {
                    if(tries_ >= waitAttemptsMost) { return true; }
                    auto const now
                      = std::chrono::duration_cast<std::chrono::microseconds>(dap_.clock_->now());
                    if(!until_) {
                        until_ = now + waitPatience;
                    } else {
                        dap_.spent_ += now - last_;
                    }
                    last_ = now;
                    return !(now < *until_) || !(dap_.spent_ < waitBudget);
                } else {
                    return true;
                }
            }

        private:
            Dap&                                     dap_;
            unsigned                                 tries_{};
            std::optional<std::chrono::microseconds> until_{};
            std::chrono::microseconds                last_{};
        };

        // The port selected and in step, whatever it was before: the dormant wake-up if asked for, the line reset, the
        // DPIDR. No register of the port is written.
        Result<std::uint32_t> connect(bool wakeUp) {
            wakeUp_ = wakeUp;
            select_.reset();
            relax();   // a port brought up again: what an earlier state of the target needed is not known to hold
            if(wakeUp) {
                std::array<std::uint32_t, 8> words{};
                BitWriter                    bits{words};
                bits.ones(Sequence::wakeUpOnes);
                for(auto const w : Sequence::selectionAlert) { bits.add(w, 32); }
                bits.zeros(Sequence::wakeUpIdle);
                bits.add(Sequence::activationSwd, 8);
                if(!phy_.drive(std::span{words}.first(bits.words()), bits.count())) {
                    return std::unexpected{Error::phy};
                }
            }
            if(!lineReset()) { return std::unexpected{Error::phy}; }
            // None of these is ever answered WAIT or FAULT (B4.2.3, B4.2.4) - they work before overrun detection is on.
            auto const id = plain({request(Port::debug, true, Dp::dpidr), 0});
            if(!id) { return std::unexpected{id.error()}; }
            if(Dp::version(*id) != 3) { return std::unexpected{Error::unsupported}; }
            return id;
        }

        Result<std::uint32_t> attachOnce(bool wakeUp) {
            auto const id = connect(wakeUp);
            if(!id) { return id; }
            if(auto const r = plain({request(Port::debug, false, Dp::abort), Dp::Abort::everyFlag});
               !r)
            {
                return std::unexpected{r.error()};
            }
            // SELECT.DPBANKSEL is 0 after the line reset (B4.3.3): address 0x4 is CTRL/STAT.
            std::uint32_t const wanted
              = Dp::CtrlStat::orunDetect | Dp::CtrlStat::cdbgPwrUpReq | Dp::CtrlStat::csysPwrUpReq;
            if(auto const r = plain({request(Port::debug, false, Dp::ctrlStat), wanted}); !r) {
                return std::unexpected{r.error()};
            }
            control_ = wanted;
            std::uint32_t const up
              = wanted | Dp::CtrlStat::cdbgPwrUpAck | Dp::CtrlStat::csysPwrUpAck;
            for(unsigned poll = 0; poll < powerUpPolls; ++poll) {
                auto const status = plain({request(Port::debug, true, Dp::ctrlStat), 0});
                if(!status) { return std::unexpected{status.error()}; }
                if((*status & up) == up) { return *id; }
            }
            return std::unexpected{Error::noPower};
        }

        // The line reset sequence (B4.3.3). False: the Phy could not drive it.
        bool lineReset() {
            std::array<std::uint32_t, 2> words{};
            BitWriter                    bits{words};
            bits.ones(Sequence::lineResetOnes);
            bits.zeros(Sequence::lineResetIdle);
            return phy_.drive(std::span{words}.first(bits.words()), bits.count()).has_value();
        }

        static constexpr std::uint8_t low(std::uint32_t address) {
            return static_cast<std::uint8_t>(address & 0xCU);
        }

        static Result<void> discard(Result<std::uint32_t> const& r) {
            if(!r) { return std::unexpected{r.error()}; }
            return {};
        }

        // "A WAIT response must not be issued" to these (B4.2.3), nor a FAULT (B4.2.4); every other access, of the debug
        // port too, is held up while an access port is busy.
        static constexpr bool neverRefused(Transfer const& t) {
            return t.request == request(Port::debug, true, Dp::dpidr)
                || t.request == request(Port::debug, true, Dp::ctrlStat)
                || t.request == request(Port::debug, false, Dp::abort);
        }

        // A write the port may answer before it is made (B4.2.7).
        static constexpr bool accessPortWrite(Transfer const& t) {
            return t.isAccessPort() && !t.isRead();
        }

        // One transfer and nothing else: its data if it was acknowledged OK.
        Result<std::uint32_t> plain(Transfer const& t) {
            Answer a{};
            if(!phy_.transfer(std::span{&t, 1}, std::span{&a, 1})) {
                return std::unexpected{Error::phy};
            }
            if(!a.answered()) {
                ++counters_.noAnswers;
                return std::unexpected{Error::noAnswer};
            }
            if(!a.ok()) { return std::unexpected{Error::protocol}; }
            if(t.isRead() && !a.parityOk) {
                ++counters_.parityErrors;
                return std::unexpected{Error::parity};
            }
            return a.data;
        }

        Result<void> idle() {
            if(idle_ == 0) { return {}; }
            static constexpr std::array<std::uint32_t, maxIdle / 32> lineLow{};
            if(!phy_.drive(lineLow, idle_)) { return std::unexpected{Error::phy}; }
            return {};
        }

        Result<void> select(std::uint32_t address) {
            std::uint32_t const bank = address & ~0xFU;   // SELECT.ADDR; DPBANKSEL 0
            if(select_ == bank) { return {}; }
            auto const r = checked({request(Port::debug, false, Dp::select), bank});
            if(!r) { return std::unexpected{r.error()}; }
            select_ = bank;
            return {};
        }

        // A transfer and, if it was not OK, what that was: the flags cleared, the measure taken.
        Result<std::uint32_t> once(Transfer const& t) {
            if(!neverRefused(t)) {
                if(auto const r = idle(); !r) { return std::unexpected{r.error()}; }
            }
            Answer a{};
            if(!phy_.transfer(std::span{&t, 1}, std::span{&a, 1})) {
                return std::unexpected{Error::phy};
            }
            if(a.ok() && (!t.isRead() || a.parityOk)) { return a.data; }
            return std::unexpected{afterNotOk(a)};
        }

        // A transfer that is sent again while the target is busy: what was answered WAIT was not done. Not for the read
        // of RDBUFF (the header comment).
        Result<std::uint32_t> checked(Transfer const& t,
                                      Patience&       patience) {
            while(true) {
                auto const r = once(t);
                if(r || r.error() != Error::wait) { return r; }
                if(patience.over()) { return std::unexpected{giveUp()}; }
            }
        }

        Result<std::uint32_t> checked(Transfer const& t) {
            Patience patience{*this};
            return checked(t, patience);
        }

        // The target stays busy past the patience: the access port is told to drop what it is doing (B2.2.1,
        // DAPABORT), so that the port can be talked to again.
        Error giveUp() {
            ++counters_.gaveUp;
            // whether it was taken shows in the next access
            [[maybe_unused]] auto const aborted
              = plain({request(Port::debug, false, Dp::abort), Dp::Abort::dapAbort});
            return Error::busy;
        }

        // takeOnce()'s access and the fetch of its value, overrun detection off and the data phase behind an OK only.
        [[SWD_HOT]] Result<std::uint32_t> taken(std::uint32_t address)
            requires keepsPosted
        {
            Patience                      patience{*this};
            std::array<Transfer, 2> const both{
              Transfer{.request = request(Port::access, true, low(address))},
              Transfer{.request = request(Port::debug, true, Dp::rdbuff)}};
            std::array<Answer, 2> answers{};
            while(true) {
                if(!phy_.transfer(both, answers)) { return std::unexpected{Error::phy}; }
                if(answers[0].ok()) { break; }
                // not made: WAIT - asked again; the fetch behind it brought what was there before, if anything
                if(!answers[0].is(Ack::wait)) { return std::unexpected{offError(answers[0])}; }
                ++counters_.waits;
                if(patience.over()) { return std::unexpected{giveUp()}; }
            }
            // made (the data that came with it is the access's before it: nothing)
            Answer        value = answers[1];
            unsigned      left  = recoveries;
            std::uint32_t idle  = 0;
            bool          late  = false;
            while(true) {
                Transfer again = both[1];
                if(value.ok()) {
                    if(value.parityOk) { return value.data; }
                    ++counters_.parityErrors;
                    if(left-- == 0) { return std::unexpected{Error::parity}; }
                    again.request = request(Port::debug, true, Dp::resend);
                } else if(value.is(Ack::wait)) {
                    ++counters_.waits;
                    if(!std::exchange(late, true)) { ++counters_.lateFetches; }
                    if(patience.over()) { return std::unexpected{giveUp()}; }
                    idle             = std::min<std::uint32_t>(maxIdle, idle == 0 ? 8U : idle * 2U);
                    again.idleBefore = static_cast<std::uint8_t>(idle);
                } else if(value.answered()) {
                    return std::unexpected{offError(value)};
                } else {
                    ++counters_.noAnswers;
                    if(left-- == 0 || !lineReset()
                       || !plain({request(Port::debug, true, Dp::dpidr), 0}))
                    {
                        return std::unexpected{Error::noAnswer};
                    }
                }
                if(!phy_.transfer(std::span{&again, 1}, std::span{&value, 1})) {
                    return std::unexpected{Error::phy};
                }
            }
        }

        // What an answer other than OK and WAIT was, its flags left for backFromOff().
        Error offError(Answer const& a) {
            if(!a.answered()) {
                ++counters_.noAnswers;
                return Error::noAnswer;
            }
            auto const status = plain({request(Port::debug, true, Dp::ctrlStat), 0});
            if(!status) { return Error::noAnswer; }
            return clear(*status, a);
        }

        // Overrun detection on again behind a takeOnce() that brought no value, the data phase still behind an OK only:
        // a WAIT of an access port still at work is waited for a little, as giveUp() told it to drop its access.
        void backFromOff() {
            Transfer const on = overrunOn();
            for(unsigned attempt = 0; attempt != accessAttempts; ++attempt) {
                Answer a{};
                if(!phy_.transfer(std::span{&on, 1}, std::span{&a, 1})) { return; }
                if(a.ok()) {
                    overrunOff_ = false;
                    return;
                }
                if(!a.is(Ack::wait)) { return; }
            }
        }

        // Overrun detection not known to be on, which everything else here builds on: the port brought up again, as
        // one that stopped answering.
        void overrunLeftOff() {
            overrunOff_ = false;
            reattach();
        }

        // Behind writes to an access port: the read of RDBUFF until it is answered - the writes are over then, and
        // did not fail (the top of this header). Error::wait: the port threw writes away, they are to be made again.
        Result<void> settle(Patience& patience) {
            while(true) {
                Transfer const fetch{.request    = request(Port::debug, true, Dp::rdbuff),
                                     .idleBefore = settleIdle()};
                Answer         a{};
                if(!phy_.transfer(std::span{&fetch, 1}, std::span{&a, 1})) {
                    return std::unexpected{Error::phy};
                }
                if(a.ok()) {
                    // the answer is what counts, the word is nobody's: damaged, it says how the line is
                    if(!a.parityOk) { static_cast<void>(afterNotOk(a)); }
                    return {};
                }
                auto const error = afterNotOk(a, Refused::proof);
                if(error != Error::wait) { return std::unexpected{error}; }
                if(patience.over()) { return std::unexpected{giveUp()}; }
                if(writesLost_) { return std::unexpected{Error::wait}; }
            }
        }

        // The transfer that was not answered OK: one with a write to an access port in front, which the port may hold
        // in its buffer, the read of RDBUFF that is to prove such a write, or another.
        enum class Refused : std::uint8_t { other, behindWrite, proof };

        // An answer that was not OK: the flags read and cleared, the cause named, the measure taken.
        Error afterNotOk(Answer const& a,
                         Refused       what = Refused::other) {
            writesLost_ = false;
            if(a.ok()) {   // acknowledged, and a read's data damaged: nothing in the port knows
                ++counters_.parityErrors;
                slower();
                return Error::parity;
            }
            if(!a.answered()) {
                ++counters_.noAnswers;
                reattach();
                return Error::noAnswer;
            }
            auto const status = plain({request(Port::debug, true, Dp::ctrlStat), 0});
            if(!status) {
                reattach();
                return Error::noAnswer;
            }
            auto const error = clear(*status, a, what);
            if(error != Error::wait || what == Refused::other || writesLost_) { return error; }
            // the look itself, or the write of ABORT behind it, may have thrown writes away: the port answers such an
            // access first and sets the flag then (B4.2.7)
            auto const again = plain({request(Port::debug, true, Dp::ctrlStat), 0});
            if(!again) {
                reattach();
                return Error::noAnswer;
            }
            if((*again & Dp::CtrlStat::wdataErr) != 0) {
                writesLost_ = true;
                if(!plain({request(Port::debug, false, Dp::abort), Dp::Abort::wdErrClr})) {
                    reattach();
                    return Error::noAnswer;
                }
            }
            return error;
        }

        // The read of RDBUFF behind a write was answered WAIT with `spent` idle cycles in front of it: what clear() adds
        // to settleIdle() begins there, not below.
        constexpr void settledTooEarly(std::uint8_t spent) {
            settleIdle_ = std::max(settleIdle_, unsigned{spent});
        }

        Error clear(std::uint32_t status,
                    Answer const& a,
                    Refused       what = Refused::other) {
            std::uint32_t const flags
              = ((status & Dp::CtrlStat::stickyOrun) != 0 ? Dp::Abort::orunErrClr : 0U)
              | ((status & Dp::CtrlStat::stickyCmp) != 0 ? Dp::Abort::stkCmpClr : 0U)
              | ((status & Dp::CtrlStat::stickyErr) != 0 ? Dp::Abort::stkErrClr : 0U)
              | ((status & Dp::CtrlStat::wdataErr) != 0 ? Dp::Abort::wdErrClr : 0U);
            if(flags != 0) {
                if(!plain({request(Port::debug, false, Dp::abort), flags})) {
                    reattach();
                    return Error::noAnswer;
                }
            }
            writesLost_ = (status & Dp::CtrlStat::wdataErr) != 0;
            if((status & Dp::CtrlStat::stickyErr) != 0) {
                ++counters_.accessFaults;
                return Error::accessFault;
            }
            // behind a WAIT no flag was set before the look: the look threw the writes away (the top of this header)
            if(writesLost_ && !a.is(Ack::wait)) {
                ++counters_.parityErrors;
                slower();
                return Error::parity;
            }
            if(a.is(Ack::wait) || (status & Dp::CtrlStat::stickyOrun) != 0) {
                ++counters_.waits;
                // a busy access port, not a bad line: idle cycles, never a slower clock (the top of this header);
                // between the transfers of a run there is no room for them, they go in front of what takes it up
                unsigned& idle = what == Refused::proof ? settleIdle_ : idle_;
                idle           = idle == 0 ? 8U : std::min(maxIdle, idle * 2U);
                return Error::wait;
            }
            return Error::protocol;
        }

        bool slower() {
            if(!phy_.slower()) { return false; }
            ++counters_.slowerSteps;
            return true;
        }

        // The port stopped answering: once more from the line reset. Whether that worked shows in the next access.
        void reattach() {
            if(reattaching_) { return; }
            reattaching_ = true;
            ++counters_.reattaches;
            [[maybe_unused]] auto const attached = attach(wakeUp_);
            reattaching_                         = false;
        }

        P&                           phy_;
        Clock*                       clock_{};
        std::chrono::microseconds    spent_{};   // waited past the tries since newTurn()
        std::optional<std::uint32_t> select_{};
        unsigned                     idle_{};
        unsigned                     settleIdle_{};   // settleIdle()
        std::uint32_t                control_{};      // CTRL/STAT as written last
        bool writesLost_{};   // the port took writes and did not make them (WDATAERR)
        bool overrunOff_{};   // a takeOnce()'s value is out, overrunOn() not acknowledged yet
        bool wakeUp_{};
        bool reattaching_{};
        DapCounters counters_{};
        // runBuffer(): not filled - every word is written before it is read
        std::array<std::uint32_t, runWords> run_;
    };

}}   // namespace Kvasir::Swd

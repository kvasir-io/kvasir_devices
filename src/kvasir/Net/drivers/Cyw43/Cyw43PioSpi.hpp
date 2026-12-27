#pragma once
// Half-duplex SPI on a PIO state machine (Kvasir::Pio::StateMachine) for the CYW43439's gSPI: a
// write, and a write + read as one gapless run on the single shared data line (all static; the
// Startup members are the state machine's, Pio::StartupOf). Cyw43Ll takes any bus with these two
// calls; on a board where the chip sits on a real full-duplex SPI master, Cyw43QueuedSpi.hpp
// gives a queued master (Kvasir::SPI::SPIQueued) the same two calls.
//
// It exists because a CYW43439 wired with CLK on GPIO29 (SPI mux function
// SPI1 *CSn*, not SCK) and a single shared DATA line on GPIO24 (SPI1 RX
// only) cannot be reached by the RP2350's SPI peripheral, and the PL022 is
// full-duplex-only.
//
// The programs (Cyw43PioSpiProgram.hpp, one per RX sampling phase) are loaded at offset 0.
// X/Y are preloaded with (bits-1) through the loader prologue - the counts
// are pushed into the TX FIFO and the state machine is started at the
// prologue, which loads both registers via autopull and falls into the TX
// loop. Bits shift MSB-first in 32-bit words, so each word is byteswapped
// between memory and FIFO (the wire carries plain byte order). One bit takes
// two clock halves of `half` PIO cycles each, the state machine running at
// clockSpeed: baud = clockSpeed / (2 * half), half >= 2. A reader that falls
// behind only stretches the clock, it never costs a bit (the programs' file
// says why that needs the push as an instruction of its own).
//
// Every phase deliberately ends with the SM stalled on the "out" at
// instruction 0 (that is how TX completion is detected, and the RX path
// parks there via the jmp before the loader), so each new phase starts from a known
// state.
//
// Config requirements:
//   static constexpr auto clockSpeed      = 150'000'000;  // PIO input clock
//   static constexpr auto baudRate        = 37'500'000;
//   static constexpr auto dataPinLocation = Pin::wl_data{};
//   static constexpr auto sclkPinLocation = Pin::wl_clk{};
//   static constexpr auto pioInstance     = 0;
//   static constexpr auto smInstance      = 0;
// Optional: gpioBase (the PIO instance's GPIO window, only to agree with another driver on the
// same instance; derived from the two pins otherwise).

#include "kvasir/Devices/Log.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43PioSpiProgram.hpp"

#include <bit>
#include <cassert>
#include <chip/rp_common/PioStateMachine.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Register/Register.hpp>
#include <span>
#include <type_traits>

namespace Kvasir { namespace CYW43 {

    namespace Detail {
        // The RX sampling phase is chosen at compile time from the bit rate,
        // and the constraint is stated in NANOSECONDS, because that is what
        // the physics is: the chip presents each response bit on a falling
        // clock edge with a clock-to-output plus pad round trip of roughly
        // 17 ns (the BusHighSpeed-mode figure - Cyw43Raw sets that bit).
        //
        //  - Fast phase ("sample at the next falling edge"): the value read
        //    still shows the OLD bit, because the new edge has not round-
        //    tripped yet. Valid whenever the old bit has settled by then,
        //    i.e. one full BIT PERIOD covers the round trip.
        //  - Slow phase ("sample on the high phase", half a bit period after
        //    the update edge): valid whenever HALF a bit period covers it.
        //
        // This used to be expressed in DIVISOR units (fast only at div == 2,
        // "div >= 3 or bust") - which encodes the same physics ONLY at a
        // 150 MHz clock. At any other clockSpeed the divisor test kept
        // passing while the timing premise broke: 250 MHz / 6 is
        // 41.67 MHz with a 24 ns bit period - comfortably valid for the
        // fast phase - yet the old test silently selected the SLOW phase,
        // whose 12 ns half-period races the chip. Nanosecond predicates
        // make the selection correct for every clock, and turn the
        // impossible ones into compile errors instead of bus corruption.
        //
        // A margin of 3 ns is calibrated by the two configurations validated on
        // hardware: 37.5 MHz fast (26.7 ns period, ~10 ns slack) and 25 MHz
        // slow (20 ns half-period, exactly 17 + 3). ">=" keeps the latter
        // legal.
        template<typename Config>
        struct PioSpiTiming {
            // PIO cycles per clock half (the state machine runs at clockSpeed); one bit is two
            // halves of equal length - the chip wants a 45..55 % duty (CYW43439 datasheet 18.3,
            // Table 42, other/CYW43439.md l.3322)
            static constexpr double halfCycles
              = double{Config::clockSpeed} / (2.0 * double{Config::baudRate});
            static_assert(halfCycles >= 1.99,
                          "baudRate too high for clockSpeed: the RX loop needs four PIO "
                          "cycles a bit (clockSpeed / 4 at most)");

            using Nanoseconds = std::chrono::duration<double, std::nano>;

            // Two halves of halfCycles PIO cycles at clockSpeed - computed in nanoseconds as it
            // was: the 25 MHz slow phase sits exactly on its bound (20 ns = 17 + 3).
            static constexpr Nanoseconds bitPeriod{2.0e9 * halfCycles / double{Config::clockSpeed}};
            static constexpr Nanoseconds chipClockToOut{17.0};
            static constexpr Nanoseconds margin{3.0};

            static constexpr bool fastPhaseOk = bitPeriod >= chipClockToOut + margin;
            static constexpr bool slowPhaseOk = bitPeriod / 2.0 >= chipClockToOut + margin;

            // The slow phase wherever half a bit covers the round trip: it reads right whichever clock edge the chip
            // puts its bits out on. The fast phase does not at those rates: in high-speed mode the CYW43439 datasheet
            // (Table 6) names the rising edge, and then the next bit is on the line by the time the fast phase samples.
            static constexpr bool highSpeedSampling = !slowPhaseOk;

            static_assert(fastPhaseOk || slowPhaseOk,
                          "bit rate races the CYW43's ~17 ns clock-to-output "
                          "round trip at every available sampling phase");
            // The gSPI interface tops out at 50 MHz (CYW43439 datasheet 4.2, other/CYW43439.md
            // l.718).
            static_assert(Config::baudRate <= 50'000'000,
                          "CYW43 gSPI maximum is 50 MHz");
            // A half is a whole number of cycles: a fractional PIO divisor would alternate N and
            // N+1 cycle periods, i.e. JITTER the SPI clock - unequal half-periods on a bus whose
            // margins are counted in single nanoseconds. (Near-integer, not exact: a baudRate
            // stored as a truncated integer - 250 MHz / 6 = 41'666'666 - lands a hair off.)
            static constexpr unsigned half = static_cast<unsigned>(
              (std::uint64_t{Config::clockSpeed} + std::uint64_t{Config::baudRate})
              / (2 * std::uint64_t{Config::baudRate}));   // rounded to the nearest whole cycle
            static_assert(halfCycles - double{half} < 0.01 && double{half} - halfCycles < 0.01,
                          "a clock half of a fractional number of PIO cycles jitters the SPI "
                          "clock - pick a baudRate that divides clockSpeed / 2 exactly");
            // The halves are program delays (15 at most, a delay field with one side-set bit),
            // the divider takes what is left, in whole steps.
            static constexpr unsigned divider = [] {
                unsigned d = 1;
                while(half % d != 0 || half / d > 16) { ++d; }
                return d;
            }();
            static constexpr unsigned programHalf = half / divider;
            static_assert(programHalf >= 2,
                          "no whole divider leaves a clock half of 2..16 PIO cycles - pick "
                          "another baudRate");

            using Program = std::conditional_t<highSpeedSampling,
                                               Cyw43GapProgramFast<programHalf>,
                                               Cyw43GapProgramSlow<programHalf>>;
        };

        // The state machine's configuration: the driver's Config (pioInstance, smInstance,
        // clockSpeed and an optional gpioBase pass through) plus the pins and pads. DATA is
        // set, out and in pin at once, so the state machine makes it an output, driven low
        // (its PIO output latch is 0 after the block's reset) - the gSPI mode strap below.
        // DATA gets a pull-down so it can double as an active-high IRQ line while the bus is
        // idle; both pins are fast/12mA like the reference.
        template<typename Config>
        struct PioSpiSmConfig : Config {
            using DataPin = std::remove_cvref_t<decltype(Config::dataPinLocation)>;
            using ClkPin  = std::remove_cvref_t<decltype(Config::sclkPinLocation)>;

            static constexpr double clockDiv    = PioSpiTiming<Config>::divider;
            static constexpr auto   setPins     = brigand::list<DataPin>{};
            static constexpr auto   outPins     = brigand::list<DataPin>{};
            static constexpr auto   inPins      = brigand::list<DataPin>{};
            static constexpr auto   sidesetPins = brigand::list<ClkPin>{};
            // sampling is synchronous to our own clock
            static constexpr auto inputSyncBypass = brigand::list<DataPin>{};
            static constexpr auto pullDownPins    = brigand::list<DataPin, ClkPin>{};
            static constexpr auto driveStrength   = Kvasir::Io::DriveStrength::mA12;
            static constexpr bool slewFast        = true;
            // started per transaction by the phases below
            static constexpr bool startEnabled = false;
        };
    }   // namespace Detail

    template<typename Clock, typename Config>
    struct PioSpi
      : Kvasir::Pio::StartupOf<
          Kvasir::Pio::StateMachine<typename Detail::PioSpiTiming<Config>::Program,
                                    Detail::PioSpiSmConfig<Config>>> {
        using Timing  = Detail::PioSpiTiming<Config>;
        using Program = typename Timing::Program;
        using Sm      = Kvasir::Pio::StateMachine<Program, Detail::PioSpiSmConfig<Config>>;

        // The DATA line doubles as the gSPI-vs-SDIO mode strap: the chip
        // samples it on the WL_REG_ON rising edge and it must be driven LOW
        // to select gSPI (it has an internal pull-up, so releasing it is not
        // enough). Held low from init and around every power cycle; released
        // after bring-up so the line can serve as the host-wake IRQ input.
        // The set mapping is DATA (the state machine's PINCTRL).
        static void holdDataLow() {
            Sm::exec(instrSetPins0);     // DATA output register low
            Sm::exec(instrSetPindir1);   // DATA driven
        }

        static void releaseData() { Sm::exec(instrSetPindir0); }

        /// Shift `tx` out, MSB first, then release the DATA line. Sizes in whole words.
        [[NET_HOT]] static bool write(std::span<std::byte const> tx) { return txPhase(tx); }

        /// Shift `tx` out, turn the line around and clock `rx.size()` bytes back in - all in
        /// ONE state-machine run with gapless clocking, exactly like the vendor driver's
        /// transfers. Sizes in whole words.
        [[NET_HOT]] static bool transceive(std::span<std::byte const> tx,
                                           std::span<std::byte>       rx) {
            return txrxRun(tx, rx);
        }

    private:
        static constexpr unsigned offsetLp1End = Program::offset("lp1End");
        static constexpr unsigned offsetLoader = Program::offset("loader");
        // a write wraps before the turnaround, a write + read before the loader
        static constexpr unsigned offsetEnd = offsetLoader;

        // exec'd helper instructions (side bit zero -> CLK low; Pio::Enc words carry no side-set)
        static constexpr std::uint16_t instrJmpLoader
          = Kvasir::Pio::Enc::jmp(0, offsetLoader + Sm::offset);
        static constexpr std::uint16_t instrSetPindir1 = Kvasir::Pio::Enc::set(4, 1);
        static constexpr std::uint16_t instrSetPindir0 = Kvasir::Pio::Enc::set(4, 0);
        static constexpr std::uint16_t instrSetPins0   = Kvasir::Pio::Enc::set(0, 0);
        // mov pins, null
        static constexpr std::uint16_t instrMovPinsNull = Kvasir::Pio::Enc::mov(0, 0, 3);
        static_assert(instrJmpLoader == (Timing::highSpeedSampling ? 0x0008 : 0x0007)
                        && instrSetPindir1 == 0xe081 && instrSetPindir0 == 0xe080
                        && instrSetPins0 == 0xe000 && instrMovPinsNull == 0xa003,
                      "the exec'd words changed - re-verify on a radio board");

        static void pushRaw(std::uint32_t v) {
            apply(Kvasir::Register::write(Sm::Fifo::TXF::fifo, v));
        }

        // the FIFO levels and the machine's address, for the timeout lines
        static std::uint32_t pioState() {
            return (Sm::txLevel() << 16U) | (Sm::rxLevel() << 8U) | Sm::pc();
        }

        // Every phase: stopped, the wrap at End - 1, the FIFOs empty, the machine's state
        // restarted (SM_RESTART | CLKDIV_RESTART) and stopped again.
        template<unsigned End>
        static void startPhase() {
            Sm::setEnabled(false);
            Sm::template setWrap<0, End - 1>();
            Sm::clearFifos();
            // Restart with the SM briefly ENABLED: a restart that is pending
            // while disabled is applied at the next enable edge, where it
            // resets the PC and would undo the phase setup done in between.
            // While enabled it applies immediately; the SM sits stalled on
            // the parked "out" at instruction 0, so nothing executes.
            Sm::setEnabled(true);
            Sm::restartState();
            Sm::setEnabled(false);
        }

        // Queue the X/Y bit counts as the first two TX FIFO words and point
        // the (disabled) SM at the loader prologue, which loads both scratch
        // registers in-program via autopull once the SM is enabled.
        static void queueCounts(std::uint32_t xCount,
                                std::uint32_t yCount) {
            pushRaw(xCount);
            pushRaw(yCount);
            Sm::exec(instrJmpLoader);
        }

        static void endPhase() {
            Sm::exec(instrMovPinsNull);   // leave DATA output register low
        }

        // A phase that ran into its deadline, before chip select goes high. Left running, the machine would clock out
        // what the FIFO still holds with the chip deselected; left driven, the line would work against the chip's
        // interrupt until the next transaction; left stopped inside a loop, the machine would clock into the next
        // command while startPhase enables it. The loader keeps the clock low and stalls once the shift register's
        // rest is out.
        [[NET_COLD]] static bool giveUp() {
            Sm::setEnabled(false);
            Sm::exec(instrSetPindir0);
            Sm::exec(instrJmpLoader);
            endPhase();
            return false;
        }

        // How long a phase may stand still. The processor's time is not the bus's: an interrupt may keep it away for
        // longer than any transaction takes, while the machine goes on or waits for it with the clock low. So the time
        // alone gives nothing up: it does when no word has moved since the last time it ran out.
        class StandStill {
            static constexpr auto limit = std::chrono::milliseconds{20};

            typename Clock::time_point until_{Clock::now() + limit};
            std::size_t                moved_{};

        public:
            // `moved`: the octets put into and taken from the FIFOs in this phase so far
            [[NET_HOT]] bool over(std::size_t moved) {
                auto const now = Clock::now();
                if(now <= until_) { return false; }
                if(moved == moved_) { return true; }
                moved_ = moved;
                until_ = now + limit;
                return false;
            }
        };

        // The state machine shifts MSB first, so a word goes onto the wire in
        // the order its bytes appear after one byteswap. Assembling the word
        // from the four bytes says that directly, with no memcpy and no
        // assumption about the buffer's alignment.
        [[NET_HOT]] static void pushWord(std::span<std::byte const,
                                                   4> word) {
            pushRaw(std::byteswap(Kvasir::Net::loadLittleEndian<std::uint32_t>(word)));
        }

        [[NET_HOT]] static void popWord(std::span<std::byte,
                                                  4> word) {
            Kvasir::Net::storeLittleEndian<std::uint32_t>(
              word,
              std::byteswap(static_cast<std::uint32_t>(get<0>(apply(read(Sm::Fifo::RXF::fifo))))));
        }

        // shift inData out, MSB first, then release the DATA line
        [[NET_HOT]] static bool txPhase(std::span<std::byte const> inData) {
            assert(inData.size() % 4 == 0 && !inData.empty());
            startPhase<offsetLp1End>();
            Sm::exec(instrSetPindir1);   // we drive DATA
            queueCounts(static_cast<std::uint32_t>(inData.size() * 8 - 1), 0);
            Sm::setEnabled(true);

            StandStill  standStill{};
            std::size_t put = 0;
            while(put < inData.size()) {
                if(!Sm::txFull()) {
                    pushWord(inData.subspan(put).template first<4>());
                    put += 4;
                } else if(standStill.over(put)) {
                    UC_LOG_W("pio tx stuck: levels/pc={:#x}", pioState());
                    return giveUp();
                }
            }
            // wait for the last bits to leave: TX stall flag
            Sm::clearTxStall();
            while(!Sm::txStalled()) {
                if(standStill.over(put)) {
                    UC_LOG_W("pio tx no stall: levels/pc={:#x}", pioState());
                    return giveUp();
                }
            }
            Sm::setEnabled(false);
            Sm::exec(instrSetPindir0);   // release DATA (device may drive it next)
            endPhase();
            return true;
        }

        // One gapless run: loader -> TX loop -> turnaround -> RX loop -> park.
        [[NET_HOT]] static bool txrxRun(std::span<std::byte const> inData,
                                        std::span<std::byte>       outData) {
            assert(inData.size() % 4 == 0 && !inData.empty());
            assert(outData.size() % 4 == 0 && !outData.empty());
            startPhase<offsetEnd>();
            Sm::exec(instrSetPindir1);   // we drive DATA during the command part
            queueCounts(static_cast<std::uint32_t>(inData.size() * 8 - 1),
                        static_cast<std::uint32_t>(outData.size() * 8 - 1));

            // prime the FIFO so the TX loop starts with data
            std::size_t put = 0;
            while(put < inData.size() && !Sm::txFull()) {
                pushWord(inData.subspan(put).template first<4>());
                put += 4;
            }
            Sm::setEnabled(true);

            StandStill  standStill{};
            std::size_t got = 0;
            while(got < outData.size()) {
                if(put < inData.size() && !Sm::txFull()) {
                    pushWord(inData.subspan(put).template first<4>());
                    put += 4;
                } else if(!Sm::rxEmpty()) {
                    popWord(outData.subspan(got).template first<4>());
                    got += 4;
                } else if(standStill.over(put + got)) {
                    UC_LOG_W("pio txrx timeout: put={} got={} levels/pc={:#x}",
                             put,
                             got,
                             pioState());
                    return giveUp();
                }
            }
            Sm::setEnabled(false);
            endPhase();
            return true;
        }
    };

}}   // namespace Kvasir::CYW43

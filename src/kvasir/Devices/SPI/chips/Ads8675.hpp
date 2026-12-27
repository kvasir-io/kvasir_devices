#pragma once
// TI ADS8675 14-bit SAR ADC (ADS8675.md) on a queued SPI master. Not an engine description: it
// samples from interrupts, and its CS is also CONVST - the sample timer raises it to start a
// conversion, the RVS edge lowers it to clock the result out.
//
// The part must be ALONE on its bus: its CS stays low between conversions, and it takes the last
// 32 bits before a CS rising edge as a command word (ADS8675.md:1494-1502).
//
// Contexts: sampleCallback() from the sample timer's interrupt, pinInterrupt() (which submits)
// from the RVS pin's, the frame's callback from the master's completion, turn() from the loop.
//
// Every fault ends in a new bring-up from reset, tried until one succeeds: RVS that does not rise, a register that
// does not hold, a sample that was asked for and does not come (an RVS edge that was lost leaves CS high, and then no
// later sample makes an edge), and one bad frame after the other (a part that lost its supply is back in its reset
// range). One disturbed frame costs its sample only.
#include "../../Bytes.hpp"
#include "../../Duration.hpp"
#include "../../Log.hpp"
#include "../../Quantities.hpp"
#include "../Client.hpp"
#include "../QueueCore.hpp"
#include "kvasir/Hal/Spi.hpp"
#include "kvasir/Log/LogLimited.hpp"
#include "kvasir/Log/RateLimiter.hpp"
#include "kvasir/Util/Config.hpp"
#include "kvasir/Util/Link.hpp"
#include "kvasir/Util/StaticFunction.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>

namespace Kvasir { namespace SPI {

    struct Ads8675Defaults {
        /// tD_RST_POR 20 ms typ and tPWRUP 20 ms.
        static constexpr auto resetLow     = std::chrono::milliseconds{500};
        static constexpr auto resetRecover = std::chrono::milliseconds{100};
        /// Bring-up: RVS high after a conversion was started, 1 us at most (tCONV, ADS8675.md:393).
        static constexpr auto rvsTimeout = std::chrono::milliseconds{10};
        /// The part is started over when a sample that was asked for does not come for this long, or when no good one
        /// comes for this long after `badFramesLost` bad frames in a row. Longer than the master may take for a frame;
        /// the samples may be further apart.
        static constexpr auto sampleTimeout = std::chrono::milliseconds{100};
        /// Frames in a row that failed on the bus or came in a wrong range; fewer are a disturbance.
        static constexpr std::uint8_t badFramesLost = 3;
        /// 0x04: +-0.625 x VREF (internal 4.096 V) = +-2.56 V. toVoltage() assumes this range.
        static constexpr std::uint8_t rangeSel = 0x04;
        static constexpr Units::Hertz maxClock = Units::hertz(66'670'000);
        /// Bring-ups in a row that failed, or that no sample followed, before link() says absent; it goes on regardless.
        static constexpr std::uint8_t absentAfterFailures = 3;
    };

    /// Bring-up writes RANGE_SEL and DATAOUT_CTL and reads both back (a word comes in the frame after its
    /// read); a part that does not hold them is brought up again. DATAOUT_CTL's RANGE_INCL puts the range
    /// behind every conversion result (7.5.3, Table 7-15), in the same 32 clocks: a sample in another
    /// range would be scaled wrong and is dropped. SPI-00-S (mode 0) after a reset (ADS8675.md:1641).
    ///
    ///     Kvasir::SPI::Ads8675<Spi, Clock, Pin::cs, Pin::rvs, Pin::rst> adc{[](Units::MicroVolt v) { ... }};
    ///     timer ISR:  adc.sampleCallback();      RVS edge ISR: adc.pinInterrupt();      loop: adc.turn();
    ///
    /// A sample due while the previous frame is still on the wire is skipped and counted.
    template<typename Master,
             typename Clock,
             typename Cs,
             typename Rvs,
             typename Rst,
             typename Config = Ads8675Defaults>
    class Ads8675 {
    public:
        using TimePoint = typename Clock::time_point;
        using Callback  = StaticFunction<void(Units::MicroVolt), 128>;

        static constexpr std::chrono::milliseconds resetLow = Kvasir::asDuration(
          KVASIR_CONFIG_OR(Config, resetLow, std::chrono::milliseconds{Ads8675Defaults::resetLow}));
        static constexpr std::chrono::milliseconds resetRecover = Kvasir::asDuration(
          KVASIR_CONFIG_OR(Config,
                           resetRecover,
                           std::chrono::milliseconds{Ads8675Defaults::resetRecover}));
        static constexpr std::chrono::milliseconds rvsTimeout = Kvasir::asDuration(
          KVASIR_CONFIG_OR(Config,
                           rvsTimeout,
                           std::chrono::milliseconds{Ads8675Defaults::rvsTimeout}));
        static constexpr std::chrono::milliseconds sampleTimeout = Kvasir::asDuration(
          KVASIR_CONFIG_OR(Config,
                           sampleTimeout,
                           std::chrono::milliseconds{Ads8675Defaults::sampleTimeout}));
        static constexpr std::uint8_t badFramesLost = static_cast<std::uint8_t>(
          KVASIR_CONFIG_OR(Config, badFramesLost, Ads8675Defaults::badFramesLost));
        static_assert(badFramesLost != 0,
                      "started over after at least one bad frame");
        static constexpr std::uint8_t rangeSel = static_cast<std::uint8_t>(
          KVASIR_CONFIG_OR(Config, rangeSel, Ads8675Defaults::rangeSel));
        static constexpr std::uint8_t absentAfterFailures = static_cast<std::uint8_t>(
          KVASIR_CONFIG_OR(Config, absentAfterFailures, Ads8675Defaults::absentAfterFailures));
        static constexpr auto setup
          = Master::setup(Hal::ClockMode::mode0,
                          KVASIR_CONFIG_OR(Config, maxClock, Ads8675Defaults::maxClock));

        [[nodiscard]] static constexpr Units::MicroVolt toVoltage(std::int16_t code) {
            return Units::microVolt(std::int32_t{code} * 625 / 2);
        }

        template<typename F>
            requires(!std::same_as<std::remove_cvref_t<F>,
                                   Ads8675>)
        explicit Ads8675(F&& f) : dataF_{std::forward<F>(f)} {}

        Ads8675(Ads8675 const&)            = delete;   // the frames' callbacks point at it
        Ads8675& operator=(Ads8675 const&) = delete;

        /// Its registers read back: samples can be asked for.
        [[nodiscard]] bool ready() const { return ready_.load(std::memory_order_acquire); }

        [[nodiscard]] bool inFlight() const { return running_.load(std::memory_order_acquire); }

        [[nodiscard]] std::uint32_t errors() const {
            return errors_.load(std::memory_order_relaxed);
        }

        /// Samples due while the previous frame was still on the wire (also in errors()).
        [[nodiscard]] std::uint32_t skipped() const {
            return skipped_.load(std::memory_order_relaxed);
        }

        [[nodiscard]] std::uint32_t samples() const {
            return samples_.load(std::memory_order_relaxed);
        }

        /// Samples dropped because the part converted them in another range (also in errors()).
        [[nodiscard]] std::uint32_t wrongRange() const {
            return wrongRange_.load(std::memory_order_relaxed);
        }

        /// How often the samples stopped and the part was started over: a gap in the stream each.
        [[nodiscard]] std::uint32_t restarts() const { return restarts_; }

        /// Answering once its registers read back; when the samples had stopped, only once one came again, so go on
        /// calling sampleCallback(). Absent after absentAfterFailures bring-ups in a row that did not get there.
        [[nodiscard]] Link link() const { return bringUpFailures_.link(answering()); }

        [[nodiscard]] bool answering() const { return ready() && bringUpFailures_.n == 0; }

        /// CS high starts a conversion; skipped while a frame is still clocked out, which it would cut.
        void sampleCallback() {
            if(!ready()) { return; }
            if(running_.load(std::memory_order_acquire)) {
                errors_.fetch_add(1, std::memory_order_relaxed);
                skipped_.fetch_add(1, std::memory_order_relaxed);
                return;
            }
            due_.store(true, std::memory_order_release);
            apply(set(Cs{}));
        }

        void pinInterrupt() {
            if(!ready() || running_.load(std::memory_order_acquire)) { return; }
            data_               = Word{};
            bool const accepted = submit_([this](auto r) {
                if(r == decltype(r)::ok && rangeOf_(data_) == (rangeSel & 0x0FU)) {
                    auto const code = static_cast<std::int32_t>(Bytes{data_}.be16(0) >> 2) - 8192;
                    samples_.fetch_add(1, std::memory_order_relaxed);
                    badFrames_.store(0, std::memory_order_relaxed);
                    due_.store(false, std::memory_order_release);
                    dataF_(toVoltage(static_cast<std::int16_t>(code)));
                } else {
                    if(r == decltype(r)::ok) {
                        wrongRange_.fetch_add(1, std::memory_order_relaxed);
                    }
                    badFrame_();
                }
                running_.store(false, std::memory_order_release);
            });
            if(!accepted) {
                // Queue full: the sample is lost. CS back low here, or no rising edge and no RVS would
                // ever come again.
                badFrame_();
                apply(clear(Cs{}));
            }
        }

        void turn() {
            auto const now = Clock::now();
            logSkipped_(now);
            switch(state_) {
            case State::reset:
                ready_.store(false, std::memory_order_release);
                // A sample's frame may still be out: the master gives every frame back.
                if(running_.load(std::memory_order_acquire)) { break; }
                due_.store(false, std::memory_order_relaxed);
                badFrames_.store(0, std::memory_order_relaxed);
                overdue_ = false;
                apply(clear(Rst{}));
                apply(clear(Cs{}));
                next_  = now + resetLow;
                state_ = State::waitReset;
                break;
            case State::waitReset:
                if(now > next_) {
                    apply(set(Rst{}));
                    next_  = now + resetRecover;
                    state_ = State::waitInit;
                }
                break;
            case State::waitInit:
                if(now > next_) {
                    step_ = 0;
                    convert_(now);   // its RVS edge says the part is ready
                }
                break;
            case State::waitRdy:
                if(now <= next_) { break; }
                if(apply(read(Rvs{}))) {
                    command_(bringUp[step_].command);
                    state_ = State::waitFrame;
                } else if(now > next_ + rvsTimeout) {
                    bringUpFailed_();
                    KVASIR_LOG_LIMITED(log_.allow(noRvsKey, now),
                                       UC_LOG_W,
                                       "ads8675: RVS does not rise, bringing it up again");
                }
                break;
            case State::waitFrame:
                if(running_.load(std::memory_order_acquire)) { break; }
                if(!ok_) {
                    bringUpFailed_();
                    KVASIR_LOG_LIMITED(log_.allow(noFrameKey, now),
                                       UC_LOG_W,
                                       "ads8675: a bring-up frame failed on the bus");
                    break;
                }
                if(auto const& expected = bringUp[step_].answer;
                   expected && (data_[0] != (*expected)[0] || data_[1] != (*expected)[1]))
                {
                    bringUpFailed_();
                    KVASIR_LOG_LIMITED(log_.allow(readBackKey, now),
                                       UC_LOG_W,
                                       "ads8675: a register reads {:#06x}, expected {:#06x}",
                                       Bytes{data_}.be16(0),
                                       Bytes{*expected}.be16(0));
                    break;
                }
                if(++step_ < bringUp.size()) {
                    convert_(now);
                    break;
                }
                // CS stays low: the first sampleCallback() raises it
                state_ = State::idle;
                // Any bring-up but the first is for samples that stopped: only a sample ends that streak.
                if(restarts_ == 0) { bringUpFailures_.cleared(); }
                ready_.store(true, std::memory_order_release);
                break;
            case State::idle: watchSamples_(now); break;
            }
        }

    private:
        enum class State : std::uint8_t { reset, waitReset, waitInit, waitRdy, waitFrame, idle };

        using Word = std::array<std::byte, 4>;

        /// A command and what the frame that carries it brings back: the register the frame before it asked for.
        struct Step {
            Word                                    command;
            std::optional<std::array<std::byte, 2>> answer;
        };

        static constexpr std::byte writeHword{0xD0};
        static constexpr std::byte readHword{0xC8};
        static constexpr std::byte dataOutCtl{0x10};    ///< DATAOUT_CTL_REG (7.6.1.5)
        static constexpr std::byte rangeSelReg{0x14};   ///< RANGE_SEL_REG (7.6.1.6)

        static constexpr std::array<std::byte, 2> range{std::byte{0}, std::byte{rangeSel}};
        /// RANGE_INCL, bit 8 (Table 7-15).
        static constexpr std::array<std::byte, 2> rangeIncluded{std::byte{0x01}, std::byte{0}};

        static constexpr std::array<Step, 5> bringUp{
          {
           {.command = {writeHword, rangeSelReg, range[0], range[1]}, .answer = {}},
           {.command = {writeHword, dataOutCtl, rangeIncluded[0], rangeIncluded[1]}, .answer = {}},
           {.command = {readHword, rangeSelReg}, .answer = {}},
           {.command = {readHword, dataOutCtl}, .answer = range},
           {.command = {}, .answer = rangeIncluded},   // NOP
          }
        };

        /// The range behind the 14-bit result, D[17:14] when it is the only flag included (7.5.3).
        [[nodiscard]] static constexpr std::uint8_t rangeOf_(Word const& word) {
            return static_cast<std::uint8_t>((Bytes{word}.be32(0) >> 14U) & 0x0FU);
        }

        static constexpr std::uint32_t skippedKey  = rateLimitKey(2);
        static constexpr std::uint32_t noRvsKey    = rateLimitKey(3);
        static constexpr std::uint32_t noFrameKey  = rateLimitKey(4);
        static constexpr std::uint32_t readBackKey = rateLimitKey(5);
        static constexpr std::uint32_t quietKey    = rateLimitKey(6);

        static constexpr Lines csLines = ChipSelect<Cs, false>::lines;

        template<typename F>
        [[nodiscard]] bool submit_(F&& done) {
            running_.store(true, std::memory_order_release);
            bool const accepted
              = Master::submit(typename Master::Request{.setup = setup,
                                                        .lines = csLines,
                                                        .tx    = std::span<std::byte const>{data_},
                                                        .rx    = std::span{data_},
                                                        .callback = std::forward<F>(done)});
            if(!accepted) { running_.store(false, std::memory_order_release); }
            return accepted;
        }

        /// A refusal is treated like a frame the bus failed.
        void command_(Word const& frame) {
            data_ = frame;
            ok_   = false;
            static_cast<void>(submit_([this](auto r) {
                ok_ = r == decltype(r)::ok;
                running_.store(false, std::memory_order_release);
            }));
        }

        /// CS high starts the conversion whose RVS edge the next frame waits for; RVS falls with it.
        void convert_(TimePoint now) {
            apply(set(Cs{}));
            next_  = now + std::chrono::milliseconds{1};
            state_ = State::waitRdy;
        }

        void bringUpFailed_() {
            errors_.fetch_add(1, std::memory_order_relaxed);
            bringUpFailures_.failed();
            state_ = State::reset;
        }

        /// A frame without a sample. CS is low again after it, so the next sample makes its edge.
        void badFrame_() {
            errors_.fetch_add(1, std::memory_order_relaxed);
            // one frame at a time: nobody else writes it meanwhile
            if(auto const n = badFrames_.load(std::memory_order_relaxed); n != 0xFF) {
                badFrames_.store(static_cast<std::uint8_t>(n + 1U), std::memory_order_relaxed);
            }
            due_.store(false, std::memory_order_release);
        }

        /// Overdue: the loop has seen a sample asked for and no frame ended since, or badFramesLost bad ones in a row,
        /// for sampleTimeout. The time starts at the loop's own look: a loop that was away for longer, with a sample
        /// just asked for, is no fault.
        void watchSamples_(TimePoint now) {
            bool const due     = due_.load(std::memory_order_acquire);
            auto const samples = samples_.load(std::memory_order_relaxed);
            auto const bad     = badFrames_.load(std::memory_order_relaxed);
            bool const came    = samples != samplesSeen_;
            bool const ended   = came || bad != badFramesSeen_;
            samplesSeen_       = samples;
            badFramesSeen_     = bad;
            if(came) { bringUpFailures_.cleared(); }
            if(bad < badFramesLost && (ended || !due)) {
                overdue_ = false;
            } else if(!overdue_) {
                overdue_ = true;
                next_    = now + sampleTimeout;
            } else if(now > next_) {
                errors_.fetch_add(1, std::memory_order_relaxed);
                ++restarts_;
                bringUpFailures_.failed();
                state_ = State::reset;
                ready_.store(false, std::memory_order_release);
                KVASIR_LOG_LIMITED(log_.allow(quietKey, now),
                                   UC_LOG_W,
                                   "ads8675: no sample for {} ms ({} in a wrong range so far), "
                                   "starting it over",
                                   sampleTimeout.count(),
                                   wrongRange_.load(std::memory_order_relaxed));
            }
        }

        void logSkipped_(TimePoint now) {
            auto const skipped = skipped_.load(std::memory_order_relaxed);
            if(skipped == skippedLogged_) { return; }
            auto const line = log_.allow(skippedKey, now);
            if(!line) { return; }
            KVASIR_LOG_LIMITED(
              line,
              UC_LOG_W,
              "ads8675: {} sample(s) skipped, the previous frame still on the wire",
              skipped - skippedLogged_);
            skippedLogged_ = skipped;
        }

        Callback          dataF_;
        TimePoint         next_{};
        std::atomic<bool> running_{false};
        std::atomic<bool> ready_{false};
        std::atomic<bool> due_{false};   ///< a sample was asked for and its frame has not ended yet
        bool volatile ok_{};
        State                                       state_{State::reset};
        FailureStreak<absentAfterFailures>          bringUpFailures_{};
        std::uint8_t                                step_{};
        std::atomic<std::uint8_t>                   badFrames_{};   ///< in a row
        std::uint8_t                                badFramesSeen_{};
        bool                                        overdue_{};
        Word                                        data_{};
        std::atomic<std::uint32_t>                  errors_;
        std::atomic<std::uint32_t>                  skipped_;
        std::uint32_t                               skippedLogged_{};
        std::atomic<std::uint32_t>                  samples_;
        std::uint32_t                               samplesSeen_{};
        std::atomic<std::uint32_t>                  wrongRange_;
        std::uint32_t                               restarts_{};
        [[no_unique_address]] LogRateLimiter<Clock> log_{};
    };

}}   // namespace Kvasir::SPI

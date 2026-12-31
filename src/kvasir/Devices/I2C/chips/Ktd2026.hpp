#pragma once

#include "../../Duration.hpp"
#include "../../Engine/Description.hpp"
#include "../Address.hpp"
#include "kvasir/Util/Config.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace Kvasir::I2C::Chips {

namespace Ktd2026Detail {
    /// Which of the part's channels each colour is wired to: 0 is D1 (current register
    /// 0x06, channel-control bits 1:0), 1 is D2 (0x07, bits 3:2), 2 is D3 (0x08, bits 5:4).
    /// The default is red on D1, blue on D2, green on D3.
    struct Wiring {
        std::uint8_t red{};
        std::uint8_t green{};
        std::uint8_t blue{};
    };

    inline constexpr Wiring defaultWiring{0, 2, 1};

    /// How the lit channels flash, by the part's flash timer 1 (PWM1): all zero is a steady colour.
    struct Flash {
        Millis32 period{};   ///< one flash cycle; 0: no flashing, the lit channels are always on
        Millis32 on{};     ///< the lit time of a cycle, the rise included ("Reg1 ... ON Timer 1/2")
        Millis32 rise{};   ///< ramp up from 0 mA ("Reg5 Ramp Times")
        Millis32 fall{};   ///< ramp down to 0 mA

        constexpr bool operator==(Flash const&) const = default;
    };

    /// Red, green and blue, 0 meaning off, then 1..192 for the part's 0.125..24 mA, and how
    /// they flash. One timer for the three: the colour flashes as a whole.
    struct Rgb {
        std::uint8_t r{};
        std::uint8_t g{};
        std::uint8_t b{};
        Flash        flash{};

        constexpr bool operator==(Rgb const&) const = default;
    };
}   // namespace Ktd2026Detail

/// Kinetic KTD2026 three-channel RGB LED driver (KTD2026-7 datasheet). One-byte pointer:
/// EN_RST 0x00 (enable control in bits 4:3, reset and timer-slot commands in bits 2:0), the
/// flash period and on-time registers 0x01..0x03, channel control 0x04 (two bits per
/// channel, D1 in bits 1:0: 00 off, 01 always on, 10 and 11 the two flash timers), the ramp
/// register 0x05, then the current registers 0x06 D1, 0x07 D2, 0x08 D3. The datasheet only
/// shows single-register writes and says nothing of the pointer incrementing, and Linux's
/// leds-ktd202x writes one register at a time too, so every register here is its own
/// transaction.
///
/// The part flashes and breathes by itself: a colour with a `Flash::period` puts its lit
/// channels on flash timer 1, and nothing is written while it runs. Each time is rounded to the
/// part's nearest step and clamped to its range:
///
/// - period, Reg1[6:0]: 128 ms, then 384 ms .. 16.384 s in steps of 128 ms. This is the table of
///   "Reg1 Flash Period and Reg2/Reg3 ON Timer 1/2"; the text under "Timer Slot Control" says
///   up to 8 s in 256 ms steps from 64 ms, and the table is what is followed. Code 127 (One
///   Shot) is never written. Reg1[7] stays 0, the S-shaped ramp.
/// - on, Reg2: 0 .. 255 in 1/256 of the period the part then runs at.
/// - rise and fall, Reg5 bits 3:0 and 7:4: 2 ms, then 128 ms .. 1.92 s in steps of 128 ms
///   ("Reg5 Ramp Times", at the 1x scaling of Reg0[6:5] = 00 the bring-up leaves). They are
///   written as given, for a steady colour too.
///
/// Bring-up: after power-up the part is to be reset with Reg0[2:0] = 111 and left 200 us;
/// the last byte of that command is not acknowledged, which is to be ignored ("Reg0 [2:0]"
/// and the note under "Write"). The probe before it is a write of 0x00 to EN_RST, which is
/// what the reset puts there anyway. Then EN_RST = 0x1C: enable control 11, "always on" --
/// the part never enters shutdown, where with 00 it would shut down whenever SCL or SDA went
/// low, which on a shared bus is every transfer -- and 100 in bits 2:0, "do nothing".
///
/// A current register counts from zero: 0x00 is 0.125 mA, 0xBF (191) is 24 mA, and any
/// higher code is 24 mA too ("Reg6, Reg7, Reg8, Reg9 LED Current Setting"). The application
/// value is offset by one against that: 0 means "channel off", 1..192 programs value - 1,
/// and more is clamped to 191.
///
/// Which colour sits on which channel is board wiring, so it is the `Wiring` template
/// parameter. `Timing::startupDelay` is the wait after power before the first transaction: the
/// datasheet gives no figure and 500 ms is a conservative default. Address 0x30; the -B and -C variants are 0x31 and 0x32.
template<Ktd2026Detail::Wiring Wire = Ktd2026Detail::defaultWiring,
         typename Timing            = Engine::DefaultTiming>
struct Ktd2026 {
    static constexpr std::string_view name          = "KTD2026";
    static constexpr Address7         address       = 0x30;
    static constexpr std::size_t      registerBytes = 1;

    static constexpr auto addresses = addressRun<0x30, 3>();

    static_assert(Wire.red < 3 && Wire.green < 3 && Wire.blue < 3,
                  "a colour is wired to D1, D2 or D3 (0, 1, 2)");
    static_assert(Wire.red != Wire.green && Wire.green != Wire.blue && Wire.red != Wire.blue,
                  "one colour per channel");

    static constexpr std::chrono::milliseconds startupDelay
      = Kvasir::asDuration(KVASIR_CONFIG_OR(Timing, startupDelay, std::chrono::milliseconds{500}));

    /// The highest current code: 24 mA. Higher codes are 24 mA too.
    static constexpr std::uint8_t maxLevel = 0xBF;

    using Rgb   = Ktd2026Detail::Rgb;
    using Flash = Ktd2026Detail::Flash;

    static constexpr std::array init{
      Engine::Step::write({.reg = 0x00, .payload = {0x00}}),
      Engine::Step::write({.reg     = 0x00,
                           .payload = {0x07},
                           .delay   = std::chrono::milliseconds{1},
                           .mayNak  = true}),   // reset complete chip, 200 us
      Engine::Step::write({.reg = 0x00, .payload = {0x1C}}),
    };

    /// The current register code for an application level: 0 stays off (the channel is
    /// switched off in channel control instead), else level - 1 clamped to maxLevel.
    [[nodiscard]] static constexpr std::uint8_t code(std::uint8_t level) {
        if(level == 0) { return 0; }
        auto const c = static_cast<std::uint8_t>(level - 1);
        return c > maxLevel ? maxLevel : c;
    }

    /// The step of the flash period and of the ramp times.
    static constexpr Millis32 timeStep{128};

    /// The highest flash period code: 16.384 s. 127 is One Shot.
    static constexpr std::uint8_t maxPeriodCode = 126;

    /// Reg1[6:0] for the period nearest to `period`.
    [[nodiscard]] static constexpr std::uint8_t periodCode(Millis32 period) {
        // code 0 is one step, code n >= 1 is n + 2 steps: nothing at two
        if(period < 2 * timeStep) { return 0; }
        auto const t     = std::min(period, (maxPeriodCode + 2) * timeStep);
        auto const steps = (t + timeStep / 2).count() / timeStep.count();
        return static_cast<std::uint8_t>(steps < 3 ? 1 : steps - 2);
    }

    /// The period the part runs at with `code` in Reg1[6:0].
    [[nodiscard]] static constexpr Millis32 periodOfCode(std::uint8_t code) {
        return code == 0 ? timeStep : (code + 2U) * timeStep;
    }

    /// Reg2 for `on` of each cycle of `period`: in 1/256 of the period Reg1 then holds.
    [[nodiscard]] static constexpr std::uint8_t onCode(Millis32 on,
                                                       Millis32 period) {
        auto const actual = periodOfCode(periodCode(period)).count();
        auto const lit    = std::min(on.count(), actual);
        return static_cast<std::uint8_t>(
          std::min<std::uint32_t>(((lit * 256U) + (actual / 2U)) / actual, 255U));
    }

    /// The four bits of Reg5 for a rise or fall of `time`: code 0 is 2 ms, code n is n steps.
    [[nodiscard]] static constexpr std::uint8_t rampCode(Millis32 time) {
        if(time < Millis32{65}) { return 0; }   // nearer to 2 ms than to 128 ms
        auto const t = std::min(time, 15 * timeStep);
        return static_cast<std::uint8_t>((t + timeStep / 2).count() / timeStep.count());
    }

    /// Red, green and blue, 0 meaning off, steady or flashing.
    struct Colour {
        using Value = Rgb;

        static constexpr std::size_t bytes = 7;
        static constexpr Value       initial{0, 0, 0};

        /// The ramp byte, the three currents in the chip's D1 D2 D3 order, each from the colour
        /// `Wiring` puts there, the flash period and on-time, then channel control last, so a
        /// channel is switched on at its new current and timing. Channel control, two bits a
        /// channel ("Reg4 LED Enable Control"): 00 off, 01 always on, 10 flash timer 1.
        [[nodiscard]] static constexpr std::array<Engine::Step,
                                                  7>
        encode(Value const&         value,
               std::span<std::byte> buffer) {
            std::array<std::uint8_t, 3> level{};
            level[Wire.red]        = value.r;
            level[Wire.green]      = value.g;
            level[Wire.blue]       = value.b;
            bool const     flashes = value.flash.period != Millis32::zero();
            unsigned const lit     = flashes ? 0x02U : 0x01U;
            unsigned       control = 0;
            for(std::size_t i = 0; i < 3; ++i) {
                if(level[i] != 0) { control |= lit << (2 * i); }
                buffer[2 + i] = std::byte{code(level[i])};
            }
            buffer[0] = static_cast<std::byte>(control);
            buffer[1]
              = static_cast<std::byte>((static_cast<unsigned>(rampCode(value.flash.fall)) << 4U)
                                       | rampCode(value.flash.rise));
            buffer[5] = std::byte{periodCode(value.flash.period)};
            buffer[6]
              = std::byte{flashes ? onCode(value.flash.on, value.flash.period) : std::uint8_t{0}};
            return {Engine::Step::writeBuffer({.reg = 0x05, .offset = 1, .count = 1}),
                    Engine::Step::writeBuffer({.reg = 0x06, .offset = 2, .count = 1}),
                    Engine::Step::writeBuffer({.reg = 0x07, .offset = 3, .count = 1}),
                    Engine::Step::writeBuffer({.reg = 0x08, .offset = 4, .count = 1}),
                    Engine::Step::writeBuffer({.reg = 0x01, .offset = 5, .count = 1}),
                    Engine::Step::writeBuffer({.reg = 0x02, .offset = 6, .count = 1}),
                    Engine::Step::writeBuffer({.reg = 0x04, .offset = 0, .count = 1})};
        }
    };

    using Writes = Engine::List<Colour>;
};

}   // namespace Kvasir::I2C::Chips

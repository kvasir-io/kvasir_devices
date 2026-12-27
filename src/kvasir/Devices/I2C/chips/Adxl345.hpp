#pragma once

#include "../../Engine/Description.hpp"
#include "../../Engine/Groups.hpp"
#include "../Address.hpp"
#include "../Quantities.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace Kvasir::I2C::Chips {

/// Analog Devices ADXL345 (Rev. 0). One-byte registers, multi-byte reads auto-increment.
/// Bring-up: DEVID 0x00 = 0xE5; DATA_FORMAT 0x31 = 0x08 (full resolution, 2 g: 256 LSB/g,
/// about 4 mg/LSB, at every range); BW_RATE 0x2C = 0x0A (100 Hz); POWER_CTL 0x2D = 0x08
/// (measure). Data: INT_SOURCE 0x30 (DATA_READY bit 7), then six bytes from DATAX0 0x32,
/// int16 little-endian, in one burst. A frame without DATA_READY is Outcome::unchanged();
/// six bytes of 0xFF -- minus one count, 4 mg, on every axis at once, which is not a
/// reading a part in gravity gives -- is a bus that answered nothing and is rejected.
/// 0x53 (SDO low) or 0x1D.
struct Adxl345 {
    static constexpr std::string_view name = "ADXL345";
    /// Analog Devices ADXL345. ADXL345.md:614, :661: DEVID (0x00) is 0xE5.
    static constexpr std::array identity{
      Engine::RegisterCheck{"devid", 0x00, 1, true, 0xFF, 0xE5},
    };
    static constexpr Address7                address = 0x53;
    static constexpr std::array<Address7, 2> addresses{0x53, 0x1D};
    static constexpr std::size_t             registerBytes = 1;

    static constexpr std::array init{
      Engine::Step::write({.reg = 0x31, .payload = {0x08}}),
      Engine::Step::write({.reg = 0x2C, .payload = {0x0A}}),
      Engine::Step::write({.reg = 0x2D, .payload = {0x08}}),
    };

    using State = Engine::Groups::DeviceId;

    /// What the engine read of the Identity above, once it matched and before Init runs:
    /// `state().deviceId` is the part's own word, read once.
    static constexpr void identified(std::span<std::uint32_t const> ids,
                                     State&                         state) {
        state.deviceId = static_cast<std::uint16_t>(ids[0]);
    }

    struct Motion {
        static constexpr auto period = std::chrono::milliseconds{20};
        /// It converts by itself at 100 Hz: this long without a new frame is a part that lost its mode, and
        /// it is started again. After a dip of its supply it is in standby (POWER_CTL 0, ADXL345.md:632).
        static constexpr auto       staleAfter = std::chrono::seconds{5};
        static constexpr std::array steps{
          Engine::Step::read({.reg = 0x30, .count = 8})};   // INT_SOURCE, 0x31, DATAX0..DATAZ1

        struct Sample {
            MicroG x{}, y{}, z{};
        };

        /// 256 counts per g is 1'000'000 / 256 = 15625 / 4 ug a count, exact.
        [[nodiscard]] static constexpr Engine::Outcome<Sample> decode(Bytes data,
                                                                      Sample const&) {
            if((data.u8(0) & 0x80U) == 0) {
                return Engine::Outcome<Sample>::unchanged();
            }   // DATA_READY
            bool allOnes = true;
            for(std::size_t i = 2; i < 8; ++i) { allOnes = allOnes && data.u8(i) == 0xFF; }
            if(allOnes) { return Engine::Outcome<Sample>::reject(); }
            auto const axis = [&](std::size_t i) {
                return Units::microG(static_cast<std::int32_t>(data.s16le(2 + 2 * i)) * 15625 / 4);
            };
            return Engine::Outcome<Sample>::ok({axis(0), axis(1), axis(2)});
        }
    };

    using Reads = Engine::List<Motion>;
};

}   // namespace Kvasir::I2C::Chips

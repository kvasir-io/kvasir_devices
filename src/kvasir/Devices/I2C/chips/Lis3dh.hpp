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

namespace Lis3dhDetail {
    /// CTRL_REG4 FS (5:4): +-2, +-4, +-8, +-16 g.
    enum class Range : std::uint8_t { g2 = 0, g4 = 1, g8 = 2, g16 = 3 };

    /// Micro-g per digit of the twelve-bit high-resolution reading (Table 3: 1, 2, 4 and
    /// 12 mg/digit).
    inline constexpr std::array<MicroG, 4> accelPerDigit{Units::microG(1000),
                                                         Units::microG(2000),
                                                         Units::microG(4000),
                                                         Units::microG(12000)};
}   // namespace Lis3dhDetail

/// ST LIS3DH (Doc ID 17530). One-byte sub-address; bit 7 set makes a multi-byte read
/// auto-increment (5.1.1). Bring-up: WHO_AM_I 0x0F = 0x33; CTRL_REG1 0x20 = 0x57 (100 Hz,
/// X Y Z on); CTRL_REG4 0x23 = 0x88 (BDU, high resolution, 2 g: 1 mg per digit after
/// >> 4, Table 3; Table 9 calls LPen 0 with HR 1 "normal mode", but CTRL_REG4's HR bit is
/// "high-resolution output mode", and Linux st_accel runs it as the
/// 12-bit mode). Data: six bytes from 0x28 | 0x80, little-endian, left aligned 12 bit.
/// The range is the Initial of the Range write group and can be changed at run time.
/// 0x18 (SA0 low) or 0x19.
template<Lis3dhDetail::Range Range = Lis3dhDetail::Range::g2>
struct Lis3dhX {
    static constexpr std::string_view name = "LIS3DH";
    /// ST LIS3DH. LIS3DH.md:1059: WHO_AM_I (0Fh) is 33h.
    static constexpr std::array identity{
      Engine::RegisterCheck{"who-am-i", 0x0F, 1, true, 0xFF, 0x33},
    };
    static constexpr Address7                address = 0x18;
    static constexpr std::array<Address7, 2> addresses{0x18, 0x19};
    static constexpr std::size_t             registerBytes = 1;

    /// Table 5 gives a turn-on time of 1 ms at 100 Hz; the 5 ms wait after power-up is margin.
    static constexpr auto startupDelay = std::chrono::milliseconds{5};

    static constexpr std::uint8_t rangeCode = static_cast<std::uint8_t>(Range);
    /// BDU, HR, the range.
    static constexpr std::uint8_t ctrl4 = static_cast<std::uint8_t>(0x88U | (rangeCode << 4U));

    static constexpr std::array init{
      Engine::Step::write({.reg = 0x20, .payload = {0x57}}),
      Engine::Step::write({.reg = 0x23, .payload = {ctrl4}}),
    };

    struct State : Engine::Groups::DeviceId {
        std::uint8_t range{rangeCode};   ///< CTRL_REG4 FS as written now
    };

    /// What the engine read of the Identity above, once it matched and before Init runs:
    /// `state().deviceId` is the part's own word, read once.
    static constexpr void identified(std::span<std::uint32_t const> ids,
                                     State&                         state) {
        state.range    = rangeCode;
        state.deviceId = static_cast<std::uint16_t>(ids[0]);
    }

    struct Motion {
        static constexpr auto period = std::chrono::milliseconds{20};
        /// It converts by itself at 100 Hz: this long without a new frame is a part that lost its mode, and
        /// it is started again. After a dip of its supply it is in power-down (CTRL_REG1 07h, ODR 0,
        /// LIS3DH.md:1062).
        static constexpr auto staleAfter = std::chrono::seconds{5};
        /// STATUS_REG (0x27) first, then the outputs: a frame is a sample only with ZYXDA (bit 3, "a new set of data is
        /// available", LIS3DH datasheet 8.15 Table 40/41; the converted table merges two cells, the bit is the fifth
        /// of eight from bit 7).
        static constexpr std::array steps{
          Engine::Step::read({.reg = 0x27, .count = 1, .offset = 6}),   // STATUS_REG
          Engine::Step::read(
            {.reg = 0x80 | 0x28, .count = 6, .offset = 0}),   // OUT_X_L.., auto-increment
        };

        static constexpr std::uint8_t zyxda = 0x08U;

        struct Sample {
            MicroG x{}, y{}, z{};
        };

        /// Left aligned: the twelve significant bits sit in 15:4. A frame without ZYXDA - a poll before the first
        /// conversion, whose outputs read 0, or one between two samples - is Outcome::unchanged().
        [[nodiscard]] static constexpr Engine::Outcome<Sample> decode(Bytes        data,
                                                                      State const& state) {
            if((data.u8(6) & zyxda) == 0) { return Engine::Outcome<Sample>::unchanged(); }
            auto const perDigit = Units::value(Lis3dhDetail::accelPerDigit[state.range & 0x03U]);
            auto const axis     = [&](std::size_t i) {
                return Units::microG(static_cast<std::int32_t>(data.s16le(2 * i) >> 4) * perDigit);
            };
            return Engine::Outcome<Sample>::ok({axis(0), axis(1), axis(2)});
        }
    };

    /// CTRL_REG4's FS (5:4), with BDU and HR kept; changeable at run time.
    struct RangeSetting {
        using Value                          = Lis3dhDetail::Range;
        static constexpr std::size_t bytes   = 1;
        static constexpr Value       initial = Range;

        [[nodiscard]] static constexpr Engine::Step encode(Value const&         value,
                                                           std::span<std::byte> buffer) {
            buffer[0] = static_cast<std::byte>(0x88U | (static_cast<unsigned>(value) << 4U));
            return Engine::Step::writeBuffer({.reg = 0x23, .offset = 0, .count = 1});
        }

        static constexpr void applied(Value const& value,
                                      State&       state) {
            state.range = static_cast<std::uint8_t>(value);
        }
    };

    using Reads  = Engine::List<Motion>;
    using Writes = Engine::List<RangeSetting>;
};

/// The part at +-2 g.
using Lis3dh = Lis3dhX<>;

}   // namespace Kvasir::I2C::Chips

/// What must not compile, built by ctest and judged by its error (test/i2c/CMakeLists.txt): a read group's staleAfter
///   STALE_FAIL_NUMBER      as a bare number
///   STALE_FAIL_ON_DEMAND   of a group without a period
///   STALE_FAIL_SHORT       shorter than the period
#include "Harness.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <kvasir/Devices/I2C/Device.hpp>
#include <string_view>

namespace {

struct Chip {
    static constexpr std::string_view      name          = "CHIP";
    static constexpr Kvasir::I2C::Address7 address       = 0x21;
    static constexpr std::size_t           registerBytes = 1;

    struct Value {
#if !defined(STALE_FAIL_ON_DEMAND)
        static constexpr auto period = std::chrono::milliseconds{500};
#endif
#if defined(STALE_FAIL_NUMBER)
        static constexpr int staleAfter = 5000;
#elif defined(STALE_FAIL_SHORT)
        static constexpr auto staleAfter = std::chrono::milliseconds{100};
#else
        static constexpr auto staleAfter = std::chrono::seconds{5};
#endif
        static constexpr std::array steps{
          Kvasir::Engine::Step::read({.reg = 0x01, .count = 1, .offset = 0})};
        using Sample = std::uint8_t;

        [[nodiscard]] static constexpr Sample decode(Kvasir::Bytes data) { return data.u8(0); }
    };

    using Reads = Kvasir::Engine::List<Value>;
};

}   // namespace

int main() {
    [[maybe_unused]] Kvasir::Test::Dev<Chip> device{};
    return 0;
}

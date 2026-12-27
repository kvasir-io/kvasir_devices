/// Every SPI driver with MISO floating low and high: none may take that for a part or write a
/// configuration to it. Also the one place every driver is instantiated on the host.
#include "Harness.hpp"

#include <chrono>
#include <cstddef>
#include <kd/Check.hpp>
#include <kvasir/Devices/SPI/SdCard.hpp>
#include <kvasir/Devices/SPI/chips/Ad7124.hpp>
#include <kvasir/Devices/SPI/chips/Ads131m0X.hpp>
#include <kvasir/Devices/SPI/chips/Ads8675.hpp>
#include <kvasir/Devices/SPI/chips/Bme280.hpp>
#include <kvasir/Devices/SPI/chips/Ltc2400.hpp>
#include <kvasir/Devices/SPI/chips/Ltc2641.hpp>
#include <kvasir/Devices/SPI/chips/Max31865.hpp>
#include <kvasir/Devices/SPI/chips/Max7219.hpp>
#include <kvasir/Devices/SPI/chips/Mpu9250.hpp>
#include <kvasir/Devices/SPI/chips/NorFlash.hpp>
#include <support/FakeClock.hpp>

using namespace std::chrono_literals;
using namespace Kvasir::Test;
using Kvasir::Test::Spi::Pins;
namespace A = Kvasir::SPI;

namespace {

struct Tag {};

using Bus = QueuedSpi::Bus<Tag>;

struct Adc131Config {
    static constexpr std::size_t channels = 2;
};

std::uint8_t level{};

void fresh(std::uint8_t l) {
    level = l;
    Spi::Harness::fresh<Bus>();
    Bus::floating = l;
}

/// Runs `turn` for `span`; DRDY/RVS float to MISO's level, so either sense is met in one run.
template<typename BusTurn>
void run(std::chrono::milliseconds span,
         BusTurn                   turn) {
    // 1 ms turns, the clock first; every turn the floating lines are put back to MISO's level
    Spi::Harness::runFor<Bus>(turn,
                              span,
                              Spi::Loop{.step = 1ms, .order = Spi::ClockOrder::first},
                              [] {
                                  Pins::level[Spi::Drdy::id] = level != 0;
                                  Pins::level[Spi::Rvs::id]  = level != 0;
                              });
}

/// Frames longer than a command byte with CS low: a configuration written to nothing.
std::size_t configurationFrames() {
    std::size_t n = 0;
    for(auto const& f : Bus::frames) { n += (f.selected && f.mosi.size() > 2) ? 1U : 0U; }
    return n;
}

void all(std::uint8_t l) {
    testCase(l == 0 ? "no part, MISO low" : "no part, MISO high");

    fresh(l);
    A::Device<Bus, FakeClock, A::Chips::Bme280, Spi::Cs> bme{};
    Spi::BusScope<Bus> const                             bmeScope{};
    run(5s, [&] { bme.turn(); });
    check(!bme.answering() && configurationFrames() == 0, "BME280: not answering, nothing written");
    check(Pins::level[Spi::Cs::id], "BME280: CS high");

    fresh(l);
    A::Device<Bus, FakeClock, A::Chips::Mpu9250, Spi::Cs> mpu{};
    Spi::BusScope<Bus> const                              mpuScope{};
    run(5s, [&] { mpu.turn(); });
    check(!mpu.answering() && configurationFrames() == 0,
          "MPU-9250: not answering, nothing written");

    fresh(l);
    A::Max31865<Bus, FakeClock, Spi::Cs, Spi::Drdy> rtd{};
    Spi::BusScope<Bus> const                        rtdScope{};
    run(5s, [&] { rtd.turn(); });
    check(!rtd.answering() && !rtd.temperature(), "MAX31865: not answering, no reading");
    check(Pins::level[Spi::Cs::id], "MAX31865: CS high");

    fresh(l);
    A::Ad7124<Bus, FakeClock, Spi::Cs> adc{};
    Spi::BusScope<Bus> const           adcScope{};
    run(5s, [&] { adc.turn(); });
    check(!adc.answering() && adc.conversions() == 0, "AD7124: not answering, nothing converted");
    std::size_t configured = 0;
    for(auto const& f : Bus::frames) {
        configured += (f.mosi.size() > 1 && f.mosi[0] == 0x07) ? 1U : 0U;
    }
    checkEq(configured, 0U, "AD7124: no ERROR_EN written to nothing");

    fresh(l);
    A::NorFlash<Bus, FakeClock, Spi::Cs> flash{};
    Spi::BusScope<Bus> const             flashScope{};
    static_cast<void>(flash.readJedec());
    run(1s, [&] {
        flash.turn();
        if(flash.takeDone() && !flash.answering()) { static_cast<void>(flash.readJedec()); }
    });
    check(!flash.answering(), "NOR flash: no JEDEC id from nothing");
    check(flash.absent(), "NOR flash: reported absent");

    fresh(l);
    A::Max7219<Bus, FakeClock, Spi::Cs> leds{};
    Spi::BusScope<Bus> const            ledsScope{};
    run(2s, [&] { leds.turn(); });
    check(leds.answering(), "MAX7219: write-only, so the frames going out is all it can say");
    check(Pins::level[Spi::Cs::id], "MAX7219: LOAD high between frames");

    fresh(l);
    std::uint32_t                                           got = 0;
    A::Ads8675<Bus, FakeClock, Spi::Cs, Spi::Rvs, Spi::Rst> ads{
      [&](Kvasir::Units::MicroVolt) { ++got; }};
    run(3s, [&] {
        ads.turn();
        ads.sampleCallback();
        ads.pinInterrupt();
    });
    check(!ads.ready() && got == 0, "ADS8675: RANGE_SEL not read back, no samples");
    check(ads.link() == Kvasir::Link::absent, "ADS8675: absent");

    fresh(l);
    A::Ads131m0X<Bus, FakeClock, Spi::Cs, Spi::Drdy, Adc131Config> m0x{};
    Spi::BusScope<Bus> const                                       m0xScope{};
    run(3s, [&] { m0x.turn(); });
    check(!m0x.answering() && !m0x.valid(), "ADS131M0x: no reset acknowledge, no reading");
    check(Pins::level[Spi::Cs::id], "ADS131M0x: CS high");

    fresh(l);
    A::Ltc2400::Reader<Bus, FakeClock, Spi::Cs, Spi::Drdy> ltc{};
    Spi::BusScope<Bus> const                               ltcScope{};
    run(3s, [&] { ltc.turn(); });
    check(!ltc.valid() && ltc.link() == Kvasir::Link::absent, "LTC2401: no reading, absent");

    fresh(l);
    A::Ltc2641::Dac<Bus, Spi::Cs> dac{};
    Spi::BusScope<Bus> const      dacScope{};
    dac.write(0x8000);
    run(10ms, [] {});
    check(dac.writes() == 1 && Pins::level[Spi::Cs::id],
          "LTC2641: write-only, so the frame going out is all it can say; CS high after it");

    fresh(l);
    A::SdCard<Bus, FakeClock, Spi::Cs> card{};
    Spi::BusScope<Bus> const           cardScope{};
    run(3s, [&] { card.turn(); });
    check(!card.up(), "SD card: not up");
}

}   // namespace

int main() {
    all(0x00);
    all(0xFF);
    return finish();
}

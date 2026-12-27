# kvasir_devices

Drivers for the parts around the chip, for firmware on the [Kvasir SDK](https://github.com/kvasir-io/Kvasir_SDK):
sensors, converters, memories, displays and touch controllers on I2C, SPI and 1-Wire, buttons and encoders, a USB
device, and a TCP/IP stack. Header-only, C++26, no heap.

## A sensor

A part on I2C or SPI is a description: its address, how it is brought up, what is read from it and how often. One engine
runs them all. This logs the light level of a BH1750 once a second; it is a whole `src/main.cpp` for the
[RP2350 template](https://github.com/kvasir-io/rp2350_template), with `kvasir::devices` added under `LIBRARIES` in its
`CMakeLists.txt`:

```cpp
#include "HWConfig.hpp"

#include <chip/rp_common/I2CQueued.hpp>
#include <kvasir/Devices/I2C/Device.hpp>
#include <kvasir/Devices/I2C/chips/Bh1750.hpp>
#include <kvasir/Runtime/Standard.hpp>
#include <kvasir/StartUp/StartUp.hpp>
#include <kvasir/Util/Periodic.hpp>

struct I2cConfig {
    static constexpr auto clockSpeed     = HW::clockSpeedValue;
    static constexpr auto instance       = 0;
    static constexpr auto sdaPinLocation = Kvasir::Io::PinLocation<0, 4>{};
    static constexpr auto sclPinLocation = Kvasir::Io::PinLocation<0, 5>{};
    static constexpr auto baudRate       = 400'000;
    static constexpr auto isrPriority    = 0;   // the level of SysTick, see below
};

using Clock = HW::SystickClock;

// the queued I2C master: up to 4 requests, 16 bytes of callback each
using I2c    = Kvasir::I2C::I2CBehaviorQueued<I2cConfig, Clock, 4, 16>;
using Sensor = Kvasir::I2C::Device<I2c, Clock, Kvasir::I2C::Chips::Bh1750>;

using Startup = Kvasir::Startup::Startup<HW::ClockSettings,
                                         Clock,
                                         HW::ComBackend,
                                         Kvasir::Runtime::Standard<Clock>,
                                         HW::PinConfig,
                                         I2c>;

int main() {
    Sensor               light{};
    Kvasir::Every<Clock> log{std::chrono::seconds{1}};

    while(true) {
        light.turn();   // bring-up, the cyclic read, and the retries while the part does not answer
        if(log.due()) {
            if(light.valid()) {
                UC_LOG_I("{}", light.latest().lux());
            } else {
                UC_LOG_I("no reading yet: {}", light.link());
            }
        }
        Startup::run<Kvasir::Hook::MainLoop>();   // turns the listed drivers, the I2C bus among them
    }
}

template struct Kvasir::Startup::Start<Startup>;
```

What to know about a device:

- **It is turned.** `turn()` once per turn of the loop never waits: it starts a transfer when one is due and takes the
  answer of an earlier one. The device is an object of yours, so you call its `turn()`. The bus is in the Startup list,
  so `Startup::run<Kvasir::Hook::MainLoop>()` turns it: do not call `I2c::turn()` as well.
- **It recovers by itself.** A part that does not answer is parked, asked again after 1, 2, 4 ... 30 s and brought up
  from the start when it is back. `valid()` says whether there is a reading, `link()` what is wrong.
- **Its bus has an interrupt**, and `isrPriority` is its level (0 is the most urgent). The template's log takes lines
  from interrupts of one level only, and SysTick is at 0. With another level the build stops and says so; which log
  takes several levels is in [uc_log](https://github.com/dominicpoeschko/uc_log)'s README, "ISR log rings".
- **A reading has its unit.** `lux()`, `temperature()` and the like are [mp-units](https://github.com/mpusz/mp-units)
  quantities.
- **Its config is a struct** of `static constexpr` members in lowerCamel (`address`, `probeInterval`, `maxRetries` ...).
  A name the driver does not know is not read, and the default applies without a word: take the names from the header.

Several devices on one bus: `I2C/Bus.hpp` turns them together. Behind a switch: `I2C/Mux.hpp`. The contract of a
description, to write one for a new part: the comment at the top of `Engine/Device.hpp`; `I2C/chips/Bh1750.hpp` is the
smallest.

## What there is

Below `src/kvasir/Devices`; one header per part.

| Kind | Parts |
|---|---|
| temperature, humidity | ADT7420, AHT20, DHT20, HDC1080, HTU21D, MCP9808, MLX90614, SHT3x, SHT4x, SHTC3, TC74, TMP102, TMP1075, TMP117, MAX31865 (SPI), MAX31820 / DS18B20 (1-Wire) |
| pressure, air | BME280, BMP180, DPS310, MPL3115A2, SCD4x, SGP40 |
| light, distance | APDS-9960, AS7341, BH1750, LTR-390, LTR-507, OPT3001, OPT4048, TCS34725, TSL2561, TSL2591, VCNL4040, VEML6030, VL53L1X |
| motion, magnetic field | ADXL345, AS5600, BMA456, HMC5883L, IIS2DULPX, LIS3DH, LSM303AGR, LSM6DS3, LSM9DS1, MMA8451, MPU-6050, MPU-9250 (SPI), QMI8658, TLV493D, TMAG5273 |
| converters, power | AD5665, AD7124 (SPI), AD7291, ADS1015, ADS1115, ADS1219, ADS131M0x (SPI), ADS8675 (SPI), DS3502, INA219, INA226, INA228, INA238, INA3221, LTC2400 (SPI), LTC2641 (SPI), MCP3221, MCP3421, MCP4018, MCP4725, MCP47A1, NAU7802 |
| expanders, LEDs, touch | ALED7709, CY8CMBR3102, HT16K33, KTD2026, KTD2061, MAX7219 (SPI), MPR121, PCA9557, PCA9685, PCA9956B, PCF8574, MCP23017, TCA9548A, TCA9555, touch controllers (`I2C/chips/Touch.hpp`) |
| displays | SSD1306 and relatives, HD44780 behind a PCF8574, ST7789, ST77916, CO5300, SSD1680 e-paper, segment displays |
| memory, clock | AT24Cxx, 24AA025E48, 11AA02E48, CY15B064J, NOR flash (SPI), SD card (SPI), DS1307, PCF85063A, RV-8803 |
| other | AXP2101, EMC2101, ES8311, LMK1D1208I, GNSS receivers (PA1010D, SAM-M8Q; NMEA and UBX on a UART) |
| without a bus | push button, rotary encoder, debounce |

- `src/kvasir/Devices/USB`: a USB device (CDC serial port, vendor bulk, HID, WinUSB) on the chip package's backend.
- `src/kvasir/Net`: the TCP/IP stack `Kvasir::Net` with its link drivers (W5500, CH390, LAN8650/1, CYW43 radio); start
  with [docs/Net/README.md](docs/Net/README.md).
- `src/kvasir/Swd`: a debug probe's side of Serial Wire Debug.

The CMake target `kvasir::devices` carries all of it. Parts of it: `kvasir::bus` (what the chip packages' bus drivers
build on), `kvasir::net` (the stack alone, which also builds on a PC) and `kvasir::swd`.

## Tests

`test/` runs on a PC, without a part: `cmake -S test -B build/test && cmake --build build/test && ctest --test-dir
build/test`.

## License

[MIT](LICENSE)

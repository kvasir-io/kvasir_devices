/// Temperature, humidity, pressure and gas: the Bosch, Sensirion and TI parts and their
/// kin, each against a model of the part on the wire.
#include "Harness.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <kvasir/Devices/I2C/Device.hpp>
#include <kvasir/Devices/I2C/chips/All.hpp>
#include <map>
#include <memory>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

using namespace std::chrono_literals;
using namespace Kvasir::Test;
using namespace Kvasir::I2C;
namespace Units = Kvasir::Units;

namespace {

// -- compile-time decode helpers ----------------------------------------------------------

/// checkNear's comparison, for a static_assert: a quantity as the number in its own unit.
template<typename Q>
constexpr bool within(Q const& q,
                      double   want,
                      double   tol) {
    auto const x = static_cast<double>(CheckImpl::plain(q));
    return (x > want ? x - want : want - x) <= tol;
}

/// Sensirion words, each followed by its CRC, as a decode sees them.
template<typename... W>
    requires(std::integral<W> && ...)
constexpr std::array<std::byte,
                     3 * sizeof...(W)>
crcWords(W... ws) {
    std::array<std::byte, 3 * sizeof...(W)> out{};
    std::size_t                             i = 0;
    for(auto const w : {static_cast<std::uint16_t>(ws)...}) {
        for(auto const b : Kvasir::Sensirion::framed(w)) { out[i++] = static_cast<std::byte>(b); }
    }
    return out;
}

/// Two frames back to back.
template<std::size_t N,
         std::size_t M>
constexpr std::array<std::byte,
                     N + M>
join(std::array<std::byte,
                N> const& a,
     std::array<std::byte,
                M> const& b) {
    std::array<std::byte, N + M> out{};
    for(std::size_t i = 0; i < N; ++i) { out[i] = a[i]; }
    for(std::size_t i = 0; i < M; ++i) { out[N + i] = b[i]; }
    return out;
}

/// The BME280 trimming the bme280() model serves, as setup() leaves it.
constexpr Chips::Bme280::State bmeTrim() {
    Chips::Bme280::State t{};
    t.t1 = 27504;
    t.t2 = 26435;
    t.t3 = -1000;
    t.p  = {36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000};
    t.h1 = 75;
    t.h2 = 369;
    t.h3 = 0;
    t.h4 = 311;
    t.h5 = 50;
    t.h6 = 30;
    return t;
}

// -- the common parts ---------------------------------------------------------------------

void bme280() {
    I2cCase          testcase{"BME280"};
    RegisterModel<1> m{0x76};
    m.set(0xD0, {0x60});
    auto const le = [&](std::uint32_t reg, std::int32_t v) {
        m.set(reg,
              {static_cast<std::uint8_t>(v & 0xFF), static_cast<std::uint8_t>((v >> 8) & 0xFF)});
    };
    le(0x88, 27504);
    le(0x8A, 26435);
    le(0x8C, -1000);
    le(0x8E, 36477);
    le(0x90, -10685);
    le(0x92, 3024);
    le(0x94, 2855);
    le(0x96, 140);
    le(0x98, -7);
    le(0x9A, 15500);
    le(0x9C, -14600);
    le(0x9E, 6000);
    m.set(0xA1, {75});
    le(0xE1, 369);
    m.set(0xE3, {0});
    m.set(0xE4, {0x13, 0x27, 0x03});
    m.set(0xE7, {30});
    m.set(0xF7, {0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00, 0x60, 0x00});
    m.readOnly       = {0xF7, 0xF8, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xD0};
    FakeBus::respond = std::ref(m);

    Dev<Chips::Bme280> d{};
    check(runUntil(d, [&] { return d.answering(); }, 500ms), "bring-up completes");
    check(d.identified() && d.state().deviceId == 0x60, "chip id 0x60");
    check(writes() == std::vector<std::vector<std::uint8_t>>{{0xE0, 0xB6}, {0xF2, 0x01}, {0xF5, 0xA0}, {0xF4, 0x27}},
          "reset, ctrl_hum, config while still asleep, then ctrl_meas into normal mode");
    checkEq(d.state().t1, 27504U, "trimming decoded");
    checkEq(d.state().h4, 311, "H4 nibbles");
    checkEq(d.state().h5, 50, "H5 nibbles");
    check(runUntil(d, [&] { return d.samples() == 1; }, 2s), "first sample");
    checkEq(d.latest().temperature, 2508, "the model's frame reached the decode");
    // press 0x655AC, temp 0x7EED0, hum 0x6000 against the trimming above; 0x80000 and 0x8000
    // are the skipped values the registers hold before the first conversion: rejected
    static_assert([] {
        auto const f   = frame(0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00, 0x60, 0x00);
        auto const got = Chips::Bme280::Measurement::decode(Kvasir::Bytes{f}, bmeTrim());
        auto const noT = frame(0x65, 0x5A, 0xC0, 0x80, 0x00, 0x00, 0x60, 0x00);
        auto const noP = frame(0x80, 0x00, 0x00, 0x7E, 0xED, 0x00, 0x60, 0x00);
        auto const noH = frame(0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00, 0x80, 0x00);
        return isOk(got) && equal(got.value.temperature, 2508)
            && within(got.value.pressure, 100653, 2)
            && got.value.humidity <= Units::milliPercent(100000)
            && isReject(Chips::Bme280::Measurement::decode(Kvasir::Bytes{noT}, bmeTrim()))
            && isReject(Chips::Bme280::Measurement::decode(Kvasir::Bytes{noP}, bmeTrim()))
            && isReject(Chips::Bme280::Measurement::decode(Kvasir::Bytes{noH}, bmeTrim()));
    }());
    auto const t0 = FakeClock::now();
    check(runUntil(d, [&] { return d.samples() == 2; }, 3s), "second sample");
    check(FakeClock::now() - t0 >= 990ms, "one a second");
    checkEq(Log::warnings, 0, "no warnings");

    testcase.next("BMP280");
    m.set(0xD0, {0x58});
    FakeBus::respond = std::ref(m);
    Dev<Chips::Bmp280> p{};
    check(runUntil(p, [&] { return p.samples() == 1; }, 2s), "first sample");
    check(!hasWrite({0xF2, 0x01}), "no ctrl_hum on a BMP280");
    checkEq(p.latest().temperature, 2508, "the model's frame reached the decode");
    // the same six bytes without the humidity word
    static_assert([] {
        auto const f   = frame(0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00);
        auto const got = Chips::Bmp280::Measurement::decode(Kvasir::Bytes{f}, bmeTrim());
        return isOk(got) && equal(got.value.temperature, 2508)
            && within(got.value.pressure, 100653, 2) && equal(got.value.humidity, 0U);
    }());
}

void sht3x() {
    I2cCase const             testcase{"SHT3x"};
    std::vector<std::uint8_t> reply;
    bool                      corrupt = false;
    ScopedHook const          answering{
      FakeBus::respond,
      [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
          if(addr != 0x44) { return FakeBus::Result::nack; }
          if(!sent.empty()) {
              auto const cmd = static_cast<std::uint16_t>((static_cast<std::uint8_t>(sent[0]) << 8)
                                                          | static_cast<std::uint8_t>(sent[1]));
              if(cmd == 0xF32D) { reply = withCrc(0x8010); }
              if(cmd == 0x2400) {
                  reply         = withCrc(0x6666);
                  auto const rh = withCrc(0x8000);
                  reply.insert(reply.end(), rh.begin(), rh.end());
                  if(corrupt) { reply[2] ^= 0xFF; }
              }
              return FakeBus::Result::ok;
          }
          if(recv.size() != reply.size()) { return FakeBus::Result::failed; }
          for(std::size_t i = 0; i < recv.size(); ++i) {
              recv[i] = static_cast<std::byte>(reply[i]);
          }
          return FakeBus::Result::ok;
      }};
    Dev<Chips::Sht3x> d{};
    check(runUntil(d, [&] { return d.samples() == 1; }, 2s), "first sample");
    check(writes() == std::vector<std::vector<std::uint8_t>>{{0x30, 0x93}, {0x30, 0xA2}, {0xF3, 0x2D}, {0x24, 0x00}}, "break, reset, status, measure");
    check(d.identified(), "status CRC ok");
    checkEq(d.state().status, 0x8010U, "status");
    checkNear(d.latest().temperature, 2500, 1, "the model's frame reached the decode");
    // 0x6666 is 25.00 degC, 0x8000 50.00 %RH; a corrupt first CRC is rejected
    static_assert([] {
        auto const f   = crcWords(0x6666, 0x8000);
        auto const got = Chips::Sht3x::Measurement::decode(Kvasir::Bytes{f});
        auto       bad = f;
        bad[2] ^= std::byte{0xFF};
        return isOk(got) && within(got.value.temperature, 2500, 1)
            && within(got.value.humidity, 5000, 1)
            && isReject(Chips::Sht3x::Measurement::decode(Kvasir::Bytes{bad}));
    }());
    check(FakeBus::log[5].at - FakeBus::log[4].at >= 15ms, "conversion wait");
    corrupt = true;
    check(runUntil(d, [&] { return d.rejected() == 1; }, 3s), "a corrupt CRC is rejected");
    checkEq(d.samples(), 1U, "and not a sample");
    // the heater: a command each way, nothing until it is asked for
    using Heater = Chips::Sht3x::Heater;
    check(!hasWrite({0x30, 0x6D}) && !hasWrite({0x30, 0x66}), "no heater command by itself");
    static_cast<void>(d.set<Heater>(Chips::Sht3xDetail::Heater::on));
    check(runUntil(d, [&] { return hasWrite({0x30, 0x6D}); }, 2s), "heater enable 0x306D");
    static_cast<void>(d.set<Heater>(Chips::Sht3xDetail::Heater::off));
    check(runUntil(d, [&] { return hasWrite({0x30, 0x66}); }, 2s), "heater disable 0x3066");
}

void aht20() {
    I2cCase const    testcase{"AHT20"};
    bool             triggered = false;
    int              busyLeft  = 2;   // the first two frames read say busy; a retry re-triggers
    int              triggers  = 0;
    ScopedHook const answering{
      FakeBus::respond,
      [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
          if(addr != 0x38) { return FakeBus::Result::nack; }
          if(!sent.empty()) {
              if(static_cast<std::uint8_t>(sent[0]) == 0xAC) {
                  triggered = true;
                  ++triggers;
              }
              return FakeBus::Result::ok;
          }
          if(recv.size() == 1) {
              recv[0] = std::byte{0x18};
              return FakeBus::Result::ok;
          }
          if(recv.size() == 7 && triggered) {
              if(busyLeft > 0) {
                  --busyLeft;
                  recv[0] = std::byte{0x9C};
                  return FakeBus::Result::ok;
              }
              std::array<std::byte, 6> f{std::byte{0x1C},
                                         std::byte{0x80},
                                         std::byte{0x00},
                                         std::byte{0x06},
                                         std::byte{0x66},
                                         std::byte{0x66}};
              for(std::size_t i = 0; i < 6; ++i) { recv[i] = f[i]; }
              recv[6] = static_cast<std::byte>(Kvasir::Sensirion::crc8(Kvasir::Bytes{f}));
              return FakeBus::Result::ok;
          }
          return FakeBus::Result::failed;
      }};
    Dev<Chips::Aht20> d{};
    check(runUntil(d, [&] { return d.samples() == 1; }, 3s), "first sample");
    check(FakeBus::log[0].at >= FakeClock::time_point{} + 1s + 100ms, "100 ms power-up");
    check(writes()[0] == std::vector<std::uint8_t>{0xBA}
            && writes()[1] == std::vector<std::uint8_t>{0xBE, 0x08, 0x00}
            && writes()[2] == std::vector<std::uint8_t>{0xAC, 0x33, 0x00},
          "reset, init, trigger");
    check(d.identified(), "calibrated");
    std::size_t reads7 = 0;
    for(auto const& t : FakeBus::log) { reads7 += t.isRead() && t.recvLen == 7 ? 1U : 0U; }
    checkEq(reads7, 3U, "two busy frames, each answered by a fresh trigger, then the frame");
    checkEq(triggers, 3, "three triggers");
    checkNear(d.latest().humidity, 5000, 1, "the model's frame reached the decode");
    // RH 0x80000 is 50.00 %, T 0x66666 30.00 degC, CRC over the six; busy bit 7 is a retry
    static_assert([] {
        auto const body = frame(0x1C, 0x80, 0x00, 0x06, 0x66, 0x66);
        auto const f    = join(body, frame(Kvasir::Sensirion::crc8(Kvasir::Bytes{body})));
        auto const got  = Chips::Aht20::Measurement::decode(Kvasir::Bytes{f});
        auto const busy = frame(0x9C, 0, 0, 0, 0, 0, 0);
        return isOk(got) && within(got.value.humidity, 5000, 1)
            && within(got.value.temperature, 3000, 1)
            && isRetry(Chips::Aht20::Measurement::decode(Kvasir::Bytes{busy}));
    }());
    checkEq(d.rejected(), 0U, "nothing rejected");
}

void sht4x() {
    I2cCase const testcase{"SHT4x"};
    CommandModel  m{0x44};
    m.replies[0x89]  = words({0x1234, 0x5678});
    m.replies[0xFD]  = words({0x6666, 0x72B0});   // 25.0 degC, -6 + 125 * 29360 / 65535 = 50.0 %
    FakeBus::respond = std::ref(m);
    Dev<Chips::Sht4x> d{};
    check(runUntil(d, [&] { return d.samples() == 1; }, 2s), "first sample");
    check(d.identified() && d.state().serial == 0x12345678U, "serial");
    check(m.commands[0] == 0x94 && m.commands[1] == 0x89 && m.commands[2] == 0xFD,
          "reset, serial, measure");
    checkNear(d.latest().temperature, 2500, 1, "the model's frame reached the decode");
    // 0x6666 is 25.0 degC, -6 + 125 x 0x72B0 / 65535 is 50.0 %RH
    static_assert([] {
        auto const f   = crcWords(0x6666, 0x72B0);
        auto const got = Chips::Sht4x::Measurement::decode(Kvasir::Bytes{f});
        return isOk(got) && within(got.value.temperature, 2500, 1)
            && within(got.value.humidity, 5000, 1);
    }());
    // the heated measurement: on demand only, its own command, the same frame
    using Heated       = Chips::Sht4x::Heated;
    m.replies[0x24]    = words({0x7333, 0x6000});   // 33.75 degC: warmer, and drier
    auto const before  = m.commands.size();
    auto const samples = d.samples<Heated>();
    runFor(d, 3s);
    check(
      std::find(m.commands.begin() + static_cast<std::ptrdiff_t>(before), m.commands.end(), 0x24)
        == m.commands.end(),
      "never by itself");
    auto const ticket = d.request<Heated>();
    check(runUntil(
            d,
            [&] { return d.answer<Heated>(ticket) == Kvasir::Engine::Answer::ok; },
            2s),
          "asked for, answered");
    checkEq(d.samples<Heated>(), samples + 1, "one heated sample");
    check(d.latest<Heated>().temperature > d.latest().temperature,
          "and latest() is still the unheated one");
}

void shtc3() {
    I2cCase const testcase{"SHTC3"};
    CommandModel  m{0x70};
    m.replies[0xEFC8] = words({0x0807});
    m.replies[0x7866] = words({0x6666, 0x8000});
    FakeBus::respond  = std::ref(m);
    Dev<Chips::Shtc3> d{};
    check(runUntil(d, [&] { return d.samples() == 1; }, 2s), "first sample");
    check(d.identified(), "ID 0x0807 pattern");
    check(m.commands
            == std::vector<
              std::uint16_t>{0x3517, 0x805D, 0x3517, 0xEFC8, 0xB098, 0x3517, 0x7866, 0xB098},
          "wake, reset, wake, id, sleep; wake, measure, sleep");
    checkNear(d.latest().temperature, 2500, 1, "the model's frame reached the decode");
    // 0x6666 is 25.00 degC, 0x8000 50.00 %RH
    static_assert([] {
        auto const f   = crcWords(0x6666, 0x8000);
        auto const got = Chips::Shtc3::Measurement::decode(Kvasir::Bytes{f});
        return isOk(got) && within(got.value.temperature, 2500, 1)
            && within(got.value.humidity, 5000, 1);
    }());
}

void htu21d() {
    I2cCase      testcase{"HTU21D"};
    CommandModel m{0x40};
    m.replies[0xF3]  = {0x4E, 0x85, 0x6B};   // datasheet: 7.04 degC, CRC 0x6B
    m.replies[0xF5]  = {0x68, 0x3A, 0x7C};   // datasheet: 44.8 %RH, CRC 0x7C
    FakeBus::respond = std::ref(m);
    Dev<Chips::Htu21d> d{};
    check(runUntil(d, [&] { return d.samples() == 1; }, 2s), "first sample");
    check(m.commands == std::vector<std::uint16_t>{0xFE, 0xF3, 0xF5}, "reset, T, RH");
    checkNear(d.latest().temperature, 704, 1, "the model's frames reached the decode");
    checkEq(d.latest().humidity, 4488U, "and the humidity word from the receive at offset 3");
    // the datasheet's words: 0x4E85 (CRC 0x6B) is 7.04 degC, 0x683A (CRC 0x7C) 44.8 %RH
    static_assert([] {
        auto const f   = frame(0x4E, 0x85, 0x6B, 0x68, 0x3A, 0x7C);
        auto const got = Chips::Htu21d::Measurement::decode(Kvasir::Bytes{f});
        return isOk(got) && within(got.value.temperature, 704, 1)
            && within(got.value.humidity, 4488, 10);
    }());

    testcase.next("Si7021");
    m.commands.clear();
    m.replies[0xFCC9] = {0x15, 0xFF, 0xB5, 0xFF, 0xFF, 0x2D};   // SNB_3..0, each pair with its CRC
    FakeBus::respond  = std::ref(m);
    Dev<Chips::Si7021> si{};
    check(runUntil(si, [&] { return si.samples() == 1; }, 2s), "first sample");
    check(si.identified() && si.state().deviceId == 0x15, "device id 0x15");
}

void hdc1080() {
    I2cCase const       testcase{"HDC1080"};
    RegisterModel<1, 2> m{0x40};
    m.set(0xFE, {0x54, 0x49, 0x10, 0x50});
    std::vector<std::uint8_t> result{0x66, 0x66, 0x80, 0x00};
    bool                      pointerOnly = false;
    ScopedHook const          answering{
      FakeBus::respond,
      [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
          if(addr != 0x40) { return FakeBus::Result::nack; }
          if(sent.size() == 1 && recv.empty()) {
              pointerOnly = static_cast<std::uint8_t>(sent[0]) == 0x00;
              return FakeBus::Result::ok;
          }
          if(sent.empty() && recv.size() == 4 && pointerOnly) {
              for(std::size_t i = 0; i < 4; ++i) { recv[i] = static_cast<std::byte>(result[i]); }
              return FakeBus::Result::ok;
          }
          return m(addr, sent, recv);
      }};
    Dev<Chips::Hdc1080> d{};
    check(runUntil(d, [&] { return d.samples() == 1; }, 2s), "first sample");
    check(d.identified() && d.state().deviceId == 0x1050, "TI, HDC1080");
    check(m.word(0x02) == 0x1000, "configuration: both, 14 bit");
    checkNear(d.latest().temperature, 2600, 1, "the model's frame reached the decode");
    // 0x6666 is 26.00 degC, 0x8000 50.00 %RH
    static_assert([] {
        auto const f   = frame(0x66, 0x66, 0x80, 0x00);
        auto const got = Chips::Hdc1080::Measurement::decode(Kvasir::Bytes{f});
        return isOk(got) && within(got.value.temperature, 2600, 1)
            && within(got.value.humidity, 5000, 1);
    }());
}

void tmp102() {
    I2cCase const       testcase{"TMP102"};
    RegisterModel<1, 2> m{0x48};
    m.set(0x00, {0x00, 0x00});   // 0 degC until the first conversion is done
    m.set(0x01, {0x60, 0xA0});
    m.readOnly                    = {0x00};
    bool                  written = false;
    FakeClock::time_point configured{};
    ScopedHook const      answering{
      FakeBus::respond,
      [&](std::uint8_t a, std::span<std::byte const> s, std::span<std::byte> r) {
          if(s.size() == 3 && s[0] == std::byte{0x01}) {
              written    = true;
              configured = FakeClock::now();
          }
          if(written && FakeClock::now() >= configured + 15ms) {
              m.set(0x00, {0x19, 0x00});
              written = false;
          }
          return m(a, s, r);
      }};
    Dev<Chips::Tmp102> t{};
    check(runUntil(t, [&] { return t.samples() == 1; }, 500ms), "first sample");
    check(t.identified(), "R1:R0 read 11, the low nibble 0");
    check(FakeBus::log.front().isRead()
            && FakeBus::log.front().sent == std::vector<std::uint8_t>{0x01},
          "the configuration read before anything is written");
    checkEq(centiOf(t.latest().temperature), 2500, "the model's frame reached the decode");
    check(m.word(0x01) == 0x60A0, "configuration written");
    m.set(0x00, {0xE7, 0x00});
    check(runUntil(t, [&] { return t.samples() == 2; }, 500ms), "second");
    // 0x1900 is 25.00 degC, 0xE700 -25.00 degC
    static_assert([] {
        auto const f = frame(0x19, 0x00);
        auto const g = frame(0xE7, 0x00);
        using T      = Chips::Tmp102::Temperature;
        return equal(centiOf(T::decode(Kvasir::Bytes{f}).temperature), 2500)
            && equal(centiOf(T::decode(Kvasir::Bytes{g}).temperature), -2500);
    }());
    // Not a TMP102: an ADS1115's config register (8583h) has bit 13 clear
    static_assert([] {
        Chips::Tmp102::State st{};
        return Chips::Tmp102::setup(Kvasir::Bytes{frame(0x60, 0xA0)}, st)
            && !Chips::Tmp102::setup(Kvasir::Bytes{frame(0x85, 0x83)}, st)
            && !Chips::Tmp102::setup(Kvasir::Bytes{frame(0x60, 0xA1)}, st);
    }());
}

void lm75() {
    RegisterModel<1, 2> m{0x48};
    m.readOnly = {0x00};
    I2cCase const testcase{"LM75"};
    // the configuration register is one byte on a chip whose others are two: the model
    // takes that write itself
    ScopedHook const answering{
      FakeBus::respond,
      [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
          if(addr == 0x48 && sent.size() == 2 && recv.empty()
             && static_cast<std::uint8_t>(sent[0]) == 0x01)
          {
              return FakeBus::Result::ok;
          }
          return m(addr, sent, recv);
      }};
    m.set(0x00, {0x19, 0x00});
    Dev<Chips::Lm75> l{};
    check(runUntil(l, [&] { return l.samples() == 1; }, 500ms), "first sample");
    checkEq(centiOf(l.latest().temperature), 2500, "the model's frame reached the decode");
    // 0x1900 is 25.00 degC
    static_assert([] {
        auto const f = frame(0x19, 0x00);
        return equal(Chips::Lm75::Temperature::decode(Kvasir::Bytes{f}).temperature, 2500);
    }());
}

/// A TC74 on the wire: CONFIG (SHDN, read-only DATA_RDY) and TEMP behind the command byte. TEMP
/// reads 00h until the first conversion after power-up or standby, which sets DATA_RDY (TC74.md
/// Table 4-2, Table 4-5 note); in standby DATA_RDY is reset and TEMP frozen (3.1.1).
struct Tc74Part {
    std::uint8_t          address{0x49};
    std::uint8_t          pointer{};
    std::uint8_t          reserved{};   ///< bits D5..D0 as the part reads them: not a TC74 if set
    bool                  standby{};
    bool                  ready{};
    std::uint8_t          temp{};      ///< what the next conversion measures
    std::uint8_t          tempReg{};   ///< TEMP as read
    FakeClock::time_point convertedAt{FakeClock::now() + 125ms};
    int                   configWrites{};
    std::uint8_t          lastConfigWritten{0xAA};

    [[nodiscard]] std::uint8_t config() const {
        return static_cast<std::uint8_t>((standby ? 0x80U : 0U) | (ready ? 0x40U : 0U) | reserved);
    }

    FakeBusResult operator()(std::uint8_t               addr,
                             std::span<std::byte const> sent,
                             std::span<std::byte>       recv) {
        if(addr != address) { return FakeBusResult::nack; }
        if(!standby && FakeClock::now() >= convertedAt) {
            ready   = true;
            tempReg = temp;
        }
        if(!sent.empty()) {
            pointer = static_cast<std::uint8_t>(sent[0]);
            if(sent.size() == 2 && pointer == 0x01) {
                ++configWrites;
                lastConfigWritten = static_cast<std::uint8_t>(sent[1]);
                bool const shdn   = (lastConfigWritten & 0x80U) != 0;
                if(shdn) {
                    standby = true;
                    ready   = false;
                } else if(standby) {
                    standby     = false;
                    convertedAt = FakeClock::now() + 125ms;
                }
            }
        }
        for(auto& b : recv) { b = std::byte{pointer == 0x00 ? tempReg : config()}; }
        return FakeBusResult::ok;
    }
};

void tc74() {
    testCase("TC74");
    // The variant is the address: A0..A7 at 0x48..0x4F, A5 the default (TC74.md:402-415).
    static_assert(Chips::Tc74<0>::address == 0x48 && Chips::Tc74<1>::address == 0x49
                  && Chips::Tc74<>::address == 0x4D && Chips::Tc74<7>::address == 0x4F);
    // Table 4-4: 8-bit two's complement, one degree a count
    static_assert([] {
        using T      = Chips::Tc74<>::Temperature;
        auto const t = [](std::uint8_t raw) {
            auto const f = frame(0x40, raw);   // DATA_RDY set, normal mode
            auto const o = T::decode(Kvasir::Bytes{f});
            return isOk(o) ? centiOf(o.value.temperature) : -99999;
        };
        return t(0x7F) == 12700 && t(0x19) == 2500 && t(0x00) == 0 && t(0xFF) == -100
            && t(0xE7) == -2500 && t(0xE6) == -2600 && t(0xC9) == -5500 && t(0xBF) == -6500
            && t(0x80) == -12800;
    }());
    // Not ready, standby, a floating bus
    static_assert([] {
        using T           = Chips::Tc74<>::Temperature;
        auto const notYet = frame(0x00, 0x19);
        auto const asleep = frame(0x80, 0x19);
        auto const frozen = frame(0xC0, 0x19);   // a standby the ready bit has not seen yet
        auto const floats = frame(0xFF, 0xFF);
        auto const odd    = frame(0x41, 0x19);
        return isUnchanged(T::decode(Kvasir::Bytes{notYet}))
            && isUnchanged(T::decode(Kvasir::Bytes{asleep}))
            && isUnchanged(T::decode(Kvasir::Bytes{frozen}))
            && isReject(T::decode(Kvasir::Bytes{floats}))
            && isReject(T::decode(Kvasir::Bytes{odd}));
    }());
    static_assert([] {
        std::array<std::byte, 1> b{};
        using P = Chips::Tc74<>::Power;
        static_cast<void>(P::encode(Chips::Tc74<>::Mode::standby, b));
        bool const standby = b[0] == std::byte{0x80};
        static_cast<void>(P::encode(Chips::Tc74<>::Mode::normal, b));
        return standby && b[0] == std::byte{0x00};
    }());

    {
        I2cCase const testcase{"TC74: through the engine, standby and back"};
        Tc74Part      part{};
        part.temp = 0xE7;   // -25 degC
        ScopedHook const    answering{FakeBus::respond, std::ref(part)};
        Dev<Chips::Tc74<1>> t{};
        check(runUntil(t, [&] { return t.samples() == 1; }, 1s), "first sample");
        check(t.identified(), "CONFIG D5..D0 read zero");
        check(FakeBus::log.front().isRead()
                && FakeBus::log.front().sent == std::vector<std::uint8_t>{0x01},
              "CONFIG read before anything is written");
        checkEq(part.configWrites, 1, "normal mode written once at bring-up");
        checkEq(part.lastConfigWritten, std::uint8_t{0x00}, "SHDN clear");
        check(FakeClock::now() >= part.convertedAt, "no sample before DATA_RDY");
        checkEq(centiOf(t.latest().temperature), -2500, "negative temperature through the engine");

        part.temp = 0x7F;
        check(runUntil(
                t,
                [&] { return centiOf(t.latest().temperature) == 12700; },
                1s),
              "a new conversion is read");

        // standby: DATA_RDY goes, TEMP is frozen, no sample steps
        static_cast<void>(t.set<Chips::Tc74<1>::Power>(Chips::Tc74<1>::Mode::standby));
        check(runUntil(t, [&] { return part.standby; }, 1s), "SHDN written");
        part.temp            = 0x00;
        auto const asleepFor = t.samples();
        runFor(t, 2s);
        checkEq(t.samples(), asleepFor, "no samples in standby");
        checkEq(centiOf(t.latest().temperature), 12700, "the last sample stands");

        static_cast<void>(t.set<Chips::Tc74<1>::Power>(Chips::Tc74<1>::Mode::normal));
        check(runUntil(t, [&] { return t.samples() > asleepFor; }, 1s), "readings resume");
        checkEq(centiOf(t.latest().temperature), 0, "the new conversion");
    }
    {
        I2cCase const testcase{
          "TC74: a part with a reserved bit set is not a TC74, and is not written to"};
        Tc74Part part{};
        part.reserved = 0x01;
        ScopedHook const    answering{FakeBus::respond, std::ref(part)};
        Dev<Chips::Tc74<1>> t{};
        runFor(t, 3s);
        check(!t.identified() && !t.answering(), "a reserved bit set: not identified");
        checkEq(part.configWrites, 0, "and not written to");
    }
    {
        I2cCase const testcase{
          "TC74: A5 ordered, A1 assumed: the A1 description at 0x49 finds nothing at 0x4D"};
        Tc74Part part{};
        part.address = 0x4D;
        ScopedHook const    answering{FakeBus::respond, std::ref(part)};
        Dev<Chips::Tc74<1>> t{};
        runFor(t, 3s);
        check(!t.identified() && !t.answering(), "nothing answers at the variant's address");
    }
}

void dps310() {
    I2cCase const    testcase{"DPS310 (worked example)"};
    RegisterModel<1> dps{0x77};
    dps.set(0x0D, {0x10});   // product id
    dps.set(0x28, {0x80});   // TMP_COEF_SRCE = external
    // c0 = 50, c1 = 20, c00 = 100000, c10 = 4000, c01 = 100, the rest zero
    dps.set(0x10,
            {0x03,
             0x20,
             0x14,
             0x18,
             0x6A,
             0x00,
             0x0F,
             0xA0,
             0x00,
             0x64,
             0x00,
             0x00,
             0x00,
             0x00,
             0x00,
             0x00,
             0x00,
             0x00});
    dps.set(0x00, {0x03, 0xF8, 0x00, 0x04, 0x00, 0x00});   // Praw_sc = 0.25, Traw_sc = 0.5
    dps.readOnly = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x0D, 0x28};
    // MEAS_CFG as the part has it: COEF_RDY and SENSOR_RDY set, PRS_RDY and TMP_RDY set once a
    // conversion has finished since continuous mode began, cleared by a read of the result.
    FakeClock::time_point startedAt{};
    bool                  running     = false;
    bool                  resultRead  = false;
    int                   resultReads = 0;
    ScopedHook const      answering{
      FakeBus::respond,
      [&](std::uint8_t a, std::span<std::byte const> s, std::span<std::byte> r) {
          if(s.size() == 2 && s[0] == std::byte{0x08}) {
              running    = s[1] == std::byte{0x07};
              startedAt  = FakeClock::now();
              resultRead = false;
          }
          auto const res       = dps(a, s, r);
          auto const converted = running && FakeClock::now() >= startedAt + 110ms;
          if(s.size() == 1 && s[0] == std::byte{0x08} && r.size() == 1) {
              r[0] |= converted && !resultRead ? std::byte{0xF0} : std::byte{0xC0};
          }
          if(s.size() == 1 && s[0] == std::byte{0x00} && r.size() == 6) {
              if(converted) { resultRead = true; }
              ++resultReads;
          }
          return res;
      }};
    Dev<Chips::Dps310<>> dp{};
    check(runUntil(dp, [&] { return dp.valid(); }, 2s), "first sample");
    check(resultReads >= 2 && dp.samples() == 1,
          "the read before the first conversion was not a sample");
    check(dp.identified(), "product id 0x10 and the coefficient source agrees");
    checkEq(dp.state().c0, 50, "c0 out of the packed 12 bits");
    checkEq(dp.state().c1, 20, "c1 out of the other packed 12");
    checkEq(dp.state().c00, 100000, "c00 out of 20 bits");
    checkEq(dp.state().c10, 4000, "c10 out of the next 20");
    check(dps.word(0x06) == 0x06 && dps.word(0x07) == 0x80 && dps.word(0x09) == 0x04,
          "64x pressure with its result shift, single external temperature");
    checkEq(dps.word(0x08), 0x07U, "continuous pressure and temperature");
    checkEq(dp.latest().temperature, 35000, "the model's frame reached the decode");
    // Praw 0x03F800 and Traw 0x040000 against c0 = 50, c1 = 20, c00 = 100000, c10 = 4000,
    // c01 = 100: 35.000 degC = c0/2 + c1 x 0.5, and the datasheet's polynomial
    static_assert([] {
        Chips::Dps310<>::State st{};
        st.c0          = 50;
        st.c1          = 20;
        st.c00         = 100000;
        st.c10         = 4000;
        st.c01         = 100;
        auto const f   = frame(0x03, 0xF8, 0x00, 0x04, 0x00, 0x00, 0xF7);
        auto const got = Chips::Dps310<>::Measurement::decode(Kvasir::Bytes{f}, st);
        // PRS_RDY and TMP_RDY clear: nothing new, whatever the result registers hold
        auto const old = frame(0x03, 0xF8, 0x00, 0x04, 0x00, 0x00, 0xC7);
        return isOk(got) && equal(got.value.temperature, 35000) && equal(got.value.pressure, 101050)
            && isUnchanged(Chips::Dps310<>::Measurement::decode(Kvasir::Bytes{old}, st));
    }());

    // Every coefficient in play, against the datasheet's polynomial evaluated in double.
    static_assert([] {
        using D = Chips::Dps310<>;
        D::State st{};
        st.c0                 = 209;
        st.c1                 = -259;
        st.c00                = 80413;
        st.c10                = -56046;
        st.c01                = -2958;
        st.c11                = 1318;
        st.c20                = -11155;
        st.c30                = -1269;
        st.c21                = 71;
        constexpr double praw = -1'513'241;   // 0xE8E8E7 as 24 bits; raw / kP about -0.72
        constexpr double traw = 305'000;      // 0x04A768; raw / kT about 0.58
        auto const       f    = frame(0xE8, 0xE8, 0xE7, 0x04, 0xA7, 0x68, 0x30);
        auto const       got  = D::Measurement::decode(Kvasir::Bytes{f}, st).value;
        double const     prs  = praw / D::kp;
        double const     tmp  = traw / D::kt;
        double const wantP = st.c00 + prs * (st.c10 + prs * (st.c20 + prs * st.c30)) + tmp * st.c01
                           + tmp * prs * (st.c11 + prs * st.c21);
        double const wantT = st.c0 * 0.5 + st.c1 * tmp;
        return within(got.pressure, wantP, 1.0)                // within a pascal
            && within(got.temperature, wantT * 1000.0, 1.0);   // and a millidegree
    }());
}

void tmp117() {
    I2cCase const       testcase{"TMP117 / TMP119"};
    RegisterModel<1, 2> t17{0x48};
    t17.set(0x0F, {0x01, 0x17});
    t17.set(0x00, {0x0C, 0x80});   // 3200 x 7.8125 m degC = 25.000 degC
    t17.readOnly = {0x00, 0x0F};
    // Data_Ready (bit 13) is the part's: set when a conversion is done, cleared by a read of
    // the temperature or of the configuration, so a group that reads the temperature first
    // never sees it. HIGH_Alert (bit 15) is set on every configuration read, so the flag can
    // only have come from the configuration step's bytes.
    bool ready       = true;
    bool bringUpRead = true;   // the bring-up's configuration read; the conversion after it
                               // is what the first Temperature read finds ready
    ScopedHook const answering{
      FakeBus::respond,
      [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
          auto const r = t17(addr, sent, recv);
          if(r == FakeBus::Result::ok && sent.size() == 1 && recv.size() == 2) {
              auto const reg = static_cast<std::uint8_t>(sent[0]);
              if(reg == 0x01) { recv[0] |= ready ? std::byte{0xA0} : std::byte{0x80}; }
              if(reg == 0x01 && bringUpRead) {
                  bringUpRead = false;
              } else if(reg == 0x00 || reg == 0x01) {
                  ready = false;
              }
          }
          return r;
      }};
    Dev<Chips::Tmp117> t1{};
    check(runUntil(t1, [&] { return t1.valid(); }, 2s), "first sample");
    check(t1.identified(), "device id 0x0117");
    checkEq(t1.state().deviceId,
            0x0117U,
            "DEVICE_ID as the engine read it, once, kept in the State");
    // The identity is the description's Identity, under its mask: DID 117h whatever the revision
    // in 15:12; the TMP119's is its whole word, 2117h.
    static_assert(Chips::Tmp117::identity[0].matches(0x0117)
                  && Chips::Tmp117::identity[0].matches(0x3117)
                  && !Chips::Tmp117::identity[0].matches(0x0118));
    static_assert(Chips::Tmp119::identity[0].matches(0x2117)
                  && !Chips::Tmp119::identity[0].matches(0x0117));
    // what is left to setup(): a part still loading its EEPROM is not brought up yet
    static_assert([] {
        Chips::Tmp117::State st{};
        auto const           loaded  = frame(0x02, 0x20);
        auto const           loading = frame(0x12, 0x20);   // EEPROM_Busy
        return Chips::Tmp117::setup(Kvasir::Bytes{loaded}, st) && !st.eepromBusy
            && !Chips::Tmp117::setup(Kvasir::Bytes{loading}, st) && st.eepromBusy;
    }());
    checkEq(t1.latest().temperature, 25000, "the model's frame reached the decode");
    checkEq(t1.latest().highAlert, true, "HIGH_Alert from the configuration read at offset 0");
    checkEq(t1.latest().lowAlert, false, "and LOW_Alert clear");
    checkEq(t17.word(0x01), 0x0220U, "the reset configuration at bring-up");
    t1.set<Chips::Tmp117::Limits>(Chips::Tmp117::high, Units::milliDegC(60000));
    check(runUntil(t1, [&] { return t17.word(0x02) == 0x1E00U; }, 200ms), "THIGH 60 degC");
    t1.modify<Chips::Tmp117::Config>(
      [](auto& c) { c.averaging = Chips::Tmp117::Averaging::sixtyFour; });
    check(runUntil(
            t1,
            [&] { return t17.word(0x01) == 0x0260U; },
            200ms),
          "AVG 11, the 1 s cycle untouched");
    t17.set(0x00, {0xF3, 0x80});   // -3200 counts
    ready = true;
    check(runUntil(t1, [&] { return t1.samples() == 2; }, 2s), "second sample");
    // config 0xA220 (HIGH_Alert, Data_Ready), then 3200 and -3200 counts: +-25.000 degC;
    // without Data_Ready the previous sample stands
    static_assert([] {
        using T       = Chips::Tmp117::Temperature;
        auto const f  = frame(0xA2, 0x20, 0x0C, 0x80);
        auto const g  = frame(0xA2, 0x20, 0xF3, 0x80);
        auto const h  = frame(0x02, 0x20, 0xF3, 0x80);
        auto const up = T::decode(Kvasir::Bytes{f}, {});
        auto const dn = T::decode(Kvasir::Bytes{g}, up.value);
        return isOk(up) && equal(up.value.temperature, 25000) && up.value.highAlert
            && !up.value.lowAlert && isOk(dn) && equal(dn.value.temperature, -25000)
            && isUnchanged(T::decode(Kvasir::Bytes{h}, dn.value));
    }());
    check(Chips::Tmp119::name == std::string_view{"TMP119"}, "the TMP119 shares the map");
}

void emc2101() {
    I2cCase const    testcase{"EMC2101"};
    RegisterModel<1> em{0x4C};
    em.set(0x00, {0x19});   // internal 25 degC
    em.set(0x01, {0x1E});   // external 30 degC whole
    em.set(0x02, {0x50});   // status: internal and external high, no other byte's value
    em.set(0x10, {0x60});   // external fraction 3/8 = 0.375
    em.set(0x46, {0x10});   // tach low
    em.set(0x47, {0x27});   // tach high -> 0x2710 = 10000 -> 540 rpm
    em.set(0xFD, {0x16});   // product id
    em.set(0xFE, {0x5D});   // manufacturer SMSC
    em.readOnly      = {0x00, 0x01, 0x02, 0x10, 0x46, 0x47, 0xFD, 0xFE};
    FakeBus::respond = std::ref(em);
    Dev<Chips::Emc2101> ee{};
    check(runUntil(ee, [&] { return ee.valid(); }, 800ms), "first sample");
    check(ee.identified(), "manufacturer 0x5D, product 0x16");
    checkEq(ee.latest().tach, 10000U, "the model's frame reached the decode, low byte first");
    checkEq(ee.latest().externalTemperature,
            30375,
            "external whole degrees at offset 1 and the fraction at 2");
    checkEq(ee.latest().status, std::uint8_t{0x50}, "status at offset 5");
    // internal 0x19, external 0x1E + 3/8, tach 0x10 0x27, status 0x50
    static_assert([] {
        auto const f   = frame(0x19, 0x1E, 0x60, 0x10, 0x27, 0x50);
        auto const got = Chips::Emc2101::Sensors::decode(Kvasir::Bytes{f});
        return equal(got.temperature, 25000) && equal(got.externalTemperature, 30375)
            && equal(got.tach, 10000U) && equal(got.fanSpeed(), 540) && equal(got.status, 0x50)
            && !got.externalDiodeOpen() && got.externalValid();
    }());
    check(em.word(0x03) == 0x8C && em.word(0x4A) == 0x20 && em.word(0xBF) == 0x06,
          "the configuration registers are written at bring-up");
    check(!hasWrite({0x46}), "and 0x46 is never written");
    // 0x46 must be read before 0x47, which it latches
    {
        std::size_t low  = 0;
        std::size_t high = 0;
        for(std::size_t i = 0; i < FakeBus::log.size(); ++i) {
            auto const& tr = FakeBus::log[i];
            if(tr.isRead() && tr.sent == std::vector<std::uint8_t>{0x46}) { low = i; }
            if(tr.isRead() && tr.sent == std::vector<std::uint8_t>{0x47} && high == 0) { high = i; }
        }
        check(low != 0 && high > low, "the tachometer low byte is read before the high byte");
    }
    ee.set<Chips::Emc2101::FanSetting>(Chips::Emc2101::fanSetting(Units::percent(100)));
    check(runUntil(ee, [&] { return em.word(0x4C) == 63U; }, 300ms), "full speed is 63");
    // +127.000 degC exactly is an open diode, not a temperature
    static_assert([] {
        auto const f   = frame(0x19, 0x7F, 0x00, 0x10, 0x27, 0x00);
        auto const got = Chips::Emc2101::Sensors::decode(Kvasir::Bytes{f});
        return got.externalDiodeOpen() && !got.externalValid();
    }());
}

// A limit past what the part measures is clamped to its range, not wrapped to the other sign.
static_assert([] {
    std::array<std::byte, 2> b{};
    static_cast<void>(Chips::Adt7420<>::Limits::encode(Units::centiDegC(30000), 0, b));
    auto const adt = static_cast<std::int16_t>((std::to_integer<unsigned>(b[0]) << 8U)
                                               | std::to_integer<unsigned>(b[1]));
    static_cast<void>(Chips::Mcp9808::Limits::encode(Units::centiDegC(-30000), 1, b));
    auto const mcp = (std::to_integer<unsigned>(b[0]) << 8U) | std::to_integer<unsigned>(b[1]);
    static_cast<void>(Chips::Tmp1075<>::Limits::encode(Units::centiDegC(20000), 1, b));
    auto const tmp = static_cast<std::int16_t>((std::to_integer<unsigned>(b[0]) << 8U)
                                               | std::to_integer<unsigned>(b[1]));
    return adt == 150 * 16 * 8   // +150 degC in sixteenths << 3
        && mcp
             == (0x1000U
                 | (static_cast<unsigned>(-40 * 4 * 4) & 0x0FFCU))   // -40 degC, sign bit 12
        && tmp == 125 * 16 * 16;                                     // +125 degC in sixteenths << 4
}());

void adt7420() {
    I2cCase const       testcase{"ADT7420"};
    RegisterModel<1, 2> ad{0x48};
    ad.set(0x00, {0x0C, 0x80});   // 13-bit: 0x0C80 >> 3 = 400 sixteenths = 25.00 degC
    ad.readOnly             = {0x00};
    std::uint8_t     adCfg  = 0xFF;
    std::uint8_t     adHyst = 0xFF;
    ScopedHook const answering{
      FakeBus::respond,
      [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
          if(addr == 0x48 && sent.size() == 2 && recv.empty()) {
              auto const r = static_cast<std::uint8_t>(sent[0]);
              if(r == 0x03) {
                  adCfg = static_cast<std::uint8_t>(sent[1]);
                  return FakeBus::Result::ok;
              }
              if(r == 0x0A) {
                  adHyst = static_cast<std::uint8_t>(sent[1]);
                  return FakeBus::Result::ok;
              }
          }
          if(addr == 0x48 && sent.size() == 1 && recv.size() == 1) {
              // the two 8-bit registers: the ID, and the configuration read back
              recv[0]
                = static_cast<std::uint8_t>(sent[0]) == 0x0B ? std::byte{0xCB} : std::byte{adCfg};
              return FakeBus::Result::ok;
          }
          return ad(addr, sent, recv);
      }};
    Dev<Chips::Adt7420<>> aa{};
    check(runUntil(aa, [&] { return aa.samples() == 1; }, 800ms), "first sample");
    check(aa.identified(), "ID 0xCB");
    checkEq(aa.latest().temperature, 2500, "the model's frame reached the decode");
    // 13-bit: 0x0C80 >> 3 = 400 sixteenths = 25.00 degC; 0xFFFF is a floating bus
    static_assert([] {
        using A = Chips::Adt7420<>;
        A::State const st{0xCB, A::Resolution::bits13};
        auto const     f   = frame(0x0C, 0x80);
        auto const     got = A::Temperature::decode(Kvasir::Bytes{f}, st);
        auto const     ff  = frame(0xFF, 0xFF);
        return isOk(got) && equal(got.value.temperature, 2500)
            && isReject(A::Temperature::decode(Kvasir::Bytes{ff}, st));
    }());
    // 16-bit: 0xFFFF is -1/128 degC, a reading just below zero, and is kept (-0.78 centi-degC
    // truncates to 0)
    static_assert([] {
        using A = Chips::Adt7420<>;
        A::State const st{0xCB, A::Resolution::bits16};
        auto const     ff  = frame(0xFF, 0xFF);
        auto const     got = A::Temperature::decode(Kvasir::Bytes{ff}, st);
        return isOk(got) && equal(got.value.temperature, 0);
    }());
    checkEq(adCfg, std::uint8_t{0x00}, "the reset configuration at bring-up");
    checkEq(adHyst, std::uint8_t{0x05}, "and 5 degC of hysteresis");
    aa.set<Chips::Adt7420<>::Limits>(Chips::Adt7420<>::high, Units::centiDegC(6400));
    check(runUntil(aa, [&] { return ad.word(0x04) == 0x2000U; }, 200ms), "THIGH 64 degC");
    aa.modify<Chips::Adt7420<>::Config>([](auto& c) { c.mode = Chips::Adt7420<>::Mode::shutdown; });
    check(runUntil(aa, [&] { return adCfg == 0x60; }, 200ms), "shutdown, the rest untouched");
}

void tmp1075() {
    I2cCase const       testcase{"TMP1075"};
    RegisterModel<1, 2> t75{0x48};
    t75.set(0x0F, {0x75, 0x00});   // DIEID
    t75.set(0x01, {0x00, 0xFF});
    t75.set(0x00, {0x19, 0x00});   // left-aligned: 0x1900 >> 4 = 400 sixteenths = 25.00 degC
    t75.readOnly     = {0x00, 0x0F};
    FakeBus::respond = std::ref(t75);
    Dev<Chips::Tmp1075<>> tt{};
    check(runUntil(tt, [&] { return tt.samples() == 1; }, 500ms), "first sample");
    check(tt.identified(), "DIEID 0x7500");
    checkEq(tt.latest().temperature, 2500, "the model's frame reached the decode");
    checkEq(t75.word(0x01), 0x0000U, "the reset configuration is written back at bring-up");

    tt.set<Chips::Tmp1075<>::Limits>(Chips::Tmp1075<>::low, Units::centiDegC(7500));
    tt.set<Chips::Tmp1075<>::Limits>(Chips::Tmp1075<>::high, Units::centiDegC(8000));
    check(runUntil(
            tt,
            [&] { return tt.writes<Chips::Tmp1075<>::Limits>() == 2; },
            200ms),
          "limits");
    checkEq(t75.word(0x02), 0x4B00U, "TLOW 75 degC");
    checkEq(t75.word(0x03), 0x5000U, "THIGH 80 degC");

    tt.modify<Chips::Tmp1075<>::Config>([](auto& c) { c.rate = Chips::Tmp1075<>::Rate::ms220; });
    check(runUntil(tt, [&] { return t75.word(0x01) == 0x6000U; }, 200ms), "conversion rate 0b11");
    tt.modify<Chips::Tmp1075<>::Config>(
      [](auto& c) { c.power = Chips::Tmp1075<>::Power::shutdown; });
    check(runUntil(
            tt,
            [&] { return t75.word(0x01) == 0x6100U; },
            200ms),
          "and shutdown, with the rate untouched");

    t75.set(0x00, {0xF0, 0x00});   // -256 sixteenths = -16.00 degC
    check(runUntil(tt, [&] { return tt.samples() == 2; }, 800ms), "second sample");
    // 0x1900 is 25.00 degC; 0xF000, -256 sixteenths, is -16.00 degC sign extended
    static_assert([] {
        using T       = Chips::Tmp1075<>::Temperature;
        auto const f  = frame(0x19, 0x00);
        auto const g  = frame(0xF0, 0x00);
        auto const up = T::decode(Kvasir::Bytes{f});
        auto const dn = T::decode(Kvasir::Bytes{g});
        return isOk(up) && equal(up.value.temperature, 2500) && isOk(dn)
            && equal(dn.value.temperature, -1600);
    }());
}

/// The limits read back every 5 s, 100 ms after a write.
struct CheckedLimits {
    static constexpr std::chrono::seconds limitsVerifyInterval{5};
};

void limitsReadBack() {
    I2cCase testcase{"TMP1075: Timing::LimitsVerifyInterval puts back limits the part lost"};
    RegisterModel<1, 2> t75{0x48};
    t75.set(0x0F, {0x75, 0x00});
    t75.set(0x00, {0x19, 0x00});
    t75.readOnly     = {0x00, 0x0F};
    FakeBus::respond = std::ref(t75);
    using Checked    = Chips::Tmp1075<CheckedLimits>;
    static_assert(Kvasir::Engine::Detail::Verifies<Checked::Limits>
                  && !Kvasir::Engine::Detail::Verifies<Chips::Tmp1075<>::Limits>);
    Dev<Checked> tt{};
    tt.set<Checked::Limits>(Checked::high, Units::centiDegC(8500));
    tt.set<Checked::Limits>(Checked::low, Units::centiDegC(8000));
    check(runUntil(tt, [&] { return tt.writes<Checked::Limits>() == 2; }, 500ms), "written");
    checkEq(t75.word(0x03), 0x5500U, "THIGH 85 degC");
    t75.set(0x03, {0x50, 0x00});   // a supply dip: back at the reset THIGH
    check(runUntil(tt, [&] { return t75.word(0x03) == 0x5500U; }, 6s), "written again");
    checkEq(tt.mismatches<Checked::Limits>(), 1U, "one mismatch");

    testcase.next("ADT7420: the same for its three limits");
    RegisterModel<1, 1> a{0x48};
    a.set(0x0B, {0xCB});
    a.set(0x00, {0x0C, 0x80});
    a.readOnly       = {0x00, 0x01, 0x0B};
    FakeBus::respond = std::ref(a);
    using CheckedAdt = Chips::Adt7420<Chips::Adt7420<>::Resolution::bits13, CheckedLimits>;
    static_assert(Kvasir::Engine::Detail::Verifies<CheckedAdt::Limits>);
    Dev<CheckedAdt> aa{};
    aa.set<CheckedAdt::Limits>(CheckedAdt::critical, Units::centiDegC(8500));
    check(runUntil(aa, [&] { return aa.writes<CheckedAdt::Limits>() == 1; }, 500ms), "written");
    a.set(0x08, {0x49, 0x80});   // TCRIT back at its reset 147 degC
    check(runUntil(
            aa,
            [&] { return a.get(0x08)[0] == 0x2A && a.get(0x09)[0] == 0x80; },
            6s),
          "TCRIT again");
}

/// A Config's read-back of every write group (EngineDefaults::readBackInterval).
struct ReadBackAll {
    static constexpr std::chrono::milliseconds readBackInterval{200};
    static constexpr std::chrono::milliseconds readBackDelay{10};
};

// TMP117 / TMP119 (Table 7-6 of either): the flags in 15:12, Soft_Reset and bit 0 are not what was written; a one-shot
// reads back as shutdown once its conversion is over.
static_assert([] {
    using C       = Chips::Tmp117::Config;
    auto const be = [](std::uint16_t v) {
        return frame(static_cast<std::uint8_t>(v >> 8), static_cast<std::uint8_t>(v));
    };
    auto const ok = [&](std::uint16_t want, std::uint16_t got) {
        auto const w = be(want);
        auto const g = be(got);
        return C::verify(Kvasir::Bytes{w}, Kvasir::Bytes{g});
    };
    return ok(0x0220, 0x2220)     // Data_Ready set by a finished conversion
        && ok(0x0220, 0xF223)     // every flag, Soft_Reset and bit 0
        && !ok(0x0220, 0x0200)    // AVG lost
        && !ok(0x0220, 0x0620)    // shutdown, though continuous was written
        && ok(0x0C20, 0x0420)     // a one-shot over: shutdown
        && ok(0x0C20, 0x0C20)     // still converting
        && !ok(0x0C20, 0x0400);   // a one-shot whose averaging was lost
}());

void tmp1075ConfigReadBack() {
    I2cCase testcase{
      "TMP1075: a Config's read-back takes its configuration as it reads: OS 0, the unused byte "
      "FFh"};
    RegisterModel<1, 2> t75{0x48};
    t75.set(0x0F, {0x75, 0x00});
    t75.set(0x00, {0x19, 0x00});
    t75.set(0x01, {0x00, 0xFF});
    t75.readOnly = {0x00, 0x0F};
    // Table 7-8: OS "Read returns 0"; the low byte, "Not used", keeps its FFh whatever is written.
    t75.onWrite = [&](std::uint32_t reg, std::array<std::uint8_t, 2> const& v) {
        if(reg == 0x01) { t75.set(0x01, {static_cast<std::uint8_t>(v[0] & 0x7FU), 0xFF}); }
    };
    FakeBus::respond = std::ref(t75);
    using T          = Chips::Tmp1075<>;
    Dev<T, ReadBackAll> tt{};
    static_assert(Dev<T, ReadBackAll>::verifies<T::Config>);
    check(runUntil(tt, [&] { return tt.samples() == 1; }, 500ms), "up");
    Log::reset();
    tt.modify<T::Config>([](auto& c) {
        c.rate    = T::Rate::ms110;
        c.oneShot = T::OneShot::start;
    });
    check(runUntil(tt, [&] { return (t75.word(0x01) & 0x7F00U) == 0x4000U; }, 200ms), "written");
    runFor(tt, 1000ms);   // five read-back intervals
    checkEq(tt.mismatches<T::Config>(), 0U, "0x40FF read back after 0xC000 written is no mismatch");
    checkEq(Log::warnings, 0, "and nothing said");
    auto const ups = tt.bringUps();

    testcase.step("TMP1075: a field it lost is a part that lost its registers");
    t75.set(0x01, {0x00, 0xFF});   // its reset value: the rate back at 27.5 ms
    check(runUntil(
            tt,
            [&] { return (t75.word(0x01) & 0x7F00U) == 0x4000U; },
            400ms),
          "written again within one interval");
    checkEq(tt.mismatches<T::Config>(), 1U, "one mismatch");
    checkEq(tt.bringUps(), ups + 1, "counted as configured again");
    checkEq(Log::warnings, 1, "said once");
}

void mcp9808() {
    I2cCase const       testcase{"MCP9808"};
    RegisterModel<1, 2> c{0x18};
    c.set(0x06, {0x00, 0x54, 0x04, 0x00});
    c.set(0x05, {0x01, 0x90});
    c.readOnly                  = {0x05, 0x06, 0x07};
    std::uint8_t     resolution = 0xFF;
    ScopedHook const answering{
      FakeBus::respond,
      [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
          if(addr == 0x18 && sent.size() == 2 && recv.empty()
             && static_cast<std::uint8_t>(sent[0]) == 0x08)
          {
              resolution = static_cast<std::uint8_t>(sent[1]);   // the one 8-bit register
              return FakeBus::Result::ok;
          }
          return c(addr, sent, recv);
      }};
    Dev<Chips::Mcp9808> p{};
    check(runUntil(p, [&] { return p.samples() == 1; }, 500ms), "first sample");
    check(p.identified(), "manufacturer 0x0054, device 0x04");
    checkEq(centiOf(p.latest().temperature), 2500, "the model's frame reached the decode");
    check(resolution == 0x03 && c.word(0x01) == 0x0000,
          "resolution 8-bit write, config 16-bit write");
    c.set(0x05, {0x1E, 0x70});
    check(runUntil(p, [&] { return p.samples() == 2; }, 500ms), "second");
    // 0x0190 is 25.00 degC, 0x1E70 -25.00 degC (sign bit 12)
    static_assert([] {
        using T      = Chips::Mcp9808::Temperature;
        auto const f = frame(0x01, 0x90);
        auto const g = frame(0x1E, 0x70);
        return equal(centiOf(T::decode(Kvasir::Bytes{f}).temperature), 2500)
            && equal(centiOf(T::decode(Kvasir::Bytes{g}).temperature), -2500);
    }());
}

/// The AHT20's frame, as the DHT20 model serves it.
constexpr auto aht20Frame = frame(0x1C, 0x80, 0x00, 0x06, 0x66, 0x66);

void dht20() {
    // The AHT20's frame: 50.00 %RH, 30.00 degC.
    constexpr std::array<std::uint8_t, 6> frameBytes{0x1C, 0x80, 0x00, 0x06, 0x66, 0x66};
    std::uint8_t                          status = 0x18;
    std::array<std::uint8_t, 3>           regBytes{0x11, 0x22, 0x33};
    auto const                            respond
      = [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
            if(addr != 0x38) { return FakeBus::Result::nack; }
            if(!sent.empty()) {
                // The write-back of the restore sets the calibration bits, as a real part does.
                if(static_cast<std::uint8_t>(sent[0]) == 0xBE) { status = 0x1C; }
                return FakeBus::Result::ok;
            }
            if(recv.size() == 1) {
                recv[0] = std::byte{status};
            } else if(recv.size() == 3) {
                for(std::size_t i = 0; i < 3; ++i) { recv[i] = std::byte{regBytes[i]}; }
            } else if(recv.size() == 7) {
                for(std::size_t i = 0; i < 6; ++i) { recv[i] = std::byte{frameBytes[i]}; }
                recv[6] = std::byte{
                  Kvasir::Sensirion::crc8(Kvasir::Bytes{std::as_bytes(std::span{frameBytes})})};
            } else {
                return FakeBus::Result::failed;
            }
            return FakeBus::Result::ok;
        };

    I2cCase           testcase{"DHT20: calibrated at power-up -- a status read, then measurements"};
    ScopedHook const  answering{FakeBus::respond, respond};
    Dev<Chips::Dht20> d{};
    check(runUntil(d, [&] { return d.valid(); }, 3s), "first sample");
    check(FakeBus::log[0].at >= FakeClock::time_point{} + 1s + 100ms, "100 ms power-up");
    check(FakeBus::log[0].isRead() && FakeBus::log[0].recvLen == 1, "the status byte first");
    check(d.state().calibrated(), "0x18 set");
    check(writes() == std::vector<std::vector<std::uint8_t>>{{0xAC, 0x33, 0x00}},
          "no reset, no 0xBE init, no restore: only the trigger");
    checkNear(d.latest<Chips::Dht20::Measurement>().humidity,
              5000,
              1,
              "the model's frame reached the decode");
    // the AHT20's frame and CRC: 50.00 %RH, 30.00 degC
    static_assert([] {
        auto const f = join(aht20Frame, frame(Kvasir::Sensirion::crc8(Kvasir::Bytes{aht20Frame})));
        auto const got = Chips::Dht20::Measurement::decode(Kvasir::Bytes{f});
        return isOk(got) && within(got.value.humidity, 5000, 1)
            && within(got.value.temperature, 3000, 1);
    }());

    testcase.next("DHT20: without the calibration bits, Restore rewrites 0x1B, 0x1C and 0x1E");
    status = 0x08;
    ScopedHook const  answeringAgain{FakeBus::respond, respond};
    Dev<Chips::Dht20> e{};
    check(runUntil(e, [&] { return e.answering(); }, 3s), "up");
    check(!e.state().calibrated(), "0x08 is not calibrated");
    auto const base = FakeBus::log.size();
    e.request<Chips::Dht20::Restore>();
    check(runUntil(e, [&] { return e.samples<Chips::Dht20::Restore>() == 1; }, 3s), "restored");
    auto const restore = [&] {
        std::vector<std::vector<std::uint8_t>> w;
        for(auto const& v : writes(base)) {
            if(v.size() == 3 && v[0] != 0xAC) { w.push_back(v); }
        }
        return w;
    }();
    check(restore
            == std::vector<std::vector<std::uint8_t>>{{0x1B, 0x00, 0x00},
                                                      {0xBB, 0x22, 0x33},
                                                      {0x1C, 0x00, 0x00},
                                                      {0xBC, 0x22, 0x33},
                                                      {0x1E, 0x00, 0x00},
                                                      {0xBE, 0x22, 0x33}},
          "register, read, the second and third bytes back under 0xB0 | register");
    check(e.latest<Chips::Dht20::Restore>().calibrated(), "the status read after it has 0x18");
    checkEq(e.latest<Chips::Dht20::Restore>().status,
            std::uint8_t{0x1C},
            "the final status byte at offset 9, not a register byte");
}

void gas() {
    I2cCase               testcase{"SCD4x (datasheet example 500 ppm, 25 degC, 37 %)"};
    CommandModel          m{0x62};
    int                   readyPolls = 0;
    FakeClock::time_point started{};
    m.replies[0x3682] = words({0x1234, 0x5678, 0x9ABC});
    // Table 11's bytes; its printed CRC for 0x01F4 (0x7B) is wrong, 0x33 is what the
    // polynomial gives (the other two CRCs in the example check out)
    m.replies[0xEC05] = {0x01, 0xF4, 0x33, 0x66, 0x67, 0xA2, 0x5E, 0xB9, 0x3C};
    // Like the part: the first measurement is there 5 s after start_periodic_measurement.
    m.onCommand = [&](std::uint16_t cmd) {
        if(cmd == 0x21B1) { started = FakeClock::now(); }
        if(cmd == 0xE4B8) {
            ++readyPolls;
            m.replies[0xE4B8] = words(
              {static_cast<std::uint16_t>(FakeClock::now() < started + 5s ? 0x8000 : 0x8006)});
        }
    };
    FakeBus::respond = std::ref(m);
    Dev<Chips::Scd4x> d{};
    check(runUntil(d, [&] { return d.samples() == 1; }, 12s), "first sample");
    check(d.identified() && d.state().serial == 0x123456789ABCULL, "serial");
    check(m.commands[0] == 0x3F86 && m.commands[1] == 0x3682 && m.commands[2] == 0x21B1,
          "stop, serial, start");
    check(readyPolls >= 5 && readyPolls <= 7,
          "not ready for the first 5 s, polled a second apart, then ready in the same run");
    checkEq(d.latest().co2, 500, "the model's frame reached the decode");
    // the ready word, then Table 11: 500 ppm, 25 degC, 37 %RH (0x01F4's CRC is 0x33)
    static_assert([] {
        auto const f
          = join(crcWords(0x8006), frame(0x01, 0xF4, 0x33, 0x66, 0x67, 0xA2, 0x5E, 0xB9, 0x3C));
        auto const got = Chips::Scd4x::Measurement::decode(Kvasir::Bytes{f});
        return isOk(got) && equal(got.value.co2, 500) && within(got.value.temperature, 2500, 1)
            && within(got.value.humidity, 3700, 1);
    }());
    checkEq(d.rejected(), 0U, "nothing rejected");

    testcase.step("SCD4x: a dip of its supply leaves it idle, acknowledging and without data");
    {
        auto const samples = d.samples();
        auto const starts  = std::ranges::count(m.commands, 0x21B1);
        started            = FakeClock::now() + 1h;   // idle: no measurement is coming
        check(runUntil(
                d,
                [&] { return !d.valid(); },
                70s),
              "the last sample does not stand for ever");
        checkEq(d.samples(), samples, "without a new one");
        checkEq(d.consecutiveNaks(), 0U, "nor a NAK");
        check(runUntil(d, [&] { return d.valid(); }, 20s), "started again, it measures again");
        checkEq(std::ranges::count(m.commands, 0x21B1), starts + 1, "with one start command");
    }

    testcase.next("SGP40");
    CommandModel g{0x59};
    g.replies[0x3682] = words({0x0001, 0x0002, 0x0003});
    g.replies[0x260F] = words({0x1234});
    FakeBus::respond  = std::ref(g);
    Dev<Chips::Sgp40> s{};
    check(runUntil(s, [&] { return s.samples() == 1; }, 2s), "first sample");
    check(s.identified(), "serial CRCs");
    check(FakeBus::log[2].sent
            == std::vector<std::uint8_t>{0x26, 0x0F, 0x80, 0x00, 0xA2, 0x66, 0x66, 0x93},
          "measure_raw with default compensation");
    checkEq(s.latest().ticks, 0x1234U, "the model's frame reached the decode");
    // one word with its CRC
    static_assert([] {
        auto const f   = crcWords(0x1234);
        auto const got = Chips::Sgp40::Raw::decode(Kvasir::Bytes{f});
        return isOk(got) && equal(got.value.ticks, 0x1234U);
    }());
}

void thermalAndBaro() {
    I2cCase          testcase{"MLX90614 (datasheet PEC example)"};
    ScopedHook const answering{
      FakeBus::respond,
      [&](std::uint8_t addr, std::span<std::byte const> sent, std::span<std::byte> recv) {
          if(addr != 0x5A) { return FakeBus::Result::nack; }
          if(sent.size() != 1 || recv.size() != 3) { return FakeBus::Result::failed; }
          auto const cmd = static_cast<std::uint8_t>(sent[0]);
          if(cmd == 0x07) {
              recv[0] = std::byte{0xD2};
              recv[1] = std::byte{0x3A};
              recv[2] = std::byte{0x30};
              return FakeBus::Result::ok;
          }
          if(cmd == 0x06) {
              std::array<std::byte, 5> const frame{std::byte{0xB4},
                                                   std::byte{0x06},
                                                   std::byte{0xB5},
                                                   std::byte{0x2E},
                                                   std::byte{0x39}};
              recv[0] = std::byte{0x2E};
              recv[1] = std::byte{0x39};
              recv[2] = static_cast<std::byte>(crc8Smbus(Kvasir::Bytes{frame}));
              return FakeBus::Result::ok;
          }
          return FakeBus::Result::failed;
      }};
    Dev<Chips::Mlx90614<>> d{};
    check(runUntil(d, [&] { return d.samples() == 1; }, 500ms), "first sample");
    checkEq(d.latest().object, 2801, "the model's frame reached the decode");
    // ambient 0x392E (19.61 degC) with its PEC, then the datasheet's object 0x3AD2, PEC 0x30
    static_assert([] {
        auto const pec = crc8Smbus(Kvasir::Bytes{frame(0xB4, 0x06, 0xB5, 0x2E, 0x39)});
        auto const f   = frame(0x2E, 0x39, pec, 0xD2, 0x3A, 0x30);
        auto const got = Chips::Mlx90614<>::Temperature::decode(Kvasir::Bytes{f});
        return isOk(got) && equal(got.value.object, 2801) && equal(got.value.ambient, 1961);
    }());
    checkEq(d.rejected(), 0U, "PECs accepted");

    testcase.next("BMP180 (datasheet worked example)");
    RegisterModel<1> m{0x77};
    m.set(0xD0, {0x55});
    m.set(0xAA, {0x01, 0x98, 0xFF, 0xB8, 0xC7, 0xD1, 0x7F, 0xE5, 0x7F, 0xF5, 0x5A,
                 0x71, 0x18, 0x2E, 0x00, 0x04, 0x80, 0x00, 0xDD, 0xF9, 0x0B, 0x34});
    m.onWrite = [&](std::uint32_t reg, RegisterModel<1>::Reg const& r) {
        if(reg != 0xF4) { return; }
        if(r[0] == 0x2E) { m.set(0xF6, {0x6C, 0xFA, 0x00}); }   // UT 27898
        if(r[0] == 0x34) { m.set(0xF6, {0x5D, 0x23, 0x00}); }   // UP 23843, oss 0
    };
    FakeBus::respond = std::ref(m);
    Dev<Chips::Bmp180<Chips::Bmp180Detail::Oversampling::x1>> b{};
    check(runUntil(b, [&] { return b.samples() == 1; }, 2s), "first sample");
    check(b.identified() && b.state().ac1 == 408 && b.state().md == 2868, "id and calibration");
    checkEq(b.latest().temperature, 150, "the model's frame reached the decode");
    checkEq(b.latest().pressure, 69964U, "and UP from the second read, at offset 2");
    // the datasheet's example: UT 27898, UP 23843 at oss 0, 15.0 degC and 69964 Pa
    static_assert([] {
        using B = Chips::Bmp180<Chips::Bmp180Detail::Oversampling::x1>;
        B::State c{};
        c.ac1          = 408;
        c.ac2          = -72;
        c.ac3          = -14383;
        c.ac4          = 32741;
        c.ac5          = 32757;
        c.ac6          = 23153;
        c.b1           = 6190;
        c.b2           = 4;
        c.mb           = -32768;
        c.mc           = -8711;
        c.md           = 2868;
        auto const f   = frame(0x6C, 0xFA, 0x5D, 0x23, 0x00);
        auto const got = B::Measurement::decode(Kvasir::Bytes{f}, c);
        return isOk(got) && equal(got.value.temperature, 150) && equal(got.value.pressure, 69964U);
    }());
}

void mpl3115a2() {
    I2cCase const    testcase{"MPL3115A2"};
    RegisterModel<1> m{0x60};
    m.set(0x0C, {0xC4});
    m.set(0x00, {0x00});   // not ready yet
    // 101325 Pa = 405300 quarter-Pa = 0x62F34 -> 20 bits left-justified in 3 bytes: 0x62F340;
    // 25.5 degC = 0x19 0x80
    m.set(0x01, {0x62, 0xF3, 0x40, 0x19, 0x80});
    m.readOnly = {0x0C, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05};
    // RST resets the part's I2C interface too: that write is not acknowledged.
    ScopedHook const answering{
      FakeBus::respond,
      [&](std::uint8_t a, std::span<std::byte const> s, std::span<std::byte> r) {
          if(s.size() == 2 && s[0] == std::byte{0x26} && s[1] == std::byte{0x04}) {
              return FakeBus::Result::nack;
          }
          return m(a, s, r);
      }};

    Dev<Chips::Mpl3115a2> d{};
    check(runUntil(d, [&] { return d.answering(); }, 500ms), "bring-up completes");
    check(d.identified() && d.state().deviceId == 0xC4, "WHO_AM_I 0xC4");
    check(writes().size() >= 2 && writes()[0] == std::vector<std::uint8_t>{0x26, 0x04},
          "the software reset first");
    checkEq(d.errors(), 0U, "its NAK is not an error");
    check(hasWrite({0x13, 0x07}) && hasWrite({0x26, 0x38}) && hasWrite({0x26, 0x39}),
          "event flags, OS 128 barometer, active");
    check(!runUntil(d, [&] { return d.samples() == 1; }, 300ms), "no sample while PTDR is clear");
    m.set(0x00, {0x08});
    check(runUntil(d, [&] { return d.samples() == 1; }, 500ms), "sample once ready");
    checkEq(d.latest().pressure, 101325U, "the model's frame reached the decode");
    // status, then 0x62F340 (Q18.2 left-justified: 101325 Pa) and 0x1980 (25.50 degC)
    static_assert([] {
        auto const f   = frame(0x08, 0x62, 0xF3, 0x40, 0x19, 0x80);
        auto const got = Chips::Mpl3115a2::Measurement::decode(Kvasir::Bytes{f});
        return isOk(got) && equal(got.value.pressure, 101325U)
            && equal(got.value.temperature, 2550);
    }());
}

}   // namespace

int main() {
    limitsReadBack();
    tmp1075ConfigReadBack();
    bme280();
    sht3x();
    aht20();
    sht4x();
    shtc3();
    htu21d();
    hdc1080();
    tmp102();
    lm75();
    tc74();
    dps310();
    tmp117();
    emc2101();
    adt7420();
    tmp1075();
    mcp9808();
    dht20();
    gas();
    thermalAndBaro();
    mpl3115a2();
    return finish();
}

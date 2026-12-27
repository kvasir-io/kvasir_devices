// Cyw43Raw from power-on to the end of its firmware download, on a model of the chip (Cyw43Harness.hpp): what a
// download that the bus refuses does, and how restarts that follow one another are spaced.
//
// The radio driver had no host test above its parsers, and two things on this path were wrong without anything
// showing it. `fw_download_retries` was in every report and never moved: a refused block went to restart() like any
// other failure and only `chip_restarts` counted it. And restart()'s backoff was counted but never waited: it handed
// powerOff a deadline that powerOff replaced with its own 20 ms, so a chip failing in a loop came back every 20 +
// 250 ms however long the loop ran.
//
//   * a clean bring-up writes the firmware and NVRAM byte for byte, the NVRAM length token, starts the ARM core, and
//     counts no restart;
//   * a refused firmware block, or NVRAM block: one restart, one download retry, the chip power-cycled and the image
//     sent again from the first block;
//   * a restart for another reason (no ALP clock) is a chip restart, not a download retry;
//   * restarts in a row stay off 20 ms, then 200, 400, 800 ms, and the delayed ones are counted;
//   * a frame whose SDPCM header the low level refuses is in the driver's Health table (sdpcm_bad_headers), and one
//     on the event channel without an event has a row of its own (eventless_frames).
#include "Cyw43Harness.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) {
        std::printf("    [FAIL] %s\n", what.c_str());
        ++failures;
    }
}

void checkEqual(long               got,
                long               want,
                std::string const& what) {
    ++checks;
    if(got != want) {
        std::printf("    [FAIL] %s (got %ld, want %ld)\n", what.c_str(), got, want);
        ++failures;
    }
}

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using Cyw43Test::Chip;
using Cyw43Test::Clock;
namespace C = Kvasir::CYW43;

struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 2,
                                                    .listeners   = 1,
                                                    .rxBytes     = 2048,
                                                    .txBytes     = 2048,
                                                    .oooBlocks   = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
    // On, so `rx_drop` can be armed (testAnRxDropReachesTheIoctlWaitPath); disarmed it changes nothing.
    static constexpr bool faultInjection = true;
};

struct Config {
    using Traits = Kvasir::Net::ResolvedTraits<Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:02"_mac;

    static constexpr std::string_view hostname = "cyw43-test";

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.67"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

using Driver = Cyw43Raw<Clock,
                        Cyw43Test::Spi,
                        Cyw43Test::ChipSelect,
                        Cyw43Test::Power,
                        Cyw43Test::HostWake,
                        Config>;
static_assert(Kvasir::Net::LinkDriver<Driver>,
              "the driver has the members every link driver has (LinkDriver.hpp)");

std::size_t const   firmwareBytes = C::alignUp(C::wifiFirmwareBytes, 4);
std::size_t const   nvramBytes    = C::alignUp(C::wifiNvramBytes, 4);
std::uint32_t const nvramAt       = static_cast<std::uint32_t>(C::ramSize - 4 - nvramBytes);

void clearAll() {
    Clock::reset();
    Chip::clear();
    Cyw43Test::Spi::clear();
}

// The ARM core released from reset: the download is over and the firmware was started (armStart). The tests stop
// here; past it the driver waits for F2, which the model has only with Firmware::running.
bool armStarted() { return Chip::powered && Chip::load(Chip::resetControl(C::armCm3Base)) == 0; }

// One main-loop pass every 100 us of simulated time, until `done` or `limit`.
template<typename Done>
bool pollUntil(Driver&                   driver,
               Done                      done,
               std::chrono::milliseconds limit) {
    auto const end = Clock::now() + limit;
    while(!done() && Clock::now() < end) {
        driver.poll();
        Clock::advance(100us);
    }
    return done();
}

bool firmwareInRam() {
    auto const image = C::wifiFirmware();
    return std::ranges::equal(image, std::span{Chip::ram}.first(image.size()));
}

bool nvramInRam() {
    auto const image = C::wifiNvram();
    return std::ranges::equal(image, std::span{Chip::ram}.subspan(nvramAt, image.size()));
}

long microsOff(std::size_t restart) {
    return static_cast<long>(std::chrono::duration_cast<std::chrono::microseconds>(
                               Chip::powerOnAt[restart + 1] - Chip::powerOffAt[restart])
                               .count());
}

// ---------------------------------------------------------------------------

void testACleanBringUpDownloadsEverythingOnce() {
    std::printf("  a clean bring-up\n");
    clearAll();
    auto driver = std::make_unique<Driver>(NetFuzz::testKey());
    check(pollUntil(*driver, armStarted, 2s), "the ARM core is started");
    auto const h = driver->health();
    checkEqual(Chip::powerUps, 1, "one power-up");
    checkEqual(h.chipRestarts, 0, "no restart");
    checkEqual(h.fwDownloadRetries, 0, "no download retry");
    checkEqual(h.restartBackoffs, 0, "no backoff");
    checkEqual(h.busFailures, 0, "no bus failure");
    check(firmwareInRam(), "the firmware is in RAM from address 0, byte for byte");
    check(nvramInRam(), "the NVRAM sits under the token, byte for byte");
    std::uint32_t const words = static_cast<std::uint32_t>(nvramBytes / 4);
    std::uint32_t       token{};
    for(std::size_t i = 0; i < 4; ++i) {
        token |= std::uint32_t{Chip::ram[C::ramSize - 4 + i]} << (8 * i);
    }
    checkEqual(token,
               ((~words & 0xffffU) << 16U) | words,
               "the length token is the word count and its complement");
    checkEqual(static_cast<long>(Chip::ramBytesWrittenInAll),
               static_cast<long>(firmwareBytes + nvramBytes + 4),
               "every RAM byte written once");
    checkEqual(Chip::f1Oversize, 0, "no backplane transfer over 64 bytes");
    checkEqual(Chip::unselectedTransfers, 0, "every transfer under chip select");
}

void testARefusedFirmwareBlockRestartsTheDownload() {
    std::printf("  a refused firmware block\n");
    clearAll();
    Chip::failAddress = 0x1000;
    Chip::failTimes   = 1;
    auto driver       = std::make_unique<Driver>(NetFuzz::testKey());
    check(pollUntil(*driver, armStarted, 3s), "the ARM core is started after the second download");
    auto const h = driver->health();
    checkEqual(Chip::refusedWrites, 1, "the bus refused one block");
    checkEqual(h.fwDownloadRetries, 1, "fw_download_retries counts it");
    checkEqual(h.chipRestarts, 1, "chip_restarts counts it too");
    checkEqual(h.restartBackoffs, 0, "the first restart is not a backoff");
    checkEqual(Chip::powerUps, 2, "the chip was power-cycled");
    check(firmwareInRam(), "the second download is complete");
    checkEqual(static_cast<long>(Chip::ramBytesWrittenInAll),
               static_cast<long>(0x1000 + firmwareBytes + nvramBytes + 4),
               "the first attempt stopped at the refused block, the second sent everything");
    check(Chip::powerOffAt.size() == 1 && microsOff(0) >= 20'000 && microsOff(0) < 21'000,
          "off for the 20 ms a restart needs, no more");
}

void testARefusedNvramBlockIsADownloadRetryToo() {
    std::printf("  a refused NVRAM block\n");
    clearAll();
    Chip::failAddress = nvramAt;
    Chip::failTimes   = 1;
    auto driver       = std::make_unique<Driver>(NetFuzz::testKey());
    check(pollUntil(*driver, armStarted, 3s), "the ARM core is started after the second download");
    auto const h = driver->health();
    checkEqual(h.fwDownloadRetries, 1, "fw_download_retries counts it");
    checkEqual(h.chipRestarts, 1, "one restart");
    checkEqual(static_cast<long>(Chip::ramBytesWrittenInAll),
               static_cast<long>(2 * firmwareBytes + nvramBytes + 4),
               "the firmware was sent twice");
    check(firmwareInRam() && nvramInRam(), "both images complete after the restart");
}

void testAnotherRestartIsNotADownloadRetry() {
    std::printf("  a restart before the download\n");
    clearAll();
    Chip::clocksAvailable = false;   // alpWait times out after 100 ms
    auto driver           = std::make_unique<Driver>(NetFuzz::testKey());
    check(pollUntil(
            *driver,
            [&] { return driver->health().chipRestarts == 1; },
            1s),
          "a chip without the ALP clock is restarted");
    Chip::clocksAvailable = true;
    check(pollUntil(*driver, armStarted, 2s), "the ARM core is started once the clock comes");
    auto const h = driver->health();
    checkEqual(h.chipRestarts, 1, "one restart");
    checkEqual(h.fwDownloadRetries, 0, "not a download retry");
}

void testRestartsInARowBackOff() {
    std::printf("  restarts in a row\n");
    clearAll();
    Chip::failAddress = 0x1000;
    Chip::failTimes   = 4;
    auto driver       = std::make_unique<Driver>(NetFuzz::testKey());
    check(pollUntil(*driver, armStarted, 5s), "the ARM core is started after the fifth download");
    auto const h = driver->health();
    checkEqual(h.chipRestarts, 4, "four restarts");
    checkEqual(h.fwDownloadRetries, 4, "four download retries");
    checkEqual(h.restartBackoffs, 3, "three of them waited");
    check(Chip::powerOffAt.size() == 4, "four power cycles");
    long const want[] = {20'000, 200'000, 400'000, 800'000};
    for(std::size_t i = 0; i < 4 && i < Chip::powerOffAt.size(); ++i) {
        long const off = microsOff(i);
        check(off >= want[i] && off < want[i] + 1000,
              "restart " + std::to_string(i + 1) + ": off " + std::to_string(off / 1000)
                + " ms, want " + std::to_string(want[i] / 1000));
    }
}

// The application's multicast calls reach the stack: a join, its leave, a second leave refused.
void testJoinAndLeaveReachTheStack() {
    clearAll();
    auto                      driver = std::make_unique<Driver>(NetFuzz::testKey());
    Kvasir::Net::IpAddr const group{Kvasir::Net::Ipv4Address{"239.0.0.9"}};
    check(driver->joinMulticast(group), "joinMulticast reaches the stack");
    check(driver->leaveMulticast(group), "leaveMulticast leaves the group it joined");
    check(!driver->leaveMulticast(group), "and a second leave is refused");
}

// Ll::parseSdpcm counts every SDPCM header it refuses (sdpcmBadHeader_), and the driver's Health table - what the
// metrics dump and a Health report print - did not have the count: a refused frame showed nowhere outside a debugger.
// The frame: 32 bytes read, its SDPCM size word claiming 40 with the complement agreeing - past the bytes the bus
// delivered (the bound fuzz_cyw43_control found), and with a header length of 0 below the 12-byte SDPCM header.
void testARefusedSdpcmHeaderIsReported() {
    clearAll();
    auto                      driver = std::make_unique<Driver>(NetFuzz::testKey());
    std::vector<std::uint8_t> frame(32, 0);
    frame[0]            = 40;
    frame[1]            = 0;
    frame[2]            = static_cast<std::uint8_t>(~40U & 0xffU);
    frame[3]            = 0xff;
    long       reported = -1;   // by its report name: a missing row reads -1
    auto const count    = [&](std::string_view row = "sdpcm_bad_headers") {
        reported = -1;
        Kvasir::Net::forEachCounter(driver->health(),
                                    [&](std::string_view name, std::string_view, std::uint32_t v) {
                                        if(name == row) { reported = static_cast<long>(v); }
                                    });
        return reported;
    };
    checkEqual(count(), 0, "sdpcm_bad_headers is a row of the Health table, 0 at start");
    (void)driver->ll.parseSdpcm(std::span{frame}, 40);   // past the 32 bytes read
    frame[0] = 32;
    frame[2] = static_cast<std::uint8_t>(~32U & 0xffU);
    frame[7] = 0;   // header length 0
    (void)driver->ll.parseSdpcm(std::span{frame}, 32);
    checkEqual(count(), 2, "both refused headers are reported");
    checkEqual(count("eventless_frames"), 0, "eventless_frames is a row too");
    frame[5] = 1;    // the event channel
    frame[7] = 12;   // the header alone, and no event behind it
    (void)driver->ll.parseSdpcm(std::span{frame}, 32);
    checkEqual(count("eventless_frames"), 1, "a frame without an event is reported there");
    checkEqual(count(), 2, "  ... and not as a refused header");
    check(driver->healthy(), "and a refused frame is weather, not a malfunction");
}

// The fault injector's `rx_drop` drops every inbound data frame - "as if the air had eaten the other direction".
// The radio delivers data frames on two paths: its receive loop, and Ll::dispatch while a blocking ioctl waits for
// its answer (onData). Only the loop asked the injector. On a board (`fault rx_drop 100000` on a station) the frames
// of every rejoin's ioctl waits reached the stack: each ended the silent-link verdict, a Health check on the stack's
// liveness beat again, and it starved 8.3 minutes after the first restart instead of 5.
void testAnRxDropReachesTheIoctlWaitPath() {
    clearAll();
    auto driver = std::make_unique<Driver>(NetFuzz::testKey());
    driver->faults().arm(FaultKind::rxDrop, 1);
    std::array<std::uint8_t, 60> frame{};
    C::RxPacket                  pkt{};
    pkt.kind    = C::RxPacket::Kind::data;
    pkt.itf     = 0;
    pkt.payload = std::span{frame};
    driver->ll.dispatch(pkt);   // what ioctlWait() does with a data frame it meets
    checkEqual(static_cast<long>(driver->faults().fired),
               1,
               "a data frame met inside an ioctl wait is one the armed rx_drop drops");
    checkEqual(static_cast<long>(driver->health().injectedDrops),
               1,
               "and it is counted as an injected drop");
    driver->ll.dispatch(pkt);
    checkEqual(static_cast<long>(driver->faults().fired),
               1,
               "the count spent, the next one is not dropped");
    driver->faults().disarm();
}

}   // namespace

int main() {
    // Provoked on purpose: the faults this test drives the chip model and its link through, each said by the
    // driver as it meets it.
    UcLogShim::allow("cyw43: restart (#{}, retry in {})");
    UcLogShim::allow("cyw43: {} timeout");
    std::printf("download and restart\n");
    testACleanBringUpDownloadsEverythingOnce();
    testARefusedFirmwareBlockRestartsTheDownload();
    testARefusedNvramBlockIsADownloadRetryToo();
    testAnotherRestartIsNotADownloadRetry();
    testRestartsInARowBackOff();

    std::printf("application calls\n");
    testJoinAndLeaveReachTheStack();

    std::printf("the Health table\n");
    testARefusedSdpcmHeaderIsReported();

    std::printf("fault injection\n");
    testAnRxDropReachesTheIoctlWaitPath();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

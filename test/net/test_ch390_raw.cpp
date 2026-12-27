// Ch390Raw on a model of the chip: bring-up, frames in and out, and every recovery path the driver has.
//
// Ch390Harness.hpp puts a register-level model of the CH390 behind a fake SPI master - written from the datasheet,
// with its own addresses - and this file drives the real driver through it:
//
//   * bring-up waits out the power-on time, resets the chip, checks its identity, switches the PHY on, writes the
//     configuration and reaches ready once the link is up; a chip that does not answer, a bus that reads all ones, a
//     wrong part and a link that stays down are each retried without anybody's help;
//   * received records are read out of the receive ring (one, a batch, through the ring's end), a frame reaches the
//     stack without its check sequence, a record the chip marked bad or an oversize one is consumed and dropped, and a
//     ring that does not parse is reset - each counted where it belongs, an overflow under its own counter;
//   * staged frames are written into the transmit memory (also through its end) and sent, one request at a time; a
//     request that never clears re-initialises the chip;
//   * the SPI master's failures at every step of a receive turn, a transmit turn and a read-address reset: the
//     frame still arrives once, the frame still leaves whole, reception is never left switched off;
//   * the fault injector's cases, each moving its own counter first.
//
// The expected bytes and register values below are the datasheet's (CH390DS1 V1.8), spelled out here, not read out
// of the driver's headers.
// First: the driver's debug lines are recorded, not dropped (the link-up line's speed and duplex are checked).
#include "LogCapture.hpp"
//
#include "Ch390Harness.hpp"
#include "SimChips.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Ch390/Ch390Raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <random>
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
using Ch390Test::Chip;
using Ch390Test::Spi;
using TestClock = Ch390Test::Clock;

struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 2,
                                                    .listeners   = 1,
                                                    .rxBytes     = 2048,
                                                    .txBytes     = 2048,
                                                    .oooBlocks   = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
    // On, so the injected faults reach the driver's paths (off, every armed() folds to false).
    static constexpr bool faultInjection = true;
};

struct Config {
    using Traits = Kvasir::Net::ResolvedTraits<Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:04"_mac;

    static constexpr std::string_view hostname = "ch390-test";

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(12'500'000);   // the fake master takes any clock

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.66"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

using Driver = Kvasir::Ch390::Ch390Raw<TestClock, Spi, Ch390Test::ChipSelect, Config>;
static_assert(Kvasir::Net::LinkDriver<Driver>,
              "the driver has the members every link driver has (LinkDriver.hpp)");

constexpr std::array<std::byte, 6> ourMac{std::byte{0xde},
                                          std::byte{0xad},
                                          std::byte{0xbe},
                                          std::byte{0xef},
                                          std::byte{0x00},
                                          std::byte{0x04}};

// One main-loop pass every 200 us of simulated time.
void pollFor(Driver&                   driver,
             std::chrono::microseconds span) {
    auto const end = TestClock::now() + span;
    while(TestClock::now() < end) {
        driver.poll();
        Spi::turn();
        TestClock::advance(200us);
    }
}

// Polls until the driver is ready, at most `limit`; the simulated time it took.
std::chrono::microseconds untilReady(Driver&                   driver,
                                     std::chrono::microseconds limit) {
    auto const start = TestClock::now();
    while(!driver.ready() && TestClock::now() - start < limit) {
        driver.poll();
        Spi::turn();
        TestClock::advance(200us);
    }
    return std::chrono::duration_cast<std::chrono::microseconds>(TestClock::now() - start);
}

void clearAll() {
    TestClock::reset();
    Chip::clear();
    Spi::clear();
    Kvasir::Net::FaultInjectorT<true>::instance().disarm();
}

// A driver that has come up against a chip that answers, with the link up, and whose stack has sent what it sends
// by itself at link-up.
// Polls until the driver has read the chip's count of dropped frames (ROCR, 07h) `turns` more times: that many
// housekeeping turns, wherever in its period the driver is. Nothing else reads that register (the chip's write
// address, which the turn reads too, is also read back after a reset of the receive addresses).
void pollHousekeepingTurns(Driver& driver,
                           int     turns) {
    auto const target = Chip::reads[0x07] + turns;
    auto const limit  = TestClock::now() + 5s;
    while(Chip::reads[0x07] < target && TestClock::now() < limit) { pollFor(driver, 1ms); }
    pollFor(driver, 2ms);   // and what that turn started
}

struct Fixture {
    Driver driver;

    explicit Fixture(bool bringUp = true) : driver{NetFuzz::testKey()} {
        if(bringUp) {
            (void)untilReady(driver, 1s);
            pollFor(driver, 5ms);
        }
    }

    Fixture(Fixture const&)            = delete;
    Fixture& operator=(Fixture const&) = delete;

    [[nodiscard]] long received() const {
        return static_cast<long>(driver.stack.host.stats.framesReceived);
    }
};

// A frame for our MAC, recognisable by `marker` from byte 14 on (an EtherType the stack drops after counting it).
std::vector<std::byte> frameForUs(std::size_t size,
                                  std::byte   marker = std::byte{0x5a}) {
    std::vector<std::byte> frame(size, marker);
    std::ranges::copy(ourMac, frame.begin());
    frame[12] = std::byte{0x88};   // a local experimental EtherType: counted, not answered
    frame[13] = std::byte{0xb5};
    return frame;
}

[[nodiscard]] std::uint8_t reg(std::uint8_t address) {
    return std::to_integer<std::uint8_t>(Chip::registers[address]);
}

// ---------------------------------------------------------------------------
// bring-up
// ---------------------------------------------------------------------------

void testNothingIsSaidToTheChipBeforeItsPowerOnTime() {
    clearAll();
    Fixture f{false};
    pollFor(f.driver, 24ms);
    checkEqual(Chip::frames, 0, "no SPI frame in the first 25 ms (DS 9.4.3 note 3)");
    pollFor(f.driver, 2ms);
    check(Chip::frames > 0, "and the first one right after");
}

void testBringUpConfiguresTheChip() {
    clearAll();
    Fixture    f{false};
    auto const took = untilReady(f.driver, 1s);
    check(f.driver.ready(), "the driver reaches ready against a chip that answers");
    check(took >= 25ms && took < 100ms, "a few milliseconds after the power-on time");
    check(f.driver.link() == Kvasir::Link::answering, "link(): answering");
    checkEqual(Chip::softResets, 1, "one software reset (NCR.RST)");
    check(Chip::phyOn(), "the PHY is switched on (GPR.PHYPD = 0, DS 5.19)");
    check(std::ranges::equal(std::span{Chip::registers}.subspan(Chip::par, 6), ourMac),
          "PAR holds the MAC (DS 5.16)");
    bool hashEmpty = true;
    for(std::uint8_t i = 0; i < 7; ++i) { hashEmpty = hashEmpty && reg(Chip::mar + i) == 0; }
    check(hashEmpty, "MAR0..6 are zero: no multicast by hash");
    checkEqual(reg(Chip::mar + 7), 0x80, "MAR7 bit 7: broadcast (DS 5.17, 5.38)");
    checkEqual(reg(Chip::rcr), 0x19, "RCR: DIS_CRC, ALL, RXEN (DS 5.6)");
    checkEqual(reg(Chip::imr) & 0x80, 0x80, "IMR.PAR: the memory addresses wrap (DS 5.51)");
    checkEqual(reg(Chip::rlencr),
               0x80 | 24,
               "RLENCR: longer than 24 x 64 bytes is discarded (DS 5.37)");
    checkEqual(reg(0x31), 0, "TCSCR: no checksum generation");
    checkEqual(reg(0x0A), 0x21, "FCR: TXPEN and FLCE, pause frames both ways (DS 5.11)");
    checkEqual(reg(0x09), 0x48, "FCTR: pause below 4 KiB free, resume above 8 KiB (DS 5.10)");
    checkEqual(Chip::readAddress,
               0x0C00,
               "the read address is at the start of the receive ring (DS 8.5)");
    checkEqual(Chip::receivePointerResets, 1, "MPTRCR reset the receive addresses once (DS 5.40)");
    checkEqual(Chip::transmitPointerResets, 1, "and the transmit addresses");
    check(!Chip::selected, "CS is high between accesses");
    check(!Spi::selectedOutsideRequest, "every request ran with CS low");
    checkEqual(Spi::refused, 0, "bring-up sends no empty or malformed request");
    checkEqual(Chip::registerBursts, 0, "one data byte per register frame (DS 8.1)");
    checkEqual(Spi::lastMode, static_cast<int>(Kvasir::Hal::ClockMode::mode3), "SPI mode 3");
}

// Flow control's PHY half: ANAR = its reset value 01E1h with bit 10, symmetric pause (CH182DS1 5.5), then BMCR =
// its reset value 3100h with bit 9, the negotiation restarted (CH182DS1 5.1) - each written through EPAR (40h | the
// register), EPDRL/EPDRH and EPCR = EPOS + ERPRW (DS 5.12 - 5.14), with the PHY on, EPCR's command cleared only after
// ERRE reads 0.
void testBringUpAdvertisesPauseFrames() {
    clearAll();
    Chip::phyBusyReads = 5;
    Fixture f;
    check(f.driver.ready(), "the driver comes up");
    checkEqual(static_cast<long>(Chip::phyWrites.size()), 2, "two PHY writes");
    if(Chip::phyWrites.size() == 2) {
        checkEqual(Chip::phyWrites[0].reg, 0x04, "first ANAR");
        checkEqual(Chip::phyWrites[0].value, 0x05E1, "  01E1h with the pause bit");
        checkEqual(Chip::phyWrites[1].reg, 0x00, "then BMCR");
        checkEqual(Chip::phyWrites[1].value, 0x3300, "  3100h with the restart bit");
        check(Chip::phyWrites[0].phyOn && Chip::phyWrites[1].phyOn,
              "both with the PHY switched on");
    }
    checkEqual(Chip::phy[0x04], 0x05E1, "the PHY advertises pause");
    checkEqual(Chip::negotiationRestarts, 1, "the negotiation restarted once");
    checkEqual(Chip::advertisedAtRestart, 0x05E1, "  after the advertisement was written");
    checkEqual(Chip::phyWrongAddress, 0, "at PHY address 01");
    checkEqual(Chip::phyCutShort, 0, "no access cut short: ERRE read 0 before EPCR was cleared");
    checkEqual(reg(0x0B), 0, "EPCR cleared after the last access");
    checkEqual(Chip::phyReads, 0, "nothing read from the PHY");
    checkEqual(static_cast<long>(f.driver.phyWatch.accessTimeouts), 0, "no access given up");
}

// A reset of the chip or of the PHY may take the advertisement with it: every bring-up writes it again - after a
// lost link, after a re-initialisation by a watchdog.
void testEveryBringUpAdvertisesPauseFramesAgain() {
    clearAll();
    Fixture f;
    Chip::phy[0x04] = 0x01E1;   // the PHY back at its reset value
    Chip::linkUp    = false;
    pollFor(f.driver, 2ms);
    Chip::linkUp = true;
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "back after the lost link");
    checkEqual(Chip::phy[0x04], 0x05E1, "  advertising pause again");
    checkEqual(Chip::negotiationRestarts, 2, "  with the negotiation restarted again");
    Chip::phy[0x04] = 0x01E1;
    f.driver.faults().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    pollFor(f.driver, 400ms);
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready() && f.driver.health().cmdQStalls == 1, "back after a re-initialisation");
    checkEqual(Chip::phy[0x04], 0x05E1, "  advertising pause again");
    checkEqual(Chip::negotiationRestarts, 3, "  with the negotiation restarted again");
}

// A PHY write whose ERRE never clears is given up after the watch's bound, counted with the watch's, and bring-up
// goes on without it: the link comes, the chip still sends pause frames. The next bring-up writes it again.
void testAPhyWriteThatNeverEndsIsGivenUpAndTheLinkComes() {
    clearAll();
    Chip::phyBusyReads = 1000;
    LogCapture::lines.clear();
    Fixture f;
    check(f.driver.ready(), "the driver comes up all the same");
    checkEqual(static_cast<long>(f.driver.phyWatch.accessTimeouts),
               2,
               "both writes given up and counted");
    checkEqual(reg(0x0B), 0, "EPCR's command cleared");
    checkEqual(reg(0x0A), 0x21, "the chip's flow control is on");
    check(LogCapture::last("ch390: PHY register ").starts_with("ch390: PHY register 0 not written"),
          "and the log says which: \"" + LogCapture::last("ch390: PHY register ") + "\"");
    checkEqual(Chip::phyReads, 0, "a write is no read");
    Chip::phyBusyReads = 2;
    Chip::linkUp       = false;
    pollFor(f.driver, 2ms);
    Chip::linkUp = true;
    (void)untilReady(f.driver, 1s);
    checkEqual(Chip::phy[0x04], 0x05E1, "the next bring-up advertises pause");
    checkEqual(static_cast<long>(f.driver.phyWatch.accessTimeouts), 2, "  without a timeout");
}

// DriverTraits::pauseFrames off: FCR 0, the PHY left alone.
struct NoPauseTraits : Kvasir::Ch390::DefaultTraits {
    static constexpr bool pauseFrames = false;
};

void testWithoutPauseFramesThePhyIsLeftAlone() {
    clearAll();
    Kvasir::Ch390::Ch390Raw<TestClock, Spi, Ch390Test::ChipSelect, Config, NoPauseTraits> driver{
      NetFuzz::testKey()};
    for(auto end = TestClock::now() + 200ms; !driver.ready() && TestClock::now() < end;) {
        driver.poll();
        Spi::turn();
        TestClock::advance(200us);
    }
    check(driver.ready(), "the driver comes up");
    checkEqual(reg(0x0A), 0, "FCR: no flow control");
    checkEqual(static_cast<long>(Chip::phyWrites.size()), 0, "no PHY write");
    checkEqual(Chip::phy[0x04], 0x01E1, "ANAR at its reset value");
}

void testAChipThatDoesNotAnswerIsRetriedWithBackoff() {
    clearAll();
    Chip::answers = false;
    Fixture f{false};
    pollFor(f.driver, 1000ms);
    check(!f.driver.ready(), "no ready without a chip");
    check(f.driver.link() == Kvasir::Link::starting, "link(): starting");
    // 10 ms after the first miss, doubling: attempts at about 25, 36, 57, 98, 179, 340, 661 ms.
    check(Chip::resetCommands >= 5 && Chip::resetCommands <= 9,
          "the retries back off (" + std::to_string(Chip::resetCommands) + " attempts in 1 s)");
    Chip::answers   = true;
    auto const took = untilReady(f.driver, 2s);
    check(f.driver.ready(), "the chip that starts answering is brought up without help");
    check(took <= 1100ms, "within the longest backoff");
}

void testABusThatReadsAllOnesIsNoChip() {
    clearAll();
    Chip::answers    = false;
    Chip::silentByte = std::byte{0xFF};   // NCR.RST reads as set for ever
    Fixture f{false};
    pollFor(f.driver, 600ms);
    check(!f.driver.ready(), "no ready on an open bus");
    check(Chip::resetCommands >= 2, "the reset that never reads back is given up and tried again");
    checkEqual(f.driver.health().cmdQStalls, 0, "by its own bound, not by a watchdog");
    Chip::answers    = true;
    Chip::silentByte = std::byte{0};
    (void)untilReady(f.driver, 2s);
    check(f.driver.ready(), "and the chip that appears is brought up");
}

void testAnotherPartIsNotConfigured() {
    clearAll();
    Chip::productId = 0x9150;   // the parallel-bus CH390L/F (DS 5.23)
    Fixture f{false};
    pollFor(f.driver, 300ms);
    check(!f.driver.ready(), "a part with another product id is not brought up");
    checkEqual(reg(Chip::rcr) & 0x01, 0, "and its reception is never switched on");
    Chip::productId = 0x9151;
    (void)untilReady(f.driver, 2s);
    check(f.driver.ready(), "the right part is");
}

void testALinkThatStaysDownResetsTheChipAndKeepsTrying() {
    clearAll();
    Chip::linkUp = false;
    Fixture f{false};
    pollFor(f.driver, 4500ms);
    check(!f.driver.ready(), "no ready without a link");
    checkEqual(f.driver.health().linkTimeouts, 1, "the 4 s link patience ran out once");
    check(Chip::softResets >= 2, "and the chip was reset again");
    Chip::linkUp = true;
    (void)untilReady(f.driver, 5s);
    check(f.driver.ready(), "the link that comes up is used");
}

// A failed request in the middle of the link wait starts bring-up over. The new attempt's PHY starts from nothing, so
// its link wait is the whole patience again - not what was left of the one before, which ran out a second into it,
// counted as a link timeout and reset the chip once more.
void testABringUpStartedOverWaitsTheWholePatienceForTheLink() {
    clearAll();
    Chip::linkUp = false;
    Fixture f{false};
    pollFor(f.driver, 3000ms);
    checkEqual(f.driver.health().linkTimeouts, 0, "three seconds into the link wait");
    Spi::overrunNext = 1;
    pollFor(f.driver, 2000ms);
    checkEqual(f.driver.health().linkTimeouts,
               0,
               "a failed request starts bring-up over, with a link wait of its own");
    pollFor(f.driver, 2500ms);
    checkEqual(f.driver.health().linkTimeouts, 1, "  ... which runs out 4 s after it began");
    // The link wait's passes end on a yield, the failed request on the resync: neither is the budget's cut.
    checkEqual(f.driver.health().chainCuts, 0, "  ... and no chain was cut at the queue's budget");
}

// The patience itself: 4 s from the link wait's start (some 30 ms of power-on settle and bring-up after the first
// poll), not less and not more.
void testTheLinkWaitIsTheWholePatience() {
    clearAll();
    Chip::linkUp = false;
    Fixture f{false};
    pollFor(f.driver, 3950ms);
    checkEqual(f.driver.health().linkTimeouts,
               0,
               "3.95 s after the first poll: still waiting for the link");
    pollFor(f.driver, 250ms);
    checkEqual(f.driver.health().linkTimeouts, 1, "  ... 4.2 s: the 4 s patience ran out");
}

// ---------------------------------------------------------------------------
// running: receive
// ---------------------------------------------------------------------------

void testAReceivedFrameReachesTheStack() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    auto const at     = Chip::receiveWrite;
    check(Chip::receive(frameForUs(60)), "the chip takes the frame");
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "one frame reaches the stack");
    checkEqual(static_cast<long>(Chip::waiting()), 0, "the read address moved past the record");
    // The record is 4 bytes of header, the frame, 4 bytes of check sequence (DS 8.5): every byte read once.
    bool once = true;
    for(std::size_t i = 0; i < 4 + 60 + 4; ++i) { once = once && Chip::memoryReads[at + i] == 1; }
    check(once, "every byte of the record was read exactly once");
    checkEqual(Chip::memoryReads[static_cast<std::size_t>(at + 68)], 0, "and nothing past it");
    checkEqual(f.driver.health().rxReadyMisses, 0, "found through the status bit");
    checkEqual(Chip::registerBursts, 0, "with one data byte per register frame");
}

// processCommandQ works a chain for its budget (Timings::commandBudget, 1 ms) at most: a request that ends past it
// leaves the chain's steps queued, and the next pass goes on with them. Counted as a cut (chain_cuts) - the drivers'
// regime the device model predicts -; a chain that ends inside the budget is none.
void testAChainCutAtTheQueuesBudgetIsCounted() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    auto const cuts   = f.driver.health().chainCuts;
    check(Chip::receive(frameForUs(100)), "the chip takes a frame");
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "a frame read in one call of the queue");
    checkEqual(f.driver.health().chainCuts - cuts, 0, "  ... is no cut");
    Spi::lateBy   = 1500us;
    Spi::loseNext = 1;
    check(Chip::receive(frameForUs(100)), "the chip takes another");
    f.driver.poll();
    checkEqual(f.driver.health().chainCuts - cuts,
               1,
               "a request that ends 1.5 ms after it went out: the call ends on its budget, a cut");
    checkEqual(f.received() - before, 1, "  ... its frame not handed on yet");
    pollFor(f.driver, 10ms);
    checkEqual(f.received() - before, 2, "  ... the next passes finish the chain");
    checkEqual(f.driver.health().chainCuts - cuts, 1, "  ... with no cut more");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and no resync");
}

// IPv4 + UDP for us, to a port nothing listens on. `claimedExtra` bytes are claimed by the IP and UDP lengths beyond
// what the frame holds.
std::vector<std::byte> datagramForUs(std::size_t payloadBytes,
                                     std::size_t claimedExtra) {
    std::vector<std::uint8_t> f(14 + 20 + 8 + payloadBytes, 0x61);
    for(std::size_t i = 0; i < 6; ++i) { f[i] = std::to_integer<std::uint8_t>(ourMac[i]); }
    std::array<std::uint8_t, 6> const peer{0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
    std::ranges::copy(peer, f.begin() + 6);
    f[12]                         = 0x08;   // IPv4
    f[13]                         = 0x00;
    std::size_t const   ipLength  = 20 + 8 + payloadBytes + claimedExtra;
    std::size_t const   udpLength = 8 + payloadBytes + claimedExtra;
    std::uint8_t* const ip        = f.data() + 14;
    ip[0]                         = 0x45;
    ip[1]                         = 0;
    ip[2]                         = static_cast<std::uint8_t>(ipLength >> 8U);
    ip[3]                         = static_cast<std::uint8_t>(ipLength & 0xFFU);
    ip[4] = ip[5] = ip[6] = ip[7] = 0;
    ip[8]                         = 64;
    ip[9]                         = 17;   // UDP
    ip[10] = ip[11] = 0;
    std::array<std::uint8_t, 4> const source{192, 0, 2, 1};
    std::array<std::uint8_t, 4> const destination{192, 0, 2, 66};
    std::ranges::copy(source, ip + 12);
    std::ranges::copy(destination, ip + 16);
    std::uint32_t sum = 0;   // RFC 791: the one's complement sum of the header's 16-bit words
    for(std::size_t i = 0; i < 20; i += 2) {
        sum += (static_cast<std::uint32_t>(ip[i]) << 8U) | ip[i + 1];
    }
    while((sum >> 16U) != 0) { sum = (sum & 0xFFFFU) + (sum >> 16U); }
    auto const checksum     = static_cast<std::uint16_t>(~sum);
    ip[10]                  = static_cast<std::uint8_t>(checksum >> 8U);
    ip[11]                  = static_cast<std::uint8_t>(checksum & 0xFFU);
    std::uint8_t* const udp = ip + 20;
    udp[0]                  = 0x0F;   // source port 4000
    udp[1]                  = 0xA0;
    udp[2]                  = 0x13;   // destination port 4999: closed
    udp[3]                  = 0x87;
    udp[4]                  = static_cast<std::uint8_t>(udpLength >> 8U);
    udp[5]                  = static_cast<std::uint8_t>(udpLength & 0xFFU);
    udp[6] = udp[7] = 0;   // no UDP checksum (RFC 768)
    std::vector<std::byte> out(f.size());
    std::ranges::transform(f, out.begin(), [](std::uint8_t b) {
        return static_cast<std::byte>(b);
    });
    return out;
}

// The check sequence is in the chip's record but not part of the frame. Seen through the stack: a datagram whose
// lengths are honest makes the stack answer (it has no such port), one that claims the four bytes behind the frame
// - where the check sequence sits in the record - is short and is dropped. Judged by the stack's count of Port
// Unreachables decided (icmp_errors_sent), not by frames: the peer is not resolved, the first answer waits behind an
// ARP request, and the second answer's ARP request is held back (one per address per second) - frames counted, a
// stripped and an unstripped check sequence look the same.
void testTheCheckSequenceIsNotHandedToTheStack() {
    clearAll();
    Fixture     f;
    auto const& stats         = f.driver.stack.host.stats;
    auto        answersBefore = static_cast<long>(stats.icmpErrorsSent);
    Chip::receive(datagramForUs(32, 0));
    pollFor(f.driver, 5ms);
    checkEqual(static_cast<long>(stats.icmpErrorsSent) - answersBefore,
               1,
               "control: an honest datagram to a closed port is answered");
    pollFor(f.driver, 20ms);
    answersBefore     = static_cast<long>(stats.icmpErrorsSent);
    auto const before = f.received();
    Chip::receive(datagramForUs(32, 4));
    pollFor(f.driver, 5ms);
    checkEqual(f.received() - before, 1, "the frame that claims four bytes more reaches the stack");
    checkEqual(static_cast<long>(stats.icmpErrorsSent) - answersBefore,
               0,
               "and is short there: the check sequence did not come with it");
}

void testSeveralRecordsAreReadAsOneTurnAndMoreThanATurnInTheNext() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    for(int i = 0; i < 3; ++i) {
        Chip::receive(frameForUs(60 + static_cast<std::size_t>(i) * 100));
    }
    auto const statusReads = Chip::reads[Chip::nsr];
    f.driver.poll();
    checkEqual(f.received() - before, 3, "three records in one pass");
    // One turn takes them all behind one status read; the turn after it finds nothing.
    checkEqual(Chip::reads[Chip::nsr] - statusReads,
               2,
               "in one turn: one status read for the three");
    for(int i = 0; i < 20; ++i) { Chip::receive(frameForUs(100)); }
    pollFor(f.driver, 3ms);
    checkEqual(f.received() - before, 23, "and twenty more, turn by turn");
    checkEqual(static_cast<long>(Chip::waiting()), 0, "the ring is empty");
}

void testARecordThroughTheRingsEndIsRead() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    // Thirteen records of 1008 bytes move the chip's addresses to 1184 bytes before the ring's end.
    for(int i = 0; i < 13; ++i) {
        Chip::receive(frameForUs(1000));
        pollFor(f.driver, 3ms);
    }
    checkEqual(f.received() - before, 13, "thirteen full records, one after the other");
    auto const at = Chip::receiveWrite;
    Chip::receive(frameForUs(1400));
    check(Chip::receiveWrite < at, "the next record does run through the ring's end");
    pollFor(f.driver, 3ms);
    checkEqual(f.received() - before, 14, "and reaches the stack");
    checkEqual(Chip::readAddress,
               Chip::receiveWrite,
               "the read address followed it through the wrap");
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 15, "as does the one behind it");
    checkEqual(f.driver.health().rxPointerResets, 0, "without a read-address reset");
}

void testAReadyByteThatIsNoMarkerResetsTheReadAddress() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    auto const resets = Chip::receivePointerResets;
    Chip::put(std::byte{0x5a});   // neither 00h nor 01h where a record should start
    pollFor(f.driver, 5ms);
    checkEqual(f.driver.health().rxPointerResets, 1, "counted");
    checkEqual(Chip::receivePointerResets - resets, 1, "MPTRCR reset the receive addresses once");
    checkEqual(Chip::readAddress, 0x0C00, "the read address is at the ring's start");
    check(Chip::receiving(), "reception is on again");
    check(f.driver.ready(), "without a chip reset");
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "the next frame is read normally");
}

void testALengthNoFrameCanHaveResetsTheReadAddress() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    for(std::uint8_t const high : {std::uint8_t{0xFF}, std::uint8_t{0x00}}) {
        auto const counted = f.driver.health().rxPointerResets;
        Chip::put(std::byte{0x01});
        Chip::put(std::byte{0x00});
        Chip::put(std::byte{
          0x0A});   // 10 bytes: below a header and a check sequence; FF0Ah: past any frame
        Chip::put(static_cast<std::byte>(high));
        pollFor(f.driver, 5ms);
        checkEqual(f.driver.health().rxPointerResets - counted,
                   1,
                   "an impossible length is counted");
        check(Chip::receiving(), "reception is on again");
    }
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before,
               1,
               "nothing of either reached the stack, the next frame does");
}

void testARecordTheChipMarkedBadIsConsumedAndDropped() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    Chip::receive(frameForUs(100), std::byte{0x02});   // RSR bit 1: CRC error (DS 5.7)
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 3ms);
    checkEqual(f.received() - before, 1, "only the good record reaches the stack");
    checkEqual(f.driver.health().rxErrors, 1, "the bad one is counted");
    checkEqual(f.driver.health().rxPointerResets, 0, "and read past, not reset over");
    checkEqual(static_cast<long>(Chip::waiting()), 0, "the ring is empty");
    // The multicast bit (RSR bit 6) is information, not an error.
    Chip::receive(frameForUs(60), std::byte{0x40});
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 2, "a record marked multicast is a good one");
}

void testAParsedFramesPacketGoesBackToThePoolAtOnce() {
    clearAll();
    Fixture    f;
    auto const free = f.driver.host.pool->available();
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(static_cast<long>(f.driver.host.pool->available()),
               static_cast<long>(free),
               "no slot is held once the frame has been parsed");
}

// What an overflowing ring produces on the part: good records and records marked bad, mixed. A dropped record is read
// into the scratch buffer - not into the packet of the frame before it, which is only as long as THAT frame (a short
// one comes from the pool's smallest slots). The library's own bounds check (the build defines it on) ends the test
// there if it is.
void testADroppedRecordIsNotReadIntoThePacketOfTheFrameBeforeIt() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    auto const free   = f.driver.host.pool->available();
    Chip::receive(frameForUs(60));
    Chip::receive(frameForUs(1400), std::byte{0x02});   // RSR bit 1: CRC error (DS 5.7)
    Chip::receive(frameForUs(61));
    Chip::receive(frameForUs(1500), std::byte{0x01});   // RSR bit 0: overflow error
    Chip::receive(frameForUs(62));
    pollFor(f.driver, 8ms);
    checkEqual(f.received() - before, 3, "the three good frames reach the stack");
    checkEqual(f.driver.health().rxErrors, 2, "the two bad records are counted");
    checkEqual(f.driver.health().rxPointerResets, 0, "and read past");
    checkEqual(static_cast<long>(f.driver.host.pool->available()),
               static_cast<long>(free),
               "with every slot back in the pool");
}

void testARecordLongerThanAFrameIsConsumedAndDropped() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    Chip::receive(frameForUs(
      1518));   // a tagged frame's size: the chip passes it (RLENCR), the stack takes 1514
    Chip::receive(frameForUs(1514));
    pollFor(f.driver, 6ms);
    checkEqual(f.received() - before, 1, "only the frame of 1514 bytes reaches the stack");
    checkEqual(f.driver.health().rxErrors, 1, "the longer one is counted");
    checkEqual(f.driver.health().rxPointerResets, 0, "and read past");
}

// An overflow costs the frames there was no room for and nothing else: what the ring stored parses to its end, the
// chip goes on by itself once there is room (what the part does, see the harness), and the driver reads on.
void testAnOverflowIsCountedAndReadPastWithoutAReset() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    auto const resets = Chip::receivePointerResets;
    int        stored = 0;
    while(Chip::receive(frameForUs(1000))) { ++stored; }
    check(Chip::overflowed, "the ring overflowed");
    checkEqual(stored, 13, "after thirteen records of 1008 bytes");
    pollFor(f.driver, 40ms);
    checkEqual(f.received() - before, 13, "everything that was stored reaches the stack");
    checkEqual(f.driver.health().rxOverflows, 1, "the overflow is counted once");
    checkEqual(f.driver.health().rxPointerResets, 0, "under its own counter only");
    checkEqual(Chip::receivePointerResets - resets, 0, "the receive addresses are left alone");
    check(!Chip::overflowed && Chip::receiving(), "the chip goes on by itself");
    check(f.driver.ready() && f.driver.healthy(), "the driver stayed ready, and healthy");
    while(Chip::receive(frameForUs(1000))) {}
    pollFor(f.driver, 40ms);
    checkEqual(f.driver.health().rxOverflows, 2, "the next overflow is one more");
    checkEqual(f.received() - before, 26, "and loses nothing that was stored either");
}

// The frames behind an overflow. The ring is read empty between two of them again and again, with the partner
// sending all the while; with a reset there - reception off, a pause of 1 ms, reception on - what arrived in it was
// lost, a whole flight of every connection's.
void testWhatArrivesWhileAnOverflowedRingIsReadEmptyReachesTheStack() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    int        stored = 0;
    while(Chip::receive(frameForUs(1000))) { ++stored; }
    int behind = 0;
    int lost   = 0;
    for(int pass = 0; pass < 200; ++pass) {
        pollFor(f.driver, 200us);
        if(Chip::receive(frameForUs(60))) {
            ++behind;
        } else if(behind != 0) {
            ++lost;
        }
    }
    pollFor(f.driver, 5ms);
    check(behind > 100, "there is room again, and frames arrive");
    checkEqual(lost, 0, "every one from then on is taken");
    checkEqual(f.received() - before, stored + behind, "and reaches the stack");
}

// The partner is paused while the ring is nearly full, and goes on as soon as there is room - not when the pause's
// FFFFh quanta are over, 336 ms later.
void testAnOverflowLeavesThePartnerSending() {
    clearAll();
    Fixture f;
    while(Chip::receive(frameForUs(1000))) {}
    check(Chip::partnerPaused(), "the chip paused the partner before the ring was full");
    pollFor(f.driver, 40ms);
    check(!Chip::partnerPaused(), "the partner may send again once the ring has been read");
}

// The overflow that was read past is over: a ring that stops parsing later is no part of it, and is counted.
void testARingThatStopsParsingAfterAnOverflowWasReadPastIsCounted() {
    clearAll();
    Fixture    f;
    auto const resets = Chip::receivePointerResets;
    while(Chip::receive(frameForUs(1000))) {}
    pollFor(f.driver, 40ms);
    Chip::put(std::byte{0x5a});
    pollFor(f.driver, 10ms);
    checkEqual(f.driver.health().rxPointerResets,
               1,
               "a ring that was lost, not the overflow before it");
    checkEqual(Chip::receivePointerResets - resets, 1, "the read address is reset");
}

// The overflow bit of the status is a state the driver samples once a turn; the frames lost are counted by the chip
// itself (ROCR: every dropped frame, eight bits, cleared by the read - what the part does, see the harness) and read
// with every housekeeping turn.
void testFramesTheChipDropsForWantOfMemoryAreCountedByItsOwnCounter() {
    clearAll();
    Fixture f;
    while(Chip::receive(frameForUs(1000))) {
    }   // the ring is full: that frame was the first one dropped
    for(int i = 0; i < 8; ++i) {
        (void)Chip::receive(frameForUs(1000));
    }   // eight more: nine dropped
    checkEqual(Chip::overflowCount, 9, "the chip counts every dropped frame");
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.driver.health().rxOverflowFrames, 9, "and the driver takes the count as it reads");
    checkEqual(Chip::overflowCount, 0, "the read cleared the chip's counter");
    pollHousekeepingTurns(f.driver, 2);
    checkEqual(f.driver.health().rxOverflowFrames, 9, "nothing is added while nothing is dropped");
    check(f.driver.healthy(), "a full ring under a flood is weather: the driver stays healthy");
    // All eight bits count: 83h is 131 frames, not three and a flag.
    Chip::overflowCount = 0x83;
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.driver.health().rxOverflowFrames, 9 + 131, "the top bit is part of the count");
}

// An overflow may leave the ring in a state that does not parse. That reset belongs to the overflow, which is
// already counted: the read-address counter is for a ring that stopped parsing without one.
void testAnOverflowThatLeavesTheRingUnparseableCountsAsTheOverflow() {
    // Unparseable at the record's first byte, and unparseable in its header (a length no frame can have).
    for(bool const inTheHeader : {false, true}) {
        clearAll();
        Fixture    f;
        auto const before = f.received();
        auto const resets = Chip::receivePointerResets;
        if(inTheHeader) {
            Chip::put(std::byte{0x01});
            Chip::put(std::byte{0x00});
            Chip::put(std::byte{0xff});
            Chip::put(std::byte{0xff});
        } else {
            Chip::put(std::byte{0x5a});   // not a record's start
        }
        Chip::overflowed = true;   // and the chip says it overflowed
        pollFor(f.driver, 10ms);
        checkEqual(f.driver.health().rxOverflows, 1, "the overflow is counted");
        checkEqual(f.driver.health().rxPointerResets,
                   0,
                   "the reset it needs is not counted a second time");
        checkEqual(Chip::receivePointerResets - resets, 1, "and the read address is reset");
        check(Chip::receiving(), "reception is on again");
        Chip::receive(frameForUs(60));
        pollFor(f.driver, 2ms);
        checkEqual(f.received() - before, 1, "the next frame arrives");
    }
}

// The overflow bit may stay set (the datasheet does not say what clears it): one overflow, not one on every pass that
// sees the bit, and frames are read all the same.
void testAnOverflowBitThatStaysSetIsCountedOnce() {
    clearAll();
    Fixture    f;
    auto const before    = f.received();
    auto const resets    = Chip::receivePointerResets;
    Chip::overflowSticks = true;
    while(Chip::receive(frameForUs(1000))) {}
    pollFor(f.driver, 100ms);
    checkEqual(f.driver.health().rxOverflows, 1, "counted once");
    checkEqual(Chip::receivePointerResets - resets, 0, "with the receive addresses left alone");
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 14, "frames keep arriving behind it");
}

// A ring that overflowed and does not parse behind its last whole record: it draws a reset of the receive addresses
// that counts as the overflow, not as a ring that was lost. The records stored before that place.
int overflowIntoARingThatDoesNotParse() {
    int stored = 0;
    while(Chip::receive(frameForUs(1000))) { ++stored; }
    Chip::put(std::byte{0x5a});
    return stored;
}

// A reset of the receive addresses that meets an arriving frame leaves the chip's write address below the ring (what
// the part does, see the harness). The driver reads the address back before it switches reception on, and resets
// again. Without that the status promised a record at once - the two addresses differ -, the ring's start still
// held the records of the pass before, and every one of them reached the stack a second time.
void testAResetThatMeetsAnArrivingFrameIsIssuedAgain() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    auto const resets = Chip::receivePointerResets;
    auto const stored = overflowIntoARingThatDoesNotParse();
    check(Chip::overflowed, "the ring overflowed");
    check(Chip::memory[0x0C00] == std::byte{0x01}, "and a record's marker lies at its start");
    Chip::resetsDuringAFrame = 1;   // the reset behind the overflow meets a frame
    pollFor(f.driver, 40ms);
    checkEqual(f.received() - before, stored, "what was stored reaches the stack once, not twice");
    checkEqual(Chip::receivePointerResets - resets, 2, "the reset is issued a second time");
    checkEqual(Chip::receiveWrite, 0x0C00, "after which the chip writes at the ring's start");
    checkEqual(f.driver.health().rxResetRepeats, 1, "counted as a repeated reset");
    checkEqual(f.driver.health().rxPointerResets, 0, "and the reset is the overflow's");
    checkEqual(f.driver.health().rxOverflows, 1, "one overflow");
    check(Chip::receiving(), "reception is on again");
    check(f.driver.ready() && f.driver.healthy(), "the driver stayed ready, and healthy");
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, stored + 1, "and the next frame arrives, once");
    pollHousekeepingTurns(f.driver, 4);   // a quiet link
    checkEqual(f.received() - before, stored + 1, "nothing more on a quiet link");
    checkEqual(Chip::receivePointerResets - resets, 2, "and no further reset");
}

// Reception is not switched on while the write address is below the ring: what arrived then was stored in the
// transmit area. Two resets in a row meet the frame here - a long one on a 10 Mbit/s link outlasts the pause.
void testReceptionStaysOffUntilTheWriteAddressIsInTheRing() {
    clearAll();
    Fixture f;
    (void)overflowIntoARingThatDoesNotParse();
    Chip::resetsDuringAFrame  = 2;
    bool       onBelowTheRing = false;
    auto const end            = TestClock::now() + 40ms;
    while(TestClock::now() < end) {
        f.driver.poll();
        Spi::turn();
        TestClock::advance(200us);
        onBelowTheRing
          = onBelowTheRing || (Chip::receiving() && Chip::receiveWrite < Chip::receiveBegin);
    }
    check(!onBelowTheRing, "reception was never on with the write address below the ring");
    checkEqual(f.driver.health().rxResetRepeats, 2, "two resets were repeated");
    checkEqual(Chip::receiveWrite, 0x0C00, "the chip writes at the ring's start");
    check(Chip::receiving(), "and reception is on again");
    check(f.driver.healthy(), "nothing of it is a malfunction");
}

// The tries are bounded. Four resets in a row that meet a frame are still a frame; a write address that a fifth
// does not move either is a chip in a state a reset of the addresses does not end, and it is brought up anew: here
// no reset of the addresses takes at all until the chip is reset as a whole.
void testAWriteAddressThatNoResetMovesReinitialisesTheChip() {
    {
        clearAll();
        Fixture    f;
        auto const softResets = Chip::softResets;
        (void)overflowIntoARingThatDoesNotParse();
        Chip::resetsDuringAFrame = Driver::receiveResetTries;
        pollFor(f.driver, 40ms);
        checkEqual(f.driver.health().rxResetRepeats,
                   Driver::receiveResetTries,
                   "as many repeats as there are tries");
        checkEqual(Chip::softResets - softResets, 0, "the last of them took: no re-initialisation");
        checkEqual(f.driver.health().rxPointerResets, 0, "and no malfunction");
        check(Chip::receiving() && Chip::receiveWrite == 0x0C00,
              "reception is on, at the ring's start");
    }
    {
        clearAll();
        Fixture    f;
        auto const before     = f.received();
        auto const softResets = Chip::softResets;
        (void)overflowIntoARingThatDoesNotParse();
        Chip::resetsDuringAFrame = 1000;
        pollFor(f.driver, 40ms);
        checkEqual(Chip::softResets - softResets, 1, "the chip is reset as a whole");
        checkEqual(f.driver.health().rxResetRepeats,
                   Driver::receiveResetTries,
                   "after the tries were used up");
        checkEqual(f.driver.health().rxPointerResets, 1, "counted as a ring that was thrown away");
        check(!f.driver.healthy(), "which is a malfunction");
        (void)untilReady(f.driver, 5s);
        pollFor(f.driver, 5ms);
        check(f.driver.ready(), "the driver comes back");
        check(Chip::receiving() && Chip::receiveWrite == 0x0C00,
              "with reception on, at the ring's start");
        auto const afterBringUp = f.received();
        Chip::receive(frameForUs(60));
        pollFor(f.driver, 2ms);
        checkEqual(f.received() - afterBringUp, 1, "and the next frame arrives");
        check(f.received() - before >= 13, "what the ring held before was delivered");
    }
}

// The bound is one recovery's: two recoveries that each needed most of the tries are two frames that were arriving,
// not one chip that does not reset.
void testEveryRecoveryHasItsOwnTries() {
    clearAll();
    Fixture    f;
    auto const softResets = Chip::softResets;
    for(int recovery = 0; recovery < 2; ++recovery) {
        (void)overflowIntoARingThatDoesNotParse();
        Chip::resetsDuringAFrame = Driver::receiveResetTries - 1;
        pollFor(f.driver, 40ms);
    }
    checkEqual(f.driver.health().rxOverflows, 2, "two overflows");
    checkEqual(f.driver.health().rxResetRepeats,
               2 * (Driver::receiveResetTries - 1),
               "each with its repeats");
    checkEqual(Chip::softResets - softResets, 0, "and no re-initialisation");
    checkEqual(f.driver.health().rxPointerResets, 0, "nor a malfunction");
    check(Chip::receiving() && Chip::receiveWrite == 0x0C00,
          "reception is on, at the ring's start");
}

// The status says a record waits and there is none where the read address stands: the two cannot disagree for good.
// (Here: the record's first byte reads 00h - the read address might as well be somewhere else in the ring.)
void testAStatusThatKeepsPromisingARecordResetsTheReadAddress() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    Chip::receive(frameForUs(60));
    Chip::memory[Chip::readAddress] = std::byte{0};
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.health().rxPointerResets, 0, "not at the first disagreement");
    pollFor(f.driver, 60ms);
    checkEqual(f.driver.health().rxPointerResets, 1, "but after it has lasted: counted, and reset");
    check(Chip::receiving() && f.driver.ready(), "reception is on, without a chip reset");
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "and the next frame arrives");
    pollFor(f.driver, 100ms);
    checkEqual(f.driver.health().rxPointerResets, 1, "once");
}

// Disagreements that end do not add up: it is the unbroken run that means the address is lost.
// The status bit can read set with nothing stored (what the part does where traffic stops, see the harness): the
// chip's two addresses stand at one place, the driver has the next record there too, and the byte under them is
// 00h. No ring is lost by that - it is empty. The addresses are reset, which ended the state on the part, and the
// event is counted as a status bit that was wrong.
void testAStatusBitSetOverAnEmptyRingIsNoLostRing() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    for(int i = 0; i < 3; ++i) {
        Chip::receive(frameForUs(60));
        pollFor(f.driver, 2ms);
    }
    check(Chip::readAddress != 0x0C00 && Chip::readAddress == Chip::receiveWrite,
          "the ring is empty, away from its start");
    auto const resets        = Chip::receivePointerResets;
    Chip::readyFlagStuckHigh = true;
    pollFor(f.driver, 2ms);
    checkEqual(Chip::receivePointerResets - resets, 0, "nothing at the first turns");
    pollFor(f.driver, 60ms);
    checkEqual(f.driver.health().rxReadyStale, 1, "counted as a status bit that was wrong");
    checkEqual(f.driver.health().rxPointerResets, 0, "and not as a ring that was lost");
    checkEqual(Chip::receivePointerResets - resets, 1, "the addresses are reset");
    check(f.driver.ready() && f.driver.healthy(), "the driver stays ready, and healthy");
    check(Chip::receiving(), "reception is on");
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 4, "and the next frame arrives");
    pollFor(f.driver, 100ms);
    checkEqual(f.driver.health().rxReadyStale, 1, "once");
    checkEqual(Chip::receivePointerResets - resets, 1, "one reset");
}

// The same status, with the chip's two addresses at one place where the driver does NOT have its next record: the
// ring is empty there too, but an address went astray - the driver's own account of it. That is a malfunction.
void testAStatusBitSetOverAnEmptyRingElsewhereIsALostAddress() {
    clearAll();
    Fixture f;
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    Chip::readAddress
      = 0x2000;   // both of the chip's addresses, away from where the driver reads next
    Chip::receiveWrite       = 0x2000;
    Chip::readyFlagStuckHigh = true;
    pollFor(f.driver, 60ms);
    checkEqual(f.driver.health().rxPointerResets, 1, "counted as a read address that was lost");
    checkEqual(f.driver.health().rxReadyStale, 0, "not as a status bit");
    check(!f.driver.healthy(), "and the driver says so");
    check(Chip::receiving() && Chip::readAddress == 0x0C00,
          "reception is on, from the ring's start");
}

// A bus fault that cuts the report short leaves the two addresses unread. The event is counted all the same, once:
// as the lost ring, since nothing told it apart.
void testAStatusBitEventCutShortByABusFaultIsCountedOnce() {
    // Sixty-four turns of a status and two peeks, then the four address reads of the report: a fault in each of
    // those four, and in the request before and after them.
    for(int position = 0; position < 6; ++position) {
        clearAll();
        Fixture    f;
        auto const where         = " (request " + std::to_string(position) + ")";
        auto const turns         = Driver::readyWithoutRecordLimit;
        Chip::readyFlagStuckHigh = true;
        Spi::faultAfter          = 3 * turns - 1 + position;
        Spi::overrunNext         = 1;
        pollFor(f.driver, 80ms);
        checkEqual(f.driver.health().rxReadyStale + f.driver.health().rxPointerResets,
                   1,
                   "one event, counted once" + where);
        check(Chip::receiving() && f.driver.ready(), "reception is on" + where);
    }
}

void testDisagreementsThatEndDoNotAddUp() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    for(int round = 0; round < 3; ++round) {
        Chip::receive(frameForUs(60));
        auto const at    = Chip::readAddress;
        Chip::memory[at] = std::byte{0};
        pollFor(f.driver, 8ms);   // forty turns that find nothing
        Chip::memory[at] = std::byte{0x01};
        pollFor(f.driver, 2ms);
    }
    checkEqual(f.received() - before, 3, "each frame arrives once its record is there");
    checkEqual(f.driver.health().rxPointerResets, 0, "and three short disagreements reset nothing");
}

void testAWaitingRecordIsFoundWhenTheStatusBitDoesNotSaySo() {
    clearAll();
    Fixture    f;
    auto const before       = f.received();
    Chip::readyFlagStuckLow = true;
    Chip::receive(frameForUs(60));
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.received() - before,
               0,
               "one housekeeping turn alone does not act: a frame may be arriving");
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.received() - before, 1, "the second finds the frame by the chip's write address");
    checkEqual(f.driver.health().rxReadyMisses, 1, "and the missing status bit is counted");
    checkEqual(f.driver.health().rxPointerResets, 0, "without a read-address reset");
}

void testAFrameArrivingAtAHousekeepingTurnIsNoMissedStatusBit() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    // The write address has moved and the status bit is still clear at one housekeeping turn - then the bit shows.
    Chip::readyFlagStuckLow = true;
    Chip::receive(frameForUs(60));
    pollHousekeepingTurns(f.driver, 1);
    Chip::readyFlagStuckLow = false;
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "the frame is read when the status bit shows it");
    checkEqual(f.driver.health().rxReadyMisses, 0, "and no missed status bit is counted");
    // The next record the bit does not show starts the comparison from the top: two turns again, not one.
    Chip::readyFlagStuckLow = true;
    Chip::receive(frameForUs(60));
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.received() - before, 1, "a record taken in between starts the comparison again");
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.received() - before, 2, "and the second turn finds it");
    checkEqual(f.driver.health().rxReadyMisses, 1, "counted once");
}

void testAWriteAddressAheadOfNothingResetsTheReadAddress() {
    clearAll();
    Fixture f;
    // The chip's write address has moved on, the status bit is clear, and where the read address stands there is
    // no record: the read address is not where the chip's records are.
    Chip::readyFlagStuckLow = true;
    Chip::receiveWrite      = static_cast<std::uint16_t>(Chip::receiveWrite + 80);
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.driver.health().rxPointerResets, 0, "not on one housekeeping turn");
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.driver.health().rxPointerResets, 1, "on the second");
    checkEqual(f.driver.health().rxReadyMisses,
               0,
               "which is no missed status bit: no record was found");
    Chip::readyFlagStuckLow = false;
    auto const before       = f.received();
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "and the next frame is read normally");
}

// One housekeeping turn has seen the write address ahead; then the addresses are reset and the next record the bit
// does not show ends at the very same place. That is one sighting of the new record, not the second of the old.
void testAResetOfTheAddressesStartsTheComparisonAgain() {
    for(bool const throughBringUp : {false, true}) {
        clearAll();
        Fixture    f;
        auto const before       = f.received();
        Chip::readyFlagStuckLow = true;
        Chip::receive(frameForUs(60));
        pollHousekeepingTurns(f.driver, 1);
        checkEqual(f.received() - before, 0, "seen once, not acted on");
        auto const seenAt       = Chip::receiveWrite;
        Chip::readyFlagStuckLow = false;
        if(throughBringUp) {
            Chip::linkUp = false;
            pollFor(f.driver, 2ms);
            Chip::linkUp = true;
            (void)untilReady(f.driver, 1s);
        } else {
            Chip::memory[0x0C00] = std::byte{0x5a};   // no marker: the read address is reset
            pollFor(f.driver, 5ms);
            checkEqual(f.driver.health().rxPointerResets, 1, "the read address was reset");
        }
        checkEqual(Chip::receiveWrite,
                   0x0C00,
                   "the chip's write address is at the ring's start again");
        auto const afterReset   = f.received();
        Chip::readyFlagStuckLow = true;
        Chip::receive(frameForUs(60));
        checkEqual(Chip::receiveWrite, seenAt, "the new record ends where the old one did");
        pollHousekeepingTurns(f.driver, 1);
        checkEqual(f.received() - afterReset, 0, "which is its first sighting: not acted on");
        pollHousekeepingTurns(f.driver, 1);
        checkEqual(f.received() - afterReset, 1, "the second is");
    }
}

// What the part does and its datasheet does not say: a reset of the receive addresses moves the addresses and
// leaves the memory as it was. The byte under the read address is then the marker of an old record, or - once the
// ring has wrapped - a byte from the middle of an old frame. The three tests below put old records into the ring
// first; a driver that looks at the ring without the chip saying a record is there reads them again.

void testAfterAReadAddressResetDeliveredRecordsAreNotReadAgain() {
    clearAll();
    Fixture f;
    for(int i = 0; i < 6; ++i) {
        Chip::receive(frameForUs(60));
        pollFor(f.driver, 2ms);
    }
    auto const before = f.received();
    check(Chip::memory[0x0C00] == std::byte{0x01},
          "an old record's marker lies at the ring's start");
    f.driver.faults().arm(Kvasir::Net::FaultKind::rxCorruptLen, 1);
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 5ms);
    checkEqual(f.driver.health().rxPointerResets, 1, "the read address was reset");
    auto const resets = Chip::receivePointerResets;
    pollHousekeepingTurns(f.driver, 6);   // a quiet link
    checkEqual(f.received() - before, 0, "no old frame is delivered a second time");
    checkEqual(f.driver.health().rxPointerResets, 1, "no further read-address reset");
    checkEqual(Chip::receivePointerResets - resets, 0, "none on the chip either");
    checkEqual(f.driver.health().rxOverflows, 0, "no overflow");
    checkEqual(f.driver.health().rxReadyMisses, 0, "no missed status bit");
    checkEqual(Chip::readAddress, 0x0C00, "and the read address is still at the ring's start");
    Chip::receive(frameForUs(61));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "the next frame is delivered, once");
}

void testAfterAReadAddressResetAByteOfADeliveredFrameIsLeftAlone() {
    clearAll();
    Fixture f;
    // More than the ring holds, so that its start lies in the middle of a frame (payload 5Ah).
    for(int i = 0; i < 14; ++i) {
        Chip::receive(frameForUs(1000));
        pollFor(f.driver, 3ms);
    }
    auto const before = f.received();
    check(Chip::memory[0x0C00] == std::byte{0x5a},
          "a byte from the middle of a frame lies at the ring's start");
    f.driver.faults().arm(Kvasir::Net::FaultKind::rxCorruptLen, 1);
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 5ms);
    checkEqual(f.driver.health().rxPointerResets, 1, "the read address was reset");
    pollHousekeepingTurns(f.driver, 6);   // a quiet link
    checkEqual(f.driver.health().rxPointerResets,
               1,
               "and is not reset again with every housekeeping turn");
    checkEqual(f.received() - before, 0, "nothing is delivered");
    Chip::receive(frameForUs(61));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "the next frame is delivered");
}

void testABringUpDoesNotReadWhatTheRingHeldBefore() {
    clearAll();
    Fixture f;
    for(int i = 0; i < 6; ++i) {
        Chip::receive(frameForUs(60));
        pollFor(f.driver, 2ms);
    }
    auto const before = f.received();
    Chip::linkUp      = false;
    pollFor(f.driver, 2ms);
    Chip::linkUp = true;
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "the driver came back through bring-up");
    check(Chip::memory[0x0C00] == std::byte{0x01}, "with the old records still in the ring");
    pollHousekeepingTurns(f.driver, 6);
    checkEqual(f.received() - before, 0, "none of them is delivered a second time");
    checkEqual(f.driver.health().rxPointerResets, 0, "no read-address reset");
    checkEqual(f.driver.health().rxReadyMisses, 0, "no missed status bit");
    Chip::receive(frameForUs(61));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "the next frame is delivered, once");
}

// ---------------------------------------------------------------------------
// running: transmit
// ---------------------------------------------------------------------------

std::vector<std::byte> markedFrame(std::size_t  size,
                                   std::uint8_t tag) {
    std::vector<std::byte> frame(size);
    for(std::size_t i = 0; i < size; ++i) {
        frame[i] = static_cast<std::byte>((i * 7 + tag) & 0xFFU);
    }
    frame[14] = std::byte{0xc0};
    frame[15] = std::byte{0xde};
    frame[16] = static_cast<std::byte>(tag);
    return frame;
}

[[nodiscard]] bool isMarked(std::vector<std::byte> const& frame,
                            std::uint8_t                  tag) {
    return frame.size() > 16 && frame[14] == std::byte{0xc0} && frame[15] == std::byte{0xde}
        && frame[16] == static_cast<std::byte>(tag);
}

bool stage(Fixture&                      f,
           std::vector<std::byte> const& frame) {
    auto packet = f.driver.stack.host.pool->allocate(frame.size());
    if(!packet) { return false; }
    std::ranges::copy(frame, packet.data().begin());
    return f.driver.stagePacket(std::move(packet));
}

// How often the chip sent exactly `frame`; -1 if it sent a frame carrying the tag that is not `frame`.
int timesSent(std::vector<std::byte> const& frame,
              std::uint8_t                  tag) {
    int count = 0;
    for(auto const& s : Chip::sent) {
        if(s == frame) {
            ++count;
        } else if(isMarked(s, tag)) {
            return -1;
        }
    }
    return count;
}

void testAStagedFrameIsSent() {
    clearAll();
    Fixture    f;
    auto const small = markedFrame(100, 1);
    check(stage(f, small), "staged");
    pollFor(f.driver, 2ms);
    checkEqual(timesSent(small, 1), 1, "a staged frame goes out byte for byte, once");
    checkEqual((reg(Chip::txplh) << 8) | reg(Chip::txpll),
               100,
               "TXPLL/TXPLH hold its length (DS 5.49)");
    auto const full = markedFrame(1514, 2);
    check(stage(f, full), "staged");
    pollFor(f.driver, 4ms);
    checkEqual(timesSent(full, 2), 1, "and a full-size one");
    checkEqual(Chip::overlappingRequests, 0, "no request while the previous one was pending");
    checkEqual(Chip::registerBursts, 0, "with one data byte per register frame");
}

void testFramesThroughTheTransmitMemorysEndAreSent() {
    clearAll();
    Fixture f;
    // The transmit memory is 3072 bytes (DS 8.3): frames of 1400 bytes walk the write address through its end.
    bool wrapped = false;
    for(std::uint8_t tag = 10; tag < 16; ++tag) {
        auto const frame = markedFrame(1400, tag);
        check(stage(f, frame), "staged");
        pollFor(f.driver, 4ms);
        checkEqual(timesSent(frame, tag), 1, "frame " + std::to_string(tag) + " goes out whole");
        wrapped = wrapped
               || (!Chip::sentFrom.empty()
                   && static_cast<std::size_t>(Chip::sentFrom.back()) + 1400 > Chip::transmitEnd);
    }
    check(wrapped, "at least one of them ran through the memory's end");
}

// What a second beside a source that stages a frame for every one that left came to.
struct BesideASource {
    long                      read{};    // frames the stack was handed
    long                      turns{};   // receive turns
    long                      sent{};
    std::chrono::microseconds unread{};   // the longest time none was read
    std::chrono::microseconds pass{};     // the longest poll()
    int                       silent{};   // passes that sent nothing
};

// `arriving`: the peer fills the chip's receive memory again before every pass, with frames of `size`.
BesideASource besideASource(bool        arriving,
                            std::size_t size = 1514) {
    clearAll();
    Fixture f;
    pollFor(f.driver, 1500ms);   // past what the stack sends by itself
    auto const    start    = TestClock::now();
    auto          lastRead = start;
    auto const    readAt   = f.received();
    auto const    turnsAt  = Chip::reads[Chip::nsr];
    auto const    sentAt   = Chip::sent.size();
    auto const    frame    = markedFrame(1514, 9);
    BesideASource came{};
    while(TestClock::now() - start < 1s) {
        while(stage(f, frame)) {}
        while(arriving && Chip::receive(frameForUs(size))) {}
        auto const readBefore = f.received();
        auto const sentBefore = Chip::sent.size();
        auto const passAt     = TestClock::now();
        f.driver.poll();
        came.pass = std::max(
          came.pass,
          std::chrono::duration_cast<std::chrono::microseconds>(TestClock::now() - passAt));
        Spi::turn();
        auto const now = TestClock::now();
        came.unread
          = std::max(came.unread,
                     std::chrono::duration_cast<std::chrono::microseconds>(now - lastRead));
        if(f.received() != readBefore) { lastRead = now; }
        if(Chip::sent.size() == sentBefore) { ++came.silent; }
        TestClock::advance(200us);
    }
    came.read  = f.received() - readAt;
    came.turns = Chip::reads[Chip::nsr] - turnsAt;
    came.sent  = static_cast<long>(Chip::sent.size() - sentAt);
    return came;
}

// Sending goes first while a frame is staged, and beside such a source one always is: only the status turn, twice a
// second, read anything, and the chip dropped most of what came in. Now the memory is read at least every
// rxTurnInterval, all it held when the turn began and no more, and sending has the rest of the time.
void testASourceWithoutAPauseLeavesReceivingItsTurn() {
    constexpr std::chrono::microseconds interval = 20ms;
    check(Driver::rxTurnInterval == interval, "a receive turn is due every 20 ms");
    check(NetSim::ch390.bus.receiveEvery == interval,
          "  ... in the device model too (SimChips.hpp)");
    constexpr long ring = Kvasir::Ch390::receiveRingBytes;
    constexpr long batch
      = ring / (4 + 1514 + 4);   // a record: header, frame, check sequence (DS 8.5)
    auto const quiet = besideASource(false);
    auto const full  = besideASource(true);
    // The turn waits for the send chain in front of it, and a memory of full records goes over several calls.
    check(full.unread < interval + 6ms,
          "beside a source the longest time nothing is read is "
            + std::to_string(full.unread.count()) + " us");
    // The status turns, one every statusPoll, may fall between two of these.
    check(full.turns >= 1s / (interval + 6ms) && full.turns <= 1s / interval + 3,
          "  ... " + std::to_string(full.turns)
            + " turns in the second, no more than the interval asks for");
    check(full.read <= full.turns * batch && full.read >= (full.turns - 2) * batch,
          "  ... each all it held and not a record more: " + std::to_string(full.read) + " frames");
    // This bus takes 640 ns an octet: a memory of full records is 8 ms of the 10.
    check(full.sent * 100 > quiet.sent * 30,
          "  ... and " + std::to_string(full.sent) + " frames are sent, "
            + std::to_string(quiet.sent) + " with nothing to read");
    // A memory full of the smallest frames is the longest turn there is: the budgets spread it over passes.
    auto const     small        = besideASource(true, 60);
    constexpr long smallRecords = ring / (4 + 60 + 4);
    check(small.read <= (small.turns + 1) * smallRecords
            && small.read > (small.turns - 3) * smallRecords,
          "a memory full of 60-octet frames: " + std::to_string(small.read) + " in "
            + std::to_string(small.turns) + " turns, " + std::to_string(smallRecords) + " each");
    check(small.pass < 3ms, "  ... the longest pass " + std::to_string(small.pass.count()) + " us");
    checkEqual(quiet.read, 0, "with nothing to read");
    checkEqual(quiet.silent,
               0,
               "  ... a turn that finds the memory empty does not end the pass: every one sends");
}

// A due turn reads what was there when it began, over as many passes as the command queue's budget makes of it, and not
// what arrives meanwhile: a peer that sends as fast as the driver reads would keep it from ever sending again.
void testWhatArrivesDuringADueTurnDoesNotProlongIt() {
    clearAll();
    Fixture f;
    pollFor(f.driver, 1500ms);   // past what the stack sends by itself
    auto const read = [&f] { return static_cast<long>(f.driver.stack.host.stats.framesReceived); };
    auto const pass = [&f] {
        while(stage(f, markedFrame(1514, 9))) {}
        f.driver.poll();
        Spi::turn();
        TestClock::advance(200us);
    };
    auto const quietUntil = TestClock::now() + 60ms;
    while(TestClock::now() < quietUntil || f.driver.rxBusy) { pass(); }
    auto const     before = read();
    constexpr long held   = 100;
    for(long i = 0; i < held; ++i) { (void)Chip::receive(frameForUs(60)); }
    auto const giveUp = TestClock::now() + 1s;
    while(!f.driver.rxBusy && TestClock::now() < giveUp) { pass(); }
    long passes = 1;
    long came   = 0;
    for(; f.driver.rxBusy && TestClock::now() < giveUp; ++passes) {
        for(int i = 0; i < 40; ++i) { came += Chip::receive(frameForUs(60)) ? 1 : 0; }
        pass();
    }
    check(passes > 1 && came > 0,
          "a due turn goes over " + std::to_string(passes) + " passes, " + std::to_string(came)
            + " frames arrive meanwhile");
    checkEqual(read() - before, held, "  ... it reads the frames that were there, and ends");
}

// A frame every 100 us for as long as the clock runs, during a turn as well as between two.
void aFrameEvery100us() {
    (void)Chip::receive(frameForUs(60));
    TestClock::interruptAt = TestClock::current + 100us;
    TestClock::interrupt   = &aFrameEvery100us;
}

// Every turn leaves frames behind, those that came while it read: the next one is due an interval after it began all
// the same, not for as long as there is something to read, and between two the source sends.
void testTurnsThatLeaveFramesAreAnIntervalApart() {
    clearAll();
    Fixture f;
    pollFor(f.driver, 1500ms);
    aFrameEvery100us();
    auto const     turnsAt   = Chip::reads[Chip::nsr];
    auto const     sentAt    = Chip::sent.size();
    constexpr long intervals = 10;
    auto const     end       = TestClock::now() + intervals * Driver::rxTurnInterval;
    while(TestClock::now() < end) {
        while(stage(f, markedFrame(1514, 9))) {}
        f.driver.poll();
        Spi::turn();
        TestClock::advance(200us);
    }
    TestClock::interruptAt = TestClock::time_point::max();
    TestClock::interrupt   = nullptr;
    auto const turns       = Chip::reads[Chip::nsr] - turnsAt;
    check(turns >= intervals - 2 && turns <= intervals + 1,
          std::to_string(intervals)
            + " intervals of frames without a pause: " + std::to_string(turns) + " turns, "
            + std::to_string(Chip::sent.size() - sentAt) + " frames sent");
}

// The turn that is due finds nothing: the pass goes on with the frame that waited for it.
void testADueTurnThatFindsNothingDoesNotEndThePass() {
    clearAll();
    Fixture f;
    pollFor(f.driver, 1500ms);
    TestClock::advance(2 * Driver::rxTurnInterval);   // the application was away
    check(stage(f, markedFrame(100, 8)), "a frame is staged");
    auto const sentAt = Chip::sent.size();
    f.driver.poll();
    checkEqual(static_cast<long>(Chip::sent.size() - sentAt),
               1,
               "a due turn that finds nothing: the staged frame goes in the same pass");
}

// The turn is a bound on the wait for one, not one more: where receiving has its turns anyway - an idle device reads in
// every pass -, a staged frame still goes first.
void testAStagedFrameGoesBeforeTheReadWhereReceivingHasItsTurns() {
    clearAll();
    Fixture f;
    pollHousekeepingTurns(f.driver, 3);   // the next status turn is half a second away
    pollFor(f.driver, 3 * std::chrono::microseconds{Driver::rxTurnInterval});
    auto const frame = markedFrame(100, 8);
    check(Chip::receive(frameForUs(100)), "a frame waits in the memory");
    check(stage(f, frame), "  ... and one is staged");
    Spi::lateBy   = 1500us;
    Spi::loseNext = 1;
    f.driver.poll();
    check(f.driver.txBusy && !f.driver.rxBusy,
          "the first request of the pass is the staged frame's");
    pollFor(f.driver, 10ms);
    checkEqual(timesSent(frame, 8), 1, "  ... which is sent once");
    checkEqual(static_cast<long>(Chip::waiting()), 0, "  ... and the other is read behind it");
}

void testTheNextRequestWaitsForThePreviousOneToClear() {
    clearAll();
    Fixture f;
    Chip::transmitBusyReads = 3;   // the wire is slower than the bus here
    auto const first        = markedFrame(200, 20);
    auto const second       = markedFrame(300, 21);
    check(stage(f, first) && stage(f, second), "two frames staged");
    pollFor(f.driver, 5ms);
    checkEqual(timesSent(first, 20), 1, "the first goes out");
    checkEqual(timesSent(second, 21), 1, "and the second");
    checkEqual(Chip::overlappingRequests, 0, "the second request came after the first had cleared");
    // Each look at TXREQ that finds it set yields to the next pass (a step of its own): no cut at the budget.
    checkEqual(f.driver.health().chainCuts, 0, "  ... its waits for TXREQ are no chain cuts");
}

// A memory write the chip took short (the model's shortMemoryWrite: what a CH390D did under a transmit flood, its
// bus error counter moving with it) leaves its write address (MWRL/MWRH, DS 5.48) behind the chip's own account of
// where the next frame starts: from then on every frame is written in one place and sent from another, and the
// request still clears (DS 5.3), so nothing but the write address shows it. The housekeeping turn reads it back
// against the lengths written since the last reset of the transmit addresses, and that reset (MPTRCR.RST_TX,
// DS 5.40: the transmit write and read address) ends it.
void testAMemoryWriteTheChipTookShortResetsTheTransmitAddresses() {
    clearAll();
    Fixture    f;
    auto const pointerResets = Chip::transmitPointerResets;
    Chip::shortMemoryWrite   = 287;
    auto const cut           = markedFrame(1066, 40);
    check(stage(f, cut), "staged");
    pollFor(f.driver, 4ms);
    auto const after = markedFrame(600, 41);
    check(stage(f, after), "staged");
    pollFor(f.driver, 4ms);
    check(timesSent(after, 41) != 1,
          "the frame behind the short write is not what goes out (the state this recovers from)");
    checkEqual(f.driver.health().txAddressResets, 0, "nothing judged before a housekeeping turn");
    pollHousekeepingTurns(f.driver, 1);
    checkEqual(f.driver.health().txAddressResets,
               1,
               "the write address read back is counted as astray");
    check(!f.driver.healthy(), "a malfunction, not weather");
    checkEqual(f.driver.health().spiAlignErrors, 1, "the bus error the chip counted with it");
    // The reset is issued with the next frame. Until then the address is not judged again: the driver's account is
    // no account while the reset is due, and the same event is not counted twice.
    pollHousekeepingTurns(f.driver, 2);
    checkEqual(f.driver.health().txAddressResets,
               1,
               "counted once while its reset waits for a frame");
    auto const next = markedFrame(700, 42);
    check(stage(f, next), "staged");
    pollFor(f.driver, 4ms);
    checkEqual(Chip::transmitPointerResets - pointerResets,
               1,
               "the transmit addresses were reset, once");
    checkEqual(timesSent(next, 42), 1, "and the next frame goes out whole");
    check(f.driver.ready(), "without a re-initialisation");
    pollHousekeepingTurns(f.driver, 2);
    checkEqual(f.driver.health().txAddressResets,
               1,
               "the next turns find the address where the frames put it");
}

// The comparison holds across the end of the transmit memory, where the write address returns to 0 (IMR.PAR, DS 8.3,
// 5.51), across a resync that drops a transmit chain halfway, and across a re-initialisation: no reset of a write
// address that stands where the frames put it.
void testAWriteAddressWhereTheFramesPutItIsNeverReset() {
    clearAll();
    Fixture      f;
    auto const   pointerResets = Chip::transmitPointerResets;
    std::uint8_t tag           = 50;
    auto const   sendSome      = [&](int count) {
        for(int i = 0; i < count; ++i, ++tag) {
            auto const frame = markedFrame(60 + (static_cast<std::size_t>(tag) * 97U) % 1450U, tag);
            check(stage(f, frame), "staged");
            pollFor(f.driver, 4ms);
            checkEqual(timesSent(frame, tag),
                       1,
                       "frame " + std::to_string(tag) + " goes out whole");
        }
        pollHousekeepingTurns(f.driver, 1);
    };
    sendSome(12);   // more than 3 KiB: through the memory's end
    check(!Chip::sentFrom.empty() && Chip::sentFrom.back() < 0x0C00,
          "sent from inside the transmit memory");
    Chip::linkUp
      = false;   // a lost link: bring-up again, the transmit addresses reset by the configuration
    pollFor(f.driver, 2ms);
    Chip::linkUp = true;
    (void)untilReady(f.driver, 1s);
    pollFor(f.driver, 5ms);
    sendSome(12);
    checkEqual(f.driver.health().txAddressResets, 0, "never counted");
    checkEqual(Chip::transmitPointerResets - pointerResets,
               1,
               "and the addresses reset only by the re-initialisation");
}

void testATransmitRequestThatNeverClearsReinitialisesTheChip() {
    clearAll();
    Fixture    f;
    auto const resets        = Chip::softResets;
    Chip::transmitterStopped = true;
    check(stage(f, markedFrame(100, 30)) && stage(f, markedFrame(100, 31)), "two frames staged");
    pollFor(f.driver, 450ms);
    checkEqual(f.driver.health().txTimeouts, 0, "not before the transmit deadline");
    pollFor(f.driver, 100ms);
    checkEqual(f.driver.health().txTimeouts, 1, "the request pending past the deadline is counted");
    checkEqual(f.driver.health().chainStalls, 0, "as that, not as a stalled chain");
    checkEqual(f.driver.health().cmdQStalls, 0, "nor as a stalled queue");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and the driver is back");
    checkEqual(Chip::overlappingRequests, 0, "the second frame was never requested over the first");
    // The chip's transmitter runs again because it was reset, not because the test let it go: two frames, the second
    // of which needs the first one's request over.
    auto const after  = markedFrame(200, 32);
    auto const behind = markedFrame(200, 33);
    check(stage(f, after) && stage(f, behind), "two more frames staged");
    pollFor(f.driver, 600ms);
    checkEqual(timesSent(after, 32), 1, "the first goes out");
    checkEqual(timesSent(behind, 33), 1, "and the one behind it: the transmitter runs again");
    checkEqual(f.driver.health().txTimeouts, 1, "no second request past the deadline");
    checkEqual(Chip::softResets - resets, 1, "through one software reset");
}

// ---------------------------------------------------------------------------
// the silent link (Net/LinkSilence.hpp): frames out, nothing in - the chip, the bus and the link all answer, and
// no frame arrives. The stack asks the neighbour it heard from last (the gateway here) three times, and unanswered,
// this driver re-initialises the chip from its software reset.
// ---------------------------------------------------------------------------

Kvasir::Net::MacAddress const  gatewayMac{"02:00:00:00:00:fe"};
Kvasir::Net::Ipv4Address const gatewayIp{"192.0.2.1"};
Kvasir::Net::MacAddress constexpr ourMacAddress = Config::mac;

// An ARP packet from the gateway about our address (RFC 826), padded to the shortest frame.
std::vector<std::byte> arpFromGateway(std::uint16_t                  operation,
                                      Kvasir::Net::MacAddress const& dst) {
    std::vector<std::byte> f(60, std::byte{0});
    (void)Kvasir::Net::EthHeader::write(std::span<std::byte>{f},
                                        dst,
                                        gatewayMac,
                                        Kvasir::Net::EtherType::arp);
    auto const a = std::span{f}.subspan(14);
    Kvasir::Net::storeBigEndian<std::uint16_t>(a, 0, 1);        // Ethernet
    Kvasir::Net::storeBigEndian<std::uint16_t>(a, 2, 0x0800);   // IPv4
    a[4] = std::byte{6};
    a[5] = std::byte{4};
    Kvasir::Net::storeBigEndian<std::uint16_t>(a, 6, operation);
    std::ranges::copy(gatewayMac.octets, a.subspan(8).begin());
    std::ranges::copy(gatewayIp.octets, a.subspan(14).begin());
    std::ranges::copy(Config::ipConfig.ownIp.octets, a.subspan(24).begin());
    return f;
}

// ARP requests for the gateway among the frames the chip sent from `from` on.
long questionsForTheGateway(std::size_t from) {
    long n = 0;
    for(std::size_t i = from; i < Chip::sent.size(); ++i) {
        auto const& s = Chip::sent[i];
        if(s.size() < 42 || Kvasir::Net::loadBigEndian<std::uint16_t>(s, 12) != 0x0806
           || Kvasir::Net::loadBigEndian<std::uint16_t>(s, 20) != 1)
        {
            continue;
        }
        if(std::ranges::equal(std::span{s}.subspan(38, 4), gatewayIp.octets)) { ++n; }
    }
    return n;
}

long stackCounter(Driver const&    driver,
                  std::string_view name) {
    long value = -1;
    driver.stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

// A pass every millisecond for `span`, a datagram to the gateway every second; with `answer` the gateway answers
// each ARP request for it.
void talkToTheGateway(Driver&                   driver,
                      Driver::UdpSocket&        port,
                      std::chrono::milliseconds span,
                      bool                      answer) {
    std::array<std::byte, 16> const payload{};
    auto const                      end      = TestClock::now() + span;
    auto                            nextSend = TestClock::now();
    while(TestClock::now() < end) {
        if(TestClock::now() >= nextSend) {
            (void)port.sendTo({Kvasir::Net::IpAddr{gatewayIp}, 9},
                              std::span<std::byte const>{payload});
            nextSend += 1s;
        }
        auto const before = Chip::sent.size();
        driver.poll();
        Spi::turn();
        TestClock::advance(1ms);
        if(answer && questionsForTheGateway(before) != 0) {
            (void)Chip::receive(arpFromGateway(2, ourMacAddress));
        }
    }
}

// A UDP datagram from the gateway for us (RFC 791, RFC 768; without a UDP checksum, which RFC 768 allows).
std::vector<std::byte> datagramForUs(std::uint16_t              port,
                                     std::span<std::byte const> payload) {
    constexpr std::size_t  headers = 14 + 20 + 8;
    std::vector<std::byte> f(std::max<std::size_t>(60, headers + payload.size()), std::byte{0});
    (void)Kvasir::Net::EthHeader::write(std::span<std::byte>{f},
                                        ourMacAddress,
                                        gatewayMac,
                                        Kvasir::Net::EtherType::ipv4);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x45};
    Kvasir::Net::storeBigEndian<std::uint16_t>(ip,
                                               2,
                                               static_cast<std::uint16_t>(20 + 8 + payload.size()));
    ip[8] = std::byte{64};
    ip[9] = std::byte{17};
    std::ranges::copy(gatewayIp.octets, ip.subspan(12).begin());
    std::ranges::copy(Config::ipConfig.ownIp.octets, ip.subspan(16).begin());
    std::uint32_t sum = 0;
    for(std::size_t i = 0; i < 20; i += 2) {
        sum += Kvasir::Net::loadBigEndian<std::uint16_t>(ip, i);
    }
    while((sum >> 16U) != 0) { sum = (sum & 0xffffU) + (sum >> 16U); }
    Kvasir::Net::storeBigEndian<std::uint16_t>(ip, 10, static_cast<std::uint16_t>(~sum));
    auto const udp = ip.subspan(20);
    Kvasir::Net::storeBigEndian<std::uint16_t>(udp, 0, 40000);
    Kvasir::Net::storeBigEndian<std::uint16_t>(udp, 2, port);
    Kvasir::Net::storeBigEndian<std::uint16_t>(udp,
                                               4,
                                               static_cast<std::uint16_t>(8 + payload.size()));
    std::ranges::copy(payload, udp.subspan(8).begin());
    return f;
}

// An application that reads all there is.
struct Service {
    typename Driver::UdpSocket port;
    std::vector<std::byte>     came{};   // the first octet of each datagram

    void readAll() {
        while(auto datagram = port.receive()) { came.push_back(datagram->data[0]); }
    }
};

void sendDatagrams(std::uint16_t port,
                   int           count,
                   std::size_t   payload = 18) {
    for(int i = 0; i < count; ++i) {
        std::vector<std::byte> const data(payload, static_cast<std::byte>(i));
        (void)Chip::receive(datagramForUs(port, data));
    }
}

// Twice the small datagrams the port takes, pass after pass: they do not stand in the chip, whose memory would have
// room for the next small one and none for a connection's segment.
void testAFloodLeavesRoomForAFullFrame() {
    clearAll();
    Fixture f;
    pollFor(f.driver, 1500ms);
    Service service{f.driver.openUdp(9)};
    long    lost = 0;
    long    came = 0;
    for(int pass = 0; pass < 400; ++pass) {
        sendDatagrams(9, 8);
        if(pass >= 100) {
            ++(Chip::receive(datagramForUs(7, std::vector<std::byte>(1472))) ? came : lost);
        }
        f.driver.poll();
        service.readAll();
        Spi::turn();
        TestClock::advance(1ms);
    }
    check(came == 300 && lost == 0,
          "beside a flood " + std::to_string(came) + " of " + std::to_string(came + lost)
            + " full frames find room in the chip");
    check(stackCounter(f.driver, "udp_dropped_no_room") != 0,
          "  ... and what the port has no room for is dropped there");
}

// A batch that is not due starts the interval to the next turn anew, but not beside a source the stack holds to its
// part of the staging ring: such a batch in every pass would put the turn that reads all there is off for good.
void testABatchBesideASourceIsNoTurn(bool beside) {
    clearAll();
    Fixture f;
    pollFor(f.driver, 1500ms);
    Service    service{f.driver.openUdp(9)};
    auto       source = f.driver.openUdp(5000);
    auto const due    = f.driver.rxTurnAt_;
    int        moved  = 0;
    int        read   = 0;
    for(int pass = 0; pass < 5; ++pass) {
        sendDatagrams(9, 4);
        if(beside) {
            while(stage(f, markedFrame(60, 9))) {}
            std::array<std::byte, 18> const datagram{};
            check(source.sendTo(Kvasir::Net::UdpEndpoint{f.driver.stack.host.gateway, 9},
                                std::span<std::byte const>{datagram})
                    == Kvasir::Net::SendResult::refused,
                  "the source is refused");
        }
        auto const before = f.driver.rxTurnAt_;
        auto const frames = f.driver.stack.host.stats.framesReceived;
        f.driver.poll();
        Spi::turn();
        TestClock::advance(20us);
        service.readAll();
        read += f.driver.stack.host.stats.framesReceived != frames ? 1 : 0;
        moved += f.driver.rxTurnAt_ != before ? 1 : 0;
    }
    std::string const what = beside ? "beside a source" : "without a source";
    check(read == 5 && TestClock::now() < due,
          what + ": " + std::to_string(read) + " of five passes read, and no turn is due");
    checkEqual(moved, beside ? 0 : 5, "  ... passes that start the interval anew");
}

// The gateway asks for us: the stack learns it (and answers).
void theGatewayAsks(Driver& driver) {
    (void)Chip::receive(arpFromGateway(1, Kvasir::Net::MacAddress{"ff:ff:ff:ff:ff:ff"}));
    pollFor(driver, 5ms);
}

void testFramesOutAndNothingInReinitialiseTheChip() {
    clearAll();
    Fixture f;
    theGatewayAsks(f.driver);
    check(f.driver.stack.arp.lookup(gatewayIp).has_value(),
          "the gateway that asked for us is learned");
    auto       port   = f.driver.openUdp(9);
    auto const resets = Chip::softResets;
    Chip::deaf        = true;
    talkToTheGateway(f.driver, port, 32'500ms, false);
    // The watch's questions, counted by the stack: unreachability detection asks the gateway too, by its own
    // probes and then by resolving it again, from 5 s on (RFC 4861 section 7.3.3).
    checkEqual(stackCounter(f.driver, "link_silence_probes"),
               3,
               "after 30 s of frames out and none in the gateway is asked, 3 times");
    checkEqual(Chip::softResets - resets,
               0,
               "  and the chip is left alone while it may still answer");
    talkToTheGateway(f.driver, port, 1'500ms, false);
    checkEqual(Chip::softResets - resets,
               1,
               "unanswered: the chip re-initialised from its software reset");
    checkEqual(stackCounter(f.driver, "link_silent_restarts"), 1, "  counted by the stack");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "  and back in ready");
    checkEqual(f.driver.health().linkTimeouts, 0, "  no driver fault counted for it");

    // The frame that arrives next ends it: nothing more is restarted while the gateway answers.
    check(Chip::receive(arpFromGateway(2, ourMacAddress)), "the chip that was reset hears again");
    pollFor(f.driver, 5ms);
    check(!f.driver.stack.linkSilenced(), "the next frame in: the link is no longer silenced");
    talkToTheGateway(f.driver, port, 3min, true);
    checkEqual(Chip::softResets - resets,
               1,
               "three answered minutes later, still the one re-initialisation");
}

void testAGatewayThatAnswersIsNeverAReason() {
    clearAll();
    Fixture f;
    theGatewayAsks(f.driver);
    auto       port   = f.driver.openUdp(9);
    auto const resets = Chip::softResets;
    talkToTheGateway(f.driver, port, 3min, true);
    checkEqual(Chip::softResets - resets,
               0,
               "three minutes of frames out, the gateway answering every question: no reset");
    checkEqual(stackCounter(f.driver, "link_silent_restarts"), 0, "  none counted");
    check(stackCounter(f.driver, "link_silence_probes") >= 5,
          "  one question per window, each answered");
}

// ---------------------------------------------------------------------------
// running: link, configuration, bus quality
// ---------------------------------------------------------------------------

void testALinkLostWhileRunningTellsTheStackAndComesBack() {
    clearAll();
    Fixture    f;
    auto const generation = f.driver.stack.linkGeneration();
    auto const resets     = Chip::softResets;
    Chip::linkUp          = false;
    pollFor(f.driver, 2ms);
    check(!f.driver.ready(), "a lost link takes the driver out of ready within a pass");
    check(f.driver.stack.linkGeneration() != generation, "the stack was told (onLinkLost)");
    Chip::linkUp = true;
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and it comes back with the link");
    checkEqual(Chip::softResets - resets, 1, "through bring-up");
    checkEqual(f.driver.health().linkTimeouts, 0, "without a link timeout");
}

// ---------------------------------------------------------------------------
// PHY watch: the internal PHY's registers through EPCR/EPAR/EPDR (DS 5.12 - 5.14)
// ---------------------------------------------------------------------------

// One reading of the watched registers: EPAR = 40h | the register (PHY address 01, DS 5.13), EPCR = 0Ch (EPOS +
// ERPRR, DS 5.12), the value from EPDRL/EPDRH once ERRE reads 0 (DS 5.14). The model holds EPDR at EEh until then,
// so a value read too early shows.
void testTheWatchReadsThePhyRegisters() {
    clearAll();
    Fixture f;
    Chip::phyBusyReads = 5;
    Chip::phy[0x05]    = 0x45e1;
    Chip::phy[0x10]    = 0x0e04;
    checkEqual(Chip::phyReads, 0, "nothing is read from the PHY while the watch is off");
    f.driver.watchPhy(20ms);
    pollFor(f.driver, 5ms);
    checkEqual(static_cast<long>(f.driver.phyWatch.samples), 1, "one sample at once");
    checkEqual(Chip::phyReads, 4, "four PHY registers per sample");
    checkEqual(Chip::phyWrongAddress, 0, "every one at PHY address 01");
    checkEqual(f.driver.phyWatch.values[0], 0x3100, "00h (BMCR)");
    checkEqual(f.driver.phyWatch.values[1], 0x7849, "01h (BMSR)");
    checkEqual(f.driver.phyWatch.values[2], 0x45e1, "05h (ANLPAR)");
    checkEqual(f.driver.phyWatch.values[3], 0x0e04, "10h");
    checkEqual(reg(0x0B) & 0x0C, 0, "EPCR's read command is cleared after the access");
    checkEqual(static_cast<long>(f.driver.phyWatch.linkValidLow), 0, "bit 9 set: no low reading");
    pollFor(f.driver, 100ms);
    check(f.driver.phyWatch.samples >= 5 && f.driver.phyWatch.samples <= 7, "one sample per 20 ms");
    f.driver.watchPhy(0ms);
    auto const reads = Chip::phyReads;
    pollFor(f.driver, 100ms);
    checkEqual(Chip::phyReads, reads, "switched off, nothing more");
    check(f.driver.ready() && f.driver.healthy(), "and the link was never disturbed");
}

void testTheWatchCountsRunsOfBit9Low() {
    clearAll();
    Fixture f;
    f.driver.watchPhy(20ms);
    pollFor(f.driver, 30ms);   // two samples, bit 9 set
    Chip::phy[0x10] = 0x0000;
    pollFor(f.driver, 100ms);   // five low
    Chip::phy[0x10] = 0x0200;
    pollFor(f.driver, 40ms);
    Chip::phy[0x10] = 0x0000;
    pollFor(f.driver, 40ms);   // two low
    auto const& w = f.driver.phyWatch;
    checkEqual(static_cast<long>(w.longestLowRun), 5, "the longest run of low readings");
    checkEqual(static_cast<long>(w.lowRun), 2, "the run now");
    checkEqual(static_cast<long>(w.linkValidLow), 7, "every low reading");
    auto const line = LogCapture::last("ch390: phy 10h bit 9 = ");
    check(line.starts_with("ch390: phy 10h bit 9 = 0 ("), "a change is logged: \"" + line + "\"");
}

void testAPhyThatStaysBusyIsGivenUp() {
    clearAll();
    Fixture f;
    Chip::phyBusyReads = 1000;
    f.driver.watchPhy(20ms);
    pollFor(f.driver, 10ms);
    check(f.driver.phyWatch.accessTimeouts >= 1,
          "an access that never ends is given up and counted");
    checkEqual(static_cast<long>(f.driver.phyWatch.samples), 0, "and is no sample");
    check(f.driver.ready() && f.driver.healthy(), "the driver goes on");
    checkEqual(reg(0x0B) & 0x0C, 0, "EPCR's read command is cleared");
}

// The link-up line names the internal PHY's speed, NSR.SPEED (DS 5.2: 1 = 10 Mbit/s, 0 = 100 Mbit/s), and its duplex,
// NCR.FDX (DS 5.1: 1 = full), as the chip reports them at link-up - the line a half-duplex link is found by (it
// collides whenever both directions are busy). On the board it matched the host's port in all four negotiated modes
// (a board check against the host's port); here the model's bits are the datasheet's.
void testTheLinkLineSaysTheSpeedAndTheDuplex() {
    struct Mode {
        bool             speed10;
        bool             fullDuplex;
        std::string_view line;
    };

    for(auto const& mode :
        {
          Mode{false,  true, "ch390: link up, 100 Mbit full duplex"},
          Mode{false, false, "ch390: link up, 100 Mbit HALF duplex"},
          Mode{ true,  true,  "ch390: link up, 10 Mbit full duplex"},
          Mode{ true, false,  "ch390: link up, 10 Mbit HALF duplex"}
    })
    {
        clearAll();
        Chip::speed10    = mode.speed10;
        Chip::fullDuplex = mode.fullDuplex;
        LogCapture::lines.clear();
        Fixture    f;
        auto const line = LogCapture::last("ch390: link up");
        check(line == mode.line,
              "the link line: \"" + line + "\", want \"" + std::string{mode.line} + "\"");
    }
}

void testAChipThatLostItsConfigurationIsBroughtUpAgain() {
    clearAll();
    Fixture f;
    Chip::
      resetRegisters();   // a brown-out: every register at its default, the PHY off again (DS 5.19)
    pollFor(f.driver, 2ms);
    check(!f.driver.ready(), "the driver notices: the link reads down");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and configures the chip again");
    checkEqual(reg(Chip::rcr), 0x19, "reception is on");
    check(Chip::phyOn(), "the PHY is on");
    checkEqual(reg(0x0A), 0x21, "flow control is on");
}

void testTheChipsBusErrorCounterIsReadCountedAndCleared() {
    clearAll();
    Fixture f;
    Chip::alignErrors = 3;
    pollFor(f.driver, 600ms);
    checkEqual(f.driver.health().spiAlignErrors, 3, "ALNCR is added to the counter (DS 5.34)");
    checkEqual(Chip::alignErrors, 0, "and cleared in the chip");
    check(f.driver.healthy(), "bus quality is not a malfunction");
}

// ---------------------------------------------------------------------------
// the SPI master's failures
// ---------------------------------------------------------------------------

// A receive turn for one frame is five requests: the status, two peeks, the header, the frame. Whichever of them
// fails, the frame reaches the stack exactly once: the chip's read address is put back to the record's start.
void testAFailedRequestAnywhereInAReceiveTurnLosesNoFrame() {
    for(int position = 0; position < 5; ++position) {
        clearAll();
        Fixture    f;
        auto const before = f.received();
        auto const resets = Chip::softResets;
        auto const where  = " (request " + std::to_string(position) + ")";
        Chip::receive(frameForUs(300));
        Spi::faultAfter  = position;
        Spi::overrunNext = 1;
        pollFor(f.driver, 5ms);
        checkEqual(f.driver.health().spiOverruns, 1, "the failed request is counted" + where);
        checkEqual(f.driver.health().spiWedges, 1, "and resynced at once" + where);
        checkEqual(f.received() - before, 1, "the frame reaches the stack exactly once" + where);
        checkEqual(static_cast<long>(Chip::waiting()), 0, "the ring is empty" + where);
        checkEqual(f.driver.health().rxPointerResets, 0, "without a read-address reset" + where);
        check(f.driver.ready() && Chip::softResets == resets, "and without a chip reset" + where);
        check(!Chip::selected, "CS is high after the resync" + where);
    }
}

// A transmit turn for one frame is five requests: the frame, TCR, the two length bytes, the request. Whichever
// fails, the chip sends the frame whole - never a frame put together from two writes.
void testAFailedRequestAnywhereInATransmitTurnSendsTheFrameWhole() {
    for(int position = 0; position < 5; ++position) {
        clearAll();
        Fixture    f;
        auto const where = " (request " + std::to_string(position) + ")";
        auto const frame = markedFrame(600, 40);
        check(stage(f, frame), "staged");
        Spi::faultAfter  = position;
        Spi::overrunNext = 1;
        pollFor(f.driver, 10ms);
        checkEqual(f.driver.health().spiWedges, 1, "resynced" + where);
        check(timesSent(frame, 40) >= 1, "the frame goes out whole" + where);
        checkEqual(Chip::overlappingRequests, 0, "no request over a pending one" + where);
        check(f.driver.ready(), "still ready" + where);
        auto const next = markedFrame(200, 41);
        check(stage(f, next), "staged");
        pollFor(f.driver, 5ms);
        checkEqual(timesSent(next, 41), 1, "and the next frame after it" + where);
        pollHousekeepingTurns(f.driver, 1);
        checkEqual(f.driver.health().txAddressResets,
                   0,
                   "the write address stands where the frames since the resync put it" + where);
    }
}

// Late completions: a request ends `ok`, but later than its wire time - up to just under the master's own timeout
// (2 ms), well inside the driver's soft-resync bound (5 ms). Twenty seeds, each placing three such requests at
// random positions in a workload of three received and three staged frames, each with its own delay. Nothing may
// tell the delay from a slow bus: every frame reaches the stack once and leaves whole once, the driver never hands a
// request over while one is pending nor one with CS high, no transmit request lands on a pending one, and no
// recovery counter moves.
void testLateCompletionsChangeNothing() {
    for(std::uint32_t seed = 1; seed <= 20; ++seed) {
        clearAll();
        Fixture      f;
        std::mt19937 rng{seed};
        auto         pick
          = [&](int below) { return static_cast<int>(rng() % static_cast<std::uint32_t>(below)); };
        auto const                          where  = " (seed " + std::to_string(seed) + ")";
        auto const                          before = f.received();
        auto const                          health = f.driver.health();
        auto const                          resets = Chip::softResets;
        std::vector<std::vector<std::byte>> frames;
        for(std::uint8_t i = 0; i < 3; ++i) {
            frames.push_back(markedFrame(60 + static_cast<std::size_t>(pick(1400)),
                                         static_cast<std::uint8_t>(80 + i)));
            check(stage(f, frames.back()), "staged" + where);
            Chip::receive(frameForUs(60 + static_cast<std::size_t>(pick(1400)),
                                     static_cast<std::byte>(0x60 + i)));
        }
        int  late = 0;
        auto arm  = [&](int within) {
            Spi::lateBy     = std::chrono::microseconds{20 + pick(1880)};
            Spi::faultAfter = pick(within);
            Spi::loseNext   = 1;
        };
        arm(30);
        for(auto const end = TestClock::now() + 30ms; TestClock::now() < end;) {
            f.driver.poll();
            Spi::turn();
            TestClock::advance(50us);
            if(late < 3 && Spi::loseNext == 0 && !Spi::lostPending()) {
                if(++late < 3) { arm(12); }
            }
        }
        checkEqual(late, 3, "three requests ended late" + where);
        Spi::loseNext = 0;
        checkEqual(f.received() - before, 3, "each frame reached the stack once" + where);
        checkEqual(static_cast<long>(Chip::waiting()), 0, "the ring is empty" + where);
        for(std::uint8_t i = 0; i < 3; ++i) {
            checkEqual(timesSent(frames[i], static_cast<std::uint8_t>(80 + i)),
                       1,
                       "staged frame " + std::to_string(i) + " left whole, once" + where);
        }
        checkEqual(Spi::submitsWhilePending,
                   0,
                   "no request handed over while one was pending" + where);
        check(!Spi::selectedOutsideRequest, "every request ran with CS low" + where);
        checkEqual(Chip::overlappingRequests, 0, "no transmit request over a pending one" + where);
        checkEqual(Spi::timeouts + Spi::staleCallbacks, 0, "no completion failed" + where);
        auto const after = f.driver.health();
        for(auto const& field : Driver::Health::fields()) {
            if(field.value == &Driver::Health::chainCuts) { continue; }
            checkEqual(after.*field.value,
                       health.*field.value,
                       std::string{field.name} + " unchanged" + where);
        }
        // A call that waits on a late request for its whole 1 ms cuts the chain, which goes on in the next pass:
        // weather. Under 2 ms late, two calls at most each.
        check(after.chainCuts - health.chainCuts <= 2 * 3,
              "chain_cuts moved by the late requests at most ("
                + std::to_string(after.chainCuts - health.chainCuts) + ")" + where);
        check(f.driver.ready() && Chip::softResets == resets, "still ready, no chip reset" + where);
    }
}

// A read-address reset switches reception off, resets, waits, switches it on: four writes around a pause. Wherever
// a request fails in it, reception ends up switched on.
void testAFailedRequestAnywhereInAReadAddressResetLeavesReceptionOn() {
    // The status, two peeks, the header (a length no frame can have: the reset follows at once), the four address
    // reads of the report, three writes, the pause, the two reads of the write address, the last write: fourteen
    // requests, and two more for good measure.
    for(int position = 0; position < 16; ++position) {
        clearAll();
        Fixture    f;
        auto const before = f.received();
        auto const where  = " (request " + std::to_string(position) + ")";
        Chip::put(std::byte{0x01});
        Chip::put(std::byte{0x00});
        Chip::put(std::byte{0xff});
        Chip::put(std::byte{0xff});
        Spi::faultAfter  = position;
        Spi::overrunNext = 1;
        pollFor(f.driver, 10ms);
        check(Chip::receiving(), "reception is on" + where);
        check(f.driver.ready(), "the driver is ready" + where);
        Chip::receive(frameForUs(60));
        pollFor(f.driver, 5ms);
        checkEqual(f.received() - before, 1, "and the next frame arrives" + where);
    }
}

// The same when the record before it ended exactly at the ring's end: the address the driver puts back is the
// ring's start, not one past its last byte.
void testAFailedRequestBehindARecordThatEndedAtTheRingsEndLosesNoFrame() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    // Thirteen records of 1008 bytes and one of 208 fill the ring's 13312 bytes exactly.
    for(int i = 0; i < 13; ++i) {
        Chip::receive(frameForUs(1000));
        pollFor(f.driver, 3ms);
    }
    Chip::receive(frameForUs(200));
    checkEqual(Chip::receiveWrite, 0x0C00, "the record ends exactly at the ring's end");
    pollFor(f.driver, 3ms);
    checkEqual(f.received() - before, 14, "all of them arrived");
    Chip::receive(frameForUs(300));
    Spi::faultAfter  = 3;   // the header read
    Spi::overrunNext = 1;
    pollFor(f.driver, 5ms);
    checkEqual(f.driver.health().spiWedges, 1, "the failed request is resynced");
    checkEqual(f.received() - before, 15, "and the frame still arrives once");
    checkEqual(f.driver.health().rxPointerResets, 0, "without a read-address reset");
}

void testARefusedRequestIsResynced() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    Chip::receive(frameForUs(60));
    Spi::refuseNext = 1;
    pollFor(f.driver, 5ms);
    checkEqual(Spi::refused, 1, "the master refused one");
    checkEqual(f.driver.health().spiWedges, 1, "which takes the failure path: one resync");
    check(f.driver.ready(), "still ready");
    checkEqual(f.received() - before, 1, "the frame reaches the stack once");
}

void testALostCompletionWhileRunningIsResynced() {
    clearAll();
    Fixture    f;
    auto const resets       = Chip::softResets;
    auto const masterResets = Spi::resets;
    auto const before       = f.received();
    Chip::receive(frameForUs(60));
    Spi::loseNext = 1;
    for(int i = 0; i < 100 && f.driver.health().spiWedges == 0; ++i) {
        f.driver.poll();
        Spi::turn();
        TestClock::advance(100us);
    }
    checkEqual(Spi::timeouts, 1, "the master's own timeout fails the lost request");
    checkEqual(f.driver.health().spiWedges, 1, "the driver resyncs once");
    check(!Chip::selected, "and the resync itself puts CS high");
    checkEqual(Spi::resets - masterResets, 1, "resetting the bus");
    check(f.driver.ready() && Chip::softResets == resets, "still ready: no chip reset");
    checkEqual(f.driver.health().cmdQStalls, 0, "the watchdog stayed quiet");
    pollFor(f.driver, 5ms);
    checkEqual(f.received() - before, 1, "the frame reaches the stack once");
}

void testAResetOfTheBusWithARequestInFlightIgnoresItsCallback() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    // A request that never completes and a master whose turn() does not run: the driver's own soft timeout resyncs,
    // and the bus reset fires the lost request's `failed` callback synchronously - under the old generation, so it
    // arms no second recovery.
    Chip::receive(frameForUs(60));
    Spi::loseNext = 1;
    for(int i = 0; i < 100 && f.driver.health().spiWedges == 0; ++i) {
        f.driver.poll();
        TestClock::advance(100us);
    }
    checkEqual(f.driver.health().spiWedges, 1, "the soft timeout resynced");
    checkEqual(Spi::staleCallbacks, 1, "the reset failed the lost request");
    pollFor(f.driver, 5ms);
    checkEqual(f.driver.health().spiOverruns, 0, "its callback was ignored: not counted");
    checkEqual(f.driver.health().spiWedges, 1, "and no second resync");
    check(f.driver.ready(), "still ready");
    checkEqual(f.received() - before, 1, "the frame reaches the stack once");
}

// The same lost request, on a master whose abort completes later: the reset leaves its `failed` callback pending and
// the next turn() fires it, after resetBus() has cleared the failure flag. Only the bus generation makes it stale -
// without it the late callback flags a failure and the driver resyncs a second time for nothing.
void testACallbackThatArrivesAfterTheBusResetIsIgnored() {
    clearAll();
    Fixture    f;
    auto const before           = f.received();
    Spi::lateCallbackAfterReset = true;
    Chip::receive(frameForUs(60));
    Spi::loseNext = 1;
    for(int i = 0; i < 100 && f.driver.health().spiWedges == 0; ++i) {
        f.driver.poll();
        TestClock::advance(100us);
    }
    checkEqual(f.driver.health().spiWedges, 1, "the soft timeout resynced");
    checkEqual(Spi::staleCallbacks, 0, "the lost request's callback has not come yet");
    pollFor(f.driver, 5ms);   // turn() fires it
    checkEqual(Spi::staleCallbacks, 1, "it came after the reset");
    checkEqual(f.driver.health().spiOverruns,
               0,
               "the old generation's failure ignored: not counted");
    checkEqual(f.driver.health().spiWedges, 1, "and no second resync");
    check(f.driver.ready(), "still ready");
    checkEqual(f.received() - before, 1, "the frame reaches the stack once");
}

void testAFailedRequestDuringBringUpStartsItOverAtOnce() {
    clearAll();
    Spi::loseNext = 1;   // the very first request: NCR.RST
    Fixture    f{false};
    auto const took = untilReady(f.driver, 2s);
    check(f.driver.ready(), "bring-up recovers by itself");
    checkEqual(f.driver.health().cmdQStalls, 0, "without the command-queue watchdog");
    checkEqual(f.driver.health().spiOverruns, 1, "the failed request counted");
    checkEqual(f.driver.health().spiWedges, 0, "the resync is for the running state only");
    check(took < 100ms, "at once, not after the watchdog's 250 ms");
}

// ---------------------------------------------------------------------------
// injected faults: each runs its own recovery and moves its own counter first
// ---------------------------------------------------------------------------

void testTheInjectedSpiWedgeRunsTheSoftResync() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    auto const resets = Chip::softResets;
    // The application away for a second first: the resync counts the wedged request's time in flight, not the time
    // since the request before the gap.
    TestClock::advance(1s);
    f.driver.faults().arm(Kvasir::Net::FaultKind::spiWedge, 1);
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 4ms);
    check(f.driver.commandInProgress, "the wedged request is in flight");
    checkEqual(f.driver.health().spiWedges, 0, "no resync before 5 ms in flight");
    pollFor(f.driver, 6ms);
    f.driver.faults().disarm();
    checkEqual(f.driver.health().spiWedges, 1, "one resync per injection");
    check(f.driver.ready() && Chip::softResets == resets, "still ready, no chip reset");
    checkEqual(f.received() - before, 1, "and the frame arrives");
}

void testTheInjectedCommandQueueStallReinitialisesTheChip() {
    clearAll();
    Fixture    f;
    auto const resets = Chip::softResets;
    // A count of one is one stall, held until the watchdog answers it - not one poll pass. Nothing disarms it
    // here: the watchdog uses the count up, and a count that were passes would be gone long before 250 ms.
    // The stalled request is the next one the queue hands to the bus: in flight from there on, its completion never
    // comes, and no resync clears it (the soft one stands aside) - the watchdog counts that in-flight time.
    // The application away for a second first: the in-flight clock starts with the stalled request, not with the
    // last request before the gap.
    TestClock::advance(1s);
    f.driver.faults().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    pollFor(f.driver, 1ms);
    check(f.driver.commandInProgress, "the stalled request is in flight");
    pollFor(f.driver, 248ms);
    checkEqual(f.driver.health().cmdQStalls, 0, "not before 250 ms in flight");
    checkEqual(f.driver.health().spiWedges, 0, "and not taken for a wedge the resync clears");
    pollFor(f.driver, 51ms);
    checkEqual(f.driver.health().cmdQStalls, 1, "the command-queue watchdog fired once");
    checkEqual(f.driver.health().chainStalls, 0, "before the chain watchdog");
    checkEqual(f.driver.faults().fired, 1, "which used the one count up");
    check(!f.driver.faults().armed(Kvasir::Net::FaultKind::cmdQStall),
          "so the stall is over by itself");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and the driver is back");
    checkEqual(Chip::softResets - resets, 1, "through one software reset");
    checkEqual(f.driver.health().cmdQStalls, 1, "and no second stall followed");
}

void testTwoInjectedCommandQueueStallsAreTwoWatchdogTurns() {
    clearAll();
    Fixture f;
    f.driver.faults().arm(Kvasir::Net::FaultKind::cmdQStall, 2);
    pollFor(f.driver, 300ms);
    checkEqual(f.driver.health().cmdQStalls, 1, "the first stall");
    check(f.driver.faults().armed(Kvasir::Net::FaultKind::cmdQStall), "one count is left");
    pollFor(f.driver, 300ms);
    checkEqual(f.driver.health().cmdQStalls,
               2,
               "the second stall, in the bring-up the first one started");
    check(!f.driver.faults().armed(Kvasir::Net::FaultKind::cmdQStall), "and the count is used up");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and the driver is back");
}

// The stack's own first frames out of the way. When they are hangs on a random number (RFC 4862 section 5.4.2: the
// question for the link-local address waits up to 1 s), so this waits for the last of them: the first router
// solicitation, or the second announcement of the address, announceInterval (2 s) behind the link. The second
// solicitation comes slaacRsRetry (4 s) behind the first.
void pollPastTheStacksFirstFrames(Fixture& f) {
    auto const  announced = TestClock::now() + decltype(f.driver.stack.arp)::announceInterval;
    auto const& slaac     = f.driver.stack.slaac;
    for(int i = 0; i < 100 && (slaac.rsCount == 0 || TestClock::now() < announced); ++i) {
        pollFor(f.driver, 100ms);
    }
    checkEqual(slaac.rsCount, 1, "the stack's own first frames are out");
    pollFor(f.driver, 100ms);
}

// ---------------------------------------------------------------------------
// the command-queue watchdog counts only time a request was in flight
// ---------------------------------------------------------------------------
// The application's loop may stay away from poll() as long as it likes: a queue that holds work while nothing is on
// the bus waits for the driver, it has not stalled. Measured from the last command that retired, 6 s between two
// polls counted a stall and re-initialised a healthy chip.

// The transmit chain waits for the previous frame's request to clear by queueing the next TCR read behind a Yield.
void testAPollGapWhileATransmitRequestIsAwaitedIsNoStall() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    // The second frame finds the first one's request still pending, once.
    Chip::transmitBusyReads = 1;
    auto const first        = markedFrame(200, 70);
    auto const second       = markedFrame(300, 71);
    check(stage(f, first) && stage(f, second), "two frames staged");
    bool waiting = false;
    for(int i = 0; i < 50 && !waiting; ++i) {
        f.driver.poll();
        TestClock::advance(200us);
        waiting = f.driver.txBusy && !f.driver.commandQ.empty() && !f.driver.commandInProgress;
    }
    check(waiting, "a pass ends with the next TCR read queued and nothing on the bus");
    auto const resets = Chip::softResets;
    TestClock::advance(6s);
    pollFor(f.driver, 5ms);
    checkEqual(f.driver.health().cmdQStalls,
               0,
               "6 s between two polls with work queued is no stall");
    checkEqual(f.driver.health().chainStalls, 0, "  ... nor a stalled chain");
    checkEqual(f.driver.health().txTimeouts, 0, "  ... nor a transmitter that stopped");
    check(f.driver.ready() && Chip::softResets == resets, "  ... still ready, no chip reset");
    checkEqual(timesSent(first, 70), 1, "  ... the first frame went out once");
    checkEqual(timesSent(second, 71), 1, "  ... and the second once, after the gap");
}

// A request in flight when a pass ends, whose completion came while the application was away (the DMA interrupt):
// it was in flight for microseconds, not for the gap.
void testARequestThatCompletesWhileTheApplicationIsAwayIsNoStall() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    Chip::receive(frameForUs(60));
    Spi::loseNext = 1;
    f.driver.poll();
    check(Spi::lostPending() && f.driver.commandInProgress, "a pass ends with a request in flight");
    auto const resets = Chip::softResets;
    TestClock::advance(6s);
    Spi::completeLost();
    pollFor(f.driver, 5ms);
    checkEqual(f.driver.health().cmdQStalls, 0, "a completion that came in the gap is no stall");
    checkEqual(f.driver.health().spiWedges, 0, "  ... nor a wedge to resync");
    check(f.driver.ready() && Chip::softResets == resets, "  ... still ready, no chip reset");
    checkEqual(f.received() - before, 1, "  ... and the frame arrives once");
}

// A request whose completion never comes during bring-up - no soft resync there, and a master whose turn() does not
// run - is the stall the watchdog is for: counted once, 250 ms of in-flight time after the request went out, and
// bring-up starts over by itself.
void testALostCompletionDuringBringUpIsOneStall() {
    clearAll();
    TestClock::advance(1s);   // a clock well past its start: "since the start" is no in-flight time
    Spi::loseNext = 1;        // the very first request: NCR.RST
    Fixture f{false};
    auto    stalledAt = TestClock::now();
    for(int i = 0; i < 2000 && f.driver.health().cmdQStalls == 0; ++i) {
        TestClock::advance(200us);
        stalledAt = TestClock::now();
        f.driver.poll();
    }
    check(Spi::lostAt() != TestClock::time_point{}, "the first request was lost");
    checkEqual(f.driver.health().cmdQStalls,
               1,
               "the lost completion is a command-queue stall, once");
    check(stalledAt - Spi::lostAt() > 249ms && stalledAt - Spi::lostAt() < 252ms,
          "  ... 250 ms of in-flight time after the request went out");
    checkEqual(Spi::staleCallbacks, 1, "  ... the bus reset failed the lost request");
    (void)untilReady(f.driver, 2s);
    check(f.driver.ready(), "  ... bring-up starts over and comes up by itself");
    pollFor(f.driver, 300ms);
    checkEqual(f.driver.health().cmdQStalls, 1, "  ... with no second stall behind it");
    checkEqual(f.driver.health().spiOverruns, 0, "  ... and the stale failure ignored");
}

// A stall in the transmit wait, the application polling every 80 ms: the stalled request went out a pass after the
// chain's last step, so the chain's 300 ms bound would come first; the stall is the queue's.
void testAStallInTheTransmitWaitPolledEvery80msIsTheQueues() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    // Every look at the transmit request finds it pending: the wait loops through a Yield each pass.
    Chip::transmitBusyReads = 1000;
    auto const first        = markedFrame(200, 72);
    auto const second       = markedFrame(300, 73);
    check(stage(f, first) && stage(f, second), "two frames staged");
    bool waiting = false;
    for(int i = 0; i < 50 && !waiting; ++i) {
        f.driver.poll();
        Spi::turn();
        TestClock::advance(200us);
        waiting = f.driver.txBusy && !f.driver.commandQ.empty();
    }
    check(waiting, "the transmit chain waits for the first frame's request");
    f.driver.faults().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    for(int i = 0; i < 6 && f.driver.health().cmdQStalls + f.driver.health().chainStalls == 0; ++i)
    {
        TestClock::advance(80ms);
        f.driver.poll();
        Spi::turn();
    }
    checkEqual(f.driver.health().cmdQStalls, 1, "the stall is the command queue's");
    checkEqual(f.driver.health().chainStalls, 0, "  ... not the chain's it holds");
    checkEqual(f.driver.health().txTimeouts, 0, "  ... nor the transmit deadline's");
    Chip::transmitBusyReads = 0;
    (void)untilReady(f.driver, 2s);
    check(f.driver.ready(), "  ... and the driver is back");
}

// Polls bring-up until its first request is lost (Spi::loseNext set before), the master's turn() never run.
bool untilARequestIsLost(Fixture& f) {
    for(int i = 0; i < 1000 && !Spi::lostPending(); ++i) {
        f.driver.poll();
        TestClock::advance(200us);
    }
    return Spi::lostPending();
}

// A request lost before the application went away is in flight all through the gap: the first pass back counts it,
// in bring-up as the queue's stall, and bring-up starts over by itself.
void testALostCompletionAcrossAPollGapInBringUpIsAStallAtTheFirstPassBack() {
    clearAll();
    Spi::loseNext = 1;
    Fixture f{false};
    check(untilARequestIsLost(f), "bring-up's first request is lost");
    TestClock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().cmdQStalls, 1, "the first pass back counts the stall");
    checkEqual(Spi::staleCallbacks, 1, "  ... the bus reset failed the lost request");
    (void)untilReady(f.driver, 2s);
    check(f.driver.ready(), "  ... bring-up comes up by itself");
    checkEqual(f.driver.health().cmdQStalls, 1, "  ... with no second stall behind it");
}

// Running, the same request is the soft resync's at the first pass back: no queue stall, no chip reset.
void testALostCompletionAcrossAPollGapWhileRunningIsResyncedAtTheFirstPassBack() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    Chip::receive(frameForUs(60));
    Spi::loseNext = 1;
    f.driver.poll();
    check(Spi::lostPending() && f.driver.commandInProgress, "a pass ends with a request lost");
    auto const resets = Chip::softResets;
    TestClock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().spiWedges, 1, "the first pass back resyncs");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... before the queue watchdog");
    pollFor(f.driver, 5ms);
    check(f.driver.ready() && Chip::softResets == resets, "  ... still ready, no chip reset");
    checkEqual(f.received() - before, 1, "  ... and the frame is read again and arrives once");
}

// The deadline is past 250 ms of in-flight time, not at it: a pass that finds the request in flight exactly that long
// counts nothing, the next one does.
void testAPassAtExactlyTheQueueDeadlineCountsNoStall() {
    clearAll();
    Spi::loseNext = 1;
    Fixture f{false};
    check(untilARequestIsLost(f), "bring-up's first request is lost");
    // The driver stamped the request with the now() just before submit(); poll()'s own now() adds 50 ns.
    TestClock::current = Spi::submittedAt() + 250ms - 50ns;
    f.driver.poll();
    checkEqual(f.driver.health().cmdQStalls, 0, "exactly 250 ms in flight is no stall yet");
    TestClock::advance(1us);
    f.driver.poll();
    checkEqual(f.driver.health().cmdQStalls, 1, "  ... a moment later it is one");
}

// A bus whose completions never come at all, for seconds, and a master that never times one out: every request
// bring-up sends is lost. The watchdog answers each of them, again and again - one stall per lost request, never two,
// never none - and once the bus is back, so is the driver.
void testABusThatNeverCompletesIsOneStallPerRequestUntilItIsBack() {
    clearAll();
    Spi::loseNext = 1000000;
    Fixture f{false};
    for(int i = 0; i < 600; ++i) {
        f.driver.poll();
        TestClock::advance(5ms);
    }
    auto const lost   = 1000000 - Spi::loseNext;
    auto const stalls = static_cast<int>(f.driver.health().cmdQStalls);
    std::printf("  (dead bus: %d requests lost, %d stalls)\n", lost, stalls);
    check(stalls >= 8, "a dead bus for 3 s is a stall every ~260 ms");
    check(lost - stalls == 0 || (lost - stalls == 1 && Spi::lostPending()),
          "  ... one per lost request: each one counted, once");
    Spi::loseNext = 0;
    (void)untilReady(f.driver, 2s);
    check(f.driver.ready(), "  ... and the driver is back by itself once the bus is");
}

// The injected stall in flight when the application goes away: in flight the whole gap, so the first pass back
// counts it as the queue's - the soft resync stands aside - once, the count used up.
void testAnInjectedStallAcrossAPollGapIsTheQueuesAtTheFirstPassBack() {
    clearAll();
    Fixture f;
    f.driver.faults().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 1ms);
    check(f.driver.commandInProgress, "the stalled request is in flight");
    TestClock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().cmdQStalls, 1, "the first pass back counts the stall");
    checkEqual(f.driver.health().spiWedges, 0, "  ... not taken for a wedge the resync clears");
    checkEqual(f.driver.faults().fired, 1, "  ... which used the one count up");
    (void)untilReady(f.driver, 2s);
    check(f.driver.ready(), "  ... and the driver is back by itself");
}

void testTheInjectedReceiveStallIsCaughtByTheChainWatchdog() {
    clearAll();
    Fixture f;
    f.driver.faults().arm(Kvasir::Net::FaultKind::rxStall, 1);
    pollFor(f.driver, 400ms);
    f.driver.faults().disarm();
    checkEqual(f.driver.health().chainStalls, 1, "the open receive turn is noticed");
    checkEqual(f.driver.health().cmdQStalls, 0, "by the chain watchdog, not the queue's");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and the driver is back");
}

void testTheInjectedCorruptLengthResetsTheReadAddress() {
    clearAll();
    Fixture    f;
    auto const before = f.received();
    f.driver.faults().arm(Kvasir::Net::FaultKind::rxCorruptLen, 1);
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 5ms);
    f.driver.faults().disarm();
    checkEqual(f.driver.health().rxPointerResets, 1, "counted as a read-address reset");
    check(f.driver.ready(), "without a chip reset");
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.received() - before, 1, "the next frame arrives");
}

void testTheInjectedLostTransmitCompletionTimesOut() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    // A count of one is one frame whose completion never shows - not one look at the request bit. Nothing
    // disarms it here: the deadline uses the count up.
    f.driver.faults().arm(Kvasir::Net::FaultKind::sendOkLost, 1);
    check(stage(f, markedFrame(100, 50)), "staged");
    pollFor(f.driver, 600ms);
    checkEqual(f.driver.health().txTimeouts, 1, "the transmit deadline fired");
    checkEqual(f.driver.health().chainStalls, 0, "before the chain watchdog");
    checkEqual(f.driver.health().cmdQStalls, 0, "and the queue's");
    checkEqual(f.driver.faults().fired, 1, "which used the one count up");
    check(!f.driver.faults().armed(Kvasir::Net::FaultKind::sendOkLost),
          "so the fault is over by itself");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and the driver is back");
    auto const sentBefore = Chip::sent.size();
    check(stage(f, markedFrame(100, 51)), "the next frame is staged");
    pollFor(f.driver, 20ms);
    checkEqual(static_cast<long>(Chip::sent.size() - sentBefore), 1, "and sent");
    checkEqual(f.driver.health().txTimeouts, 1, "without a second timeout");
}

void testAnArmedLostCompletionWaitsForAFrame() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    f.driver.faults().arm(Kvasir::Net::FaultKind::sendOkLost, 1);
    pollFor(f.driver, 700ms);
    checkEqual(f.driver.health().txTimeouts, 0, "nothing to lose while nothing is sent");
    check(f.driver.faults().armed(Kvasir::Net::FaultKind::sendOkLost),
          "and the count is still there");
    check(f.driver.ready(), "the idle driver is untouched");
    f.driver.faults().disarm();
}

void testInjectedDropsAreCountedApart() {
    clearAll();
    Fixture    f;
    auto const frame = markedFrame(100, 60);
    f.driver.faults().arm(Kvasir::Net::FaultKind::txDrop, 1);
    check(stage(f, frame), "the dropped frame reports success");
    pollFor(f.driver, 2ms);
    checkEqual(timesSent(frame, 60), 0, "and never reaches the chip");
    checkEqual(f.driver.health().injectedDrops, 1, "counted as injected");
    checkEqual(f.driver.health().stageDrops, 0, "not as a staging drop");
    auto const before = f.received();
    f.driver.faults().arm(Kvasir::Net::FaultKind::rxDrop, 1);
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    f.driver.faults().disarm();
    checkEqual(f.received() - before, 0, "a dropped received frame does not reach the stack");
    checkEqual(static_cast<long>(Chip::waiting()), 0, "but is read out of the ring");
}

void testAFullStagingRingIsBackpressure() {
    clearAll();
    Fixture f;
    int     taken = 0;
    for(std::uint8_t tag = 70; tag < 80; ++tag) {
        taken += stage(f, markedFrame(100, tag)) ? 1 : 0;
    }
    checkEqual(taken, 4, "the staging ring takes its four frames");
    check(f.driver.health().stageDrops >= 1, "and the refusals are counted");
    check(f.driver.healthy(), "which is not a malfunction");
    pollFor(f.driver, 10ms);
    checkEqual(timesSent(markedFrame(100, 70), 70), 1, "the staged ones go out");
}

// ---------------------------------------------------------------------------
// a master that finds a request's end only by looking
// ---------------------------------------------------------------------------
// The SAM's queued master (Sercom_SPIQueued) has no completion interrupt: a request's end is found by its turn() - or
// by the driver's own look, pollCompletion(), which poll() takes before any bound judges - not when it comes. A
// request still on the wire when a pass returns reads as in flight across the loop gap behind it, until somebody
// looks. Spi::foundByLook is that master; the time in flight it may be judged on is the time somebody could have seen
// it end. The queue does not look while it waits out its 1 ms budget, so a pass there moves a part or two (the look,
// the turn() after it): a frame takes some tens of milliseconds.

// Polls (the application's turn() after each pass) until a pass ends with a request over on the wire whose end no
// look has found, `parts` of it left: a register read is two (command, then data), a register write one.
bool untilAPassEndsOnTheWire(Fixture& f,
                             int      parts) {
    for(int i = 0; i < 200; ++i) {
        f.driver.poll();
        if(Spi::onWire() && Spi::partsLeft() == parts && f.driver.commandInProgress) {
            return true;
        }
        Spi::turn();
        TestClock::advance(200us);
    }
    return false;
}

// The application's turn() right after a pass finds the command part's end; the data part ends while the application
// is away. The driver's look finds that end before anything judges, so 6 s of gap are no time in flight.
void testOnALookingMasterARequestThatEndedInAGapIsNoStall() {
    clearAll();
    Spi::foundByLook = true;
    Fixture f;
    check(f.driver.ready(), "bring-up comes up on a master that finds ends by looking");
    auto const before = f.received();
    auto const resets = Chip::softResets;
    check(Chip::receive(frameForUs(60)), "the chip takes a frame");
    check(untilAPassEndsOnTheWire(f, 2),
          "a pass ends with a register read on the wire, neither part found");
    Spi::turn();
    check(Spi::onWire() && Spi::partsLeft() == 1,
          "  ... the application's turn() found the command's end");
    TestClock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().spiWedges,
               0,
               "the first pass back finds the end: no wedge to resync");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... nor a queue stall");
    pollFor(f.driver, 50ms);
    check(f.driver.ready() && Chip::softResets == resets, "  ... still ready, no chip reset");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and no resync after it");
    checkEqual(f.received() - before, 1, "  ... the frame arrives once");
}

// The command part ended in the gap: the look that finds it puts the data part on the bus, which is in flight from
// that look on - not since the request went out, before the gap.
void testOnALookingMasterADataPartStartedByTheLookIsInFlightFromThere() {
    clearAll();
    Spi::foundByLook = true;
    Fixture    f;
    auto const before = f.received();
    auto const resets = Chip::softResets;
    check(Chip::receive(frameForUs(60)), "the chip takes a frame");
    check(untilAPassEndsOnTheWire(f, 2),
          "a pass ends with a register read on the wire, neither part found");
    TestClock::advance(6s);
    f.driver.poll();
    check(Spi::onWire() && Spi::partsLeft() == 1 && f.driver.commandInProgress,
          "the first pass back found the command's end, the data part is on the bus");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and is not resynced as 6 s in flight");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... nor counted as a queue stall");
    pollFor(f.driver, 50ms);
    check(f.driver.ready() && Chip::softResets == resets, "  ... still ready, no chip reset");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and no resync after it");
    checkEqual(f.received() - before, 1, "  ... the frame arrives once");
}

// The gap ends with the application's turn(), not with a pass: its look finds the command part's end and puts the data
// part on the bus, and the pass right behind it comes before that part is over. The data part is in flight from that
// turn() - nobody could have seen the command end before it - not since the request went out, before the gap: the
// driver's own look finds nothing, the look it did not see moved the request on all the same.
void testOnALookingMasterADataPartTheApplicationsTurnStartedIsInFlightFromThere() {
    clearAll();
    Spi::foundByLook = true;
    Fixture    f;
    auto const before = f.received();
    auto const resets = Chip::softResets;
    check(Chip::receive(frameForUs(60)), "the chip takes a frame");
    check(untilAPassEndsOnTheWire(f, 2),
          "a pass ends with a register read on the wire, neither part found");
    TestClock::advance(6s);
    Spi::turn();
    check(Spi::onWire() && Spi::partsLeft() == 1,
          "the application's turn() after the gap found the command's end, the data part is on the "
          "bus");
    f.driver.poll();
    check(Spi::onWire() && Spi::partsLeft() == 1 && f.driver.commandInProgress,
          "  ... still on the wire through the pass right behind it");
    checkEqual(f.driver.health().spiWedges, 0, "  ... which does not resync it as 6 s in flight");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... nor count a queue stall");
    pollFor(f.driver, 50ms);
    check(f.driver.ready() && Chip::softResets == resets, "  ... still ready, no chip reset");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and no resync after it");
    checkEqual(f.received() - before, 1, "  ... the frame arrives once");
}

// The genuine stall on that path: a data part the application's turn() put on the bus never ends, polled steadily
// with a turn() after each pass. It is resynced once its 5 ms in flight are over, counted from the first pass that
// could see it on the wire: more than 5 ms after the turn() that started it, and within a pass or two of them.
void testOnALookingMasterADataPartTheTurnStartedThatNeverEndsIsResyncedAtTheSameDeadline() {
    clearAll();
    Spi::foundByLook = true;
    Fixture f;
    check(f.driver.ready(), "bring-up comes up on a master that finds ends by looking");
    Spi::loseDataPartNext = 1;
    check(Chip::receive(frameForUs(60)), "the chip takes a frame");
    auto resyncedAt = TestClock::now();
    for(int i = 0; i < 200 && f.driver.health().spiWedges == 0; ++i) {
        f.driver.poll();
        resyncedAt = TestClock::current;
        Spi::turn();
        TestClock::advance(200us);
    }
    check(Spi::loseDataPartNext == 0 && Spi::dataPartAt() != TestClock::time_point{},
          "a turn() put a data part on the wire that never ends");
    checkEqual(f.driver.health().spiWedges, 1, "the data part that never ends is resynced, once");
    auto const inFlight = resyncedAt - Spi::dataPartAt();
    std::printf("  (resynced %lld us after the turn() that put the data part on the wire)\n",
                static_cast<long long>(
                  std::chrono::duration_cast<std::chrono::microseconds>(inFlight).count()));
    check(inFlight > 5ms && inFlight < 8ms, "  ... past 5 ms in flight, within two passes of them");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... before the queue watchdog");
    pollFor(f.driver, 50ms);
    check(f.driver.ready(), "  ... still ready");
}

// A transmit wait judged on a TCR read from before a loop gap. The pass ends with that read on the wire and the
// application's turn() behind it; the read is over, its answer (TXREQ still set: the previous frame going out) is from
// before the gap, and the first pass back finds it. Judged on now, 6 s past the wait's start, a request the chip
// cleared in the gap read as a stopped transmitter and re-initialised it; judged on when the read went to the bus, the
// next read finds TXREQ clear.
void testOnALookingMasterATransmitRequestReadBeforeAGapIsNoTimeout() {
    clearAll();
    Spi::foundByLook = true;
    Fixture f;
    check(f.driver.ready(), "bring-up comes up on a master that finds ends by looking");
    Chip::transmitBusyReads = 1;
    auto const resets       = Chip::softResets;
    auto const first        = markedFrame(200, 44);
    auto const second       = markedFrame(300, 45);
    check(stage(f, first) && stage(f, second), "two frames staged");
    bool readOnTheWire = false;
    for(int i = 0; i < 400 && !readOnTheWire; ++i) {
        f.driver.poll();
        readOnTheWire = (f.driver.txControl_ & std::byte{0x01}) != std::byte{0} && Spi::onWire()
                     && Spi::partsLeft() == 2;
        if(!readOnTheWire) {
            Spi::turn();
            TestClock::advance(200us);
        }
    }
    check(readOnTheWire, "a pass ends with a TCR read on the wire, its answer TXREQ still set");
    Spi::turn();
    TestClock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().txTimeouts,
               0,
               "the first pass back judges no stopped transmitter on the read from before the gap");
    pollFor(f.driver, 50ms);
    checkEqual(f.driver.health().txTimeouts, 0, "  ... nor a pass after it, on a read made since");
    checkEqual(timesSent(first, 44), 1, "  ... the first frame goes out once");
    checkEqual(timesSent(second, 45), 1, "  ... and the second");
    check(f.driver.ready() && Chip::softResets == resets, "  ... the chip not re-initialised");
}

// The same for the wait in front of the address reset after a resync (txRecoverCheck): the dropped chain left the
// transmit write address inside a frame, and the chip's previous request is waited out before the reset. A TCR read
// from before a loop gap that still found the request set is no stopped transmitter either.
void testOnALookingMasterATransmitRecoveryReadBeforeAGapIsNoTimeout() {
    clearAll();
    Spi::foundByLook = true;
    Fixture f;
    check(f.driver.ready(), "bring-up comes up on a master that finds ends by looking");
    Chip::transmitBusyReads = 1;
    auto const resets       = Chip::softResets;
    auto const first        = markedFrame(200, 46);
    auto const second       = markedFrame(300, 47);
    check(stage(f, first) && stage(f, second), "two frames staged");
    // The first frame's turn is five requests (the frame, TCR, the two length bytes, the request); the second's
    // first, its frame, fails, and the resync drops the chain with the write address inside it.
    Spi::faultAfter    = 5;
    Spi::overrunNext   = 1;
    bool readOnTheWire = false;
    for(int i = 0; i < 400 && !readOnTheWire; ++i) {
        f.driver.poll();
        readOnTheWire = f.driver.txPointerDirty_
                     && (f.driver.txControl_ & std::byte{0x01}) != std::byte{0} && Spi::onWire()
                     && Spi::partsLeft() == 2;
        if(!readOnTheWire) {
            Spi::turn();
            TestClock::advance(200us);
        }
    }
    check(readOnTheWire,
          "after the resync a pass ends with the recovery's TCR read on the wire, its answer TXREQ "
          "still set");
    checkEqual(f.driver.health().spiWedges, 1, "  ... after one resync");
    Spi::turn();
    TestClock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().txTimeouts,
               0,
               "the first pass back judges no stopped transmitter on the read from before the gap");
    pollFor(f.driver, 50ms);
    checkEqual(f.driver.health().txTimeouts, 0, "  ... nor a pass after it, on a read made since");
    checkEqual(timesSent(first, 46), 1, "  ... the first frame went out once");
    checkEqual(timesSent(second, 47), 1, "  ... and the second, written again, whole");
    check(f.driver.ready() && Chip::softResets == resets, "  ... the chip not re-initialised");
}

// The application never runs the master's turn(): the driver's own look carries the bus - bring-up comes up - and a
// request that never ends (nor times out: that is the master's turn()) is resynced after the soft timeout's 5 ms in
// flight, counted from when it went out, as on a master whose interrupt finds the end.
void testOnALookingMasterARequestThatNeverEndsIsResyncedAtTheSameDeadline() {
    clearAll();
    Spi::foundByLook = true;
    Fixture f{false};
    for(int i = 0; i < 5000 && !f.driver.ready(); ++i) {
        f.driver.poll();
        TestClock::advance(200us);
    }
    check(f.driver.ready(), "bring-up comes up with no turn(), on the driver's own look");
    Spi::loseNext = 1;
    check(Chip::receive(frameForUs(60)), "the chip takes a frame");
    auto stalledAt = TestClock::now();
    for(int i = 0; i < 200 && f.driver.health().spiWedges == 0; ++i) {
        TestClock::advance(200us);
        stalledAt = TestClock::now();
        f.driver.poll();
    }
    check(Spi::lostAt() != TestClock::time_point{}, "a request was lost");
    checkEqual(f.driver.health().spiWedges, 1, "the request that never ends is resynced, once");
    auto const inFlight = stalledAt - Spi::submittedAt();
    std::printf("  (resynced %lld us after the lost request went out)\n",
                static_cast<long long>(
                  std::chrono::duration_cast<std::chrono::microseconds>(inFlight).count()));
    check(inFlight > 5ms && inFlight < 7ms,
          "  ... past 5 ms in flight, at the first pass after them");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... before the queue watchdog");
    for(int i = 0; i < 100; ++i) {
        f.driver.poll();
        TestClock::advance(200us);
    }
    check(f.driver.ready(), "  ... still ready");
}

// The application's multicast calls reach the stack: a join, its leave, a second leave refused.
void testJoinAndLeaveReachTheStack() {
    Fixture                   f{false};
    Kvasir::Net::IpAddr const group{Kvasir::Net::Ipv4Address{"239.0.0.9"}};
    check(f.driver.joinMulticast(group), "joinMulticast reaches the stack");
    check(f.driver.leaveMulticast(group), "leaveMulticast leaves the group it joined");
    check(!f.driver.leaveMulticast(group), "and a second leave is refused");
}

}   // namespace

int main() {
    // Provoked on purpose: the faults this test drives the chip model and its link through, each said by the
    // driver as it meets it.
    UcLogShim::allow(
      "ch390: no chip answers (id {:#06x} {:#06x}, wants {:#06x} {:#06x}) - retrying, at");
    UcLogShim::allow("ch390: no link after {} (NSR {:#04x}) - reset");
    UcLogShim::allow("ch390: SPI request failed during bring-up - starting over");
    UcLogShim::allow(
      "ch390: receive ring unparseable: {} (ready {:#04x}, header {::#04x}, read address");
    UcLogShim::allow(
      "ch390: the receive addresses do not reset (write address {:#06x}, {} tries) - re-init");
    UcLogShim::allow("ch390: SPI request failed - resync");
    UcLogShim::allow("ch390: FAULT rx_corrupt_len");
    UcLogShim::allow("ch390: transmit write address {:#06x}, the frames written put it at {:#06x}");
    UcLogShim::allow("ch390: transmit request pending for {} - re-initialising");
    UcLogShim::allow("net: frames out and nothing in, {} probes unanswered - restarting the link");
    UcLogShim::allow("ch390: nothing received - re-initialising");
    UcLogShim::allow("ch390: SPI transfer wedged - abort and resync");
    UcLogShim::allow("ch390: FAULT spi_wedge - abandoning the bus");
    UcLogShim::allow("ch390: SPI command queue stalled - re-initialising");
    UcLogShim::allow("ch390: FAULT rx_stall - leaving the turn open");
    UcLogShim::allow("ch390: {} chain stalled - re-initialising");
    UcLogShim::allow(
      "ch390: PHY register {:#04x} not written, EPCR busy {} reads - going on without it");
    // Unbuffered: a check that failed is on the terminal even if a later one ends the process.
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::printf("bring-up\n");
    testNothingIsSaidToTheChipBeforeItsPowerOnTime();
    testBringUpConfiguresTheChip();
    testBringUpAdvertisesPauseFrames();
    testEveryBringUpAdvertisesPauseFramesAgain();
    testAPhyWriteThatNeverEndsIsGivenUpAndTheLinkComes();
    testWithoutPauseFramesThePhyIsLeftAlone();
    testAChipThatDoesNotAnswerIsRetriedWithBackoff();
    testABusThatReadsAllOnesIsNoChip();
    testAnotherPartIsNotConfigured();
    testALinkThatStaysDownResetsTheChipAndKeepsTrying();
    testABringUpStartedOverWaitsTheWholePatienceForTheLink();
    testTheLinkWaitIsTheWholePatience();

    std::printf("receive\n");
    testAReceivedFrameReachesTheStack();
    testAChainCutAtTheQueuesBudgetIsCounted();
    testTheCheckSequenceIsNotHandedToTheStack();
    testSeveralRecordsAreReadAsOneTurnAndMoreThanATurnInTheNext();
    testARecordThroughTheRingsEndIsRead();
    testAReadyByteThatIsNoMarkerResetsTheReadAddress();
    testALengthNoFrameCanHaveResetsTheReadAddress();
    testARecordTheChipMarkedBadIsConsumedAndDropped();
    testAParsedFramesPacketGoesBackToThePoolAtOnce();
    testADroppedRecordIsNotReadIntoThePacketOfTheFrameBeforeIt();
    testARecordLongerThanAFrameIsConsumedAndDropped();
    testAnOverflowIsCountedAndReadPastWithoutAReset();
    testWhatArrivesWhileAnOverflowedRingIsReadEmptyReachesTheStack();
    testAnOverflowLeavesThePartnerSending();
    testARingThatStopsParsingAfterAnOverflowWasReadPastIsCounted();
    testFramesTheChipDropsForWantOfMemoryAreCountedByItsOwnCounter();
    testAnOverflowThatLeavesTheRingUnparseableCountsAsTheOverflow();
    testAnOverflowBitThatStaysSetIsCountedOnce();
    testAResetThatMeetsAnArrivingFrameIsIssuedAgain();
    testReceptionStaysOffUntilTheWriteAddressIsInTheRing();
    testAWriteAddressThatNoResetMovesReinitialisesTheChip();
    testEveryRecoveryHasItsOwnTries();
    testAStatusThatKeepsPromisingARecordResetsTheReadAddress();
    testAStatusBitSetOverAnEmptyRingIsNoLostRing();
    testAStatusBitSetOverAnEmptyRingElsewhereIsALostAddress();
    testAStatusBitEventCutShortByABusFaultIsCountedOnce();
    testDisagreementsThatEndDoNotAddUp();
    testAWaitingRecordIsFoundWhenTheStatusBitDoesNotSaySo();
    testAFrameArrivingAtAHousekeepingTurnIsNoMissedStatusBit();
    testAWriteAddressAheadOfNothingResetsTheReadAddress();
    testAResetOfTheAddressesStartsTheComparisonAgain();
    testAfterAReadAddressResetDeliveredRecordsAreNotReadAgain();
    testAfterAReadAddressResetAByteOfADeliveredFrameIsLeftAlone();
    testABringUpDoesNotReadWhatTheRingHeldBefore();

    std::printf("transmit\n");
    testAStagedFrameIsSent();
    testFramesThroughTheTransmitMemorysEndAreSent();
    testTheNextRequestWaitsForThePreviousOneToClear();
    testASourceWithoutAPauseLeavesReceivingItsTurn();
    testWhatArrivesDuringADueTurnDoesNotProlongIt();
    testTurnsThatLeaveFramesAreAnIntervalApart();
    testADueTurnThatFindsNothingDoesNotEndThePass();
    testAFloodLeavesRoomForAFullFrame();
    testABatchBesideASourceIsNoTurn(false);
    testABatchBesideASourceIsNoTurn(true);
    testAStagedFrameGoesBeforeTheReadWhereReceivingHasItsTurns();
    testAMemoryWriteTheChipTookShortResetsTheTransmitAddresses();
    testAWriteAddressWhereTheFramesPutItIsNeverReset();
    testATransmitRequestThatNeverClearsReinitialisesTheChip();

    std::printf("the silent link\n");
    testFramesOutAndNothingInReinitialiseTheChip();
    testAGatewayThatAnswersIsNeverAReason();

    std::printf("link, configuration, bus quality\n");
    testALinkLostWhileRunningTellsTheStackAndComesBack();
    testTheLinkLineSaysTheSpeedAndTheDuplex();
    testAChipThatLostItsConfigurationIsBroughtUpAgain();
    testTheChipsBusErrorCounterIsReadCountedAndCleared();

    std::printf("SPI failures\n");
    testAFailedRequestAnywhereInAReceiveTurnLosesNoFrame();
    testAFailedRequestBehindARecordThatEndedAtTheRingsEndLosesNoFrame();
    testAFailedRequestAnywhereInATransmitTurnSendsTheFrameWhole();
    testLateCompletionsChangeNothing();
    testAFailedRequestAnywhereInAReadAddressResetLeavesReceptionOn();
    testARefusedRequestIsResynced();
    testALostCompletionWhileRunningIsResynced();
    testAResetOfTheBusWithARequestInFlightIgnoresItsCallback();
    testACallbackThatArrivesAfterTheBusResetIsIgnored();
    testAFailedRequestDuringBringUpStartsItOverAtOnce();

    std::printf("injected faults\n");
    testTheInjectedSpiWedgeRunsTheSoftResync();
    testTheInjectedCommandQueueStallReinitialisesTheChip();
    testTwoInjectedCommandQueueStallsAreTwoWatchdogTurns();
    testTheInjectedReceiveStallIsCaughtByTheChainWatchdog();
    testTheInjectedCorruptLengthResetsTheReadAddress();
    testTheInjectedLostTransmitCompletionTimesOut();
    testAnArmedLostCompletionWaitsForAFrame();
    testInjectedDropsAreCountedApart();
    testAFullStagingRingIsBackpressure();

    std::printf("the command-queue watchdog counts in-flight time\n");
    testAPollGapWhileATransmitRequestIsAwaitedIsNoStall();
    testARequestThatCompletesWhileTheApplicationIsAwayIsNoStall();
    testALostCompletionDuringBringUpIsOneStall();
    testAStallInTheTransmitWaitPolledEvery80msIsTheQueues();
    testALostCompletionAcrossAPollGapInBringUpIsAStallAtTheFirstPassBack();
    testALostCompletionAcrossAPollGapWhileRunningIsResyncedAtTheFirstPassBack();
    testAPassAtExactlyTheQueueDeadlineCountsNoStall();
    testABusThatNeverCompletesIsOneStallPerRequestUntilItIsBack();
    testAnInjectedStallAcrossAPollGapIsTheQueuesAtTheFirstPassBack();

    std::printf("a master that finds a request's end only by looking\n");
    testOnALookingMasterARequestThatEndedInAGapIsNoStall();
    testOnALookingMasterADataPartStartedByTheLookIsInFlightFromThere();
    testOnALookingMasterADataPartTheApplicationsTurnStartedIsInFlightFromThere();
    testOnALookingMasterADataPartTheTurnStartedThatNeverEndsIsResyncedAtTheSameDeadline();
    testOnALookingMasterATransmitRequestReadBeforeAGapIsNoTimeout();
    testOnALookingMasterATransmitRecoveryReadBeforeAGapIsNoTimeout();
    testOnALookingMasterARequestThatNeverEndsIsResyncedAtTheSameDeadline();

    std::printf("the PHY watch\n");
    testTheWatchReadsThePhyRegisters();
    testTheWatchCountsRunsOfBit9Low();
    testAPhyThatStaysBusyIsGivenUp();

    std::printf("application calls\n");
    testJoinAndLeaveReachTheStack();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

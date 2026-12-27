// W5500Raw on a model of the chip: bring-up, frames in and out, and every recovery path the driver has.
//
// The driver had no host test at all; it ran only on boards, and a board without a W5500 that answers reaches the
// "no chip" retry and nothing after it. W5500Harness.hpp puts a register-level
// model of the chip behind a fake SPI master, and this file drives the real driver through it:
//
//   * bring-up writes what it must (MAC, socket buffer sizes, MACRAW + OPEN) and reaches ready;
//   * a chip that does not answer, a link that stays down, a link lost while running and a socket that leaves MACRAW
//     are each recovered without anybody's help, and counted;
//   * received records are parsed out of the RX ring (one, several, across the ring's end, an empty one) and handed to
//     the stack; staged frames are written into the TX ring (also across its end) and sent;
//   * the SPI master's failures: an RX overrun (counted, carried on), a lost completion while running (the 5 ms soft
//     resync), a lost completion during bring-up (the 250 ms command-queue watchdog), and the fault injector's
//     spi_wedge / cmd_q_stall.
//
// The fake master has the queued master's shape (W5500Harness.hpp) and completes every request inside submit().
#include "SimChips.hpp"
#include "TestKey.hpp"
#include "W5500Harness.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/W5500_raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <utility>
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
using W5500Test::Chip;
using W5500Test::Spi;

struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 2,
                                                    .listeners   = 1,
                                                    .rxBytes     = 2048,
                                                    .txBytes     = 2048,
                                                    .oooBlocks   = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
    // On, so the spi_wedge / cmd_q_stall cases reach the driver's paths (off, every armed() folds to false).
    static constexpr bool faultInjection = true;
};

struct Config {
    using Traits = Kvasir::Net::ResolvedTraits<Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:01"_mac;

    static constexpr std::string_view hostname = "w5500-test";

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(41'670'000);   // the fake master takes any clock

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.66"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

using Driver = W5500Raw<W5500Test::Clock, Spi, W5500Test::ChipSelect, W5500Test::Reset, Config>;
static_assert(Kvasir::Net::LinkDriver<Driver>,
              "the driver has the members every link driver has (LinkDriver.hpp)");

// The same with the staging ring of a board that sends in bulk: more frames than one pass sends.
struct DeepSizing : Sizing {
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 32, .largeSlots = 1};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 12};
};

struct DeepConfig : Config {
    using Traits = Kvasir::Net::ResolvedTraits<DeepSizing>;
};

using DeepDriver
  = W5500Raw<W5500Test::Clock, Spi, W5500Test::ChipSelect, W5500Test::Reset, DeepConfig>;

// One main-loop pass every 200 us of simulated time.
void pollFor(auto&                     driver,
             std::chrono::microseconds span) {
    auto const end = W5500Test::Clock::now() + span;
    while(W5500Test::Clock::now() < end) {
        driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(200us);
    }
}

// Polls until the driver is ready, at most `limit`; the simulated time it took.
std::chrono::microseconds untilReady(auto&                     driver,
                                     std::chrono::microseconds limit) {
    auto const start = W5500Test::Clock::now();
    while(!driver.ready() && W5500Test::Clock::now() - start < limit) {
        driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(200us);
    }
    return std::chrono::duration_cast<std::chrono::microseconds>(W5500Test::Clock::now() - start);
}

void clearAll() {
    W5500Test::Clock::reset();
    Chip::clear();
    Spi::clear();
    Kvasir::Net::FaultInjectorT<true>::instance().disarm();
}

// A driver that has come up against a chip that answers, with the link up.
template<typename Driven>
struct FixtureOf {
    Driven driver;

    explicit FixtureOf(bool bringUp = true) : driver{NetFuzz::testKey()} {
        if(bringUp) { (void)untilReady(driver, 1s); }
    }

    FixtureOf(FixtureOf const&)            = delete;
    FixtureOf& operator=(FixtureOf const&) = delete;
};

using Fixture     = FixtureOf<Driver>;
using DeepFixture = FixtureOf<DeepDriver>;

// A frame for our MAC, recognisable by `marker` at byte 14 (an EtherType the stack drops after counting it).
std::vector<std::byte> frameForUs(std::size_t size,
                                  std::byte   marker = std::byte{0x5a}) {
    std::vector<std::byte>         frame(size, marker);
    std::array<std::byte, 6> const mac{std::byte{0xde},
                                       std::byte{0xad},
                                       std::byte{0xbe},
                                       std::byte{0xef},
                                       std::byte{0x00},
                                       std::byte{0x01}};
    std::ranges::copy(mac, frame.begin());
    frame[12] = std::byte{0x88};   // a local experimental EtherType: counted, not answered
    frame[13] = std::byte{0xb5};
    return frame;
}

// ---------------------------------------------------------------------------
// bring-up
// ---------------------------------------------------------------------------

void testBringUpConfiguresTheChip() {
    clearAll();
    Fixture    f{false};
    auto const took = untilReady(f.driver, 1s);
    check(f.driver.ready(), "the driver reaches ready against a chip that answers");
    check(took < 50ms, "within a few milliseconds of simulated time");
    check(f.driver.link() == Kvasir::Link::answering, "link(): answering");
    checkEqual(Chip::hardResets, 1, "one reset pulse");
    checkEqual(Chip::softResets, 1, "one MR.RST");
    std::array<std::byte, 6> const mac{std::byte{0xde},
                                       std::byte{0xad},
                                       std::byte{0xbe},
                                       std::byte{0xef},
                                       std::byte{0x00},
                                       std::byte{0x01}};
    check(std::ranges::equal(std::span{Chip::common}.subspan(0x09, 6), mac), "SHAR holds the MAC");
    bool othersZero = true;
    for(std::size_t s = 1; s < 8; ++s) {
        othersZero = othersZero && Chip::sockets[s][Chip::snRxbuf] == std::byte{0}
                  && Chip::sockets[s][Chip::snTxbuf] == std::byte{0};
    }
    check(othersZero, "sockets 1..7 have no buffer");
    check(Chip::sockets[0][Chip::snRxbuf] == std::byte{16}
            && Chip::sockets[0][Chip::snTxbuf] == std::byte{16},
          "socket 0 has all 16 KiB both ways");
    check(Chip::sockets[0][Chip::snSr] == Chip::sockMacRaw, "socket 0 is open in MACRAW");
    check(!Chip::selected, "CS is high between commands");
    checkEqual(Spi::refused, 0, "bring-up sends no empty or malformed request");
    // One request per bus access: every register read is a header (`command`) plus its data; the writes put the value
    // into the header's buffer (one tx) - so no access is two requests.
    check(Spi::withCommand > 0,
          "register reads go as one request: the header as command, the data behind it");
    checkEqual(Spi::commandOnly, 0, "and no header goes out alone");
}

void testAChipThatDoesNotAnswerIsRetriedWithBackoff() {
    clearAll();
    Chip::answers = false;
    Fixture f{false};
    pollFor(f.driver, 1000ms);
    check(!f.driver.ready(), "no ready without a chip");
    // 10 ms after the first miss, doubling (W5500_raw.hpp retryBackoff): attempts at ~0, 10, 30, 70, 150, 310, 630 ms.
    check(Chip::hardResets >= 5 && Chip::hardResets <= 9,
          "the retries back off (" + std::to_string(Chip::hardResets) + " reset pulses in 1 s)");
    Chip::answers   = true;
    auto const took = untilReady(f.driver, 2s);
    check(f.driver.ready(), "the chip that starts answering is brought up without help");
    check(took <= 1100ms, "within the longest backoff");
}

void testALinkThatStaysDownResetsTheChipAndKeepsTrying() {
    clearAll();
    Chip::linkUp = false;
    Fixture f{false};
    pollFor(f.driver, 4500ms);
    check(!f.driver.ready(), "no ready without a link");
    checkEqual(f.driver.health().linkTimeouts, 1, "the 4 s link patience ran out once");
    check(Chip::hardResets >= 2, "and the chip was reset again");
    Chip::linkUp = true;
    (void)untilReady(f.driver, 5s);
    check(f.driver.ready(), "the link that comes up is used");
}

// A restart the application planned: the chip stays as the run before left it, a new driver starts warm.
void testAWarmStartKeepsTheChipAndItsLink() {
    clearAll();
    {
        Fixture before{};
    }   // the run before: brought up, then the processor restarts (the chip does not)
    auto const resets = Chip::hardResets;
    auto const soft   = Chip::softResets;
    auto const opens  = Chip::opens;
    Fixture    f{false};
    f.driver.startWarm();
    auto const took = untilReady(f.driver, 1s);
    check(f.driver.ready(), "warm: ready");
    check(took < 50ms, "warm: no link wait");
    checkEqual(Chip::hardResets, resets, "warm: no reset pulse");
    checkEqual(Chip::softResets, soft, "warm: no MR.RST");
    checkEqual(Chip::opens, opens + 1, "warm: socket 0 opened again");
    check(Chip::sockets[0][Chip::snSr] == Chip::sockMacRaw, "warm: socket 0 in MACRAW");
    Chip::receive(frameForUs(100));
    pollFor(f.driver, 20ms);
    checkEqual(f.driver.stack.host.stats.framesReceived, 1U, "warm: a frame reaches the stack");
}

void testAWarmStartWithoutALinkResetsTheChip() {
    clearAll();
    { Fixture before{}; }
    auto const resets = Chip::hardResets;
    Chip::linkUp      = false;
    Fixture f{false};
    f.driver.startWarm();
    pollFor(f.driver, 20ms);
    checkEqual(Chip::hardResets, resets + 1, "no link: the cold path's reset pulse");
    Chip::linkUp = true;
    (void)untilReady(f.driver, 5s);
    check(f.driver.ready(), "no link: brought up cold once the link is there");
}

void testAWarmStartOnAChipThatDoesNotAnswerResetsIt() {
    clearAll();
    { Fixture before{}; }
    auto const resets = Chip::hardResets;
    Chip::answers     = false;
    Fixture f{false};
    f.driver.startWarm();
    pollFor(f.driver, 20ms);
    check(Chip::hardResets > resets, "no answer: the cold path's reset pulse");
    Chip::answers = true;
    (void)untilReady(f.driver, 2s);
    check(f.driver.ready(), "no answer: brought up cold once it answers");
}

// An OPEN that does not take: the MACRAW wait ends in the reset pulse, cold and warm alike, again while the pulse
// does not help, and the chip that takes its OPEN after one is brought up.
void testAnOpenThatDoesNotTakeResetsTheChip() {
    for(bool const warm : {false, true}) {
        clearAll();
        if(warm) { Fixture before{}; }
        // cold: the bring-up's own pulse, then two after a wait each; warm: those two alone
        int const  pulses     = warm ? 2 : 3;
        auto const resets     = Chip::hardResets;
        Chip::openAfterPulses = resets + pulses;
        Fixture f{false};
        if(warm) { f.driver.startWarm(); }
        (void)untilReady(f.driver, 10s);
        std::string const how{warm ? "warm" : "cold"};
        check(f.driver.ready(), how + ": ready by itself once an OPEN takes");
        checkEqual(Chip::hardResets - resets,
                   pulses,
                   how + ": which the second pulse after a wait brought");
    }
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

// The link wait and the warm start. A warm start never waits for the link: a chip without one takes the cold path,
// whose wait is the whole patience, counted from that path's reset pulse.
void testAWarmStartWithoutALinkWaitsTheWholePatienceCold() {
    clearAll();
    { Fixture before{}; }
    auto const resets = Chip::hardResets;
    Chip::linkUp      = false;
    Fixture f{false};
    f.driver.startWarm();
    pollFor(f.driver, 3900ms);
    checkEqual(Chip::hardResets, resets + 1, "warm, no link: the cold path's pulse, and no other");
    checkEqual(f.driver.health().linkTimeouts,
               0,
               "  ... 3.9 s into the cold link wait: still waiting");
    pollFor(f.driver, 200ms);
    checkEqual(f.driver.health().linkTimeouts, 1, "  ... 4.1 s: the 4 s patience ran out");
    checkEqual(Chip::hardResets, resets + 2, "  ... and the chip was reset again");
}

// A warm start that took the cold path, then a failed request in the middle of that path's link wait: the bring-up
// started over gets a wait of its own, and the link that comes is used.
void testAWarmStartThenAFailedRequestInTheColdLinkWait() {
    clearAll();
    { Fixture before{}; }
    auto const resets = Chip::hardResets;
    Chip::linkUp      = false;
    Fixture f{false};
    f.driver.startWarm();
    pollFor(f.driver, 3000ms);
    Spi::overrunNext = 1;
    pollFor(f.driver, 2000ms);
    checkEqual(Chip::hardResets, resets + 2, "warm, no link, a failed request: two cold pulses");
    checkEqual(f.driver.health().spiOverruns, 1, "  ... the failed request counted");
    checkEqual(f.driver.health().linkTimeouts, 0, "  ... and the new attempt's link wait runs on");
    Chip::linkUp    = true;
    auto const took = untilReady(f.driver, 1s);
    check(f.driver.ready(), "  ... the link that comes is used");
    check(took < 50ms, "  ... at once");
    checkEqual(f.driver.health().linkTimeouts, 0, "  ... without a link timeout");
}

// A warm start that came up leaves no link wait behind: a link lost later gets the whole patience, and so does a
// bring-up a failed request starts over in the middle of that wait.
void testTheLinkWaitAfterAWarmStartIsTheWholePatience() {
    clearAll();
    { Fixture before{}; }
    Fixture f{false};
    f.driver.startWarm();
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "warm: ready");
    pollFor(f.driver, 10s);
    Chip::linkUp     = false;
    auto const start = W5500Test::Clock::now();
    // the link check runs every 500 ms: polled until it has seen the loss
    while(f.driver.ready() && W5500Test::Clock::now() - start < 1s) {
        f.driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(200us);
    }
    check(!f.driver.ready(), "the link lost after a warm start takes the driver out of ready");
    pollFor(f.driver, 3900ms);
    checkEqual(f.driver.health().linkTimeouts, 0, "  ... 3.9 s into the link wait: still waiting");
    Spi::overrunNext = 1;
    pollFor(f.driver, 3900ms);
    checkEqual(f.driver.health().linkTimeouts,
               0,
               "  ... a failed request there: 3.9 s into the new wait, still waiting");
    pollFor(f.driver, 200ms);
    checkEqual(f.driver.health().linkTimeouts, 1, "  ... 4.1 s: its patience ran out");
}

// ---------------------------------------------------------------------------
// running: frames
// ---------------------------------------------------------------------------

void testAReceivedFrameReachesTheStack() {
    clearAll();
    Fixture    f;
    auto const before   = f.driver.stack.host.stats.framesReceived;
    auto const receives = Chip::receives;
    auto const frame    = frameForUs(60);
    Chip::receive(frame);
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.stack.host.stats.framesReceived - before, 1, "one frame reaches the stack");
    checkEqual(Chip::receives - receives, 1, "one RECV");
    checkEqual(Chip::receivedSize(), 0, "Sn_RX_RD moved past the record");
}

void testSeveralRecordsAreReadAsOneBatch() {
    clearAll();
    Fixture    f;
    auto const before   = f.driver.stack.host.stats.framesReceived;
    auto const receives = Chip::receives;
    for(int i = 0; i < 3; ++i) {
        Chip::receive(frameForUs(60 + static_cast<std::size_t>(i) * 100));
    }
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               3,
               "three frames reach the stack");
    checkEqual(Chip::receives - receives, 1, "with one RECV for the batch");
    checkEqual(Chip::receivedSize(), 0, "the ring is empty");
}

void testARecordAcrossTheRingEndIsReadInTwoPieces() {
    clearAll();
    Chip::pointerAfterOpen = Chip::bufferBytes - 30;
    Fixture f;
    check(f.driver.ready(), "ready with the pointers near the ring's end");
    auto const before = f.driver.stack.host.stats.framesReceived;
    auto const at     = Chip::rxWritePointer;
    Chip::receive(frameForUs(200));
    check(static_cast<std::size_t>(at & Chip::bufferMask) + 2 + 200 > Chip::bufferBytes,
          "the record does wrap");
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "the wrapped frame reaches the stack");
    checkEqual(Chip::receivedSize(), 0, "Sn_RX_RD moved past it");
    // The frame's content is not visible past the stack, so the model says what was read: every byte of the
    // record once (the length twice: once by the length read, the batch's first), nothing around it.
    bool once = true;
    for(std::uint16_t i = 2; i < 202; ++i) {
        once = once && Chip::rxReads[(at + i) & Chip::bufferMask] == 1;
    }
    check(once, "every payload byte of the wrapped record was read exactly once");
    checkEqual(Chip::rxReads[(at + 202) & Chip::bufferMask], 0, "and nothing past it");
}

void testAnEmptyRecordIsConsumed() {
    clearAll();
    Fixture f;
    Chip::receive({});   // a record of just its 2-byte length
    Chip::receive(frameForUs(60));
    auto const before = f.driver.stack.host.stats.framesReceived;
    pollFor(f.driver, 2ms);
    checkEqual(Chip::receivedSize(), 0, "the empty record and the next one are consumed");
    // The empty record goes up as a frame of 0 bytes (the stack counts it and drops it), then the real one.
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               2,
               "both records are handed to the stack");
    // The one place the driver queues an empty data part: the payload read of a record of length 2 (rxHaveLen). The
    // register reads have constant sizes >= 1, the split reads/writes at the ring's end two non-empty pieces, and the
    // stack stages no empty frame. On the queued master it is the header alone: a request of its own, nothing read.
    checkEqual(Spi::commandOnly, 1, "the empty record's payload read: its header alone");
    checkEqual(Spi::refused, 0, "and no empty request reached the master");
}

// A record length the batch cannot hold (a bus glitch or a desynced read pointer): the driver discards what is left of
// the batch, counts it, and reads the next record normally (W5500_raw.hpp rx_have_len, rx_flush_all).
void testACorruptRecordLengthFlushesTheBatch() {
    clearAll();
    Fixture    f;
    auto const put = [](std::uint8_t b) {
        Chip::rxBuffer[Chip::rxWritePointer & Chip::bufferMask] = std::byte{b};
        Chip::rxWritePointer = static_cast<std::uint16_t>(Chip::rxWritePointer + 1);
    };
    auto const before = f.driver.stack.host.stats.framesReceived;
    put(0x01);   // claims 256 bytes, 10 follow
    put(0x00);
    for(int i = 0; i < 10; ++i) { put(0x5a); }
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.health().forcedFlushes, 1, "a length past the batch is counted");
    checkEqual(f.driver.health().flushedOctets, 12, "  ... with the octets thrown away");
    checkEqual(Chip::receivedSize(), 0, "and the rest of the batch is discarded");
    put(0x00);   // claims 1 byte: below its own 2-byte prefix
    put(0x01);
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.health().forcedFlushes, 2, "a length below the prefix is counted");
    checkEqual(f.driver.health().flushedOctets, 14, "  ... with its two octets");
    checkEqual(Chip::receivedSize(), 0, "and discarded");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               0,
               "nothing of either reaches the stack");
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "the next record is read normally");
    check(f.driver.ready(), "without a reset");
}

// Stages a frame of `size` bytes marked at byte 14..15; true if the chip sent exactly that frame.
bool sendsMarkedFrame(Fixture&    f,
                      std::size_t size,
                      bool        mustWrap = false) {
    auto packet = f.driver.stack.host.pool->allocate(size);
    if(!packet) { return false; }
    auto const data = packet.data();
    for(std::size_t i = 0; i < data.size(); ++i) { data[i] = static_cast<std::byte>(i & 0xffU); }
    data[14] = std::byte{0xc0};
    data[15] = std::byte{0xde};
    std::vector<std::byte> const want(data.begin(), data.end());
    if(!f.driver.stagePacket(std::move(packet))) { return false; }
    pollFor(f.driver, 2ms);
    for(std::size_t i = 0; i < Chip::sent.size(); ++i) {
        if(Chip::sent[i] != want) { continue; }
        if(!mustWrap) { return true; }
        // The split write path ran only if the frame crossed the ring's end.
        return static_cast<std::size_t>(Chip::sentFrom[i] & Chip::bufferMask) + size
             > Chip::bufferBytes;
    }
    return false;
}

void testAStagedFrameIsSent() {
    clearAll();
    Fixture f;
    check(sendsMarkedFrame(f, 100), "a staged frame goes out byte for byte");
    check(sendsMarkedFrame(f, 1514), "and a full-size one");
    // A chain ends with its last SEND in flight; the next chain confirms it (W5500_raw.hpp txSendGiven).
    check(f.driver.sendInflight_, "the last SEND is left for the next chain");
    check(sendsMarkedFrame(f, 60), "which confirms it and sends");
}

void testAFrameAcrossTheRingEndIsWrittenInTwoPieces() {
    clearAll();
    Fixture f;
    // The stack's own first frames go out first (and may wrap already: they are not checked), so walk the
    // pointer with full frames until one of ours can end 100 bytes past the ring's end.
    pollFor(f.driver, 20ms);
    auto txWr = [] {
        return static_cast<std::size_t>(Chip::word(Chip::sockets[0], Chip::snTxWr)
                                        & Chip::bufferMask);
    };
    bool walked = true;
    for(int i = 0; i < 20 && Chip::bufferBytes - txWr() + 100 > 1514; ++i) {
        walked = walked && sendsMarkedFrame(f, 1514);
    }
    auto const size = Chip::bufferBytes - txWr() + 100;
    check(walked && size <= 1514,
          "the TX pointer was walked near the ring's end (" + std::to_string(txWr()) + ")");
    check(sendsMarkedFrame(f, size, true), "a frame that wraps the TX ring goes out byte for byte");
    check(sendsMarkedFrame(f, 100), "and the one after it");
}

// ---------------------------------------------------------------------------
// running: link and socket
// ---------------------------------------------------------------------------

void testALinkLostWhileRunningBringsTheChipUpAgain() {
    clearAll();
    Fixture f;
    Chip::linkUp = false;
    pollFor(f.driver, 600ms);   // the link check runs every 500 ms
    check(!f.driver.ready(), "a lost link takes the driver out of ready");
    Chip::linkUp = true;
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and it comes back with the link");
    checkEqual(f.driver.health().linkTimeouts, 0, "without a link timeout");
}

void testASocketThatLeftMacrawIsReopened() {
    clearAll();
    Fixture f;
    Chip::sockets[0][Chip::snSr] = std::byte{0};
    pollFor(f.driver, 600ms);
    (void)untilReady(f.driver, 1s);
    checkEqual(f.driver.health().socketReopens, 1, "counted once");
    check(f.driver.ready(), "ready again");
    check(Chip::sockets[0][Chip::snSr] == Chip::sockMacRaw, "socket 0 in MACRAW again");
}

// ---------------------------------------------------------------------------
// the silent link (Net/LinkSilence.hpp): frames out, nothing in - the chip, the bus, the socket and the link all
// answer, and no frame arrives. The stack asks the neighbour it heard from last (the gateway here) three times, and
// unanswered, this driver pulses the chip's reset and brings it up again.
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

long stackCounter(auto const&      driver,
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
    auto const                      end      = W5500Test::Clock::now() + span;
    auto                            nextSend = W5500Test::Clock::now();
    while(W5500Test::Clock::now() < end) {
        if(W5500Test::Clock::now() >= nextSend) {
            (void)port.sendTo({Kvasir::Net::IpAddr{gatewayIp}, 9},
                              std::span<std::byte const>{payload});
            nextSend += 1s;
        }
        auto const before = Chip::sent.size();
        driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(1ms);
        if(answer && questionsForTheGateway(before) != 0) {
            Chip::receive(arpFromGateway(2, ourMacAddress));
        }
    }
}

// The gateway asks for us: the stack learns it (and answers).
void theGatewayAsks(auto& driver) {
    Chip::receive(arpFromGateway(1, Kvasir::Net::MacAddress{"ff:ff:ff:ff:ff:ff"}));
    pollFor(driver, 5ms);
}

void testFramesOutAndNothingInResetTheChip() {
    clearAll();
    Fixture f;
    theGatewayAsks(f.driver);
    check(f.driver.stack.arp.lookup(gatewayIp).has_value(),
          "the gateway that asked for us is learned");
    auto       port   = f.driver.openUdp(9);
    auto const resets = Chip::hardResets;
    Chip::deaf        = true;
    talkToTheGateway(f.driver, port, 32'500ms, false);
    // The watch's questions, counted by the stack: unreachability detection asks the gateway too, by its own
    // probes and then by resolving it again, from 5 s on (RFC 4861 section 7.3.3).
    checkEqual(stackCounter(f.driver, "link_silence_probes"),
               3,
               "after 30 s of frames out and none in the gateway is asked, 3 times");
    checkEqual(Chip::hardResets - resets,
               0,
               "  and the chip is left alone while it may still answer");
    talkToTheGateway(f.driver, port, 1'500ms, false);
    checkEqual(Chip::hardResets - resets, 1, "unanswered: the chip's reset pulsed");
    checkEqual(stackCounter(f.driver, "link_silent_restarts"), 1, "  counted by the stack");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "  and back in ready");
    check(f.driver.healthy(), "  no driver fault counted for it");

    // The frame that arrives next ends it: nothing more is reset while the gateway answers.
    check(Chip::receive(arpFromGateway(2, ourMacAddress)), "the chip that was reset hears again");
    pollFor(f.driver, 5ms);
    check(!f.driver.stack.linkSilenced(), "the next frame in: the link is no longer silenced");
    talkToTheGateway(f.driver, port, 3min, true);
    checkEqual(Chip::hardResets - resets, 1, "three answered minutes later, still the one reset");
}

void testAGatewayThatAnswersIsNeverAReason() {
    clearAll();
    Fixture f;
    theGatewayAsks(f.driver);
    auto       port   = f.driver.openUdp(9);
    auto const resets = Chip::hardResets;
    talkToTheGateway(f.driver, port, 3min, true);
    checkEqual(Chip::hardResets - resets,
               0,
               "three minutes of frames out, the gateway answering every question: no reset");
    checkEqual(stackCounter(f.driver, "link_silent_restarts"), 0, "  none counted");
    check(stackCounter(f.driver, "link_silence_probes") >= 5,
          "  one question per window, each answered");
}

// ---------------------------------------------------------------------------
// the SPI master's failures
// ---------------------------------------------------------------------------

void testAFailedRequestIsResyncedAtOnce() {
    clearAll();
    Fixture    f;
    auto const resets = Chip::hardResets;
    auto const before = f.driver.stack.host.stats.framesReceived;
    Spi::overrunNext  = 1;
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.health().spiOverruns, 1, "the failed request is counted");
    checkEqual(f.driver.health().spiWedges, 1, "and resynced at once");
    check(f.driver.ready(), "still ready");
    checkEqual(Chip::hardResets - resets, 0, "no reset pulse");
    check(!Chip::selected, "CS high after the resync");
    checkEqual(
      f.driver.stack.host.stats.framesReceived - before,
      1,
      "the frame still reaches the stack, once (Sn_RX_RD is committed at the batch's end)");
    checkEqual(Chip::receivedSize(), 0, "and the ring is empty");
}

void testARefusedRequestIsResyncedAtOnce() {
    clearAll();
    Fixture    f;
    auto const before = f.driver.stack.host.stats.framesReceived;
    Spi::refuseNext   = 1;
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 2ms);
    checkEqual(Spi::refused, 1, "the master refused one");
    checkEqual(f.driver.health().spiWedges, 1, "which takes the failure path: one resync");
    check(f.driver.ready(), "still ready");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "the frame reaches the stack once");
}

void testALostCompletionWhileRunningIsResynced() {
    clearAll();
    Fixture    f;
    auto const resets       = Chip::hardResets;
    auto const masterResets = Spi::resets;
    auto const before       = f.driver.stack.host.stats.framesReceived;
    Spi::loseNext           = 1;
    Chip::receive(frameForUs(60));
    for(int i = 0; i < 100 && f.driver.health().spiWedges == 0; ++i) {
        f.driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(100us);
    }
    checkEqual(Spi::timeouts, 1, "the master's own timeout fails the lost request");
    checkEqual(f.driver.health().spiWedges, 1, "the driver resyncs once");
    check(!Chip::selected, "and the resync itself puts CS high");
    checkEqual(Spi::resets - masterResets, 1, "resetting the bus");
    checkEqual(Spi::staleCallbacks, 0, "the master had nothing left to fail");
    check(f.driver.ready(), "still ready: no chip reset");
    checkEqual(Chip::hardResets - resets, 0, "no reset pulse");
    checkEqual(f.driver.health().cmdQStalls, 0, "the watchdog stayed quiet");
    pollFor(f.driver, 2ms);
    // Sn_RX_RD is committed only at a batch's end, so the resynced chain reads the record again from the start.
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "the frame reaches the stack once");
    checkEqual(Chip::receivedSize(), 0, "and the ring is empty");
}

void testAResetWithARequestInFlightIgnoresItsCallback() {
    clearAll();
    Fixture    f;
    auto const before = f.driver.stack.host.stats.framesReceived;
    // A request that never completes and a master whose turn() does not run: the driver's own 5 ms soft timeout
    // resyncs, and the bus reset fires the lost request's `failed` callback synchronously - under the old generation,
    // so it arms no second recovery.
    Spi::loseNext = 1;
    Chip::receive(frameForUs(60));
    for(int i = 0; i < 100 && f.driver.health().spiWedges == 0; ++i) {
        f.driver.poll();
        W5500Test::Clock::advance(100us);
    }
    checkEqual(f.driver.health().spiWedges, 1, "the soft timeout resynced");
    checkEqual(Spi::staleCallbacks, 1, "the reset failed the lost request");
    pollFor(f.driver, 5ms);
    checkEqual(f.driver.health().spiOverruns, 0, "its callback was ignored: not counted");
    checkEqual(f.driver.health().spiWedges, 1, "and no second resync");
    check(f.driver.ready(), "still ready");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "the frame reaches the stack once");
}

void testAFailedRequestDuringBringUpRestartsItAtOnce() {
    clearAll();
    Spi::loseNext = 1;   // the very first transfer: MR.RST
    Fixture    f{false};
    auto const took = untilReady(f.driver, 2s);
    check(f.driver.ready(), "bring-up recovers by itself");
    checkEqual(f.driver.health().cmdQStalls, 0, "without the command-queue watchdog");
    checkEqual(f.driver.health().spiOverruns, 1, "the failed request counted");
    checkEqual(f.driver.health().spiWedges, 0, "the resync is for the running state only");
    // The master's 2 ms timeout and a new reset pulse, instead of the watchdog's 250 ms.
    check(took < 50ms, "at once, not after the watchdog's 250 ms");
    checkEqual(Chip::hardResets, 2, "with a second reset pulse");
}

void testTheInjectedSpiWedgeRunsTheSoftResync() {
    clearAll();
    Fixture f;
    // The application away for a second first: the resync counts the wedged request's time in flight, not the time
    // since the request before the gap.
    W5500Test::Clock::advance(1s);
    f.driver.faults().arm(Kvasir::Net::FaultKind::spiWedge, 1);
    Chip::receive(frameForUs(60));
    pollFor(f.driver, 4ms);
    check(f.driver.commandInProgress, "the wedged request is in flight");
    checkEqual(f.driver.health().spiWedges, 0, "no resync before 5 ms in flight");
    pollFor(f.driver, 6ms);
    f.driver.faults().disarm();
    checkEqual(f.driver.health().spiWedges, 1, "one resync per injection");
    check(f.driver.ready(), "still ready");
    pollFor(f.driver, 2ms);
    checkEqual(Chip::receivedSize(), 0, "the ring is drained after it");
}

void testTheInjectedCommandQueueStallResetsTheChip() {
    clearAll();
    Fixture    f;
    auto const resets = Chip::hardResets;
    // A count of one is one stall, held until the watchdog answers it - not one poll pass (a 250 ms stall is ~1250
    // of them here). Nothing disarms it: the watchdog uses the count up.
    // The stalled request is the next one the queue hands to the bus: in flight from there on, its completion never
    // comes, and no resync clears it (the 5 ms soft one stands aside) - the watchdog counts that in-flight time.
    // The application away for a second first: the in-flight clock starts with the stalled request, not with the
    // last request before the gap.
    W5500Test::Clock::advance(1s);
    f.driver.faults().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    pollFor(f.driver, 1ms);
    check(f.driver.commandInProgress, "the stalled request is in flight");
    pollFor(f.driver, 248ms);
    checkEqual(f.driver.health().cmdQStalls, 0, "not before 250 ms in flight");
    checkEqual(f.driver.health().spiWedges, 0, "and not taken for a wedge the resync clears");
    pollFor(f.driver, 51ms);
    checkEqual(f.driver.health().cmdQStalls, 1, "the command-queue watchdog fired once");
    checkEqual(f.driver.health().chainStalls, 0, "before a chain watchdog");
    checkEqual(f.driver.health().rxStalls, 0, "or the receive batch's");
    checkEqual(f.driver.faults().fired, 1, "which used the one count up");
    check(!f.driver.faults().armed(Kvasir::Net::FaultKind::cmdQStall),
          "so the stall is over by itself");
    checkEqual(Chip::hardResets - resets, 1, "with a reset pulse");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "and the driver is back");
    pollFor(f.driver, 300ms);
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

// The stack's own first frames are SENDs too, and an armed send_ok_lost takes the first SEND there is. The cases that
// count SENDs start after them. When that is hangs on a random number (RFC 4862 section 5.4.2: the question for the
// link-local address waits up to 1 s), so this waits for the last of them: the first router solicitation, or the second
// announcement of the address, announceInterval (2 s) behind the link. The second solicitation comes slaacRsRetry (4 s)
// behind the first.
void pollPastTheStacksFirstFrames(Fixture& f) {
    auto const announced = W5500Test::Clock::now() + decltype(f.driver.stack.arp)::announceInterval;
    auto const& slaac    = f.driver.stack.slaac;
    for(int i = 0; i < 100 && (slaac.rsCount == 0 || W5500Test::Clock::now() < announced); ++i) {
        pollFor(f.driver, 100ms);
    }
    checkEqual(slaac.rsCount, 1, "the stack's own first frames are out");
    pollFor(f.driver, 100ms);
}

void testTheInjectedLostSendOkTimesOut() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    // A chain ends with its last SEND in flight; the next frame's chain is the one that looks for its end
    // (W5500_raw.hpp txCommitStaged). So the SEND whose completion is lost is this frame's.
    check(sendsMarkedFrame(f, 100), "a frame is sent");
    // A count of one is one SEND whose end never shows - not one look for it (the 20 ms wait is many of them).
    // Nothing disarms it: the deadline uses the count up.
    f.driver.faults().arm(Kvasir::Net::FaultKind::sendOkLost, 1);
    // Written into the chip behind the unconfirmed SEND, this one goes with it when the deadline drops both.
    check(!sendsMarkedFrame(f, 101), "the frame behind it is written, never sent");
    pollFor(f.driver, 40ms);
    checkEqual(f.driver.health().sendTimeouts, 1, "the send deadline fired once");
    checkEqual(f.driver.faults().fired, 1, "which used the one count up");
    check(!f.driver.faults().armed(Kvasir::Net::FaultKind::sendOkLost),
          "so the fault is over by itself");
    checkEqual(f.driver.health().chainStalls, 0, "before the chain watchdog");
    check(f.driver.ready(), "without a reset");
    check(sendsMarkedFrame(f, 102), "the next frame is sent");
    check(sendsMarkedFrame(f, 103), "and the one after it, the first one confirmed");
    pollFor(f.driver, 40ms);
    checkEqual(f.driver.health().sendTimeouts, 1, "without a second timeout");
}

void testAnArmedLostSendOkWaitsForAFrame() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    auto const sent = Chip::sent.size();
    f.driver.faults().arm(Kvasir::Net::FaultKind::sendOkLost, 1);
    pollFor(f.driver, 300ms);
    checkEqual(static_cast<long>(Chip::sent.size() - sent), 0, "nothing is sent");
    checkEqual(f.driver.health().sendTimeouts, 0, "so nothing is lost");
    check(f.driver.faults().armed(Kvasir::Net::FaultKind::sendOkLost),
          "and the count is still there");
    check(f.driver.ready(), "the idle driver is untouched");
    f.driver.faults().disarm();
}

// ---------------------------------------------------------------------------
// the command-queue watchdog counts only time a request was in flight
// ---------------------------------------------------------------------------
// The application's loop may stay away from poll() as long as it likes: a queue that holds work while nothing is on
// the bus waits for the driver, it has not stalled. Measured from the last command that retired, 6 s between two
// polls counted a stall and reset a healthy chip.

// Stages `count` frames of `size` bytes; true if every one was taken.
bool stageFrames(auto&       f,
                 int         count,
                 std::size_t size) {
    for(int i = 0; i < count; ++i) {
        auto packet = f.driver.stack.host.pool->allocate(size);
        if(!packet) { return false; }
        std::ranges::fill(packet.data(), static_cast<std::byte>(0x40 + i));
        if(!f.driver.stagePacket(std::move(packet))) { return false; }
    }
    return true;
}

// How often the chip sent the `i`th frame stageFrames() staged.
long timesSentStaged(int i) {
    auto const fill = static_cast<std::byte>(0x40 + i);
    return std::ranges::count_if(Chip::sent, [fill](auto const& frame) {
        return !frame.empty()
            && std::ranges::all_of(frame, [fill](std::byte b) { return b == fill; });
    });
}

// Bring-up's link wait queues its next PHYCFGR read behind a Yield on every pass.
void testAPollGapInTheLinkWaitIsNoStall() {
    clearAll();
    Chip::linkUp = false;
    Fixture f{false};
    pollFor(f.driver, 50ms);
    check(!f.driver.ready() && !f.driver.commandQ.empty() && !f.driver.commandInProgress,
          "the link wait leaves a read queued and nothing on the bus");
    auto const resets = Chip::hardResets;
    Chip::linkUp      = true;   // the cable is in by the time the application is back
    W5500Test::Clock::advance(6s);
    f.driver.poll();
    Spi::turn();
    checkEqual(f.driver.health().cmdQStalls,
               0,
               "6 s between two polls with work queued is no stall");
    checkEqual(Chip::hardResets - resets, 0, "  ... no reset pulse");
    (void)untilReady(f.driver, 100ms);
    check(f.driver.ready(), "  ... bring-up goes on where it stopped");
    checkEqual(f.driver.health().linkTimeouts, 0, "  ... with the link its read found");
    checkEqual(Chip::hardResets - resets, 0, "  ... and still no reset pulse");
}

// Four full frames are more than one pass's 1 ms budget: the rest of the transmit chain waits in the queue.
void testAPollGapInTheMiddleOfAChainIsNoStall() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    check(stageFrames(f, 4, 1514), "four full frames staged");
    f.driver.poll();
    check(f.driver.txBusy && !f.driver.commandQ.empty() && !f.driver.commandInProgress,
          "the budget cut the transmit chain short, its next steps queued, nothing on the bus");
    auto const resets = Chip::hardResets;
    W5500Test::Clock::advance(6s);
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.health().cmdQStalls,
               0,
               "6 s between two polls in the middle of a chain is no stall");
    checkEqual(f.driver.health().chainStalls, 0, "  ... nor a stalled chain");
    check(f.driver.ready(), "  ... still ready");
    checkEqual(Chip::hardResets - resets, 0, "  ... no reset pulse");
    for(int i = 0; i < 4; ++i) {
        checkEqual(timesSentStaged(i),
                   1,
                   "  ... and the chain sends frame " + std::to_string(i) + " once");
    }
}

// A request in flight when a pass ends, whose completion came while the application was away (the DMA interrupt):
// it was in flight for microseconds, not for the gap.
void testARequestThatCompletesWhileTheApplicationIsAwayIsNoStall() {
    clearAll();
    Fixture    f;
    auto const before = f.driver.stack.host.stats.framesReceived;
    Spi::loseNext     = 1;
    Chip::receive(frameForUs(60));
    f.driver.poll();
    check(Spi::lostPending() && f.driver.commandInProgress, "a pass ends with a request in flight");
    auto const resets = Chip::hardResets;
    W5500Test::Clock::advance(6s);
    Spi::completeLost();
    pollFor(f.driver, 2ms);
    checkEqual(f.driver.health().cmdQStalls, 0, "a completion that came in the gap is no stall");
    checkEqual(f.driver.health().spiWedges, 0, "  ... nor a wedge to resync");
    check(f.driver.ready(), "  ... still ready");
    checkEqual(Chip::hardResets - resets, 0, "  ... no reset pulse");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "  ... and the frame arrives once");
}

// Late completions: a request ends `ok`, but later than its wire time - up to just under the master's own timeout
// (2 ms), inside the driver's soft-resync bound. Twenty seeds, each placing three such requests at random positions
// in a workload of three received and three staged frames, each with its own delay. Nothing may tell the delay from
// a slow bus: every frame reaches the stack once and leaves whole once, the driver never hands a request over while
// one is pending nor one with CS high, and no recovery counter moves.
void testLateCompletionsChangeNothing() {
    for(std::uint32_t seed = 1; seed <= 20; ++seed) {
        clearAll();
        Fixture f;
        pollPastTheStacksFirstFrames(f);
        std::mt19937 rng{seed};
        auto         pick
          = [&](int below) { return static_cast<int>(rng() % static_cast<std::uint32_t>(below)); };
        auto const where  = " (seed " + std::to_string(seed) + ")";
        auto const before = f.driver.stack.host.stats.framesReceived;
        auto const health = f.driver.health();
        auto const resets = Chip::hardResets + Chip::softResets;
        check(stageFrames(f, 3, 60 + static_cast<std::size_t>(pick(1400))), "staged" + where);
        for(std::uint8_t i = 0; i < 3; ++i) {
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
        for(auto const end = W5500Test::Clock::now() + 30ms; W5500Test::Clock::now() < end;) {
            f.driver.poll();
            Spi::turn();
            W5500Test::Clock::advance(50us);
            if(late < 3 && Spi::loseNext == 0 && !Spi::lostPending()) {
                if(++late < 3) { arm(12); }
            }
        }
        checkEqual(late, 3, "three requests ended late" + where);
        Spi::loseNext = 0;
        checkEqual(static_cast<long>(f.driver.stack.host.stats.framesReceived - before),
                   3,
                   "each frame reached the stack once" + where);
        for(int i = 0; i < 3; ++i) {
            checkEqual(timesSentStaged(i),
                       1,
                       "staged frame " + std::to_string(i) + " left whole, once" + where);
        }
        checkEqual(Spi::submitsWhilePending,
                   0,
                   "no request handed over while one was pending" + where);
        check(!Spi::selectedOutsideRequest, "every request ran with CS low" + where);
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
        check(f.driver.ready() && Chip::hardResets + Chip::softResets == resets,
              "still ready, no chip reset" + where);
    }
}

// A request whose completion never comes during bring-up - no soft resync there, and a master whose turn() does not
// run - is the stall the watchdog is for: counted once, 250 ms of in-flight time after the request went out, and
// bring-up starts over by itself.
void testALostCompletionDuringBringUpIsOneStall() {
    clearAll();
    // A clock well past its start: "since the start" is no in-flight time.
    W5500Test::Clock::advance(1s);
    Spi::loseNext = 1;   // the very first transfer: MR.RST
    Fixture f{false};
    auto    stalledAt = W5500Test::Clock::now();
    for(int i = 0; i < 2000 && f.driver.health().cmdQStalls == 0; ++i) {
        W5500Test::Clock::advance(200us);
        stalledAt = W5500Test::Clock::now();
        f.driver.poll();
    }
    check(Spi::lostAt() != W5500Test::Clock::time_point{}, "the first request was lost");
    checkEqual(f.driver.health().cmdQStalls,
               1,
               "the lost completion is a command-queue stall, once");
    check(stalledAt - Spi::lostAt() > 249ms && stalledAt - Spi::lostAt() < 252ms,
          "  ... 250 ms of in-flight time after the request went out");
    checkEqual(Spi::staleCallbacks, 1, "  ... the bus reset failed the lost request");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "  ... bring-up starts over and comes up by itself");
    checkEqual(Chip::hardResets, 2, "  ... through a second reset pulse");
    pollFor(f.driver, 300ms);
    checkEqual(f.driver.health().cmdQStalls, 1, "  ... with no second stall behind it");
    checkEqual(f.driver.health().spiOverruns, 0, "  ... and the stale failure ignored");
}

// A stall in the middle of a chain the budget cut short is the queue's, not the chain's: the request that holds the
// chain's next steps is what stalled, and the bounds nest - the queue's answers before the chain's, whose clock
// started a pass earlier.
void testAStallInTheMiddleOfATransmitChainIsTheQueues() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    check(stageFrames(f, 4, 1514), "four full frames staged");
    f.driver.poll();
    check(f.driver.txBusy && !f.driver.commandQ.empty(), "the budget cut the transmit chain short");
    f.driver.faults().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    pollFor(f.driver, 300ms);
    checkEqual(f.driver.health().cmdQStalls, 1, "the stall is the command queue's");
    checkEqual(f.driver.health().chainStalls, 0, "  ... not the chain's it holds");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "  ... and the driver is back");
}

void testAStallInTheMiddleOfAReceiveBatchIsTheQueues() {
    clearAll();
    Fixture f;
    for(int i = 0; i < 8; ++i) { Chip::receive(frameForUs(1514)); }
    f.driver.poll();
    check(f.driver.rxBusy && !f.driver.commandQ.empty(), "the budget cut the receive batch short");
    f.driver.faults().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    pollFor(f.driver, 300ms);
    checkEqual(f.driver.health().cmdQStalls, 1, "the stall is the command queue's");
    checkEqual(f.driver.health().rxStalls, 0, "  ... not the batch's it holds");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "  ... and the driver is back");
}

// Polls bring-up until its first request is lost (Spi::loseNext set before), the master's turn() never run.
bool untilARequestIsLost(Fixture& f) {
    for(int i = 0; i < 100 && !Spi::lostPending(); ++i) {
        f.driver.poll();
        W5500Test::Clock::advance(200us);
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
    auto const resets = Chip::hardResets;
    W5500Test::Clock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().cmdQStalls, 1, "the first pass back counts the stall");
    checkEqual(Chip::hardResets - resets, 1, "  ... and pulses the reset at once");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "  ... bring-up comes up by itself");
    checkEqual(f.driver.health().cmdQStalls, 1, "  ... with no second stall behind it");
}

// Running, the same request is the soft resync's at the first pass back: no queue stall, no chip reset.
void testALostCompletionAcrossAPollGapWhileRunningIsResyncedAtTheFirstPassBack() {
    clearAll();
    Fixture    f;
    auto const before = f.driver.stack.host.stats.framesReceived;
    Chip::receive(frameForUs(60));
    Spi::loseNext = 1;
    f.driver.poll();
    check(Spi::lostPending() && f.driver.commandInProgress, "a pass ends with a request lost");
    auto const resets = Chip::hardResets;
    W5500Test::Clock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().spiWedges, 1, "the first pass back resyncs");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... before the queue watchdog");
    pollFor(f.driver, 2ms);
    check(f.driver.ready(), "  ... still ready");
    checkEqual(Chip::hardResets - resets, 0, "  ... no reset pulse");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "  ... and the frame is read again and arrives once");
}

// The deadline is past 250 ms of in-flight time, not at it: a pass that finds the request in flight exactly that long
// counts nothing, the next one does.
void testAPassAtExactlyTheQueueDeadlineCountsNoStall() {
    clearAll();
    Spi::loseNext = 1;
    Fixture f{false};
    check(untilARequestIsLost(f), "bring-up's first request is lost");
    // The driver stamped the request with the now() just before submit(); poll()'s own now() adds 50 ns.
    W5500Test::Clock::current = Spi::submittedAt() + 250ms - 50ns;
    f.driver.poll();
    checkEqual(f.driver.health().cmdQStalls, 0, "exactly 250 ms in flight is no stall yet");
    W5500Test::Clock::advance(1us);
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
        W5500Test::Clock::advance(5ms);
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
    pollFor(f.driver, 1ms);
    check(f.driver.commandInProgress, "the stalled request is in flight");
    W5500Test::Clock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().cmdQStalls, 1, "the first pass back counts the stall");
    checkEqual(f.driver.health().spiWedges, 0, "  ... not taken for a wedge the resync clears");
    checkEqual(f.driver.faults().fired, 1, "  ... which used the one count up");
    (void)untilReady(f.driver, 1s);
    check(f.driver.ready(), "  ... and the driver is back by itself");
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
// look has found, `parts` of it left: a register access is two (header, then data), a register write one.
bool untilAPassEndsOnTheWire(Fixture& f,
                             int      parts) {
    for(int i = 0; i < 200; ++i) {
        f.driver.poll();
        if(Spi::onWire() && Spi::partsLeft() == parts && f.driver.commandInProgress) {
            return true;
        }
        Spi::turn();
        W5500Test::Clock::advance(200us);
    }
    return false;
}

// The application's turn() right after a pass finds the header part's end; the data part ends while the application
// is away. The driver's look finds that end before anything judges, so 6 s of gap are no time in flight.
void testOnALookingMasterARequestThatEndedInAGapIsNoStall() {
    clearAll();
    Spi::foundByLook = true;
    Fixture f;
    check(f.driver.ready(), "bring-up comes up on a master that finds ends by looking");
    auto const before = f.driver.stack.host.stats.framesReceived;
    auto const resets = Chip::hardResets;
    Chip::receive(frameForUs(60));
    check(untilAPassEndsOnTheWire(f, 2),
          "a pass ends with a register access on the wire, neither part found");
    Spi::turn();
    check(Spi::onWire() && Spi::partsLeft() == 1,
          "  ... the application's turn() found the header's end");
    W5500Test::Clock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().spiWedges,
               0,
               "the first pass back finds the end: no wedge to resync");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... nor a queue stall");
    pollFor(f.driver, 50ms);
    check(f.driver.ready(), "  ... still ready");
    checkEqual(Chip::hardResets - resets, 0, "  ... no reset pulse");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and no resync after it");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "  ... the frame arrives once");
}

// The header part ended in the gap: the look that finds it puts the data part on the bus, which is in flight from
// that look on - not since the request went out, before the gap.
void testOnALookingMasterADataPartStartedByTheLookIsInFlightFromThere() {
    clearAll();
    Spi::foundByLook = true;
    Fixture    f;
    auto const before = f.driver.stack.host.stats.framesReceived;
    auto const resets = Chip::hardResets;
    Chip::receive(frameForUs(60));
    check(untilAPassEndsOnTheWire(f, 2),
          "a pass ends with a register access on the wire, neither part found");
    W5500Test::Clock::advance(6s);
    f.driver.poll();
    check(Spi::onWire() && Spi::partsLeft() == 1 && f.driver.commandInProgress,
          "the first pass back found the header's end, the data part is on the bus");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and is not resynced as 6 s in flight");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... nor counted as a queue stall");
    pollFor(f.driver, 50ms);
    check(f.driver.ready(), "  ... still ready");
    checkEqual(Chip::hardResets - resets, 0, "  ... no reset pulse");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and no resync after it");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "  ... the frame arrives once");
}

// The gap ends with the application's turn(), not with a pass: its look finds the header part's end and puts the data
// part on the bus, and the pass right behind it comes before that part is over. The data part is in flight from that
// turn() - nobody could have seen the header end before it - not since the request went out, before the gap: the
// driver's own look finds nothing, the look it did not see moved the request on all the same.
void testOnALookingMasterADataPartTheApplicationsTurnStartedIsInFlightFromThere() {
    clearAll();
    Spi::foundByLook = true;
    Fixture    f;
    auto const before = f.driver.stack.host.stats.framesReceived;
    auto const resets = Chip::hardResets;
    Chip::receive(frameForUs(60));
    check(untilAPassEndsOnTheWire(f, 2),
          "a pass ends with a register access on the wire, neither part found");
    W5500Test::Clock::advance(6s);
    Spi::turn();
    check(
      Spi::onWire() && Spi::partsLeft() == 1,
      "the application's turn() after the gap found the header's end, the data part is on the bus");
    f.driver.poll();
    check(Spi::onWire() && Spi::partsLeft() == 1 && f.driver.commandInProgress,
          "  ... still on the wire through the pass right behind it");
    checkEqual(f.driver.health().spiWedges, 0, "  ... which does not resync it as 6 s in flight");
    checkEqual(f.driver.health().cmdQStalls, 0, "  ... nor count a queue stall");
    pollFor(f.driver, 50ms);
    check(f.driver.ready(), "  ... still ready");
    checkEqual(Chip::hardResets - resets, 0, "  ... no reset pulse");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and no resync after it");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "  ... the frame arrives once");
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
    Chip::receive(frameForUs(60));
    auto resyncedAt = W5500Test::Clock::now();
    for(int i = 0; i < 200 && f.driver.health().spiWedges == 0; ++i) {
        f.driver.poll();
        resyncedAt = W5500Test::Clock::current;
        Spi::turn();
        W5500Test::Clock::advance(200us);
    }
    check(Spi::loseDataPartNext == 0 && Spi::dataPartAt() != W5500Test::Clock::time_point{},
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

// The master pauses behind the octet with SEND for longer than the frame takes on the wire: the frame is out before
// anything else arrives. Nothing the driver sends behind the SEND may take that away.
void testAFrameOutBeforeItsRequestEndsIsSeen() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    for(std::size_t size = 100; size < 150; ++size) {
        check(sendsMarkedFrame(f, size), "a frame goes out within 2 ms");
    }
    checkEqual(f.driver.health().sendTimeouts, 0, "every end is seen");
}

// Sn_TX_RD climbs while the frame goes out, and between the two octets of a read: no value on the way, and no two
// halves of different ones, is the end.
void testATornReadPointerOnItsWayIsNotTheEnd() {
    clearAll();
    Chip::pointerAfterOpen = 65536 - 6000;   // over the pointer's 16 bits on the way
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    for(auto const step : std::to_array<std::uint16_t>({1, 7, 100, 255, 256, 257, 700})) {
        Chip::txRdStep = step;
        for(std::size_t const size : {60U, 255U, 256U, 257U, 700U, 1514U}) {
            check(stageFrames(f, 3, size), "three frames staged");
            Chip::sent.clear();
            pollFor(f.driver, 10ms);
            for(int i = 0; i < 3; ++i) {
                checkEqual(timesSentStaged(i), 1, "each goes out, alone");
            }
        }
    }
    checkEqual(Chip::earlySends, 0, "no SEND before the pointer is at its end");
    checkEqual(f.driver.health().sendTimeouts, 0, "  ... which every wait finds");
}

// What a frame costs the bus: its data, the look that finds the one before it out, Sn_TX_WR, SEND. An access costs
// several times its octets' time on the wire, so one more is a price on every frame.
void testAFrameCostsFourRequests() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    // The least of a few passes: a periodic look at the link or the socket falls into some of them.
    auto const ofAPass = [&f](int count) {
        auto least = std::numeric_limits<int>::max();
        for(int i = 0; i < 8; ++i) {
            check(stageFrames(f, count, 500), "frames staged");
            auto const requests = Spi::requests;
            auto const sent     = Chip::sent.size();
            f.driver.poll();
            checkEqual(static_cast<long>(Chip::sent.size() - sent), count, "all sent in one pass");
            least = std::min(least, Spi::requests - requests);
        }
        return least;
    };
    auto const one = ofAPass(1);
    checkEqual(ofAPass(4) - one, 3 * 4, "three frames more are four requests each");
}

// The queue's 1 ms ends with a SEND still queued, and the application stays away: that SEND goes out when it is back,
// and the wait for its end begins there. A late completion moves the cut over the chain's steps.
void testASendThatWaitedInTheQueueIsNoTimeout() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    Chip::wireTimePerOctet = 80ns;
    auto const timesSent   = [](std::size_t size) {
        return std::ranges::count(Chip::sent, std::vector<std::byte>(size, std::byte{0x40}));
    };
    int waited = 0;
    for(auto late = 500us; late < 800us; late += 1us) {
        Chip::sent.clear();
        check(stageFrames(f, 1, 1514) && stageFrames(f, 1, 60), "two frames staged");
        Spi::lateBy   = late;
        Spi::loseNext = 1;
        for(int i = 0; i < 20 && Chip::sent.empty(); ++i) {
            f.driver.poll();
            if(f.driver.sendInflight_ && f.driver.txLen == 1514 && Chip::sent.empty()) {
                ++waited;
                W5500Test::Clock::advance(30ms);
            }
            Spi::turn();
        }
        pollFor(f.driver, 5ms);
        checkEqual(timesSent(1514), 1, "the frame whose SEND waited goes out");
        checkEqual(timesSent(60), 1, "  ... and the one behind it");
    }
    std::printf("  (%d SENDs waited 30 ms in the queue)\n", waited);
    check(waited != 0, "a SEND waited in the queue");
    checkEqual(f.driver.health().sendTimeouts, 0, "none of them is a lost one");
}

// A bus fault while a frame is going out: the resync forgets the SEND, the chip does not. The next SEND waits for
// Sn_TX_RD to get to its end, or the chip sends that frame's octets again, in one frame with the new ones.
void testAResyncWhileAFrameIsGoingOutDoesNotSendIntoIt() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    Chip::wireTimePerOctet = 80ns;
    int const places = 24;   // the requests of the chain, and a few of the receive turns behind it
    for(int place = 0; place < places; ++place) {
        pollFor(f.driver, 30ms);   // the SEND before it is no measure for the one that fails
        check(stageFrames(f, 1, 1514) && stageFrames(f, 3, 60), "four frames staged");
        Spi::faultAfter  = place;
        Spi::overrunNext = 1;
        for(int i = 0; i < 200; ++i) {
            f.driver.poll();
            Spi::turn();
            W5500Test::Clock::advance(10us);
        }
    }
    checkEqual(f.driver.health().spiWedges, places, "a resync each");
    checkEqual(Chip::earlySends, 0, "no SEND goes into a frame still going out");
    checkEqual(f.driver.health().sendTimeouts, 0, "  ... and none waits for its deadline");
    check(sendsMarkedFrame(f, 100), "  ... and the chip goes on");
}

// A frame from the wire every ms, `eachMs` called with it, for `span` or until that says false: the longest time none
// reached the stack.
template<typename F>
std::chrono::microseconds longestReceiveGap(Driver&                   driver,
                                            std::chrono::microseconds span,
                                            F&&                       eachMs) {
    auto const& received = driver.stack.host.stats.framesReceived;
    auto const  end      = W5500Test::Clock::now() + span;
    auto        seen     = received;
    auto        arrival  = W5500Test::Clock::now();
    auto        last     = arrival;
    auto        longest  = W5500Test::Clock::duration{};
    while(W5500Test::Clock::now() < end) {
        if(W5500Test::Clock::now() >= arrival) {
            if(!eachMs()) { break; }
            Chip::receive(frameForUs(60));
            arrival += 1ms;
        }
        driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(200us);
        if(received != seen) {
            seen = received;
            last = W5500Test::Clock::now();
        }
        longest = std::max(longest, W5500Test::Clock::now() - last);
    }
    return std::chrono::duration_cast<std::chrono::microseconds>(longest);
}

// ... and a chip that never gets there holds nothing up for longer than a lost SEND does, what arrives not at all.
void testAResyncWaitsNoLongerThanALostSend() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    Chip::outAfterLooks = std::numeric_limits<int>::max();
    check(sendsMarkedFrame(f, 100), "a frame that never ends");
    Spi::overrunNext = 1;
    pollFor(f.driver, 1ms);
    checkEqual(f.driver.health().spiWedges, 1, "a resync");
    auto const sent = Chip::sent.size();
    check(stageFrames(f, 1, 60), "a frame staged");
    auto const gap = longestReceiveGap(f.driver, 15ms, [] { return true; });
    std::printf("  (longest receive gap in the wait: %lld us)\n",
                static_cast<long long>(gap.count()));
    check(gap < 3ms, "what arrives meanwhile reaches the stack");
    checkEqual(static_cast<long>(Chip::sent.size() - sent), 0, "15 ms later it still waits");
    pollFor(f.driver, 10ms);
    checkEqual(static_cast<long>(Chip::sent.size() - sent), 1, "25 ms later it is sent");
    check(f.driver.ready(), "  ... without a chip reset");
}

// A frame whose end does not come within the deadline - its SEND never reached the chip, or the chip got it and stands
// still - and one that a bus fault cut off between Sn_TX_WR and its SEND: its octets lie in front of the next frame's.
// Every frame leaves alone all the same.
void testWhatADeadlineLeftBehindDoesNotGoOutWithTheNextFrame() {
    auto const longest = [](std::size_t from) {
        std::size_t octets = 0;
        for(auto i = from; i < Chip::sent.size(); ++i) {
            octets = std::max(octets, Chip::sent[i].size());
        }
        return static_cast<long>(octets);
    };
    auto const goesOn = [&](Fixture& f, std::string const& how, std::size_t from) {
        bool out = false;
        for(int i = 0; !out && i < 4; ++i) {
            out = sendsMarkedFrame(f, 100);
            pollFor(f.driver, 25ms);
        }
        check(out, how + ": a later frame goes out as it is");
        checkEqual(longest(from), 100, how + ":   ... and none in one with another");
        checkEqual(f.driver.health().chainStalls, 0, how + ":   ... without a chip reset");
    };
    for(bool const lost : {true, false}) {
        clearAll();
        Fixture f;
        pollPastTheStacksFirstFrames(f);
        auto const from = Chip::sent.size();
        if(lost) {
            Chip::lostSends = 1;
        } else {
            Chip::outAfterLooks = std::numeric_limits<int>::max();
        }
        check(stageFrames(f, 1, 60), "a frame staged");
        pollFor(f.driver, 2ms);
        Chip::outAfterLooks = 0;
        goesOn(f, lost ? "a SEND the chip never got" : "a frame that never ends", from);
    }
    for(int place = 0; place < 8; ++place) {
        clearAll();
        Fixture f;
        pollPastTheStacksFirstFrames(f);
        auto const from = Chip::sent.size();
        check(stageFrames(f, 1, 60), "a frame staged");
        Spi::faultAfter  = place;
        Spi::overrunNext = 1;
        pollFor(f.driver, 1ms);
        goesOn(f, "a bus fault at request " + std::to_string(place), from);
    }
}

// ... and a frame that gets out just as its deadline ends, between the octets of the read that looks for it
// (Sn_TX_FSR comes before Sn_TX_RD): nothing is left to send, so no SEND is given for it.
void testAFrameThatGetsOutAtItsDeadlineIsNotSentAgain() {
    struct Result {
        int  looks{};   // at the second SEND behind the resync
        long empty{};   // SENDs with nothing to send
        bool out{};
    };

    auto const run = [](int outAfter) {
        clearAll();
        Fixture f;
        pollPastTheStacksFirstFrames(f);
        Chip::looks         = 0;
        Chip::outAfterLooks = outAfter;
        check(stageFrames(f, 1, 60), "a frame staged");
        pollFor(f.driver, 1ms);
        Chip::outAfterLooks = 0;   // every later one is out at once
        Spi::overrunNext    = 1;
        auto const from     = Chip::sent.size();
        check(stageFrames(f, 1, 100), "a frame behind it");
        for(int i = 0; i < 4000 && Chip::sent.size() == from; ++i) {
            f.driver.poll();
            Spi::turn();
            W5500Test::Clock::advance(10us);
        }
        Result result{.looks = Chip::looks};
        pollFor(f.driver, 60ms);
        for(auto i = from; i < Chip::sent.size(); ++i) {
            result.empty += Chip::sent[i].empty() ? 1 : 0;
            result.out = result.out || Chip::sent[i].size() == 100;
        }
        return result;
    };
    int const atDeadline = run(std::numeric_limits<int>::max()).looks;
    check(atDeadline > 10, "the wait is looks at the chip");
    std::printf("  (%d looks up to the deadline)\n", atDeadline);
    long empty = 0;
    int  out   = 0;
    for(int outAfter = atDeadline - 6; outAfter < atDeadline + 6; ++outAfter) {
        auto const result = run(outAfter);
        empty += result.empty;
        out += result.out ? 1 : 0;
    }
    checkEqual(
      empty,
      0,
      "a frame that gets out at any look around its deadline: no SEND with nothing to send");
    checkEqual(out, 12, "  ... and the one behind it goes out alone");
}

// Bus faults that go on, less than that deadline apart, the first of them at any request of a chain. Between Sn_TX_WR
// and its SEND it leaves the chip octets nobody sends: the wait for them ends all the same, and frames go out between
// the faults.
void testBusFaultsThatGoOnDoNotStopTheSending() {
    std::size_t least = 20;
    for(int place = 0; place < 8; ++place) {
        clearAll();
        Fixture f;
        pollPastTheStacksFirstFrames(f);
        check(stageFrames(f, 1, 60), "a frame staged");
        Spi::faultAfter  = place;
        Spi::overrunNext = 1;
        pollFor(f.driver, 1ms);
        auto const sent = Chip::sent.size();
        for(int i = 0; i < 20; ++i) {
            (void)stageFrames(f, 1, 60);
            Spi::overrunNext = 1;
            pollFor(f.driver, 10ms);
        }
        checkEqual(f.driver.health().spiWedges, 21, "a resync every 10 ms");
        checkEqual(f.driver.health().sendTimeouts, 0, "  ... no frame timed out");
        check(f.driver.ready() && f.driver.healthy(), "  ... and the driver stays healthy");
        least = std::min(least, Chip::sent.size() - sent);
    }
    std::printf("  (at least %zu frames out of 20 between the faults)\n", least);
    check(least >= 15, "frames go out whichever request the first fault took");
}

// One bus fault, at every request from the first of a bring-up (cold and warm) to well behind the first frames: frames
// go out afterwards, also when the resync came before the driver ever sent one.
void testABusFaultAnywhereUpToTheFirstFramesIsRecoveredFrom() {
    for(bool const warm : {false, true}) {
        int stuck    = 0;
        int resynced = 0;
        int restarts = 0;
        for(int place = 0; place < 150; ++place) {
            clearAll();
            if(warm) { Fixture before{}; }
            Fixture f{false};
            if(warm) { f.driver.startWarm(); }
            auto const resets = Chip::hardResets;
            Spi::faultAfter   = place;
            Spi::overrunNext  = 1;
            (void)untilReady(f.driver, 2s);
            // the fault may take the first frame, and leave octets that go out before the second
            bool out = sendsMarkedFrame(f, 100);
            for(std::size_t size = 101; !out && size < 103; ++size) {
                pollFor(f.driver, 25ms);
                out = sendsMarkedFrame(f, size);
            }
            stuck += out ? 0 : 1;
            resynced += f.driver.health().spiWedges != 0 ? 1 : 0;
            restarts += Chip::hardResets - resets > (warm ? 0 : 1) ? 1 : 0;
        }
        std::string const how{warm ? "warm" : "cold"};
        std::printf("  (%s: %d bring-ups started over, %d resyncs)\n",
                    how.c_str(),
                    restarts,
                    resynced);
        checkEqual(stuck, 0, how + ": frames go out whichever request failed");
        check(restarts > 5 && resynced > 5, how + ":   ... of the bring-up and behind it");
    }
}

// What becomes of a bus fault in a receive batch: `frames` in the ring, the batch a due turn (all the ring holds) or an
// ordinary one, the fault at the `place`-th request (`wedge`: step) from there, `again` as the driver has resynced.
struct ABrokenBatch {
    long          came{};     // of the frames, all told
    long          handed{};   // ... before the resync
    long          unread{};   // octets left in the ring
    long          behind{};   // of three frames that arrive later
    std::uint32_t resyncs{};
    std::uint32_t flushes{};
    int           resets{};
};

template<typename Again>
ABrokenBatch aBatchBrokenAt(int   place,
                            int   frames,
                            bool  due,
                            bool  wedge,
                            Again again) {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    auto const resets = Chip::hardResets;
    auto const read = [&f] { return static_cast<long>(f.driver.stack.host.stats.framesReceived); };
    auto const at   = read();
    if(due) { W5500Test::Clock::advance(2 * Driver::rxTurnInterval); }   // the application was away
    for(int i = 0; i < frames; ++i) { (void)Chip::receive(frameForUs(60)); }
    if(wedge) {
        f.driver.faults().arm(Kvasir::Net::FaultKind::spiWedge,
                              1,
                              static_cast<std::uint32_t>(place));
    } else {
        Spi::faultAfter  = place;
        Spi::overrunNext = 1;
    }
    ABrokenBatch is{};
    auto const   end = W5500Test::Clock::now() + 60ms;
    while(W5500Test::Clock::now() < end) {
        if(f.driver.health().spiWedges == 0) { is.handed = read() - at; }
        f.driver.poll();
        if(f.driver.health().spiWedges == 1) { again(); }
        Spi::turn();
        W5500Test::Clock::advance(100us);
    }
    Spi::perRequest = {};
    is.came         = read() - at;
    is.unread       = static_cast<long>(Chip::receivedSize());
    f.driver.faults().disarm();
    auto const behind = read();
    for(int i = 0; i < 3; ++i) { (void)Chip::receive(frameForUs(60)); }
    pollFor(f.driver, 5ms);
    is.behind  = read() - behind;
    is.resyncs = f.driver.health().spiWedges;
    is.flushes = f.driver.health().forcedFlushes;
    is.resets  = Chip::hardResets - resets;
    return is;
}

// The chip is told what was read at the end of a batch only. A fault in front of that dropped the write with the rest
// of the chain, and the next batch handed the same frames over again: a datagram answered twice, in a due turn as many
// as the ring holds.
void testABusFaultInABatchHandsNoFrameOverTwice() {
    for(bool const due : {false, true}) {
        for(bool const wedge : {false, true}) {
            int const   frames = due ? 20 : 8;
            std::string how{due ? "a due turn" : "an ordinary batch"};
            how += wedge ? ", a wedged bus" : ", a failed request";
            long most    = 0;
            int  met     = 0;
            int  wrong   = 0;
            int  unclean = 0;
            // past the end of the batch: from there on nothing was handed over without the chip knowing
            for(int place = 0; place < frames * (wedge ? 10 : 2) + 12; ++place) {
                auto const is = aBatchBrokenAt(place, frames, due, wedge, [] {});
                met += is.handed > 0 && is.handed < frames ? 1 : 0;
                most = std::max(most, is.came - frames);
                wrong += is.came != frames || is.behind != 3 ? 1 : 0;
                unclean
                  += is.unread != 0 || is.resyncs != 1 || is.flushes != 0 || is.resets != 0 ? 1 : 0;
            }
            check(met >= frames, how + ": " + std::to_string(met) + " places in the middle of it");
            checkEqual(wrong,
                       0,
                       "  ... every frame comes once (at most " + std::to_string(most) + " twice)");
            checkEqual(unclean,
                       0,
                       "  ... by one resync, the ring read to its end, nothing flushed, no reset");
        }
    }
}

// A batch that ended told the chip itself: a resync behind it has nothing to write.
void testAResyncBehindABatchWritesNothing() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    check(!f.driver.rxBusy && f.driver.commandQ.empty(), "no batch under way");
    f.driver.rxConsumed = 62;   // as a batch leaves it, until the next one begins
    f.driver.resync();
    check(!f.driver.rxBusy && f.driver.commandQ.empty(), "  ... a resync gives nothing back");
}

// The write goes over two passes where the bus is slow, and no batch begins between them.
void testABatchWaitsForTheWriteBehindAFault() {
    int met   = 0;
    int wrong = 0;
    for(int place = 0; place < 2 * 8; ++place) {
        auto const is = aBatchBrokenAt(place, 8, false, false, [] { Spi::perRequest = 600us; });
        met += is.handed > 0 ? 1 : 0;
        wrong += is.came != 8 || is.behind != 3 || is.unread != 0 || is.resyncs != 1
                  || is.flushes != 0 || is.resets != 0
                 ? 1
                 : 0;
    }
    check(met > 8,
          "a write behind a fault that takes two passes: " + std::to_string(met) + " times");
    checkEqual(wrong, 0, "  ... every frame comes once, nothing flushed, no reset");
}

// The write that tells the chip may fail as well, or the RECV behind it, once or ten times: every resync
// does both again.
// A new pointer the chip was not told of is the worst of it: with a size that is still the old one the next batch would
// read past the last record, and drop what it finds there.
void testAFaultInTheWriteBehindAFaultIsMadeGood() {
    for(bool const atRecv : {false, true}) {
        for(int const second : {0, 1}) {
            for(int const times : {1, 10}) {
                std::string how{second == 0 ? "the pointer's write" : "its RECV"};
                how
                  += times == 1 ? " fails behind a fault" : " and the nine requests behind it fail";
                how += atRecv ? ", the size moves at RECV" : ", the size moves at once";
                int met     = 0;
                int wrong   = 0;
                int unclean = 0;
                for(int place = 0; place < 2 * 8 + 4; ++place) {
                    bool       armed = false;
                    auto const is    = aBatchBrokenAt(place, 8, false, false, [&] {
                        if(armed) { return; }
                        armed                = true;
                        Chip::rsrMovesAtRecv = atRecv;
                        Spi::faultAfter      = second;
                        Spi::refuseNext      = times;
                    });
                    met += is.handed > 0 && is.resyncs == 1U + static_cast<unsigned>(times) ? 1 : 0;
                    wrong += is.came != 8 || is.behind != 3 ? 1 : 0;
                    unclean += is.unread != 0 || is.flushes != 0 || is.resets != 0 ? 1 : 0;
                }
                check(met > 8, how + ": " + std::to_string(met) + " times");
                checkEqual(wrong, 0, "  ... every frame comes once, the next ones too");
                checkEqual(unclean, 0, "  ... the ring read to its end, nothing flushed, no reset");
            }
        }
    }
}

// What a batch read before a reset says nothing of the ring behind it: the pointer it stood at is not written there.
void testAFaultBehindAResetWritesNoOldReadPointer() {
    for(bool const sendsFirst : {false, true}) {
        std::string const how{sendsFirst ? "the first frame out" : "the first look at the ring"};
        int               wrong = 0;
        int               met   = 0;
        for(int place = 0; place < 4; ++place) {
            clearAll();
            Fixture f;
            pollPastTheStacksFirstFrames(f);
            for(int i = 0; i < 8; ++i) { (void)Chip::receive(frameForUs(60)); }
            Spi::perRequest = 150us;   // the queue's 1 ms ends in the middle of the batch
            for(int i = 0; i < 5 && !(f.driver.rxBusy && f.driver.rxConsumed != 0); ++i) {
                f.driver.poll();
            }
            Spi::perRequest = {};
            met += f.driver.rxBusy && f.driver.rxConsumed != 0 ? 1 : 0;
            f.driver.ready_ = false;
            f.driver.hw     = Driver::HwState::reset;
            (void)untilReady(f.driver, 2s);
            auto const at = f.driver.stack.host.stats.framesReceived;
            if(sendsFirst) { (void)stageFrames(f, 1, 60); }
            for(int i = 0; i < 3; ++i) { (void)Chip::receive(frameForUs(60)); }
            Spi::faultAfter  = place;
            Spi::overrunNext = 1;
            pollFor(f.driver, 40ms);
            wrong += f.driver.stack.host.stats.framesReceived - at != 3
                      || f.driver.health().forcedFlushes != 0 || Chip::receivedSize() != 0
                     ? 1
                     : 0;
        }
        checkEqual(met, 4, "a reset in the middle of a batch");
        checkEqual(wrong,
                   0,
                   "  ... a fault behind it in " + how + ": what arrived comes, each once");
    }
}

// A transmitter that stopped: the chip takes every SEND and Sn_TX_RD never moves again. Frames still arrive, so the
// stack's silent-link watch has nothing to say; the read pointer stands where it was a second and more ago, and the
// chip is brought up anew, and counted. Up to then the stack hears the wire, once in every deadline at
// least, however many frames wait to be sent.
void testATransmitterThatStoppedResetsTheChip() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    auto const resets   = Chip::hardResets;
    Chip::outAfterLooks = std::numeric_limits<int>::max();
    auto const gap      = longestReceiveGap(f.driver, 2s, [&] {
        (void)stageFrames(f, 4, 1514);
        return Chip::hardResets == resets;
    });
    std::printf("  (longest receive gap up to the reset: %lld us)\n",
                static_cast<long long>(gap.count()));
    checkEqual(Chip::hardResets - resets,
               1,
               "the chip is reset once its transmitter stood for a second");
    checkEqual(f.driver.health().chainStalls, 1, "  ... which is counted");
    check(!f.driver.healthy(), "  ... and no driver in health");
    check(gap < 25ms, "  ... and what arrived up to then reached the stack");
    Chip::outAfterLooks = 0;
    (void)untilReady(f.driver, 100ms);
    check(f.driver.ready() && sendsMarkedFrame(f, 100), "and comes up again: frames go out");

    Chip::outAfterLooks = std::numeric_limits<int>::max();
    Chip::txBufferFull  = true;
    check(stageFrames(f, 4, 60), "four frames staged, the first of them never sent");
    pollFor(f.driver, 600ms);
    checkEqual(Chip::hardResets - resets, 1, "a memory without room for 600 ms is no reason");
    Chip::outAfterLooks = 0;
    Chip::txBufferFull  = false;
    check(sendsMarkedFrame(f, 101), "  ... frames go out again");

    // Sn_TX_FSR is asked behind a resync only; the pointers say that all is out.
    auto const stalls  = f.driver.health().chainStalls;
    Chip::txBufferFull = true;
    check(stageFrames(f, 1, 60), "a frame staged");
    Spi::overrunNext = 1;
    pollFor(f.driver, 900ms);
    checkEqual(Chip::hardResets - resets,
               1,
               "a memory that reads full behind a resync: 900 ms are no reason");
    pollFor(f.driver, 200ms);
    checkEqual(Chip::hardResets - resets, 2, "  ... a second is");
    checkEqual(f.driver.health().chainStalls - stalls, 1, "  ... which is counted");
    Chip::txBufferFull = false;
    (void)untilReady(f.driver, 100ms);
    check(sendsMarkedFrame(f, 102), "  ... and frames go out again");
}

// ... with bus faults going on the whole time as well: none of them begins the wait for the full memory anew.
void testAStoppedTransmitterIsFoundThroughBusFaults() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    auto const resets   = Chip::hardResets;
    Chip::outAfterLooks = std::numeric_limits<int>::max();
    for(int i = 0; i < 300 && Chip::hardResets == resets; ++i) {
        (void)stageFrames(f, 4, 1514);
        Spi::overrunNext = 1;
        pollFor(f.driver, 10ms);
    }
    checkEqual(Chip::hardResets - resets,
               1,
               "the chip is reset within 3 s, a bus fault every 10 ms");
    checkEqual(f.driver.health().chainStalls, 1, "  ... for its transmitter");
}

// The chip's read pointer of the socket the driver sends on.
std::uint16_t readPointer() { return Chip::word(Chip::sockets[0], Chip::snTxRd); }

// ... and with so little to send that the memory takes hours to fill: two SENDs that did not move the read pointer.
void testAStoppedTransmitterIsFoundWithLittleToSend() {
    for(auto const interval : {100ms, 1000ms, 10000ms}) {
        clearAll();
        Fixture f;
        pollPastTheStacksFirstFrames(f);
        auto const resets   = Chip::hardResets;
        auto const start    = W5500Test::Clock::now();
        Chip::outAfterLooks = std::numeric_limits<int>::max();
        for(int i = 0; i < 20 && Chip::hardResets == resets; ++i) {
            (void)stageFrames(f, 1, 60);
            // Up to the reset and no further: what the stack says on the new link finds a transmitter that runs again.
            for(std::chrono::microseconds left = interval;
                left.count() > 0 && Chip::hardResets == resets;
                left -= 200us)
            {
                pollFor(f.driver, 200us);
            }
        }
        auto const took
          = std::chrono::duration_cast<std::chrono::milliseconds>(W5500Test::Clock::now() - start);
        std::string const how = "a frame every " + std::to_string(interval.count()) + " ms";
        std::printf("  (%s: %lld ms)\n", how.c_str(), static_cast<long long>(took.count()));
        checkEqual(Chip::hardResets - resets, 1, how + ": the chip is reset");
        check(took >= 1s && took <= std::max(1200ms, 3 * interval + 200ms),
              how + ":   ... after a second or four frames");
        checkEqual(f.driver.health().chainStalls, 1, how + ":   ... which is counted");
        Chip::outAfterLooks = 0;
        (void)untilReady(f.driver, 5s);
        check(sendsMarkedFrame(f, 100), how + ":   ... and frames go out again");
    }
}

// A chip that stays stopped gets its second again after each bring-up.
void testAChipThatStaysStoppedGetsItsSecondAfterEveryReset() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    Chip::outAfterLooks = std::numeric_limits<int>::max();
    for(int round = 0; round < 4; ++round) {
        (void)untilReady(f.driver, 5s);
        auto const resets = Chip::hardResets;
        auto const start  = W5500Test::Clock::now();
        while(Chip::hardResets == resets && W5500Test::Clock::now() - start < 5s) {
            (void)stageFrames(f, 1, 60);
            pollFor(f.driver, 50ms);
        }
        check(Chip::hardResets != resets, "a stopped transmitter: reset");
        check(W5500Test::Clock::now() - start > 1s, "  ... not before a second of it");
    }
}

// What is no stopped transmitter: one that stands still for less than a second, a wire so slow that every frame times
// out (the pointer moves), and two lost ends a whole turn of the 16-bit pointer apart, frames out between them.
void testATransmitterThatMovesIsNotReset() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    auto const resets   = Chip::hardResets;
    Chip::outAfterLooks = std::numeric_limits<int>::max();
    for(int i = 0; i < 6; ++i) {
        (void)stageFrames(f, 1, 60);
        pollFor(f.driver, 100ms);
    }
    Chip::outAfterLooks = 0;
    auto timeouts       = f.driver.health().sendTimeouts;
    check(timeouts >= 2, "a transmitter that stands still for 600 ms: send timeouts");
    pollFor(f.driver, 1s);
    check(stageFrames(f, 1, 60), "  ... a frame when it goes on");
    pollFor(f.driver, 100ms);
    check(stageFrames(f, 1, 60), "  ... and one behind it");
    pollFor(f.driver, 100ms);
    checkEqual(Chip::hardResets - resets, 0, "  ... and no reset");

    timeouts = f.driver.health().sendTimeouts;
    Chip::wireTimePerOctet
      = 300us;   // 60 octets and what the wire adds to them: more than the 20 ms
    for(int i = 0; i < 30; ++i) {
        (void)stageFrames(f, 2, 60);
        pollFor(f.driver, 100ms);
    }
    Chip::wireTimePerOctet = {};
    check(f.driver.health().sendTimeouts - timeouts > 10,
          "frames of 25 ms on the wire: send timeouts");
    checkEqual(Chip::hardResets - resets, 0, "  ... and no reset");

    pollFor(f.driver, 100ms);
    // The chain of the next frame looks for the end, so an armed fault takes the frame in front of it.
    check(sendsMarkedFrame(f, 100), "a frame goes out");
    auto const lostAt = readPointer();
    timeouts          = f.driver.health().sendTimeouts;
    f.driver.faults().arm(Kvasir::Net::FaultKind::sendOkLost, 1);
    (void)stageFrames(f, 1, 60);
    pollFor(f.driver, 30ms);
    checkEqual(f.driver.health().sendTimeouts - timeouts, 1, "  ... and its end is never seen");
    checkEqual(readPointer(), lostAt, "  ... the one behind it is dropped with it");
    pollFor(f.driver, 1100ms);
    auto const toTurn = [&] { return static_cast<std::uint16_t>(lostAt - readPointer()); };
    for(int i = 0; i < 80 && (toTurn() == 0 || toTurn() > 1514); ++i) {
        (void)stageFrames(f, 1, toTurn() == 0 || toTurn() >= 1514 + 60 ? 1514 : 700);
        pollFor(f.driver, 2ms);
    }
    (void)stageFrames(f, 1, toTurn());
    pollFor(f.driver, 5ms);
    checkEqual(readPointer(), lostAt, "frames up to a whole turn of the pointer");
    f.driver.faults().arm(Kvasir::Net::FaultKind::sendOkLost, 1);
    (void)stageFrames(f, 1, 60);
    pollFor(f.driver, 30ms);
    checkEqual(f.driver.health().sendTimeouts - timeouts,
               2,
               "  ... the last one's end is never seen");
    checkEqual(Chip::hardResets - resets, 0, "  ... and no reset");
    checkEqual(f.driver.health().chainStalls, 0, "  ... nor a stall");
}

// A send judged on an Sn_TX_RD read from before a loop gap. The pass ends with that read on the wire and the
// application's turn() behind it; the read is over, its answer (the frame still going out) is from before the gap, and
// the first pass back finds it. Judged on now, 6 s past the SEND, a frame that got out in the gap read as lost and
// two frames were dropped; judged on when the read went to the bus, the next read finds it.
void testOnALookingMasterAReadBeforeAGapIsNoSendTimeout() {
    clearAll();
    Spi::foundByLook = true;
    Fixture f;
    check(f.driver.ready(), "bring-up comes up on a master that finds ends by looking");
    pollPastTheStacksFirstFrames(f);
    Chip::outAfterLooks = 1;
    auto const stage    = [&f](std::size_t size, std::byte marker) {
        auto packet = f.driver.stack.host.pool->allocate(size);
        if(!packet) { return std::vector<std::byte>{}; }
        auto const data = packet.data();
        for(std::size_t i = 0; i < data.size(); ++i) {
            data[i] = static_cast<std::byte>(i & 0xffU);
        }
        data[14] = marker;
        std::vector<std::byte> want(data.begin(), data.end());
        return f.driver.stagePacket(std::move(packet)) ? want : std::vector<std::byte>{};
    };
    auto const timesSent
      = [](std::vector<std::byte> const& want) { return std::ranges::count(Chip::sent, want); };
    auto const sentBefore = Chip::sent.size();
    auto const first      = stage(100, std::byte{0xa1});
    auto const second     = stage(101, std::byte{0xa2});
    check(!first.empty() && !second.empty(), "two frames staged");
    bool readOnTheWire = false;
    for(int i = 0; i < 400 && !readOnTheWire; ++i) {
        auto const reads = Chip::looks;
        f.driver.poll();
        readOnTheWire = Chip::looks > reads && Chip::sent.size() > sentBefore && Spi::onWire()
                     && Spi::partsLeft() == 2;
        if(!readOnTheWire) {
            Spi::turn();
            W5500Test::Clock::advance(200us);
        }
    }
    check(
      readOnTheWire,
      "a pass ends with an Sn_TX_RD read after a SEND on the wire, its answer the frame going out");
    Spi::turn();
    W5500Test::Clock::advance(6s);
    f.driver.poll();
    checkEqual(f.driver.health().sendTimeouts,
               0,
               "the first pass back judges no lost SEND on the read from before the gap");
    pollFor(f.driver, 50ms);
    checkEqual(f.driver.health().sendTimeouts,
               0,
               "  ... nor a pass after it, on a read made since");
    checkEqual(timesSent(first), 1, "  ... the first frame goes out once");
    checkEqual(timesSent(second), 1, "  ... and the second");
    checkEqual(f.driver.health().spiWedges, 0, "  ... with no resync");
    check(f.driver.ready(), "  ... the driver still running");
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
        W5500Test::Clock::advance(200us);
    }
    check(f.driver.ready(), "bring-up comes up with no turn(), on the driver's own look");
    Spi::loseNext = 1;
    Chip::receive(frameForUs(60));
    auto stalledAt = W5500Test::Clock::now();
    for(int i = 0; i < 200 && f.driver.health().spiWedges == 0; ++i) {
        W5500Test::Clock::advance(200us);
        stalledAt = W5500Test::Clock::now();
        f.driver.poll();
    }
    check(Spi::lostAt() != W5500Test::Clock::time_point{}, "a request was lost");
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
        W5500Test::Clock::advance(200us);
    }
    check(f.driver.ready(), "  ... still ready");
}

// processCommandQ works a chain for 1 ms at most: a request that ends past it leaves the chain's steps queued, and
// the next pass goes on with them. Counted as a cut (chain_cuts) - the drivers' regime the device model predicts -;
// a chain that ends inside its 1 ms is none.
void testAChainCutAtTheQueuesMillisecondIsCounted() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    auto const frames = [&f] { return f.driver.stack.host.stats.framesReceived; };
    auto const before = frames();
    auto const cuts   = f.driver.health().chainCuts;
    Chip::receive(frameForUs(100));
    f.driver.poll();
    Spi::turn();
    checkEqual(static_cast<long>(frames() - before), 1, "a frame read in one call of the queue");
    checkEqual(f.driver.health().chainCuts - cuts, 0, "  ... is no cut");
    Spi::lateBy   = 1500us;
    Spi::loseNext = 1;
    Chip::receive(frameForUs(100));
    f.driver.poll();
    checkEqual(f.driver.health().chainCuts - cuts,
               1,
               "a request that ends 1.5 ms after it went out: the call ends on its 1 ms, a cut");
    checkEqual(static_cast<long>(frames() - before), 1, "  ... its frame not handed on yet");
    pollFor(f.driver, 10ms);
    checkEqual(static_cast<long>(frames() - before), 2, "  ... the next passes finish the chain");
    checkEqual(f.driver.health().chainCuts - cuts, 1, "  ... with no cut more");
    checkEqual(f.driver.health().spiWedges, 0, "  ... and no resync");
}

// The count the device model predicts is this driver's (DeviceTime.hpp driverChainCuts, test_sim_ring_chips's
// batches of 300 us frames): a full frame is ~291 us of this bus, so a receive batch of 3 ends inside the 1 ms, one
// of 4 crosses it in its last frame and leaves that frame's last steps to the next pass - one cut -, one of 8 crosses
// it twice; and a transmit chain of 4 full frames (txBatchMaxSends) is cut once, one of 3 is not.
void testTheChainCutsAreTheOnesTheDeviceModelCounts() {
    // Full frames in one receive batch or one transmit chain, and the cuts they make.
    std::array const receives{
      std::pair{3, 0U},
      std::pair{4, 1U},
      std::pair{8, 2U}
    };
    std::array const transmits{
      std::pair{3, 0U},
      std::pair{4, 1U}
    };
    for(auto const& [frames, want] : receives) {
        clearAll();
        Fixture f;
        pollPastTheStacksFirstFrames(f);
        auto const cuts = f.driver.health().chainCuts;
        for(int i = 0; i < frames; ++i) {
            check(Chip::receive(frameForUs(1514)), "a full frame in");
        }
        pollFor(f.driver, 20ms);
        checkEqual(f.driver.health().chainCuts - cuts,
                   want,
                   "a receive batch of " + std::to_string(frames) + " full frames: its cuts");
    }
    for(auto const& [frames, want] : transmits) {
        clearAll();
        Fixture f;
        pollPastTheStacksFirstFrames(f);
        auto const cuts = f.driver.health().chainCuts;
        check(stageFrames(f, frames, 1514), "full frames staged");
        pollFor(f.driver, 20ms);
        checkEqual(f.driver.health().chainCuts - cuts,
                   want,
                   "a transmit chain of " + std::to_string(frames) + " full frames: its cuts");
        checkEqual(timesSentStaged(frames - 1), 1, "  ... and its last frame is sent once");
    }
}

// The W5500 says nothing when its ring drops a frame (no such bit in IR or Sn_IR, datasheet 4.1, 4.2); what the
// driver can see is the ring without room for one more full-size frame (RFC 894: 1514 octets, 2 more of MACRAW
// length), counted per receive batch that finds it so (ring_full_seen).
void testARingWithoutRoomForAFullFrameIsCounted() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    auto const seen   = [&f] { return f.driver.health().ringFullSeen; };
    auto const before = seen();
    // 9 full records and one of 1224 octets: 14868, the room of exactly one full record left.
    for(int i = 0; i < 9; ++i) {
        check(Chip::receive(frameForUs(1514)), "a full frame into the ring");
    }
    check(Chip::receive(frameForUs(1222)), "and one of 1222");
    checkEqual(Chip::receivedSize(), 14868, "the ring holds 14868 octets");
    pollFor(f.driver, 5ms);
    checkEqual(seen() - before, 0, "room for one more full frame: not counted");
    checkEqual(Chip::receivedSize(), 0, "  ... and read empty");
    for(int i = 0; i < 9; ++i) { (void)Chip::receive(frameForUs(1514)); }
    (void)Chip::receive(frameForUs(1223));
    checkEqual(Chip::receivedSize(), 14869, "one octet more");
    pollFor(f.driver, 5ms);
    checkEqual(seen() - before, 1, "no room for a full frame: counted, once");
    auto const drops = Chip::ringDrops;
    for(int i = 0; i < 12; ++i) { (void)Chip::receive(frameForUs(1514)); }
    checkEqual(Chip::ringDrops - drops,
               2,
               "the chip keeps 10 full frames of 12 and drops the newest 2");
    pollFor(f.driver, 5ms);
    checkEqual(seen() - before,
               2,
               "the full ring is counted again: a floor, not the 2 frames lost");
    checkEqual(Chip::receivedSize(), 0, "  ... and read empty");
    pollFor(f.driver, 5ms);
    checkEqual(seen() - before, 2, "an empty ring is not counted");
}

// A frame of 60 octets every 6.72 us: 100 Mbit/s with nothing between them (IEEE 802.3: preamble 8, FCS 4, gap 12). A
// register read takes the driver longer than that, so Sn_RX_RSR has changed at every look for as long as they come.
constexpr std::size_t shortFrame     = 60;
constexpr auto        shortFrameTime = std::chrono::nanoseconds{80} * (shortFrame + 24);

// What became of a burst of the shortest frames, the first whole `offset` after the application came back to poll().
struct Burst {
    long read{};           // frames the stack was handed
    long ringsThrown{};    // forced_flushes
    long unsettled{};      // rsr_unstable
    bool onceEach{true};   // every octet of every frame read exactly once
    bool drained{};        // the ring empty behind it
};

Burst burstOf(Fixture&                 f,
              std::size_t              frames,
              std::chrono::nanoseconds offset,
              std::size_t              octets = shortFrame) {
    // Away for longer than a receive turn may wait: the first one is due and takes all the size says is there.
    W5500Test::Clock::advance(2 * Driver::rxTurnInterval);
    std::chrono::nanoseconds const every  = std::chrono::nanoseconds{80} * (octets + 24);
    std::size_t const              record = octets + 2;
    auto const                     before = f.driver.health();
    auto const&                    stats  = f.driver.stack.host.stats;
    auto const                     read   = stats.framesReceived;
    auto const                     at     = Chip::rxWritePointer;
    Chip::rxReads.fill(0);
    // Behind the write pointer stand records of the lap before, as good as new ones to a driver that reads too far:
    // where the burst comes, of its length, and behind its end the shortest there are.
    auto const old = [&](std::size_t from, std::size_t length) {
        for(std::size_t i = 0; i < frames * length; ++i) {
            Chip::rxBuffer[(at + from + i) & Chip::bufferMask]
              = i % length == 1 ? static_cast<std::byte>(length) : std::byte{0};
        }
    };
    old(0, record);
    old(frames * record, shortFrame + 2);
    Chip::sendOnTheWire(std::vector<std::vector<std::byte>>(frames, frameForUs(octets)),
                        W5500Test::Clock::now() + offset,
                        every);
    auto const end = W5500Test::Clock::now() + every * frames + 2ms;
    while(W5500Test::Clock::now() < end) {
        f.driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(10us);
    }
    auto const after = f.driver.health();
    Burst      came{.read        = static_cast<long>(stats.framesReceived - read),
                    .ringsThrown = after.forcedFlushes - before.forcedFlushes,
                    .unsettled   = after.rsrUnstable - before.rsrUnstable,
                    .drained     = Chip::receivedSize() == 0 && Chip::allArrived()};
    for(std::size_t i = 0; i < frames * record; ++i) {
        if(i % record < 2) { continue; }
        came.onceEach = came.onceEach && Chip::rxReads[(at + i) & Chip::bufferMask] == 1;
    }
    return came;
}

// Sn_RX_RSR while frames come in. The register jumps at a frame's end, and one that ends between the two octets of a
// read leaves the high octet of one value beside the low octet of the next: 8 records are 496 (0x01f0), 9 are 558
// (0x022e), read as 0x012e, 302, a place in the middle of the fifth. The driver looks again until two reads agree,
// which they do not while a frame ends between any two of them, and gives up after rxRsrMaxTries. The value it has then
// ends nowhere in particular: the record it ends in is no lost framing, and its end no place to go on from.
// Swept over the moment the burst begins, for a tear at the last look, and for either octet sampled first (with the
// low one first a torn value lies past what is there: 0x02f0, 752).
void testASizeThatNeverSettledLosesNothing() {
    for(bool const lowOctetFirst : {false, true}) {
        // 9: the burst ends at the last look, and nothing comes in to make a value past its end true.
        for(std::size_t const frames : {std::size_t{9}, std::size_t{20}}) {
            clearAll();
            Fixture f;
            pollPastTheStacksFirstFrames(f);
            Chip::rsrLowOctetFirst = lowOctetFirst;
            int  bursts            = 0;
            int  incomplete        = 0;
            int  unsettled         = 0;
            int  readTwice         = 0;
            long ringsThrown       = 0;
            // The octets of a look take 2 us in the model, the software beside them the rest of 7 to 7.4 us.
            for(auto request = 5000ns; request <= 5400ns; request += 100ns) {
                Spi::perRequest = request;
                for(auto offset = 0ns; offset < 4 * shortFrameTime; offset += 96ns) {
                    auto const came = burstOf(f, frames, offset);
                    ++bursts;
                    incomplete += came.read != static_cast<long>(frames) || !came.drained ? 1 : 0;
                    unsettled += came.unsettled != 0 ? 1 : 0;
                    readTwice += came.onceEach ? 0 : 1;
                    ringsThrown += came.ringsThrown;
                }
            }
            std::string const which = std::to_string(frames) + " frames, "
                                    + (lowOctetFirst ? "low" : "high") + " octet first: ";
            check(unsettled != 0,
                  which + std::to_string(unsettled) + " of " + std::to_string(bursts)
                    + " bursts with a size that never settled");
            checkEqual(incomplete, 0, which + "bursts that did not come through whole");
            checkEqual(ringsThrown, 0, which + "receive rings thrown away");
            checkEqual(readTwice, 0, which + "bursts with an octet not read exactly once");
        }
    }
}

// Longer frames, and fewer of them. Where a frame takes the size past a multiple of 256 octets it makes two looks
// differ, the torn one and the one behind it, and at the last look fewer have come than a batch may read: its bound
// (rxBatchMaxFrames) no longer hides a size that is too large. Torn upwards - the low octet sampled first - records of
// 150 octets give 256 - 150 = 106 too many, room for an old record of the shortest frame. Either of the last two looks
// may be the torn one; the smaller of them is not.
void testATornSizeReadsNoRecordOfTheLapBefore() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    Chip::rsrLowOctetFirst          = true;
    constexpr std::size_t octets    = 148;
    constexpr std::size_t frames    = 7;
    int                   bursts    = 0;
    int                   changed   = 0;
    int                   unsettled = 0;
    for(auto request = 7900ns; request <= 8300ns; request += 25ns) {
        Spi::perRequest = request;
        for(auto offset = -1500ns; offset < 13500ns; offset += 50ns) {
            auto const came = burstOf(f, frames, offset, octets);
            ++bursts;
            bool const asItCame = came.read == static_cast<long>(frames) && came.onceEach
                               && came.drained && came.ringsThrown == 0;
            changed += asItCame ? 0 : 1;
            unsettled += came.unsettled != 0 ? 1 : 0;
        }
    }
    check(unsettled != 0,
          "7 frames of 148 octets: " + std::to_string(unsettled) + " of " + std::to_string(bursts)
            + " bursts with a size that never settled");
    checkEqual(changed,
               0,
               "  ... bursts that were not read as they came, or with a record of the lap before");
}

// Frames that come in for longer than the ring has room: the size never settles, and every batch takes what is sure to
// be there. The ring is drained all the same, and only what the chip found no room for is lost.
void testARingWhoseSizeNeverSettlesIsDrained() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    constexpr std::size_t frames = 3000;
    auto const            before = f.driver.health();
    auto const&           stats  = f.driver.stack.host.stats;
    auto const            read   = stats.framesReceived;
    auto const            drops  = Chip::ringDrops;
    Spi::perRequest              = 5600ns;
    Chip::sendOnTheWire(std::vector<std::vector<std::byte>>(frames, frameForUs(shortFrame)),
                        W5500Test::Clock::now() + 1us,
                        shortFrameTime);
    long       whileTheyCame = 0;
    auto const giveUp        = W5500Test::Clock::now() + 1s;
    while((!Chip::allArrived() || Chip::receivedSize() != 0) && W5500Test::Clock::now() < giveUp) {
        f.driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(10us);
        if(!Chip::allArrived()) { whileTheyCame = static_cast<long>(stats.framesReceived - read); }
    }
    auto const after = f.driver.health();
    auto const lost  = Chip::ringDrops - drops;
    check(after.rsrUnstable != before.rsrUnstable,
          "a stream of 3000 frames: the size did not settle "
            + std::to_string(after.rsrUnstable - before.rsrUnstable) + " times");
    check(whileTheyCame > 100,
          "  ... " + std::to_string(whileTheyCame) + " frames were read while it came in");
    checkEqual(static_cast<long>(stats.framesReceived - read) + lost,
               frames,
               "  ... every frame was read or found the ring full (" + std::to_string(lost) + ")");
    checkEqual(after.forcedFlushes - before.forcedFlushes, 0, "  ... and no ring was thrown away");
    checkEqual(Chip::receivedSize(), 0, "  ... it is empty at the end");
}

// The framing really lost - octets in the ring that are no record - while the size does not settle: the flush waits for
// a size that did. At once, it could end inside a frame and lose the framing again.
void testALostFramingIsFlushedOnceTheSizeSettled() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    int  bursts   = 0;
    int  onceEach = 0;
    int  emptied  = 0;
    auto flushes  = f.driver.health().forcedFlushes;
    for(auto request = 5000ns; request <= 5400ns; request += 100ns) {
        Spi::perRequest = request;
        for(auto offset = 0ns; offset < 4 * shortFrameTime; offset += 96ns) {
            for(int i = 0; i < 10; ++i) {   // claims 23130 octets
                Chip::rxBuffer[Chip::rxWritePointer & Chip::bufferMask] = std::byte{0x5a};
                Chip::rxWritePointer = static_cast<std::uint16_t>(Chip::rxWritePointer + 1);
            }
            (void)burstOf(f, 20, offset);
            ++bursts;
            auto const now = f.driver.health().forcedFlushes;
            onceEach += now - flushes == 1 ? 1 : 0;
            emptied += Chip::receivedSize() == 0 ? 1 : 0;
            flushes = now;
        }
    }
    checkEqual(onceEach, bursts, "a lost framing in front of a burst: one flush each");
    checkEqual(emptied, bursts, "  ... and the ring is empty behind it");
}

// The read pointer past the write pointer: where it would stand if both of the last two looks at a size that never
// settled were torn upwards. That takes a chip that samples the low octet first, and two frames in a row that end
// inside a read and pass a multiple of 256 octets each; frames so short that no two looks between them agree do not add
// up to that at 100 Mbit/s, unless the application's turn came between the two looks. Then up to 255 octets of old
// records are handed up again, once. What must not follow is the rest of the ring, record by record: Sn_RX_RSR is the
// difference of the pointers and reads nearly 65536 there.
void testAReadPointerPastTheWritePointerIsTakenBack() {
    clearAll();
    Fixture f;
    pollPastTheStacksFirstFrames(f);
    auto const& stats = f.driver.stack.host.stats;
    for(std::size_t octets = 0; octets < Chip::bufferBytes; octets += shortFrame + 2) {
        Chip::receive(frameForUs(shortFrame));
        pollFor(f.driver, 400us);
    }
    checkEqual(Chip::receivedSize(), 0, "a ring full of records that were read");
    auto const read = stats.framesReceived;
    // The oldest record still whole in the ring begins this far behind the write pointer.
    constexpr std::size_t oldest = Chip::bufferBytes % (shortFrame + 2);
    Chip::putWord(Chip::sockets[0],
                  Chip::snRxRd,
                  static_cast<std::uint16_t>(Chip::rxWritePointer + oldest));
    pollFor(f.driver, 5ms);
    checkEqual(static_cast<long>(stats.framesReceived - read), 0, "  ... none is handed up again");
    checkEqual(f.driver.health().forcedFlushes, 1, "  ... with one flush");
    checkEqual(f.driver.health().flushedOctets, 0, "  ... that loses nothing");
    checkEqual(Chip::receivedSize(), 0, "  ... the read pointer is back at the write pointer");
    Chip::receive(frameForUs(shortFrame));
    pollFor(f.driver, 2ms);
    checkEqual(static_cast<long>(stats.framesReceived - read),
               1,
               "  ... and the next frame is read");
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

// `arriving`: the peer fills the chip's ring again before every pass, with frames of `size`.
BesideASource besideASource(bool        arriving,
                            std::size_t size = 1514) {
    clearAll();
    DeepFixture f;
    pollFor(f.driver, 1500ms);   // past what the stack sends by itself
    auto const read  = [&f] { return static_cast<long>(f.driver.stack.host.stats.framesReceived); };
    auto const start = W5500Test::Clock::now();
    auto       lastRead = start;
    auto const readAt   = read();
    auto const turnsAt  = Chip::receives;
    auto const sentAt   = Chip::sent.size();
    BesideASource came{};
    while(W5500Test::Clock::now() - start < 1s) {
        while(stageFrames(f, 1, 1514)) {}
        while(arriving && Chip::receive(frameForUs(size))) {}
        auto const readBefore = read();
        auto const sentBefore = Chip::sent.size();
        auto const passAt     = W5500Test::Clock::now();
        f.driver.poll();
        came.pass = std::max(
          came.pass,
          std::chrono::duration_cast<std::chrono::microseconds>(W5500Test::Clock::now() - passAt));
        Spi::turn();
        auto const now = W5500Test::Clock::now();
        came.unread
          = std::max(came.unread,
                     std::chrono::duration_cast<std::chrono::microseconds>(now - lastRead));
        if(read() != readBefore) { lastRead = now; }
        if(Chip::sent.size() == sentBefore) { ++came.silent; }
        W5500Test::Clock::advance(200us);
    }
    came.read  = read() - readAt;
    came.turns = Chip::receives - turnsAt;
    came.sent  = static_cast<long>(Chip::sent.size() - sentAt);
    return came;
}

// Sending goes first while a frame is staged, and beside such a source one always is: nothing was read for as long as
// it went on, and the chip dropped what came in. Now the ring is read at least every rxTurnInterval, all it held when
// the turn began and no more, and sending has the rest of the time.
void testASourceWithoutAPauseLeavesReceivingItsTurn() {
    constexpr std::chrono::microseconds interval = 20ms;
    check(Driver::rxTurnInterval == interval, "a receive turn is due every 20 ms");
    check(NetSim::w5500.bus.receiveEvery == interval,
          "  ... in the device model too (SimChips.hpp)");
    auto const quiet = besideASource(false);
    auto const full  = besideASource(true);
    // The turn waits for the send chain in front of it, and a ring of full frames goes over four calls of the queue.
    check(full.unread < interval + 5ms,
          "beside a source the longest time nothing is read is "
            + std::to_string(full.unread.count()) + " us");
    check(full.turns >= 1s / (interval + 5ms) && full.turns <= 1s / interval + 1,
          "  ... " + std::to_string(full.turns)
            + " turns in the second, no more than the interval asks for");
    constexpr long fullFrames = Chip::bufferBytes / (1514 + 2);
    check(full.read <= (full.turns + 1) * fullFrames && full.read > (full.turns - 1) * fullFrames,
          "  ... each the whole ring and not a frame more: " + std::to_string(full.read)
            + " frames");
    check(full.sent * 100 > quiet.sent * 60,
          "  ... and " + std::to_string(full.sent) + " frames are sent, "
            + std::to_string(quiet.sent) + " with nothing to read");
    // A ring full of the smallest frames is the longest turn there is: the budgets spread it over passes.
    auto const     small       = besideASource(true, 60);
    constexpr long smallFrames = Chip::bufferBytes / (60 + 2);
    check(small.read <= (small.turns + 1) * smallFrames
            && small.read > (small.turns - 1) * smallFrames,
          "a ring full of 60-octet frames: " + std::to_string(small.read) + " in "
            + std::to_string(small.turns) + " turns, " + std::to_string(smallFrames) + " each");
    check(small.pass < 3ms, "  ... the longest pass " + std::to_string(small.pass.count()) + " us");
    checkEqual(quiet.read, 0, "with nothing to read");
    checkEqual(quiet.silent,
               0,
               "  ... a turn that finds the ring empty does not end the pass: every one sends");
}

// A due turn reads what was there when it began, over as many passes as the command queue's budget makes of it, and not
// what arrives meanwhile: a peer that sends as fast as the driver reads would keep it from ever sending again.
void testWhatArrivesDuringADueTurnDoesNotProlongIt() {
    clearAll();
    DeepFixture f;
    pollFor(f.driver, 1500ms);   // past what the stack sends by itself
    auto const read = [&f] { return static_cast<long>(f.driver.stack.host.stats.framesReceived); };
    auto const pass = [&f] {
        while(stageFrames(f, 1, 1514)) {}
        f.driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(200us);
    };
    auto const quietUntil = W5500Test::Clock::now() + 60ms;
    while(W5500Test::Clock::now() < quietUntil || f.driver.rxBusy) { pass(); }
    auto const     before = read();
    constexpr long held   = 100;
    for(long i = 0; i < held; ++i) { (void)Chip::receive(frameForUs(60)); }
    auto const giveUp = W5500Test::Clock::now() + 1s;
    while(!f.driver.rxBusy && W5500Test::Clock::now() < giveUp) { pass(); }
    long passes = 1;
    long came   = 0;
    for(; f.driver.rxBusy && W5500Test::Clock::now() < giveUp; ++passes) {
        for(int i = 0; i < 40; ++i) { came += Chip::receive(frameForUs(60)) ? 1 : 0; }
        pass();
    }
    check(passes > 1 && came > 0,
          "a due turn goes over " + std::to_string(passes) + " passes, " + std::to_string(came)
            + " frames arrive meanwhile");
    checkEqual(read() - before, held, "  ... it reads the frames that were there, and ends");
}

// A due turn that ends before what the ring held is read: the next one is due an interval after it began, no sooner and
// no later, and goes on behind what this one read.
void testADueTurnThatEndsEarlyIsFollowedByTheNext() {
    clearAll();
    DeepFixture f;
    pollFor(f.driver, 1500ms);
    auto const read = [&f] { return static_cast<long>(f.driver.stack.host.stats.framesReceived); };
    auto const passUntil = [&f](W5500Test::Clock::time_point end) {
        while(W5500Test::Clock::now() < end) {
            while(stageFrames(f, 1, 1514)) {}
            f.driver.poll();
            Spi::turn();
            W5500Test::Clock::advance(200us);
        }
    };
    passUntil(W5500Test::Clock::now() + 60ms);
    auto const before = read();
    auto const cut    = f.driver.health().forcedFlushes;
    for(int i = 0; i < 5; ++i) { (void)Chip::receive(frameForUs(60)); }
    for(int i = 0; i < 10; ++i) {   // no record: its length would be 23130 octets
        Chip::rxBuffer[Chip::rxWritePointer & Chip::bufferMask] = std::byte{0x5a};
        Chip::rxWritePointer = static_cast<std::uint16_t>(Chip::rxWritePointer + 1);
    }
    auto const giveUp = W5500Test::Clock::now() + 1s;
    while(f.driver.health().forcedFlushes == cut && W5500Test::Clock::now() < giveUp) {
        passUntil(W5500Test::Clock::now() + 1us);
    }
    checkEqual(read() - before, 5, "a due turn cut short behind the fifth frame");
    auto const turns = Chip::receives;
    for(int i = 0; i < 5; ++i) { (void)Chip::receive(frameForUs(60)); }
    passUntil(W5500Test::Clock::now() + Driver::rxTurnInterval / 2);
    checkEqual(Chip::receives - turns, 0, "  ... is not due again at once");
    passUntil(W5500Test::Clock::now() + Driver::rxTurnInterval);
    checkEqual(Chip::receives - turns, 1, "  ... the next one comes an interval after it");
    checkEqual(read() - before, 10, "  ... and reads what came behind it, each frame once");
}

// A frame every 100 us for as long as the clock runs, during a turn as well as between two.
void aFrameEvery100us() {
    (void)Chip::receive(frameForUs(60));
    W5500Test::Clock::interruptAt = W5500Test::Clock::current + 100us;
    W5500Test::Clock::interrupt   = &aFrameEvery100us;
}

// Every turn leaves frames behind, those that came while it read: the next one is due an interval after it began all
// the same, not for as long as there is something to read, and between two the source sends.
void testTurnsThatLeaveFramesAreAnIntervalApart() {
    clearAll();
    DeepFixture f;
    pollFor(f.driver, 1500ms);
    aFrameEvery100us();
    auto const     turnsAt   = Chip::receives;
    auto const     sentAt    = Chip::sent.size();
    constexpr long intervals = 10;
    auto const     end       = W5500Test::Clock::now() + intervals * Driver::rxTurnInterval;
    while(W5500Test::Clock::now() < end) {
        while(stageFrames(f, 1, 1514)) {}
        f.driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(200us);
    }
    W5500Test::Clock::interruptAt = W5500Test::Clock::time_point::max();
    W5500Test::Clock::interrupt   = nullptr;
    auto const turns              = Chip::receives - turnsAt;
    check(turns >= intervals - 2 && turns <= intervals + 1,
          std::to_string(intervals)
            + " intervals of frames without a pause: " + std::to_string(turns) + " turns, "
            + std::to_string(Chip::sent.size() - sentAt) + " frames sent");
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
    typename DeepDriver::UdpSocket port;
    std::vector<std::byte>         came{};   // the first octet of each datagram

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
    DeepFixture f;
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
        W5500Test::Clock::advance(1ms);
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
    DeepFixture f;
    pollFor(f.driver, 1500ms);
    Service    service{f.driver.openUdp(9)};
    auto       source = f.driver.openUdp(5000);
    auto const due    = f.driver.rxTurnAt;
    int        moved  = 0;
    int        read   = 0;
    for(int pass = 0; pass < 5; ++pass) {
        sendDatagrams(9, 4);
        if(beside) {
            while(stageFrames(f, 1, 60)) {}
            std::array<std::byte, 18> const datagram{};
            check(source.sendTo(Kvasir::Net::UdpEndpoint{f.driver.stack.host.gateway, 9},
                                std::span<std::byte const>{datagram})
                    == Kvasir::Net::SendResult::refused,
                  "the source is refused");
        }
        auto const before = f.driver.rxTurnAt;
        auto const frames = f.driver.stack.host.stats.framesReceived;
        f.driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(20us);
        service.readAll();
        read += f.driver.stack.host.stats.framesReceived != frames ? 1 : 0;
        moved += f.driver.rxTurnAt != before ? 1 : 0;
    }
    std::string const what = beside ? "beside a source" : "without a source";
    check(read == 5 && W5500Test::Clock::now() < due,
          what + ": " + std::to_string(read) + " of five passes read, and no turn is due");
    checkEqual(moved, beside ? 0 : 5, "  ... passes that start the interval anew");
}

// The turn that is due finds nothing: the pass goes on with the frame that waited for it.
void testADueTurnThatFindsNothingDoesNotEndThePass() {
    clearAll();
    Fixture f;
    pollFor(f.driver, 1500ms);
    W5500Test::Clock::advance(2 * Driver::rxTurnInterval);   // the application was away
    check(stageFrames(f, 1, 100), "a frame is staged");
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
    pollPastTheStacksFirstFrames(f);
    pollFor(f.driver, 3 * std::chrono::microseconds{Driver::rxTurnInterval});
    check(Chip::receive(frameForUs(100)), "a frame waits in the ring");
    check(stageFrames(f, 1, 100), "  ... and one is staged");
    Spi::lateBy   = 1500us;
    Spi::loseNext = 1;
    f.driver.poll();
    check(f.driver.txBusy && !f.driver.rxBusy,
          "the first request of the pass is the staged frame's");
    pollFor(f.driver, 10ms);
    checkEqual(timesSentStaged(0), 1, "  ... which is sent once");
    checkEqual(Chip::receivedSize(), 0, "  ... and the other is read behind it");
}

// Datagrams to the gateway without a pause, the gateway answering every question and sending without a pause itself.
// The driver read nothing beside such a source: the stack gave the gateway up, and the watch for a silent link took "no
// frame read" for "no frame arrived" and had a chip reset that was well (Net/LinkSilence.hpp).
void testASourceWithoutAPauseIsNoSilentLink() {
    clearAll();
    DeepFixture f;
    theGatewayAsks(f.driver);
    auto                              port   = f.driver.openUdp(9);
    auto const                        resets = Chip::hardResets;
    std::array<std::byte, 1472> const payload{};
    long                              questions = 0;
    for(auto const end = W5500Test::Clock::now() + 70s; W5500Test::Clock::now() < end;) {
        // Bounded: what is sent to a neighbour not known is taken and dropped, and no ring ever refuses it.
        for(int offered = 0; offered < 16; ++offered) {
            if(!Kvasir::Net::ok(port.sendTo({Kvasir::Net::IpAddr{gatewayIp}, 9},
                                            std::span<std::byte const>{payload})))
            {
                break;
            }
        }
        Chip::sent.clear();
        Chip::sentFrom.clear();
        f.driver.poll();
        Spi::turn();
        W5500Test::Clock::advance(200us);
        for(auto asked = questionsForTheGateway(0); asked != 0; --asked) {
            ++questions;
            (void)Chip::receive(arpFromGateway(2, ourMacAddress));
        }
        (void)Chip::receive(frameForUs(1000));
    }
    check(questions != 0,
          "a source for 70 s, the gateway asked " + std::to_string(questions) + " times");
    checkEqual(stackCounter(f.driver, "neighbor_unreachable"),
               0,
               "  ... it is there and is not given up");
    checkEqual(stackCounter(f.driver, "link_silent_restarts"), 0, "  ... nor is the link silent");
    checkEqual(Chip::hardResets - resets, 0, "  ... and the chip is not reset");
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
    UcLogShim::allow("w5500 raw: no chip answers (VERSIONR {:#04x}, wants 0x04) - retrying,");
    UcLogShim::allow("w5500 raw: no link after {} (PHYCFGR {:#04x}) - full reset");
    UcLogShim::allow("w5500 raw: socket 0 not MACRAW after OPEN (Sn_SR {:#04x}) - full reset");
    UcLogShim::allow("w5500 raw: SPI request failed during bring-up - reset and start over");
    UcLogShim::allow("w5500 raw: bad frame len {} (rsr {})");
    UcLogShim::allow("w5500 raw: RX ring near full ({} / {}) - frames being dropped");
    UcLogShim::allow("w5500 raw: socket left MACRAW (Sn_SR {:#x}) - re-initialising");
    UcLogShim::allow("net: frames out and nothing in, {} probes unanswered - restarting the link");
    UcLogShim::allow("w5500 raw: nothing received - re-initialising");
    UcLogShim::allow("w5500 raw: SPI request failed - resync");
    UcLogShim::allow("w5500 raw: the transmit memory stays full - re-initialising");
    UcLogShim::allow("w5500 raw: the transmitter stands still - re-initialising");
    UcLogShim::allow("w5500 raw: SPI transfer wedged ({}) - abort and resync");
    UcLogShim::allow("w5500 raw: FAULT spi_wedge - abandoning the bus");
    UcLogShim::allow("w5500 raw: SPI command queue stalled ({}) - full reset");
    UcLogShim::allow("w5500 raw: send timeout after {} (len {}) - dropping frame");
    std::printf("bring-up\n");
    testBringUpConfiguresTheChip();
    testAChipThatDoesNotAnswerIsRetriedWithBackoff();
    testALinkThatStaysDownResetsTheChipAndKeepsTrying();
    testAWarmStartKeepsTheChipAndItsLink();
    testAWarmStartWithoutALinkResetsTheChip();
    testAWarmStartOnAChipThatDoesNotAnswerResetsIt();
    testAnOpenThatDoesNotTakeResetsTheChip();
    testABringUpStartedOverWaitsTheWholePatienceForTheLink();
    testAWarmStartWithoutALinkWaitsTheWholePatienceCold();
    testAWarmStartThenAFailedRequestInTheColdLinkWait();
    testTheLinkWaitAfterAWarmStartIsTheWholePatience();

    std::printf("frames\n");
    testAReceivedFrameReachesTheStack();
    testSeveralRecordsAreReadAsOneBatch();
    testARecordAcrossTheRingEndIsReadInTwoPieces();
    testAnEmptyRecordIsConsumed();
    testACorruptRecordLengthFlushesTheBatch();
    testAStagedFrameIsSent();
    testAFrameAcrossTheRingEndIsWrittenInTwoPieces();
    testAChainCutAtTheQueuesMillisecondIsCounted();
    testTheChainCutsAreTheOnesTheDeviceModelCounts();
    testARingWithoutRoomForAFullFrameIsCounted();
    testASizeThatNeverSettledLosesNothing();
    testATornSizeReadsNoRecordOfTheLapBefore();
    testARingWhoseSizeNeverSettlesIsDrained();
    testALostFramingIsFlushedOnceTheSizeSettled();
    testAReadPointerPastTheWritePointerIsTakenBack();
    testASourceWithoutAPauseLeavesReceivingItsTurn();
    testWhatArrivesDuringADueTurnDoesNotProlongIt();
    testADueTurnThatEndsEarlyIsFollowedByTheNext();
    testTurnsThatLeaveFramesAreAnIntervalApart();
    testADueTurnThatFindsNothingDoesNotEndThePass();
    testAFloodLeavesRoomForAFullFrame();
    testABatchBesideASourceIsNoTurn(false);
    testABatchBesideASourceIsNoTurn(true);
    testAStagedFrameGoesBeforeTheReadWhereReceivingHasItsTurns();

    std::printf("link and socket\n");
    testALinkLostWhileRunningBringsTheChipUpAgain();
    testASocketThatLeftMacrawIsReopened();
    testJoinAndLeaveReachTheStack();

    std::printf("the silent link\n");
    testFramesOutAndNothingInResetTheChip();
    testAGatewayThatAnswersIsNeverAReason();
    testASourceWithoutAPauseIsNoSilentLink();

    std::printf("SPI failures\n");
    testAFailedRequestIsResyncedAtOnce();
    testARefusedRequestIsResyncedAtOnce();
    testALostCompletionWhileRunningIsResynced();
    testAResetWithARequestInFlightIgnoresItsCallback();
    testAFailedRequestDuringBringUpRestartsItAtOnce();
    testTheInjectedSpiWedgeRunsTheSoftResync();
    testTheInjectedCommandQueueStallResetsTheChip();
    testTwoInjectedCommandQueueStallsAreTwoWatchdogTurns();
    testTheInjectedLostSendOkTimesOut();
    testAFrameOutBeforeItsRequestEndsIsSeen();
    testATornReadPointerOnItsWayIsNotTheEnd();
    testAFrameCostsFourRequests();
    testASendThatWaitedInTheQueueIsNoTimeout();
    testAResyncWhileAFrameIsGoingOutDoesNotSendIntoIt();
    testAResyncWaitsNoLongerThanALostSend();
    testWhatADeadlineLeftBehindDoesNotGoOutWithTheNextFrame();
    testAFrameThatGetsOutAtItsDeadlineIsNotSentAgain();
    testBusFaultsThatGoOnDoNotStopTheSending();
    testABusFaultAnywhereUpToTheFirstFramesIsRecoveredFrom();
    testABusFaultInABatchHandsNoFrameOverTwice();
    testAResyncBehindABatchWritesNothing();
    testABatchWaitsForTheWriteBehindAFault();
    testAFaultInTheWriteBehindAFaultIsMadeGood();
    testAFaultBehindAResetWritesNoOldReadPointer();
    testATransmitterThatStoppedResetsTheChip();
    testAStoppedTransmitterIsFoundThroughBusFaults();
    testAStoppedTransmitterIsFoundWithLittleToSend();
    testAChipThatStaysStoppedGetsItsSecondAfterEveryReset();
    testATransmitterThatMovesIsNotReset();
    testAnArmedLostSendOkWaitsForAFrame();

    std::printf("the command-queue watchdog counts in-flight time\n");
    testAPollGapInTheLinkWaitIsNoStall();
    testAPollGapInTheMiddleOfAChainIsNoStall();
    testARequestThatCompletesWhileTheApplicationIsAwayIsNoStall();
    testLateCompletionsChangeNothing();
    testALostCompletionDuringBringUpIsOneStall();
    testAStallInTheMiddleOfATransmitChainIsTheQueues();
    testAStallInTheMiddleOfAReceiveBatchIsTheQueues();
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
    testOnALookingMasterAReadBeforeAGapIsNoSendTimeout();
    testOnALookingMasterARequestThatNeverEndsIsResyncedAtTheSameDeadline();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

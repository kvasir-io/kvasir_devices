// The TC6 driver's data path: the chunk pump, reassembly, and transmit credit.
//
// `test_tc6_lan8650` covers the bring-up sequence, because that is a state
// machine with no I/O and could be tested the moment it was written. Everything
// AFTER bring-up - the part that actually moves frames - had never been
// executed by anything, on any machine: the driver was written blind against a
// data sheet, with no LAN8650 to run it on.
//
// That is a bad state for code that is about to meet silicon, and it is
// avoidable: the driver's logic does not need a LAN8650, it needs a bus. So
// Tc6Harness.hpp supplies one - a fake SPI that records what was clocked out
// and replays a scripted answer - and this drives the real driver through it.
//
// What that reaches:
//
//   * a frame is cut into 64-byte chunks with SV on the first and EV plus the
//     right EBO on the last;
//   * a received frame is put back together from chunks, honouring SWO and EBO;
//   * the footer's own parity is checked before anything in it is believed;
//   * SYNC clearing means the chip reset itself and forces a re-initialisation;
//   * transmit credits are respected, so the driver never writes into a full
//     chip buffer.
//
// It does NOT reach anything about the real part: timing, electrical
// behaviour, or whether the LAN8650 agrees with the data sheet. See
// docs/Tc6.md.
#include "LogCapture.hpp"
// LogCapture first: it replaces the log macros the driver's header is about to use (the credit discrepancy line is
// checked).
#include "Tc6Harness.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650BringUp.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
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

using namespace Kvasir::Tc6;
using namespace Kvasir::Net;

struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 2,
                                                    .listeners   = 1,
                                                    .rxBytes     = 2048,
                                                    .txBytes     = 2048,
                                                    .oooBlocks   = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
    // On, so the fault paths below are reachable at all. With it false every
    // `armed()` folds to a compile-time false and the tests would pass by
    // testing nothing - which is precisely how three fault kinds were once
    // found inert on hardware.
    static constexpr bool faultInjection = true;
};

struct Config {
    using Traits = Kvasir::Net::ResolvedTraits<Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:03"_mac;

    static constexpr std::string_view hostname = "t1s-test";

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(15'625'000);   // the host fake takes any clock

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"198.51.100.65"_ip,
                                                          "198.51.100.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

// A chip policy that says "already configured": bring-up is somebody else's
// test, and this one is about what happens afterwards.
struct NoBringUp {
    enum class Failure : std::uint8_t { none };

    struct BringUp {
        // The driver constructs this from its CURRENT options - which start
        // as `options()` and may have been replaced by configure_link(). The
        // last value is recorded so the test below can prove which one a
        // re-initialisation actually used.
        explicit BringUp(int options) { lastOptions = options; }

        static inline int lastOptions{-1};

        [[nodiscard]] std::optional<Lan8650::ControlOperation> next() const { return std::nullopt; }

        void complete(std::uint32_t) {}

        [[nodiscard]] bool failed() const { return false; }

        // What only the driver's log lines read, which this TU records (LogCapture).
        [[nodiscard]] static constexpr std::uint8_t revision() { return 0; }

        [[nodiscard]] static constexpr std::size_t operationsIssued() { return 0; }

        [[nodiscard]] static constexpr Failure failure() { return Failure::none; }
    };

    [[nodiscard]] static constexpr std::string_view describe(Failure) { return "none"; }

    static constexpr std::uint8_t blockPayloadSizeShift = 6;
    static constexpr std::size_t  receiveBufferBytes    = Kvasir::Tc6::Lan8650::receiveBufferBytes;
    static constexpr bool         usesProtectedControl  = false;

    static constexpr int options() { return 0; }

    [[nodiscard]] static constexpr std::optional<RegisterAddress>
    linkStatusRegister(int /* options */) {
        return std::nullopt;
    }

    [[nodiscard]] static constexpr bool linkIsUp(std::uint32_t) { return true; }
};

using Driver
  = Tc6Raw<Tc6Test::Clock, Tc6Test::Spi, Tc6Test::ChipSelect, Tc6Test::Reset, Config, NoBringUp>;
static_assert(Kvasir::Net::LinkDriver<Driver>,
              "the driver has the members every link driver has (LinkDriver.hpp)");

constexpr std::size_t chunkPayload = 64;
constexpr std::size_t chunkBytes   = 68;

// A 32-bit word, big-endian, as the bus carries it.
void putWord(std::vector<std::byte>& into,
             std::uint32_t           value) {
    std::array<std::byte, 4> bytes{};
    storeBigEndian<std::uint32_t>(bytes, 0, value);
    into.insert(into.end(), bytes.begin(), bytes.end());
}

std::uint32_t wordAt(std::vector<std::byte> const& bytes,
                     std::size_t                   offset) {
    std::uint32_t value = 0;
    for(std::size_t i = 0; i < 4; ++i) {
        value = (value << 8) | static_cast<std::uint8_t>(bytes[offset + i]);
    }
    return value;
}

// A MISO chunk: 64 payload bytes then the footer.
std::vector<std::byte> misoChunk(ReceiveFooter const&          footer,
                                 std::vector<std::byte> const& payload,
                                 std::size_t                   at          = 0,
                                 bool                          breakParity = false) {
    std::vector<std::byte> chunk(chunkPayload, std::byte{0});
    for(std::size_t i = 0; i < payload.size() && at + i < chunkPayload; ++i) {
        chunk[at + i] = payload[i];
    }
    std::uint32_t word
      = placeFlag(footer.extendedStatus, 31) | placeFlag(footer.headerBad, 30)
      | placeFlag(footer.synchronised, 29) | place(footer.receiveBlocksAvailable, 24, 0x1fU)
      | placeFlag(footer.dataValid, 21) | placeFlag(footer.startValid, 20)
      | place(footer.startWordOffset, 16, 0xfU) | placeFlag(footer.frameDropped, 15)
      | placeFlag(footer.endValid, 14) | place(footer.endByteOffset, 8, 0x3fU)
      | place(footer.transmitCredits, 1, 0x1fU);
    word = withOddParity(word);
    if(breakParity) { word ^= 1U; }   // now even, which no valid footer ever is
    putWord(chunk, word);
    return chunk;
}

// A driver that believes it is up and running, with the bus quiet.
struct Fixture {
    Driver driver{NetFuzz::testKey()};
    // What the bring-up said more than once (LogCapture::saidTwice): one reset, one line each.
    std::vector<std::string> bringUpSaidTwice;

    Fixture() {
        LogCapture::event();
        Tc6Test::Clock::reset();
        Tc6Test::Spi::clearScript();
        // The chip reports "reset complete" in STATUS0, and the driver will
        // not configure anything until it sees it. Without this the state
        // machine correctly waits, times out, and retries for ever - which is
        // exactly what it should do against an absent chip.
        Tc6Test::Spi::registers[Tc6Test::Spi::key(
          0,
          static_cast<std::uint16_t>(StandardRegister::status0))] = Status0Bits::resetComplete;
        // Walk the state machine to `running`. The policy above finishes
        // bring-up immediately; the reset states just need their timers.
        for(int i = 0; i < 40; ++i) {
            driver.poll();
            Tc6Test::Clock::advance(std::chrono::milliseconds{5});
            if(driver.ready()) { break; }
        }
        bringUpSaidTwice = LogCapture::saidTwice();
    }

    Fixture(Fixture const&)            = delete;
    Fixture& operator=(Fixture const&) = delete;

    // Hand the driver one MISO chunk and let it process the exchange.
    void deliver(std::vector<std::byte> chunk) {
        Tc6Test::Spi::replyWith(std::move(chunk));
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        driver.poll();
    }

    // The chunks the driver clocked out, MOSI side, data chunks only - one entry per chunk,
    // however many an exchange carried (chunksPerExchange).
    [[nodiscard]] std::vector<std::vector<std::byte>> dataChunksSent() const {
        std::vector<std::vector<std::byte>> out;
        for(auto const& exchange : Tc6Test::Spi::exchanges) {
            if(exchange.mosi.size() % chunkBytes != 0) { continue; }   // a control transaction
            for(std::size_t at = 0; at < exchange.mosi.size(); at += chunkBytes) {
                out.emplace_back(exchange.mosi.begin() + static_cast<std::ptrdiff_t>(at),
                                 exchange.mosi.begin()
                                   + static_cast<std::ptrdiff_t>(at + chunkBytes));
            }
        }
        return out;
    }
};

// ---------------------------------------------------------------------------

void testItReachesRunning() {
    Fixture const f;
    check(f.driver.ready(), "the driver reaches the running state");
    check(f.driver.link() == Kvasir::Link::answering, "link(): answering while running");
    check(Tc6Test::Reset::high, "with the reset line released");
}

// One software reset, one STATUS0 read that sees RESETC. On a LAN8651 every bring-up logged
// "tc6: reset complete" twice, 0.2 ms apart: the read's continuation ran inside
// awaitResetComplete's processCommandQ() and moved the state on, and the same pass then issued
// the read again from the case it had just left - a second bus transaction and a second line
// for one reset.
void testResetCompleteIsReadOnce() {
    Fixture const f;
    auto const    status0 = static_cast<std::uint32_t>(StandardRegister::status0);
    int           reads   = 0;
    for(auto const& exchange : Tc6Test::Spi::exchanges) {
        if(exchange.mosi.size() != Tc6Test::Spi::controlBytes) { continue; }
        // The command header's fields as the harness's register file decodes them
        // (Tc6Harness.hpp control()): WNR bit 29, MMS bits 27:24, ADDR bits 23:8.
        std::uint32_t header = 0;
        for(std::size_t i = 0; i < 4; ++i) {
            header = (header << 8) | static_cast<std::uint8_t>(exchange.mosi[i]);
        }
        bool const isWrite = ((header >> 29) & 1U) != 0;
        if(!isWrite && ((header >> 24) & 0xfU) == 0 && ((header >> 8) & 0xffffU) == status0) {
            ++reads;
        }
    }
    check(f.driver.ready(), "running");
    checkEqual(reads, 1, "bring-up reads STATUS0 once: the read that saw RESETC is not sent again");
    // And the log says so: each of the bring-up's lines once (LogCapture::saidTwice) - the line that showed it on
    // a device, "tc6: reset complete" twice 0.2 ms apart.
    std::string repeated;
    for(auto const& text : f.bringUpSaidTwice) { repeated += " \"" + text + "\""; }
    check(f.bringUpSaidTwice.empty(), "one reset, each line once (said twice:" + repeated + ")");
}

// The oracle itself: a line said twice within one event is found, the same line in the next event is not.
void testALineSaidTwiceInOneEventIsFound() {
    LogCapture::lines.clear();
    LogCapture::event();
    LogCapture::record("tc6: reset complete (STATUS0 {:#010x})", 0x40U);
    LogCapture::record("tc6: ready (revision {}, {} configuration transactions)", 1, 2);
    LogCapture::record("tc6: reset complete (STATUS0 {:#010x})", 0x40U);
    auto const twice = LogCapture::saidTwice();
    check(twice.size() == 1 && twice.front() == "tc6: reset complete (STATUS0 64)",
          "a line said twice in one event is named, once");
    LogCapture::event();
    LogCapture::record("tc6: reset complete (STATUS0 {:#010x})", 0x40U);
    LogCapture::record("tc6: reset complete (STATUS0 {:#010x})", 0x41U);
    check(LogCapture::saidTwice().empty(),
          "the same line in the next event, or with other arguments, is none");
    LogCapture::lines.clear();
}

void testAnIdlePollExchangesAChunk() {
    Fixture f;
    Tc6Test::Spi::exchanges.clear();

    ReceiveFooter footer{};
    footer.synchronised = true;
    f.deliver(misoChunk(footer, {}));

    auto const chunks = f.dataChunksSent();
    check(!chunks.empty(), "an idle poll still exchanges a chunk");
    if(chunks.empty()) { return; }
    auto const header = wordAt(chunks.front(), 0);
    check(bitAt(header, 31), "whose header says data, not control");
    check(!bitAt(header, 21), "with DV clear - there is nothing to send");
    check(hasOddParity(header), "and correct parity");
}

// ---------------------------------------------------------------------------
// Receive: putting a frame back together
// ---------------------------------------------------------------------------

void testASingleChunkFrameIsDelivered() {
    Fixture f;
    Tc6Test::Spi::exchanges.clear();

    // A 60-byte frame that fits in one chunk: SV and EV both set, EBO naming
    // the last byte.
    std::vector<std::byte> frame(60, std::byte{0xa5});
    frame[0]  = std::byte{0xde};   // our MAC, so the software filter accepts it
    frame[1]  = std::byte{0xad};
    frame[2]  = std::byte{0xbe};
    frame[3]  = std::byte{0xef};
    frame[4]  = std::byte{0x00};
    frame[5]  = std::byte{0x03};
    frame[12] = std::byte{0x08};   // an EtherType the stack will look at
    frame[13] = std::byte{0x06};   // ARP - short and harmless

    ReceiveFooter footer{};
    footer.synchronised  = true;
    footer.dataValid     = true;
    footer.startValid    = true;
    footer.endValid      = true;
    footer.endByteOffset = static_cast<std::uint8_t>(frame.size() - 1);

    auto const before = f.driver.stack.host.stats.framesReceived;
    f.deliver(misoChunk(footer, frame));
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "a one-chunk frame reaches the stack");
}

void testAFrameSpanningSeveralChunksIsReassembled() {
    Fixture f;
    Tc6Test::Spi::exchanges.clear();

    // 150 bytes: three chunks of 64, 64 and 22.
    std::vector<std::byte> frame(150, std::byte{0x5a});
    frame[0] = std::byte{0xde};
    frame[1] = std::byte{0xad};
    frame[2] = std::byte{0xbe};
    frame[3] = std::byte{0xef};
    frame[4] = std::byte{0x00};
    frame[5] = std::byte{0x03};

    auto const before = f.driver.stack.host.stats.framesReceived;

    // All three at once. A single poll() drains as many chunks as the footer
    // says are waiting, so feeding them one poll at a time would let the
    // driver run off the end of the script mid-frame and see a zero footer -
    // which it correctly treats as corruption, abandoning the reassembly.
    ReceiveFooter first{};
    first.synchronised           = true;
    first.dataValid              = true;
    first.startValid             = true;
    first.receiveBlocksAvailable = 2;
    Tc6Test::Spi::replyWith(misoChunk(first, {frame.begin(), frame.begin() + 64}));

    ReceiveFooter middle{};
    middle.synchronised           = true;
    middle.dataValid              = true;
    middle.receiveBlocksAvailable = 1;
    Tc6Test::Spi::replyWith(misoChunk(middle, {frame.begin() + 64, frame.begin() + 128}));

    ReceiveFooter last{};
    last.synchronised  = true;
    last.dataValid     = true;
    last.endValid      = true;
    last.endByteOffset = 21;   // 22 valid bytes in this chunk
    Tc6Test::Spi::replyWith(misoChunk(last, {frame.begin() + 128, frame.end()}));

    for(int i = 0; i < 4; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        f.driver.poll();
    }

    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "three chunks become exactly one frame");
}

void testAStartWordOffsetIsHonoured() {
    Fixture f;
    Tc6Test::Spi::exchanges.clear();

    // The frame starts two 32-bit words into the payload. Ignoring SWO would
    // prepend eight bytes of padding to every frame - which parses as a
    // different, wrong frame rather than as an error.
    std::vector<std::byte> frame(48, std::byte{0x11});
    frame[0] = std::byte{0xde};
    frame[1] = std::byte{0xad};
    frame[2] = std::byte{0xbe};
    frame[3] = std::byte{0xef};
    frame[4] = std::byte{0x00};
    frame[5] = std::byte{0x03};

    ReceiveFooter footer{};
    footer.synchronised    = true;
    footer.dataValid       = true;
    footer.startValid      = true;
    footer.startWordOffset = 2;   // eight bytes in
    footer.endValid        = true;
    footer.endByteOffset   = static_cast<std::uint8_t>(8 + frame.size() - 1);

    auto const before = f.driver.stack.host.stats.framesReceived;
    f.deliver(misoChunk(footer, frame, 8));
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "a frame starting at a non-zero start word offset is found");
}

void testADroppedFrameIsNotDelivered() {
    Fixture f;
    Tc6Test::Spi::exchanges.clear();

    std::vector<std::byte> const frame(60, std::byte{0xa5});
    ReceiveFooter                footer{};
    footer.synchronised  = true;
    footer.dataValid     = true;
    footer.startValid    = true;
    footer.endValid      = true;
    footer.frameDropped  = true;   // the MAC says this one is bad
    footer.endByteOffset = 59;

    auto const before = f.driver.stack.host.stats.framesReceived;
    f.deliver(misoChunk(footer, frame));
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               0,
               "a frame the MAC marked bad is not handed up");
    check(f.driver.health().framesDropped > 0, "and the drop is counted");
}

void testAFooterThatFailsItsParityIsNotBelieved() {
    Fixture f;
    Tc6Test::Spi::exchanges.clear();

    // Every field in a corrupt footer is a lie - the credit count, the frame
    // boundaries, the SYNC bit. Acting on any of them is worse than dropping
    // the chunk.
    std::vector<std::byte> const frame(60, std::byte{0xa5});
    ReceiveFooter                footer{};
    footer.synchronised  = true;
    footer.dataValid     = true;
    footer.startValid    = true;
    footer.endValid      = true;
    footer.endByteOffset = 59;

    auto const before = f.driver.stack.host.stats.framesReceived;
    f.deliver(misoChunk(footer, frame, 0, /*breakParity=*/true));

    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               0,
               "a chunk whose footer fails parity is discarded");
    check(f.driver.health().footerParityErrors > 0, "and counted");
    check(f.driver.ready(), "without tearing the link down over one bad word");
}

void testLosingSyncForcesAReinitialisation() {
    Fixture f;
    check(f.driver.ready(), "running to begin with");

    // SYNC can only be cleared by a reset of the chip, so seeing it clear
    // means the chip restarted and has lost its entire configuration.
    ReceiveFooter footer{};
    footer.synchronised = false;
    f.deliver(misoChunk(footer, {}));

    check(!f.driver.ready(), "SYNC clearing takes the driver out of the running state");
    check(f.driver.link() == Kvasir::Link::starting,
          "link(): starting while it brings the chip up again");
    check(f.driver.health().syncLosses > 0, "and is counted");
}

void testAccountingCountersAreFlagged() {
    // The change reporter must be able to tell measuring counters from
    // reporting ones: the chunk counters move on every healthy pass, and the
    // first battery after they landed logged each movement as a critical
    // fault line - three per report interval. The flag is what lets a
    // field-aware visitor skip them while every real fault still lands.
    using Health   = Driver::Health;
    int accounting = 0;
    for(auto const& field : Health::fields()) {
        if(field.accounting) { ++accounting; }
    }
    checkEqual(accounting,
               5,
               "exactly the chunk counters, the exchanges and the polls for credit are accounting");

    Health       current{};
    Health const previous{};
    current.chunks     = 5;   // healthy movement
    current.syncLosses = 1;   // a real fault
    int faults         = 0;
    int skipped        = 0;
    Kvasir::Net::forEachChangedCounter(current, previous, [&](auto const& field, std::uint32_t) {
        if(field.accounting) {
            ++skipped;
        } else {
            ++faults;
        }
    });
    checkEqual(faults, 1, "a real fault still reaches a field-aware visitor");
    checkEqual(skipped, 1, "and the accounting movement is distinguishable from it");
}

void testConfigureLinkAppliesAtTheNextBringup() {
    Fixture f;
    check(f.driver.ready(), "running to begin with");
    checkEqual(f.driver.linkOptions(), 0, "the compiled-in options to begin with");

    // The runtime path LinkCommand uses: replace the options, expect a full
    // re-initialisation, and expect the NEW options to be what the fresh
    // bring-up is constructed from - not the compiled-in ones, which is
    // exactly the regression a careless begin_reset() would produce.
    f.driver.configureLink(7);
    check(!f.driver.ready(), "replacing the link options forces a re-initialisation");

    for(int i = 0; i < 40; ++i) {
        f.driver.poll();
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        if(f.driver.ready()) { break; }
    }
    check(f.driver.ready(), "and the driver comes back on its own");
    checkEqual(NoBringUp::BringUp::lastOptions,
               7,
               "the replaced options are what the new bring-up used");
    checkEqual(f.driver.linkOptions(), 7, "and link_options() reports them");
}

// ---------------------------------------------------------------------------
// Transmit
// ---------------------------------------------------------------------------

void testAStagedFrameIsCutIntoChunks() {
    Fixture f;

    // Give the driver credit to send with, and let it learn that from a footer.
    ReceiveFooter footer{};
    footer.synchronised    = true;
    footer.transmitCredits = 8;
    f.deliver(misoChunk(footer, {}));

    // A 150-byte frame: three chunks, 64 + 64 + 22.
    auto packet = f.driver.stack.host.pool->allocate(150);
    check(static_cast<bool>(packet), "a packet is available to stage");
    if(!packet) { return; }
    auto const data = packet.data();
    for(std::size_t i = 0; i < data.size(); ++i) { data[i] = static_cast<std::byte>(i & 0xff); }
    // A marker, because the stack sends frames of its own and the bus carries
    // whichever went first. Without it this test found an ARP request and
    // reported the driver as chunking wrongly when it was not.
    data[0] = std::byte{0xc0};
    data[1] = std::byte{0xff};
    data[2] = std::byte{0xee};
    data[3] = std::byte{0x00};
    check(f.driver.stagePacket(std::move(packet)), "and it stages");

    Tc6Test::Spi::exchanges.clear();
    for(int i = 0; i < 6; ++i) {
        ReceiveFooter quiet{};
        quiet.synchronised    = true;
        quiet.transmitCredits = 8;
        f.deliver(misoChunk(quiet, {}));
    }

    // The stack sends frames of its own - ARP, and whatever housekeeping the
    // service pass decides on - so find OUR frame by its marker rather than
    // taking whichever one reached the bus first.
    std::vector<std::uint32_t> headers;
    bool                       started = false;
    for(auto const& chunk : f.dataChunksSent()) {
        auto const header = wordAt(chunk, 0);
        if(!bitAt(header, 21)) { continue; }   // DV
        if(!started) {
            bool const isOurs = bitAt(header, 20) && chunk[4] == std::byte{0xc0}
                             && chunk[5] == std::byte{0xff} && chunk[6] == std::byte{0xee};
            if(!isOurs) { continue; }
            started = true;
        }
        headers.push_back(header);
        if(bitAt(header, 14)) { break; }   // EV: the frame is complete
    }
    checkEqual(static_cast<long>(headers.size()), 3, "a 150-byte frame goes out as three chunks");
    if(headers.size() != 3) { return; }

    check(bitAt(headers[0], 20), "the first chunk sets SV");
    check(!bitAt(headers[0], 14), "and not EV");
    check(!bitAt(headers[1], 20) && !bitAt(headers[1], 14), "the middle chunk sets neither");
    check(bitAt(headers[2], 14), "the last chunk sets EV");
    checkEqual(fieldAt(headers[2], 8, 0x3fU),
               21,
               "with EBO naming the last valid byte (22 bytes, so index 21)");
    for(auto const header : headers) {
        check(hasOddParity(header), "every transmit header carries odd parity");
    }
}

void testNothingIsSentWithoutCredit() {
    Fixture f;

    // The chip reports no free buffer. Writing anyway overflows it.
    ReceiveFooter footer{};
    footer.synchronised    = true;
    footer.transmitCredits = 0;
    f.deliver(misoChunk(footer, {}));

    auto packet = f.driver.stack.host.pool->allocate(100);
    if(!packet) { return; }
    check(f.driver.stagePacket(std::move(packet)), "a frame is staged");

    Tc6Test::Spi::exchanges.clear();
    for(int i = 0; i < 4; ++i) {
        ReceiveFooter quiet{};
        quiet.synchronised    = true;
        quiet.transmitCredits = 0;
        f.deliver(misoChunk(quiet, {}));
    }

    bool anyData = false;
    for(auto const& chunk : f.dataChunksSent()) {
        if(bitAt(wordAt(chunk, 0), 21)) { anyData = true; }
    }
    check(!anyData, "no data chunk is written while the chip reports no credit");

    // And once credit appears, it goes.
    ReceiveFooter withCredit{};
    withCredit.synchronised    = true;
    withCredit.transmitCredits = 4;
    f.deliver(misoChunk(withCredit, {}));
    f.deliver(misoChunk(withCredit, {}));

    for(auto const& chunk : f.dataChunksSent()) {
        if(bitAt(wordAt(chunk, 0), 21)) { anyData = true; }
    }
    check(anyData, "and it is sent as soon as the chip reports some");
}

void testAHeaderTheChipRejectedIsCounted() {
    Fixture f;
    Tc6Test::Spi::exchanges.clear();

    ReceiveFooter footer{};
    footer.synchronised = true;
    footer.headerBad    = true;   // the chip saw bad parity from us
    f.deliver(misoChunk(footer, {}));

    check(f.driver.health().headerBad > 0, "the chip reporting a bad header from us is counted");
    check(f.driver.ready(), "and is not by itself a reason to re-initialise");
}

void testACorruptControlEchoIsRefusedAndRetried() {
    // The echo check guards every read the driver ACTS on, not only bring-up.
    // The dangerous one is the STATUS0 read behind EXST: its value is written
    // straight back as write-1-to-clear, so believing a corrupt read wipes
    // real pending events unseen.
    Fixture    f;
    auto const status0
      = Tc6Test::Spi::key(0, static_cast<std::uint16_t>(StandardRegister::status0));
    Tc6Test::Spi::registers[status0] = Status0Bits::receiveBufferOverflow;
    Tc6Test::Spi::written.clear();

    // EXST in a footer makes the driver read STATUS0 on its next poll; that
    // read's echoed header comes back corrupted, as a bus bit error would.
    Tc6Test::Spi::corruptControlEchoes = 1;
    ReceiveFooter footer{};
    footer.synchronised   = true;
    footer.extendedStatus = true;
    f.deliver(misoChunk(footer, {}));
    Tc6Test::Clock::advance(std::chrono::milliseconds{1});
    f.driver.poll();

    check(f.driver.health().controlEchoErrors >= 1, "the corrupt echo is counted");
    check(std::ranges::find(Tc6Test::Spi::written, status0) == Tc6Test::Spi::written.end(),
          "and NO write-back happens on the refused read");

    // The pending flag survived the refusal, so the driver asks again - this
    // time believed - and clears the real event with a write-back.
    for(int i = 0; i < 4; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        f.driver.poll();
    }
    check(std::ranges::find(Tc6Test::Spi::written, status0) != Tc6Test::Spi::written.end(),
          "the retried read is believed and the event is cleared");
    check(f.driver.ready(), "a refused echo is not by itself a reason to re-initialise");
}

// A chip that never grants credit is a WEDGE, and the driver must say so.
//
// This is a failure that once ran for twenty-six minutes on hardware. Every
// existing watchdog watches for a transaction that never
// completes, and in this state every transaction completes perfectly: chunks
// are exchanged, footers arrive, receive keeps working, `ready()` stays true.
// Only the credit never comes, so a staged frame never leaves - and no counter
// moved, no deadline fired, and the device answered nothing while reporting
// itself healthy. From the network it was indistinguishable from a dead board.
//
// The distinction that matters is against `test_nothing_is_sent_without_credit`
// directly above: withholding credit BRIEFLY is correct and must stay silent -
// that is ordinary backpressure. Withholding it for the whole deadline is not.
void testAChipThatNeverGrantsCreditIsReportedAndRestarted() {
    Fixture f;

    auto packet = f.driver.stack.host.pool->allocate(100);
    if(!packet) { return; }
    check(f.driver.stagePacket(std::move(packet)), "a frame is staged");
    check(f.driver.health().transmitStalls == 0, "and nothing is wrong yet");

    // Ordinary backpressure first: a second of zero credit must NOT trip it,
    // or the watchdog would fire on every busy segment.
    for(int i = 0; i < 20; ++i) {
        ReceiveFooter quiet{};
        quiet.synchronised    = true;
        quiet.transmitCredits = 0;
        f.deliver(misoChunk(quiet, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{50});
        f.driver.poll();
    }
    check(f.driver.health().transmitStalls == 0,
          "a second without credit is backpressure, not a stall");

    // Now hold it past the deadline. The chip stays perfectly well behaved in
    // every other respect, which is the whole point.
    for(int i = 0; i < 40; ++i) {
        ReceiveFooter quiet{};
        quiet.synchronised    = true;
        quiet.transmitCredits = 0;
        f.deliver(misoChunk(quiet, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{250});
        f.driver.poll();
        if(f.driver.health().transmitStalls > 0) { break; }
    }

    check(f.driver.health().transmitStalls > 0,
          "a chip that never grants credit is counted as a transmit stall");
    check(!f.driver.ready(), "and the driver re-initialises rather than waiting for ever");
}

void testSendingAgainstAFullChipBufferIsNotAStall() {
    // Wire-limited sending: the driver fills the chip's transmit buffer, so every pass ends on
    // a footer granting nothing, and the next pass gets a little credit and spends it at once.
    // Frames are staged all the time and the credit seen at the check is always zero - yet data
    // moves the whole time. With batching this is a whole download long, and the watchdog used
    // to re-initialise a healthy chip every 5 s of it, each one costing TCP retransmit
    // timeouts.
    Fixture       f;
    ReceiveFooter grant{};
    grant.synchronised    = true;
    grant.transmitCredits = 2;
    ReceiveFooter full{};
    full.synchronised     = true;
    full.transmitCredits  = 0;
    auto const sentBefore = f.driver.health().chunksTx;
    for(int i = 0; i < 80; ++i) {   // 8 s against the 5 s deadline
        for(int k = 0; k < 2; ++k) {
            if(auto packet = f.driver.stack.host.pool->allocate(150)) {
                (void)f.driver.stagePacket(std::move(packet));
            }
        }
        Tc6Test::Spi::replyWith(misoChunk(grant, {}));
        for(int k = 0; k < 60; ++k) { Tc6Test::Spi::replyWith(misoChunk(full, {})); }
        Tc6Test::Clock::advance(std::chrono::milliseconds{100});
        f.driver.poll();
        Tc6Test::Spi::scripted.clear();   // what this pass did not use; the register file stays
    }
    check(f.driver.health().chunksTx - sentBefore > 100, "data chunks went out the whole time");
    checkEqual(f.driver.health().transmitStalls,
               0,
               "and steady sending against a full chip buffer is not a stall");
    check(f.driver.ready(), "so the driver never re-initialised");
}

// The transmit watch's verdict is the footers', so only footers read past its deadline may give it. Judged on the
// footers of the pass before a loop gap, 6 s away from poll() with a frame waiting for credit re-initialised a chip
// whose very next footer granted it: the chip had sent what it held while nobody asked.
ReceiveFooter footerGranting(std::uint8_t credits) {
    ReceiveFooter footer{};
    footer.synchronised    = true;
    footer.transmitCredits = credits;
    return footer;
}

// How many data chunks with a frame in them (DV) the driver has clocked out.
long dataChunksWithAFrame(Fixture const& f) {
    long n = 0;
    for(auto const& chunk : f.dataChunksSent()) {
        n += (wordAt(chunk, 0) & (1U << 21)) != 0 ? 1 : 0;
    }
    return n;
}

// A second of backpressure for the staged frame, a pass every 50 ms, then the application goes away: with the bus
// idle (the once-a-second link read queued at the end of a pass waits for the next one) and no footer the chip
// answered before the gap left unread.
void backpressureThenLeave(Fixture& f) {
    for(int i = 0; i < 20; ++i) {
        f.deliver(misoChunk(footerGranting(0), {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{50});
    }
    for(int i = 0; i < 4 && !f.driver.busIdle(); ++i) {
        f.deliver(misoChunk(footerGranting(0), {}));
    }
    check(f.driver.busIdle(), "the application leaves with the bus idle");
    Tc6Test::Spi::scripted.clear();
}

void testAPollGapWhileAFrameWaitsForCreditIsNoTransmitStall() {
    Fixture f;
    auto    packet = f.driver.stack.host.pool->allocate(100);
    if(!packet) { return; }
    check(f.driver.stagePacket(std::move(packet)), "a frame is staged");
    backpressureThenLeave(f);
    checkEqual(f.driver.health().transmitStalls, 0, "a second without credit is backpressure");
    auto const sent = dataChunksWithAFrame(f);

    Tc6Test::Clock::advance(std::chrono::seconds{6});   // the application was away
    f.deliver(misoChunk(footerGranting(8), {}));
    checkEqual(f.driver.health().transmitStalls,
               0,
               "the first pass back judges no stall on the footers from before the gap");
    check(f.driver.ready(), "  ... the chip is not re-initialised");
    check(dataChunksWithAFrame(f) > sent,
          "  ... and the frame goes out on the credit the pass's footer granted");
    f.deliver(misoChunk(footerGranting(8), {}));
    checkEqual(f.driver.health().transmitStalls, 0, "  ... with no stall behind it");
    check(f.driver.ready(), "  ... the driver still running");
}

// A chip that grants nothing is still a stall: polled steadily, within a few passes of the 5 s deadline (the first
// idle pass after an exchange begun past it); after a loop gap, not at the first pass back - its footers are from
// before the gap - but at one of the next, on a footer the passes back read.
void testATransmitStallIsJudgedOnAFooterReadPastItsDeadline() {
    Fixture f;
    auto    packet = f.driver.stack.host.pool->allocate(100);
    if(!packet) { return; }
    check(f.driver.stagePacket(std::move(packet)), "a frame is staged");
    f.deliver(misoChunk(footerGranting(0), {}));
    auto const from = f.driver.transmitProgressAt_;
    auto       stalledAt{from};
    for(int i = 0; i < 6000 && f.driver.health().transmitStalls == 0; ++i) {
        if(Tc6Test::Spi::scripted.empty()) {
            Tc6Test::Spi::replyWith(misoChunk(footerGranting(0), {}));
        }
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        stalledAt = Tc6Test::Clock::now();
        f.driver.poll();
    }
    checkEqual(f.driver.health().transmitStalls,
               1,
               "polled steadily, a chip that never grants credit is a stall");
    std::printf("  (judged %lld us past the deadline, a pass a millisecond)\n",
                static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(
                                         stalledAt - from - std::chrono::seconds{5})
                                         .count()));
    check(stalledAt - from > std::chrono::seconds{5}
            && stalledAt - from <= std::chrono::seconds{5} + std::chrono::milliseconds{5},
          "  ... within a few passes of the 5 s deadline");
    Tc6Test::Spi::scripted.clear();
    for(int i = 0; i < 80 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... and the driver is back");

    auto next = f.driver.stack.host.pool->allocate(100);
    if(!next) { return; }
    check(f.driver.stagePacket(std::move(next)), "the next frame is staged");
    backpressureThenLeave(f);
    checkEqual(f.driver.health().transmitStalls, 1, "a second without credit is backpressure");
    Tc6Test::Clock::advance(std::chrono::seconds{6});
    f.deliver(misoChunk(footerGranting(0), {}));
    checkEqual(f.driver.health().transmitStalls,
               1,
               "after a gap, the first pass back judges nothing: its footers are from before it");
    int passes = 1;
    for(; passes < 6 && f.driver.health().transmitStalls == 1; ++passes) {
        f.deliver(misoChunk(footerGranting(0), {}));
    }
    std::printf("  (judged at pass %d back)\n", passes);
    checkEqual(f.driver.health().transmitStalls,
               2,
               "  ... a pass after does, on a footer granting nothing read since");
    check(passes <= 3, "  ... within three passes back");
    Tc6Test::Spi::scripted.clear();
    for(int i = 0; i < 80 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... and the driver is back");
}

// ---------------------------------------------------------------------------
// Fault injection: the three kinds this driver now honours.
//
// It used to honour only `tx_drop` and `rx_drop`, so `cmd_q_stall`
// could be armed from the admin port, would report itself armed, and no driver
// code ever asked. The suite duly failed with `fired 0` - which reads like a
// broken device and is in fact a fault kind nothing consumes. That is worse
// than a missing one, because it reports success at being armed.
//
// Each of the three drives a DIFFERENT watchdog, which is the point: they are
// the only way those three recovery paths run anywhere but in a comment.
// ---------------------------------------------------------------------------

void testCmdQStallTripsTheCommandWatchdog() {
    Fixture f;
    check(f.driver.health().commandQStalls == 0, "no stall yet");
    auto const pulls = Tc6Test::Reset::pulls;

    // Arm FIRST, then give the queue something to do: the injected stall is the
    // next request the queue engine hands to the bus, put in flight and never
    // completed - a lost completion - and the watchdog counts only the time a
    // request is in flight. A footer reporting extended status makes the driver
    // queue a STATUS0 read, which is the cheapest real command there is.
    //
    // A count of one is one stall, held until the watchdog answers it - not one
    // poll pass. Nothing disarms it: the watchdog uses the count up.
    //
    // The application away for a second first: the in-flight clock starts with
    // the stalled request, not with the last request before the gap.
    Tc6Test::Clock::advance(std::chrono::seconds{1});
    f.driver.faults().arm(FaultKind::cmdQStall, 1);
    auto const    armedAt = Tc6Test::Clock::now();
    ReceiveFooter withStatus{};
    withStatus.synchronised   = true;
    withStatus.extendedStatus = true;
    f.deliver(misoChunk(withStatus, {}));
    check(f.driver.commandInProgress, "the stalled request is in flight");
    auto stalledAt{armedAt};
    for(int i = 0; i < 40; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{25});
        stalledAt = Tc6Test::Clock::now();
        f.driver.poll();
        if(f.driver.health().commandQStalls > 0) { break; }
    }
    check(f.driver.health().commandQStalls == 1,
          "a command queue that stops retiring trips the watchdog, once");
    check(stalledAt - armedAt > std::chrono::milliseconds{250}
            && stalledAt - armedAt < std::chrono::milliseconds{300},
          "  ... after 250 ms in flight, not before");
    check(f.driver.health().transactionStalls == 0, "  ... before the transaction watchdog");
    check(f.driver.faults().fired == 1 && !f.driver.faults().armed(FaultKind::cmdQStall),
          "  ... which used the one count up, so the stall is over by itself");
    for(int i = 0; i < 80 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... and the driver is back");
    checkEqual(Tc6Test::Reset::pulls - pulls, 1, "  ... through the chip's reset pin, once");
    for(int i = 0; i < 40; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{25});
        f.driver.poll();
    }
    check(f.driver.health().commandQStalls == 1, "  ... with no second stall behind it");
}

// ---------------------------------------------------------------------------
// The command watchdog counts only time a request was in flight.
//
// The application's loop may stay away from poll() as long as it likes: a queue that holds work while nothing is on
// the bus waits for the driver, it has not stalled. Measured from the last command that retired, 6 s between two
// polls with a register read queued (and an EXST pending) counted a command-queue stall and re-initialised a healthy
// chip - and the transaction watchdog behind it, measured from the read's start, would have done the same.
// ---------------------------------------------------------------------------

ReceiveFooter quietFooter() {
    ReceiveFooter footer{};
    footer.synchronised    = true;
    footer.transmitCredits = 8;
    return footer;
}

// Passes 1 ms apart, every footer flagging extended status, until one leaves a register read queued for the next -
// the once-a-second collision counter read (NoBringUp has no link register), which run() queues at its end.
bool untilAReadIsQueued(Fixture& f) {
    for(int i = 0; i < 1500; ++i) {
        auto footer           = quietFooter();
        footer.extendedStatus = true;
        f.deliver(misoChunk(footer, {}));
        if(!f.driver.commandQ.empty()) { return true; }
    }
    return false;
}

void testAPollGapWithAReadQueuedIsNoStall() {
    Fixture f;
    check(untilAReadIsQueued(f), "a pass leaves a register read queued for the next one");
    check(f.driver.extendedStatusPending_, "  ... with an EXST pending");
    check(!f.driver.commandInProgress, "  ... and nothing on the bus");
    auto const busResets = Tc6Test::Spi::resets;
    auto const status0
      = Tc6Test::Spi::key(0, static_cast<std::uint16_t>(StandardRegister::status0));
    Tc6Test::Spi::written.clear();

    Tc6Test::Clock::advance(std::chrono::seconds{6});   // the application was away
    f.deliver(misoChunk(quietFooter(), {}));

    checkEqual(f.driver.health().commandQStalls,
               0,
               "6 s between two polls with work queued is no command-queue stall");
    checkEqual(f.driver.health().transactionStalls, 0, "  ... nor a transaction stall");
    check(f.driver.ready(), "  ... the chip is not re-initialised");
    checkEqual(Tc6Test::Spi::resets - busResets, 0, "  ... nor the bus reset");
    check(std::ranges::find(Tc6Test::Spi::written, status0) != Tc6Test::Spi::written.end(),
          "  ... the pass goes on where the last one stopped: the EXST is acknowledged");
    for(int i = 0; i < 20; ++i) {
        f.deliver(misoChunk(quietFooter(), {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{25});
    }
    checkEqual(f.driver.health().commandQStalls, 0, "  ... and no stall follows");
    check(f.driver.ready(), "  ... the driver still running");
}

// A request in flight when a pass ends, whose completion came while the application was away (the DMA interrupt):
// it was in flight for microseconds, not for the gap.
void testARequestThatCompletesWhileTheApplicationIsAwayIsNoStall() {
    Fixture f;
    Tc6Test::Spi::loseNext = 1;
    f.deliver(misoChunk(quietFooter(), {}));
    check(Tc6Test::Spi::lostPending() && f.driver.commandInProgress,
          "a pass ends with a request in flight");
    auto const busResets = Tc6Test::Spi::resets;

    Tc6Test::Clock::advance(std::chrono::seconds{6});
    Tc6Test::Spi::completeLost();
    f.deliver(misoChunk(quietFooter(), {}));

    checkEqual(f.driver.health().commandQStalls,
               0,
               "a completion that came in the gap is no stall");
    checkEqual(f.driver.health().transactionStalls, 0, "  ... nor a transaction stall");
    check(f.driver.ready(), "  ... the chip is not re-initialised");
    checkEqual(Tc6Test::Spi::resets - busResets, 0, "  ... nor the bus reset");
    checkEqual(f.driver.health().spiErrors,
               0,
               "  ... and the request counts as the success it was");
}

// A request whose completion never comes is the stall the watchdog is for: counted once, 250 ms of in-flight time
// after it went out, and the driver re-initialises and is back by itself.
void testALostCompletionIsOneStallAndTheDriverRecovers() {
    Fixture    f;
    auto const pulls       = Tc6Test::Reset::pulls;
    Tc6Test::Spi::loseNext = 1;
    f.deliver(misoChunk(quietFooter(), {}));
    check(Tc6Test::Spi::lostPending(), "a request is lost");
    auto const lostAt = Tc6Test::Clock::now();
    auto       stalledAt{lostAt};
    for(int i = 0; i < 40 && f.driver.health().commandQStalls == 0; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{25});
        stalledAt = Tc6Test::Clock::now();
        f.driver.poll();
    }
    checkEqual(f.driver.health().commandQStalls,
               1,
               "the lost completion is a command-queue stall, once");
    check(stalledAt - lostAt > std::chrono::milliseconds{250}
            && stalledAt - lostAt < std::chrono::milliseconds{300},
          "  ... 250 ms of in-flight time after the request went out");
    checkEqual(f.driver.health().transactionStalls, 0, "  ... before the transaction watchdog");
    checkEqual(Tc6Test::Spi::staleCallbacks, 1, "  ... the bus reset failed the lost request");
    check(!f.driver.ready(), "  ... and the chip is re-initialised");
    for(int i = 0; i < 80 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... the driver is back by itself");
    checkEqual(Tc6Test::Reset::pulls - pulls, 1, "  ... through the chip's reset pin, once");
    for(int i = 0; i < 40; ++i) {
        f.deliver(misoChunk(quietFooter(), {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{25});
    }
    checkEqual(f.driver.health().commandQStalls, 1, "  ... with no second stall behind it");
    checkEqual(f.driver.health().spiErrors, 0, "  ... and the stale failure ignored");
}

// The first request after a gap, slow to complete (100 ms, inside the deadline): its time in flight starts when it
// went out, not with the request before the gap.
void testASlowRequestAfterAPollGapIsNoStall() {
    Fixture f;
    f.deliver(misoChunk(quietFooter(), {}));
    auto const busResets = Tc6Test::Spi::resets;
    Tc6Test::Clock::advance(std::chrono::seconds{6});
    Tc6Test::Spi::loseNext = 1;
    f.deliver(misoChunk(quietFooter(), {}));
    check(Tc6Test::Spi::lostPending() && f.driver.commandInProgress,
          "the first request after the gap is in flight");
    for(int i = 0; i < 4; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{25});
        f.driver.poll();
    }
    checkEqual(f.driver.health().commandQStalls, 0, "100 ms in flight is no stall");
    Tc6Test::Spi::completeLost();
    f.deliver(misoChunk(quietFooter(), {}));
    checkEqual(f.driver.health().commandQStalls, 0, "  ... nor once it has completed");
    check(f.driver.ready(), "  ... the chip is not re-initialised");
    checkEqual(Tc6Test::Spi::resets - busResets, 0, "  ... nor the bus reset");
}

// The same lost request across a gap: in flight all the time, so the first pass back counts it.
void testALostCompletionAcrossAPollGapIsStillAStall() {
    Fixture f;
    Tc6Test::Spi::loseNext = 1;
    f.deliver(misoChunk(quietFooter(), {}));
    check(Tc6Test::Spi::lostPending(), "a request is lost");
    Tc6Test::Clock::advance(std::chrono::seconds{6});
    f.driver.poll();
    checkEqual(f.driver.health().commandQStalls,
               1,
               "6 s in flight is a stall at the first pass back");
    check(!f.driver.ready(), "  ... and the chip is re-initialised");
    for(int i = 0; i < 80 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... the driver is back by itself");
}

// The deadline is past 250 ms of in-flight time, not at it: a pass that finds the request in flight exactly that long
// counts nothing, the next one does.
void testAPassAtExactlyTheDeadlineCountsNoStall() {
    Fixture f;
    Tc6Test::Spi::loseNext = 1;
    f.deliver(misoChunk(quietFooter(), {}));
    check(Tc6Test::Spi::lostPending(), "a request is lost");
    // poll()'s first look at the clock moves it by 1 us while a request is lost (Tc6Harness Clock::endPending).
    Tc6Test::Clock::current
      = Tc6Test::Spi::lostAt() + std::chrono::milliseconds{250} - std::chrono::microseconds{1};
    f.driver.poll();
    checkEqual(f.driver.health().commandQStalls, 0, "exactly 250 ms in flight is no stall yet");
    check(f.driver.ready(), "  ... the chip is not re-initialised");
    f.driver.poll();   // the pass before spun out its 1 ms budget
    checkEqual(f.driver.health().commandQStalls, 1, "  ... a millisecond later it is one");
}

// A bus whose completions never come at all, for seconds, and a master that never times one out: every request the
// driver sends is lost. The watchdog answers each of them, again and again - one stall per lost request, never two,
// never none - and once the bus is back, so is the driver.
void testABusThatNeverCompletesIsOneStallPerRequestUntilItIsBack() {
    Fixture f;
    Tc6Test::Spi::loseNext = 1000000;
    for(int i = 0; i < 500; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    auto const lost   = 1000000 - Tc6Test::Spi::loseNext;
    auto const stalls = static_cast<int>(f.driver.health().commandQStalls);
    std::printf("  (dead bus: %d requests lost, %d stalls)\n", lost, stalls);
    check(stalls >= 8, "a dead bus for 3 s is a stall every ~260 ms");
    check(lost - stalls == 0 || (lost - stalls == 1 && Tc6Test::Spi::lostPending()),
          "  ... one per lost request: each one counted, once");
    Tc6Test::Spi::loseNext = 0;
    for(int i = 0; i < 400 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... and the driver is back by itself once the bus is");
}

// The injected stall in flight when the application goes away: in flight the whole gap, so the first pass back
// counts it - once, the count used up - and the driver is back by itself.
void testAnInjectedStallAcrossAPollGapIsCountedAtTheFirstPassBack() {
    Fixture f;
    f.driver.faults().arm(FaultKind::cmdQStall, 1);
    f.deliver(misoChunk(quietFooter(), {}));
    check(f.driver.commandInProgress, "the stalled request is in flight");
    Tc6Test::Clock::advance(std::chrono::seconds{6});
    f.driver.poll();
    checkEqual(f.driver.health().commandQStalls, 1, "the first pass back counts the stall");
    checkEqual(f.driver.health().transactionStalls,
               0,
               "  ... as the queue's, not the transaction's");
    check(f.driver.faults().fired == 1 && !f.driver.faults().armed(FaultKind::cmdQStall),
          "  ... which used the one count up");
    for(int i = 0; i < 80 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... and the driver is back by itself");
}

// ---------------------------------------------------------------------------
// A master that finds a request's end only by looking.
//
// The SAM's queued master (Sercom_SPIQueued) has no completion interrupt: a request's end is found by its turn() - or
// by the driver's own look, pollCompletion(), which poll() takes before the watchdog judges - not when it comes. An
// exchange still on the wire when a pass returns reads as in flight across the loop gap behind it, until somebody
// looks. Spi::foundByLook is that master; the time in flight the watchdog may count is the time somebody could have
// seen the request end.
// ---------------------------------------------------------------------------

void testOnALookingMasterAnExchangeThatEndedInAGapIsNoStall() {
    Fixture f;
    Tc6Test::Spi::foundByLook = true;
    f.deliver(misoChunk(quietFooter(), {}));
    check(
      Tc6Test::Spi::onWire() && f.driver.commandInProgress && !f.driver.commandQ.empty(),
      "a pass ends with an exchange over on the wire, its end not found, the rest of it queued");
    auto const busResets = Tc6Test::Spi::resets;
    Tc6Test::Clock::advance(std::chrono::seconds{6});   // the application was away
    f.deliver(misoChunk(quietFooter(), {}));
    checkEqual(f.driver.health().commandQStalls,
               0,
               "the first pass back finds the end: no command-queue stall");
    checkEqual(f.driver.health().transactionStalls, 0, "  ... nor a transaction stall");
    check(f.driver.ready(), "  ... the chip is not re-initialised");
    checkEqual(Tc6Test::Spi::resets - busResets, 0, "  ... nor the bus reset");
    for(int i = 0; i < 20; ++i) {
        f.deliver(misoChunk(quietFooter(), {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{25});
    }
    checkEqual(f.driver.health().commandQStalls, 0, "  ... and no stall follows");
    checkEqual(f.driver.health().spiErrors, 0, "  ... every exchange a success");
}

// The application never runs the master's turn(): the driver's own look carries the bus, and a request that never
// ends is still a stall 250 ms of in-flight time after it went out, as on a master whose interrupt finds the end.
void testOnALookingMasterALostRequestIsAStallAtTheSameDeadline() {
    Fixture f;
    Tc6Test::Spi::foundByLook = true;
    auto const exchanges      = f.driver.health().exchanges;
    for(int i = 0; i < 100; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        f.driver.poll();
    }
    check(f.driver.health().exchanges - exchanges >= 50,
          "the driver's own look carries the exchanges, no turn()");
    checkEqual(f.driver.health().commandQStalls, 0, "  ... and none is a stall");
    Tc6Test::Spi::loseNext = 1;
    for(int i = 0; i < 20 && !Tc6Test::Spi::lostPending(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        f.driver.poll();
    }
    check(Tc6Test::Spi::lostPending(), "a request is lost");
    auto stalledAt{Tc6Test::Spi::lostAt()};
    for(int i = 0; i < 400 && f.driver.health().commandQStalls == 0; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        stalledAt = Tc6Test::Clock::now();
        f.driver.poll();
    }
    checkEqual(f.driver.health().commandQStalls,
               1,
               "the lost request is a command-queue stall, once");
    std::printf("  (counted %lld us after the lost request went out)\n",
                static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(
                                         stalledAt - Tc6Test::Spi::lostAt())
                                         .count()));
    check(stalledAt - Tc6Test::Spi::lostAt() > std::chrono::milliseconds{250}
            && stalledAt - Tc6Test::Spi::lostAt() < std::chrono::milliseconds{254},
          "  ... past 250 ms in flight, at the first pass after them");
    for(int i = 0; i < 80 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... and the driver is back by itself");
}

void testSpiWedgeTripsTheTransactionWatchdog() {
    Fixture f;
    check(f.driver.health().transactionStalls == 0, "no stall yet");

    // Abandon a chunk exchange with the transfer marked in flight: no
    // completion will ever arrive, exactly as a lost DMA completion leaves it.
    f.driver.faults().arm(FaultKind::spiWedge, 1);
    for(int i = 0; i < 40; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{25});
        f.driver.poll();
        if(f.driver.health().transactionStalls > 0) { break; }
    }
    f.driver.faults().disarm();
    check(f.driver.health().transactionStalls > 0,
          "an abandoned chunk exchange trips the transaction watchdog");
}

void testSendOkLostTripsTheTransmitWatchdog() {
    Fixture f;

    auto packet = f.driver.stack.host.pool->allocate(100);
    if(!packet) { return; }
    check(f.driver.stagePacket(std::move(packet)), "a frame is staged");

    // The chip keeps working in every respect except granting credit. This is
    // the hardware failure above, reproduced deliberately. A count of one is
    // one stall held until the 5 s deadline answers it - not one footer (twenty
    // of them arrive before it). Nothing disarms it: the deadline uses it up.
    f.driver.faults().arm(FaultKind::sendOkLost, 1);
    bool restarted = false;
    for(int i = 0; i < 60 && !restarted; ++i) {
        ReceiveFooter footer{};
        footer.synchronised    = true;
        footer.transmitCredits = 8;   // the chip IS offering credit
        f.deliver(misoChunk(footer, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{250});
        f.driver.poll();
        restarted = !f.driver.ready();
    }
    check(restarted, "credit withheld from a staged frame trips the transmit watchdog");
    check(f.driver.faults().fired == 1 && !f.driver.faults().armed(FaultKind::sendOkLost),
          "  ... which used the one count up, so the fault is over by itself");
    for(int i = 0; i < 80 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "  ... and the driver is back");
    checkEqual(f.driver.health().transmitStalls, 1, "  ... one stall, counted once");

    auto next = f.driver.stack.host.pool->allocate(100);
    if(!next) { return; }
    check(f.driver.stagePacket(std::move(next)), "the next frame is staged");
    auto const before = f.dataChunksSent().size();
    for(int i = 0; i < 40; ++i) {
        ReceiveFooter footer{};
        footer.synchronised    = true;
        footer.transmitCredits = 8;
        f.deliver(misoChunk(footer, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{250});
        f.driver.poll();
    }
    bool       sentData = false;
    auto const chunks   = f.dataChunksSent();
    for(std::size_t i = before; i < chunks.size(); ++i) {
        sentData = sentData || (wordAt(chunks[i], 0) & (1U << 21)) != 0;   // DV, the data-valid bit
    }
    check(sentData, "  ... and goes out on the credit the chip grants");
    checkEqual(f.driver.health().transmitStalls, 1, "  ... without a second stall");
}

void testAnArmedWithheldCreditWaitsForAFrame() {
    Fixture f;
    // The stack's own first frames are frames to withhold too. They go out first, on credit; when that is hangs on
    // a random number (RFC 4862 section 5.4.2), so wait for the last of them, the first router solicitation, and two
    // passes more. Then 5.5 s with nothing staged but the second solicitation, slaacRsRetry (4 s) behind the first:
    // what is left is shorter than the deadline behind it.
    auto const& slaac = f.driver.stack.slaac;
    for(int i = 0, behind = 0; i < 40 && behind < 2; ++i) {
        ReceiveFooter footer{};
        footer.synchronised    = true;
        footer.transmitCredits = 8;
        f.deliver(misoChunk(footer, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{250});
        f.driver.poll();
        if(slaac.rsCount != 0) { ++behind; }
    }
    checkEqual(slaac.rsCount, 1, "the stack's own first frames are out");
    f.driver.faults().arm(FaultKind::sendOkLost, 1);
    for(int i = 0; i < 22; ++i) {
        ReceiveFooter footer{};
        footer.synchronised    = true;
        footer.transmitCredits = 8;
        f.deliver(misoChunk(footer, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{250});
        f.driver.poll();
    }
    checkEqual(f.driver.health().transmitStalls, 0, "nothing to withhold while nothing is staged");
    check(f.driver.faults().armed(FaultKind::sendOkLost), "  ... and the count is still there");
    check(f.driver.ready(), "  ... the idle driver is untouched");
    f.driver.faults().disarm();
}

// The erratum-s4 halt has a signature the MAC itself reports: STATS8.TXAIE goes
// non-zero while a frame is staged and no credit comes (every stall observed on
// hardware showed it). The driver must act on it at the probe interval, not the
// 5 s deadline - and must NOT act on a quiet STATS8 (that is backpressure, the
// test above). Mutation-verified: the same loop with the register at 0 is the
// backpressure test's first half.
void testAnInternalTransmitAbortReinitialisesWithinTheProbeInterval() {
    Fixture f;

    auto packet = f.driver.stack.host.pool->allocate(100);
    if(!packet) { return; }
    check(f.driver.stagePacket(std::move(packet)), "a frame is staged");

    // The MAC has given up on a frame: STATS8.TXAIE = 1, and no credit follows.
    Tc6Test::Spi::registers[Tc6Test::Spi::key(1, 0x0210)] = 0x00000001U;
    int polls                                             = 0;
    for(; polls < 20; ++polls) {
        ReceiveFooter quiet{};
        quiet.synchronised    = true;
        quiet.transmitCredits = 0;
        f.deliver(misoChunk(quiet, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{50});
        f.driver.poll();
        if(f.driver.health().transmitStalls > 0) { break; }
    }
    check(f.driver.health().transmitStalls == 1, "a transmit abort with a staged frame is a stall");
    check(polls < 10, "and it is acted on within the probe interval, not the deadline");
    check(f.driver.health().transmitAborts == 1, "the abort is counted");
}

// The probe's other finding: BUFSTS names credit the footers withheld. Not adopted, only said - once an episode, and
// not again within dataPathReportRearm (5 s) of the last time it was said. "Never said" was the clock's epoch, so in
// the first 5 s after the clock's start - a board's boot - nothing was said at all.
long linesSaying(std::string_view prefix) {
    return std::ranges::count_if(LogCapture::lines, [&](LogCapture::Line const& line) {
        return line.format.starts_with(prefix);
    });
}

// Footers granting `credits` every 50 ms, for `span`.
void footersFor(Fixture&                  f,
                std::uint8_t              credits,
                std::chrono::milliseconds span) {
    for(std::chrono::milliseconds t{0}; t < span; t += std::chrono::milliseconds{50}) {
        ReceiveFooter footer{};
        footer.synchronised    = true;
        footer.transmitCredits = credits;
        f.deliver(misoChunk(footer, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{50});
        f.driver.poll();
    }
}

void testCreditTheFootersWithheldIsSaidFromTheStart() {
    Fixture f;
    LogCapture::lines.clear();
    constexpr std::string_view said = "tc6: footers reported no transmit credit";
    // The chip's own view: TXC 8, OA_BUFSTS bits 15:8 (LAN8650/1 DS60001734F 11.1.8).
    auto const bufferStatus
      = Tc6Test::Spi::key(0, static_cast<std::uint16_t>(StandardRegister::bufferStatus));
    Tc6Test::Spi::registers[bufferStatus] = 8U << 8U;

    // A frame staged, and a second of footers granting nothing.
    auto const episode = [&] {
        if(auto packet = f.driver.stack.host.pool->allocate(100)) {
            (void)f.driver.stagePacket(std::move(packet));
        }
        footersFor(f, 0, std::chrono::milliseconds{1000});
    };

    episode();
    checkEqual(linesSaying(said),
               1,
               "credit withheld in the first second after the clock's start is said, once");
    footersFor(f, 8, std::chrono::milliseconds{500});   // the frame leaves: the episode is over
    episode();
    checkEqual(linesSaying(said), 1, "  ... a second episode within 5 s of it is not");
    footersFor(f, 8, std::chrono::milliseconds{4000});
    episode();
    checkEqual(linesSaying(said), 2, "  ... and one after that is said again");
    checkEqual(f.driver.health().transmitStalls, 0, "none of the three was a stall");
}

// OA_BUFSTS from the data sheet alone. The driver and its chip model once shared one wrong constant (the credit read
// from bits 7:0), so a test written against the driver's names passed with it. Here every number is LAN8650/1
// DS60001734F's, as literals: 11.1.8 "Buffer Status Register", name OA_BUFSTS, address 0x000B in MMS 0, TXC[7:0] in
// bits 15:8, RBA[7:0] in bits 7:0; the control header's WNR bit 29, MMS bits 27:24, ADDR bits 23:8 (5.3.1, Table 5-4).
void testBufferStatusBitsFromTheDataSheet() {
    constexpr std::uint16_t    oaBufsts    = 0x000B;   // 11.1.8, MMS 0
    constexpr std::uint32_t    txcAt       = 8;        // TXC[7:0]: bits 15:8
    constexpr std::uint32_t    rbaAt       = 0;        // RBA[7:0]: bits 7:0
    constexpr std::string_view said        = "tc6: footers reported no transmit credit";
    auto const                 bufstsReads = [](std::size_t from) {
        long reads = 0;
        for(auto i = from; i < Tc6Test::Spi::exchanges.size(); ++i) {
            auto const& mosi = Tc6Test::Spi::exchanges[i].mosi;
            if(mosi.size() != Tc6Test::Spi::controlBytes) { continue; }
            auto const header = wordAt(mosi, 0);
            if(((header >> 29) & 1U) == 0 && ((header >> 24) & 0xfU) == 0
               && ((header >> 8) & 0xffffU) == oaBufsts)
            {
                ++reads;
            }
        }
        return reads;
    };
    // A frame staged, and a second of footers granting nothing: the stall watch asks the chip.
    auto const withheld = [](Fixture& f) {
        if(auto packet = f.driver.stack.host.pool->allocate(100)) {
            (void)f.driver.stagePacket(std::move(packet));
        }
        footersFor(f, 0, std::chrono::milliseconds{1000});
    };
    {
        // The chip agrees there is no credit (TXC 0) and holds 7 receive blocks (RBA 7): nothing to say.
        Fixture f;
        LogCapture::lines.clear();
        Tc6Test::Spi::registers[Tc6Test::Spi::key(0, oaBufsts)] = 7U << rbaAt;
        auto const from                                         = Tc6Test::Spi::exchanges.size();
        withheld(f);
        check(bufstsReads(from) >= 1, "the stall watch reads OA_BUFSTS: MMS 0, address 0x000B");
        checkEqual(linesSaying(said),
                   0,
                   "  ... and RBA (bits 7:0) is not taken for transmit credit");
    }
    {
        // The chip names 9 credits (TXC 9) and no receive block: the footers withheld credit, which is said, with 9.
        Fixture f;
        LogCapture::lines.clear();
        Tc6Test::Spi::registers[Tc6Test::Spi::key(0, oaBufsts)] = 9U << txcAt;
        withheld(f);
        checkEqual(linesSaying(said), 1, "TXC (bits 15:8) is the chip's transmit credit");
        auto const line = std::ranges::find_if(LogCapture::lines, [&](LogCapture::Line const& l) {
            return l.format.starts_with(said);
        });
        check(line != LogCapture::lines.end() && line->args.size() > 2 && line->args[2] == "9",
              "  ... and the line names TXC 9");
    }
}

// A transmit episode is one chip's. The stall watch's schedule and what it counted - the next STATS8/BUFSTS
// question, the probes asked, whether the discrepancy was said - were the previous chip's after a re-initialisation:
// a frame staged while the chip came up (an application sends when it likes) found the probe overdue, and the first
// pass of the new chip, before one chunk had been exchanged, asked the stall questions and said "footers reported no
// transmit credit" about footers that had not yet had a chance to grant any.
void testABringUpStartsTheTransmitEpisodeAfresh() {
    Fixture f;
    LogCapture::lines.clear();
    constexpr std::string_view said = "tc6: footers reported no transmit credit";
    auto const                 bufferStatus
      = Tc6Test::Spi::key(0, static_cast<std::uint16_t>(StandardRegister::bufferStatus));
    // A chip that has credit: TXC 8, OA_BUFSTS bits 15:8 (DS60001734F 11.1.8).
    Tc6Test::Spi::registers[bufferStatus] = 8U << 8U;
    footersFor(f, 8, std::chrono::milliseconds{1000});   // an idle second: every pass is progress
    // The chip re-initialised, the options the same.
    f.driver.configureLink(f.driver.linkOptions());
    // The reset begins 300 ms on, past the stall watch's next question (transmitStallProbe, 250 ms); what was staged
    // is dropped (beginReset).
    Tc6Test::Clock::advance(std::chrono::milliseconds{300});
    f.driver.poll();
    if(auto packet = f.driver.stack.host.pool->allocate(100)) {
        check(f.driver.stagePacket(std::move(packet)), "a frame is staged while the chip comes up");
    }
    for(int i = 0; i < 40 && !f.driver.ready(); ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        f.driver.poll();
    }
    check(f.driver.ready(), "the chip is up again");
    auto const exchanged = Tc6Test::Spi::exchanges.size();
    footersFor(f, 8, std::chrono::milliseconds{100});
    long stats8Reads = 0;
    for(auto i = exchanged; i < Tc6Test::Spi::exchanges.size(); ++i) {
        auto const& mosi = Tc6Test::Spi::exchanges[i].mosi;
        if(mosi.size() != Tc6Test::Spi::controlBytes) { continue; }
        // A read of STATS8, MMS 1 address 0x0210 (DS60001734F Table 11-1, 11.2.34) - the stall watch's first
        // question; the header's WNR bit 29, MMS bits 27:24, ADDR bits 23:8 (5.3.1, Table 5-4).
        auto const header = wordAt(mosi, 0);
        if(((header >> 29) & 1U) == 0 && ((header >> 24) & 0xfU) == 1
           && ((header >> 8) & 0xffffU) == 0x0210)
        {
            ++stats8Reads;
        }
    }
    checkEqual(stats8Reads, 0, "the new chip's first passes ask no stall question");
    checkEqual(linesSaying(said), 0, "  ... and say no discrepancy");
    checkEqual(f.driver.health().transmitStalls, 0, "  ... and none is a stall");
    auto const chunks  = f.dataChunksSent();
    bool       carried = false;
    for(auto const& chunk : chunks) { carried = carried || (wordAt(chunk, 0) & (1U << 21)) != 0; }
    check(carried, "the frame goes out on the credit the first footers grant");
}

// The data-path line says when an episode starts: at the first error, and at the first after dataPathReportRearm
// (5 s) without one. Its rearm was decided only by a STATUS0 read that showed no data-path error, and on a link at
// its ceiling the reads behind EXST are the errors themselves: after the first episode no later one was said.
void testEachDataPathEpisodeIsSaid() {
    Fixture f;
    LogCapture::lines.clear();
    constexpr std::string_view said = "tc6: chip reported a data-path error";
    auto const                 status0
      = Tc6Test::Spi::key(0, static_cast<std::uint16_t>(StandardRegister::status0));
    auto const overflow = [&] {
        Tc6Test::Spi::registers[status0] = Status0Bits::receiveBufferOverflow;   // RXBOE
        ReceiveFooter footer{};
        footer.synchronised   = true;
        footer.extendedStatus = true;
        f.deliver(misoChunk(footer, {}));
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        f.driver.poll();
    };
    overflow();
    checkEqual(linesSaying(said), 1, "the first data-path error is said");
    // Footers without EXST between them: STATUS0 is not read, so no read shows the error gone.
    for(int i = 0; i < 3; ++i) {
        footersFor(f, 8, std::chrono::milliseconds{2000});
        overflow();
    }
    checkEqual(linesSaying(said),
               1,
               "  ... errors 2 s apart are one episode, not said again 6 s after its first");
    footersFor(f, 8, std::chrono::milliseconds{6000});
    overflow();
    checkEqual(linesSaying(said),
               2,
               "  ... one after 6 s without any begins the next, and is said");
    checkEqual(f.driver.health().dataPathErrors, 5, "every one of them counted");
}

// ---------------------------------------------------------------------------
// The SPI master's failures (on the queued master: Result::failed / a refused submit)
// ---------------------------------------------------------------------------

void testAFailedTransferIsCountedAndCarriedOn() {
    Fixture    f;
    auto const errors      = f.driver.health().spiErrors;
    auto const resets      = Tc6Test::Spi::resets;
    Tc6Test::Spi::failNext = 1;
    ReceiveFooter footer{};
    footer.synchronised = true;
    f.deliver(misoChunk(footer, {}));
    f.deliver(misoChunk(footer, {}));
    checkEqual(f.driver.health().spiErrors - errors, 1, "the failed transfer is counted");
    check(f.driver.ready(), "and the driver carries on: no re-initialisation");
    checkEqual(Tc6Test::Spi::resets - resets, 0, "nor a bus reset");
}

void testARefusedTransferIsCountedAndCarriedOn() {
    Fixture    f;
    auto const errors        = f.driver.health().spiErrors;
    Tc6Test::Spi::refuseNext = 1;
    ReceiveFooter footer{};
    footer.synchronised = true;
    f.deliver(misoChunk(footer, {}));
    f.deliver(misoChunk(footer, {}));
    checkEqual(Tc6Test::Spi::refused, 1, "the master refused one");
    checkEqual(f.driver.health().spiErrors - errors, 1, "counted like a failed transfer");
    check(f.driver.ready(), "and the driver carries on");
}

void testAReinitialisationResetsTheBusFirst() {
    Fixture       f;
    auto const    pulls  = Tc6Test::Reset::pulls;
    auto const    resets = Tc6Test::Spi::resets;
    ReceiveFooter footer{};
    footer.synchronised = false;   // the chip restarted: a full re-initialisation
    f.deliver(misoChunk(footer, {}));
    check(!f.driver.ready(), "re-initialising");
    check(Tc6Test::Spi::resets - resets >= 1, "the bus is reset before the chain is dropped");
    f.driver.poll();
    checkEqual(Tc6Test::Reset::pulls - pulls, 1, "and the chip's reset pin goes low");
}

// ---------------------------------------------------------------------------
// Several chunks per exchange (DefaultTraits::chunksPerExchange): what one
// CS_N assertion may carry, and that each chunk of it is judged on its own.
// ---------------------------------------------------------------------------

// A frame for us that fits one chunk: our MAC, ARP's EtherType, `fill` after.
std::vector<std::byte> oneChunkFrame(std::byte fill) {
    std::vector<std::byte> frame(60, fill);
    for(std::size_t i = 0; i < 6; ++i) {
        frame[i] = std::array{std::byte{0xde},
                              std::byte{0xad},
                              std::byte{0xbe},
                              std::byte{0xef},
                              std::byte{0x00},
                              std::byte{0x03}}[i];
    }
    frame[12] = std::byte{0x08};
    frame[13] = std::byte{0x06};
    return frame;
}

ReceiveFooter wholeFrameFooter(std::size_t bytes) {
    ReceiveFooter footer{};
    footer.synchronised  = true;
    footer.dataValid     = true;
    footer.startValid    = true;
    footer.endValid      = true;
    footer.endByteOffset = static_cast<std::uint8_t>(bytes - 1);
    return footer;
}

// The exchanges after the fixture's own, data ones only, by size in chunks.
std::vector<std::size_t> dataExchangeSizes() {
    std::vector<std::size_t> out;
    for(auto const& exchange : Tc6Test::Spi::exchanges) {
        if(exchange.mosi.size() % chunkBytes == 0) {
            out.push_back(exchange.mosi.size() / chunkBytes);
        }
    }
    return out;
}

void testAnExchangeReadsWhatTheChipHasWaiting() {
    Fixture f;
    // A footer saying four chunks wait, then the four: one 150-byte frame and one 60-byte one.
    ReceiveFooter announce{};
    announce.synchronised           = true;
    announce.receiveBlocksAvailable = 4;
    std::vector<std::byte> big(150, std::byte{0x5a});
    auto const             small = oneChunkFrame(std::byte{0x11});
    std::ranges::copy(std::span{small}.first(6), big.begin());
    ReceiveFooter first{};
    first.synchronised           = true;
    first.dataValid              = true;
    first.startValid             = true;
    first.receiveBlocksAvailable = 3;
    ReceiveFooter middle{};
    middle.synchronised           = true;
    middle.dataValid              = true;
    middle.receiveBlocksAvailable = 2;
    ReceiveFooter last{};
    last.synchronised           = true;
    last.dataValid              = true;
    last.endValid               = true;
    last.endByteOffset          = 21;
    last.receiveBlocksAvailable = 1;
    Tc6Test::Spi::replyWith(misoChunk(announce, {}));
    Tc6Test::Spi::replyWith(misoChunk(first, {big.begin(), big.begin() + 64}));
    Tc6Test::Spi::replyWith(misoChunk(middle, {big.begin() + 64, big.begin() + 128}));
    Tc6Test::Spi::replyWith(misoChunk(last, {big.begin() + 128, big.end()}));
    Tc6Test::Spi::replyWith(misoChunk(wholeFrameFooter(small.size()), small));
    Tc6Test::Spi::exchanges.clear();
    auto const before = f.driver.stack.host.stats.framesReceived;
    Tc6Test::Clock::advance(std::chrono::milliseconds{1});
    f.driver.poll();

    auto const sizes = dataExchangeSizes();
    check(sizes.size() >= 2 && sizes[0] == 1 && sizes[1] == 4,
          "the footer's RCA of four sizes the next exchange: four chunks under one CS_N");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               2,
               "and both frames in it arrive");
}

void testABatchNeverExceedsChunksPerExchange() {
    Fixture       f;
    ReceiveFooter announce{};
    announce.synchronised           = true;
    announce.receiveBlocksAvailable = 31;
    Tc6Test::Spi::replyWith(misoChunk(announce, {}));
    Tc6Test::Spi::exchanges.clear();
    Tc6Test::Clock::advance(std::chrono::milliseconds{1});
    f.driver.poll();
    auto const sizes = dataExchangeSizes();
    check(sizes.size() >= 2 && sizes[1] == Kvasir::Tc6::DefaultTraits::chunksPerExchange,
          "31 chunks waiting are read chunksPerExchange at a time");
}

void testATransmitBatchStopsAtTheCredits() {
    Fixture f;
    // Two credits per footer, a 300-byte frame (five chunks) staged.
    ReceiveFooter two{};
    two.synchronised    = true;
    two.transmitCredits = 2;
    f.deliver(misoChunk(two, {}));
    auto packet = f.driver.stack.host.pool->allocate(300);
    check(static_cast<bool>(packet), "a packet to stage");
    if(!packet) { return; }
    std::ranges::fill(packet.data(), std::byte{0x77});
    check(f.driver.stagePacket(std::move(packet)), "and it stages");
    Tc6Test::Spi::exchanges.clear();
    for(int i = 0; i < 8; ++i) { f.deliver(misoChunk(two, {})); }

    std::size_t most  = 0;
    bool        ended = false;
    for(auto const& exchange : Tc6Test::Spi::exchanges) {
        if(exchange.mosi.size() % chunkBytes != 0) { continue; }
        std::size_t data = 0;
        for(std::size_t at = 0; at < exchange.mosi.size(); at += chunkBytes) {
            std::vector<std::byte> const chunk(
              exchange.mosi.begin() + static_cast<std::ptrdiff_t>(at),
              exchange.mosi.begin() + static_cast<std::ptrdiff_t>(at + chunkBytes));
            auto const header = wordAt(chunk, 0);
            if(bitAt(header, 21)) { ++data; }
            if(bitAt(header, 21) && bitAt(header, 14)) { ended = true; }
        }
        most = std::max(most, data);
    }
    check(most == 2, "no exchange writes more data chunks than the last footer granted (two)");
    check(ended, "and the five-chunk frame is completed across exchanges");
}

void testAFooterFailingParityMidBatchCostsOnlyItsChunk() {
    Fixture       f;
    ReceiveFooter announce{};
    announce.synchronised           = true;
    announce.receiveBlocksAvailable = 3;
    auto const x                    = oneChunkFrame(std::byte{0x21});
    auto const y                    = oneChunkFrame(std::byte{0x22});
    Tc6Test::Spi::replyWith(misoChunk(announce, {}));
    Tc6Test::Spi::replyWith(misoChunk(wholeFrameFooter(x.size()), x));
    Tc6Test::Spi::replyWith(
      misoChunk(wholeFrameFooter(x.size()), x, 0, true));   // its footer is corrupt
    Tc6Test::Spi::replyWith(misoChunk(wholeFrameFooter(y.size()), y));
    // The announcement of the stack's address waits for credit, and the driver looks for some once more.
    ReceiveFooter none{};
    none.synchronised = true;
    Tc6Test::Spi::replyWith(misoChunk(none, {}));
    auto const before  = f.driver.stack.host.stats.framesReceived;
    auto const parity0 = f.driver.health().footerParityErrors;
    Tc6Test::Clock::advance(std::chrono::milliseconds{1});
    f.driver.poll();
    checkEqual(f.driver.health().footerParityErrors - parity0,
               1,
               "the corrupt footer in the middle of a batch is counted");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               2,
               "and the chunks around it still deliver their frames");
}

void testLosingSyncMidBatchStopsTheBatch() {
    Fixture       f;
    ReceiveFooter announce{};
    announce.synchronised           = true;
    announce.receiveBlocksAvailable = 3;
    auto const    x                 = oneChunkFrame(std::byte{0x31});
    ReceiveFooter unsynced          = wholeFrameFooter(x.size());
    unsynced.synchronised           = false;
    Tc6Test::Spi::replyWith(misoChunk(announce, {}));
    Tc6Test::Spi::replyWith(misoChunk(wholeFrameFooter(x.size()), x));
    Tc6Test::Spi::replyWith(misoChunk(unsynced, x));
    Tc6Test::Spi::replyWith(misoChunk(wholeFrameFooter(x.size()), x));
    auto const before = f.driver.stack.host.stats.framesReceived;
    auto const syncs0 = f.driver.health().syncLosses;
    Tc6Test::Clock::advance(std::chrono::milliseconds{1});
    f.driver.poll();
    checkEqual(f.driver.health().syncLosses - syncs0,
               1,
               "a chip that lost SYNC mid-batch forces the restart");
    checkEqual(f.driver.stack.host.stats.framesReceived - before,
               1,
               "and nothing after it in the batch is believed");
}

// The application's multicast calls reach the stack: a join, its leave, a second leave refused.
void testJoinAndLeaveReachTheStack() {
    Fixture                   f;
    Kvasir::Net::IpAddr const group{Kvasir::Net::Ipv4Address{"239.0.0.9"}};
    check(f.driver.joinMulticast(group), "joinMulticast reaches the stack");
    check(f.driver.leaveMulticast(group), "leaveMulticast leaves the group it joined");
    check(!f.driver.leaveMulticast(group), "and a second leave is refused");
}

}   // namespace

int main() {
    // Provoked on purpose: the faults this test drives the chip model and its link through, each said by the
    // driver as it meets it.
    UcLogShim::allow("tc6: SYNC lost - the chip reset itself, re-initialising");
    UcLogShim::allow("tc6: no transmit credit for {} with a frame staged - BUFSTS {:#010x}");
    UcLogShim::allow(
      "tc6:   rx side: last footer DV {} SV {} EV {} RCA {} dropped {} sync {}; {} data");
    UcLogShim::allow(
      "tc6:   tx side: STATUS0 {:#010x} STATUS1 {:#010x}; staged frame {} bytes, {} of");
    UcLogShim::allow("tc6: no transmit credit for {} with a frame staged");
    UcLogShim::allow(
      "tc6: MAC aborted a transmission internally ({} TXAIE) with a frame staged and no");
    UcLogShim::allow(
      "tc6: footers reported no transmit credit for {}, BUFSTS {:#010x} says TXC {}");
    UcLogShim::allow("tc6: chip reported a data-path error (STATUS0 {:#010x})");
    UcLogShim::allow("tc6: command queue stalled - re-initialising");
    UcLogShim::allow("tc6: FAULT spi_wedge - abandoning a chunk exchange");
    UcLogShim::allow("tc6: chunk exchange stalled - re-initialising");
    UcLogShim::allow("tc6: control echo mismatch - MOSI {::#04x} MISO {::#04x}");
    UcLogShim::allow("tc6: RESETC never appeared - starting over");
    std::printf("bring-up to running\n");
    testItReachesRunning();
    testResetCompleteIsReadOnce();
    testALineSaidTwiceInOneEventIsFound();
    testAnIdlePollExchangesAChunk();

    std::printf("receive: reassembly\n");
    testASingleChunkFrameIsDelivered();
    testAFrameSpanningSeveralChunksIsReassembled();
    testAStartWordOffsetIsHonoured();
    testADroppedFrameIsNotDelivered();
    testAFooterThatFailsItsParityIsNotBelieved();
    testLosingSyncForcesAReinitialisation();
    testAccountingCountersAreFlagged();
    testConfigureLinkAppliesAtTheNextBringup();
    testJoinAndLeaveReachTheStack();

    std::printf("several chunks per exchange\n");
    testAnExchangeReadsWhatTheChipHasWaiting();
    testABatchNeverExceedsChunksPerExchange();
    testATransmitBatchStopsAtTheCredits();
    testAFooterFailingParityMidBatchCostsOnlyItsChunk();
    testLosingSyncMidBatchStopsTheBatch();

    std::printf("transmit\n");
    testAStagedFrameIsCutIntoChunks();
    testNothingIsSentWithoutCredit();
    testAChipThatNeverGrantsCreditIsReportedAndRestarted();
    testSendingAgainstAFullChipBufferIsNotAStall();
    testAPollGapWhileAFrameWaitsForCreditIsNoTransmitStall();
    testATransmitStallIsJudgedOnAFooterReadPastItsDeadline();
    testAnInternalTransmitAbortReinitialisesWithinTheProbeInterval();
    testCreditTheFootersWithheldIsSaidFromTheStart();
    testBufferStatusBitsFromTheDataSheet();
    testABringUpStartsTheTransmitEpisodeAfresh();
    testEachDataPathEpisodeIsSaid();

    std::printf("fault injection\n");
    testCmdQStallTripsTheCommandWatchdog();
    testSpiWedgeTripsTheTransactionWatchdog();
    testSendOkLostTripsTheTransmitWatchdog();
    testAnArmedWithheldCreditWaitsForAFrame();
    testAHeaderTheChipRejectedIsCounted();
    testACorruptControlEchoIsRefusedAndRetried();

    std::printf("SPI failures\n");
    testAFailedTransferIsCountedAndCarriedOn();
    testARefusedTransferIsCountedAndCarriedOn();
    testAReinitialisationResetsTheBusFirst();

    std::printf("the command watchdog counts in-flight time\n");
    testAPollGapWithAReadQueuedIsNoStall();
    testARequestThatCompletesWhileTheApplicationIsAwayIsNoStall();
    testALostCompletionIsOneStallAndTheDriverRecovers();
    testASlowRequestAfterAPollGapIsNoStall();
    testALostCompletionAcrossAPollGapIsStillAStall();
    testAPassAtExactlyTheDeadlineCountsNoStall();
    testABusThatNeverCompletesIsOneStallPerRequestUntilItIsBack();
    testAnInjectedStallAcrossAPollGapIsCountedAtTheFirstPassBack();

    std::printf("a master that finds a request's end only by looking\n");
    testOnALookingMasterAnExchangeThatEndedInAGapIsNoStall();
    testOnALookingMasterALostRequestIsAStallAtTheSameDeadline();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

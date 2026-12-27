// The W5500 driver's receive path, driven by a chip whose RX ring and pointers say anything at all.
//
// WHY THIS TARGET EXISTS
//
// W5500Raw takes its receive turn from what it reads: Sn_RX_RSR (twice, until two reads agree, a bounded number of
// times), Sn_RX_RD with it, then at that address a 2-byte record length that counts itself, the frame, the next
// length - and at the end of a batch it writes Sn_RX_RD back from its own arithmetic. A length that does not fit,
// a size that is torn, a ring that is full and does not drain: each has its own path (a whole-ring flush, the
// stuck-full counter), and a wrong one leaves the read pointer somewhere no record starts. Its unit test answers
// those reads from a model of the chip, which is precisely the input class that cannot find a missing bound.
//
// WHAT THE INPUT MEANS
//
// The driver is brought up against the model (W5500Harness.hpp). The first byte says which reads the input
// answers from then on (Chip::Reads: bit 0 the RX ring's bytes, bit 1 the RX pointer registers, bit 2 every other
// register - link, version, socket status, the TX pointers; none = the first two). Its bits 3 to 7 select
// the faults of the scripted phase (BusFaults.hpp; the stuck flag: a frame is out only after 1000 looks for its
// end); not 0, the two bytes behind it place them. The rest is what those reads return, in the
// order the driver makes them. The model still sees every access, so its address counters
// and the Sn_RX_RD the driver writes move as a real chip's would. Frames arrive from the wire and frames are
// staged along the way, so there are records in the ring and SENDs in flight.
//
// THE ORACLE
//
// ASan/UBSan for the parsing - a length taken from the input must never index past a buffer. And liveness: once the
// input is used up, the faults are gone and the chip answers sanely again, the driver has to be ready within its own
// bounds, and a UDP datagram from the wire has to reach a bound socket - after the ring left by the input is dealt
// with, within three tries (each lost one is a frame the driver's resync cost, and a turn that loses all three never
// recovered). And the transmit side's one rule, whatever fails on the bus: no SEND into a frame still going out.

#include "BusFaults.hpp"
#include "TestKey.hpp"
#include "W5500Harness.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/W5500_raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using W5500Test::Chip;
using W5500Test::Spi;
using FuzzClock = W5500Test::Clock;

namespace {

void require(bool holds) {
    if(!holds) { __builtin_trap(); }
}

struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 2,
                                                    .listeners   = 1,
                                                    .rxBytes     = 2048,
                                                    .txBytes     = 2048,
                                                    .oooBlocks   = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
    // On, so the injected faults reach the driver's and the stack's fault points.
    static constexpr bool faultInjection = true;
};

struct Config {
    using Traits = Kvasir::Net::ResolvedTraits<Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:01"_mac;

    static constexpr std::string_view hostname = "w5500-fuzz";

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(41'670'000);   // the fake master takes any clock

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.66"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

using Driver = W5500Raw<FuzzClock, Spi, W5500Test::ChipSelect, W5500Test::Reset, Config>;

// One main-loop pass. In bring-up, one that put nothing on the bus is the driver waiting (a back-off, a reset pulse):
// time then moves in larger steps, so its second-scale bounds are reached within an input. Not once it runs: the pass
// of a resync is one as well, and the frame on the wire would be out behind it.
void pass(Driver& driver) {
    auto const requests = Spi::requests;
    driver.poll();
    Spi::turn();
    FuzzClock::advance(!driver.ready() && Spi::requests == requests ? 5000us : 200us);
}

bool runUntilReady(Driver&                   driver,
                   std::chrono::milliseconds limit) {
    auto const end = FuzzClock::now() + limit;
    while(!driver.ready() && FuzzClock::now() < end) { pass(driver); }
    return driver.ready();
}

// A frame arrives from the wire - when the ring has room for it, as on the chip, which drops what does not fit.
void arrive(std::span<std::byte const> frame) {
    if(Chip::receivedSize() + frame.size() + 2 >= Chip::bufferBytes) { return; }
    Chip::receive(frame);
}

std::vector<std::byte> frameForUs(std::size_t size) {
    std::vector<std::byte> frame(size, std::byte{0x5a});
    std::ranges::copy(Config::mac.octets, frame.begin());
    frame[12] = std::byte{0x88};   // a local experimental EtherType: counted, not answered
    frame[13] = std::byte{0xb5};
    return frame;
}

void stage(Driver&     driver,
           std::size_t size) {
    auto packet = driver.stack.host.pool->allocate(size);
    if(!packet) { return; }
    std::ranges::fill(packet.data(), std::byte{0x42});
    (void)driver.stagePacket(std::move(packet));
}

constexpr std::uint16_t oraclePort = 9000;
constexpr std::byte     oracleMark{0xc3};

// A UDP datagram for the oracle port, every byte of its payload the mark.
std::vector<std::byte> oracleDatagram() {
    Ipv4Address const      from{"192.0.2.9"};
    Ipv4Address const      to{Config::ipConfig.ownIp};
    std::vector<std::byte> udp(8 + 32, oracleMark);
    storeBigEndian<std::uint16_t>(udp, 0, 40000);
    storeBigEndian<std::uint16_t>(udp, 2, oraclePort);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    storeBigEndian<std::uint16_t>(udp, 6, 0);
    storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(from, to, 17, udp));

    std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
    std::ranges::copy(Config::mac.octets, frame.begin());
    std::ranges::copy(MacAddress{"02:00:00:00:00:aa"}.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
    frame[14 + 8] = std::byte{64};
    frame[14 + 9] = static_cast<std::byte>(std::to_underlying(IpProto::udp));
    std::ranges::copy(from.octets, frame.begin() + 14 + 12);
    std::ranges::copy(to.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(udp, frame.begin() + 14 + 20);
    return frame;
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    if(size < 1) { return 0; }
    // A whole driver per input: state carried across inputs would make a finding depend on everything run before it.
    FuzzClock::reset();
    Chip::clear();
    Spi::clear();
    Kvasir::Net::FaultInjectorT<true>::instance().disarm();

    Driver driver{NetFuzz::testKey()};
    require(runUntilReady(driver, 1000ms));   // against the model, bring-up always ends
    for(int i = 0; i < 20; ++i) {
        pass(driver);
    }   // the stack's own first frames, out before the faults

    auto&          injector = Kvasir::Net::FaultInjectorT<true>::instance();
    unsigned const reads    = data[0] & (Chip::rxRing | Chip::rxPointers | Chip::allRegisters);
    unsigned const selector = static_cast<unsigned>(data[0]) >> 3U;
    std::size_t    from     = 1;
    bool           stuck    = false;
    if(selector != 0) {
        if(size < 3) { return 0; }
        auto const faults = NetFuzz::BusFaults::read(selector, data[1], data[2]);
        faults.arm<Spi>(injector);
        stuck = faults.bus == NetFuzz::BusFaults::Bus::stuck;
        from  = 3;
    }
    Chip::scripted = reads != 0 ? reads : (Chip::rxRing | Chip::rxPointers);
    Chip::script   = std::span{data + from, size - from};
    // A frame takes its time on a 10 Mbit/s wire, or does not end.
    if(stuck) {
        Chip::outAfterLooks = 1000;
    } else {
        Chip::wireTimePerOctet = 800ns;
    }
    // Sn_IR and the TX pointers are the chip's own, and every frame ends: what the driver knows of its SENDs is true.
    bool const sendsAreKnown = !stuck && (Chip::scripted & Chip::allRegisters) == 0;
    // Bounded in passes as well as in bytes: a driver that stops reading (it is waiting out a back-off) must not
    // make one input run for ever.
    constexpr int maxPasses = 6000;
    // The frames are short: the model moves every byte one at a time, and what is under test is the arithmetic on
    // the lengths and pointers, not the size of the frames (one full-size frame in eight to cross the ring's end).
    for(int i = 0; i < maxPasses && !Chip::script.empty(); ++i) {
        if(i % 5 == 0) {
            arrive(frameForUs(i % 40 == 0 ? 1514 : 60 + static_cast<std::size_t>(i % 7) * 40));
        }
        if(i % 7 == 0 && driver.ready()) {
            // One in four behind a full one and a short one: SENDs that wait for the wire, several passes long.
            if(i % 28 == 0) {
                stage(driver, 1514);
                stage(driver, 60);
            }
            stage(driver, 60 + static_cast<std::size_t>(i % 5) * 60);
        }
        pass(driver);
    }
    Chip::script        = {};
    Chip::scripted      = 0;
    Chip::outAfterLooks = 0;
    NetFuzz::BusFaults::clear<Spi>(injector);

    // The chip is sane again. Ready within the driver's own bounds: the longest is the link patience and one
    // back-off.
    require(runUntilReady(driver, 10000ms));
    // Whatever the input left in the ring is read, or flushed, by the next receive turns - and a chain or a queue it
    // left standing is found by its watchdog, 250 ms at most.
    for(auto const end = FuzzClock::now() + 300ms; FuzzClock::now() < end;) { pass(driver); }
    require(runUntilReady(driver, 10000ms));

    auto socket = driver.openUdp(oraclePort);
    require(static_cast<bool>(socket));
    auto const datagram = oracleDatagram();
    bool       arrived  = false;
    for(int attempt = 0; attempt < 3 && !arrived; ++attempt) {
        arrive(datagram);
        for(int i = 0; i < 100 && !arrived; ++i) {
            pass(driver);
            while(auto d = socket.receive()) {
                auto const payload = d->data;
                arrived            = arrived
                                  || (payload.size() == 32 && std::ranges::all_of(payload, [](std::byte b) {
                               return b == oracleMark;
                                      }));
            }
        }
    }
    require(arrived);
    // A SEND into the frame of the one before sends both as one (datasheet 4.2, Sn_TX_RD).
    if(sendsAreKnown) { require(Chip::earlySends == 0); }
    return 0;
}

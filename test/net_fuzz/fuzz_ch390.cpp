// The CH390 driver, driven by a chip that answers anything at all.
//
// WHY THIS TARGET EXISTS
//
// Like fuzz_tc6, this fuzzes what arrives from the BUS rather than from the network. A bus is usually trusted, so
// its parsers get written as if the bytes were well formed - and every decision Ch390Raw makes is taken from a byte
// it read: the status that says whether a record waits, the byte at the read address that says whether that is a
// record, a record's length, the transmit request bit, the link bit. Its unit tests answer those reads from a model
// of the chip, which is precisely the input class that cannot find a missing bound.
//
// WHAT THE INPUT MEANS
//
// The driver is brought up against the model (Ch390Harness.hpp). From then on every byte it READS is taken from the
// fuzzer's input, in the order it reads them - register values, peeks, record headers, record bodies - until the
// input is used up. The model still sees every access, so the chip's memory addresses move as a real chip's would:
// what is under test is a chip whose answers are arbitrary, not one whose address counters are. Frames are staged
// along the way, so the transmit chain reads its request bit from the input too.
//
// The input's last byte is not read by the driver: its two low bits say how many resets of the receive addresses
// meet a frame that is arriving, which leaves the model's write address below the ring (what the part does, see
// the harness) - whatever the scripted read-back then tells the driver about it. Its bit 2 makes one memory write
// of the sane phase after it short (the harness's shortMemoryWrite: the chip's transmit write address left behind
// where it sends from). Its bits 3 to 7 select the faults of the scripted phase (BusFaults.hpp; the stuck flag:
// TXREQ that never clears, or with an odd placement byte NSR.RXRDY stuck set); not 0, the two bytes before it place
// them and are not read either.
//
// THE ORACLE
//
// ASan/UBSan for the parsing - a length taken from the input must never index past a buffer. And liveness: once the
// input is used up, the faults are gone and the chip answers sanely again, the driver has to be ready within its own
// bounds and the next frame from the wire has to reach the stack. A driver that the garbage left waiting for something
// that will never come - reception switched off, a read address nothing resets, a write address left below the ring, a
// chain flag nothing clears - traps here. The same for transmission: after the housekeeping turns, a frame staged goes
// out whole, also when a memory write was taken short meanwhile.

#include "BusFaults.hpp"
#include "Ch390Harness.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Ch390/Ch390Raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using Ch390Test::Chip;
using Ch390Test::Spi;
using FuzzClock = Ch390Test::Clock;

namespace {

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

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:04"_mac;

    static constexpr std::string_view hostname = "ch390-fuzz";

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(12'500'000);   // the host fake takes any clock

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.66"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

using Driver = Kvasir::Ch390::Ch390Raw<FuzzClock, Spi, Ch390Test::ChipSelect, Config>;

// One main-loop pass. A pass that put nothing on the bus is the driver waiting (a back-off, a settle time): time
// then moves in larger steps, so its second-scale bounds are reached within an input.
void pass(Driver& driver) {
    auto const requests = Spi::requests;
    driver.poll();
    Spi::turn();
    FuzzClock::advance(Spi::requests == requests ? std::chrono::microseconds{5000}
                                                 : std::chrono::microseconds{200});
}

bool runUntilReady(Driver& driver,
                   int     passes) {
    for(int i = 0; i < passes && !driver.ready(); ++i) { pass(driver); }
    return driver.ready();
}

void stage(Driver&     driver,
           std::size_t size) {
    auto packet = driver.stack.host.pool->allocate(size);
    if(!packet) { return; }
    std::ranges::fill(packet.data(), std::byte{0x42});
    (void)driver.stagePacket(std::move(packet));
}

std::vector<std::byte> frameForUs(std::size_t size) {
    std::vector<std::byte>         frame(size, std::byte{0x5a});
    std::array<std::byte, 6> const mac{std::byte{0xde},
                                       std::byte{0xad},
                                       std::byte{0xbe},
                                       std::byte{0xef},
                                       std::byte{0x00},
                                       std::byte{0x04}};
    std::ranges::copy(mac, frame.begin());
    frame[12] = std::byte{0x88};   // a local experimental EtherType: counted, not answered
    frame[13] = std::byte{0xb5};
    return frame;
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    // A whole driver per input: state carried across inputs would make a finding depend on everything run before it.
    FuzzClock::reset();
    Chip::clear();
    Spi::clear();
    auto& injector = Kvasir::Net::FaultInjectorT<true>::instance();
    injector.disarm();

    Driver driver{NetFuzz::testKey()};
    if(!runUntilReady(driver, 400)) {
        __builtin_trap();
    }   // against the model, bring-up always ends

    // The chip answers from the input. Bounded in passes as well as in bytes: a driver that stops reading (it is
    // waiting out a back-off) must not make one input run for ever.
    auto const input = std::span<std::uint8_t const>{data, size};
    if(!input.empty()) {
        Chip::resetsDuringAFrame = input.back() & 0x03;
        unsigned const selector  = static_cast<unsigned>(input.back()) >> 3U;
        std::size_t    control   = 1;
        if(selector != 0) {
            if(input.size() < 3) { return 0; }
            auto const faults = NetFuzz::BusFaults::read(selector,
                                                         input[input.size() - 3],
                                                         input[input.size() - 2]);
            faults.arm<Spi>(injector);
            if(faults.bus == NetFuzz::BusFaults::Bus::stuck) {
                ((faults.after & 1) != 0 ? Chip::readyFlagStuckHigh : Chip::holdTransmit) = true;
            }
            control = 3;
        }
        Spi::script = input.first(input.size() - control);
    }
    constexpr int maxPasses = 6000;
    for(int i = 0; i < maxPasses && !Spi::script.empty(); ++i) {
        if(i % 7 == 0 && driver.ready()) {
            stage(driver, 60 + static_cast<std::size_t>(i % 5) * 300);
        }
        pass(driver);
    }
    Spi::script              = {};
    Chip::resetsDuringAFrame = 0;
    Chip::readyFlagStuckHigh = false;
    Chip::holdTransmit       = false;
    NetFuzz::BusFaults::clear<Spi>(injector);

    // The chip is sane again - link up, the right identity, no frame arriving into a reset, a model whose memory
    // addresses are where the driver's accesses left them. Ready within the driver's own bounds: the longest is the
    // link patience and one back-off.
    if(!runUntilReady(driver, 4000)) { __builtin_trap(); }
    // Whatever the input left in the ring is found and dealt with by the housekeeping turn at the latest.
    for(int i = 0; i < 4000; ++i) { pass(driver); }
    if(!runUntilReady(driver, 4000)) { __builtin_trap(); }

    auto const before = driver.stack.host.stats.framesReceived;
    if(!Chip::receive(frameForUs(60))) {
        __builtin_trap();
    }   // reception is on, the PHY is on, there is room
    for(int i = 0; i < 400; ++i) { pass(driver); }
    if(driver.stack.host.stats.framesReceived == before) { __builtin_trap(); }

    bool const shortWrite = !input.empty() && (input.back() & 0x04) != 0;
    if(shortWrite) { Chip::shortMemoryWrite = 287; }   // the size seen on the part
    stage(driver, 1000);
    for(int i = 0; i < 4000; ++i) { pass(driver); }   // housekeeping turns
    if(!runUntilReady(driver, 4000)) { __builtin_trap(); }
    Chip::shortMemoryWrite = 0;
    auto const sentBefore  = Chip::sent.size();
    auto       probe       = driver.stack.host.pool->allocate(500);
    if(!probe) { __builtin_trap(); }   // everything earlier has gone out or been dropped by now
    std::ranges::fill(probe.data(), std::byte{0x43});
    if(!driver.stagePacket(std::move(probe))) { __builtin_trap(); }
    for(int i = 0; i < 400; ++i) { pass(driver); }
    bool whole = false;
    for(auto i = sentBefore; i < Chip::sent.size(); ++i) {
        whole = whole
             || (Chip::sent[i].size() == 500 && std::ranges::all_of(Chip::sent[i], [](std::byte b) {
                     return b == std::byte{0x43};
                 }));
    }
    if(!whole) { __builtin_trap(); }
    return 0;
}

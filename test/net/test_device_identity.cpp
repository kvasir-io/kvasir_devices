// One image, many devices: a Config whose mac and hostname are functions, asked while the device runs (NetStack.hpp,
// "What a Config has to provide"). What leaves the device is then this device's: the W5500's own address register, the
// source of every frame, the sender in ARP (RFC 826), the hardware address and the host name of the DHCP client's
// messages (RFC 2131 section 2, RFC 2132 section 3.14), the IPv6 link-local address (RFC 4291 appendix A).
//
// On W5500Raw and the register-level model of its chip (W5500Harness.hpp). A Config with constants is
// test_w5500_raw.cpp's and every other test's.
#include "TestKey.hpp"
#include "W5500Harness.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/W5500_raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace {

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using W5500Test::Chip;
using W5500Test::Spi;
using Bytes = std::span<std::byte const>;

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

struct Sizing : BaseNetTraits {
    static constexpr TcpSizing    tcp{.connections = 2,
                                      .listeners   = 1,
                                      .rxBytes     = 2048,
                                      .txBytes     = 2048,
                                      .oooBlocks   = 4};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 1};
    static constexpr UdpSizing    udp{.sockets = 4, .rxDatagrams = 4};
};

// Who this device is: what a board reads from its chip at its start.
struct Device {
    MacAddress  mac{};
    std::string name;
};

Device device{};

struct ByFunction {
    using Traits = ResolvedTraits<Sizing>;

    static MacAddress mac() { return device.mac; }

    static std::string_view hostname() { return device.name; }

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(41'670'000);   // the fake master takes any clock
};

struct Leased : ByFunction {
    static constexpr DhcpIpConfig ipConfig{};
};

struct Fixed : ByFunction {
    static constexpr StaticIpConfig ipConfig{"192.0.2.66"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

// The other spelling of a function: an object that can be called.
struct ByLambda {
    using Traits                             = ResolvedTraits<Sizing>;
    static constexpr auto         mac        = [] { return device.mac; };
    static constexpr auto         hostname   = [] { return std::string_view{device.name}; };
    static constexpr auto         spiCeiling = Kvasir::Units::hertz(41'670'000);
    static constexpr DhcpIpConfig ipConfig{};
};

template<typename Config>
using Driver = W5500Raw<W5500Test::Clock, Spi, W5500Test::ChipSelect, W5500Test::Reset, Config>;

template<typename Eth>
void pollFor(Eth&                      eth,
             std::chrono::microseconds span) {
    auto const end = W5500Test::Clock::now() + span;
    while(W5500Test::Clock::now() < end) {
        eth.poll();
        Spi::turn();
        W5500Test::Clock::advance(200us);
    }
}

void clearAll() {
    W5500Test::Clock::reset();
    Chip::clear();
    Spi::clear();
}

// Every frame that left has the device's address as its source (IEEE 802.3: octets 6 to 11).
void checkSourceOfEveryFrame(std::string const& who) {
    check(!Chip::sent.empty(), who + ": frames went out");
    check(std::ranges::all_of(Chip::sent,
                              [](auto const& frame) {
                                  return frame.size() >= 14
                                      && std::ranges::equal(Bytes{frame}.subspan(6, 6),
                                                            device.mac.octets);
                              }),
          who + ": every frame's source is the device's own address");
}

constexpr std::size_t bootpAt = 14 + 20 + 8;   // Ethernet, IPv4 without options, UDP
constexpr std::size_t dhcpOptionsAt
  = bootpAt + 240;   // RFC 2131 section 2: 236 octets and the magic cookie

// The first message from the DHCP client's port to the server's (UDP 68 to 67).
std::optional<Bytes> firstDhcpMessage() {
    for(auto const& frame : Chip::sent) {
        Bytes const f{frame};
        if(f.size() > dhcpOptionsAt && loadBigEndian<std::uint16_t>(f, 12) == 0x0800
           && f[14] == std::byte{0x45} && f[14 + 9] == std::byte{17}
           && loadBigEndian<std::uint16_t>(f, 14 + 20) == 68
           && loadBigEndian<std::uint16_t>(f, 14 + 20 + 2) == 67)
        {
            return f;
        }
    }
    return std::nullopt;
}

// Option `code` of a DHCP message (RFC 2132 section 2: code, length, value; 0 is a pad, 255 the end).
std::optional<Bytes> option(Bytes        frame,
                            std::uint8_t code) {
    auto left = frame.subspan(dhcpOptionsAt);
    while(left.size() >= 2 && left[0] != std::byte{255}) {
        if(left[0] == std::byte{0}) {
            left = left.subspan(1);
            continue;
        }
        auto const length = std::to_integer<std::size_t>(left[1]);
        if(left.size() < 2 + length) { return std::nullopt; }
        if(left[0] == std::byte{code}) { return left.subspan(2, length); }
        left = left.subspan(2 + length);
    }
    return std::nullopt;
}

template<typename Config>
void testTheDiscoverSaysWhoTheDeviceIs(Device const& who) {
    clearAll();
    device = who;
    Driver<Config> eth{NetFuzz::testKey()};
    // The link-local address is the host's only when its duplicate address detection has ended (RFC 4862 section 5.4):
    // up to a second of random delay and one of waiting for an answer.
    pollFor(eth, 3s);
    check(eth.ready(), who.name + ": the driver is up");
    // SHAR, the chip's source hardware address register (W5500 datasheet 4.1, 0x0009 to 0x000E): what it filters by
    check(std::ranges::equal(std::span{Chip::common}.subspan(0x09, 6), who.mac.octets),
          who.name + ": the chip has the device's address");
    check(eth.host.mac == who.mac, who.name + ": and so has the stack");
    check(eth.host.v6LinkLocal == linkLocalFromMac(who.mac),
          who.name + ": the IPv6 link-local address is made of it");
    checkSourceOfEveryFrame(who.name);
    auto const message = firstDhcpMessage();
    check(message.has_value(), who.name + ": the DHCP client asked for an address");
    if(!message) { return; }
    check(std::ranges::equal(message->subspan(bootpAt + 28, 6), who.mac.octets),
          who.name + ": its chaddr is the device's address");
    auto const name = option(*message, 12);
    check(name.has_value() && std::ranges::equal(*name, std::as_bytes(std::span{who.name})),
          who.name + ": its host name option (12) is the device's name");
}

// A name that is no DNS label - longer than 63 octets (RFC 1035 section 2.3.4), or empty (the option's minimum length
// is 1, RFC 2132 section 3.14) - is no compile error when it comes at run time: the message goes out without it.
void testANameThatIsNoLabelIsLeftOut(std::string const& name) {
    clearAll();
    device = Device{.mac = MacAddress{"00:00:5e:00:53:07"}, .name = name};
    Driver<Leased> eth{NetFuzz::testKey()};
    pollFor(eth, 1s);
    auto const message = firstDhcpMessage();
    check(message.has_value(),
          "a name of " + std::to_string(name.size())
            + " octets: the DHCP client asks all the same");
    check(message && !option(*message, 12), "  ... and says no name");
}

// An ARP request for the device's address (RFC 826) is answered with the device's own hardware address.
void testArpAnswersWithTheDevicesAddress(Device const& who) {
    clearAll();
    device = who;
    Driver<Fixed> eth{NetFuzz::testKey()};
    pollFor(eth, 100ms);
    check(eth.ready(), who.name + ": the driver is up");
    MacAddress const       asker{"00:00:5e:00:53:aa"};
    Ipv4Address const      askerIp{"192.0.2.9"};
    std::vector<std::byte> request(60, std::byte{0});
    auto const             put = [&](std::size_t at, Bytes octets) {
        std::ranges::copy(octets, request.begin() + static_cast<std::ptrdiff_t>(at));
    };
    std::ranges::fill(std::span{request}.first(6), std::byte{0xff});
    put(6, asker.octets);
    std::array<std::byte, 10> const head{std::byte{0x08},
                                         std::byte{0x06},   // ARP
                                         std::byte{0},
                                         std::byte{1},   // Ethernet
                                         std::byte{0x08},
                                         std::byte{0x00},   // IPv4
                                         std::byte{6},
                                         std::byte{4},
                                         std::byte{0},
                                         std::byte{1}};   // a request
    put(12, head);
    put(22, asker.octets);
    put(28, askerIp.octets);
    put(38, Fixed::ipConfig.ownIp.octets);
    auto const before = Chip::sent.size();
    check(Chip::receive(request), who.name + ": a question for the device's address");
    pollFor(eth, 20ms);
    auto const isAnswer = [&](std::vector<std::byte> const& frame) {
        Bytes const f{frame};
        return f.size() >= 42 && loadBigEndian<std::uint16_t>(f, 12) == 0x0806
            && loadBigEndian<std::uint16_t>(f, 20) == 2
            && std::ranges::equal(f.subspan(32, 6), asker.octets);
    };
    auto const sent
      = std::ranges::subrange(Chip::sent.begin() + static_cast<std::ptrdiff_t>(before),
                              Chip::sent.end());
    auto const answer = std::ranges::find_if(sent, isAnswer);
    check(answer != sent.end(), who.name + ": is answered");
    if(answer != sent.end()) {
        check(std::ranges::equal(Bytes{*answer}.subspan(22, 6), who.mac.octets),
              who.name + ": the answer's sender is the device's own address");
    }
    checkSourceOfEveryFrame(who.name);
}

}   // namespace

int main() {
    // two devices, one program (addresses for documentation, RFC 7042 section 2.1.2)
    std::array const devices{
      Device{.mac = MacAddress{"00:00:5e:00:53:01"},       .name = "node-one"},
      Device{.mac = MacAddress{"00:00:5e:00:53:fe"}, .name = "node-the-other"}
    };
    for(auto const& who : devices) {
        testTheDiscoverSaysWhoTheDeviceIs<Leased>(who);
        testTheDiscoverSaysWhoTheDeviceIs<ByLambda>(who);
        testArpAnswersWithTheDevicesAddress(who);
    }
    testANameThatIsNoLabelIsLeftOut(std::string(64, 'a'));
    testANameThatIsNoLabelIsLeftOut("");

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

// The DHCP family, driven through the real client and the real servers.
//
// A DHCP message is almost entirely variable-length options, so these read more
// attacker-controlled structure per byte than anything else in the stack, and
// the servers parse input from any host on the link before any association
// exists. The classic place for an embedded stack to be walked off the end of a
// buffer.
//
// This target used to call the parsers directly and nothing else. That is now
// finished work: a soak ran it 165 MILLION times and it reached
// 203 edges, because a codec with no state above it is quickly exhausted. What
// it never touched was Dhcp.hpp - the client's state machine, which decides
// what this device's address, mask, gateway and DNS server become - or the
// commit paths in either server.
//
// So the message goes in through the wire now: the client's own transaction id
// and the magic cookie are spliced into the fuzzer's bytes, and the result is
// delivered as a real frame. The codecs are still covered, because the client
// and the servers parse with them.

#include "HostEnvironment.hpp"
#include "kvasir/Net/DhcpServer.hpp"
#include "kvasir/Net/Dhcpv6Server.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

// A stack that actually runs the DHCP client: FuzzConfig is statically
// addressed and compiles it out entirely.
struct DhcpConfig {
    using Traits = NetFuzz::FuzzTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "fuzz-dhcp";

    static constexpr DhcpIpConfig ipConfig{};
};

using ClientStack = NetStack<FuzzClock, DhcpConfig>;
using ServerStack = NetFuzz::NullLink::Stack;

MacAddress const  serverMac{"02:00:00:00:00:aa"};
MacAddress const  clientMac{"02:00:00:00:00:33"};
Ipv4Address const serverIp{"192.0.2.1"};
Ipv4Address const broadcast{"255.255.255.255"};
Ipv4Address const apIp{"198.51.100.1"};

// Ethernet + IPv4 + UDP carrying `payload`.
[[nodiscard]] std::vector<std::byte> udpFrame(std::span<std::byte const> payload,
                                              Ipv4Address                from,
                                              Ipv4Address                to,
                                              MacAddress const&          fromMac,
                                              std::uint16_t              fromPort,
                                              std::uint16_t              toPort) {
    std::vector<std::byte> udp(8 + payload.size(), std::byte{0});
    storeBigEndian<std::uint16_t>(udp, 0, fromPort);
    storeBigEndian<std::uint16_t>(udp, 2, toPort);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(payload, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(from, to, 17, udp));

    std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = std::byte{0xff}; }   // broadcast
    std::ranges::copy(fromMac.octets, frame.begin() + 6);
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

// Give the fuzzer's bytes the shape of a BOOTP reply the client will look at.
//
// Two fields decide whether anything below the first branch runs at all: the
// magic cookie, and the transaction id. Leaving them to chance means every
// input dies at one of two comparisons, which is exactly how the old target
// came to spend 165 million runs inside 203 edges. Whether a WRONG xid or a
// missing cookie is refused is a question about two comparisons, and
// test_dhcp_client.cpp answers it; what is worth fuzzing is everything after.
[[nodiscard]] std::vector<std::byte> asBootpReply(std::uint8_t const* data,
                                                  std::size_t         size,
                                                  std::uint32_t       xid) {
    std::vector<std::byte> boot(240, std::byte{0});
    boot[0]             = std::byte{2};   // BOOTREPLY
    boot[1]             = std::byte{1};   // Ethernet
    boot[2]             = std::byte{6};   // hardware address length
    auto const xidBytes = std::bit_cast<std::array<std::byte, 4>>(xid);
    std::ranges::copy(xidBytes, boot.begin() + 4);
    auto const cookie = std::bit_cast<std::array<std::byte, 4>>(magicCookieValue);
    std::ranges::copy(cookie, boot.begin() + 236);

    // Everything the fuzzer supplies becomes the option block, which is the
    // part with the variable-length structure worth exploring. The first few
    // bytes also land in the fixed header, so yiaddr and the flags are reachable.
    std::size_t const header = std::min<std::size_t>(size, 236);
    if(header > 0) { std::memcpy(boot.data(), data, header); }
    boot[0] = std::byte{2};
    boot[1] = std::byte{1};
    boot[2] = std::byte{6};
    std::ranges::copy(xidBytes, boot.begin() + 4);
    std::ranges::copy(cookie, boot.begin() + 236);

    boot.insert(boot.end(),
                reinterpret_cast<std::byte const*>(data),
                reinterpret_cast<std::byte const*>(data) + size);
    return boot;
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    size = std::min<std::size_t>(size, 2048);

    // ---- the client, which decides what this device's address becomes -------
    {
        FuzzClock::reset();
        ClientStack stack{NetFuzz::testKey()};
        stack.host.mac         = DhcpConfig::mac;
        stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);
        stack.dhcpv6.enabled   = false;
        // Let it bind its socket and send DISCOVER.
        for(int i = 0; i < 8; ++i) {
            FuzzClock::advance(std::chrono::milliseconds{200});
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
        }

        auto const boot  = asBootpReply(data, size, stack.dhcpClient.msg.xid);
        auto       frame = udpFrame(boot, serverIp, broadcast, serverMac, 67, 68);
        stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());

        // A second, identical delivery: the OFFER is what the first one is
        // taken for, and the ACK path - which is where the address is actually
        // committed to `host` - is only reachable once the client has moved on.
        for(int i = 0; i < 4; ++i) {
            FuzzClock::advance(std::chrono::milliseconds{50});
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
        }
        auto again = udpFrame(boot, serverIp, broadcast, serverMac, 67, 68);
        stack.onFrame(std::span<std::byte>{again}, FuzzClock::now());
        for(int i = 0; i < 4; ++i) {
            FuzzClock::advance(std::chrono::milliseconds{50});
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
        }
    }

    // ---- the v4 server, which hands addresses to anyone on the link ---------
    {
        FuzzClock::reset();
        NetFuzz::NullLink       link{};
        DhcpServer<ServerStack> server{link.stack};
        link.stack.host.ip = apIp;
        server.start(
          typename DhcpServer<ServerStack>::Config{.poolBase  = Ipv4Address{"198.51.100.10"},
                                                   .poolSize  = 4,
                                                   .leaseTime = std::chrono::seconds{3600}});
        server.service(NetFuzz::tick());

        std::vector<std::byte> boot(240, std::byte{0});
        boot[0]           = std::byte{1};   // BOOTREQUEST
        boot[1]           = std::byte{1};
        boot[2]           = std::byte{6};
        auto const cookie = std::bit_cast<std::array<std::byte, 4>>(magicCookieValue);
        std::ranges::copy(cookie, boot.begin() + 236);
        std::size_t const header = std::min<std::size_t>(size, 236);
        if(header > 0) { std::memcpy(boot.data(), data, header); }
        boot[0] = std::byte{1};
        boot[1] = std::byte{1};
        boot[2] = std::byte{6};
        std::ranges::copy(cookie, boot.begin() + 236);
        boot.insert(boot.end(),
                    reinterpret_cast<std::byte const*>(data),
                    reinterpret_cast<std::byte const*>(data) + size);

        auto frame = udpFrame(boot, Ipv4Address{"0.0.0.0"}, broadcast, clientMac, 68, 67);
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        server.service(NetFuzz::tick());
    }

    // ---- the v6 server, reached from the all-DHCP-servers group ------------
    {
        FuzzClock::reset();
        NetFuzz::NullLink         link{};
        Dhcpv6Server<ServerStack> server{link.stack};
        link.stack.host.v6LinkLocal = linkLocalFromMac(link.stack.host.mac);
        link.stack.host.v6Prefix    = Ipv6Address{"2001:db8::"};
        (void)link.stack.joinMulticast(IpAddr{Ipv6Address{"ff02::1:2"}});
        server.start(
          typename Dhcpv6Server<ServerStack>::Config{.poolBase      = Ipv6Address{"2001:db8::10"},
                                                     .poolSize      = 4,
                                                     .validLifetime = std::chrono::seconds{3600}});
        server.service(NetFuzz::tick());

        Ipv6Address const clientLl{"fe80::33"};
        Ipv6Address const allServers{"ff02::1:2"};
        link.stack.ndp.insert(clientLl, clientMac, FuzzClock::now());

        std::vector<std::byte> message(reinterpret_cast<std::byte const*>(data),
                                       reinterpret_cast<std::byte const*>(data) + size);
        std::vector<std::byte> udp(8 + message.size(), std::byte{0});
        storeBigEndian<std::uint16_t>(udp, 0, 546);
        storeBigEndian<std::uint16_t>(udp, 2, 547);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
        std::ranges::copy(message, udp.begin() + 8);
        storeBigEndian<std::uint16_t>(udp, 6, l4ChecksumV6(clientLl, allServers, 17, udp));

        std::vector<std::byte>            frame(14 + 40 + udp.size(), std::byte{0});
        std::array<std::uint8_t, 6> const mcast{0x33, 0x33, 0x00, 0x01, 0x00, 0x02};
        for(std::size_t i = 0; i < 6; ++i) { frame[i] = static_cast<std::byte>(mcast[i]); }
        std::ranges::copy(clientMac.octets, frame.begin() + 6);
        storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
        frame[14] = std::byte{0x60};
        storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(udp.size()));
        frame[14 + 6] = std::byte{17};
        frame[14 + 7] = std::byte{64};
        std::ranges::copy(clientLl.bytes, frame.begin() + 14 + 8);
        std::ranges::copy(allServers.bytes, frame.begin() + 14 + 24);
        std::ranges::copy(udp, frame.begin() + 14 + 40);

        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        server.service(NetFuzz::tick());
    }
    return 0;
}

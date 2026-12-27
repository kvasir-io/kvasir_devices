// The iperf2 UDP server (Iperf.hpp): the sequence numbers, timestamps and report of datagrams any host can send.
//
// WHY THIS TARGET EXISTS
//
// iperf::UdpServer reads every datagram that reaches port 5001: a 32-bit sequence number it does signed
// arithmetic on (the gap since the last one is loss, a negative one asks for the report), and the client's
// send time it subtracts from its own clock for the jitter. None of that is checked by anything but the
// arithmetic itself, and the port is open to the whole link.
//
// WHAT THE INPUT MEANS
//
// A sequence of datagrams, each one record: a control byte (bits 0-1: how far the clock moves first - 0, 1, 10 or
// 1000 ms; bit 2: which of two client ports it comes from; bit 3: which of two client hosts), a 2-byte big-endian
// length (clamped to what is left and to one Ethernet frame) and the datagram's payload. Each goes through the
// real stack as an IPv4/UDP frame and the server is serviced after it, as a device's loop would.
//
// THE ORACLE
//
// ASan/UBSan for the parsing and the arithmetic, and the report: a datagram with a negative sequence number is
// answered to its sender with iperf's 52-byte server header, which echoes the datagram's own first 12 bytes,
// carries HEADER_VERSION1, and counts every datagram and byte of the run that it ends - counted here, by the
// target, independently of the server.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Iperf.hpp"
#include "kvasir/Net/UdpPort.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

void require(bool holds) {
    if(!holds) { __builtin_trap(); }
}

using Stack = NetFuzz::NullLink::Stack;

struct HostEth {
    using Stack     = NetFuzz::NullLink::Stack;
    using Clock     = FuzzClock;
    using UdpSocket = Kvasir::Net::UdpSocket<Stack>;

    Stack* stack{};

    UdpSocket openUdp(std::uint16_t port,
                      PortClass     which) {
        return stack->openUdp(port, which);
    }
};

Ipv4Address const                  ourIp{NetFuzz::FuzzConfig::ipConfig.ownIp};
std::array<Ipv4Address, 2> const   clientIps{Ipv4Address{"192.0.2.9"}, Ipv4Address{"192.0.2.10"}};
std::array<MacAddress, 2> const    clientMacs{MacAddress{"02:00:00:00:00:aa"},
                                              MacAddress{"02:00:00:00:00:ab"}};
std::array<std::uint16_t, 2> const clientPorts{40000, 40001};

constexpr std::size_t udpPayloadMax = 1500 - 20 - 8;

void deliverUdp(NetFuzz::NullLink&         link,
                std::span<std::byte const> payload,
                std::size_t                client,
                std::uint16_t              fromPort) {
    std::vector<std::byte> udp(8 + payload.size(), std::byte{0});
    storeBigEndian<std::uint16_t>(udp, 0, fromPort);
    storeBigEndian<std::uint16_t>(udp, 2, iperf::defaultPort);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(payload, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(clientIps[client], ourIp, 17, udp));

    std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
    std::ranges::copy(link.stack.host.mac.octets, frame.begin());
    std::ranges::copy(clientMacs[client].octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
    frame[14 + 8] = std::byte{64};
    frame[14 + 9] = static_cast<std::byte>(std::to_underlying(IpProto::udp));
    std::ranges::copy(clientIps[client].octets, frame.begin() + 14 + 12);
    std::ranges::copy(ourIp.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(udp, frame.begin() + 14 + 20);
    link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
}

// The UDP payload of the last frame the stack sent, when it went to `port`; empty otherwise.
std::span<std::byte const> lastUdpPayloadTo(NetFuzz::NullLink const& link,
                                            std::uint16_t            port) {
    std::span<std::byte const> const f{link.lastFrame};
    if(f.size() < 14 + 20 + 8) { return {}; }
    if(f[14 + 9] != static_cast<std::byte>(std::to_underlying(IpProto::udp))) { return {}; }
    if(loadBigEndian<std::uint16_t>(f, 14 + 20 + 2) != port) { return {}; }
    return f.subspan(14 + 20 + 8);
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    HostEth           eth{.stack = &link.stack};

    iperf::UdpServer<UdpPort<HostEth>> server{
      UdpPort<HostEth>{eth, iperf::defaultPort}
    };
    server.service(NetFuzz::tick());   // binds

    // What the run the next report ends holds, counted here - by iperf 2.2.1's rules (src/Server.cpp ReadPacketID,
    // src/Reporter.c), not by Iperf.hpp's code: a negative id ends the run and is the datagram numbered -id, and
    // the count the report carries is the highest number seen.
    bool          running      = false;
    std::int64_t  runHighest   = 0;
    std::uint64_t runBytes     = 0;
    std::uint32_t allDatagrams = 0;
    std::uint32_t reports      = 0;
    std::uint32_t repeats      = 0;
    // The last datagram the last report answered, who sent it, and the report: the same one again from the same
    // peer, or one numbered higher (iperf 2.2.1 counts its repeats on), gets the same report again.
    bool                   haveReport = false;
    std::int32_t           reportedId = 0;
    std::size_t            reportedClient{};
    std::uint16_t          reportedPort{};
    std::vector<std::byte> reported;

    std::span<std::byte const> input = std::as_bytes(std::span{data, size});
    while(input.size() >= 3) {
        auto const        control = std::to_integer<unsigned>(input[0]);
        std::size_t const length  = std::min(
          {std::size_t{loadBigEndian<std::uint16_t>(input, 1)}, input.size() - 3, udpPayloadMax});
        auto const payload = input.subspan(3, length);
        input              = input.subspan(3 + length);

        constexpr std::array<std::chrono::milliseconds, 4> steps{std::chrono::milliseconds{0},
                                                                 std::chrono::milliseconds{1},
                                                                 std::chrono::milliseconds{10},
                                                                 std::chrono::milliseconds{1000}};
        FuzzClock::advance(steps[control & 3U]);
        std::size_t const   client = (control >> 3U) & 1U;
        std::uint16_t const port   = clientPorts[(control >> 2U) & 1U];
        link.stack.arp.insert(clientIps[client], clientMacs[client], FuzzClock::now());
        link.lastFrame.clear();

        deliverUdp(link, payload, client, port);
        server.service(NetFuzz::tick());
        link.stack.serviceFast(FuzzClock::now());

        // iperf 2.2.1's `struct UDP_datagram` is sixteen bytes and the report sits behind it; spelled here, not
        // read from Iperf.hpp.
        constexpr std::size_t datagramHeaderBytes = 16;
        constexpr std::size_t reportBytes         = datagramHeaderBytes + 10 * 4;
        if(payload.size() < datagramHeaderBytes) {
            continue;   // not an iperf datagram: ignored
        }
        auto const id    = static_cast<std::int32_t>(loadBigEndian<std::uint32_t>(payload, 0));
        bool const last  = id < 0;
        auto const reply = lastUdpPayloadTo(link, port);

        if(!running && last && haveReport && id <= reportedId && client == reportedClient
           && port == reportedPort)
        {
            ++repeats;
            // The same report again: this datagram's own header in front (it need not be the same sixteen bytes -
            // only its id says it is the old run's end), the report itself unchanged.
            require(reply.size() == reportBytes);
            require(std::ranges::equal(reply.first(datagramHeaderBytes),
                                       payload.first(datagramHeaderBytes)));
            require(std::ranges::equal(
              reply.subspan(datagramHeaderBytes),
              std::span<std::byte const>{reported}.subspan(datagramHeaderBytes)));
            require(server.totals().reports == reports);
            require(server.totals().reportsRepeated == repeats);
            require(server.totals().datagrams == allDatagrams);
            continue;
        }
        if(!running) {
            running    = true;
            runHighest = 0;
            runBytes   = 0;
        }
        ++allDatagrams;
        runBytes += payload.size();
        std::int64_t const number = last ? -std::int64_t{id} : std::int64_t{id};
        runHighest                = std::max(runHighest, number);
        if(!last) {
            require(reply.empty());   // nothing is said before the run's end
            continue;
        }

        // The last datagram of a run: the report, to whoever sent it.
        ++reports;
        require(server.totals().reports == reports);
        require(reply.size() == reportBytes);
        require(
          std::ranges::equal(reply.first(datagramHeaderBytes), payload.first(datagramHeaderBytes)));
        auto const word = [&](std::size_t n) {
            return loadBigEndian<std::uint32_t>(reply, datagramHeaderBytes + 4 * n);
        };
        require(word(0) == 0x8000'0000U);   // HEADER_VERSION1
        require(((std::uint64_t{word(1)} << 32U) | word(2)) == runBytes);
        require(word(7) == static_cast<std::uint32_t>(runHighest));
        // Lost and out of order cannot both exceed what the sequence allows: never more lost than numbers below
        // the highest, never more late than datagrams.
        require(word(5) <= static_cast<std::uint32_t>(runHighest));
        require(server.totals().datagrams == allDatagrams);
        running        = false;
        haveReport     = true;
        reportedId     = id;
        reportedClient = client;
        reportedPort   = port;
        reported.assign(reply.begin(), reply.end());
    }
    return 0;
}

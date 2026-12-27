// The smallest complete application on this stack - the shape, end to end:
//
//   Node          owns the driver, the connection pool and the host services,
//                 and does the boot sequence once, in the right order
//   a service     owns its port and its state; service() is its whole pass
//   ServiceGroup  the ONE list - pump order, ready-gating, link-loss resets
//                 and the admin handler set all derive from it
//   the loop      polls the group; that is all a main loop is
//
// A real board points `Eth` at one of the three link drivers and never
// returns from the loop - a firmware's main.cpp is this file grown up. HERE
// `Eth` is the test suite's fake TC6 driver over a scripted SPI bus,
// so this example COMPILES AND RUNS as part of the host checks and cannot rot
// into fiction the way an example in a comment does. Everything below the
// "example begins" line is exactly what a firmware main() writes.

#include "Tc6Harness.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Node.hpp"
#include "kvasir/Net/ServiceGroup.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650BringUp.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Raw.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

// ---------------------------------------------------------------------------
// Test scaffolding: a sized traits struct, a static-IP config, and a chip
// policy that says "already configured" (the same stub test_tc6_datapath
// uses - bring-up is that test's business, not this example's).
// ---------------------------------------------------------------------------
namespace {

using namespace Kvasir::Net;
using namespace Kvasir::Tc6;

struct Sizing : BaseNetTraits {
    static constexpr TcpSizing tcp{.connections = 4,
                                   .listeners   = 2,
                                   .rxBytes     = 2048,
                                   .txBytes     = 2048};
};

struct Config {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress mac = "de:ad:be:ef:00:99"_mac;

    static constexpr std::string_view hostname = "example-node";

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(15'625'000);   // the host fake takes any clock

    static constexpr StaticIpConfig ipConfig{"198.51.100.99"_ip,
                                             "198.51.100.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

struct NoBringUp {
    enum class Failure : std::uint8_t { none };

    struct BringUp {
        explicit BringUp(int) {}

        [[nodiscard]] std::optional<Lan8650::ControlOperation> next() const { return std::nullopt; }

        void complete(std::uint32_t) {}

        [[nodiscard]] bool failed() const { return false; }
    };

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

using Eth
  = Tc6Raw<Tc6Test::Clock, Tc6Test::Spi, Tc6Test::ChipSelect, Tc6Test::Reset, Config, NoBringUp>;

// The host check's peer, on the far side of the fake chip: it opens a connection to port 7, sends bytes and reads
// what comes back. Frames go in as MISO chunks and come out of the MOSI ones, every bit position from LAN8650/1
// DS60001734F 5.2.1 (Table 5-2, transmit data header) and 5.2.2 (Table 5-3, receive data footer). Not part of a
// firmware: a board has a cable there.
namespace HostPeer {

    constexpr MacAddress  mac = "02:00:00:00:00:07"_mac;
    constexpr Ipv4Address ip{"198.51.100.7"};
    constexpr std::size_t chunkPayload = 64;
    constexpr std::size_t chunkBytes   = chunkPayload + 4;

    // The header or footer's P bit (bit 0): odd parity over the whole word.
    std::uint32_t withOddParity(std::uint32_t word) {
        word &= ~1U;
        return (std::popcount(word) % 2 == 0) ? (word | 1U) : word;
    }

    // One MISO chunk: 64 octets, then the footer - SYNC bit 29, RBA bits 28:24, DV 21, SV 20 (SWO 19:16 zero), EV 14,
    // EBO bits 13:8, TXC bits 5:1 (8 credits in every footer).
    void chunkIn(std::span<std::byte const> payload,
                 bool                       start,
                 bool                       end,
                 std::size_t                blocksAfter) {
        std::vector<std::byte> chunk(chunkBytes, std::byte{0});
        std::ranges::copy(payload, chunk.begin());
        std::uint32_t footer
          = (1U << 29) | (static_cast<std::uint32_t>(std::min<std::size_t>(blocksAfter, 31)) << 24)
          | (8U << 1);
        if(!payload.empty()) { footer |= 1U << 21; }
        if(start) { footer |= 1U << 20; }
        if(end) { footer |= (1U << 14) | (static_cast<std::uint32_t>(payload.size() - 1) << 8); }
        storeBigEndian<std::uint32_t>(chunk, chunkPayload, withOddParity(footer));
        Tc6Test::Spi::replyWith(std::move(chunk));
    }

    void frameIn(std::vector<std::byte> frame) {
        frame.resize(std::max<std::size_t>(frame.size(), 60),
                     std::byte{0});   // the minimum frame, FCS aside
        std::size_t const chunks = (frame.size() + chunkPayload - 1) / chunkPayload;
        for(std::size_t i = 0; i < chunks; ++i) {
            auto const at = i * chunkPayload;
            chunkIn(
              std::span<std::byte const>{frame}.subspan(at,
                                                        std::min(chunkPayload, frame.size() - at)),
              i == 0,
              i + 1 == chunks,
              chunks - i - 1);
        }
    }

    // The frames the driver clocks out: DNC bit 31, DV 21, SV 20, SWO bits 19:16 (in words), EV 14, EBO bits 13:8 (the
    // last valid octet). A frame may end in a later exchange than it began in.
    class Transmitted {
    public:
        // Those that ended since the last call.
        std::vector<std::vector<std::byte>> frames() {
            std::vector<std::vector<std::byte>> out;
            for(; from_ < Tc6Test::Spi::exchanges.size(); ++from_) {
                auto const& mosi = Tc6Test::Spi::exchanges[from_].mosi;
                if(mosi.size() % chunkBytes != 0) { continue; }   // a control transaction
                for(std::size_t at = 0; at < mosi.size(); at += chunkBytes) {
                    auto const header
                      = loadBigEndian<std::uint32_t>(std::span<std::byte const>{mosi}, at);
                    if((header >> 31) == 0 || ((header >> 21) & 1U) == 0) { continue; }
                    take(header,
                         std::span<std::byte const>{mosi}.subspan(at + 4, chunkPayload),
                         out);
                }
            }
            return out;
        }

    private:
        std::size_t            from_{Tc6Test::Spi::exchanges.size()};
        std::vector<std::byte> partial_{};

        void take(std::uint32_t                        header,
                  std::span<std::byte const>           payload,
                  std::vector<std::vector<std::byte>>& out) {
            std::size_t const startAt = std::size_t{(header >> 16) & 0xfU} * 4;
            std::size_t const endAt   = ((header >> 8) & 0x3fU) + 1;
            bool const        start   = ((header >> 20) & 1U) != 0;
            bool const        end     = ((header >> 14) & 1U) != 0;
            if(start && end && startAt < endAt) {   // the whole frame in this chunk
                out.emplace_back(payload.begin() + static_cast<std::ptrdiff_t>(startAt),
                                 payload.begin() + static_cast<std::ptrdiff_t>(endAt));
                return;
            }
            if(end) {
                auto const tail = payload.first(endAt);
                partial_.insert(partial_.end(), tail.begin(), tail.end());
                out.push_back(std::exchange(partial_, {}));
            } else if(!start) {
                partial_.insert(partial_.end(), payload.begin(), payload.end());
            }
            if(start) {
                partial_.assign(payload.begin() + static_cast<std::ptrdiff_t>(startAt),
                                payload.end());
            }
        }
    };

    std::vector<std::byte> ethernet(MacAddress    to,
                                    std::uint16_t etherType,
                                    std::size_t   bodyBytes) {
        std::vector<std::byte> f(14 + bodyBytes, std::byte{0});
        std::ranges::copy(to.octets, f.begin());
        std::ranges::copy(mac.octets, f.begin() + 6);
        storeBigEndian<std::uint16_t>(f, 12, etherType);
        return f;
    }

    // RFC 826: the peer's answer to the node's request for its address.
    std::vector<std::byte> arpReply(MacAddress  to,
                                    Ipv4Address toIp) {
        auto f = ethernet(to, 0x0806, 28);
        storeBigEndian<std::uint16_t>(f, 14, 1);        // hardware: Ethernet
        storeBigEndian<std::uint16_t>(f, 16, 0x0800);   // protocol: IPv4
        f[18] = std::byte{6};
        f[19] = std::byte{4};
        storeBigEndian<std::uint16_t>(f, 20, 2);   // reply
        std::ranges::copy(mac.octets, f.begin() + 22);
        std::ranges::copy(ip.octets, f.begin() + 28);
        std::ranges::copy(to.octets, f.begin() + 32);
        std::ranges::copy(toIp.octets, f.begin() + 38);
        return f;
    }

    // RFC 791 / RFC 9293: one segment from the peer's port 40000 to the node's port 7.
    std::vector<std::byte> segment(std::uint32_t              seq,
                                   std::uint32_t              ack,
                                   std::uint8_t               flags,
                                   std::span<std::byte const> data) {
        auto       f   = ethernet(Config::mac, 0x0800, 20 + 20 + data.size());
        auto const ipv = std::span<std::byte>{f}.subspan(14);
        ipv[0]         = std::byte{0x45};
        storeBigEndian<std::uint16_t>(ipv, 2, static_cast<std::uint16_t>(40 + data.size()));
        ipv[8] = std::byte{64};
        ipv[9] = std::byte{6};
        std::ranges::copy(ip.octets, ipv.begin() + 12);
        std::ranges::copy(Config::ipConfig.ownIp.octets, ipv.begin() + 16);
        storeBigEndian<std::uint16_t>(ipv,
                                      10,
                                      ipChecksum(std::span<std::byte const>{ipv.first(20)}));
        auto const tcp = ipv.subspan(20);
        storeBigEndian<std::uint16_t>(tcp, 0, 40000);
        storeBigEndian<std::uint16_t>(tcp, 2, 7);
        storeBigEndian<std::uint32_t>(tcp, 4, seq);
        storeBigEndian<std::uint32_t>(tcp, 8, ack);
        tcp[12] = std::byte{5 << 4};
        tcp[13] = static_cast<std::byte>(flags);
        storeBigEndian<std::uint16_t>(tcp, 14, 65535);
        std::ranges::copy(data, tcp.begin() + 20);
        storeBigEndian<std::uint16_t>(tcp,
                                      16,
                                      l4ChecksumIp(IpAddr{ip},
                                                   IpAddr{Config::ipConfig.ownIp},
                                                   6,
                                                   std::span<std::byte const>{tcp}));
        return f;
    }

    // Connect, send, and compare what comes back on port 7 with what was sent.
    template<typename Group>
    bool echoes(Group& group) {
        constexpr std::string_view   message = "the echo service sends these bytes back";
        Transmitted                  sent{};
        std::optional<std::uint32_t> iss{};
        std::vector<std::byte>       echoed{};
        auto const                   pass = [&] {
            if(Tc6Test::Spi::scripted.empty()) {
                chunkIn({}, false, false, 0);
            }   // a quiet chunk, credit granted
            (void)group.poll();
            Tc6Test::Clock::advance(std::chrono::milliseconds{5});
            for(auto const& f : sent.frames()) {
                if(f.size() < 42) { continue; }
                auto const type = loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 12);
                if(type == 0x0806
                   && loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 20) == 1
                   && std::ranges::equal(std::span<std::byte const>{f}.subspan(38, 4), ip.octets))
                {
                    frameIn(arpReply(Config::mac, Config::ipConfig.ownIp));
                    continue;
                }
                if(type != 0x0800 || f[23] != std::byte{6}) { continue; }
                auto const ihl = (std::to_integer<std::size_t>(f[14]) & 0xfU) * 4;
                auto const tcp = std::span<std::byte const>{f}.subspan(14 + ihl);
                if(loadBigEndian<std::uint16_t>(tcp, 0) != 7
                   || loadBigEndian<std::uint16_t>(tcp, 2) != 40000)
                {
                    continue;
                }
                auto const flags = std::to_integer<std::uint8_t>(tcp[13]);
                if((flags & 0x12U) == 0x12U) {
                    iss = loadBigEndian<std::uint32_t>(tcp, 4);
                }   // SYN-ACK
                auto const total  = loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 16);
                auto const dataAt = (std::to_integer<std::size_t>(tcp[12]) >> 4) * 4;
                auto const data   = tcp.subspan(dataAt, total - ihl - dataAt);
                echoed.insert(echoed.end(), data.begin(), data.end());
            }
        };

        frameIn(segment(1000, 0, 0x02, {}));   // SYN
        for(int i = 0; i < 64 && !iss; ++i) { pass(); }
        if(!iss) {
            std::printf("FAILED: no SYN-ACK from port 7\n");
            return false;
        }
        auto const bytes = std::as_bytes(std::span{message});
        frameIn(segment(1001, *iss + 1, 0x18, bytes));   // ACK + PSH, the data
        for(int i = 0; i < 64 && echoed.size() < bytes.size(); ++i) { pass(); }
        bool const same = std::ranges::equal(echoed, bytes);
        if(!same) {
            std::printf("FAILED: %zu of %zu bytes came back, %s\n",
                        echoed.size(),
                        bytes.size(),
                        echoed.size() == bytes.size() ? "different" : "the rest missing");
        }
        return same;
    }

}   // namespace HostPeer

// ---------------------------------------------------------------------------
// The example begins. This is the whole application.
// ---------------------------------------------------------------------------

// A service: owns its port, serves every connection on it, and echoes with
// pipe() - the packaged zero-copy loop. `service(tick)` is the canonical
// shape; take the tick as a template and the service names no clock type.
template<typename Port>
class EchoService {
public:
    explicit EchoService(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        // service(), not serveAll(): it accepts what is pending and then serves every connection on the port.
        port_.service([&](auto& conn) { (void)pipe(conn, conn); });
    }

private:
    Port port_;
};

template<typename Port>
EchoService(Port) -> EchoService<Port>;

int exampleMain() {
    // The driver, the pool and the host services (mDNS, DNS, SNTP, PTP),
    // with the boot sequence done once. On a board this is
    // `[[clang::no_destroy]] static` - main never returns there.
    // The key: on a board, HW::harvestEntropy() (a TRNG through EntropyPool).
    Node<Eth> node{{.hostname = Config::hostname}, NetFuzz::testKey(0x1234)};

    EchoService echo{node.tcp(7)};

    ServiceGroup group{node, echo};

    // On a board: `while(true)`. Here: enough passes to reach `running`, then the host check's peer, which goes on
    // polling the group while it opens a connection to port 7 and reads the echo.
    for(int i = 0; i < 64; ++i) {
        auto const tick = group.poll();
        (void)tick;   // tick.ready / tick.now / tick.link_changed
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
    }
    if(!node.ready()) { return 1; }
    return HostPeer::echoes(group) ? 0 : 2;
}

}   // namespace

// ---------------------------------------------------------------------------
// Run it, as a host check: the example that does not execute is the example
// that lies. The fake chip reports "reset complete" so the driver can walk
// its state machine to running.
// ---------------------------------------------------------------------------
int main() {
    std::printf("example: echo_node\n");
    Tc6Test::Clock::reset();
    Tc6Test::Spi::clearScript();
    Tc6Test::Spi::registers[Tc6Test::Spi::key(
      0,
      static_cast<std::uint16_t>(StandardRegister::status0))] = Status0Bits::resetComplete;

    auto const result = exampleMain();
    if(result == 1) { std::printf("FAILED: the node never became ready\n"); }
    if(result != 0) { return 1; }
    std::printf("all checks passed\n");
    return 0;
}

// host_node: the network stack as a Linux process.
//
// The same shape as a firmware's main (test/net/echo_node.cpp is the smallest one): a Node on a link driver, a few
// services, one ServiceGroup, a loop. The link driver is FdLink on a descriptor that carries Ethernet frames - a TAP
// device, a macvtap device, a packet socket, or one handed over by a parent - so the kernel's own stack, or a whole
// real network, is the peer. docs/Net/HostNode.md says how to give it a network.
//
// What it serves:
//   TCP 8080   echo                 UDP 9000   echo
//   TCP 5001   iperf (version 2)    UDP 5001   iperf (version 2)
//   TCP 8083   the admin port: `status`, `metrics`, `resolve NAME`, `ptp`, `mdns` (one line per connection)
//   TCP 8084   closes first: every connection is closed as it is accepted (the node's FIN goes first), what
//              arrives after it is read and dropped
//   TCP 8085   holds: what arrives is taken and dropped, and the node never closes - the peer's FIN leaves the
//              connection in CLOSE-WAIT until the peer resets it
// and what every node on this stack does: ARP, ICMP echo, neighbour discovery, SLAAC, the DHCP client (or the fixed
// address 192.0.2.2/24 in the `host_node_static` build), mDNS under the name "host-node".
//
// Every switch is a command-line option; the process reads no environment variable and never needs a privilege of
// its own: whoever created the device gives it to this user, or hands the descriptor over.

#include "FlowCheck.hpp"
#include "ImpairmentText.hpp"
#include "OptionCheck.hpp"
#include "PcapFile.hpp"
#include "SimChips.hpp"
#include "SimWire.hpp"
#include "SocksFront.hpp"
#include "StationFlow.hpp"
#include "WireCheck.hpp"
#include "kvasir/Net/AddressText.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Iperf.hpp"
#include "kvasir/Net/LineCommandServer.hpp"
#include "kvasir/Net/Node.hpp"
#include "kvasir/Net/ServiceGroup.hpp"
#include "kvasir/Net/drivers/Linux/FdLink.hpp"
#include "kvasir/Net/drivers/Linux/Open.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <sys/prctl.h>
#include <system_error>
#include <thread>

#if defined(HOST_NODE_CHIP_W5500) || defined(HOST_NODE_CHIP_CH390) || defined(HOST_NODE_CHIP_TC6)
    #define HOST_NODE_CHIP 1
#endif

namespace {

using namespace Kvasir::Net;
using namespace std::string_view_literals;

// ---------------------------------------------------------------------------------------------------------------
// What this node is: its buffers, its name, its address.
// ---------------------------------------------------------------------------------------------------------------

#ifdef HOST_NODE_CHIP
    // A wired board's device (host_node_w5500, _ch390, _tc6): the stack sized as the board's, and in front of the link
    // the chip's bus and ring (test/net/SimChips.hpp, DeviceTime.hpp) - the simulation's device, against the kernel.
    #ifdef HOST_NODE_CHIP_W5500
using ChipBase             = NetSim::ChipSizing<16384, 2, true>;
constexpr auto const& chip = NetSim::w5500;
    #elifdef HOST_NODE_CHIP_CH390
using ChipBase             = NetSim::ChipSizing<13312, 8, true>;
constexpr auto const& chip = NetSim::ch390;
    #else
// The two full frames of its receive buffer shared, its line a half-duplex segment (chip.segment).
using ChipBase             = NetSim::T1sSizing<2 * 1448>;
constexpr auto const& chip = NetSim::tc6;
    #endif
struct Sizing : ChipBase {
    // The node's own services listen and ask more than the board's: its echo, iperf, admin port; DNS, DHCP.
    static constexpr TcpSizing tcp = [] {
        TcpSizing sizing = ChipBase::tcp;
        sizing.listeners = 8;
        return sizing;
    }();
    static constexpr UdpSizing     udp{.sockets = 12, .rxDatagrams = 16};
    static constexpr ServiceSizing services{.dnsQueries      = 8,
                                            .dnsCacheEntries = 32,
                                            .mdnsQueries     = 4,
                                            .txStagingFrames = ChipBase::services.txStagingFrames};
    static constexpr bool          adminServer = true;
};
#else
// A process has the memory a board has not: sized for a fast peer rather than for a RAM budget.
struct Sizing : BaseNetTraits {
    // oooBlocks: segments kept while one before them is missing, for all connections together. A window of
    // 64 KiB is 45 segments, and one lost segment leaves all that follow it out of order: with 16 blocks and
    // eight downloads at once the stack dropped 39 % of what arrived out of order, and the servers sent 97
    // segments again where they sent 36 to this machine's own stack on the same path.
    #ifdef HOST_NODE_SMALL
    // The size of a board (host_node_static_small): the T1S/radio board's TCP and packet pool - 16 KiB windows,
    // sixteen out-of-order blocks for every connection together, a 32-block arena - so that what runs out on a board
    // runs out here, against the kernel: reneging when the blocks are gone, a receive ring with no chunk left.
    // Sixteen out-of-order blocks, as the boards have: against the kernel on the load cell, 8 / 16 / 24 gave 381 /
    // 230 / 230 retransmission timeouts and 484 / 133 / 94 segments dropped out of order.
    static constexpr TcpSizing    tcp{.connections                = 20,
                                      .listeners                  = 8,
                                      .rxBytes                    = 16384,
                                      .txBytes                    = 16384,
                                      .rxKeepPacketBytes          = 512,
                                      .rxChunks                   = 5,
                                      .oooBlocks                  = 16,
                                      .arenaBlocks                = 32,
                                      .arenaBlockBytes            = 1024,
                                      .arenaReservedBlocksPerConn = 1,
                                      .arenaReservingConnections  = 8,
                                      .arenaFloorBlocks           = 4};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
    #else
    static constexpr TcpSizing tcp{.connections = 16,
                                   .listeners   = 8,
                                   .rxBytes     = 65536,
                                   .txBytes     = 65536,
                                   .oooBlocks   = 192};
    // reassemblyBytes: the largest datagram put together from fragments (a 8 KiB ping goes through).
    static constexpr PacketSizing packets{.count = 512, .largeSlots = 4, .reassemblyBytes = 9216};
    #endif
    static constexpr UdpSizing udp{.sockets = 12, .rxDatagrams = 32};
    // dnsQueries: lookups at once - the SOCKS front has up to eight sessions asking. mdnsQueries: `.local` names at
    // once (`resolve`, RFC 6762 section 5.1).
    #ifdef HOST_NODE_SMALL
    // The board's staging ring: 64 frames would be twice the pool.
    static constexpr ServiceSizing services{.dnsQueries      = 8,
                                            .dnsCacheEntries = 32,
                                            .mdnsQueries     = 4,
                                            .txStagingFrames = 12};
    #else
    static constexpr ServiceSizing services{.dnsQueries      = 8,
                                            .dnsCacheEntries = 32,
                                            .mdnsQueries     = 4,
                                            .txStagingFrames = 64};
    #endif
    static constexpr bool adminServer = true;
    #if defined(HOST_NODE_LOSS_PROBE) || defined(HOST_NODE_SMALL)
    // RFC 8985's loss recovery, the tail loss probe and loss detection by time: the variant that has it, and the
    // node at a board's size, because the boards it stands for have it on.
    static constexpr TcpFeatures features{.lossProbe = true};
    #endif
};
#endif

struct Config {
    using Traits = ResolvedTraits<Sizing>;

    // Locally administered; `--mac` replaces it (two nodes on one network need two).
    static constexpr MacAddress       mac      = "02:00:00:00:00:02"_mac;
    static constexpr std::string_view hostname = "host-node";

#ifdef HOST_NODE_STATIC
    static constexpr StaticIpConfig ipConfig{"192.0.2.2"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
#else
    static constexpr DhcpIpConfig ipConfig{};
    // And an address from a DHCPv6 server, where the network has one.
    static constexpr bool enableDhcpv6 = true;
#endif
};

using Clock = std::chrono::steady_clock;

// The link reads and writes through a device's bus where one is attached (--device builds), else straight through.
struct LinkTraits : Kvasir::Linux::DefaultTraits {
    using Io = NetSim::DeviceIo<Clock, NetSim::SocketIo>;
};

using Eth = Kvasir::Linux::FdLink<Clock, Config, LinkTraits>;

#ifdef HOST_NODE_CHIP
// The chip's line where it is a half-duplex segment (chip.segment): the device's frames and the kernel's take turns.
[[maybe_unused]] NetSim::Medium& chipMedium() {
    static NetSim::Medium medium{chip.bus.lineByteTime, NetSim::lineOverheadBytes};
    return medium;
}

// The chip's bus between the stack and the wire (main), and what `metrics` says of it.
NetSim::Device<Clock>& chipDevice() {
    static NetSim::Device<Clock> device{[] {
        NetSim::DeviceSpec spec = chip.bus;
        if constexpr(chip.segment) { spec.medium = &chipMedium(); }
        return spec;
    }()};
    return device;
}

constexpr std::size_t chipMetricBytes = metricLineBytes("drv.", "chain_cuts");
#else
constexpr std::size_t chipMetricBytes = 0;
#endif

constexpr std::uint16_t echoPort    = 8080;
constexpr std::uint16_t sinkPort    = 8081;   // what arrives is taken and dropped
constexpr std::uint16_t sourcePort  = 8082;   // the checked stream, as fast as it is taken
constexpr std::uint16_t udpEchoPort = 9000;
constexpr std::uint16_t adminPort   = 8083;
// The closing states for a peer that drives them (test/net_live/reaction_grid.py): FIN-WAIT-1/2 and TIME-WAIT
// behind 8084, CLOSE-WAIT behind 8085; LAST-ACK is the sink's (it closes when the peer has).
constexpr std::uint16_t closeFirstPort = 8084;
constexpr std::uint16_t holdPort       = 8085;

// ---------------------------------------------------------------------------------------------------------------
// The services. Each owns its port; service(tick) is its whole pass.
// ---------------------------------------------------------------------------------------------------------------

template<typename Port>
class TcpEcho {
public:
    explicit TcpEcho(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) { (void)pipe(connection, connection); });
    }

private:
    Port port_;
};

template<typename Port>
TcpEcho(Port) -> TcpEcho<Port>;

// Takes everything and drops it: the far side's upload. With a pace (--sink-pace) it takes no more than so many
// octets a millisecond, all connections together: a slow application, whose receive window shuts and opens again -
// the far side has to probe it, and a window update this node sends matters.
template<typename Port>
class TcpSink {
public:
    using Pace = Rate<std::chrono::milliseconds>;

    TcpSink(Port                port,
            std::optional<Pace> pace)
      : port_{port}
      , pace_{pace} {}

    template<typename Tick>
    void service(Tick const& tick) {
        if(!pace_) {
            port_.service([&](auto& connection) {
                std::array<std::byte, 2048> chunk{};
                while(!connection.receive(std::span<std::byte>{chunk}).empty()) {}
            });
            return;
        }
        // Earned since the last pass, at most a chunk: a pace is no burst after a pause.
        if(!earnedFrom_) { earnedFrom_ = tick.now; }
        auto const since  = std::chrono::duration_cast<Pace::per>(tick.now - *earnedFrom_);
        auto const earned = static_cast<std::size_t>(since.count()) * pace_->count;
        if(earned != 0) { earnedFrom_ = *earnedFrom_ + since; }
        budget_ = std::min(budget_ + earned, maxBudget);
        port_.service([&](auto& connection) {
            std::array<std::byte, maxBudget> chunk{};
            while(budget_ != 0) {
                auto const taken
                  = connection.receive(std::span<std::byte>{chunk}.first(budget_)).size();
                if(taken == 0) { break; }
                budget_ -= taken;
            }
        });
    }

private:
    static constexpr std::size_t maxBudget = 2048;

    Port                             port_;
    std::optional<Pace>              pace_;
    std::optional<Clock::time_point> earnedFrom_{};
    std::size_t                      budget_{0};
};

template<typename Port>
TcpSink(Port,
        std::optional<Rate<std::chrono::milliseconds>>) -> TcpSink<Port>;

// The checked stream, from each connection's first octet, as fast as it is taken: the far side's download, which it
// checks octet by octet. A table of 2039 octets (a prime: no buffer or block size is a multiple of it), each the top
// octet of xorshift32 (Marsaglia, "Xorshift RNGs", 2003, the triple 13, 17, 5) from 0x9E3779B9, over and over.
template<typename Port>
class TcpSource {
public:
    explicit TcpSource(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            std::size_t& at = positions_[connection.remotePort()];
            for(;;) {
                std::size_t const room
                  = std::min(connection.sendSpace(), table.size() - at % table.size());
                if(room == 0) { return; }
                auto const taken = connection.send(
                  std::span<std::byte const>{table}.subspan(at % table.size(), room));
                at += taken;
                if(taken < room) { return; }
            }
        });
    }

private:
    static constexpr std::array<std::byte, 2039> table = [] {
        std::array<std::byte, 2039> bytes{};
        std::uint32_t               state = 0x9E3779B9U;
        for(auto& byte : bytes) {
            state ^= state << 13U;
            state ^= state >> 17U;
            state ^= state << 5U;
            byte = static_cast<std::byte>(state >> 24U);
        }
        return bytes;
    }();

    Port                                 port_;
    std::map<std::uint16_t, std::size_t> positions_{};
};

template<typename Port>
TcpSource(Port) -> TcpSource<Port>;

// Closes each connection as it is accepted, before the peer sent anything: the node's FIN is the first of the two.
// RFC 9293's CLOSE ends the sending only: what arrives after it is still read (and dropped), as a socket shut for
// writing does.
template<typename Port>
class TcpCloseFirst {
public:
    explicit TcpCloseFirst(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service(
          [](auto& connection) {
              std::array<std::byte, 2048> chunk{};
              while(!connection.receive(std::span<std::byte>{chunk}).empty()) {}
          },
          [](auto& connection) { connection.close(); });
    }

private:
    Port port_;
};

template<typename Port>
TcpCloseFirst(Port) -> TcpCloseFirst<Port>;

// Takes what arrives and drops it, and never closes its side: after the peer's FIN the connection stays in
// CLOSE-WAIT until the peer resets it (its slot is the pool's again then).
template<typename Port>
class TcpHold {
public:
    explicit TcpHold(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service(
          [](auto& connection) {
              std::array<std::byte, 2048> chunk{};
              while(!connection.receive(std::span<std::byte>{chunk}).empty()) {}
          },
          PeerClose::leaveToService);
    }

private:
    Port port_;
};

template<typename Port>
TcpHold(Port) -> TcpHold<Port>;

template<typename Port>
class UdpEcho {
public:
    explicit UdpEcho(Port port) : port_{std::move(port)} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        // The reply goes out in the packet the datagram arrived in: its stripped headers are the reply's headroom.
        port_.service(
          [&](auto& datagram) { (void)port_->reply(datagram, std::move(datagram.pkt)); });
    }

private:
    Port port_;
};

template<typename Port>
UdpEcho(Port) -> UdpEcho<Port>;

// `status`: who this node is on the network right now.
class Status {
public:
    explicit Status(Eth& eth) : eth_{eth} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {}

    template<typename Writer>
    bool command(CommandLine const& line,
                 Writer&            out) {
        if(!line.is("status")) { return false; }
        std::array<char, ipv6TextSize> text{};
        out.kv("build", "host_node"sv);
        out.kv("mac", toText(eth_.host.mac, text));
        out.kv("ipv4", toText(eth_.host.ip, text));
        out.kv("gateway", toText(eth_.host.gateway, text));
        out.kv("ipv6_link_local", toText(eth_.host.v6LinkLocal, text));
        out.kv("ipv6_global", toText(eth_.host.v6Global(), text));
        // The address a DHCPv6 server assigned, once it has passed its duplicate address test; :: before.
        out.kv("ipv6_dhcp",
               toText(eth_.host.ownsDhcpV6(eth_.host.v6Dhcp) ? eth_.host.v6Dhcp
                                                             : Kvasir::Net::Ipv6Address{},
                      text));
        // The resolver named over IPv6: a router advertisement's (RFC 8106) or a DHCPv6 server's.
        out.kv("ipv6_dns", toText(eth_.host.v6DnsServer, text));
        out.kv("link_generation", eth_.stack.linkGeneration());
        return true;
    }

    static constexpr std::string_view usage() { return "status"; }

private:
    Eth& eth_;
};

// `metrics`: every counter of the stack (`net.`) and of the link (`drv.`), one per line.
class Metrics {
public:
    explicit Metrics(Eth& eth) : eth_{eth} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {}

    template<typename Writer>
    bool command(CommandLine const& line,
                 Writer&            out) {
        if(!line.is("metrics")) { return false; }
        eth_.host.stats.forEach(
          [&](std::string_view name, std::uint32_t value) { out.putMetric("net.", name, value); });
        // The sum of the outcome counters (Counters.hpp): equal to frames_received whenever no frame is being
        // handled - every frame has exactly one outcome.
        out.putMetric("net.",
                      "frame_outcomes",
                      static_cast<std::uint32_t>(eth_.host.stats.outcomeSum()));
        forEachCounter(eth_.health(), [&](std::string_view name, std::uint32_t value) {
            out.putMetric("drv.", name, value);
        });
#ifdef HOST_NODE_CHIP
        // The board's driver counts the chains its command queue cut at 1 ms (chain_cuts); the chip's model, as they
        // do (DeviceTime.hpp driverChainCuts): the same name, to compare a run here with one on the board.
        out.putMetric("drv.", "chain_cuts", chipDevice().driverChainCuts());
#endif
        return true;
    }

    static constexpr std::string_view usage() { return "metrics"; }

    // The table at its longest - every counter at ten digits. The admin server is sized for it (lineReplyBytes).
    static constexpr std::size_t maxReplyBytes
      = metricTextBytes<Kvasir::Net::NetCountersT<Eth::Traits::metrics>>("net.")
      + metricLineBytes("net.", "frame_outcomes") + metricTextBytes<Eth::Health>("drv.")
      + chipMetricBytes;

private:
    Eth& eth_;
};

// `resolve NAME [6]`: one name through the stack's own resolver (an AAAA record with `6`) - a name in ".local."
// through its mDNS querier (RFC 6762 section 3: such a query "MUST be sent to" the mDNS group; Mdns.hpp's
// MdnsQuerier), any other through its DnsClient. A lookup takes longer than a command may, so the first call starts it
// and says `state pending`; the same command again says how it stands, and the call that reports the end - `resolved`
// with the `address`, `notFound`, `noData`, `truncated`, `failed`, `timedOut` - lets it go. `busy`: every lookup this
// command runs at once is running; `badName`: no domain name.
class Resolve {
public:
    using Services     = typename Node<Eth>::Services;
    using Resolver     = typename Services::Resolver;
    using MdnsResolver = typename Services::MdnsResolver;

    explicit Resolve(Services& services)
      : resolver_{services.dns()}
      , mdns_{services.mdnsResolver()} {}

    template<typename Tick>
    void service(Tick const& tick) {
        now_ = tick.now;
        // A lookup nobody asked about again is let go: the caller went away.
        for(auto& entry : entries_) {
            if(entry.used && tick.now >= entry.forgetAt) { drop(entry); }
        }
    }

    template<typename Writer>
    bool command(CommandLine const& line,
                 Writer&            out) {
        if(!line.is("resolve")) { return false; }
        auto const name   = line.word(1);
        bool const wantV6 = line.word(2) == "6";
        auto const parsed = DnsName::fromText(name);
        if(name.empty() || !parsed) {
            out.kv("state", "badName"sv);
            return true;
        }
        Entry* entry = find(name, wantV6);
        if(entry == nullptr) {
            entry = find({}, false);   // a free one
            if(entry == nullptr) {
                out.kv("state", "busy"sv);
                return true;
            }
            bool const viaMdns = mdns::inLocal(*parsed);
            auto const handle
              = viaMdns ? mdns_.resolve(name, wantV6) : resolver_.resolve(name, wantV6);
            *entry = Entry{.used    = true,
                           .wantV6  = wantV6,
                           .viaMdns = viaMdns,
                           .name    = std::string{name},
                           .handle  = handle};
            if(status(*entry) == DnsStatus::idle) {   // no query slot, or no resolver to ask
                *entry = Entry{};
                out.kv("state", "busy"sv);
                return true;
            }
        }
        entry->forgetAt   = now_ + patience;
        auto const status = this->status(*entry);
        out.kv("state", describe(status));
        if(status == DnsStatus::pending) { return true; }
        auto const address
          = entry->viaMdns ? mdns_.address(entry->handle) : resolver_.address(entry->handle);
        if(address) {
            std::array<char, ipv6TextSize> text{};
            out.kv("address", toText(*address, text));
        }
        drop(*entry);
        return true;
    }

    static constexpr std::string_view usage() { return "resolve NAME [6]"; }

private:
    static constexpr std::chrono::seconds patience{60};

    struct Entry {
        bool              used{false};
        bool              wantV6{false};
        bool              viaMdns{false};
        std::string       name{};
        DnsHandle         handle{};
        Clock::time_point forgetAt{};
    };

    [[nodiscard]] static constexpr std::string_view describe(DnsStatus status) {
        switch(status) {
        case DnsStatus::idle:      return "idle";
        case DnsStatus::pending:   return "pending";
        case DnsStatus::resolved:  return "resolved";
        case DnsStatus::notFound:  return "notFound";
        case DnsStatus::noData:    return "noData";
        case DnsStatus::truncated: return "truncated";
        case DnsStatus::failed:    return "failed";
        case DnsStatus::timedOut:  return "timedOut";
        }
        return "?";
    }

    [[nodiscard]] DnsStatus status(Entry const& entry) const {
        return entry.viaMdns ? mdns_.status(entry.handle) : resolver_.status(entry.handle);
    }

    // The entry for this lookup; with an empty name, a free one.
    [[nodiscard]] Entry* find(std::string_view name,
                              bool             wantV6) {
        for(auto& entry : entries_) {
            if(name.empty() ? !entry.used
                            : (entry.used && entry.wantV6 == wantV6 && entry.name == name))
            {
                return &entry;
            }
        }
        return nullptr;
    }

    void drop(Entry& entry) {
        if(entry.viaMdns) {
            mdns_.release(entry.handle);
        } else {
            resolver_.release(entry.handle);
        }
        entry = Entry{};
    }

    Resolver&            resolver_;
    MdnsResolver&        mdns_;
    Clock::time_point    now_{};
    std::array<Entry, 6> entries_{};
};

// `ptp`: what the PTP client (Ptp.hpp, a slave on domain 0 in every node) measured last against the master on the
// link - IEEE 1588's offsetFromMaster and the mean path delay in nanoseconds, against this process's steady clock, the
// sequenceId of the Sync they came from - and whether it still believes the master; `state none` before a first
// measurement. A master on CLOCK_REALTIME (ptp4l with software timestamps) is then (steady - realtime) ahead of it.
class PtpReport {
public:
    using Services = typename Node<Eth>::Services;

    explicit PtpReport(Services const& services) : services_{services} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {}

    template<typename Writer>
    bool command(CommandLine const& line,
                 Writer&            out) {
        if(!line.is("ptp")) { return false; }
        auto const sample = services_.ptp().last();
        if(!sample) {
            out.kv("state", "none"sv);
            return true;
        }
        out.kv("state", services_.ptp().synchronized(Clock::now()) ? "synchronized"sv : "stale"sv);
        Digits text{};
        out.kv("offset_ns", decimal(sample->offsetFromMaster.count(), text));
        out.kv("path_delay_ns", decimal(sample->pathDelay.count(), text));
        out.kv("sequence", static_cast<std::uint32_t>(sample->sequence));
        return true;
    }

    static constexpr std::string_view usage() { return "ptp"; }

private:
    using Digits = std::array<char, 24>;   // a 64-bit integer in decimal, its sign with it

    Services const& services_;

    [[nodiscard]] static std::string_view decimal(std::int64_t value,
                                                  Digits&      text) {
        auto const result = std::to_chars(text.data(), text.data() + text.size(), value);
        return {text.data(), static_cast<std::size_t>(result.ptr - text.data())};
    }
};

// `mdns`: the name the mDNS responder (Mdns.hpp) holds or asks for - "host-node.local", or the one it took after a
// conflict (RFC 6762 section 9: "host-node-2.local") - whether it is established (probed, announced) and whether
// another host ever claimed a name of ours; `state none` before it started.
class MdnsReport {
public:
    using Services = typename Node<Eth>::Services;

    explicit MdnsReport(Services const& services) : services_{services} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {}

    template<typename Writer>
    bool command(CommandLine const& line,
                 Writer&            out) {
        if(!line.is("mdns")) { return false; }
        auto const& mdns = services_.mdns();
        if(!mdns.started()) {
            out.kv("state", "none"sv);
            return true;
        }
        out.kv("state", mdns.established() ? "established"sv : "probing"sv);
        // The wire form, length-prefixed labels, as dotted text.
        std::array<char, Kvasir::Net::dns::maxName> text{};
        std::size_t                                 used = 0;
        auto const                                  wire = mdns.name().wire();
        for(std::size_t at = 0; at < wire.size();) {
            auto const length = std::to_integer<std::size_t>(wire[at]);
            if(length == 0 || at + 1 + length > wire.size() || used + length + 1 > text.size()) {
                break;
            }
            if(used != 0) { text[used++] = '.'; }
            for(std::size_t i = 0; i < length; ++i) {
                text[used++] = std::to_integer<char>(wire[at + 1 + i]);
            }
            at += 1 + length;
        }
        out.kv("name", std::string_view{text.data(), used});
        out.kv("conflict", mdns.conflictDetected() ? "yes"sv : "no"sv);
        return true;
    }

    static constexpr std::string_view usage() { return "mdns"; }

private:
    Services const& services_;
};

// What sees every frame of the link: the capture, WireCheck (test/net/WireCheck.hpp) on each frame the node sent -
// against a real peer, too, a frame has to be one a host may send - and OptionCheck (test/net/OptionCheck.hpp),
// which is shown both directions and holds each segment sent against what the connection's two SYNs agreed on, and
// FlowCheck (test/net/FlowCheck.hpp), which follows each connection's windows and acknowledgements from the frames
// of both directions, those sent as the stack makes them, and MadeFrames (test/net/MadeFrames.hpp): all of them
// leave. A finding is said once per rule on the standard error, counted, and makes the exit status 4.
// An acknowledgement owed at once is given 200 ms here, not the simulated wire's 50: a process on a busy machine
// is not always scheduled within that.
class Watch {
public:
    explicit Watch(Eth& eth) : eth_{eth} {}

    // A capture of every frame the link carried, with the time of day it was seen at.
    NetSim::PcapFile capture;

    void frame(std::span<std::byte const> bytes,
               Kvasir::Linux::Direction   direction) {
        capture.frame(bytes,
                      std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::system_clock::now().time_since_epoch()));
        bool const sent   = direction == Kvasir::Linux::Direction::out;
        auto const option = options_.broken(bytes, sent);
        // Of a frame received, only what FlowCheck found when it came: an acknowledgement the node owed and has not
        // sent.
        flow_.onWire(bytes, sent);
        if(!sent) { return; }
        auto rule = option;
        if(!rule) {
            WireCheck::Mac ours{};
            for(std::size_t i = 0; i < ours.size(); ++i) {
                ours[i] = std::to_integer<std::uint8_t>(eth_.host.mac.octets[i]);
            }
            rule = WireCheck::broken(bytes, ours);
        }
        if(rule) { found(*rule, bytes); }
    }

    // After a pass in which the driver was polled.
    void passed() { flow_.passed(); }

    [[nodiscard]] std::uint32_t findings() const { return findings_; }

    // How many segments sent FlowCheck judged, and whether there were some and it judged none.
    [[nodiscard]] unsigned long long judged() const { return flow_.flows.judged(); }

    [[nodiscard]] bool blind() const { return flow_.flows.blind(); }

    // The most frames that waited in the driver's staging ring at once.
    [[nodiscard]] std::size_t mostStaged() const { return flow_.most(); }

private:
    using FlowCheck = WireCheck::FlowCheck;

    void found(std::string_view           rule,
               std::span<std::byte const> bytes) {
        ++findings_;
        if(rule == lastRule_) { return; }
        lastRule_ = rule;
        std::fprintf(stderr,
                     "WireCheck: %.*s\n  the frame (%zu bytes):",
                     static_cast<int>(rule.size()),
                     rule.data(),
                     bytes.size());
        for(auto const octet : bytes) {
            std::fprintf(stderr, " %02x", std::to_integer<unsigned>(octet));
        }
        std::fputc('\n', stderr);
    }

    [[nodiscard]] static FlowCheck::Time now() {
        return std::chrono::duration_cast<FlowCheck::Time>(
          std::chrono::steady_clock::now().time_since_epoch());
    }

    Eth&                        eth_;
    WireCheck::OptionCheck      options_{};
    WireCheck::StationFlow<Eth> flow_{
      eth_,
      FlowCheck::Bounds{.immediateAck = std::chrono::milliseconds{200}},
      &Watch::now,
      [this](std::string_view rule, std::span<std::byte const> bytes) { found(rule, bytes); }};
    std::uint32_t    findings_{0};
    std::string_view lastRule_{};
};

// ---------------------------------------------------------------------------------------------------------------
// The command line.
// ---------------------------------------------------------------------------------------------------------------

enum class Source : std::uint8_t { none, tap, macvtap, packet, descriptor };

struct Options {
    Source                     source{Source::none};
    std::string_view           interface{};
    int                        descriptor{-1};
    std::optional<MacAddress>  mac{};
    char const*                capture{nullptr};
    std::string_view           token{};
    std::array<IpPrefix, 4>    allowed{};
    std::size_t                allowedCount{0};
    std::chrono::seconds       runFor{0};
    std::uint16_t              socksPort{0};
    std::optional<Ipv4Address> dns{};
    // A bad wire between the stack and the device (test/net/Impairment.hpp): what the node receives, what it sends.
    std::optional<NetSim::ImpairmentSpec> impairIn{};
    std::optional<NetSim::ImpairmentSpec> impairOut{};
    std::uint64_t                         impairSeed{1};
    // The sink port's application: as fast as it can (none), or so many octets a millisecond.
    std::optional<Rate<std::chrono::milliseconds>> sinkPace{};
};

void usage() {
    std::fputs(
      "usage: host_node (--tap NAME | --macvtap INTERFACE | --packet INTERFACE | --fd NUMBER)\n"
      "                 [--mac HH:HH:HH:HH:HH:HH] [--pcap FILE]\n"
      "                 [--admin-allow PREFIX]... [--admin-token TEXT] [--run-seconds N]\n"
      "                 [--socks5 PORT] [--dns ADDRESS]\n"
      "                 [--impair-in SPEC] [--impair-out SPEC] [--impair-seed N]\n"
      "                 [--sink-pace OCTETS]\n"
      "\n"
      "  --tap NAME           a TAP device (created for this user beforehand, or creatable)\n"
      "  --macvtap INTERFACE  a macvtap interface; its hardware address is used unless --mac says "
      "another\n"
      "  --packet INTERFACE   a packet socket on INTERFACE (needs CAP_NET_RAW)\n"
      "  --fd NUMBER          a descriptor this process inherited, carrying whole Ethernet frames\n"
      "  --mac ADDRESS        the node's hardware address\n"
      "  --pcap FILE          write every frame read and written to FILE (pcap)\n"
      "  --admin-allow PREFIX a prefix whose hosts may use the admin port (up to four; link-local "
      "always may)\n"
      "  --admin-token TEXT   the admin port's token line\n"
      "  --run-seconds N      stop after N seconds\n"
      "  --socks5 PORT        a SOCKS5 front on 127.0.0.1:PORT: programs here connect through the "
      "stack\n"
      "  --dns ADDRESS        the resolver the stack asks (else the one its DHCP lease names)\n"
      "  --impair-in SPEC     a bad wire for what the node receives, --impair-out for what it "
      "sends:\n"
      "                       "
      "loss=1%,corrupt=0.5%,dup=2%,reorder=10%,hold=3ms,delay=20ms,jitter=5ms,\n"
      "                       rate=10mbit,queue=32,largest=1294 (any of them); --impair-seed N "
      "decides\n"
      "                       which frames (the same seed, the same decisions). The device is not "
      "asked\n"
      "                       for again when it goes away while one of these is given.\n"
      "  --sink-pace OCTETS   the sink port (8081) takes at most OCTETS a millisecond, all "
      "connections\n"
      "                       together (1 .. 65535): a slow application, its window shut and "
      "opened again\n",
      stderr);
}

[[nodiscard]] bool parse(int               count,
                         char const* const values[],
                         Options&          options) {
    std::span<char const* const> const arguments{values, static_cast<std::size_t>(count)};
    for(std::size_t i = 1; i < arguments.size(); ++i) {
        std::string_view const option{arguments[i]};
        if(i + 1 >= arguments.size()) { return false; }   // every option takes a value
        std::string_view const value{arguments[++i]};
        auto const             number = [&](auto& into) {
            auto const result
              = std::from_chars(std::to_address(value.begin()), std::to_address(value.end()), into);
            return result.ec == std::errc{} && result.ptr == value.data() + value.size();
        };
        if(option == "--tap" || option == "--macvtap" || option == "--packet") {
            options.source    = option == "--tap"     ? Source::tap
                              : option == "--macvtap" ? Source::macvtap
                                                      : Source::packet;
            options.interface = value;
        } else if(option == "--fd") {
            options.source = Source::descriptor;
            if(!number(options.descriptor) || options.descriptor < 0) { return false; }
        } else if(option == "--mac") {
            options.mac = MacAddress::fromText(value);
            if(!options.mac) { return false; }
        } else if(option == "--pcap") {
            options.capture = arguments[i];
        } else if(option == "--admin-allow") {
            auto const prefix = IpPrefix::fromText(value);
            if(!prefix || options.allowedCount == options.allowed.size()) { return false; }
            options.allowed[options.allowedCount++] = *prefix;
        } else if(option == "--admin-token") {
            options.token = value;
        } else if(option == "--socks5") {
            if(!number(options.socksPort) || options.socksPort == 0) { return false; }
        } else if(option == "--dns") {
            options.dns = Ipv4Address::fromText(value);
            if(!options.dns) { return false; }
        } else if(option == "--impair-in" || option == "--impair-out") {
            auto const spec = NetSim::parseImpairment(value);
            if(!spec) { return false; }
            (option == "--impair-in" ? options.impairIn : options.impairOut) = *spec;
        } else if(option == "--impair-seed") {
            if(!number(options.impairSeed)) { return false; }
        } else if(option == "--sink-pace") {
            std::uint16_t octets = 0;
            if(!number(octets) || octets == 0) { return false; }
            options.sinkPace = Rate<std::chrono::milliseconds>{.count = octets};
        } else if(option == "--run-seconds") {
            long seconds = 0;
            if(!number(seconds) || seconds < 0) { return false; }
            options.runFor = std::chrono::seconds{seconds};
        } else {
            return false;
        }
    }
    return options.source != Source::none;
}

[[nodiscard]] Kvasir::Linux::Opened open(Options const& options) {
    switch(options.source) {
    case Source::tap:        return Kvasir::Linux::openTap(options.interface);
    case Source::macvtap:    return Kvasir::Linux::openMacvtap(options.interface);
    case Source::packet:     return Kvasir::Linux::openPacket(options.interface);
    case Source::descriptor: return Kvasir::Linux::adopt(options.descriptor);
    case Source::none:       break;
    }
    return std::unexpected{
      Kvasir::Linux::OpenError{"no link given", EINVAL}
    };
}

// Set by SIGINT and SIGTERM: the loop ends, the capture is closed, the counters are printed.
std::sig_atomic_t volatile stopRequested = 0;

extern "C" void requestStop(int signal);

extern "C" void requestStop(int /* signal */) { stopRequested = 1; }

}   // namespace

int main(int   argc,
         char* argv[]) {
    Options options;
    if(!parse(argc, argv, options)) {
        usage();
        return 2;
    }

    auto link = open(options);
    if(!link) {
        std::fprintf(stderr,
                     "host_node: %.*s: %s\n",
                     static_cast<int>(link.error().step.size()),
                     link.error().step.data(),
                     std::generic_category().message(link.error().error).c_str());
        return 1;
    }
    // A macvtap delivers what is addressed to its interface: that address is the node's unless told otherwise.
    if(options.source == Source::macvtap && !options.mac) {
        if(auto const address = Kvasir::Linux::hardwareAddressOf(options.interface)) {
            options.mac = *address;
        }
    }
    auto const key = Kvasir::Linux::randomKey();
    if(!key) {
        std::fputs("host_node: the kernel gave no random numbers\n", stderr);
        return 1;
    }

    // The driver, the connection pool and the host services. Static: it is the size of all its buffers.
    static Node<Eth> node{{.hostname = Config::hostname}, *key};
    Eth&             eth = node.eth();

    Watch watch{eth};
    if(options.capture != nullptr && !watch.capture.open(options.capture)) {
        std::fprintf(stderr,
                     "host_node: %s: %s\n",
                     options.capture,
                     std::generic_category().message(errno).c_str());
        return 1;
    }
    eth.observer = decltype(eth.observer)::bind<&Watch::frame>(watch);
    // With a bad wire asked for, the driver's descriptor is one end of a socket pair and the wire (the simulation's:
    // test/net/SimWire.hpp) carries the frames between its other end and the device, each direction through its
    // own impairment.
    std::optional<NetSim::Wire<Clock>> wire;
    std::size_t                        devicePort  = 0;
    std::size_t                        stationPort = 0;
#ifdef HOST_NODE_CHIP
    // The chip's bus between the stack and the wire: a wire there always, clean unless asked otherwise.
    auto&          device    = chipDevice();
    constexpr bool hasDevice = true;
#else
    constexpr bool hasDevice = false;
#endif
    if(options.impairIn || options.impairOut || hasDevice) {
        wire.emplace(options.impairSeed);
        stationPort = wire->addPort();
        devicePort  = wire->adoptPort(link->get());
        wire->impair(stationPort, options.impairOut.value_or(NetSim::ImpairmentSpec{}));
        NetSim::ImpairmentSpec impairIn = options.impairIn.value_or(NetSim::ImpairmentSpec{});
#ifdef HOST_NODE_CHIP
        if constexpr(chip.segment) { impairIn.medium = &chipMedium(); }
#endif
        wire->impair(devicePort, impairIn);
        eth.attach(wire->stationEnd(stationPort), options.mac);
#ifdef HOST_NODE_CHIP
        LinkTraits::Io::attach(wire->stationEnd(stationPort), device);
        std::fprintf(stderr, "host_node: a %s's bus in front of the link\n", chip.name);
#endif
    } else {
        eth.attach(link->get(), options.mac);
    }
    if(options.dns) { eth.host.dnsServer = *options.dns; }

    TcpEcho          echo{node.tcp(echoPort)};
    TcpSink          sink{node.tcp(sinkPort), options.sinkPace};
    TcpSource        source{node.tcp(sourcePort)};
    TcpCloseFirst    closeFirst{node.tcp(closeFirstPort)};
    TcpHold          hold{node.tcp(holdPort)};
    UdpEcho          udpEcho{node.udp(udpEchoPort)};
    iperf::TcpServer iperfTcp{node.tcp(iperf::defaultPort)};
    iperf::UdpServer iperfUdp{node.udp(iperf::defaultPort)};
    Status           status{eth};
    Metrics          metrics{eth};
    Resolve          resolve{node.host()};
    PtpReport        ptp{node.host()};
    MdnsReport       mdnsReport{node.host()};

    auto const adminTcp = node.tcp(adminPort, PortClass::service);
    LineCommandServer<std::remove_cvref_t<decltype(adminTcp)>, lineReplyBytes<Metrics>> admin{
      adminTcp,
      LineCommandConfig{.allowed
                        = std::span<IpPrefix const>{options.allowed}.first(options.allowedCount),
                        .token = options.token}
    };

    SocksFront socks{node, options.socksPort};
    if(options.socksPort != 0 && !socks.listening()) {
        std::fprintf(stderr,
                     "host_node: 127.0.0.1:%u: %s\n",
                     static_cast<unsigned>(options.socksPort),
                     std::generic_category().message(errno).c_str());
        return 1;
    }

    ServiceGroup group{node,
                       echo,
                       sink,
                       source,
                       closeFirst,
                       hold,
                       udpEcho,
                       iperfTcp,
                       iperfUdp,
                       status,
                       metrics,
                       resolve,
                       ptp,
                       mdnsReport,
                       socks};

#ifdef HOST_NODE_CHIP
    // The device's bus wakes the loop on time only without the kernel's timer slack (50 us by default): a late pass
    // is bus time the chip never had.
    (void)::prctl(PR_SET_TIMERSLACK, 1UL, 0UL, 0UL, 0UL);
    device.allowLag(std::chrono::milliseconds{1});
#endif
    (void)std::signal(SIGINT, requestStop);
    (void)std::signal(SIGTERM, requestStop);

    std::array<char, ipv6TextSize> text{};
    std::fprintf(stderr,
                 "host_node: up as %.*s\n",
                 static_cast<int>(toText(eth.host.mac, text).size()),
                 text.data());

    auto const started   = Clock::now();
    auto       reopenAt  = started;
    auto       flushAt   = started;
    bool       announced = false;
    // With a device, a pass of the stack runs only when its bus is free, and what it sent leaves when its bus time
    // is over (DeviceIo::flush).
    auto const carry = [&] {
        if(wire) {
            LinkTraits::Io::flush(wire->stationEnd(stationPort));
            wire->pass(Clock::now());
        }
    };
    auto const pass = [&] {
        carry();
#ifdef HOST_NODE_CHIP
        if(!device.begin(Clock::now())) { return; }
        // The board's loop sends what is staged before it reads (DeviceSpec::sendFirst).
        LinkTraits::Io::sendFirst(wire->stationEnd(stationPort),
                                  eth,
                                  Kvasir::Linux::Direction::out);
#endif
        auto const ran = group.poll();
        if(ran.ready) { group.serveAdmin(admin, ran); }
        watch.passed();
#ifdef HOST_NODE_CHIP
        device.passed(Clock::now());
#endif
        carry();
    };
    while(stopRequested == 0) {
        pass();
        auto const now = Clock::now();

        if(!eth.ready()) {
            // The descriptor failed (the device went away). Every error recovers by itself: ask for it again, once
            // a second, for as long as it takes. A handed-over descriptor cannot be asked for again.
            if(options.source == Source::descriptor) {
                std::fputs("host_node: the descriptor failed and cannot be reopened\n", stderr);
                return 3;
            }
            if(now >= reopenAt) {
                reopenAt = now + std::chrono::seconds{1};
                (void)eth.detach();
                link = open(options);
                if(link) {
                    eth.attach(link->get(), options.mac);
                    if(options.dns) { eth.host.dnsServer = *options.dns; }
                    std::fputs("host_node: link is back\n", stderr);
                }
            }
        } else if(!announced && eth.host.hasIp()) {
            announced = true;
            std::fprintf(stderr,
                         "host_node: address %.*s\n",
                         static_cast<int>(toText(eth.host.ip, text).size()),
                         text.data());
        }

        if(now >= flushAt) {
            flushAt = now + std::chrono::seconds{1};
            watch.capture.flush();
        }
        if(options.runFor.count() != 0 && now - started >= options.runFor) { break; }

        if constexpr(hasDevice) {
#ifdef HOST_NODE_CHIP
            // The device's time is fine-grained: a millisecond's wait would be three frames of its bus. Its passes
            // follow one another as a board's main loop does: the next when the bus is free again.
            std::this_thread::sleep_until(device.freeAt());
#endif
        } else {
            (void)eth.wait(std::chrono::milliseconds{1});
        }
    }

    if(wire) {
        auto const& in  = wire->impairment(devicePort);
        auto const& out = wire->impairment(stationPort);
        std::fprintf(
          stderr,
          "host_node: the bad wire: in %u frames, %u lost, %u doubled, %u damaged, %u held back, "
          "%u "
          "dropped by the queue; out %u frames, %u lost, %u doubled, %u damaged, %u held back, %u "
          "dropped by the queue\n",
          in.offered,
          in.lost,
          in.duplicated,
          in.corrupted,
          in.reordered,
          in.queueDrops,
          out.offered,
          out.lost,
          out.duplicated,
          out.corrupted,
          out.reordered,
          out.queueDrops);
    }
#ifdef HOST_NODE_CHIP
    std::fprintf(
      stderr,
      "host_node: the %s: %u frames dropped by its ring, its bus busy %lld ms of %lld; %u frames "
      "sent before a pass read (not in the written count below), %u waited for the one before "
      "(SEND_OK, TXREQ), %u left to the next pass (its budget spent, or a frame held), %u chains "
      "cut "
      "at 1 ms as the drivers count them (chain_cuts)\n",
      chip.name,
      device.ringDrops(),
      static_cast<long long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(device.busy()).count()),
      static_cast<long long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - started).count()),
      device.sentFirst(),
      device.sendOkWaits(),
      device.leftToNext(),
      device.driverChainCuts());
#endif
    auto const health = eth.health();
    std::fprintf(
      stderr,
      "host_node: stopped; %u frames read, %u written, at most %zu of %zu staged at once, %u "
      "descriptor failures, %llu segments judged, %u frames WireCheck refused\n",
      health.framesRead,
      health.framesWritten,
      watch.mostStaged(),
      Config::Traits::txStagingFrames,
      health.descriptorFailures,
      watch.judged(),
      watch.findings());
    // One frame in, one outcome: over the whole run the outcome counters add up to the frames received (in 32
    // bits, as the counters count).
    auto const& stats = eth.host.stats;
    if(static_cast<std::uint32_t>(stats.outcomeSum()) != stats.framesReceived) {
        std::fprintf(stderr,
                     "host_node: accounting: %u frames received, %u outcomes counted\n",
                     static_cast<unsigned>(stats.framesReceived),
                     static_cast<unsigned>(static_cast<std::uint32_t>(stats.outcomeSum())));
        return 5;
    }
    if(watch.blind()) {
        std::fputs("host_node: WireCheck: FlowCheck was shown no peer's SYN: it judged nothing\n",
                   stderr);
        return 4;
    }
    return watch.findings() == 0 ? 0 : 4;
}

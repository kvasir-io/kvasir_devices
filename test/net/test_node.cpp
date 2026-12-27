// Node<Eth> - the boot sequence and the tick.
//
// There is no protocol here. What is here is the contract every application
// used to write out by hand in main(): the host services run only while the
// link is ready, the tick reads the clock once and reports a link loss exactly
// once, the factories hand out ports that actually listen / bind, and the pool
// is sized from the stack rather than by a number typed twice.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct NodeSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 3, .rxBytes = 1024, .txBytes = 1024};
    static constexpr PacketSizing  packets{.count = 12, .largeSlots = 1};
    static constexpr UdpSizing     udp{.sockets = 8, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.dnsQueries = 2, .txStagingFrames = 4};
};

using NodeTraits = ResolvedTraits<NodeSizing>;

struct NodeConfig {
    using Traits = NodeTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "board";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

using NodeStack = NetStack<FuzzClock, NodeConfig>;

// Everything Node asks an Eth for: the driver's public surface, with the
// wire replaced by a counter and "ready" by a flag the test flips.
struct HostEth {
    using Clock     = FuzzClock;
    using Stack     = NodeStack;
    using Traits    = NodeTraits;
    using TcpStream = Kvasir::Net::TcpStream<Stack>;
    using UdpSocket = Kvasir::Net::UdpSocket<Stack>;

    static constexpr std::size_t tcpPoolSize = Stack::tcpPoolSize;

    Stack stack;
    bool  ready_{false};
    int   polls{0};
    // Run the stack's housekeeping from poll() as a driver does while it is ready (testTheTickIsLive).
    bool serviceStack{false};

    explicit HostEth(SecretKey key) : stack{key} {
        stack.host.packetSink    = PacketSink<Traits>::template bind<&HostEth::sink>(*this);
        stack.host.mac           = NodeConfig::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        stack.host.ip            = Ipv4Address{"0.0.0.0"};
        stack.host.subnet        = SubnetMask{Ipv4Address{"255.255.255.0"}};
    }

    bool sink(Packet<Traits>&&) { return true; }

    void poll() {
        ++polls;
        if(serviceStack && ready_) { stack.serviceSlow(FuzzClock::now()); }
    }

    [[nodiscard]] bool ready() const { return ready_; }

    bool tcpListen(std::uint16_t port,
                   PortClass     which) {
        return stack.tcpListen(port, which);
    }

    UdpSocket openUdp(std::uint16_t port,
                      PortClass     which) {
        return stack.openUdp(port, which);
    }

    void linkUp() {
        ready_        = true;
        stack.host.ip = NodeConfig::ipConfig.ownIp;
    }

    void linkDown() {
        ready_ = false;
        stack.onLinkLost(FuzzClock::now());
    }
};

using TestNode = Node<HostEth>;

void testThePoolIsSizedFromTheStack() {
    std::printf("pool size follows the traits\n");
    static_assert(TestNode::Pool::capacity == NodeTraits::tcpConnections);
    check(true, "Node<Eth> defaults its pool to Eth::TcpPoolSize");
}

void testHostServicesRunOnlyOnceTheLinkIsReady() {
    std::printf("host services gate on ready()\n");
    FuzzClock::reset();
    TestNode node{{.hostname = NodeConfig::hostname}, NetFuzz::testKey(7)};

    auto tick = node.poll();
    check(node.eth().polls == 1, "poll() pumps the driver");
    check(!tick.ready, "tick reports the link is not ready");
    check(!tick.linkChanged, "the first tick does not report a link change");
    check(!node.host().started(), "host services have not started without a link");

    // An address alone is not enough: HostServices would start on that, so
    // this is the check that Node's own gate exists.
    node.eth().stack.host.ip = NodeConfig::ipConfig.ownIp;
    tick                     = node.poll();
    check(!tick.ready && !node.host().started(), "addressed but not ready: still gated");

    node.eth().linkUp();
    tick = node.poll();
    check(tick.ready, "tick reports ready once the driver does");
    check(node.host().started(), "host services started on the first ready tick");
    check(tick.now == FuzzClock::now(), "tick carries the clock");
}

void testALinkLossIsReportedExactlyOnce() {
    std::printf("link loss in the tick\n");
    FuzzClock::reset();
    TestNode node{{.hostname = NodeConfig::hostname}, NetFuzz::testKey(7)};
    node.eth().linkUp();
    (void)node.poll();

    node.eth().linkDown();
    auto tick = node.poll();
    check(tick.linkChanged, "the tick after a loss says so");
    check(!tick.ready, "and is not ready");
    tick = node.poll();
    check(!tick.linkChanged, "the next tick does not repeat it");

    node.eth().linkUp();
    tick = node.poll();
    check(!tick.linkChanged, "a link coming back is not a change (the loss was)");
    check(tick.ready, "it is ready again");
}

void testTheFactoriesHandOutLivePorts() {
    std::printf("tcp()/udp() factories\n");
    FuzzClock::reset();
    TestNode node{{.hostname = NodeConfig::hostname}, NetFuzz::testKey(7)};

    auto const tcp = node.tcp(8080);
    check(static_cast<bool>(tcp), "tcp() returns a port of this node");
    check(tcp.number() == 8080, "on the requested number");
    auto const listening = [&](std::uint16_t port) {
        for(auto const& l : node.eth().stack.tcp.listeners) {
            if(l.active && l.port == port) { return true; }
        }
        return false;
    };
    check(listening(8080), "and it is already listening");

    auto udp = node.udp(9000);
    check(udp.number() == 9000, "udp() returns a binding on the requested number");
    check(udp.open(), "which binds on first use");
    check(node.eth().stack.udp.isBound(9000), "and the stack sees the socket");
}

// An ARP packet from the gateway (192.0.2.1) about our address (RFC 826).
std::vector<std::byte> arpFromGateway(std::uint16_t     operation,
                                      MacAddress const& dst) {
    MacAddress const       gatewayMac{"02:00:00:00:00:fe"};
    std::vector<std::byte> f(14 + 28, std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f}, dst, gatewayMac, EtherType::arp);
    auto const a = std::span{f}.subspan(14);
    storeBigEndian<std::uint16_t>(a, 0, 1);
    storeBigEndian<std::uint16_t>(a, 2, 0x0800);
    a[4] = std::byte{6};
    a[5] = std::byte{4};
    storeBigEndian<std::uint16_t>(a, 6, operation);
    std::ranges::copy(gatewayMac.octets, a.subspan(8).begin());
    std::ranges::copy(Ipv4Address{"192.0.2.1"}.octets, a.subspan(14).begin());
    std::ranges::copy(NodeConfig::ipConfig.ownIp.octets, a.subspan(24).begin());
    return f;
}

void testTheTickIsLiveUnlessTheLinkIsSilenced() {
    // Tick::live is the stack's liveness for a Health check: every pass, except while a silent-link verdict stands
    // (LinkSilence.hpp) - frames out, nothing in, the neighbour asked and silent - until a frame arrives.
    std::printf("tick.live\n");
    FuzzClock::reset();
    TestNode node{{.hostname = NodeConfig::hostname}, NetFuzz::testKey(7)};
    auto&    eth = node.eth();
    eth.linkUp();
    eth.serviceStack = true;
    check(node.poll().live, "a pass of a working stack is live");
    auto request = arpFromGateway(1, MacAddress{"ff:ff:ff:ff:ff:ff"});
    eth.stack.onFrame(std::span<std::byte>{request}, FuzzClock::now());
    auto                            port = eth.stack.openUdp(9);
    std::array<std::byte, 16> const payload{};
    bool                            liveUntilTheVerdict = true;
    bool                            verdict             = false;
    for(int pass = 0; pass < 400 && !verdict; ++pass) {
        if(pass % 10 == 0) {
            (void)port.sendTo(UdpEndpoint{IpAddr{Ipv4Address{"192.0.2.1"}}, 9},
                              std::span<std::byte const>{payload});
        }
        FuzzClock::advance(std::chrono::milliseconds{100});
        auto const tick = node.poll();
        verdict         = eth.stack.silentLinkRestart();
        if(!verdict) { liveUntilTheVerdict = liveUntilTheVerdict && tick.live; }
    }
    check(verdict, "frames out and nothing in for 30 s, three probes unanswered: a verdict");
    check(liveUntilTheVerdict, "every pass before it was live");
    bool noneLive = true;
    for(int pass = 0; pass < 100; ++pass) {
        FuzzClock::advance(std::chrono::milliseconds{100});
        noneLive = noneLive && !node.poll().live;
    }
    check(noneLive, "after it, no pass is live (ten seconds of passes)");
    auto reply = arpFromGateway(2, NodeConfig::mac);
    eth.stack.onFrame(std::span<std::byte>{reply}, FuzzClock::now());
    (void)node.poll();
    check(node.poll().live, "a frame in: live again");

    eth.linkDown();
    check(node.poll().live,
          "a link that is down is no stalled stack: live (the driver is retrying)");
}

// No node, driver or stack without a key (RFC 6528 section 3: F() "MUST NOT be
// computable from the outside", which an unkeyed stack's is): the key is a
// constructor argument all the way down, so an unseeded state cannot be
// built. Before, each of these was default-constructible with a zero key.
static_assert(!std::is_default_constructible_v<TestNode>);
static_assert(!std::is_default_constructible_v<NodeStack>);
static_assert(!std::is_default_constructible_v<HostContext<NodeTraits>>);

void testTheKeyReachesTheStack() {
    std::printf("key\n");
    FuzzClock::reset();
    TestNode node{{.hostname = NodeConfig::hostname}, NetFuzz::testKey(99)};
    check(node.eth().stack.host.secret == NetFuzz::testKey(99),
          "the key given to the node is the stack's");
}

}   // namespace

int main() {
    // Provoked on purpose: tick.live is checked across a silent-link verdict.
    UcLogShim::allow("net: frames out and nothing in");
    testThePoolIsSizedFromTheStack();
    testHostServicesRunOnlyOnceTheLinkIsReady();
    testALinkLossIsReportedExactlyOnce();
    testTheFactoriesHandOutLivePorts();
    testTheKeyReachesTheStack();
    testTheTickIsLiveUnlessTheLinkIsSilenced();
    std::printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

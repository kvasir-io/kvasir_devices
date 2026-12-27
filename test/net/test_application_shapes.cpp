// Trait sets of an application's shape, whole: the values a firmware sets together, compiled and used together.
//
// A trait value reaches code only in a build that has it - an array sized by it, a branch folded by it, an assert over
// the combination. tools/net_trait_census.py lists the values an application ships that no test's trait set has; what
// it found is here: an admin session budget above the default, the DHCP servers' switch, ten and thirteen service
// sockets, a RAM ceiling, a link ring stated by the chip's own register description, a TC6 chunk budget. Four sets, one
// for each kind of link: a radio, a 10BASE-T1S segment, and Ethernet through a chip whose receive ring holds eight or
// ten full frames. Each is checked for what its numbers promise at the limit they name - the last socket binds and
// receives, the last session is taken and the next is not, the last listener listens, the ring is divided among those
// who receive - because a table one short does not fail to compile, it leaves out whatever asks last.
//
// The TC6 driver's own trait is checked on the driver (Tc6Harness.hpp).

#include "HostEnvironment.hpp"
#include "Tc6Harness.hpp"
#include "TcpTestHelpers.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/DhcpServer.hpp"
#include "kvasir/Net/Dhcpv6Server.hpp"
#include "kvasir/Net/LineCommandServer.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <iterator>
#include <memory>
#include <numeric>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;

namespace ApplicationShapes {

// A chip that is configured already: what comes after is the subject. Not in the unnamed namespace: some of its members
// only the driver's log lines read, which this test compiles without.
struct ConfiguredChip {
    enum class Failure : std::uint8_t { none };

    struct BringUp {
        explicit BringUp(int /* options */) {}

        [[nodiscard]] static std::optional<Kvasir::Tc6::Lan8650::ControlOperation> next() {
            return std::nullopt;
        }

        static void complete(std::uint32_t) {}

        [[nodiscard]] static constexpr bool failed() { return false; }

        [[nodiscard]] static constexpr std::uint8_t revision() { return 0; }

        [[nodiscard]] static constexpr std::size_t operationsIssued() { return 0; }

        [[nodiscard]] static constexpr Failure failure() { return Failure::none; }
    };

    [[nodiscard]] static constexpr std::string_view describe(Failure) { return "none"; }

    static constexpr std::uint8_t blockPayloadSizeShift = 6;
    static constexpr std::size_t  receiveBufferBytes    = Kvasir::Tc6::Lan8650::receiveBufferBytes;
    static constexpr bool         usesProtectedControl  = false;

    static constexpr int options() { return 0; }

    [[nodiscard]] static constexpr std::optional<Kvasir::Tc6::RegisterAddress>
    linkStatusRegister(int /* options */) {
        return std::nullopt;
    }

    [[nodiscard]] static constexpr bool linkIsUp(std::uint32_t) { return true; }
};

}   // namespace ApplicationShapes

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

template<typename Got,
         typename Want>
void checkEqual(Got                got,
                Want               want,
                std::string const& what) {
    check(std::cmp_equal(got, want),
          what + " (" + std::to_string(got) + ", expected " + std::to_string(want) + ")");
}

// ---- the four sets -------------------------------------------------------------------------------------------------

struct RadioShape : BaseNetTraits {
    static constexpr std::string_view           name      = "radio";
    static constexpr std::size_t                ramBudget = 228 * 1024;
    static constexpr TcpFeatures                features{.lossProbe = true};
    static constexpr TcpSizing                  tcp{.connections                = 16,
                                                    .listeners                  = 6,
                                                    .backlog                    = 16,
                                                    .rxBytes                    = 32768,
                                                    .txBytes                    = 32768,
                                                    .rxKeepPacketBytes          = 512,
                                                    .rxChunks                   = 5,
                                                    .oooBlocks                  = 16,
                                                    .arenaBlocks                = 64,
                                                    .arenaBlockBytes            = 2048,
                                                    .arenaReservedBlocksPerConn = 1,
                                                    .arenaReservingConnections  = 8,
                                                    .arenaFloorBlocks           = 4};
    static constexpr PacketSizing               packets{.count = 36, .largeSlots = 2};
    static constexpr UdpSizing                  udp{.sockets          = 5,
                                                    .rxDatagrams      = 16,
                                                    .serviceSockets   = 13,
                                                    .serviceDatagrams = 2};
    static constexpr ServiceSizing              services{.mdnsQueries = 2, .txStagingFrames = 16};
    static constexpr bool                       faultInjection = true;
    static constexpr bool                       adminServer    = true;
    static constexpr Rate<std::chrono::seconds> adminSessionRate{.count = 50};
};

struct SegmentShape : BaseNetTraits {
    static constexpr std::string_view name           = "10BASE-T1S segment";
    static constexpr std::size_t      ramBudget      = 128 * 1024;
    static constexpr std::size_t      segmentPayload = 1448;   // MSS 1460 less the timestamp option
    static constexpr TcpFeatures      features{.lossProbe = true};
    static constexpr TcpSizing        tcp{
      .connections                = 20,
      .listeners                  = 5,
      .backlog                    = 20,
      .rxBytes                    = 16384,
      .txBytes                    = 16384,
      .rxKeepPacketBytes          = 512,
      .rxChunks                   = 5,
      .oooBlocks                  = 16,
      .arenaBlocks                = 32,
      .arenaBlockBytes            = 1024,
      .arenaReservedBlocksPerConn = 1,
      .arenaReservingConnections  = 8,
      .arenaFloorBlocks           = 4,
      .linkRxBytes = Kvasir::Tc6::Lan8650::receiveBufferFrames(1514, 64) * segmentPayload,
      .linkRxFills = Kvasir::Tc6::Lan8650::receiveBufferFills};
    static constexpr PacketSizing               packets{.count = 32, .largeSlots = 2};
    static constexpr UdpSizing                  udp{.sockets          = 4,
                                                    .rxDatagrams      = 16,
                                                    .serviceSockets   = 10,
                                                    .serviceDatagrams = 2};
    static constexpr ServiceSizing              services{.mdnsQueries = 2, .txStagingFrames = 12};
    static constexpr bool                       faultInjection    = true;
    static constexpr bool                       dhcpServerControl = true;
    static constexpr bool                       adminServer       = true;
    static constexpr Rate<std::chrono::seconds> adminSessionRate{.count = 50};
};

// Ethernet through a chip whose receive ring holds `Frames` full frames.
template<std::size_t Frames>
struct EthernetShape : BaseNetTraits {
    static constexpr std::string_view name
      = Frames == 8 ? "Ethernet, a ring of eight frames" : "Ethernet, a ring of ten frames";
    static constexpr std::size_t                ramBudget      = 160 * 1024;
    static constexpr std::size_t                segmentPayload = 1448;
    static constexpr TcpFeatures                features{.lossProbe = true};
    static constexpr TcpSizing                  tcp{.connections       = 20,
                                                    .listeners         = 5,
                                                    .backlog           = 20,
                                                    .rxBytes           = Frames * segmentPayload,
                                                    .txBytes           = 16384,
                                                    .rxKeepPacketBytes = 512,
                                                    .rxChunks          = 5,
                                                    .oooBlocks         = 16,
                                                    .arenaBlocks       = 32,
                                                    .arenaBlockBytes   = 2048,
                                                    .arenaReservedBlocksPerConn = 1,
                                                    .arenaReservingConnections  = 8,
                                                    .arenaFloorBlocks           = 4,
                                                    .linkRxBytes = Frames * segmentPayload};
    static constexpr PacketSizing               packets{.count = 32, .largeSlots = 2};
    static constexpr UdpSizing                  udp{.sockets          = 6,
                                                    .rxDatagrams      = 16,
                                                    .serviceSockets   = 12,
                                                    .serviceDatagrams = 2};
    static constexpr ServiceSizing              services{.mdnsQueries = 2, .txStagingFrames = 24};
    static constexpr bool                       faultInjection    = true;
    static constexpr bool                       dhcpServerControl = true;
    static constexpr bool                       adminServer       = true;
    static constexpr Rate<std::chrono::seconds> adminSessionRate{.count = 50};
};

// ---- a stack of one of them ----------------------------------------------------------------------------------------

template<typename Shape>
struct ShapeConfig {
    using Traits = Shape;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "shape";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

template<typename Shape>
struct Device {
    using Stack     = NetStack<FuzzClock, ShapeConfig<Shape>>;
    using Traits    = typename Stack::Traits;
    using Clock     = FuzzClock;
    using TcpStream = Kvasir::Net::TcpStream<Stack>;

    // The stack takes the trait set as it stands: resolved, valid, and under the ceiling the set gives itself
    // (NetTraits.hpp, withinRamBudget - judged where the stack is instantiated).
    static_assert(footprint<Traits>().total <= Shape::ramBudget);

    Stack                               stack{NetFuzz::testKey()};
    std::vector<std::vector<std::byte>> frames{};

    Device() {
        FuzzClock::reset();
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Device::sink>(*this);
        stack.host.ip            = ourIp;
        stack.host.gateway       = ShapeConfig<Shape>::ipConfig.gateway;
        stack.host.subnet        = ShapeConfig<Shape>::ipConfig.subnetMask;
        stack.host.mac           = ShapeConfig<Shape>::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        meet(stack);
    }

    Device(Device const&)            = delete;
    Device& operator=(Device const&) = delete;
    ~Device()                        = default;

    bool sink(Packet<Traits>&& frame) {
        auto const sent = frame.data();
        NetFuzz::requireWellFormed(sent, stack.host.mac);
        frames.emplace_back(sent.begin(), sent.end());
        return true;
    }

    // What the services of the library ask of a device (Node.hpp has the same from the driver).
    bool tcpListen(std::uint16_t port,
                   PortClass     which) {
        return stack.tcpListen(port, which);
    }

    TcpStream accept(std::uint16_t port) { return stack.accept(port); }

    // The last segment sent to the peer's `port`.
    [[nodiscard]] std::optional<WireSegment> lastTo(std::uint16_t port) const {
        for(auto const& frame : std::views::reverse(frames)) {
            auto const segment = lastTcpSegment(frame);
            if(segment && segment->dport == port) { return segment; }
        }
        return std::nullopt;
    }
};

// A UDP datagram of one octet from the peer to our `port`, as an Ethernet frame (RFC 768, RFC 791).
std::vector<std::byte> datagramTo(std::uint16_t              port,
                                  std::span<std::byte const> payload,
                                  MacAddress const&          ours,
                                  std::uint16_t              from   = 40000,
                                  Ipv4Address                source = peerIp,
                                  Ipv4Address                target = ourIp) {
    std::vector<std::byte> udp(8 + payload.size());
    storeBigEndian<std::uint16_t>(udp, 0, from);
    storeBigEndian<std::uint16_t>(udp, 2, port);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(payload, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(source, target, 17, udp));

    std::vector<std::byte> frame(14 + 20);
    std::ranges::copy(ours.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
    frame[14 + 8] = std::byte{64};
    frame[14 + 9] = std::byte{17};
    std::ranges::copy(source.octets, frame.begin() + 14 + 12);
    std::ranges::copy(target.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    frame.insert(frame.end(), udp.begin(), udp.end());
    return frame;
}

// ---- its tables, to the last entry ---------------------------------------------------------------------------------

template<typename Shape>
void testEverySocketReceives() {
    Device<Shape>                                         device;
    std::vector<UdpSocket<typename Device<Shape>::Stack>> held;
    constexpr std::uint16_t                               first = 5000;
    held.reserve(std::size_t{Shape::udp.serviceSockets} + Shape::udp.sockets);
    for(std::size_t i = 0; i < Shape::udp.serviceSockets; ++i) {
        held.push_back(device.stack.openUdp(static_cast<std::uint16_t>(first + held.size()),
                                            PortClass::service));
    }
    for(std::size_t i = 0; i < Shape::udp.sockets; ++i) {
        held.push_back(
          device.stack.openUdp(static_cast<std::uint16_t>(first + held.size()), PortClass::bulk));
    }
    checkEqual(std::ranges::count_if(held, [](auto const& socket) { return bool{socket}; }),
               Shape::udp.serviceSockets + Shape::udp.sockets,
               "UDP: every service and every bulk socket is open at once");
    check(
      !device.stack.openUdp(static_cast<std::uint16_t>(first + held.size()), PortClass::service),
      "and one more is refused");

    std::size_t reached = 0;
    for(std::size_t i = 0; i < held.size(); ++i) {
        std::array const payload{static_cast<std::byte>(i)};
        auto             frame
          = datagramTo(static_cast<std::uint16_t>(first + i), payload, device.stack.host.mac);
        NetFuzz::receiveAccounted(device.stack, std::span{frame}, FuzzClock::now());
        auto const got = held[i].receive();
        if(got && got->data.size() == 1 && got->data[0] == payload[0]) { ++reached; }
    }
    checkEqual(reached, held.size(), "and each receives what is sent to its port");
}

template<typename Shape>
void testEveryListenerListens() {
    Device<Shape> device;
    std::size_t   listening = 0;
    for(std::size_t i = 0; i < Shape::tcp.listeners; ++i) {
        auto const port = static_cast<std::uint16_t>(8080 + i);
        if(device.stack.tcpListen(port, PortClass::bulk)
           && establish(device.stack, port, static_cast<std::uint16_t>(40000 + i)) != nullptr)
        {
            ++listening;
        }
    }
    checkEqual(listening,
               Shape::tcp.listeners,
               "TCP: every listener of the table takes a connection");
    check(!device.stack.tcpListen(8080 + Shape::tcp.listeners, PortClass::bulk),
          "and one port more is refused");
}

struct Ping {
    int answered{0};

    template<typename Writer>
    bool command(CommandLine const& line,
                 Writer&            out) {
        if(!line.is("ping")) { return false; }
        ++answered;
        out.putLine("pong");
        return true;
    }
};

constexpr std::array<IpPrefix, 1> allowed{IpPrefix::fromText("192.0.2.0/24").value()};

// The sessions a second (adminSessionRate): the budget is taken within one instant, the one over it is reset unread,
// and a second later the port answers again.
template<typename Shape>
void testTheAdminSessionBudget() {
    constexpr std::uint16_t port = 8083;
    using Pool                   = TcpConnectionPool<Device<Shape>, 2>;
    Device<Shape>                                   device;
    Pool                                            pool{};
    LineCommandServer<typename Pool::Port, 256, 32> admin{
      pool.open(device, port, PortClass::service),
      LineCommandConfig{.allowed = allowed}};
    Ping          ping;
    std::uint16_t sport = 40000;

    auto const session = [&] {
        ++sport;
        auto* const c = establish(device.stack, port, sport);
        admin.service(NetFuzz::tick(), ping);
        return c;
    };
    auto const resetByPeer = [&] {
        auto reset = segment(sport, port, 1001, 0, tcp_flag::rst, 0);
        deliver(device.stack, reset);
        admin.service(NetFuzz::tick(), ping);
        device.stack.tcp.service(FuzzClock::now());
    };

    unsigned taken = 0;
    for(unsigned i = 0; i < Shape::adminSessionRate.count; ++i) {
        if(session() != nullptr && admin.busy()) { ++taken; }
        resetByPeer();
    }
    checkEqual(taken,
               Shape::adminSessionRate.count,
               "admin: the budget's sessions are taken at once");
    checkEqual(device.stack.host.stats.adminSessionsRateLimited, 0, "none of them over it");
    (void)session();
    check(!admin.busy() && device.stack.host.stats.adminSessionsRateLimited == 1,
          "the one over the budget is reset unread and counted");

    FuzzClock::advance(1s);
    if(auto const* c = session(); c != nullptr) {
        std::string_view const text{"ping\n"};
        auto                   ask = segment(sport,
                                             port,
                                             1001,
                                             c->sndNxt.value(),
                                             tcp_flag::ack | tcp_flag::psh,
                                             65535,
                                             std::as_bytes(std::span{text}));
        deliver(device.stack, ask);
        for(int i = 0; i < 3; ++i) { admin.service(NetFuzz::tick(), ping); }
    }
    checkEqual(ping.answered, 1, "and a second later a command is answered");
}

// The DHCP servers an application starts on request (dhcpServerControl), beside everything else that holds a service
// socket: started with every socket taken a server is deaf, and it listens once one is given back - then the client's
// DISCOVER is answered with an OFFER.
template<typename Shape>
void testTheDhcpServersBesideTheOtherServices() {
    using Stack = typename Device<Shape>::Stack;
    if constexpr(Device<Shape>::Traits::dhcpServerControl) {
        UcLogShim::allow("dhcpd: no service socket");
        UcLogShim::allow("dhcpd6: no service socket");
        Device<Shape>                 device;
        std::vector<UdpSocket<Stack>> others;
        for(std::uint16_t port = 6000;; ++port) {
            auto socket = device.stack.openUdp(port, PortClass::service);
            if(!socket) { break; }
            others.push_back(std::move(socket));
        }
        DhcpServer<Stack>   four{device.stack};
        Dhcpv6Server<Stack> six{device.stack};
        four.start({.poolBase = Ipv4Address{"192.0.2.100"}, .poolSize = 8, .leaseTime = 1h});
        six.start({.poolBase = Ipv6Address{"2001:db8::100"}, .poolSize = 8});
        four.service(NetFuzz::tick());
        six.service(NetFuzz::tick());
        check(!four.listening() && !six.listening(),
              "DHCP servers: with every socket held by other services neither listens");
        others.pop_back();
        others.pop_back();
        four.service(NetFuzz::tick());
        six.service(NetFuzz::tick());
        check(four.listening() && six.listening(), "and both do once two are given back");

        // RFC 2131 section 2, figure 1: op, htype, hlen; xid; chaddr at 28; the options behind the cookie at 236.
        std::vector<std::byte> discover(240);
        discover[0] = std::byte{1};
        discover[1] = std::byte{1};
        discover[2] = std::byte{6};
        discover[4] = std::byte{0xde};
        std::ranges::copy(peerMac.octets, discover.begin() + 28);
        std::ranges::copy(std::array{std::byte{99}, std::byte{130}, std::byte{83}, std::byte{99}},
                          discover.begin() + 236);
        // Option 53, DHCP message type: DISCOVER is 1 (RFC 2132 section 9.6); 255 ends the options.
        for(unsigned const octet : {53U, 1U, 1U, 255U}) {
            discover.push_back(static_cast<std::byte>(octet));
        }
        auto frame = datagramTo(67,
                                discover,
                                MacAddress{"ff:ff:ff:ff:ff:ff"},
                                68,
                                Ipv4Address{"0.0.0.0"},
                                Ipv4Address{"255.255.255.255"});
        device.frames.clear();
        NetFuzz::receiveAccounted(device.stack, std::span{frame}, FuzzClock::now());
        four.service(NetFuzz::tick());
        // The reply: 'yiaddr' at 16 of the message, behind 14 + 20 + 8 octets of headers.
        constexpr std::size_t yiaddr  = 14 + 20 + 8 + 16;
        auto const            offered = Ipv4Address{"192.0.2.100"};
        check(
          device.frames.size() == 1 && device.frames[0].size() > yiaddr + 4
            && std::ranges::equal(std::span{device.frames[0]}.subspan(yiaddr, 4), offered.octets),
          "a client's DISCOVER is offered the pool's first address");
    } else {
        static_assert(!Shape::dhcpServerControl);
        check(true, "DHCP servers: none on request in this set");
    }
}

// ---- the link's ring -----------------------------------------------------------------------------------------------

// The peer's side of an upload: whole segments as far as its window reaches (RFC 9293 section 3.8.6.2.1), of 1448
// octets beside the timestamps of a Linux host (RFC 7323 section 3.2) or of 1460 from one that agreed on none.
struct Uploader {
    static constexpr std::uint16_t listening = 8080;
    static constexpr std::uint16_t full      = 1460;

    std::uint16_t port{};
    bool          stamped{};
    std::uint32_t next{1001};   // the first octet not sent yet
    std::uint32_t acknowledging{};
    std::uint32_t clock{0};
    std::uint32_t echo{0};

    [[nodiscard]] std::uint32_t size() const { return stamped ? full - 12U : full; }

    [[nodiscard]] std::vector<std::byte> stamp() {
        if(!stamped) { return {}; }
        std::vector<std::byte> options(12,
                                       std::byte{1});   // two NOPs, then kind, length, TSval, TSecr
        options[2] = std::byte{8};
        options[3] = std::byte{10};
        storeBigEndian<std::uint32_t>(options, 4, ++clock);
        storeBigEndian<std::uint32_t>(options, 8, echo);
        return options;
    }

    // The handshake, a millisecond each way; false: no connection.
    template<typename Board>
    [[nodiscard]] bool open(Board& device) {
        std::vector<std::byte> offer{std::byte{2},
                                     std::byte{4},
                                     std::byte{full >> 8},
                                     std::byte{full & 0xff}};
        std::ranges::copy(stamp(), std::back_inserter(offer));
        auto syn = segmentWithOptions(port, listening, next - 1, 0, tcp_flag::syn, 65535, offer);
        deliver(device.stack, syn);
        auto const answer = device.lastTo(port);
        if(!answer) { return false; }
        FuzzClock::advance(1ms);
        acknowledging = answer->seq + 1U;
        echo          = answer->tsVal;
        send(device, next, {});
        return findConn(device.stack, port, listening) != nullptr;
    }

    // What the last segment to it acknowledges, and how many whole segments its window has room for behind `next`.
    template<typename Board>
    [[nodiscard]] std::uint32_t acknowledged(Board const& device) const {
        return device.lastTo(port).value_or(WireSegment{}).ack;
    }

    template<typename Board>
    [[nodiscard]] std::size_t fits(Board const& device) const {
        auto const last = device.lastTo(port).value_or(WireSegment{});
        auto const room = static_cast<std::int32_t>(last.ack + last.window - next);
        return room > 0 ? static_cast<std::size_t>(room) / size() : 0U;
    }

    // Its octets from `at` on arrive, and the application reads them.
    template<typename Board>
    void send(Board&                     device,
              std::uint32_t              at,
              std::span<std::byte const> octets) {
        if(auto const last = device.lastTo(port)) { echo = last->tsVal; }
        auto arriving = segmentWithOptions(port,
                                           listening,
                                           at,
                                           acknowledging,
                                           tcp_flag::ack,
                                           65535,
                                           stamp(),
                                           octets);
        deliver(device.stack, arriving);
        if(auto* const c = findConn(device.stack, port, listening)) {
            std::array<std::byte, 4 * full> buffer{};
            (void)c->receive(buffer);
        }
    }

    // A whole segment more.
    template<typename Board>
    void sendNext(Board& device) {
        send(device, next, std::vector<std::byte>(size()));
        next += size();
    }
};

// Uploads of the given kinds, open; none when one of them did not get its connection.
template<typename Shape>
[[nodiscard]] std::vector<Uploader> uploadsTo(Device<Shape>&           device,
                                              std::vector<bool> const& stamped) {
    std::vector<Uploader> uploads;
    uploads.reserve(stamped.size());
    if(!device.stack.tcpListen(Uploader::listening, PortClass::bulk)) { return {}; }
    for(bool const one : stamped) {
        uploads.push_back(
          {.port = static_cast<std::uint16_t>(41000 + uploads.size()), .stamped = one});
        if(!uploads.back().open(device)) { return {}; }
    }
    return uploads;
}

// Peers with timestamps, without, and by turns.
[[nodiscard]] std::vector<std::pair<std::vector<bool>,
                                    std::string>>
kindsOf(std::size_t uploads) {
    std::vector<bool> mixed(uploads);
    for(std::size_t i = 0; i < uploads; i += 2) { mixed[i] = true; }
    return {
      {std::vector<bool>(uploads, true), "with timestamps"},
      {std::vector<bool>(uploads, false), "without timestamps"},
      {mixed, "with and without timestamps"}
    };
}

// The link's ring divided among those who receive (linkRxBytes): what they are offered together fills no more frames
// than the ring holds - each counted whole, as the ring stores them -, once what was offered before the others came is
// used up (an offer is not drawn back, RFC 9293 SHLD-14). And a handshake is offered two segments however many there
// are - offered one, a Linux peer sends halves for the connection's life (Tcp.hpp, handshakeOffer).
//
// Each sends a segment, then all of them pause.
template<typename Shape>
void testTheRingIsShared() {
    if constexpr(Shape::tcp.linkRxBytes != 0) {
        constexpr std::size_t frames = Shape::tcp.linkRxBytes / Shape::segmentPayload;
        constexpr std::size_t count  = std::max<std::size_t>(2, frames / 2);
        for(auto const& [stamped, kind] : kindsOf(count)) {
            for(int const pause : {0, 2, 50}) {
                Device<Shape> device;
                auto          uploads = uploadsTo(device, stamped);
                if(uploads.empty()) {
                    check(false, "precondition: an upload's connection");
                    return;
                }
                for(std::uint32_t round = 0; round < 10; ++round) {
                    for(Uploader& upload : uploads) { upload.sendNext(device); }
                    for(int pass = 0; pass < pause; ++pass) {
                        FuzzClock::advance(1ms);
                        device.stack.tcp.service(FuzzClock::now());
                    }
                }
                std::size_t offered = 0;
                bool        whole   = true;
                for(Uploader const& upload : uploads) {
                    std::size_t const window
                      = device.lastTo(upload.port).value_or(WireSegment{}).window;
                    whole = whole && window >= upload.size();
                    offered += (window + upload.size() - 1) / upload.size();
                }
                std::string const who = "the ring: " + std::to_string(count) + " uploads " + kind
                                      + ", a segment every " + std::to_string(pause) + " ms: ";
                check(whole, who + "each is offered a segment at least");
                check(offered <= frames,
                      who + "all of them together no more than its " + std::to_string(frames)
                        + " frames (" + std::to_string(offered) + ")");

                // And as many handshakes as it has frames, all at once.
                std::size_t least = 0xffff;
                for(std::size_t i = 0; i < frames; ++i) {
                    auto const peer = static_cast<std::uint16_t>(42000 + i);
                    auto syn = segment(peer, Uploader::listening, 1000, 0, tcp_flag::syn, 65535);
                    deliver(device.stack, syn);
                    if(auto const answer = device.lastTo(peer)) {
                        least = std::min<std::size_t>(least, answer->window);
                    } else {
                        least = 0;
                    }
                }
                checkEqual(least,
                           2 * std::size_t{Uploader::full},
                           "and " + std::to_string(frames)
                             + " handshakes beside them two segments each");
            }
        }
    } else {
        check(true, "the ring: this link keeps none");
    }
}

// Uploads that send on, each as much as its window lets it, have no more frames under way together than the ring holds,
// once what was offered before the others came is used up.
template<typename Shape>
void testTheRingHoldsWhatIsUnderWay() {
    if constexpr(Shape::tcp.linkRxBytes != 0) {
        constexpr std::size_t frames = Shape::tcp.linkRxBytes / Shape::segmentPayload;
        constexpr std::size_t count  = std::max<std::size_t>(2, frames / 2);
        for(auto const& [stamped, kind] : kindsOf(count)) {
            Device<Shape> device;
            auto          uploads = uploadsTo(device, stamped);
            if(uploads.empty()) {
                check(false, "precondition: an upload's connection");
                return;
            }
            std::size_t              together = 0;
            std::vector<std::size_t> sent(count);
            constexpr int            opening = 100;
            for(int step = 0; step < opening + 400; ++step) {
                std::vector<std::size_t> due;
                due.reserve(count);
                for(Uploader const& upload : uploads) { due.push_back(upload.fits(device)); }
                if(step >= opening) {
                    together
                      = std::max(together, std::accumulate(due.begin(), due.end(), std::size_t{0}));
                }
                FuzzClock::advance(1ms);
                for(std::size_t i = 0; i < count; ++i) {
                    for(std::size_t k = 0; k < due[i]; ++k) { uploads[i].sendNext(device); }
                    if(step >= opening) { sent[i] += due[i]; }
                }
                device.stack.tcp.service(FuzzClock::now());
            }
            std::string const who
              = "the ring: " + std::to_string(count) + " uploads " + kind + " that send on: ";
            check(std::ranges::min(sent) >= 200,
                  who + "each moves (" + std::to_string(std::ranges::min(sent))
                    + " segments in 400 ms)");
            check(together <= frames,
                  who + "no more under way together than its " + std::to_string(frames)
                    + " frames (" + std::to_string(together) + ")");
        }
    } else {
        check(true, "the ring: this link keeps none");
    }
}

// What two uploads on a ring of two frames that go on in the same millisecond, after a pause, lose and wait.
struct Restart {
    std::size_t               lost{};
    unsigned                  timeouts{};   // of the one that had more of them
    std::chrono::milliseconds longest{};    // without an octet acknowledged, the longer of the two
};

// Both send onto one line, which brings one full frame in a step, in the order they were sent (the first one's first
// where both send at once). The device looks into its ring every `every` steps, and what finds its two places taken is
// lost: that comes again on the sender's timer alone, 200 ms (Linux TCP_RTO_MIN; its tail loss probe is earlier), one
// segment first.
template<typename Shape>
[[nodiscard]] Restart goOnTogether(Device<Shape>&         device,
                                   std::vector<Uploader>& uploads,
                                   std::size_t            frames,
                                   int                    every) {
    struct Sending {
        std::uint32_t                        acknowledged{};
        std::optional<FuzzClock::time_point> timer{};
        bool                                 repeating{};
        unsigned                             timeouts{};
        FuzzClock::time_point                moved{};
    };

    Restart              result;
    std::vector<Sending> sending(uploads.size());

    struct Frame {
        std::size_t   from{};
        std::uint32_t seq{};
    };

    std::deque<Frame>  line;
    std::vector<Frame> ring;
    for(std::size_t i = 0; i < uploads.size(); ++i) {
        sending[i].acknowledged = uploads[i].acknowledged(device);
        sending[i].moved        = FuzzClock::now();
    }
    for(int step = 0; step < 4000; ++step) {
        auto const now = FuzzClock::now();

        for(std::size_t i = 0; i < uploads.size(); ++i) {
            Uploader&  upload = uploads[i];
            Sending&   mine   = sending[i];
            auto const upTo   = upload.acknowledged(device);
            result.longest
              = std::max(result.longest,
                         std::chrono::duration_cast<std::chrono::milliseconds>(now - mine.moved));
            if(upTo != mine.acknowledged) {
                mine = {.acknowledged = upTo, .timeouts = mine.timeouts, .moved = now};
                if(static_cast<std::int32_t>(upTo - upload.next) > 0) { upload.next = upTo; }
                if(upload.next != upTo) { mine.timer = now + 200ms; }
            }
            if(mine.timer && now >= *mine.timer) {
                ++mine.timeouts;
                mine.repeating = true;
                mine.timer     = now + 200ms * (1U << mine.timeouts);
                upload.next    = mine.acknowledged + upload.size();
                line.push_back({.from = i, .seq = mine.acknowledged});
            } else if(!mine.repeating) {
                for(std::size_t k = upload.fits(device); k != 0; --k) {
                    line.push_back({.from = i, .seq = upload.next});
                    upload.next += upload.size();
                    if(!mine.timer) { mine.timer = now + 200ms; }
                }
            }
        }
        FuzzClock::advance(1ms);
        if(!line.empty()) {
            if(ring.size() < frames) {
                ring.push_back(line.front());
            } else {
                ++result.lost;
            }
            line.pop_front();
        }
        if(step % every != 0) { continue; }
        for(Frame const& frame : ring) {
            uploads[frame.from].send(device,
                                     frame.seq,
                                     std::vector<std::byte>(uploads[frame.from].size()));
        }
        ring.clear();
        device.stack.tcp.service(FuzzClock::now());
    }
    result.timeouts = std::ranges::max(sending, {}, &Sending::timeouts).timeouts;
    return result;
}

template<typename Shape>
[[nodiscard]] consteval bool isARingOfTwo() {
    if constexpr(Shape::tcp.linkRxBytes == 0) {
        return false;
    } else {
        return Shape::tcp.linkRxBytes / Shape::segmentPayload == 2;
    }
}

template<typename Shape>
void testTwoThatPauseAndGoOnTogether() {
    if constexpr(isARingOfTwo<Shape>()) {
        constexpr std::size_t frames = 2;
        for(auto const& [stamped, kind] : kindsOf(2)) {
            for(int const every : {1, 2, 4}) {
                Device<Shape> device;
                auto          uploads = uploadsTo(device, stamped);
                if(uploads.empty()) {
                    check(false, "precondition: an upload's connection");
                    return;
                }
                auto const pass = [&](int count, auto const& each) {
                    for(int k = 0; k < count; ++k) {
                        FuzzClock::advance(1ms);
                        each();
                        device.stack.tcp.service(FuzzClock::now());
                    }
                };
                // Both send, then the second is quiet for longer than it counts (tcpReceivingFor)
                // and the first goes on.
                for(int round = 0; round < 4; ++round) {
                    for(Uploader& upload : uploads) { upload.sendNext(device); }
                    pass(2, [] {});
                }
                std::size_t alone = 0;
                pass(600, [&] {
                    for(std::size_t k = uploads[0].fits(device); k != 0; --k) {
                        uploads[0].sendNext(device);
                        ++alone;
                    }
                });
                std::size_t const held   = uploads[0].fits(device) + uploads[1].fits(device);
                Restart const     result = goOnTogether(device, uploads, frames, every);
                std::string const who    = "the ring: two " + kind
                                         + " that go on together, looked at every "
                                         + std::to_string(every) + " frames: ";
                check(alone >= 1000 && held <= 3,
                      who + "while one was quiet the other sent on (" + std::to_string(alone)
                        + " segments), and a frame more than the ring has was promised at most ("
                        + std::to_string(held) + ")");
                check(result.longest <= 250ms,
                      who + "neither waits for more than one timer (" + std::to_string(result.lost)
                        + " lost, " + std::to_string(result.timeouts) + " timeouts, "
                        + std::to_string(result.longest.count()) + " ms at most)");
            }
        }
    }
}

template<typename Shape>
void testAShape() {
    std::printf("%.*s\n", static_cast<int>(Shape::name.size()), Shape::name.data());
    testEverySocketReceives<Shape>();
    testEveryListenerListens<Shape>();
    testTheAdminSessionBudget<Shape>();
    testTheDhcpServersBesideTheOtherServices<Shape>();
    testTheRingIsShared<Shape>();
    testTheRingHoldsWhatIsUnderWay<Shape>();
    testTwoThatPauseAndGoOnTogether<Shape>();
}

// ---- the TC6 driver's chunk budget ---------------------------------------------------------------------------------

// The budget a slow segment's firmware sets: three times the default (Tc6Raw.hpp, Timing::chunkBudget).
struct SegmentDriverTraits : Kvasir::Tc6::DefaultTraits {
    static constexpr Kvasir::Tc6::Timing timings{.chunkBudget{6ms}};
};

struct SegmentConfig : ShapeConfig<SegmentShape> {
    static constexpr auto spiCeiling = Kvasir::Units::hertz(15'625'000);
};

template<typename DriverTraits>
using SegmentDriver = Kvasir::Tc6::Tc6Raw<Tc6Test::Clock,
                                          Tc6Test::Spi,
                                          Tc6Test::ChipSelect,
                                          Tc6Test::Reset,
                                          SegmentConfig,
                                          ApplicationShapes::ConfiguredChip,
                                          DriverTraits>;

template<typename DriverTraits>
std::unique_ptr<SegmentDriver<DriverTraits>> runningDriver() {
    Tc6Test::Clock::reset();
    Tc6Test::Spi::clearScript();
    Tc6Test::Spi::registers
      [Tc6Test::Spi::key(0, static_cast<std::uint16_t>(Kvasir::Tc6::StandardRegister::status0))]
      = Kvasir::Tc6::Status0Bits::resetComplete;
    auto driver = std::make_unique<SegmentDriver<DriverTraits>>(NetFuzz::testKey());
    for(int i = 0; i < 40 && !driver->ready(); ++i) {
        driver->poll();
        Tc6Test::Clock::advance(5ms);
    }
    check(driver->ready(), "TC6: the driver runs");
    return driver;
}

// Every chunk from here on is an empty one whose footer has SYNC (bit 29) set and RBA, the receive blocks available
// (bits 28..24), at `blocks` (LAN8650/1 data sheet, section 5.2.2, table 5-3).
void answerWithBlocksWaiting(std::uint32_t blocks) {
    std::uint32_t const footer = Kvasir::Tc6::withOddParity(
      Kvasir::Tc6::placeFlag(true, 29) | Kvasir::Tc6::place(blocks, 24, 0x1fU));
    std::vector<std::byte> chunk(Tc6Test::Spi::dataChunkBytes);
    storeBigEndian<std::uint32_t>(chunk, chunk.size() - 4, footer);
    Tc6Test::Spi::idleAnswer = std::move(chunk);
}

// How long one poll() goes on exchanging chunks with a chip that always says there is another one to fetch.
template<typename DriverTraits>
std::chrono::microseconds busyPoll() {
    auto const driver = runningDriver<DriverTraits>();
    answerWithBlocksWaiting(0x1fU);
    driver->poll();   // the first footer that says so
    auto const began = Tc6Test::Clock::now();
    driver->poll();
    auto const took = Tc6Test::Clock::now() - began;
    Tc6Test::Spi::clearScript();
    return took;
}

// Takes what the stack sends in the driver's place.
template<typename Traits>
struct Taken {
    bool sink(Packet<Traits>&&) { return true; }
};

// The most frames of the ring two uploads are promised while a third is silent with a segment offered, polled every
// millisecond, by a driver that finds `blocks` waiting after every chunk.
std::size_t promisedBesideASilentOne(std::uint32_t blocks) {
    constexpr std::uint16_t listening = 5000;
    constexpr std::uint32_t full      = 1460;   // without timestamps

    auto const driver = runningDriver<SegmentDriverTraits>();
    auto&      stack  = driver->stack;
    using Traits      = typename std::remove_cvref_t<decltype(stack)>::Traits;
    Taken<Traits> taken;
    stack.host.packetSink = PacketSink<Traits>::template bind<&Taken<Traits>::sink>(taken);
    stack.host.ip         = ourIp;
    meet(stack);
    check(stack.tcpListen(listening, PortClass::bulk), "precondition: the listener");
    std::vector<decltype(findConn(stack, std::uint16_t{}, std::uint16_t{}))> uploads;
    for(std::uint16_t port = 42000; port < 42003; ++port) {
        auto syn = segment(port, listening, 1000, 0, tcp_flag::syn, 65535);
        deliver(stack, syn);
        if(auto const next = NetFuzz::halfOpenAck(stack, port)) {
            auto third = segment(port, listening, 1001, *next, tcp_flag::ack, 65535);
            deliver(stack, third);
        }
        uploads.push_back(findConn(stack, port, listening));
    }
    if(std::ranges::contains(uploads, nullptr)) {
        check(false, "precondition: the uploads");
        return 0;
    }
    std::vector<std::byte> const payload(full);
    std::vector<std::byte>       read(full);
    auto const                   pass = [&](std::size_t going) {
        for(auto* const upload : std::span{uploads}.first(going)) {
            Seq const edge = upload->rcvAdv;
            while(seqGeq(edge, upload->rcvNxt + full)) {
                auto arriving = segment(upload->remotePort,
                                        listening,
                                        asPeerCounts(upload->rcvNxt),
                                        upload->sndNxt.value(),
                                        tcp_flag::ack,
                                        65535,
                                        payload);
                deliver(stack, arriving);
                while(!upload->receive(std::span<std::byte>{read}).empty()) {}
            }
        }
        driver->poll();
        Tc6Test::Clock::advance(1ms);
    };
    answerWithBlocksWaiting(blocks);
    auto* const silent = uploads[2];
    for(int i = 0; i < 20 || (i < 200 && silent->rcvAdv - silent->rcvNxt < full); ++i) { pass(3); }
    std::size_t most = 0;
    for(int i = 0; i < 100; ++i) {
        pass(2);
        std::size_t promised = 0;
        for(auto const* const upload : std::span{uploads}.first(2)) {
            promised += (upload->rcvAdv - upload->rcvNxt + full - 1U) / full;
        }
        if(i >= 20) { most = std::max(most, promised); }
    }
    Tc6Test::Spi::clearScript();
    return most;
}

void testTheChunkBudget() {
    std::printf("the TC6 driver's chunk budget\n");
    // One exchange may begin just inside the budget: well under a millisecond on the harness's bus.
    auto const set = busyPoll<SegmentDriverTraits>();
    check(set >= 6ms && set < 7ms,
          "a busy poll goes on for the 6 ms the traits give it (" + std::to_string(set.count())
            + " us)");
    auto const ofDefault = busyPoll<Kvasir::Tc6::DefaultTraits>();
    check(ofDefault >= 2ms && ofDefault < 3ms,
          "and for 2 ms by default (" + std::to_string(ofDefault.count()) + " us)");
    // The stack hears of what the budget left in the chip (Tcp::ringLeftUnread): the ring was full when the next look
    // began, however soon that was.
    std::size_t const left = promisedBesideASilentOne(0x1fU);
    check(left == 1,
          "polls that leave blocks waiting: a frame stays free for the silent one ("
            + std::to_string(left) + " promised to the others)");
    std::size_t const read = promisedBesideASilentOne(0);
    check(read == 2,
          "polls that fetch them all: none does (" + std::to_string(read) + " promised)");
}

// ---- a turn between two frames of one poll -------------------------------------------------------------------------

// A frame as the chip hands it over, 64 octets a chunk (LAN8650/1 data sheet, section 5.2.2, table 5-3): DV (bit 21)
// in each, SV (20) in the first, EV (14) and the last octet's place (13..8) in the last, the blocks still waiting
// (28..24) and the transmit credits (5..1) in all of them. `behind`: the chunks of the frames after this one.
void chipHolds(std::vector<std::byte> const& frame,
               std::size_t                   behind) {
    constexpr std::size_t payload = 64;
    std::size_t const     chunks  = (frame.size() + payload - 1) / payload;
    for(std::size_t i = 0; i < chunks; ++i) {
        auto const piece
          = std::span{frame}.subspan(i * payload, std::min(payload, frame.size() - i * payload));
        bool const             last = i + 1 == chunks;
        std::vector<std::byte> chunk(Tc6Test::Spi::dataChunkBytes);
        std::ranges::copy(piece, chunk.begin());
        storeBigEndian<std::uint32_t>(
          chunk,
          payload,
          Kvasir::Tc6::withOddParity(
            Kvasir::Tc6::placeFlag(true, 29)
            | Kvasir::Tc6::place(
              static_cast<std::uint32_t>(std::min<std::size_t>(chunks - i - 1 + behind, 31)),
              24,
              0x1fU)
            | Kvasir::Tc6::placeFlag(true, 21) | Kvasir::Tc6::placeFlag(i == 0, 20)
            | Kvasir::Tc6::placeFlag(last, 14)
            | Kvasir::Tc6::place(last ? static_cast<std::uint32_t>(piece.size() - 1) : 0U, 8, 0x3fU)
            | Kvasir::Tc6::place(24, 1, 0x1fU)));
        Tc6Test::Spi::replyWith(std::move(chunk));
    }
}

// A segment of the peer's in the frame it comes in: Ethernet and IPv4 (RFC 791 section 3.1) in front, both checksums.
std::vector<std::byte> onTheWire(MacAddress             to,
                                 std::vector<std::byte> tcp) {
    storeBigEndian<std::uint16_t>(tcp,
                                  16,
                                  l4ChecksumIp(IpAddr{peerIp},
                                               IpAddr{ourIp},
                                               std::to_underlying(IpProto::tcp),
                                               std::span<std::byte const>{tcp}));
    constexpr std::size_t  ip = 14;
    std::vector<std::byte> frame(std::max<std::size_t>(ip + 20 + tcp.size(), 60));
    std::ranges::copy(to.octets, frame.begin());
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    frame[ip] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, ip + 2, static_cast<std::uint16_t>(20 + tcp.size()));
    frame[ip + 8] = std::byte{64};
    frame[ip + 9] = static_cast<std::byte>(std::to_underlying(IpProto::tcp));
    std::ranges::copy(std::as_bytes(std::span{peerIp.octets}), frame.begin() + ip + 12);
    std::ranges::copy(std::as_bytes(std::span{ourIp.octets}), frame.begin() + ip + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  ip + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(ip, 20)));
    std::ranges::copy(tcp, frame.begin() + ip + 20);
    return frame;
}

// Nothing waits, and there is room for a frame to send.
void answerIdle(std::uint32_t blocks = 0) {
    std::vector<std::byte> chunk(Tc6Test::Spi::dataChunkBytes);
    storeBigEndian<std::uint32_t>(chunk,
                                  chunk.size() - 4,
                                  Kvasir::Tc6::withOddParity(Kvasir::Tc6::placeFlag(true, 29)
                                                             | Kvasir::Tc6::place(blocks, 24, 0x1fU)
                                                             | Kvasir::Tc6::place(24, 1, 0x1fU)));
    if(blocks == 0) {
        Tc6Test::Spi::idleAnswer = std::move(chunk);
    } else {
        Tc6Test::Spi::replyWith(std::move(chunk));
    }
}

// Of each frame the driver began to send in the exchanges so far: how many frames it had read to their end before.
std::vector<std::size_t> readBeforeEachSent() {
    std::vector<std::size_t> result;
    std::size_t              ended = 0;
    for(auto const& exchange : Tc6Test::Spi::exchanges) {
        if(exchange.mosi.size() % Tc6Test::Spi::dataChunkBytes != 0) { continue; }
        std::size_t const before = ended;
        for(std::size_t at = 0; at < exchange.mosi.size(); at += Tc6Test::Spi::dataChunkBytes) {
            auto const header = loadBigEndian<std::uint32_t>(exchange.mosi, at);
            auto const footer = loadBigEndian<std::uint32_t>(exchange.miso, at + 64);
            if((header & (1U << 21U)) != 0 && (header & (1U << 20U)) != 0) {
                result.push_back(before);
            }
            if((footer & (1U << 21U)) != 0 && (footer & (1U << 14U)) != 0) { ++ended; }
        }
    }
    return result;
}

enum class Second : std::uint8_t { fullSegment, message, acknowledgement };

// Six uploads take turns on the chip's buffer of two frames, two of them have theirs. The first one's frame is read,
// and the second's follows before the driver found the chip empty: the turn the first one freed is told before the
// second frame is read. Told behind both, the two next turns left together, their two segments came back to back, and
// so on: a device that takes longer to read a frame than the line to carry one never got out of it, and the line
// stood still for as long as the second frame was read.
void testATurnIsToldBetweenTwoFrames(Second second) {
    constexpr std::uint16_t listening = 5000;
    constexpr std::uint32_t full      = 1460;   // without timestamps
    char const* const       kind      = second == Second::fullSegment ? "a full segment"
                                      : second == Second::message     ? "a message"
                                                                      : "an acknowledgement";
    std::printf("the turn a frame frees, the second frame %s\n", kind);

    auto const driver = runningDriver<SegmentDriverTraits>();
    auto&      stack  = driver->stack;
    stack.host.ip     = ourIp;
    meet(stack);
    check(stack.tcpListen(listening, PortClass::bulk), "precondition: the listener");
    std::vector<decltype(findConn(stack, std::uint16_t{}, std::uint16_t{}))> uploads;
    answerIdle();
    for(std::uint16_t port = 42000; port < 42006; ++port) {
        auto syn
          = segmentWithOptions(port, listening, 1000, 0, tcp_flag::syn, 65535, mssOption(full));
        deliver(stack, syn);
        if(auto const next = NetFuzz::halfOpenAck(stack, port)) {
            auto third = segment(port, listening, 1001, *next, tcp_flag::ack, 65535);
            deliver(stack, third);
        }
        uploads.push_back(findConn(stack, port, listening));
        driver->poll();
        Tc6Test::Clock::advance(1ms);
    }
    if(std::ranges::contains(uploads, nullptr)) {
        check(false, "precondition: the uploads");
        return;
    }
    std::vector<std::byte> const payload(full);
    std::vector<std::byte>       read(full);
    auto const                   hasRoom
      = [&](auto const* upload) { return seqGeq(upload->rcvAdv, upload->rcvNxt + full); };
    auto const arriving = [&](auto const* upload, std::size_t octets) {
        return segment(upload->remotePort,
                       listening,
                       asPeerCounts(upload->rcvNxt),
                       upload->sndNxt.value(),
                       tcp_flag::ack,
                       65535,
                       std::span{payload}.first(octets));
    };
    auto const readAll = [&] {
        for(auto* const upload : uploads) {
            while(!upload->receive(std::span<std::byte>{read}).empty()) {}
        }
    };
    auto const promised = [&] {
        std::size_t frames = 0;
        for(auto const* const upload : uploads) {
            frames += (upload->rcvAdv - upload->rcvNxt) / full;
        }
        return frames;
    };
    // Their first flights, and then what each has room for, until two have a turn and all the others wait.
    for(int i = 0; i < 20 || (i < 60 && promised() != 2); ++i) {
        for(auto const* const upload : uploads) {
            if(!hasRoom(upload)) { continue; }
            auto frame = arriving(upload, full);
            deliver(stack, frame);
        }
        readAll();
        driver->poll();
        driver->poll();   // what it staged goes
        Tc6Test::Clock::advance(1ms);
    }
    std::vector<decltype(uploads)::value_type> onTurn;
    std::ranges::copy_if(uploads, std::back_inserter(onTurn), hasRoom);
    if(onTurn.size() != 2 || promised() != 2 || !driver->txStage.empty()) {
        check(false,
              "precondition: two have a turn (" + std::to_string(onTurn.size()) + ", "
                + std::to_string(promised()) + " frames promised)");
        return;
    }

    auto const first = onTheWire(SegmentConfig::mac, arriving(onTurn[0], full));
    auto const other = onTheWire(SegmentConfig::mac,
                                 arriving(onTurn[1],
                                          second == Second::fullSegment ? full
                                          : second == Second::message   ? 100U
                                                                        : 0U));
    answerIdle(31);
    chipHolds(first, (other.size() + 63) / 64);
    chipHolds(other, 0);
    Tc6Test::Spi::exchanges.clear();
    auto const updates = stack.host.stats.tcpWindowUpdatesSent;
    driver->poll();
    auto const sent = readBeforeEachSent();
    check(stack.host.stats.framesReceived >= 2 && Tc6Test::Spi::scripted.empty(),
          "precondition: one poll reads both");
    check(!sent.empty() && (second != Second::fullSegment || sent.front() == 1),
          "the turn the first one freed leaves "
            + std::string{second == Second::fullSegment ? "before the second is read to its end"
                                                        : "in the same poll"}
            + " (" + std::to_string(sent.size()) + " sent)");
    check(promised() <= 2,
          "and never more than the buffer's two frames are promised (" + std::to_string(promised())
            + ")");
    // Every turn was one frame's: no more told than frames read.
    check(stack.host.stats.tcpWindowUpdatesSent - updates <= 2,
          "a turn for a frame (" + std::to_string(stack.host.stats.tcpWindowUpdatesSent - updates)
            + ")");
    Tc6Test::Spi::clearScript();
}

}   // namespace

int main() {
    testAShape<RadioShape>();
    testAShape<SegmentShape>();
    testAShape<EthernetShape<8>>();
    testAShape<EthernetShape<10>>();
    testTheChunkBudget();
    for(auto const second : {Second::fullSegment, Second::message, Second::acknowledgement}) {
        testATurnIsToldBetweenTwoFrames(second);
    }
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

// One peer that stops reading must not stop every other connection.
//
// The ring arena is shared, and it used to be first-come. A connection whose
// peer stops reading grows both its rings to their whole window; once every
// block is spoken for, the NEXT connection to establish gets nothing at all.
// It is accepted, it answers pings, and it can never queue a byte, because the
// free space of a queue holding no block IS whatever the arena has spare - and
// `reserve()` had already taken what it could (nothing) and given up silently,
// once, at establishment.
//
// On hardware that was a download the device accepted and never sourced, and
// an admin port that stopped answering, in the same soak cycle. It survived
// every attempt to reproduce it afterwards because it heals the moment the
// greedy peer goes away.
//
// Two traits sets here, identical but for the floor, because the difference
// between them IS the fix.
//
// And two in a device's proportions, for what the floor alone left open: the
// reservation is a promise, and rings that grew down to the floor had taken the
// blocks promised to the connections after them.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <span>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-64s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// The connection from `port`, or none.
template<typename Stack>
[[nodiscard]] auto* findIn(Stack&        stack,
                           std::uint16_t port) {
    auto const at = std::ranges::find_if(stack.tcp.conns, [port](auto const& connection) {
        return connection.remotePort == port && connection.state != TcpState::closed;
    });
    return at == stack.tcp.conns.end() ? nullptr : &*at;
}

constexpr std::uint16_t serverPort  = 8080;
constexpr std::uint16_t servicePort = 8083;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};
MacAddress const  peerMac{"02:00:00:00:00:02"};

// Small enough that two connections can drain it, which is the whole point:
// 24 blocks against two connections whose rings cap at 8 blocks each.
template<std::size_t Floor>
struct StarveSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections                = 4,
                                       .listeners                  = 2,
                                       .rxBytes                    = 1024,
                                       .txBytes                    = 1024,
                                       .oooBlocks                  = 8,
                                       .arenaBlocks                = 24,
                                       .arenaBlockBytes            = 128,
                                       .arenaReservedBlocksPerConn = 1,
                                       .arenaReservingConnections  = 2,
                                       .arenaFloorBlocks           = Floor};
    static constexpr PacketSizing  packets{.count = 8, .largeSlots = 1};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
};

// A device's proportions: 32 blocks, twenty connections of which eight reserve a block a ring, a floor of four. With
// blocks of 2 KiB a ring of ten segments holds eight, with blocks of 1 KiB a segment takes two.
template<std::size_t BlockBytes>
struct DeviceSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections                = 20,
                                       .listeners                  = 2,
                                       .rxBytes                    = 14480,
                                       .txBytes                    = 14480,
                                       .oooBlocks                  = 8,
                                       .arenaBlocks                = 32,
                                       .arenaBlockBytes            = BlockBytes,
                                       .arenaReservedBlocksPerConn = 1,
                                       .arenaReservingConnections  = 8,
                                       .arenaFloorBlocks           = 4};
    static constexpr PacketSizing  packets{.count = 8, .largeSlots = 1};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
};

template<typename Sizing>
struct StarveConfig {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "starve";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

// A stack whose link drops every frame: this test is about what the stack will
// ACCEPT from the application, not about what reaches a peer.
template<typename Sizing>
class Link {
public:
    using Config = StarveConfig<Sizing>;
    using Stack  = NetStack<FuzzClock, Config>;
    using Traits = typename Config::Traits;

    Link() {
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Link::sink>(*this);
        stack.host.ip            = Config::ipConfig.ownIp;
        stack.host.gateway       = Config::ipConfig.gateway;
        stack.host.subnet        = Config::ipConfig.subnetMask;
        stack.host.mac           = Config::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        (void)stack.tcpListen(serverPort);
    }

    Link(Link const&)            = delete;
    Link& operator=(Link const&) = delete;

    // The last TCP segment we put on the wire, read back: (ack, window,
    // flags). Just enough to watch the advertised window.
    struct Seen {
        bool          present{false};
        std::uint32_t ack{};
        std::uint16_t window{};
        std::uint8_t  flags{};
    };

    Seen last{};

    // To whom a SYN-ACK went, in order.
    std::vector<std::uint16_t> answered{};

    bool sink(Packet<Traits>&& frame) {
        auto const f = frame.data();
        if(f.size() >= 14 + 20 + 20 && f[14 + 9] == std::byte{6}) {
            auto const t = std::span<std::byte const>{f}.subspan(14 + 20);
            // The acknowledgement number is one of the peer's: as the test counts them (TcpPeerShift.hpp).
            last = Seen{.present = true,
                        .ack     = loadBigEndian<std::uint32_t>(t, 8) - KvasirTcpTest::peerShift,
                        .window  = loadBigEndian<std::uint16_t>(t, 14),
                        .flags   = std::to_integer<std::uint8_t>(t[13])};
            if(last.flags == (tcp_flag::syn | tcp_flag::ack)) {
                answered.push_back(loadBigEndian<std::uint16_t>(t, 2));
            }
        }
        return true;
    }

    void tick() {
        FuzzClock::advance(std::chrono::milliseconds{10});
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }

    Stack stack{NetFuzz::testKey()};
};

std::vector<std::byte> segment(std::uint16_t              sport,
                               std::uint32_t              seq,
                               std::uint32_t              ack,
                               std::uint8_t               flags,
                               std::uint16_t              window,
                               std::span<std::byte const> payload = {},
                               std::uint16_t              dport   = serverPort) {
    std::vector<std::byte> out(20 + payload.size());
    storeBigEndian<std::uint16_t>(out, 0, sport);
    storeBigEndian<std::uint16_t>(out, 2, dport);
    storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
    storeBigEndian<std::uint32_t>(out, 8, ack);
    out[12] = static_cast<std::byte>(5 << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, window);
    storeBigEndian<std::uint16_t>(out, 16, 0);
    storeBigEndian<std::uint16_t>(out, 18, 0);
    if(!payload.empty()) { std::memcpy(out.data() + 20, payload.data(), payload.size()); }
    return out;
}

template<typename Stack>
void deliver(Stack&                  stack,
             std::vector<std::byte>& seg) {
    IpAddr const src{peerIp};
    IpAddr const dst{ourIp};
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    std::span<std::byte> const view{seg.data(), seg.size()};
    storeBigEndian<std::uint16_t>(
      seg,
      16,
      l4ChecksumIp(src, dst, std::to_underlying(IpProto::tcp), std::span<std::byte const>{view}));
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view}, FuzzClock::now());
}

template<typename Stack>
auto* establish(Stack&        stack,
                std::uint16_t sport,
                std::uint32_t peerIss,
                std::uint16_t dport = serverPort) {
    auto syn = segment(sport, peerIss, 0, tcp_flag::syn, 65535, {}, dport);
    deliver(stack, syn);
    auto const next = NetFuzz::halfOpenAck(stack, sport);
    if(next) {
        auto ack = segment(sport, peerIss + 1, *next, tcp_flag::ack, 65535, {}, dport);
        deliver(stack, ack);
    }
    decltype(&stack.tcp.conns[0]) found = nullptr;
    for(auto& c : stack.tcp.conns) {
        if(c.state != TcpState::closed && c.remotePort == sport) { found = &c; }
    }
    return found;
}

// Fill a connection's rings the way a peer that stops reading does: data in
// (nothing drains the receive queue) and data out (nothing acknowledges it).
template<typename Stack,
         typename Conn>
void starveWith(Stack&        stack,
                Conn&         conn,
                std::uint16_t sport,
                std::uint32_t peerIss) {
    std::vector<std::byte> const chunk(256, std::byte{0xA5});
    for(int round = 0; round < 16; ++round) {
        (void)conn.send(std::span<std::byte const>{chunk});
        auto data = segment(sport,
                            peerIss + 1 + static_cast<std::uint32_t>(round) * 256,
                            conn.sndNxt.value(),
                            tcp_flag::ack,
                            65535,
                            std::span<std::byte const>{chunk});
        deliver(stack, data);
    }
}

// The others were there first: no slot is free beside the service port's one connection. Who comes back to that port
// gets the slot of the old one, once its peer has let three timeouts pass, and of nothing else.
void testTheOldServiceConnectionGivesWay() {
    using Wired = DeviceSizing<2048>;
    enum class Old : std::uint8_t { silent, slowReader, held, bulk };

    struct Row {
        Old         old;
        char const* what;
        bool        gives;
    };

    for(auto const& row :
        {
          Row{      .old = Old::silent,
              .what
              = "let go of, its peer silent: after three timeouts it gives way, to no other client",
              .gives = true                                                                                        },
          Row{.old   = Old::slowReader,
              .what  = "its peer reads slowly and answers: it stays",
              .gives = false                                                                                       },
          Row{        .old = Old::held,                .what = "the application holds it: it stays", .gives = false},
          Row{      .old   = Old::bulk,
              .what  = "one of the others, let go of and silent, stays as well",
              .gives = false                                                                                       }
    })
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(35 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        std::size_t others = 0;
        for(std::uint16_t port = 40300; port < 40320; ++port) {
            others += establish(stack, port, 1000) != nullptr ? 1U : 0U;
        }
        auto* const service = establish(stack, 40400, 1000, servicePort);
        auto* const other   = findIn(stack, 40300);
        if(others != 19 || service == nullptr || other == nullptr) {
            check(false, "nineteen others and a service connection");
            return;
        }
        auto&      old  = row.old == Old::bulk ? *other : *service;
        auto const port = row.old == Old::bulk ? std::uint16_t{40300} : std::uint16_t{40400};
        auto const at   = row.old == Old::bulk ? serverPort : servicePort;
        std::vector<std::byte> const answer(300, std::byte{0x5A});
        (void)old.send(std::span<std::byte const>{answer});
        if(row.old == Old::held) {
            old.close();
        } else {
            stack.tcp.release(&old);
        }
        bool const early = establish(stack, 40401, 5000, servicePort) != nullptr;
        // Two seconds and more: three timeouts, the first after the handshake's.
        for(int i = 0; i < 800; ++i) {
            link.tick();
            if(row.old == Old::slowReader && i % 10 == 0) {
                auto shut = segment(port, 1001, old.sndUna.value(), tcp_flag::ack, 0, {}, at);
                deliver(stack, shut);
            }
        }
        auto const other19 = establish(stack, 40402, 1000);
        auto const next    = establish(stack, 40403, 1000, servicePort);
        check(!early && other19 == nullptr && (next != nullptr) == row.gives
                && (findIn(stack, port) == nullptr) == row.gives
                && stack.host.stats.tcpSilentRecycled == (row.gives ? 1U : 0U)
                && std::ranges::count_if(stack.tcp.conns,
                                         [](auto const& each) {
                                             return each.localPort == serverPort
                                                 && each.state != TcpState::closed;
                                         })
                     == 19,
              row.what);
    }

    // Of two it is the one heard of last the longest ago, wherever it stands in the table.
    FuzzClock::reset();
    Link<Wired> link{};
    auto&       stack = link.stack;
    stack.host.secret = NetFuzz::testKey(36 + KvasirTcpTest::keySalt);
    (void)stack.tcpListen(servicePort, PortClass::service);
    std::array const old{establish(stack, 40400, 1000, servicePort),
                         establish(stack, 40401, 1000, servicePort)};
    for(std::uint16_t port = 40300; port < 40320; ++port) { (void)establish(stack, port, 1000); }
    if(old[0] == nullptr || old[1] == nullptr) {
        check(false, "two service connections");
        return;
    }
    // The last slot goes to a third, open all the time.
    bool const full = establish(stack, 40402, 1000, servicePort) != nullptr;
    for(auto* const each : old) { stack.tcp.release(each); }
    for(int i = 0; i < 10; ++i) { link.tick(); }
    // The first one's peer is heard of once more, and then says nothing either.
    auto again
      = segment(40400, 1001, old[0]->sndUna.value(), tcp_flag::ack, 65535, {}, servicePort);
    deliver(stack, again);
    for(int i = 0; i < 800; ++i) { link.tick(); }
    check(full && establish(stack, 40403, 1000, servicePort) != nullptr
            && findIn(stack, 40400) != nullptr && findIn(stack, 40401) == nullptr
            && findIn(stack, 40402) != nullptr,
          "of two the one silent longest, and the open one never");

    // Without a pair kept for the class no slot is either, and any client asks for the last: it is still the class's.
    FuzzClock::reset();
    Link<StarveSizing<0>> plain{};
    static_assert(Link<StarveSizing<0>>::Traits::tcpArenaPromised == 0);
    auto& few       = plain.stack;
    few.host.secret = NetFuzz::testKey(38 + KvasirTcpTest::keySalt);
    (void)few.tcpListen(servicePort, PortClass::service);
    auto* const silent = establish(few, 40400, 1000, servicePort);
    std::size_t beside = 0;
    for(std::uint16_t port = 40300; port < 40303; ++port) {
        beside += establish(few, port, 1000) != nullptr ? 1U : 0U;
    }
    if(silent == nullptr || beside != 3) {
        check(false, "four connections, one of the service class");
        return;
    }
    std::vector<std::byte> const last(100, std::byte{0x5A});
    (void)silent->send(std::span<std::byte const>{last});
    few.tcp.release(silent);
    for(int i = 0; i < 800; ++i) { plain.tick(); }
    bool const any    = establish(few, 40303, 1000) != nullptr;
    bool const stayed = findIn(few, 40400) != nullptr;
    bool const itsOwn = establish(few, 40401, 1000, servicePort) != nullptr;
    check(!any && stayed && itsOwn && findIn(few, 40400) == nullptr,
          "where the arena keeps no pair, too: to a client of its class, to no other");
}

// What the SYN-ACK tells is there once the connection is: the client sends as much as it was offered with its first ACK,
// and every octet of it is taken. Up to twenty full segments of two uploads, read by nobody, make the arena short.
// `beside`: another connection of the service class holds the pair. Whether the arena, not the ring, set the window in
// some of them - and in none too low: what it told is all there was.
template<typename Sizing>
void theFirstWindowHolds(PortClass   which,
                         bool        beside,
                         char const* what) {
    constexpr std::size_t        segmentBytes = 1448;
    std::vector<std::byte> const full(segmentBytes, std::byte{0x3C});
    std::size_t                  limited = 0;
    bool                         holds   = true;
    for(std::size_t held = 0; held <= 20; ++held) {
        FuzzClock::reset();
        Link<Sizing> link{};
        auto&        stack = link.stack;
        stack.host.secret  = NetFuzz::testKey(37 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        if(beside) { holds = holds && establish(stack, 40500, 1000, servicePort) != nullptr; }
        std::array const uploads{establish(stack, 40300, 1000), establish(stack, 40301, 1000)};
        for(std::size_t i = 0; i < held; ++i) {
            auto const at   = i % 2;
            auto       data = segment(static_cast<std::uint16_t>(40300 + at),
                                      1001 + static_cast<std::uint32_t>(i / 2 * segmentBytes),
                                      uploads[at]->sndNxt.value(),
                                      tcp_flag::ack,
                                      65535,
                                      full);
            deliver(stack, data);
        }
        for(int i = 0; i < 3; ++i) { link.tick(); }

        auto const port = which == PortClass::service ? servicePort : serverPort;
        auto       syn  = segment(40400, 1000, 0, tcp_flag::syn, 65535, {}, port);
        deliver(stack, syn);
        std::size_t const told = link.last.window;
        auto const        next = NetFuzz::halfOpenAck(stack, 40400);
        if(!next) {
            holds = false;
            continue;
        }
        limited += told < Link<Sizing>::Traits::tcpRxBytes ? 1U : 0U;
        std::size_t sent = 0;
        while(sent < told) {
            auto const size = std::min(segmentBytes, told - sent);
            auto       data = segment(40400,
                                      1001 + static_cast<std::uint32_t>(sent),
                                      *next,
                                      tcp_flag::ack,
                                      65535,
                                      std::span<std::byte const>{full}.first(size),
                                      port);
            deliver(stack, data);
            sent += size;
        }
        auto const* const client = findIn(stack, 40400);
        holds                    = holds && told != 0 && client != nullptr
                                && client->rcvNxt.value() - KvasirTcpTest::peerShift - 1001 == told
                                && (which == PortClass::bulk || told == Link<Sizing>::Traits::tcpRxBytes
                                    || client->rx.freeSpace() == 0);
    }
    check(limited != 0 && holds, what);
}

// And of two that are answered before either is connected, in the order they were answered: each has what it was told
// when its handshake ends, though the first may have taken the service class's pair by then. `uploadCount` of nine: every
// place among the reserving connections is taken, and one that finds no block is not told anything yet.
template<typename Sizing>
void eachOfTwoHasWhatItWasTold(std::array<PortClass,
                                          2> classes,
                               std::size_t   uploadCount,
                               char const*   what,
                               bool          oneStopped = false) {
    constexpr std::size_t        segmentBytes = 1448;
    std::vector<std::byte> const full(segmentBytes, std::byte{0x3C});
    std::size_t                  limited  = 0;
    std::size_t                  answered = 0;
    bool                         holds    = true;
    std::size_t                  places   = 0;
    for(std::size_t held = 0; held <= 20; ++held) {
        FuzzClock::reset();
        Link<Sizing> link{};
        auto&        stack = link.stack;
        stack.host.secret  = NetFuzz::testKey(37 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        std::vector<decltype(establish(stack, 0, 0))> uploads;
        uploads.reserve(uploadCount);
        for(std::size_t i = 0; i < uploadCount; ++i) {
            uploads.push_back(establish(stack, static_cast<std::uint16_t>(40300 + i), 1000));
        }
        if(std::ranges::contains(uploads, nullptr)) { continue; }
        std::size_t const sending = oneStopped ? 7 : uploadCount;
        for(std::size_t i = 0; i < held; ++i) {
            auto const at   = i % sending;
            auto       data = segment(static_cast<std::uint16_t>(40300 + at),
                                      1001 + static_cast<std::uint32_t>(i / sending * segmentBytes),
                                      uploads[at]->sndNxt.value(),
                                      tcp_flag::ack,
                                      65535,
                                      full);
            deliver(stack, data);
        }
        if(oneStopped) {
            // Seven of the eight that hold a place are heard again, the last of them is not.
            FuzzClock::advance(std::chrono::seconds{5});
            for(std::size_t i = 0; i < sending; ++i) {
                auto heard = segment(static_cast<std::uint16_t>(40300 + i),
                                     KvasirTcpTest::asPeerCounts(uploads[i]->rcvNxt),
                                     uploads[i]->sndNxt.value(),
                                     tcp_flag::ack,
                                     65535);
                deliver(stack, heard);
            }
        }
        for(int i = 0; i < 3; ++i) { link.tick(); }

        auto const portOf = [&](std::size_t i) {
            return classes[i] == PortClass::service ? servicePort : serverPort;
        };
        std::array<std::size_t, 2> told{};
        for(std::size_t i = 0; i < 2; ++i) {
            auto const port = static_cast<std::uint16_t>(40400 + i);
            auto       syn  = segment(port, 1000, 0, tcp_flag::syn, 65535, {}, portOf(i));
            deliver(stack, syn);
            if(!NetFuzz::halfOpenAck(stack, port)) { continue; }
            told[i] = link.last.window;
            limited += told[i] < Link<Sizing>::Traits::tcpRxBytes ? 1U : 0U;
        }
        for(std::size_t i = 0; i < 2; ++i) {
            auto const port = static_cast<std::uint16_t>(40400 + i);
            auto const next = NetFuzz::halfOpenAck(stack, port);
            if(!next || told[i] == 0) { continue; }
            ++answered;
            auto ack = segment(port, 1001, *next, tcp_flag::ack, 65535, {}, portOf(i));
            deliver(stack, ack);
            auto const* const client = findIn(stack, port);
            holds = holds && client != nullptr && client->rx.freeSpace() >= told[i];
            // And a pass later, in which a stopped connection's place may have become its own.
            if(oneStopped) {
                link.tick();
                holds = holds && client != nullptr && client->rx.freeSpace() >= told[i];
                places += client != nullptr && client->holdsReservation() ? 1U : 0U;
            }
        }
    }
    // With places free every one of them is answered.
    check(limited != 0 && answered >= (uploadCount == 2 ? 42U : 21U) && (places != 0 || !oneStopped)
            && holds,
          what);
}

// Two service clients wait together for the pair, and its holder goes: the first is told all it then has - the second,
// not answered yet, takes nothing of it. `read` segments of the uploads that hold the arena are read before.
void theFirstOfTwoThatWaitIsToldAllItHas() {
    constexpr std::size_t        segmentBytes = 1448;
    std::vector<std::byte> const full(segmentBytes, std::byte{0x3C});
    bool                         holds   = true;
    std::size_t                  between = 0;
    std::size_t                  waited  = 0;
    for(std::size_t read = 0; read <= 20; ++read) {
        FuzzClock::reset();
        Link<DeviceSizing<2048>> link{};
        auto&                    stack = link.stack;
        stack.host.secret              = NetFuzz::testKey(37 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        auto* const holder = establish(stack, 40500, 1000, servicePort);
        std::vector<decltype(establish(stack, 0, 0))> uploads;
        for(std::uint16_t port = 40300; port < 40318; ++port) {
            auto* const one = establish(stack, port, 1000);
            if(one == nullptr) { break; }
            uploads.push_back(one);
            for(std::uint32_t i = 0; i < 10; ++i) {
                auto data = segment(port,
                                    1001 + i * static_cast<std::uint32_t>(segmentBytes),
                                    one->sndNxt.value(),
                                    tcp_flag::ack,
                                    65535,
                                    full);
                deliver(stack, data);
            }
        }
        for(std::uint16_t port = 40400; port < 40402; ++port) {
            auto syn = segment(port, 1000, 0, tcp_flag::syn, 65535, {}, servicePort);
            deliver(stack, syn);
            FuzzClock::advance(std::chrono::milliseconds{1});
        }
        if(holder == nullptr || uploads.size() < 2 || NetFuzz::halfOpenAck(stack, 40400)
           || NetFuzz::halfOpenAck(stack, 40401))
        {
            continue;
        }
        ++waited;
        std::array<std::byte, segmentBytes> taken{};
        for(std::size_t i = 0; i < read; ++i) { (void)uploads[i / 10]->receive(taken); }
        auto reset = segment(40500,
                             KvasirTcpTest::asPeerCounts(holder->rcvNxt),
                             0,
                             tcp_flag::rst,
                             0,
                             {},
                             servicePort);
        deliver(stack, reset);
        stack.tcp.release(holder);
        for(int i = 0; i < 3; ++i) { link.tick(); }

        std::size_t told = 0;
        for(auto const& half : stack.tcp.backlog.entries) {
            if(half.active && !half.synAckUnsent && half.remotePort == 40400) {
                told = half.window;
            }
        }
        auto const next = NetFuzz::halfOpenAck(stack, 40400);
        if(!next) {
            holds = false;
            continue;
        }
        auto ack = segment(40400, 1001, *next, tcp_flag::ack, 65535, {}, servicePort);
        deliver(stack, ack);
        auto const* const client = findIn(stack, 40400);
        holds                    = holds && client != nullptr && client->rx.freeSpace() == told;
        between += told > 2048 && told < 14480 ? 1U : 0U;
    }
    check(waited == 21 && between != 0 && holds,
          "of two that wait for the pair, the first is told all it has");
}

// The connections that hold the arena when one more comes.
struct Held {
    int  unread{};    // whose application reads nothing, or whose peer takes no answer
    int  idle{};      // and behind them, whose peer says nothing
    int  asked{10};   // segments each unread one's peer sends, as far as the window it is offered
    int  answers{};   // segments the application of each queues, which nobody acknowledges
    int  service{};   // and to a service port, asking what nobody reads and taking no answer
    bool oneAfterAnother{
      false};   // each full before the next opens; else all are open before the first octet
    bool inTurn{
      false};   // open together, but each full before the next one's peer sends; else side by side
};

enum class Outcome : std::uint8_t { answered, starved, refused };

// Behind the connections of `held`, one that asks: does its question find room, and does the answer?
// `open`: how many connections there were when it came.
template<typename Sizing>
[[nodiscard]] Outcome askBehind(Held held,
                                int* open = nullptr) {
    FuzzClock::reset();
    Link<Sizing> link{};
    auto&        stack = link.stack;
    stack.host.secret  = NetFuzz::testKey(24 + KvasirTcpTest::keySalt);

    if(held.service != 0) { (void)stack.tcpListen(servicePort, PortClass::service); }

    std::vector<std::byte> const chunk(1448, std::byte{0xA5});
    std::uint16_t                port = 40300;
    auto const                   fill = [&](auto& connection, std::uint16_t from, int round) {
        if(round < held.answers) { (void)connection.send(std::span<std::byte const>{chunk}); }
        if(round >= held.asked) { return; }
        auto data = segment(from,
                            1001 + static_cast<std::uint32_t>(round) * 1448,
                            connection.sndNxt.value(),
                            tcp_flag::ack,
                            65535,
                            std::span<std::byte const>{chunk},
                            connection.localPort);
        deliver(stack, data);
    };
    std::vector<std::pair<std::uint16_t, decltype(establish(stack, port, 1000))>> filling;
    for(int i = 0; i < held.unread; ++i, ++port) {
        auto* const one = establish(stack, port, 1000);
        if(one == nullptr) { continue; }
        filling.emplace_back(port, one);
        for(int round = 0; held.oneAfterAnother && round < 10; ++round) { fill(*one, port, round); }
    }
    if(held.inTurn) {
        for(auto& [from, one] : filling) {
            for(int round = 0; round < 10; ++round) { fill(*one, from, round); }
        }
    } else if(!held.oneAfterAnother) {
        for(int round = 0; round < 10; ++round) {
            for(auto& [from, one] : filling) { fill(*one, from, round); }
        }
    }
    link.tick();
    for(int i = 0; i < held.service; ++i, ++port) {
        auto* const one = establish(stack, port, 1000, servicePort);
        if(one == nullptr) { continue; }
        (void)one->send(std::span<std::byte const>{chunk});
        fill(*one, port, 0);
    }
    for(int i = 0; i < held.idle; ++i, ++port) { (void)establish(stack, port, 1000); }
    link.tick();

    if(open != nullptr) {
        *open = static_cast<int>(
          std::ranges::count_if(stack.tcp.conns, [](auto const& one) { return one.used; }));
    }
    auto* const asking = establish(stack, port, 1000);
    if(asking == nullptr) { return Outcome::refused; }
    std::array<std::byte, 64> const question{};
    auto                            ask = segment(port,
                                                  1001,
                                                  asking->sndNxt.value(),
                                                  tcp_flag::ack,
                                                  65535,
                                                  std::span<std::byte const>{question});
    deliver(stack, ask);
    return asking->available() == question.size() && asking->sendSpace() >= question.size()
           ? Outcome::answered
           : Outcome::starved;
}

// However many connections nobody reads came first, and however many that say nothing after them.
template<typename Sizing>
[[nodiscard]] bool everyoneIsAnswered() {
    bool all = true;
    for(int const answers : {0, 10}) {
        for(int unread = 0; unread <= 6; ++unread) {
            for(int idle = 0; idle <= 9; ++idle) {
                if(askBehind<Sizing>({.unread = unread, .idle = idle, .answers = answers})
                   == Outcome::answered)
                {
                    continue;
                }
                std::printf("    %d nobody reads%s, %d idle: the next is not answered\n",
                            unread,
                            answers != 0 ? " that send as well" : "",
                            idle);
                all = false;
            }
        }
    }
    return all;
}

// Every way to hold the arena with up to nineteen connections, in either order: the next one is answered or refused,
// and refused only behind `fewest` or more.
template<typename Sizing>
[[nodiscard]] bool nobodyOpensToWait(int fewest) {
    bool all = true;
    for(int unread = 0; unread <= 19; ++unread) {
        for(int idle = 0; unread + idle <= 19; ++idle) {
            for(int const answers : {0, 10}) {
                for(int const order : {0, 1, 2}) {
                    int        open    = 0;
                    auto const outcome = askBehind<Sizing>({.unread          = unread,
                                                            .idle            = idle,
                                                            .answers         = answers,
                                                            .oneAfterAnother = order == 1,
                                                            .inTurn          = order == 2},
                                                           &open);
                    if(outcome == Outcome::answered
                       || (outcome == Outcome::refused && open >= fewest))
                    {
                        continue;
                    }
                    std::printf("    %d nobody reads%s%s, %d idle, %d of them open: %s\n",
                                unread,
                                answers != 0 ? " that send as well" : "",
                                order == 0   ? ""
                                : order == 1 ? ", one after another"
                                             : ", in turn",
                                idle,
                                open,
                                outcome == Outcome::refused ? "refused" : "open and starved");
                    all = false;
                }
            }
        }
    }
    return all;
}

// Every check of this suite; main() runs it once for each place the peer's sequence numbers may lie.
void everyCheck() {
    // ---------------------------------------------------- without a floor
    //
    // The behaviour before the floor, kept as a test so the failure this fix
    // is about is described by something that runs.
    {
        FuzzClock::reset();
        Link<StarveSizing<0>> link{};
        auto&                 stack = link.stack;
        stack.host.secret           = NetFuzz::testKey(21 + KvasirTcpTest::keySalt);

        auto* greedyA = establish(stack, 40100, 1000);
        auto* greedyB = establish(stack, 40101, 2000);
        check(greedyA != nullptr && greedyB != nullptr, "two connections established");
        if(greedyA == nullptr || greedyB == nullptr) { return; }
        starveWith(stack, *greedyA, 40100, 1000);
        starveWith(stack, *greedyB, 40101, 2000);
        link.tick();
        check(stack.tcp.arenaUsage().peak == 24, "two unread connections can hold the whole arena");
        check(stack.host.stats.tcpOpenedShort == 0, "both opened with room for a segment");

        auto* newcomer = establish(stack, 40102, 3000);
        check(newcomer != nullptr, "a third connection is still accepted");
        if(newcomer == nullptr) { return; }
        check(stack.host.stats.tcpOpenedShort == 1, "and counted: it opened with less");
        std::array<std::byte, 64> payload{};
        check(newcomer->send(std::span<std::byte const>{payload}) == 0,
              "and with no floor it cannot queue a single byte - the bug");
        check(newcomer->sendSpace() == 0, "because its send queue has, and can get, no storage");
    }

    // ------------------------------------------------------- with a floor
    {
        FuzzClock::reset();
        Link<StarveSizing<4>> link{};
        auto&                 stack = link.stack;
        stack.host.secret           = NetFuzz::testKey(22 + KvasirTcpTest::keySalt);

        auto* greedyA = establish(stack, 40100, 1000);
        auto* greedyB = establish(stack, 40101, 2000);
        check(greedyA != nullptr && greedyB != nullptr, "two connections established");
        if(greedyA == nullptr || greedyB == nullptr) { return; }
        starveWith(stack, *greedyA, 40100, 1000);
        starveWith(stack, *greedyB, 40101, 2000);
        link.tick();

        auto* newcomer = establish(stack, 40102, 3000);
        check(newcomer != nullptr, "a third connection is accepted");
        if(newcomer == nullptr) { return; }
        std::array<std::byte, 64> payload{};
        check(newcomer->send(std::span<std::byte const>{payload}) == payload.size(),
              "and can queue data even though the greedy pair are still holding on");
        check(newcomer->receiveSpace() > 0, "and can still advertise a receive window");

        // The greedy connections must not be broken by the floor - they keep
        // what they took and go on draining normally.
        check(greedyA->sendSpace() + greedyA->available() > 0,
              "the connections that filled the arena keep their storage");
    }

    // ------------------------------ the reservation is claimed, not missed
    //
    // reserve_buffers() runs once, at establishment, and takes what it can. A
    // connection that arrives when the slab is empty used to hold nothing for
    // the rest of its life, however much came free afterwards. The service
    // pass now asks again.
    {
        FuzzClock::reset();
        Link<StarveSizing<0>> link{};
        auto&                 stack = link.stack;
        stack.host.secret           = NetFuzz::testKey(23 + KvasirTcpTest::keySalt);

        auto* greedyA = establish(stack, 40100, 1000);
        auto* greedyB = establish(stack, 40101, 2000);
        starveWith(stack, *greedyA, 40100, 1000);
        starveWith(stack, *greedyB, 40101, 2000);
        link.tick();

        auto const* newcomer = establish(stack, 40102, 3000);
        check(newcomer != nullptr && newcomer->sendSpace() == 0,
              "a connection established into an empty arena holds nothing");
        if(newcomer == nullptr) { return; }

        // The greedy pair go away - a reset is how a peer that died does it -
        // so their blocks come back. Nothing the newcomer does would ever have
        // asked for one again.
        auto resetA
          = segment(40100, KvasirTcpTest::asPeerCounts(greedyA->rcvNxt), 0, tcp_flag::rst, 0);
        deliver(stack, resetA);
        auto resetB
          = segment(40101, KvasirTcpTest::asPeerCounts(greedyB->rcvNxt), 0, tcp_flag::rst, 0);
        deliver(stack, resetB);
        for(int i = 0; i < 4; ++i) { link.tick(); }
        check(stack.tcp.arenaUsage().blocks == 24, "the arena is whole again");

        // HOLDS a block, not merely "could grow into a block that happens to be
        // free": the second is true of any connection once the arena has room,
        // so a check on send_space() alone passes with the fix reverted.
        check(newcomer->arenaBlocksHeld() >= 2,
              "and takes its reservation - a block per ring - once there are blocks again");
    }

    // ------------------------------------- the advertised window never shrinks
    //
    // RFC 9293 section 3.8.6.2.1: the right edge of the window we offer must
    // not move left. With a shared arena, free_space() counts what a ring
    // could still borrow, so it FALLS when other connections take blocks -
    // with RCV.NXT unchanged - and every ACK carried that smaller number.
    // The peer, sending into the window it had been promised, then had its
    // tail dropped without a word. A promise, once on
    // the wire, is kept: the advertisement never retreats below it, and what
    // the ring cannot take when it arrives is treated as loss (the peer
    // retransmits), which is what the arena floor exists to make rare.
    {
        FuzzClock::reset();
        Link<StarveSizing<4>> link{};
        auto&                 stack = link.stack;
        stack.host.secret           = NetFuzz::testKey(23 + KvasirTcpTest::keySalt);

        // The newcomer is established FIRST, while the arena is whole, so its
        // handshake advertises the large window. The right edge it promised:
        auto const* victim = establish(stack, 40200, 5000);
        check(victim != nullptr, "a connection is established on a whole arena");
        if(victim == nullptr) { return; }
        // Poke it once so a plain ACK (not the SYN-ACK) shows the window.
        std::vector<std::byte> const byte1(1, std::byte{0x01});
        auto                         poke = segment(40200,
                                                    5001,
                                                    victim->sndNxt.value(),
                                                    tcp_flag::ack,
                                                    65535,
                                                    std::span<std::byte const>{byte1});
        deliver(stack, poke);
        link.tick();
        link.tick();
        link.tick();
        link.tick();
        link.tick();   // past the delayed-ACK timer
        check(link.last.present && ((link.last.flags & tcp_flag::ack) != 0), "an ACK went out");
        auto const shift = victim->wscaleOk ? victim->rcvShift : 0;
        auto const rightEdge
          = link.last.ack + (static_cast<std::uint32_t>(link.last.window) << shift);
        check(link.last.window > 0, "advertising a window");

        // Now two others take the arena.
        auto* greedyA = establish(stack, 40100, 1000);
        auto* greedyB = establish(stack, 40101, 2000);
        check(greedyA != nullptr && greedyB != nullptr, "two greedy connections join");
        if(greedyA == nullptr || greedyB == nullptr) { return; }
        starveWith(stack, *greedyA, 40100, 1000);
        starveWith(stack, *greedyB, 40101, 2000);
        check(victim->receiveSpace() < (rightEdge - KvasirTcpTest::asPeerCounts(victim->rcvNxt)),
              "the victim's ring can now hold less than it promised (the hazard)");

        // Another byte from the victim's peer draws an ACK; its right edge
        // must not have moved left.
        auto poke2 = segment(40200,
                             5002,
                             victim->sndNxt.value(),
                             tcp_flag::ack,
                             65535,
                             std::span<std::byte const>{byte1});
        deliver(stack, poke2);
        for(int i = 0; i < 5; ++i) { link.tick(); }
        auto const edgeNow
          = link.last.ack + (static_cast<std::uint32_t>(link.last.window) << shift);
        std::printf("    right edge was +%u, now +%u\n", rightEdge - 5001, edgeNow - 5001);
        check(static_cast<std::int32_t>(edgeNow - rightEdge) >= 0,
              "the right edge of the advertised window did not move left");
    }

    // ------------------------------------- a promised block is there when asked for
    //
    // The floor is spent by the first who come: two idle connections took its four blocks, a block a ring, and the
    // third held nothing - a window of nothing offered, a request sent all the same dropped - for as long as the unread
    // ones stayed open. The reservation had promised it a block a ring, and the unread rings had taken them:
    // they grew down to the floor, whatever had been promised to connections yet to come. Now they leave both.
    {
        using Wired = DeviceSizing<2048>;
        using Small = DeviceSizing<1024>;
        using enum Outcome;
        check(askBehind<Wired>({.unread = 3, .idle = 2}) == answered,
              "beside three nobody reads and two idle ones, the next is answered");
        check(askBehind<Wired>({.unread = 2, .idle = 2, .answers = 10}) == answered,
              "and beside two that ask and take no answer, and two idle ones");
        // An echo whose peer takes no answer: its send ring grows no further than a segment past the peer's window,
        // two blocks, and with the peer's segments kept in their packets its receive ring holds five.
        check(askBehind<Wired>({.unread = 3, .idle = 2, .asked = 7, .answers = 2}) == answered,
              "beside three echoes nobody takes and two idle ones");
        check(askBehind<Wired>({.unread = 4, .idle = 2, .asked = 7, .answers = 2}) == answered,
              "beside four of them and two idle ones");
        check(askBehind<Wired>({.unread = 6, .idle = 2, .asked = 7, .answers = 2}) == answered,
              "beside six of them and two idle ones");
        check(askBehind<Wired>({.unread = 8, .oneAfterAnother = true}) == answered,
              "behind eight nobody reads, each full before the next came");
        check(askBehind<Wired>({.unread = 7, .service = 2}) == answered,
              "the eighth beside seven of them and two of a service port that hold the floor");
        check(everyoneIsAnswered<Wired>(), "beside up to six of either kind and nine idle ones");
        check(everyoneIsAnswered<Small>(), "and with blocks smaller than a segment");
    }

    // ------------------------------------- who is let in can be answered
    //
    // Behind the reserving places nothing was promised: of twelve connections opened together and then filled the four
    // without a place took the floor, and the thirteenth was open and held nothing. Now a connection for which there is
    // no block for either ring as it comes is refused: its SYN stays unanswered. With everything lent there is one for
    // each of the eight places and for every two blocks of the floor; where a block is smaller than a segment, a place's
    // receive ring takes a second block from the floor.
    {
        using Wired = DeviceSizing<2048>;
        using Small = DeviceSizing<1024>;
        using enum Outcome;
        check(askBehind<Wired>({.unread = 12, .inTurn = true}) == refused,
              "behind twelve nobody reads, open together and then filled, the next is refused");
        check(askBehind<Wired>({.unread = 9, .oneAfterAnother = true}) == answered,
              "behind nine, each full before the next came, the tenth is answered");
        check(askBehind<Wired>({.idle = 19}) == answered,
              "behind nineteen that say nothing the next is answered: they hold no more than the "
              "places");
        check(nobodyOpensToWait<Wired>(10), "nobody opens to wait, whoever holds the arena");
        check(nobodyOpensToWait<Small>(9), "nor with blocks smaller than a segment");
    }

    using Wired = DeviceSizing<2048>;
    std::vector<std::byte> const chunk(1448, std::byte{0xA5});

    // The peer of the connection from `port` sends its segment number `round`; again, if it did before.
    auto const sends = [&](auto& stack, auto& connection, std::uint16_t port, std::uint32_t round) {
        auto data = segment(port,
                            1001 + round * 1448,
                            connection.sndNxt.value(),
                            tcp_flag::ack,
                            65535,
                            std::span<std::byte const>{chunk},
                            connection.localPort);
        deliver(stack, data);
    };
    auto const goes = [&](auto& stack, auto& connection) {
        auto reset = segment(connection.remotePort,
                             KvasirTcpTest::asPeerCounts(connection.rcvNxt),
                             0,
                             tcp_flag::rst,
                             0,
                             {},
                             connection.localPort);
        deliver(stack, reset);
        // Its application lets go: what it had not read goes with it.
        stack.tcp.release(&connection);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    };
    // Connections nobody reads, each full before the next comes, until one is refused.
    auto const fillUp = [&](auto& stack) {
        std::vector<decltype(establish(stack, 0, 0))> held;
        for(std::uint16_t port = 40300; port < 40320; ++port) {
            auto* const one = establish(stack, port, 1000);
            if(one == nullptr) { break; }
            held.push_back(one);
            for(std::uint32_t round = 0; round < 10; ++round) { sends(stack, *one, port, round); }
        }
        return held;
    };
    auto const hasRoom = [&](auto const& connection) {
        return connection.available() == chunk.size() && connection.sendSpace() != 0;
    };

    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(25 + KvasirTcpTest::keySalt);
        auto const held   = fillUp(stack);
        check(held.size() == 11 && stack.tcp.backlog.pending() == 1
                && stack.host.stats.tcpConnectionsRefused == 0,
              "eleven that hold a receive block or more, and the next one's SYN waits");
        link.last = {};
        auto syn  = segment(40400, 1000, 0, tcp_flag::syn, 65535);
        deliver(stack, syn);
        check(!link.last.present && !NetFuzz::halfOpenAck(stack, 40400),
              "as does that of one more: unanswered, its peer is not told that it is connected");
        check(stack.tcp.connect(peerIp, 80, FuzzClock::now()) == nullptr
                && stack.host.stats.tcpArenaRefused == 1
                && stack.host.stats.tcpConnectionsRefused == 0,
              "an open of the application's own fails at once, and counts as that and no full "
              "pool");
        for(int i = 0; i < 99; ++i) { link.tick(); }
        check(stack.tcp.backlog.pending() == 2, "they wait for 0.99 s");
        link.tick();
        check(stack.tcp.backlog.pending() == 0 && stack.host.stats.tcpArenaRefused == 3
                && !link.last.present,
              "and after 1 s, when their peers send them again, they are gone and counted refused");

        // The SYN again waits anew, one of another connection from that port in its place.
        deliver(stack, syn);
        auto another = segment(40400, 5000, 0, tcp_flag::syn, 65535);
        deliver(stack, another);
        check(stack.tcp.backlog.pending() == 1 && stack.host.stats.tcpArenaRefused == 4,
              "a SYN again takes the place of the one that waited");
        goes(stack, *held.back());
        auto const next = NetFuzz::halfOpenAck(stack, 40400);
        check(next.has_value() && link.last.flags == (tcp_flag::syn | tcp_flag::ack)
                && link.last.ack == 5001,
              "once one of the eleven is gone it is answered, by itself");

        // Its third step asks for no block: its peer knows itself connected, whoever has taken them since.
        auto* const all = establish(stack, 40401, 1000);
        for(std::uint32_t round = 0; all != nullptr && round < 10; ++round) {
            sends(stack, *all, 40401, round);
        }
        check(all != nullptr && all->send(chunk) != 0 && stack.tcp.arenaUsage().free == 0,
              "another was faster and took every block");
        auto third = segment(40400, 5001, next.value_or(0), tcp_flag::ack, 65535);
        deliver(stack, third);
        check(!NetFuzz::halfOpenAck(stack, 40400)
                && std::ranges::any_of(stack.tcp.conns,
                                       [](auto const& connection) {
                                           return connection.remotePort == 40400
                                               && connection.state == TcpState::established;
                                       })
                && stack.host.stats.tcpArenaRefused == 4
                && stack.host.stats.tcpConnectionsRefused == 0,
              "its handshake completes all the same, and nobody is counted refused");
    }

    // A flood of SYNs beside a connection that moves data takes nothing from it, answered or not.
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(32 + KvasirTcpTest::keySalt);
        auto* const one   = establish(stack, 40300, 1000);
        if(one == nullptr) {
            check(false, "one connection");
            return;
        }
        auto const flood = [&] {
            for(std::uint16_t port = 41000; port < 42000; ++port) {
                FuzzClock::advance(std::chrono::milliseconds{1});
                auto syn = segment(port, 1000, 0, tcp_flag::syn, 65535);
                deliver(stack, syn);
            }
        };
        auto const free = stack.tcp.arenaUsage().free;
        flood();
        check(stack.tcp.arenaUsage().free == free, "a thousand SYNs hold no block");
        std::vector<std::byte> taken(chunk.size());
        int                    moved = 0;
        for(std::uint32_t round = 0; round < 20; ++round) {
            flood();
            sends(stack, *one, 40300, round);
            if(one->receive(taken).size() == chunk.size() && one->send(taken) == chunk.size()) {
                ++moved;
            }
            link.tick();
            auto ack = segment(40300,
                               KvasirTcpTest::asPeerCounts(one->rcvNxt),
                               one->sndNxt.value(),
                               tcp_flag::ack,
                               65535);
            deliver(stack, ack);
        }
        check(moved == 20, "and the connection beside them echoes on");
    }

    // SYNs that wait hold no block, are answered in the order they came and as many as there are pairs for, and keep
    // nobody out there is a pair for.
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(30 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        auto const held = fillUp(stack);
        auto const free = stack.tcp.arenaUsage().free;
        // The last one's SYN that fillUp left waiting goes first.
        for(int i = 0; i < 100; ++i) { link.tick(); }
        link.last = {};
        for(std::uint16_t port = 41000; port < 42000; ++port) {
            auto syn = segment(port, 1000, 0, tcp_flag::syn, 65535);
            deliver(stack, syn);
        }
        check(!link.last.present && stack.tcp.arenaUsage().free == free
                && stack.tcp.backlog.pending() == stack.tcp.backlog.entries.size(),
              "a thousand SYNs that wait take no block, and are as many as the backlog holds");
        auto* const session = establish(stack, 40400, 1000, servicePort);
        if(session != nullptr) { sends(stack, *session, 40400, 0); }
        check(session != nullptr && hasRoom(*session),
              "beside them the service port's first is let in and answered");

        auto const answered = [&] {
            std::vector<std::uint16_t> ports;
            for(std::uint16_t port = 41000; port < 42000; ++port) {
                if(NetFuzz::halfOpenAck(stack, port)) { ports.push_back(port); }
            }
            return ports;
        };
        check(answered().empty(), "and none of them");
        goes(stack, *held.back());
        check(answered().size() == stack.tcp.backlog.pending() && answered().size() > 1,
              "one gone, all of them are: a SYN-ACK takes no block of the pair");
    }
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(31 + KvasirTcpTest::keySalt);
        auto const held   = fillUp(stack);
        for(std::uint16_t port = 41000; port < 41006; ++port) {
            FuzzClock::advance(std::chrono::milliseconds{1});
            auto syn = segment(port, 1000, 0, tcp_flag::syn, 65535);
            deliver(stack, syn);
        }
        check(stack.tcp.backlog.pending() == 7 && !NetFuzz::halfOpenAck(stack, 40311)
                && !NetFuzz::halfOpenAck(stack, 41000),
              "seven wait");
        link.answered.clear();
        goes(stack, *held.back());
        link.tick();
        // fillUp's own came first.
        std::vector<std::uint16_t> const came{40311, 41000, 41001, 41002, 41003, 41004, 41005};
        check(link.answered == came,
              "one gone, they are answered in the order they came, none a second time");
    }

    // The last free slot is for a client of the service port, whatever the arena holds.
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(33 + KvasirTcpTest::keySalt);
        std::vector<decltype(establish(stack, 0, 0))> held;
        for(std::uint16_t port = 40300; port < 40318; ++port) {
            held.push_back(establish(stack, port, 1000));
        }
        check(std::ranges::none_of(held, [](auto const* one) { return one == nullptr; }),
              "eighteen that say nothing, no service port");
        (void)stack.tcpListen(servicePort, PortClass::service);
        held.push_back(establish(stack, 40318, 1000));
        auto const refused = stack.host.stats.tcpConnectionsRefused;
        check(held.back() != nullptr && establish(stack, 40319, 1000) == nullptr
                && stack.host.stats.tcpConnectionsRefused == refused + 1,
              "once it listens a nineteenth is let in and no twentieth");
        check(stack.tcp.connect(peerIp, 80, FuzzClock::now()) == nullptr
                && stack.tcp.connect(peerIp, 80, FuzzClock::now(), PortClass::service) == nullptr,
              "nor an open of our own, of either class");
        auto* const service = establish(stack, 40400, 1000, servicePort);
        check(service != nullptr, "the service port's first has the last slot");
        if(service == nullptr || held.back() == nullptr) { return; }

        // Its slot goes with it, to the next that comes to that port only.
        goes(stack, *service);
        check(establish(stack, 40320, 1000) == nullptr
                && establish(stack, 40401, 1000, servicePort) != nullptr,
              "once that is gone it is the next one's of the service port, and no other's");
        // The first that comes free beside a service connection is kept as well.
        goes(stack, *held.back());
        held.pop_back();
        check(establish(stack, 40321, 1000) == nullptr,
              "beside a service connection one is kept too");

        // A slot in TIME-WAIT is one to have: another client is let in beside it, and it is the service port's then.
        auto* const last = findIn(stack, 40401);
        if(last == nullptr) {
            check(false, "the service connection");
            return;
        }
        last->close();
        for(int i = 0; i < 3; ++i) { link.tick(); }
        auto fin = segment(40401,
                           1001,
                           last->sndNxt.value(),
                           tcp_flag::ack | tcp_flag::fin,
                           65535,
                           {},
                           servicePort);
        deliver(stack, fin);
        stack.tcp.release(last);
        link.tick();
        check(last->state == TcpState::timeWait && establish(stack, 40322, 1000) != nullptr
                && establish(stack, 40323, 1000) == nullptr
                && establish(stack, 40402, 1000, servicePort) != nullptr,
              "closed and in TIME-WAIT it gives way to the next of that port, to no other");
    }

    // A service connection whose peer is gone keeps its slot until its FIN has been sent for the last time.
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(34 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        auto* const session = establish(stack, 40400, 1000, servicePort);
        std::size_t others  = 0;
        for(std::uint16_t port = 40300; port < 40320; ++port) {
            others += establish(stack, port, 1000) != nullptr ? 1U : 0U;
        }
        check(session != nullptr && others == 18, "a service connection and eighteen others");
        if(session == nullptr) { return; }
        stack.tcp.release(session);
        for(int i = 0; i < 3; ++i) { link.tick(); }
        check(session->state == TcpState::finWait1
                && establish(stack, 40401, 1000, servicePort) != nullptr,
              "let go of and its FIN not answered: the next client of the port is let in at once");
    }

    testTheOldServiceConnectionGivesWay();
    theFirstWindowHolds<DeviceSizing<2048>>(PortClass::service,
                                            false,
                                            "a service client's first window is taken whole");
    theFirstWindowHolds<DeviceSizing<1024>>(PortClass::service,
                                            false,
                                            "and where a segment takes two blocks");
    theFirstWindowHolds<DeviceSizing<2048>>(PortClass::service,
                                            true,
                                            "and of a second one beside it, which has no pair");
    theFirstWindowHolds<DeviceSizing<2048>>(PortClass::bulk, false, "and any other client's");
    theFirstOfTwoThatWaitIsToldAllItHas();
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>(
      {PortClass::bulk, PortClass::bulk},
      9,
      "two others, and one place is of a stopped connection",
      true);
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>(
      {PortClass::service, PortClass::bulk},
      9,
      "a service client, then another, and one place is of a stopped connection",
      true);
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>({PortClass::service, PortClass::service},
                                                  9,
                                                  "two service clients, every place taken");
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>(
      {PortClass::service, PortClass::bulk},
      9,
      "a service client, then another, every place taken");
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>(
      {PortClass::bulk, PortClass::service},
      9,
      "another, then a service client, every place taken");
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>(
      {PortClass::service, PortClass::service},
      2,
      "two service clients at once: each has what it was told, blocks of 2048");
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>(
      {PortClass::service, PortClass::bulk},
      2,
      "a service client, then another: each has what it was told, blocks of 2048");
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>(
      {PortClass::bulk, PortClass::service},
      2,
      "another, then a service client: each has what it was told, blocks of 2048");
    eachOfTwoHasWhatItWasTold<DeviceSizing<2048>>(
      {PortClass::bulk, PortClass::bulk},
      2,
      "two others: each has what it was told, blocks of 2048");
    eachOfTwoHasWhatItWasTold<DeviceSizing<1024>>(
      {PortClass::service, PortClass::service},
      2,
      "two service clients at once: each has what it was told, blocks of 1024");
    eachOfTwoHasWhatItWasTold<DeviceSizing<1024>>(
      {PortClass::service, PortClass::bulk},
      2,
      "a service client, then another: each has what it was told, blocks of 1024");
    eachOfTwoHasWhatItWasTold<DeviceSizing<1024>>(
      {PortClass::bulk, PortClass::service},
      2,
      "another, then a service client: each has what it was told, blocks of 1024");
    eachOfTwoHasWhatItWasTold<DeviceSizing<1024>>(
      {PortClass::bulk, PortClass::bulk},
      2,
      "two others: each has what it was told, blocks of 1024");

    // One past the places that was open and said nothing asks once the blocks are gone: it waits, and what comes free
    // is its before a ring that holds some grows.
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(26 + KvasirTcpTest::keySalt);
        std::vector<decltype(establish(stack, 0, 0))> held;
        for(std::uint16_t port = 40300; port < 40313; ++port) {
            held.push_back(establish(stack, port, 1000));
        }
        check(!std::ranges::contains(held, nullptr), "thirteen connections open");
        auto* const waiting = held.back();
        held.pop_back();
        for(auto* one : held) {
            for(std::uint32_t round = 0; round < 10; ++round) {
                sends(stack, *one, one->remotePort, round);
            }
        }
        check(stack.tcp.arenaUsage().free == 0, "twelve of them, read by nobody, hold every block");
        sends(stack, *waiting, waiting->remotePort, 0);
        check(waiting->available() == 0 && waiting->sendSpace() == 0,
              "the thirteenth asks and waits");

        auto const theirs = [&] {
            std::size_t blocks = 0;
            for(std::size_t i = 0; i < 8; ++i) { blocks += held[i]->arenaBlocksHeld(); }
            return blocks;
        };
        auto const before = theirs();
        goes(stack, *held[11]);
        goes(stack, *held[10]);
        for(std::size_t i = 0; i < 8; ++i) {
            for(std::uint32_t round = 0; round < 10; ++round) {
                sends(stack, *held[i], held[i]->remotePort, round);
            }
        }
        link.tick();
        check(stack.tcp.arenaUsage().free == 2 && theirs() == before,
              "two blocks come free, and no ring that holds some takes them");
        sends(stack, *waiting, waiting->remotePort, 0);
        check(hasRoom(*waiting), "the question sent again finds one, and its answer the other");
    }

    // The way in when something is wrong stays open: a pair of blocks is the service class's.
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(27 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        auto const held = fillUp(stack);
        check(held.size() == 9, "beside a service port the tenth that holds blocks is refused");

        auto const opened = [&](std::uint16_t port) {
            auto* const session = establish(stack, port, 1000, servicePort);
            if(session != nullptr) { sends(stack, *session, port, 0); }
            return session;
        };
        auto* const first = opened(40400);
        check(first != nullptr && hasRoom(*first),
              "the service port's first is let in and answered");
        check(opened(40401) == nullptr, "a second beside it is refused as any other");
        if(first == nullptr) { return; }
        goes(stack, *first);
        for(auto* one : held) {
            for(std::uint32_t round = 0; round < 10; ++round) {
                sends(stack, *one, one->remotePort, round);
            }
        }
        check(establish(stack, 40402, 1000) == nullptr, "the first gone, its pair is no other's");
        auto* const again = opened(40403);
        check(again != nullptr && hasRoom(*again), "but the next one's of the service port");
    }
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(28 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        int open = 0;
        for(std::uint16_t port = 40300; port < 40318; ++port) {
            if(establish(stack, port, 1000) != nullptr) { ++open; }
        }
        auto const asks = [&](std::uint16_t port) {
            auto* const session = establish(stack, port, 1000, servicePort);
            if(session != nullptr) { sends(stack, *session, port, 0); }
            return session;
        };
        auto* const first  = asks(40400);
        auto* const second = asks(40401);
        check(open == 18 && first != nullptr && hasRoom(*first) && second != nullptr
                && hasRoom(*second),
              "beside eighteen that say nothing two of the service port are let in and answered");
        if(first == nullptr || second == nullptr) { return; }
        check(first->holdsPair() && !second->holdsPair(), "the pair is the first one's");
        goes(stack, *first);
        link.tick();
        check(second->holdsPair(), "and once that is gone, the other's that is open");
    }
    // Beside a service port sixteen echoes at once, each with a full segment: nobody who takes the answers is refused or
    // waits longer than for the others' answers.
    {
        FuzzClock::reset();
        Link<Wired> link{};
        auto&       stack = link.stack;
        stack.host.secret = NetFuzz::testKey(29 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(servicePort, PortClass::service);
        std::vector<decltype(establish(stack, 0, 0))> open;
        for(std::uint16_t port = 40300; port < 40316; ++port) {
            if(auto* const one = establish(stack, port, 1000)) { open.push_back(one); }
        }
        check(open.size() == 16 && stack.host.stats.tcpArenaRefused == 0,
              "sixteen echoes open beside a service port");
        std::vector<std::uint32_t> answered(open.size());
        std::vector<std::byte>     taken(chunk.size());
        int                        passes = 0;
        for(; passes < 20
              && std::ranges::any_of(
                answered,
                [](auto n) { return n < 5; });
            ++passes)
        {
            // Every peer asks, again if its last question was dropped; then the application answers whom it can.
            for(std::size_t i = 0; i < open.size(); ++i) {
                sends(stack, *open[i], open[i]->remotePort, answered[i]);
            }
            for(std::size_t i = 0; i < open.size(); ++i) {
                auto& one = *open[i];
                if(one.available() != chunk.size() || one.sendSpace() < chunk.size()) { continue; }
                if(one.receive(taken).size() == chunk.size() && one.send(taken) == chunk.size()) {
                    ++answered[i];
                }
            }
            link.tick();
            for(auto* one : open) {
                auto ack = segment(one->remotePort,
                                   KvasirTcpTest::asPeerCounts(one->rcvNxt),
                                   one->sndNxt.value(),
                                   tcp_flag::ack,
                                   65535);
                deliver(stack, ack);
            }
        }
        check(passes < 20, "and each has its five answers");
    }
}

}   // namespace

int main() {
    // More clients than slots.
    UcLogShim::allow("tcp: connection pool full");
    std::printf("arena starvation tests\n");
    KvasirTcpTest::forEachPeerShift(everyCheck);

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

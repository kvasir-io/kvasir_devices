// Deterministic tests for the stack's defences against a hostile peer.
//
// Every test here describes an attack that works against a naive stack, and
// asserts that this one does not fall for it. They run against the real
// components with a manually advanced clock, so "the connection survived" is a
// statement about the state machine rather than about timing luck.
//
// The attacks covered:
//   * blind reset and blind SYN injection      (RFC 5961)
//   * initial sequence number prediction       (RFC 6528)
//   * SYN flooding out legitimate clients
//   * smurf amplification via broadcast ping   (RFC 1122 3.2.2.6)
//   * ICMP echo used as a packet amplifier     (RFC 4443 2.4(f))
//   * neighbour cache poisoning and eviction   (RFC 4861 7.2.5)
//   * source address spoofing (martians)

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <optional>
#include <set>
#include <span>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-62s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t serverPort = 8080;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};

MacAddress const peerMac{"02:00:00:00:00:02"};

std::vector<std::byte> segment(std::uint16_t              sport,
                               std::uint16_t              dport,
                               std::uint32_t              seq,
                               std::uint32_t              ack,
                               std::uint8_t               flags,
                               std::uint16_t              window,
                               std::span<std::byte const> payload = {}) {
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

// Hand a TCP segment straight to the engine, with a valid checksum (the engine
// validates it, so a test segment without one is silently ignored).
template<typename Stack>
void deliver(Stack&                  stack,
             std::vector<std::byte>& seg,
             Ipv4Address             from = peerIp) {
    IpAddr const src{from};
    IpAddr const dst{ourIp};
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    std::span<std::byte> const view{seg.data(), seg.size()};
    storeBigEndian<std::uint16_t>(
      seg,
      16,
      l4ChecksumIp(src, dst, std::to_underlying(IpProto::tcp), std::span<std::byte const>{view}));
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view}, FuzzClock::now());
}

// The engine's own lookup is private; tests scan the public connection table.
template<typename Stack>
auto* findConn(Stack&        stack,
               std::uint16_t remotePort) {
    for(auto& c : stack.tcp.conns) {
        if(c.state != TcpState::closed && c.remotePort == remotePort && c.localPort == serverPort) {
            return &c;
        }
    }
    return static_cast<decltype(&stack.tcp.conns[0])>(nullptr);
}

// Drive a full three-way handshake and return the resulting connection.
template<typename Stack>
auto* establish(Stack&        stack,
                std::uint16_t sport,
                std::uint32_t peerIss = 1000) {
    auto syn = segment(sport, serverPort, peerIss, 0, tcp_flag::syn, 4096);
    deliver(stack, syn);
    auto const next = NetFuzz::halfOpenAck(stack, sport);
    if(next) {
        auto ack = segment(sport, serverPort, peerIss + 1, *next, tcp_flag::ack, 4096);
        deliver(stack, ack);
    }
    return findConn(stack, sport);
}

// A minimal IPv4 frame carrying an ICMP echo request, as it would arrive from
// the wire (Ethernet + IP + ICMP), so the destination-address checks apply.
std::vector<std::byte> icmpEchoFrame(MacAddress  dstMac,
                                     Ipv4Address srcIp,
                                     Ipv4Address dstIp,
                                     std::size_t payloadBytes = 8) {
    std::size_t const      icmpLen = 8 + payloadBytes;
    std::vector<std::byte> f(14 + 20 + icmpLen, std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f}, dstMac, peerMac, EtherType::ipv4);

    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + icmpLen));
    ip[8] = std::byte{64};   // TTL
    ip[9] = static_cast<std::byte>(std::to_underlying(IpProto::icmp));
    std::ranges::copy(srcIp.octets, ip.subspan(12).begin());
    std::ranges::copy(dstIp.octets, ip.subspan(16).begin());
    storeBigEndian<std::uint16_t>(ip, 10, 0);
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));

    auto const icmp = ip.subspan(20);
    icmp[0]         = std::byte{8};   // echo request
    storeBigEndian<std::uint16_t>(icmp, 2, 0);
    storeBigEndian<std::uint16_t>(icmp,
                                  2,
                                  ipChecksum(std::span<std::byte const>{icmp.first(icmpLen)}));
    return f;
}

// An ARP packet as it arrives on the wire.
std::vector<std::byte> arpFrame(std::uint16_t oper,
                                MacAddress    senderMac,
                                Ipv4Address   senderIp,
                                Ipv4Address   targetIp,
                                MacAddress    dstMac = "ff:ff:ff:ff:ff:ff"_mac) {
    std::vector<std::byte> f(14 + 28, std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f}, dstMac, senderMac, EtherType::arp);
    auto const a = std::span{f}.subspan(14);
    storeBigEndian<std::uint16_t>(a, 0, 1);        // Ethernet
    storeBigEndian<std::uint16_t>(a, 2, 0x0800);   // IPv4
    a[4] = std::byte{6};
    a[5] = std::byte{4};
    storeBigEndian<std::uint16_t>(a, 6, oper);
    std::ranges::copy(senderMac.octets, a.subspan(8).begin());
    std::ranges::copy(senderIp.octets, a.subspan(14).begin());
    std::ranges::copy(targetIp.octets, a.subspan(24).begin());
    return f;
}

Ipv4Address nthIp(int n) {
    Ipv4Address a{"192.0.2.100"};
    a.octets[3] = static_cast<std::byte>(100 + (n % 120));
    return a;
}

MacAddress nthMac(int n) {
    MacAddress m{"02:11:22:33:44:00"};
    m.octets[5] = static_cast<std::byte>(n & 0xff);
    return m;
}

// An IPv6 frame carrying an ICMPv6 message, as it arrives from the wire.
std::vector<std::byte> icmpv6Frame(MacAddress                 dstMac,
                                   Ipv6Address                src,
                                   Ipv6Address                dst,
                                   std::span<std::byte const> icmp,
                                   std::uint8_t               hopLimit = 255) {
    std::vector<std::byte> f(14 + 40 + icmp.size(), std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f}, dstMac, peerMac, EtherType::ipv6);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x60};
    storeBigEndian<std::uint16_t>(ip, 4, static_cast<std::uint16_t>(icmp.size()));
    ip[6] = std::byte{58};   // ICMPv6
    ip[7] = static_cast<std::byte>(hopLimit);
    std::ranges::copy(src.bytes, ip.subspan(8).begin());
    std::ranges::copy(dst.bytes, ip.subspan(24).begin());
    std::ranges::copy(icmp, ip.subspan(40).begin());
    auto const body = ip.subspan(40);
    storeBigEndian<std::uint16_t>(body, 2, 0);
    storeBigEndian<std::uint16_t>(
      body,
      2,
      l4ChecksumV6(src, dst, 58, std::span<std::byte const>{body.first(icmp.size())}));
    return f;
}

// A Neighbor Solicitation for `target`, with the sender's link-layer address as the Source Link-Layer Address option
// (RFC 4861 section 4.6.1, type 1) when given - the only place a solicitation teaches the cache it (section 7.2.3).
std::vector<std::byte> neighborSolicit(Ipv6Address               target,
                                       std::optional<MacAddress> option = std::nullopt) {
    std::vector<std::byte> ns(option ? 32 : 24, std::byte{0});
    ns[0] = std::byte{135};   // Neighbor Solicitation
    std::ranges::copy(target.bytes, ns.begin() + 8);
    if(option) {
        ns[24] = std::byte{1};
        ns[25] = std::byte{1};
        std::ranges::copy(option->octets, ns.begin() + 26);
    }
    return ns;
}

std::vector<std::byte> echoRequestV6() {
    std::vector<std::byte> e(16, std::byte{0});
    e[0] = std::byte{128};   // Echo Request
    storeBigEndian<std::uint16_t>(e, 4, 0x1234);
    return e;
}

// Every check of this suite; main() runs it once for each place the peer's sequence numbers may lie.
void everyCheck() {
    // ------------------------------------------------ initial sequence numbers
    // A stack whose ISN is a plain function of the clock leaks its entire
    // sequence schedule to anyone who opens one connection to it. RFC 6528
    // requires the 4-tuple and a secret to take part.
    {
        IsnGenerator const g{
          SecretKey{.k0 = 0x0123456789abcdefULL, .k1 = 0x0f1e2d3c4b5a6978ULL}
        };
        IpAddr const local{ourIp};

        auto const base = g.generate(local,
                                     serverPort,
                                     IpAddr{peerIp},
                                     40000,
                                     std::chrono::microseconds{1'000'000});

        check(
          g.generate(local, serverPort, IpAddr{peerIp}, 40001, std::chrono::microseconds{1'000'000})
            != base,
          "a different remote port yields a different ISN");
        check(g.generate(local,
                         serverPort,
                         IpAddr{Ipv4Address{"192.0.2.61"}},
                         40000,
                         std::chrono::microseconds{1'000'000})
                != base,
              "a different remote address yields a different ISN");
        check(g.generate(local, 8081, IpAddr{peerIp}, 40000, std::chrono::microseconds{1'000'000})
                != base,
              "a different local port yields a different ISN");
        check(
          IsnGenerator{
            SecretKey{.k0 = 0xdeadbeefULL, .k1 = 0x0f1e2d3c4b5a6978ULL}
        }
              .generate(local,
                        serverPort,
                        IpAddr{peerIp},
                        40000,
                        std::chrono::microseconds{1'000'000})
            != base,
          "a different secret yields a different ISN");
        check(
          g.generate(local, serverPort, IpAddr{peerIp}, 40000, std::chrono::microseconds{1'000'000})
            == base,
          "generation is deterministic for a fixed tuple, time and secret");

        // The attack this defeats: observe ISNs from ports you *can* connect
        // to, then predict the one for a port you cannot. With the tuple in
        // the hash, the observed values carry no usable signal - so the
        // differences between neighbouring ports must not be constant, which
        // is exactly what a counter or a clock multiple would produce.
        std::set<std::uint32_t> deltas;
        std::uint32_t           prev = g.generate(local,
                                                  serverPort,
                                                  IpAddr{peerIp},
                                                  40000,
                                                  std::chrono::microseconds{1'000'000});
        for(std::uint16_t port = 40001; port < 40020; ++port) {
            auto const isn = g.generate(local,
                                        serverPort,
                                        IpAddr{peerIp},
                                        port,
                                        std::chrono::microseconds{1'000'000});
            deltas.insert(isn - prev);
            prev = isn;
        }
        check(deltas.size() > 15, "ISNs of neighbouring ports are not a fixed stride apart");

        // Time still advances the sequence space (the M term), so an old
        // incarnation of the same connection cannot be confused with a new one.
        check(
          g.generate(local, serverPort, IpAddr{peerIp}, 40000, std::chrono::microseconds{5'000'000})
            != base,
          "the same tuple at a later time yields a different ISN");
    }

    // ------------------------------------------------------- blind reset (RST)
    // One forged RST is the cheapest way to kill somebody else's connection.
    // RFC 5961 makes the attacker guess one exact sequence number instead of
    // any of the ~65000 in the window.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(0xa5a5a5a5a5a5a5a5ULL + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const* c = establish(stack, 40000);
        check(c != nullptr && c->state == TcpState::established, "connection established");

        auto const rcvNxt = c->rcvNxt;

        // Far outside the window: ignored completely, not even a reply.
        auto const beforeFar = link.transmitted;
        auto       far       = segment(40000,
                                       serverPort,
                                       KvasirTcpTest::asPeerCounts(rcvNxt + 500000),
                                       0,
                                       tcp_flag::rst,
                                       4096);
        deliver(stack, far);
        check(c->state == TcpState::established,
              "an out-of-window RST does not kill the connection");
        check(link.transmitted == beforeFar, "an out-of-window RST is answered with silence");

        // In the window but not where we are: challenged, not obeyed.
        auto const beforeNear = link.transmitted;
        auto       near       = segment(40000,
                                        serverPort,
                                        KvasirTcpTest::asPeerCounts(rcvNxt + 10),
                                        0,
                                        tcp_flag::rst,
                                        4096);
        deliver(stack, near);
        check(c->state == TcpState::established,
              "an in-window RST at the wrong sequence does not kill the connection");
        check(link.transmitted == beforeNear + 1, "an in-window RST earns a challenge ACK");

        // Exactly where we are: a real reset from a real peer.
        auto exact
          = segment(40000, serverPort, KvasirTcpTest::asPeerCounts(rcvNxt), 0, tcp_flag::rst, 4096);
        deliver(stack, exact);
        check(c->state == TcpState::closed, "an RST at exactly rcv_nxt does reset the connection");
    }

    // -------------------------------------------------------- blind SYN inject
    // RFC 5961 section 4: a SYN on an established connection must not tear it
    // down, or the attacker gets the same kill for even less work than a RST.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(1 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const* c = establish(stack, 40001);
        check(c != nullptr && c->state == TcpState::established, "connection established");

        auto const before = link.transmitted;
        auto       syn    = segment(40001,
                                    serverPort,
                                    KvasirTcpTest::asPeerCounts(c->rcvNxt + 7),
                                    0,
                                    tcp_flag::syn,
                                    4096);
        deliver(stack, syn);
        check(c->state == TcpState::established,
              "a SYN on an established connection is not obeyed");
        check(link.transmitted == before + 1,
              "a SYN on an established connection earns a challenge ACK");
    }

    // ------------------------------------------------- challenge ACK is capped
    // The challenge itself is a reply an attacker can trigger at will, so it
    // must not become the amplifier (RFC 5961 section 7): one a connection each
    // tcpOutOfWindowAckInterval. Never one budget for the stack - that is a side
    // channel between connections (test_tcp_side_channel).
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(2 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const* c = establish(stack, 40002);
        check(c != nullptr, "connection established");

        auto const before = link.transmitted;
        int const  forged = 200;
        for(int i = 0; i < forged; ++i) {
            auto rst
              = segment(40002,
                        serverPort,
                        KvasirTcpTest::asPeerCounts(c->rcvNxt + 10 + static_cast<std::uint32_t>(i)),
                        0,
                        tcp_flag::rst,
                        4096);
            deliver(stack, rst);
        }
        auto const replies = link.transmitted - before;
        check(c->state == TcpState::established, "the connection survives a storm of forged RSTs");
        check(replies == 1, "a storm of forged RSTs in one instant draws one challenge ACK");
        check(replies < static_cast<std::size_t>(forged) / 4,
              "the device does not answer a forged-RST flood packet for packet");
    }

    // ------------------------------------------------ SYN flood vs real client
    // Filling the pool with half-open connections must not lock out a client
    // that completes its handshake. Without eviction the flood wins for as
    // long as the SYN-ACK retransmissions run. A half-open younger than the
    // shortest retransmission timeout is not taken over (TcpBacklog::take), so
    // the client gets through a flood slower than one SYN per backlog entry in
    // that time; a faster one keeps it out.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(3 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const every
          = std::chrono::duration_cast<std::chrono::milliseconds>(FuzzTraits::tcpRtoMin)
            / FuzzTraits::tcpBacklog
          + std::chrono::milliseconds{1};
        for(std::size_t i = 0; i < FuzzTraits::tcpBacklog * 3; ++i) {
            auto syn = segment(static_cast<std::uint16_t>(50000 + i),
                               serverPort,
                               7000,
                               0,
                               tcp_flag::syn,
                               4096);
            deliver(stack, syn);
            FuzzClock::advance(every);
        }
        check(stack.host.stats.tcpSynsBacklogFull == 0,
              "a flood that slow finds an entry to take every time");

        // No waiting, no timeouts: a real client arrives while the flood is
        // still in flight and must still get through.
        auto const* c = establish(stack, 41000, 9000);
        check(c != nullptr && c->state == TcpState::established,
              "a real client completes its handshake during a SYN flood");

        // And the application can still reach it - the eviction must produce a
        // usable connection, not just a slot that looks taken.
        check(stack.tcp.accept(serverPort) != nullptr, "the evicted-into connection is acceptable");
    }

    // ------------------------------------------------ established survives too
    // Eviction must take half-open connections only - never a live session.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(4 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const* live = establish(stack, 42000);
        check(live != nullptr && live->state == TcpState::established, "a session is up");

        for(std::size_t i = 0; i < FuzzTraits::tcpConnections * 4; ++i) {
            auto syn = segment(static_cast<std::uint16_t>(52000 + i),
                               serverPort,
                               7000,
                               0,
                               tcp_flag::syn,
                               4096);
            deliver(stack, syn);
            FuzzClock::advance(std::chrono::milliseconds{1});
        }
        check(live->state == TcpState::established,
              "an established session is never evicted to make room for a SYN");
    }

    // -------------------------------------------- the listen backlog (S8)
    // footprint() charges 88 bytes per entry (NetTraits.hpp): the record with
    // three 8-byte time_points (opened, the SYN-ACK's deadline, the last
    // challenge ACK), as on the boards.
    static_assert(sizeof(TcpHalfOpen<FuzzClock>) == 88);
    // A half-open is a record in the listen backlog (TcpBacklog.hpp), not a
    // connection slot. Before, every SYN took a slot - a flood held all the
    // free ones, recycling them among its own half-opens.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(7 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        std::size_t const backlog = FuzzTraits::tcpBacklog;
        std::size_t const flood   = backlog * 3;
        for(std::size_t i = 0; i < flood; ++i) {
            auto syn = segment(static_cast<std::uint16_t>(53000 + i),
                               serverPort,
                               7000,
                               0,
                               tcp_flag::syn,
                               4096);
            deliver(stack, syn);
            FuzzClock::advance(std::chrono::milliseconds{1});
        }
        std::size_t taken = 0;
        for(auto const& c : stack.tcp.conns) {
            if(c.used || c.state != TcpState::closed) { ++taken; }
        }
        check(taken == 0, "a SYN flood takes no connection slot");
        check(stack.tcp.backlog.pending() == backlog, "it fills the listen backlog, and only that");
        // A SYN every millisecond: every half-open is younger than the shortest retransmission timeout, and its ACK
        // may be on the way. Taken over, that handshake's ACK would find nothing and draw a reset.
        check(stack.host.stats.tcpHalfOpenRecycled == 0
                && stack.host.stats.tcpSynsBacklogFull == flood - backlog,
              "a SYN that does not fit among half-opens that young is dropped and counted");
        check(NetFuzz::halfOpenAck(stack, 53000)
                && !NetFuzz::halfOpenAck(stack, static_cast<std::uint16_t>(53000 + flood - 1)),
              "the oldest stayed, the newest was dropped");
        FuzzClock::advance(FuzzTraits::tcpRtoMin - std::chrono::milliseconds{flood});
        auto late = segment(52000, serverPort, 7000, 0, tcp_flag::syn, 4096);
        deliver(stack, late);
        check(stack.host.stats.tcpHalfOpenRecycled == 1 && !NetFuzz::halfOpenAck(stack, 53000)
                && NetFuzz::halfOpenAck(stack, 52000) && NetFuzz::halfOpenAck(stack, 53001),
              "the shortest retransmission timeout after the oldest came, a SYN takes its place - "
              "only its");
        check(stack.tcp.connect(IpAddr{peerIp}, 9999, FuzzClock::now()) != nullptr,
              "the application's own connect() finds the pool untouched");
    }

    // ----------------------------- a SYN-ACK sent again keeps its half-open
    // "Younger than the shortest retransmission timeout" counts from the half-open's last SYN-ACK, not from its SYN
    // (TcpBacklog::take): the SYN-ACK repeated for the peer's repeated SYN - its first one lost - has its ACK on the
    // way as a first one does. Taken over by a newer SYN for having come first, that ACK, and the data of the peer
    // it established, found nothing and drew a reset: the peer's connection was gone. Sixteen connections opened at
    // once over a lossy wire lost one so in 4 of 30 runs (test_sim_tcp, 'small writes, burst', loss 5 %).
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(9 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        std::size_t const backlog = FuzzTraits::tcpBacklog;
        for(std::size_t i = 0; i < backlog; ++i) {
            auto syn = segment(static_cast<std::uint16_t>(54000 + i),
                               serverPort,
                               7000,
                               0,
                               tcp_flag::syn,
                               4096);
            deliver(stack, syn);
            FuzzClock::advance(std::chrono::milliseconds{1});
        }
        // Past the shortest retransmission timeout for every one of them, before the first SYN-ACK's own timer.
        FuzzClock::advance(FuzzTraits::tcpRtoMin * 2);
        static_assert(FuzzTraits::tcpRtoMin * 2 + std::chrono::milliseconds{8}
                      < FuzzTraits::tcpRtoStart);
        auto again = segment(54000, serverPort, 7000, 0, tcp_flag::syn, 4096);
        deliver(stack, again);
        check(stack.host.stats.tcpSynAcksRepeated == 1,
              "the first handshake's SYN, repeated, draws its SYN-ACK again");
        auto newer = segment(55000, serverPort, 7000, 0, tcp_flag::syn, 4096);
        deliver(stack, newer);
        check(
          stack.host.stats.tcpHalfOpenRecycled == 1 && NetFuzz::halfOpenAck(stack, 54000)
            && !NetFuzz::halfOpenAck(stack, 54001) && NetFuzz::halfOpenAck(stack, 55000),
          "a newer SYN takes the place of the half-open whose SYN-ACK left longest ago, not of the "
          "one just answered again");

        // Every half-open's timer has sent its SYN-ACK again just now: each has an ACK on the way, however old its
        // SYN, so a newer SYN finds the backlog full - until the shortest retransmission timeout has passed.
        FuzzClock::advance(FuzzTraits::tcpRtoStart);
        stack.tcp.service(FuzzClock::now());
        auto const recycled = stack.host.stats.tcpHalfOpenRecycled;
        auto const full     = stack.host.stats.tcpSynsBacklogFull;
        auto       later    = segment(55001, serverPort, 7000, 0, tcp_flag::syn, 4096);
        deliver(stack, later);
        check(stack.host.stats.tcpHalfOpenRecycled == recycled
                && stack.host.stats.tcpSynsBacklogFull == full + 1
                && !NetFuzz::halfOpenAck(stack, 55001),
              "every SYN-ACK just sent again by its timer: a newer SYN is refused, the oldest SYN "
              "kept");
        FuzzClock::advance(FuzzTraits::tcpRtoMin);
        deliver(stack, later);
        check(stack.host.stats.tcpHalfOpenRecycled == recycled + 1
                && NetFuzz::halfOpenAck(stack, 55001),
              "the shortest retransmission timeout later it takes a place");
    }

    // ------------------------------- a handshake completing into a full pool
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(8 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        std::vector<decltype(stack.tcp.conns.data())> held;
        for(std::size_t i = 0; i < FuzzTraits::tcpConnections; ++i) {
            (void)establish(stack, static_cast<std::uint16_t>(54000 + i));
            held.push_back(stack.tcp.accept(serverPort));
        }
        bool const full
          = std::ranges::all_of(stack.tcp.conns, [](auto const& c) { return c.used; });
        check(full, "every connection slot is held by an accepted connection");

        auto const sent = link.transmitted;
        auto       syn  = segment(43000, serverPort, 8000, 0, tcp_flag::syn, 4096);
        deliver(stack, syn);
        auto const next = NetFuzz::halfOpenAck(stack, 43000);
        check(next.has_value() && link.transmitted == sent + 1,
              "a SYN to a full pool is still answered, from the backlog");

        // The refusal is said (Tcp::reportPoolFull) in this case only: taken below, a line no test expected
        // before it would be taken with it, and the same line in another case fails the program (the log gate).
        check(UcLogShim::unexpected() == 0,
              "before the refusal, no warning or error line no test expected");
        auto const refused = stack.host.stats.tcpConnectionsRefused;
        auto       ack = segment(43000, serverPort, 8001, next.value_or(0), tcp_flag::ack, 4096);
        deliver(stack, ack);
        check(stack.host.stats.tcpConnectionsRefused == refused + 1
                && NetFuzz::halfOpenAck(stack, 43000).has_value(),
              "its ACK finds no slot: counted, and the half-open is kept");
        check(UcLogShim::taken("tcp: connection pool full") == 1, "and the full pool said once");

        // One of the held connections ends and its application lets go.
        auto* gone = held.front();
        auto  rst  = segment(gone->remotePort,
                             serverPort,
                             KvasirTcpTest::asPeerCounts(gone->rcvNxt),
                             0,
                             tcp_flag::rst,
                             0);
        deliver(stack, rst);
        stack.tcp.release(gone);
        stack.tcp.service(FuzzClock::now());

        deliver(stack, ack);   // the peer's next ACK
        auto const* c = findConn(stack, 43000);
        check(c != nullptr && c->state == TcpState::established
                && !NetFuzz::halfOpenAck(stack, 43000),
              "once a slot is free, the peer's next ACK completes the handshake");
    }

    // -------------------------------------------------------------- smurf ping
    // An echo request sent to a broadcast address, with the source forged to
    // name a victim, makes every host on the subnet answer that victim at once.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto const&       stack = link.stack;

        auto const beforeUnicast = link.transmitted;
        auto       unicast       = icmpEchoFrame(stack.host.mac, peerIp, ourIp);
        link.receive(std::span<std::byte>{unicast});
        check(link.transmitted == beforeUnicast + 1, "a unicast ping is answered");

        auto const beforeBcast = link.transmitted;
        auto bcast = icmpEchoFrame("ff:ff:ff:ff:ff:ff"_mac, peerIp, Ipv4Address{"192.0.2.255"});
        link.receive(std::span<std::byte>{bcast});
        check(link.transmitted == beforeBcast,
              "a ping to the subnet broadcast address is not answered");

        auto const beforeAll = link.transmitted;
        auto all = icmpEchoFrame("ff:ff:ff:ff:ff:ff"_mac, peerIp, Ipv4Address{"255.255.255.255"});
        link.receive(std::span<std::byte>{all});
        check(link.transmitted == beforeAll,
              "a ping to the all-hosts broadcast address is not answered");
        check(link.stack.host.stats.icmpEchoBroadcastIgnored == 2, "and both are counted");
    }

    // ------------------------------------------------------ ping as amplifier
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto const&       stack = link.stack;

        auto const before = link.transmitted;
        for(int i = 0; i < 500; ++i) {
            auto f = icmpEchoFrame(stack.host.mac, peerIp, ourIp);
            link.receive(std::span<std::byte>{f});
        }
        auto const replies = link.transmitted - before;
        check(replies <= FuzzTraits::icmpReplyRate.count,
              "echo replies stay within the configured per-second budget");
        check(replies > 0, "the budget does not silence ping altogether");
    }

    // --------------------------------------------------------- spoofed sources
    // A packet claiming to come from our own address is either a loop or an
    // attack; either way nothing good comes of answering it.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto const&       stack = link.stack;

        auto const before = link.transmitted;
        auto       spoof  = icmpEchoFrame(stack.host.mac, ourIp, ourIp);
        link.receive(std::span<std::byte>{spoof});
        check(link.transmitted == before, "a packet sourced from our own address is dropped");

        auto loopback = icmpEchoFrame(stack.host.mac, Ipv4Address{"127.0.0.1"}, ourIp);
        link.receive(std::span<std::byte>{loopback});
        check(link.transmitted == before, "a packet sourced from 127.0.0.0/8 is dropped");

        auto mcastSrc = icmpEchoFrame(stack.host.mac, Ipv4Address{"224.0.0.9"}, ourIp);
        link.receive(std::span<std::byte>{mcastSrc});
        check(link.transmitted == before, "a packet with a multicast source address is dropped");

        // RFC 1122 section 3.2.1.3 (e): the directed broadcast address of the subnet "MUST NOT be used as a source
        // address". An echo request from it was answered - to every station of the link.
        auto const martians = stack.host.stats.framesDroppedMartian;
        auto       bcastSrc = icmpEchoFrame(stack.host.mac, Ipv4Address{"192.0.2.255"}, ourIp);
        link.receive(std::span<std::byte>{bcastSrc});
        check(link.transmitted == before && stack.host.stats.framesDroppedMartian == martians + 1,
              "a packet sourced from the subnet's broadcast address is dropped, and counted");
    }
    {
        // RFC 3021 section 2.1: with a 31-bit mask both addresses "MUST be interpreted as host addresses" - the
        // one whose host bit is set is the other end of the link, not a broadcast address.
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        link.stack.host.subnet = "255.255.255.254"_subnet_mask;
        auto other = icmpEchoFrame(link.stack.host.mac, Ipv4Address{"192.0.2.51"}, ourIp);
        link.receive(std::span<std::byte>{other});
        check(link.transmitted > 0 && link.stack.host.stats.framesDroppedMartian == 0,
              "on a 31-bit subnet the other address is a host: its packet is taken");
    }

    // ------------------------------------------------------ ARP cache poisoning
    // RFC 4861's rule for NDP, applied to ARP: an announcement nobody asked for
    // may refresh what we know, but may not claim a cache slot of its own.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto const&       stack = link.stack;

        // A gratuitous reply for an address we have never heard of.
        auto gratuitous = arpFrame(2, peerMac, peerIp, ourIp);
        link.receive(std::span<std::byte>{gratuitous});
        check(!stack.arp.lookup(peerIp).has_value(),
              "an unsolicited ARP reply does not create a cache entry");

        // A request addressed to us is a different matter: we are about to
        // answer it and will want their MAC.
        auto request = arpFrame(1, peerMac, peerIp, ourIp);
        link.receive(std::span<std::byte>{request});
        check(stack.arp.lookup(peerIp).has_value(),
              "an ARP request addressed to us does create a cache entry");

        // And once we know a peer, an unsolicited reply must NOT be able to
        // move it to a different MAC: that single packet is the whole ARP
        // spoofing attack, redirecting everything we send to that peer.
        MacAddress const attacker{"02:00:00:00:00:99"_mac};
        auto             hijack = arpFrame(2, attacker, peerIp, ourIp);
        link.receive(std::span<std::byte>{hijack});
        auto const got = stack.arp.lookup(peerIp);
        check(got.has_value() && *got == peerMac,
              "an unsolicited ARP reply cannot redirect a neighbour we already know");

        // ---- somebody else using OUR address (RFC 5227) --------------------
        //
        // IPv6 has had Duplicate Address Detection since SLAAC landed and IPv4
        // had nothing, so a duplicate address produced no signal at all - just
        // two hosts answering every request and each one's stack resetting the
        // other's connections, which reads as a flaky link rather than a
        // configuration fault.
        {
            FuzzClock::reset();
            NetFuzz::NullLink clashLink{};
            auto const&       clashStack = clashLink.stack;
            MacAddress const  intruder{"02:00:00:00:00:77"_mac};

            auto const conflictsBefore = clashStack.host.stats.ipv4AddressConflicts;
            auto const sentBefore      = clashLink.transmitted;
            // Each announcement goes with a line (Arp.hpp), in this case only: taken below (the log gate).
            check(UcLogShim::unexpected() == 0,
                  "before the conflict, no warning or error line no test expected");

            // A gratuitous announcement for the address we are using.
            auto clash = arpFrame(1, intruder, ourIp, ourIp);
            clashLink.receive(std::span<std::byte>{clash});

            check(clashStack.host.stats.ipv4AddressConflicts == conflictsBefore + 1,
                  "another host claiming our IPv4 address is counted");
            check(clashLink.transmitted == sentBefore + 1,
                  "and answered with one defensive announcement");
            // The intruder must NOT end up in the cache against our own
            // address: doing so would send our own traffic to them.
            check(!clashStack.arp.lookup(ourIp).has_value(),
                  "the intruder does not earn a cache entry for our address");

            // Rate limited. Answering every conflicting ARP is how two hosts
            // saturate a link arguing with each other.
            auto const afterFirst = clashLink.transmitted;
            for(int i = 0; i < 5; ++i) {
                auto again = arpFrame(1, intruder, ourIp, ourIp);
                clashLink.receive(std::span<std::byte>{again});
            }
            check(clashLink.transmitted == afterFirst,
                  "a burst of conflicts earns no further announcements");
            check(clashStack.host.stats.ipv4AddressConflicts == conflictsBefore + 6,
                  "but every one of them is still counted");

            // Past DEFEND_INTERVAL it may speak again.
            FuzzClock::advance(std::chrono::seconds{11});
            auto later = arpFrame(1, intruder, ourIp, ourIp);
            clashLink.receive(std::span<std::byte>{later});
            check(clashLink.transmitted == afterFirst + 1,
                  "once the defend interval has passed it announces again");
            check(UcLogShim::taken("arp: {} is also claimed by {}") == 2,
                  "each of the two announcements said, the conflicts held back not");
        }

        // ---- and silence for everybody else's addresses --------------------
        {
            FuzzClock::reset();
            NetFuzz::NullLink quietLink{};

            auto const before = quietLink.transmitted;
            // A request for an address that is not ours. RFC 826 leaves this
            // implicit; answering it would make the device a liar on every
            // link it joins.
            auto foreign = arpFrame(1, peerMac, peerIp, "203.0.113.99"_ip);
            quietLink.receive(std::span<std::byte>{foreign});
            check(quietLink.transmitted == before,
                  "an ARP request for somebody else's address is not answered");
        }

        // The same announcement repeating what we already believe is harmless
        // and keeps the entry alive.
        auto refresh = arpFrame(2, peerMac, peerIp, ourIp);
        link.receive(std::span<std::byte>{refresh});
        auto const still = stack.arp.lookup(peerIp);
        check(still.has_value() && *still == peerMac,
              "an announcement repeating the known MAC refreshes the entry");
    }

    // ----------------------------------------------------- ARP cache eviction
    // The denial of service that the creation rule actually prevents: flood the
    // cache with addresses nobody is talking to and the real neighbours fall
    // out of it.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto const&       stack = link.stack;

        auto request = arpFrame(1, peerMac, peerIp, ourIp);
        link.receive(std::span<std::byte>{request});
        check(stack.arp.lookup(peerIp).has_value(), "the real neighbour is known");

        for(int i = 0; i < 400; ++i) {
            auto flood = arpFrame(2, nthMac(i), nthIp(i), ourIp);
            link.receive(std::span<std::byte>{flood});
        }
        check(stack.arp.lookup(peerIp).has_value(),
              "a flood of unsolicited ARP replies does not evict the real neighbour");
    }

    // ------------------------------------------------------ silent-peer hold
    // An established connection has no natural timeout, so a peer that
    // completes a handshake and then says nothing keeps its slot indefinitely.
    // A handful of those is the entire attack.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(5 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        for(std::size_t i = 0; i < FuzzTraits::tcpConnections; ++i) {
            auto const* c = establish(stack,
                                      static_cast<std::uint16_t>(43000 + i),
                                      2000 + static_cast<std::uint32_t>(i) * 100);
            check(c != nullptr && c->state == TcpState::established,
                  "a silent peer's connection is established");
        }

        // Nothing is ever heard from any of them again.
        auto const idle = FuzzTraits::tcpKeepaliveIdle;
        auto const step = FuzzTraits::tcpKeepaliveInterval;
        link.tick(idle + step);
        std::size_t probed = 0;
        for(auto const& c : stack.tcp.conns) {
            if(c.keepalives > 0) { ++probed; }
        }
        check(probed == FuzzTraits::tcpConnections,
              "every idle connection is probed once the idle time passes");

        for(int i = 0; i < FuzzTraits::tcpKeepaliveProbes + 2; ++i) { link.tick(step); }

        std::size_t stillHeld = 0;
        for(auto const& c : stack.tcp.conns) {
            if(c.state != TcpState::closed) { ++stillHeld; }
        }
        check(stillHeld == 0, "connections to a peer that stopped answering are given up on");

        // And a peer that *does* answer keeps its connection.
        FuzzClock::reset();
        NetFuzz::NullLink link2{};
        auto&             stack2 = link2.stack;
        stack2.host.secret       = NetFuzz::testKey(6 + KvasirTcpTest::keySalt);
        (void)stack2.tcpListen(serverPort);
        stack2.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto const* alive = establish(stack2, 44000);
        check(alive != nullptr, "a responsive peer connects");
        for(int round = 0; round < 6; ++round) {
            link2.tick(idle / 2);
            auto ack = segment(44000,
                               serverPort,
                               KvasirTcpTest::asPeerCounts(alive->rcvNxt),
                               alive->sndNxt.value(),
                               tcp_flag::ack,
                               4096);
            deliver(stack2, ack);
        }
        check(alive->state == TcpState::established,
              "a connection that keeps answering is never given up on");
    }

    // -------------------------------------------------- NDP from off the link
    // RFC 4861 requires every Neighbor Discovery message to arrive with a hop
    // limit of 255. Routers decrement, so a packet that still reads 255 cannot
    // have been forwarded - it is the only evidence available that the sender
    // is on our link. Nothing else in NDP is authenticated, so without this
    // check an attacker anywhere on the internet can pose as a neighbour.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto const&       stack = link.stack;

        Ipv6Address const ours = stack.host.v6LinkLocal;
        Ipv6Address const peer{"fe80::200:ff:fe00:2"};

        auto const ns = neighborSolicit(ours, peerMac);

        auto const beforeOk = link.transmitted;
        auto proper = icmpv6Frame(stack.host.mac, peer, ours, std::span<std::byte const>{ns}, 255);
        link.receive(std::span<std::byte>{proper});
        check(link.transmitted == beforeOk + 1,
              "a neighbor solicitation with hop limit 255 is answered");

        auto const beforeBad = link.transmitted;
        auto       forwarded
          = icmpv6Frame(stack.host.mac, peer, ours, std::span<std::byte const>{ns}, 254);
        link.receive(std::span<std::byte>{forwarded});
        check(link.transmitted == beforeBad,
              "a neighbor solicitation that was forwarded (hop limit < 255) is ignored");
        check(link.stack.host.stats.ndHopLimitIgnored == 1, "and counted");

        auto const beforeFar = link.transmitted;
        auto distant = icmpv6Frame(stack.host.mac, peer, ours, std::span<std::byte const>{ns}, 64);
        link.receive(std::span<std::byte>{distant});
        check(link.transmitted == beforeFar,
              "a neighbor solicitation from off the link is ignored");
    }

    // ----------------------------------------------- IPv6 multicast source
    // RFC 4291 section 2.7: a multicast address must never appear as a source.
    // Answering one aims our reply at a whole group.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto const&       stack = link.stack;

        Ipv6Address const ours = stack.host.v6LinkLocal;
        auto const        echo = echoRequestV6();

        auto const beforeOk = link.transmitted;
        auto       normal   = icmpv6Frame(stack.host.mac,
                                          Ipv6Address{"fe80::200:ff:fe00:2"},
                                          ours,
                                          std::span<std::byte const>{echo},
                                          64);
        link.receive(std::span<std::byte>{normal});
        check(link.transmitted == beforeOk + 1, "a normal IPv6 ping is answered");

        auto const beforeMc = link.transmitted;
        auto       fromMc   = icmpv6Frame(stack.host.mac,
                                          Ipv6Address{"ff02::1"},
                                          ours,
                                          std::span<std::byte const>{echo},
                                          64);
        link.receive(std::span<std::byte>{fromMc});
        check(link.transmitted == beforeMc, "a packet with a multicast source address is dropped");
    }

    // ----------------------------------------------- stateless RSTs are capped
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        link.transmitted = 0;
        for(int i = 0; i < 500; ++i) {
            auto stray = segment(static_cast<std::uint16_t>(30000 + i), 9, 1, 1, tcp_flag::ack, 0);
            deliver(stack, stray);
        }
        check(link.transmitted <= FuzzTraits::tcpResetRate.count,
              "five hundred segments for a closed port in an instant draw at most "
              "tcpResetRate RSTs");
        check(link.transmitted > 0, "while a closed port is still reported");
    }

    // ------------------------------------------------- SYN|RST to a listener
    // RFC 9293 section 3.10.7.2: in LISTEN, "first check for a RST: an
    // incoming RST segment could not be valid ... should be ignored". The RST
    // check lived only on the established-connection path, so a SYN|RST (and
    // nmap's SYN|FIN probe) to a listening port took a connection slot, an
    // arena reservation, and reflected a SYN-ACK to whatever source address
    // was written on it.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        stack.host.secret       = NetFuzz::testKey(3 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const before = link.transmitted;
        auto       synrst = segment(40500, serverPort, 500, 0, tcp_flag::syn | tcp_flag::rst, 4096);
        deliver(stack, synrst);
        check(findConn(stack, 40500) == nullptr && !NetFuzz::halfOpenAck(stack, 40500),
              "a SYN|RST to a listener opens nothing");
        check(link.transmitted == before, "and is answered with nothing");

        auto synfin = segment(40501, serverPort, 500, 0, tcp_flag::syn | tcp_flag::fin, 4096);
        deliver(stack, synfin);
        check(findConn(stack, 40501) == nullptr && !NetFuzz::halfOpenAck(stack, 40501),
              "a SYN|FIN to a listener opens nothing either");
        check(link.transmitted == before, "and draws no reply");

        auto plain = segment(40502, serverPort, 500, 0, tcp_flag::syn, 4096);
        deliver(stack, plain);
        check(NetFuzz::halfOpenAck(stack, 40502).has_value(),
              "a plain SYN still does (positive control)");
    }

    // ------------------------------------------------ NDP cache flood via NS
    // The NDP twin of the ARP eviction case above. ARP only creates an entry
    // from a request addressed to us; NDP created one from ANY Neighbor
    // Solicitation, Router Solicitation or Router Advertisement source, so
    // eight forged solicitations evicted every real neighbour.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;

        Ipv6Address const ours = stack.host.v6LinkLocal;
        Ipv6Address const peer{"fe80::200:ff:fe00:2"};
        auto const        nsForUs = neighborSolicit(ours, peerMac);
        auto proper = icmpv6Frame(stack.host.mac, peer, ours, std::span<std::byte const>{nsForUs});
        link.receive(std::span<std::byte>{proper});
        check(stack.ndp.lookup(peer).has_value(),
              "a solicitation addressed to us records the asker (it is about to get our reply)");

        // Router Advertisements reach every node (ff02::1) and need no
        // membership; from forged link-local sources, each used to create an
        // entry. A bare RA - no prefix, router lifetime 0, "I am not your
        // router" - is the cheapest one to forge.
        std::vector<std::byte> ra(16, std::byte{0});
        ra[0] = std::byte{134};
        for(int i = 0; i < 400; ++i) {
            Ipv6Address forged{"fe80::1:0:0:0"};
            forged.bytes[14] = static_cast<std::byte>(i >> 8);
            forged.bytes[15] = static_cast<std::byte>(i & 0xff);
            auto flood       = icmpv6Frame(ipv6MulticastMac(allNodesMulticast),
                                           forged,
                                           allNodesMulticast,
                                           std::span<std::byte const>{ra});
            link.receive(std::span<std::byte>{flood});
        }
        check(stack.ndp.lookup(peer).has_value(),
              "a flood of advertisements from routers we did not adopt does not evict the real "
              "neighbour");
        // Router Solicitations to ff02::2 likewise, while we are not a router.
        (void)stack.joinMulticast(IpAddr{Ipv6Address{"ff02::2"}});
        std::vector<std::byte> rs(8, std::byte{0});
        rs[0] = std::byte{133};
        for(int i = 0; i < 400; ++i) {
            Ipv6Address forged{"fe80::2:0:0:0"};
            forged.bytes[15] = static_cast<std::byte>(i & 0xff);
            forged.bytes[14] = static_cast<std::byte>(i >> 8);
            auto flood       = icmpv6Frame(ipv6MulticastMac(Ipv6Address{"ff02::2"}),
                                           forged,
                                           Ipv6Address{"ff02::2"},
                                           std::span<std::byte const>{rs});
            link.receive(std::span<std::byte>{flood});
        }
        check(stack.ndp.lookup(peer).has_value(),
              "nor does a flood of solicitations for a router we are not");
    }

    // ---------------------------------------- unsolicited NS from :: -> NA flood
    // A DAD-style solicitation (source ::) for an address we hold is answered
    // with a Neighbor Advertisement to ff02::1 - every station on the link.
    // That reply drew on no budget, so one spoofable 86-byte frame produced
    // one link-wide multicast, at any rate.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;

        Ipv6Address const ours = stack.host.v6LinkLocal;
        auto const        ns   = neighborSolicit(ours);
        link.transmitted       = 0;
        for(int i = 0; i < 1000; ++i) {
            auto probe = icmpv6Frame(ipv6MulticastMac(ours.solicitedNode()),
                                     Ipv6Address{},
                                     ours.solicitedNode(),
                                     std::span<std::byte const>{ns});
            link.receive(std::span<std::byte>{probe});
        }
        check(link.transmitted > 0, "a solicitation from :: for our address is answered");
        check(link.transmitted <= FuzzTraits::icmpReplyRate.count,
              "but a thousand of them draw at most the reply budget in multicast NAs");

        // And a target of :: never matches an unset address.
        stack.host.v6LinkLocal = Ipv6Address{};
        link.transmitted       = 0;
        auto const nsUnspec    = neighborSolicit(Ipv6Address{});
        auto       probe       = icmpv6Frame(stack.host.mac,
                                             Ipv6Address{},
                                             allNodesMulticast,
                                             std::span<std::byte const>{nsUnspec});
        link.receive(std::span<std::byte>{probe});
        check(link.transmitted == 0,
              "a solicitation for :: while we hold no link-local draws nothing");
    }

    // ---------------------------------------------- NA Override flag honoured
    // RFC 4861 section 7.2.5: an advertisement whose Override flag is clear
    // must not replace a DIFFERENT cached link-layer address; one with it set
    // must. The flag was never read, so a racing NA during resolution won
    // the entry for a full TTL.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;

        Ipv6Address const peer{"fe80::200:ff:fe00:2"};
        MacAddress const  real{"02:00:00:00:00:02"};
        MacAddress const  liar{"02:00:00:00:00:66"};
        stack.ndp.insert(peer, real, FuzzClock::now());

        auto const naWith = [&](MacAddress mac, std::uint8_t flags) {
            std::vector<std::byte> na(32, std::byte{0});
            na[0] = std::byte{136};
            na[4] = static_cast<std::byte>(flags);
            std::ranges::copy(peer.bytes, na.begin() + 8);
            na[24] = std::byte{2};   // Target Link-Layer Address
            na[25] = std::byte{1};
            std::ranges::copy(mac.octets, na.begin() + 26);
            return icmpv6Frame(stack.host.mac,
                               peer,
                               stack.host.v6LinkLocal,
                               std::span<std::byte const>{na});
        };
        auto quiet = naWith(liar, 0x40);   // Solicited, Override clear
        link.receive(std::span<std::byte>{quiet});
        auto const kept = stack.ndp.lookup(peer);
        check(kept.has_value() && kept->octets == real.octets,
              "a solicited NA with Override clear does not replace a differing address");
        // With Override SET the RFC would move the entry. This stack keeps its
        // stricter rule - an announcement nobody asked for never repoints a
        // known neighbour (see the ARP case above) - so the flag is honoured
        // as a further refusal, not as a permission. The cost is that an IPv6
        // VRRP failover (unsolicited NA, Override set) is not seen until the
        // entry expires; that trade is recorded in docs/AUDIT_2026-08-21.md.
        auto loud = naWith(liar, 0x60);   // Solicited, Override set
        link.receive(std::span<std::byte>{loud});
        auto const unmoved = stack.ndp.lookup(peer);
        check(unmoved.has_value() && unmoved->octets == real.octets,
              "and neither does an unsolicited one with Override set");
    }

    // ------------------------------------- a moved peer that asks us is relearned
    // The flip side of refusing unsolicited moves: a peer whose NIC changed
    // and that talks to us sends ARP requests addressed to us. Those are the
    // announcements we create entries from, and the same trust lets them move
    // one - otherwise the peer stayed unreachable until the old entry expired.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto const&       stack   = link.stack;
        auto              request = arpFrame(1, peerMac, peerIp, ourIp);
        link.receive(std::span<std::byte>{request});
        MacAddress const newNic{"02:00:00:00:00:77"_mac};
        auto             moved = arpFrame(1, newNic, peerIp, ourIp);
        link.receive(std::span<std::byte>{moved});
        auto const got = stack.arp.lookup(peerIp);
        check(got.has_value() && *got == newNic,
              "an ARP request addressed to us from a peer's new MAC moves its entry");
    }

    // ------------------------------------------ broadcast send, no-route send
    // A UDP send to 255.255.255.255 ARPed for 255.255.255.255,
    // parked, and was dropped; an off-link send with no gateway ARPed for
    // 0.0.0.0 and burned a parking slot per datagram.
    {
        FuzzClock::reset();
        NetFuzz::NullLink              link{};
        auto&                          stack = link.stack;
        auto                           port  = stack.openUdp(9300);
        std::array<std::byte, 4> const body{};

        link.transmitted = 0;
        check(ok(port.sendTo(UdpEndpoint{IpAddr{Ipv4Address{"255.255.255.255"}}, 9300},
                             std::span<std::byte const>{body})),
              "a send to the limited broadcast address is accepted");
        // An ARP request also goes to ff:ff:ff:ff:ff:ff - the ethertype is
        // what tells the datagram from the question the old code asked.
        check(link.transmitted == 1 && link.lastFrame.size() >= 14
                && std::ranges::all_of(std::span{link.lastFrame}.first(6),
                                       [](std::byte b) { return b == std::byte{0xff}; })
                && loadBigEndian<std::uint16_t>(std::span<std::byte const>{link.lastFrame}, 12)
                     == 0x0800,
              "and leaves at once as an IPv4 frame to ff:ff:ff:ff:ff:ff, no ARP");
        link.transmitted = 0;
        check(ok(port.sendTo(UdpEndpoint{IpAddr{Ipv4Address{"192.0.2.255"}}, 9300},
                             std::span<std::byte const>{body})),
              "so does the subnet-directed broadcast");
        check(link.transmitted == 1
                && loadBigEndian<std::uint16_t>(std::span<std::byte const>{link.lastFrame}, 12)
                     == 0x0800,
              "one IPv4 frame, straight out");

        stack.host.gateway = Gateway{};
        link.transmitted   = 0;
        auto const before  = stack.host.stats.ipNoRoute;
        check(port.sendTo(UdpEndpoint{IpAddr{Ipv4Address{"203.0.113.7"}}, 9300},
                          std::span<std::byte const>{body})
                == SendResult::refused,
              "an off-link send with no gateway is refused");
        check(link.transmitted == 0, "without an ARP request for 0.0.0.0");
        check(stack.host.stats.ipNoRoute == before + 1, "and counted");
        bool parked = false;
        for(auto const& p : stack.arp.pending) { parked = parked || p.used; }
        check(!parked, "and parks nothing");

        // v6 twin: no router, off-link destination.
        stack.host.v6Router = Ipv6Address{};
        link.transmitted    = 0;
        check(port.sendTo(UdpEndpoint{IpAddr{Ipv6Address{"2001:db8:9::1"}}, 9300},
                          std::span<std::byte const>{body})
                == SendResult::refused,
              "an off-link v6 send with no router is refused");
        check(link.transmitted == 0, "without a solicitation for ::");
    }
}

}   // namespace

int main() {
    std::printf("network security tests\n");
    KvasirTcpTest::forEachPeerShift(everyCheck);

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

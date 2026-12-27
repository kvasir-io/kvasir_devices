// Tests for TCP window scaling (RFC 7323).
//
// The option is three bytes and the arithmetic is a shift, which makes it look
// trivial. It is not: getting the sign of the shift wrong, or applying it to a
// SYN, or applying it when only one end offered it, all produce a connection
// that works until it doesn't - the sender either stalls at a fraction of the
// window or overruns the receiver's buffer.
//
// So these tests check the negotiation rules as much as the arithmetic.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <algorithm>
#include <chrono>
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

constexpr std::uint16_t serverPort = 8080;
Ipv4Address const       ourIp{"192.0.2.50"};
Ipv4Address const       peerIp{"192.0.2.60"};
MacAddress const        peerMac{"02:00:00:00:00:02"};

// A receive buffer far larger than the 16-bit window field, so scaling has
// something to do. Without an arena this would be per-connection memory; with
// one it is a cap, which is exactly the combination that makes big windows
// affordable on a microcontroller.
struct BigWindowSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections                = 2,
                                       .listeners                  = 2,
                                       .rxBytes                    = 262144,
                                       .txBytes                    = 4096,
                                       .rxKeepPacketBytes          = 0,
                                       .oooBlocks                  = 4,
                                       .arenaBlocks                = 256,
                                       .arenaBlockBytes            = 512,
                                       .arenaReservedBlocksPerConn = 1};
    static constexpr PacketSizing  packets{.count = 8, .largeSlots = 1};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
};

using BigTraits = ResolvedTraits<BigWindowSizing>;

struct BigConfig {
    using Traits = BigTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "wscale";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

class BigLink {
public:
    using Clock  = FuzzClock;
    using Stack  = NetStack<FuzzClock, BigConfig>;
    using Traits = BigTraits;

    BigLink() : stack{NetFuzz::testKey()} {
        stack.host.packetSink    = PacketSink<Traits>::template bind<&BigLink::sink>(*this);
        stack.host.ip            = BigConfig::ipConfig.ownIp;
        stack.host.gateway       = BigConfig::ipConfig.gateway;
        stack.host.subnet        = BigConfig::ipConfig.subnetMask;
        stack.host.mac           = BigConfig::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
    }

    Stack       stack;
    std::size_t transmitted{0};
    // The last TCP segment we emitted, so a test can read the header the peer
    // would see - the option bytes and the window field are the whole point.
    // Only IPv4/TCP frames: a timer pass may send something else after it.
    std::vector<std::byte> last;

    bool sink(Packet<Traits>&& frame) {
        auto const d = frame.data();
        ++transmitted;
        bool const tcp
          = d.size() >= 14 + 20 && loadBigEndian<std::uint16_t>(d, 12) == 0x0800
         && std::to_integer<std::uint8_t>(d[14 + 9]) == std::to_underlying(IpProto::tcp);
        if(tcp) { last.assign(d.begin(), d.end()); }
        return true;
    }
};

// Build a TCP segment, optionally carrying a window scale option.
std::vector<std::byte> segment(std::uint16_t sport,
                               std::uint32_t seq,
                               std::uint32_t ack,
                               std::uint8_t  flags,
                               std::uint16_t window,
                               int           wscale = -1) {
    std::size_t const      opts = (wscale >= 0) ? 4 : 0;
    std::vector<std::byte> out(20 + opts);
    storeBigEndian<std::uint16_t>(out, 0, sport);
    storeBigEndian<std::uint16_t>(out, 2, serverPort);
    storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
    storeBigEndian<std::uint32_t>(out, 8, ack);
    out[12] = static_cast<std::byte>(((20 + opts) / 4) << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, window);
    storeBigEndian<std::uint16_t>(out, 16, 0);
    storeBigEndian<std::uint16_t>(out, 18, 0);
    if(wscale >= 0) {
        out[20] = std::byte{1};   // NOP
        out[21] = std::byte{3};   // window scale
        out[22] = std::byte{3};   // length
        out[23] = static_cast<std::byte>(wscale);
    }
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
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                        FuzzClock::now(),
                        nullptr);
}

// Pull the TCP header out of the last emitted frame.
struct EmittedTcp {
    std::uint8_t  flags{};
    std::uint16_t window{};
    std::size_t   doff{};
    int           wscale{-1};
    bool          found{false};
};

EmittedTcp lastTcp(std::vector<std::byte> const& frame) {
    EmittedTcp e{};
    if(frame.size() < 14 + 20 + 20) { return e; }
    std::size_t const ihl = (std::to_integer<std::uint8_t>(frame[14]) & 0x0f) * 4UZ;
    auto const        t   = std::span<std::byte const>{frame}.subspan(14 + ihl);
    e.doff                = (std::to_integer<std::uint8_t>(t[12]) >> 4) * 4UZ;
    e.flags               = std::to_integer<std::uint8_t>(t[13]);
    e.window              = loadBigEndian<std::uint16_t>(t, 14);
    e.found               = true;
    for(std::size_t i = 20; i + 1 < e.doff;) {
        auto const kind = std::to_integer<std::uint8_t>(t[i]);
        if(kind == 0) { break; }
        if(kind == 1) {
            ++i;
            continue;
        }
        auto const len = std::to_integer<std::uint8_t>(t[i + 1]);
        if(len < 2) { break; }
        if(kind == 3 && len == 3) { e.wscale = std::to_integer<std::uint8_t>(t[i + 2]); }
        i += len;
    }
    return e;
}

template<typename Stack>
auto* findConn(Stack&        stack,
               std::uint16_t sport) {
    for(auto& c : stack.tcp.conns) {
        if(c.state != TcpState::closed && c.remotePort == sport) { return &c; }
    }
    return static_cast<decltype(&stack.tcp.conns[0])>(nullptr);
}

// Every check of this suite; main() runs it once for each place the peer's sequence numbers may lie.
void everyCheck() {
    // ------------------------------------------------- the shift we ask for
    {
        // 256 KiB of receive buffer needs 2 bits of shift to fit the 16-bit
        // window field (262144 >> 2 = 65536, one more shift than 65535 needs).
        check(BigTraits::tcpRxBytes == 262144, "the test config really has a 256 KiB window");
    }

    // ------------------------------------------- a peer that offers scaling
    {
        FuzzClock::reset();
        BigLink link{};
        auto&   stack     = link.stack;
        stack.host.secret = NetFuzz::testKey(31 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto syn = segment(40000, 1000, 0, tcp_flag::syn, 8192, /*wscale=*/7);
        deliver(stack, syn);

        auto const synack = lastTcp(link.last);
        check(synack.found, "a SYN-ACK was emitted");
        check(synack.wscale >= 0, "the SYN-ACK offers a window scale in reply");
        check(synack.doff == 28, "and its header is 28 bytes: MSS + NOP + window scale");

        // The SYN's own window is never scaled (RFC 7323 section 2.2). The
        // handshake waits in the listen backlog until its ACK.
        auto const* half = stack.tcp.backlog.find(IpAddr{ourIp}, serverPort, IpAddr{peerIp}, 40000);
        check(half != nullptr && half->peerWindow == 8192 && half->peerWscale == 7,
              "the SYN's window is taken at face value");

        // The handshake completes; from here windows ARE scaled.
        auto ack = segment(40000,
                           1001,
                           NetFuzz::halfOpenAck(stack, 40000).value_or(0),
                           tcp_flag::ack,
                           8192);
        deliver(stack, ack);
        auto const* c = findConn(stack, 40000);
        check(c != nullptr, "the connection exists");
        if(c != nullptr) {
            check(c->wscaleOk, "scaling is agreed");
            check(c->sndShift == 7, "the peer's shift is remembered");
            check(c->rcvShift == synack.wscale, "and ours is what we advertised");
            check(c->state == TcpState::established, "the connection is established");
            check(c->sndWnd == (8192U << 7),
                  "a post-handshake window is scaled by the peer's shift");

            // And what we advertise is scaled down, so the peer multiplies it
            // back up to our real buffer size. The probe carries data: a bare
            // ACK draws no reply (RFC 9293 section 3.10.7.4), and the last
            // frame would still be the SYN-ACK, whose window is never scaled.
            auto probe = segment(40000, 1001, c->sndNxt.value(), tcp_flag::ack, 8192);
            probe.resize(probe.size() + 100, std::byte{0x5a});
            std::size_t const sentBefore = link.transmitted;
            deliver(stack, probe);
            FuzzClock::advance(BigTraits::tcpDelayedAck + std::chrono::milliseconds{5});
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
            check(link.transmitted > sentBefore, "the data drew a frame from us");
            auto const out = lastTcp(link.last);
            check(out.found, "we replied");
            check((out.flags & tcp_flag::syn) == 0, "and it is the ACK, not the SYN-ACK again");
            check(KvasirTcpTest::asPeerCounts(c->rcvNxt) == 1101, "the 100 bytes were taken");
            // The field is the free ring space shifted down by our shift
            // (exact: the arena is large enough that the ring, not the
            // arena, bounds it, and it is above what the SYN-ACK promised).
            std::size_t const room = c->rx.freeSpace();
            check(room > 65535, "the ring has more than 64 KiB free");
            check(out.window == std::min<std::size_t>(room >> c->rcvShift, 0xffff),
                  "the field is the free space scaled down by our shift");
            std::size_t const advertised = static_cast<std::size_t>(out.window) << c->rcvShift;
            check(advertised > 65535,
                  "the window we advertise, unscaled by the peer, exceeds 64 KiB");
            // A window too big for the field is clamped to 0xffff, so a field
            // below that is one that fits.
            check(out.window < 0xffff, "while the field on the wire still fits 16 bits");
        }
    }

    // --------------------------------------- a peer that does NOT offer it
    // If either end stays silent, scaling is off for both. Applying a shift
    // here would overrun the peer by a factor of 2^shift.
    {
        FuzzClock::reset();
        BigLink link{};
        auto&   stack     = link.stack;
        stack.host.secret = NetFuzz::testKey(32 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto syn = segment(40001, 2000, 0, tcp_flag::syn, 8192);   // no option
        deliver(stack, syn);

        auto const synack = lastTcp(link.last);
        check(synack.wscale < 0, "no window scale is offered to a peer that did not");
        check(synack.doff == 24, "and the SYN-ACK carries only the MSS option");

        auto ack = segment(40001,
                           2001,
                           NetFuzz::halfOpenAck(stack, 40001).value_or(0),
                           tcp_flag::ack,
                           4096);
        deliver(stack, ack);
        auto const* c = findConn(stack, 40001);
        check(c != nullptr && !c->wscaleOk, "scaling is off");
        if(c != nullptr) {
            check(c->sndWnd == 4096, "windows are taken at face value");

            auto const out = lastTcp(link.last);
            // Unscaled, the field carries all the room we have up to its
            // maximum: capped there, not cut to its low 16 bits and not shifted
            // for a peer that will not shift it back.
            check(std::size_t{out.window} >= std::min<std::size_t>(c->receiveSpace(), 0xffff),
                  "and ours is capped at the 16-bit field");
        }
    }

    // --------------------------------------------- an absurd shift is clamped
    // RFC 7323 section 2.3: a shift above 14 must be clamped, not rejected -
    // dropping the connection would be worse than scaling slightly wrong.
    {
        FuzzClock::reset();
        BigLink link{};
        auto&   stack     = link.stack;
        stack.host.secret = NetFuzz::testKey(33 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto syn = segment(40002, 3000, 0, tcp_flag::syn, 8192, /*wscale=*/200);
        deliver(stack, syn);
        auto ack
          = segment(40002, 3001, NetFuzz::halfOpenAck(stack, 40002).value_or(0), tcp_flag::ack, 1);
        deliver(stack, ack);
        auto const* c = findConn(stack, 40002);
        check(c != nullptr, "the connection is still created");
        if(c != nullptr) {
            check(c->sndShift == 14, "a shift above 14 is clamped to 14");
            check(c->sndWnd == (1U << 14), "and the clamped shift is what gets applied");
        }
    }

    // ------------------------------------------- a large window is usable
    // The point of the whole exercise: with scaling agreed, the sender may
    // have far more than 64 KiB outstanding.
    {
        FuzzClock::reset();
        BigLink link{};
        auto&   stack     = link.stack;
        stack.host.secret = NetFuzz::testKey(34 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(serverPort);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto syn = segment(40003, 4000, 0, tcp_flag::syn, 65535, /*wscale=*/7);
        deliver(stack, syn);
        auto ack = segment(40003,
                           4001,
                           NetFuzz::halfOpenAck(stack, 40003).value_or(0),
                           tcp_flag::ack,
                           65535);
        deliver(stack, ack);
        auto const* c = findConn(stack, 40003);
        check(c != nullptr, "connection created");
        if(c != nullptr) {
            // 65535 << 7 is 8,388,480 - just under 8 MiB, which is why this
            // asserts the value rather than a round number.
            check(c->sndWnd == (65535U << 7),
                  "a full 16-bit field with shift 7 becomes an ~8 MiB window");
            check(c->sndWnd > 128U * 1024U,
                  "which is far beyond what an unscaled window could express");
        }
    }
}

}   // namespace

int main() {
    std::printf("TCP window scaling tests\n");
    KvasirTcpTest::forEachPeerShift(everyCheck);

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

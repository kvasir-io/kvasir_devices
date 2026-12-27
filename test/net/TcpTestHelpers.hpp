#pragma once
// Shared helpers for driving Kvasir::Net::Tcp from a host test or a fuzz target.
//
// Every TCP test file used to carry its own copy of segment(), deliver() and
// establish(), and all of them drove only the PASSIVE open: a
// peer SYNs a listening port. The stack's active open - connect(), SYN_SENT,
// the SYN-ACK and the third leg - had no harness and therefore no test. This
// header is the one place both directions are spelled, plus a reader for what
// the stack puts on the wire, so a test can assert on the segment it emitted
// rather than only on the count of frames.
//
// Everything here works against NetFuzz::NullLink (HostEnvironment.hpp):
// our address is 192.0.2.50, frames leave through NullLink::sink and the
// last one is kept in `last_frame`.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <vector>

namespace KvasirTcpTest {

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

inline Ipv4Address const ourIp{"192.0.2.50"};
inline Ipv4Address const peerIp{"192.0.2.60"};
inline MacAddress const  peerMac{"02:00:00:00:00:02"};

// What "our address" is over IPv6: the link-local address the host's hardware address gives (RFC 4291 appendix
// A) - the one address assignment keeps for the host whatever a test does to the clock. meet() sets it from the
// stack it is given; this is the test links' own.
inline Ipv6Address ourIp6 = linkLocalFromMac(MacAddress{"02:00:00:00:00:01"});

// An address of the tests, in the family this round runs in (TcpPeerShift.hpp): itself; or, over IPv6, our
// link-local address for ours and for any other the link-local address that ends in its four octets.
[[nodiscard]] inline IpAddr inFamily(Ipv4Address address) {
    if(!peerOverIpv6) { return IpAddr{address}; }
    if(address == ourIp) { return IpAddr{ourIp6}; }
    Ipv6Address mapped{"fe80::"};
    for(std::size_t i = 0; i < 4; ++i) { mapped.bytes[12 + i] = address.octets[i]; }
    return IpAddr{mapped};
}

// The segment size we advertise and cap the peer's at, in this round's family. RFC 9293 section 3.7.1: the
// link's MTU less the fixed IP and TCP headers - and IPv6's fixed header is 40 octets where IPv4's is 20.
[[nodiscard]] inline std::uint16_t ourMss() {
    return static_cast<std::uint16_t>(NetFuzz::FuzzTraits::tcpMss - (peerOverIpv6 ? 20 : 0));
}

// The fixed IP header in front of a segment we send: 20 octets (RFC 791 section 3.1, no options) or 40 (RFC 8200
// section 3).
[[nodiscard]] inline std::size_t ipHeaderSize() { return peerOverIpv6 ? 40 : 20; }

// Make `who` a neighbour whose hardware address is known - and, over IPv6, give the host the address the tests
// call "ours" (over IPv4 the test link has it from its configuration).
template<typename Stack>
void meet(Stack&      stack,
          Ipv4Address who = Ipv4Address{"192.0.2.60"},
          MacAddress  mac = MacAddress{"02:00:00:00:00:02"}) {
    if(!peerOverIpv6) {
        stack.arp.insert(who, mac, Stack::Clock::now());
        return;
    }
    ourIp6                 = linkLocalFromMac(stack.host.mac);
    stack.host.v6LinkLocal = ourIp6;
    stack.ndp.insert(inFamily(who).v6(), mac, Stack::Clock::now());
}

// meet(), and the peer goes on answering the stack's questions for that address (NeighborResponder,
// HostEnvironment.hpp): for a test long enough that unreachability detection asks the peer - a zero window, a
// transfer nobody acknowledges - and that is not about the peer vanishing. `Link` is a test link with a `stack`
// and a NeighborResponder `neighbors` it feeds.
template<typename Link>
void meetAnswering(Link&       link,
                   Ipv4Address who = Ipv4Address{"192.0.2.60"},
                   MacAddress  mac = MacAddress{"02:00:00:00:00:02"}) {
    meet(link.stack, who, mac);
    link.neighbors.answerFor(inFamily(who), mac);
}

// A raw TCP header (no options) with payload; the checksum is filled by
// deliver(). Ports are whatever the caller says - the peer's source port
// and our listening/ephemeral port.
inline std::vector<std::byte> segment(std::uint16_t              sport,
                                      std::uint16_t              dport,
                                      std::uint32_t              seq,
                                      std::uint32_t              acknowledgment,
                                      std::uint8_t               flags,
                                      std::uint16_t              window,
                                      std::span<std::byte const> payload = {}) {
    std::vector<std::byte> out(20 + payload.size());
    storeBigEndian<std::uint16_t>(out, 0, sport);
    storeBigEndian<std::uint16_t>(out, 2, dport);
    storeBigEndian<std::uint32_t>(out, 4, seq + peerShift);
    storeBigEndian<std::uint32_t>(out, 8, acknowledgment);
    out[12] = static_cast<std::byte>(5 << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, window);
    storeBigEndian<std::uint16_t>(out, 16, 0);
    storeBigEndian<std::uint16_t>(out, 18, 0);
    if(!payload.empty()) { std::memcpy(out.data() + 20, payload.data(), payload.size()); }
    return out;
}

// The same with a SYN option block (MSS, optionally window scale, SACK
// permitted and timestamps), for the peer's SYN or SYN-ACK. `options` is
// raw option bytes, padded here to a multiple of four.
inline std::vector<std::byte> segmentWithOptions(std::uint16_t              sport,
                                                 std::uint16_t              dport,
                                                 std::uint32_t              seq,
                                                 std::uint32_t              acknowledgment,
                                                 std::uint8_t               flags,
                                                 std::uint16_t              window,
                                                 std::span<std::byte const> options,
                                                 std::span<std::byte const> payload = {}) {
    std::size_t const      padded = (options.size() + 3U) & ~std::size_t{3};
    std::vector<std::byte> out(20 + padded + payload.size());
    storeBigEndian<std::uint16_t>(out, 0, sport);
    storeBigEndian<std::uint16_t>(out, 2, dport);
    storeBigEndian<std::uint32_t>(out, 4, seq + peerShift);
    storeBigEndian<std::uint32_t>(out, 8, acknowledgment);
    out[12] = static_cast<std::byte>(((20 + padded) / 4) << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, window);
    if(!options.empty()) { std::memcpy(out.data() + 20, options.data(), options.size()); }
    if(!payload.empty()) { std::memcpy(out.data() + 20 + padded, payload.data(), payload.size()); }
    return out;
}

inline std::vector<std::byte> mssOption(std::uint16_t mss) {
    std::vector<std::byte> o(4);
    o[0] = std::byte{2};
    o[1] = std::byte{4};
    storeBigEndian<std::uint16_t>(o, 2, mss);
    return o;
}

// Checksum and hand one segment to the TCP engine as if it had come from
// PeerIp. Bypasses the IP layer on purpose: these tests are about TCP.
template<typename Stack>
void deliver(Stack&                  stack,
             std::vector<std::byte>& seg,
             Ipv4Address             from = peerIp) {
    IpAddr const src = inFamily(from);
    IpAddr const dst = inFamily(ourIp);
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    std::span<std::byte> const view{seg.data(), seg.size()};
    storeBigEndian<std::uint16_t>(
      seg,
      16,
      l4ChecksumIp(src, dst, std::to_underlying(IpProto::tcp), std::span<std::byte const>{view}));
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                        Stack::Clock::now());
}

template<typename Stack>
auto* findConn(Stack&        stack,
               std::uint16_t remotePort,
               std::uint16_t localPort) {
    for(auto& c : stack.tcp.conns) {
        if(c.state != TcpState::closed && c.remotePort == remotePort && c.localPort == localPort) {
            return &c;
        }
    }
    return static_cast<decltype(&stack.tcp.conns[0])>(nullptr);
}

// The handshake `sport` -> `localPort` waiting in the listen backlog
// (TcpBacklog.hpp) for its third leg, or null.
template<typename Stack>
auto* findHalfOpen(Stack&        stack,
                   std::uint16_t remotePort,
                   std::uint16_t localPort,
                   Ipv4Address   from = peerIp) {
    return stack.tcp.backlog.find(inFamily(ourIp), localPort, inFamily(from), remotePort);
}

// Passive open: the peer SYNs `local_port` (which must be listening) from
// `sport`, we SYN-ACK (the half-open waits in the backlog), the peer ACKs.
// Returns the established connection, or null if no connection was created.
template<typename Stack>
auto* establish(Stack&        stack,
                std::uint16_t localPort,
                std::uint16_t sport,
                std::uint32_t peerIss = 1000,
                std::uint16_t window  = 65535) {
    auto syn = segment(sport, localPort, peerIss, 0, tcp_flag::syn, window);
    deliver(stack, syn);
    auto const* half = findHalfOpen(stack, sport, localPort);
    if(half == nullptr) { return findConn(stack, sport, localPort); }
    auto ack
      = segment(sport, localPort, peerIss + 1, (half->iss + 1U).value(), tcp_flag::ack, window);
    deliver(stack, ack);
    return findConn(stack, sport, localPort);
}

// What the stack last put on the wire, read back as a TCP segment. Ethernet
// (14) + IPv4 (20, options are never emitted) + TCP.
struct WireSegment {
    std::uint16_t sport{};
    std::uint16_t dport{};
    std::uint32_t seq{};
    std::uint32_t ack{};
    std::uint8_t  flags{};
    std::uint16_t window{};
    std::uint8_t  dataOffset{};   // bytes
    std::uint16_t mss{0};         // 0 when no MSS option present
    bool          hasWscale{false};
    std::uint8_t  wscale{};
    bool          sackPermitted{false};
    bool          hasTimestamps{false};
    std::uint32_t tsVal{};   // with a timestamp option of its proper length (RFC 7323 section 3.2)
    std::uint32_t tsEcr{};
    std::size_t   payloadSize{};
    std::size_t   payloadAt{};   // where the payload begins in the frame
};

inline std::optional<WireSegment> lastTcpSegment(std::vector<std::byte> const& frame) {
    if(frame.size() < 14 + 20 + 20) { return std::nullopt; }
    auto const  f         = std::span<std::byte const>{frame};
    auto const  etherType = loadBigEndian<std::uint16_t>(f, 12);
    auto const  tcp       = static_cast<std::byte>(std::to_underlying(IpProto::tcp));
    std::size_t ipHeader  = 0;
    if(etherType == 0x0800) {
        if(f[14 + 9] != tcp) { return std::nullopt; }
        ipHeader = std::to_integer<std::size_t>(f[14] & std::byte{0x0f}) * 4;
    } else if(etherType == 0x86dd) {
        // RFC 8200 section 3: a fixed header of 40 octets, the next header at offset 6. The stack puts no
        // extension header before TCP.
        if(frame.size() < 14 + 40 + 20 || f[14 + 6] != tcp) { return std::nullopt; }
        ipHeader = 40;
    } else {
        return std::nullopt;
    }
    auto const  t = f.subspan(14 + ipHeader);
    WireSegment w{};
    w.sport      = loadBigEndian<std::uint16_t>(t, 0);
    w.dport      = loadBigEndian<std::uint16_t>(t, 2);
    w.seq        = loadBigEndian<std::uint32_t>(t, 4);
    w.ack        = loadBigEndian<std::uint32_t>(t, 8);   // as the peer counts: see below
    w.dataOffset = static_cast<std::uint8_t>(std::to_integer<unsigned>(t[12] >> 4) * 4);
    w.flags      = std::to_integer<std::uint8_t>(t[13]);
    // An acknowledgement number is one of the peer's: back in the test's own count. (Without ACK the field
    // means nothing and stays as sent.)
    if((w.flags & tcp_flag::ack) != 0) { w.ack -= peerShift; }
    w.window = loadBigEndian<std::uint16_t>(t, 14);
    // What follows the IP header: IPv4's total length less its header, IPv6's payload length as it stands.
    std::size_t const segmentSize
      = etherType == 0x0800
        ? loadBigEndian<std::uint16_t>(f, 14 + 2)
            - std::min<std::size_t>(ipHeader, loadBigEndian<std::uint16_t>(f, 14 + 2))
        : loadBigEndian<std::uint16_t>(f, 14 + 4);
    if(segmentSize < w.dataOffset) { return std::nullopt; }
    w.payloadSize  = segmentSize - w.dataOffset;
    w.payloadAt    = 14 + ipHeader + w.dataOffset;
    std::size_t at = 20;
    while(at < w.dataOffset && at < t.size()) {
        auto const kind = std::to_integer<std::uint8_t>(t[at]);
        if(kind == 0) { break; }
        if(kind == 1) {
            ++at;
            continue;
        }
        if(at + 1 >= t.size()) { break; }
        auto const len = std::to_integer<std::size_t>(t[at + 1]);
        if(len < 2 || at + len > t.size()) { break; }
        switch(kind) {
        case 2:
            if(len == 4) { w.mss = loadBigEndian<std::uint16_t>(t, at + 2); }
            break;
        case 3:
            if(len == 3) {
                w.hasWscale = true;
                w.wscale    = std::to_integer<std::uint8_t>(t[at + 2]);
            }
            break;
        case 4: w.sackPermitted = true; break;
        case 8:
            w.hasTimestamps = true;
            if(len == 10) {
                w.tsVal = loadBigEndian<std::uint32_t>(t, at + 2);
                w.tsEcr = loadBigEndian<std::uint32_t>(t, at + 6);
            }
            break;
        default: break;
        }
        at += len;
    }
    return w;
}

// Active open, all the way: connect() to PeerIp:`peer_port`, read our SYN off
// the wire, answer it with a SYN-ACK carrying `peer_iss` and `mss`, and
// return the connection (null if the stack never emitted a SYN or the
// connection did not come up). `our_syn` receives what we sent, so a test
// can assert on it.
template<typename Link>
auto* connectAndEstablish(Link&                       link,
                          std::uint16_t               peerPort,
                          std::uint32_t               peerIss,
                          std::optional<WireSegment>* ourSyn = nullptr,
                          std::uint16_t               mss    = 1460,
                          std::uint16_t               window = 65535) {
    auto& stack = link.stack;
    link.lastFrame.clear();
    auto* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr) { return c; }
    auto const syn = lastTcpSegment(link.lastFrame);
    if(ourSyn != nullptr) { *ourSyn = syn; }
    if(!syn || !(syn->flags & tcp_flag::syn)) { return static_cast<decltype(c)>(nullptr); }

    auto const opt    = mssOption(mss);
    auto       synack = segmentWithOptions(peerPort,
                                           syn->sport,
                                           peerIss,
                                           syn->seq + 1,
                                           static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                                           window,
                                           std::span<std::byte const>{opt});
    deliver(stack, synack);
    return c;
}

}   // namespace KvasirTcpTest

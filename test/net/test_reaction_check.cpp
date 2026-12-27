// ReactionCheck (ReactionCheck.hpp) tested on its own: does it name an answer the RFCs forbid, and pass the answers
// they require?
//
// The frames are built here, octet by octet from RFC 791, RFC 8200, RFC 9293 and RFC 4443 - ReactionCheck does not
// read checksums, so none is computed. Each case is one received frame, what was sent meanwhile and the stack's
// counts before and after, as a test link hands them over (HostEnvironment.hpp, Reactions).

#include "ReactionCheck.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-96s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Bytes = std::vector<std::byte>;
using V4    = std::array<std::uint8_t, 4>;
using V6    = std::array<std::uint8_t, 16>;
using Mac   = std::array<std::uint8_t, 6>;

constexpr Mac ourMac{0x02, 0, 0, 0, 0, 0x01};
constexpr Mac peerMac{0x02, 0, 0, 0, 0, 0x02};
constexpr Mac broadcastMac{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
constexpr Mac allNodesMac{0x33, 0x33, 0, 0, 0, 1};
constexpr V4  us{192, 0, 2, 50};
constexpr V4  peer{192, 0, 2, 7};
constexpr V4  subnetBroadcast{192, 0, 2, 255};
constexpr V6  us6{0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x50};
constexpr V6  peer6{0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x07};
constexpr V6  allNodes{0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};

constexpr ReactionCheck::Ours ours{
  .ip   = us,
  .mask = {255, 255, 255, 0}
};

constexpr std::uint8_t syn = 0x02, rst = 0x04, ack = 0x10;

Bytes octets(std::initializer_list<unsigned> values) {
    Bytes out;
    for(auto const v : values) { out.push_back(static_cast<std::byte>(v)); }
    return out;
}

template<std::size_t N>
Bytes octets(std::array<std::uint8_t,
                        N> const& values) {
    Bytes out;
    for(auto const v : values) { out.push_back(static_cast<std::byte>(v)); }
    return out;
}

Bytes join(std::initializer_list<Bytes> parts) {
    Bytes out;
    for(auto const& part : parts) {
        for(auto const b : part) { out.push_back(b); }
    }
    return out;
}

Bytes ethernet(Mac const& dst,
               Mac const& src,
               unsigned   type) {
    return join({octets(dst), octets(src), octets({type >> 8U, type & 0xffU})});
}

// IPv4 (RFC 791 section 3.1): no options; `fragment` the flags and offset field.
Bytes ipv4(Mac const&   dmac,
           Mac const&   smac,
           V4 const&    src,
           V4 const&    dst,
           unsigned     protocol,
           Bytes const& upper,
           unsigned     fragment = 0) {
    auto const total = static_cast<unsigned>(20 + upper.size());
    return join({ethernet(dmac, smac, 0x0800),
                 octets({0x45,
                         0,
                         total >> 8U,
                         total & 0xffU,
                         0,
                         1,
                         fragment >> 8U,
                         fragment & 0xffU,
                         64,
                         protocol,
                         0,
                         0}),
                 octets(src),
                 octets(dst),
                 upper});
}

// IPv6 (RFC 8200 section 3), `next` the first next header, `upper` all behind the fixed header.
Bytes ipv6(Mac const&   linkTo,
           Mac const&   linkFrom,
           V6 const&    src,
           V6 const&    dst,
           unsigned     next,
           Bytes const& upper) {
    auto const length = static_cast<unsigned>(upper.size());
    return join({ethernet(linkTo, linkFrom, 0x86dd),
                 octets({0x60, 0, 0, 0, length >> 8U, length & 0xffU, next, 64}),
                 octets(src),
                 octets(dst),
                 upper});
}

// TCP (RFC 9293 section 3.1), from port 40000 to `port`.
Bytes tcp(std::uint8_t flags,
          unsigned     port = 80) {
    return octets({40000U >> 8U,
                   40000U & 0xffU,
                   port >> 8U,
                   port & 0xffU,
                   0,
                   0,
                   0,
                   1,
                   0,
                   0,
                   0,
                   0,
                   0x50,
                   flags,
                   0x20,
                   0,
                   0,
                   0,
                   0,
                   0});
}

// The answer: TCP from `port` back to 40000.
Bytes tcpAnswer(std::uint8_t flags,
                unsigned     port = 80) {
    return octets({port >> 8U, port & 0xffU, 40000U >> 8U, 40000U & 0xffU, 0, 0, 0, 1, 0, 0, 0,
                   2,          0x50,         flags,        0x20,           0, 0, 0, 0, 0});
}

Bytes udp(unsigned port = 9) {
    return octets({0x9c, 0x40, port >> 8U, port & 0xffU, 0, 12, 0, 0, 's', 'e', 'e', 'd'});
}

// An ICMP or ICMPv6 message of `type` and `code`, quoting `quoted`.
Bytes icmp(unsigned     type,
           unsigned     code,
           Bytes const& quoted = {}) {
    return join({octets({type, code, 0, 0, 0, 0, 0, 0}), quoted});
}

struct Case {
    Bytes                 in;
    std::vector<Bytes>    out{};
    ReactionCheck::Counts before{};
    ReactionCheck::Counts after{};
};

std::optional<std::string_view> judge(Case const& c) {
    ReactionCheck::Judge j;
    j.begin(c.in, ours, c.before);
    for(auto const& f : c.out) { j.sent(f); }
    return j.end(c.after);
}

bool names(std::optional<std::string_view> rule,
           std::string_view                what) {
    return rule && rule->contains(what);
}

std::string said(std::optional<std::string_view> rule) {
    return rule ? std::string{*rule} : std::string{"nothing"};
}

void expectRule(Case const&        c,
                std::string_view   what,
                std::string const& name) {
    auto const rule = judge(c);
    check(names(rule, what), name + " -> " + said(rule));
}

void expectNone(Case const&        c,
                std::string const& name) {
    auto const rule = judge(c);
    check(!rule, name + " -> " + said(rule));
}

ReactionCheck::Counts resets(std::uint64_t n) { return {.tcpResetsSent = n}; }

void testTcp() {
    std::printf("TCP: RFC 9293 section 3.9.2.3 (MUST-57, MUST-63), sections 3.10.7.1-3.10.7.4\n");
    auto const rstToPeer = ipv4(peerMac, ourMac, us, peer, 6, tcpAnswer(rst | ack));
    auto const synAck    = ipv4(peerMac, ourMac, us, peer, 6, tcpAnswer(syn | ack));
    expectNone({.in = ipv4(ourMac, peerMac, peer, us, 6, tcp(syn)), .out = {synAck}},
               "a SYN to our address answered with a SYN-ACK");
    expectNone(
      {.in = ipv4(ourMac, peerMac, peer, us, 6, tcp(ack)), .out = {rstToPeer}, .after = resets(1)},
      "an ACK to a closed port answered with a reset");
    // The flags lie inside the datagram: a first piece of eight TCP octets (the more-fragments flag set) whose frame
    // goes on with a reset's flags, and a whole segment followed by such bytes, are no resets.
    auto const wholeAck   = tcp(ack);
    auto const firstEight = Bytes(wholeAck.begin(), wholeAck.begin() + 8);
    auto       cutHeader  = ipv4(ourMac, peerMac, peer, us, 6, firstEight, 0x2000);
    cutHeader.resize(14 + 20 + 20, std::byte{0x04});
    expectNone({.in = cutHeader, .out = {rstToPeer}, .after = resets(1)},
               "a first piece cut inside the TCP header, completing a datagram: its reset is no "
               "answer to a reset");
    auto padded = ipv4(ourMac, peerMac, peer, us, 6, tcp(ack));
    padded.resize(padded.size() + 20, std::byte{0x04});
    expectNone({.in = padded, .out = {rstToPeer}, .after = resets(1)},
               "bytes behind the IP total length are no part of the segment");
    check(ReactionCheck::read(padded, ours).tcpFlags == ack,
          "the flags read are the segment's own");
    auto shortV6 = ipv6(ourMac, peerMac, peer6, us6, 6, firstEight);
    shortV6.resize(shortV6.size() + 20, std::byte{0x04});
    expectNone({.in = shortV6, .out = {rstToPeer}, .after = resets(1)},
               "over IPv6 too the payload length ends the packet");
    expectRule(
      {.in = ipv4(broadcastMac, peerMac, peer, subnetBroadcast, 6, tcp(ack)), .out = {rstToPeer}},
      "MUST-57",
      "a segment to the subnet broadcast answered with a reset");
    expectRule({.in    = ipv4(broadcastMac, peerMac, peer, {255, 255, 255, 255}, 6, tcp(ack)),
                .after = resets(1)},
               "MUST-57",
               "... to the limited broadcast, the reset decided and parked");
    expectRule({.in    = ipv4(ourMac, peerMac, peer, {224, 0, 0, 1}, 6, tcp(ack)),
                .after = {.tcpSegmentsSent = 1}},
               "MUST-57",
               "... to a group, a data segment decided and parked");
    expectRule(
      {.in = ipv4(ourMac, peerMac, peer, {224, 0, 0, 1}, 6, tcp(syn)), .after = {.tcpHeld = 1}},
      "handshake",
      "a SYN to a group makes a handshake");
    expectRule({.in = ipv4(ourMac, peerMac, peer, {224, 0, 0, 1}, 6, tcp(syn)), .out = {synAck}},
               "MUST-57",
               "... or a SYN-ACK");
    expectNone(
      {.in = ipv4(ourMac, peerMac, peer, {192, 0, 2, 127}, 6, tcp(ack)), .out = {rstToPeer}},
      "192.0.2.127 is a host of a /24, not its broadcast");
    expectRule({.in  = ipv6(allNodesMac, peerMac, peer6, allNodes, 6, tcp(syn)),
                .out = {ipv6(peerMac, ourMac, us6, peer6, 6, tcpAnswer(syn | ack))}},
               "MUST-57",
               "a SYN to ff02::1 answered");
    expectRule(
      {.in = ipv4(ourMac, peerMac, {0, 0, 0, 0}, us, 6, tcp(syn)), .after = {.tcpHeld = 1}},
      "MUST-63",
      "a SYN from 0.0.0.0 makes a handshake");
    expectRule({.in     = ipv6(ourMac, peerMac, V6{}, us6, 6, tcp(syn)),
                .before = {.tcpHeld = 1},
                .after  = {.tcpHeld = 2}},
               "MUST-63",
               "a SYN from :: makes a handshake");
    expectRule({.in = ipv4(ourMac, peerMac, peer, us, 6, tcp(rst)), .out = {rstToPeer}},
               "a reset answers a reset",
               "a reset to a closed port answered with one");
    expectRule({.in = ipv4(ourMac, peerMac, peer, us, 6, tcp(rst | ack)), .after = resets(1)},
               "a reset answers a reset",
               "... decided and parked");
    expectNone({.in  = ipv4(ourMac, peerMac, peer, us, 6, tcp(rst)),
                .out = {ipv4(peerMac, ourMac, us, peer, 6, tcpAnswer(ack))}},
               "a reset answered with an ACK (RFC 5961 section 3.2)");
    expectNone({.in  = ipv4(broadcastMac, peerMac, peer, subnetBroadcast, 6, tcp(ack)),
                .out = {ipv4(peerMac, ourMac, us, {192, 0, 2, 9}, 6, tcpAnswer(ack))}},
               "a segment to someone else, sent meanwhile, is no answer");
}

void testSources() {
    std::printf(
      "sources that name no single host: RFC 1122 section 3.2.1.3, RFC 4291 section 2.7\n");
    for(V4 const& source :
        {
          V4{  0,   0,   0,   0},
          V4{127,   0,   0,   1},
          V4{224,   0,   0, 251},
          V4{240,   0,   0,   1},
          V4{255, 255, 255, 255},
          subnetBroadcast
    })
    {
        auto const name = std::to_string(source[0]) + "." + std::to_string(source[1]) + "."
                        + std::to_string(source[2]) + "." + std::to_string(source[3]);
        expectRule({.in  = ipv4(ourMac, peerMac, source, us, 17, udp(53)),
                    .out = {ipv4(peerMac, ourMac, us, source, 17, udp(40000))}},
                   "no single host",
                   "a datagram from " + name + " answered to it");
    }
    expectRule({.in  = ipv6(ourMac, peerMac, allNodes, us6, 17, udp(53)),
                .out = {ipv6(allNodesMac, ourMac, us6, allNodes, 17, udp(40000))}},
               "no single host",
               "a datagram from ff02::1 answered to it");
    expectNone({.in  = ipv4(ourMac, peerMac, peer, us, 17, udp(53)),
                .out = {ipv4(peerMac, ourMac, us, peer, 17, udp(40000))}},
               "a datagram from a host answered to it");
    expectNone({.in  = ipv4(broadcastMac, peerMac, {0, 0, 0, 0}, {255, 255, 255, 255}, 17, udp(67)),
                .out = {ipv4(broadcastMac, ourMac, us, {255, 255, 255, 255}, 17, udp(68))}},
               "a DHCP discovery from 0.0.0.0 answered to the broadcast, not to 0.0.0.0");
    ReactionCheck::Ours const point{
      .ip   = us,
      .mask = {255, 255, 255, 254}
    };
    ReactionCheck::Judge j;
    j.begin(ipv4(ourMac, peerMac, {192, 0, 2, 51}, us, 6, tcp(syn)), point, {});
    j.sent(ipv4(peerMac, ourMac, us, {192, 0, 2, 51}, 6, tcpAnswer(syn | ack)));
    check(!j.end({}),
          "a /31 has no broadcast address: its other host answered (RFC 3021 section 2.1)");
}

void testIcmp() {
    std::printf("ICMP errors: RFC 1122 section 3.2.2\n");
    auto const datagram = udp();
    auto const error    = ipv4(peerMac, ourMac, us, peer, 1, icmp(3, 3, datagram));
    auto const errors1  = ReactionCheck::Counts{.icmpErrorsSent = 1};
    expectNone(
      {.in = ipv4(ourMac, peerMac, peer, us, 17, datagram), .out = {error}, .after = errors1},
      "a datagram to a closed port answered with Port Unreachable");
    expectRule({.in = ipv4(broadcastMac, peerMac, peer, us, 17, datagram), .out = {error}},
               "ICMP",
               "... but not one in a link-layer broadcast");
    expectRule(
      {.in = ipv4(broadcastMac, peerMac, peer, subnetBroadcast, 17, datagram), .after = errors1},
      "ICMP",
      "... nor one to the subnet broadcast (decided, parked)");
    expectRule({.in = ipv4(ourMac, peerMac, peer, {239, 1, 2, 3}, 17, datagram), .out = {error}},
               "ICMP",
               "... nor one to a group");
    expectRule({.in = ipv4(ourMac, peerMac, peer, us, 1, icmp(3, 1, datagram)), .out = {error}},
               "ICMP",
               "... nor an ICMP error");
    expectNone({.in  = ipv4(ourMac, peerMac, peer, us, 1, icmp(8, 0)),
                .out = {ipv4(peerMac, ourMac, us, peer, 1, icmp(0, 0))}},
               "an echo request answered with a reply: no error");
    expectRule({.in = ipv4(ourMac, peerMac, peer, us, 17, datagram, 0x0002), .after = errors1},
               "ICMP",
               "... nor a piece past the first");
    expectNone(
      {
        .in    = ipv4(ourMac, peerMac, peer, us, 17, datagram, 0x0002),
        .out   = {error},
        .after = {.icmpErrorsSent = 1, .reassembled = 1}
    },
      "a last piece that completes a datagram: the datagram is answered");
    expectNone({.in    = ipv4(ourMac, peerMac, peer, us, 17, datagram, 0x2000),
                .out   = {error},
                .after = errors1},
               "a first piece (MF, offset 0) is no later piece");
}

void testIcmpv6() {
    std::printf("ICMPv6 errors: RFC 4443 section 2.4 (e)\n");
    auto const datagram    = udp();
    auto const unreachable = ipv6(peerMac, ourMac, us6, peer6, 58, icmp(1, 4, datagram));
    auto const one         = ReactionCheck::Counts{.icmpv6ErrorsSent = 1};
    expectNone(
      {.in = ipv6(ourMac, peerMac, peer6, us6, 17, datagram), .out = {unreachable}, .after = one},
      "a packet to a closed port answered with Port Unreachable");
    expectRule({.in    = ipv6(ourMac, peerMac, peer6, allNodes, 17, datagram),
                .out   = {unreachable},
                .after = one},
               "ICMPv6",
               "(e.3) ... but not one to a multicast address");
    expectRule({.in = ipv6(allNodesMac, peerMac, peer6, us6, 17, datagram), .after = one},
               "ICMPv6",
               "(e.4) ... nor one in a link multicast (decided, parked)");
    expectRule({.in    = ipv6(ourMac, peerMac, peer6, us6, 58, icmp(1, 4, datagram)),
                .out   = {unreachable},
                .after = one},
               "ICMPv6",
               "(e.1) ... nor an ICMPv6 error");
    expectRule({.in    = ipv6(ourMac, peerMac, peer6, us6, 58, icmp(137, 0)),
                .out   = {unreachable},
                .after = one},
               "ICMPv6",
               "(e.2) ... nor a Redirect");
    expectRule({.in = ipv6(ourMac, peerMac, V6{}, us6, 17, datagram), .after = one},
               "ICMPv6",
               "(e.6) ... nor one from ::");
    auto const tooBig  = ipv6(peerMac, ourMac, us6, peer6, 58, icmp(2, 0, datagram));
    auto const option2 = ipv6(peerMac, ourMac, us6, peer6, 58, icmp(4, 2, datagram));
    auto const option0 = ipv6(peerMac, ourMac, us6, peer6, 58, icmp(4, 0, datagram));
    expectNone(
      {.in = ipv6(ourMac, peerMac, peer6, allNodes, 17, datagram), .out = {tooBig}, .after = one},
      "(e.3) the exception: a Packet Too Big about a multicast packet");
    expectNone(
      {.in = ipv6(allNodesMac, peerMac, peer6, us6, 17, datagram), .out = {option2}, .after = one},
      "(e.4) the exception: a Parameter Problem code 2 about a link multicast");
    expectRule(
      {.in = ipv6(ourMac, peerMac, peer6, allNodes, 17, datagram), .out = {option0}, .after = one},
      "ICMPv6",
      "a Parameter Problem code 0 is no exception");
    expectRule({.in    = ipv6(ourMac, peerMac, peer6, us6, 58, icmp(1, 4, datagram)),
                .out   = {tooBig},
                .after = one},
               "ICMPv6",
               "(e.1) has no exception");
    expectRule({.in    = ipv6(ourMac, peerMac, peer6, allNodes, 17, datagram),
                .out   = {tooBig},
                .after = {.icmpv6ErrorsSent = 2}},
               "ICMPv6",
               "one exception seen, two errors decided");
    // A hop-by-hop header in front: the upper layer is found behind it (RFC 8200 section 4.3).
    auto const hopByHop = join({octets({58, 0, 1, 4, 0, 0, 0, 0}), icmp(1, 4, datagram)});
    expectRule(
      {.in = ipv6(ourMac, peerMac, peer6, us6, 0, hopByHop), .out = {unreachable}, .after = one},
      "ICMPv6",
      "(e.1) an ICMPv6 error behind a hop-by-hop header");
    // An error the stack queued for a neighbour still being resolved goes out when a Neighbor Solicitation brings
    // that neighbour's link-layer address (RFC 4861 section 7.2.2): the answer to an earlier packet, not to the
    // solicitation - which is to a group (its solicited-node address) and may not be answered with an error.
    auto const solicitation = icmp(135, 0, join({octets(us6), octets({1, 1}), octets(peerMac)}));
    auto const released     = ipv6(peerMac, ourMac, us6, peer6, 58, icmp(4, 1, datagram));
    expectNone(
      {.in = ipv6(allNodesMac, peerMac, peer6, allNodes, 58, solicitation), .out = {released}},
      "an error queued for an earlier packet, sent when a solicitation resolves its next hop");
    expectRule({.in    = ipv6(allNodesMac, peerMac, peer6, allNodes, 58, solicitation),
                .out   = {released},
                .after = one},
               "ICMPv6",
               "... but one decided for the solicitation is its answer");
    // A piece past the first: no upper layer to see.
    auto const piece = join({octets({17, 0, 0, 8, 0, 0, 0, 1}), datagram});
    check(ReactionCheck::read(ipv6(ourMac, peerMac, peer6, us6, 44, piece), ours).laterPiece,
          "an IPv6 piece at offset 8 is a later piece");
}

}   // namespace

int main() {
    testTcp();
    testSources();
    testIcmp();
    testIcmpv6();
    std::printf("%d checks, %d failed\n%s\n", checks, failures, failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}

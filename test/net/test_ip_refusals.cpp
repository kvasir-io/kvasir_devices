// What the IP layers refuse, and that a refused answer costs nothing.
//
// Nothing is for the unspecified address. RFC 1122 section 3.2.1.3 (a): { 0, 0 } "MUST NOT be sent, except as a
// source address"; RFC 4291 section 2.5.2: "The unspecified address must not be used as the destination address of
// IPv6 packets". While the host had no address - a lease run out leaves `host.ip` 0.0.0.0, a link change leaves the
// link-local address under test (::) - each IP layer compared the destination with that address and took 0.0.0.0
// or :: as its own: such a packet reached a socket, was answered with a port unreachable or a Parameter Problem, or
// had its echo answered, each spending a token of a budget on an answer that had no address to leave from.
//
// And an answer that cannot leave - no address of ours, no route to the sender - is not one the stack decided to
// send: it spent a token of its budget and counted itself sent before the send refused it. Each answer now asks
// the layer first (Ipv4Layer::canSendTo, Ipv6Layer::canSendFrom).
//
// And nothing comes from the unspecified address but address configuration: an answer to a sender of 0.0.0.0 or ::
// is none at all - through the gateway or the router it went TO the unspecified address. Each answer refused one on
// its own; the IP layers drop it on arrival now, as a martian, unless it went to the limited broadcast or a group.
//
// Every check holds the counters that moved against the ones that should have, all of them, by name.

#include "HostEnvironment.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Counts = std::map<std::string, std::uint32_t, std::less<>>;

[[nodiscard]] std::string text(Counts const& counts) {
    std::string out;
    for(auto const& [name, value] : counts) {
        out += (out.empty() ? "" : ", ") + name + " " + std::to_string(value);
    }
    return out.empty() ? "nothing" : out;
}

MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  peerMac{"02:00:00:00:00:02"};
MacAddress const  gatewayMac{"02:00:00:00:00:aa"};
Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};
Ipv4Address const gatewayIp{"192.0.2.1"};
// Off the /25 the tests below give the host, and no gateway to reach it through.
Ipv4Address const farIp{"192.0.2.200"};
Ipv6Address const peerIp6{"fe80::2"};
Ipv6Address const routerIp6{"fe80::1"};
// Off-link: no prefix of the host's, and no router until a test gives it one.
Ipv6Address const farIp6{"2001:db8::7"};
Ipv6Address const allNodes{"ff02::1"};

constexpr std::uint16_t openPort   = 9000;
constexpr std::uint16_t closedPort = 9999;
constexpr std::uint8_t  udp        = 17;
constexpr std::uint8_t  icmp       = 1;
constexpr std::uint8_t  igmp       = 2;
constexpr std::uint8_t  icmpv6     = 58;
constexpr std::uint8_t  experiment
  = 253;   // RFC 3692: a protocol number for experiments, which nothing here takes

// ----- frames -----------------------------------------------------------------------------------------------------

[[nodiscard]] std::vector<std::byte> ipv4(Ipv4Address                src,
                                          Ipv4Address                dst,
                                          std::uint8_t               protocol,
                                          std::span<std::byte const> payload,
                                          MacAddress const&          to = ourMac) {
    std::vector<std::byte> frame(14 + 20 + payload.size());
    std::ranges::copy(to.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + payload.size()));
    frame[14 + 8] = std::byte{64};
    frame[14 + 9] = static_cast<std::byte>(protocol);
    std::ranges::copy(src.octets, frame.begin() + 14 + 12);
    std::ranges::copy(dst.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(payload, frame.begin() + 14 + 20);
    return frame;
}

[[nodiscard]] std::vector<std::byte> ipv6(Ipv6Address const&         src,
                                          Ipv6Address const&         dst,
                                          std::uint8_t               nextHeader,
                                          std::span<std::byte const> payload) {
    std::vector<std::byte> frame(14 + 40 + payload.size());
    // RFC 2464 section 7: a group's hardware address is 33:33 and the group's last four octets.
    MacAddress to = ourMac;
    if(dst.isMulticast()) {
        to = MacAddress{"33:33:00:00:00:00"};
        for(std::size_t i = 0; i < 4; ++i) { to.octets[2 + i] = dst.bytes[12 + i]; }
    }
    std::ranges::copy(to.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(payload.size()));
    frame[14 + 6] = static_cast<std::byte>(nextHeader);
    frame[14 + 7] = std::byte{64};
    std::ranges::copy(src.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(dst.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(payload, frame.begin() + 14 + 40);
    return frame;
}

// A UDP datagram of eight octets from port 40000; its checksum over the pseudo header of either family.
[[nodiscard]] std::vector<std::byte> udpDatagram(IpAddr const& src,
                                                 IpAddr const& dst,
                                                 std::uint16_t port) {
    std::vector<std::byte> out(8 + 8, std::byte{0x5a});
    storeBigEndian<std::uint16_t>(out, 0, 40000);
    storeBigEndian<std::uint16_t>(out, 2, port);
    storeBigEndian<std::uint16_t>(out, 4, static_cast<std::uint16_t>(out.size()));
    storeBigEndian<std::uint16_t>(out, 6, 0);
    storeBigEndian<std::uint16_t>(out,
                                  6,
                                  l4ChecksumIp(src, dst, udp, std::span<std::byte const>{out}));
    return out;
}

// An echo request (RFC 792 type 8, RFC 4443 type 128), with its checksum.
[[nodiscard]] std::vector<std::byte> echoRequest(IpAddr const& src,
                                                 IpAddr const& dst) {
    std::vector<std::byte> out(8 + 8, std::byte{0x61});
    out[0] = std::byte{dst.isV4() ? std::uint8_t{8} : std::uint8_t{128}};
    out[1] = std::byte{0};
    storeBigEndian<std::uint16_t>(out, 2, 0);
    storeBigEndian<std::uint16_t>(out, 4, 0xbeef);
    storeBigEndian<std::uint16_t>(out, 6, 7);
    std::uint16_t const sum = dst.isV4()
                              ? ipChecksum(std::span<std::byte const>{out})
                              : l4ChecksumIp(src, dst, icmpv6, std::span<std::byte const>{out});
    storeBigEndian<std::uint16_t>(out, 2, sum);
    return out;
}

[[nodiscard]] std::vector<std::byte> udp4(Ipv4Address   src,
                                          Ipv4Address   dst,
                                          std::uint16_t port,
                                          MacAddress    to = ourMac) {
    auto const datagram = udpDatagram(IpAddr{src}, IpAddr{dst}, port);
    return ipv4(src, dst, udp, datagram, to);
}

[[nodiscard]] std::vector<std::byte> echo4(Ipv4Address src,
                                           Ipv4Address dst) {
    auto const message = echoRequest(IpAddr{src}, IpAddr{dst});
    return ipv4(src, dst, icmp, message);
}

[[nodiscard]] std::vector<std::byte> udp6(Ipv6Address const& src,
                                          Ipv6Address const& dst,
                                          std::uint16_t      port) {
    auto const datagram = udpDatagram(IpAddr{src}, IpAddr{dst}, port);
    return ipv6(src, dst, udp, datagram);
}

[[nodiscard]] std::vector<std::byte> echo6(Ipv6Address const& src,
                                           Ipv6Address const& dst) {
    auto const message = echoRequest(IpAddr{src}, IpAddr{dst});
    return ipv6(src, dst, icmpv6, message);
}

// A packet with a next header nothing here takes: answered with a Parameter Problem (RFC 8200 section 4).
[[nodiscard]] std::vector<std::byte> unknown6(Ipv6Address const& src,
                                              Ipv6Address const& dst) {
    std::array<std::byte, 8> const payload{};
    return ipv6(src, dst, experiment, payload);
}

// ----- the host ---------------------------------------------------------------------------------------------------

struct Board {
    NetFuzz::NullLink                                link;
    Kvasir::Net::UdpSocket<NetFuzz::NullLink::Stack> socket;

    Board()
      : link{}
      , socket{open(link)} {
        auto& stack = link.stack;
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        stack.arp.insert(gatewayIp, gatewayMac, FuzzClock::now());
        stack.ndp.insert(peerIp6, peerMac, FuzzClock::now());
        stack.ndp.insert(routerIp6, gatewayMac, FuzzClock::now());
        link.transmitted = 0;
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    static Kvasir::Net::UdpSocket<NetFuzz::NullLink::Stack> open(NetFuzz::NullLink& on) {
        FuzzClock::reset();
        return on.stack.openUdp(openPort);
    }

    [[nodiscard]] auto& stack() { return link.stack; }

    [[nodiscard]] auto& host() { return link.stack.host; }

    [[nodiscard]] Counts counted() {
        Counts all;
        host().stats.forEach([&](std::string_view name, std::uint32_t value) {
            all.emplace(std::string{name}, value);
        });
        return all;
    }

    // One frame in; exactly these counters moved, by exactly this much (frames_sent aside: the frames are counted
    // by the link), and this many frames went out.
    void expect(std::vector<std::byte> frame,
                Counts const&          wanted,
                std::size_t            sent,
                std::string const&     what) {
        // What an earlier frame left at the open port is read first: a full queue would drop this one.
        while(socket.receive()) {}
        auto const        before      = counted();
        std::size_t const transmitted = link.transmitted;
        link.receive(std::span<std::byte>{frame});
        Counts moved;
        for(auto const& [name, value] : counted()) {
            if(name == "frames_sent") { continue; }
            if(value != before.at(name)) { moved[name] = value - before.at(name); }
        }
        std::size_t const out = link.transmitted - transmitted;
        bool const        ok  = moved == wanted && out == sent;
        check(
          ok,
          what + (ok ? "" : " - moved: " + text(moved) + " - frames sent: " + std::to_string(out)));
    }
};

// ----- nothing is for the unspecified address ---------------------------------------------------------------------

void testNothingIsForTheUnspecifiedIpv4Address() {
    std::printf("nothing is for 0.0.0.0\n");
    Ipv4Address const nowhere{};
    Counts const      notForUs{
      {          "frames_received", 1},
      {"frames_dropped_not_for_us", 1}
    };
    {
        // What an expired lease leaves (DhcpClient::service): the address gone, the gateway and the mask kept.
        Board board;
        board.host().ip = Ipv4Address{};
        board.expect(udp4(peerIp, nowhere, openPort),
                     notForUs,
                     0,
                     "no address: a datagram to 0.0.0.0 at an open port");
        board.expect(udp4(peerIp, nowhere, closedPort),
                     notForUs,
                     0,
                     "at a closed port: no port unreachable decided or refused");
        auto const replies = board.stack().ipv4.replyBudget.available();
        auto const errors  = board.stack().ipv4.errorBudget.available();
        board.expect(echo4(peerIp, nowhere), notForUs, 0, "an echo request to 0.0.0.0");
        board.expect(ipv4(peerIp, nowhere, experiment, std::array<std::byte, 8>{}),
                     notForUs,
                     0,
                     "a protocol nothing takes, to 0.0.0.0");
        // The mask is kept: 0.0.0.255 has every host bit set on the subnet 0.0.0.0/24.
        board.expect(udp4(peerIp, Ipv4Address{"0.0.0.255"}, openPort),
                     notForUs,
                     0,
                     "0.0.0.255, the broadcast address of 0.0.0.0 under the mask that is kept");
        check(board.stack().ipv4.replyBudget.available() == replies
                && board.stack().ipv4.errorBudget.available() == errors,
              "no token of either budget spent");
        check(!board.host().isOurUnicast(IpAddr{nowhere}), "0.0.0.0 is no unicast address of ours");

        // What address configuration needs while there is none: the limited broadcast (RFC 2131 section 4.1, the
        // BROADCAST bit).
        board.expect(udp4(peerIp,
                          Ipv4Address{
                            "255.255.255.255"
        },
                          openPort,
                          MacAddress{"ff:ff:ff:ff:ff:ff"}),
                     {{"frames_received", 1}, {"udp_datagrams_received", 1}},
                     0,
                     "control: the limited broadcast is still taken");
    }
    {
        Board board;
        board.expect(udp4(peerIp, nowhere, openPort),
                     notForUs,
                     0,
                     "with an address: a datagram to 0.0.0.0, the same");
        board.expect(udp4(peerIp, ourIp, openPort),
                     {
                       {       "frames_received", 1},
                       {"udp_datagrams_received", 1}
        },
                     0,
                     "control: a datagram to our address is taken");
    }
}

void testNothingIsForTheUnspecifiedIpv6Address() {
    std::printf("nothing is for ::\n");
    Ipv6Address const nowhere{};
    Counts const      notForUs{
      {          "frames_received", 1},
      {"frames_dropped_not_for_us", 1}
    };
    {
        // The link-local address under its test, as Slaac::restart leaves it after a link change.
        Board board;
        board.host().v6LinkLocal = Ipv6Address{};
        auto const replies       = board.stack().ipv6.replyBudget.available();
        auto const errors        = board.stack().ipv6.errorBudget.available();
        board.expect(udp6(peerIp6, nowhere, openPort),
                     notForUs,
                     0,
                     "no link-local address: a datagram to :: at an open port");
        board.expect(udp6(peerIp6, nowhere, closedPort),
                     notForUs,
                     0,
                     "at a closed port: no port unreachable decided or refused");
        board.expect(echo6(peerIp6, nowhere), notForUs, 0, "an echo request to ::");
        board.expect(unknown6(peerIp6, nowhere),
                     notForUs,
                     0,
                     "a next header nothing takes: no Parameter Problem");
        check(board.stack().ipv6.replyBudget.available() == replies
                && board.stack().ipv6.errorBudget.available() == errors,
              "no token of either budget spent");
        check(!board.host().isOurUnicast(IpAddr{nowhere}), ":: is no unicast address of ours");

        // An echo to all nodes is taken - and there is no source for its reply: asked before the token.
        board.expect(echo6(peerIp6, allNodes),
                     {
                       {           "frames_received", 1},
                       {           "icmpv6_received", 1},
                       {"icmpv6_echo_replies_unsent", 1},
                       {              "ip_no_source", 1}
        },
                     0,
                     "an echo to all nodes: unanswered, no address to answer from");
        check(board.stack().ipv6.replyBudget.available() == replies,
              "and no reply token spent on it");
    }
    {
        Board board;
        board.expect(udp6(peerIp6, nowhere, openPort),
                     notForUs,
                     0,
                     "with an address: a datagram to ::, the same");
        board.expect(udp6(peerIp6, board.host().v6LinkLocal, openPort),
                     {
                       {       "frames_received", 1},
                       {"udp_datagrams_received", 1}
        },
                     0,
                     "control: a datagram to our link-local address is taken");
    }
}

// ----- an answer that cannot leave costs nothing ------------------------------------------------------------------

void testAnIpv4AnswerThatCannotLeaveCostsNothing() {
    std::printf("an IPv4 answer that cannot leave\n");
    Board board;
    auto& v4             = board.stack().ipv4;
    board.host().subnet  = SubnetMask{Ipv4Address{"255.255.255.128"}};
    board.host().gateway = Gateway{};
    auto const errors    = v4.errorBudget.available();
    auto const replies   = v4.replyBudget.available();
    board.expect(udp4(farIp, ourIp, closedPort),
                 {
                   {      "frames_received", 1},
                   {"udp_dropped_no_socket", 1},
                   {          "ip_no_route", 1}
    },
                 0,
                 "no route to the sender: no port unreachable, refused once");
    board.expect(echo4(farIp, ourIp),
                 {
                   {         "frames_received", 1},
                   {           "icmp_received", 1},
                   {"icmp_echo_replies_unsent", 1},
                   {             "ip_no_route", 1}
    },
                 0,
                 "an echo request: unanswered, refused once");
    check(v4.errorBudget.available() == errors && v4.replyBudget.available() == replies,
          "no token spent on either");

    board.host().gateway = Gateway{gatewayIp};
    board.expect(udp4(farIp, ourIp, closedPort),
                 {
                   {      "frames_received", 1},
                   {"udp_dropped_no_socket", 1},
                   {     "icmp_errors_sent", 1}
    },
                 1,
                 "control, through a gateway: the port unreachable goes");
    board.expect(echo4(farIp, ourIp),
                 {
                   {  "frames_received", 1},
                   {    "icmp_received", 1},
                   {"icmp_echo_replies", 1}
    },
                 1,
                 "and the echo reply");
    check(v4.errorBudget.available() + 1 == errors && v4.replyBudget.available() + 1 == replies,
          "one token each");
}

void testAnIpv6AnswerThatCannotLeaveCostsNothing() {
    std::printf("an IPv6 answer that cannot leave\n");
    Board             board;
    auto&             v6      = board.stack().ipv6;
    Ipv6Address const us      = board.host().v6LinkLocal;
    auto const        errors  = v6.errorBudget.available();
    auto const        replies = v6.replyBudget.available();
    board.expect(udp6(farIp6, us, closedPort),
                 {
                   {      "frames_received", 1},
                   {"udp_dropped_no_socket", 1},
                   {          "ip_no_route", 1}
    },
                 0,
                 "no route to the sender: no port unreachable, refused once");
    board.expect(unknown6(farIp6, us),
                 {
                   {    "frames_received", 1},
                   {"ip_unknown_protocol", 1},
                   {        "ip_no_route", 1}
    },
                 0,
                 "a next header nothing takes: no Parameter Problem, refused once");
    board.expect(echo6(farIp6, us),
                 {
                   {           "frames_received", 1},
                   {           "icmpv6_received", 1},
                   {"icmpv6_echo_replies_unsent", 1},
                   {               "ip_no_route", 1}
    },
                 0,
                 "an echo request: unanswered, refused once");
    check(v6.errorBudget.available() == errors && v6.replyBudget.available() == replies,
          "no token spent on any");

    board.host().v6Router = routerIp6;
    board.expect(udp6(farIp6, us, closedPort),
                 {
                   {      "frames_received", 1},
                   {"udp_dropped_no_socket", 1},
                   {   "icmpv6_errors_sent", 1}
    },
                 1,
                 "control, through a router: the port unreachable goes");
    board.expect(unknown6(farIp6, us),
                 {
                   {    "frames_received", 1},
                   {"ip_unknown_protocol", 1},
                   { "icmpv6_errors_sent", 1}
    },
                 1,
                 "and the Parameter Problem");
    board.expect(echo6(farIp6, us),
                 {
                   {    "frames_received", 1},
                   {    "icmpv6_received", 1},
                   {"icmpv6_echo_replies", 1}
    },
                 1,
                 "and the echo reply");
    check(v6.errorBudget.available() + 2 == errors && v6.replyBudget.available() + 1 == replies,
          "a token each");
}

// ----- nothing comes from the unspecified address but address configuration ---------------------------------------
//
// Linux takes a datagram from 0.0.0.0 to the limited broadcast only (v6.12 net/ipv4/route.c, ip_route_input_slow:
// "Accept zero addresses only to limited broadcast", ipv4_is_zeronet(saddr) -> martian_source), and to a group in
// 224.0.0.0/24 or as IGMP (ip_mc_validate_source). What a host without an address sends is a DHCP message to the
// limited broadcast (RFC 2131 section 4.1); 0.0.0.0 "MUST NOT be sent, except as a source address as part of an
// initialization procedure" (RFC 1122 section 3.2.1.3 (a)). Anything else from there came from no host: each
// answer to it - an echo reply, a Port Unreachable, a reset - left TO 0.0.0.0 through the gateway.
//
// IPv6: the unspecified source is "any IPv6 packets sent by an initializing host before it has learned its own
// address" (RFC 4291 section 2.5.2) - the duplicate address probe, which goes to a solicited-node group (RFC 4861
// section 7.1.1: "If the IP source address is the unspecified address, the IP destination address is a
// solicited-node multicast address"), the MLD report (RFC 3590) and the Router Solicitation (RFC 4861 section
// 6.1.1), all to groups. Linux has no rule for it (v6.12 net/ipv6/ip6_input.c, ip6_rcv_core); a unicast packet from
// :: is a martian here, like its IPv4 twin.

[[nodiscard]] MacAddress groupMac(Ipv4Address group) {
    // RFC 1112 section 6.4: 01-00-5E and the group's low 23 bits.
    MacAddress mac{"01:00:5e:00:00:00"};
    mac.octets[3] = group.octets[1] & std::byte{0x7f};
    mac.octets[4] = group.octets[2];
    mac.octets[5] = group.octets[3];
    return mac;
}

// An IGMPv2 Membership Query (RFC 2236 section 2: type 0x11, max response time, checksum, group).
[[nodiscard]] std::vector<std::byte> igmpQuery(Ipv4Address src,
                                               Ipv4Address group) {
    std::array<std::byte, 8> message{};
    message[0] = std::byte{0x11};
    message[1] = std::byte{100};
    std::ranges::copy(group.octets, std::span{message}.subspan(4).begin());
    storeBigEndian<std::uint16_t>(message, 2, ipChecksum(std::span<std::byte const>{message}));
    return ipv4(src, group, igmp, message, groupMac(group));
}

void testNothingComesFromTheUnspecifiedIpv4Address() {
    std::printf("nothing comes from 0.0.0.0 but address configuration\n");
    Board             board;
    auto&             v4 = board.stack().ipv4;
    Ipv4Address const nowhere{};
    Ipv4Address const joined{"239.1.2.3"};
    auto const        errors  = v4.errorBudget.available();
    auto const        replies = v4.replyBudget.available();
    check(board.stack().joinMulticast(IpAddr{joined}), "a group beyond 224.0.0.0/24 joined");
    Counts const martian{
      {       "frames_received", 1},
      {"frames_dropped_martian", 1}
    };
    board.expect(udp4(nowhere, ourIp, openPort),
                 martian,
                 0,
                 "a datagram from 0.0.0.0 to our address: a martian");
    board.expect(udp4(nowhere, ourIp, closedPort),
                 martian,
                 0,
                 "at a closed port: no port unreachable decided");
    board.expect(echo4(nowhere, ourIp),
                 martian,
                 0,
                 "an echo request from 0.0.0.0: no reply decided");
    board.expect(ipv4(nowhere, ourIp, experiment, std::array<std::byte, 8>{}),
                 martian,
                 0,
                 "a protocol nothing takes, from 0.0.0.0");
    board.expect(
      udp4(nowhere, Ipv4Address{"192.0.2.255"}, openPort, MacAddress{"ff:ff:ff:ff:ff:ff"}),
      martian,
      0,
      "to our subnet's broadcast address: a martian");
    board.expect(udp4(nowhere, joined, openPort, groupMac(joined)),
                 martian,
                 0,
                 "to a joined group beyond 224.0.0.0/24: a martian");
    check(v4.errorBudget.available() == errors && v4.replyBudget.available() == replies,
          "no token of either budget spent");

    // What stays: address configuration and the link's own groups.
    Counts const taken{
      {       "frames_received", 1},
      {"udp_datagrams_received", 1}
    };
    board.expect(udp4(nowhere, limitedBroadcast, openPort, MacAddress{"ff:ff:ff:ff:ff:ff"}),
                 taken,
                 0,
                 "to the limited broadcast: taken, a DHCP client's");
    board.expect(udp4(nowhere, allHostsMulticast, openPort, groupMac(allHostsMulticast)),
                 taken,
                 0,
                 "to a group in 224.0.0.0/24: taken");
    board.expect(
      igmpQuery(nowhere, joined),
      {
        {"frames_received", 1},
        {  "igmp_received", 1}
    },
      1,
      "an IGMP query from 0.0.0.0 to the joined group: taken and answered with a report");
    // 0.0.0.0 alone: Linux's ipv4_is_zeronet is `addr == 0` (v6.12 include/linux/in.h), the rest of 0.0.0.0/8 a
    // source like any other.
    board.expect(udp4(Ipv4Address{"0.1.2.3"}, ourIp, openPort),
                 taken,
                 0,
                 "control: from 0.1.2.3, in 0.0.0.0/8 but not 0.0.0.0, taken");
}

void testNothingComesFromTheUnspecifiedIpv6Address() {
    std::printf("nothing comes from :: but address configuration\n");
    Board             board;
    auto&             v6 = board.stack().ipv6;
    Ipv6Address const us = board.host().v6LinkLocal;
    Ipv6Address const nowhere{};
    // With a router, an answer to :: had a way out: what is refused below is refused for its source alone.
    board.host().v6Router = routerIp6;
    auto const   errors   = v6.errorBudget.available();
    auto const   replies  = v6.replyBudget.available();
    Counts const martian{
      {       "frames_received", 1},
      {"frames_dropped_martian", 1}
    };
    board.expect(udp6(nowhere, us, openPort),
                 martian,
                 0,
                 "a datagram from :: to our address: a martian");
    board.expect(udp6(nowhere, us, closedPort),
                 martian,
                 0,
                 "at a closed port: no port unreachable decided");
    board.expect(echo6(nowhere, us),
                 martian,
                 0,
                 "an echo request from :: to our address: no reply decided");
    board.expect(unknown6(nowhere, us),
                 martian,
                 0,
                 "a next header nothing takes, from ::: no Parameter Problem");
    check(v6.errorBudget.available() == errors && v6.replyBudget.available() == replies,
          "no token of either budget spent");

    // To a group it is taken - a duplicate address probe, an MLD report - and still never answered.
    board.expect(udp6(nowhere, allNodes, openPort),
                 {
                   {       "frames_received", 1},
                   {"udp_datagrams_received", 1}
    },
                 0,
                 "a datagram from :: to all nodes: taken");
    board.expect(echo6(nowhere, allNodes),
                 {
                   {           "frames_received", 1},
                   {           "icmpv6_received", 1},
                   {"icmpv6_echo_replies_unsent", 1}
    },
                 0,
                 "an echo request from :: to all nodes: unanswered, no reply to ::");
    board.expect(
      unknown6(nowhere, allNodes),
      {
        {    "frames_received", 1},
        {"ip_unknown_protocol", 1}
    },
      0,
      "a next header nothing takes, from :: to all nodes: no Parameter Problem to a group");
    check(v6.errorBudget.available() == errors && v6.replyBudget.available() == replies,
          "and no token spent on them");
}

// ----- an answer that waits for the neighbour is sent ---------------------------------------------------------------

// A reply or a datagram to a neighbour whose hardware address is not known yet waits in the neighbour cache and
// leaves with the answer (Dispatch::parked): handed over, as Linux's neigh_resolve_output returns 0 for a frame
// __neigh_event_send queued (v6.12 net/core/neighbour.c). The layers above used to see `false` for it: the echo
// reply was counted unsent although it left a moment later, the datagram refused although it arrived.
void testAnAnswerThatWaitsForTheNeighbourIsSent() {
    std::printf("an answer that waits for the neighbour is sent\n");
    Ipv4Address const stranger{"192.0.2.61"};   // on the link, never heard of
    Ipv6Address const stranger6{"fe80::3"};
    {
        Board board;
        board.expect(
          echo4(stranger, ourIp),
          {
            {  "frames_received", 1},
            {    "icmp_received", 1},
            {"icmp_echo_replies", 1}
        },
          1,
          "IPv4: an echo reply parked behind ARP is a reply, the ARP request the frame that left");
        check(board.stack().arp.pendingFor(stranger), "and the reply waits for the answer");
        board.stack().arp.learn(stranger, peerMac, FuzzClock::now());
        check(board.link.transmitted == 2 && !board.stack().arp.pendingFor(stranger),
              "which lets it go");
    }
    {
        Board board;
        board.expect(
          echo6(stranger6,
                Ipv6Address{
                  board.host().v6LinkLocal
        }),
          {{"frames_received", 1}, {"icmpv6_received", 1}, {"icmpv6_echo_replies", 1}},
          1,
          "IPv6: an echo reply parked behind ND is a reply, the solicitation the frame that left");
        check(board.stack().ndp.pendingFor(stranger6), "and the reply waits for the advertisement");
    }
    for(bool const v6 : {false, true}) {
        Board                          board;
        std::array<std::byte, 8> const payload{};
        UdpEndpoint const              to{v6 ? IpAddr{stranger6} : IpAddr{stranger}, 9002};
        auto const                     refused = board.host().stats.udpSendRefused;
        check(board.socket.sendTo(to, std::span<std::byte const>{payload}) == SendResult::queued
                && board.host().stats.udpSendRefused == refused,
              v6 ? "IPv6: a datagram that waits for the neighbour is queued, not refused"
                 : "IPv4: a datagram that waits for the neighbour is queued, not refused");
    }
}

// ::1 "must not be used as the source address in IPv6 packets that are sent outside of a single node" (RFC 4291
// section 2.5.3); Linux drops such a packet arriving on any interface but loopback (v6.12 net/ipv6/ip6_input.c,
// ip6_rcv_core), as it drops 127/8 (Ipv4Layer::plausibleSource). Answered, it left TO ::1 through the link.
void testNothingComesFromTheIpv6Loopback() {
    std::printf("nothing comes from ::1\n");
    Board             board;
    auto&             v6 = board.stack().ipv6;
    Ipv6Address const us = board.host().v6LinkLocal;
    Ipv6Address const loopback{"::1"};
    board.host().v6Router = routerIp6;
    auto const   errors   = v6.errorBudget.available();
    auto const   replies  = v6.replyBudget.available();
    Counts const martian{
      {       "frames_received", 1},
      {"frames_dropped_martian", 1}
    };
    board.expect(udp6(loopback, us, closedPort),
                 martian,
                 0,
                 "a datagram from ::1 at a closed port: a martian");
    board.expect(echo6(loopback, us), martian, 0, "an echo request from ::1: no reply decided");
    board.expect(unknown6(loopback, allNodes),
                 martian,
                 0,
                 "a next header nothing takes, from ::1 to all nodes");
    check(v6.errorBudget.available() == errors && v6.replyBudget.available() == replies,
          "no token of either budget spent");
}

}   // namespace

int main() {
    std::printf("what the IP layers refuse\n");
    testNothingIsForTheUnspecifiedIpv4Address();
    testNothingIsForTheUnspecifiedIpv6Address();
    testAnIpv4AnswerThatCannotLeaveCostsNothing();
    testAnIpv6AnswerThatCannotLeaveCostsNothing();
    testAnAnswerThatWaitsForTheNeighbourIsSent();
    testNothingComesFromTheUnspecifiedIpv4Address();
    testNothingComesFromTheUnspecifiedIpv6Address();
    testNothingComesFromTheIpv6Loopback();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

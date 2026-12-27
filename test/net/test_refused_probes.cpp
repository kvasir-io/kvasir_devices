// A frame the link refuses was not sent.
//
// A driver without room - a full ring, no transmit credit - takes no frame, and the stack's send says so. Three kinds
// of sender did not look:
//
// - The probe for an address or a name that is not ours yet. RFC 5227 section 2.1.1: the address may be used when "by
//   ANNOUNCE_WAIT seconds after the transmission of the last ARP Probe no conflicting ARP Reply or ARP Probe has been
//   received"; RFC 4862 section 5.4: an address is unique if nobody objects "within RetransTimer milliseconds after
//   having sent DupAddrDetectTransmits Neighbor Solicitations"; RFC 6762 section 8.1 the same of a name's three
//   queries. A probe nobody was sent, nobody can object to: the address was taken unasked.
// - The message nobody asks for a second time: the announcement of an address, the DECLINE of one in use, the router
//   solicitation after a change of the attachment.
// - The counters of resets and ICMP errors, which counted one the link refused as sent.
//
// The driver is the test: it takes `room` more frames and refuses the rest. What it took is read from the bytes.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Mdns.hpp"
#include "kvasir/Net/NetStack.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;
using Bytes = std::vector<std::byte>;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// Two solicitations, so that a burst can be taken in part; tiny slots, which a small question fits.
struct TwoSolicitations : NetFuzz::FuzzSizing {
    static constexpr std::uint8_t dadTransmits = 2;
    static constexpr PacketSizing packets{.count = 8, .tinySlots = 4, .largeSlots = 1};
};

using Traits = ResolvedTraits<TwoSolicitations>;

struct Leasing {
    using Traits = ::Traits;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "refused";
    static constexpr DhcpIpConfig     ipConfig{};
};

struct Station {
    using Traits = ::Traits;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "refused";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
    static constexpr bool             enableDhcpv6 = true;
};

MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  peerMac{"02:00:00:00:00:02"};
MacAddress const  everybody{"ff:ff:ff:ff:ff:ff"};
Ipv4Address const peerIp{"192.0.2.1"};
Ipv6Address const peerLl{"fe80::2"};
Ipv4Address const offered{"192.0.2.77"};
Ipv6Address const assigned{"2001:db8::42"};
Ipv6Address const ourLl = linkLocalFromMac(ourMac);

enum class Kind : std::uint8_t {
    other,
    arpProbe,          // RFC 5227 section 1.1: a request whose sender protocol address is all zero
    arpAnnouncement,   // the same section: sender and target protocol address both ours
    dhcp,
    dhcpv6,
    dadProbe,   // RFC 4862 section 5.4.2: a Neighbor Solicitation from the unspecified address
    routerSolicitation,   // RFC 4861 section 4.1: ICMPv6 type 133
    advertisement,        // RFC 4861 section 4.4: ICMPv6 type 136
    membership,           // RFC 2236 section 2 type 0x16, RFC 2710 section 3 type 131
    icmpError,   // RFC 792 types 3, 11, 12; RFC 4443 section 2.1: "error messages" are types 0 to 127
    reset,
    mdnsQuery,
    mdnsResponse,
};

struct Seen {
    Kind                  kind{Kind::other};
    unsigned              type{0};    // of a DHCP or DHCPv6 message
    std::uint32_t         xid{0};     // its transaction id, as it stands in the message
    IpAddr                target{};   // of a probe; of an mDNS message the group it went to
    FuzzClock::time_point at{};
};

[[nodiscard]] unsigned octet(std::span<std::byte const> bytes,
                             std::size_t                at) {
    return at < bytes.size() ? std::to_integer<unsigned>(bytes[at]) : 0U;
}

// RFC 2132 section 9.6: option 53. The options follow the 236 fixed octets of RFC 2131 figure 1 and the cookie.
[[nodiscard]] unsigned dhcpType(std::span<std::byte const> message) {
    for(std::size_t at = 240; at + 2 < message.size() && octet(message, at) != 255;
        at += 2 + octet(message, at + 1))
    {
        if(octet(message, at) == 53) { return octet(message, at + 2); }
    }
    return 0;
}

[[nodiscard]] Seen read(std::span<std::byte const> frame) {
    Seen       seen{.at = FuzzClock::now()};
    auto const body = frame.subspan(14);
    auto const type = loadBigEndian<std::uint16_t>(frame, 12);
    if(type == 0x0806) {
        Ipv4Address const sender{body.subspan(14).first<4>()};
        Ipv4Address const target{body.subspan(24).first<4>()};
        if(sender.isUnspecified()) { seen.kind = Kind::arpProbe; }
        if(sender == target) { seen.kind = Kind::arpAnnouncement; }
        seen.target = IpAddr{target};
        return seen;
    }
    bool const        v6       = type == 0x86dd;
    std::size_t const header   = v6 ? 40 : 20;
    unsigned const    protocol = octet(body, v6 ? 6 : 9);
    auto const        payload  = body.subspan(std::min(header, body.size()));
    if(protocol == 17 && payload.size() > 12) {
        auto const port    = loadBigEndian<std::uint16_t>(payload, 2);
        auto const message = payload.subspan(8);
        if(port == 5353) {
            seen.kind   = (octet(message, 2) & 0x80U) != 0 ? Kind::mdnsResponse : Kind::mdnsQuery;
            seen.target = v6 ? IpAddr{Ipv6Address{body.subspan(24).first<16>()}}
                             : IpAddr{Ipv4Address{body.subspan(16).first<4>()}};
        } else if(port == 67) {
            seen.kind = Kind::dhcp;
            seen.type = dhcpType(message);
            seen.xid  = std::bit_cast<std::uint32_t>(
              std::array{message[4], message[5], message[6], message[7]});
        } else if(port == 547) {
            seen.kind = Kind::dhcpv6;
            seen.type = octet(message, 0);
            seen.xid  = loadBigEndian<std::uint32_t>(message, 0) & 0x00ff'ffffU;
        }
    } else if(protocol == 6 && (octet(payload, 13) & 0x04U) != 0) {
        seen.kind = Kind::reset;
    } else if(protocol == 1) {
        auto const code = octet(payload, 0);
        if(code == 3 || code == 11 || code == 12) { seen.kind = Kind::icmpError; }
    } else if(protocol == 2 && octet(body, 24) == 0x16) {
        seen.kind = Kind::membership;   // behind the Router Alert option: an IP header of 24 octets
        seen.target = IpAddr{Ipv4Address{body.subspan(28).first<4>()}};
    } else if(v6 && protocol == 0 && octet(payload, 8) == 131) {
        seen.kind   = Kind::membership;   // behind the Hop-by-Hop header: 8 octets
        seen.target = IpAddr{Ipv6Address{payload.subspan(16).first<16>()}};
    } else if(protocol == 58) {
        auto const code = octet(payload, 0);
        if(code < 128) { seen.kind = Kind::icmpError; }
        if(code == 133) { seen.kind = Kind::routerSolicitation; }
        if(code == 136) {
            seen.kind   = Kind::advertisement;
            seen.target = IpAddr{Ipv6Address{payload.subspan(8).first<16>()}};
        }
        if(code == 135 && Ipv6Address{body.subspan(8).first<16>()}.isUnspecified()) {
            seen.kind   = Kind::dadProbe;
            seen.target = IpAddr{Ipv6Address{payload.subspan(8).first<16>()}};
        }
    }
    return seen;
}

constexpr std::size_t unlimited = std::numeric_limits<std::size_t>::max();

template<typename Config>
struct Node {
    using Stack = NetStack<FuzzClock, Config>;

    Stack       stack{NetFuzz::testKey(0x5227)};
    std::size_t room{unlimited};
    // While set, `room` is for this kind alone and the rest finds none: IPv6 has probes of its own.
    std::optional<Kind> only{};
    std::vector<Seen>   wire{};

    Node() {
        FuzzClock::reset();
        FuzzClock::advance(1s);
        stack.host.packetSink = PacketSink<Traits>::template bind<&Node::sink>(*this);
        stack.host.mac        = Config::mac;
        if constexpr(requires { Config::ipConfig.ownIp; }) {
            stack.host.ip      = Config::ipConfig.ownIp;
            stack.host.gateway = Config::ipConfig.gateway;
            stack.host.subnet  = Config::ipConfig.subnetMask;
        }
        meet();
    }

    Node(Node const&)            = delete;
    Node& operator=(Node const&) = delete;

    bool sink(Packet<Traits>&& frame) {
        if(room == 0 || (only && read(frame.data()).kind != *only)) { return false; }
        if(room != unlimited) { --room; }
        NetFuzz::requireWellFormed(frame.data(), stack.host.mac);
        wire.push_back(read(frame.data()));
        Packet<Traits> const sent{std::move(frame)};
        return true;
    }

    // The peer is a known neighbour: no question of the cache's stands before what is under test.
    void meet() {
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        stack.ndp.insert(peerLl, peerMac, FuzzClock::now());
    }

    void run(std::chrono::milliseconds time) {
        for(; time.count() > 0; time -= 10ms) {
            FuzzClock::advance(10ms);
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
        }
    }

    void receive(Bytes frame) { stack.onFrame(frame, FuzzClock::now()); }

    [[nodiscard]] std::vector<FuzzClock::time_point> sentAt(Kind kind) const {
        std::vector<FuzzClock::time_point> times;
        for(auto const& seen : wire) {
            if(seen.kind == kind) { times.push_back(seen.at); }
        }
        return times;
    }

    [[nodiscard]] long counter(std::string_view name) const {
        long value = -1;
        stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
            if(n == name) { value = static_cast<long>(v); }
        });
        return value;
    }

    [[nodiscard]] std::size_t count(Kind     kind,
                                    unsigned type = 0) const {
        return static_cast<std::size_t>(std::ranges::count_if(wire, [&](Seen const& seen) {
            return seen.kind == kind && seen.type == type;
        }));
    }

    [[nodiscard]] std::size_t probesFor(Ipv6Address target) const {
        return static_cast<std::size_t>(std::ranges::count_if(wire, [&](Seen const& seen) {
            return seen.kind == Kind::dadProbe && seen.target == IpAddr{target};
        }));
    }

    // The transaction id of the last message of `kind`; 0 before one was sent.
    [[nodiscard]] std::uint32_t xid(Kind kind) const {
        std::uint32_t last = 0;
        for(auto const& seen : wire) {
            if(seen.kind == kind) { last = seen.xid; }
        }
        return last;
    }
};

[[nodiscard]] Bytes ethernet(MacAddress    to,
                             std::uint16_t type,
                             Bytes const&  body) {
    Bytes frame(14 + body.size());
    std::ranges::copy(to.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, type);
    std::ranges::copy(body, frame.begin() + 14);
    return frame;
}

[[nodiscard]] Bytes ipv4(MacAddress   to,
                         Ipv4Address  destination,
                         std::uint8_t protocol,
                         Bytes const& payload) {
    Bytes packet(20 + payload.size());
    packet[0] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(packet, 2, static_cast<std::uint16_t>(packet.size()));
    packet[8] = std::byte{64};
    packet[9] = static_cast<std::byte>(protocol);
    std::ranges::copy(peerIp.octets, packet.begin() + 12);
    std::ranges::copy(destination.octets, packet.begin() + 16);
    storeBigEndian<std::uint16_t>(packet,
                                  10,
                                  ipChecksum(std::span<std::byte const>{packet}.first(20)));
    std::ranges::copy(payload, packet.begin() + 20);
    return ethernet(to, 0x0800, packet);
}

[[nodiscard]] Bytes ipv6(MacAddress   to,
                         Ipv6Address  destination,
                         std::uint8_t next,
                         Bytes const& payload) {
    Bytes packet(40 + payload.size());
    packet[0] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(packet, 4, static_cast<std::uint16_t>(payload.size()));
    packet[6] = static_cast<std::byte>(next);
    packet[7] = std::byte{255};
    std::ranges::copy(peerLl.bytes, packet.begin() + 8);
    std::ranges::copy(destination.bytes, packet.begin() + 24);
    std::ranges::copy(payload, packet.begin() + 40);
    return ethernet(to, 0x86dd, packet);
}

// `message` of an upper layer with its checksum at `at`, over the pseudo header of the family.
template<typename Address>
[[nodiscard]] Bytes summed(Bytes        message,
                           std::size_t  at,
                           Address      destination,
                           std::uint8_t protocol) {
    storeBigEndian<std::uint16_t>(message, at, 0);
    std::uint16_t sum = 0;
    if constexpr(std::same_as<Address, Ipv4Address>) {
        sum = l4Checksum(peerIp, destination, protocol, message);
    } else {
        sum = l4ChecksumV6(peerLl, destination, protocol, message);
    }
    storeBigEndian<std::uint16_t>(message, at, sum);
    return message;
}

template<typename Address>
[[nodiscard]] Bytes udp(Address       destination,
                        std::uint16_t from,
                        std::uint16_t to,
                        Bytes const&  data) {
    Bytes datagram(8 + data.size());
    storeBigEndian<std::uint16_t>(datagram, 0, from);
    storeBigEndian<std::uint16_t>(datagram, 2, to);
    storeBigEndian<std::uint16_t>(datagram, 4, static_cast<std::uint16_t>(datagram.size()));
    std::ranges::copy(data, datagram.begin() + 8);
    return summed(std::move(datagram), 6, destination, 17);
}

template<typename Address>
[[nodiscard]] Bytes syn(Address       destination,
                        std::uint16_t from) {
    Bytes segment(20);
    storeBigEndian<std::uint16_t>(segment, 0, from);
    storeBigEndian<std::uint16_t>(segment, 2, 4711);
    storeBigEndian<std::uint32_t>(segment, 4, 1000);
    segment[12] = std::byte{5U << 4U};
    segment[13] = std::byte{0x02};
    storeBigEndian<std::uint16_t>(segment, 14, 1024);
    return summed(std::move(segment), 16, destination, 6);
}

// An ARP packet of the peer's: RFC 826.
[[nodiscard]] Bytes arp(std::uint16_t operation,
                        Ipv4Address   sender,
                        Ipv4Address   target) {
    Bytes packet(28);
    storeBigEndian<std::uint16_t>(packet, 0, 1);
    storeBigEndian<std::uint16_t>(packet, 2, 0x0800);
    packet[4] = std::byte{6};
    packet[5] = std::byte{4};
    storeBigEndian<std::uint16_t>(packet, 6, operation);
    std::ranges::copy(peerMac.octets, packet.begin() + 8);
    std::ranges::copy(sender.octets, packet.begin() + 14);
    std::ranges::copy(target.octets, packet.begin() + 24);
    return ethernet(everybody, 0x0806, packet);
}

// ---------------------------------------------------------------------------
// DHCPv4: ARP's probes, the DECLINE, the announcement
// ---------------------------------------------------------------------------

constexpr unsigned dhcpDiscover = 1;
constexpr unsigned dhcpOffer    = 2;
constexpr unsigned dhcpRequest  = 3;
constexpr unsigned dhcpDecline  = 4;
constexpr unsigned dhcpAck      = 5;

[[nodiscard]] Bytes dhcpReply(unsigned      type,
                              std::uint32_t xid,
                              std::uint32_t lease) {
    Bytes boot(240);
    boot[0] = std::byte{2};
    boot[1] = std::byte{1};
    boot[2] = std::byte{6};
    std::ranges::copy(std::bit_cast<std::array<std::byte, 4>>(xid), boot.begin() + 4);
    std::ranges::copy(offered.octets, boot.begin() + 16);
    storeBigEndian<std::uint32_t>(boot, 236, 0x6382'5363);
    auto const option = [&](unsigned code, std::span<std::byte const> value) {
        boot.push_back(static_cast<std::byte>(code));
        boot.push_back(static_cast<std::byte>(value.size()));
        boot.insert(boot.end(), value.begin(), value.end());
    };
    std::array const         kind{static_cast<std::byte>(type)};
    std::array<std::byte, 4> seconds{};
    storeBigEndian<std::uint32_t>(seconds, 0, lease);
    option(53, kind);
    option(54, peerIp.octets);
    option(51, seconds);
    option(1, Ipv4Address{"255.255.255.0"}.octets);
    option(3, peerIp.octets);
    boot.push_back(std::byte{255});
    Ipv4Address const limited{"255.255.255.255"};
    return ipv4(everybody, limited, 17, udp(limited, 67, 68, boot));
}

struct DhcpNode : Node<Leasing> {
    std::uint32_t lease{};

    // Up to the ACK, which is delivered to a link that then takes `after` more frames.
    explicit DhcpNode(std::size_t               after,
                      std::uint32_t             leaseSeconds = 3600,
                      std::chrono::milliseconds startsAfter  = 0ms)
      : lease{leaseSeconds} {
        FuzzClock::advance(startsAfter);
        for(int i = 0; i < 1000 && count(Kind::dhcp, dhcpDiscover) == 0; ++i) { run(10ms); }
        receive(dhcpReply(dhcpOffer, xid(Kind::dhcp), lease));
        for(int i = 0; i < 1000 && count(Kind::dhcp, dhcpRequest) == 0; ++i) { run(10ms); }
        room = after;
        receive(dhcpReply(dhcpAck, xid(Kind::dhcp), lease));
        run(50ms);
    }

    [[nodiscard]] bool holds() const { return stack.host.ip == offered; }
};

// How long `node` waits until `done`, in its steps of 10 ms; `atMost`.
template<typename N,
         typename Done>
[[nodiscard]] std::chrono::milliseconds until(N&                        node,
                                              Done&&                    done,
                                              std::chrono::milliseconds atMost = 10s) {
    auto waited = 0ms;
    for(; waited < atMost && !done(); waited += 10ms) { node.run(10ms); }
    return waited;
}

void testAnArpProbeTheLinkRefusesIsNotAsked() {
    std::printf("RFC 5227 section 2.1.1: the leased address and the probes the link refuses\n");
    {
        DhcpNode   node{unlimited};
        auto const waited = until(node, [&] { return node.holds(); });
        check(node.count(Kind::arpProbe) == 3, "a link that takes them: three probes");
        check(node.holds() && waited >= Traits::arpProbeTime * 4 / 6 - 100ms
                && waited <= Traits::arpProbeTime + 50ms,
              "and the address is taken when the wait is over");
        check(node.counter("address_probes_refused") == 0, "none refused");
    }
    DhcpNode node{0};
    node.run(5s);
    check(node.count(Kind::arpProbe) == 0 && !node.holds(),
          "none taken by the link: the address is not taken, however long the wait");
    auto const refused = node.counter("address_probes_refused");
    node.run(1s);
    check(refused == 1 && node.counter("address_probes_refused") == 1,
          "a counter says why: once an address, however often it is tried");
    node.room = 2;
    node.only = Kind::arpProbe;
    node.run(3s);
    check(node.count(Kind::arpProbe) == 2 && !node.holds(),
          "two taken, one still refused: not after two either");
    node.room = unlimited;
    node.only.reset();
    node.run(10ms);
    check(node.count(Kind::arpProbe) == 3 && !node.holds(), "room again: the third leaves");
    auto const waited = until(node, [&] { return node.holds(); });
    check(node.holds() && waited >= Traits::arpProbeTime / 3 - 10ms
            && waited <= Traits::arpProbeTime / 3 + 10ms,
          "the wait begins with that one, and then the address is taken");
    check(node.count(Kind::arpProbe) == 3, "three probes in all");
}

// RFC 5227 section 2.1.1: the probes "spaced randomly, PROBE_MIN to PROBE_MAX seconds apart", 1 and 2 of the 6 s of
// its own schedule, and 2 s after the last. RFC 4862 section 5.4.2: solicitations "separated by RetransTimer
// milliseconds".
void testProbesAreSpaced() {
    std::printf("the probes of one address, apart from each other\n");
    constexpr auto                         unit = Traits::arpProbeTime / 6;
    std::vector<std::chrono::milliseconds> gaps;
    bool                                   rest = true;
    for(int i = 0; i < 12; ++i) {
        DhcpNode node{unlimited, 3600, i * 10ms};
        (void)until(node, [&] { return node.holds(); });
        auto const taken = FuzzClock::now();
        auto const at    = node.sentAt(Kind::arpProbe);
        if(at.size() != 3) {
            check(false, "precondition: three probes");
            return;
        }
        gaps.push_back(std::chrono::duration_cast<std::chrono::milliseconds>(at[1] - at[0]));
        gaps.push_back(std::chrono::duration_cast<std::chrono::milliseconds>(at[2] - at[1]));
        rest = rest && taken - at[2] >= 2 * unit && taken - at[2] <= 2 * unit + 20ms;
    }
    auto const [shortest, longest] = std::ranges::minmax(gaps);
    check(shortest >= unit && longest <= 2 * unit + 10ms,
          "ARP: one to two sixths of the time (" + std::to_string(shortest.count()) + " to "
            + std::to_string(longest.count()) + " ms)");
    check(longest - shortest > unit / 2, "at random");
    check(rest, "and two sixths after the last the address is taken");

    Node<Station> node;
    node.run(5s);
    std::vector<FuzzClock::time_point> asked;
    for(auto const& seen : node.wire) {
        if(seen.kind == Kind::dadProbe && seen.target == IpAddr{ourLl}) {
            asked.push_back(seen.at);
        }
    }
    check(asked.size() == 2 && asked[1] - asked[0] >= Traits::dadWait
            && asked[1] - asked[0] <= Traits::dadWait + 10ms,
          "IPv6: the second a RetransTimer after the first");
}

void testAnObjectionToALateProbeIsHeard() {
    std::printf("somebody has the address, and the first two probes found no room\n");
    DhcpNode node{0};
    node.run(2s);
    node.room = unlimited;
    node.run(20ms);
    node.receive(arp(2, offered, Ipv4Address{}));
    node.run(3s);
    check(!node.holds(), "the owner's answer is heard: the address is not taken");
    check(node.count(Kind::dhcp, dhcpDecline) == 1, "and the server is told");
}

void testALeaseTheLinkTakesNoProbeForIsGivenUp() {
    std::printf("a link that takes no probe\n");
    {
        DhcpNode late{0, 5};
        late.run(4s);
        late.room = unlimited;
        bool held = false;
        for(int i = 0; i < 60; ++i) {
            late.run(50ms);
            held = held || late.stack.host.hasIp();
        }
        check(!held && late.counter("dhcp_leases_refused") == 1,
              "one that takes them when a lease of five seconds is nearly over: it is not taken");
    }
    DhcpNode node{0, 3600};
    bool     held = false;
    for(int i = 0; i < 90; ++i) {
        node.run(1s);
        held = held || node.stack.host.hasIp();
        if(i == 8) {
            check(node.counter("dhcp_leases_refused") == 0, "after nine seconds it is still tried");
        }
        if(i == 12) { check(node.counter("dhcp_leases_refused") == 1, "after thirteen given up"); }
    }
    check(!held && node.counter("dhcp_leases_refused") == 1,
          "the address is never taken, the lease counted once");
    node.wire.clear();
    node.room = unlimited;
    // A refused DISCOVER backs off like an unanswered one: 64 s at the most, and up to a second of jitter.
    (void)until(node, [&] { return node.count(Kind::dhcp, dhcpDiscover) != 0; }, 65s);
    check(node.count(Kind::dhcp, dhcpDiscover) == 1,
          "the link takes frames: a new one is asked for");
    node.receive(dhcpReply(dhcpOffer, node.xid(Kind::dhcp), 3600));
    (void)until(node, [&] { return node.count(Kind::dhcp, dhcpRequest) != 0; });
    node.receive(dhcpReply(dhcpAck, node.xid(Kind::dhcp), 3600));
    node.run(3s);
    check(node.holds() && node.count(Kind::arpProbe) == 3, "and taken, after its three probes");
}

void testAnAnnouncementTheLinkRefusesIsSentLater() {
    std::printf("RFC 5227 sections 2.3 and 2.4: the announcement, and the defence\n");
    DhcpNode node{unlimited};
    (void)until(node, [&] { return node.count(Kind::arpProbe) == 3; });
    node.room = 0;
    (void)until(node, [&] { return node.holds(); });
    node.run(1s);
    check(node.holds() && node.count(Kind::arpAnnouncement) == 0, "the new address, unannounced");
    node.room = unlimited;
    node.run(20ms);
    check(node.count(Kind::arpAnnouncement) == 1, "the link takes frames: announced");
    node.run(1900ms);
    check(node.count(Kind::arpAnnouncement) == 1, "the second is counted from the one that left");
    node.room = 0;
    node.run(1s);
    check(node.count(Kind::arpAnnouncement) == 1, "refused when it is due");
    node.room = unlimited;
    node.run(20ms);
    check(node.count(Kind::arpAnnouncement) == 2, "and sent when there is room");
    node.run(20s);
    check(node.count(Kind::arpAnnouncement) == 2, "two, and no more");

    node.room = 0;
    node.receive(arp(1, offered, peerIp));
    node.run(1s);
    node.room = unlimited;
    node.run(20ms);
    check(node.count(Kind::arpAnnouncement) == 3, "a defence of the address the same");
    node.run(20s);
    check(node.count(Kind::arpAnnouncement) == 3,
          "one: section 2.4, \"broadcasting one single ARP Announcement\"");

    node.room = 0;
    node.stack.arp.announce(FuzzClock::now());
    node.stack.host.ip = Ipv4Address{};
    node.room          = unlimited;
    node.run(20ms);
    node.stack.host.ip = offered;
    node.run(20ms);
    check(node.count(Kind::arpAnnouncement) == 3, "one owed for an address that went is dropped");
    node.stack.arp.announce(FuzzClock::now());
    node.stack.host.ip = Ipv4Address{};
    node.run(20ms);
    node.stack.host.ip = offered;
    node.run(5s);
    check(node.count(Kind::arpAnnouncement) == 4, "and the second one of an address that went too");
}

// ---------------------------------------------------------------------------
// IPv6: duplicate address detection, the routers asked
// ---------------------------------------------------------------------------

// `address` of `node` while the link refuses its probes, takes one, takes the other.
template<typename Usable>
void duplicateAddressDetection(Node<Station>&     node,
                               Ipv6Address        address,
                               std::string const& what,
                               Usable&&           usable) {
    node.run(5s);
    check(node.probesFor(address) == 0 && !usable(), what + ": no probe taken, not used");
    auto const refused = node.counter("address_probes_refused");
    node.run(1s);
    check(refused == 1 && node.counter("address_probes_refused") == 1,
          what + ": and the counter says why, once");
    for(int i = 0; i < 400 && node.probesFor(address) == 0; ++i) {
        node.room = 1;
        node.run(10ms);
    }
    node.room = 0;
    node.run(3s);
    check(node.probesFor(address) == 1 && !usable(), what + ": one of two taken, still not");
    node.room = unlimited;
    node.run(10ms);
    check(node.probesFor(address) == 2 && !usable(), what + ": room again, the second leaves");
    auto const waited = until(node, usable);
    check(usable() && waited >= Traits::dadWait - 10ms && waited <= Traits::dadWait + 10ms,
          what + ": the wait begins with that one");
    check(node.probesFor(address) == 2, what + ": two probes in all");
}

// A Router Advertisement with one autonomous prefix: RFC 4861 sections 4.2 and 4.6.2.
[[nodiscard]] Bytes routerAdvertisement(std::uint32_t lifetime = 86400) {
    Bytes icmp(16 + 32);
    icmp[0] = std::byte{134};
    icmp[4] = std::byte{64};
    storeBigEndian<std::uint16_t>(icmp, 6, 1800);
    icmp[16] = std::byte{3};
    icmp[17] = std::byte{4};
    icmp[18] = std::byte{64};
    icmp[19] = std::byte{0xc0};
    storeBigEndian<std::uint32_t>(icmp, 20, lifetime);
    storeBigEndian<std::uint32_t>(icmp, 24, lifetime);
    std::ranges::copy(Ipv6Address{"2001:db8:1:2::"}.bytes, icmp.begin() + 32);
    Ipv6Address const allNodes{"ff02::1"};
    return ipv6(MacAddress{"33:33:00:00:00:01"},
                allNodes,
                58,
                summed(std::move(icmp), 2, allNodes, 58));
}

// One option, RFC 8415 section 21.1: code, length, value.
void put(Bytes&                     into,
         std::uint16_t              code,
         std::span<std::byte const> value) {
    Bytes option(4 + value.size());
    storeBigEndian<std::uint16_t>(option, 0, code);
    storeBigEndian<std::uint16_t>(option, 2, static_cast<std::uint16_t>(value.size()));
    std::ranges::copy(value, option.begin() + 4);
    into.insert(into.end(), option.begin(), option.end());
}

// The server's answer to the client's last message: RFC 8415 sections 8, 21.2 to 21.6. The identity association is
// the client's own (its IAID is fixed), the client's DUID is a DUID-LL of its hardware address.
[[nodiscard]] Bytes dhcpv6Reply(std::uint8_t  type,
                                std::uint32_t xid) {
    Bytes message(4);
    storeBigEndian<std::uint32_t>(message, 0, xid);
    message[0] = static_cast<std::byte>(type);
    put(message, 2, makeDuidLl(peerMac));
    put(message, 1, makeDuidLl(ourMac));
    Bytes address(24);
    std::ranges::copy(assigned.bytes, address.begin());
    storeBigEndian<std::uint32_t>(address, 16, 3600);
    storeBigEndian<std::uint32_t>(address, 20, 3600);
    Bytes association(12);
    storeBigEndian<std::uint32_t>(association, 0, 0x6b76'6e64);
    storeBigEndian<std::uint32_t>(association, 4, 1800);
    storeBigEndian<std::uint32_t>(association, 8, 2880);
    put(association, 5, address);
    put(message, 3, association);
    return ipv6(ourMac, ourLl, 17, udp(ourLl, 547, 546, message));
}

struct Ipv6Node : Node<Station> {
    // With its link-local address, unless the link is to refuse from the start.
    explicit Ipv6Node(std::size_t from = unlimited) {
        room = from;
        if(room != 0) {
            (void)until(*this, [&] { return stack.host.hasV6(); });
        }
    }

    // Up to the DHCPv6 Reply, which is delivered to a link that then takes `after` more frames.
    void assign(std::size_t after) {
        (void)until(*this, [&] { return count(Kind::dhcpv6, 1) != 0; });
        receive(dhcpv6Reply(2, xid(Kind::dhcpv6)));
        (void)until(*this, [&] { return count(Kind::dhcpv6, 3) != 0; });
        room = after;
        receive(dhcpv6Reply(7, xid(Kind::dhcpv6)));
        run(20ms);
    }
};

void testDuplicateAddressDetectionCountsWhatLeft() {
    std::printf(
      "RFC 4862 section 5.4: duplicate address detection and the probes the link refuses\n");
    {
        Ipv6Node node{0};
        duplicateAddressDetection(node, ourLl, "link-local", [&] {
            return node.stack.host.hasV6();
        });
    }
    {
        Ipv6Node node;
        node.stack.dhcpv6.enabled = false;
        node.room                 = 0;
        node.receive(routerAdvertisement());
        auto const& entry = node.stack.host.v6Addresses[0];
        check(entry.inUse && entry.tentative, "an advertised prefix: an address, tentative");
        duplicateAddressDetection(node, entry.address, "from a prefix", [&] {
            return entry.inUse && !entry.tentative;
        });
    }
    {
        Ipv6Node node;
        node.room = 0;
        node.receive(routerAdvertisement(20));
        node.run(15s);
        auto const& entry = node.stack.host.v6Addresses[0];
        check(entry.inUse && entry.tentative, "one valid for twenty seconds, after fifteen");
        node.run(6s);
        check(!entry.inUse, "and after its lifetime: gone, never used");
    }
    {
        Ipv6Node node;
        node.assign(0);
        check(node.stack.host.v6HasDhcp && node.stack.host.v6DhcpTentative,
              "a DHCPv6 lease: an address, tentative");
        duplicateAddressDetection(node, assigned, "from DHCPv6", [&] {
            return node.stack.host.v6HasDhcp && !node.stack.host.v6DhcpTentative;
        });
    }
}

// The Neighbor Advertisement of who has `target`, to all nodes (RFC 4861 section 4.4).
[[nodiscard]] Bytes advertisementOf(Ipv6Address target) {
    Bytes icmp(32);
    icmp[0] = std::byte{136};
    icmp[4] = std::byte{0x20};
    std::ranges::copy(target.bytes, icmp.begin() + 8);
    icmp[24] = std::byte{2};
    icmp[25] = std::byte{1};
    std::ranges::copy(peerMac.octets, icmp.begin() + 26);
    Ipv6Address const allNodes{"ff02::1"};
    return ipv6(MacAddress{"33:33:00:00:00:01"},
                allNodes,
                58,
                summed(std::move(icmp), 2, allNodes, 58));
}

void testADhcpv6DeclineIsCountedWhenItLeaves() {
    std::printf("RFC 8415 section 18.2.8: the Decline\n");
    Ipv6Node node;
    node.assign(2);
    node.receive(advertisementOf(assigned));
    node.run(20s);
    check(node.count(Kind::dhcpv6, 9) == 0 && node.counter("dhcpv6_declines_sent") == 0,
          "refused: not counted as sent");
    check(!node.stack.host.v6HasDhcp, "and the address is given up all the same");
    node.room = unlimited;
    // The refused ones back off as sent ones do: the next two are due within 2 x 64 s, and a tenth of jitter.
    node.run(145s);
    check(node.count(Kind::dhcpv6, 9) > 1 && node.counter("dhcpv6_declines_sent") == 1,
          "the link takes frames: sent, repeated for want of a Reply, counted once");
}

void testTheRoutersAreAskedWhenTheLinkTakesIt() {
    std::printf("RFC 4861 section 6.3.7: the router solicitations\n");
    {
        Ipv6Node node{unlimited};
        node.wire.clear();
        // Three attempts and their waits, twice over.
        node.room = 0;
        node.run(2 * Traits::slaacRsRetries * Traits::slaacRsRetry);
        node.room = unlimited;
        node.run(20ms);
        check(node.count(Kind::routerSolicitation) == 1,
              "a refused one uses up no attempt: asked now");
        node.run(10 * Traits::slaacRsRetry);
        check(node.count(Kind::routerSolicitation) <= Traits::slaacRsRetries
                && node.count(Kind::routerSolicitation) >= Traits::slaacRsRetries - 1U,
              "and no more often than configured");
    }
    Ipv6Node node;
    node.run(10 * Traits::slaacRsRetry);
    node.wire.clear();
    node.room = 0;
    node.stack.attachmentChanged(FuzzClock::now());
    node.run(1s);
    node.room = unlimited;
    node.run(20ms);
    check(node.count(Kind::routerSolicitation) == 1 && node.count(Kind::arpAnnouncement) == 1,
          "a change of the attachment while the link refuses: announced and asked when it takes "
          "frames");
    node.run(30s);
    check(node.count(Kind::routerSolicitation) == 1 && node.count(Kind::arpAnnouncement) == 1,
          "once");
}

// What `node` says of itself: every advertisement and group report on the wire, in its order.
[[nodiscard]] std::vector<std::pair<Kind,
                                    IpAddr>>
said(Ipv6Node const& node) {
    std::vector<std::pair<Kind, IpAddr>> all;
    for(auto const& seen : node.wire) {
        if(seen.kind == Kind::advertisement || seen.kind == Kind::membership) {
            all.emplace_back(seen.kind, seen.target);
        }
    }
    return all;
}

// Every advertisement and every report leaves once, in the order of a link that takes them all, however few of them
// find room at a time.
void testAnAnnouncementIsOwedToItsLastFrame() {
    std::printf("RFC 4861 section 7.2.6, RFC 2236, RFC 2710: advertisements and group reports\n");
    Ipv6Node node;
    node.assign(unlimited);
    node.run(5s);
    (void)node.stack.joinMulticast(IpAddr{Ipv4Address{"239.1.2.3"}});
    (void)node.stack.joinMulticast(IpAddr{Ipv4Address{"239.1.2.4"}});
    (void)node.stack.joinMulticast(IpAddr{Ipv6Address{"ff15::1"}});
    node.wire.clear();
    node.stack.announcePresence(FuzzClock::now());
    auto const whole = said(node);
    // Link-local and assigned address, three groups joined and the solicited-node groups of the two addresses.
    check(whole.size() == 7 && node.count(Kind::advertisement) == 2
            && node.count(Kind::membership) == 5,
          "a link that takes them: " + std::to_string(whole.size()) + " frames");

    auto const slowly = [&](std::string const& what, auto&& begin, std::size_t from) {
        node.wire.clear();
        node.room = 0;
        begin();
        node.run(200ms);
        check(said(node).empty(), what + ": the link refuses all of it");
        for(int i = 0; i < 40; ++i) {
            node.room = 1;
            node.run(10ms);
        }
        node.room = unlimited;
        node.run(1s);
        auto const now = said(node);
        check(std::ranges::equal(now, std::span{whole}.subspan(from)),
              what + ": one place a pass, and each leaves once, in its order ("
                + std::to_string(now.size()) + ")");
    };
    slowly("announcePresence", [&] { node.stack.announcePresence(FuzzClock::now()); }, 0);
    slowly("reannounceMulticast", [&] { node.stack.reannounceMulticast(); }, 2);
    slowly(
      "announcePresence, then the link back",
      [&] {
          node.stack.announcePresence(FuzzClock::now());
          node.stack.reannounceMulticast();
      },
      0);
    check(node.counter("neighbor_answers_refused") == 0, "none of them is an answer refused");

    for(IpAddr const joined : {IpAddr{Ipv4Address{"239.1.2.5"}}, IpAddr{Ipv6Address{"ff15::2"}}}) {
        node.wire.clear();
        node.room = 0;
        (void)node.stack.joinMulticast(joined);
        node.run(200ms);
        node.room = unlimited;
        node.run(1s);
        check(std::ranges::count(said(node), joined, &std::pair<Kind, IpAddr>::second) == 1,
              std::string{joined.isV4() ? "IPv4" : "IPv6"}
                + ": a group joined while the link refuses is reported when it takes frames");
    }
}

// RFC 4862 section 5.4.2: the solicited-node group is joined first, then the address is asked about - a switch that
// snoops would keep the objection from us.
void testTheGroupIsReportedBeforeTheProbe() {
    Ipv6Node node{0};
    node.run(1s);
    for(int i = 0; i < 40 && node.probesFor(ourLl) == 0; ++i) {
        node.room = 1;
        node.run(10ms);
    }
    auto const probe  = std::ranges::find(node.wire, Kind::dadProbe, &Seen::kind);
    auto const report = std::ranges::find(node.wire, Kind::membership, &Seen::kind);
    check(probe != node.wire.end() && report < probe
            && report->target == IpAddr{ourLl.solicitedNode()},
          "RFC 4862 section 5.4.2: refused, the group is still reported before the probe");
}

// ---------------------------------------------------------------------------
// mDNS: the name
// ---------------------------------------------------------------------------

void testANameIsProbedForBeforeItIsAnnounced() {
    std::printf("RFC 6762 section 8.1: the name's three probes, and the announcements\n");
    Node<Station> node;
    node.stack.dhcpv6.enabled = false;
    MdnsResponder<Node<Station>::Stack, FuzzClock, Traits> mdns{node.stack};
    check(mdns.start("node"), "a responder, over IPv4 alone");
    auto const run = [&](std::chrono::milliseconds time) {
        for(; time.count() > 0; time -= 10ms) {
            FuzzClock::advance(10ms);
            mdns.service(NetFuzz::tick());
        }
    };
    auto const offeredOnceAMillisecond = [&](char const* what) {
        auto const refused = node.counter("udp_send_refused");
        for(int pass = 0; pass < 1000; ++pass) {
            if(pass % 10 == 0) { FuzzClock::advance(1ms); }
            mdns.service(NetFuzz::tick());
        }
        auto const tries = node.counter("udp_send_refused") - refused;
        check(tries >= 50 && tries <= 100,
              std::string{what} + " refused: offered again once a millisecond, not on every pass ("
                + std::to_string(tries) + " in 1000 passes, 100 ms)");
    };
    node.room = 0;
    run(5s);
    offeredOnceAMillisecond("the probe");
    check(node.stack.host.questionWaits, "and the next free place is kept for it");
    node.room = 2;
    run(3s);
    check(node.count(Kind::mdnsQuery) == 2 && node.count(Kind::mdnsResponse) == 0,
          "two of three taken: the name is not announced");
    node.room = 1;
    run(300ms);
    check(node.count(Kind::mdnsQuery) == 3, "the third leaves");
    run(5s);
    check(node.count(Kind::mdnsResponse) == 0, "the announcements refused");
    offeredOnceAMillisecond("the announcement");
    node.room = unlimited;
    run(5s);
    auto const announced = node.count(Kind::mdnsResponse);
    check(node.count(Kind::mdnsQuery) == 3 && announced >= 2,
          "room again: the name is announced as often as it should be (" + std::to_string(announced)
            + ")");
    run(10s);
    check(node.count(Kind::mdnsResponse) == announced, "and no more");
}

// Over both families a message is one copy a zone, and the link may take the one and refuse the other.
struct NameInBothZones {
    Node<Station>                                          node{};
    MdnsResponder<Node<Station>::Stack, FuzzClock, Traits> mdns{node.stack};

    NameInBothZones() {
        node.stack.dhcpv6.enabled = false;
        node.run(3s);
        check(node.stack.host.hasIp() && node.stack.host.hasV6() && mdns.start("node"),
              "a responder over both families");
        node.wire.clear();
    }

    void run(std::chrono::milliseconds time,
             std::size_t               roomAPass) {
        for(; time.count() > 0; time -= 10ms) {
            FuzzClock::advance(10ms);
            node.room = roomAPass;
            mdns.service(NetFuzz::tick());
        }
    }

    [[nodiscard]] std::vector<FuzzClock::time_point> sent(Kind          kind,
                                                          IpAddr const& group) const {
        std::vector<FuzzClock::time_point> times;
        for(auto const& seen : node.wire) {
            if(seen.kind == kind && seen.target == group) { times.push_back(seen.at); }
        }
        return times;
    }
};

[[nodiscard]] bool apart(std::vector<FuzzClock::time_point> const& times,
                         std::chrono::milliseconds                 least) {
    return std::ranges::adjacent_find(times, [&](auto a, auto b) { return b - a < least; })
        == times.end();
}

void testAProbeMayLeaveInOneZoneFirst() {
    std::printf(
      "RFC 6762 section 8.1, one free place at every pass: each zone hears three probes\n");
    NameInBothZones name;
    IpAddr const    v4{mdns::group4};
    IpAddr const    v6{mdns::group6};
    name.run(10s, 1);
    auto const asked4 = name.sent(Kind::mdnsQuery, v4);
    auto const asked6 = name.sent(Kind::mdnsQuery, v6);
    check(asked4.size() == 3 && asked6.size() == 3,
          "three probes in each zone (" + std::to_string(asked4.size()) + " and "
            + std::to_string(asked6.size()) + ")");
    check(apart(asked4, 250ms) && apart(asked6, 250ms), "250 ms apart in each");
    auto const said4 = name.sent(Kind::mdnsResponse, v4);
    auto const said6 = name.sent(Kind::mdnsResponse, v6);
    check(said4.size() == 2 && said6.size() == 2,
          "two announcements in each zone (" + std::to_string(said4.size()) + " and "
            + std::to_string(said6.size()) + ")");
    check(apart(said4, 1s) && apart(said6, 1s), "a second apart in each");
    check(!said4.empty() && !said6.empty() && said6.front() - said4.front() <= 20ms,
          "the second zone's copy leaves with the next free place");
}

void testAnObjectionInTheZoneThatWasAskedIsHeard() {
    std::printf("RFC 6762 section 8.1: the probe left in one zone, the owner answers there\n");
    NameInBothZones name;
    while(name.node.wire.empty() && FuzzClock::now().time_since_epoch() < 10s) {
        name.run(10ms, 1);
    }
    name.run(50ms, 0);
    check(name.sent(Kind::mdnsQuery, IpAddr{mdns::group4}).size() == 1
            && name.sent(Kind::mdnsQuery, IpAddr{mdns::group6}).empty(),
          "asked over IPv4, refused over IPv6");
    // RFC 1035 section 4: a response with one record, the owner's A.
    Bytes answer(12);
    answer[2] = std::byte{0x84};
    answer[7] = std::byte{1};
    for(char const c :
        std::string_view{"\x04node\x05local\0\0\x01\x80\x01\0\0\0\x78\0\x04\xc0\0\x02\x01", 26})
    {
        answer.push_back(static_cast<std::byte>(c));
    }
    name.node.receive(ipv4(MacAddress{"01:00:5e:00:00:fb"},
                           mdns::group4,
                           17,
                           udp(mdns::group4, 5353, 5353, answer)));
    name.run(10ms, 0);
    check(name.node.counter("mdns_renames") == 1, "the name is his: another one is asked for");
}

// ---------------------------------------------------------------------------
// What a counter calls sent
// ---------------------------------------------------------------------------

void testARefusedAnswerIsNotCountedAsSent() {
    std::printf("resets and ICMP errors: sent is what the link took\n");

    struct Case {
        char const*      what;
        std::string_view counter;
        Kind             kind;
        Bytes            frame;
    };

    Ipv4Address const ours{"192.0.2.50"};
    Bytes const       data(4, std::byte{0x55});
    std::array const  cases{
      Case{"IPv4: a reset", "tcp_resets_sent", Kind::reset, ipv4(ourMac, ours, 6, syn(ours, 4000))},
      Case{"IPv6: a reset",
           "tcp_resets_sent", Kind::reset,
           ipv6(ourMac, ourLl, 6, syn(ourLl, 4000))},
      Case{"IPv4: a port unreachable",
           "icmp_errors_sent", Kind::icmpError,
           ipv4(ourMac, ours, 17, udp(ours, 4000, 4711, data))},
      Case{"IPv6: a port unreachable",
           "icmpv6_errors_sent", Kind::icmpError,
           ipv6(ourMac, ourLl, 17, udp(ourLl, 4000, 4711, data))},
      // Next header 253: RFC 3692's, for experiments (RFC 4727); nobody takes it here.
      Case{"IPv6: a parameter problem",
           "icmpv6_errors_sent", Kind::icmpError,
           ipv6(ourMac, ourLl, 253, data)}
    };
    for(auto const& c : cases) {
        Ipv6Node node;
        node.meet();
        node.wire.clear();
        node.room = 0;
        node.receive(c.frame);
        check(node.counter(c.counter) == 0, std::string{c.what} + ": refused, not counted");
        node.room = unlimited;
        node.receive(c.frame);
        check(node.counter(c.counter) == 1 && node.count(c.kind) == 1,
              std::string{c.what} + ": taken, counted");
    }
}

// ---------------------------------------------------------------------------
// What waits for a place
// ---------------------------------------------------------------------------

// A node behind a driver's staging ring, which takes no frame while it is full and counts each one offered.
template<typename Config>
struct Staged : Node<Config> {
    TxStagingRing<Traits> ring{};
    std::size_t           refused{0};
    std::vector<Seen>     offered{};      // the refused ones
    std::optional<Kind>   refuseNext{};   // one frame of this kind, with room or without

    Staged() {
        this->stack.host.stagesInto(ring);
        this->stack.host.packetSink = PacketSink<Traits>::template bind<&Staged::stage>(*this);
    }

    bool stage(Packet<Traits>&& frame) {
        auto const seen  = read(frame.data());
        bool const taken = refuseNext != seen.kind && ring.push(std::move(frame));
        if(refuseNext == seen.kind) { refuseNext.reset(); }
        if(!taken) {
            ++refused;
            offered.push_back(seen);
        }
        return taken;
    }

    // Frames of somebody else's in every place left.
    void fill() {
        while(!ring.full()) {
            auto frame = this->stack.host.pool->allocate(60);
            std::ranges::fill(frame.data(), std::byte{0});
            (void)ring.push(std::move(frame));
        }
        refused = 0;
        offered.clear();
    }

    [[nodiscard]] std::size_t refusedOf(Kind     kind,
                                        unsigned type = 0) const {
        return static_cast<std::size_t>(std::ranges::count_if(offered, [&](Seen const& seen) {
            return seen.kind == kind && (type == 0 || seen.type == type);
        }));
    }

    // The bus takes what is staged, those that filled the ring unread.
    void leave() {
        for(; !ring.empty(); ring.pop()) {
            auto const frame = ring.front()->data();
            if(loadBigEndian<std::uint16_t>(frame, 12) == 0) { continue; }
            NetFuzz::requireWellFormed(frame, this->stack.host.mac);
            this->wire.push_back(read(frame));
        }
    }

    // One pass of the slow service at a time, the bus free behind each.
    void runFree(int passes) {
        for(int i = 0; i < passes; ++i) {
            this->run(10ms);
            leave();
        }
    }
};

// Every packet of the pool with the application.
[[nodiscard]] std::vector<Packet<Traits>> emptyPool(auto& pool) {
    std::vector<Packet<Traits>> held;
    for(std::size_t const size : {std::size_t{Traits::ethMtu}, std::size_t{1}}) {
        while(auto packet = pool.allocate(size)) { held.push_back(std::move(packet)); }
    }
    return held;
}

// Every slot of the frames' size with the application, the tiny ones free.
[[nodiscard]] std::vector<Packet<Traits>> onlyTinySlots(auto& pool) {
    std::vector<Packet<Traits>> held;
    while(auto packet = pool.allocate(Traits::ethMtu)) { held.push_back(std::move(packet)); }
    return held;
}

// Longer than a DHCP client waits before its first question (LeaseTimers.hpp).
constexpr int waitingPasses = 110;

// While the ring is full, and while the pool is empty, what waits for its turn is not offered: nothing is built, the
// count of what was dropped says what was lost, not how many passes went by, and a pool run dry is counted once.
// It leaves with the first place, and a place is kept for it (HostContext::roomForNewData).
template<typename Config>
void whatWaitsIsNotOffered(std::string const& what,
                           auto&&             begin,
                           auto&&             asked,
                           std::size_t        lost,
                           std::size_t        expected,
                           bool               withoutPackets = true) {
    for(bool const dry : {false, true}) {
        if(dry && !withoutPackets) { break; }
        Staged<Config> node;
        node.stack.dhcpv6.enabled = false;
        node.runFree(1200);
        node.wire.clear();
        begin(node, false);
        std::vector<Packet<Traits>> held;
        if(dry) {
            held = emptyPool(*node.stack.host.pool);
        } else {
            node.fill();
        }
        auto const dryBefore = node.counter("packet_pool_exhausted");
        begin(node, true);
        auto const atOnce    = node.refused;
        auto const dryAtOnce = node.counter("packet_pool_exhausted") - dryBefore;
        node.run(10ms * waitingPasses);
        auto const        refused = node.refused;
        auto const        ranDry  = node.counter("packet_pool_exhausted") - dryBefore;
        std::string const name    = what + (dry ? ", the pool empty: " : ", the ring full: ");
        check(refused == atOnce && refused <= lost && ranDry == (dry ? 1 : 0),
              name + std::to_string(waitingPasses) + " passes, " + std::to_string(refused)
                + " frames refused (" + std::to_string(atOnce) + " at once), "
                + std::to_string(ranDry) + " without a packet (" + std::to_string(dryAtOnce) + ")");
        check(node.stack.host.questionWaits, name + "and a place is kept for it");
        held.clear();
        node.leave();
        node.wire.clear();
        node.runFree(3);
        auto const first = asked(node);
        node.runFree(30);
        auto const all = asked(node);
        check(first == expected && all == expected,
              name + "with room it leaves, " + std::to_string(first) + " of "
                + std::to_string(expected) + ", and once (" + std::to_string(all) + ")");
    }
}

[[nodiscard]] Bytes igmpQuery() {
    Bytes message(8);
    message[0] = std::byte{0x11};
    message[1] = std::byte{100};
    storeBigEndian<std::uint16_t>(message, 2, ipChecksum(std::span<std::byte const>{message}));
    Ipv4Address const allSystems{"224.0.0.1"};
    return ipv4(ipv4MulticastMac(allSystems), allSystems, 2, message);
}

void testWhatWaitsIsNotOfferedOnEveryPass() {
    std::printf("What waits for a place in the staging ring, or for a packet\n");
    whatWaitsIsNotOffered<Station>(
      "group reports for a query",
      [](auto& node, bool now) {
          if(!now) {
              (void)node.stack.joinMulticast(IpAddr{Ipv4Address{"239.1.2.3"}});
              (void)node.stack.joinMulticast(IpAddr{Ipv4Address{"239.1.2.4"}});
              node.runFree(5);
          } else {
              auto const query = igmpQuery();
              node.receive(query);
          }
      },
      [](auto& node) {
          return static_cast<std::size_t>(std::ranges::count_if(node.wire, [](Seen const& seen) {
              return seen.kind == Kind::membership && seen.target.isV4();
          }));
      },
      0,
      2);
    whatWaitsIsNotOffered<Station>(
      "an ARP announcement",
      [](auto& node, bool now) {
          if(now) { node.stack.arp.announceOnce(FuzzClock::now()); }
      },
      [](auto& node) { return node.count(Kind::arpAnnouncement); },
      0,
      1);
    whatWaitsIsNotOffered<Station>(
      "a router solicitation",
      [](auto& node, bool now) {
          if(now) { node.stack.ndp.solicitRouters(); }
      },
      [](auto& node) { return node.count(Kind::routerSolicitation); },
      0,
      1);
    whatWaitsIsNotOffered<Station>(
      "the question for an IPv4 neighbour",
      [](auto& node, bool now) {
          if(!now) { return; }
          // The datagram waits for the answer: it is not offered to the ring.
          auto                           socket = node.stack.openUdp(4000, PortClass::service);
          std::array<std::byte, 4> const octets{};
          (void)socket.sendTo(UdpEndpoint{IpAddr{Ipv4Address{"192.0.2.9"}}, 9},
                              std::span<std::byte const>{octets});
      },
      [](auto& node) { return node.wire.size(); },
      0,
      1,
      false);
    whatWaitsIsNotOffered<Station>(
      "the question for an IPv6 neighbour",
      [](auto& node, bool now) {
          if(!now) { return; }
          // The datagram waits for the answer: it is not offered to the ring.
          auto                           socket = node.stack.openUdp(4000, PortClass::service);
          std::array<std::byte, 4> const octets{};
          (void)socket.sendTo(UdpEndpoint{IpAddr{Ipv6Address{"fe80::9"}}, 9},
                              std::span<std::byte const>{octets});
      },
      [](auto& node) { return node.wire.size(); },
      0,
      1,
      false);
    whatWaitsIsNotOffered<Leasing>(
      "a DHCP DISCOVER",
      [](auto& node, bool now) {
          if(now) { node.stack.dhcpClient.restart(); }
      },
      [](auto& node) { return node.count(Kind::dhcp, dhcpDiscover); },
      0,
      1);
}

// Each report that has not left is owed, no other: RFC 2236 section 3, RFC 2710 section 4.
void testOnlyTheReportsThatDidNotLeaveAreOwed() {
    std::printf("Which group reports are owed\n");
    std::array const groups{IpAddr{Ipv4Address{"239.1.2.3"}},
                            IpAddr{Ipv4Address{"239.1.2.4"}},
                            IpAddr{Ipv4Address{"239.1.2.5"}},
                            IpAddr{Ipv6Address{"ff15::1"}},
                            IpAddr{Ipv6Address{"ff15::2"}}};
    auto const       query = igmpQuery();
    auto const       begin = [&](Staged<Station>& node) {
        node.stack.dhcpv6.enabled = false;
        node.runFree(1200);
        for(auto const& group : groups) {
            (void)node.stack.joinMulticast(group);
            node.leave();
        }
        node.runFree(5);
        node.wire.clear();
    };
    auto const reports = [](Staged<Station> const& node) {
        std::vector<IpAddr> said;
        for(auto const& seen : node.wire) {
            if(seen.kind == Kind::membership) { said.push_back(seen.target); }
        }
        return said;
    };
    auto const v4 = std::span{groups}.first(3);
    {
        Staged<Station> node;
        begin(node);
        node.fill();
        node.ring.pop();
        node.receive(query);
        auto const lost = node.refused;
        node.leave();
        node.runFree(30);
        auto const said = reports(node);
        check(std::ranges::equal(said, v4) && lost == 0,
              "a query, one place in the ring: each IPv4 group once, in their order, no other ("
                + std::to_string(said.size()) + " reports, " + std::to_string(lost) + " refused)");
    }
    {
        // One place a pass.
        Staged<Station> node;
        begin(node);
        node.fill();
        node.receive(query);
        for(int i = 0; i < 20; ++i) {
            node.leave();
            node.fill();
            node.ring.pop();
            node.run(10ms);
        }
        node.leave();
        node.runFree(30);
        auto const said = reports(node);
        check(std::ranges::equal(said, v4),
              "one place a pass: each once, in their order (" + std::to_string(said.size()) + ")");
    }
    {
        // The second query is answered in full before a pass looks.
        Staged<Station> node;
        begin(node);
        node.fill();
        node.receive(query);
        node.leave();
        node.receive(query);
        node.leave();
        check(std::ranges::equal(reports(node), v4) && node.stack.host.reportsOwed == 0,
              "a query answered in full: nothing is owed for the one before");
        node.runFree(30);
        check(reports(node).size() == v4.size(), "and nothing follows");
    }
    {
        // The group in front is left: the others move up.
        Staged<Station> node;
        begin(node);
        node.fill();
        node.ring.pop();
        node.ring.pop();
        node.receive(query);
        node.leave();
        node.fill();
        (void)node.stack.leaveMulticast(groups[0]);
        node.leave();
        node.runFree(30);
        auto const said = reports(node);
        check(std::ranges::contains(said, groups[2]),
              "a group left meanwhile: the report owed for the last one leaves");
    }
    {
        Staged<Station> node;
        begin(node);
        node.fill();
        (void)node.stack.joinMulticast(IpAddr{Ipv6Address{"ff15::3"}});
        node.leave();
        node.runFree(30);
        check(std::ranges::equal(reports(node), std::array{IpAddr{Ipv6Address{"ff15::3"}}}),
              "an IPv6 group joined at a full ring: its report alone");
    }
}

// The advertisements and the reports keep their order, whichever the link refuses, and none is offered to a full ring.
void testWhatIsBehindARefusedOneWaits() {
    std::printf("What is behind a refused advertisement or report\n");
    for(Kind const refused : {Kind::advertisement, Kind::membership}) {
        std::string const name = refused == Kind::advertisement ? "the first advertisement refused"
                                                                : "the first report refused";
        Staged<Station>   node;
        node.stack.dhcpv6.enabled = false;
        node.runFree(500);
        node.receive(routerAdvertisement());
        node.runFree(500);
        for(auto const& group : {IpAddr{Ipv4Address{"239.1.2.3"}}, IpAddr{Ipv6Address{"ff15::1"}}})
        {
            (void)node.stack.joinMulticast(group);
            node.leave();
        }
        node.runFree(5);
        auto const said = [&] {
            std::vector<std::pair<Kind, IpAddr>> all;
            for(auto const& seen : node.wire) {
                if(seen.kind == Kind::advertisement || seen.kind == Kind::membership) {
                    all.emplace_back(seen.kind, seen.target);
                }
            }
            return all;
        };
        auto const announce = [&] {
            node.wire.clear();
            node.stack.announcePresence(FuzzClock::now());
            for(int i = 0; i < 20; ++i) {
                node.leave();
                node.run(10ms);
            }
            node.leave();
            return said();
        };
        auto const whole = announce();
        node.refuseNext  = refused;
        auto const late  = announce();
        check(whole.size() >= 5 && node.count(Kind::advertisement) == 2 && late == whole
                && !node.refuseNext,
              name + ": each leaves once, in the order of a link that takes them all ("
                + std::to_string(late.size()) + " of " + std::to_string(whole.size()) + ")");
        node.fill();
        node.stack.announcePresence(FuzzClock::now());
        node.run(500ms);
        check(node.refused == 0, name + ", then a full ring: nothing is offered to it");
    }
}

// 224.0.0.1 and ff02::1 are listened on by everybody, and a group of scope 0 or 1 is nobody else's: no message ever
// names them (RFC 2236 section 6, RFC 2710 section 5) - also where an application joins one, and in front of a group
// that is reported.
void testSomeGroupsAreNeverReported() {
    std::printf("RFC 2236 section 6 and RFC 2710 section 5: the groups no message names\n");

    struct Family {
        std::string name;
        IpAddr      all;
        IpAddr      other;
        Bytes       query;
    };

    Ipv6Address const allNodes{"ff02::1"};
    Bytes             general(24);
    general[0] = std::byte{130};
    // A Hop-by-Hop header with the Router Alert option in front (RFC 2710 section 3).
    Bytes       alert{std::byte{58},
                      std::byte{0},
                      std::byte{5},
                      std::byte{2},
                      std::byte{0},
                      std::byte{0},
                      std::byte{1},
                      std::byte{0}};
    Bytes const message = summed(std::move(general), 2, allNodes, 58);
    alert.insert(alert.end(), message.begin(), message.end());
    auto mldQuery    = ipv6(MacAddress{"33:33:00:00:00:01"}, allNodes, 0, alert);
    mldQuery[14 + 7] = std::byte{1};   // hop limit

    std::array const families{
      Family{                    "IPv4",
             IpAddr{Ipv4Address{"224.0.0.1"}},
             IpAddr{Ipv4Address{"239.1.2.3"}},
             igmpQuery()                                                                           },
      Family{                    "IPv6", IpAddr{allNodes}, IpAddr{Ipv6Address{"ff15::1"}}, mldQuery},
      Family{           "IPv6, scope 0",
             IpAddr{Ipv6Address{"ff00::5"}},
             IpAddr{Ipv6Address{"ff15::1"}},
             mldQuery                                                                              },
      Family{           "IPv6, scope 1",
             IpAddr{Ipv6Address{"ff01::5"}},
             IpAddr{Ipv6Address{"ff12::1"}},
             mldQuery                                                                              },
      Family{"IPv6, scope 1 and a flag",
             IpAddr{Ipv6Address{"ff11::5"}},
             IpAddr{Ipv6Address{"ff02::5"}},
             mldQuery                                                                              }
    };
    for(auto const& family : families) {
        Staged<Station> node;
        node.stack.dhcpv6.enabled = false;
        node.runFree(1200);
        node.wire.clear();
        auto const named = [&](IpAddr group) {
            return std::ranges::count_if(node.wire, [&](Seen const& seen) {
                return seen.kind == Kind::membership && seen.target == group;
            });
        };
        auto const step = [&](std::string const& what, int others, auto&& act) {
            node.wire.clear();
            act();
            node.leave();
            node.runFree(5);
            check(named(family.all) == 0 && named(family.other) == others,
                  family.name + ", " + what + ": " + std::to_string(named(family.all)) + " for it, "
                    + std::to_string(named(family.other)) + " for the other");
        };
        step("joined", 1, [&] {
            check(node.stack.joinMulticast(family.all) && node.stack.joinMulticast(family.other),
                  family.name + ": both joined");
        });
        step("a query", 1, [&] { node.receive(family.query); });
        step("a query at a full ring", 1, [&] {
            node.fill();
            node.receive(family.query);
        });
        step("the link back", 1, [&] { node.stack.reannounceMulticast(); });
        step("left", 0, [&] {
            check(node.stack.leaveMulticast(family.all), family.name + ": left again");
        });
        check(node.wire.empty(), family.name + ": and nobody is told");
        check(node.stack.host.reportsOwed == 0, family.name + ": and nothing is owed");
    }
}

void testASmallQuestionNeedsNoFrameSlot() {
    std::printf("The frame slots all in use, the tiny ones free\n");
    {
        Staged<Station> node;
        node.stack.dhcpv6.enabled = false;
        node.runFree(1200);
        node.wire.clear();
        auto const held = onlyTinySlots(*node.stack.host.pool);
        node.stack.arp.announceOnce(FuzzClock::now());
        node.stack.ndp.solicitRouters();
        node.runFree(3);
        check(node.count(Kind::arpAnnouncement) == 1 && node.count(Kind::routerSolicitation) == 1,
              "an ARP announcement and a router solicitation leave");
        check(!node.stack.host.questionWaits, "and nothing waits");
    }
    {
        Staged<Leasing> node;
        node.stack.dhcpv6.enabled = false;
        auto held                 = onlyTinySlots(*node.stack.host.pool);
        node.runFree(300);
        for(int i = 0; i < 5; ++i) {
            node.stack.arp.announceOnce(FuzzClock::now());
            node.stack.ndp.solicitRouters();
            node.runFree(2);
        }
        check(node.count(Kind::dhcp) == 0 && node.count(Kind::routerSolicitation) != 0
                && node.counter("packet_pool_exhausted") == 1 && node.stack.host.questionWaits,
              "a DHCP DISCOVER does not fit one: it waits, and is counted once, small ones leaving "
              "beside it ("
                + std::to_string(node.counter("packet_pool_exhausted")) + ")");
        held.clear();
        node.runFree(3);
        check(node.count(Kind::dhcp, dhcpDiscover) == 1, "and leaves with the first frame slot");
        held = onlyTinySlots(*node.stack.host.pool);
        node.stack.dhcpClient.restart();
        node.runFree(300);
        check(node.counter("packet_pool_exhausted") == 2, "dry again: counted again");
    }
}

// The ring is full for `waiting` from here on: no frame of `kind` is offered to it, and one leaves with the first
// place.
template<typename Config>
void waitsUnoffered(Staged<Config>&           node,
                    std::string const&        what,
                    std::chrono::milliseconds waiting,
                    auto&&                    step,
                    Kind                      kind,
                    unsigned                  type = 0) {
    node.fill();
    for(auto time = 0ms; time < waiting; time += 10ms) { step(); }
    auto const refused = node.refusedOf(kind, type);
    node.wire.clear();
    bool const waited = node.stack.host.questionWaits;
    node.leave();
    for(int i = 0; i < 3; ++i) {
        step();
        node.leave();
    }
    check(refused == 0 && waited && node.count(kind, type) != 0,
          what + ": due while the ring is full, " + std::to_string(refused)
            + " offered to it; with room it leaves (" + std::to_string(node.count(kind, type))
            + ")");
}

void testWhatIsDueWhileTheRingIsFullIsNotOffered() {
    std::printf("What falls due while the staging ring is full\n");
    {
        // From the start: the group of the address under test is reported first, and that report is offered as the
        // group is joined.
        Staged<Station> node;
        node.stack.dhcpv6.enabled = false;
        node.runFree(1);
        node.leave();
        auto const joined = [&] { return node.count(Kind::membership) != 0; };
        while(!joined()) { node.runFree(1); }
        check(!node.stack.host.hasV6(), "the link-local address, under test");
        node.fill();
        node.receive(routerAdvertisement());
        node.run(3s);
        auto const early = node.refused;
        node.run(3s);
        check(node.refused == early && early <= 2,
              "the solicitations of duplicate address detection: " + std::to_string(early)
                + " frames offered in three seconds, " + std::to_string(node.refused) + " in six");
    }
    {
        Staged<Station> node;
        auto const      step = [&] { node.run(10ms); };
        while(!node.stack.host.hasV6()) { node.runFree(1); }
        waitsUnoffered(node, "a DHCPv6 Solicit", 3s, step, Kind::dhcpv6, 1);
        node.receive(dhcpv6Reply(2, node.xid(Kind::dhcpv6)));
        while(node.count(Kind::dhcpv6, 3) == 0) { node.runFree(1); }
        node.receive(dhcpv6Reply(7, node.xid(Kind::dhcpv6)));
        waitsUnoffered(node, "the solicitation for its address", 1s, step, Kind::dadProbe);
        node.runFree(300);
        check(node.stack.host.v6HasDhcp && !node.stack.host.v6DhcpTentative, "leased");
        node.fill();
        node.stack.dhcpv6.restart();
        check(node.refused == 1 && node.counter("udp_send_refused") == 1,
              "its Release is offered once, and counted as lost");
    }
    {
        Staged<Leasing>         node;
        auto const              step  = [&] { node.run(10ms); };
        constexpr std::uint32_t lease = 60;
        while(node.count(Kind::dhcp, dhcpDiscover) == 0) { node.runFree(1); }
        node.fill();
        node.receive(dhcpReply(dhcpOffer, node.xid(Kind::dhcp), lease));
        node.run(2s);
        check(node.refusedOf(Kind::dhcp) == 0, "a DHCP REQUEST: not offered to a full ring");
        node.leave();
        node.runFree(2);
        check(node.count(Kind::dhcp, dhcpRequest) == 1, "and it leaves with room");
        node.receive(dhcpReply(dhcpAck, node.xid(Kind::dhcp), lease));
        waitsUnoffered(node, "the probe for the address", 500ms, step, Kind::arpProbe);
        while(!node.stack.host.hasIp()) { node.runFree(1); }
        node.runFree(2000);
        node.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        waitsUnoffered(node,
                       "the renewal, to the server alone",
                       15s,
                       step,
                       Kind::dhcp,
                       dhcpRequest);
    }
    {
        Staged<Station> node;
        node.stack.dhcpv6.enabled = false;
        node.runFree(500);
        MdnsResponder<Node<Station>::Stack, FuzzClock, Traits> mdns{node.stack};
        auto const                                             step = [&] {
            node.run(10ms);
            mdns.service(NetFuzz::tick());
        };
        check(mdns.start("node"), "a responder");
        node.leave();
        waitsUnoffered(node, "the probe for its name", 2s, step, Kind::mdnsQuery);
        for(int i = 0; i < 200 && node.count(Kind::mdnsQuery) < 6; ++i) {
            step();
            node.leave();
        }
        waitsUnoffered(node, "the announcement of its name", 2s, step, Kind::mdnsResponse);
    }
}

}   // namespace

int main() {
    UcLogShim::allow("dhcp: {} is in use on the link");
    UcLogShim::allow("dhcp: {} could not be probed for");
    UcLogShim::allow("dhcpv6: {} is in use on the link");
    UcLogShim::allow("dhcpv6: DAD conflict on {}");
    UcLogShim::allow("arp: {} is also claimed by {}");
    UcLogShim::allow("net: frames out and nothing in");
    testProbesAreSpaced();
    testAnArpProbeTheLinkRefusesIsNotAsked();
    testAnObjectionToALateProbeIsHeard();
    testALeaseTheLinkTakesNoProbeForIsGivenUp();
    testAnAnnouncementTheLinkRefusesIsSentLater();
    testDuplicateAddressDetectionCountsWhatLeft();
    testADhcpv6DeclineIsCountedWhenItLeaves();
    testTheRoutersAreAskedWhenTheLinkTakesIt();
    testAnAnnouncementIsOwedToItsLastFrame();
    testTheGroupIsReportedBeforeTheProbe();
    testANameIsProbedForBeforeItIsAnnounced();
    testAProbeMayLeaveInOneZoneFirst();
    testAnObjectionInTheZoneThatWasAskedIsHeard();
    testARefusedAnswerIsNotCountedAsSent();
    testWhatWaitsIsNotOfferedOnEveryPass();
    testWhatIsDueWhileTheRingIsFullIsNotOffered();
    testOnlyTheReportsThatDidNotLeaveAreOwed();
    testWhatIsBehindARefusedOneWaits();
    testSomeGroupsAreNeverReported();
    testASmallQuestionNeedsNoFrameSlot();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

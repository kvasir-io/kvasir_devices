// A node that hands out addresses and three that ask for them, on a bad wire: our own DHCP server, DHCPv6 server
// and router advertiser against our own DHCP client, SLAAC and DHCPv6 client - parts that no host test had ever let
// talk to each other.
//
// For every kind of wire and a set of seeds:
//
//   addressed    within a bound of simulated time each of the three has an IPv4 lease out of the pool, a global
//                address formed from the advertised prefix and its own hardware address (RFC 4291 appendix A,
//                worked out here), and a DHCPv6 address out of the pool - all different from each other's
//   one each     the servers hold exactly three leases each, then and after the leases have been renewed
//   kept         two renewals later every address is the one it was
//   usable       the router opens a connection TO each of the nine addresses and echoes through it (its own
//                address is link-local: each host is reached at an address source selection would not have
//                picked for that peer, and has to answer from it): every byte back within the wire's limit, and
//                every connection closed in order within the longest the stack itself takes to end one (closeLimit) -
//                or ended early because the wire took every FIN, or every answer for a user timeout
//                (explained), as it did when a node said that its link was silent or its lease gone (Verdicts)
//   and what every simulated run is asked: every frame received has one outcome, every frame sent is one a host
//   may send, and with the link taken away nothing is held.
//
//   one lost     each frame of the address, name and time conversations (DHCPv4, DHCPv6, RS/RA, ARP and NS, mDNS
//                probes, DNS, SNTP - the router answers the last two here) lost once, in turn, on a clean wire: each
//                host's lease, formed and assigned address, time server's address, time and name at most that
//                protocol's retransmission interval late (dropEach)
//
//   test_sim_addresses --seeds FIRST COUNT
//   test_sim_addresses --profile NAME --seed N [--pcap FILE]
//   test_sim_addresses --drop-each [--seed N] [--lose K [--pcap FILE]]

#include "SimTransfer.hpp"
#include "kvasir/Net/CaptiveDns.hpp"
#include "kvasir/Net/DhcpServer.hpp"
#include "kvasir/Net/Dhcpv6Server.hpp"
#include "kvasir/Net/Sntp.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <memory>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace NetSim;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-108s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct Sizing : BaseNetTraits {
    // The router opens nine connections at once in the last part.
    static constexpr TcpSizing    tcp{.connections = 12,
                                      .listeners   = 2,
                                      .rxBytes     = 2048,
                                      .txBytes     = 2048,
                                      .oooBlocks   = 8};
    static constexpr PacketSizing packets{.count = 48, .largeSlots = 2};
    // Frames that may wait for a neighbour's hardware address: the router asks for six addresses at once, and
    // with the default four the two frames over are dropped where they waited - their connections then start a
    // second later, by their own retransmission (and twice in a row for the frame in the slot that is given up
    // first, which with two frames lost on the wire was one connect that ran out of time).
    static constexpr NeighborSizing neighbors{.arpPending = 8, .ndpPending = 8};
    static constexpr UdpSizing      udp{.sockets = 8, .rxDatagrams = 8};
    static constexpr ServiceSizing  services{.txStagingFrames = 16, .dhcpLeases = 8};
    // Unreachability detection (neighborReachability) is on, as by default: a neighbour in use is probed, not kept
    // for its whole lifetime. Without it an ARP reply whose sender address the wire flipped held the router on an
    // address nobody has for arpEntryTtl, 60 s - every renewal's ACK and every SYN to that host lost, and its lease
    // with them ('everything' seed 209, when it was found). NeighborCheck bounds how long a station uses such an
    // entry (the stack mutants of test/net/mutants/test_sim_addresses.py), and aPoisonedArpReplyIsLetGo makes one.
};

struct RouterConfig {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "sim-router";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.1"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

struct HostConfig {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress mac = "02:00:00:00:00:10"_mac;   // each station is given its own
    static constexpr std::string_view hostname = "sim-host";
    static constexpr DhcpIpConfig     ipConfig{};
    static constexpr bool             enableDhcpv6 = true;
};

// A station that holds addresses nobody assigned to it - the first ones of the router's DHCPv6 pool, set by
// hand. Its own formed address needs a place in the table beside them.
constexpr std::size_t squatted = 3;

struct SquatterSizing : Sizing {
    static constexpr NeighborSizing neighbors{.arpPending     = 8,
                                              .ndpPending     = 8,
                                              .slaacAddresses = squatted + 1};
};

struct SquatterConfig {
    using Traits = ResolvedTraits<SquatterSizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:20"_mac;
    static constexpr std::string_view hostname = "sim-squatter";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.2"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

// The station a deterministic visit goes to (visitedOnce): an address of its own, no server to ask for one.
struct PeerConfig {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:30"_mac;
    static constexpr std::string_view hostname = "sim-peer";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.3"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

constexpr std::size_t hostCount = 3;

// What the router hands out. Leases of two minutes: a client renews after one.
constexpr std::array<std::uint8_t, 4> poolBase4{192, 0, 2, 100};
constexpr std::uint8_t                poolSize = 8;
constexpr std::chrono::seconds        leaseTime{120};
constexpr std::string_view            prefixText = "2001:db8:0:1::";
constexpr std::string_view            pool6Text  = "2001:db8:0:1::100";
// Where the servers' pools go when they start again (AddressServers::renumber4, renumber6).
constexpr std::string_view            renumbered6Text = "2001:db8:0:1::200";
constexpr std::array<std::uint8_t, 8> prefixBytes{0x20, 0x01, 0x0d, 0xb8, 0x00, 0x00, 0x00, 0x01};

// The router's three servers, as one service.
template<typename Eth>
class AddressServers {
public:
    explicit AddressServers(Eth& eth) : eth_{eth} {}

    void start() {
        dhcp_.start(
          {.poolBase = Ipv4Address{"192.0.2.100"}, .poolSize = poolSize, .leaseTime = leaseTime});
        dhcpv6_.start(
          {.poolBase = Ipv6Address{pool6Text}, .poolSize = poolSize, .validLifetime = leaseTime});
        // DHCPv6 is addressed to All_DHCP_Relay_Agents_and_Servers (RFC 8415 section 7.1).
        eth_.joinMulticast(Ipv6Address{"ff02::1:2"});
        eth_.stack.advertiser.start(
          {.prefix = Ipv6Address{prefixText}, .managed = true, .other = true});
    }

    // The network changes under the hosts (changeCell). The DHCPv4 server starts again on another pool: a renewal of
    // an address it no longer has is NAKed (RFC 2131 section 4.3.2: the server "SHOULD send a DHCPNAK message to the
    // client" when the requested address is "incorrect"), and the client "MUST ... stop using the address" (section
    // 4.4.5). The DHCPv6 server starts again on another pool: it answers the Renew with an address of the new pool
    // (Dhcpv6Server allocates one where it has no binding; NoBinding only when the pool is full, RFC 8415 section
    // 18.3.4), which takes the old one's place. The prefix withdrawn: advertised with lifetimes of 0, which
    // deprecates the formed address but leaves its last two hours (RFC 4862 section 5.5.3 (e)).
    void renumber4() {
        dhcp_.start(
          {.poolBase = Ipv4Address{"192.0.2.150"}, .poolSize = poolSize, .leaseTime = leaseTime});
    }

    void renumber6() {
        dhcpv6_.start({.poolBase      = Ipv6Address{renumbered6Text},
                       .poolSize      = poolSize,
                       .validLifetime = leaseTime});
    }

    void withdrawPrefix() {
        eth_.stack.advertiser.start({.prefix          = Ipv6Address{prefixText},
                                     .managed         = true,
                                     .other           = true,
                                     .prefixValid     = std::chrono::seconds{0},
                                     .prefixPreferred = std::chrono::seconds{0}});
    }

    // A resolver and a time server too: the router is the name server its DHCP replies name (DhcpServer, option
    // 6), every name resolves to it (dns::captiveReply), and it answers the time (RFC 4330 section 5) - so that a
    // host's time client, which resolves its server's name and then asks it, completes: two more conversations a
    // lost frame may delay (dropEach).
    void serveNamesAndTime() {
        dns_ = eth_.stack.openUdp(53, PortClass::service);
        ntp_ = eth_.stack.openUdp(sntp::port, PortClass::service);
    }

    template<typename Tick>
    void service(Tick const& tick) {
        dhcp_.service(tick);
        dhcpv6_.service(tick);
        while(auto query = dns_ ? dns_.receive() : std::nullopt) {
            std::array<std::byte, dns::captiveReplyCapacity> out{};
            auto const answer = dns::captiveReply(query->pkt.data(), eth_.stack.host.ip, out);
            if(!answer.empty()) { (void)dns_.reply(*query, answer); }
        }
        while(auto request = ntp_ ? ntp_.receive() : std::nullopt) {
            auto const asked = request->pkt.data();
            if(asked.size() < sntp::packetSize) { continue; }
            // LI 0, version 4, mode 4 (server); stratum 2; the client's transmit stamp as the originate stamp; a
            // receive and a transmit stamp of the same instant (RFC 4330 section 4, figure 1).
            std::array<std::byte, sntp::packetSize> reply{};
            reply[0] = std::byte{(4U << 3U) | sntp::modeServer};
            reply[1] = std::byte{2};
            std::ranges::copy(asked.subspan(sntp::transmitOffset, 8),
                              reply.begin() + sntp::originateOffset);
            for(std::size_t const at : {sntp::receiveOffset, sntp::transmitOffset}) {
                reply[at] = std::byte{0xec};
            }
            (void)ntp_.reply(*request, std::span<std::byte const>{reply});
        }
    }

    [[nodiscard]] std::size_t leases4(FuzzClock::time_point now) const {
        return dhcp_.leases.usedCount(now);
    }

    [[nodiscard]] std::size_t leases6(FuzzClock::time_point now) const {
        return dhcpv6_.leases.usedCount(now);
    }

private:
    Eth&                              eth_;
    DhcpServer<typename Eth::Stack>   dhcp_{eth_.stack};
    Dhcpv6Server<typename Eth::Stack> dhcpv6_{eth_.stack};
    UdpSocket<typename Eth::Stack>    dns_{};
    UdpSocket<typename Eth::Stack>    ntp_{};
};

template<typename Eth>
AddressServers(Eth&) -> AddressServers<Eth>;

[[nodiscard]] std::string seconds1(std::chrono::milliseconds time) {
    std::array<char, 32> text{};
    (void)
      std::snprintf(text.data(), text.size(), "%.1f", static_cast<double>(time.count()) / 1000.0);
    return text.data();
}

// Reading a frame as a station sent it: the octet at `at`, zero past its end.
[[nodiscard]] unsigned octet(std::span<std::byte const> frame,
                             std::size_t                at) {
    return at < frame.size() ? std::to_integer<unsigned>(frame[at]) : 0U;
}

[[nodiscard]] bool holdsAt(std::span<std::byte const> frame,
                           std::size_t                at,
                           std::span<std::byte const> bytes) {
    return at + bytes.size() <= frame.size()
        && std::ranges::equal(frame.subspan(at, bytes.size()), bytes);
}

// Offsets in an Ethernet frame without a VLAN tag, and an IP header without options or extension headers - what
// the stations send.
constexpr std::size_t etherType     = 12;
constexpr std::size_t dhcpOperation = 42;   // op (RFC 2131 section 2), behind IPv4 and UDP
constexpr std::size_t dhcpXid       = 46;
constexpr std::size_t dhcpClientMac = 70;   // chaddr
constexpr std::size_t arpOperation  = 20;
constexpr std::size_t arpSenderMac  = 22;
constexpr std::size_t arpSenderIp   = 28;
constexpr std::size_t arpTargetIp   = 38;
constexpr std::size_t ipv4Length    = 16;
constexpr std::size_t ipv4Protocol  = 23;
constexpr std::size_t ipv4Source    = 26;
constexpr std::size_t ipv4Dest      = 30;
constexpr std::size_t ipv6Length    = 18;
constexpr std::size_t ipv6Next      = 20;
constexpr std::size_t ipv6Source    = 22;
constexpr std::size_t ipv6Dest      = 38;
constexpr std::size_t icmpv6Type    = 54;
constexpr std::size_t tcpBehindIpv4 = 34;
constexpr std::size_t tcpBehindIpv6 = 54;
// The target address of a Neighbor Solicitation or Advertisement (RFC 4861 sections 4.3 and 4.4).
constexpr std::size_t ndTarget    = 62;
constexpr unsigned    protocolTcp = 6;
constexpr unsigned    icmpv6Next  = 58;

[[nodiscard]] unsigned typeOf(std::span<std::byte const> frame) {
    return (octet(frame, etherType) << 8U) | octet(frame, etherType + 1);
}

[[nodiscard]] bool isNeighborDiscovery(std::span<std::byte const> frame) {
    return typeOf(frame) == 0x86ddU && octet(frame, ipv6Next) == icmpv6Next
        && (octet(frame, icmpv6Type) == 135U || octet(frame, icmpv6Type) == 136U);
}

// ARP: the one message that finds a neighbour's hardware address and has no checksum. A damaged Neighbor
// Solicitation or Advertisement is dropped for its checksum, and its address options are inside what that covers:
// for a handshake it is a lost one, counted as such.
[[nodiscard]] bool isArp(std::span<std::byte const> frame) { return typeOf(frame) == 0x0806U; }

// A frame a handshake with `address` waits for: TCP to or from it, ARP that names it, a Neighbor Solicitation or
// Advertisement for it.
[[nodiscard]] bool isAbout(std::span<std::byte const> frame,
                           IpAddr const&              address) {
    if(address.isV4()) {
        auto const ip = address.v4().octets;
        if(isArp(frame)) {
            return holdsAt(frame, arpSenderIp, ip) || holdsAt(frame, arpTargetIp, ip);
        }
        return typeOf(frame) == 0x0800U && octet(frame, ipv4Protocol) == protocolTcp
            && (holdsAt(frame, ipv4Source, ip) || holdsAt(frame, ipv4Dest, ip));
    }
    auto const ip = address.v6().bytes;
    if(isNeighborDiscovery(frame)) { return holdsAt(frame, ndTarget, ip); }
    return typeOf(frame) == 0x86ddU && octet(frame, ipv6Next) == protocolTcp
        && (holdsAt(frame, ipv6Source, ip) || holdsAt(frame, ipv6Dest, ip));
}

// Of the frames that are about `address` and IP: sent from it.
[[nodiscard]] bool isFrom(std::span<std::byte const> frame,
                          IpAddr const&              address) {
    return address.isV4() ? holdsAt(frame, ipv4Source, address.v4().octets)
                          : holdsAt(frame, ipv6Source, address.v6().bytes);
}

// A handshake slower than this has to be explained by the wire (Visits::unexplainedHandshake).
constexpr std::chrono::seconds slowHandshake{60};
// The frames about its address the wire has to have spoiled for it. The SYN is repeated at 1, 3, 7, 15, 31 and 63 s,
// and the SYN|ACK to the first one heard on the same steps after it: a handshake over a minute lost six of them at
// least. One lost frame and a timer of a minute is what is caught.
constexpr std::uint32_t explainingFrames = 4;
// How long a damaged ARP message can mislead: an entry's life. ARP has no checksum, and the wire flips bits that a
// real frame check sequence would have caught - a reply with its hardware address damaged is believed until the
// entry expires.
constexpr auto misleadingFor = RouterConfig::Traits::arpEntryTtl;

// A TCP segment as a station sent it, what the end of a connection asks of it.
struct Segment {
    std::uint32_t sequence{0};
    std::uint32_t length{0};   // of its data
    bool          syn{false};
    bool          fin{false};
    bool          rst{false};
};

[[nodiscard]] Segment segmentOf(std::span<std::byte const> frame) {
    auto const wide = [&](std::size_t at) {
        return (std::uint32_t{octet(frame, at)} << 8U) | octet(frame, at + 1);
    };
    bool const          isV4   = typeOf(frame) == 0x0800U;
    std::size_t const   tcp    = isV4 ? tcpBehindIpv4 : tcpBehindIpv6;
    std::uint32_t const inIp   = isV4 ? wide(ipv4Length) - 20U : wide(ipv6Length);
    auto const          flags  = octet(frame, tcp + 13);
    std::uint32_t const header = (octet(frame, tcp + 12) >> 4U) * 4U;
    return Segment{.sequence = (wide(tcp + 4) << 16U) | wide(tcp + 6),
                   .length   = inIp - header,
                   .syn      = (flags & 0x02U) != 0,
                   .fin      = (flags & 0x01U) != 0,
                   .rst      = (flags & 0x04U) != 0};
}

// One side that asks and hears no answer: every time it asked, and what became of it - the question lost, or the
// answer. With an answer that arrives it starts afresh.
struct Asking {
    std::optional<FuzzClock::time_point> last{};
    FuzzClock::duration                  longestGap{0};
    // The first question that arrived and has had no answer sent yet, and the longest one had to wait.
    std::optional<FuzzClock::time_point> waiting{};
    FuzzClock::duration                  longestWait{0};

    void asked(bool                  arrived,
               FuzzClock::time_point now) {
        if(last) { longestGap = std::max(longestGap, now - *last); }
        last = now;
        if(arrived && !waiting) { waiting = now; }
    }

    void answerLost(FuzzClock::time_point now) {
        if(waiting) { longestWait = std::max(longestWait, now - *waiting); }
        waiting.reset();
    }

    // Whether the wire alone kept the answer from it until `end`: it asked again and again - at intervals that at most
    // double, as a retransmission timer's do - and each question that arrived was answered `within` that time: for a
    // segment the half second an acknowledgement may be delayed (RFC 9293 section 3.8.6.3).
    [[nodiscard]] bool inVain(FuzzClock::time_point end,
                              FuzzClock::duration   within = 500ms) const {
        auto const wait = waiting ? std::max(longestWait, end - *waiting) : longestWait;
        return last && end - *last <= 2 * longestGap && wait <= within;
    }
};

// What the wire did to the segments a visit's connection cannot end in order without.
struct EndWatch {
    struct Side {
        // When the last segment arrived that it reads an acknowledgement from.
        std::optional<FuzzClock::time_point> heardAt{};
        Asking                               asking{};
        std::uint32_t                        next{0};   // its next sequence number
    };

    Side   host{};
    Side   router{};
    Asking hostsFin{};
    bool   finArrived{false};
    // When the host gave the connection up. The router learns that later where the reset is lost, or challenged for
    // being behind a gap (RFC 5961 section 3.2): what the two say to each other after it counts for nothing.
    std::optional<FuzzClock::time_point> hostsReset{};

    void segment(Segment const&        seen,
                 bool                  fromHost,
                 bool                  arrived,
                 FuzzClock::time_point now) {
        if(hostsReset) { return; }
        if(seen.rst) {
            if(fromHost) { hostsReset = now; }
            return;
        }
        auto& from = fromHost ? host : router;
        auto& to   = fromHost ? router : host;
        if(fromHost && seen.fin) {
            finArrived = finArrived || arrived;
            hostsFin.asked(false, now);
        }
        auto const end = seen.sequence + seen.length + (seen.syn ? 1U : 0U) + (seen.fin ? 1U : 0U);
        // A keep-alive probe is one behind what was sent before it, with nothing in it (RFC 9293 section 3.8.4). It
        // tells its receiver nothing: with an old sequence number it is dropped before its acknowledgement is looked
        // at (section 3.10.7.4).
        bool const probe = !seen.syn && end == from.next - 1U;
        if(seen.syn || static_cast<std::int32_t>(end - from.next) > 0) { from.next = end; }
        if(probe) { return; }
        if(seen.length != 0 || seen.syn || seen.fin) { from.asking.asked(arrived, now); }
        if(arrived) {
            to.heardAt = now;
            to.asking  = {};
        } else {
            to.asking.answerLost(now);
        }
    }
};

// Whether the wire explains a connection that failed for `reason` at `failedAt`, its bytes `allBack` or not:
//   finWait2      the host's FIN never came, sent again and again
//   userTimeout   the router heard no acknowledgement for all of it, whatever it sent
//   peerRst       the host's user timeout, the same on its side
[[nodiscard]] bool explained(TcpCloseReason        reason,
                             FuzzClock::time_point failedAt,
                             bool                  allBack,
                             EndWatch const&       seen) {
    if(reason == TcpCloseReason::finWait2) {
        return allBack && !seen.finArrived && seen.hostsFin.inVain(failedAt);
    }
    bool const  hosts  = reason == TcpCloseReason::peerRst;
    auto const& gaveUp = hosts ? seen.host : seen.router;
    auto const  end    = hosts ? seen.hostsReset.value_or(FuzzClock::time_point{}) : failedAt;
    return (reason == TcpCloseReason::userTimeout || reason == TcpCloseReason::peerRst)
        && gaveUp.heardAt && end - *gaveUp.heardAt >= HostConfig::Traits::tcpUserTimeout
        && gaveUp.asking.inVain(end);
}

// What the wire did to the frames about a visit's address while its handshake waited.
struct HandshakeWatch {
    IpAddr target{};
    // A damaged ARP message within misleadingFor before the visit, or while its handshake waited.
    bool misled{false};
    bool heldAllAlong{true};
    // Frames about the target the wire spoiled while the handshake waited.
    std::uint32_t spoiled{0};
};

// Whether the wire explains a handshake that took `took`: a quick one needs nothing explained; a slow one, an
// address its host let go of for a while, a misleading ARP message, or explainingFrames spoiled frames about it.
[[nodiscard]] bool explained(std::chrono::milliseconds took,
                             HandshakeWatch const&     seen) {
    return took <= slowHandshake || !seen.heldAllAlong || seen.misled
        || seen.spoiled >= explainingFrames;
}

// Several transfers to different places, as one service.
//
// Each connect has the stack's own SYN budget (243 s; RFC 9293 3.8.3 MUST-23: "at least 3 minutes"), not a deadline
// of its own: at 20 % loss a minute is run out by the wire alone for one connect in 7 800. What the minute caught
// is asked instead: a handshake that took longer is explained by what the wire did to the frames about its address
// while it waited (spoiled(), watch()).
template<typename Node>
class Visits {
public:
    // Zero: the stack's own SYN budget.
    static constexpr std::chrono::milliseconds connectTimeout{0};

    void add(Node&         node,
             IpAddr        target,
             std::uint64_t seed) {
        jobs_.push_back(
          std::make_unique<Transfer<Node>>(node, target, 2000U, 0U, 1U, seed, connectTimeout));
        watched_.push_back(
          HandshakeWatch{.target = target,
                         .misled = damagedArpAt_.has_value()
                                && FuzzClock::now() - *damagedArpAt_ <= misleadingFor});
        ends_.emplace_back();
    }

    // A frame that arrived, or one the wire spoiled: what it was to the end of the visit it belongs to, until then.
    void toTheEnd(std::span<std::byte const> frame,
                  bool                       arrived) {
        if(isArp(frame) || isNeighborDiscovery(frame)) { return; }
        for(std::size_t i = 0; i < jobs_.size(); ++i) {
            if(jobs_[i]->failedAt() || !isAbout(frame, watched_[i].target)) { continue; }
            ends_[i].segment(segmentOf(frame),
                             isFrom(frame, watched_[i].target),
                             arrived,
                             FuzzClock::now());
        }
    }

    // A frame the wire spoiled (Wire::onSpoiled), counted for every visit whose handshake waits.
    void spoiled(std::span<std::byte const> frame,
                 bool                       damaged) {
        bool const misleading = damaged && isArp(frame);
        if(misleading) { damagedArpAt_ = FuzzClock::now(); }
        if(!damaged) { toTheEnd(frame, false); }
        for(std::size_t i = 0; i < jobs_.size(); ++i) {
            if(!waiting(i)) { continue; }
            if(misleading) { watched_[i].misled = true; }
            if(isAbout(frame, watched_[i].target)) { ++watched_[i].spoiled; }
        }
    }

    // Each pass: whether the hosts hold the visits' addresses. One that went away while its handshake waited (a
    // lease lost with its renewals) explains any wait.
    template<typename Holds>
    void watch(Holds const& holds) {
        for(std::size_t i = 0; i < jobs_.size(); ++i) {
            if(waiting(i) && !holds(watched_[i].target)) { watched_[i].heldAllAlong = false; }
        }
    }

    // The first handshake over a minute that the wire does not explain, said; empty: none.
    [[nodiscard]] std::string unexplainedHandshake() const {
        for(std::size_t i = 0; i < jobs_.size(); ++i) {
            auto const  took = jobs_[i]->handshakeTook();
            auto const& seen = watched_[i];
            if(took && !explained(*took, seen)) {
                return "visit " + std::to_string(i + 1) + ": its handshake took " + seconds1(*took)
                     + " s to an address held all along, and the wire spoiled "
                     + std::to_string(seen.spoiled) + " frames about it";
            }
        }
        return {};
    }

    template<typename Tick>
    void service(Tick const& tick) {
        for(auto& job : jobs_) { job->service(tick); }
    }

    [[nodiscard]] bool ended() const {
        return std::ranges::all_of(jobs_, [](auto const& job) { return job->ended(); });
    }

    [[nodiscard]] bool allBack() const {
        return std::ranges::all_of(jobs_,
                                   [](auto const& job) { return job->allBackAt().has_value(); });
    }

    // When the last visit's bytes were back; nothing while one's are not.
    [[nodiscard]] std::optional<FuzzClock::time_point> allBackAt() const {
        std::optional<FuzzClock::time_point> last;
        for(auto const& job : jobs_) {
            auto const at = job->allBackAt();
            if(!at) { return std::nullopt; }
            if(!last || *at > *last) { last = at; }
        }
        return last;
    }

    [[nodiscard]] std::size_t size() const { return jobs_.size(); }

    [[nodiscard]] std::size_t exact() const {
        return static_cast<std::size_t>(
          std::ranges::count_if(jobs_, [](auto const& job) { return job->exact(); }));
    }

    // Exact, or ended early in a way the wire explains, with every byte that came the right one.
    [[nodiscard]] bool right(std::size_t index) const {
        auto const& job = *jobs_[index];
        return job.exact()
            || (job.failedHonestly() && job.failedAt()
                && explained(job.reason(),
                             *job.failedAt(),
                             job.allBackAt().has_value(),
                             ends_[index]));
    }

    [[nodiscard]] bool allRight() const {
        return std::ranges::all_of(std::views::iota(std::size_t{0}, jobs_.size()),
                                   [&](std::size_t index) { return right(index); });
    }

    // The first visit that is not right, and - when its connection has not ended - that it is still open after
    // `waited` for its close.
    [[nodiscard]] std::string firstTrouble(std::chrono::milliseconds waited) const {
        for(std::size_t i = 0; i < jobs_.size(); ++i) {
            if(!right(i)) {
                return "visit " + std::to_string(i + 1) + ": " + jobs_[i]->describe()
                     + (jobs_[i]->ended() ? std::string{}
                                          : ", its connection STILL OPEN " + seconds1(waited)
                                              + " s after the wait for its bytes");
            }
        }
        return {};
    }

    void letGo() {
        for(auto& job : jobs_) { job->letGo(); }
    }

private:
    [[nodiscard]] bool waiting(std::size_t index) const {
        return !jobs_[index]->handshakeTook() && !jobs_[index]->ended();
    }

    std::vector<std::unique_ptr<Transfer<Node>>> jobs_{};
    std::vector<HandshakeWatch>                  watched_{};
    std::vector<EndWatch>                        ends_{};
    std::optional<FuzzClock::time_point>         damagedArpAt_{};
};

// The longest the stack takes to end a connection by itself once the bytes are back and the router has closed - the
// bound of the wait for the visits' closes. Our FIN is sent again until it is acknowledged or the user timeout ends
// the connection (a FIN in flight is owed: Tcp::withinUserTimeout). Then FIN-WAIT-2 waits for the peer's FIN until
// tcpFinWait2 has passed without an acceptable segment (a peer that only closes sends none but the FIN), and the
// FIN that arrives within that wait starts TIME-WAIT: the peer's own user timeout ends nothing of ours later.
//
// A fixed minute was no bound ('loss 20 %' seed 249, when it was found; no seed of 1..300 pins it on the current
// draws): a FIN lost three times on a 10 s timer closed 78 s after the bytes were back. The timer was the first round
// trip measured, taken whole (RFC 6298 section 2.2: RTO = 3 R): an echo of 3 s through a segment the host had to send
// again (RFC 7323 section 4.1 allows the sample) - first because the handshake gave no sample then (it does now:
// docs/Net/Tcp.md, "Timestamps").
using StackTraits = RouterConfig::Traits;
constexpr std::chrono::milliseconds closeLimit
  = StackTraits::tcpUserTimeout + StackTraits::tcpFinWait2 + StackTraits::tcpTimeWait;

// How the router's visits went: what was wrong (empty: nothing), when the last one's bytes were back after the
// visits began (or how long that wait was, when they were not), and how long the wait for their closes took.
struct VisitEnd {
    std::string               what{};
    std::chrono::milliseconds backAfter{0};
    std::chrono::milliseconds waited{0};
};

// The visits as every run judges them: every byte back within the wire's `limit`, then every connection ended
// within closeLimit - and exact, in order. A visit whose bytes come back later than the limit does not count, though
// its close is waited for all the same; one still open at closeLimit is named so.
template<typename Node,
         typename Io,
         typename Pass>
[[nodiscard]] VisitEnd visitTrouble(Wire<FuzzClock,
                                         Io>&                 wire,
                                    Visits<Node>&             visits,
                                    std::chrono::milliseconds limit,
                                    Pass const&               pass) {
    VisitEnd   end;
    auto const began = FuzzClock::now();
    bool const back  = run(wire, limit, pass, [&] { return visits.allBack() || visits.ended(); });
    auto const asked = FuzzClock::now();
    (void)run(wire, closeLimit, pass, [&] { return visits.ended(); }, 1);
    end.waited    = FuzzClock::now() - asked;
    end.backAfter = visits.allBackAt().value_or(asked) - began;
    if(back && visits.allRight()) { return end; }
    end.what = std::to_string(visits.exact()) + " of " + std::to_string(visits.size())
             + " visits came back exact";
    if(!back) {
        end.what += "; the visits' bytes were not all back within " + seconds1(limit) + " s";
    }
    end.what += "; " + visits.firstTrouble(end.waited);
    return end;
}

struct Profile {
    std::string_view     name;
    ImpairmentSpec       spec;
    std::chrono::seconds limit;   // for all three to be addressed, and again for the visits
};

// The limits: several times the slowest of thirty seeds.
constexpr std::array profiles{
  Profile{      .name = "clean",.spec = {.byteTime = megabits(100)},.limit = 30s          },
  Profile{  .name  = "loss 5 %",
          .spec  = {.loss = Chance::percent(5), .byteTime = megabits(100)},
          .limit = 120s},
  Profile{ .name  = "loss 20 %",
          .spec  = {.loss = Chance::percent(20), .byteTime = megabits(100)},
          .limit = 600s},
  Profile{.name  = "everything",
          .spec  = {.loss        = Chance::percent(3),
          .corrupt     = Chance::percent(1),
          .duplicate   = Chance::percent(3),
          .reorder     = Chance::percent(10),
          .delay       = 5ms,
          .jitter      = 2ms,
          .reorderHold = 4ms,
          .byteTime    = megabits(10),
          .queueFrames = 16},
          .limit = 300s},
};

[[nodiscard]] MacAddress hostMac(std::size_t index) {
    MacAddress mac = HostConfig::mac;
    mac.octets[5]  = static_cast<std::byte>(0x10 + index);
    return mac;
}

// RFC 4291 appendix A: the interface identifier of a 48-bit hardware address is that address with ff:fe put in
// its middle and the universal/local bit inverted. Behind the advertised prefix, that is the address a host forms.
[[nodiscard]] Ipv6Address formedFrom(MacAddress const& mac) {
    Ipv6Address address{};
    for(std::size_t i = 0; i < 8; ++i) {
        address.bytes[i] = static_cast<std::byte>(prefixBytes[i]);
    }
    address.bytes[8]  = mac.octets[0] ^ std::byte{0x02};
    address.bytes[9]  = mac.octets[1];
    address.bytes[10] = mac.octets[2];
    address.bytes[11] = std::byte{0xff};
    address.bytes[12] = std::byte{0xfe};
    address.bytes[13] = mac.octets[3];
    address.bytes[14] = mac.octets[4];
    address.bytes[15] = mac.octets[5];
    return address;
}

[[nodiscard]] bool inPool4(Ipv4Address address) {
    auto const last = std::to_integer<unsigned>(address.octets[3]);
    for(std::size_t i = 0; i < 3; ++i) {
        if(std::to_integer<std::uint8_t>(address.octets[i]) != poolBase4[i]) { return false; }
    }
    return last >= poolBase4[3] && last < static_cast<unsigned>(poolBase4[3] + poolSize);
}

[[nodiscard]] bool inPool6(Ipv6Address const& address) {
    for(std::size_t i = 0; i < 8; ++i) {
        if(std::to_integer<std::uint8_t>(address.bytes[i]) != prefixBytes[i]) { return false; }
    }
    for(std::size_t i = 8; i < 14; ++i) {
        if(address.bytes[i] != std::byte{0}) { return false; }
    }
    auto const tail = (std::to_integer<unsigned>(address.bytes[14]) << 8)
                    | std::to_integer<unsigned>(address.bytes[15]);
    return tail >= 0x100U && tail < 0x100U + poolSize;
}

struct Addresses {
    Ipv4Address lease{};
    Ipv6Address formed{};
    Ipv6Address assigned{};

    [[nodiscard]] bool operator==(Addresses const&) const = default;
};

// ---- one frame lost (--drop-each)
//
// Every frame of the address conversations lost once, in turn: a clean run counts the frames the stations send
// until all three hosts are addressed, named and have the time, then one run for each of them loses that frame and
// only that one. What a lost
// frame may cost is what its protocol's retransmission takes, no more - a lost reply that costs a whole poll period
// (a lost OFFER that cost 8 s where RFC 2131 says 4 +- 1) is caught here. The frame is lost by turning its EtherType
// into one nobody speaks (0x88b5, IEEE 802 local experimental, Wire::tamper): every station drops it unread, and the
// wire's dice see nothing of it, so the run is the clean one up to that frame.

// What a frame of the conversations is, read from its own octets (RFC 2131 section 9.6, RFC 8415 section 7.3,
// RFC 4861 section 4, RFC 3810 section 5.2, RFC 1035 section 4.2.1, RFC 4330 section 4), and what losing it may cost
// on top of the clean run.
struct FrameKind {
    std::string_view          name;
    std::chrono::milliseconds bound;
};

// RFC 2131 section 4.1: "the delay before the first retransmission SHOULD be 4 seconds randomized by the value of a
// uniform random number chosen from the range -1 to +1" - for a lost DISCOVER, OFFER, REQUEST or ACK alike.
constexpr std::chrono::milliseconds dhcpBound{5000};
// RFC 8415 section 15: the first RT = IRT + RAND*IRT, RAND within -0.1..+0.1; section 7.6 (Table 1): SOL_TIMEOUT and
// REQ_TIMEOUT 1 s. A lost Solicit or Advertise is sent again at the end of the first RT (section 18.2.1: the
// Advertises are collected until then in the clean run too), a lost Request or Reply at its first RT.
constexpr std::chrono::milliseconds dhcpv6Bound{1100};
// RFC 4861 section 6.3.7: Router Solicitations RTR_SOLICITATION_INTERVAL (4 s, section 10) apart; section 6.2.6: the
// answer delayed by up to MAX_RA_DELAY_TIME (0.5 s).
constexpr std::chrono::milliseconds routerBound{4500};
// Address resolution asked again after RETRANS_TIMER (RFC 4861 section 7.2.2 and section 10: 1 s). ARP has no
// retransmission bound of its own - RFC 1122 section 2.3.2.1 only sets a floor, "1 per second per destination" - so
// a lost ARP frame is held to the stack's arpRequestRetry, which sits on that floor. A lost Duplicate Address
// Detection probe costs nothing: nobody answers it.
constexpr std::chrono::milliseconds neighborBound{1000};
static_assert(HostConfig::Traits::ndpRetry == neighborBound
                && HostConfig::Traits::arpRequestRetry == neighborBound,
              "the hosts ask for a neighbour again a second after the last question");
// The step a run's clock moves (SimNet.hpp run()): a retransmission timer is seen at most this late.
constexpr std::chrono::milliseconds passSlack{20};

// RFC 6762 section 8.1: probes "250 ms" apart, the first after "a short random delay time, uniformly distributed in
// the range 0-250 ms" - the three hosts here are all "sim-host", so a lost probe is the conflict heard one probe
// later, and the new name's first probe up to one such delay after that.
constexpr std::chrono::milliseconds mdnsBound{500};

// RFC 1035 section 4.2.1: "the minimum retransmission interval should be 2-5 seconds" - the hosts' resolver asks
// again after dnsTimeout, the floor of that, and a lost query or answer may cost that much.
constexpr std::chrono::milliseconds dnsBound{2000};
static_assert(HostConfig::Traits::dnsTimeout == dnsBound,
              "the resolver asks again after 2 s");
// RFC 4330 section 10: "A client MUST NOT under any conditions use a poll interval less than 15 seconds" - the
// hosts' time client gives a request up after sntpTimeout and asks again sntpRetry later, at that floor: a lost
// request or answer costs both.
constexpr std::chrono::milliseconds sntpBound{20000};
static_assert(HostConfig::Traits::sntpTimeout + HostConfig::Traits::sntpRetry == sntpBound,
              "the time client asks again 20 s after a request nobody answered");

// The UDP ports of a frame, the UDP header at `udp`: its source's and its destination's.
[[nodiscard]] bool fromOrTo(std::span<std::byte const> frame,
                            std::size_t                udp,
                            unsigned                   port) {
    return ((octet(frame, udp) << 8U) | octet(frame, udp + 1)) == port
        || ((octet(frame, udp + 2) << 8U) | octet(frame, udp + 3)) == port;
}

// UDP to or from port 5353 (RFC 6762 section 3), the UDP header at `udp`.
[[nodiscard]] bool mdns(std::span<std::byte const> frame,
                        std::size_t                udp) {
    return ((octet(frame, udp) << 8U) | octet(frame, udp + 1)) == 5353
        || ((octet(frame, udp + 2) << 8U) | octet(frame, udp + 3)) == 5353;
}

[[nodiscard]] FrameKind kindOf(std::span<std::byte const> frame) {
    constexpr std::size_t udpLength = 8;
    constexpr std::size_t dhcpOptions
      = 240;   // the fixed fields and the magic cookie (RFC 2131 section 3)
    switch(typeOf(frame)) {
    case 0x0806U: return {"ARP", neighborBound};
    case 0x0800U:
        {
            std::size_t const udp = 14 + (std::size_t{octet(frame, 14) & 0xfU} * 4);
            if(octet(frame, ipv4Protocol) == 17 && mdns(frame, udp)) { return {"mDNS", mdnsBound}; }
            if(octet(frame, ipv4Protocol) == 17 && fromOrTo(frame, udp, 53)) {
                return {"DNS", dnsBound};
            }
            if(octet(frame, ipv4Protocol) == 17 && fromOrTo(frame, udp, sntp::port)) {
                return {"SNTP", sntpBound};
            }
            if(octet(frame, ipv4Protocol) != 17
               || (((octet(frame, udp) << 8U) | octet(frame, udp + 1)) != 68
                   && ((octet(frame, udp) << 8U) | octet(frame, udp + 1)) != 67))
            {
                return {"IPv4, other", std::chrono::milliseconds{0}};
            }
            // Option 53, DHCP Message Type (RFC 2132 section 9.6).
            for(std::size_t at = udp + udpLength + dhcpOptions; at + 2 < frame.size();) {
                unsigned const code = octet(frame, at);
                if(code == 0) {
                    ++at;
                    continue;
                }
                if(code == 255) { break; }
                if(code == 53) {
                    switch(octet(frame, at + 2)) {
                    case 1:  return {"DHCPDISCOVER", dhcpBound};
                    case 2:  return {"DHCPOFFER", dhcpBound};
                    case 3:  return {"DHCPREQUEST", dhcpBound};
                    case 5:  return {"DHCPACK", dhcpBound};
                    case 6:  return {"DHCPNAK", dhcpBound};
                    default: return {"DHCP, other", dhcpBound};
                    }
                }
                at += 2 + octet(frame, at + 1);
            }
            return {"DHCP, no type", dhcpBound};
        }
    case 0x86ddU:
        if(octet(frame, ipv6Next) == 17 && mdns(frame, 54)) { return {"mDNS", mdnsBound}; }
        if(octet(frame, ipv6Next) == 17 && fromOrTo(frame, 54, 53)) { return {"DNS", dnsBound}; }
        if(octet(frame, ipv6Next) == 17 && fromOrTo(frame, 54, sntp::port)) {
            return {"SNTP", sntpBound};
        }
        // DHCPv6: client port 546, server port 547 (RFC 8415 section 7.2).
        if(octet(frame, ipv6Next) == 17 && (fromOrTo(frame, 54, 546) || fromOrTo(frame, 54, 547))) {
            switch(
              octet(frame,
                    62)) {   // msg-type, the first octet of a DHCPv6 message (RFC 8415 section 8)
            case 1:  return {"DHCPv6 Solicit", dhcpv6Bound};
            case 2:  return {"DHCPv6 Advertise", dhcpv6Bound};
            case 3:  return {"DHCPv6 Request", dhcpv6Bound};
            case 7:  return {"DHCPv6 Reply", dhcpv6Bound};
            default: return {"UDP over IPv6, other", std::chrono::milliseconds{0}};
            }
        }
        // A Multicast Listener Report carries a Hop-by-Hop Router Alert (RFC 3810 section 5): nobody here snoops.
        if(octet(frame, ipv6Next) == 0) { return {"MLD report", std::chrono::milliseconds{0}}; }
        if(octet(frame, ipv6Next) == icmpv6Next) {
            switch(octet(frame, icmpv6Type)) {
            case 133: return {"Router Solicitation", routerBound};
            case 134: return {"Router Advertisement", routerBound};
            case 135: return {"Neighbor Solicitation", neighborBound};
            case 136: return {"Neighbor Advertisement", neighborBound};
            default:  break;
            }
        }
        return {"IPv6, other", std::chrono::milliseconds{0}};
    default: return {"other", std::chrono::milliseconds{0}};
    }
}

// The two things a node says in its log once the wire has taken everything - its link's silence, its lease let go -
// held against what the wire took. Port 0 is the router's, then the hosts'.
class Verdicts {
public:
    // A frame of `port`'s that arrived; one the wire spoiled, whoever sent it.
    void arrived(std::size_t                port,
                 std::span<std::byte const> frame) {
        for(std::size_t i = 0; i < heard_.size(); ++i) {
            if(i != port) { heard_[i] = Since{.at = FuzzClock::now()}; }
        }
        lease(frame, true);
    }

    void spoiled(std::span<std::byte const> frame) {
        for(auto& since : heard_) { ++since.spoiled; }
        lease(frame, false);
    }

    // Every frame as it was sent. A lease runs from the first copy of the REQUEST its ACK answers: the copies share
    // an 'xid', so the ACK does not say which one it came to (RFC 2131 sections 4.4.1 and 4.4.5).
    void offered(std::span<std::byte const> frame) {
        if(kindOf(frame).name != "DHCPREQUEST") { return; }
        for(std::size_t i = 0; i < hostCount; ++i) {
            if(holdsAt(frame, dhcpClientMac, hostMac(i).octets) && !answers(frame, requests_[i])) {
                requests_[i].at = FuzzClock::now();
                std::ranges::copy(frame.subspan(dhcpXid, requests_[i].xid.size()),
                                  requests_[i].xid.begin());
            }
        }
    }

    // `station` restarted its link ("frames out and nothing in"): nothing arrived for the window and its probes, and
    // the wire took a frame of each probe's.
    void restarted(std::size_t station) {
        using Traits = HostConfig::Traits;
        ++restarts_;
        judge(heard_[station],
              Traits::linkSilence + Traits::ndpRetries * Traits::ndpRetry,
              Traits::ndpRetries,
              "station " + std::to_string(station) + " restarted its link");
    }

    // Host `index` let its lease go: it had run out, and the renewals were in vain - an answer, sent to the address
    // itself, may wait until the server has resolved it.
    void lapsed(std::size_t index) {
        using Traits = RouterConfig::Traits;
        ++lapses_;
        auto const& lease = leases_[index];
        auto const  now   = FuzzClock::now();
        if(!trouble_.empty()
           || (lease.from && now - *lease.from >= leaseTime
               && lease.asking.inVain(now, Traits::arpRequestRetries * Traits::arpRequestRetry)))
        {
            return;
        }
        trouble_ = "host " + std::to_string(index + 1)
                 + " let its lease go, and the wire does not explain it";
    }

    [[nodiscard]] bool anyLapsed() const { return lapses_ != 0; }

    // The first of them the wire does not explain, or a line in the log that none of them is; empty: neither.
    [[nodiscard]] std::string trouble() const {
        if(!trouble_.empty()) { return trouble_; }
        auto const restarts
          = UcLogShim::taken("net: frames out and nothing in, {} probes unanswered");
        auto const lapses = UcLogShim::taken("dhcp: lease expired - releasing address");
        if(restarts == restarts_ && lapses == lapses_) { return {}; }
        return "the log says " + std::to_string(restarts) + " links restarted and "
             + std::to_string(lapses) + " leases expired, there were " + std::to_string(restarts_)
             + " and " + std::to_string(lapses_);
    }

private:
    struct Since {
        std::optional<FuzzClock::time_point> at{};
        std::uint32_t                        spoiled{0};
    };

    struct Request {
        std::array<std::byte, 4> xid{};
        FuzzClock::time_point    at{};
    };

    struct Lease {
        std::optional<FuzzClock::time_point> from{};
        Asking                               asking{};
    };

    [[nodiscard]] static bool answers(std::span<std::byte const> frame,
                                      Request const&             request) {
        return holdsAt(frame, dhcpXid, request.xid);
    }

    // A DHCP message of a host's (BOOTREQUEST) or for it (RFC 2131 section 2).
    void lease(std::span<std::byte const> frame,
               bool                       arrived) {
        if(typeOf(frame) != 0x0800U || octet(frame, ipv4Protocol) != 17U) { return; }
        auto const now = FuzzClock::now();
        for(std::size_t i = 0; i < hostCount; ++i) {
            if(!holdsAt(frame, dhcpClientMac, hostMac(i).octets)) { continue; }
            if(octet(frame, dhcpOperation) == 1U) {
                leases_[i].asking.asked(arrived, now);
            } else if(!arrived) {
                leases_[i].asking.answerLost(now);
            } else if(kindOf(frame).name == "DHCPACK" && answers(frame, requests_[i])) {
                leases_[i] = Lease{.from = requests_[i].at};
            }
        }
    }

    void judge(Since const&              since,
               std::chrono::milliseconds atLeast,
               std::uint32_t             spoiled,
               std::string const&        what) {
        auto const silent = std::chrono::duration_cast<std::chrono::milliseconds>(
          FuzzClock::now() - since.at.value_or(FuzzClock::now()));
        if(!trouble_.empty() || (silent >= atLeast && since.spoiled >= spoiled)) { return; }
        trouble_ = what + " " + seconds1(silent) + " s after the last frame it had to hear, "
                 + std::to_string(since.spoiled) + " spoiled since";
    }

    std::array<Since, hostCount + 1> heard_{};
    std::array<Request, hostCount>   requests_{};
    std::array<Lease, hostCount>     leases_{};
    std::size_t                      restarts_{0};
    std::size_t                      lapses_{0};
    std::string                      trouble_{};
};

// What each host has, and its name (mDNS): its lease, its formed address, its DHCPv6 address, its time server's
// address (DNS), the time (SNTP), the name ours. The name last: it is judged by rank (lateness).
constexpr std::size_t milestones = 6;

// One run's frames: counted, or one of them lost.
struct Losing {
    std::size_t lose{0};   // the frame lost, from 1; 0: none, the frames counted
    std::vector<FrameKind>
         kinds{};   // each frame the stations sent until all were addressed and named
    bool counting{true};
    // When each host reached each milestone: each is judged against the clean run's, not the last of them all -
    // a lost Solicit late by 1 s is not hidden behind a DHCPv4 exchange that ends later anyway.
    std::array<std::array<std::optional<FuzzClock::time_point>, milestones>, hostCount> reached{};
};

struct Outcome {
    bool                      addressed{false};
    std::chrono::milliseconds addressedAfter{0};
    std::string trouble{};   // the first thing that was not as it has to be; empty: nothing

    [[nodiscard]] bool good() const { return addressed && trouble.empty(); }
};

[[nodiscard]] Outcome addresses(Profile const& profile,
                                std::uint64_t  seed,
                                char const*    capture = nullptr,
                                Losing*        losing  = nullptr) {
    FuzzClock::reset();
    FuzzClock::advance(5s);

    Wire<FuzzClock> wire{seed};
    if(capture != nullptr && !wire.capture(capture)) {
        std::printf("  cannot write %s\n", capture);
    }

    using Router                              = Station<RouterConfig>;
    using Host                                = Station<HostConfig>;
    auto                               router = std::make_unique<Router>(wire, seed * 10 + 1);
    std::vector<std::unique_ptr<Host>> hosts;
    hosts.reserve(hostCount);
    for(std::size_t i = 0; i < hostCount; ++i) {
        hosts.push_back(std::make_unique<Host>(wire, seed * 10 + 2 + i, hostMac(i)));
    }
    wire.impair(router->port, profile.spec);
    for(auto const& host : hosts) { wire.impair(host->port, profile.spec); }
    std::array<MacAddress, hostCount + 1> stations{RouterConfig::mac};
    for(std::size_t i = 0; i < hostCount; ++i) { stations[i + 1] = hostMac(i); }
    router->watchNeighbors(stations);
    for(auto const& host : hosts) { host->watchNeighbors(stations); }

    AddressServers servers{router->eth()};
    servers.start();
    if(losing != nullptr) { servers.serveNamesAndTime(); }
    Visits<typename Router::Node> visits;
    ServiceGroup                  routerGroup{router->node, servers, visits};
    Verdicts                      verdicts;
    // From the start: a damaged ARP or ND message before the visits can mislead them.
    wire.onSpoiled([&](std::span<std::byte const> frame, bool damaged) {
        visits.spoiled(frame, damaged);
        if(!damaged) { verdicts.spoiled(frame); }
    });
    wire.onOffered([&](std::size_t, std::span<std::byte const> frame, FuzzClock::time_point) {
        verdicts.offered(frame);
    });
    wire.onDelivered(
      [&](std::size_t port, std::span<std::byte const> frame, FuzzClock::time_point) {
          visits.toTheEnd(frame, true);
          verdicts.arrived(port, frame);
      });
    std::array<std::uint32_t, hostCount + 1> restartsSeen{};
    std::array<bool, hostCount>              leased{};
    auto const                               said = [&] {
        for(std::size_t i = 0; i <= hostCount; ++i) {
            std::uint32_t const restarts = i == 0 ? router->stats().linkSilentRestarts
                                                  : hosts[i - 1]->stats().linkSilentRestarts;
            if(std::exchange(restartsSeen[i], restarts) != restarts) { verdicts.restarted(i); }
        }
        for(std::size_t i = 0; i < hostCount; ++i) {
            bool const has = hosts[i]->eth().host.hasIp();
            if(std::exchange(leased[i], has) && !has) { verdicts.lapsed(i); }
        }
    };
    auto const holds = [&](IpAddr const& address) {
        return std::ranges::any_of(hosts, [&](auto const& host) {
            auto const& h = host->eth().host;
            return address.isV4() ? h.hasIp() && h.ip == address.v4()
                                  : h.ownsV6(address.v6()) || h.ownsDhcpV6(address.v6());
        });
    };

    // Every host is an echo service too: the router will come visiting.
    Echo         echo0{hosts[0]->node.tcp(echoPort)};
    Echo         echo1{hosts[1]->node.tcp(echoPort)};
    Echo         echo2{hosts[2]->node.tcp(echoPort)};
    ServiceGroup group0{hosts[0]->node, echo0};
    ServiceGroup group1{hosts[1]->node, echo1};
    ServiceGroup group2{hosts[2]->node, echo2};
    auto const   pass = [&] {
        (void)routerGroup.poll();
        (void)group0.poll();
        (void)group1.poll();
        (void)group2.poll();
        visits.watch(holds);
        said();
        if(losing == nullptr) { return; }
        for(std::size_t i = 0; i < hostCount; ++i) {
            auto const&                        h        = hosts[i]->eth().host;
            auto const&                        services = hosts[i]->node.host();
            std::array<bool, milestones> const has{h.hasIp(),
                                                   h.v6HasGlobal(),
                                                   h.v6HasDhcp,
                                                   services.timeServerResolved(),
                                                   services.sntp().last().has_value(),
                                                   services.mdns().established()};
            for(std::size_t m = 0; m < milestones; ++m) {
                if(has[m] && !losing->reached[i][m]) { losing->reached[i][m] = FuzzClock::now(); }
            }
        }
    };

    Outcome    outcome;
    auto const trouble = [&](std::string const& what) {
        if(outcome.trouble.empty()) { outcome.trouble = what; }
    };
    auto const read = [&] {
        std::vector<Addresses> all;
        for(auto const& host : hosts) {
            auto const& h = host->eth().host;
            all.push_back(Addresses{.lease    = h.ip,
                                    .formed   = h.v6Global(),
                                    .assigned = h.v6HasDhcp ? h.v6Dhcp : Ipv6Address{}});
        }
        return all;
    };

    if(losing != nullptr) {
        wire.tamper([losing](std::size_t, std::span<std::byte> frame) {
            if(!losing->counting) { return; }
            losing->kinds.push_back(kindOf(frame));
            if(losing->kinds.size() == losing->lose) {
                frame[etherType]     = std::byte{0x88};
                frame[etherType + 1] = std::byte{0xb5};
            }
        });
    }

    // ---- addressed
    auto const began  = FuzzClock::now();
    outcome.addressed = run(
      wire,
      profile.limit,
      pass,
      [&] {
          return std::ranges::all_of(hosts, [&](auto const& host) {
              auto const& h = host->eth().host;
              return h.hasIp() && h.v6HasGlobal() && h.v6HasDhcp
                  && (losing == nullptr
                      || (host->node.host().mdns().established()
                          && host->node.host().sntp().last().has_value()));
          });
      },
      1);
    outcome.addressedAfter = FuzzClock::now() - began;
    if(losing != nullptr) { losing->counting = false; }
    auto const first = read();
    if(!outcome.addressed) {
        std::string missing;
        // The hosts that lack something, each with what: "host 1: host 2: host 3: no lease" read as three hosts
        // without a lease, where one had none.
        for(std::size_t i = 0; i < hostCount; ++i) {
            auto const&       h    = hosts[i]->eth().host;
            std::string const lack = std::string{h.hasIp() ? "" : " no lease"}
                                   + (h.v6HasGlobal() ? "" : " no formed address")
                                   + (h.v6HasDhcp ? "" : " no DHCPv6 address");
            if(!lack.empty()) { missing += " host " + std::to_string(i + 1) + ":" + lack; }
        }
        trouble("not all addressed in " + seconds1(outcome.addressedAfter) + " s:" + missing);
    }
    for(std::size_t i = 0; outcome.addressed && i < hostCount; ++i) {
        auto const& h    = hosts[i]->eth().host;
        auto const  name = "host " + std::to_string(i + 1);
        if(!inPool4(first[i].lease)) { trouble(name + ": its lease is not out of the pool"); }
        if(!(h.gateway == Ipv4Address{"192.0.2.1"})) {
            trouble(name + ": its gateway is not the router");
        }
        if(!(first[i].formed == formedFrom(hostMac(i)))) {
            trouble(name + ": its formed address is not the prefix and its hardware address");
        }
        if(!inPool6(first[i].assigned)) {
            trouble(name + ": its DHCPv6 address is not out of the pool");
        }
        for(std::size_t other = 0; other < i; ++other) {
            if(first[i].lease == first[other].lease) { trouble(name + ": a lease given twice"); }
            if(first[i].assigned == first[other].assigned) {
                trouble(name + ": a DHCPv6 address given twice");
            }
        }
    }
    if(outcome.addressed
       && (servers.leases4(FuzzClock::now()) != hostCount
           || servers.leases6(FuzzClock::now()) != hostCount))
    {
        trouble("the servers hold " + std::to_string(servers.leases4(FuzzClock::now())) + " and "
                + std::to_string(servers.leases6(FuzzClock::now())) + " leases for three hosts");
    }

    // ---- kept: two renewals on (a lease is two minutes, renewed after one); not where one frame is lost
    if(outcome.good() && losing == nullptr) {
        (void)run(wire, 150s, pass, [] { return false; }, 1);
        // A host whose every renewal the wire took (Verdicts::lapsed) is given the address it had, soon after.
        if(verdicts.anyLapsed()) {
            (void)run(wire, 60s, pass, [&] { return read() == first; }, 1);
        }
        if(!(read() == first)) { trouble("an address changed across the renewals"); }
        if(servers.leases4(FuzzClock::now()) != hostCount
           || servers.leases6(FuzzClock::now()) != hostCount)
        {
            trouble("after the renewals the servers hold "
                    + std::to_string(servers.leases4(FuzzClock::now())) + " and "
                    + std::to_string(servers.leases6(FuzzClock::now())) + " leases");
        }
    }

    // ---- usable: the router visits every address of every host
    if(outcome.good() && losing == nullptr) {
        for(std::size_t i = 0; i < hostCount; ++i) {
            visits.add(router->node, IpAddr{first[i].lease}, seed + 10 * i);
            visits.add(router->node, IpAddr{first[i].formed}, seed + 10 * i + 1);
            visits.add(router->node, IpAddr{first[i].assigned}, seed + 10 * i + 2);
        }
        if(auto const end = visitTrouble(wire, visits, profile.limit, pass); !end.what.empty()) {
            trouble(end.what);
        }
        if(auto const slow = visits.unexplainedHandshake(); !slow.empty()) { trouble(slow); }
    }
    visits.letGo();

    // One run asked for by itself: what the router counted, for whoever reads the capture beside it.
    if(capture != nullptr) {
        std::printf("  the router's counters:");
        router->stats().forEach([](std::string_view name, std::uint32_t value) {
            if(value != 0) {
                std::printf(" %.*s=%u", static_cast<int>(name.size()), name.data(), value);
            }
        });
        std::printf("\n");
    }

    // ---- and what every run is asked
    if(!router->accounted()) { trouble("the router: a frame without an outcome"); }
    if(auto const& finding = router->wireFinding()) {
        trouble("the router, WireCheck: " + *finding);
    }
    std::uint32_t refused = wire.tally(router->port).refused;
    for(std::size_t i = 0; i < hostCount; ++i) {
        auto const name = "host " + std::to_string(i + 1);
        if(!hosts[i]->accounted()) { trouble(name + ": a frame without an outcome"); }
        if(auto const& finding = hosts[i]->wireFinding()) {
            trouble(name + ", WireCheck: " + *finding);
        }
        refused += wire.tally(hosts[i]->port).refused;
    }
    if(auto const unexplained = verdicts.trouble(); !unexplained.empty()) { trouble(unexplained); }
    if(refused != 0) { trouble(std::to_string(refused) + " frames a station's port did not take"); }
    if(auto const held = router->held(); !held.empty()) { trouble("the router holds: " + held); }
    for(std::size_t i = 0; i < hostCount; ++i) {
        if(auto const held = hosts[i]->held(); !held.empty()) {
            trouble("host " + std::to_string(i + 1) + " holds: " + held);
        }
    }
    wire.flush();
    return outcome;
}

// The n-th address of the router's DHCPv6 pool.
[[nodiscard]] Ipv6Address pooled(std::size_t index) {
    Ipv6Address address{pool6Text};
    address.bytes[15]
      = static_cast<std::byte>(std::to_integer<std::size_t>(address.bytes[15]) + index);
    return address;
}

// A host on a link where the first addresses the DHCPv6 server has to give are held by somebody already.
//
// RFC 8415 section 18.2.10.1: "The client MUST perform duplicate address detection ... on each of the received
// addresses ... before using the received addresses for any traffic. If any of the addresses are found to be in
// use on the link, the client sends a Decline message to the server". All of it at once here: the client's
// probe, the holder's answer to it, the Decline, the server taking the address out of its pool, and the next
// address - until one is free. The wire is clean: a probe or its answer that is lost is a duplicate that is not
// found (RFC 4862 section 5.4.4: "Duplicate Address Detection is not completely reliable").
[[nodiscard]] Outcome squatter(std::uint64_t seed,
                               char const*   capture = nullptr) {
    FuzzClock::reset();
    FuzzClock::advance(5s);

    Wire<FuzzClock> wire{seed};
    if(capture != nullptr && !wire.capture(capture)) {
        std::printf("  cannot write %s\n", capture);
    }

    using Router      = Station<RouterConfig>;
    using Host        = Station<HostConfig>;
    using Holder      = Station<SquatterConfig>;
    auto       router = std::make_unique<Router>(wire, seed * 10 + 1);
    auto       host   = std::make_unique<Host>(wire, seed * 10 + 2, hostMac(0));
    auto       holder = std::make_unique<Holder>(wire, seed * 10 + 3, SquatterConfig::mac);
    auto const spec   = ImpairmentSpec{.byteTime = megabits(100)};
    wire.impair(router->port, spec);
    wire.impair(host->port, spec);
    wire.impair(holder->port, spec);
    std::array const stations{RouterConfig::mac, hostMac(0), SquatterConfig::mac};
    router->watchNeighbors(stations);
    host->watchNeighbors(stations);
    holder->watchNeighbors(stations);

    Outcome    outcome;
    auto const trouble = [&](std::string const& what) {
        if(outcome.trouble.empty()) { outcome.trouble = what; }
    };

    auto& held       = holder->eth().host;
    using HolderHost = std::remove_cvref_t<decltype(held)>;
    for(std::size_t i = 0; i < squatted; ++i) {
        if(!held.setV6Address(pooled(i),
                              Ipv6Address{prefixText},
                              HolderHost::infiniteLifetime,
                              HolderHost::infiniteLifetime))
        {
            trouble("the holder has no room for its addresses");
        }
    }

    AddressServers servers{router->eth()};
    servers.start();
    Visits<typename Router::Node> visits;
    ServiceGroup                  routerGroup{router->node, servers, visits};
    Echo                          hostEcho{host->node.tcp(echoPort)};
    Echo                          holderEcho{holder->node.tcp(echoPort)};
    ServiceGroup                  hostGroup{host->node, hostEcho};
    ServiceGroup                  holderGroup{holder->node, holderEcho};

    auto const& h    = host->eth().host;
    auto const  pass = [&] {
        (void)routerGroup.poll();
        (void)hostGroup.poll();
        (void)holderGroup.poll();
        // At no moment is an address somebody else holds the host's: not a source, not answered for.
        for(std::size_t i = 0; i < squatted; ++i) {
            if(h.ownsDhcpV6(pooled(i))
               || h.sourceFor(IpAddr{pooled(squatted + 2)}) == IpAddr{pooled(i)})
            {
                trouble("the host used " + std::to_string(i + 1) + ". held address as its own");
            }
        }
    };

    auto const began  = FuzzClock::now();
    outcome.addressed = run(
      wire,
      120s,
      pass,
      [&] { return h.hasIp() && h.v6HasGlobal() && h.ownsDhcpV6(h.v6Dhcp); },
      1);
    outcome.addressedAfter = FuzzClock::now() - began;
    if(!outcome.addressed) {
        trouble("the host has no tested DHCPv6 address after " + seconds1(outcome.addressedAfter)
                + " s; it declined " + std::to_string(host->stats().dhcpv6DeclinesSent));
    }
    if(outcome.addressed && !(h.v6Dhcp == pooled(squatted))) {
        trouble("the host's address is not the first one nobody holds");
    }
    if(host->stats().dhcpv6DeclinesSent != squatted) {
        trouble("the host declined " + std::to_string(host->stats().dhcpv6DeclinesSent)
                + " addresses, not " + std::to_string(squatted));
    }
    // What the server holds now: the declined addresses, out of the pool for a while, and the one lease.
    if(servers.leases6(FuzzClock::now()) != squatted + 1) {
        trouble("the server holds " + std::to_string(servers.leases6(FuzzClock::now()))
                + " addresses, not the " + std::to_string(squatted)
                + " declined and the one leased");
    }

    // Everybody is reached at their own: the host at its new address, the holder at each one it held all along.
    if(outcome.good()) {
        visits.add(router->node, IpAddr{h.v6Dhcp}, seed);
        for(std::size_t i = 0; i < squatted; ++i) {
            visits.add(router->node, IpAddr{pooled(i)}, seed + 1 + i);
        }
        if(auto const end = visitTrouble(wire, visits, 30s, pass); !end.what.empty()) {
            trouble(end.what);
        }
        if(host->stats().tcpConnectionsAccepted != 1
           || holder->stats().tcpConnectionsAccepted != squatted)
        {
            trouble("the visits arrived at the wrong station: the host took "
                    + std::to_string(host->stats().tcpConnectionsAccepted) + ", the holder "
                    + std::to_string(holder->stats().tcpConnectionsAccepted));
        }
    }
    visits.letGo();

    std::uint32_t refused = 0;
    auto const    asked   = [&](auto& station, std::string const& name) {
        if(!station.accounted()) { trouble(name + ": a frame without an outcome"); }
        if(auto const& finding = station.wireFinding()) {
            trouble(name + ", WireCheck: " + *finding);
        }
        if(auto const holds = station.held(); !holds.empty()) {
            trouble(name + " holds: " + holds);
        }
        refused += wire.tally(station.port).refused;
    };
    asked(*router, "the router");
    asked(*host, "the host");
    asked(*holder, "the holder");
    if(refused != 0) { trouble(std::to_string(refused) + " frames a station's port did not take"); }
    wire.flush();
    return outcome;
}

// C01: the network changes while transfers run - a DHCP NAK with a new pool, a DHCPv6 server that starts again on a
// new pool, the prefix withdrawn, a five-second outage. One router and one host on a clean wire; the router visits
// each of the host's three addresses with a transfer that lasts two minutes (its reader takes a byte a millisecond),
// and the change comes five seconds in - the renewals that carry the first two come at T1, a minute after the
// lease. Judged by the rules the stack keeps when an address goes (Tcp::followAddress, RFC 1122 section 4.2.3.7 and
// RFC 2131 section 4.4.5, RFC 4862 section 5.5.4):
//   - a connection on an address the host lost ends on the host at once (tcp_address_lost, one), and no segment
//     leaves the host from that address after it lost it - nor from 0.0.0.0 or :: (WireCheck);
//   - the router's visit to it ends honestly - what came back was right - within its user timeout and one timer
//     of the loss (the host sends no reset: no address to send it from);
//   - every other visit is byte-exact, and over the outage its segment size is what it was before;
//   - the host is reached at its new address, byte-exact.
enum class Change : std::uint8_t { dhcpNak, dhcpv6Restart, prefixWithdrawn, outage };

[[nodiscard]] std::string_view changeName(Change change) {
    switch(change) {
    case Change::dhcpNak:         return "a DHCP NAK and a new pool";
    case Change::dhcpv6Restart:   return "the DHCPv6 server started again on a new pool";
    case Change::prefixWithdrawn: return "the prefix withdrawn";
    case Change::outage:          return "five seconds of outage";
    }
    return "?";
}

[[nodiscard]] Outcome changeUnderTransfers(Change        change,
                                           std::uint64_t seed,
                                           char const*   capture = nullptr) {
    FuzzClock::reset();
    FuzzClock::advance(5s);

    Wire<FuzzClock> wire{seed};
    if(capture != nullptr && !wire.capture(capture)) {
        std::printf("  cannot write %s\n", capture);
    }
    using Router      = Station<RouterConfig>;
    using Host        = Station<HostConfig>;
    auto       router = std::make_unique<Router>(wire, seed * 10 + 1);
    auto       host   = std::make_unique<Host>(wire, seed * 10 + 2, hostMac(0));
    auto const spec   = ImpairmentSpec{.byteTime = megabits(100)};
    wire.impair(router->port, spec);
    wire.impair(host->port, spec);
    std::array const stations{RouterConfig::mac, hostMac(0)};
    router->watchNeighbors(stations);
    host->watchNeighbors(stations);

    Outcome    outcome;
    auto const trouble = [&](std::string const& what) {
        if(outcome.trouble.empty()) { outcome.trouble = what; }
    };

    AddressServers servers{router->eth()};
    servers.start();
    Echo         echo{host->node.tcp(echoPort)};
    ServiceGroup hostGroup{host->node, echo};
    auto const&  h = host->eth().host;

    // The outage: every frame either station sends is lost while it lasts (a type nobody speaks, counted as such).
    bool outage = false;
    wire.tamper([&outage](std::size_t, std::span<std::byte> frame) {
        if(!outage) { return; }
        frame[etherType]     = std::byte{0x88};
        frame[etherType + 1] = std::byte{0xb5};
    });
    // What the host sends from an address it no longer holds: TCP from the lost address after the pass that saw
    // it go.
    std::optional<IpAddr>                lost;
    std::optional<FuzzClock::time_point> lostAt;
    std::size_t                          sentFromLost = 0;
    wire.onOffered([&](std::size_t port, std::span<std::byte const> frame, FuzzClock::time_point) {
        if(port != host->port || !lost || outage) { return; }
        bool const fromIt = lost->isV4()
                            ? typeOf(frame) == 0x0800U && octet(frame, ipv4Protocol) == protocolTcp
                                && holdsAt(frame, ipv4Source, lost->v4().octets)
                            : typeOf(frame) == 0x86ddU && octet(frame, ipv6Next) == protocolTcp
                                && holdsAt(frame, ipv6Source, lost->v6().bytes);
        if(fromIt) { ++sentFromLost; }
    });

    // The three visits, then the one to the new address (fixed places: the pass holds them); the pass serves the
    // places from `serving` on.
    std::array<std::unique_ptr<Transfer<typename Router::Node>>, 4> visits{};
    std::size_t                                                     serving = 0;
    ServiceGroup routerGroup{router->node, servers};
    auto const   pass = [&] {
        auto const tick = routerGroup.poll();
        for(std::size_t i = serving; i < visits.size(); ++i) {
            if(visits[i]) { visits[i]->service(tick); }
        }
        (void)hostGroup.poll();
    };

    auto const began = FuzzClock::now();
    outcome.addressed
      = run(wire, 120s, pass, [&] { return h.hasIp() && h.v6HasGlobal() && h.v6HasDhcp; }, 1);
    outcome.addressedAfter = FuzzClock::now() - began;
    if(!outcome.addressed) {
        trouble("not addressed in " + seconds1(outcome.addressedAfter) + " s");
        return outcome;
    }
    Addresses const  first{.lease = h.ip, .formed = h.v6Global(), .assigned = h.v6Dhcp};
    auto const       addressedAt = FuzzClock::now();
    std::array const targets{IpAddr{first.lease}, IpAddr{first.formed}, IpAddr{first.assigned}};
    // Two minutes each: 128 KiB echoed, read back a byte a millisecond.
    constexpr std::size_t slowBytes = 128 * 1024;
    for(std::size_t i = 0; i < targets.size(); ++i) {
        visits[i]
          = (std::make_unique<Transfer<typename Router::Node>>(router->node,
                                                               targets[i],
                                                               slowBytes,
                                                               1U,
                                                               1U,
                                                               seed + i,
                                                               std::chrono::milliseconds{0}));
    }
    (void)run(wire, 5s, pass, [] { return false; }, 1);
    // The segment size each visit's connection has before the change.
    auto const sizes = [&] {
        std::array<std::uint32_t, 3> mss{};
        for(auto const& c : router->stack().tcp.conns) {
            if(c.state != TcpState::established) { continue; }
            for(std::size_t i = 0; i < targets.size(); ++i) {
                if(c.remoteIp == targets[i]) { mss[i] = c.mss; }
            }
        }
        return mss;
    };
    auto const sizesBefore = sizes();
    for(std::size_t i = 0; i < targets.size(); ++i) {
        if(visits[i]->ended() || sizesBefore[i] == 0) {
            trouble("visit " + std::to_string(i + 1)
                    + " is not under way when the network changes: " + visits[i]->describe());
        }
    }
    auto const lostBefore = host->stats().tcpAddressLost;

    // ---- the change
    std::optional<std::size_t> goes;   // the visit whose address goes
    switch(change) {
    case Change::dhcpNak:
        servers.renumber4();
        goes = 0;
        break;
    case Change::dhcpv6Restart:
        servers.renumber6();
        goes = 2;
        break;
    case Change::prefixWithdrawn: servers.withdrawPrefix(); break;
    case Change::outage:
        outage = true;
        (void)run(wire, 5s, pass, [] { return false; }, 1);
        outage = false;
        // RFC 9293 section 3.7.1: the segment size comes from the peer's MSS and the path, and a silent wire changes
        // neither. Black-hole detection puts it on trial once, at the third timeout in a row (Tcp::suspectBlackHole):
        // half the size until the smaller one got through and a full-size segment is tried - and that one is
        // acknowledged once the wire is back, so an outage halves nothing, however long it lasts. Ten seconds on,
        // each visit sends at its size again.
        (void)run(wire, 10s, pass, [] { return false; }, 1);
        if(auto const sizesAfter = sizes();
           !std::ranges::equal(sizesAfter,
                               sizesBefore,
                               [](auto after, auto before) { return after == before; }))
        {
            trouble("the segment sizes " + std::to_string(sizesBefore[0]) + "/"
                    + std::to_string(sizesBefore[1]) + "/" + std::to_string(sizesBefore[2])
                    + " before the outage are " + std::to_string(sizesAfter[0]) + "/"
                    + std::to_string(sizesAfter[1]) + "/" + std::to_string(sizesAfter[2])
                    + " after it");
        }
        break;
    }
    // Until the address went (at the renewal, a minute after the lease), then until the visits ended: the one to
    // the lost address by its user timeout and one timer at most, the others with their bytes.
    auto const watch = [&] {
        pass();
        if(goes && !lost) {
            bool const gone
              = *goes == 0 ? !(h.hasIp() && h.ip == first.lease) : !h.ownsDhcpV6(first.assigned);
            if(gone) {
                lost   = targets[*goes];
                lostAt = FuzzClock::now();
                // Nothing leaves from it any more: what the host owed its visit's sender goes with it (FlowCheck).
                host->forgetFlowsOf(*lost);
            }
        }
    };
    using Traits     = RouterConfig::Traits;
    auto const limit = 150s + Traits::tcpUserTimeout + Traits::tcpRtoMax;
    (void)run(
      wire,
      limit,
      watch,
      [&] {
          return std::ranges::all_of(visits,
                                     [](auto const& visit) { return !visit || visit->ended(); });
      },
      1);

    if(goes && !lost) { trouble("the host still holds the address the change took away"); }
    // Taken away by the answer to its renewal at T1 (a DHCPNAK, RFC 2131 section 4.4.5; over DHCPv6 a Reply with an
    // address of the new pool), not later at the rebinding (T2) or when the lease ran out: by T1 (half the lease,
    // RFC 2131 section 4.4.5, RFC 8415 section 21.4) and a round trip on this clean wire, counted from the moment
    // the host held all three addresses - later than each lease began.
    if(goes && lostAt && *lostAt - addressedAt > leaseTime / 2 + 1s) {
        trouble(
          "the address went "
          + seconds1(std::chrono::duration_cast<std::chrono::milliseconds>(*lostAt - addressedAt))
          + " s after the host had it: later than the answer to its renewal at T1");
    }
    for(std::size_t i = 0; i < targets.size(); ++i) {
        auto const& visit = *visits[i];
        auto const  name  = "visit " + std::to_string(i + 1);
        if(goes && i == *goes) {
            if(!visit.failedHonestly()) {
                trouble(name + ", to the lost address: " + visit.describe());
            }
            auto const failedAt = visit.failedAt();
            if(lostAt && failedAt
               && *failedAt - *lostAt > Traits::tcpUserTimeout + Traits::tcpRtoMax)
            {
                trouble(name + " ended " + seconds1(*failedAt - *lostAt)
                        + " s after the address went");
            }
            continue;
        }
        if(!visit.exact()) { trouble(name + ": " + visit.describe()); }
    }
    auto const lostCount = host->stats().tcpAddressLost - lostBefore;
    if(lostCount != (goes ? 1U : 0U)) {
        trouble("the host ended " + std::to_string(lostCount)
                + " connections for a lost address, not " + (goes ? "one" : "none"));
    }
    if(sentFromLost != 0) {
        trouble("the host sent " + std::to_string(sentFromLost)
                + " segments from the address it had lost");
    }
    if(change == Change::prefixWithdrawn && !h.ownsV6(first.formed)) {
        trouble(
          "the withdrawn prefix took the formed address at once (RFC 4862 5.5.3 (e) leaves two "
          "hours)");
    }

    // ---- the host at its new address
    if(goes && lost && outcome.trouble.empty()) {
        auto const now   = *goes == 0 ? IpAddr{h.ip} : IpAddr{h.v6Dhcp};
        bool const fresh = *goes == 0 ? h.hasIp() && !(h.ip == first.lease)
                                      : h.v6HasDhcp && !(h.v6Dhcp == first.assigned);
        if(!fresh) { trouble("the host has no new address after the change"); }
        for(std::size_t i = 0; i < targets.size(); ++i) { visits[i]->letGo(); }
        serving = targets.size();
        visits[3]
          = (std::make_unique<Transfer<typename Router::Node>>(router->node,
                                                               now,
                                                               2000U,
                                                               0U,
                                                               1U,
                                                               seed + 7,
                                                               std::chrono::milliseconds{0}));
        (void)run(wire, 60s, pass, [&] { return visits[3]->ended(); }, 1);
        if(!visits[3]->exact()) {
            trouble("the visit to the new address: " + visits[3]->describe());
        }
    }
    for(auto& visit : visits) {
        if(visit) { visit->letGo(); }
    }

    auto const asked = [&](auto& station, std::string const& name) {
        if(!station.accounted()) { trouble(name + ": a frame without an outcome"); }
        if(auto const& finding = station.wireFinding()) {
            trouble(name + ", WireCheck: " + *finding);
        }
    };
    asked(*router, "the router");
    asked(*host, "the host");
    wire.flush();
    return outcome;
}

void changeCell(std::uint64_t first,
                std::uint64_t count) {
    for(Change const change :
        {Change::dhcpNak, Change::dhcpv6Restart, Change::prefixWithdrawn, Change::outage})
    {
        // The NAK's line is taken below: one said unexpectedly before it would be taken with it.
        if(change == Change::dhcpNak) {
            check(UcLogShim::unexpected() == 0,
                  "before the NAK, no warning or error line no test expected");
        }
        std::string fails;
        for(std::uint64_t seed = first; seed < first + count; ++seed) {
            auto const outcome = changeUnderTransfers(change, seed);
            if(!outcome.good()) {
                fails += "      seed " + std::to_string(seed) + ": " + outcome.trouble + "\n";
            }
        }
        // The client says the NAK it was sent (Dhcp.hpp), expected of this change only: in any other the log gate
        // fails the program (shims/uc_log/uc_log.hpp).
        if(change == Change::dhcpNak) { (void)UcLogShim::taken("dhcp: NAK"); }
        check(fails.empty(),
              "while transfers run, " + std::string{changeName(change)} + ": "
                + std::to_string(count) + " seeds");
        std::printf("%s", fails.c_str());
    }
}

// What the squatter's runs say on purpose (RFC 8415 section 18.2.10.1), and only they (the log gate,
// shims/uc_log/uc_log.hpp): each address it holds is found taken (Slaac.hpp) and declined, and the server poisons it
// (Dhcpv6Server.hpp) - three of each a run. Nothing may have been said before them: it would be taken with them.
void nothingSaidBeforeTheSquatter() {
    check(UcLogShim::unexpected() == 0,
          "before the squatter, no warning or error line no test expected");
}

void theSquatterSaid(std::uint64_t runs) {
    auto const conflicts = UcLogShim::taken("dhcpv6: DAD conflict on {}");
    auto const declined  = UcLogShim::taken("dhcpd6: {} declined by its client");
    check(conflicts == 3 * runs && declined == 3 * runs,
          "squatter: each held address said found taken and declined, once: "
            + std::to_string(conflicts) + " and " + std::to_string(declined) + " in "
            + std::to_string(runs) + " runs");
}

void squatterCell(std::uint64_t first,
                  std::uint64_t count) {
    nothingSaidBeforeTheSquatter();
    std::vector<std::chrono::milliseconds> times;
    std::string                            fails;
    std::string                            again;
    for(std::uint64_t seed = first; seed < first + count; ++seed) {
        auto const outcome = squatter(seed);
        if(!outcome.good()) {
            fails += "      seed " + std::to_string(seed) + ": " + outcome.trouble + "\n";
            if(again.empty()) {
                again = "      again: test_sim_addresses --profile squatter --seed "
                      + std::to_string(seed) + " --pcap sim.pcap\n";
            }
        }
        times.push_back(outcome.addressedAfter);
    }
    std::ranges::sort(times);
    check(fails.empty(),
          "squatter: " + std::to_string(count)
            + " seeds, three held addresses declined and the fourth ours after "
            + seconds1(times.front()) + " / " + seconds1(times[times.size() / 2]) + " / "
            + seconds1(times.back()) + " s");
    std::printf("%s%s", fails.c_str(), again.c_str());
    theSquatterSaid(count);
}

void cell(Profile const& profile,
          std::uint64_t  first,
          std::uint64_t  count) {
    std::vector<std::chrono::milliseconds> times;
    // Every failing seed, not the first alone: the times count them all, and the most of a cell was another seed's
    // than the one named - a run that never got its lease said 600 s under a line about a connection's close.
    std::string fails;
    std::string again;
    for(std::uint64_t seed = first; seed < first + count; ++seed) {
        auto const outcome = addresses(profile, seed);
        if(!outcome.good()) {
            fails += "      seed " + std::to_string(seed) + ": " + outcome.trouble + "\n";
            if(again.empty()) {
                again = "      again: test_sim_addresses --profile '" + std::string{profile.name}
                      + "' --seed " + std::to_string(seed) + " --pcap sim.pcap\n";
            }
        }
        times.push_back(outcome.addressedAfter);
    }
    std::ranges::sort(times);
    check(fails.empty(),
          std::string{profile.name} + ": " + std::to_string(count)
            + " seeds, all three addressed after " + seconds1(times.front()) + " / "
            + seconds1(times[times.size() / 2]) + " / " + seconds1(times.back()) + " s");
    std::printf("%s%s", fails.c_str(), again.c_str());
}

// How much later host `i` reached milestone `m` in the run that lost a frame than in the clean one; nothing when
// either did not reach it.
[[nodiscard]] std::optional<std::chrono::milliseconds> lateBy(Losing const& clean,
                                                              Losing const& lost,
                                                              std::size_t   i,
                                                              std::size_t   m) {
    auto const& was = clean.reached[i][m];
    auto const& is  = lost.reached[i][m];
    if(!was.has_value() || !is.has_value()) { return std::nullopt; }
    return std::chrono::duration_cast<std::chrono::milliseconds>(*is - *was);
}

// How much later the run that lost a frame reached the milestones than the clean one. Each host's addresses against
// its own: one host's DHCP exchange is its own, and a host early in the lost run says something was slow in the
// clean one. The names by rank - the first host named against the first, and so on: the three hosts all want
// "sim-host" and race for it, and a lost probe may only change which of them ends up with which name.
[[nodiscard]] std::chrono::milliseconds lateness(Losing const& clean,
                                                 Losing const& lost) {
    std::chrono::milliseconds                        most{0};
    std::array<std::chrono::milliseconds, hostCount> before{};
    std::array<std::chrono::milliseconds, hostCount> after{};
    for(std::size_t i = 0; i < hostCount; ++i) {
        for(std::size_t m = 0; m < milestones; ++m) {
            auto const late = lateBy(clean, lost, i, m);
            if(!late.has_value()) { return std::chrono::milliseconds::max(); }
            if(m + 1 < milestones) { most = std::max(most, std::chrono::abs(*late)); }
        }
        auto const& was = clean.reached[i][milestones - 1];
        auto const& is  = lost.reached[i][milestones - 1];
        before[i]       = std::chrono::duration_cast<std::chrono::milliseconds>(
          was.value_or(FuzzClock::time_point{}).time_since_epoch());
        after[i] = std::chrono::duration_cast<std::chrono::milliseconds>(
          is.value_or(FuzzClock::time_point{}).time_since_epoch());
    }
    std::ranges::sort(before);
    std::ranges::sort(after);
    for(std::size_t i = 0; i < hostCount; ++i) { most = std::max(most, after[i] - before[i]); }
    return most;
}

// Each frame the stations send until all three hosts are addressed and named, lost once in turn, on a clean wire:
// all three still addressed and named, and no host reaches any milestone later than the lost frame's bound (kindOf)
// after it did without the loss.
void dropEach(std::uint64_t seed,
              std::size_t   only,
              char const*   capture) {
    auto const clean = std::ranges::find(profiles, std::string_view{"clean"}, &Profile::name);
    Losing     counted;
    auto const base = addresses(*clean, seed, nullptr, &counted);
    check(base.good(),
          "drop each: the clean run, seed " + std::to_string(seed) + ", addressed after "
            + seconds1(base.addressedAfter) + " s in " + std::to_string(counted.kinds.size())
            + " frames");
    if(!base.good()) { return; }
    // On a clean wire a server with room offers each client an address it then ACKs: a NAK there is an OFFER it took
    // back, a DISCOVER round lost (RFC 2131 section 3.1, step 2; DhcpServer::offerHold).
    check(std::ranges::none_of(counted.kinds,
                               [](FrameKind const& kind) { return kind.name == "DHCPNAK"; }),
          "drop each: the clean run has no DHCPNAK");
    // One frame lost, by itself: what was late, and the capture of that run.
    if(only != 0) {
        Losing     losing{.lose = only};
        auto const outcome = addresses(*clean, seed, capture, &losing);
        std::printf("  frame %zu, %s, lost: %s\n",
                    only,
                    only <= counted.kinds.size() ? std::string{counted.kinds[only - 1].name}.c_str()
                                                 : "none",
                    outcome.good() ? "nothing wrong" : outcome.trouble.c_str());
        constexpr std::array<char const*, milestones> what{"lease",
                                                           "formed",
                                                           "assigned",
                                                           "resolved",
                                                           "time",
                                                           "name"};
        for(std::size_t i = 0; i < hostCount; ++i) {
            for(std::size_t m = 0; m < milestones; ++m) {
                auto const late = lateBy(counted, losing, i, m);
                if(late.has_value() && late->count() != 0) {
                    std::printf("    host %zu, %s: %s s late\n",
                                i + 1,
                                what[m],
                                seconds1(*late).c_str());
                }
            }
        }
        return;
    }

    struct Seen {
        std::string_view          name;
        std::chrono::milliseconds bound;
        std::size_t               lost{0};
        std::chrono::milliseconds most{0};
        std::string               wrong{};
    };

    std::vector<Seen> seen;
    for(std::size_t k = 1; k <= counted.kinds.size(); ++k) {
        auto const kind = counted.kinds[k - 1];
        auto       at   = std::ranges::find(seen, kind.name, &Seen::name);
        if(at == seen.end()) {
            at = seen.insert(seen.end(), Seen{.name = kind.name, .bound = kind.bound});
        }
        Losing     losing{.lose = k};
        auto const outcome = addresses(*clean, seed, nullptr, &losing);
        auto const extra   = lateness(counted, losing);
        ++at->lost;
        at->most = std::max(at->most, extra);
        if(!at->wrong.empty()) { continue; }
        if(losing.kinds.size() < k || losing.kinds[k - 1].name != kind.name) {
            at->wrong = "frame " + std::to_string(k) + " was not the clean run's";
        } else if(!outcome.good()) {
            at->wrong = "frame " + std::to_string(k) + " lost: " + outcome.trouble;
        } else if(extra > kind.bound + passSlack) {
            at->wrong = "frame " + std::to_string(k) + " lost cost " + seconds1(extra)
                      + " s (again: test_sim_addresses --drop-each --seed " + std::to_string(seed)
                      + " --lose " + std::to_string(k) + " --pcap sim.pcap)";
        }
    }
    for(auto const& kind : seen) {
        check(kind.wrong.empty(),
              "drop each: " + std::string{kind.name} + ", " + std::to_string(kind.lost)
                + " lost one at a time: at most " + seconds1(kind.most) + " s later, bound "
                + seconds1(kind.bound) + " s" + (kind.wrong.empty() ? "" : " - " + kind.wrong));
    }
}

// Seeds a wider run once found failing, run again on every run of everything: the default run's two seeds a profile
// need not reach them. The wire, the seed - and what it found, for the line it prints.
struct OnceFailed {
    std::string_view profile;
    std::uint64_t    seed;
    std::string_view found;
};

// What they found. Each seed is one that fails on the current draws with its fix switched off, and with the finding
// the class first showed (test/net/mutants/test_sim_addresses.py has the mutant pointed at it): a change before the
// visits moves every later draw, and a seed that once failed may pass without its fix since.
constexpr std::string_view noLease
  = "a host without a lease after 600 s: every lost REQUEST or ACK sent its client back to "
    "DISCOVER, on a doubled interval (DhcpClient::requestRetransmissions)";
constexpr std::string_view synsLost
  = "the wire lost six SYNs of a visit: its handshake took 64 s, past the minute to connect it "
    "once had (at 20 % loss one connect in 7 800); the visits have the stack's SYN budget now "
    "(Visits)";

constexpr std::string_view finsLost
  = "every FIN of a visited host lost for the minute of FIN-WAIT-2, all bytes back: the visit was "
    "held to a close in order (explained)";
constexpr std::string_view acksLost
  = "a host that heard no acknowledgement for its user timeout, its timer at 27 s behind a "
    "handshake of 9 s: the visit was held to all its bytes (explained)";
constexpr std::string_view silence
  = "a link on which the wire took every frame for half a minute, and the three probes: its "
    "restart was a warning no test expected (Verdicts)";
constexpr std::string_view leaseLost
  = "every renewal of a lease lost: its end was a line in the log no test expected (Verdicts)";

constexpr std::array onceFailed{
  OnceFailed{.profile = "loss 20 %",  .seed = 580,   .found = noLease},
  OnceFailed{.profile = "loss 20 %",    .seed = 2,  .found = synsLost},
  OnceFailed{.profile = "loss 20 %",  .seed = 439,  .found = finsLost},
  OnceFailed{.profile = "loss 20 %",  .seed = 294,  .found = acksLost},
  OnceFailed{.profile = "loss 20 %",  .seed = 399,   .found = silence},
  OnceFailed{.profile = "loss 20 %",  .seed = 757, .found = leaseLost},
  OnceFailed{.profile = "loss 20 %", .seed = 2633, .found = leaseLost},
};

void seedsThatOnceFailed() {
    for(auto const& known : onceFailed) {
        auto const profile = std::ranges::find(profiles, known.profile, &Profile::name);
        if(profile == std::ranges::end(profiles)) {
            check(false,
                  "a seed that once failed names a wire there is: " + std::string{known.profile});
            continue;
        }
        auto const outcome = addresses(*profile, known.seed);
        check(outcome.good(),
              "seed " + std::to_string(known.seed) + " of '" + std::string{known.profile}
                + "' again: " + (outcome.good() ? std::string{"nothing wrong"} : outcome.trouble));
        std::printf("      it once found: %s\n", std::string{known.found}.c_str());
    }
}

// The pieces of Visits::unexplainedHandshake on their own, on every run: a sweep meets a handshake over a minute
// once in some thousand visits, and none that an exemption has to explain.
[[nodiscard]] std::vector<std::byte> frameOf(std::size_t   size,
                                             std::uint16_t type) {
    std::vector<std::byte> frame(size);
    frame[etherType]     = std::byte{static_cast<std::uint8_t>(type >> 8U)};
    frame[etherType + 1] = std::byte{static_cast<std::uint8_t>(type)};
    return frame;
}

void put(std::vector<std::byte>&    frame,
         std::size_t                at,
         std::span<std::byte const> bytes) {
    std::ranges::copy(bytes, frame.begin() + static_cast<std::ptrdiff_t>(at));
}

void theWireExplainsASlowHandshake() {
    std::printf("what explains a slow handshake (Visits)\n");
    IpAddr const      v4{Ipv4Address{"192.0.2.102"}};
    IpAddr const      other4{Ipv4Address{"192.0.2.103"}};
    Ipv6Address const v6{"2001:db8::102"};
    IpAddr const      target6{v6};
    auto const        octets4 = v4.v4().octets;

    auto arp = frameOf(42, 0x0806U);
    put(arp, arpTargetIp, octets4);
    auto arpFrom = frameOf(42, 0x0806U);
    put(arpFrom, arpSenderIp, octets4);
    check(isArp(arp) && isAbout(arp, v4) && isAbout(arpFrom, v4) && !isAbout(arp, other4),
          "ARP that names the address as its target or its sender is about it; about no other");
    auto tcp4          = frameOf(54, 0x0800U);
    tcp4[ipv4Protocol] = std::byte{protocolTcp};
    put(tcp4, ipv4Dest, octets4);
    auto tcp4From = tcp4;
    std::ranges::fill(std::span{tcp4From}.subspan(ipv4Dest, 4), std::byte{0});
    put(tcp4From, ipv4Source, octets4);
    auto udp4          = tcp4;
    udp4[ipv4Protocol] = std::byte{17};
    check(isAbout(tcp4, v4) && isAbout(tcp4From, v4) && !isAbout(udp4, v4) && !isArp(tcp4),
          "TCP to or from the address is about it, UDP is not");
    auto ns        = frameOf(86, 0x86ddU);
    ns[ipv6Next]   = std::byte{icmpv6Next};
    ns[icmpv6Type] = std::byte{135};
    put(ns, ndTarget, v6.bytes);
    auto na        = ns;
    na[icmpv6Type] = std::byte{136};
    auto tcp6      = frameOf(74, 0x86ddU);
    tcp6[ipv6Next] = std::byte{protocolTcp};
    put(tcp6, ipv6Source, v6.bytes);
    auto tcp6To      = frameOf(74, 0x86ddU);
    tcp6To[ipv6Next] = std::byte{protocolTcp};
    put(tcp6To, ipv6Dest, v6.bytes);
    check(isAbout(ns, target6) && isAbout(na, target6) && isAbout(tcp6, target6)
            && isAbout(tcp6To, target6) && !isArp(ns) && !isAbout(ns, v4),
          "Neighbor Discovery for the address and TCP from or to it are about it, and no ARP");

    using std::chrono::milliseconds;
    HandshakeWatch const quiet{.target = v4};
    HandshakeWatch       three{.target = v4};
    three.spoiled = explainingFrames - 1;
    HandshakeWatch four{.target = v4};
    four.spoiled = explainingFrames;
    HandshakeWatch misled{.target = v4};
    misled.misled = true;
    HandshakeWatch letGo{.target = v4};
    letGo.heldAllAlong = false;
    check(explained(slowHandshake, quiet) && !explained(slowHandshake + milliseconds{1}, quiet),
          "a handshake of a minute needs nothing explained, one a millisecond longer does");
    check(!explained(slowHandshake + milliseconds{1}, three)
            && explained(slowHandshake + milliseconds{1}, four),
          "explained by " + std::to_string(explainingFrames)
            + " frames about it spoiled, not by one fewer");
    check(explained(slowHandshake + milliseconds{1}, misled)
            && explained(slowHandshake + milliseconds{1}, letGo),
          "and by a damaged ARP message, or an address the host let go of for a while");
}

// What explains a connection that ended early (explained(TcpCloseReason, ...)), at its edges.
void theWireExplainsAnEarlyEnd() {
    auto const     start     = FuzzClock::time_point{} + 100s;
    constexpr bool ofTheHost = true;
    constexpr bool arrived   = true;
    constexpr auto fin       = Segment{.sequence = 500, .fin = true};
    constexpr auto reset     = Segment{.sequence = 501, .rst = true};

    // FINs at 0, 20 and - the last wait at most twice that - the end at 60 s.
    auto const finWait2 = [&](std::initializer_list<std::chrono::seconds> lostAt,
                              std::chrono::milliseconds                   endAt,
                              bool                                        allBack,
                              bool                                        oneCame) {
        EndWatch seen;
        for(auto const at : lostAt) { seen.segment(fin, ofTheHost, !arrived, start + at); }
        if(oneCame) { seen.segment(fin, ofTheHost, arrived, start + 50s); }
        return explained(TcpCloseReason::finWait2, start + endAt, allBack, seen);
    };
    check(finWait2({0s, 20s}, 60s, true, false) && !finWait2({0s}, 60s, true, false)
            && !finWait2({0s, 20s}, 60s, false, false),
          "FIN-WAIT-2 is explained by the host's FINs lost, not by one, nor with bytes missing");
    check(!finWait2({0s, 20s}, 60s + 1ms, true, false),
          "nor when the host sent none for longer than its timer can have waited");
    check(!finWait2({0s, 20s}, 60s, true, true), "nor when one of them arrived");

    // The user timeout of either side: its data at 5, 35 and 95 s, the end a user timeout after what it heard at 1 s -
    // the host's told by its reset, the router's own learned with it.
    constexpr auto limit = HostConfig::Traits::tcpUserTimeout;
    for(bool const hostDeaf : {false, true}) {
        auto const        reason = hostDeaf ? TcpCloseReason::peerRst : TcpCloseReason::userTimeout;
        std::string const who{hostDeaf ? "the host's" : "the router's"};
        // What answers its data: nothing where it was lost, else an acknowledgement so long after it.
        auto const deafFor = [&](std::optional<std::chrono::milliseconds> answeredAfter,
                                 std::chrono::milliseconds                gaveUpAfter,
                                 bool                                     oneCame = false,
                                 std::optional<TcpCloseReason>            other   = {}) {
            EndWatch   seen;
            auto const sent = [&](Segment const& segment, bool byDeaf, bool came, auto after) {
                seen.segment(segment, byDeaf == hostDeaf, came, start + after);
            };
            sent({.sequence = 99, .syn = true}, false, arrived, 0s);
            sent({.sequence = 100, .length = 10}, false, arrived, 1s);
            sent({.sequence = 499, .syn = true}, true, arrived, 1s);
            sent({.sequence = 110}, false, arrived, 1s);
            for(auto const at : {5s, 35s, 95s}) {
                sent({.sequence = 500, .length = 10}, true, at != 35s, at);
                if(at != 35s && answeredAfter) {
                    sent({.sequence = 110}, false, !arrived, at + *answeredAfter);
                }
                sent({.sequence = 109}, false, arrived, at + 10s);
            }
            if(oneCame) { sent({.sequence = 110}, false, arrived, 110s); }
            auto const end = 1s + gaveUpAfter;
            if(hostDeaf) {
                sent(reset, true, arrived, end);
                // A challenge to the reset, and what comes of it.
                sent({.sequence = 110}, false, arrived, end);
            }
            return explained(other.value_or(reason),
                             start + end + (hostDeaf ? 1s : 0s),
                             false,
                             seen);
        };
        check(deafFor(500ms, limit) && !deafFor(500ms, limit - 1ms),
              who + " user timeout is explained by its data or their acknowledgements lost, a "
                    "keep-alive probe that came is no word; a millisecond early it is not");
        check(!deafFor(std::nullopt, limit) && !deafFor(501ms, limit),
              "nor when what arrived was not answered, or late");
        check(!deafFor(500ms, limit, false, TcpCloseReason::keepalive),
              "and it explains no other end");
        check(!deafFor(500ms, limit, true), "nor " + who + " with an acknowledgement that came");
    }

    // As the stations write them.
    auto v4                = frameOf(60, 0x0800U);
    v4[ipv4Length + 1]     = std::byte{20 + 32 + 7};
    v4[tcpBehindIpv4 + 4]  = std::byte{1};
    v4[tcpBehindIpv4 + 7]  = std::byte{2};
    v4[tcpBehindIpv4 + 12] = std::byte{0x80};
    v4[tcpBehindIpv4 + 13] = std::byte{0x11};
    auto v6                = frameOf(90, 0x86ddU);
    v6[ipv6Length + 1]     = std::byte{20 + 9};
    v6[tcpBehindIpv6 + 7]  = std::byte{3};
    v6[tcpBehindIpv6 + 12] = std::byte{0x50};
    v6[tcpBehindIpv6 + 13] = std::byte{0x06};
    auto const four        = segmentOf(v4);
    auto const six         = segmentOf(v6);
    check(four.sequence == 0x0100'0002U && four.length == 7 && four.fin && !four.syn && !four.rst
            && six.sequence == 3 && six.length == 9 && six.syn && six.rst && !six.fin,
          "a segment's sequence number, length and flags are read behind either IP header");
}

// The two halves of "every visit ended, or closeLimit passed", and the bytes' own limit, each on its own: one visit
// from the router to a peer with an address of its own, on a clean wire that loses every frame the router sends
// for a while.

// A peer that echoes and keeps its half of the connection open once the router has closed its own: a byte every
// 30 s, each of which starts the router's FIN-WAIT-2 deadline again (Traits::tcpFinWait2) - the connection never
// ends by itself.
template<typename Port>
class EchoKeepingOpen {
public:
    explicit EchoKeepingOpen(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& tick) {
        port_.service(
          [&](auto& connection) {
              (void)pipe(connection, connection);
              if(connection.peerClosed() && (!lastWrite_ || tick.now - *lastWrite_ >= 30s)) {
                  lastWrite_ = tick.now;
                  std::array const octet{std::byte{0x55}};
                  (void)connection.send(std::span<std::byte const>{octet});
              }
          },
          PeerClose::leaveToService);
    }

private:
    Port                                 port_;
    std::optional<FuzzClock::time_point> lastWrite_{};
};

// When every frame the router sends is lost, for `darkFor`.
enum class Dark : std::uint8_t { never, fromTheStart, onceTheBytesAreBack };

template<template<typename> typename Server>
[[nodiscard]] VisitEnd visitedOnce(Dark                      dark,
                                   std::chrono::milliseconds darkFor,
                                   std::chrono::milliseconds limit) {
    FuzzClock::reset();
    FuzzClock::advance(5s);
    Wire<FuzzClock> wire{1};
    using Router     = Station<RouterConfig>;
    using Peer       = Station<PeerConfig>;
    auto const route = std::make_unique<Router>(wire, 11);
    auto const peer  = std::make_unique<Peer>(wire, 12, PeerConfig::mac);
    auto const clean = ImpairmentSpec{.byteTime = megabits(100)};
    auto const lost  = ImpairmentSpec{.loss = Chance::always(), .byteTime = megabits(100)};
    wire.impair(route->port, clean);
    wire.impair(peer->port, clean);

    Visits<typename Router::Node> visits;
    ServiceGroup                  routerGroup{route->node, visits};
    using Port = decltype(peer->node.tcp(echoPort));
    Server<Port>                         server{peer->node.tcp(echoPort)};
    ServiceGroup                         peerGroup{peer->node, server};
    std::optional<FuzzClock::time_point> darkSince;
    bool                                 lit  = false;
    auto const                           pass = [&] {
        auto const now = FuzzClock::now();
        if(!darkSince && dark == Dark::onceTheBytesAreBack && visits.allBackAt()) {
            darkSince = now;
            wire.impair(route->port, lost);
        }
        if(darkSince && !lit && now - *darkSince >= darkFor) {
            lit = true;
            wire.impair(route->port, clean);
        }
        (void)routerGroup.poll();
        (void)peerGroup.poll();
    };
    (void)run(wire, 5s, pass, [&] { return route->node.ready() && peer->node.ready(); });
    if(dark == Dark::fromTheStart) {
        darkSince = FuzzClock::now();
        wire.impair(route->port, lost);
    }
    visits.add(route->node, IpAddr{PeerConfig::ipConfig.ownIp}, 1);
    auto end = visitTrouble(wire, visits, limit, pass);
    visits.letGo();
    return end;
}

// The router's frames lost for 32 s once its bytes are back: its FIN goes out on a timer of 200 ms, doubled with
// every copy, and the copy that arrives leaves 51 s after the first - the close ends a TIME-WAIT later, beyond a
// minute. Waited for, it counts.
void aCloseLongerThanAMinuteIsWaitedFor() {
    auto const end = visitedOnce<Echo>(Dark::onceTheBytesAreBack, 32s, 30s);
    check(end.what.empty() && end.waited > 60s,
          "a close that takes " + seconds1(end.waited)
            + " s (the router's frames lost for 32 s once its bytes are back) is waited for: "
            + (end.what.empty() ? std::string{"the visit counts"} : end.what));
}

// A peer that keeps its half open: the wait ends at closeLimit, and the run says which connection was still open.
void aConnectionKeptOpenEndsTheWaitAtTheLimit() {
    auto const end   = visitedOnce<EchoKeepingOpen>(Dark::never, 0s, 30s);
    bool const named = end.what.contains("STILL OPEN");
    check(end.waited == closeLimit && named,
          "a connection the peer keeps open ends the wait after " + seconds1(end.waited)
            + " s (closeLimit " + seconds1(closeLimit) + " s), "
            + (named ? "named STILL OPEN" : "NOT NAMED: " + end.what));
}

// The router's frames lost for its first 20 s: its SYN goes through only after the clean wire's 30 s. The visit
// closes in order, every byte right - and does not count, its bytes being late.
void bytesAfterTheLimitAreNoVisitBack() {
    auto const end  = visitedOnce<Echo>(Dark::fromTheStart, 20s, 30s);
    bool const late = end.what.contains("not all back within 30.0 s");
    check(end.backAfter > 30s && late,
          "bytes back after " + seconds1(end.backAfter) + " s on a wire with a limit of 30 s: "
            + (late ? std::string{"no visit back"} : "COUNTED: '" + end.what + "'"));
}

// ---- a poisoned ARP reply ----------------------------------------------------------------------------------
//
// What 'everything' seed 209 once met by chance, made on purpose: ARP has no checksum (RFC 826), and an answer to our
// question whose sender hardware address the wire changed is believed - the cache sends to an address nobody holds.
// No host can refuse it; what bounds it is unreachability detection (RFC 4861 section 7.3.3, for ARP RFC 1122
// section 2.3.2.1's unicast poll): the answer makes the entry REACHABLE for ReachableTime, the first frame after that
// arms DELAY_FIRST_PROBE_TIME, then MAX_UNICAST_SOLICIT probes RetransTimer apart go unanswered and the entry is
// deleted - the next frame asks everybody again. Here the wire changes one bit of the sender hardware address of the
// peer's first ARP reply to the router, and nothing else; the router sends the peer a datagram every half second and
// visits it. Asked: that no frame goes to the false address past that bound (NeighborCheck, held to the detection's
// bounds whatever the router's traits say), and that the visit and the datagrams get through all the same. With the
// detection switched off the entry lives arpEntryTtl, and frames go to the false address until then.
//
// The router's silent-link watch is off (linkSilence 0): the peer answers nothing that does not reach it, so after
// linkSilence the watch asks it by broadcast and the answer moves the entry - the repair of a link where nothing
// arrives, which on a link with other traffic does not come (it hid the difference at 39.5 s).

struct PoisonedSizing : Sizing {
    static constexpr std::chrono::milliseconds linkSilence{0};
};

struct NoDetectionSizing : PoisonedSizing {
    static constexpr bool neighborReachability = false;
};

struct RouterWithDetection : RouterConfig {
    using Traits = ResolvedTraits<PoisonedSizing>;
};

struct RouterWithoutDetection : RouterConfig {
    using Traits = ResolvedTraits<NoDetectionSizing>;
};

constexpr std::uint16_t             datagramPort = 9;
constexpr std::chrono::milliseconds datagramEvery{500};

struct PoisonEnd {
    // The reply changed, the false address it named, and the bound from the router's traits.
    std::optional<std::chrono::milliseconds> poisonedAt{};
    std::chrono::milliseconds                bound{};
    // The last frame the router sent to the false address, after the reply.
    std::chrono::milliseconds  lastToFalse{};
    std::optional<std::string> finding{};   // the router's wire finding: NeighborCheck's
    VisitEnd                   visit{};
    // Datagrams the peer took once the bound was over.
    std::uint32_t datagramsAfter{0};
};

template<typename Config>
[[nodiscard]] PoisonEnd poisonedOnce() {
    using Traits = typename Config::Traits;
    FuzzClock::reset();
    FuzzClock::advance(5s);
    Wire<FuzzClock> wire{1};
    using Router     = Station<Config>;
    using Peer       = Station<PeerConfig>;
    auto const route = std::make_unique<Router>(wire, 21);
    auto const peer  = std::make_unique<Peer>(wire, 22, PeerConfig::mac);
    auto const clean = ImpairmentSpec{.byteTime = megabits(100)};
    wire.impair(route->port, clean);
    wire.impair(peer->port, clean);
    std::array const stations{Config::mac, PeerConfig::mac};
    route->watchNeighbors(stations, /*demandDetection=*/true);

    PoisonEnd end;
    // RFC 4861 section 10's names, as the router's traits have them, and NeighborCheck's slack of a second.
    end.bound = Traits::neighborReachableTime + Traits::neighborDelayFirstProbe
              + Traits::arpRequestRetry * Traits::neighborMaxProbes + std::chrono::seconds{1};
    MacAddress falseMac = PeerConfig::mac;
    falseMac.octets[5] ^= std::byte{0x40};
    auto const since = [] { return FuzzClock::now().time_since_epoch(); };
    wire.tamper([&](std::size_t port, std::span<std::byte> frame) {
        std::span<std::byte const> const seen{frame};
        bool const reply = isArp(seen) && octet(seen, arpOperation) == 0U
                        && octet(seen, arpOperation + 1) == 2U
                        && holdsAt(seen, arpTargetIp, Config::ipConfig.ownIp.octets);
        if(port == peer->port && reply && !end.poisonedAt) {
            frame[arpSenderMac + 5] ^= std::byte{0x40};
            end.poisonedAt = since();
        }
        if(port == route->port && end.poisonedAt && holdsAt(seen, 0, falseMac.octets)) {
            end.lastToFalse = since() - *end.poisonedAt;
        }
    });

    Visits<typename Router::Node>        visits;
    ServiceGroup                         routerGroup{route->node, visits};
    Echo                                 echo{peer->node.tcp(echoPort)};
    ServiceGroup                         peerGroup{peer->node, echo};
    auto                                 socket = route->eth().openUdp(5000);
    auto                                 sink   = peer->eth().openUdp(datagramPort);
    std::optional<FuzzClock::time_point> lastDatagram;
    auto const                           pass = [&] {
        (void)routerGroup.poll();
        (void)peerGroup.poll();
        auto const now = FuzzClock::now();
        if(!lastDatagram || now - *lastDatagram >= datagramEvery) {
            lastDatagram = now;
            std::array<std::byte, 8> const datagram{};
            (void)socket.sendTo(UdpEndpoint{IpAddr{PeerConfig::ipConfig.ownIp}, datagramPort},
                                std::span<std::byte const>{datagram});
        }
        while(sink.receive()) {
            if(end.poisonedAt && since() - *end.poisonedAt > end.bound) { ++end.datagramsAfter; }
        }
    };
    (void)run(
      wire,
      5s,
      [&] {
          (void)routerGroup.poll();
          (void)peerGroup.poll();
      },
      [&] { return route->node.ready() && peer->node.ready(); });
    // The first datagram asks for the peer, and its answer is the one changed.
    (void)run(wire, 2s, pass, [] { return false; });
    visits.add(route->node, IpAddr{PeerConfig::ipConfig.ownIp}, 1);
    end.visit = visitTrouble(wire, visits, 120s, pass);
    visits.letGo();
    // Past the entry's lifetime without the detection, whatever the visit took.
    if(end.poisonedAt) {
        auto const until = *end.poisonedAt + Traits::arpEntryTtl + 10s;
        if(since() < until) {
            (void)run(wire,
                      std::chrono::duration_cast<std::chrono::milliseconds>(until - since()),
                      pass,
                      [] { return false; });
        }
    }
    end.finding = route->wireFinding();
    return end;
}

void aPoisonedArpReplyIsLetGo() {
    std::printf(
      "a poisoned ARP reply (the peer's answer to the router, its sender hardware address "
      "changed)\n");
    auto const with = poisonedOnce<RouterWithDetection>();
    check(with.poisonedAt.has_value() && with.lastToFalse > 0ms,
          "precondition: the answer was changed, and the router sent to the address it named");
    check(!with.finding && with.lastToFalse <= with.bound,
          "with unreachability detection: the last frame to the false address "
            + seconds1(with.lastToFalse) + " s after the answer, within the " + seconds1(with.bound)
            + " s of ReachableTime, the first probe's delay and the probes"
            + (with.finding ? "; NeighborCheck: " + *with.finding : std::string{}));
    check(with.visit.what.empty() && with.datagramsAfter > 0,
          "the visit comes back exact, and the datagrams reach the peer again ("
            + std::to_string(with.datagramsAfter) + " after the bound)"
            + (with.visit.what.empty() ? std::string{} : ": " + with.visit.what));
    // The control: the same run, the detection off - the entry lives its lifetime, and NeighborCheck says so.
    auto const without = poisonedOnce<RouterWithoutDetection>();
    check(without.poisonedAt.has_value() && without.finding.has_value()
            && without.lastToFalse > without.bound,
          "without it frames go to the false address " + seconds1(without.lastToFalse)
            + " s after the answer, and NeighborCheck finds it"
            + (without.finding ? ": " + *without.finding : std::string{": NOT FOUND"}));
}

[[nodiscard]] std::uint64_t number(char const* text) {
    std::uint64_t value = 0;
    (void)std::from_chars(text, text + std::strlen(text), value);
    return value;
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    std::uint64_t    first   = 1;
    std::uint64_t    count   = 2;
    std::string_view only    = {};
    char const*      capture = nullptr;
    bool             single  = false;
    bool             lostOne = false;
    std::size_t      lose    = 0;
    for(int i = 1; i < argc; ++i) {
        std::string_view const option = argv[i];
        if(option == "--seeds" && i + 2 < argc) {
            first = number(argv[++i]);
            count = std::max<std::uint64_t>(1, number(argv[++i]));
        } else if(option == "--seed" && i + 1 < argc) {
            first  = number(argv[++i]);
            count  = 1;
            single = true;
        } else if(option == "--profile" && i + 1 < argc) {
            only = argv[++i];
        } else if(option == "--pcap" && i + 1 < argc) {
            capture = argv[++i];
        } else if(option == "--drop-each") {
            lostOne = true;
        } else if(option == "--lose" && i + 1 < argc) {
            lose = number(argv[++i]);
        } else {
            std::printf(
              "usage: test_sim_addresses [--seeds FIRST COUNT] [--profile NAME] [--seed N "
              "[--pcap FILE]] [--drop-each [--seed N] [--lose K [--pcap FILE]]]\n");
            return 2;
        }
    }
    if(lostOne) {
        dropEach(first, lose, capture);
        std::printf("\n%d checks\n", checks);
        if(failures != 0) {
            std::printf("\nFAILED: %d check(s)\n", failures);
            return 1;
        }
        std::printf("\nall checks passed\n");
        return 0;
    }

    theWireExplainsASlowHandshake();
    theWireExplainsAnEarlyEnd();
    std::printf(
      "simulation: a router that hands out addresses and three hosts; simulated seconds until all "
      "have all three (least / median / most)\n");
    bool ran = false;
    for(auto const& profile : profiles) {
        if(!only.empty() && profile.name != only) { continue; }
        ran = true;
        if(!single) {
            cell(profile, first, count);
            continue;
        }
        auto const outcome = addresses(profile, first, capture);
        std::printf("  %s, seed %llu: addressed after %s s; %s\n",
                    std::string{profile.name}.c_str(),
                    static_cast<unsigned long long>(first),
                    seconds1(outcome.addressedAfter).c_str(),
                    outcome.trouble.empty() ? "nothing wrong" : outcome.trouble.c_str());
        check(outcome.good(), "that run");
    }
    // One more, on a clean wire: a station that holds what the server is about to give.
    if(only.empty() || only == "squatter") {
        ran = true;
        if(!single) {
            squatterCell(first, count);
        } else {
            nothingSaidBeforeTheSquatter();
            auto const outcome = squatter(first, capture);
            std::printf("  squatter, seed %llu: the fourth address ours after %s s; %s\n",
                        static_cast<unsigned long long>(first),
                        seconds1(outcome.addressedAfter).c_str(),
                        outcome.trouble.empty() ? "nothing wrong" : outcome.trouble.c_str());
            check(outcome.good(), "that run");
            theSquatterSaid(1);
        }
    }
    // The network changing under transfers (C01).
    if(only.empty() || only == "changes") {
        ran = true;
        changeCell(first, count);
    }
    // On a run of everything: the seeds that once failed, and the wait for the visits on its own.
    if(only.empty() && !single) {
        seedsThatOnceFailed();
        aCloseLongerThanAMinuteIsWaitedFor();
        aConnectionKeptOpenEndsTheWaitAtTheLimit();
        bytesAfterTheLimitAreNoVisitBack();
        aPoisonedArpReplyIsLetGo();
    }
    if(only == "poisoned") {
        ran = true;
        aPoisonedArpReplyIsLetGo();
    }
    if(!ran) {
        std::printf("no profile of that name; there are:");
        for(auto const& profile : profiles) {
            std::printf(" '%s'", std::string{profile.name}.c_str());
        }
        std::printf(" 'squatter' 'poisoned' 'changes'\n");
        return 2;
    }

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

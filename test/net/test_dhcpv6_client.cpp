// The DHCPv6 client, driven by a server that stops answering.
//
// Like its v4 counterpart, the client takes the first REPLY that carries its
// transaction id and installs whatever address it names - so the transaction
// id's unpredictability, the retransmission pacing and what happens when the
// server goes away are the behaviour under test, not the happy path alone.
// These tests build server messages byte by byte, wrap them in real Ethernet +
// IPv6 + UDP frames and put them through the stack's receive path.

#include "HostEnvironment.hpp"
#include "TcpTestHelpers.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <vector>

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-72s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// A stack that actually runs the DHCPv6 client. The v4 side is statically
// addressed so only the v6 client is live.
struct Dhcpv6Config {
    using Traits = FuzzTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "dhcpv6-test";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};

    static constexpr bool enableDhcpv6 = true;
};

using Stack   = NetStack<FuzzClock, Dhcpv6Config>;
using ClientT = Stack::Dhcpv6Client_t;

// The retransmission envelope, pinned at compile time: the floor is RFC 8415
// section 7.6's SOL_TIMEOUT, and the ceiling must never exceed SOL_MAX_RT.
static_assert(ClientT::retryMin >= std::chrono::seconds{1});
static_assert(ClientT::retryMax <= std::chrono::seconds{3600});
static_assert(ClientT::retryMin < ClientT::retryMax);

// Message and option codes, spelled again here on purpose: a test that reads
// its constants out of the code under test cannot disagree with it.
constexpr std::uint8_t solicit   = 1;
constexpr std::uint8_t advertise = 2;
constexpr std::uint8_t request   = 3;
constexpr std::uint8_t confirm   = 4;
constexpr std::uint8_t renew     = 5;
constexpr std::uint8_t release   = 8;
constexpr std::uint8_t decline   = 9;
constexpr std::uint8_t reply     = 7;

constexpr std::uint16_t optServerid = 2;
constexpr std::uint16_t optIaNa     = 3;
constexpr std::uint16_t optIaaddr   = 5;
constexpr std::uint16_t optDns      = 23;
constexpr std::uint16_t optClientid = 1;
constexpr std::uint16_t optElapsed  = 8;
constexpr std::uint16_t optStatus   = 13;

// Status codes (RFC 8415 section 21.13).
constexpr std::uint16_t statusSuccess    = 0;
constexpr std::uint16_t statusUnspecFail = 1;
constexpr std::uint16_t statusNotOnLink  = 4;

MacAddress const  serverMac{"02:00:00:00:00:aa"};
Ipv6Address const serverLl{"fe80::aa"};
Ipv6Address const leased{"2001:db8::42"};

// A DUID-LL, which is what a real server sends.
std::vector<std::byte> serverDuid() {
    std::vector<std::byte> duid(10, std::byte{0});
    storeBigEndian<std::uint16_t>(duid, 0, 3);   // DUID-LL
    storeBigEndian<std::uint16_t>(duid, 2, 1);   // Ethernet
    for(std::size_t i = 0; i < 6; ++i) { duid[4 + i] = std::byte{0xaa}; }
    return duid;
}

void putOption(std::vector<std::byte>&    into,
               std::uint16_t              code,
               std::span<std::byte const> value) {
    std::vector<std::byte> option(4 + value.size());
    storeBigEndian<std::uint16_t>(option, 0, code);
    storeBigEndian<std::uint16_t>(option, 2, static_cast<std::uint16_t>(value.size()));
    std::ranges::copy(value, option.begin() + 4);
    into.insert(into.end(), option.begin(), option.end());
}

// One IA Address option (RFC 8415 section 21.6): the address, its preferred and its valid lifetime.
struct IaAddress {
    Ipv6Address   address{};
    std::uint32_t preferred{};
    std::uint32_t valid{};
};

// What the server grants. Every field is a lever a server - or whoever answers
// first on ff02::1:2 - can pull.
struct Lease {
    std::uint32_t t1{60};
    std::uint32_t t2{96};
    std::uint32_t preferred{120};
    std::uint32_t valid{120};
    Ipv6Address   address{leased};
    // What a real server echoes and what this one may lie about. RFC 8415
    // section 16.10: a Reply whose Client Identifier is not ours is discarded.
    bool          echoClientId{true};
    bool          wrongIaid{false};
    std::uint16_t status{0};     // top-level Status Code, 0 = none
    std::uint16_t iaStatus{0};   // Status Code inside the IA_NA
    bool          withAddress{true};
    // Several IA Addresses in one IA, in this order, in place of the one above: what a server sends while it
    // renumbers (RFC 8415 section 18.3.4).
    std::vector<IaAddress> listed{};
    // The DNS Recursive Name Server option (RFC 3646 section 3), one address.
    std::optional<Ipv6Address> dns{};
};

std::vector<std::byte> ourDuid() {
    auto const d = makeDuidLl(Dhcpv6Config::mac);
    return {d.begin(), d.end()};
}

// A DHCPv6 server message: 1-byte type, 3-byte transaction id, then options.
std::vector<std::byte> serverMessage(std::uint8_t  type,
                                     std::uint32_t txid,
                                     Lease const&  lease) {
    std::vector<std::byte> message(4, std::byte{0});
    message[0] = static_cast<std::byte>(type);
    message[1] = static_cast<std::byte>((txid >> 16) & 0xff);
    message[2] = static_cast<std::byte>((txid >> 8) & 0xff);
    message[3] = static_cast<std::byte>(txid & 0xff);

    putOption(message, optServerid, serverDuid());
    if(lease.echoClientId) { putOption(message, 1, ourDuid()); }
    if(lease.status != 0) {
        std::vector<std::byte> sc(2, std::byte{0});
        storeBigEndian<std::uint16_t>(sc, 0, lease.status);
        putOption(message, 13, sc);
    }

    // IA_NA: {iaid, t1, t2}, then a nested IAADDR carrying the address and its
    // preferred and valid lifetimes (RFC 8415 sections 21.4 and 21.6).
    auto const iaaddr = [](IaAddress const& listed) {
        std::vector<std::byte> option(24, std::byte{0});
        std::ranges::copy(listed.address.bytes, option.begin());
        storeBigEndian<std::uint32_t>(option, 16, listed.preferred);
        storeBigEndian<std::uint32_t>(option, 20, listed.valid);
        return option;
    };

    std::vector<std::byte> ia(12, std::byte{0});
    storeBigEndian<std::uint32_t>(ia,
                                  0,
                                  lease.wrongIaid ? 0x12345678U
                                                  : 0x6b766e64U);   // the client's IAID
    storeBigEndian<std::uint32_t>(ia, 4, lease.t1);
    storeBigEndian<std::uint32_t>(ia, 8, lease.t2);
    for(auto const& listed : lease.listed) { putOption(ia, optIaaddr, iaaddr(listed)); }
    if(lease.withAddress && lease.listed.empty()) {
        putOption(ia, optIaaddr, iaaddr({lease.address, lease.preferred, lease.valid}));
    }
    if(lease.iaStatus != 0) {
        std::vector<std::byte> sc(2, std::byte{0});
        storeBigEndian<std::uint16_t>(sc, 0, lease.iaStatus);
        putOption(ia, 13, sc);
    }

    putOption(message, optIaNa, ia);
    if(lease.dns) { putOption(message, optDns, lease.dns->bytes); }
    return message;
}

// Ethernet + IPv6 + UDP 547 -> 546, unicast to the client's link-local - which
// is how a real server answers (the solicit went out multicast, the reply
// comes back to its source).
std::vector<std::byte> toClient(std::vector<std::byte> const& message,
                                Ipv6Address const&            clientLl) {
    std::vector<std::byte> udp(8 + message.size(), std::byte{0});
    storeBigEndian<std::uint16_t>(udp, 0, 547);
    storeBigEndian<std::uint16_t>(udp, 2, 546);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(message, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4ChecksumV6(serverLl, clientLl, 17, udp));

    std::vector<std::byte> frame(14 + 40 + udp.size(), std::byte{0});
    std::ranges::copy(Dhcpv6Config::mac.octets, frame.begin());
    std::ranges::copy(serverMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);

    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(udp.size()));
    frame[14 + 6] = std::byte{17};   // UDP
    frame[14 + 7] = std::byte{64};
    std::ranges::copy(serverLl.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(clientLl.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(udp, frame.begin() + 14 + 40);
    return frame;
}

Ipv6Address const neighbour{"fe80::bb"};
MacAddress const  neighbourMac{"02:00:00:00:00:bb"};

// An ICMPv6 message from another node of the link, with the hop limit 255 that neighbour discovery demands (RFC
// 4861 section 7.1.1) and an echo request does not mind.
std::vector<std::byte> fromNeighbour(Ipv6Address const&     source,
                                     Ipv6Address const&     destination,
                                     MacAddress const&      destinationMac,
                                     std::vector<std::byte> icmp) {
    icmp[2] = std::byte{0};
    icmp[3] = std::byte{0};
    storeBigEndian<std::uint16_t>(icmp, 2, l4ChecksumV6(source, destination, 58, icmp));

    std::vector<std::byte> frame(14 + 40 + icmp.size(), std::byte{0});
    std::ranges::copy(destinationMac.octets, frame.begin());
    std::ranges::copy(neighbourMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};
    frame[14 + 7] = std::byte{255};
    std::ranges::copy(source.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(destination.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    return frame;
}

// A Neighbor Advertisement for `target`, to all nodes: what the node that has an address sends when a duplicate
// address probe asks for it (RFC 4862 section 5.4.4). RFC 4861 section 4.4: type 136, the Override flag, the
// target, its link-layer address as option 2.
std::vector<std::byte> advertisementOf(Ipv6Address const& target) {
    std::vector<std::byte> icmp(24 + 8, std::byte{0});
    icmp[0] = std::byte{136};
    icmp[4] = std::byte{0x20};
    std::ranges::copy(target.bytes, icmp.begin() + 8);
    icmp[24] = std::byte{2};
    icmp[25] = std::byte{1};
    std::ranges::copy(neighbourMac.octets, icmp.begin() + 26);
    return fromNeighbour(neighbour,
                         Ipv6Address{"ff02::1"},
                         MacAddress{"33:33:00:00:00:01"},
                         std::move(icmp));
}

// A Neighbor Solicitation for `target`, to its solicited-node group (RFC 4861 section 4.3: type 135, the target).
// From an address it is somebody resolving the target, with the sender's link-layer address as option 1; from
// the unspecified address it is somebody else's duplicate address probe, and the option "MUST NOT be included
// when the source IP address is the unspecified address".
std::vector<std::byte> solicitationFor(Ipv6Address const& target,
                                       Ipv6Address const& source) {
    bool const             probe = source.isUnspecified();
    std::vector<std::byte> icmp(probe ? 24U : 32U, std::byte{0});
    icmp[0] = std::byte{135};
    std::ranges::copy(target.bytes, icmp.begin() + 8);
    if(!probe) {
        icmp[24] = std::byte{1};
        icmp[25] = std::byte{1};
        std::ranges::copy(neighbourMac.octets, icmp.begin() + 26);
    }
    auto const group = target.solicitedNode();
    return fromNeighbour(source, group, ipv6MulticastMac(group), std::move(icmp));
}

// An echo request to `destination` (RFC 4443 section 4.1: type 128, code 0, an identifier, a sequence number,
// data).
std::vector<std::byte> echoRequestTo(Ipv6Address const& destination) {
    std::vector<std::byte> icmp(8 + 4, std::byte{0x5a});
    icmp[0] = std::byte{128};
    icmp[1] = std::byte{0};
    return fromNeighbour(neighbour, destination, Dhcpv6Config::mac, std::move(icmp));
}

// A host of the link that talks TCP to us from its own global address: 2001:db8::/64 is on-link (a router
// advertisement's L flag; RFC 8415 section 18.2.10.1 has the assigned address itself form no prefix).
Ipv6Address const       tcpPeer{"2001:db8::60"};
MacAddress const        tcpPeerMac{"02:00:00:00:00:60"};
Ipv6Address const       onLinkPrefix{"2001:db8::"};
constexpr std::uint16_t servicePort = 8080;
constexpr std::uint16_t tcpPeerPort = 40000;

// Ethernet + IPv6 + the TCP segment `tcp` (KvasirTcpTest::segment: its checksum is filled in here, RFC 8200
// section 8.1) from the peer to `to`.
std::vector<std::byte> tcpFrame(Ipv6Address const&     to,
                                std::vector<std::byte> tcp) {
    storeBigEndian<std::uint16_t>(tcp, 16, 0);
    storeBigEndian<std::uint16_t>(tcp, 16, l4ChecksumV6(tcpPeer, to, 6, tcp));
    std::vector<std::byte> frame(14 + 40 + tcp.size(), std::byte{0});
    std::ranges::copy(Dhcpv6Config::mac.octets, frame.begin());
    std::ranges::copy(tcpPeerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(tcp.size()));
    frame[14 + 6] = std::byte{6};
    frame[14 + 7] = std::byte{64};
    std::ranges::copy(tcpPeer.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(to.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(tcp, frame.begin() + 14 + 40);
    return frame;
}

// The value of the first option `code` among `options` (RFC 8415 section 21.1: code, length, value), or nothing.
std::optional<std::vector<std::byte>> optionOf(std::span<std::byte const> options,
                                               std::uint16_t              code) {
    for(std::size_t at = 0; at + 4 <= options.size();) {
        auto const length = loadBigEndian<std::uint16_t>(options, at + 2);
        if(at + 4 + length > options.size()) { break; }
        if(loadBigEndian<std::uint16_t>(options, at) == code) {
            return std::vector<std::byte>(options.begin() + static_cast<long>(at + 4),
                                          options.begin() + static_cast<long>(at + 4 + length));
        }
        at += 4U + length;
    }
    return std::nullopt;
}

// The address a client message names: the IA Address option inside its IA_NA - which is the IAID, T1 and T2 (12
// octets) and then options of its own (RFC 8415 sections 21.4 and 21.6).
std::optional<Ipv6Address> addressNamedIn(std::span<std::byte const> message) {
    auto const ia = optionOf(message.subspan(4), optIaNa);
    if(!ia || ia->size() <= 12) { return std::nullopt; }
    auto const named = optionOf(std::span<std::byte const>{*ia}.subspan(12), optIaaddr);
    if(!named || named->size() < 16) { return std::nullopt; }
    Ipv6Address address{};
    std::copy_n(named->begin(), 16, address.bytes.begin());
    return address;
}

// A stack whose client has sent its first SOLICIT and is waiting to be leased.
struct Client {
    Stack stack;
    // Every DHCPv6 message type the client put on the wire, in order - and the messages themselves.
    std::vector<std::uint8_t>           sent;
    std::vector<std::vector<std::byte>> messages;
    // And where each of them went.
    std::vector<Ipv6Address> destinations;
    // The targets of the duplicate address probes it sent: Neighbor Solicitations from the unspecified address
    // (RFC 4862 section 5.4.2).
    std::vector<Ipv6Address> probes;
    // The targets of the Neighbor Advertisements it sent, and how many echo requests it answered.
    std::vector<Ipv6Address> advertised;
    std::size_t              echoReplies{0};

    // The TCP segments it sent, each with the address it left from; and whether the TCP peer is a known
    // neighbour (made so again before every pass, so that no reachability probe stands between a segment and
    // the wire).
    struct TcpSent {
        Ipv6Address                from{};
        KvasirTcpTest::WireSegment segment{};
    };

    std::vector<TcpSent> tcp;
    // The source address of every UDP datagram to the discard port (9) that went out: what the parked-frame tests
    // send.
    std::vector<Ipv6Address> discardFrom;
    // The TCP peer's answers to the stack's Neighbor Solicitations for its address, once it is there (acceptFrom).
    NetFuzz::NeighborResponder neighbors{};
    // Once a connection is up the peer acknowledges whatever reaches it, a keepalive probe too: a connection
    // that stays healthy for as long as its address does.
    bool          tcpPeerAnswers{false};
    std::size_t   tcpAnswered{0};
    std::uint32_t tcpPeerAcks{0};

    explicit Client(std::chrono::milliseconds bootDelay = std::chrono::milliseconds{0},
                    std::uint64_t             secret    = 0x1122'3344'5566'7788ULL)
      : stack{NetFuzz::testKey(secret)} {
        FuzzClock::reset();
        FuzzClock::advance(bootDelay);
        stack.host.packetSink  = PacketSink<FuzzTraits>::template bind<&Client::sink>(*this);
        stack.host.mac         = Dhcpv6Config::mac;
        stack.host.ip          = Dhcpv6Config::ipConfig.ownIp;
        stack.host.gateway     = Dhcpv6Config::ipConfig.gateway;
        stack.host.subnet      = Dhcpv6Config::ipConfig.subnetMask;
        stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);
        // Let the client open its socket and send the first SOLICIT.
        for(int i = 0; i < 40 && count(solicit) == 0; ++i) { tick(std::chrono::milliseconds{50}); }
    }

    Client(Client const&)            = delete;
    Client& operator=(Client const&) = delete;

    bool sink(Packet<FuzzTraits>&& frame) {
        auto const d    = frame.data();
        auto const view = std::span<std::byte const>{d};
        neighbors.look(view);
        if(view.size() >= 14 + 40 + 8 && loadBigEndian<std::uint16_t>(view, 12) == 0x86dd
           && view[14 + 6] == std::byte{58})
        {
            auto const type = std::to_integer<std::uint8_t>(view[14 + 40]);
            if(type == 129) { ++echoReplies; }
            if((type == 135 || type == 136) && view.size() >= 14 + 40 + 24) {
                Ipv6Address target{};
                std::ranges::copy(view.subspan(14 + 40 + 8, 16), target.bytes.begin());
                bool const fromNobody
                  = std::ranges::all_of(view.subspan(14 + 8, 16),
                                        [](std::byte octet) { return octet == std::byte{0}; });
                if(type == 136) { advertised.push_back(target); }
                if(type == 135 && fromNobody) { probes.push_back(target); }
            }
        }
        if(view.size() >= 14 + 40 + 8 && loadBigEndian<std::uint16_t>(view, 12) == 0x86dd
           && view[14 + 6] == std::byte{17} && loadBigEndian<std::uint16_t>(view, 14 + 40 + 2) == 9)
        {
            Ipv6Address from{};
            std::ranges::copy(view.subspan(14 + 8, 16), from.bytes.begin());
            discardFrom.push_back(from);
        }
        if(view.size() >= 14 + 40 + 20 && loadBigEndian<std::uint16_t>(view, 12) == 0x86dd
           && view[14 + 6] == std::byte{6})
        {
            std::vector<std::byte> const copy(view.begin(), view.end());
            if(auto const segment = KvasirTcpTest::lastTcpSegment(copy)) {
                Ipv6Address from{};
                std::ranges::copy(view.subspan(14 + 8, 16), from.bytes.begin());
                tcp.push_back(TcpSent{from, *segment});
            }
        }
        // Only DHCPv6 messages count; the stack also emits Router
        // Solicitations and the like while it runs.
        if(view.size() < 14 + 40 + 8 + 4) { return true; }
        if(loadBigEndian<std::uint16_t>(view, 12) != 0x86dd) { return true; }
        if(view[14 + 6] != std::byte{17}) { return true; }
        if(loadBigEndian<std::uint16_t>(view, 14 + 40 + 2) != 547) { return true; }
        sent.push_back(std::to_integer<std::uint8_t>(view[14 + 40 + 8]));
        messages.emplace_back(view.begin() + 14 + 40 + 8, view.end());
        Ipv6Address to{};
        std::ranges::copy(view.subspan(14 + 24, 16), to.bytes.begin());
        destinations.push_back(to);
        return true;
    }

    [[nodiscard]] std::size_t count(std::uint8_t type) const {
        return static_cast<std::size_t>(std::ranges::count(sent, type));
    }

    void tick(std::chrono::milliseconds by) {
        neighbors.answer(stack);
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
        if(tcpPeerAnswers) { acknowledgeTcp(); }
    }

    // The peer's cumulative acknowledgement of everything we sent since the last one (RFC 9293 section 3.4: a
    // SYN or FIN counts one).
    void acknowledgeTcp() {
        std::optional<Ipv6Address> to;
        for(; tcpAnswered < tcp.size(); ++tcpAnswered) {
            auto const& [from, segment] = tcp[tcpAnswered];
            if((segment.flags & tcp_flag::rst) != 0) { continue; }
            std::uint32_t const end
              = segment.seq + static_cast<std::uint32_t>(segment.payloadSize)
              + ((segment.flags & (tcp_flag::syn | tcp_flag::fin)) != 0 ? 1U : 0U);
            if(static_cast<std::int32_t>(end - tcpPeerAcks) > 0) { tcpPeerAcks = end; }
            to = from;
        }
        if(!to) { return; }
        auto frame = tcpFrame(*to,
                              KvasirTcpTest::segment(tcpPeerPort,
                                                     servicePort,
                                                     1001,
                                                     tcpPeerAcks,
                                                     tcp_flag::ack,
                                                     65535));
        stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    }

    // A connection the TCP peer opens to `local`, port 8080, taken by the application: the handle, empty when
    // the handshake did not complete.
    [[nodiscard]] auto acceptFrom(Ipv6Address const& local) {
        (void)stack.host.addOnlinkPrefix(onLinkPrefix, decltype(stack.host)::infiniteLifetime);
        stack.ndp.insert(tcpPeer, tcpPeerMac, FuzzClock::now());
        neighbors.answerFor(IpAddr{tcpPeer}, tcpPeerMac);
        (void)stack.tcpListen(servicePort);
        take(tcpFrame(
          local,
          KvasirTcpTest::segment(tcpPeerPort, servicePort, 1000, 0, tcp_flag::syn, 65535)));
        if(auto const ack = NetFuzz::halfOpenAck(stack, tcpPeerPort)) {
            tcpPeerAcks    = *ack;
            tcpAnswered    = tcp.size();
            tcpPeerAnswers = true;
            take(tcpFrame(
              local,
              KvasirTcpTest::segment(tcpPeerPort, servicePort, 1001, *ack, tcp_flag::ack, 65535)));
        }
        return stack.accept(servicePort);
    }

    // The TCP segments that left from `address` since the `since`-th.
    [[nodiscard]] std::size_t tcpFrom(Ipv6Address const& address,
                                      std::size_t        since = 0) const {
        return static_cast<std::size_t>(
          std::ranges::count_if(tcp.begin() + static_cast<long>(since),
                                tcp.end(),
                                [&](TcpSent const& segment) { return segment.from == address; }));
    }

    // Run for `time`, answering every DHCPv6 message the client sends with what `answer` makes of its type
    // (an empty message: none), and every duplicate address probe for `squatted` with the advertisement of a
    // node that has it (RFC 4862 section 5.4.4).
    template<typename Answer>
    void converse(std::chrono::milliseconds  time,
                  Answer&&                   answer,
                  std::optional<Ipv6Address> squatted = std::nullopt) {
        auto const until = FuzzClock::now() + time;
        while(FuzzClock::now() < until) {
            tick(10ms);
            while(answered < sent.size() || (squatted && defended < probes.size())) {
                if(squatted && defended < probes.size()) {
                    if(probes[defended++] == *squatted) { take(advertisementOf(*squatted)); }
                    continue;
                }
                auto const answerMessage = answer(sent[answered++]);
                if(!answerMessage.empty()) {
                    take(toClient(answerMessage, stack.host.v6LinkLocal));
                }
            }
        }
    }

    std::size_t answered{0};   // the client's messages converse() has seen
    std::size_t defended{0};   // the probes it has seen

    [[nodiscard]] std::uint32_t txid() const { return stack.dhcpv6.txid; }

    void deliver(std::vector<std::byte> const& message) {
        auto frame = toClient(message, stack.host.v6LinkLocal);
        stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        for(int i = 0; i < 4; ++i) { tick(std::chrono::milliseconds{50}); }
    }

    // A frame from the wire, and one pass of the stack over it.
    void take(std::vector<std::byte> frame) {
        stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        tick(std::chrono::milliseconds{50});
    }

    // The rapid-commit exchange: one REPLY answering the SOLICIT directly.
    void bindWith(Lease const& lease) { deliver(serverMessage(reply, txid(), lease)); }

    [[nodiscard]] bool bound() const { return stack.dhcpv6.ready(); }

    [[nodiscard]] bool hasAddress() const { return stack.host.v6HasDhcp; }
};

// ---------------------------------------------------------------------------

// RFC 8415 section 18.2.1: "The first Solicit message from the client on the interface SHOULD be delayed by a random
// amount of time between 0 and SOL_MAX_DELAY" - here 200 ms to 1 s (LeaseTimers.hpp, firstQuestion), over forty
// clients of different secrets.
void testTheFirstSolicitWaitsARandomTime() {
    auto earliest = std::chrono::milliseconds::max();
    auto latest   = std::chrono::milliseconds{0};
    for(std::uint64_t secret = 1; secret <= 40; ++secret) {
        FuzzClock::reset();
        auto const   start = FuzzClock::now();
        Client const client{std::chrono::milliseconds{0}, secret};
        auto const   waited
          = std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - start);
        check(client.count(solicit) == 1, "one Solicit");
        earliest = std::min(earliest, waited);
        latest   = std::max(latest, waited);
    }
    check(earliest >= std::chrono::milliseconds{200} && earliest <= std::chrono::milliseconds{350},
          "the first of forty clients solicits after 200 ms or more ("
            + std::to_string(earliest.count()) + ")");
    check(latest >= std::chrono::milliseconds{850} && latest <= std::chrono::milliseconds{1100},
          "the last within a second (" + std::to_string(latest.count()) + ")");
}

void testARapidCommitReplyBinds() {
    // Positive control: without it, every "released" and "fell back" below
    // could be a harness that never delivered anything.
    Client client;
    client.bindWith(Lease{});
    check(client.bound(), "a rapid-commit reply binds the client");
    check(client.hasAddress(), "and installs the address in the host");
    check(client.stack.host.v6Dhcp == leased, "the one the server leased");
}

void testTheTwoMessageExchangeBinds() {
    Client client;
    client.deliver(serverMessage(advertise, client.txid(), Lease{}));
    check(client.count(request) >= 1, "an advertise is answered with a request");
    check(!client.bound(), "which alone binds nothing");
    client.deliver(serverMessage(reply, client.txid(), Lease{}));
    check(client.bound(), "the reply to the request binds the client");
    check(client.stack.host.v6Dhcp == leased, "with the leased address");
}

void testAReplyThatIsNotForUsIsIgnored() {
    // RFC 8415 section 16.10: the Client Identifier must be ours; section
    // 18.2.10: an IA_NA with somebody else's IAID is not our association.
    // Neither was checked: any Reply with our 24-bit txid bound
    // the client.
    {
        Client client;
        client.deliver(serverMessage(reply, client.txid(), Lease{.echoClientId = false}));
        check(!client.bound(), "a reply without our Client Identifier does not bind");
    }
    {
        Client client;
        client.deliver(serverMessage(reply, client.txid(), Lease{.wrongIaid = true}));
        check(!client.bound(), "nor does one whose IA_NA carries another IAID");
    }
}

void testNoAddrsAvailIsUnderstood() {
    // RFC 8415 section 18.2.1/18.2.2. A server that has run out says so; a
    // client that cannot read the Status Code treated it as silence and
    // REQUESTed the same server for ever.
    Client client;
    client.deliver(
      serverMessage(advertise, client.txid(), Lease{.status = 2, .withAddress = false}));
    check(client.count(request) == 0, "an ADVERTISE saying NoAddrsAvail draws no REQUEST");
    check(!client.bound(), "and binds nothing");

    // A good advertise, then a refusing reply: back to soliciting.
    client.deliver(serverMessage(advertise, client.txid(), Lease{}));
    check(client.count(request) >= 1, "a real ADVERTISE is requested");
    auto const solicits = client.count(solicit);
    client.deliver(serverMessage(reply, client.txid(), Lease{.iaStatus = 2, .withAddress = false}));
    check(!client.bound(), "a REPLY whose IA_NA says NoAddrsAvail binds nothing");
    for(int i = 0; i < 40 && client.count(solicit) == solicits; ++i) {
        client.tick(std::chrono::milliseconds{100});
    }
    check(client.count(solicit) > solicits,
          "and the client solicits again instead of re-REQUESTing");
}

void testAnUnansweredRequestIsAbandonedAfterReqMaxRc() {
    // RFC 8415 section 7.6, REQ_MAX_RC = 10. The escape from `requesting`
    // was gated on `renewing`, so the REQUEST after an ADVERTISE retransmitted
    // at the maximum interval for ever.
    Client client;
    client.deliver(serverMessage(advertise, client.txid(), Lease{}));
    auto const solicitsBefore = client.count(solicit);
    // Retransmissions: 1, 2, 4, 8, 16, 32, 64, 64, 64, 64 s ~ 5.5 min in all.
    for(int i = 0; i < 800 && client.count(solicit) == solicitsBefore; ++i) {
        client.tick(std::chrono::seconds{1});
    }
    check(client.count(request) <= 10,
          "at most ten REQUESTs go out (" + std::to_string(client.count(request)) + ")");
    check(client.count(solicit) > solicitsBefore, "then the client solicits again");
}

void testElapsedTimeCountsUpAcrossRetransmits() {
    // Section 21.9. It was hardcoded to 0.
    Client client;
    // Capture the Elapsed Time option of each SOLICIT.
    std::vector<std::uint16_t> elapsed;
    auto const                 originalSink = client.stack.host.packetSink;
    (void)originalSink;

    // Read it back from the frames instead: re-bind the sink to a recorder.
    struct Recorder {
        std::vector<std::uint16_t>* out;

        bool sink(Packet<FuzzTraits>&& frame) {
            auto const v = std::span<std::byte const>{frame.data()};
            if(v.size() < 14 + 40 + 8 + 4 || v[14 + 6] != std::byte{17}) { return true; }
            if(loadBigEndian<std::uint16_t>(v, 14 + 40 + 2) != 547) { return true; }
            auto const opts = v.subspan(14 + 40 + 8 + 4);
            for(auto const o : Dhcpv6Options{opts}) {
                if(o.code == 8 && o.value.size() == 2) {
                    out->push_back(loadBigEndian<std::uint16_t>(o.value, 0));
                }
            }
            return true;
        }
    } recorder{&elapsed};

    client.stack.host.packetSink = PacketSink<FuzzTraits>::template bind<&Recorder::sink>(recorder);
    for(int i = 0; i < 8; ++i) { client.tick(std::chrono::seconds{1}); }
    check(elapsed.size() >= 2, "several SOLICITs were captured");
    check(elapsed.size() >= 2 && elapsed.back() > elapsed.front() && elapsed.back() >= 100,
          "Elapsed Time grows across retransmits (hundredths of a second)");
}

void testALeaseBeingGivenUpIsReleased() {
    // Section 18.2.7. No RELEASE was ever sent; the server kept
    // the address for the whole valid lifetime after the client moved on.
    Client client;
    client.bindWith(Lease{});
    check(client.bound(), "bound");
    client.stack.dhcpv6.restart();
    check(client.count(release) == 1, "restart() sends one RELEASE for the lease it held");
    check(addressNamedIn(client.messages.back()) == leased, "which names the address");
    // "The client MUST stop using all of the leases being released before the client begins the Release message
    // exchange process. For an address, this means the address MUST have been removed from the interface." It
    // stayed in the host: a source of ours and answered for, with no lease timer left that would end it.
    check(!client.hasAddress() && !client.stack.host.isOurUnicast(IpAddr{leased}),
          "and the address is the host's no longer");
}

// A lease is one while it is being renewed, too: the RELEASE was sent in the bound state only.
void testALeaseUnderRenewalIsReleasedToo() {
    Client client;
    client.bindWith(Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120});
    for(int i = 0; i < 30 && client.count(renew) == 0; ++i) {
        client.tick(std::chrono::seconds{1});
    }
    check(client.count(renew) > 0 && client.hasAddress() && !client.bound(),
          "precondition: the lease is being renewed");
    client.stack.dhcpv6.restart();
    check(client.count(release) == 1 && addressNamedIn(client.messages.back()) == leased,
          "a lease given up while it is renewed is released");
    check(!client.hasAddress(), "and its address is the host's no longer");
}

void testAReplyWithTheWrongTransactionIdIsIgnored() {
    // The only thing tying a reply to our exchange.
    Client client;
    client.deliver(serverMessage(reply, client.txid() ^ 0x00ffffffU, Lease{}));
    check(!client.bound(), "a reply carrying someone else's transaction id is ignored");
    check(!client.hasAddress(), "and installs nothing");
}

void testTheTransactionIdIsNotTheClock() {
    // RFC 8415 section 16.1: the transaction id must have some degree of
    // randomness. It used to be the raw clock, so two boots a few
    // milliseconds apart drew ids a few counts apart - trivially guessable by
    // anyone who watched one SOLICIT or can force a reboot.
    Client const bootA{};
    auto const   idA = bootA.txid();
    Client const bootB{std::chrono::milliseconds{3}};
    auto const   idB = bootB.txid();

    check(idA <= 0x00ffffffU && idB <= 0x00ffffffU, "ids fit the 24 bits on the wire");
    check(idA != idB, "two adjacent boots draw different ids");
    // The two draws are exactly 3 ms apart, so a clock-derived id differs by
    // exactly the tick delta (3 in milliseconds, 3000 in microseconds).
    auto const delta = (idB - idA) & 0x00ffffffU;
    check(delta != 3 && delta != 3000, "and not by the clock delta between the boots");

    // The secret is what separates boots at the SAME clock: FuzzClock restarts
    // at zero every reset, exactly like a device clock, and with a clock-only
    // id both boots below would draw the same value.
    Client const bootC{std::chrono::milliseconds{0}, 0x1111'1111'1111'1111ULL};
    Client const bootD{std::chrono::milliseconds{0}, 0x2222'2222'2222'2222ULL};
    check(bootC.txid() != bootD.txid(),
          "boots at the same clock with different secrets draw different ids");

    // And within one boot, consecutive draws differ too.
    Client     client;
    auto const first = client.txid();
    client.stack.dhcpv6.restart();
    for(int i = 0; i < 8 && client.txid() == first; ++i) {
        client.tick(std::chrono::milliseconds{50});
    }
    check(client.txid() != first, "consecutive draws within one boot differ");
}

void testAnUnansweredSolicitBacksOffAndIsCapped() {
    // Without randomized exponential backoff a device that cannot reach a
    // server retransmits in lockstep with every sibling that rebooted with it
    // (RFC 8415 section 15).
    Client client;   // nothing ever answers this one
    client.sent.clear();
    for(int i = 0; i < 40; ++i) { client.tick(std::chrono::milliseconds{250}); }
    auto const early = client.count(solicit);
    check(early >= 1, "an unanswered client keeps soliciting");
    check(early < 10,
          "but backs off rather than sending on every poll (sent " + std::to_string(early)
            + " in 40 polls)");

    // Push well past the doubling: the interval must stop growing at RetryMax.
    for(int i = 0; i < 400; ++i) { client.tick(std::chrono::seconds{1}); }
    check(client.stack.dhcpv6.retry == ClientT::retryMax,
          "the retry interval is capped at RetryMax");

    // At the cap, 200 s holds about 200/64 transmissions - the jitter moves
    // each one by at most a tenth of the interval, not by whole multiples.
    client.sent.clear();
    for(int i = 0; i < 200; ++i) { client.tick(std::chrono::seconds{1}); }
    auto const atCap = client.count(solicit);
    check(atCap >= 2 && atCap <= 5,
          "and paces retransmissions at roughly RetryMax (sent " + std::to_string(atCap)
            + " in 200 s)");
}

void testUnansweredRenewalsFallBackToSolicitingBeforeExpiry() {
    // Renewal starvation. RFC 8415 section 18.2.4: past T2 the client stops
    // renewing with the granting server alone and asks any server that will
    // answer - here, with a fresh SOLICIT. Without this the client unicasts
    // RENEW at a dead server for ever, which is what the v4 client's
    // back-off-to-DISCOVER exists to prevent.
    Client client;
    client.bindWith(Lease{.t1 = 20, .t2 = 40, .preferred = 600, .valid = 600});
    check(client.bound(), "the client is bound");
    client.sent.clear();

    // Past T1 but short of T2: renewals go out, no re-solicit yet.
    while(FuzzClock::now().time_since_epoch() < std::chrono::seconds{32}) {
        client.tick(std::chrono::seconds{1});
    }
    check(client.count(renew) >= 1, "past T1 the client renews");
    check(client.count(solicit) == 0, "and does not yet solicit");

    // Past T2: the renewals were never answered, so it solicits again -
    // while KEEPING the address, which is still valid until the lifetime
    // runs out.
    while(FuzzClock::now().time_since_epoch() < std::chrono::seconds{60}) {
        client.tick(std::chrono::seconds{1});
    }
    check(client.count(solicit) >= 1, "past T2 unanswered renewals fall back to soliciting");
    check(client.hasAddress(), "while the still-valid address is kept");
}

// When the first RENEW and the first SOLICIT after a grant leave, counted from the grant, with nobody answering;
// and where the client put T2 (rebindAt).
struct RenewalTimes {
    std::optional<std::chrono::milliseconds> renew;
    std::optional<std::chrono::milliseconds> solicit;
    std::chrono::milliseconds                rebind{};
};

RenewalTimes renewalTimesOf(Lease const& lease) {
    Client client;
    client.bindWith(lease);
    if(!client.bound()) { return {}; }
    // The grant: when the Reply was taken, the valid lifetime counted from there.
    auto const grantedAt
      = client.stack.dhcpv6.leaseExpiresAt.at() - std::chrono::seconds{lease.valid};
    RenewalTimes out;
    out.rebind = std::chrono::duration_cast<std::chrono::milliseconds>(
      client.stack.dhcpv6.rebindAt.at() - grantedAt);
    client.sent.clear();
    while(!out.solicit && FuzzClock::now() - grantedAt < std::chrono::seconds{lease.valid}) {
        client.tick(std::chrono::milliseconds{10});
        auto const at
          = std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - grantedAt);
        if(!out.renew && client.count(renew) != 0) { out.renew = at; }
        if(!out.solicit && client.count(solicit) != 0) { out.solicit = at; }
    }
    return out;
}

// At `due`, give or take the passes of the test's clock.
bool leftAt(std::optional<std::chrono::milliseconds> when,
            std::chrono::milliseconds                due) {
    return when && *when >= due && *when < due + std::chrono::milliseconds{100};
}

std::string describe(RenewalTimes const& times) {
    auto const ms = [](std::optional<std::chrono::milliseconds> when) {
        return when ? std::to_string(when->count()) + " ms" : std::string{"none"};
    };
    return " (RENEW " + ms(times.renew) + ", T2 " + std::to_string(times.rebind.count())
         + " ms, SOLICIT " + ms(times.solicit) + ")";
}

// RFC 8415 section 18.2.4: "At time T1, the client initiates a Renew/Reply message exchange". A server's T1 at or
// past what the client takes for a T2 it did not send or sent too late (0.8 of the valid lifetime, section 21.4's
// recommendation) put T2 at or before T1: the exchange begun at T1 found T2 passed and solicited at once, no RENEW
// ever left. And a T1 just before the 0.8 left the renewal the rest, 200 ms at the least. A T2 the client takes is
// the DHCPv4 client's: at least 1/16 of the valid lifetime after T1, and section 7.6's REN_TIMEOUT, 10 s, where
// that is longer. The 0.8 where it is that far from T1; else three quarters of the way from T1 to the end, or the
// margin where that is more and the rebinding keeps 10 s of its own - 10 s where it keeps a second.
void testALateT1StillRenewsBeforeItRebinds() {
    using std::chrono::milliseconds;
    using std::chrono::seconds;

    struct Case {
        std::uint32_t valid;
        std::uint32_t t1;
        std::uint32_t t2;
        milliseconds  rebind;
        char const*   why;
    };

    // 120 s: 0.8 is 96 s, 1/16 7.5 s - the 10 s are the margin. 1600 s: 0.8 is 1280 s, 1/16 100 s. Without a T1 the
    // client's is the 0.5, 10 s before its 0.8 from a lifetime of 33 1/3 s on. A server's own T2 stands, however
    // close to its T1.
    for(auto const& c :
        {
          Case{ 120,   60,    0,             seconds{96},                             "the 0.8"},
          Case{ 120,   86,    0,             seconds{96},              "the 0.8, 10 s after T1"},
          Case{ 120,   87,    0,   milliseconds{111'750},  "9 s before the 0.8: three quarters"},
          Case{ 120,   95,    0,   milliseconds{113'750},             "a second before the 0.8"},
          Case{ 120,   96,    0,            seconds{114},                          "at the 0.8"},
          Case{ 120,  100,    0,            seconds{115},                        "past the 0.8"},
          Case{ 120,  100,  120,            seconds{115},        "a T2 at the end is not taken"},
          Case{ 120,  100,  100,            seconds{115},             "a T2 at T1 is not taken"},
          Case{ 120,  106,    0,   milliseconds{116'500},           "three quarters are 10.5 s"},
          Case{ 120,  107,    0,            seconds{117}, "three quarters are 9.75 s: the 10 s"},
          Case{ 120,  109,    0,            seconds{119},  "the 10 s, and a second behind them"},
          Case{ 120,  110,    0,   milliseconds{117'500},    "no room for 10 s: three quarters"},
          Case{ 120,  119,    0,   milliseconds{119'750},     "the last second: three quarters"},
          Case{1600, 1180,    0,           seconds{1280},              "the 0.8, 1/16 after T1"},
          Case{1600, 1181,    0, milliseconds{1'495'250},           "under 1/16 before the 0.8"},
          Case{1600, 1480,    0,           seconds{1580},   "three quarters are 90 s: the 1/16"},
          Case{1600, 1490,    0,           seconds{1590},        "the 1/16, and 10 s behind it"},
          Case{1600, 1491,    0, milliseconds{1'572'750},            "not 10 s beside the 1/16"},
          Case{  34,    0,    0,    milliseconds{27'200},       "the 0.8, 10.2 s after the 0.5"},
          Case{  33,    0,    0,    milliseconds{28'875},         "9.9 s apart: three quarters"},
          Case{  24,    0,    0,             seconds{22},    "three quarters are 9 s: the 10 s"},
          Case{  20,    0,    0,    milliseconds{17'500},    "no room for 10 s: three quarters"},
          Case{  11,    1,    0,     milliseconds{8'800},   "three quarters are 8.5 s: the 0.8"},
          Case{ 120,   95,   96,             seconds{96},                     "the server's T2"},
          Case{1600, 1490, 1491,           seconds{1491},                     "the server's T2"},
    })
    {
        auto const times
          = renewalTimesOf(Lease{.t1 = c.t1, .t2 = c.t2, .preferred = c.valid, .valid = c.valid});
        milliseconds const t1
          = c.t1 != 0 ? milliseconds{seconds{c.t1}} : milliseconds{seconds{c.valid}} / 2;
        check(leftAt(times.renew, t1) && times.rebind == c.rebind
                && leftAt(times.solicit, c.rebind),
              "valid for " + std::to_string(c.valid) + " s, T1 " + std::to_string(c.t1) + " s, T2 "
                + std::to_string(c.t2) + " s: renews at T1, solicits at "
                + std::to_string(c.rebind.count()) + " ms - " + c.why + describe(times));
    }
}

// The same over every valid lifetime to two minutes and every T1 a server can name, 0 for none.
void testT2KeepsItsMarginInEveryShortLifetime() {
    using std::chrono::milliseconds;
    using std::chrono::seconds;
    constexpr milliseconds renewTimeout = seconds{10};
    Client                 client;
    client.bindWith(Lease{});
    auto&       dhcp = client.stack.dhcpv6;
    std::size_t notTaken{0};
    std::size_t unordered{0};
    std::size_t tooSoon{0};
    std::size_t notTheUsual{0};
    std::size_t notThreeQuarters{0};
    std::size_t serverIgnored{0};
    std::size_t lifetimes{0};

    struct Times {
        milliseconds t1;
        milliseconds t2;
    };

    // The Reply to a RENEW sent this instant.
    auto const granted = [&](std::uint32_t valid, std::uint32_t t1, std::uint32_t t2) {
        using State    = std::remove_cvref_t<decltype(dhcp)>::State;
        auto const now = FuzzClock::now();
        dhcp.state     = State::requesting;
        dhcp.renewing  = true;
        dhcp.resendAt  = now + seconds{1};
        dhcp.rebindAt  = now + seconds{1};
        auto const message
          = serverMessage(reply,
                          client.txid(),
                          Lease{.t1 = t1, .t2 = t2, .preferred = valid, .valid = valid});
        auto frame = toClient(message, client.stack.host.v6LinkLocal);
        client.stack.onFrame(frame, now);
        client.tick(milliseconds{0});
        if(dhcp.state != State::bound) { ++notTaken; }
        return Times{std::chrono::duration_cast<milliseconds>(dhcp.renewAt - now),
                     std::chrono::duration_cast<milliseconds>(dhcp.rebindAt.at() - now)};
    };
    for(std::uint32_t valid = 1; valid <= 120; ++valid) {
        for(std::uint32_t t1 = 0; t1 < valid; ++t1) {
            ++lifetimes;
            milliseconds const end   = seconds{valid};
            auto const         times = granted(valid, t1, 0);
            auto const         left  = end - times.t1;
            auto const         gap   = times.t2 - times.t1;
            bool const         usual = times.t1 + renewTimeout <= end * 4 / 5;
            if(gap <= milliseconds{0} || times.t2 >= end) { ++unordered; }
            if(left >= renewTimeout + seconds{1} && gap < renewTimeout) { ++tooSoon; }
            if(usual && times.t2 != end * 4 / 5) { ++notTheUsual; }
            if(left < renewTimeout + seconds{1}
               && times.t2 != std::max(end * 4 / 5, end - left / 4))
            {
                ++notThreeQuarters;
            }
            if(t1 != 0 && t1 + 1 < valid
               && granted(valid, t1, t1 + 1).t2 != milliseconds{seconds{t1 + 1}})
            {
                ++serverIgnored;
            }
        }
    }
    auto const none = [&](std::size_t count, std::string const& what) {
        check(count == 0,
              what + " (" + std::to_string(count) + " of " + std::to_string(lifetimes) + " not)");
    };
    none(notTaken, "every valid lifetime to 120 s, every T1: the Reply is taken");
    none(unordered, "every valid lifetime to 120 s, every T1: T1 < T2 < the end");
    none(tooSoon, "  T2 10 s after T1 where the lifetime has 11 s left");
    none(notTheUsual, "  T2 at 0.8 where that is 10 s after T1");
    none(notThreeQuarters,
         "  T2 three quarters of the way from T1 to the end, or 0.8, where 10 s do not fit");
    none(serverIgnored, "  the server's T2 a second after its T1 as sent");
}

void testAnExpiredLeaseReleasesTheAddress() {
    // RFC 4862 section 5.5.4: an address whose valid lifetime has expired
    // must not be used any longer. Keeping it means sourcing packets from an
    // address the server may already have leased to somebody else.
    Client client;
    client.bindWith(Lease{.t1 = 60, .t2 = 96, .preferred = 120, .valid = 120});
    check(client.bound(), "the client is bound");
    check(client.hasAddress(), "and holds an address");

    // Nobody answers the renewals, so the lease simply runs out.
    for(int i = 0; i < 600 && client.hasAddress(); ++i) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(!client.hasAddress(), "an expired lease releases the address rather than keeping it");
    check(client.stack.host.v6Dhcp == Ipv6Address{}, "and clears it from the host");
    check(!client.bound(), "and the client no longer reports itself bound");

    // And it goes looking again rather than sitting there.
    client.sent.clear();
    for(int i = 0; i < 100 && client.count(solicit) == 0; ++i) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(client.count(solicit) >= 1, "it starts a fresh SOLICIT after releasing");
}

// The resolver a server named with an address (RFC 3646) goes with that address, and with a Reply that names none.
// Kept, it was asked for ever, and it kept a router advertisement's (RFC 8106) from being taken: "the DNS information
// from DHCP takes precedence" (section 5.3.1) only while there is any.
void testTheResolverGoesWithItsAddress() {
    Ipv6Address const none{};
    Ipv6Address const named{"2001:db8::53"};
    Ipv6Address const advertised{"fe80::53"};
    Lease const       with{.t1 = 20, .t2 = 40, .dns = named};
    Lease const       without{.t1 = 20, .t2 = 40};
    auto const        renewWith = [](Client& client, Lease const& lease) {
        client.sent.clear();
        for(int i = 0; i < 30 && client.count(renew) == 0; ++i) { client.tick(1s); }
        client.deliver(serverMessage(reply, client.txid(), lease));
    };
    Client client;
    client.bindWith(with);
    auto& host = client.stack.host;
    check(client.bound() && host.v6DnsServer == named, "a reply's resolver is the host's");
    client.stack.slaac.onRecursiveDnsServer(advertised, Seconds32{600}, FuzzClock::now());
    check(host.v6DnsServer == named, "and a router advertisement's does not replace it");
    renewWith(client, with);
    check(client.bound() && host.v6DnsServer == named, "a renewal that names it again keeps it");
    renewWith(client,
              Lease{.t1 = 20, .t2 = 40, .address = Ipv6Address{"2001:db8::43"}, .dns = named});
    check(client.bound() && host.v6DnsServer == named, "so does a reply with another address");
    renewWith(client, with);   // the first address again: the next reply is a renewal of it
    renewWith(client, without);
    check(client.bound() && host.v6DnsServer == none, "a renewal that names none takes it back");
    client.stack.slaac.onRecursiveDnsServer(advertised, Seconds32{600}, FuzzClock::now());
    check(host.v6DnsServer == advertised, "and the router advertisement's is taken");
    renewWith(client, without);
    check(client.bound() && host.v6DnsServer == advertised, "which such a renewal leaves alone");
    renewWith(client, with);
    check(client.bound() && host.v6DnsServer == named, "the server's comes back over it");
    for(int i = 0; i < 600 && client.hasAddress(); ++i) { client.tick(500ms); }
    check(!client.hasAddress() && host.v6DnsServer == none,
          "the address over, its resolver is asked no more");
    client.stack.slaac.onRecursiveDnsServer(advertised, Seconds32{600}, FuzzClock::now());
    check(host.v6DnsServer == advertised, "and a router advertisement's is taken again");
}

// A valid lifetime under a minute used to be taken as an hour, because a lifetime of 0 had put every deadline
// at `now`. RFC 8415 section 6.2: the client "is required to terminate the use of an address if the valid
// lifetime of the address expires", and section 18.2.10.1 has it "discard any leases ... that have a valid
// lifetime of 0".
void testAShortValidLifetimeIsHeldOnlyThatLong() {
    Client client;
    client.bindWith(Lease{.t1 = 0, .t2 = 0, .preferred = 30, .valid = 30});
    check(client.bound(), "a valid lifetime of 30 seconds binds");
    auto const boundAt = FuzzClock::now();
    while(FuzzClock::now() - boundAt < std::chrono::seconds{29}) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(client.hasAddress(), "the address is held while the lifetime runs");
    while(FuzzClock::now() - boundAt < std::chrono::seconds{31}) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(!client.hasAddress(),
          "unrenewed, it is given up when its 30 seconds are over, not after an hour");
}

void testARenewalAnsweredWithAValidLifetimeOfZeroEndsIt() {
    // What a server does with an address that is no longer right for the
    // link (section 18.3.4: it returns it "with lifetimes of 0").
    Client client;
    client.bindWith(Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120});
    check(client.bound(), "the client is bound");
    client.sent.clear();
    for(int i = 0; i < 30 && client.count(renew) == 0; ++i) {
        client.tick(std::chrono::seconds{1});
    }
    check(client.count(renew) == 1, "at T1 it renews");
    client.deliver(
      serverMessage(reply, client.txid(), Lease{.t1 = 20, .t2 = 40, .preferred = 0, .valid = 0}));
    check(!client.hasAddress(),
          "a reply giving the address a valid lifetime of 0 takes it away at once");
    check(!client.bound(), "and the client no longer reports itself bound");
    for(int i = 0; i < 10 && client.count(solicit) == 0; ++i) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(client.count(solicit) >= 1, "it asks for another");
}

void testAReplyWithAValidLifetimeOfZeroGrantsNothing() {
    // And a server that answers every SOLICIT with such an address gets the
    // ordinary back-off, not a SOLICIT for every reply.
    Client client;
    client.bindWith(Lease{.preferred = 0, .valid = 0});
    check(!client.hasAddress(), "an address with a valid lifetime of 0 is not installed");
    check(!client.bound(), "and binds nothing");
    for(int i = 0; i < 30; ++i) {
        client.tick(std::chrono::seconds{1});
        if(!client.sent.empty() && client.sent.back() == solicit) {
            client.deliver(serverMessage(reply, client.txid(), Lease{.preferred = 0, .valid = 0}));
            client.sent.push_back(0);   // answered
        }
    }
    check(client.count(solicit) <= 8,
          "the client asks again on its back-off rather than at every reply");
    check(!client.hasAddress(), "and never takes the address");
}

void testAValidLifetimeOfOneSecondIsRenewedAtHalfOfIt() {
    // T1 defaults to half the lifetime (section 21.4): in whole seconds half
    // of 1 is 0, a RENEW at the moment of the grant and, answered, at once
    // again - the storm the hour floor was there to prevent.
    Client client;
    client.sent.clear();
    client.bindWith(Lease{.t1 = 0, .t2 = 0, .preferred = 1, .valid = 1});
    check(client.bound(), "a valid lifetime of 1 second binds");
    for(int i = 0; i < 4; ++i) { client.tick(std::chrono::milliseconds{50}); }
    check(client.count(renew) == 0, "nothing is asked in the first 350 ms of it");
    for(int i = 0; i < 6; ++i) { client.tick(std::chrono::milliseconds{50}); }
    check(client.count(renew) == 1, "the renewal goes out at half of it");
}

void testARenewalRefreshesTheLease() {
    // The other side of the expiry coin: a renewal that IS answered must push
    // every deadline out, or the address is released while the server thinks
    // the lease is fine.
    Client client;
    client.bindWith(Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120});
    check(client.bound(), "the client is bound");

    // Answer every renewal for three original lifetimes.
    for(int i = 0; i < 360; ++i) {
        client.tick(std::chrono::seconds{1});
        if(!client.sent.empty() && client.sent.back() == renew) {
            client.deliver(
              serverMessage(reply,
                            client.txid(),
                            Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120}));
            client.sent.clear();
        }
    }
    check(client.bound(), "answered renewals keep the client bound");
    check(client.hasAddress(), "and the address is never released");
    check(client.stack.host.v6Dhcp == leased, "and never changes");
}

// RFC 8415 section 18.2.10.1: "The client MUST perform duplicate address detection as per Section 5.4 of [RFC4862]
// ... on each of the received addresses ... The client performs the duplicate address detection before using the
// received addresses for any traffic."
//
// The address was installed and used the moment the REPLY arrived. A server that hands out an address another
// node has configured by hand - or two servers on one link - made this host the second holder of it, and
// nothing ever found out.
void testAnAssignedAddressIsTestedForADuplicateBeforeItIsUsed() {
    Client client;
    client.bindWith(Lease{});
    auto const&       host = client.stack.host;
    Ipv6Address const elsewhere{"2001:db8:ffff::1"};
    check(client.bound() && host.v6HasDhcp && host.v6DhcpTentative,
          "after the REPLY the address is held, and tentative");
    check(std::ranges::count(client.probes, leased) == 1,
          "one duplicate address probe went out for it");
    check(host.sourceFor(IpAddr{elsewhere}) != IpAddr{leased} && !host.isOurUnicast(IpAddr{leased}),
          "while it is tested it is no source of ours, and a packet to it is not for us");
    client.tick(std::chrono::milliseconds{1000});
    check(!host.v6DhcpTentative && host.sourceFor(IpAddr{elsewhere}) == IpAddr{leased}
            && host.isOurUnicast(IpAddr{leased}),
          "a second later, nobody having objected, it is ours");
    check(client.count(decline) == 0 && host.stats.dhcpv6DeclinesSent == 0,
          "and nothing was declined");
}

// "If any of the addresses are found to be in use on the link, the client sends a Decline message to the server"
// (section 18.2.10.1); what the message holds: section 18.2.8.
void testAnAddressSomebodyElseHasIsDeclined() {
    Client client;
    client.bindWith(Lease{});
    client.take(advertisementOf(leased));
    check(client.count(decline) == 1 && !client.hasAddress() && !client.bound(),
          "another node advertises the address while it is tested: it is given up, and declined");
    check(client.stack.host.stats.dhcpv6DeclinesSent == 1, "which is counted");
    auto const& message = client.messages.back();
    auto const  options = std::span<std::byte const>{message}.subspan(4);
    check(std::to_integer<int>(message[0]) == decline && addressNamedIn(message) == leased,
          "the Decline names the address (\"The addresses to be declined MUST be included in the "
          "IAs\")");
    check(optionOf(options, optServerid) == serverDuid() && optionOf(options, 1) == ourDuid(),
          "the server that assigned it, and us");
    check(optionOf(options, 8).has_value() && !optionOf(options, 6).has_value(),
          "with the elapsed time, and without a request for options");

    // The server takes note; the client asks for another address - a second later, the floor of the back-off
    // that keeps a server granting the same address again from being asked at every pass (RFC 8415 section 14.1;
    // testAnAddressSomebodyHoldsIsAskedForAtALimitedRate).
    auto const solicits = client.count(solicit);
    client.deliver(serverMessage(reply, client.txid(), Lease{.withAddress = false}));
    check(client.count(solicit) == solicits, "after the server's Reply the client waits");
    for(int i = 0; i < 20 && client.count(solicit) == solicits; ++i) { client.tick(100ms); }
    check(client.count(solicit) > solicits && client.count(decline) == 1,
          "and then solicits again");
}

// Section 18.2.8: "IRT DEC_TIMEOUT ... MRC DEC_MAX_RC" - four transmissions, then the exchange has failed, and
// the client is without an address either way.
void testADeclineNobodyAnswersIsSentFourTimes() {
    Client client;
    client.bindWith(Lease{});
    client.take(advertisementOf(leased));
    auto const solicits = client.count(solicit);
    for(int i = 0; i < 60 && client.count(solicit) == solicits; ++i) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(client.count(decline) == 4, "a Decline nobody answers is sent four times");
    check(client.count(solicit) > solicits && !client.hasAddress(),
          "and then another address is asked for");
}

// "...on which it has not performed duplicate address detection during processing of any of the previous Reply
// messages": the address we hold is not tested again at every renewal - it would be unusable for a second each
// time.
void testARenewedAddressIsNotTestedAgain() {
    Client client;
    client.bindWith(Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120});
    client.tick(std::chrono::milliseconds{1000});
    check(!client.stack.host.v6DhcpTentative, "precondition: the address has passed its test");
    bool renewed = false;
    for(int i = 0; i < 60 && !renewed; ++i) {
        client.tick(std::chrono::seconds{1});
        if(!client.sent.empty() && client.sent.back() == renew) {
            client.deliver(
              serverMessage(reply,
                            client.txid(),
                            Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120}));
            renewed = true;
        }
    }
    check(renewed && client.bound(), "precondition: a renewal was answered");
    check(!client.stack.host.v6DhcpTentative && std::ranges::count(client.probes, leased) == 1,
          "the renewed address is not tested again: it stays ours, and no second probe went out");
}

// RFC 4862 section 5.4: "A tentative address is not considered 'assigned to an interface' in the traditional
// sense. ... Other packets addressed to the tentative address should be silently discarded." Section 5.4.3: "If
// the target address is tentative, and the source address is a unicast address, the solicitation's sender is
// performing address resolution on the target; the solicitation should be silently ignored. ... In all cases, a
// node MUST NOT respond to a Neighbor Solicitation for a tentative address."
void testAnAddressBeingTestedAnswersNothing() {
    Client client;
    client.bindWith(Lease{});
    auto const& host = client.stack.host;
    check(host.v6DhcpTentative, "precondition: the address is being tested");
    // The neighbour makes itself known, so that an answer to it needs no resolution first.
    client.take(solicitationFor(host.v6LinkLocal, neighbour));
    check(std::ranges::count(client.advertised, host.v6LinkLocal) == 1,
          "positive control: a solicitation for the link-local address is answered");

    auto const notForUs = host.stats.framesDroppedNotForUs;
    client.take(echoRequestTo(leased));
    check(client.echoReplies == 0 && host.stats.framesDroppedNotForUs == notForUs + 1,
          "an echo request to the address being tested is not for us");
    client.take(solicitationFor(leased, neighbour));
    check(std::ranges::count(client.advertised, leased) == 0,
          "somebody resolving the address being tested gets no answer");
    check(client.count(decline) == 0 && host.v6DhcpTentative,
          "and is no conflict: the test goes on");

    client.tick(std::chrono::milliseconds{1000});
    check(!host.v6DhcpTentative, "precondition: the test has passed");
    client.take(echoRequestTo(leased));
    check(client.echoReplies == 1, "an echo request to the address is answered once it is ours");
    client.take(solicitationFor(leased, neighbour));
    check(std::ranges::count(client.advertised, leased) == 1, "and so is a solicitation for it");
    // Somebody else's duplicate address probe for it as well - that answer is what tells them (RFC 4861 section
    // 7.2.4: "If the source of the solicitation is the unspecified address, the node MUST set the Solicited flag
    // to zero and multicast the advertisement to the all-nodes address").
    client.take(solicitationFor(leased, Ipv6Address{}));
    check(std::ranges::count(client.advertised, leased) == 2 && client.count(decline) == 0
            && client.hasAddress(),
          "and somebody else's probe for our address is answered, and takes nothing away");
}

// RFC 4862 section 5.4.3: "If the source address of the Neighbor Solicitation is the unspecified address, the
// solicitation is from a node performing Duplicate Address Detection. If the solicitation is from another node,
// the tentative address is a duplicate and should not be used (by either node)."
void testSomebodyElsesProbeForTheAddressIsAConflictToo() {
    Client client;
    client.bindWith(Lease{});
    client.take(solicitationFor(leased, Ipv6Address{}));
    check(client.count(decline) == 1 && !client.hasAddress(),
          "another node probing for the address we are testing: it is declined");
    check(std::ranges::count(client.advertised, leased) == 0, "and the probe is not answered");
}

// RFC 4862 section 5.4.4 tells the two cases apart: "1. If the target address is tentative, the tentative
// address is not unique. 2. If the target address matches a unicast address assigned to the receiving interface,
// it would possibly indicate that the address is a duplicate but it has not been detected ... How to handle such
// a case is beyond the scope of this document." Giving the address up then would hand every node of the link a
// way to take it away at any time.
void testAnAdvertisementAfterTheTestTakesNothingAway() {
    Client client;
    client.bindWith(Lease{});
    client.tick(std::chrono::milliseconds{1000});
    check(!client.stack.host.v6DhcpTentative, "precondition: the test has passed");
    client.take(advertisementOf(leased));
    check(client.count(decline) == 0 && client.hasAddress() && client.bound()
            && client.stack.host.isOurUnicast(IpAddr{leased}),
          "an advertisement for an address that passed its test declines nothing");
}

// ---- RFC 8415 section 14.1: a client that goes back to soliciting at once ---------------------------------------

// "In order to avoid prolonged message bursts that may be caused by possible logic loops, a DHCP client MUST limit
// the rate of DHCP messages it transmits or retransmits. One example is that a client obtains an address ... but
// does not like the response, so it reverts back to the Solicit procedure, discovers the same (sole) server ...
// This loop can repeat infinitely if there is not a quit/stop mechanism" - "A possible default could be 20 packets
// in 20 seconds." A server that advertises and then refuses the Request (NoAddrsAvail) was asked again at once:
// a Solicit and a Request every pass, thousands in ten seconds.
std::vector<std::byte> advertiseThenRefuse(Client const& client,
                                           std::uint8_t  type) {
    if(type == solicit) { return serverMessage(advertise, client.txid(), Lease{}); }
    if(type == request) {
        return serverMessage(reply, client.txid(), Lease{.iaStatus = 2, .withAddress = false});
    }
    return {};
}

// Advertise and grant `lease` until the client holds an address, for `time` at most.
void grantWithin(Client&                   client,
                 std::chrono::milliseconds time,
                 Lease const&              lease) {
    auto const until = FuzzClock::now() + time;
    while(!client.hasAddress() && FuzzClock::now() < until) {
        client.converse(100ms, [&](std::uint8_t type) {
            if(type == solicit) { return serverMessage(advertise, client.txid(), Lease{}); }
            if(type == request) { return serverMessage(reply, client.txid(), lease); }
            return std::vector<std::byte>{};
        });
    }
}

void testARefusingServerIsAskedAtALimitedRate() {
    Client client;
    client.converse(20s, [&](std::uint8_t type) { return advertiseThenRefuse(client, type); });
    check(client.count(solicit) + client.count(request) <= 20,
          "a server that advertises and refuses is asked at most 20 times in 20 s ("
            + std::to_string(client.count(solicit)) + " SOLICITs, "
            + std::to_string(client.count(request)) + " REQUESTs)");
    check(client.count(request) >= 4, "and it is asked again all the same, more slowly each time");

    // Every error recovers by itself: once the server has an address the client takes it, the longest wait
    // being the back-off's ceiling.
    grantWithin(client, std::chrono::milliseconds{ClientT::retryMax} * 11 / 10 + 5s, Lease{});
    check(client.hasAddress() && client.stack.host.v6Dhcp == leased,
          "once the server has an address, the client has it");
}

// The wait grows for refusals in a row and starts from the floor again once an address has been ours: a refusal
// after the next withdrawal is waited out for a second, not for the minute the last run had reached.
void testTheRefusalBackOffStartsAgainAfterALease() {
    Client client;
    client.converse(30s, [&](std::uint8_t type) { return advertiseThenRefuse(client, type); });
    grantWithin(client,
                std::chrono::milliseconds{ClientT::retryMax} * 11 / 10 + 5s,
                Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120});
    client.tick(1s);
    check(client.bound() && !client.stack.host.v6DhcpTentative,
          "precondition: an address was granted and has passed its test");

    // At the renewal the server withdraws it (valid lifetime 0), advertises again and refuses the Request.
    bool                                 refused = false;
    FuzzClock::time_point                refusedAt{};
    std::optional<FuzzClock::time_point> nextSolicitAt;
    client.converse(60s, [&](std::uint8_t type) -> std::vector<std::byte> {
        if(type == renew) {
            return serverMessage(reply, client.txid(), Lease{.preferred = 0, .valid = 0});
        }
        if(type == solicit && refused && !nextSolicitAt) { nextSolicitAt = FuzzClock::now(); }
        if(type == solicit && !refused) { return serverMessage(advertise, client.txid(), Lease{}); }
        if(type == request && !refused) {
            refused   = true;
            refusedAt = FuzzClock::now();
            return serverMessage(reply, client.txid(), Lease{.iaStatus = 2, .withAddress = false});
        }
        return {};
    });
    check(refused && nextSolicitAt.has_value(),
          "precondition: the server refused, and was asked again");
    // The floor and its +10 %, the 50 ms pass that took the refusal and the 10 ms one that saw the SOLICIT.
    auto const waited
      = nextSolicitAt
        ? std::chrono::duration_cast<std::chrono::milliseconds>(*nextSolicitAt - refusedAt)
        : 0ms;
    check(refused && nextSolicitAt
            && waited <= std::chrono::milliseconds{ClientT::retryMin} * 11 / 10 + 200ms,
          "a refusal after a lease is waited out from the floor again ("
            + std::to_string(waited.count()) + " ms)");
}

// The same loop through duplicate address detection: the server grants an address another node holds, the client
// declines it and solicits again - and is granted the same address again (RFC 8415 section 18.3.8 asks the server
// to mark it unavailable; one that does not, or a node that answers every probe, made this a loop as fast as the
// probe's answer).
void testAnAddressSomebodyHoldsIsAskedForAtALimitedRate() {
    Client client;
    client.converse(
      20s,
      [&](std::uint8_t type) {
          if(type == solicit) { return serverMessage(reply, client.txid(), Lease{}); }
          if(type == decline) {
              return serverMessage(reply, client.txid(), Lease{.withAddress = false});
          }
          return std::vector<std::byte>{};
      },
      leased);
    check(client.count(decline) >= 3,
          "precondition: the address was granted and declined again and again");
    check(client.count(solicit) + client.count(decline) <= 20,
          "the client asks at most 20 times in 20 s (" + std::to_string(client.count(solicit))
            + " SOLICITs, " + std::to_string(client.count(decline)) + " DECLINEs)");
}

// ---- RFC 8415 section 18.2.10.1: every IA Address of the IA, whatever their order ------------------------------

Ipv6Address const renumbered{"2001:db8::77"};

// The client holds `leased`, tested, and has just asked to renew it.
void renewing(Client& client) {
    client.bindWith(Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120});
    client.tick(1s);
    for(int i = 0; i < 30 && client.count(renew) == 0; ++i) { client.tick(1s); }
}

// Section 18.3.4: a server renumbering returns the address that is no longer right "with lifetimes of 0" and "may
// choose to change the list of addresses"; section 18.2.10.1: the client adds new leases and discards those with a
// valid lifetime of 0. The LAST IA Address of the IA decided: [new][old, valid 0] took the address away and
// solicited again; [old, valid 0][new] moved on.
void testARenumberingMovesToTheNewAddressInEitherOrder() {
    for(bool const newFirst : {true, false}) {
        std::string const order = newFirst ? " (new first)" : " (withdrawn first)";
        Client            client;
        renewing(client);
        check(client.count(renew) == 1 && client.hasAddress(), "precondition: renewing" + order);
        auto const      solicits = client.count(solicit);
        IaAddress const fresh{renumbered, 1800, 3600};
        IaAddress const withdrawn{leased, 0, 0};
        client.deliver(serverMessage(
          reply,
          client.txid(),
          Lease{
            .t1     = 20,
            .t2     = 40,
            .listed = newFirst ? std::vector{    fresh, withdrawn}
                : std::vector{withdrawn,     fresh}
        }));
        auto const& host = client.stack.host;
        check(client.bound() && client.hasAddress() && host.v6Dhcp == renumbered,
              "a renumbering Reply moves the client to the new address" + order);
        check(!host.isOurUnicast(IpAddr{leased}), "the withdrawn one is ours no longer" + order);
        check(client.count(solicit) == solicits, "and nothing is asked again" + order);
        check(host.v6DhcpTentative && std::ranges::count(client.probes, renumbered) == 1,
              "the new address is tested before it is used" + order);
    }
}

// Both listed alive: the address held stays (and with it every connection on it), whichever comes first - one IA
// Address slot, and the server extended the one in use.
void testTheHeldAddressStaysWhileItIsListedAlive() {
    for(bool const heldFirst : {true, false}) {
        std::string const order = heldFirst ? " (held first)" : " (new first)";
        Client            client;
        renewing(client);
        IaAddress const held{leased, 120, 120};
        IaAddress const fresh{renumbered, 1800, 3600};
        client.deliver(serverMessage(
          reply,
          client.txid(),
          Lease{
            .t1     = 20,
            .t2     = 40,
            .listed = heldFirst ? std::vector{ held, fresh}
                : std::vector{fresh,  held}
        }));
        auto const& host = client.stack.host;
        check(client.bound() && host.v6Dhcp == leased && !host.v6DhcpTentative,
              "a Reply listing the held address alive keeps it" + order);
        check(std::ranges::count(client.probes, renumbered) == 0, "and tests no other" + order);
    }
}

// Without an address held: the first address listed alive, not a withdrawn one behind it.
void testAFirstReplyTakesAnAddressListedAlive() {
    for(bool const aliveFirst : {true, false}) {
        std::string const order = aliveFirst ? " (alive first)" : " (withdrawn first)";
        Client            client;
        IaAddress const   alive{renumbered, 1800, 3600};
        IaAddress const   withdrawn{leased, 0, 0};
        client.bindWith(Lease{
          .listed = aliveFirst ? std::vector{    alive, withdrawn}
              : std::vector{withdrawn,     alive}
        });
        check(client.bound() && client.stack.host.v6Dhcp == renumbered,
              "a Reply with one address alive and one withdrawn grants the live one" + order);
    }
}

// ---- RFC 4862 section 5.5.4: TCP on an address that becomes invalid ---------------------------------------------

// "An address (and its association with an interface) becomes invalid when its valid lifetime expires. An invalid
// address MUST NOT be used as a source address in outgoing communications" - the IPv4 rule of followAddress, for
// the DHCPv6 address. Its connections went on sending from it, withdrawn, expired or replaced, until their
// retransmissions gave up.
void testAConnectionOnTheAssignedAddressEndsWithIt(char const* what,
                                                   auto&&      takeItAway) {
    std::printf("the assigned address goes: %s\n", what);
    Client client;
    client.bindWith(Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120});
    client.tick(1s);
    auto stream = client.acceptFrom(leased);
    check(stream.established() && client.tcpFrom(leased) >= 1,
          "precondition: a connection on the assigned address, answered from it");
    std::vector<std::byte> const data(600, std::byte{0x61});
    (void)stream.send(std::span<std::byte const>{data});
    client.tick(10ms);
    check(client.tcpFrom(leased) >= 2, "precondition: its data went out");

    auto const lost = client.stack.host.stats.tcpAddressLost;
    takeItAway(client);
    check(!client.stack.host.isOurUnicast(IpAddr{leased}),
          "precondition: the address is ours no longer");
    // More to send: what would leave from the address that went.
    auto const gone = client.tcp.size();
    (void)stream.send(std::span<std::byte const>{data});
    for(int i = 0; i < 100; ++i) { client.tick(50ms); }
    check(stream.aborted() && stream.reason() == TcpCloseReason::addressLost,
          "the connection ends, and the application is told the address went");
    check(client.stack.host.stats.tcpAddressLost == lost + 1, "it is counted");
    check(client.tcpFrom(leased, gone) == 0,
          "and nothing of it leaves from the address any more ("
            + std::to_string(client.tcpFrom(leased, gone)) + " segments did)");
}

void testConnectionsFollowTheAssignedAddress() {
    testAConnectionOnTheAssignedAddressEndsWithIt(
      "withdrawn at the renewal (valid lifetime 0)",
      [](Client& client) {
          for(int i = 0; i < 400 && client.count(renew) == 0; ++i) { client.tick(50ms); }
          client.deliver(serverMessage(reply, client.txid(), Lease{.preferred = 0, .valid = 0}));
      });
    testAConnectionOnTheAssignedAddressEndsWithIt(
      "its valid lifetime over, unrenewed",
      [](Client& client) {
          for(int i = 0; i < 4000 && client.hasAddress(); ++i) { client.tick(50ms); }
      });
    testAConnectionOnTheAssignedAddressEndsWithIt(
      "renumbered: a new one in its place",
      [](Client& client) {
          for(int i = 0; i < 400 && client.count(renew) == 0; ++i) { client.tick(50ms); }
          client.deliver(serverMessage(
            reply,
            client.txid(),
            Lease{
              .t1     = 20,
              .t2     = 40,
              .listed = {IaAddress{renumbered, 1800, 3600}, IaAddress{leased, 0, 0}}
          }));
      });

    // A renewal that keeps the address keeps the connection.
    std::printf("the assigned address is renewed\n");
    Client client;
    client.bindWith(Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120});
    client.tick(1s);
    auto stream = client.acceptFrom(leased);
    for(int i = 0; i < 400 && client.count(renew) == 0; ++i) { client.tick(50ms); }
    client.deliver(
      serverMessage(reply,
                    client.txid(),
                    Lease{
                      .t1     = 20,
                      .t2     = 40,
                      .listed = {IaAddress{leased, 120, 120}, IaAddress{renumbered, 1800, 3600}}
    }));
    for(int i = 0; i < 20; ++i) { client.tick(50ms); }
    check(stream.established() && client.stack.host.stats.tcpAddressLost == 0,
          "a renewed address keeps its connection");
}

// What follows a refusal is a fresh exchange, after a wait of its own. Its first SOLICIT carries an Elapsed Time of
// 0 (section 21.9: "set to 0 in the first message in the message exchange"), not the back-off it waited out; the
// wait is drawn per client, so that a fleet refused together does not come back together; and an exchange that ends
// unanswered - a Decline nobody acknowledges - waits it too.
struct AfterRefusal {
    std::vector<std::chrono::milliseconds>
                               waits;     // from each refusal to the SOLICIT that followed it
    std::vector<std::uint16_t> elapsed;   // the Elapsed Time of those SOLICITs
};

AfterRefusal refusedThrice(std::uint64_t secret) {
    Client                               client{0ms, secret};
    AfterRefusal                         out;
    std::optional<FuzzClock::time_point> refusedAt;
    client.converse(10s, [&](std::uint8_t type) -> std::vector<std::byte> {
        if(type == solicit && refusedAt) {
            out.waits.push_back(
              std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - *refusedAt));
            auto const options = std::span<std::byte const>{client.messages.back()}.subspan(4);
            auto const time    = optionOf(options, 8);
            out.elapsed.push_back(time && time->size() == 2 ? loadBigEndian<std::uint16_t>(*time, 0)
                                                            : std::uint16_t{0xffff});
            refusedAt.reset();
        }
        if(type == request && out.waits.size() < 3) { refusedAt = FuzzClock::now(); }
        return out.waits.size() < 3 ? advertiseThenRefuse(client, type) : std::vector<std::byte>{};
    });
    return out;
}

void testWhatFollowsARefusalIsAFreshExchange() {
    AfterRefusal const one = refusedThrice(0x1122'3344'5566'7788ULL);
    AfterRefusal const two = refusedThrice(0x8877'6655'4433'2211ULL);
    check(one.waits.size() == 3 && two.waits.size() == 3,
          "precondition: three refusals, three SOLICITs after them");
    check(
      one.elapsed.size() == 3
        && std::ranges::all_of(one.elapsed, [](std::uint16_t e) { return e == 0; }),
      "the SOLICIT after a refusal says 0 in its Elapsed Time: it is the first of its exchange");
    check(one.waits.size() == 3 && two.waits.size() == 3 && one.waits != two.waits,
          "two clients refused alike do not come back alike");

    // A Decline nobody answers: four transmissions, then the SOLICIT - after the back-off too.
    Client client;
    client.bindWith(Lease{});
    client.take(advertisementOf(leased));
    auto const                           solicits = client.count(solicit);
    std::optional<FuzzClock::time_point> endedAt;
    for(int i = 0; i < 3000 && client.count(solicit) == solicits; ++i) {
        client.tick(10ms);
        if(!endedAt && client.stack.dhcpv6.state != ClientT::State::declining) {
            endedAt = FuzzClock::now();
        }
    }
    auto const waited
      = endedAt && client.count(solicit) > solicits
        ? std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - *endedAt)
        : 0ms;
    check(client.count(decline) == 4
            && waited >= std::chrono::milliseconds{ClientT::retryMin} * 9 / 10,
          "after a Decline nobody answered the SOLICIT waits the back-off ("
            + std::to_string(waited.count()) + " ms)");
}

// RFC 4291 section 2.5.2: the unspecified address "must never be assigned to any node"; section 2.7: "Multicast
// addresses must not be used as source addresses in IPv6 packets". A server that lists either in an IA grants
// nothing: held, :: became an address of ours - a packet to it was for us (Ipv6Layer::isForUs) and source selection
// chose it, so nothing global left - and a group became the source of what did. The client goes on asking.
void testAnAddressNoNodeMayHoldIsNotTaken() {
    Ipv6Address const elsewhere{"2001:db8:ffff::1"};
    for(Ipv6Address const& address : {Ipv6Address{}, Ipv6Address{"ff05::1:3"}}) {
        Client client;
        client.bindWith(Lease{.address = address});
        client.tick(std::chrono::milliseconds{1000});
        auto const&       host = client.stack.host;
        std::string const what = address.isUnspecified() ? "::" : "a group";
        check(!client.hasAddress() && !client.bound(), "an IA listing " + what + " grants nothing");
        check(!host.isOurUnicast(IpAddr{address}) && !client.stack.ipv6.isForUs(Ipv6Address{}),
              "nothing is for :: (" + what + ")");
        check(host.sourceFor(IpAddr{elsewhere}) != IpAddr{address},
              "and it is no source (" + what + ")");
        client.bindWith(Lease{});
        client.tick(std::chrono::milliseconds{1000});
        check(client.bound() && host.v6Dhcp == leased && !host.v6DhcpTentative,
              "and the next that lists an address binds (" + what + ")");
    }
}

// ---- a frame parked for a neighbour when the assigned address goes ---------------------------------------------
//
// RFC 4862 section 5.5.4: "An invalid address MUST NOT be used as a source address in outgoing communications". A
// datagram from the assigned address waiting for its neighbour's hardware address (NeighborCache) when the address
// goes - withdrawn at a renewal, its valid lifetime over, another one in its place - went out from it when the
// neighbour answered. It is dropped where it waits and counted (neighbor_parked_source_gone), on the first pass after
// the change or when the answer comes first. A declined address was never a source: it is declined while it is
// tested (RFC 8415 section 18.2.10.1, Host::sourceFor), and the one it replaced went at the renumbering - the third
// case below.

// The neighbour's solicited advertisement (RFC 4861 section 4.4: type 136, Solicited and Override, the target, its
// link-layer address as option 2) - to our link-local address, which every Neighbor Solicitation leaves from.
std::vector<std::byte> answerFromTheTcpPeer(Ipv6Address const& to) {
    std::vector<std::byte> icmp(24 + 8, std::byte{0});
    icmp[0] = std::byte{136};
    icmp[4] = std::byte{0x60};
    std::ranges::copy(tcpPeer.bytes, icmp.begin() + 8);
    icmp[24] = std::byte{2};
    icmp[25] = std::byte{1};
    std::ranges::copy(tcpPeerMac.octets, icmp.begin() + 26);
    return fromNeighbour(tcpPeer, to, Dhcpv6Config::mac, std::move(icmp));
}

// A Reply from the server, and the passes up to the one in which the client takes it - its own, after the cache's
// - and the assigned address is ours no longer (at most a second: one that keeps it).
void takeReply(Client&                       client,
               std::vector<std::byte> const& message) {
    auto frame = toClient(message, client.stack.host.v6LinkLocal);
    client.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    for(int i = 0; i < 20 && client.stack.host.isOurUnicast(IpAddr{leased}); ++i) {
        client.tick(50ms);
    }
}

void noMore(Client&) {}

// `before` brings the client to the moment, `change` takes the address (or, `goes` false, keeps it); with `atOnce`
// the neighbour answers right after it, before a pass of the stack has looked.
template<typename Before,
         typename Change>
void testAFrameParkedWhenTheAssignedAddressGoes(char const* what,
                                                bool        atOnce,
                                                Before&&    before,
                                                Change&&    change,
                                                bool        goes = true) {
    std::printf("a datagram from the assigned address waits for its neighbour when %s%s\n",
                what,
                atOnce ? "; the neighbour answers before the next pass" : "");
    Client client;
    renewing(client);
    auto& host = client.stack.host;
    (void)host.addOnlinkPrefix(onLinkPrefix, std::remove_cvref_t<decltype(host)>::infiniteLifetime);
    before(client);
    auto                           socket = client.stack.openUdp(5000, PortClass::service);
    std::array<std::byte, 8> const datagram{};
    (void)socket.sendTo(UdpEndpoint{IpAddr{tcpPeer}, 9}, std::span<std::byte const>{datagram});
    check(client.stack.ndp.pendingFor(tcpPeer) && client.discardFrom.empty()
            && host.sourceFor(IpAddr{tcpPeer}) == IpAddr{leased},
          "precondition: a datagram from the assigned address waits for the neighbour's hardware "
          "address");
    auto const counted = host.stats.neighborParkedSourceGone;
    change(client);
    if(!atOnce) {
        client.tick(50ms);
        if(goes) {
            check(host.stats.neighborParkedSourceGone == counted + 1
                    && !client.stack.ndp.pendingFor(tcpPeer),
                  "dropped on the first pass after the change, before any answer");
        }
    }
    auto answer = answerFromTheTcpPeer(host.v6LinkLocal);
    client.stack.onFrame(std::span<std::byte>{answer}, FuzzClock::now());
    for(int i = 0; i < 4; ++i) { client.tick(50ms); }
    if(!goes) {
        check(
          host.isOurUnicast(IpAddr{leased}) && client.discardFrom.size() == 1
            && client.discardFrom.front() == leased
            && host.stats.neighborParkedSourceGone == counted,
          "the control - the address kept: the datagram leaves from it when the neighbour answers");
        return;
    }
    check(!host.isOurUnicast(IpAddr{leased}), "precondition: the address went");
    check(std::ranges::count(client.discardFrom, leased) == 0,
          "nothing leaves from the address that went ("
            + std::to_string(std::ranges::count(client.discardFrom, leased)) + " datagrams did)");
    check(host.stats.neighborParkedSourceGone == counted + 1
            && !client.stack.ndp.pendingFor(tcpPeer),
          "the datagram is dropped where it waited, and counted");
}

void testAFrameParkedWhenTheAssignedAddressGoesIsDropped() {
    for(bool const atOnce : {false, true}) {
        testAFrameParkedWhenTheAssignedAddressGoes(
          "the renewal withdraws it (valid lifetime 0)",
          atOnce,
          noMore,
          [](Client& client) {
              takeReply(client,
                        serverMessage(reply, client.txid(), Lease{.preferred = 0, .valid = 0}));
          });
        testAFrameParkedWhenTheAssignedAddressGoes(
          "its valid lifetime ends, unrenewed",
          atOnce,
          [](Client& client) {
              // The datagram parked in the last second of it: three questions a second apart, and the cache gives
              // a datagram up by itself.
              for(int i = 0;
                  i < 4000 && !client.stack.dhcpv6.leaseExpiresAt.reached(FuzzClock::now() + 1s);
                  ++i)
              {
                  client.tick(50ms);
              }
          },
          [](Client& client) {
              // The pass that ends it runs the client after the cache: the answer can come before the cache's
              // next look.
              for(int i = 0; i < 40 && client.stack.host.v6HasDhcp; ++i) { client.tick(50ms); }
          });
        testAFrameParkedWhenTheAssignedAddressGoes(
          "the renewal names another one in its place",
          atOnce,
          noMore,
          [](Client& client) {
              takeReply(client,
                        serverMessage(reply,
                                      client.txid(),
                                      Lease{
                                        .t1     = 20,
                                        .t2     = 40,
                                        .listed = {IaAddress{renumbered, 1800, 3600},
                                                   IaAddress{leased, 0, 0}}
              }));
          });
    }
    testAFrameParkedWhenTheAssignedAddressGoes(
      "the renewal keeps it",
      false,
      noMore,
      [](Client& client) {
          takeReply(client,
                    serverMessage(reply,
                                  client.txid(),
                                  Lease{.t1 = 20, .t2 = 40, .preferred = 120, .valid = 120}));
      },
      /*goes=*/false);
}

// ---- CONFIRM after a move (RFC 8415 sections 18.2.3, 18.2.10.3, 18.2.12) --------------------------------------

// A server's answer to a Confirm (section 18.3.3): its identifier, ours, and a Status Code - or none, which is
// Success as well (section 21.13).
std::vector<std::byte> confirmReply(std::uint32_t                txid,
                                    std::optional<std::uint16_t> status,
                                    bool                         echoClientId = true) {
    std::vector<std::byte> message{static_cast<std::byte>(reply),
                                   static_cast<std::byte>((txid >> 16) & 0xff),
                                   static_cast<std::byte>((txid >> 8) & 0xff),
                                   static_cast<std::byte>(txid & 0xff)};
    putOption(message, optServerid, serverDuid());
    auto duid = ourDuid();
    if(!echoClientId) { duid.back() ^= std::byte{0xff}; }
    putOption(message, optClientid, duid);
    if(status) {
        std::vector<std::byte> code(2, std::byte{0});
        storeBigEndian<std::uint16_t>(code, 0, *status);
        putOption(message, optStatus, code);
    }
    return message;
}

// Bound, and the address past its duplicate address test.
void bindSettled(Client&      client,
                 Lease const& lease = Lease{}) {
    client.bindWith(lease);
    client.tick(2s);
}

// The client moved (confirm()): passes of 10 ms until its first CONFIRM is out. How long that took, or nothing
// within two seconds.
std::optional<std::chrono::milliseconds> askedToConfirm(Client& client) {
    auto const before = client.count(confirm);
    auto const called = FuzzClock::now();
    client.stack.dhcpv6.confirm(called);
    for(int i = 0; i < 200 && client.count(confirm) == before; ++i) { client.tick(10ms); }
    if(client.count(confirm) == before) { return std::nullopt; }
    return std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - called);
}

// The lease's deadlines: T1, T2 and the end of the valid lifetime.
struct Deadlines {
    FuzzClock::time_point renew{};
    FuzzClock::time_point rebind{};
    FuzzClock::time_point expiry{};

    bool operator==(Deadlines const&) const = default;
};

Deadlines deadlinesOf(Client const& client) {
    auto const& dhcp = client.stack.dhcpv6;
    return {dhcp.renewAt, dhcp.rebindAt.at(), dhcp.leaseExpiresAt.at()};
}

std::vector<std::uint16_t> optionCodes(std::span<std::byte const> options) {
    std::vector<std::uint16_t> codes;
    for(std::size_t at = 0; at + 4 <= options.size();) {
        codes.push_back(loadBigEndian<std::uint16_t>(options, at));
        at += 4U + loadBigEndian<std::uint16_t>(options, at + 2);
    }
    std::ranges::sort(codes);
    return codes;
}

std::uint16_t elapsedOf(std::vector<std::byte> const& message) {
    auto const time = optionOf(std::span<std::byte const>{message}.subspan(4), optElapsed);
    return time && time->size() == 2 ? loadBigEndian<std::uint16_t>(*time, 0)
                                     : std::uint16_t{0xffff};
}

std::uint32_t txidOf(std::vector<std::byte> const& message) {
    return (std::to_integer<std::uint32_t>(message[1]) << 16)
         | (std::to_integer<std::uint32_t>(message[2]) << 8)
         | std::to_integer<std::uint32_t>(message[3]);
}

// Section 18.2.3: CONFIRM, a Client Identifier, an Elapsed Time, every IA with every address the client has, "the
// T1 and T2 fields ... and the preferred-lifetime and valid-lifetime fields" 0. Section 16.5: servers discard one
// with a Server Identifier. Section 21.7 names the messages with an Option Request: a CONFIRM is none. Section 7.1:
// to All_DHCP_Relay_Agents_and_Servers.
void testAMoveAsksWithAConfirm() {
    Client client;
    bindSettled(client);
    auto const before = client.sent.size();
    client.stack.dhcpv6.confirm(FuzzClock::now());
    client.tick(0ms);
    check(client.sent.size() == before, "the first CONFIRM does not leave in the pass of the call");
    for(int i = 0; i < 101 && client.sent.size() == before; ++i) { client.tick(10ms); }
    check(client.sent.size() == before + 1 && client.sent.back() == confirm,
          "a CONFIRM (type 4) leaves within a second");
    if(client.sent.size() != before + 1) { return; }
    auto const& message = client.messages.back();
    auto const  options = std::span<std::byte const>{message}.subspan(4);
    check(optionCodes(options) == std::vector<std::uint16_t>{optClientid, optIaNa, optElapsed},
          "Client Identifier, IA_NA, Elapsed Time: no Server Identifier, no Option Request, no "
          "Rapid Commit");
    check(optionOf(options, optClientid) == ourDuid(), "our Client Identifier");
    check(elapsedOf(message) == 0, "Elapsed Time 0 in the first");
    std::vector<std::byte> ia(12 + 4 + 24, std::byte{0});
    storeBigEndian<std::uint32_t>(ia, 0, 0x6b766e64U);
    storeBigEndian<std::uint16_t>(ia, 12, optIaaddr);
    storeBigEndian<std::uint16_t>(ia, 14, 24);
    std::ranges::copy(leased.bytes, ia.begin() + 16);
    check(optionOf(options, optIaNa) == ia,
          "IA_NA: our IAID, T1 and T2 0, the leased address with lifetimes 0");
    check(client.destinations.back() == Ipv6Address{"ff02::1:2"}, "to ff02::1:2");
    check(client.hasAddress() && client.stack.host.isOurUnicast(IpAddr{leased}),
          "the address stays in use while the question is open");
}

// Section 18.2.3: "The first Confirm message from the client on the interface MUST be delayed by a random amount of
// time between 0 and CNF_MAX_DELAY" (1 s).
void testTheFirstConfirmWaitsARandomTime() {
    auto earliest = std::chrono::milliseconds::max();
    auto latest   = std::chrono::milliseconds{0};
    for(std::uint64_t secret = 1; secret <= 40; ++secret) {
        Client client{std::chrono::milliseconds{0}, secret};
        bindSettled(client);
        auto const waited = askedToConfirm(client).value_or(std::chrono::milliseconds::max());
        earliest          = std::min(earliest, waited);
        latest            = std::max(latest, waited);
    }
    check(earliest > 0ms && latest <= 1010ms && latest - earliest >= 500ms,
          "forty clients ask at different times within a second ("
            + std::to_string(earliest.count()) + " to " + std::to_string(latest.count()) + " ms)");
}

// Sections 18.2.10.3 and 18.2.3: Success, "explicit or implicit" - the client goes on using the address. Nothing in
// that renews the lease: T1, T2 and the valid lifetime stand.
void testASuccessKeepsTheLease() {
    for(std::optional<std::uint16_t> const status :
        {std::optional<std::uint16_t>{statusSuccess}, std::optional<std::uint16_t>{}})
    {
        std::string const what = status ? " (Success)" : " (no status)";
        Client            client;
        bindSettled(client);
        auto const lease = deadlinesOf(client);
        check(askedToConfirm(client).has_value(), "precondition: a CONFIRM is out" + what);
        client.deliver(confirmReply(client.txid(), status));
        check(client.bound() && client.hasAddress() && client.stack.host.v6Dhcp == leased,
              "bound again, with the address" + what);
        check(deadlinesOf(client) == lease, "the lease is not extended" + what);
        while(FuzzClock::now() < lease.renew - 100ms) { client.tick(100ms); }
        check(client.count(renew) == 0 && client.count(confirm) == 1 && client.count(solicit) == 1,
              "nothing more is sent until T1" + what);
        for(int i = 0; i < 20; ++i) { client.tick(10ms); }
        check(client.count(renew) == 1, "the RENEW leaves at its old T1" + what);
    }
}

// Section 18.2.3: IRT CNF_TIMEOUT 1 s, MRT CNF_MAX_RT 4 s, MRC 0, MRD CNF_MAX_RD 10 s; section 15: each interval
// +-10 %, the same transaction id, the exchange over MRD after the first transmission. And with no response the
// client "SHOULD continue to use any leases, using the last known lifetimes".
void testAnUnansweredConfirmEndsWithTheLeaseAsItWas() {
    Client client;
    bindSettled(client);
    auto const lease  = deadlinesOf(client);
    auto const before = client.sent.size();
    check(askedToConfirm(client).has_value(), "precondition: a CONFIRM is out");
    auto const                           first = FuzzClock::now();
    std::vector<FuzzClock::time_point>   at{first};
    std::chrono::milliseconds            fourthWait{0};
    std::optional<FuzzClock::time_point> ended;
    for(int i = 0; i < 1100; ++i) {
        auto const sent = client.count(confirm);
        client.tick(10ms);
        if(client.count(confirm) != sent) {
            at.push_back(FuzzClock::now());
            if(at.size() == 4) {
                fourthWait = std::chrono::duration_cast<std::chrono::milliseconds>(
                  client.stack.dhcpv6.resendAt - FuzzClock::now());
            }
        }
        if(!ended && client.stack.dhcpv6.state != ClientT::State::confirming) {
            ended = FuzzClock::now();
        }
    }
    auto const interval = [&](std::size_t i) {
        return i + 1 < at.size()
               ? std::chrono::duration_cast<std::chrono::milliseconds>(at[i + 1] - at[i])
               : 0ms;
    };
    check(at.size() >= 4 && at.size() <= 5,
          "four transmissions, five when the jitter leaves room (" + std::to_string(at.size())
            + ")");
    check(interval(0) >= 900ms && interval(0) <= 1110ms, "the second after 1 s +-10 %");
    check(interval(1) >= 1800ms && interval(1) <= 2210ms, "the third after 2 s more");
    check(interval(2) >= 3600ms && interval(2) <= 4410ms, "the fourth after 4 s more");
    check(fourthWait >= 3600ms && fourthWait <= 4400ms,
          "and the next interval is 4 s again, not 8 (" + std::to_string(fourthWait.count())
            + " ms)");
    bool sameExchange = true;
    bool elapsedRight = true;
    for(std::size_t i = 0; i < at.size() && before + i < client.messages.size(); ++i) {
        auto const& message = client.messages[before + i];
        sameExchange        = sameExchange && message[0] == std::byte{confirm}
                           && txidOf(message) == txidOf(client.messages[before]);
        auto const since    = std::chrono::duration_cast<std::chrono::milliseconds>(at[i] - first);
        elapsedRight        = elapsedRight && elapsedOf(message) == since.count() / 10;
    }
    check(sameExchange, "each a CONFIRM with the same transaction id");
    check(elapsedRight, "each with the hundredths since the first in its Elapsed Time");
    check(ended && *ended >= first + 10s && *ended <= first + 10s + 20ms,
          "the question ends 10 s after the first transmission");
    check(client.sent.size() == before + at.size(), "and nothing else is sent");
    check(client.bound() && client.hasAddress() && deadlinesOf(client) == lease,
          "bound, the address kept, the lease's deadlines as they were");
    // The exchange is over (MRD): what answers it now answers nothing.
    client.deliver(confirmReply(txidOf(client.messages.back()), statusNotOnLink));
    for(int i = 0; i < 30; ++i) { client.tick(100ms); }
    check(client.bound() && client.count(solicit) == 1,
          "a NotOnLink after the end is ignored: bound, no SOLICIT");
}

// Section 18.2.10.3: "only receives one or more Reply messages with the NotOnLink status" - server discovery. Until
// the next CONFIRM is due another server may still say Success.
void testNotOnLinkAloneEndsTheAddress() {
    Client client;
    bindSettled(client);
    check(askedToConfirm(client).has_value(), "precondition: a CONFIRM is out");
    auto const next = client.stack.dhcpv6.resendAt;
    client.deliver(confirmReply(client.txid(), statusNotOnLink));
    while(FuzzClock::now() < next - 10ms) { client.tick(10ms); }
    check(client.hasAddress() && client.count(solicit) == 1,
          "NotOnLink: the address is held until the next CONFIRM would be due");
    for(int i = 0; i < 10; ++i) { client.tick(10ms); }
    check(!client.hasAddress() && !client.stack.host.isOurUnicast(IpAddr{leased}),
          "then it is the host's no longer");
    check(client.count(solicit) == 2 && client.count(confirm) == 1,
          "a SOLICIT follows, and no further CONFIRM");
}

// Section 18.2.10.3: "If the client receives any Reply messages that indicate a status of Success ... the client
// can use the addresses in the IA and ignore any messages that indicate a NotOnLink status."
void testOneSuccessOutweighsNotOnLink() {
    {
        Client client;
        bindSettled(client);
        check(askedToConfirm(client).has_value(), "precondition: a CONFIRM is out");
        client.deliver(confirmReply(client.txid(), statusNotOnLink));
        // The Success arrives in the pass in which the next CONFIRM is due.
        auto frame
          = toClient(confirmReply(client.txid(), statusSuccess), client.stack.host.v6LinkLocal);
        client.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        client.tick(1500ms);
        for(int i = 0; i < 30; ++i) { client.tick(500ms); }
        check(client.bound() && client.hasAddress() && client.count(solicit) == 1
                && client.count(confirm) == 1,
              "NotOnLink, then Success: the address is kept");
    }
    for(std::optional<std::uint16_t> const success :
        {std::optional<std::uint16_t>{statusSuccess}, std::optional<std::uint16_t>{}})
    {
        std::string const what = success ? " (Success)" : " (no status)";
        Client            client;
        bindSettled(client);
        check(askedToConfirm(client).has_value(), "precondition: a CONFIRM is out" + what);
        // Two servers answer the one CONFIRM, with its transaction id.
        auto const asked = client.txid();
        client.deliver(confirmReply(asked, success));
        client.deliver(confirmReply(asked, statusNotOnLink));
        for(int i = 0; i < 30; ++i) { client.tick(500ms); }
        check(client.hasAddress() && client.stack.host.v6Dhcp == leased,
              "Success, then NotOnLink: the address is kept" + what);
        check(client.bound() && client.count(solicit) == 1,
              "and the late NotOnLink is ignored: bound, no SOLICIT" + what);
    }
}

// A second move is a new exchange: what answered the first says nothing about the link of the second.
void testANotOnLinkOfAnEarlierQuestionDoesNotCount() {
    Client client;
    bindSettled(client);
    check(askedToConfirm(client).has_value(), "precondition: a CONFIRM is out");
    auto const earlier = client.txid();
    client.deliver(confirmReply(earlier, statusNotOnLink));
    check(askedToConfirm(client).has_value() && client.txid() != earlier,
          "a second move asks again, in an exchange of its own");
    client.deliver(confirmReply(earlier, statusNotOnLink));
    for(int i = 0; i < 30; ++i) { client.tick(500ms); }
    check(client.bound() && client.hasAddress() && client.count(solicit) == 1,
          "unanswered, it keeps the address: the earlier NotOnLink does not count");
}

// The address is in use while the question is open, and its timers run on.
void testAMoveDuringARenewal() {
    Lease const lease{.t1 = 20, .t2 = 60, .preferred = 120, .valid = 120};
    for(bool const answered : {true, false}) {
        std::string const what = answered ? " (Success)" : " (unanswered)";
        Client            client;
        bindSettled(client, lease);
        for(int i = 0; i < 400 && client.count(renew) == 0; ++i) { client.tick(100ms); }
        check(client.count(renew) == 1 && !client.bound(), "precondition: renewing" + what);
        check(askedToConfirm(client).has_value() && client.sent.back() == confirm,
              "a move during a renewal asks too" + what);
        auto const renews = client.count(renew);
        if(answered) {
            client.deliver(confirmReply(client.txid(), statusSuccess));
        } else {
            for(int i = 0; i < 101; ++i) { client.tick(100ms); }
        }
        for(int i = 0; i < 4; ++i) { client.tick(50ms); }
        check(client.count(renew) == renews + 1 && client.sent.back() == renew
                && client.hasAddress(),
              "after the question the RENEW goes on" + what);
        client.deliver(serverMessage(reply, client.txid(), lease));
        check(client.bound() && client.stack.host.v6Dhcp == leased, "and is answered" + what);
    }
}

// RFC 4862 section 5.5.4, RFC 8415 section 18.2.3 ("using the last known lifetimes"): the valid lifetime ends
// while the question is open.
void testTheLeaseEndsDuringAConfirm() {
    Client client;
    bindSettled(client, Lease{.t1 = 18, .t2 = 19, .preferred = 20, .valid = 20});
    auto const expiry = client.stack.dhcpv6.leaseExpiresAt.at();
    while(FuzzClock::now() < expiry - 5s) { client.tick(100ms); }
    check(askedToConfirm(client).has_value(), "precondition: a CONFIRM is out");
    while(FuzzClock::now() < expiry - 100ms) { client.tick(10ms); }
    check(client.hasAddress() && client.stack.dhcpv6.state == ClientT::State::confirming,
          "precondition: the question is open near the end of the valid lifetime");
    for(int i = 0; i < 200; ++i) { client.tick(10ms); }
    check(!client.hasAddress() && !client.stack.host.isOurUnicast(IpAddr{leased}),
          "the valid lifetime ends during the question: the address goes");
    check(client.count(solicit) >= 2, "and the client solicits");
}

// Section 18.2.12: the Confirm is for a client that "has obtained addresses". And where it is switched off, or an
// exchange with every server of the link is under way already, the call changes nothing.
void testAMoveWithNothingToConfirm() {
    auto const unchanged = [](Client& client, std::string const& what) {
        auto const state = client.stack.dhcpv6.state;
        auto const txid  = client.txid();
        client.stack.dhcpv6.confirm(FuzzClock::now());
        check(client.stack.dhcpv6.state == state && client.txid() == txid,
              "confirm() changes nothing " + what);
    };
    {
        Client client;
        unchanged(client, "while soliciting without a lease");
        for(int i = 0; i < 30; ++i) { client.tick(100ms); }
        check(client.count(confirm) == 0, "and no CONFIRM follows");
    }
    {
        Client client;
        bindSettled(client);
        client.stack.dhcpv6.enabled = false;
        unchanged(client, "with the client switched off");
        client.stack.dhcpv6.enabled = true;
        for(int i = 0; i < 30; ++i) { client.tick(100ms); }
        check(client.count(confirm) == 0 && client.bound(), "and no CONFIRM follows");
    }
    {
        Client client;
        bindSettled(client, Lease{.t1 = 20, .t2 = 40, .preferred = 600, .valid = 600});
        for(int i = 0; i < 600 && client.count(solicit) == 1; ++i) { client.tick(100ms); }
        check(client.count(solicit) == 2 && client.hasAddress(),
              "precondition: past T2, soliciting with the address held");
        unchanged(client, "while soliciting again past T2");
        client.deliver(serverMessage(advertise, client.txid(), Lease{}));
        check(client.count(request) == 1 && client.hasAddress(), "precondition: and requesting");
        unchanged(client, "while requesting after it");
    }
}

// Sections 16.10 and 18.2.10: a Reply with another transaction id, or another Client Identifier, is discarded.
// And a status that is neither Success nor NotOnLink says nothing about the link (section 18.2.10).
void testRepliesThatDoNotAnswerTheConfirm() {
    struct Case {
        char const*   what;
        std::uint16_t status;
        std::uint32_t txidXor;
        bool          ourId;
    };

    for(Case const& c :
        {
          Case{       "a Success with a wrong transaction id",    statusSuccess, 1,  true},
          Case{  "a Success with a foreign Client Identifier",    statusSuccess, 0, false},
          Case{     "a NotOnLink with a wrong transaction id",  statusNotOnLink, 1,  true},
          Case{"a NotOnLink with a foreign Client Identifier",  statusNotOnLink, 0, false},
          Case{"an UnspecFail, neither Success nor NotOnLink", statusUnspecFail, 0,  true},
    })
    {
        Client client;
        bindSettled(client);
        check(askedToConfirm(client).has_value(), "precondition: a CONFIRM is out");
        client.deliver(confirmReply(client.txid() ^ c.txidXor, c.status, c.ourId));
        for(int i = 0; i < 20; ++i) { client.tick(100ms); }
        check(client.stack.dhcpv6.state == ClientT::State::confirming && client.hasAddress()
                && client.count(confirm) >= 2 && client.count(solicit) == 1,
              std::string{c.what} + " is ignored: the question goes on");
    }
}

}   // namespace

int main() {
    // What these cases provoke on purpose, said so (the shim fails a warning no test expected): expired
    // and withdrawn leases (a valid lifetime of 0), and addresses somebody else has (duplicate address detection).
    UcLogShim::allow("dhcpv6: lease expired");
    UcLogShim::allow("dhcpv6: {} withdrawn (valid lifetime 0)");
    UcLogShim::allow("dhcpv6: DAD conflict on {}");
    // And a link the address is not right for.
    UcLogShim::allow("dhcpv6: {} is not right for this link - soliciting again");
    std::printf("DHCPv6 client\n");
    testARapidCommitReplyBinds();
    testTheFirstSolicitWaitsARandomTime();
    testTheTwoMessageExchangeBinds();
    testAReplyWithTheWrongTransactionIdIsIgnored();
    testAReplyThatIsNotForUsIsIgnored();
    testNoAddrsAvailIsUnderstood();
    testAnUnansweredRequestIsAbandonedAfterReqMaxRc();
    testElapsedTimeCountsUpAcrossRetransmits();
    testALeaseBeingGivenUpIsReleased();
    testALeaseUnderRenewalIsReleasedToo();
    testTheTransactionIdIsNotTheClock();
    testAnUnansweredSolicitBacksOffAndIsCapped();
    testUnansweredRenewalsFallBackToSolicitingBeforeExpiry();
    testALateT1StillRenewsBeforeItRebinds();
    testT2KeepsItsMarginInEveryShortLifetime();
    testAnExpiredLeaseReleasesTheAddress();
    testTheResolverGoesWithItsAddress();
    testARenewalRefreshesTheLease();
    testAShortValidLifetimeIsHeldOnlyThatLong();
    testARenewalAnsweredWithAValidLifetimeOfZeroEndsIt();
    testAReplyWithAValidLifetimeOfZeroGrantsNothing();
    testAValidLifetimeOfOneSecondIsRenewedAtHalfOfIt();
    testAnAssignedAddressIsTestedForADuplicateBeforeItIsUsed();
    testAnAddressSomebodyElseHasIsDeclined();
    testADeclineNobodyAnswersIsSentFourTimes();
    testARenewedAddressIsNotTestedAgain();
    testAnAddressBeingTestedAnswersNothing();
    testSomebodyElsesProbeForTheAddressIsAConflictToo();
    testAnAdvertisementAfterTheTestTakesNothingAway();
    testARefusingServerIsAskedAtALimitedRate();
    testTheRefusalBackOffStartsAgainAfterALease();
    testAnAddressSomebodyHoldsIsAskedForAtALimitedRate();
    testWhatFollowsARefusalIsAFreshExchange();
    testARenumberingMovesToTheNewAddressInEitherOrder();
    testTheHeldAddressStaysWhileItIsListedAlive();
    testAFirstReplyTakesAnAddressListedAlive();
    testConnectionsFollowTheAssignedAddress();
    testAnAddressNoNodeMayHoldIsNotTaken();
    testAFrameParkedWhenTheAssignedAddressGoesIsDropped();
    testAMoveAsksWithAConfirm();
    testTheFirstConfirmWaitsARandomTime();
    testASuccessKeepsTheLease();
    testAnUnansweredConfirmEndsWithTheLeaseAsItWas();
    testNotOnLinkAloneEndsTheAddress();
    testOneSuccessOutweighsNotOnLink();
    testANotOnLinkOfAnEarlierQuestionDoesNotCount();
    testAMoveDuringARenewal();
    testTheLeaseEndsDuringAConfirm();
    testAMoveWithNothingToConfirm();
    testRepliesThatDoNotAnswerTheConfirm();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

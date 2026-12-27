// The DHCP client, driven by a server that is not trying to help.
//
// DHCP is unauthenticated and the client takes the first reply that carries
// its transaction id. On any shared link that means the address, mask, gateway
// and DNS server of this device are chosen by whoever answers first - so what
// the client REFUSES to accept is the only protection it has.
//
// These tests build BOOTP replies byte by byte and put them through the real
// receive path, then ask what the client committed to `host`.

#include "HostEnvironment.hpp"
#include "TcpTestHelpers.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <string>
#include <type_traits>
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
    std::printf("  %-66s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// A stack that actually runs the DHCP client. FuzzConfig is statically
// addressed, so it compiles the client out entirely.
struct DhcpConfig {
    using Traits = NetFuzz::FuzzTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "dhcp-test";

    static constexpr DhcpIpConfig ipConfig{};
};

using DhcpStack = NetStack<FuzzClock, DhcpConfig>;

MacAddress const  serverMac{"02:00:00:00:00:aa"};
Ipv4Address const serverIp{"192.0.2.1"};
// A second server on the link, which holds the same bindings (RFC 2131 section 4.3.2's servers on one wire).
MacAddress const  otherServerMac{"02:00:00:00:00:bb"};
Ipv4Address const otherServerIp{"192.0.2.2"};
Ipv4Address const broadcast{"255.255.255.255"};

// What a server puts in an OFFER or ACK. Every field is a lever an attacker
// on the link can pull.
struct Reply {
    DHCPMessageType type                = DHCPMessageType::offer;
    Ipv4Address     yourIp              = Ipv4Address{"192.0.2.77"};
    Ipv4Address     mask                = Ipv4Address{"255.255.255.0"};
    Ipv4Address     router              = Ipv4Address{"192.0.2.1"};
    Ipv4Address     dns                 = Ipv4Address{"192.0.2.1"};
    std::uint32_t   lease               = 3600;
    std::uint32_t   t1                  = 0;   // 0: lease/2 in the reply
    std::uint32_t   t2                  = 0;   // 0: 7/8 of the lease
    bool            withMask            = true;
    bool            withRoute           = true;
    bool            withDns             = true;
    bool            withRenewalTime     = true;   // option 58 (T1)
    bool            withRebindingTime   = true;   // option 59 (T2)
    bool            withParameterList   = true;
    bool            withUnknownOption   = true;
    bool            withTruncatedOption = false;
    // Who sends it: the IPv4 source, and the server identifier (option 54) unless `withServerId` is false - which
    // RFC 2131 section 4.3.1's table 3 makes a MUST, and a server can still leave out.
    Ipv4Address server       = serverIp;
    bool        withServerId = true;
};

// Ethernet + IPv4 + UDP + BOOTP, broadcast to port 68, checksummed.
std::vector<std::byte> dhcpReply(Reply const&  reply,
                                 std::uint32_t xid) {
    std::vector<std::byte> boot(240, std::byte{0});
    boot[0] = std::byte{2};   // BOOTREPLY
    boot[1] = std::byte{1};   // Ethernet
    boot[2] = std::byte{6};   // hardware address length
    // The transaction id goes in as its object representation - see the note
    // in DhcpMessage.hpp about why this is not a big-endian store.
    auto const xidBytes = std::bit_cast<std::array<std::byte, 4>>(xid);
    std::ranges::copy(xidBytes, boot.begin() + 4);
    std::ranges::copy(reply.yourIp.octets, boot.begin() + 16);
    auto const cookie = std::bit_cast<std::array<std::byte, 4>>(magicCookieValue);
    std::ranges::copy(cookie, boot.begin() + 236);

    std::vector<std::byte> options;
    auto const             put = [&](std::uint8_t code, std::span<std::byte const> value) {
        options.push_back(static_cast<std::byte>(code));
        options.push_back(static_cast<std::byte>(value.size()));
        options.insert(options.end(), value.begin(), value.end());
    };
    std::byte const typeByte = static_cast<std::byte>(static_cast<std::uint8_t>(reply.type));
    put(53, std::span<std::byte const>{&typeByte, 1});
    if(reply.withServerId) { put(54, reply.server.octets); }
    if(reply.withMask) { put(1, reply.mask.octets); }
    if(reply.withRoute) { put(3, reply.router.octets); }
    if(reply.withDns) { put(6, reply.dns.octets); }
    std::array<std::byte, 4> leaseBytes{};
    storeBigEndian<std::uint32_t>(leaseBytes, 0, reply.lease);
    put(51, leaseBytes);

    // Options a real server sends alongside the ones above, and which the
    // parser models but nothing was exercising: the renewal (T1) and rebinding
    // (T2) timers, and the parameter request list echoed back. They are in the
    // default reply rather than behind a flag because a server that omits them
    // is the unusual case, and the parser has to walk past them correctly to
    // reach anything that follows.
    if(reply.withRenewalTime) {
        std::array<std::byte, 4> t1{};
        storeBigEndian<std::uint32_t>(t1, 0, reply.t1 != 0 ? reply.t1 : reply.lease / 2);
        put(58, t1);
    }
    if(reply.withRebindingTime) {
        std::array<std::byte, 4> t2{};
        storeBigEndian<std::uint32_t>(t2, 0, reply.t2 != 0 ? reply.t2 : reply.lease * 7 / 8);
        put(59, t2);
    }
    if(reply.withParameterList) {
        std::array<std::byte, 4> const codes{std::byte{1},
                                             std::byte{3},
                                             std::byte{6},
                                             std::byte{51}};
        put(55, codes);
    }
    // An option the stack does not model at all. It must be walked over, not
    // stumbled on - a server is free to send anything, and several do.
    if(reply.withUnknownOption) {
        std::array<std::byte, 3> const vendor{std::byte{'a'}, std::byte{'b'}, std::byte{'c'}};
        put(43, vendor);   // Vendor Specific Information
    }
    // A modelled option whose value is too short to decode. The decoder must
    // refuse it and carry on rather than reading past it.
    if(reply.withTruncatedOption) {
        std::array<std::byte, 2> const half{std::byte{0xff}, std::byte{0xff}};
        put(28, half);   // Broadcast Address, 2 bytes instead of 4
    }
    options.push_back(std::byte{255});   // End

    boot.insert(boot.end(), options.begin(), options.end());

    // UDP 67 -> 68.
    std::vector<std::byte> udp(8 + boot.size(), std::byte{0});
    storeBigEndian<std::uint16_t>(udp, 0, 67);
    storeBigEndian<std::uint16_t>(udp, 2, 68);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(boot, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(reply.server, broadcast, 17, udp));

    std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = std::byte{0xff}; }
    for(std::size_t i = 0; i < 6; ++i) { frame[6 + i] = serverMac.octets[i]; }
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);

    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
    frame[14 + 8] = std::byte{64};   // TTL
    frame[14 + 9] = std::byte{17};   // UDP
    std::ranges::copy(reply.server.octets, frame.begin() + 14 + 12);
    std::ranges::copy(broadcast.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(udp, frame.begin() + 14 + 20);
    return frame;
}

// A stack that has sent its DISCOVER and is waiting to be told who it is. Its secret key is `key`'s: the clock
// starts from zero for every client, so clients with one key draw the same xids and the same waits.
struct Client {
    DhcpStack stack;

    // `asks`: until the client has opened its socket and sent its DISCOVER.
    explicit Client(std::uint64_t key  = 1,
                    bool          asks = true)
      : stack{NetFuzz::testKey(key)} {
        FuzzClock::reset();
        stack.host.packetSink
          = PacketSink<NetFuzz::FuzzTraits>::template bind<&Client::sink>(*this);
        stack.host.mac         = DhcpConfig::mac;
        stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);
        stack.dhcpv6.enabled   = false;
        // The renewal is unicast to the granting server, so that address has to
        // resolve or nothing goes on the wire at all - the same trap as every
        // other test here that advances the clock. Both servers are known, and
        // answer the stack's ARP requests for their addresses (tick).
        stack.arp.insert(serverIp, serverMac, FuzzClock::now());
        stack.arp.insert(otherServerIp, otherServerMac, FuzzClock::now());
        neighbors.answerFor(IpAddr{serverIp}, serverMac);
        neighbors.answerFor(IpAddr{otherServerIp}, otherServerMac);
        for(int i = 0; asks && i < 8; ++i) { tick(std::chrono::milliseconds{200}); }
    }

    Client(Client const&)            = delete;
    Client& operator=(Client const&) = delete;

    // Frames were discarded here. The renewal tests need to see what actually
    // went out - a unicast REQUEST and a broadcast DISCOVER are the same
    // "a frame was sent" and completely different behaviour.
    std::vector<std::byte> lastFrame;
    std::size_t            transmitted{0};

    // Every DHCP message that went out, with its time: more than one frame can leave between two looks.
    struct Message {
        FuzzClock::time_point  at;
        DHCPMessageType        type;
        std::vector<std::byte> frame;
    };

    std::vector<Message> dhcpSent;
    // ARP announcements sent (RFC 5227 section 1.1: "an ARP Request in which the sender protocol address and
    // target protocol address are both the host's own address"); in the packet of RFC 826 the sender's protocol
    // address is at octet 14 and the target's at 24.
    std::size_t                        announcements{0};
    std::vector<FuzzClock::time_point> announcedAt;
    // ARP questions for 0.0.0.0, which is nobody's address.
    std::size_t askedForNobody{0};

    // The source address of every TCP segment that went out (IPv4, octets 12 to 15 of its header), with its time.
    struct TcpSent {
        FuzzClock::time_point at;
        Ipv4Address           from;
    };

    std::vector<TcpSent> tcpSent;

    // The source address of every UDP datagram to the discard port (9) that went out: what the parked-frame tests
    // send.
    std::vector<Ipv4Address> discardFrom;

    // The servers' answers to the stack's ARP requests: a lease runs for minutes.
    NetFuzz::NeighborResponder neighbors{};

    // The link takes no ARP probe: an ARP request from 0.0.0.0 (RFC 5227 section 1.1).
    bool refusesProbes{false};

    bool sink(Packet<NetFuzz::FuzzTraits>&& frame) {
        auto const d = frame.data();
        if(refusesProbes && d.size() >= 14 + 28 && loadBigEndian<std::uint16_t>(d, 12) == 0x0806
           && std::ranges::all_of(d.subspan(14 + 14, 4),
                                  [](std::byte octet) { return octet == std::byte{}; }))
        {
            return false;
        }
        neighbors.look(d);
        lastFrame.assign(d.begin(), d.end());
        ++transmitted;
        if(d.size() >= 14 + 20 + 8 && loadBigEndian<std::uint16_t>(d, 12) == 0x0800
           && d[14 + 9] == std::byte{17} && loadBigEndian<std::uint16_t>(d, 14 + 20 + 2) == 9)
        {
            Ipv4Address from{};
            std::ranges::copy(d.subspan(14 + 12, 4), from.octets.begin());
            discardFrom.push_back(from);
        }
        if(d.size() >= 14 + 20 + 20 && loadBigEndian<std::uint16_t>(d, 12) == 0x0800
           && d[14 + 9] == std::byte{6})
        {
            Ipv4Address from{};
            std::ranges::copy(d.subspan(14 + 12, 4), from.octets.begin());
            tcpSent.push_back({FuzzClock::now(), from});
        }
        if(auto const sent = lastSent(); sent.type) {
            dhcpSent.push_back({FuzzClock::now(), *sent.type, lastFrame});
        }
        if(d.size() >= 14 + 28 && loadBigEndian<std::uint16_t>(d, 12) == 0x0806
           && std::ranges::equal(d.subspan(14 + 14, 4), d.subspan(14 + 24, 4)))
        {
            ++announcements;
            announcedAt.push_back(FuzzClock::now());
        }
        if(d.size() >= 14 + 28 && loadBigEndian<std::uint16_t>(d, 12) == 0x0806
           && std::ranges::all_of(d.subspan(14 + 24, 4),
                                  [](std::byte octet) { return octet == std::byte{}; }))
        {
            ++askedForNobody;
        }
        return true;
    }

    // The BOOTP message type of the last frame sent, and where it was aimed.
    struct Sent {
        std::optional<DHCPMessageType> type;   // empty: no DHCP message in the last frame
        Ipv4Address                    destination{};
    };

    [[nodiscard]] Sent lastSent() const {
        Sent        out{};
        auto const& f = lastFrame;
        if(f.size() < 14 + 20 + 8 + 240) { return out; }
        if(f[14 + 9] != std::byte{17}) { return out; }
        auto const view = std::span<std::byte const>{f};
        if(loadBigEndian<std::uint16_t>(view, 14 + 20 + 2) != 67) { return out; }
        std::copy_n(f.begin() + 14 + 16, 4, out.destination.octets.begin());
        // Walk the option block for option 53.
        auto const options = view.subspan(14 + 20 + 8 + 240);
        for(std::size_t i = 0; i + 1 < options.size();) {
            auto const code = std::to_integer<std::uint8_t>(options[i]);
            if(code == 255) { break; }
            if(code == 0) {
                ++i;
                continue;
            }
            auto const len = std::to_integer<std::uint8_t>(options[i + 1]);
            if(code == 53 && len >= 1 && i + 2 < options.size()) {
                out.type
                  = static_cast<DHCPMessageType>(std::to_integer<std::uint8_t>(options[i + 2]));
                return out;
            }
            i += 2U + len;
        }
        return out;
    }

    void tick(std::chrono::milliseconds by) {
        neighbors.answer(stack);
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }

    [[nodiscard]] std::uint32_t xid() const { return stack.dhcpClient.msg.xid; }

    void deliver(std::vector<std::byte> frame) {
        stack.onFrame(frame, FuzzClock::now());
        for(int i = 0; i < 4; ++i) { tick(std::chrono::milliseconds{50}); }
    }

    // OFFER then ACK, which is the exchange a real server performs - and
    // then the ARP probe of the address (RFC 5227 section 2.1: the client
    // asks the link before committing), which binds only once nobody has
    // objected for arpProbeTime.
    void fullExchange(Reply reply) {
        reply.type = DHCPMessageType::offer;
        deliver(dhcpReply(reply, xid()));
        reply.type = DHCPMessageType::ack;
        deliver(dhcpReply(reply, xid()));
        settle();
    }

    // Let a pending address probe run out.
    void settle() {
        constexpr std::chrono::milliseconds step{50};
        for(std::chrono::milliseconds time{0}; time <= NetFuzz::FuzzTraits::arpProbeTime;
            time += step)
        {
            tick(step);
        }
    }

    [[nodiscard]] Ipv4Address ip() const { return stack.host.ip; }

    [[nodiscard]] bool bound() const { return stack.dhcpClient.ready(); }
};

// ---------------------------------------------------------------------------

void testANormalLeaseIsAccepted() {
    // Positive control: without it, every "refused" below could be a harness
    // that never delivered anything.
    Client client;
    client.fullExchange(Reply{});
    check(client.bound(), "a well-formed offer and ack bind the client");
    check(client.ip() == Ipv4Address{"192.0.2.77"}, "and the offered address is adopted");
}

// RFC 2131 section 4.4.1: the client waits a random time before its first DISCOVER - here 200 ms to 1 s
// (LeaseTimers.hpp, firstQuestion), over forty clients of different secrets.
void testTheFirstDiscoverWaitsARandomTime() {
    auto earliest = std::chrono::milliseconds::max();
    auto latest   = std::chrono::milliseconds{0};
    for(std::uint64_t key = 1; key <= 40; ++key) {
        Client     client{key, /*asks=*/false};
        auto const start = FuzzClock::now();
        while(client.dhcpSent.empty() && FuzzClock::now() - start < std::chrono::seconds{3}) {
            client.tick(std::chrono::milliseconds{5});
        }
        auto const waited
          = std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - start);
        earliest = std::min(earliest, waited);
        latest   = std::max(latest, waited);
    }
    check(earliest >= std::chrono::milliseconds{200} && earliest <= std::chrono::milliseconds{350},
          "the first of forty clients asks after 200 ms or more ("
            + std::to_string(earliest.count()) + ")");
    check(latest >= std::chrono::milliseconds{850} && latest <= std::chrono::milliseconds{1020},
          "the last within a second (" + std::to_string(latest.count()) + ")");
}

// On a link that came back it asks for the address it had (INIT-REBOOT, RFC 2131 section 4.4.2) without a random wait:
// farEndUp behind the link, every client alike.
void testAReturningClientAsksWithoutARandomWait() {
    std::vector<std::chrono::milliseconds> waits;
    for(std::uint64_t key = 1; key <= 20; ++key) {
        Client client{key};
        client.fullExchange(Reply{});
        client.stack.onLinkLost(FuzzClock::now());
        auto const lost   = FuzzClock::now();
        auto const before = client.dhcpSent.size();
        while(client.dhcpSent.size() == before && FuzzClock::now() - lost < std::chrono::seconds{3})
        {
            client.tick(std::chrono::milliseconds{5});
        }
        if(client.dhcpSent.back().type != DHCPMessageType::request) {
            check(false, "precondition: the address it had is asked for");
            return;
        }
        waits.push_back(
          std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - lost));
    }
    auto const [shortest, longest] = std::ranges::minmax(waits);
    check(shortest >= farEndUp && longest <= farEndUp + std::chrono::milliseconds{15},
          "twenty clients whose link came back ask for their address after 200 ms ("
            + std::to_string(shortest.count()) + " to " + std::to_string(longest.count()) + ")");
}

// The broadcast DISCOVER carries the client's message whole. The datagram is
// written into the frame in place (Ipv4Layer::sendWithMac, a pool packet, not
// a zeroed stack buffer): its header and every byte of the message, the last
// one too.
void testTheBroadcastCarriesTheWholeMessage() {
    Client client;
    check(!client.dhcpSent.empty() && client.dhcpSent.back().type == DHCPMessageType::discover,
          "the client broadcast a DISCOVER");
    if(client.dhcpSent.empty()) { return; }
    auto const frame   = std::span<std::byte const>{client.dhcpSent.back().frame};
    auto const message = std::as_bytes(std::span{std::addressof(client.stack.dhcpClient.msg), 1});
    std::size_t constexpr headers = 14 + 20 + 8;
    check(frame.size() == headers + message.size(), "the frame is the headers and the message");
    check(frame.size() >= headers
            && loadBigEndian<std::uint16_t>(frame, 14 + 20 + 4) == 8 + message.size(),
          "the UDP length is its header and the message");
    check(frame.size() == headers + message.size()
            && std::ranges::equal(frame.subspan(headers), message),
          "the UDP payload is the message, byte for byte");
}

// udpSendBroadcast writes the datagram into a pool packet that held other
// frames before: every byte it sends is its own - the header, the payload to
// its last byte, the checksum over them - and nothing of what the slot held
// shows through. A payload of 0xff goes first, then one whose every byte
// differs from it.
void testABroadcastDatagramIsWrittenWholeIntoAUsedPacket() {
    Client                     client;
    std::array<std::byte, 300> before{};
    std::ranges::fill(before, std::byte{0xff});
    std::array<std::byte, 300> payload{};
    for(std::size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<std::byte>((i % 200U) + 1U);
    }
    Ipv4Address const from{"0.0.0.0"};
    check(udpSendBroadcast<FuzzClock>(client.stack.ipv4, from, broadcast, 68, 67, before)
            && udpSendBroadcast<FuzzClock>(client.stack.ipv4, from, broadcast, 68, 67, payload),
          "two broadcast datagrams are sent");
    auto const frame              = std::span<std::byte const>{client.lastFrame};
    std::size_t constexpr headers = 14 + 20 + 8;
    check(frame.size() == headers + payload.size()
            && std::ranges::equal(frame.subspan(headers), payload),
          "the second one's payload is its own, to the last byte");
    if(frame.size() != headers + payload.size()) { return; }
    std::vector<std::byte> datagram(frame.begin() + 14 + 20, frame.end());
    auto const             sent = loadBigEndian<std::uint16_t>(datagram, 6);
    storeBigEndian<std::uint16_t>(datagram, 6, 0);
    check(loadBigEndian<std::uint16_t>(datagram, 0) == 68
            && loadBigEndian<std::uint16_t>(datagram, 2) == 67
            && loadBigEndian<std::uint16_t>(datagram, 4) == 8 + payload.size(),
          "its UDP header names the ports and the length");
    check(sent == udpWireChecksum(l4Checksum(from, broadcast, 17, datagram)),
          "its UDP checksum is over its own bytes");
}

// The address the server hands out is written straight into host.ip, and
// host.ip is what every outgoing packet uses as its source. RFC 1122 section
// 3.2.1.3 is explicit that these are never legal as a host's own address.

void testAnUnspecifiedAddressIsRefused() {
    Client client;
    client.fullExchange(Reply{.yourIp = Ipv4Address{"0.0.0.0"}});
    check(client.ip() != Ipv4Address{"0.0.0.0"} || !client.bound(),
          "an offer of 0.0.0.0 does not bind the client to no address");
}

void testABroadcastAddressIsRefused() {
    Client client;
    client.fullExchange(Reply{.yourIp = Ipv4Address{"255.255.255.255"}});
    check(client.ip() != Ipv4Address{"255.255.255.255"},
          "the broadcast address is never adopted as our own");
}

void testAMulticastAddressIsRefused() {
    // Sourcing from 224.0.0.0/4 makes every reply undeliverable, and a peer
    // that answers it is answering a multicast group.
    Client client;
    client.fullExchange(Reply{.yourIp = Ipv4Address{"224.0.0.5"}});
    check(client.ip() != Ipv4Address{"224.0.0.5"}, "a multicast address is not adopted as our own");
}

void testALoopbackAddressIsRefused() {
    Client client;
    client.fullExchange(Reply{.yourIp = Ipv4Address{"127.0.0.1"}});
    check(client.ip() != Ipv4Address{"127.0.0.1"}, "a loopback address is not adopted as our own");
}

void testTheSubnetBroadcastIsRefused() {
    // The one a mask-free check cannot see, and the dangerous one. RFC 1122
    // section 3.3.6: the all-ones host part of a subnet is that subnet's
    // broadcast address. Adopting it means every packet this device sends is
    // sourced from the address the whole subnet answers to - so it answers for
    // its neighbours, and the neighbours' replies come back to all of them.
    //
    // Every mask-free test passes on 192.0.2.255: it is not zero, not
    // loopback, not multicast, and not all-ones.
    Client client;
    client.fullExchange(
      Reply{.yourIp = Ipv4Address{"192.0.2.255"}, .mask = Ipv4Address{"255.255.255.0"}});
    check(client.ip() != Ipv4Address{"192.0.2.255"},
          "the subnet's broadcast address is not adopted as our own");
}

void testTheNetworkAddressIsRefused() {
    // The other end of the same rule. Sourcing from the network address is
    // less destructive than the broadcast but is equally not a host address.
    Client client;
    client.fullExchange(
      Reply{.yourIp = Ipv4Address{"192.0.2.0"}, .mask = Ipv4Address{"255.255.255.0"}});
    check(client.ip() != Ipv4Address{"192.0.2.0"},
          "the subnet's network address is not adopted as our own");
}

void testTheBroadcastTestFollowsTheMask() {
    // .255 is only a broadcast address relative to a mask. On a /16 it is an
    // ordinary host, and refusing it would break a legitimate lease - so the
    // check has to read the offered mask rather than assume a /24.
    Client client;
    client.fullExchange(
      Reply{.yourIp = Ipv4Address{"192.0.2.255"}, .mask = Ipv4Address{"255.255.0.0"}});
    check(client.bound(), "a .255 address on a /16 is a normal host and binds");
    check(client.ip() == Ipv4Address{"192.0.2.255"}, "and is adopted as offered");
}

void testANonContiguousSubnetMaskIsRefused() {
    // A mask must be a run of ones followed by a run of zeroes. Anything else
    // makes the on-link test - the thing that decides ARP versus gateway -
    // answer nonsense, and it does so silently.
    Client client;
    client.fullExchange(Reply{.mask = Ipv4Address{"255.0.255.0"}});
    check(client.stack.host.subnet.octets != Ipv4Address{"255.0.255.0"}.octets,
          "a non-contiguous subnet mask is not adopted");
}

void testAReplyCarryingOptionsWeDoNotModelStillBinds() {
    // A real server sends more than the four options this stack cares about,
    // and is free to send ones it has never heard of. The option walk has to
    // step over each one by its length: getting that wrong does not fail
    // loudly, it desynchronises the cursor and every option AFTER the unknown
    // one is read out of the middle of its neighbour.
    //
    // The default reply already carries T1, T2, a parameter request list and a
    // vendor-specific option; this pins that they are all walked correctly by
    // checking what comes back is still right.
    Client client;
    client.fullExchange(Reply{});
    check(client.bound(), "a reply carrying unmodelled options still binds");
    check(client.ip() == Ipv4Address{"192.0.2.77"}, "and the address survives the walk");
    check(client.stack.host.subnet.octets == Ipv4Address{"255.255.255.0"}.octets,
          "as does the mask, which sits before them");
    check(client.stack.host.gateway.octets == Ipv4Address{"192.0.2.1"}.octets, "and the gateway");
}

void testAnOptionTooShortToDecodeIsSkipped() {
    // A modelled option whose value cannot hold what it claims. The decoder
    // refuses it; what matters is that the walk carries on and the options
    // around it still arrive.
    Client client;
    client.fullExchange(Reply{.withTruncatedOption = true});
    check(client.bound(), "a reply containing an undecodable option still binds");
    check(client.ip() == Ipv4Address{"192.0.2.77"}, "and everything else is unaffected");
}

void testAReplyWithoutTheOptionalTimersStillBinds() {
    // T1 and T2 are optional (RFC 2131 section 4.4.5): a client that requires
    // them fails against servers that leave the client to derive them.
    Client client;
    client.fullExchange(Reply{.withRenewalTime   = false,
                              .withRebindingTime = false,
                              .withParameterList = false,
                              .withUnknownOption = false});
    check(client.bound(), "a reply with no renewal or rebinding timers still binds");
    check(client.ip() == Ipv4Address{"192.0.2.77"}, "with the offered address");
}

void testARenewalIsUnicastToTheServerThatGrantedTheLease() {
    // RFC 2131 section 4.4.5. The header records what the alternative cost:
    // "Broadcasting meant any server could answer and the address could change
    // on every renewal." On a link with two DHCP servers that is an address
    // change - and every connection dropped - at each renewal interval.
    Client client;
    client.fullExchange(Reply{.lease = 120});
    check(client.bound(), "the client is bound");
    auto const leased = client.ip();

    client.transmitted = 0;
    client.lastFrame.clear();
    // Past the renewal deadline.
    for(int i = 0; i < 400 && client.lastSent().type != DHCPMessageType::request; ++i) {
        client.tick(std::chrono::milliseconds{500});
    }

    auto const sent = client.lastSent();
    check(sent.type == DHCPMessageType::request, "the renewal is a REQUEST, not a fresh DISCOVER");
    check(sent.destination == serverIp,
          "sent unicast to the server that granted the lease, not to the broadcast address");
    check(client.ip() == leased, "and the address is unchanged while renewing");

    // And only that server may answer it: an acknowledgement from another address is not taken.
    Reply answer{.type = DHCPMessageType::ack, .lease = 120};
    auto  fromElsewhere = dhcpReply(answer, client.xid());
    // The IPv4 source (RFC 791: octets 12 to 15 of the header), its header checksum again, and the datagram
    // without one (RFC 768).
    Ipv4Address const elsewhere{"192.0.2.9"};
    std::ranges::copy(elsewhere.octets, fromElsewhere.begin() + 14 + 12);
    storeBigEndian<std::uint16_t>(fromElsewhere, 14 + 10, 0);
    storeBigEndian<std::uint16_t>(
      fromElsewhere,
      14 + 10,
      ipChecksum(std::span<std::byte const>{fromElsewhere}.subspan(14, 20)));
    storeBigEndian<std::uint16_t>(fromElsewhere, 14 + 20 + 6, 0);
    auto const before = client.stack.host.stats.dhcpRepliesRejected;
    client.deliver(fromElsewhere);
    client.settle();
    check(client.stack.host.stats.dhcpRepliesRejected == before + 1,
          "an acknowledgement of the renewal from another address is rejected, and counted");
}

void testAnAttachmentChangeAsksTheServerAtOnce() {
    // NetStack::attachmentChanged, and DhcpClient::confirm behind it: the renewal of RFC 2131 section 4.4.5 begun
    // now, not at T1 - "the client ... sends a DHCPREQUEST to the server that originally allocated the lease",
    // unicast, the address kept meanwhile.
    Client client;
    client.fullExchange(Reply{.lease = 120});
    check(client.bound(), "the client is bound");
    auto const leased = client.ip();

    // Nothing by itself, long before T1 (half of 120 s) ...
    client.transmitted = 0;
    client.lastFrame.clear();
    for(int i = 0; i < 10; ++i) { client.tick(std::chrono::milliseconds{500}); }
    check(client.lastSent().type != DHCPMessageType::request,
          "five seconds into a lease of 120 the client asks its server nothing");

    // ... and at once when told.
    client.stack.attachmentChanged(FuzzClock::now());
    client.tick(std::chrono::milliseconds{50});
    auto const sent = client.lastSent();
    check(sent.type == DHCPMessageType::request, "told to confirm, it sends a REQUEST");
    check(sent.destination == serverIp, "unicast to the server that granted the lease");
    check(client.ip() == leased, "and keeps its address meanwhile");
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = 120}, client.xid()));
    client.settle();
    auto const renewIn = std::chrono::duration_cast<std::chrono::seconds>(
      client.stack.dhcpClient.renewAt - FuzzClock::now());
    check(client.bound() && client.ip() == leased && renewIn.count() >= 55,
          "the acknowledgement leaves it bound, the next renewal half a lease away");

    // A client that has no lease yet is asking already: confirm changes nothing.
    Client asking;
    asking.stack.attachmentChanged(FuzzClock::now());
    asking.tick(std::chrono::milliseconds{50});
    check(!asking.bound() && asking.lastSent().type != DHCPMessageType::request,
          "before a lease, confirm sends no REQUEST");
}

void testAnExpiredLeaseReleasesTheAddress() {
    // RFC 2131 section 4.4.5: when the lease runs out with no renewal, stop
    // using the address. Keeping an address that is no longer ours means two
    // hosts answering for it.
    Client client;
    client.fullExchange(Reply{.lease = 60});
    check(client.bound(), "the client is bound");
    check(client.ip() != Ipv4Address{"0.0.0.0"}, "and holds an address");

    // Nobody answers the renewal, so the lease simply runs out.
    for(int i = 0; i < 600 && client.ip() != Ipv4Address{"0.0.0.0"}; ++i) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(client.ip() == Ipv4Address{"0.0.0.0"},
          "an expired lease releases the address rather than keeping it");
    check(!client.bound(), "and the client no longer reports itself bound");

    // And it goes looking again rather than sitting there.
    client.lastFrame.clear();
    for(int i = 0; i < 100 && !client.lastSent().type; ++i) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(client.lastSent().type == DHCPMessageType::discover,
          "it starts a fresh DISCOVER after releasing");
}

void testRestartMakesTheClientAskAgain() {
    // The documented failure: "changing the host's address without resetting
    // the client leaves the two disagreeing - the client still believes it is
    // bound and will not ask again until the lease expires, so the device sits
    // with no address for what can be hours."
    Client client;
    client.fullExchange(Reply{});
    check(client.bound(), "the client is bound");

    client.stack.dhcpClient.restart();
    check(!client.bound(), "restart() puts the client back to unbound");

    client.lastFrame.clear();
    for(int i = 0; i < 60 && !client.lastSent().type; ++i) {
        client.tick(std::chrono::milliseconds{200});
    }
    // RFC 2131 section 4.4.2, INIT-REBOOT: a client that held an address
    // asks for it BACK first, with one broadcast REQUEST; any server with the
    // binding confirms it in one round trip and the address stays stable
    // across a link blip. This test used to demand a DISCOVER here, which
    // described the client before INIT-REBOOT existed.
    check(client.lastSent().type == DHCPMessageType::request,
          "and it asks for its old address back at once (INIT-REBOOT), not hours later");
    check(client.lastSent().destination == Ipv4Address{"255.255.255.255"},
          "broadcast, to any server");

    // An ACK binds it again, after the probe (the address was ours a moment
    // ago, but the link may have changed - that is what a reboot means).
    Reply ack{};
    ack.type = DHCPMessageType::ack;
    client.deliver(dhcpReply(ack, client.xid()));
    client.settle();
    check(client.bound() && client.ip() == Reply{}.yourIp, "an ACK restores the lease");

    // And when nobody answers the INIT-REBOOT, it falls back to DISCOVER.
    client.stack.dhcpClient.restart();
    client.lastFrame.clear();
    for(int i = 0; i < 300 && client.lastSent().type != DHCPMessageType::discover; ++i) {
        client.tick(std::chrono::milliseconds{200});
    }
    check(client.lastSent().type == DHCPMessageType::discover,
          "an unanswered INIT-REBOOT falls back to DISCOVER");
}

void testANakSendsTheClientBackToInitAtOnce() {
    // RFC 2131 section 4.4.5: on a NAK the client MUST stop using the address
    // and return to INIT. A NAK used not to be parsed at all; the client kept
    // the address until its own lease timer ran out.
    Client client;
    client.fullExchange(Reply{});
    check(client.bound(), "bound");
    // Renewal time: the client unicasts a REQUEST; the server says no.
    client.tick(std::chrono::seconds{1800});
    client.tick(std::chrono::milliseconds{200});
    check(client.lastSent().type == DHCPMessageType::request, "a renewal REQUEST went out");
    Reply nak{};
    nak.type = DHCPMessageType::nak;
    client.deliver(dhcpReply(nak, client.xid()));
    check(!client.bound(), "a NAK unbinds the client at once");
    check(client.ip().isUnspecified(), "and the address is dropped, not kept until expiry");
    check(client.stack.host.stats.dhcpNaksReceived == 1, "and counted");
    client.lastFrame.clear();
    for(int i = 0; i < 60 && client.lastSent().type != DHCPMessageType::discover; ++i) {
        client.tick(std::chrono::milliseconds{200});
    }
    check(client.lastSent().type == DHCPMessageType::discover,
          "and a DISCOVER follows within seconds");
}

// Where the client put T1 and T2: counted from the REQUEST the lease answers (RFC 2131 section 4.4.5).
struct Timers {
    std::chrono::milliseconds t1;
    std::chrono::milliseconds t2;
};

Timers timersOf(Client const& client) {
    auto const& dhcp = client.stack.dhcpClient;
    return {
      std::chrono::duration_cast<std::chrono::milliseconds>(dhcp.renewAt - dhcp.requestedAt),
      std::chrono::duration_cast<std::chrono::milliseconds>(dhcp.rebindAt - dhcp.requestedAt)};
}

// The clients of the fuzz tests: one key each (Client), the same clock and the same exchange for every one, so
// that what differs between them is what the key draws.
constexpr std::uint64_t fleet = 32;

// What `reply` makes of T1 and T2 at every key of the fleet.
std::vector<Timers> timersOfTheFleet(Reply const& reply) {
    std::vector<Timers> out;
    for(std::uint64_t key = 1; key <= fleet; ++key) {
        Client client{key};
        client.fullExchange(reply);
        if(!client.bound()) { return {}; }
        out.push_back(timersOf(client));
    }
    return out;
}

// Every value inside [low, high], and the range used: one in its lowest quarter and one in its highest. A fuzz
// narrower than the range, or one moved within it, misses a quarter.
bool fillsTheRange(std::vector<std::chrono::milliseconds> const& values,
                   std::chrono::milliseconds                     low,
                   std::chrono::milliseconds                     high) {
    auto const quarter = (high - low) / 4;
    return !values.empty()
        && std::ranges::all_of(values, [&](auto v) { return v >= low && v <= high; })
        && std::ranges::any_of(values, [&](auto v) { return v < low + quarter; })
        && std::ranges::any_of(values, [&](auto v) { return v > high - quarter; });
}

std::vector<std::chrono::milliseconds> t1sOf(std::vector<Timers> const& timers) {
    std::vector<std::chrono::milliseconds> out;
    out.reserve(timers.size());
    for(auto const& t : timers) { out.push_back(t.t1); }
    return out;
}

std::vector<std::chrono::milliseconds> t2sOf(std::vector<Timers> const& timers) {
    std::vector<std::chrono::milliseconds> out;
    out.reserve(timers.size());
    for(auto const& t : timers) { out.push_back(t.t2); }
    return out;
}

void testTheServersT1AndT2AreHonoured() {
    // Options 58 and 59 were parsed and thrown away; renewal was hardcoded at lease/2. A server that says T1 = 0.8
    // * lease expects no traffic before then - and gets what it said to the millisecond, at every key: the fuzz of
    // RFC 2131 section 4.4.5 is the client's for the times it chooses, not for the server's.
    auto const both = timersOfTheFleet(Reply{.lease = 1000, .t1 = 800, .t2 = 900});
    check(both.size() == fleet
            && std::ranges::all_of(both,
                                   [](Timers const& t) {
                                       return t.t1 == std::chrono::seconds{800}
                                           && t.t2 == std::chrono::seconds{900};
                                   }),
          "T1 and T2 from the server (800 s, 900 s), exactly, at every key");

    // One of the two given: that one exactly, the other the client's (testTheDefaultTimersAreFuzzed).
    auto const t1Only
      = timersOfTheFleet(Reply{.lease = 1600, .t1 = 300, .withRebindingTime = false});
    check(
      t1Only.size() == fleet
        && std::ranges::all_of(t1Only,
                               [](Timers const& t) { return t.t1 == std::chrono::seconds{300}; }),
      "T1 alone from the server: taken exactly");
    check(fillsTheRange(t2sOf(t1Only), std::chrono::seconds{1300}, std::chrono::seconds{1400}),
          "  and T2 the client's, in 13/16 .. 7/8 of the lease");
    // A T2 just after the fixed T1 (half of 1600 s): taken at every key, whatever T1 drew - the server's value
    // is screened against the fixed one, not against a draw.
    auto const t2Only = timersOfTheFleet(Reply{.lease = 1600, .t2 = 810, .withRenewalTime = false});
    check(
      t2Only.size() == fleet
        && std::ranges::all_of(t2Only,
                               [](Timers const& t) { return t.t2 == std::chrono::seconds{810}; }),
      "T2 alone from the server, 10 s after half the lease: taken exactly at every key");
    check(fillsTheRange(t1sOf(t2Only), std::chrono::seconds{700}, std::chrono::seconds{800}),
          "  and T1 the client's, in 7/16 .. 1/2 of the lease");
    // One before the fixed T1 is not taken at any key - though about half of the draws put T1 before it.
    auto const early = timersOfTheFleet(Reply{.lease = 1600, .t2 = 760, .withRenewalTime = false});
    check(fillsTheRange(t2sOf(early), std::chrono::seconds{1300}, std::chrono::seconds{1400}),
          "T2 alone, before half the lease: the client's T2 at every key");
}

// RFC 2131 section 4.4.5: "Times T1 and T2 SHOULD be chosen with some random 'fuzz' around a fixed value, to
// avoid synchronization of client reacquisition." Where the server sends neither, each is drawn from the 1/16 of
// the lease below its fixed value: T1 in 7/16 .. 1/2, T2 in 13/16 .. 7/8 - for a lease of 1600 s 700 .. 800 s
// and 1300 .. 1400 s. Every key inside, the range used, the keys apart, T1 and T2 drawn apart. They were
// exactly 800 and 1400 s for every client: a fleet that bound in one instant renewed in one.
void testTheDefaultTimersAreFuzzed() {
    auto const timers = timersOfTheFleet(
      Reply{.lease = 1600, .withRenewalTime = false, .withRebindingTime = false});
    check(timers.size() == fleet, "every client of the fleet is bound");
    check(fillsTheRange(t1sOf(timers), std::chrono::seconds{700}, std::chrono::seconds{800}),
          "T1 in 7/16 .. 1/2 of the lease at every key, both ends of it used");
    check(fillsTheRange(t2sOf(timers), std::chrono::seconds{1300}, std::chrono::seconds{1400}),
          "T2 in 13/16 .. 7/8 of the lease at every key, both ends of it used");
    auto t1s = t1sOf(timers);
    std::ranges::sort(t1s);
    auto const distinct = t1s.size() - std::ranges::unique(t1s).size();
    check(distinct >= fleet - 2, "the keys draw apart: " + std::to_string(distinct) + " T1s of 32");
    check(std::ranges::any_of(timers,
                              [](Timers const& t) {
                                  return std::chrono::seconds{800} - t.t1
                                      != std::chrono::seconds{1400} - t.t2;
                              }),
          "T1 and T2 are drawn apart, not one fuzz for both");
    // The same shares of a lease of a day and of the longest one (2^32 - 1 s): the lease times the draw's 16 bits
    // passes 2^32 from a lease of about 18 hours on.
    for(std::uint32_t const lease : {86'400U, 0xFFFF'FFFFU}) {
        auto const shares = timersOfTheFleet(
          Reply{.lease = lease, .withRenewalTime = false, .withRebindingTime = false});
        std::chrono::milliseconds const whole = std::chrono::seconds{lease};
        check(shares.size() == fleet && fillsTheRange(t1sOf(shares), whole * 7 / 16, whole / 2)
                && fillsTheRange(t2sOf(shares), whole * 13 / 16, whole * 7 / 8),
              "a lease of " + std::to_string(lease) + " s: T1 and T2 in their shares at every key");
    }

    // Two leases of one client draw apart too: the draw is over the time of the REQUEST. The renewal at T1 is
    // answered with the same terms.
    Reply const bare{.lease = 1600, .withRenewalTime = false, .withRebindingTime = false};
    Client      client;
    client.fullExchange(bare);
    auto const first = timersOf(client);
    auto const asked = client.stack.dhcpClient.requestedAt;
    while(client.stack.dhcpClient.requestedAt == asked
          && FuzzClock::now() - asked < std::chrono::seconds{900})
    {
        client.tick(std::chrono::seconds{1});
    }
    Reply renewed = bare;
    renewed.type  = DHCPMessageType::ack;
    client.deliver(dhcpReply(renewed, client.xid()));
    auto const second = timersOf(client);
    check(client.stack.dhcpClient.requestedAt != asked && client.bound()
            && second.t1 >= std::chrono::seconds{700} && second.t1 <= std::chrono::seconds{800}
            && second.t1 != first.t1 && second.t2 != first.t2,
          "a renewed lease draws its own T1 and T2 (" + std::to_string(first.t1.count()) + " then "
            + std::to_string(second.t1.count()) + " ms)");
}

// T1 < T2 < the lease's end, whatever the server sent, and a T2 the client draws at least 1/16 of the lease after
// a server's T1 - and the first retransmission's wait (RFC 2131 section 4.1: 4 s +1), where that is longer: from
// (T1 + the margin, 7/8] of the lease. A lease of 1600 s: 1/16 is 100 s, 13/16 1300 s, 7/8 1400 s.
// The range was 1300 .. 1400 s whatever T1 was, a T2 at or before T1 moved: one a millisecond after it kept.

// Every key's T2 inside (low, high], the range used (a quarter at each end), and T1 the server's.
bool drawsT2Within(std::vector<Timers> const& timers,
                   std::chrono::seconds       t1,
                   std::chrono::milliseconds  low,
                   std::chrono::milliseconds  high) {
    auto const quarter = (high - low) / 4;
    return timers.size() == fleet
        && std::ranges::all_of(
             timers,
             [&](Timers const& t) { return t.t1 == t1 && t.t2 > low && t.t2 <= high; })
        && std::ranges::any_of(timers, [&](Timers const& t) { return t.t2 <= low + quarter; })
        && std::ranges::any_of(timers, [&](Timers const& t) { return t.t2 > high - quarter; });
}

// Every key's T1 the server's and T2 at `t2`.
bool putsT2At(std::vector<Timers> const& timers,
              std::chrono::seconds       t1,
              std::chrono::milliseconds  t2) {
    return timers.size() == fleet
        && std::ranges::all_of(timers, [&](Timers const& t) { return t.t1 == t1 && t.t2 == t2; });
}

void testATimerTheServerSetsLateKeepsT2AfterT1() {
    using std::chrono::seconds;
    auto const late = [](std::uint32_t t1) {
        return timersOfTheFleet(Reply{.lease = 1600, .t1 = t1, .withRebindingTime = false});
    };
    // Up to 3/4 the margin is inside the range: the whole 1/16 below 7/8, none of it widened downwards.
    check(drawsT2Within(late(1150), seconds{1150}, seconds{1300}, seconds{1400}),
          "T1 at 1150 s: T2 in (1300, 1400] s at every key, both ends used");
    check(drawsT2Within(late(1200), seconds{1200}, seconds{1300}, seconds{1400}),
          "T1 at 1200 s: T2 in (1300, 1400] s at every key, both ends used");
    // Past 3/4 the range begins 100 s after T1: narrower, every key above it, the narrower range used.
    check(drawsT2Within(late(1250), seconds{1250}, seconds{1350}, seconds{1400}),
          "T1 at 1250 s: T2 in (1350, 1400] s at every key, both ends used");
    check(drawsT2Within(late(1299), seconds{1299}, seconds{1399}, seconds{1400}),
          "T1 at 1299 s: T2 in (1399, 1400] s at every key, both ends used");
    // At 13/16 nothing is left: T2 three quarters of the way from T1 to the end, as 0.875 is from 0.5.
    check(putsT2At(late(1300), seconds{1300}, seconds{1525}),
          "T1 at 1300 s: T2 at 1525 s at every key, three quarters of the time left");
    check(putsT2At(late(1350), seconds{1350}, std::chrono::milliseconds{1'537'500}),
          "T1 at 1350 s, inside 13/16 .. 7/8: T2 at 1537.5 s at every key");
    check(putsT2At(late(1520), seconds{1520}, seconds{1580}),
          "T1 at 1520 s of 1600: T2 at 1580 s at every key");
    // The same shares of a lease of a day: T1 at 0.8 of it, T2 in (0.8625, 0.875].
    std::chrono::milliseconds const day = seconds{86'400};
    check(drawsT2Within(
            timersOfTheFleet(Reply{.lease = 86'400, .t1 = 69'120, .withRebindingTime = false}),
            seconds{69'120},
            day * 69 / 80,
            day * 7 / 8),
          "a lease of a day, T1 at 0.8 of it: T2 in (0.8625, 0.875] of it, both ends used");
}

// Three quarters of the time left is under 1/16 of the lease from a T1 past 11/12 on (1466.7 s of 1600), and under
// the 5 s of the first retransmission when less than 6 2/3 s are left. T2 lies the 1/16 after T1 while the
// rebinding keeps those 5 s of its own, the 5 s while it keeps a second; after that three quarters again.
void testT2KeepsItsMarginAfterAServersT1NearTheEnd() {
    using std::chrono::milliseconds;
    using std::chrono::seconds;

    struct Case {
        std::uint32_t lease;
        std::uint32_t t1;
        milliseconds  t2;
        char const*   why;
    };

    for(auto const& c :
        {
          Case{1600, 1466, milliseconds{1'566'500},                     "three quarters are 100.5 s, over 1/16"},
          Case{1600, 1467,           seconds{1567},                      "three quarters are 99.75 s: the 1/16"},
          Case{1600, 1480,           seconds{1580},                                                  "the 1/16"},
          Case{1600, 1495,           seconds{1595},                       "the 1/16, and 5 s for the rebinding"},
          Case{1600, 1496,           seconds{1574},                   "not 5 s beside the 1/16: three quarters"},
          Case{1600, 1593, milliseconds{1'598'250},                                 "three quarters are 5.25 s"},
          Case{1600, 1594,           seconds{1599},            "three quarters are 4.5 s: the first wait's 5 s"},
          Case{1600, 1595, milliseconds{1'598'750},                           "no room for 5 s: three quarters"},
          Case{1600, 1599, milliseconds{1'599'750},                           "the last second: three quarters"},
          Case{  60,   48,             seconds{57}, "4.5 s before 7/8, over 1/16 and under 5 s: three quarters"},
          Case{  60,   54,             seconds{59},                                      "the first wait's 5 s"},
          Case{   8,    3,              seconds{7},       "no room for 5 s, three quarters are 6.75 s: the 7/8"},
    })
    {
        check(putsT2At(
                timersOfTheFleet(Reply{.lease = c.lease, .t1 = c.t1, .withRebindingTime = false}),
                seconds{c.t1},
                c.t2),
              "a lease of " + std::to_string(c.lease) + " s, T1 at " + std::to_string(c.t1)
                + " s: T2 at " + std::to_string(c.t2.count()) + " ms at every key (" + c.why + ")");
    }

    // Under a lease of 80 s the 5 s are the longer margin, and narrow the range: at 60 s 7/8 is 52.5 s, 1/16 3.75 s.
    check(drawsT2Within(timersOfTheFleet(Reply{.lease = 60, .t1 = 47, .withRebindingTime = false}),
                        seconds{47},
                        seconds{52},
                        milliseconds{52'500}),
          "a lease of 60 s, T1 at 47 s: T2 in (52, 52.5] s at every key, both ends used");
    check(drawsT2Within(timersOfTheFleet(Reply{.lease = 80, .t1 = 64, .withRebindingTime = false}),
                        seconds{64},
                        seconds{69},
                        seconds{70}),
          "a lease of 80 s, T1 at 64 s: T2 in (69, 70] s, 1/16 of it and the first wait being one");

    // What the server sends and is sane stands, however close to its T1.
    check(putsT2At(timersOfTheFleet(Reply{.lease = 1600, .t1 = 1480, .t2 = 1481}),
                   seconds{1480},
                   seconds{1481}),
          "T2 from the server a second after its T1: taken exactly at every key");
    check(putsT2At(timersOfTheFleet(Reply{.lease = 1600, .t1 = 1480, .t2 = 1599}),
                   seconds{1480},
                   seconds{1599}),
          "T2 from the server a second before the lease's end: taken exactly at every key");
    // One that is not - at the lease's end, or at T1 - is the client's to pick, and gets the margin.
    for(std::uint32_t const t2 : {1600U, 1480U}) {
        check(putsT2At(timersOfTheFleet(Reply{.lease = 1600, .t1 = 1480, .t2 = t2}),
                       seconds{1480},
                       seconds{1580}),
              "T1 at 1480 s, T2 at " + std::to_string(t2)
                + " s of 1600: not taken, T2 at 1580 s at every key");
    }
}

// The same over every lease to two minutes and every T1 a server can name, 0 for none: T1 < T2 < the end; T2 the
// first wait after T1 where a second is left behind it, the margin (the longer of that wait and 1/16 of the lease)
// where the first wait is; at most 7/8 where the margin fits before that; three quarters of the way, or 7/8 where that
// is later, where nothing fits; a server's T2 a second after its T1 as sent.
void testT2KeepsItsMarginInEveryShortLease() {
    using std::chrono::milliseconds;
    using std::chrono::seconds;
    constexpr milliseconds firstWait = seconds{5};
    Client                 client;
    client.fullExchange(Reply{});
    auto&         dhcp = client.stack.dhcpClient;
    std::size_t   notTaken{0};
    std::size_t   unordered{0};
    std::size_t   tooSoon{0};
    std::size_t   underTheMargin{0};
    std::size_t   pastTheUsual{0};
    std::size_t   notThreeQuarters{0};
    std::size_t   serverIgnored{0};
    std::size_t   leases{0};
    std::uint32_t t1{0};
    // The ACK of a renewal asked for this instant.
    auto const acknowledged = [&](std::uint32_t lease, std::uint32_t t2) {
        dhcp.state       = std::remove_cvref_t<decltype(dhcp)>::State::renewing;
        dhcp.requestedAt = FuzzClock::now();
        auto frame       = dhcpReply(Reply{.type              = DHCPMessageType::ack,
                                           .lease             = lease,
                                           .t1                = t1,
                                           .t2                = t2,
                                           .withRenewalTime   = t1 != 0,
                                           .withRebindingTime = t2 != 0},
                                     client.xid());
        client.stack.onFrame(frame, FuzzClock::now());
        client.tick(std::chrono::milliseconds{0});
        if(dhcp.state != std::remove_cvref_t<decltype(dhcp)>::State::bound) { ++notTaken; }
        return timersOf(client);
    };
    for(std::uint32_t lease = 1; lease <= 120; ++lease) {
        for(t1 = 0; t1 < lease; ++t1) {
            ++leases;
            milliseconds const end    = seconds{lease};
            milliseconds const margin = std::max(end / 16, firstWait);
            auto const         timers = acknowledged(lease, 0);
            auto const         left   = end - timers.t1;
            auto const         gap    = timers.t2 - timers.t1;
            if(gap <= milliseconds{0} || timers.t2 >= end) { ++unordered; }
            if(left >= firstWait + seconds{1} && gap < firstWait) { ++tooSoon; }
            if(left >= margin + firstWait && gap < margin) { ++underTheMargin; }
            if(timers.t1 + margin < end * 7 / 8 && timers.t2 > end * 7 / 8) { ++pastTheUsual; }
            if(left < firstWait + seconds{1} && timers.t1 + margin >= end * 7 / 8
               && timers.t2 != std::max(end * 7 / 8, end - left / 4))
            {
                ++notThreeQuarters;
            }
            if(t1 != 0 && t1 + 1 < lease
               && acknowledged(lease, t1 + 1).t2 != milliseconds{seconds{t1 + 1}})
            {
                ++serverIgnored;
            }
        }
    }
    auto const none = [&](std::size_t count, std::string const& what) {
        check(count == 0,
              what + " (" + std::to_string(count) + " of " + std::to_string(leases) + " not)");
    };
    none(notTaken, "every lease to 120 s, every T1: the ACK is taken");
    none(unordered, "every lease to 120 s, every T1: T1 < T2 < the end");
    none(tooSoon, "  T2 the first wait's 5 s after T1 where the lease has 6 s left");
    none(underTheMargin, "  T2 the margin after T1 where 5 s are left behind it");
    none(pastTheUsual, "  T2 at 7/8 at the latest where the margin fits before it");
    none(notThreeQuarters,
         "  T2 three quarters of the way from T1 to the end, or 7/8, where 5 s do not fit");
    none(serverIgnored, "  the server's T2 a second after its T1 as sent");
}

// What the margin is for: a lost first copy of the renewal is sent again, to the server that has the lease, before
// the rebinding is broadcast - at every key's draw of the first wait (4 s +-1). T2 was 3.75 .. 4.5 s after T1.
void testTheRenewalIsSentTwiceBeforeAShortLeaseRebinds() {
    for(std::uint32_t const t1 : {47U, 48U, 54U}) {
        std::size_t twice{0};
        for(std::uint64_t key = 1; key <= fleet; ++key) {
            Client client{key};
            client.fullExchange(Reply{.lease = 60, .t1 = t1, .withRebindingTime = false});
            auto const asked = client.stack.dhcpClient.requestedAt;
            client.dhcpSent.clear();
            std::size_t unicast{0};
            bool        rebinding{false};
            while(FuzzClock::now() - asked < std::chrono::milliseconds{59'900}) {
                client.tick(std::chrono::milliseconds{10});
            }
            for(auto const& m : client.dhcpSent) {
                if(m.type != DHCPMessageType::request) { continue; }
                Ipv4Address to{};
                std::copy_n(m.frame.begin() + 14 + 16, 4, to.octets.begin());
                rebinding = rebinding || to == broadcast;
                if(!rebinding) { ++unicast; }
            }
            if(unicast >= 2 && rebinding) { ++twice; }
        }
        check(twice == fleet,
              "a lease of 60 s, T1 at " + std::to_string(t1)
                + " s: the renewal is sent twice before the rebinding at every key ("
                + std::to_string(twice) + " of 32)");
    }
}

// The traffic follows the draw: each client's renewal leaves at its own T1 - unicast, the first copy of the
// exchange, the lease of its answer counted from it - and, unanswered, its rebinding at its own T2. A lease of
// 160 s: T1 in 70 .. 80 s, T2 in 130 .. 140 s.
void testEachClientRenewsAndRebindsAtItsOwnTimes() {
    std::vector<std::chrono::milliseconds> renewals;
    for(std::uint64_t key = 1; key <= 4; ++key) {
        Client client{key};
        client.fullExchange(
          Reply{.lease = 160, .withRenewalTime = false, .withRebindingTime = false});
        auto const asked  = client.stack.dhcpClient.requestedAt;
        auto const timers = timersOf(client);
        auto const from   = client.dhcpSent.size();
        while(FuzzClock::now() - asked < std::chrono::seconds{150}) {
            client.tick(std::chrono::milliseconds{100});
        }
        std::optional<std::chrono::milliseconds> renewal;
        std::optional<std::chrono::milliseconds> rebinding;
        for(std::size_t i = from; i < client.dhcpSent.size(); ++i) {
            auto const& m = client.dhcpSent[i];
            if(m.type != DHCPMessageType::request) { continue; }
            Ipv4Address to{};
            std::copy_n(m.frame.begin() + 14 + 16, 4, to.octets.begin());
            auto const at = std::chrono::duration_cast<std::chrono::milliseconds>(m.at - asked);
            if(to == serverIp && !renewal) { renewal = at; }
            if(to == broadcast && !rebinding) { rebinding = at; }
        }
        auto const within
          = [](std::optional<std::chrono::milliseconds> at, std::chrono::milliseconds due) {
                return at && *at >= due && *at < due + std::chrono::milliseconds{100};
            };
        check(within(renewal, timers.t1) && timers.t1 >= std::chrono::seconds{70}
                && timers.t1 <= std::chrono::seconds{80},
              "key " + std::to_string(key) + ": the renewal is unicast at its T1 ("
                + std::to_string(timers.t1.count()) + " ms)");
        check(within(rebinding, timers.t2) && timers.t2 >= std::chrono::seconds{130}
                && timers.t2 <= std::chrono::seconds{140},
              "  the rebinding broadcast at its T2 (" + std::to_string(timers.t2.count()) + " ms)");
        if(renewal) { renewals.push_back(*renewal); }
    }
    std::ranges::sort(renewals);
    check(renewals.size() == 4 && std::ranges::unique(renewals).empty(),
          "four clients bound in one instant renew at four times");
}

void testAnUnansweredRenewalRebindsByBroadcastAtT2() {
    // RFC 2131 section 4.4.5: renew by unicast to the granting server until
    // T2, then broadcast a REQUEST to any server. There was no REBINDING at
    // all: the granting server going away sent the client straight back to
    // DISCOVER and a new address.
    Client client;
    Reply  reply{};
    reply.lease = 1000;
    reply.t1    = 100;
    reply.t2    = 200;
    client.fullExchange(reply);
    auto const address = client.ip();
    client.tick(std::chrono::seconds{100});
    client.tick(std::chrono::milliseconds{200});
    check(client.lastSent().type == DHCPMessageType::request
            && client.lastSent().destination == serverIp,
          "at T1 a REQUEST is unicast to the granting server");
    // Nobody answers. Walk to just past T2.
    std::size_t broadcastRequests = 0;
    for(int i = 0; i < 120; ++i) {
        client.lastFrame.clear();
        client.tick(std::chrono::seconds{1});
        auto const sent = client.lastSent();
        if(sent.type == DHCPMessageType::request
           && sent.destination == Ipv4Address{"255.255.255.255"})
        {
            ++broadcastRequests;
        }
    }
    check(broadcastRequests > 0, "after T2 the REQUEST is broadcast to any server (REBINDING)");
    check(client.bound() && client.ip() == address,
          "and the address is kept while the lease is still valid");
    // A stranger's ACK is accepted while rebinding (that is the point of it).
    Reply other{};
    other.type  = DHCPMessageType::ack;
    other.lease = 1000;
    client.deliver(dhcpReply(other, client.xid()));
    check(client.bound() && client.ip() == address, "an ACK from any server extends the lease");
}

void testAnAddressInUseOnTheLinkIsDeclined() {
    // RFC 5227 section 2.1 / RFC 2131 section 4.4.1: probe the offered
    // address with ARP before committing; if somebody answers, DECLINE it and
    // start over. The client used to adopt whatever it was given.
    Client client;
    Reply  reply{};
    reply.type = DHCPMessageType::offer;
    client.deliver(dhcpReply(reply, client.xid()));
    reply.type = DHCPMessageType::ack;
    client.lastFrame.clear();
    client.deliver(dhcpReply(reply, client.xid()));
    check(!client.bound(), "after the ACK the client is not yet bound");
    check(client.ip().isUnspecified(), "and has not taken the address");
    // What went out: an ARP probe (sender 0.0.0.0) for the offered address.
    auto const& f = client.lastFrame;
    bool const  probe
      = f.size() >= 42 && loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 12) == 0x0806
     && std::ranges::all_of(std::span{f}.subspan(28, 4),
                            [](std::byte b) { return b == std::byte{0}; })
     && std::equal(reply.yourIp.octets.begin(), reply.yourIp.octets.end(), f.begin() + 38);
    check(probe, "an ARP probe for the offered address went out, sender 0.0.0.0");

    // Somebody replies for it.
    std::vector<std::byte> arp(42, std::byte{0});
    std::ranges::fill(std::span{arp}.first(6), std::byte{0xff});
    MacAddress const squatter{"02:00:00:00:00:77"};
    std::ranges::copy(squatter.octets, arp.begin() + 6);
    storeBigEndian<std::uint16_t>(arp, 12, 0x0806);
    storeBigEndian<std::uint16_t>(arp, 14, 1);
    storeBigEndian<std::uint16_t>(arp, 16, 0x0800);
    arp[18] = std::byte{6};
    arp[19] = std::byte{4};
    storeBigEndian<std::uint16_t>(arp, 20, 2);   // reply
    std::ranges::copy(squatter.octets, arp.begin() + 22);
    std::ranges::copy(reply.yourIp.octets, arp.begin() + 28);
    std::ranges::copy(client.stack.host.mac.octets, arp.begin() + 32);
    client.lastFrame.clear();
    client.stack.onFrame(std::span<std::byte>{arp}, FuzzClock::now());
    client.tick(std::chrono::milliseconds{50});
    check(client.lastSent().type == DHCPMessageType::decline,
          "a reply for it draws a DECLINE to the server");
    check(client.ip().isUnspecified() && !client.bound(), "the address is never used");
    check(client.stack.host.stats.dhcpDeclinesSent == 1, "and counted");
    // And the next DISCOVER waits the RFC's ten seconds.
    client.lastFrame.clear();
    client.tick(std::chrono::seconds{5});
    check(!client.lastSent().type, "no DISCOVER within five seconds of the DECLINE");
    for(int i = 0; i < 40 && client.lastSent().type != DHCPMessageType::discover; ++i) {
        client.tick(std::chrono::milliseconds{500});
    }
    check(client.lastSent().type == DHCPMessageType::discover, "but one follows after the pause");
}

void testANewLeaseIsAnnouncedAndAStrangerCannotAckIt() {
    Client client;
    Reply  reply{};
    reply.type = DHCPMessageType::offer;
    client.deliver(dhcpReply(reply, client.xid()));
    // An ACK claiming to come from a different server than the one we
    // REQUESTed from (option 54 mismatch) is ignored.
    reply.type  = DHCPMessageType::ack;
    auto forged = dhcpReply(reply, client.xid());
    // Option 54 is the second option in the reply builder; patch its value.
    auto const opts = 14 + 20 + 8 + 240;
    // 53: [53][1][type] then 54: [54][4][ip]
    forged[opts + 3 + 2 + 3] = std::byte{99};
    // The patch breaks the datagram's checksum, and a datagram with a bad checksum never reaches the client:
    // for that reason alone this check used to pass, whatever the client did with a stranger's ACK. Without a
    // checksum (RFC 768: zero) it arrives - and the client's own count says it was the client that refused it.
    storeBigEndian<std::uint16_t>(forged, 14 + 20 + 6, 0);
    client.deliver(forged);
    client.settle();
    check(!client.bound() && client.stack.host.stats.dhcpRepliesRejected == 1,
          "an ACK naming a server we did not ask is ignored - by the client, which counts it");

    client.deliver(dhcpReply(reply, client.xid()));
    client.lastFrame.clear();
    client.settle();
    check(client.bound(), "the real server's ACK binds");
    // RFC 5227 section 2.3: the new address is announced (gratuitous ARP).
    auto const& f = client.lastFrame;
    bool const  announced
      = f.size() >= 42 && loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 12) == 0x0806
     && std::equal(reply.yourIp.octets.begin(), reply.yourIp.octets.end(), f.begin() + 28)
     && std::equal(reply.yourIp.octets.begin(), reply.yourIp.octets.end(), f.begin() + 38);
    check(announced, "and announced with a gratuitous ARP");
}

// RFC 5227 section 2.3: "ANNOUNCE_NUM ARP Announcements, spaced ANNOUNCE_INTERVAL seconds apart", 2 and 2 seconds by
// section 1.1 - of a lease as of any other address, and never for an address that went in between.
void testANewLeaseIsAnnouncedTwice() {
    constexpr std::chrono::milliseconds step{50};
    auto const                          run = [&](Client& client, std::chrono::milliseconds time) {
        for(; time.count() > 0; time -= step) { client.tick(step); }
    };
    auto const apart = [](Client const& client, std::size_t first) {
        return client.announcedAt[first + 1] - client.announcedAt[first];
    };
    Client client;
    client.fullExchange(Reply{});
    run(client, std::chrono::seconds{15});
    check(client.bound() && client.announcedAt.size() == 2
            && apart(client, 0) >= std::chrono::seconds{2}
            && apart(client, 0) <= std::chrono::seconds{2} + step,
          "a new lease is announced twice, two seconds apart, and no more");

    // The link goes between the two, and the next one brings another lease.
    Client moved;
    moved.fullExchange(Reply{});
    check(moved.announcedAt.size() == 1, "precondition: the first is out, the second to come");
    moved.stack.onLinkLost(FuzzClock::now());
    run(moved, std::chrono::seconds{5});
    check(moved.announcedAt.size() == 1, "a link that goes takes the second one with it");
    for(int i = 0; i < 1200 && moved.lastSent().type != DHCPMessageType::discover; ++i) {
        moved.tick(step);
    }
    moved.fullExchange(Reply{.yourIp = Ipv4Address{"192.0.2.78"}});
    run(moved, std::chrono::seconds{15});
    check(moved.bound() && moved.announcedAt.size() == 3
            && apart(moved, 1) >= std::chrono::seconds{2}
            && apart(moved, 1) <= std::chrono::seconds{2} + step,
          "the next link's lease gets two of its own");

    // The lease is withdrawn between the two.
    Client gone;
    gone.fullExchange(Reply{});
    gone.stack.dhcpClient.restart();
    run(gone, std::chrono::seconds{3});
    check(gone.ip().isUnspecified() && gone.announcedAt.size() == 1,
          "an address that went is not announced again");
}

// What the client does not take, it counts: a network whose address server is not believed looks, from outside,
// like one without an address server.
void testRepliesAndLeasesThatAreNotTakenAreCounted() {
    {
        // RFC 2131 section 4.1: "DHCP messages from a server to a client are sent to the 'DHCP client' port
        // (68)" from the server port, 67. One from another port is somebody else. (IPv4 lets a datagram go
        // without a checksum, RFC 768: zero - so the frame can be patched.)
        Client client;
        auto   frame = dhcpReply(Reply{}, client.xid());
        storeBigEndian<std::uint16_t>(frame, 14 + 20 + 0, 1067);
        storeBigEndian<std::uint16_t>(frame, 14 + 20 + 6, 0);
        client.deliver(frame);
        client.settle();
        check(client.stack.host.stats.dhcpRepliesRejected == 1 && !client.bound(),
              "an offer that is not from port 67: rejected, counted");
    }
    {
        // The acknowledgement of a server that was not asked (option 54, RFC 2131 section 4.4.1).
        Client client;
        Reply  reply{};
        client.deliver(dhcpReply(reply, client.xid()));
        reply.type                  = DHCPMessageType::ack;
        auto       forged           = dhcpReply(reply, client.xid());
        auto const options          = 14 + 20 + 8 + 240;
        forged[options + 3 + 2 + 3] = std::byte{99};
        storeBigEndian<std::uint16_t>(forged, 14 + 20 + 6, 0);
        client.deliver(forged);
        client.settle();
        check(client.stack.host.stats.dhcpRepliesRejected == 1 && !client.bound(),
              "an acknowledgement from a server that was not asked: rejected, counted");
        check(client.stack.host.stats.dhcpLeasesRefused == 0, "and no lease was refused for it");
    }
    {
        // An acknowledgement without a subnet mask: not a configuration (the client binds none of it).
        Client client;
        Reply  reply{};
        client.deliver(dhcpReply(reply, client.xid()));
        reply.type     = DHCPMessageType::ack;
        reply.withMask = false;
        client.deliver(dhcpReply(reply, client.xid()));
        client.settle();
        check(client.stack.host.stats.dhcpLeasesRefused == 1 && !client.bound()
                && client.stack.host.stats.dhcpRepliesRejected == 0,
              "an acknowledgement without a subnet mask: the lease is refused, counted");
    }
    {
        // And the acknowledgement itself from a port that is not a server's - the same rule as for the offer,
        // at the other place it is asked.
        Client client;
        Reply  reply{};
        client.deliver(dhcpReply(reply, client.xid()));
        reply.type = DHCPMessageType::ack;
        auto frame = dhcpReply(reply, client.xid());
        storeBigEndian<std::uint16_t>(frame, 14 + 20 + 0, 1067);
        storeBigEndian<std::uint16_t>(frame, 14 + 20 + 6, 0);
        client.deliver(frame);
        client.settle();
        check(client.stack.host.stats.dhcpRepliesRejected == 1 && !client.bound(),
              "an acknowledgement that is not from port 67: rejected, counted");
    }
}

// The router option is one a server MAY send (RFC 2131 section 4.3.1, table 3: "All others"), and one on a network that
// leads nowhere leaves it out. Such an ACK used to be refused, and the client went round through DISCOVER for ever.
void testALeaseWithoutARouterIsTaken() {
    Ipv4Address const none{};
    Ipv4Address const far{"198.51.100.7"};
    for(bool const named : {false, true}) {
        std::string const what
          = named ? "a lease that names the router 0.0.0.0: " : "a lease without a router: ";
        Client client;
        client.fullExchange(Reply{.router = none, .withRoute = named});
        check(client.bound() && client.ip() == Ipv4Address{"192.0.2.77"}
                && client.stack.host.gateway == none
                && client.stack.host.stats.dhcpLeasesRefused == 0,
              what + "it is taken, with no gateway");

        std::array<std::byte, 8> const data{};
        auto                           socket  = client.stack.openUdp(5000, PortClass::service);
        auto const                     noRoute = client.stack.host.stats.ipNoRoute;
        bool const                     left
          = ok(socket.sendTo(UdpEndpoint{IpAddr{far}, 9}, std::span<std::byte const>{data}));
        for(int i = 0; i < 20; ++i) { client.tick(std::chrono::milliseconds{200}); }
        check(!left && client.stack.host.stats.ipNoRoute == noRoute + 1
                && client.discardFrom.empty() && client.askedForNobody == 0,
              what + "a datagram off the link is refused and counted, nobody is asked for 0.0.0.0");
        check(ok(socket.sendTo(UdpEndpoint{IpAddr{serverIp}, 9}, std::span<std::byte const>{data}))
                && client.discardFrom.size() == 1,
              what + "one on the link leaves");
    }
}

// The gateway is the present lease's: not one that a lease before it named.
void testALeaseWithoutARouterClearsTheGatewayBefore() {
    Ipv4Address const none{};
    Ipv4Address const router{"192.0.2.1"};
    Client            client;
    auto const        renew = [&](bool withRoute) {
        auto const renewals = client.dhcpSent.size();
        for(int i = 0; i < 4000 && client.dhcpSent.size() == renewals; ++i) {
            client.tick(std::chrono::seconds{1});
        }
        client.deliver(
          dhcpReply(Reply{.type = DHCPMessageType::ack, .withRoute = withRoute}, client.xid()));
    };
    client.fullExchange(Reply{});
    check(client.stack.host.gateway == router, "a lease with a router");
    renew(false);
    check(client.bound() && client.stack.host.stats.dhcpLeasesAcquired == 2
            && client.stack.host.gateway == none,
          "its renewal names none: the gateway is gone");
    renew(true);
    check(client.stack.host.stats.dhcpLeasesAcquired == 3 && client.stack.host.gateway == router,
          "the next one names it again");
    client.stack.dhcpClient.restart();
    for(int i = 0; i < 20; ++i) { client.tick(std::chrono::milliseconds{200}); }
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::nak}, client.xid()));
    for(int i = 0; i < 20; ++i) { client.tick(std::chrono::seconds{1}); }
    client.fullExchange(Reply{.withRoute = false});
    check(client.bound() && client.stack.host.gateway == none, "a new lease without one: gone");
}

void testAnUnansweredDiscoverBacksOffRatherThanFlooding() {
    // Without a backoff a device that cannot reach a server retransmits as fast
    // as the poll loop runs, which on a quiet link is a broadcast storm of one.
    Client      client;   // nothing ever answers this one
    std::size_t discovers = 0;
    for(int i = 0; i < 40; ++i) {
        client.lastFrame.clear();
        client.tick(std::chrono::milliseconds{250});
        if(client.lastSent().type == DHCPMessageType::discover) { ++discovers; }
    }
    check(discovers >= 1, "an unanswered client keeps discovering");
    check(discovers < 40,
          "but backs off rather than sending on every poll (sent " + std::to_string(discovers)
            + " in 40 polls)");
}

void testRetransmissionsFollowRfc2131() {
    // RFC 2131 section 4.1: the wait for an answer IS the retransmission delay - 4 s +-1 s
    // before the first resend, then 8, 16, 32. The client used to wait a whole interval more
    // after each timeout, so its DISCOVERs went out 8, 16, 32 s apart and one lost OFFER cost
    // twice what the RFC allows.
    Client     client;   // its first DISCOVER went out while it was built: 1.6 s of ticks
    auto const resetAt = FuzzClock::now() - std::chrono::milliseconds{1600};
    std::vector<FuzzClock::time_point> sent;
    for(int i = 0; i < 700 && sent.size() < 4; ++i) {   // 70 s in 100 ms polls
        client.lastFrame.clear();
        client.tick(std::chrono::milliseconds{100});
        if(client.lastSent().type == DHCPMessageType::discover) {
            sent.push_back(FuzzClock::now());
        }
    }
    auto const secs
      = [](FuzzClock::duration d) { return std::chrono::duration<double>(d).count(); };
    check(sent.size() == 4, "an unanswered client resends its DISCOVER four times within 70 s");
    if(sent.size() == 4) {
        check(secs(sent[0] - resetAt) <= 1.6 + 5.1,
              "the first resend 4 s +-1 after the first DISCOVER");
        check(secs(sent[1] - sent[0]) >= 6.9 && secs(sent[1] - sent[0]) <= 9.1,
              "the next 8 s +-1 later");
        check(secs(sent[2] - sent[1]) >= 14.9 && secs(sent[2] - sent[1]) <= 17.1, "then 16 s +-1");
        check(secs(sent[3] - sent[2]) >= 30.9 && secs(sent[3] - sent[2]) <= 33.1, "then 32 s +-1");
    }
}

void testAReplyWithTheWrongTransactionIdIsIgnored() {
    // The only thing tying a reply to our request.
    Client client;
    auto   reply = Reply{.type = DHCPMessageType::offer};
    client.deliver(dhcpReply(reply, client.xid() ^ 0xffffffffU));
    reply.type = DHCPMessageType::ack;
    client.deliver(dhcpReply(reply, client.xid() ^ 0xffffffffU));
    check(!client.bound(), "a reply carrying someone else's transaction id is ignored");
}

// How many DHCP messages of `type` went out since `since`.
std::size_t sentSince(Client const&         client,
                      DHCPMessageType       type,
                      FuzzClock::time_point since) {
    return static_cast<std::size_t>(
      std::ranges::count_if(client.dhcpSent, [&](Client::Message const& m) {
          return m.type == type && m.at >= since;
      }));
}

void testAZeroLeaseIsRefused() {
    // RFC 2131 section 4.4.5: the lease expires at the time the REQUEST was
    // sent plus the duration in the ACK, and once it has expired the client
    // "MUST immediately stop any other network processing". A lease of 0 has
    // expired when it arrives. It used to be taken as an hour - every lease
    // under a minute was - because 0 had put the renewal at `now`, a DISCOVER
    // every tick. Now the ACK is refused like one without an address, and the
    // client asks again on its ordinary back-off: the REQUEST's copies, as for
    // an ACK that never came (RFC 2131 section 3.1, step 5), then DISCOVER.
    Client     client;
    auto const refusedBefore = client.stack.host.stats.dhcpLeasesRefused;
    client.fullExchange(Reply{.lease = 0});
    check(!client.bound(), "an acknowledgement of a lease of 0 seconds binds nothing");
    check(client.ip() == Ipv4Address{"0.0.0.0"}, "and no address is taken");
    check(client.announcements == 0, "nor announced");
    check(client.stack.host.stats.dhcpLeasesRefused == refusedBefore + 1,
          "the lease is counted as refused");

    auto const refusedAt = FuzzClock::now();
    for(int i = 0; i < 50; ++i) { client.tick(std::chrono::seconds{1}); }
    auto const copies    = sentSince(client, DHCPMessageType::request, refusedAt);
    auto const discovers = sentSince(client, DHCPMessageType::discover, refusedAt);
    check(copies + discovers >= 1 && copies + discovers <= 6,
          "the client asks again, on its back-off rather than every tick");
    check(
      copies >= 3 && discovers == 0,
      "  the REQUEST's copies (4, 12 and 28 s after it): a refused lease leaves them as they are");
}

// Until the client asks for its lease again (T1), and the server's answer to that.
void renewWith(Client& client,
               Reply   reply) {
    auto const from = FuzzClock::now();
    while(sentSince(client, DHCPMessageType::request, from) == 0
          && FuzzClock::now() - from < std::chrono::seconds{90})
    {
        client.tick(std::chrono::milliseconds{500});
    }
    reply.type = DHCPMessageType::ack;
    client.deliver(dhcpReply(reply, client.xid()));
}

// The resolver a lease named (option 6) is the lease's: it goes with the address, and with the next lease that names
// none. Kept, it was asked for every name until each question timed out - on another network somebody else's address,
// and in front of a resolver named over IPv6.
void testTheResolverGoesWithItsLease() {
    Ipv4Address const none{};
    Reply const       named{.dns = Ipv4Address{"192.0.2.53"}, .lease = 120};
    Reply const       silent{.lease = 120, .withDns = false};
    {
        Client client;
        client.fullExchange(named);
        check(client.bound() && client.stack.host.dnsServer == named.dns,
              "a lease's resolver is the host's");
        renewWith(client, named);
        check(client.bound() && client.stack.host.dnsServer == named.dns,
              "a renewal that names it again keeps it");
        renewWith(client, silent);
        check(client.bound() && client.stack.host.dnsServer == none,
              "a renewal that names none takes it back");
        renewWith(client, named);
        check(client.bound() && client.stack.host.dnsServer == named.dns,
              "and one that names it again gives it back");
        for(int i = 0; i < 300 && client.bound(); ++i) {
            client.tick(std::chrono::milliseconds{500});
        }
        check(!client.bound() && client.stack.host.dnsServer == none,
              "the lease over, its resolver is asked no more");
    }
    {
        Client client;
        client.fullExchange(named);
        client.stack.onLinkLost(FuzzClock::now());
        check(client.stack.host.dnsServer == none, "nor with the link gone");
        for(int i = 0; i < 8; ++i) { client.tick(std::chrono::milliseconds{200}); }
        // INIT-REBOOT: asked for the old address, another network's server acknowledges it.
        client.deliver(
          dhcpReply(Reply{.type = DHCPMessageType::ack, .withDns = false}, client.xid()));
        client.settle();
        check(client.bound() && client.stack.host.dnsServer == none,
              "nor on the next network, whose server names none");
    }
    {
        // Written by the application, not named by a lease.
        Ipv4Address const own{"192.0.2.99"};
        Client            client;
        client.stack.host.dnsServer = own;
        client.fullExchange(silent);
        check(client.bound() && client.stack.host.dnsServer == own,
              "the application's own resolver stays with a lease that names none");
        client.stack.onLinkLost(FuzzClock::now());
        check(client.stack.host.dnsServer == own, "and when that lease ends");
    }
}

void testARenewalAnsweredWithAZeroLeaseEndsIt() {
    // The same rule for a lease being extended: an ACK of 0 seconds puts the
    // expiry at the moment the renewal was sent, so the address is given up
    // now - not kept for the hour the floor made of it.
    Client client;
    client.fullExchange(Reply{.lease = 120});
    check(client.bound(), "the client is bound");
    auto const boundAt = FuzzClock::now();
    while(sentSince(client, DHCPMessageType::request, boundAt) == 0
          && FuzzClock::now() - boundAt < std::chrono::seconds{90})
    {
        client.tick(std::chrono::milliseconds{500});
    }
    check(sentSince(client, DHCPMessageType::request, boundAt) == 1, "at T1 it renews");
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = 0}, client.xid()));
    check(client.ip() == Ipv4Address{"0.0.0.0"},
          "an acknowledgement of 0 seconds takes the address away at once");
    check(!client.bound(), "and the client no longer reports itself bound");
}

// When the last message of `type` went out.
FuzzClock::time_point lastSentAt(Client const&   client,
                                 DHCPMessageType type) {
    FuzzClock::time_point at{};
    for(auto const& m : client.dhcpSent) {
        if(m.type == type) { at = m.at; }
    }
    return at;
}

void testALeaseUnderAMinuteIsHeldOnlyThatLong() {
    // A server may grant any lease; RFC 2131 sets no minimum, and the address
    // is the server's to give to another host once it has run out. Section
    // 4.4.5 counts it from when the REQUEST went out, not from the commit:
    // a new address is committed only after its probes (arpProbeTime) - from then,
    // the device held it more than a second after the server's lease ended.
    Client client;
    client.fullExchange(Reply{.lease = 30});
    check(client.bound(), "a lease of 30 seconds binds");
    auto const requestedAt = lastSentAt(client, DHCPMessageType::request);
    check(FuzzClock::now() - requestedAt >= NetFuzz::FuzzTraits::arpProbeTime * 2 / 3,
          "it was committed its probes after the REQUEST");
    while(FuzzClock::now() - requestedAt < std::chrono::milliseconds{29'900}) {
        client.tick(std::chrono::milliseconds{100});
    }
    check(client.ip() == Reply{}.yourIp, "the address is held while the lease runs");
    check(sentSince(client, DHCPMessageType::request, requestedAt + std::chrono::milliseconds{1})
            >= 1,
          "and renewed at T1");
    while(FuzzClock::now() - requestedAt < std::chrono::milliseconds{30'100}) {
        client.tick(std::chrono::milliseconds{100});
    }
    check(
      client.ip() == Ipv4Address{"0.0.0.0"},
      "unanswered, it is given up when 30 seconds after the REQUEST are over, not after an hour "
      "nor a probe later");
}

void testALeaseThatEndsBeforeItsProbeIsRefused() {
    // A lease of a second for a new address: its probes take arpProbeTime, a
    // second, and by then the lease the server counted from the REQUEST is
    // over. Committed, the address was used only after the server could have
    // given it to another host. Refused like a lease of 0.
    Client     client;
    auto const refusedBefore = client.stack.host.stats.dhcpLeasesRefused;
    client.fullExchange(Reply{.lease = 1});
    check(!client.bound(), "a lease that ends before its probe binds nothing");
    check(client.ip() == Ipv4Address{"0.0.0.0"}, "and no address is taken");
    check(client.stack.host.stats.dhcpLeasesRefused == refusedBefore + 1,
          "the lease is counted as refused");
    // A probe's worth more is enough: the same server, a lease of 3 s.
    Client longer;
    longer.fullExchange(Reply{.lease = 3});
    check(longer.bound(), "a lease of 3 seconds binds");
}

void testALeaseOfOneSecondIsRenewedAtHalfOfIt() {
    // T1 defaults to half the lease (RFC 2131 section 4.4.5), less a fuzz of up to 1/16 of it: 437.5 .. 500 ms
    // here. In whole seconds half of 1 is 0: the renewal would go out the moment the lease is granted and,
    // answered, at once again - as fast as the server can reply, the storm the hour floor was there to prevent.
    // A lease of a second can be held only as an extension (a new address's probe outlasts it): a renewal
    // answered with 1 s, whose ACK carries T1 = T2 = 0 (Reply: half and 7/8 of 1 s in whole seconds).
    Client client;
    client.fullExchange(Reply{.lease = 120});
    check(client.bound(), "the client is bound");
    auto const boundAt = FuzzClock::now();
    while(sentSince(client, DHCPMessageType::request, boundAt) == 0
          && FuzzClock::now() - boundAt < std::chrono::seconds{90})
    {
        client.tick(std::chrono::milliseconds{500});
    }
    auto const renewedAt = lastSentAt(client, DHCPMessageType::request);
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = 1}, client.xid()));
    check(client.bound() && client.ip() == Reply{}.yourIp, "a renewal of 1 second extends it");
    while(FuzzClock::now() - renewedAt < std::chrono::milliseconds{400}) {
        client.tick(std::chrono::milliseconds{50});
    }
    check(sentSince(client, DHCPMessageType::request, renewedAt + std::chrono::milliseconds{1})
            == 0,
          "nothing is asked in the first 400 ms of it");
    while(FuzzClock::now() - renewedAt < std::chrono::milliseconds{600}) {
        client.tick(std::chrono::milliseconds{50});
    }
    check(sentSince(client, DHCPMessageType::request, renewedAt + std::chrono::milliseconds{1})
            == 1,
          "the renewal goes out by half of it");
}

// What a lease of 4 s does today when the first two messages after the bind are lost - the renewal at T1 (2 s,
// RFC 2131 section 4.4.5's default) and the next - and every later one is answered, with a TCP connection on the
// address and an application that writes to it every 250 ms. Section 4.4.5: "If the lease expires before the
// client receives a DHCPACK, the client moves to INIT state, MUST immediately stop any other network processing
// and requires network layer reinitialization." Printed as a timeline, counted from the REQUEST the lease runs
// from. Pinned as it is: whether a connection should end with its lease (Tcp::followAddress, addressLost) or wait,
// quiet, for the same address to come back is not decided here.
void testAShortLeaseWithItsFirstTwoRenewalsLost() {
    std::printf("a lease of 4 s, the first two messages after the bind lost\n");
    Client client;
    client.fullExchange(Reply{.lease = 4});
    check(client.bound(), "a lease of 4 seconds binds");
    auto const leasedIp  = Reply{}.yourIp;
    auto const leaseFrom = lastSentAt(client, DHCPMessageType::request);
    auto const text      = [](Ipv4Address address) {
        std::array<char, ipv4TextSize> into{};
        return std::string{toText(address, into)};
    };
    auto const at = [&] {
        return std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - leaseFrom);
    };

    // The peer opens a connection to the leased address (RFC 9293 section 3.5) and acknowledges nothing after.
    Ipv4Address const   peer{"192.0.2.60"};
    std::uint16_t const service  = 8080;
    std::uint16_t const peerPort = 40000;
    client.stack.arp.insert(peer, MacAddress{"02:00:00:00:00:60"}, FuzzClock::now());
    (void)client.stack.tcpListen(service);
    auto const toLease = [&](std::vector<std::byte> segment) {
        storeBigEndian<std::uint16_t>(
          segment,
          16,
          l4ChecksumIp(IpAddr{peer}, IpAddr{leasedIp}, 6, std::span<std::byte const>{segment}));
        client.stack.tcp.onSegment(
          L4In{IpAddr{peer}, IpAddr{leasedIp}, 6, std::span<std::byte>{segment}},
          FuzzClock::now());
    };
    toLease(KvasirTcpTest::segment(peerPort, service, 1000, 0, tcp_flag::syn, 65535));
    if(auto const ack = NetFuzz::halfOpenAck(client.stack, peerPort)) {
        toLease(KvasirTcpTest::segment(peerPort, service, 1001, *ack, tcp_flag::ack, 65535));
    }
    auto stream = client.stack.accept(service);
    check(stream.established(), "a connection on the leased address");

    std::size_t const                        first = client.dhcpSent.size();
    std::size_t                              answered{first};
    std::size_t                              lost{0};
    Ipv4Address                              held = client.ip();
    bool                                     open = true;
    std::optional<std::chrono::milliseconds> gone;
    std::optional<std::chrono::milliseconds> back;
    std::optional<std::chrono::milliseconds> ended;
    std::size_t                              whileGone{0};
    std::array<std::byte, 10> const          data{};
    for(int step = 0; step < 400; ++step) {
        if(step % 5 == 0 && stream.established()) {
            (void)stream.send(std::span<std::byte const>{data});
        }
        client.tick(std::chrono::milliseconds{50});
        while(answered < client.dhcpSent.size()) {
            auto const& message = client.dhcpSent[answered++];
            char const* name    = message.type == DHCPMessageType::discover ? "DISCOVER"
                                : message.type == DHCPMessageType::request  ? "REQUEST"
                                                                            : "other";
            Ipv4Address to{};
            std::copy_n(message.frame.begin() + 14 + 16, 4, to.octets.begin());
            bool const drop = lost < 2;
            std::printf(
              "    %6lld ms  %-8s to %-15s %s\n",
              static_cast<long long>(
                std::chrono::duration_cast<std::chrono::milliseconds>(message.at - leaseFrom)
                  .count()),
              name,
              text(to).c_str(),
              drop ? "lost" : "answered");
            if(drop) {
                ++lost;
                continue;
            }
            Reply reply{.type  = message.type == DHCPMessageType::discover ? DHCPMessageType::offer
                                                                           : DHCPMessageType::ack,
                        .lease = 4};
            auto  frame = dhcpReply(reply, client.xid());
            client.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        }
        if(client.ip() != held) {
            held = client.ip();
            std::printf("    %6lld ms  address %s\n",
                        static_cast<long long>(at().count()),
                        text(held).c_str());
            if(held == Ipv4Address{} && !gone) { gone = at(); }
            if(held == leasedIp && gone && !back) { back = at(); }
        }
        if(open && !stream.established()) {
            open  = false;
            ended = at();
            std::printf("    %6lld ms  the connection %s\n",
                        static_cast<long long>(at().count()),
                        stream.reason() == TcpCloseReason::addressLost ? "aborted: addressLost"
                                                                       : "ended otherwise");
        }
    }
    for(auto const& segment : client.tcpSent) {
        if(gone && segment.at - leaseFrom >= *gone && (!back || segment.at - leaseFrom < *back)) {
            ++whileGone;
        }
    }
    check(lost == 2 && gone && *gone <= std::chrono::milliseconds{4'050},
          "the address is given up when the 4 s after the REQUEST are over");
    check(back.has_value(), "and is the client's again once the server answers");
    check(
      !open && stream.aborted() && stream.reason() == TcpCloseReason::addressLost && ended && gone
        && *ended - *gone <= std::chrono::milliseconds{50},
      "today the connection on it ends with it, at the next pass (addressLost), and is not there "
      "when it comes back");
    check(whileGone == 0, "nothing of it is sent while the address is not ours");
}

void testAnAckWithoutAMaskDoesNotBindHalfAConfiguration() {
    // Committing an address without a mask leaves the on-link test undefined.
    Client client;
    client.fullExchange(Reply{.withMask = false});
    check(!client.bound() || client.stack.host.subnet.octets != Ipv4Address{"0.0.0.0"}.octets,
          "an ack with no subnet mask does not bind a half configuration");
}

// ---------------------------------------------------------------------------
// The network that does not answer: DhcpClient::silence through NetStack::dhcpSilence, and what the stack is told
// when the link driver has made the attachment anew (NetStack::attachedAgain).
//
// The numbers are RFC 2131 section 4.1's retransmission profile (4 s, 8, 16, 32, 64, each +-1 s) and the default
// window, Traits::dhcpSilence of 30 s, doubled per verdict in a row to 8 x.

using Ms = std::chrono::milliseconds;

constexpr Ms poll{100};

// What the client sent and said while it was polled.
struct Polled {
    struct Request {
        FuzzClock::time_point at;
        DHCPMessageType       type;
    };

    std::vector<Request>                 requests;   // every DHCP message that went out
    std::optional<FuzzClock::time_point> silentAt;   // the verdict, where one came
};

// Polls the client every 100 ms until it says its network does not answer, or for `limit`.
Polled pollForSilence(Client&              client,
                      std::chrono::seconds limit) {
    Polled     out;
    auto const end = FuzzClock::now() + limit;
    while(FuzzClock::now() < end) {
        client.lastFrame.clear();
        client.tick(poll);
        if(auto const sent = client.lastSent(); sent.type) {
            out.requests.push_back({FuzzClock::now(), *sent.type});
        }
        if(client.stack.dhcpSilence(FuzzClock::now())) {
            out.silentAt = FuzzClock::now();
            return out;
        }
    }
    return out;
}

// `waited` is `want`, to the poll that saw it.
bool toThePoll(FuzzClock::duration  waited,
               std::chrono::seconds want) {
    return waited >= want && waited < want + poll;
}

std::string seconds(FuzzClock::duration d) {
    return std::to_string(std::chrono::duration<double>(d).count()) + " s";
}

// `waited` is `want` seconds +-1 (RFC 2131 section 4.1), to the poll at either end.
bool around(FuzzClock::duration waited,
            double              want) {
    double const got = std::chrono::duration<double>(waited).count();
    return got >= want - 1.1 && got <= want + 1.1;
}

void testAClientNobodyAnswersSaysSoAfterItsWindow() {
    Client     client;   // nothing answers this one; its first DISCOVER went out while it was built
    auto const since = client.stack.dhcpClient.unansweredSince;
    check(since.set(), "the first DISCOVER starts the count");
    if(!since.set()) { return; }
    auto const polled = pollForSilence(client, std::chrono::seconds{45});
    check(polled.silentAt.has_value(), "a client nobody answers says so");
    if(!polled.silentAt) { return; }
    check(*polled.silentAt - since.at() == std::chrono::seconds{30},
          "30 s after its first request, to the poll (after "
            + seconds(*polled.silentAt - since.at()) + ")");
    check(polled.requests.size() == 3, "three resends went out meanwhile (4, 8 and 16 s apart)");
    check(!client.stack.dhcpSilence(FuzzClock::now()), "the verdict is given once");
    check(!client.bound(), "and the client goes on asking");
}

void testEveryVerdictInARowDoublesTheWindow() {
    Client client;
    auto   since = client.stack.dhcpClient.unansweredSince.at();
    for(int const want : {30, 60, 120, 240, 240}) {
        auto const polled = pollForSilence(client, std::chrono::seconds{want + 10});
        check(polled.silentAt && *polled.silentAt - since == std::chrono::seconds{want},
              "verdict after " + std::to_string(want) + " s of requests on this attachment");
        // What a driver does with the verdict: the attachment made anew, and the stack told when it stands.
        client.stack.attachedAgain(FuzzClock::now());
        client.lastFrame.clear();
        client.tick(poll);
        check(client.lastSent().type == DHCPMessageType::discover,
              "  the new attachment is asked at once");
        since = FuzzClock::now();
    }
}

void testOneUnansweredRequestIsNoVerdict() {
    // A client left to its own pace after a verdict sends 64 s apart; the next window (60 s) is over with one
    // request out. One frame that got no answer is a lost frame: the verdict waits for the third.
    Client     client;
    auto const first = pollForSilence(client, std::chrono::seconds{45});
    check(first.silentAt.has_value(), "the first verdict");
    auto const second       = pollForSilence(client, std::chrono::seconds{240});
    bool const withTheThird = second.silentAt && second.requests.size() == 3
                           && *second.silentAt == second.requests.back().at;
    check(withTheThird,
          "the second comes with the third request since the first ("
            + std::to_string(second.requests.size()) + " sent)");
    check(withTheThird && *second.silentAt - second.requests.front().at > std::chrono::seconds{60},
          "which is after the window of 60 s");
    check(!first.silentAt || !second.silentAt
            || *second.silentAt - *first.silentAt > std::chrono::seconds{60},
          "and not while the requests of the first verdict are all there is");
}

void testAReplyThatIsOursEndsTheSilence() {
    Client     client;
    auto const early = pollForSilence(client, std::chrono::seconds{20});
    check(!early.silentAt, "20 s of nobody: no verdict yet");

    // The network answers: an OFFER. Nobody acknowledges the REQUEST that follows.
    client.lastFrame.clear();
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid()));
    check(client.lastSent().type == DHCPMessageType::request,
          "the offer is taken: a REQUEST goes out");
    auto const requested = client.stack.dhcpClient.unansweredSince;
    check(requested.set(), "the REQUEST is a request that awaits its answer");
    if(!requested.set()) { return; }
    // The REQUEST is sent again 4, 12 and 28 s on (RFC 2131 section 3.1, step 5), each copy a request too. The
    // count began anew with the REQUEST, so the verdict is the window's after it - 30 s on, not 10 s after the
    // offer, when the DISCOVERs before it would have had theirs.
    auto const afterOffer = pollForSilence(client, std::chrono::seconds{70});
    bool const countedAnew
      = afterOffer.silentAt && afterOffer.requests.size() == 3
     && std::ranges::all_of(
          afterOffer.requests,
          [](Polled::Request const& r) { return r.type == DHCPMessageType::request; })
     && toThePoll(*afterOffer.silentAt - requested.at(), std::chrono::seconds{30});
    check(countedAnew,
          "the verdict is the window's since the REQUEST, its three copies out by then ("
            + std::to_string(afterOffer.requests.size()) + " sent, "
            + (afterOffer.silentAt ? seconds(*afterOffer.silentAt - requested.at())
                                   : std::string{"never"})
            + " after the REQUEST)");

    // Two verdicts in a row stand now (the next window is 120 s) - and a reply ends the row.
    client.stack.attachedAgain(FuzzClock::now());
    auto const secondOne = pollForSilence(client, std::chrono::seconds{70});
    check(secondOne.silentAt.has_value(), "a second verdict in a row");
    client.stack.attachedAgain(FuzzClock::now());
    client.tick(poll);
    client.lastFrame.clear();
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid()));
    check(client.lastSent().type == DHCPMessageType::request, "an OFFER again, taken");
    auto const again       = client.stack.dhcpClient.unansweredSince;
    auto const afterRow    = pollForSilence(client, std::chrono::seconds{45});
    bool const firstWindow = again.set() && afterRow.silentAt
                          && toThePoll(*afterRow.silentAt - again.at(), std::chrono::seconds{30});
    check(firstWindow, "after a reply the window is the first one again: 30 s, not 120");
}

void testAStrangersReplyDoesNotEndTheSilence() {
    Client     client;
    auto const since = client.stack.dhcpClient.unansweredSince.at();
    auto const early = pollForSilence(client, std::chrono::seconds{10});
    check(!early.silentAt, "10 s of nobody");
    // An OFFER and an ACK for somebody else's transaction: broadcast puts them in every client's queue.
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid() ^ 0xffffffffU));
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack}, client.xid() ^ 0xffffffffU));
    auto const polled = pollForSilence(client, std::chrono::seconds{30});
    check(polled.silentAt && *polled.silentAt - since == std::chrono::seconds{30},
          "replies to another client's transaction are no answer: the verdict stays at 30 s");
}

void testAClientThatHoldsALeaseIsNotSilent() {
    Client client;
    client.fullExchange(Reply{.lease = 600});
    check(client.bound(), "the client is bound");
    check(!client.stack.dhcpClient.unansweredSince.set(), "and has nothing unanswered");

    // The server goes away: the renewal at T1 and the rebinding at T2 go unanswered, the lease runs out.
    bool early = false;
    for(int i = 0; i < 1400 && client.bound(); ++i) {
        client.tick(Ms{500});
        early = early || client.stack.dhcpSilence(FuzzClock::now());
    }
    check(!client.bound(), "the lease ran out");
    check(!early, "the unanswered renewals of an address that is held are no verdict");

    // Without an address it asks again, and those requests count.
    auto const polled = pollForSilence(client, std::chrono::seconds{45});
    bool const counted
      = polled.silentAt && !polled.requests.empty()
     && polled.requests.front().type == DHCPMessageType::discover
     && toThePoll(*polled.silentAt - polled.requests.front().at, std::chrono::seconds{30});
    check(counted, "the verdict comes 30 s after the first DISCOVER that followed");
}

void testAnInitRebootCountsFromItsRequestAndItsAckIsAnAnswer() {
    Client client;
    client.fullExchange(Reply{});
    check(client.bound(), "the client is bound");

    // The link went away and is back: the old address is asked for (INIT-REBOOT), and nobody answers.
    client.stack.dhcpClient.restart();
    auto const polled = pollForSilence(client, std::chrono::seconds{45});
    bool const fromTheRequest
      = polled.silentAt && !polled.requests.empty()
     && polled.requests.front().type == DHCPMessageType::request
     && toThePoll(*polled.silentAt - polled.requests.front().at, std::chrono::seconds{30});
    check(fromTheRequest, "the verdict comes 30 s after the REQUEST of the INIT-REBOOT");

    // The same again, and this time the server acknowledges.
    Client answeredOne;
    answeredOne.fullExchange(Reply{});
    answeredOne.stack.dhcpClient.restart();
    answeredOne.lastFrame.clear();
    for(int i = 0; i < 60 && !answeredOne.lastSent().type; ++i) { answeredOne.tick(poll); }
    check(answeredOne.lastSent().type == DHCPMessageType::request
            && answeredOne.stack.dhcpClient.unansweredSince.set(),
          "an INIT-REBOOT's REQUEST awaits its answer");
    answeredOne.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack}, answeredOne.xid()));
    answeredOne.settle();
    check(answeredOne.bound() && !answeredOne.stack.dhcpClient.unansweredSince.set(),
          "the ACK is the answer: bound, nothing unanswered");
}

void testANewAttachmentAsksAtOnceAndCountsAnew() {
    Client     client;
    auto const early = pollForSilence(client, std::chrono::seconds{20});
    check(!early.silentAt, "20 s of nobody: the client is waiting out its 16 s interval");

    // The driver made the attachment anew (a station that joined again).
    client.stack.attachedAgain(FuzzClock::now());
    client.lastFrame.clear();
    client.tick(poll);
    check(client.lastSent().type == DHCPMessageType::discover,
          "a client on its way to a lease asks at once");
    auto const asked  = FuzzClock::now();
    auto const polled = pollForSilence(client, std::chrono::seconds{45});
    if(!polled.requests.empty()) {
        auto const resend = polled.requests.front().at - asked;
        check(resend >= Ms{2900} && resend <= Ms{5100},
              "and from the first interval: the resend after 4 s +-1 (" + seconds(resend) + ")");
    } else {
        check(false, "and from the first interval: a resend follows");
    }
    check(polled.silentAt && *polled.silentAt - asked == std::chrono::seconds{30},
          "the window counts from the new attachment's first request");

    // Not in the instant the attachment completes - the other side may still be finishing it: after the 50 ms a
    // first request waits on a link that came up.
    Client instant;
    (void)pollForSilence(instant, std::chrono::seconds{10});
    instant.stack.attachedAgain(FuzzClock::now());
    instant.lastFrame.clear();
    instant.tick(Ms{20});
    check(!instant.lastSent().type, "20 ms after the attachment nothing has been asked yet");
    instant.tick(Ms{40});
    check(instant.lastSent().type == DHCPMessageType::discover,
          "  60 ms after it the DISCOVER is out");

    // With an OFFER taken and the REQUEST out, the same: the acknowledgement was the old attachment's to bring.
    Client requesting;
    requesting.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, requesting.xid()));
    check(requesting.lastSent().type == DHCPMessageType::request, "a client that sent its REQUEST");
    requesting.stack.attachedAgain(FuzzClock::now());
    requesting.lastFrame.clear();
    requesting.tick(poll);
    check(requesting.lastSent().type == DHCPMessageType::discover,
          "  starts over with a DISCOVER at once");
}

// ---------------------------------------------------------------------------
// A new attachment and a lease that is held
// ---------------------------------------------------------------------------
//
// The station joined its network again and kept its addresses (NetStack::attachedAgain). Whether broadcast
// reaches it there, no renewal says: its ACK comes to the address. So the client asks for its lease the one way
// whose answer comes by broadcast - RFC 2131 section 4.1: "If 'giaddr' is zero and 'ciaddr' is zero, and the
// broadcast bit is set, then the server broadcasts DHCPOFFER and DHCPACK messages to 0xffffffff", and with
// 'ciaddr' nonzero it "unicasts DHCPOFFER and DHCPACK messages to the address in 'ciaddr'". The message with
// 'ciaddr' zero for an address already known is the REQUEST of INIT-REBOOT, section 4.3.2: "'server identifier'
// MUST NOT be filled in, 'requested IP address' option MUST be filled in with client's notion of its previously
// assigned address. 'ciaddr' MUST be zero."

// How a client's message asks to be answered. The offsets are RFC 2131's figure 1 (the BOOTP message: 'flags' at
// octet 10, 'ciaddr' at 12, the options behind the cookie at 240) and figure 2 (BROADCAST is the leftmost bit of
// 'flags'); the option codes RFC 2132's (50 requested IP address, 54 server identifier); the IPv4 header's
// addresses RFC 791's (source at 12, destination at 16).
struct Form {
    bool                       toEveryStation{};   // the Ethernet destination is ff:ff:ff:ff:ff:ff
    Ipv4Address                source{};
    Ipv4Address                destination{};
    bool                       broadcastFlag{};
    Ipv4Address                ciaddr{};
    std::optional<Ipv4Address> requested;
    bool                       namesAServer{};
};

Form formOf(std::span<std::byte const> frame) {
    Form                         out{};
    static constexpr std::size_t ip   = 14;
    static constexpr std::size_t boot = ip + 20 + 8;
    if(frame.size() < boot + 240) { return out; }
    out.toEveryStation
      = std::ranges::all_of(frame.first(6), [](std::byte b) { return b == std::byte{0xff}; });
    std::ranges::copy(frame.subspan(ip + 12, 4), out.source.octets.begin());
    std::ranges::copy(frame.subspan(ip + 16, 4), out.destination.octets.begin());
    out.broadcastFlag = (loadBigEndian<std::uint16_t>(frame, boot + 10) & 0x8000U) != 0;
    std::ranges::copy(frame.subspan(boot + 12, 4), out.ciaddr.octets.begin());
    auto const options = frame.subspan(boot + 240);
    for(std::size_t i = 0; i + 1 < options.size();) {
        auto const code = std::to_integer<std::uint8_t>(options[i]);
        if(code == 255) { break; }
        if(code == 0) {
            ++i;
            continue;
        }
        std::size_t const length = std::to_integer<std::uint8_t>(options[i + 1]);
        if(i + 2 + length > options.size()) { break; }
        if(code == 50 && length == 4) {
            Ipv4Address address{};
            std::ranges::copy(options.subspan(i + 2, 4), address.octets.begin());
            out.requested = address;
        }
        if(code == 54) { out.namesAServer = true; }
        i += 2 + length;
    }
    return out;
}

Ipv4Address const noAddress{"0.0.0.0"};

void testANewAttachmentAsksForTheLeaseThatIsHeld() {
    Client client;
    client.fullExchange(Reply{});
    check(client.bound(), "the client is bound");
    auto const address = client.ip();
    auto const renewal = client.stack.dhcpClient.renewAt;
    client.tick(std::chrono::seconds{100});   // the address has long been announced

    auto const mark = client.dhcpSent.size();
    client.stack.attachedAgain(FuzzClock::now());
    client.tick(Ms{20});
    check(client.dhcpSent.size() == mark, "20 ms after the attachment nothing has been asked yet");
    client.tick(Ms{40});
    bool const asked = client.dhcpSent.size() == mark + 1;
    check(asked, "  60 ms after it one DHCP message is out");
    if(asked) {
        auto const& message = client.dhcpSent.back();
        auto const  form    = formOf(message.frame);
        check(message.type == DHCPMessageType::request, "  a REQUEST");
        check(form.requested == address && !form.namesAServer,
              "  for the address that is held (option 50), naming no server");
        check(form.ciaddr == noAddress, "  with 'ciaddr' zero");
        check(form.broadcastFlag, "  and the BROADCAST flag: its ACK is to come by broadcast");
        check(form.toEveryStation && form.destination == broadcast && form.source == noAddress,
              "  sent to everyone, from 0.0.0.0");
    }
    check(client.bound() && client.ip() == address, "the address stays in use meanwhile");
    check(client.stack.dhcpClient.unansweredSince.set(), "and the answer is waited for");

    // The server acknowledges - by broadcast, as dhcpReply's frame is.
    auto const leases    = client.stack.host.stats.dhcpLeasesAcquired;
    auto const announced = client.announcements;
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack}, client.xid()));
    check(client.bound() && client.ip() == address
            && !client.stack.dhcpClient.unansweredSince.set(),
          "the ACK is the answer: bound to the same address, nothing unanswered");
    check(client.stack.host.stats.dhcpLeasesAcquired == leases + 1
            && client.stack.dhcpClient.renewAt - renewal >= std::chrono::seconds{100},
          "and the lease anew: its T1 counts from this acknowledgement");
    auto const polled = pollForSilence(client, std::chrono::seconds{60});
    check(!polled.silentAt && client.dhcpSent.size() == mark + 1,
          "nothing more is asked, and there is no verdict");
    check(announced != 0 && client.announcements == announced,
          "nor is the address announced again: it was held all along");
}

void testALeaseNobodyAnswersForIsAVerdictAndStands() {
    Client client;
    client.fullExchange(Reply{});
    auto const address = client.ip();

    auto const mark = client.dhcpSent.size();
    client.stack.attachedAgain(FuzzClock::now());
    auto const polled = pollForSilence(client, std::chrono::seconds{45});
    auto const asked  = std::span{client.dhcpSent}.subspan(mark);
    // Repeated as a renewal is, the interval doubled from 4 s, each +-1 s: four are out when the window ends.
    bool const repeated
      = asked.size() == 4
     && std::ranges::all_of(asked, [](auto const& m) { return m.type == DHCPMessageType::request; })
     && around(asked[1].at - asked[0].at, 4.0) && around(asked[2].at - asked[1].at, 8.0)
     && around(asked[3].at - asked[2].at, 16.0);
    check(repeated,
          "nobody answers: the REQUEST is repeated 4 s, 8 s and 16 s on, +-1 s ("
            + std::to_string(asked.size()) + " sent)");
    check(polled.silentAt && !asked.empty()
            && *polled.silentAt - asked.front().at == std::chrono::seconds{30},
          "the verdict comes 30 s after the first of them");
    check(client.bound() && client.ip() == address, "the lease stands, the address stays in use");

    // The verdict ends the question: what is asked next is the next attachment's.
    auto const after = client.dhcpSent.size();
    auto const quiet = pollForSilence(client, std::chrono::seconds{100});
    check(!quiet.silentAt && client.dhcpSent.size() == after,
          "and nothing more is asked until the station is attached again");
}

void testEveryAttachmentAsksForTheLeaseAgainInTheDoubledWindow() {
    Client client;
    client.fullExchange(Reply{});   // an hour's lease: T1 is 30 min away
    // Nobody acknowledges, and the driver makes the attachment anew on every verdict: the station keeps asking,
    // as a client without a lease does, and the windows are the same (30 s doubled to 8 x).
    for(int const want : {30, 60, 120, 240, 240}) {
        auto const mark = client.dhcpSent.size();
        client.stack.attachedAgain(FuzzClock::now());
        auto const polled = pollForSilence(client, std::chrono::seconds{want + 10});
        bool const inItsWindow
          = polled.silentAt && client.dhcpSent.size() > mark
         && *polled.silentAt - client.dhcpSent[mark].at == std::chrono::seconds{want};
        check(inItsWindow,
              "attached anew and unanswered: the verdict after " + std::to_string(want) + " s");
    }
    check(client.bound(), "the lease stands through all of it");

    // The renewal at T1 is answered: a reply that is ours ends the row.
    auto const mark = client.dhcpSent.size();
    for(int i = 0; i < 4000 && client.dhcpSent.size() == mark; ++i) { client.tick(Ms{500}); }
    check(client.dhcpSent.size() == mark + 1
            && formOf(client.dhcpSent.back().frame).destination == serverIp,
          "the renewal at T1 goes to the server as ever");
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack}, client.xid()));
    auto const again = client.dhcpSent.size();
    client.stack.attachedAgain(FuzzClock::now());
    auto const polled = pollForSilence(client, std::chrono::seconds{45});
    check(polled.silentAt && client.dhcpSent.size() > again
            && *polled.silentAt - client.dhcpSent[again].at == std::chrono::seconds{30},
          "once it is acknowledged the window of the next attachment is the first again");
}

void testANakOnANewAttachmentTakesTheClientBackToInit() {
    // RFC 2131 section 3.2, step 3: "If the client's request is invalid (e.g., the client has moved to a new
    // subnet), servers SHOULD respond with a DHCPNAK message"; step 4: the client "restarts the configuration
    // process by requesting a new network address".
    Client client;
    client.fullExchange(Reply{});
    client.stack.attachedAgain(FuzzClock::now());
    client.tick(poll);
    check(!client.dhcpSent.empty() && client.dhcpSent.back().type == DHCPMessageType::request,
          "attached anew: the lease is asked for");

    auto const naks = client.stack.host.stats.dhcpNaksReceived;
    auto const mark = client.dhcpSent.size();
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::nak}, client.xid()));
    check(!client.bound() && client.ip() == noAddress
            && client.stack.host.stats.dhcpNaksReceived == naks + 1,
          "a NAK: this is another network, the address is given up at once");
    for(int i = 0; i < 100 && client.dhcpSent.size() == mark; ++i) { client.tick(poll); }
    check(client.dhcpSent.size() > mark && client.dhcpSent[mark].type == DHCPMessageType::discover,
          "and the client starts over with a DISCOVER");
}

void testTheRenewalIsNotPutOffByAQuestionNobodyAnswers() {
    Client client;
    client.fullExchange(Reply{.lease = 600});   // T1 after 300 s
    auto const t1 = client.stack.dhcpClient.renewAt;
    while(FuzzClock::now() + std::chrono::seconds{10} < t1) { client.tick(poll); }

    // Ten seconds before T1 the station is attached anew, and nobody answers.
    auto const mark = client.dhcpSent.size();
    client.stack.attachedAgain(FuzzClock::now());
    bool verdict = false;
    while(FuzzClock::now() < t1 + std::chrono::seconds{1}) {
        client.tick(poll);
        verdict = verdict || client.stack.dhcpSilence(FuzzClock::now());
    }
    auto const sent    = std::span{client.dhcpSent}.subspan(mark);
    bool const renewed = sent.size() == 3 && sent[2].at >= t1 && sent[2].at - t1 <= Ms{200}
                      && formOf(sent[2].frame).destination == serverIp
                      && formOf(sent[2].frame).ciaddr == client.ip();
    check(renewed,
          "at T1 the renewal goes out - to the server, 'ciaddr' the address - whatever was asked ("
            + std::to_string(sent.size()) + " sent)");
    check(!verdict, "the two questions before it are no verdict");
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = 600}, client.xid()));
    check(client.bound() && client.stack.dhcpClient.renewAt > t1,
          "and its acknowledgement renews the lease");

    // An attachment while the renewal is out leaves the renewal as it is.
    Client renewing;
    renewing.fullExchange(Reply{.lease = 600});
    auto const due = renewing.stack.dhcpClient.renewAt;
    while(FuzzClock::now() < due + std::chrono::seconds{1}) { renewing.tick(poll); }
    auto const exchange = renewing.xid();
    auto const out      = renewing.dhcpSent.size();
    renewing.stack.attachedAgain(FuzzClock::now());
    renewing.tick(poll);
    check(renewing.dhcpSent.size() == out && renewing.xid() == exchange,
          "attached anew while a renewal is out: nothing else is asked");
    renewing.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = 600}, exchange));
    check(renewing.bound() && renewing.stack.dhcpClient.renewAt > due,
          "  and the renewal's acknowledgement is taken");
}

void testAnAttachmentWhileTheLeaseIsAskedForAsksAnew() {
    Client client;
    client.fullExchange(Reply{});
    auto const address  = client.ip();
    auto const acquired = client.xid();

    auto const mark = client.dhcpSent.size();
    client.stack.attachedAgain(FuzzClock::now());
    (void)pollForSilence(client, std::chrono::seconds{10});
    check(client.dhcpSent.size() == mark + 2, "two questions in 10 s (the third is due at 12 s)");
    auto const first = client.xid();
    check(first != acquired, "the question is an exchange of its own");

    // The station joined again meanwhile.
    auto const again    = client.dhcpSent.size();
    auto const attached = FuzzClock::now();
    client.stack.attachedAgain(attached);
    auto const polled = pollForSilence(client, std::chrono::seconds{45});
    bool const anew = client.dhcpSent.size() > again && client.dhcpSent[again].at - attached == poll
                   && polled.silentAt
                   && *polled.silentAt - client.dhcpSent[again].at == std::chrono::seconds{30};
    check(anew, "attached again while asking: asked at once, and the window counts from that");
    check(client.xid() != first, "  as a new exchange");

    // An acknowledgement of the exchange before - a renewal's that was on its way - is no answer to the
    // question: it came to the address, and says nothing about broadcast.
    Client late;
    late.fullExchange(Reply{});
    auto const before = late.xid();
    late.stack.attachedAgain(FuzzClock::now());
    late.tick(poll);
    late.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack}, before));
    check(late.stack.dhcpClient.unansweredSince.set(),
          "an acknowledgement of the exchange before is not the question's answer");

    // The link goes away while the lease is asked for: the address is remembered, and asked back when the link
    // returns (INIT-REBOOT, as from any state that holds a lease).
    Client lost;
    lost.fullExchange(Reply{});
    lost.stack.attachedAgain(FuzzClock::now());
    lost.tick(poll);
    lost.stack.dhcpClient.restart();
    auto const from = lost.dhcpSent.size();
    for(int i = 0; i < 100 && lost.dhcpSent.size() == from; ++i) { lost.tick(poll); }
    check(lost.dhcpSent.size() > from && lost.dhcpSent[from].type == DHCPMessageType::request
            && formOf(lost.dhcpSent[from].frame).requested == address,
          "a restart while asking still asks the old address back");
}

void testAnotherNetworkStartsFromTheFirstWindow() {
    // Two verdicts in a row, then the link goes down and comes up: what is there now is asked from the start.
    Client client;
    for(int const want : {30, 60}) {
        auto const polled = pollForSilence(client, std::chrono::seconds{want + 10});
        check(polled.silentAt.has_value(),
              "verdict in the window of " + std::to_string(want) + " s");
        client.stack.attachedAgain(FuzzClock::now());
    }
    client.stack.onLinkLost(FuzzClock::now());
    auto const polled = pollForSilence(client, std::chrono::seconds{45});
    bool const firstWindow
      = polled.silentAt && !polled.requests.empty()
     && toThePoll(*polled.silentAt - polled.requests.front().at, std::chrono::seconds{30});
    check(firstWindow,
          "after a link loss the window is 30 s again, from the first request (not 120 s)");

    // And requests that went unanswered before the loss are not the new link's.
    Client     other;
    auto const early = pollForSilence(other, std::chrono::seconds{20});
    check(!early.silentAt, "20 s of nobody, then the link is lost");
    other.stack.onLinkLost(FuzzClock::now());
    auto const after = pollForSilence(other, std::chrono::seconds{45});
    bool const fromTheNewLink
      = after.silentAt && !after.requests.empty()
     && toThePoll(*after.silentAt - after.requests.front().at, std::chrono::seconds{30});
    check(fromTheNewLink,
          "the verdict comes 30 s after the first request on the new link, not 10 s");
}

// The same client with the watch switched off (Traits::dhcpSilence of zero).
struct UnwatchedTraits : NetFuzz::FuzzTraits {
    static constexpr std::chrono::milliseconds dhcpSilence{0};
};

struct UnwatchedConfig {
    using Traits = UnwatchedTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "dhcp-test";

    static constexpr DhcpIpConfig ipConfig{};
};

struct UnwatchedClient {
    NetStack<FuzzClock, UnwatchedConfig> stack{NetFuzz::testKey()};
    std::size_t                          transmitted{0};
    std::size_t                          dhcpSent{0};   // UDP to port 67 (RFC 2131 section 4.1)

    UnwatchedClient() {
        FuzzClock::reset();
        stack.host.packetSink
          = PacketSink<UnwatchedTraits>::template bind<&UnwatchedClient::sink>(*this);
        stack.host.mac         = UnwatchedConfig::mac;
        stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);
        stack.dhcpv6.enabled   = false;
    }

    UnwatchedClient(UnwatchedClient const&)            = delete;
    UnwatchedClient& operator=(UnwatchedClient const&) = delete;

    bool sink(Packet<UnwatchedTraits>&& frame) {
        ++transmitted;
        auto const d = frame.data();
        if(d.size() >= 14 + 20 + 8 && d[14 + 9] == std::byte{17}
           && loadBigEndian<std::uint16_t>(d, 14 + 20 + 2) == 67)
        {
            ++dhcpSent;
        }
        return true;
    }

    void run(Ms by) {
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }
};

void testTheWatchCanBeSwitchedOff() {
    UnwatchedClient client;
    bool            verdict = false;
    for(int i = 0; i < 3000; ++i) {   // five minutes
        FuzzClock::advance(poll);
        client.stack.serviceFast(FuzzClock::now());
        client.stack.serviceSlow(FuzzClock::now());
        verdict = verdict || client.stack.dhcpSilence(FuzzClock::now());
    }
    check(client.transmitted >= 6,
          "with a window of zero the client asks as before (" + std::to_string(client.transmitted)
            + " frames in five minutes)");
    check(!verdict, "and never gives a verdict");

    // Nor is a lease that is held asked for on a new attachment: nobody would act on the answer.
    UnwatchedClient held;
    for(int i = 0; i < 8; ++i) { held.run(Ms{200}); }
    for(auto const type : {DHCPMessageType::offer, DHCPMessageType::ack}) {
        auto reply = dhcpReply(Reply{.type = type}, held.stack.dhcpClient.msg.xid);
        held.stack.onFrame(reply, FuzzClock::now());
        for(int i = 0; i < 4; ++i) { held.run(Ms{50}); }
    }
    for(int i = 0; i < 21; ++i) { held.run(Ms{50}); }
    auto const sent = held.dhcpSent;
    held.stack.attachedAgain(FuzzClock::now());
    for(int i = 0; i < 100; ++i) { held.run(poll); }
    check(held.stack.dhcpClient.ready() && held.dhcpSent == sent,
          "a lease that is held is not asked for on a new attachment either");
}

// A server that OFFERs and then NAKs every REQUEST, for `time`: what the client sent meanwhile, and when each
// DISCOVER left after the NAK before it.
struct Refused {
    std::size_t                      discovers{0};
    std::size_t                      requests{0};
    std::vector<FuzzClock::duration> afterNak;   // from each NAK to the DISCOVER that followed it
};

Refused offerAndRefuse(Client&                   client,
                       std::chrono::milliseconds time) {
    Refused                              out;
    std::size_t                          seen = client.dhcpSent.size();
    std::optional<FuzzClock::time_point> nakAt;
    auto const                           until = FuzzClock::now() + time;
    while(FuzzClock::now() < until) {
        client.tick(std::chrono::milliseconds{50});
        while(seen < client.dhcpSent.size()) {
            auto const& sent = client.dhcpSent[seen++];
            if(sent.type == DHCPMessageType::discover) {
                ++out.discovers;
                if(nakAt) { out.afterNak.push_back(sent.at - *nakAt); }
                nakAt.reset();
                auto offer = dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid());
                client.stack.onFrame(offer, FuzzClock::now());
            } else if(sent.type == DHCPMessageType::request) {
                ++out.requests;
                auto nak = dhcpReply(Reply{.type = DHCPMessageType::nak}, client.xid());
                client.stack.onFrame(nak, FuzzClock::now());
                nakAt = FuzzClock::now();
            }
        }
    }
    return out;
}

void testAServerThatOffersAndRefusesIsAskedLessAndLess() {
    // RFC 2131 section 3.1, step 5: a NAK restarts the configuration process - and the client DISCOVERed again
    // 50 ms later, OFFER, REQUEST, NAK, every few hundred milliseconds: 70 DISCOVERs and 69 REQUESTs in 20 s.
    auto const secs
      = [](FuzzClock::duration d) { return std::chrono::duration<double>(d).count(); };
    {
        Client        client;
        Refused const refused = offerAndRefuse(client, std::chrono::seconds{20});
        check(refused.discovers + refused.requests <= 20,
              "a server that offers and refuses is asked at most 20 times in 20 s ("
                + std::to_string(refused.discovers) + " DISCOVERs, "
                + std::to_string(refused.requests) + " REQUESTs)");
        check(refused.afterNak.size() >= 3 && secs(refused.afterNak[0]) <= 0.2,
              "the first NAK sends the client back to INIT at once");
        check(refused.afterNak.size() >= 3 && secs(refused.afterNak[1]) >= 2.9
                && secs(refused.afterNak[1]) <= 5.2,
              "the second in a row waits retryMin, +-1 s");
        check(refused.afterNak.size() >= 3 && secs(refused.afterNak[2]) >= 6.9
                && secs(refused.afterNak[2]) <= 9.2,
              "the third twice that");
    }
    {
        Client        client;
        Refused const refused = offerAndRefuse(client, std::chrono::seconds{600});
        bool          capped  = refused.afterNak.size() >= 8;
        for(std::size_t i = 6; i < refused.afterNak.size(); ++i) {
            capped
              = capped && secs(refused.afterNak[i]) >= 62.9 && secs(refused.afterNak[i]) <= 65.2;
        }
        check(capped, "and the wait grows to retryMax, no further");
    }
    {
        // A lease ends the row: the next NAK, at its renewal, is the first again.
        Client client;
        (void)offerAndRefuse(client, std::chrono::seconds{10});
        // The next DISCOVER, whenever the back-off lets it go: this time the server grants.
        std::size_t const before = client.dhcpSent.size();
        for(int i = 0; i < 2000 && client.dhcpSent.size() == before; ++i) {
            client.tick(std::chrono::milliseconds{50});
        }
        client.fullExchange(Reply{});
        check(client.bound(), "precondition: a lease after the NAKs");
        client.tick(std::chrono::seconds{1800});
        client.tick(std::chrono::milliseconds{200});
        auto nak = dhcpReply(Reply{.type = DHCPMessageType::nak}, client.xid());
        client.stack.onFrame(nak, FuzzClock::now());
        auto const                         nakAt = FuzzClock::now();
        std::size_t                        seen  = client.dhcpSent.size();
        std::optional<FuzzClock::duration> discover;
        for(int i = 0; i < 40 && !discover; ++i) {
            client.tick(std::chrono::milliseconds{50});
            for(; seen < client.dhcpSent.size(); ++seen) {
                if(client.dhcpSent[seen].type == DHCPMessageType::discover) {
                    discover = client.dhcpSent[seen].at - nakAt;
                }
            }
        }
        check(!client.bound() && discover && secs(*discover) <= 0.2,
              "after a lease the next NAK sends the client back to INIT at once");
    }
    {
        // So does a restart: what refused was the network left behind.
        Client client;
        (void)offerAndRefuse(client, std::chrono::seconds{10});
        client.stack.dhcpClient.restart();
        Refused const refused = offerAndRefuse(client, std::chrono::seconds{2});
        check(!refused.afterNak.empty() && secs(refused.afterNak[0]) <= 0.2,
              "after a restart the first NAK sends the client back at once");
    }
}

// ---------------------------------------------------------------------------
// A REQUEST nobody acknowledges
// ---------------------------------------------------------------------------
//
// RFC 2131 section 3.1, step 5: "The client times out and retransmits the DHCPREQUEST message if the client
// receives neither a DHCPACK or a DHCPNAK message. The client retransmits the DHCPREQUEST according to the
// retransmission algorithm in section 4.1. ... e.g., a client retransmitting as described in section 4.1 might
// retransmit the DHCPREQUEST message four times, for a total delay of 60 seconds, before restarting the
// initialization procedure." Section 4.1: "the delay before the first retransmission SHOULD be 4 seconds
// randomized by the value of a uniform random number chosen from the range -1 to +1 ... The retransmission delay
// SHOULD be doubled with subsequent retransmissions up to a maximum of 64 seconds." The client went back to
// DISCOVER at the first timeout: one lost REQUEST or ACK cost a whole round.

// The BOOTP message in a frame the client sent, behind the Ethernet header (14 octets), the IPv4 header (20, RFC
// 791; the client sends no options) and the UDP header (8, RFC 768); its 'xid' and 'secs' are octets 4 and 8 of it
// (RFC 2131 figure 1). The 'xid' as the client keeps it: its object representation, as dhcpReply writes it.
std::span<std::byte const> bootpOf(Client::Message const& message) {
    return std::span<std::byte const>{message.frame}.subspan(14 + 20 + 8);
}

std::uint32_t xidOf(Client::Message const& message) {
    std::array<std::byte, 4> octets{};
    std::ranges::copy(bootpOf(message).subspan(4, 4), octets.begin());
    return std::bit_cast<std::uint32_t>(octets);
}

std::uint16_t secsOf(Client::Message const& message) {
    return loadBigEndian<std::uint16_t>(bootpOf(message), 8);
}

// How many DHCP messages of `type` the client sent from its `from`-th on.
std::size_t sentFrom(Client const&   client,
                     std::size_t     from,
                     DHCPMessageType type) {
    return static_cast<std::size_t>(
      std::ranges::count(std::span{client.dhcpSent}.subspan(from), type, &Client::Message::type));
}

void testAnUnansweredRequestIsSentFourTimesMoreThenTheClientStartsOver() {
    Client client;
    // Into the DISCOVER's back-off: the OFFER answers the third DISCOVER (about 12 s in, its wait 16 s).
    while(sentFrom(client, 0, DHCPMessageType::discover) < 3) { client.tick(poll); }
    auto const discoverSecs = secsOf(client.dhcpSent.back());
    auto const mark         = client.dhcpSent.size();
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid()));
    for(int i = 0; i < 2000 && sentFrom(client, mark, DHCPMessageType::discover) == 0; ++i) {
        client.tick(poll);
    }
    auto const sent  = std::span{client.dhcpSent}.subspan(mark);
    bool const shape = sent.size() == 6
                    && std::ranges::all_of(sent.first(std::min<std::size_t>(sent.size(), 5)),
                                           [](Client::Message const& m) {
                                               return m.type == DHCPMessageType::request;
                                           })
                    && sent.back().type == DHCPMessageType::discover;
    check(shape,
          "unacknowledged: the REQUEST, four copies, then a DISCOVER ("
            + std::to_string(sent.size()) + " sent)");
    if(!shape) { return; }
    check(around(sent[1].at - sent[0].at, 4.0),
          "  the first copy 4 s +-1 after the REQUEST (" + seconds(sent[1].at - sent[0].at)
            + "), not the DISCOVER's 16 s");
    check(around(sent[2].at - sent[1].at, 8.0), "  the second 8 s +-1 after it");
    check(around(sent[3].at - sent[2].at, 16.0), "  the third 16 s +-1 after that");
    check(around(sent[4].at - sent[3].at, 32.0),
          "  the fourth 32 s +-1 after that, about 60 s after the REQUEST");
    // Section 3.1, step 5: "four times, for a total delay of 60 seconds, before restarting the initialization
    // procedure" - the fourth copy has the first wait's time for its answer, not a doubled step: no copy is left
    // to space, and 64 s more made it two minutes.
    check(around(sent[5].at - sent[4].at, 4.0),
          "  and when its answer has not come in 4 s +-1 either, the client is back in INIT ("
            + seconds(sent[5].at - sent[4].at) + ")");
    check(sent[5].at - sent[0].at <= std::chrono::seconds{70},
          "  about 60 s after the REQUEST, not two minutes (" + seconds(sent[5].at - sent[0].at)
            + ")");
    // Randomized (section 4.1), the waits after the copies as well as the REQUEST's: not each its bare interval.
    // A wait that is not lands on the poll exactly; one drawn from +-1 s is within 0.15 s of it one time in
    // seven, so of the four after the copies at least one is off by more (all but one time in two thousand).
    std::array const bare{4.0, 8.0, 16.0, 32.0, 4.0};
    bool             copiesRandomized = false;
    for(std::size_t i = 1; i < bare.size(); ++i) {
        double const off
          = std::chrono::duration<double>(sent[i + 1].at - sent[i].at).count() - bare[i];
        copiesRandomized = copiesRandomized || off > 0.15 || off < -0.15;
    }
    check(copiesRandomized,
          "  the waits after the copies randomized too, not each its bare interval");
    bool const copies = std::ranges::all_of(sent.subspan(1, 4), [&](Client::Message const& m) {
        return std::ranges::equal(bootpOf(m), bootpOf(sent[0]));
    });
    check(copies, "every copy is the REQUEST, octet for octet: the same 'xid', the same 'secs'");
    // Section 3.1, step 3: "This DHCPREQUEST message is broadcast" - the copies too, from 0.0.0.0 (section 4.1).
    bool const broadcastCopies = std::ranges::all_of(sent.first(5), [](Client::Message const& m) {
        auto const form = formOf(m.frame);
        return form.toEveryStation && form.destination == broadcast && form.source == noAddress;
    });
    check(broadcastCopies, "  each sent to everyone, from 0.0.0.0, as the REQUEST is");
    check(secsOf(sent[0]) == discoverSecs && discoverSecs != 0,
          "  and its 'secs' are the DISCOVER's (section 3.1, step 3), not the time since");
    check(!client.bound() && client.ip() == noAddress, "no address was taken meanwhile");

    // Back in INIT the DISCOVER's interval goes on from where it was (Dhcp.hpp, backOff): the third DISCOVER's
    // 16 s doubled.
    auto const init = client.dhcpSent.size();
    for(int i = 0; i < 400 && sentFrom(client, init, DHCPMessageType::discover) == 0; ++i) {
        client.tick(poll);
    }
    check(client.dhcpSent.size() == init + 1
            && around(client.dhcpSent.back().at - client.dhcpSent[init - 1].at, 32.0),
          "  the DISCOVER after it waits the interval doubled, 32 s +-1");

    // The next OFFER's REQUEST has its four copies again, from 4 s.
    auto const again = client.dhcpSent.size();
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid()));
    for(int i = 0; i < 100 && client.dhcpSent.size() < again + 2; ++i) { client.tick(poll); }
    bool const anew = client.dhcpSent.size() == again + 2
                   && sentFrom(client, again, DHCPMessageType::request) == 2
                   && around(client.dhcpSent[again + 1].at - client.dhcpSent[again].at, 4.0);
    check(anew, "the next OFFER's REQUEST is sent again 4 s +-1 on: its copies are its own");

    // The REQUEST of INIT-REBOOT is not repeated (Dhcp.hpp, initReboot): a server that has no record of the
    // client "MUST remain silent" (section 4.3.2), and the DISCOVER reaches the one that has.
    Client rebooted;
    rebooted.fullExchange(Reply{});
    auto const address = rebooted.ip();
    rebooted.stack.dhcpClient.restart();
    auto const from = rebooted.dhcpSent.size();
    for(int i = 0; i < 200 && sentFrom(rebooted, from, DHCPMessageType::discover) == 0; ++i) {
        rebooted.tick(poll);
    }
    auto const asked = std::span{rebooted.dhcpSent}.subspan(from);
    bool const once  = asked.size() == 2 && asked[0].type == DHCPMessageType::request
                    && formOf(asked[0].frame).requested == address
                    && asked[1].type == DHCPMessageType::discover;
    check(once,
          "an INIT-REBOOT's REQUEST, unanswered, is followed by a DISCOVER, not by copies ("
            + std::to_string(asked.size()) + " sent)");
    check(once && around(asked[1].at - asked[0].at, 4.0), "  4 s +-1 after it");
}

// The REQUEST's own wait is drawn as its copies' are (section 4.1). Offers at six moments: a bare 4 s lands on the
// poll, one drawn from +-1 s within 0.15 s of it about one time in seven - all six that close by chance once in
// a hundred thousand.
void testTheRequestsOwnWaitIsRandomized() {
    bool        randomized = false;
    std::string waits;
    for(int moment = 0; moment < 6; ++moment) {
        Client client;
        for(int i = 0; i < moment; ++i) { client.tick(poll); }
        auto const mark = client.dhcpSent.size();
        client.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid()));
        for(int i = 0; i < 100 && sentFrom(client, mark, DHCPMessageType::request) < 2; ++i) {
            client.tick(poll);
        }
        if(sentFrom(client, mark, DHCPMessageType::request) < 2) { continue; }
        auto const   waited = client.dhcpSent.back().at - client.dhcpSent[mark].at;
        double const off    = std::chrono::duration<double>(waited).count() - 4.0;
        randomized          = randomized || off > 0.15 || off < -0.15;
        waits += " " + seconds(waited);
    }
    check(randomized,
          "the wait after the REQUEST is randomized, not a bare 4 s every time (" + waits + " )");
}

void testAnAcknowledgementOfAnEarlierCopyIsTaken() {
    Client     client;
    auto const mark = client.dhcpSent.size();
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid()));
    for(int i = 0; i < 600 && sentFrom(client, mark, DHCPMessageType::request) < 3; ++i) {
        client.tick(poll);
    }
    check(sentFrom(client, mark, DHCPMessageType::request) == 3,
          "the REQUEST and two copies are out, unanswered");
    if(client.dhcpSent.size() <= mark) { return; }
    auto const first = client.dhcpSent[mark];

    // The server's acknowledgement of the first, late: the 'xid' it carries is the first copy's.
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack}, xidOf(first)));
    client.settle();
    check(client.bound() && client.ip() == Reply{}.yourIp,
          "an acknowledgement of an earlier copy binds the address");
    // RFC 2131 section 4.4.1: "The client records the lease expiration time as the sum of the time at which the
    // original request was sent and the duration of the lease from the DHCPACK message."
    auto const& dhcp = client.stack.dhcpClient;
    check(dhcp.leaseExpiresAt.set()
            && dhcp.leaseExpiresAt.at() == first.at + std::chrono::seconds{3600}
            && dhcp.renewAt == first.at + std::chrono::seconds{1800},
          "  its lease and T1 counted from the first copy, not from the latest");
    auto const after = client.dhcpSent.size();
    for(int i = 0; i < 1000; ++i) { client.tick(poll); }
    check(client.bound() && client.dhcpSent.size() == after,
          "  and no copy, no DISCOVER follows it in 100 s");
}

// A NAK to a copy is the server's answer as much as one to the REQUEST (RFC 2131 section 3.1, step 5: "If the
// client receives a DHCPNAK message, the client restarts the configuration process"): INIT at once, no copy after it.
void testANakToACopyStartsOver() {
    Client     refused;
    auto const from = refused.dhcpSent.size();
    refused.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, refused.xid()));
    for(int i = 0; i < 600 && sentFrom(refused, from, DHCPMessageType::request) < 3; ++i) {
        refused.tick(poll);
    }
    auto const naks   = refused.stack.host.stats.dhcpNaksReceived;
    auto const nakAt  = refused.dhcpSent.size();
    auto const nakAtT = FuzzClock::now();
    refused.deliver(dhcpReply(Reply{.type = DHCPMessageType::nak}, refused.xid()));
    // The third copy was due 16 s +-1 after the second: 30 s show it is not coming.
    for(int i = 0; i < 300; ++i) { refused.tick(poll); }
    bool const restarted = sentFrom(refused, from, DHCPMessageType::request) == 3
                        && refused.stack.host.stats.dhcpNaksReceived == naks + 1
                        && refused.dhcpSent.size() > nakAt
                        && refused.dhcpSent[nakAt].type == DHCPMessageType::discover
                        && refused.dhcpSent[nakAt].at - nakAtT < std::chrono::seconds{1}
                        && sentFrom(refused, nakAt, DHCPMessageType::request) == 0;
    check(restarted,
          "a NAK to the second copy sends the client back to INIT at once: a DISCOVER within a "
          "second, no copy after it");
}

// RFC 2131 section 2, table 1: 'secs' is "seconds elapsed since client began address acquisition or renewal
// process". A renewal's process begins at T1 and goes on into REBINDING; the REQUEST of a new attachment begins
// one of its own. They counted from the acquisition the lease came from: a renewal a day on said 65535.
void testARenewalCountsItsSecondsFromItsOwnStart() {
    Client client;
    Reply  reply{};
    reply.lease = 1000;
    reply.t1    = 100;
    reply.t2    = 200;
    client.fullExchange(reply);
    auto const mark = client.dhcpSent.size();
    // To T1 and past T2, nobody answering.
    for(int i = 0; i < 2100 && sentFrom(client, mark, DHCPMessageType::request) < 6; ++i) {
        client.tick(poll);
    }
    auto const extended  = std::span{client.dhcpSent}.subspan(mark);
    auto const renewal   = std::ranges::find_if(extended, [](Client::Message const& m) {
        return !formOf(m.frame).toEveryStation;
    });
    auto const rebinding = std::ranges::find_if(extended, [](Client::Message const& m) {
        return formOf(m.frame).toEveryStation;
    });
    check(renewal != extended.end() && rebinding != extended.end(),
          "the renewal is unicast at T1, the rebinding broadcast at T2");
    if(renewal == extended.end() || rebinding == extended.end()) { return; }
    check(secsOf(*renewal) == 0,
          "  the renewal's 'secs' count from T1 (" + std::to_string(secsOf(*renewal)) + ")");
    auto const sinceT1
      = std::chrono::duration_cast<std::chrono::seconds>(rebinding->at - renewal->at);
    check(secsOf(*rebinding) == sinceT1.count(),
          "  the rebinding's from T1 too, the same process (" + std::to_string(secsOf(*rebinding))
            + " s, " + std::to_string(sinceT1.count()) + " s after the renewal began)");

    Client attached;
    attached.fullExchange(Reply{});
    for(int i = 0; i < 300; ++i) { attached.tick(poll); }   // 30 s into the lease
    auto const asked      = attached.dhcpSent.size();
    auto const attachedAt = FuzzClock::now();
    attached.stack.attachedAgain(attachedAt);
    for(int i = 0; i < 100 && attached.dhcpSent.size() < asked + 2; ++i) { attached.tick(poll); }
    // The copy 4 s +-1 after it: its 'secs' are the whole seconds since the attachment.
    bool const counted = attached.dhcpSent.size() == asked + 2;
    auto const since   = counted ? std::chrono::duration_cast<std::chrono::seconds>(
                                     attached.dhcpSent[asked + 1].at - attachedAt)
                                 : std::chrono::seconds{};
    check(counted && secsOf(attached.dhcpSent[asked]) == 0
            && secsOf(attached.dhcpSent[asked + 1]) == since.count() && since.count() >= 3,
          "the REQUEST of a new attachment counts from the attachment: 0, then its seconds since");
}

// ---------------------------------------------------------------------------
// A lease that is held, asked for again
// ---------------------------------------------------------------------------
//
// RFC 2131 section 4.4.5: "When the client receives a DHCPACK from the server, the client computes the lease
// expiration time as the sum of the time at which the client sent the DHCPREQUEST message and the duration of the
// lease in the DHCPACK message", and "Any DHCPACK messages that arrive with an 'xid' that does not match the 'xid'
// of the client's DHCPREQUEST message are silently discarded." Every copy of one exchange carries its 'xid', and an
// ACK does not say which copy it answers: counted from the first (section 4.4.1: "the time at which the original
// request was sent") the address is never held past the server's lease.

using DhcpState = std::remove_cvref_t<decltype(std::declval<DhcpStack&>().dhcpClient)>::State;

// The terms of a lease whose renewal (T1, 100 s) and rebinding (T2, 200 s) come soon.
Reply const soonRenewed{.type = DHCPMessageType::ack, .lease = 1000, .t1 = 100, .t2 = 200};

// Polls `client` until `done` says so, for `limit` at most.
template<typename Done>
void pollUntil(Client&              client,
               std::chrono::seconds limit,
               Done const&          done) {
    auto const end = FuzzClock::now() + limit;
    while(!done() && FuzzClock::now() < end) { client.tick(poll); }
}

// The REQUESTs the client sent from its `from`-th message on, unicast (a renewal) or to everyone (a rebinding, the
// question of a new attachment).
std::vector<Client::Message> requestsFrom(Client const& client,
                                          std::size_t   from,
                                          bool          toEveryStation) {
    std::vector<Client::Message> out;
    for(auto const& m : std::span{client.dhcpSent}.subspan(from)) {
        if(m.type == DHCPMessageType::request && formOf(m.frame).toEveryStation == toEveryStation) {
            out.push_back(m);
        }
    }
    return out;
}

void testARenewalsLeaseCountsFromItsFirstRequest() {
    Client client;
    client.fullExchange(soonRenewed);
    auto const address = client.ip();
    auto const mark    = client.dhcpSent.size();
    // To T1, nobody answering, and two copies after the renewal.
    pollUntil(client, std::chrono::seconds{150}, [&] {
        return sentFrom(client, mark, DHCPMessageType::request) >= 3;
    });
    auto const renewal = requestsFrom(client, mark, false);
    bool const copies = renewal.size() == 3 && sentFrom(client, mark, DHCPMessageType::request) == 3
                     && std::ranges::all_of(renewal, [&](Client::Message const& m) {
                            auto const form = formOf(m.frame);
                            return xidOf(m) == xidOf(renewal[0]) && form.destination == serverIp
                                && form.source == address && form.ciaddr == address;
                        });
    check(copies,
          "the renewal and two copies: one 'xid', unicast to the server, 'ciaddr' the address");
    if(!copies) { return; }
    // The server's acknowledgement of the first, late.
    client.deliver(dhcpReply(soonRenewed, xidOf(renewal[0])));
    auto const& dhcp = client.stack.dhcpClient;
    check(dhcp.state == DhcpState::bound && client.ip() == address,
          "its acknowledgement extends the lease");
    check(dhcp.leaseExpiresAt.set()
            && dhcp.leaseExpiresAt.at() == renewal[0].at + std::chrono::seconds{1000}
            && dhcp.renewAt == renewal[0].at + std::chrono::seconds{100}
            && dhcp.rebindAt == renewal[0].at + std::chrono::seconds{200},
          "  its lease, T1 and T2 counted from the renewal's first copy, not from the latest");
}

// At T2 the renewal's 'xid' would leave the first copy an ACK could answer at T1: the lease counted from there was
// up to T2 - T1 short, and a server that had shortened it below that withdrew the address with its own ACK. The
// rebinding is an exchange of its own (section 4.1: "a client may choose to reuse the same 'xid' or select a new
// 'xid' for each retransmitted message").
void testARebindingIsAnExchangeOfItsOwn() {
    Client client;
    client.fullExchange(soonRenewed);
    auto const address = client.ip();
    auto const mark    = client.dhcpSent.size();
    pollUntil(client, std::chrono::seconds{250}, [&] {
        return requestsFrom(client, mark, true).size() >= 2;
    });
    auto const renewal   = requestsFrom(client, mark, false);
    auto const rebinding = requestsFrom(client, mark, true);
    bool const own       = !renewal.empty() && rebinding.size() == 2
                        && xidOf(rebinding[0]) != xidOf(renewal[0])
                        && xidOf(rebinding[1]) == xidOf(rebinding[0]);
    check(own, "at T2 the rebinding is an exchange of its own: a new 'xid', which its copies keep");
    if(!own) { return; }
    check(std::ranges::all_of(rebinding,
                              [&](Client::Message const& m) {
                                  auto const form = formOf(m.frame);
                                  return form.destination == broadcast && form.source == address
                                      && form.ciaddr == address;
                              }),
          "  broadcast from the address, 'ciaddr' it");

    // The renewal's acknowledgement, after T2: discarded.
    auto const& dhcp    = client.stack.dhcpClient;
    auto const  renewAt = dhcp.renewAt;
    client.deliver(dhcpReply(soonRenewed, xidOf(renewal[0])));
    check(dhcp.state == DhcpState::rebinding && dhcp.renewAt == renewAt,
          "a late acknowledgement of the renewal is discarded");

    // Another server acknowledges the rebinding's second copy.
    Reply other  = soonRenewed;
    other.server = otherServerIp;
    client.deliver(dhcpReply(other, xidOf(rebinding[1])));
    check(dhcp.state == DhcpState::bound && client.ip() == address
            && dhcp.leaseServer == otherServerIp,
          "another server's acknowledgement of the rebinding is taken: its lease");
    check(dhcp.leaseExpiresAt.set()
            && dhcp.leaseExpiresAt.at() == rebinding[0].at + std::chrono::seconds{1000}
            && dhcp.renewAt == rebinding[0].at + std::chrono::seconds{100},
          "  counted from the rebinding's first copy, not from T1 nor from the latest");
    auto const next = client.dhcpSent.size();
    pollUntil(client, std::chrono::seconds{150}, [&] { return client.dhcpSent.size() > next; });
    check(client.dhcpSent.size() > next && client.dhcpSent[next].type == DHCPMessageType::request
            && formOf(client.dhcpSent[next].frame).destination == otherServerIp,
          "  and the next renewal is unicast to that server");
}

void testANewAttachmentsLeaseCountsFromItsFirstRequest() {
    Client client;
    client.fullExchange(Reply{});
    auto const address = client.ip();
    client.tick(std::chrono::seconds{100});
    auto const mark = client.dhcpSent.size();
    client.stack.attachedAgain(FuzzClock::now());
    pollUntil(client, std::chrono::seconds{20}, [&] { return client.dhcpSent.size() >= mark + 2; });
    auto const asked = requestsFrom(client, mark, true);
    bool const two   = asked.size() == 2 && client.dhcpSent.size() == mark + 2
                    && xidOf(asked[1]) == xidOf(asked[0]);
    check(two, "attached anew: the lease is asked for, and once more, in one exchange");
    if(!two) { return; }
    client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack}, xidOf(asked[0])));
    auto const& dhcp = client.stack.dhcpClient;
    check(dhcp.state == DhcpState::bound && client.ip() == address,
          "the acknowledgement is the lease anew");
    check(dhcp.leaseExpiresAt.set()
            && dhcp.leaseExpiresAt.at() == asked[0].at + std::chrono::seconds{3600}
            && dhcp.renewAt == asked[0].at + std::chrono::seconds{1800},
          "  counted from the question's first copy, not from the latest");
}

// Section 4.1: "the delay before the first retransmission SHOULD be 4 seconds randomized by the value of a uniform
// random number chosen from the range -1 to +1 ... The retransmission delay SHOULD be doubled with subsequent
// retransmissions up to a maximum of 64 seconds". Section 4.4.5: "In both RENEWING and REBINDING states, if the client
// receives no response to its DHCPREQUEST message, the client SHOULD wait one-half of the remaining time until T2 (in
// RENEWING state) and one-half of the remaining lease time (in REBINDING state), down to a minimum of 60 seconds,
// before retransmitting the DHCPREQUEST message." The copies of a renewal and a rebinding wait the doubling's 4, 8,
// 16 and 32 s, then the larger of its 64 s and half the time left; the question of a new attachment keeps the
// doubling. Every wait on its own: on four hosts with keys of their own, at least one is off what it should be by
// more than 0.15 s (a wait drawn from +-1 s, seen to the 100 ms poll, is that close about one time in seven: all
// four once in two thousand, and the keys are fixed) - with the bare interval every client of a server that went
// away resent in lockstep.

// The wait after the `index`-th copy of a renewal or a rebinding, sent `at`, whose exchange ends `until` (T2, the
// lease's end), without its +-1 s.
double extendWant(std::size_t           index,
                  FuzzClock::time_point at,
                  FuzzClock::time_point until) {
    if(index < 4) { return 4.0 * static_cast<double>(1U << index); }
    return std::max(64.0, std::chrono::duration<double>(until - at).count() / 2.0);
}

// The wait after the `index`-th copy of the question of a new attachment: section 4.1's alone.
double doublingWant(std::size_t index) {
    return std::min(4.0 * static_cast<double>(1U << std::min<std::size_t>(index, 4)), 64.0);
}

// Polls like pollUntil, and steps over the quiet hours of a long lease: to a second before the next thing the client
// waits for (an answer's end, T1, T2, the lease's end), then in polls - so what is seen is where each copy went out.
template<typename Done>
void leapUntil(Client&              client,
               std::chrono::seconds limit,
               Done const&          done) {
    auto const  end  = FuzzClock::now() + limit;
    auto const& dhcp = client.stack.dhcpClient;
    while(!done() && FuzzClock::now() < end) {
        auto const now      = FuzzClock::now();
        auto       next     = end;
        auto const consider = [&](FuzzClock::time_point at) {
            if(at > now && at < next) { next = at; }
        };
        consider(dhcp.responseTimeoutAt);
        consider(dhcp.renewAt);
        consider(dhcp.rebindAt);
        if(dhcp.leaseExpiresAt.set()) { consider(dhcp.leaseExpiresAt.at()); }
        if(next - now > std::chrono::seconds{2}) {
            client.tick(std::chrono::duration_cast<Ms>(next - now) - std::chrono::seconds{1});
        } else {
            client.tick(poll);
        }
    }
}

struct LeaseCopies {
    std::vector<Client::Message> renewal;
    std::vector<Client::Message> rebinding;
    // Asked for on a new attachment 100 s into a lease of an hour or more.
    std::vector<Client::Message> verifying;
    FuzzClock::time_point        t1{};
    FuzzClock::time_point        t2{};
    FuzzClock::time_point        end{};
};

// What a host with `key` sends for a lease on `terms` that nobody extends, T1 to its end.
LeaseCopies copiesOf(std::uint64_t key,
                     Reply const&  terms) {
    LeaseCopies out;
    Client      client{key};
    client.fullExchange(terms);
    auto const& dhcp = client.stack.dhcpClient;
    out.t1           = dhcp.renewAt;
    out.t2           = dhcp.rebindAt;
    out.end          = dhcp.leaseExpiresAt.at();
    auto const mark  = client.dhcpSent.size();
    leapUntil(client,
              std::chrono::duration_cast<std::chrono::seconds>(out.end - FuzzClock::now())
                + std::chrono::seconds{10},
              [&] { return !client.bound(); });
    out.renewal   = requestsFrom(client, mark, false);
    out.rebinding = requestsFrom(client, mark, true);
    if(terms.lease < 3600) { return out; }

    Client asking{key};
    asking.fullExchange(terms);
    asking.tick(std::chrono::seconds{100});
    auto const from = asking.dhcpSent.size();
    asking.stack.attachedAgain(FuzzClock::now());
    pollUntil(asking, std::chrono::seconds{200}, [] { return false; });
    out.verifying = requestsFrom(asking, from, true);
    return out;
}

using LeaseHosts = std::array<LeaseCopies, 4>;

LeaseHosts leaseHostsOf(std::uint64_t key,
                        Reply const&  terms) {
    LeaseHosts hosts{};
    for(std::size_t h = 0; h < hosts.size(); ++h) { hosts[h] = copiesOf(key + h, terms); }
    return hosts;
}

// The copies of `kind` on every host: the first at `from` (to the poll), each wait `want(index, copy)` +-1 s,
// drawn on its own, none at or after `until`, and after the last none that was due before `until` whatever its draw.
// Their count is in the line.
template<typename Want>
void judgeCopies(LeaseHosts const&            hosts,
                 std::string const&           what,
                 std::vector<Client::Message> LeaseCopies::* kind,
                 FuzzClock::time_point LeaseCopies::* from,
                 FuzzClock::time_point LeaseCopies::* until,
                 Want const&                          want) {
    bool                     all = true;
    std::vector<bool>        offAt;
    std::vector<std::size_t> seenAt;
    std::string              counts;
    std::string              wrong;   // the first wait that is not what it should be
    for(auto const& host : hosts) {
        auto const& copies = host.*kind;
        counts += " " + std::to_string(copies.size());
        if(copies.empty() || copies.front().at < host.*from
           || copies.front().at >= host.*from + poll || copies.back().at >= host.*until)
        {
            all = false;
            continue;
        }
        for(std::size_t i = 0; i + 1 < copies.size(); ++i) {
            double const wanted = want(i, copies[i].at, host.*until);
            auto const   waited = copies[i + 1].at - copies[i].at;
            if(!around(waited, wanted)) {
                all = false;
                if(wrong.empty()) {
                    wrong = "; wait " + std::to_string(i) + ": " + seconds(waited) + " for "
                          + std::to_string(wanted) + " s";
                }
            }
            double const by = std::chrono::duration<double>(waited).count() - wanted;
            if(offAt.size() <= i) {
                offAt.resize(i + 1, false);
                seenAt.resize(i + 1, 0);
            }
            offAt[i] = offAt[i] || by > 0.15 || by < -0.15;
            ++seenAt[i];
        }
        double const last = want(copies.size() - 1, copies.back().at, host.*until);
        auto const   due  = copies.back().at
                          + std::chrono::duration_cast<FuzzClock::duration>(
                              std::chrono::duration<double>{last + 1.1});
        if(due < host.*until) {   // one more was due before the deadline
            all = false;
            if(wrong.empty()) {
                wrong = "; none after " + std::to_string(copies.size()) + " copies";
            }
        }
    }
    std::string bare;
    for(std::size_t i = 0; i < offAt.size(); ++i) {
        if(seenAt[i] == hosts.size() && !offAt[i]) {
            all = false;
            bare += " " + std::to_string(i);
        }
    }
    check(all, "  " + what + " (copies:" + counts + "; bare:" + bare + " )" + wrong);
}

// The question of a new attachment, on every host: at least `count` waits, each section 4.1's +-1 s, drawn on its own.
void judgeVerifying(LeaseHosts const& hosts,
                    std::size_t       count) {
    bool        all = true;
    std::string bare;
    for(std::size_t i = 0; i < count; ++i) {
        bool off = false;
        for(auto const& host : hosts) {
            auto const& copies = host.verifying;
            if(copies.size() < count + 1
               || !around(copies[i + 1].at - copies[i].at, doublingWant(i)))
            {
                all = false;
                continue;
            }
            double const by = std::chrono::duration<double>(copies[i + 1].at - copies[i].at).count()
                            - doublingWant(i);
            off             = off || by > 0.15 || by < -0.15;
        }
        if(!off) {
            all = false;
            bare += " " + std::to_string(i);
        }
    }
    check(all,
          "  every new attachment's wait " + std::to_string(count)
            + " times: 4 s doubled to 64, +-1, drawn on its own (bare:" + bare + " )");
}

void testEveryRetransmissionOfALeaseIsRandomized() {
    std::printf("the copies of an exchange for a lease that is held wait randomized intervals\n");
    // T1 at 100 s, T2 at 300 s, the lease over at 1000 s: six renewal waits, eight rebinding ones.
    auto const hosts = leaseHostsOf(0x5eed, Reply{.lease = 1000, .t1 = 100, .t2 = 300});
    judgeCopies(
      hosts,
      "every renewal wait: 4, 8, 16, 32 s, then the larger of 64 s and half the time to T2, +-1",
      &LeaseCopies::renewal,
      &LeaseCopies::t1,
      &LeaseCopies::t2,
      extendWant);
    judgeCopies(hosts,
                "every rebinding wait: the same to the lease's end",
                &LeaseCopies::rebinding,
                &LeaseCopies::t2,
                &LeaseCopies::end,
                extendWant);
    judgeVerifying(leaseHostsOf(0x5eed, Reply{}), 6);
}

// The schedule at its edges. A lease of days: the first copies after a lost frame still go 4, 8, 16 and 32 s on, and
// then a few, each halving the time left, where the doubling alone sent one a minute (about 1500 between T1 and T2
// of a lease of three days). A lease shorter than the doubling's four steps: the doubling alone, which section 4.4.5's
// minimum of 60 seconds would cut to one copy at T1 and one at T2. The last copy before T2 is followed by T2's
// broadcast, the last before the lease's end by nothing: no copy is moved onto a deadline nor past it. A new
// attachment, even with days left to T1: the doubling.
void testTheCopiesOfALeaseHalveTheTimeLeftOnceTheDoublingIsAtItsCeiling() {
    std::printf(
      "the copies of a renewal and a rebinding wait the larger of the doubling and half the time "
      "left\n");
    constexpr std::uint32_t days3 = 3 * 24 * 3600;
    auto const              days  = leaseHostsOf(0xda75, Reply{.lease = days3});
    judgeCopies(days,
                "a lease of three days: the renewal",
                &LeaseCopies::renewal,
                &LeaseCopies::t1,
                &LeaseCopies::t2,
                extendWant);
    judgeCopies(days,
                "  the rebinding",
                &LeaseCopies::rebinding,
                &LeaseCopies::t2,
                &LeaseCopies::end,
                extendWant);
    check(std::ranges::all_of(days,
                              [](LeaseCopies const& host) {
                                  return host.renewal.size() + host.rebinding.size() <= 40;
                              }),
          "  forty copies at most, T1 to the lease's end");
    judgeVerifying(days, 6);

    // The router's leases of test_sim_addresses: T1 60 s, T2 105 s, the end 120 s.
    auto const shortLease = leaseHostsOf(0x5407, Reply{.lease = 120});
    judgeCopies(shortLease,
                "a lease of two minutes: the renewal",
                &LeaseCopies::renewal,
                &LeaseCopies::t1,
                &LeaseCopies::t2,
                extendWant);
    judgeCopies(shortLease,
                "  the rebinding",
                &LeaseCopies::rebinding,
                &LeaseCopies::t2,
                &LeaseCopies::end,
                extendWant);
    check(std::ranges::all_of(shortLease,
                              [](LeaseCopies const& host) {
                                  return host.renewal.size() == 4 && host.rebinding.size() == 3;
                              }),
          "  four renewal copies (T1, 4, 12, 28 s on), three rebinding ones (T2, 4, 12 s on)");

    // Shorter than the first wait: T1 3 s, T2 5 s, the end 6 s.
    auto const seconds6 = leaseHostsOf(0x7e40, Reply{.lease = 6});
    judgeCopies(seconds6,
                "a lease of six seconds: the renewal at T1",
                &LeaseCopies::renewal,
                &LeaseCopies::t1,
                &LeaseCopies::t2,
                extendWant);
    judgeCopies(seconds6,
                "  the rebinding at T2",
                &LeaseCopies::rebinding,
                &LeaseCopies::t2,
                &LeaseCopies::end,
                extendWant);
}

// RFC 2131 section 4.3.2: the REQUEST of INIT-REBOOT names no server ("'server identifier' MUST NOT be filled in"),
// and whichever server has the client's binding answers it; one with no record of it "MUST remain silent". The
// server of the OFFER the lease came from was kept through restart(), and the answer was screened as though the
// REQUEST had named it: another server's ACK was refused.
// A renewal in one of its long waits (half the time left: hours in a lease of days) leaves it when the station is
// attached anew (NetStack::attachedAgain) or told to confirm (NetStack::attachmentChanged): a new exchange, its
// copies from section 4.1's first interval on, its lease counted from its own first copy.
void testANewAttachmentEndsALongWaitOfTheRenewal() {
    std::printf(
      "a renewal in a long wait asks again from the first interval when the station is attached "
      "anew\n");
    constexpr std::uint32_t days3 = 3 * 24 * 3600;
    for(bool const byConfirm : {false, true}) {
        std::string const how = byConfirm ? "told to confirm" : "attached anew";
        Client            client;
        client.fullExchange(Reply{.lease = days3});
        auto const& dhcp = client.stack.dhcpClient;
        auto const  mark = client.dhcpSent.size();
        leapUntil(client,
                  std::chrono::duration_cast<std::chrono::seconds>(dhcp.renewAt - FuzzClock::now())
                    + std::chrono::seconds{200},
                  [&] { return requestsFrom(client, mark, false).size() >= 5; });
        auto const before  = requestsFrom(client, mark, false);
        bool const waiting = before.size() == 5 && dhcp.state == DhcpState::renewing
                          && dhcp.responseTimeoutAt - FuzzClock::now() > std::chrono::hours{1};
        check(waiting, how + ": the renewal's fifth copy waits hours (half the time left)");
        if(!waiting) { continue; }

        auto const from = client.dhcpSent.size();
        auto const at   = FuzzClock::now();
        if(byConfirm) {
            client.stack.attachmentChanged(at);
        } else {
            client.stack.attachedAgain(at);
        }
        pollUntil(client, std::chrono::seconds{40}, [] { return false; });
        auto const again = requestsFrom(client, from, false);
        auto const waits = [&](std::size_t i, int want) {
            auto const gap = again[i + 1].at - again[i].at;
            return gap >= std::chrono::seconds{want - 1}
                && gap <= std::chrono::seconds{want + 1} + poll;
        };
        bool const anew = again.size() == 4 && again[0].at - at <= Ms{100}
                       && std::ranges::all_of(again,
                                              [&](Client::Message const& m) {
                                                  return xidOf(m) == xidOf(again[0])
                                                      && formOf(m.frame).destination == serverIp;
                                              })
                       && xidOf(again[0]) != xidOf(before[0]) && waits(0, 4) && waits(1, 8)
                       && waits(2, 16);
        check(anew,
              "  " + how
                + ": a new exchange at once, unicast to the server, its copies 4, 8, 16 s apart ("
                + std::to_string(again.size()) + " sent)");
        if(!anew) { continue; }
        client.deliver(
          dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = days3}, xidOf(before[0])));
        check(dhcp.state == DhcpState::renewing,
              "  an acknowledgement of the old exchange is no longer taken");
        client.deliver(
          dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = days3}, xidOf(again[2])));
        check(dhcp.state == DhcpState::bound && dhcp.leaseExpiresAt.set()
                && dhcp.leaseExpiresAt.at() == again[0].at + std::chrono::seconds{days3},
              "  the new exchange's acknowledgement binds, the lease counted from its first copy");
    }

    // The rebinding the same way: broadcast, from the first interval.
    {
        Client      rebinding;
        auto const& dhcp = rebinding.stack.dhcpClient;
        rebinding.fullExchange(Reply{.lease = days3});
        auto const mark = rebinding.dhcpSent.size();
        leapUntil(rebinding,
                  std::chrono::duration_cast<std::chrono::seconds>(dhcp.rebindAt - FuzzClock::now())
                    + std::chrono::seconds{200},
                  [&] { return requestsFrom(rebinding, mark, true).size() >= 5; });
        bool const waiting = dhcp.state == DhcpState::rebinding
                          && dhcp.responseTimeoutAt - FuzzClock::now() > std::chrono::hours{1};
        auto const from    = rebinding.dhcpSent.size();
        auto const at      = FuzzClock::now();
        rebinding.stack.attachedAgain(at);
        pollUntil(rebinding, std::chrono::seconds{10}, [] { return false; });
        auto const again = requestsFrom(rebinding, from, true);
        check(waiting && again.size() == 2 && again[0].at - at <= Ms{100}
                && again[1].at - again[0].at <= std::chrono::seconds{5} + poll,
              "a rebinding in a long wait, attached anew: broadcast again at once, the next copy 4 "
              "s on");
    }

    // In the first rungs the copies are seconds apart already: they go on as they are.
    Client client;
    client.fullExchange(Reply{.lease = days3});
    auto const& dhcp = client.stack.dhcpClient;
    leapUntil(client,
              std::chrono::duration_cast<std::chrono::seconds>(dhcp.renewAt - FuzzClock::now())
                + std::chrono::seconds{1},
              [&] { return dhcp.state == DhcpState::renewing; });
    client.tick(poll);
    auto const exchange = client.xid();
    auto const due      = dhcp.responseTimeoutAt;
    client.stack.attachmentChanged(FuzzClock::now());
    check(client.xid() == exchange && dhcp.responseTimeoutAt == due,
          "told to confirm during the renewal's first copies: the exchange goes on as it is");
}

void testAnInitRebootIsAnsweredByWhicheverServerHoldsTheBinding() {
    Client client;
    client.fullExchange(Reply{});
    client.stack.dhcpClient.restart();
    auto const from = client.dhcpSent.size();
    pollUntil(client, std::chrono::seconds{5}, [&] { return client.dhcpSent.size() > from; });
    check(client.dhcpSent.size() == from + 1
            && client.dhcpSent[from].type == DHCPMessageType::request
            && !formOf(client.dhcpSent[from].frame).namesAServer,
          "restarted: the old address is asked back, naming no server");
    Reply ack{.type = DHCPMessageType::ack};
    ack.server = otherServerIp;
    client.deliver(dhcpReply(ack, client.xid()));
    client.settle();
    check(client.bound() && client.ip() == Reply{}.yourIp
            && client.stack.dhcpClient.leaseServer == otherServerIp,
          "another server's acknowledgement binds, and the lease is that server's");

    Client     refused;
    auto const naks = refused.stack.host.stats.dhcpNaksReceived;
    refused.fullExchange(Reply{});
    refused.stack.dhcpClient.restart();
    auto const asked = refused.dhcpSent.size();
    pollUntil(refused, std::chrono::seconds{5}, [&] { return refused.dhcpSent.size() > asked; });
    Reply nak{.type = DHCPMessageType::nak};
    nak.server       = otherServerIp;
    auto const nakAt = FuzzClock::now();
    auto const mark  = refused.dhcpSent.size();
    refused.deliver(dhcpReply(nak, refused.xid()));
    pollUntil(refused, std::chrono::seconds{2}, [&] { return refused.dhcpSent.size() > mark; });
    check(!refused.bound() && refused.stack.host.stats.dhcpNaksReceived == naks + 1
            && refused.dhcpSent.size() > mark
            && refused.dhcpSent[mark].type == DHCPMessageType::discover
            && refused.dhcpSent[mark].at - nakAt < std::chrono::seconds{1},
          "its NAK sends the client back to INIT: a DISCOVER within a second");
}

// After an OFFER the REQUEST names its server, and "those servers not selected by the DHCPREQUEST message use the
// message as notification that the client has declined that server's offer" (RFC 2131 section 3.1, step 3): no
// other server refuses it. A NAK was taken before the server it came from was looked at, and sent the client back
// to INIT. Every other REQUEST names none - REBINDING, INIT-REBOOT and the question of a new attachment are for any
// server, and a renewal's answers come from the lease's server alone.
void testOnlyTheServerAskedMayRefuseTheRequestAfterAnOffer() {
    Reply nak{.type = DHCPMessageType::nak};
    nak.server = otherServerIp;
    {
        Client     client;
        auto const mark = client.dhcpSent.size();
        client.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, client.xid()));
        auto const rejected = client.stack.host.stats.dhcpRepliesRejected;
        auto const naks     = client.stack.host.stats.dhcpNaksReceived;
        bool const waiting  = client.stack.dhcpClient.unansweredSince.set();
        client.deliver(dhcpReply(nak, client.xid()));
        bool const answered = !client.stack.dhcpClient.unansweredSince.set();
        for(int i = 0; i < 20; ++i) { client.tick(poll); }
        check(client.stack.dhcpClient.state == DhcpState::requesting
                && sentFrom(client, mark, DHCPMessageType::discover) == 0
                && client.stack.host.stats.dhcpRepliesRejected == rejected + 1
                && client.stack.host.stats.dhcpNaksReceived == naks,
              "after an OFFER a NAK of a server the REQUEST did not name is ignored, and counted");
        // Still a reply with our 'xid': the network answers (silence()).
        check(waiting && answered, "  and it is an answer: nothing is left unanswered");
        client.deliver(dhcpReply(Reply{.type = DHCPMessageType::ack}, client.xid()));
        client.settle();
        check(client.bound(), "  the named server's acknowledgement binds");
    }
    {
        Client rebinding;
        rebinding.fullExchange(soonRenewed);
        pollUntil(rebinding, std::chrono::seconds{250}, [&] {
            return rebinding.stack.dhcpClient.state == DhcpState::rebinding;
        });
        rebinding.deliver(dhcpReply(nak, rebinding.xid()));
        check(rebinding.stack.dhcpClient.state != DhcpState::rebinding && !rebinding.bound()
                && rebinding.ip() == noAddress,
              "rebinding: any server's NAK withdraws the address");
    }
    {
        Client verifying;
        verifying.fullExchange(Reply{});
        verifying.stack.attachedAgain(FuzzClock::now());
        verifying.tick(poll);
        verifying.deliver(dhcpReply(nak, verifying.xid()));
        check(!verifying.bound() && verifying.ip() == noAddress,
              "a new attachment's question: any server's NAK withdraws the address");
    }
    {
        Client renewing;
        renewing.fullExchange(soonRenewed);
        pollUntil(renewing, std::chrono::seconds{150}, [&] {
            return renewing.stack.dhcpClient.state == DhcpState::renewing;
        });
        auto const rejected = renewing.stack.host.stats.dhcpRepliesRejected;
        renewing.deliver(dhcpReply(nak, renewing.xid()));
        check(
          renewing.stack.dhcpClient.state == DhcpState::renewing && renewing.bound()
            && renewing.stack.host.stats.dhcpRepliesRejected == rejected + 1,
          "renewing: a NAK from another address than the lease's server is rejected, and counted");
    }
}

// An ACK without a server identifier breaks section 4.3.1's table 3 (it MUST carry one), and the client still has to
// know whom its renewal goes to: the server the REQUEST named, else whoever sent the ACK. It was the last OFFER's
// server, a lease or a network ago - and once restart() forgot that one, nobody: the renewal went to 0.0.0.0 as a
// broadcast, and no answer to it was taken until T2.
void testAnAcknowledgementWithoutAServerIdentifierIsTheSenders() {
    {
        Client client;
        client.fullExchange(Reply{});
        client.stack.dhcpClient.restart();
        auto const from = client.dhcpSent.size();
        pollUntil(client, std::chrono::seconds{5}, [&] { return client.dhcpSent.size() > from; });
        Reply ack{.type = DHCPMessageType::ack, .lease = 120};
        ack.withServerId = false;
        client.deliver(dhcpReply(ack, client.xid()));
        client.settle();
        check(client.bound() && client.stack.dhcpClient.leaseServer == serverIp,
              "INIT-REBOOT's ACK without a server identifier: the lease is the sender's");
        auto const mark = client.dhcpSent.size();
        pollUntil(client, std::chrono::seconds{70}, [&] { return client.dhcpSent.size() > mark; });
        check(client.dhcpSent.size() > mark
                && formOf(client.dhcpSent[mark].frame).destination == serverIp,
              "  the renewal is unicast to it");
        auto const renewAt = client.stack.dhcpClient.renewAt;
        client.deliver(dhcpReply(ack, client.xid()));
        check(client.stack.dhcpClient.state == DhcpState::bound
                && client.stack.dhcpClient.renewAt > renewAt,
              "  its acknowledgement is taken");
    }
    {
        Client relayed;
        relayed.deliver(dhcpReply(Reply{.type = DHCPMessageType::offer}, relayed.xid()));
        Reply ack{.type = DHCPMessageType::ack};
        ack.server = Ipv4Address{"192.0.2.254"};   // a relay agent (RFC 2131 section 4.1, 'giaddr')
        ack.withServerId = false;
        relayed.deliver(dhcpReply(ack, relayed.xid()));
        relayed.settle();
        check(relayed.bound() && relayed.stack.dhcpClient.leaseServer == serverIp,
              "after an OFFER, an ACK without one is the named server's, even through a relay");
    }
    {
        Client client;
        client.fullExchange(soonRenewed);
        pollUntil(client, std::chrono::seconds{250}, [&] {
            return client.stack.dhcpClient.state == DhcpState::rebinding;
        });
        Reply other  = soonRenewed;
        other.server = otherServerIp;
        client.deliver(dhcpReply(other, client.xid()));
        auto const mark = client.dhcpSent.size();
        pollUntil(client, std::chrono::seconds{150}, [&] { return client.dhcpSent.size() > mark; });
        other.withServerId = false;
        client.deliver(dhcpReply(other, client.xid()));
        check(client.stack.dhcpClient.state == DhcpState::bound
                && client.stack.dhcpClient.leaseServer == otherServerIp,
              "rebound by another server, its ACK without one keeps the lease its, not the last "
              "OFFER's server's");
        auto const next = client.dhcpSent.size();
        pollUntil(client, std::chrono::seconds{150}, [&] { return client.dhcpSent.size() > next; });
        check(client.dhcpSent.size() > next
                && formOf(client.dhcpSent[next].frame).destination == otherServerIp,
              "  and the next renewal goes to it");
    }
}

// ---- a frame parked for a neighbour when the address goes -----------------------------------------------------
//
// A datagram to a neighbour whose hardware address is not known yet waits in the ARP cache, built whole, our address
// in it as its source (NeighborCache). RFC 2131 section 4.4.5: when the lease ends - its time over, a NAK, a renewal
// acknowledged with a lease of 0 - the client "MUST ... stop using the address"; another address in its place is the
// same for the old one. The frame waiting then went out when the neighbour answered, from the address that went: to
// the neighbour, a datagram from whoever holds that address now. It is dropped where it waits, and counted
// (neighbor_parked_source_gone) - on the first pass after the change, or when the answer comes before that pass.

Ipv4Address const parkedFor{"192.0.2.60"};
MacAddress const  parkedForMac{"02:00:00:00:00:60"};

// The ARP reply of who has `from` to a question from `to` (RFC 826), to our hardware address.
std::vector<std::byte> arpReplyTo(Ipv4Address to,
                                  Ipv4Address from = parkedFor) {
    std::vector<std::byte> frame(14 + 28, std::byte{0});
    std::ranges::copy(DhcpConfig::mac.octets, frame.begin());
    std::ranges::copy(parkedForMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0806);
    storeBigEndian<std::uint16_t>(frame, 14, 1);            // Ethernet
    storeBigEndian<std::uint16_t>(frame, 14 + 2, 0x0800);   // IPv4
    frame[14 + 4] = std::byte{6};
    frame[14 + 5] = std::byte{4};
    storeBigEndian<std::uint16_t>(frame, 14 + 6, 2);   // reply
    std::ranges::copy(parkedForMac.octets, frame.begin() + 14 + 8);
    std::ranges::copy(from.octets, frame.begin() + 14 + 14);
    std::ranges::copy(DhcpConfig::mac.octets, frame.begin() + 14 + 18);
    std::ranges::copy(to.octets, frame.begin() + 14 + 24);
    return frame;
}

// Up to the renewal at T1 of a two-minute lease: a REQUEST to the server, which the changes below answer.
void untilTheRenewal(Client& client) {
    auto const boundAt = FuzzClock::now();
    while(sentSince(client, DHCPMessageType::request, boundAt) == 0
          && FuzzClock::now() - boundAt < std::chrono::seconds{90})
    {
        client.tick(std::chrono::milliseconds{500});
    }
}

// An address of a lease is the host's no longer than the lease (RFC 2131 section 4.4.5: once it has expired the
// client "MUST immediately stop any other network processing"), and what ends it is the client's deadline. While
// the client probes for another address, or asks for one after a conflict, it holds the old address and no longer
// counts as bound; a restart from there forgot the deadline and left the address: the host used it, and answered
// for it, until the next lease or the link's end.
void testAnAddressIsNeverHeldWithoutItsLease() {
    constexpr std::chrono::seconds lease{120};
    Ipv4Address const              another{"192.0.2.78"};
    // Nobody answers from here on, for five leases: how long the address was held with no deadline watching it, and
    // whether it is held at the end.
    auto const passes = [&](Client& client, char const* what) {
        std::chrono::milliseconds           unwatched{0};
        constexpr std::chrono::milliseconds step{500};
        for(std::chrono::milliseconds time{0}; time < 5 * lease; time += step) {
            client.tick(step);
            if(!client.ip().isUnspecified() && !client.stack.dhcpClient.leaseExpiresAt.set()) {
                unwatched += step;
            }
        }
        check(unwatched == std::chrono::milliseconds{0},
              std::string{what} + ": the address was held for " + std::to_string(unwatched.count())
                + " ms with no lease");
        check(client.ip().isUnspecified(), "  and is gone when its lease is over");
    };
    // The renewal is acknowledged with another address: the old one is kept while the new one is probed for.
    auto const probesForAnother = [&](Client& client, bool refused) {
        client.fullExchange(Reply{.lease = 120});
        untilTheRenewal(client);
        client.refusesProbes = refused;
        client.deliver(
          dhcpReply(Reply{.type = DHCPMessageType::ack, .yourIp = another, .lease = 120},
                    client.xid()));
        check(client.stack.dhcpClient.state == DhcpState::probing && client.ip() == Reply{}.yourIp,
              "precondition: probing for another address, the lease before still held");
    };
    {
        // The link takes no probe for the new address: it is given up after declineWait.
        Client client;
        probesForAnother(client, true);
        passes(client, "the new address could not be probed for");
        check(client.stack.host.stats.dhcpLeasesRefused == 1
                && UcLogShim::taken("dhcp: {} could not be probed for") == 1,
              "  (it was given up, and that is logged)");
    }
    {
        // Somebody has the new address: a DECLINE, the pause of section 3.1, step 5 - the old lease runs on - and
        // the next server's NAK.
        Client client;
        probesForAnother(client, false);
        auto objection = arpReplyTo(Ipv4Address{}, another);
        client.stack.onFrame(objection, FuzzClock::now());
        auto const declinedAt = FuzzClock::now();
        for(int i = 0; i < 60 && sentSince(client, DHCPMessageType::discover, declinedAt) == 0; ++i)
        {
            client.tick(std::chrono::milliseconds{250});
        }
        check(client.stack.host.stats.dhcpDeclinesSent == 1 && client.ip() == Reply{}.yourIp
                && client.stack.dhcpClient.leaseExpiresAt.set(),
              "declined: the lease before is still held, and its end watched");
        client.deliver(
          dhcpReply(Reply{.type = DHCPMessageType::offer, .yourIp = another}, client.xid()));
        client.deliver(dhcpReply(Reply{.type = DHCPMessageType::nak}, client.xid()));
        check(client.stack.host.stats.dhcpNaksReceived == 1, "precondition: a NAK to the REQUEST");
        passes(client, "a NAK after a conflict");
    }
    {
        // The application's own restart() of a client that is bound.
        Client client;
        client.fullExchange(Reply{.lease = 120});
        check(client.bound(), "precondition: bound");
        client.stack.dhcpClient.restart();
        check(client.ip().isUnspecified(), "restart() takes the address with the lease");
        passes(client, "a restart while bound");
    }
    {
        // An address no lease brought is the application's.
        Client client;
        client.stack.host.ip = another;
        client.stack.dhcpClient.restart();
        check(client.ip() == another, "one the application wrote, with no lease, is left alone");
    }
}

// The client takes a reply in its own pass, after the cache's: the passes up to the one that moves the address.
void untilTheAddressMoves(Client& client) {
    auto const held = client.ip();
    for(int i = 0; i < 40 && client.ip() == held; ++i) {
        client.tick(std::chrono::milliseconds{50});
    }
}

// `before` brings the client to the moment, `change` takes the address (or, `goes` false, keeps it); with `atOnce`
// the neighbour answers right after it, before a pass of the stack has looked.
template<typename Before,
         typename Change>
void testAFrameParkedWhenTheAddressGoes(char const* what,
                                        bool        atOnce,
                                        Before&&    before,
                                        Change&&    change,
                                        bool        goes = true) {
    std::printf("a datagram waits for its neighbour when %s%s\n",
                what,
                atOnce ? "; the neighbour answers before the next pass" : "");
    Client client;
    client.fullExchange(Reply{.lease = 120});
    check(client.bound(), "precondition: bound");
    before(client);
    auto const                     held   = client.ip();
    auto                           socket = client.stack.openUdp(5000, PortClass::service);
    std::array<std::byte, 8> const datagram{};
    (void)socket.sendTo(UdpEndpoint{IpAddr{parkedFor}, 9}, std::span<std::byte const>{datagram});
    check(client.stack.arp.pendingFor(parkedFor) && client.discardFrom.empty(),
          "precondition: the datagram waits for the neighbour's hardware address");
    auto const counted = client.stack.host.stats.neighborParkedSourceGone;
    change(client);
    if(atOnce) {
        auto answer = arpReplyTo(held);
        client.stack.onFrame(answer, FuzzClock::now());
    } else {
        client.tick(std::chrono::milliseconds{50});
        if(goes) {
            check(client.stack.host.stats.neighborParkedSourceGone == counted + 1
                    && !client.stack.arp.pendingFor(parkedFor),
                  "dropped on the first pass after the change, before any answer");
        }
        client.deliver(arpReplyTo(held));
    }
    for(int i = 0; i < 4; ++i) { client.tick(std::chrono::milliseconds{50}); }
    if(!goes) {
        check(
          client.ip() == held && client.discardFrom.size() == 1
            && client.discardFrom.front() == held
            && client.stack.host.stats.neighborParkedSourceGone == counted,
          "the control - the address kept: the datagram leaves from it when the neighbour answers");
        return;
    }
    check(!(client.ip() == held), "precondition: the address went");
    check(client.discardFrom.empty(),
          "nothing leaves from the address that went (" + std::to_string(client.discardFrom.size())
            + " datagrams did)");
    check(client.stack.host.stats.neighborParkedSourceGone == counted + 1
            && !client.stack.arp.pendingFor(parkedFor),
          "the datagram is dropped where it waited, and counted");
}

void testAFrameParkedWhenTheAddressGoesIsDropped() {
    for(bool const atOnce : {false, true}) {
        testAFrameParkedWhenTheAddressGoes(
          "the lease runs out",
          atOnce,
          [](Client& client) {
              // A second before the end: the renewals unanswered, the frame parked just before.
              while(!client.stack.dhcpClient.leaseExpiresAt.reached(FuzzClock::now()
                                                                    + std::chrono::seconds{1}))
              {
                  client.tick(std::chrono::milliseconds{100});
              }
          },
          [](Client& client) {
              // The pass that ends the lease runs the client after the cache: the answer can come before the
              // cache's next look.
              for(int i = 0; i < 30 && client.bound(); ++i) {
                  client.tick(std::chrono::milliseconds{50});
              }
          });
        testAFrameParkedWhenTheAddressGoes(
          "a NAK answers the renewal",
          atOnce,
          untilTheRenewal,
          [](Client& client) {
              auto nak = dhcpReply(Reply{.type = DHCPMessageType::nak}, client.xid());
              client.stack.onFrame(nak, FuzzClock::now());
              untilTheAddressMoves(client);
          });
        testAFrameParkedWhenTheAddressGoes(
          "the renewal is acknowledged with a lease of 0",
          atOnce,
          untilTheRenewal,
          [](Client& client) {
              auto ack = dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = 0}, client.xid());
              client.stack.onFrame(ack, FuzzClock::now());
              untilTheAddressMoves(client);
          });
        testAFrameParkedWhenTheAddressGoes("the renewal brings another address",
                                           atOnce,
                                           untilTheRenewal,
                                           [](Client& client) {
                                               auto ack = dhcpReply(
                                                 Reply{.type   = DHCPMessageType::ack,
                                                       .yourIp = Ipv4Address{"192.0.2.78"},
                                                       .lease  = 120},
                                                 client.xid());
                                               client.stack.onFrame(ack, FuzzClock::now());
                                               // Probed first (RFC 5227 section 2.1), then the address is
                                               // the host's in place of the old one.
                                               untilTheAddressMoves(client);
                                           });
        // The lease goes with the link (NetStack::onLinkLost), and the frame with the cache: counted as one whose
        // source went, the addresses gone first.
        testAFrameParkedWhenTheAddressGoes(
          "the link is lost",
          atOnce,
          [](Client&) {},
          [](Client& client) { client.stack.onLinkLost(FuzzClock::now()); });
    }
    testAFrameParkedWhenTheAddressGoes(
      "the renewal keeps the address",
      false,
      untilTheRenewal,
      [](Client& client) {
          auto ack = dhcpReply(Reply{.type = DHCPMessageType::ack, .lease = 120}, client.xid());
          client.stack.onFrame(ack, FuzzClock::now());
      },
      /*goes=*/false);
}

}   // namespace

int main() {
    // What these cases provoke on purpose, said so (the shim fails a warning no test expected): refused offers
    // (unusable addresses, a non-contiguous mask, a lease over before its probe), NAKs, expired leases, an address in
    // use on the link, a reply from a server not asked, and the silence watch restarting the link.
    UcLogShim::allow("dhcp: refusing unusable offered address");
    UcLogShim::allow("dhcp: refusing non-contiguous subnet mask");
    UcLogShim::allow("dhcp: lease expired");
    UcLogShim::allow("dhcp: NAK - address withdrawn");
    UcLogShim::allow("net: frames out and nothing in");
    UcLogShim::allow("dhcp: {} is in use on the link");
    UcLogShim::allow("dhcp: reply from {} but we asked {}");
    UcLogShim::allow("dhcp: lease over before it could be used");
    std::printf("DHCP client\n");
    testANormalLeaseIsAccepted();
    testTheFirstDiscoverWaitsARandomTime();
    testAReturningClientAsksWithoutARandomWait();
    testTheBroadcastCarriesTheWholeMessage();
    testABroadcastDatagramIsWrittenWholeIntoAUsedPacket();
    testAnUnspecifiedAddressIsRefused();
    testABroadcastAddressIsRefused();
    testAMulticastAddressIsRefused();
    testALoopbackAddressIsRefused();
    testTheSubnetBroadcastIsRefused();
    testTheNetworkAddressIsRefused();
    testTheBroadcastTestFollowsTheMask();
    testANonContiguousSubnetMaskIsRefused();
    testAReplyCarryingOptionsWeDoNotModelStillBinds();
    testAnOptionTooShortToDecodeIsSkipped();
    testAReplyWithoutTheOptionalTimersStillBinds();
    testARenewalIsUnicastToTheServerThatGrantedTheLease();
    testAnAttachmentChangeAsksTheServerAtOnce();
    testAnExpiredLeaseReleasesTheAddress();
    testRestartMakesTheClientAskAgain();
    testANakSendsTheClientBackToInitAtOnce();
    testAServerThatOffersAndRefusesIsAskedLessAndLess();
    testTheServersT1AndT2AreHonoured();
    testTheDefaultTimersAreFuzzed();
    testATimerTheServerSetsLateKeepsT2AfterT1();
    testT2KeepsItsMarginAfterAServersT1NearTheEnd();
    testT2KeepsItsMarginInEveryShortLease();
    testTheRenewalIsSentTwiceBeforeAShortLeaseRebinds();
    testEachClientRenewsAndRebindsAtItsOwnTimes();
    testAnUnansweredRenewalRebindsByBroadcastAtT2();
    testAnAddressInUseOnTheLinkIsDeclined();
    testANewLeaseIsAnnouncedAndAStrangerCannotAckIt();
    testANewLeaseIsAnnouncedTwice();
    testRepliesAndLeasesThatAreNotTakenAreCounted();
    testALeaseWithoutARouterIsTaken();
    testALeaseWithoutARouterClearsTheGatewayBefore();
    testTheResolverGoesWithItsLease();
    testAnUnansweredDiscoverBacksOffRatherThanFlooding();
    testRetransmissionsFollowRfc2131();
    testAReplyWithTheWrongTransactionIdIsIgnored();
    testAZeroLeaseIsRefused();
    testARenewalAnsweredWithAZeroLeaseEndsIt();
    testALeaseUnderAMinuteIsHeldOnlyThatLong();
    testALeaseThatEndsBeforeItsProbeIsRefused();
    testALeaseOfOneSecondIsRenewedAtHalfOfIt();
    testAnAckWithoutAMaskDoesNotBindHalfAConfiguration();
    testAShortLeaseWithItsFirstTwoRenewalsLost();
    testAClientNobodyAnswersSaysSoAfterItsWindow();
    testEveryVerdictInARowDoublesTheWindow();
    testOneUnansweredRequestIsNoVerdict();
    testAReplyThatIsOursEndsTheSilence();
    testAStrangersReplyDoesNotEndTheSilence();
    testAClientThatHoldsALeaseIsNotSilent();
    testAnInitRebootCountsFromItsRequestAndItsAckIsAnAnswer();
    testANewAttachmentAsksAtOnceAndCountsAnew();
    testANewAttachmentAsksForTheLeaseThatIsHeld();
    testALeaseNobodyAnswersForIsAVerdictAndStands();
    testEveryAttachmentAsksForTheLeaseAgainInTheDoubledWindow();
    testANakOnANewAttachmentTakesTheClientBackToInit();
    testTheRenewalIsNotPutOffByAQuestionNobodyAnswers();
    testAnAttachmentWhileTheLeaseIsAskedForAsksAnew();
    testAnotherNetworkStartsFromTheFirstWindow();
    testTheWatchCanBeSwitchedOff();
    testAnUnansweredRequestIsSentFourTimesMoreThenTheClientStartsOver();
    testTheRequestsOwnWaitIsRandomized();
    testAnAcknowledgementOfAnEarlierCopyIsTaken();
    testANakToACopyStartsOver();
    testARenewalCountsItsSecondsFromItsOwnStart();
    testARenewalsLeaseCountsFromItsFirstRequest();
    testARebindingIsAnExchangeOfItsOwn();
    testANewAttachmentsLeaseCountsFromItsFirstRequest();
    testEveryRetransmissionOfALeaseIsRandomized();
    testTheCopiesOfALeaseHalveTheTimeLeftOnceTheDoublingIsAtItsCeiling();
    testANewAttachmentEndsALongWaitOfTheRenewal();
    testAnInitRebootIsAnsweredByWhicheverServerHoldsTheBinding();
    testOnlyTheServerAskedMayRefuseTheRequestAfterAnOffer();
    testAnAcknowledgementWithoutAServerIdentifierIsTheSenders();
    testAnAddressIsNeverHeldWithoutItsLease();
    testAFrameParkedWhenTheAddressGoesIsDropped();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

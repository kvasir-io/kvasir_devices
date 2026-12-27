// The DHCP server, exercised by clients that are not all honest.
//
// In access-point mode this device hands out the addresses for a whole
// network, to clients it has no way to authenticate. Every field a client
// sends - its hardware address, the address it asks for, the message type - is
// chosen by the client, so every decision the server makes on the strength of
// one of them is a decision an attacker can drive.
//
// The lease table is the asset. A client that can take, free or poison a lease
// that is not its own can deny service to everyone else on the network.

#include "HostEnvironment.hpp"
#include "kvasir/Net/DhcpServer.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-66s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Stack  = NetFuzz::NullLink::Stack;
using Server = DhcpServer<Stack>;

using Mac = std::array<std::uint8_t, 6>;

// The lease table is keyed by MacAddress; the test writes hardware addresses
// as plain octets because that is how they go into a BOOTP message.
MacAddress asAddress(Mac const& mac) {
    MacAddress address{};
    std::ranges::transform(mac, address.octets.begin(), [](std::uint8_t octet) {
        return static_cast<std::byte>(octet);
    });
    return address;
}

Mac const clientA{0x02, 0, 0, 0, 0, 0x11};
Mac const clientB{0x02, 0, 0, 0, 0, 0x22};
Mac const attacker{0x02, 0, 0, 0, 0, 0x99};

// A BOOTP request as a client would send it. `requested` is option 50, which
// is how a client names the address it wants.
std::vector<std::byte> clientMessage(DHCPMessageType type,
                                     Mac const&      mac,
                                     Ipv4Address     requested     = Ipv4Address{"0.0.0.0"},
                                     bool            withRequested = true) {
    std::vector<std::byte> out(240, std::byte{0});
    out[0] = std::byte{1};   // BOOTREQUEST
    out[1] = std::byte{1};   // Ethernet
    out[2] = std::byte{6};   // hardware address length
    out[4] = std::byte{0xde};
    out[5] = std::byte{0xad};
    for(std::size_t i = 0; i < 6; ++i) { out[28 + i] = static_cast<std::byte>(mac[i]); }
    auto const cookie = std::bit_cast<std::array<std::byte, 4>>(magicCookieValue);
    std::ranges::copy(cookie, out.begin() + 236);

    auto const put = [&](std::uint8_t code, std::span<std::byte const> value) {
        out.push_back(static_cast<std::byte>(code));
        out.push_back(static_cast<std::byte>(value.size()));
        out.insert(out.end(), value.begin(), value.end());
    };
    std::byte const typeByte = static_cast<std::byte>(static_cast<std::uint8_t>(type));
    put(53, std::span<std::byte const>{&typeByte, 1});
    if(withRequested) { put(50, requested.octets); }
    out.push_back(std::byte{255});
    return out;
}

// Wrap a BOOTP message in Ethernet + IPv4 + UDP addressed to the server, the
// way a client on the network sends it. Driving the real receive path rather
// than calling the handler keeps the test honest about what is reachable.
std::vector<std::byte> toServer(std::vector<std::byte> const& boot,
                                Mac const&                    fromMac,
                                Ipv4Address                   source = Ipv4Address{"0.0.0.0"},
                                Ipv4Address broadcast = Ipv4Address{"255.255.255.255"}) {
    std::vector<std::byte> udp(8 + boot.size(), std::byte{0});
    storeBigEndian<std::uint16_t>(udp, 0, 68);
    storeBigEndian<std::uint16_t>(udp, 2, 67);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(boot, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(source, broadcast, 17, udp));

    std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = std::byte{0xff}; }
    for(std::size_t i = 0; i < 6; ++i) { frame[6 + i] = static_cast<std::byte>(fromMac[i]); }
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);

    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
    frame[14 + 8] = std::byte{64};
    frame[14 + 9] = std::byte{17};
    std::ranges::copy(source.octets, frame.begin() + 14 + 12);
    std::ranges::copy(broadcast.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(udp, frame.begin() + 14 + 20);
    return frame;
}

// The server plus the stack it borrows its pool and address from.
struct Ap {
    NetFuzz::NullLink link;
    Server            server{link.stack};

    Ap() {
        FuzzClock::reset();
        server.start(Server::Config{.poolBase  = Ipv4Address{"198.51.100.10"},
                                    .poolSize  = 4,
                                    .leaseTime = std::chrono::seconds{3600}});
        server.service(NetFuzz::tick());   // binds the socket
    }

    Ap(Ap const&)            = delete;
    Ap& operator=(Ap const&) = delete;

    void deliver(std::vector<std::byte> const& boot,
                 Mac const&                    fromMac) {
        auto frame = toServer(boot, fromMac);
        link.receive(frame);
        server.service(NetFuzz::tick());
    }

    [[nodiscard]] Ipv4Address addressOf(std::uint8_t index) const {
        auto octets = server.cfg.poolBase.octets;
        octets[3]   = static_cast<std::byte>(std::to_integer<std::uint8_t>(octets[3]) + index);
        return Ipv4Address{octets};
    }

    // Give `mac` a lease on pool slot `index`, the way a completed
    // DISCOVER/REQUEST exchange would. Written directly because commit() is
    // private and this is setup, not the behaviour under test.
    void grant(std::uint8_t index,
               Mac const&   mac) {
        server.leases.commit(index, asAddress(mac), FuzzClock::now() + std::chrono::seconds{3600});
    }

    [[nodiscard]] bool leaseHeldBy(std::uint8_t index,
                                   Mac const&   mac) const {
        return server.leases.used(index, FuzzClock::now())
            && server.leases.holder(index) == asAddress(mac);
    }

    // Which slots are free right now - the observable the allocator drives.
    [[nodiscard]] std::size_t freeSlots() const {
        return server.cfg.poolSize - server.leases.usedCount(FuzzClock::now());
    }
};

// ---------------------------------------------------------------------------

// Option `code` in the DHCP reply that is the last frame sent, if any.
std::optional<std::vector<std::byte>> replyOption(NetFuzz::NullLink const& link,
                                                  std::uint8_t             code) {
    auto const& f = link.lastFrame;
    if(f.size() < 14 + 20 + 8 + 240 + 4) { return std::nullopt; }
    if(f[14 + 9] != std::byte{17}) { return std::nullopt; }
    auto const opts = std::span<std::byte const>{f}.subspan(14 + 20 + 8 + 240);
    for(std::size_t i = 0; i + 1 < opts.size();) {
        auto const c = std::to_integer<std::uint8_t>(opts[i]);
        if(c == 255) { break; }
        if(c == 0) {
            ++i;
            continue;
        }
        auto const len = std::to_integer<std::size_t>(opts[i + 1]);
        if(i + 2 + len > opts.size()) { break; }
        if(c == code) {
            return std::vector<std::byte>(opts.begin() + static_cast<std::ptrdiff_t>(i + 2),
                                          opts.begin() + static_cast<std::ptrdiff_t>(i + 2 + len));
        }
        i += 2 + len;
    }
    return std::nullopt;
}

void testAnInformIsAnsweredWithoutALeaseTime() {
    // RFC 2131 section 4.3.5: the client already has an address and asks
    // only for configuration; the ACK "MUST NOT" carry a lease expiration
    // time. It used to.
    Ap ap;
    ap.link.lastFrame.clear();
    ap.deliver(clientMessage(DHCPMessageType::inform, clientA, Ipv4Address{"0.0.0.0"}, false),
               clientA);
    check(replyOption(ap.link, 53).has_value(), "an INFORM is answered");
    check(replyOption(ap.link, 1).has_value() && replyOption(ap.link, 3).has_value(),
          "with the subnet mask and router");
    check(!replyOption(ap.link, 51).has_value(), "and without a lease time");
    check(ap.freeSlots() == 4, "and it consumed no lease");
}

void testAnInformFromAConfiguredClientIsAnsweredToItsAddress() {
    // RFC 2131 section 4.3.5: "The server responds to a DHCPINFORM message by sending a DHCPACK message
    // directly to the address given in the 'ciaddr' field of the DHCPINFORM message. The server MUST NOT send
    // a lease expiration time to the client and SHOULD NOT fill in 'yiaddr'."
    Ap                ap;
    Ipv4Address const client{"192.0.2.77"};   // configured by hand, inside the server's subnet
    Ipv4Address const server = ap.link.stack.host.ip;
    ap.link.stack.arp.insert(client, asAddress(clientA), FuzzClock::now());

    auto inform = clientMessage(DHCPMessageType::inform, clientA, Ipv4Address{"0.0.0.0"}, false);
    std::ranges::copy(client.octets, inform.begin() + 12);   // ciaddr, RFC 2131 figure 1
    ap.link.lastFrame.clear();
    auto frame = toServer(inform, clientA, client, server);
    ap.link.receive(frame);
    ap.server.service(NetFuzz::tick());

    auto const& f = ap.link.lastFrame;
    check(replyOption(ap.link, 53) == std::vector<std::byte>{std::byte{5}}, "the INFORM is ACKed");
    bool const toTheClient
      = f.size() > 14 + 20
     && std::ranges::equal(std::span{f}.subspan(0, 6), asAddress(clientA).octets)
     && std::ranges::equal(std::span{f}.subspan(14 + 16, 4), client.octets);
    check(toTheClient, "to the client's own address, not to broadcast");
    bool const noYiaddr
      = f.size() > 14 + 20 + 8 + 20
     && std::ranges::all_of(std::span{f}.subspan(14 + 20 + 8 + 16, 4),
                            [](std::byte octet) { return octet == std::byte{0}; });
    check(noYiaddr, "with 'yiaddr' left empty");
    check(!replyOption(ap.link, 51).has_value(), "and without a lease time");
}

void testAServerWithoutAnAddressStaysSilent() {
    // It used to answer with 0.0.0.0 as server identifier, router and DNS,
    // and a zero subnet made it refuse every address while still replying
    // Until the role has configured the host, no replies.
    Ap ap;
    ap.link.stack.host.ip     = Ipv4Address{};
    ap.link.stack.host.subnet = SubnetMask{};
    ap.link.lastFrame.clear();
    ap.link.transmitted = 0;
    ap.deliver(clientMessage(DHCPMessageType::discover, clientA), clientA);
    check(!replyOption(ap.link, 53).has_value(), "an unaddressed server answers nothing");
    // Addressed again: it serves.
    ap.link.stack.host.ip     = Ipv4Address{"198.51.100.1"};
    ap.link.stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};
    ap.deliver(clientMessage(DHCPMessageType::discover, clientA), clientA);
    auto const sid = replyOption(ap.link, 54);
    check(sid.has_value() && sid->size() == 4 && (*sid)[3] == std::byte{1},
          "once addressed it serves, naming itself");
}

void testTheHarnessGrantsAndReadsALease() {
    // Positive control for everything below: if granting does not take, then
    // "the attacker could not steal it" proves nothing.
    Ap ap;
    ap.grant(0, clientA);
    check(ap.leaseHeldBy(0, clientA), "a granted lease is held by the client it was granted to");
    check(!ap.leaseHeldBy(0, attacker), "and is not reported as held by anyone else");
}

void testThePoolNeverHandsOutABroadcastOrNetworkAddress() {
    // The pool is a base plus a count, and nothing stops that count running
    // past the end of the subnet. 192.0.2.253 + 4 covers .253, .254, .255 and
    // then 192.0.3.0 - so two of the four are addresses no host may hold: the
    // subnet's broadcast, and the network address of the next subnet along.
    //
    // Handing out .255 is the damaging one. A client that accepts it sources
    // every packet from the address the whole subnet answers to, and this
    // device is the one that told it to. It is the same rule the client-side
    // check enforces on an offer (test_dhcp_client.cpp), applied to what we
    // ourselves hand out.
    //
    // Driven through REQUEST rather than DISCOVER on purpose. A REQUEST naming
    // an address is what actually commits a lease, and it does not go through
    // the allocator at all - RFC 2131 section 4.3.2 lets a client in
    // INIT-REBOOT send one with no preceding DISCOVER. Screening only what the
    // server OFFERS would leave this path wide open.
    Ap ap;
    ap.server.start(Server::Config{.poolBase  = Ipv4Address{"192.0.2.253"},
                                   .poolSize  = 4,
                                   .leaseTime = std::chrono::seconds{3600}});
    ap.link.stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};

    std::array<Mac, 4> const clients{
      clientA,
      clientB,
      Mac{0x02, 0, 0, 0, 0, 0x31},
      Mac{0x02, 0, 0, 0, 0, 0x32}
    };
    for(std::uint8_t slot = 0; slot < 4; ++slot) {
        ap.deliver(clientMessage(DHCPMessageType::request, clients[slot], ap.addressOf(slot)),
                   clients[slot]);
    }

    // Positive control first: without it, the two refusals below could be a
    // harness that never reached the server.
    check(ap.leaseHeldBy(0, clients[0]) && ap.leaseHeldBy(1, clients[1]),
          "the usable addresses in the pool (.253, .254) are granted on request");
    check(!ap.server.leases.used(2, FuzzClock::now()),
          "the subnet broadcast (.255) is refused even when asked for by name");
    check(!ap.server.leases.used(3, FuzzClock::now()),
          "so is the address that has run off the end of the subnet");

    // The allocator is screened too, not just the commit. Both usable slots are
    // now taken, so a fresh DISCOVER has nothing left it may legitimately
    // offer - and must answer with silence rather than reaching for .255.
    // "Pool exhausted" is the correct outcome here even though two slots are
    // free, because neither of them is an address a host may hold.
    auto const before = ap.link.transmitted;
    Mac const  late{0x02, 0, 0, 0, 0, 0x33};
    ap.deliver(clientMessage(DHCPMessageType::discover, late, Ipv4Address{"0.0.0.0"}), late);
    check(ap.link.transmitted == before,
          "with the usable slots taken, a discover is not offered the broadcast address");
}

void testAReleaseFromAStrangerIsIgnored() {
    // RELEASE frees the address immediately. The only thing standing between a
    // hostile client and every lease on the network is that the hardware
    // address has to match.
    Ap ap;
    ap.grant(0, clientA);
    ap.deliver(clientMessage(DHCPMessageType::release, attacker, ap.addressOf(0)), attacker);
    check(ap.leaseHeldBy(0, clientA), "a release naming someone else's address is ignored");
}

void testAReleaseFromTheOwnerFreesTheLease() {
    Ap ap;
    ap.grant(0, clientA);
    ap.deliver(clientMessage(DHCPMessageType::release, clientA, ap.addressOf(0)), clientA);
    check(!ap.leaseHeldBy(0, clientA), "the client that holds a lease can release it");
}

void testADeclineFromAStrangerDoesNotPoisonALease() {
    // DECLINE means "the address you gave me is already in use". A server acts
    // on it by taking the address out of service, which is exactly why it must
    // only be honoured from the client that was offered it.
    //
    // The check was written as `mac matches OR the message is a DECLINE`, so
    // the hardware address was not checked for a DECLINE at all. Any client
    // could walk the pool with one DECLINE per address, wipe every lease and
    // hold the whole network out of service - repeatable every 300 s.
    Ap ap;
    ap.grant(0, clientA);
    ap.grant(1, clientB);
    ap.deliver(clientMessage(DHCPMessageType::decline, attacker, ap.addressOf(0)), attacker);
    ap.deliver(clientMessage(DHCPMessageType::decline, attacker, ap.addressOf(1)), attacker);

    check(ap.leaseHeldBy(0, clientA), "a decline from a stranger does not free client A's lease");
    check(ap.leaseHeldBy(1, clientB), "nor client B's");
}

void testADeclineFromTheOwnerIsHonoured() {
    // The legitimate case still has to work: a client that finds its address
    // occupied says so, and the server must stop handing that address out.
    Ap ap;
    ap.grant(0, clientA);
    ap.deliver(clientMessage(DHCPMessageType::decline, clientA, ap.addressOf(0)), clientA);
    check(!ap.leaseHeldBy(0, clientA), "the client that holds an address can decline it");

    // And it is poisoned rather than immediately reusable: still "used" from
    // the allocator's point of view, for the 300 s penalty.
    check(ap.server.leases.used(0, FuzzClock::now()),
          "a declined address stays out of service rather than being reused at once");
}

// The DHCP message types of RFC 2132 section 9.6, spelled here rather than read from the code under test.
constexpr std::uint8_t dhcpOffer = 2;
constexpr std::uint8_t dhcpAck   = 5;
constexpr std::uint8_t dhcpNak   = 6;

[[nodiscard]] bool lastReplyIs(NetFuzz::NullLink const& link,
                               std::uint8_t             type) {
    return replyOption(link, 53) == std::vector<std::byte>{static_cast<std::byte>(type)};
}

// 'yiaddr' of the last reply (RFC 2131 figure 1: octet 16 of the BOOTP message).
[[nodiscard]] Ipv4Address lastYiaddr(NetFuzz::NullLink const& link) {
    Ipv4Address address{};
    auto const& f = link.lastFrame;
    if(f.size() >= 14 + 20 + 8 + 20) {
        std::ranges::copy(std::span{f}.subspan(14 + 20 + 8 + 16, 4), address.octets.begin());
    }
    return address;
}

void testADeclinedAddressIsNotAvailableToAClientWithAZeroHardwareAddress() {
    // RFC 2131 section 4.3.3: on a DECLINE "the server MUST mark the network address as not available". The pool
    // marked the slot by keeping it used under the key of all zeroes, and that key is also the 'chaddr' of a client
    // sending 00:00:00:00:00:00: to the server that client held the declined address. A REQUEST for it was ACKed,
    // a DISCOVER was offered it, and a RELEASE of it ended the poison window at once.
    Mac const zeroMac{0, 0, 0, 0, 0, 0};
    Ap        ap;
    ap.grant(0, clientA);
    ap.deliver(clientMessage(DHCPMessageType::decline, clientA, ap.addressOf(0)), clientA);
    check(ap.server.leases.used(0, FuzzClock::now()),
          "precondition: the declined address is out of service");

    ap.link.lastFrame.clear();
    ap.deliver(clientMessage(DHCPMessageType::request, zeroMac, ap.addressOf(0)), zeroMac);
    check(lastReplyIs(ap.link, dhcpNak), "a REQUEST for it from a 'chaddr' of zeroes is NAKed");
    check(!ap.leaseHeldBy(0, zeroMac), "and does not make that client its holder");

    ap.link.lastFrame.clear();
    ap.deliver(clientMessage(DHCPMessageType::discover, zeroMac), zeroMac);
    check(lastReplyIs(ap.link, dhcpOffer) && lastYiaddr(ap.link) == ap.addressOf(1),
          "a DISCOVER from that client is offered the next free address, not the declined one");

    ap.deliver(clientMessage(DHCPMessageType::release, zeroMac, ap.addressOf(0)), zeroMac);
    check(ap.server.leases.used(0, FuzzClock::now()),
          "a RELEASE of the declined address from that client leaves it out of service");

    // Otherwise it is a client like any other.
    ap.link.lastFrame.clear();
    ap.deliver(clientMessage(DHCPMessageType::request, zeroMac, ap.addressOf(1)), zeroMac);
    check(lastReplyIs(ap.link, dhcpAck) && ap.leaseHeldBy(1, zeroMac),
          "the address it was offered is ACKed and held by it");
}

void testAZeroHardwareAddressCannotDeclineAFreeAddress() {
    // A slot nobody holds - never leased, or given back - was the key of all zeroes too, so that client's DECLINE
    // was "from the holder" for every free address: one DECLINE each took the whole pool out of service for 300 s,
    // the attack testADeclineFromAStrangerDoesNotPoisonALease shuts for every other hardware address.
    Mac const zeroMac{0, 0, 0, 0, 0, 0};
    Ap        ap;
    ap.grant(3, clientB);
    ap.deliver(clientMessage(DHCPMessageType::release, clientB, ap.addressOf(3)), clientB);
    check(!ap.server.leases.used(3, FuzzClock::now()), "precondition: a lease was given back");

    ap.deliver(clientMessage(DHCPMessageType::decline, zeroMac, ap.addressOf(2)), zeroMac);
    ap.deliver(clientMessage(DHCPMessageType::decline, zeroMac, ap.addressOf(3)), zeroMac);
    check(!ap.server.leases.used(2, FuzzClock::now()),
          "a DECLINE from a 'chaddr' of zeroes leaves an address never leased in service");
    check(!ap.server.leases.used(3, FuzzClock::now()), "and one given back");
}

void testAGroupHardwareAddressIsNoClient() {
    // `chaddr` is where the reply goes. A group address there is no station: answered, the server sent a unicast IP
    // packet to the whole group, and kept a lease for it.
    Mac const multicast{0x01, 0x00, 0x5e, 0x01, 0x02, 0x01};
    Mac const everyone{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    Ap        ap;
    for(Mac const& group : {multicast, everyone}) {
        auto const sent = ap.link.transmitted;
        ap.deliver(clientMessage(DHCPMessageType::discover, group), attacker);
        ap.deliver(clientMessage(DHCPMessageType::request, group, ap.addressOf(1)), attacker);
        ap.deliver(clientMessage(DHCPMessageType::inform, group), attacker);
        check(ap.link.transmitted == sent, "a group address as 'chaddr' draws no reply");
        check(!ap.server.leases.used(1, FuzzClock::now()), "and takes no lease");
    }
    auto const sent = ap.link.transmitted;
    ap.deliver(clientMessage(DHCPMessageType::discover, clientA), attacker);
    check(ap.link.transmitted == sent + 1, "control: a station's, sent the same way, is answered");
}

void testARequestForAnAddressOutsideThePoolIsRefused() {
    Ap ap;
    ap.deliver(clientMessage(DHCPMessageType::request, clientA, Ipv4Address{"203.0.113.5"}),
               clientA);
    for(std::uint8_t i = 0; i < ap.server.cfg.poolSize; ++i) {
        check(!ap.leaseHeldBy(i, clientA),
              "a request for an address outside the pool commits nothing (slot " + std::to_string(i)
                + ")");
    }
}

void testARequestCannotTakeALeaseAnotherClientHolds() {
    Ap ap;
    ap.grant(0, clientA);
    ap.deliver(clientMessage(DHCPMessageType::request, attacker, ap.addressOf(0)), attacker);
    check(ap.leaseHeldBy(0, clientA),
          "a request for an address in use by another client is refused");
}

void testTheSameClientAskingTwiceKeepsOneAddress() {
    // A client that reboots and requests again must not consume a second slot,
    // or a pool of four serves two clients.
    Ap ap;
    ap.deliver(clientMessage(DHCPMessageType::request, clientA, ap.addressOf(0)), clientA);
    check(ap.leaseHeldBy(0, clientA), "a client is granted the address it requested");
    check(ap.freeSlots() == 3, "and consumes exactly one slot");

    ap.deliver(clientMessage(DHCPMessageType::request, clientA, ap.addressOf(0)), clientA);
    check(ap.leaseHeldBy(0, clientA), "requesting the same address again keeps it");
    check(ap.freeSlots() == 3, "and still consumes exactly one slot");
}

// RFC 2131 section 3.1, step 2: servers "need not reserve the offered network address, although the protocol will
// work more efficiently if the server avoids allocating the offered network address to another client". Clients that
// DISCOVER together - a link that came up - were all offered the first free address, and all but one NAKed.
void testAnOfferedAddressIsHeldForItsClient() {
    Ap         ap;
    auto const offered = [&ap] {
        auto const& f = ap.link.lastFrame;
        // yiaddr, octets 16-19 of the BOOTP message (RFC 2131 section 2, figure 1).
        std::array<std::byte, 4> yiaddr{};
        if(f.size() >= 14 + 20 + 8 + 20) {
            std::ranges::copy_n(f.begin() + 14 + 20 + 8 + 16, 4, yiaddr.begin());
        }
        return Ipv4Address{yiaddr};
    };
    ap.deliver(clientMessage(DHCPMessageType::discover, clientA, Ipv4Address{"0.0.0.0"}), clientA);
    auto const forA = offered();
    ap.deliver(clientMessage(DHCPMessageType::discover, clientB, Ipv4Address{"0.0.0.0"}), clientB);
    auto const forB = offered();
    check(forA == ap.addressOf(0) && forB == ap.addressOf(1),
          "two clients that DISCOVER one after the other are offered two addresses");
    ap.deliver(clientMessage(DHCPMessageType::discover, clientA, Ipv4Address{"0.0.0.0"}), clientA);
    check(offered() == forA, "a client that DISCOVERs again is offered the address held for it");
    ap.deliver(clientMessage(DHCPMessageType::request, clientB, forB), clientB);
    check(ap.leaseHeldBy(1, clientB), "the second client's REQUEST for its offer is ACKed");
    // The hold lapses: a client that never REQUESTs does not keep the address.
    FuzzClock::advance(Server::offerHold);
    ap.deliver(clientMessage(DHCPMessageType::discover, attacker, Ipv4Address{"0.0.0.0"}),
               attacker);
    check(offered() == forA, "an offer not taken up is free again after offerHold");
}

void testAFullPoolRefusesRatherThanEvicting() {
    Ap ap;
    for(std::uint8_t i = 0; i < ap.server.cfg.poolSize; ++i) {
        Mac const mac{0x02, 0, 0, 0, 0, static_cast<std::uint8_t>(0x30 + i)};
        ap.grant(i, mac);
    }
    check(ap.freeSlots() == 0, "the pool is full");

    // A newcomer must not be able to displace a live lease by asking for it.
    ap.deliver(clientMessage(DHCPMessageType::request, attacker, ap.addressOf(2)), attacker);
    Mac const owner{0x02, 0, 0, 0, 0, 0x32};
    check(ap.leaseHeldBy(2, owner), "a full pool refuses rather than evicting a live lease");

    // And a newcomer that asks for any address gets none - which the server counts: from the client's side a
    // full pool and a dead server are the same silence.
    check(ap.link.stack.host.stats.dhcpServerPoolExhausted == 0,
          "nobody has asked a full pool yet");
    ap.deliver(clientMessage(DHCPMessageType::discover, attacker, Ipv4Address{"0.0.0.0"}),
               attacker);
    check(ap.link.stack.host.stats.dhcpServerPoolExhausted == 1 && ap.freeSlots() == 0,
          "a DISCOVER to a full pool is counted");
}

// A stop keeps the lease table; a start clears it. THE SAME WAY AS THE v6
// SERVER, which is the actual point of this test.
//
// `dhcpd` on a board reported `stopped ... leases 0 v6leases 2` after a run,
// and that was read as the v4 table being cleaned up while the v6 one leaked.
// It was neither: the suite's last test resets the server and then drives v6
// clients only, so the two numbers describe different traffic, not different
// behaviour. Checked on hardware afterwards - both families identical.
//
// This is pinned because the imagined bug has an obvious "fix": clear the
// leases in stop(). Doing it to one server and not the other would create the
// asymmetry that was mistakenly reported, and nothing else would notice.
void testAStopKeepsLeasesAndAStartClearsThem() {
    Ap ap{};
    ap.grant(0, clientA);
    check(ap.server.leases.usedCount(FuzzClock::now()) == 1, "a lease is held");

    ap.server.stop();
    check(ap.server.leases.usedCount(FuzzClock::now()) == 1,
          "stop() KEEPS the lease - a stopped server showing leases is not a leak");

    ap.server.start(Server::Config{.poolBase  = Ipv4Address{"198.51.100.10"},
                                   .poolSize  = 4,
                                   .leaseTime = std::chrono::seconds{3600}});
    check(ap.server.leases.usedCount(FuzzClock::now()) == 0,
          "start() clears it - which is why the retention is harmless");
}

}   // namespace

int main() {
    std::printf("DHCP server\n");
    testTheHarnessGrantsAndReadsALease();
    testAStopKeepsLeasesAndAStartClearsThem();
    testThePoolNeverHandsOutABroadcastOrNetworkAddress();
    testAReleaseFromAStrangerIsIgnored();
    testAReleaseFromTheOwnerFreesTheLease();
    testADeclineFromAStrangerDoesNotPoisonALease();
    testADeclineFromTheOwnerIsHonoured();
    testADeclinedAddressIsNotAvailableToAClientWithAZeroHardwareAddress();
    testAZeroHardwareAddressCannotDeclineAFreeAddress();
    testAGroupHardwareAddressIsNoClient();
    testARequestForAnAddressOutsideThePoolIsRefused();
    testARequestCannotTakeALeaseAnotherClientHolds();
    testTheSameClientAskingTwiceKeepsOneAddress();
    testAnOfferedAddressIsHeldForItsClient();
    testAFullPoolRefusesRatherThanEvicting();
    testAnInformIsAnsweredWithoutALeaseTime();
    testAnInformFromAConfiguredClientIsAnsweredToItsAddress();
    testAServerWithoutAnAddressStaysSilent();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

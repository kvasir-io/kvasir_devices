// The DHCPv6 server - the last header in the stack that no test instantiated.
//
// Its v4 counterpart earns the suspicion this file starts from: DhcpServer had
// never handed out a lease at all when it was first tested, and it gave up two
// more bugs the day it was tested properly. This one is 270 lines of the same
// shape, reachable from a multicast group any station on the link can send to,
// and it was reached by nothing.
//
// The exchanges are built as real Ethernet + IPv6 + UDP frames and put through
// the stack's receive path, so what is tested is what a station can actually
// provoke - not what the handler does when called directly.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Dhcpv6Server.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <utility>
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
    std::printf("  %-72s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Stack  = NetFuzz::NullLink::Stack;
using Server = Dhcpv6Server<Stack>;

// Message and option codes, spelled again here on purpose: a test that reads
// its constants out of the code under test cannot disagree with it.
constexpr std::uint8_t solicit   = 1;
constexpr std::uint8_t advertise = 2;
constexpr std::uint8_t request   = 3;
constexpr std::uint8_t renew     = 5;
constexpr std::uint8_t reply     = 7;
constexpr std::uint8_t release   = 8;
constexpr std::uint8_t decline   = 9;
constexpr std::uint8_t confirm   = 4;

constexpr std::uint16_t optClientid    = 1;
constexpr std::uint16_t optServerid    = 2;
constexpr std::uint16_t optIaNa        = 3;
constexpr std::uint16_t optIaaddr      = 5;
constexpr std::uint16_t optStatusCode  = 13;
constexpr std::uint16_t optRapidCommit = 14;
// RFC 8415 section 21.13 status codes the tests look for.
constexpr std::uint16_t statusNoAddrsAvail = 2;
constexpr std::uint16_t statusNoBinding    = 3;
constexpr std::uint16_t statusSuccess      = 0;
constexpr std::uint16_t statusNotOnLink    = 4;

MacAddress const  clientMac{"02:00:00:00:00:33"};
Ipv6Address const clientLl{"fe80::33"};
Ipv6Address const allDhcpServers{"ff02::1:2"};

// A DUID-LL, which is what a real client sends.
std::vector<std::byte> duidLl(std::uint8_t tag) {
    std::vector<std::byte> duid(10, std::byte{0});
    storeBigEndian<std::uint16_t>(duid, 0, 3);   // DUID-LL
    storeBigEndian<std::uint16_t>(duid, 2, 1);   // Ethernet
    for(std::size_t i = 0; i < 6; ++i) { duid[4 + i] = static_cast<std::byte>(0x40 + tag); }
    return duid;
}

std::vector<std::byte> const clientA = duidLl(1);
std::vector<std::byte> const clientB = duidLl(2);
std::vector<std::byte> const clientC = duidLl(3);

struct MessageOptions {
    std::uint8_t                  type{solicit};
    std::vector<std::byte> const* clientId{&clientA};
    bool                          rapidCommit{false};
    bool                          withIaNa{true};
    std::uint32_t                 iaid{0x11223344};
    // A server id to include. Empty means "no server id option at all".
    std::vector<std::byte> serverId{};
    // An IA Address inside the IA_NA (DECLINE / CONFIRM name one).
    std::optional<Ipv6Address> iaAddress{};
};

void putOption(std::vector<std::byte>&    into,
               std::uint16_t              code,
               std::span<std::byte const> value) {
    std::vector<std::byte> option(4 + value.size());
    storeBigEndian<std::uint16_t>(option, 0, code);
    storeBigEndian<std::uint16_t>(option, 2, static_cast<std::uint16_t>(value.size()));
    std::ranges::copy(value, option.begin() + 4);
    into.insert(into.end(), option.begin(), option.end());
}

// A DHCPv6 client message: 1-byte type, 3-byte transaction id, then options.
std::vector<std::byte> clientMessage(MessageOptions const& options) {
    std::vector<std::byte> message(4, std::byte{0});
    message[0] = static_cast<std::byte>(options.type);
    message[1] = std::byte{0xab};
    message[2] = std::byte{0xcd};
    message[3] = std::byte{0xef};

    putOption(message, optClientid, *options.clientId);
    if(!options.serverId.empty()) { putOption(message, optServerid, options.serverId); }
    if(options.withIaNa) {
        std::vector<std::byte> ia(12, std::byte{0});
        storeBigEndian<std::uint32_t>(ia, 0, options.iaid);
        if(options.iaAddress) {
            std::vector<std::byte> addr(24, std::byte{0});
            std::ranges::copy(options.iaAddress->bytes, addr.begin());
            putOption(ia, optIaaddr, addr);
        }
        putOption(message, optIaNa, ia);
    }
    if(options.rapidCommit) { putOption(message, optRapidCommit, {}); }
    return message;
}

// Ethernet + IPv6 + UDP 546 -> 547, to the all-DHCP-servers group.
std::vector<std::byte> toServer(std::vector<std::byte> const& message) {
    std::vector<std::byte> udp(8 + message.size(), std::byte{0});
    storeBigEndian<std::uint16_t>(udp, 0, 546);
    storeBigEndian<std::uint16_t>(udp, 2, 547);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(message, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4ChecksumV6(clientLl, allDhcpServers, 17, udp));

    std::vector<std::byte>            frame(14 + 40 + udp.size(), std::byte{0});
    std::array<std::uint8_t, 6> const mcast{0x33, 0x33, 0x00, 0x01, 0x00, 0x02};
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = static_cast<std::byte>(mcast[i]); }
    std::ranges::copy(clientMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);

    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(udp.size()));
    frame[14 + 6] = std::byte{17};   // UDP
    frame[14 + 7] = std::byte{64};
    std::ranges::copy(clientLl.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(allDhcpServers.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(udp, frame.begin() + 14 + 40);
    return frame;
}

// What the server sent back, parsed the way a client would read it.
struct Reply {
    bool                   present{false};
    std::uint8_t           type{};
    std::vector<std::byte> clientId;
    std::vector<std::byte> serverId;
    bool                   hasIaNa{false};
    std::uint32_t          iaid{};
    bool                   rapidCommit{false};
    Ipv6Address            address;
    bool                   hasAddress{false};
    // A Status Code option, wherever it sat: top level (Advertise, RFC 8415
    // section 18.3.1) or inside the IA_NA (Reply, section 18.3.2).
    std::optional<std::uint16_t> status;
    bool                         statusInIa{false};
};

struct Ap {
    NetFuzz::NullLink link;
    Server            server{link.stack};
    Reply             last{};

    Ap(Ap const&)            = delete;
    Ap& operator=(Ap const&) = delete;

    Ap() {
        FuzzClock::reset();
        link.stack.host.v6LinkLocal = linkLocalFromMac(link.stack.host.mac);
        link.stack.host.v6Prefix    = Ipv6Address{"2001:db8::"};
        // Dhcpv6Server's own header says it: "the caller must join ff02::1:2
        // (all DHCP servers) so multicast solicits arrive". Without it every
        // solicit is dropped at the IP layer and the server is simply never
        // reached - which is what the positive control below is for.
        (void)link.stack.joinMulticast(IpAddr{allDhcpServers});
        // The reply goes unicast to the client's link-local source, so that has
        // to resolve or what leaves the device is a Neighbor Solicitation.
        link.stack.ndp.insert(clientLl, clientMac, FuzzClock::now());
        server.start(Server::Config{.poolBase      = Ipv6Address{"2001:db8::10"},
                                    .poolSize      = 4,
                                    .validLifetime = std::chrono::seconds{3600}});
        server.service(NetFuzz::tick());   // binds the socket
    }

    // Deliver one client message and capture whatever came back.
    void deliver(std::vector<std::byte> const& message) {
        last = Reply{};
        link.lastFrame.clear();
        auto frame = toServer(message);
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        server.service(NetFuzz::tick());
        parseReply();
    }

    void parseReply() {
        auto const& f = link.lastFrame;
        if(f.size() < 14 + 40 + 8 + 4) { return; }
        if(f[14 + 6] != std::byte{17}) { return; }   // not UDP: an NS or MLD report
        auto const sport = loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 14 + 40);
        if(sport != 547) { return; }

        auto const udpLen
          = loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 14 + 40 + 4);
        if(udpLen < 8 + 4 || 14U + 40U + udpLen > f.size()) { return; }
        auto const body = std::span<std::byte const>{f}.subspan(14 + 40 + 8, udpLen - 8U);

        last.present = true;
        last.type    = std::to_integer<std::uint8_t>(body[0]);
        for(auto const opt : Dhcpv6Options{body.subspan(4)}) {
            switch(opt.code) {
            case optClientid:    last.clientId.assign(opt.value.begin(), opt.value.end()); break;
            case optServerid:    last.serverId.assign(opt.value.begin(), opt.value.end()); break;
            case optRapidCommit: last.rapidCommit = true; break;
            case optIaNa:
                last.hasIaNa = true;
                // IA_NA is {iaid, t1, t2} then nested options; the IAADDR
                // carries the address the client is being given, a Status
                // Code carries the reason it is not.
                if(opt.value.size() >= 12) {
                    last.iaid = loadBigEndian<std::uint32_t>(opt.value, 0);
                    for(auto const nested : Dhcpv6Options{opt.value.subspan(12)}) {
                        if(nested.code == optIaaddr && nested.value.size() >= 16) {
                            std::copy_n(nested.value.begin(), 16, last.address.bytes.begin());
                            last.hasAddress = true;
                        }
                        if(nested.code == optStatusCode && nested.value.size() >= 2) {
                            last.status     = loadBigEndian<std::uint16_t>(nested.value, 0);
                            last.statusInIa = true;
                        }
                    }
                }
                break;
            case optStatusCode:
                if(opt.value.size() >= 2) {
                    last.status = loadBigEndian<std::uint16_t>(opt.value, 0);
                }
                break;
            default: break;
            }
        }
    }

    [[nodiscard]] std::size_t leasesHeld() const {
        return server.leases.usedCount(FuzzClock::now());
    }
};

// ---------------------------------------------------------------------------

void testASolicitIsAdvertisedAndARequestIsAcknowledged() {
    // The positive control for the whole file, and the check the v4 server
    // failed the first time it was written: without it, every "was refused"
    // below could be a harness that never reached the server.
    Ap ap;
    ap.deliver(clientMessage({.type = solicit}));
    check(ap.last.present, "a solicit is answered");
    check(ap.last.type == advertise, "with an advertise");
    check(ap.last.hasAddress, "carrying an address");
    check(ap.last.address == Ipv6Address{"2001:db8::10"}, "the first address in the pool");
    check(ap.last.clientId == clientA, "and the client's own DUID echoed back");
    check(!ap.last.serverId.empty(), "and a server DUID");
    check(ap.leasesHeld() == 0, "an advertise alone commits nothing");

    ap.deliver(clientMessage({.type = request}));
    check(ap.last.present && ap.last.type == reply, "a request is answered with a reply");
    check(ap.last.address == Ipv6Address{"2001:db8::10"}, "naming the same address");
    check(ap.leasesHeld() == 1, "and now the lease is committed");
}

void testRapidCommitLeasesInOneExchange() {
    Ap ap;
    ap.deliver(clientMessage({.type = solicit, .rapidCommit = true}));
    check(ap.last.present && ap.last.type == reply,
          "a solicit with rapid commit is answered with a reply, not an advertise");
    check(ap.last.rapidCommit, "and the reply carries the rapid-commit option back");
    check(ap.leasesHeld() == 1, "the lease is committed in one exchange");
}

void testEachClientGetsItsOwnAddress() {
    Ap ap;
    ap.deliver(clientMessage({.type = request, .clientId = &clientA}));
    auto const first = ap.last.address;
    ap.deliver(clientMessage({.type = request, .clientId = &clientB}));
    auto const second = ap.last.address;

    check(ap.last.present, "the second client is answered too");
    check(!(first == second), "two clients get two different addresses");
    check(ap.leasesHeld() == 2, "and both leases are held");

    // And a client that comes back gets what it had, rather than burning
    // another address every time it renews.
    ap.deliver(clientMessage({.type = renew, .clientId = &clientA}));
    check(ap.last.address == first, "a returning client is given the address it already had");
    check(ap.leasesHeld() == 2, "without consuming another lease");
}

void testThePoolIsNotHandedOutPastItsLastOctet() {
    // leaseAddress() moves only the last octet and truncates. A pool based at
    // ...::fe with four leases runs fe, ff and then WRAPS to ...::00 and
    // ...::01 - so two of the four are addresses in nobody's pool, and one of
    // them is the subnet-router anycast address (RFC 4291 section 2.6.1) that
    // every router on the link answers to.
    Ap ap;
    ap.server.start(Server::Config{.poolBase      = Ipv6Address{"2001:db8::fe"},
                                   .poolSize      = 4,
                                   .validLifetime = std::chrono::seconds{3600}});

    std::vector<std::byte> const* clients[4] = {&clientA, &clientB, &clientC, &clientA};
    std::vector<Ipv6Address>      handed;
    for(int i = 0; i < 3; ++i) {
        ap.deliver(clientMessage({.type = request, .clientId = clients[i]}));
        if(ap.last.hasAddress) { handed.push_back(ap.last.address); }
    }

    check(handed.size() == 2, "only the two addresses that fit inside the /120 are handed out");
    for(auto const& address : handed) {
        auto const lastOctet = std::to_integer<std::uint8_t>(address.bytes[15]);
        check(lastOctet >= 0xfe,
              "each handed-out address is inside the pool (got a ." + std::to_string(lastOctet)
                + ")");
    }
    check(ap.leasesHeld() == 2, "and the wrapped slots are never committed");
}

void testTheSubnetRouterAnycastAddressIsNeverLeased() {
    // The sharpest single case of the wrap: a pool that starts exactly at the
    // subnet-router anycast address. Handing it out puts a host where every
    // router on the link answers.
    Ap ap;
    ap.server.start(Server::Config{.poolBase      = Ipv6Address{"2001:db8::"},
                                   .poolSize      = 3,
                                   .validLifetime = std::chrono::seconds{3600}});
    ap.deliver(clientMessage({.type = request, .clientId = &clientA}));
    check(ap.last.present, "the client is still answered");
    check(!(ap.last.address == Ipv6Address{"2001:db8::"}),
          "but never with the subnet-router anycast address");
    check(ap.last.address == Ipv6Address{"2001:db8::1"}, "it gets the next address instead");
}

void testAReleaseNamingAnotherServerIsIgnored() {
    // RFC 8415 section 18.3.7. Solicits arrive on ff02::1:2, which reaches
    // every DHCPv6 server on the link, so a client releasing its lease with a
    // DIFFERENT server must not drop its lease here - the address would go back
    // in the pool while the client is still using it.
    Ap ap;
    ap.deliver(clientMessage({.type = request, .clientId = &clientA}));
    check(ap.leasesHeld() == 1, "the client holds a lease");
    auto const serverDuid = ap.last.serverId;
    auto const aAddress   = ap.last.address;
    check(!serverDuid.empty(), "and the reply named this server");

    auto const stranger = duidLl(0x7e);
    ap.deliver(clientMessage(
      {.type = release, .clientId = &clientA, .serverId = stranger, .iaAddress = aAddress}));
    check(ap.leasesHeld() == 1, "a release naming another server does not free the lease");
    check(!ap.last.present, "and is not answered");

    ap.deliver(clientMessage({.type = release, .clientId = &clientA, .iaAddress = aAddress}));
    check(ap.leasesHeld() == 1, "nor does one naming no server at all");

    // The owner, naming us, may of course release it.
    ap.deliver(clientMessage(
      {.type = release, .clientId = &clientA, .serverId = serverDuid, .iaAddress = aAddress}));
    check(ap.leasesHeld() == 0, "but the client itself, naming us, releases it");
}

void testAReleaseDoesNotFreeAnotherClientsLease() {
    Ap ap;
    ap.deliver(clientMessage({.type = request, .clientId = &clientA}));
    auto const serverDuid = ap.last.serverId;
    auto const aAddress   = ap.last.address;
    ap.deliver(clientMessage({.type = request, .clientId = &clientB}));
    auto const bAddress = ap.last.address;
    check(ap.leasesHeld() == 2, "two clients hold leases");

    // B names A's address: B does not hold it, so nothing is freed.
    ap.deliver(clientMessage(
      {.type = release, .clientId = &clientB, .serverId = serverDuid, .iaAddress = aAddress}));
    check(ap.leasesHeld() == 2, "B naming A's address frees nothing");

    ap.deliver(clientMessage(
      {.type = release, .clientId = &clientB, .serverId = serverDuid, .iaAddress = bAddress}));
    check(ap.leasesHeld() == 1, "B's release of its own address frees exactly one lease");

    // A renews. That refreshes the lease it already holds rather than taking a
    // second one, so the count stays at one - what matters is that the address
    // is the same one, i.e. B's release did not take A's.
    ap.deliver(clientMessage({.type = renew, .clientId = &clientA}));
    check(ap.leasesHeld() == 1, "A's renew refreshes its lease rather than taking another");
    check(ap.last.address == aAddress, "and A still holds the address it was given");
}

// FNV-1a, 32 bits: the hash the server once kept a lease under instead of the client's DUID.
constexpr std::uint32_t fnv1a32(std::span<std::uint8_t const> data) {
    std::uint32_t hash = 0x811c9dc5U;
    for(std::uint8_t const octet : data) {
        hash ^= octet;
        hash *= 0x01000193U;
    }
    return hash;
}

// Two DUID-LL (type 3, hardware type 1, then the MAC: RFC 8415 section 11.4), MACs 02:00:01:da:07:59 and
// 02:00:07:70:80:00, found by trying MACs in turn until two hashed alike.
constexpr std::array<std::uint8_t, 10>
  duidAlike1{0x00, 0x03, 0x00, 0x01, 0x02, 0x00, 0x01, 0xda, 0x07, 0x59};
constexpr std::array<std::uint8_t, 10>
  duidAlike2{0x00, 0x03, 0x00, 0x01, 0x02, 0x00, 0x07, 0x70, 0x80, 0x00};
static_assert(fnv1a32(duidAlike1) == fnv1a32(duidAlike2) && fnv1a32(duidAlike1) == 0xa16a6c1aU,
              "the two DUIDs collide under the old lease key");

std::vector<std::byte> asBytes(std::array<std::uint8_t,
                                          10> const& octets) {
    std::vector<std::byte> bytes(octets.size());
    std::ranges::transform(octets, bytes.begin(), [](std::uint8_t octet) {
        return std::byte{octet};
    });
    return bytes;
}

void testTwoClientsWhoseDuidsHashAlikeAreTwoClients() {
    // RFC 8415 section 11: servers "MUST only compare DUIDs for equality". The
    // leases were kept under an unkeyed 32-bit hash of the DUID, and two DUIDs
    // with one hash are found in seconds: the second client was then given the
    // first one's address, and could renew or release it as its own.
    auto const first  = asBytes(duidAlike1);
    auto const second = asBytes(duidAlike2);
    Ap         ap;
    ap.deliver(clientMessage({.type = request, .clientId = &first}));
    auto const serverDuid   = ap.last.serverId;
    auto const firstAddress = ap.last.address;
    check(ap.last.hasAddress, "the first client is given an address");

    ap.deliver(clientMessage({.type = request, .clientId = &second}));
    check(ap.last.hasAddress && !(ap.last.address == firstAddress),
          "a second client whose DUID hashes alike is given another address, not the first one's");
    check(ap.leasesHeld() == 2, "and both leases are held");

    ap.deliver(clientMessage(
      {.type = release, .clientId = &second, .serverId = serverDuid, .iaAddress = firstAddress}));
    check(ap.leasesHeld() == 2, "the second cannot release the first one's lease");
    ap.deliver(clientMessage({.type = renew, .clientId = &first}));
    check(ap.last.address == firstAddress, "which the first still holds");
}

void testAReleaseFreesOnlyTheLeaseItNames() {
    // RFC 8415 section 18.3.7: "If the IAs in the message are in a binding for the client and the leases in the
    // IAs have been assigned by the server to those IAs, the server deletes the leases ... The server ignores
    // leases not assigned to the IAs", then "generates a Reply message and includes a Status Code option with
    // the value Success", and "For each IA in the Release message for which the server has no binding
    // information, the server adds an IA option using the IAID from the Release message and includes a Status
    // Code option with the value NoBinding in the IA option."
    Ap ap;
    ap.deliver(clientMessage({.type = request, .clientId = &clientA}));
    auto const serverDuid = ap.last.serverId;
    auto const aAddress   = ap.last.address;
    check(ap.last.hasAddress && ap.leasesHeld() == 1, "the client holds a lease");

    // An address inside the pool that nobody holds, and one outside the pool altogether.
    Ipv6Address const unleased{"2001:db8::13"};
    Ipv6Address const elsewhere{"2001:db8:ffff::1"};
    check(!(unleased == aAddress), "the unleased address is not the client's");

    ap.deliver(clientMessage(
      {.type = release, .clientId = &clientA, .serverId = serverDuid, .iaAddress = unleased}));
    check(ap.leasesHeld() == 1,
          "a release naming an address the client does not hold frees nothing");
    check(ap.last.present && ap.last.type == reply && ap.last.status == statusSuccess
            && !ap.last.statusInIa,
          "and is answered with Success: the client has a binding, the lease is ignored");

    ap.deliver(clientMessage(
      {.type = release, .clientId = &clientA, .serverId = serverDuid, .iaAddress = elsewhere}));
    check(ap.leasesHeld() == 1, "nor does one naming an address outside the pool");

    ap.deliver(clientMessage({.type = release, .clientId = &clientA, .serverId = serverDuid}));
    check(ap.leasesHeld() == 1, "nor one whose IA names no address at all");

    ap.deliver(clientMessage(
      {.type = release, .clientId = &clientA, .serverId = serverDuid, .iaAddress = aAddress}));
    check(ap.leasesHeld() == 0, "the release naming the leased address frees it");
    check(ap.last.present && ap.last.type == reply && ap.last.status == statusSuccess
            && !ap.last.statusInIa,
          "and the Reply carries Status Code Success at the top level");
    check(ap.last.clientId == clientA && ap.last.serverId == serverDuid,
          "with the client's and the server's identifier");
    check(!ap.last.hasAddress, "and no address");

    // The same Release again: the binding is gone.
    ap.deliver(clientMessage({.type      = release,
                              .clientId  = &clientA,
                              .iaid      = 0x55667788,
                              .serverId  = serverDuid,
                              .iaAddress = aAddress}));
    check(ap.last.present && ap.last.type == reply, "a release without a binding is answered");
    check(ap.last.hasIaNa && ap.last.status == statusNoBinding && ap.last.statusInIa,
          "with Status Code NoBinding inside the IA");
    check(ap.last.iaid == 0x55667788U, "under the IAID the Release carried");
    check(!ap.last.hasAddress, "and no other option in it");

    // No IA at all: nothing to have no binding for.
    ap.deliver(clientMessage(
      {.type = release, .clientId = &clientA, .withIaNa = false, .serverId = serverDuid}));
    check(ap.last.present && !ap.last.hasIaNa && ap.last.status == statusSuccess,
          "a release with no IA is answered with Success and no IA");
}

void testARequestNamingAnotherServerIsIgnored() {
    // RFC 8415 section 18.3.2: a REQUEST carrying somebody else's server id
    // means the client chose them, and we must stay silent.
    Ap ap;
    ap.deliver(clientMessage({.type = request, .clientId = &clientA, .serverId = duidLl(0x7e)}));
    check(!ap.last.present, "a request naming another server is not answered");
    check(ap.leasesHeld() == 0, "and commits nothing");
}

void testAnOverLongClientDuidIsRefused() {
    // RFC 8415 section 11 caps a DUID at 128 octets. A longer one does not fit
    // in the reply - which copies the client id back - so what used to go out
    // was a REPLY with no Client Identifier at all. Every client discards that,
    // so the address was committed here and never used there: one lease leaked
    // per attempt, and the client retries for ever.
    Ap                     ap;
    std::vector<std::byte> huge(200, std::byte{0x5a});
    storeBigEndian<std::uint16_t>(huge, 0, 3);
    storeBigEndian<std::uint16_t>(huge, 2, 1);

    ap.deliver(clientMessage({.type = request, .clientId = &huge}));
    check(!ap.last.present, "a request with an over-long DUID is not answered");
    check(ap.leasesHeld() == 0, "and above all does not commit a lease that can never be used");

    // A DUID right at the limit is legal and must still work.
    std::vector<std::byte> atLimit(128, std::byte{0x33});
    storeBigEndian<std::uint16_t>(atLimit, 0, 3);
    storeBigEndian<std::uint16_t>(atLimit, 2, 1);
    ap.deliver(clientMessage({.type = request, .clientId = &atLimit}));
    check(ap.last.present && ap.last.type == reply, "a 128-octet DUID is still served");
    check(ap.last.clientId == atLimit, "and comes back intact in the reply");
}

void testThePoolRunsOutRatherThanWrapping() {
    Ap                           ap;
    std::vector<std::byte> const clients[5]
      = {duidLl(1), duidLl(2), duidLl(3), duidLl(4), duidLl(5)};
    std::size_t answered = 0;
    for(auto const& client : clients) {
        ap.deliver(clientMessage({.type = request, .clientId = &client}));
        if(ap.last.hasAddress) { ++answered; }
    }
    check(answered == 4, "four leases are handed out from a pool of four");
    check(ap.leasesHeld() == 4, "and all four are held");
    // RFC 8415 section 18.3.2: a Request the server cannot satisfy gets a
    // Reply whose IA_NA carries Status Code NoAddrsAvail. This test used to
    // assert silence here - pinning a defect as the intended behaviour. A
    // silent server is indistinguishable from an absent one, so the client
    // retransmits its Request at the maximum interval for ever.
    check(ap.last.present && ap.last.type == reply,
          "the fifth client is answered, not ignored (a duplicate would be worse, silence is not "
          "better)");
    check(!ap.last.hasAddress, "and is given no address");
    check(ap.last.status == statusNoAddrsAvail && ap.last.statusInIa,
          "the Reply's IA_NA carries Status Code NoAddrsAvail");
    check(ap.leasesHeld() == 4, "the refusal did not cost a lease");
}

void testAnExhaustedPoolAdvertisesNoAddrsAvail() {
    // RFC 8415 section 18.3.1: when no address can be offered, the Advertise
    // carries a top-level Status Code NoAddrsAvail (with the two identifiers)
    // rather than nothing, so the client can move on instead of waiting for a
    // server that will never speak.
    Ap                           ap;
    std::vector<std::byte> const clients[5]
      = {duidLl(1), duidLl(2), duidLl(3), duidLl(4), duidLl(5)};
    for(std::size_t i = 0; i < 4; ++i) {
        ap.deliver(clientMessage({.type = request, .clientId = &clients[i]}));
    }
    check(ap.leasesHeld() == 4, "the pool is full");
    ap.deliver(clientMessage({.type = solicit, .clientId = &clients[4]}));
    check(ap.last.present && ap.last.type == advertise, "a fifth Solicit is still answered");
    check(ap.last.status == statusNoAddrsAvail && !ap.last.statusInIa,
          "with a top-level Status Code NoAddrsAvail");
    check(!ap.last.hasIaNa, "and no IA_NA at all");
    check(ap.last.clientId == clients[4], "addressed to that client");
}

void testADeclinePoisonsTheAddressAndAConfirmIsJudged() {
    // RFC 8415 sections 18.3.8 and 18.3.3: a DECLINE
    // used to fall into `default:` and a CONFIRM was answered with a REPLY
    // that said nothing.
    Ap                           ap;
    std::vector<std::byte> const client = duidLl(1);
    ap.deliver(clientMessage({.type = request, .clientId = &client}));
    check(ap.last.hasAddress, "a lease is granted");
    auto const address    = ap.last.address;
    auto const serverDuid = ap.last.serverId;

    ap.deliver(clientMessage(
      {.type = decline, .clientId = &client, .serverId = serverDuid, .iaAddress = address}));
    check(ap.last.present && ap.last.type == reply && ap.last.status == statusSuccess,
          "a DECLINE is acknowledged with Status Success");
    // The declined address is not handed out again: the next client gets a
    // different one.
    std::vector<std::byte> const other = duidLl(2);
    ap.deliver(clientMessage({.type = request, .clientId = &other}));
    check(ap.last.hasAddress && ap.last.address != address,
          "and the declined address is not reissued");

    ap.deliver(clientMessage({.type = confirm, .clientId = &other, .iaAddress = ap.last.address}));
    check(ap.last.present && ap.last.status == statusSuccess,
          "a CONFIRM of an address in the pool: Success");
    ap.deliver(clientMessage(
      {.type = confirm, .clientId = &other, .iaAddress = Ipv6Address{"2001:db8:9999::5"}}));
    check(ap.last.present && ap.last.status == statusNotOnLink,
          "of one from another prefix: NotOnLink");
    ap.deliver(clientMessage({.type = confirm, .clientId = &other}));
    check(!ap.last.present,
          "and a CONFIRM naming no address gets no reply (the server cannot judge it)");
}

void testARenewWithoutABindingIsToldNoBinding() {
    // RFC 8415 section 18.3.4: a Renew for an IA the server has no binding
    // for is answered with NoBinding inside the IA, so the client restarts
    // with a Solicit instead of renewing into the void.
    Ap                           ap;
    std::vector<std::byte> const clients[5]
      = {duidLl(1), duidLl(2), duidLl(3), duidLl(4), duidLl(5)};
    for(std::size_t i = 0; i < 4; ++i) {
        ap.deliver(clientMessage({.type = request, .clientId = &clients[i]}));
    }
    auto const serverDuid = ap.last.serverId;
    ap.deliver(clientMessage({.type = renew, .clientId = &clients[4], .serverId = serverDuid}));
    check(ap.last.present && ap.last.type == reply, "a stranger's Renew is answered");
    check(ap.last.status == statusNoBinding && ap.last.statusInIa,
          "with Status Code NoBinding inside the IA_NA");
    check(!ap.last.hasAddress, "and no address");
}

void testAMessageWithoutAClientIdIsIgnored() {
    // Every DHCPv6 message from a client carries one (RFC 8415 section 16).
    // Without it there is nothing to key a lease on.
    Ap                     ap;
    std::vector<std::byte> message(4, std::byte{0});
    message[0] = static_cast<std::byte>(request);
    std::vector<std::byte> ia(12, std::byte{0});
    putOption(message, optIaNa, ia);

    ap.deliver(message);
    check(!ap.last.present, "a message with no client id is not answered");
    check(ap.leasesHeld() == 0, "and commits nothing");
}

// A stop keeps the lease table; a start clears it. THE SAME WAY AS THE v4
// SERVER - see the twin of this test in test_dhcp_server.cpp for why the pair
// exists rather than either one alone.
void testAStopKeepsLeasesAndAStartClearsThem() {
    Ap ap;
    ap.deliver(clientMessage({.type = solicit}));
    ap.deliver(clientMessage({.type = request}));
    check(ap.leasesHeld() == 1, "a lease is held");

    ap.server.stop();
    check(ap.leasesHeld() == 1,
          "stop() KEEPS the lease - a stopped server showing leases is not a leak");

    ap.server.start(Server::Config{.poolBase      = Ipv6Address{"2001:db8::10"},
                                   .poolSize      = 4,
                                   .validLifetime = std::chrono::seconds{3600}});
    check(ap.leasesHeld() == 0, "start() clears it - which is why the retention is harmless");
}

}   // namespace

int main() {
    // What testADeclinePoisonsTheAddressAndAConfirmIsJudged provokes on purpose (the shim fails a warning
    // no test expected): a Decline.
    UcLogShim::allow("dhcpd6: {} declined by its client");
    std::printf("DHCPv6 server\n");
    testASolicitIsAdvertisedAndARequestIsAcknowledged();
    testAStopKeepsLeasesAndAStartClearsThem();
    testRapidCommitLeasesInOneExchange();
    testEachClientGetsItsOwnAddress();
    testThePoolIsNotHandedOutPastItsLastOctet();
    testTheSubnetRouterAnycastAddressIsNeverLeased();
    testAReleaseNamingAnotherServerIsIgnored();
    testAReleaseDoesNotFreeAnotherClientsLease();
    testTwoClientsWhoseDuidsHashAlikeAreTwoClients();
    testAReleaseFreesOnlyTheLeaseItNames();
    testARequestNamingAnotherServerIsIgnored();
    testAnOverLongClientDuidIsRefused();
    testThePoolRunsOutRatherThanWrapping();
    testAnExhaustedPoolAdvertisesNoAddrsAvail();
    testARenewWithoutABindingIsToldNoBinding();
    testADeclinePoisonsTheAddressAndAConfirmIsJudged();
    testAMessageWithoutAClientIdIsIgnored();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

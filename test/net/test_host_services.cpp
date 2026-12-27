// HostServices - the start-up ordering for mDNS, DNS, SNTP and PTP.
//
// The protocols are tested elsewhere. What is only here is the ORDER, and the
// header says plainly that the order is the content of the file. Three bugs are
// recorded in that comment, all of which look like configuration problems from
// outside the device and none of which had a test:
//
//   * mDNS and PTP need an ADDRESS and nothing else. Starting all four together
//     meant requiring a DNS server for mDNS too, so the whole set stayed dead
//     in access-point mode and on any static-IP network - the two situations
//     where mDNS matters MOST, because `.local` is a station's only way to find
//     the device.
//   * The name lookup RETRIES. A resolver commonly becomes reachable only after
//     the DHCP lease arrives, and a one-shot attempt left SNTP dead for the
//     rest of the boot whenever that ordering was unlucky.
//   * reset() gives the DNS query slot back. There are only two, so leaking one
//     per link cycle wedged the resolver permanently - and because DnsClient
//     holds its ephemeral UDP socket while any slot is non-idle, it burned a
//     socket each time too.
//
// Each of those is a test below, and the last one is the reason this file is
// worth more than its line count: a leak that takes two link cycles to bite is
// exactly what a device test does not reproduce.

#include "HostEnvironment.hpp"
#include "kvasir/Net/HostServices.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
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
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// Four services want five sockets between them (PTP alone takes 319 and 320),
// and the fuzz default of four would make "did it start?" a question about the
// socket table rather than about the ordering under test.
struct ServicesSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 2, .rxBytes = 1024, .txBytes = 1024};
    static constexpr PacketSizing  packets{.count = 12, .largeSlots = 1};
    static constexpr UdpSizing     udp{.sockets = 8, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.dnsQueries = 2, .txStagingFrames = 4};
};

using ServicesTraits = ResolvedTraits<ServicesSizing>;

struct ServicesConfig {
    using Traits = ServicesTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "board";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

using ServicesStack = NetStack<FuzzClock, ServicesConfig>;

Ipv4Address const dnsServer{"192.0.2.1"};
// On the link: "the addresses for RDNSSes in the RDNSS option MAY be link-local addresses" (RFC 8106 section 5.1),
// and this host has no prefix and no router to reach another one by.
Ipv6Address const v6Resolver{"fe80::53"};
MacAddress const  gatewayMac{"02:00:00:00:00:aa"};
// A server the application names itself, on a port of its own: another host than the one the network names.
Ipv4Address const   chosenServer{"192.0.2.77"};
std::uint16_t const chosenPort = 10053;

// Everything HostServices asks an Eth for.
struct HostEth {
    using Clock  = FuzzClock;
    using Stack  = ServicesStack;
    using Traits = ServicesTraits;

    Stack& stack;
};

struct Board {
    ServicesStack stack{NetFuzz::testKey()};
    HostEth       eth{stack};

    std::size_t            transmitted{0};
    std::vector<std::byte> lastFrame;
    // Every UDP destination port seen on the wire, so a test can say "a DNS
    // query went out" rather than "some frame went out".
    std::vector<std::uint16_t> udpPortsSeen;
    // And the same over IPv6: the datagrams to port 53 of the IPv6 resolver.
    std::size_t dnsQueriesSentOverV6{0};
    // The datagrams to the server the application named (chosenServer, chosenPort).
    std::size_t queriesToChosen{0};
    // IPv4 frames from 0.0.0.0 (RFC 791 section 3.1: the source address at octet 12 of the header), and the source
    // of the last DNS question that left.
    std::size_t fromNowhere{0};
    Ipv4Address lastQuestionFrom{};
    // mDNS messages to port 5353 (RFC 6762 section 5) in the order they left: 'q' a query - a probe -, 'r' a
    // response, by RFC 1035 section 4.1.1's QR bit, the top bit of the flags at octet 2 of the message.
    std::string mdnsSent{};
    // The same over IPv6, to ff02::fb (RFC 6762 section 20: the IPv6 zone).
    std::string mdnsSent6{};
    // The IPv4 resolver answers the stack's ARP requests for its address (tick): these tests advance the clock by
    // minutes, longer than a neighbour stays known unconfirmed.
    NetFuzz::NeighborResponder neighbors{};

    bool sink(Packet<ServicesTraits>&& frame) {
        auto const d = frame.data();
        neighbors.look(d);
        lastFrame.assign(d.begin(), d.end());
        ++transmitted;
        if(d.size() >= 14 + 20 && d[12] == std::byte{0x08} && d[13] == std::byte{0x00}
           && std::ranges::all_of(d.subspan(14 + 12, 4),
                                  [](std::byte b) { return b == std::byte{0}; }))
        {
            ++fromNowhere;
        }
        if(d.size() >= 14 + 20 + 8 && d[12] == std::byte{0x08} && d[13] == std::byte{0x00}
           && d[14 + 9] == static_cast<std::byte>(std::to_underlying(IpProto::udp)))
        {
            auto const port
              = loadBigEndian<std::uint16_t>(std::span<std::byte const>{d}, 14 + 20 + 2);
            udpPortsSeen.push_back(port);
            if(port == 53) {
                std::ranges::copy(d.subspan(14 + 12, 4), lastQuestionFrom.octets.begin());
            }
            if(port == 5353 && d.size() >= 14 + 20 + 8 + 12) {
                bool const response = (std::to_integer<unsigned>(d[14 + 20 + 8 + 2]) & 0x80U) != 0;
                mdnsSent.push_back(response ? 'r' : 'q');
            }
            // RFC 791 section 3.1: the destination address at octet 16 of the header.
            if(port == chosenPort
               && std::ranges::equal(std::span<std::byte const>{d}.subspan(14 + 16, 4),
                                     chosenServer.octets))
            {
                ++queriesToChosen;
            }
        }
        // RFC 8200 section 3: the next header at octet 6, the destination address at octet 24, forty octets in all.
        if(d.size() >= 14 + 40 + 8 && d[12] == std::byte{0x86} && d[13] == std::byte{0xdd}
           && d[14 + 6] == static_cast<std::byte>(std::to_underlying(IpProto::udp))
           && std::ranges::equal(std::span<std::byte const>{d}.subspan(14 + 24, 16),
                                 v6Resolver.bytes)
           && loadBigEndian<std::uint16_t>(std::span<std::byte const>{d}, 14 + 40 + 2) == 53)
        {
            ++dnsQueriesSentOverV6;
        }
        if(d.size() >= 14 + 40 + 8 + 12 && d[12] == std::byte{0x86} && d[13] == std::byte{0xdd}
           && d[14 + 6] == static_cast<std::byte>(std::to_underlying(IpProto::udp))
           && std::ranges::equal(std::span<std::byte const>{d}.subspan(14 + 24, 16),
                                 Ipv6Address{"ff02::fb"}.bytes)
           && loadBigEndian<std::uint16_t>(std::span<std::byte const>{d}, 14 + 40 + 2) == 5353)
        {
            bool const response = (std::to_integer<unsigned>(d[14 + 40 + 8 + 2]) & 0x80U) != 0;
            mdnsSent6.push_back(response ? 'r' : 'q');
        }
        return true;
    }

    Board() {
        FuzzClock::reset();
        stack.host.packetSink    = PacketSink<ServicesTraits>::template bind<&Board::sink>(*this);
        stack.host.mac           = ServicesConfig::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        // Deliberately NOT addressed yet: the first thing every test asserts is
        // what happens as an address arrives.
        stack.host.ip     = Ipv4Address{"0.0.0.0"};
        stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};
        // The resolver's address has to be resolvable, or what goes on the wire
        // is an ARP request rather than the query under test.
        stack.arp.insert(dnsServer, gatewayMac, FuzzClock::now());
        neighbors.answerFor(IpAddr{dnsServer}, gatewayMac);
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    void giveAddress() { stack.host.ip = ServicesConfig::ipConfig.ownIp; }

    void giveDnsServer() { stack.host.dnsServer = dnsServer; }

    // A resolver named over IPv6 - by a router advertisement or a DHCPv6 server - and reachable on the link.
    void giveV6DnsServer() {
        stack.host.v6DnsServer = v6Resolver;
        stack.ndp.insert(v6Resolver, gatewayMac, FuzzClock::now());
    }

    [[nodiscard]] std::size_t dnsQueriesSent() const {
        return static_cast<std::size_t>(std::ranges::count(udpPortsSeen, std::uint16_t{53}));
    }

    // A counter by its name, so that this file also builds against a stack without it (-1: no such counter).
    [[nodiscard]] long counter(std::string_view name) const {
        long value = -1;
        stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
            if(n == name) { value = static_cast<long>(v); }
        });
        return value;
    }

    void tick(std::chrono::milliseconds by) {
        // What the resolver answers to the stack's questions arrives first. Not cosmetic: these tests advance the
        // clock by minutes, and an entry nobody confirms is probed and given up long before the 60-second lookup
        // retry fires. What then goes on the wire is an ARP request, not the DNS query under test - so "the retry
        // did not happen" and "the retry happened and could not be addressed" look identical from the frame
        // count. That cost an hour; it is the same trap as next_hop() in the IPv6 tests.
        neighbors.answer(stack);
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }
};

using Services = HostServices<HostEth>;

Services::Config config() {
    return Services::Config{.hostname    = "board",
                            .timeServer  = "time.example",
                            .lookupRetry = std::chrono::seconds{60}};
}

// ---------------------------------------------------------------------------

void testNothingStartsBeforeThereIsAnAddress() {
    Board    board;
    Services services{board.eth, config()};
    // Not even the link-local one: SLAAC's test of it (RFC 4862 section 5.4) takes a second.
    board.stack.host.v6LinkLocal = Ipv6Address{};
    board.stack.slaac.restart();
    for(int i = 0; i < 5; ++i) {
        services.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{100});
    }
    check(!services.started() && !services.mdns().started(),
          "with no address, the services do not start, mDNS neither");
    check(!services.resolverStarted(), "and the resolver certainly does not");
}

void testMdnsStartsOnAnAddressAlone() {
    // The bug this ordering exists to fix. In access-point mode and on a static
    // IP there is no DNS server and there never will be; requiring one kept
    // mDNS down in exactly the two situations where `.local` is the only way to
    // reach the device.
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    services.service(NetFuzz::tick());

    check(services.started(), "an address alone is enough to start the services");
    check(!services.resolverStarted(), "the resolver stays down, because there is no DNS server");
    check(!services.timeServerResolved(), "and no time server has been resolved");

    // And it keeps working: mDNS answers for our name with no resolver at all.
    for(int i = 0; i < 20; ++i) {
        services.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{100});
    }
    check(services.started(), "and it stays up over many polls without one");
}

void testTheResolverStartsWhenAServerAppearsLater() {
    // The realistic ordering: an address arrives, then a lease brings a
    // resolver some polls later. Starting all four together meant whatever was
    // missing at that instant stayed missing.
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    services.service(NetFuzz::tick());
    check(services.started() && !services.resolverStarted(), "started without a resolver");

    board.giveDnsServer();
    services.service(NetFuzz::tick());
    check(services.resolverStarted(), "the resolver starts as soon as a server is known");
    board.tick(std::chrono::milliseconds{50});
    services.service(NetFuzz::tick());
    check(board.dnsQueriesSent() >= 1, "and a query for the time server goes out");
}

// The resolver a network names over IPv6 - RFC 8106's option in a router advertisement, or DHCPv6 - was stored
// in the host and never given to the resolver: without an IPv4 one there was no name resolution at all.
void testAResolverNamedOverIpv6IsAsked() {
    {
        Board    board;
        Services services{board.eth, config()};
        board.giveAddress();
        services.service(NetFuzz::tick());
        board.giveV6DnsServer();
        services.service(NetFuzz::tick());
        check(services.resolverStarted(), "the resolver starts with an IPv6 server alone");
        board.tick(std::chrono::milliseconds{50});
        services.service(NetFuzz::tick());
        check(board.dnsQueriesSentOverV6 >= 1 && board.dnsQueriesSent() == 0,
              "and its question goes to that server, over IPv6");
    }
    {
        // With both, the IPv4 one is asked first and the IPv6 one when it stays silent - also one that was
        // named only after the resolver had started.
        Board    board;
        Services services{board.eth, config()};
        board.giveAddress();
        board.giveDnsServer();
        services.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{50});
        services.service(NetFuzz::tick());
        check(board.dnsQueriesSent() >= 1 && board.dnsQueriesSentOverV6 == 0,
              "with an IPv4 server the first question goes to it");
        board.giveV6DnsServer();
        for(int i = 0; i < 5; ++i) {
            board.tick(std::chrono::milliseconds{1'000});
            services.service(NetFuzz::tick());
        }
        check(board.dnsQueriesSentOverV6 >= 1,
              "an IPv6 server named later is the second one: the unanswered question goes to it");
    }
}

// `useDnsServer` is the application's word - an admin command's `dns <address> <port>`, a test that wants its own
// server asked. The servers the network names are looked at on every pass (a lease can change them), and that
// undid the application's choice one pass later: wherever the network's server was another host, the named one
// was never asked. (Where the two were one address and only the port differed, it held - the comparison is by
// address.)
void testAServerTheApplicationNamesStays() {
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    board.giveDnsServer();
    services.service(NetFuzz::tick());
    board.tick(std::chrono::milliseconds{50});
    services.service(NetFuzz::tick());
    check(board.dnsQueriesSent() >= 1 && board.queriesToChosen == 0,
          "the network's server is asked while nobody names another");

    // The network names a second server too, and the resolver has taken it - before the application speaks.
    board.giveV6DnsServer();
    services.service(NetFuzz::tick());
    board.stack.arp.insert(chosenServer, gatewayMac, FuzzClock::now());
    services.useDnsServer(IpAddr{chosenServer}, chosenPort);
    // Passes go by, each of them a look at the network's servers.
    for(int i = 0; i < 3; ++i) {
        board.tick(std::chrono::milliseconds{50});
        services.service(NetFuzz::tick());
    }
    auto const toTheNetworksFirst = board.dnsQueriesSent();
    {
        // The handle holds one of the resolver's few slots: it is given back at the end of this block.
        auto const lookup = services.dns().lookup("probe.example");
        check(static_cast<bool>(lookup), "a question can be asked");
        // The question, and its repeats: nobody answers.
        for(int i = 0; i < 5; ++i) {
            board.tick(std::chrono::milliseconds{1'000});
            services.service(NetFuzz::tick());
        }
    }
    check(board.queriesToChosen >= 2,
          "the server the application named is asked, at its port, again and again");
    check(board.dnsQueriesSent() == toTheNetworksFirst,
          "and the network's first server is not asked any more");
    check(board.dnsQueriesSentOverV6 == 0,
          "nor its second one for what stays unanswered: the application named ONE server");

    // And back: the network's servers are followed again.
    services.followNetworkDnsServers();
    services.service(NetFuzz::tick());
    auto const chosenSoFar = board.queriesToChosen;
    auto const again       = services.dns().lookup("again.example");
    check(static_cast<bool>(again), "a second question can be asked");
    board.tick(std::chrono::milliseconds{50});
    services.service(NetFuzz::tick());
    check(board.dnsQueriesSent() > toTheNetworksFirst && board.queriesToChosen == chosenSoFar,
          "told to follow the network again, the next question goes to its server");
}

void testAFailedLookupIsRetried() {
    // A one-shot attempt left SNTP dead for the rest of the boot.
    //
    // The measurement has to be careful, because there are TWO retry mechanisms
    // and only the outer one is under test. DnsClient retransmits a pending
    // question by itself - Traits::dnsRetries is 3 at a dnsTimeout of 2000 ms - so
    // queries keep leaving the device for about eight seconds whether or not
    // HostServices ever asks again. Counting queries early therefore passes
    // even with the outer retry deleted, which is exactly what a first draft of
    // this test did.
    //
    // So: let the whole inner sequence finish and go quiet, take the count
    // there, and only then look for a query that can only have come from
    // HostServices re-resolving at `lookup_retry`.
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    board.giveDnsServer();
    services.service(NetFuzz::tick());
    check(board.dnsQueriesSent() >= 1, "the first lookup is sent");

    // Thirty seconds: comfortably past the inner 3 x 2 s and well short of the
    // 60 s outer interval.
    for(int i = 0; i < 30; ++i) {
        board.tick(std::chrono::milliseconds{1'000});
        services.service(NetFuzz::tick());
    }
    auto const afterInnerRetries = board.dnsQueriesSent();
    check(afterInnerRetries >= 1, "and DnsClient's own retransmissions go out");

    // The count must be quiet now, or the step below proves nothing.
    board.tick(std::chrono::milliseconds{1'000});
    services.service(NetFuzz::tick());
    check(board.dnsQueriesSent() == afterInnerRetries,
          "the inner retries have stopped, so the count is quiet");

    // Past the outer retry interval.
    for(int i = 0; i < 40; ++i) {
        board.tick(std::chrono::milliseconds{1'000});
        services.service(NetFuzz::tick());
    }
    check(board.dnsQueriesSent() > afterInnerRetries,
          "and the name is looked up again once the retry interval passes");
    check(!services.timeServerResolved(), "while nothing has resolved, since nobody answered");
}

// RFC 2131 section 4.4.5: when the lease expires the client "MUST immediately stop any other network processing";
// Dhcp.hpp takes the address and leaves the gateway, the mask and the resolver it was told. HostServices had
// started with the address and went on: the lookup it repeats, and the resolver's own retransmissions of it, left
// from 0.0.0.0 to the old resolver (test_sim_addresses, 'everything' seed 242: a lease lost to a bad wire). RFC
// 1122 section 3.2.1.3: "When a host sends any datagram, the IP source address MUST be one of its own IP
// addresses". While it has none each question is refused, and counted where it was; the first lookup after a
// lease is back leaves from its address.
void testNothingLeavesFromNowhereAfterTheLeaseRanOut() {
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    board.giveDnsServer();
    // A lease names the router as well - here the resolver, as in the simulation. It stays too, and with it a
    // route to the resolver for a datagram from 0.0.0.0.
    board.stack.host.gateway = Gateway{dnsServer};
    auto const run           = [&](std::chrono::seconds time) {
        for(auto left = time; left.count() > 0; left -= std::chrono::seconds{1}) {
            board.tick(std::chrono::seconds{1});
            services.service(NetFuzz::tick());
        }
    };
    services.service(NetFuzz::tick());
    // The lookup and the resolver's retransmissions of it, none answered: over after 14 s (2 + 4 + 8).
    run(std::chrono::seconds{30});
    auto const asked = board.dnsQueriesSent();
    check(asked == ServicesTraits::dnsRetries
            && board.lastQuestionFrom == ServicesConfig::ipConfig.ownIp,
          "precondition: a lookup, its retransmissions, from the lease's address");

    // The lease runs out (DhcpClient::service on leaseExpiresAt): the address goes, the rest stays.
    board.stack.host.ip = Ipv4Address{};
    // HostServices looks the name up again at 60 s, and the resolver asks three times.
    run(std::chrono::seconds{60});
    check(board.fromNowhere == 0, "with no address nothing leaves from 0.0.0.0");
    check(board.dnsQueriesSent() == asked, "no question leaves at all");
    check(board.counter("ip_no_source") == static_cast<long>(ServicesTraits::dnsRetries)
            && board.counter("udp_send_refused") == static_cast<long>(ServicesTraits::dnsRetries),
          "each of the lookup's three questions is refused, and counted");

    // A lease again; the lookup after it (120 s) goes.
    board.giveAddress();
    run(std::chrono::seconds{35});
    check(board.dnsQueriesSent() > asked && board.lastQuestionFrom == ServicesConfig::ipConfig.ownIp
            && board.fromNowhere == 0,
          "a lease back: the next lookup leaves, from its address");
}

void testResetGivesTheDnsSlotBack() {
    // The leak that wedged the resolver permanently. There are two query slots,
    // so a link cycle that leaks one is invisible on the first cycle, marginal
    // on the second and fatal from the third - which is why the device test
    // that power-cycles once never saw it.
    //
    // Five cycles, each asserting that a query still leaves the device. Without
    // the release in reset(), the third one is silent.
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    board.giveDnsServer();

    for(int cycle = 0; cycle < 5; ++cycle) {
        auto const before = board.dnsQueriesSent();
        services.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{50});
        services.service(NetFuzz::tick());
        check(board.dnsQueriesSent() > before,
              "cycle " + std::to_string(cycle) + ": a lookup is sent after the link comes back");

        // The link goes away and everything is torn down.
        services.reset();
        check(!services.started(),
              "cycle " + std::to_string(cycle) + ": reset() stops the services");
        check(!services.resolverStarted(),
              "cycle " + std::to_string(cycle) + ": and puts the resolver back to unstarted");
        board.tick(std::chrono::milliseconds{100});
    }
}

void testALinkLossIsNoticedWithoutAnyoneCallingReset() {
    // The same five cycles, but nobody calls reset(): the stack's link
    // generation moves and the services notice on their next pass. This is
    // the property that lets main() stop keeping a list of components to
    // reset - and the list was where the omissions lived.
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    board.giveDnsServer();
    services.service(NetFuzz::tick());
    board.tick(std::chrono::milliseconds{50});
    services.service(NetFuzz::tick());
    check(services.started() && board.dnsQueriesSent() > 0, "up and resolving");

    for(int cycle = 0; cycle < 5; ++cycle) {
        board.stack.onLinkLost(FuzzClock::now());
        // on_link_lost forgets the lease, the resolver and the neighbours; a
        // new network hands them back before the services are next pumped.
        // Without the ARP entry the query under test would leave as an ARP
        // request (the resolution trap).
        board.giveAddress();
        board.giveDnsServer();
        board.stack.arp.insert(dnsServer, gatewayMac, FuzzClock::now());
        board.tick(std::chrono::milliseconds{100});

        auto const before = board.dnsQueriesSent();
        services.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{50});
        services.service(NetFuzz::tick());
        check(board.dnsQueriesSent() > before,
              "cycle " + std::to_string(cycle)
                + ": the pass after a link loss starts over and sends a fresh lookup");
        check(services.resolverStarted(), "cycle " + std::to_string(cycle) + ": resolver up again");
    }
}

void testResetDoesNotBurnAUdpSocketEachCycle() {
    // The second half of the same leak: DnsClient holds its ephemeral UDP
    // socket for as long as any query slot is non-idle, so a leaked slot leaks
    // a socket too. With eight sockets and five cycles, a leak of one per cycle
    // takes the table down; the observable is simply that everything still
    // starts on the last cycle.
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    board.giveDnsServer();

    for(int cycle = 0; cycle < 5; ++cycle) {
        services.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{50});
        services.reset();
        board.tick(std::chrono::milliseconds{50});
    }
    // Counted from BEFORE the final start-up, not from between its two service
    // calls: start_resolver() resolves immediately, so the query is already on
    // the wire by the time the first call returns.
    auto const before = board.dnsQueriesSent();
    services.service(NetFuzz::tick());
    board.tick(std::chrono::milliseconds{50});
    services.service(NetFuzz::tick());
    check(services.started(), "after five link cycles the services still start");
    check(services.resolverStarted(), "and the resolver still starts");
    check(board.dnsQueriesSent() > before, "and a query still reaches the wire");
}

// RFC 6762 section 8: "Whenever a Multicast DNS responder starts up, wakes up from sleep, receives an indication of a
// network interface "Link Change" event, or has any other reason to believe that its network connectivity may have
// changed in some relevant way, it MUST perform the two startup steps below: Probing (Section 8.1) and Announcing
// (Section 8.3)." Section 10.2: a host that "has not been continuously connected and participating on the network
// link ... MUST first probe to re-verify uniqueness of its unique records". The responder kept its name across a
// link loss and asked nobody on the link it came back to.
void testALinkChangeAsksForTheNameAgain() {
    Board    board;
    Services services{board.eth, config()};
    board.giveAddress();
    auto const run = [&](std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= std::chrono::milliseconds{10}) {
            services.service(NetFuzz::tick());
            board.tick(std::chrono::milliseconds{10});
        }
    };
    run(std::chrono::milliseconds{3000});
    check(board.mdnsSent == "qqqrr" && services.mdns().established(),
          "precondition: three probes, then two announcements");
    board.stack.onLinkLost(FuzzClock::now());
    board.giveAddress();
    run(std::chrono::milliseconds{200});
    check(!services.mdns().established(),
          "after a link loss the name is asked for again, not used");
    run(std::chrono::milliseconds{2800});
    // More announcements may follow: the link-local address comes back after its own test (RFC 4862 section 5.4),
    // and section 8.4 announces an address change.
    auto const sent  = std::string_view{board.mdnsSent};
    auto const after = sent.size() > 5 ? sent.substr(5) : std::string_view{};
    check(after.starts_with("qqq"), "three more probes");
    check(after.starts_with("qqqrr") && after.find('q', 3) == std::string_view::npos
            && services.mdns().established()
            && services.mdns().name() == DnsName::fromText("board.local"),
          "and then the announcements, for the same name");
}

// RFC 6762 section 20: "An IPv4-only host and an IPv6-only host behave as "ships that pass in the night"" - each zone
// has its own hosts, and a host with no IPv4 address is in the IPv6 one. mDNS needs an address and nothing else, and
// the link-local address is one: the name is asked for and announced on ff02::fb. The services waited for an IPv4
// address, so a network without a lease never heard the name. What needs IPv4 still waits for it.
void testMdnsStartsOnTheLinkLocalAddressAlone() {
    Board    board;
    Services services{board.eth, config()};
    for(int i = 0; i < 200; ++i) {
        services.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{10});
    }
    check(services.mdns().started() && services.mdns().established(),
          "the link-local address alone: mDNS starts, and the name is ours");
    check(board.mdnsSent6.starts_with("qqqr") && board.mdnsSent.empty(),
          "asked for and announced on ff02::fb, nothing over IPv4");
    check(!services.started() && !services.resolverStarted(),
          "the services that need an IPv4 address wait for one");
    board.giveAddress();
    for(int i = 0; i < 200; ++i) {
        services.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{10});
    }
    check(
      services.started() && board.mdnsSent.starts_with("qqqr")
        && board.mdnsSent6.find('q', 3) == std::string::npos,
      "an IPv4 address later: the services start, the name is asked for in the IPv4 zone alone");
}

// A start of mDNS that found no free UDP socket is tried again on the next pass, as PTP's is: the socket table frees
// up (a lookup ends, a connection closes) and the responder then starts by itself. It was tried once per reset() and
// stayed silent until the link was lost - a fault no one would ever clear.
void testMdnsStartsOnceASocketIsFree() {
    Board                                         board;
    Services                                      services{board.eth, config()};
    std::vector<decltype(board.stack.openUdp(0))> taken;
    for(std::uint16_t port = 40000; port < 40100; ++port) {
        auto socket = board.stack.openUdp(port, PortClass::service);
        if(!socket) { break; }
        taken.push_back(std::move(socket));
    }
    board.giveAddress();
    auto const run = [&](std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= std::chrono::milliseconds{10}) {
            services.service(NetFuzz::tick());
            board.tick(std::chrono::milliseconds{10});
        }
    };
    run(std::chrono::milliseconds{500});
    check(!taken.empty() && !services.mdns().started(),
          "precondition: every UDP socket taken, mDNS does not start");
    taken.pop_back();
    run(std::chrono::milliseconds{3000});
    check(services.mdns().started() && services.mdns().established()
            && board.mdnsSent.starts_with("qqqrr"),
          "a socket free again: mDNS starts by itself, asks for the name and announces it");
}

void testResetBeforeAnythingStartedIsHarmless() {
    // The application calls reset() on link loss without knowing how far
    // start-up had got.
    Board    board;
    Services services{board.eth, config()};
    services.reset();
    check(!services.started(), "reset() before start-up leaves everything unstarted");

    board.giveAddress();
    services.service(NetFuzz::tick());
    check(services.started(), "and start-up still works afterwards");
}

}   // namespace

int main() {
    // Provoked on purpose: the board answers no lookup, and a link that only sends is what the silence watchdog
    // restarts.
    UcLogShim::allow("net: frames out and nothing in");
    std::printf("Host services start-up ordering\n");
    testNothingStartsBeforeThereIsAnAddress();
    testMdnsStartsOnAnAddressAlone();
    testTheResolverStartsWhenAServerAppearsLater();
    testAResolverNamedOverIpv6IsAsked();
    testAServerTheApplicationNamesStays();
    testAFailedLookupIsRetried();
    testNothingLeavesFromNowhereAfterTheLeaseRanOut();
    testResetGivesTheDnsSlotBack();
    testResetDoesNotBurnAUdpSocketEachCycle();
    testALinkLossIsNoticedWithoutAnyoneCallingReset();
    testResetBeforeAnythingStartedIsHarmless();
    testALinkChangeAsksForTheNameAgain();
    testMdnsStartsOnTheLinkLocalAddressAlone();
    testMdnsStartsOnceASocketIsFree();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

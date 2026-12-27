// A station that reaches its network another way: NetStack::attachmentChanged and announcePresence.
//
// A wireless station that its chip has moved to another access point of the same network keeps its addresses and
// its connections - and is unreachable until a frame of its own has gone out: bridges and access points forward
// to where they last heard a station. The driver reports the move; the stack says who it is and asks whether its
// lease still stands. The expectations below are the RFCs':
//   - the ARP announcement (RFC 5227 section 2.3): "identical to the ARP Probe described above, except that now
//     the sender and target IP addresses are both set to the host's newly selected IPv4 address"; a probe is an
//     ARP Request (section 2.1.1) with "the 'target hardware address' field ... SHOULD be set to all zeroes",
//     broadcast. Layout: RFC 826.
//   - the unsolicited neighbour advertisement (RFC 4861 section 7.2.6): "to the all-nodes multicast address",
//     "The Solicited flag MUST be set to zero", "The Target Address field ... is set to an IP address of the
//     interface, and the Target Link-Layer Address option is filled with the ... link-layer address", "A node
//     that has multiple IP addresses assigned to an interface MAY multicast a separate Neighbor Advertisement
//     for each address"; hop limit 255 (section 7.1.2); type 136, option type 2 (section 4.4, 4.6.1). A
//     tentative address is not one "assigned to the interface" yet (RFC 4862 section 5.4).
//   - the groups again: an IGMPv2 Membership Report (RFC 2236 section 2: type 0x16) and an MLDv1 Report
//     (RFC 2710 section 3: type 131) for every group joined.
//   - a router solicitation (RFC 4861 section 4.1: type 133, to ff02::2).
//
// And the link that comes up (NetStack::onLinkUp): an address in use on it is announced twice, two seconds apart
// (RFC 5227 section 2.3: "ANNOUNCE_NUM ARP Announcements, spaced ANNOUNCE_INTERVAL seconds apart"; section 1.1: 2 and
// 2 seconds), the groups are reported again, and a link that goes takes what was still to be said with it.

#include "HostEnvironment.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-84s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Bytes = std::vector<std::byte>;
using Stack = NetFuzz::NullLink::Stack;

Ipv4Address const groupV4{"239.1.2.3"};
Ipv6Address const groupV6{"ff02::1:3"};
Ipv6Address const globalV6{"2001:db8::10"};
Ipv6Address const tentativeV6{"2001:db8::11"};
Ipv6Address const leasedV6{"2001:db8::12"};
Ipv6Address const allRouters{"ff02::2"};

long counter(Stack const&     stack,
             std::string_view name) {
    long value = -1;
    stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

std::uint8_t u8(Bytes const& f,
                std::size_t  at) {
    return std::to_integer<std::uint8_t>(f[at]);
}

bool equal(Bytes const&               f,
           std::size_t                at,
           std::span<std::byte const> wanted) {
    return f.size() >= at + wanted.size()
        && std::equal(wanted.begin(), wanted.end(), f.begin() + static_cast<std::ptrdiff_t>(at));
}

// A board with an IPv4 address, a link-local one, one from a prefix, one still tentative, one leased by DHCPv6,
// and a group joined in each family.
struct Board {
    NetFuzz::NullLink link;

    Board() {
        link.keepFrames = true;
        auto& host      = link.stack.host;
        static_assert(std::tuple_size_v<decltype(host.v6Addresses)> >= 2);
        host.v6Addresses[0].address   = globalV6;
        host.v6Addresses[0].inUse     = true;
        host.v6Addresses[1].address   = tentativeV6;
        host.v6Addresses[1].inUse     = true;
        host.v6Addresses[1].tentative = true;
        host.v6HasDhcp                = true;
        host.v6Dhcp                   = leasedV6;
        (void)link.stack.joinMulticast(IpAddr{groupV4});
        (void)link.stack.joinMulticast(IpAddr{groupV6});
        link.frames.clear();
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    [[nodiscard]] std::vector<Bytes> ofEtherType(std::uint16_t type) const {
        std::vector<Bytes> found;
        for(auto const& f : link.frames) {
            if(f.size() >= 14 && loadBigEndian<std::uint16_t>(f, 12) == type) {
                found.push_back(f);
            }
        }
        return found;
    }

    // The ICMPv6 messages of `type` that follow the IPv6 header directly (no extension header).
    [[nodiscard]] std::vector<Bytes> icmp6(std::uint8_t type) const {
        std::vector<Bytes> found;
        for(auto const& f : ofEtherType(0x86dd)) {
            if(f.size() >= 14 + 40 + 8 && u8(f, 14 + 6) == 58 && u8(f, 14 + 40) == type) {
                found.push_back(f);
            }
        }
        return found;
    }

    [[nodiscard]] std::size_t igmpReportsFor(Ipv4Address group) const {
        std::size_t count = 0;
        for(auto const& f : ofEtherType(0x0800)) {
            std::size_t const ihl = std::size_t{u8(f, 14) & 0x0fU} * 4;
            if(u8(f, 14 + 9) == 2 && f.size() >= 14 + ihl + 8 && u8(f, 14 + ihl) == 0x16
               && equal(f, 14 + ihl + 4, group.octets))
            {
                ++count;
            }
        }
        return count;
    }

    // An MLD message sits behind a Hop-by-Hop header of eight octets (RFC 2710 section 3).
    [[nodiscard]] std::size_t mldReportsFor(Ipv6Address group) const {
        std::size_t count = 0;
        for(auto const& f : ofEtherType(0x86dd)) {
            if(f.size() >= 14 + 40 + 8 + 24 && u8(f, 14 + 6) == 0 && u8(f, 14 + 40) == 58
               && u8(f, 14 + 48) == 131 && equal(f, 14 + 48 + 8, group.bytes))
            {
                ++count;
            }
        }
        return count;
    }

    [[nodiscard]] bool advertises(Ipv6Address target) const {
        return std::ranges::any_of(icmp6(136), [&](Bytes const& f) {
            return equal(f, 14 + 40 + 8, target.bytes);
        });
    }
};

void testTheStationAnnouncesItsIpv4Address() {
    std::printf("an attachment change: the ARP announcement\n");
    Board board;
    board.link.stack.attachmentChanged(FuzzClock::now());
    auto const arps = board.ofEtherType(0x0806);
    check(arps.size() == 1, "one ARP frame");
    if(arps.size() != 1) { return; }
    auto const&                    f    = arps[0];
    auto const&                    host = board.link.stack.host;
    MacAddress const               broadcast{"ff:ff:ff:ff:ff:ff"};
    std::array<std::byte, 6> const none{};
    check(f.size() >= 14 + 28, "of an ARP packet's length");
    check(equal(f, 0, broadcast.octets), "broadcast");
    check(loadBigEndian<std::uint16_t>(f, 14 + 6) == 1, "a request (RFC 5227: as the probe is)");
    check(equal(f, 14 + 8, host.mac.octets), "sender hardware address: ours");
    check(equal(f, 14 + 14, host.ip.octets), "sender protocol address: ours");
    check(equal(f, 14 + 18, none), "target hardware address: zero");
    check(equal(f, 14 + 24, host.ip.octets), "target protocol address: ours as well");
}

void testEveryAssignedIpv6AddressIsAdvertised() {
    std::printf("an attachment change: the unsolicited neighbour advertisements\n");
    Board board;
    board.link.stack.attachmentChanged(FuzzClock::now());
    auto const&      host = board.link.stack.host;
    auto const       nas  = board.icmp6(136);
    MacAddress const everyNode{"33:33:00:00:00:01"};
    check(nas.size() == 3, "three advertisements: link-local, the prefix's, the leased one");
    check(board.advertises(host.v6LinkLocal), "the link-local address");
    check(board.advertises(globalV6), "the address from a prefix");
    check(board.advertises(leasedV6), "the address DHCPv6 assigned");
    check(!board.advertises(tentativeV6), "not the tentative one: it is not assigned yet");
    bool form = !nas.empty();
    for(auto const& f : nas) {
        auto const  message = std::span<std::byte const>{f}.subspan(14 + 40);
        Ipv6Address source{};
        Ipv6Address target{};
        std::copy_n(f.begin() + 14 + 8, 16, source.bytes.begin());
        std::copy_n(f.begin() + 14 + 40 + 8, 16, target.bytes.begin());
        form = form && f.size() == 14 + 40 + 32 && equal(f, 0, everyNode.octets)
            && equal(f, 14 + 24, allNodesMulticast.bytes) && u8(f, 14 + 7) == 255
            && u8(f, 14 + 41) == 0 && u8(f, 14 + 44) == 0x20 && source == target
            && u8(f, 14 + 64) == 2 && u8(f, 14 + 65) == 1 && equal(f, 14 + 66, host.mac.octets)
            && l4ChecksumV6(source, allNodesMulticast, 58, message) == 0;
    }
    check(
      form,
      "each: to ff02::1, hop limit 255, Solicited clear, Override set, from the address it names, "
      "our hardware address in the target option, checksum right");
}

void testTheGroupsAreReportedAgain() {
    std::printf("an attachment change: the multicast groups, and the routers asked\n");
    Board board;
    board.link.stack.attachmentChanged(FuzzClock::now());
    check(board.igmpReportsFor(groupV4) == 1, "an IGMP report for the IPv4 group");
    check(board.mldReportsFor(groupV6) == 1, "an MLD report for the IPv6 group");
    auto const solicitations = board.icmp6(133);
    check(solicitations.size() == 1 && equal(solicitations[0], 14 + 24, allRouters.bytes),
          "one router solicitation, to ff02::2");
    check(counter(board.link.stack, "attachment_changes") == 1, "and it is counted");
}

void testTheRepeatedAnnouncementAsksNobody() {
    std::printf("announcePresence: the announcements alone\n");
    Board board;
    board.link.stack.announcePresence(FuzzClock::now());
    check(board.ofEtherType(0x0806).size() == 1 && board.icmp6(136).size() == 3
            && board.igmpReportsFor(groupV4) == 1 && board.mldReportsFor(groupV6) == 1,
          "the same announcements");
    check(board.icmp6(133).empty(), "no router solicitation");
    check(counter(board.link.stack, "attachment_changes") == 0, "and no change counted");
}

void testWithoutAnAddressNothingIsClaimed() {
    std::printf("an attachment change before there is an address\n");
    Board board;
    board.link.stack.host.ip          = Ipv4Address{};
    board.link.stack.host.v6LinkLocal = Ipv6Address{};
    board.link.stack.attachmentChanged(FuzzClock::now());
    check(board.ofEtherType(0x0806).empty(), "no ARP announcement of 0.0.0.0");
    check(board.icmp6(136).empty() && board.icmp6(133).empty(),
          "no advertisement, no solicitation");
    check(counter(board.link.stack, "attachment_changes") == 1,
          "the change is counted all the same");
}

// When `board` announced its address in the `span` from now on (since `from`), a pass every 10 ms.
std::vector<std::chrono::milliseconds> announcedIn(Board&                    board,
                                                   std::chrono::milliseconds span,
                                                   FuzzClock::time_point     from) {
    std::vector<std::chrono::milliseconds> at;
    auto const                             take = [&] {
        for(auto const& f : board.ofEtherType(0x0806)) {
            // A request whose sender and target protocol address are the same.
            if(f.size() >= 14 + 28 && loadBigEndian<std::uint16_t>(f, 14 + 6) == 1
               && equal(f, 14 + 24, std::span<std::byte const>{f}.subspan(14 + 14, 4)))
            {
                at.push_back(
                  std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - from));
            }
        }
        board.link.frames.clear();
    };
    take();
    for(std::chrono::milliseconds time{0}; time < span; time += std::chrono::milliseconds{10}) {
        board.link.tick(std::chrono::milliseconds{10});
        take();
    }
    return at;
}

using Times = std::vector<std::chrono::milliseconds>;

void testALinkUpAnnouncesTheAddressTwice() {
    std::printf("the link up: the address announced twice, the groups reported\n");
    using namespace std::chrono_literals;
    Board      board;
    auto const up = FuzzClock::now();
    board.link.stack.onLinkUp(up);
    check(board.igmpReportsFor(groupV4) == 1 && board.mldReportsFor(groupV6) == 1,
          "every group is reported");
    check(announcedIn(board, 15s, up) == Times{0ms, 2000ms},
          "announced at once and two seconds later, and no more");
    check(counter(board.link.stack, "attachment_changes") == 0, "and it is no attachment change");

    Board none;
    none.link.stack.host.ip = Ipv4Address{};
    none.link.stack.onLinkUp(FuzzClock::now());
    none.link.stack.host.ip = Ipv4Address{"192.0.2.51"};
    check(announcedIn(none, 5s, FuzzClock::now()).empty(),
          "without an address nothing is announced, nor owed to one that comes later");
}

void testALinkThatGoesTakesTheSecondAnnouncementWithIt() {
    std::printf("the link lost between the two announcements\n");
    using namespace std::chrono_literals;
    Board board;
    auto  up = FuzzClock::now();
    board.link.stack.onLinkUp(up);
    check(announcedIn(board, 1s, up) == Times{0ms}, "precondition: the first is out");
    board.link.stack.onLinkLost(FuzzClock::now());
    check(!board.link.stack.host.ip.isUnspecified(), "precondition: a configured address stays");
    check(announcedIn(board, 5s, up).empty(), "with the link gone nothing is announced");
    up = FuzzClock::now();
    board.link.stack.onLinkUp(up);
    check(announcedIn(board, 1500ms, up) == Times{0ms}, "the next link: announced at once");
    board.link.stack.onLinkLost(FuzzClock::now());
    up = FuzzClock::now();
    board.link.stack.onLinkUp(up);
    check(announcedIn(board, 15s, up) == Times{0ms, 2000ms},
          "one that is back at once: two of its own, none of the link before");
}

void testARoamIsAnnouncedTwice() {
    std::printf("a roam: the driver repeats the announcement, the stack does not\n");
    using namespace std::chrono_literals;
    {
        Board      board;
        auto const roamed = FuzzClock::now();
        board.link.stack.attachmentChanged(roamed);
        auto at = announcedIn(board, 2s, roamed);
        board.link.stack.announcePresence(FuzzClock::now());
        std::ranges::copy(announcedIn(board, 15s, roamed), std::back_inserter(at));
        check(at == Times{0ms, 2000ms}, "two announcements in all");
    }
    {
        Board      board;
        auto const up = FuzzClock::now();
        board.link.stack.onLinkUp(up);
        auto at = announcedIn(board, 1s, up);
        board.link.stack.attachmentChanged(FuzzClock::now());
        std::ranges::copy(announcedIn(board, 2s, up), std::back_inserter(at));
        board.link.stack.announcePresence(FuzzClock::now());
        std::ranges::copy(announcedIn(board, 15s, up), std::back_inserter(at));
        check(at == Times{0ms, 1000ms, 3000ms},
              "a second after the link came up: the roam's two take the second one's place");
    }
}

// ---- DHCPv6: is the leased address right for the link? (RFC 8415 section 18.2.12) -----------------------------

struct Dhcpv6Config {
    using Traits = NetFuzz::FuzzTraits;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "roam-test";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
    static constexpr bool             enableDhcpv6 = true;
};

// A station with the DHCPv6 client running, and every DHCPv6 message it sends (UDP to port 547).
struct Station {
    NetStack<FuzzClock, Dhcpv6Config> stack{NetFuzz::testKey()};
    std::vector<Bytes>                messages;

    Station() {
        stack.host.packetSink
          = PacketSink<NetFuzz::FuzzTraits>::template bind<&Station::sink>(*this);
        stack.host.mac         = Dhcpv6Config::mac;
        stack.host.ip          = Dhcpv6Config::ipConfig.ownIp;
        stack.host.subnet      = Dhcpv6Config::ipConfig.subnetMask;
        stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);
    }

    Station(Station const&)            = delete;
    Station& operator=(Station const&) = delete;

    bool sink(Packet<NetFuzz::FuzzTraits>&& frame) {
        auto const f = std::span<std::byte const>{frame.data()};
        if(f.size() >= 14 + 40 + 8 + 4 && loadBigEndian<std::uint16_t>(f, 12) == 0x86dd
           && f[14 + 6] == std::byte{17} && loadBigEndian<std::uint16_t>(f, 14 + 40 + 2) == 547)
        {
            messages.emplace_back(f.begin() + 14 + 40 + 8, f.end());
        }
        return true;
    }

    void run(std::chrono::milliseconds span) {
        for(std::chrono::milliseconds time{0}; time < span; time += std::chrono::milliseconds{10}) {
            FuzzClock::advance(std::chrono::milliseconds{10});
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
        }
    }

    // How many messages of `type` (RFC 8415 section 7.3).
    [[nodiscard]] std::size_t count(std::uint8_t type) const {
        return static_cast<std::size_t>(
          std::ranges::count_if(messages, [&](Bytes const& m) { return u8(m, 0) == type; }));
    }

    // A server's rapid-commit Reply (type 7) granting `leasedV6` for 120 s, T1 60 s, T2 96 s, with the transaction
    // id of the last message sent (RFC 8415 sections 8, 21.2 to 21.6).
    void grant() {
        if(messages.empty()) { return; }
        Bytes message{std::byte{7}, messages.back()[1], messages.back()[2], messages.back()[3]};
        auto const option = [](Bytes& into, std::uint16_t code, std::span<std::byte const> value) {
            Bytes one(4 + value.size());
            storeBigEndian<std::uint16_t>(one, 0, code);
            storeBigEndian<std::uint16_t>(one, 2, static_cast<std::uint16_t>(value.size()));
            std::ranges::copy(value, one.begin() + 4);
            into.insert(into.end(), one.begin(), one.end());
        };
        std::array<std::byte, 4> const serverDuid{std::byte{0},
                                                  std::byte{3},
                                                  std::byte{0},
                                                  std::byte{1}};
        option(message, 2, serverDuid);
        option(message, 1, makeDuidLl(Dhcpv6Config::mac));
        Bytes address(24);
        std::ranges::copy(leasedV6.bytes, address.begin());
        storeBigEndian<std::uint32_t>(address, 16, 120);
        storeBigEndian<std::uint32_t>(address, 20, 120);
        Bytes ia(12);
        storeBigEndian<std::uint32_t>(ia, 0, 0x6b766e64U);
        storeBigEndian<std::uint32_t>(ia, 4, 60);
        storeBigEndian<std::uint32_t>(ia, 8, 96);
        option(ia, 5, address);
        option(message, 3, ia);

        Ipv6Address const server{"fe80::aa"};
        Bytes             udp(8);
        storeBigEndian<std::uint16_t>(udp, 0, 547);
        storeBigEndian<std::uint16_t>(udp, 2, 546);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(8 + message.size()));
        udp.insert(udp.end(), message.begin(), message.end());
        storeBigEndian<std::uint16_t>(udp,
                                      6,
                                      l4ChecksumV6(server, stack.host.v6LinkLocal, 17, udp));
        Bytes frame(14 + 40);
        std::ranges::copy(Dhcpv6Config::mac.octets, frame.begin());
        storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
        frame[14] = std::byte{0x60};
        storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(udp.size()));
        frame[14 + 6] = std::byte{17};
        frame[14 + 7] = std::byte{64};
        std::ranges::copy(server.bytes, frame.begin() + 14 + 8);
        std::ranges::copy(stack.host.v6LinkLocal.bytes, frame.begin() + 14 + 24);
        frame.insert(frame.end(), udp.begin(), udp.end());
        stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    }
};

void testTheDhcpv6LeaseIsAskedAbout() {
    std::printf("an attachment change: the DHCPv6 lease is asked about\n");
    using namespace std::chrono_literals;
    constexpr std::uint8_t solicit = 1;
    constexpr std::uint8_t confirm = 4;
    Station                station;
    station.run(1500ms);
    check(station.count(solicit) >= 1, "precondition: soliciting");
    station.grant();
    station.run(2s);
    check(station.stack.dhcpv6.ready() && station.stack.host.v6Dhcp == leasedV6,
          "precondition: bound");
    check(station.count(confirm) == 0, "bound and not moved: no CONFIRM");
    station.stack.attachmentChanged(FuzzClock::now());
    station.run(1100ms);
    check(station.count(confirm) == 1, "after the change: one CONFIRM within a second");
    check(station.stack.host.v6HasDhcp && station.stack.host.v6Dhcp == leasedV6,
          "and the address is kept");
}

void testAStackWithoutDhcpv6AsksNothing() {
    std::printf("an attachment change on a stack without DHCPv6\n");
    using namespace std::chrono_literals;
    Board board;   // holds an address as if DHCPv6 had assigned it
    board.link.stack.attachmentChanged(FuzzClock::now());
    for(int i = 0; i < 300; ++i) { board.link.tick(10ms); }
    check(std::ranges::none_of(board.ofEtherType(0x86dd),
                               [](Bytes const& f) {
                                   return f.size() >= 14 + 40 + 8 && u8(f, 14 + 6) == 17
                                       && loadBigEndian<std::uint16_t>(f, 14 + 40 + 2) == 547;
                               }),
          "no DHCPv6 message leaves");
}

}   // namespace

int main() {
    FuzzClock::reset();
    testALinkUpAnnouncesTheAddressTwice();
    testALinkThatGoesTakesTheSecondAnnouncementWithIt();
    testARoamIsAnnouncedTwice();
    testTheStationAnnouncesItsIpv4Address();
    testEveryAssignedIpv6AddressIsAdvertised();
    testTheGroupsAreReportedAgain();
    testTheRepeatedAnnouncementAsksNobody();
    testWithoutAnAddressNothingIsClaimed();
    testTheDhcpv6LeaseIsAskedAbout();
    testAStackWithoutDhcpv6AsksNothing();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

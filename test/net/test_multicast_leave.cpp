// Leaving a multicast group: NetStack::leaveMulticast, the IGMPv2 Leave Group and the MLDv1 Done.
//
// There was a join and no leave: a group, once joined, was accepted, reported on every query and re-reported
// on every link-up for the rest of the boot. The expectations below are the RFCs' message layouts:
//   - IGMPv2 (RFC 2236): "SHOULD send a Leave Group message to the all-routers multicast group (224.0.0.2)"
//     (section 3); type 0x17, max response time 0, checksum, group address (section 2); IP TTL 1 and the IP
//     Router Alert option (section 2, RFC 2113: type 148, length 4, value 0); the group MAC 01:00:5e + the low
//     23 bits (RFC 1112 section 6.4).
//   - MLDv1 (RFC 2710): "SHOULD send a single Done message to the link-scope all-routers multicast address
//     (FF02::2), carrying in its Multicast Address field the address to which it is ceasing to listen"
//     (section 4); type 132, 24 octets, link-local source, hop limit 1, a Router Alert option in a Hop-by-Hop
//     header (section 3; RFC 2711: option type 5, length 2, value 0 = MLD); the MAC 33:33 + the address's
//     last four octets (RFC 2464 section 7); from :: while there is no link-local address (RFC 3590).
//   - neither is ever sent for 224.0.0.1 / ff02::1 (RFC 2236 section 6, RFC 2710 section 5), which are listened
//     on regardless.

#include "HostEnvironment.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <string_view>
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
    std::printf("  %-84s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Bytes = std::vector<std::byte>;
using Stack = NetFuzz::NullLink::Stack;

MacAddress const  peerMac = "02:00:00:00:00:02"_mac;
Ipv4Address const peerV4{"192.0.2.60"};
Ipv4Address const groupV4{"239.1.2.3"};
Ipv6Address const groupV6{"ff02::1:3"};
Ipv6Address const peerV6{"fe80::2"};

constexpr std::uint16_t port = 5353;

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

// ---- IGMPv2 -----------------------------------------------------------------------------------------------

struct Igmp {
    MacAddress   dstMac{};
    Ipv4Address  src{}, dst{}, group{};
    std::uint8_t type{}, ttl{}, maxResponse{};
    bool         routerAlert{false}, headerChecksumOk{false}, checksumOk{false};
};

std::vector<Igmp> igmpMessages(NetFuzz::NullLink const& link) {
    std::vector<Igmp> found;
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 24 + 8 || loadBigEndian<std::uint16_t>(f, 12) != 0x0800) { continue; }
        std::size_t const ihl = std::size_t{u8(f, 14) & 0x0fU} * 4;
        if(u8(f, 14 + 9) != 2 || f.size() < 14 + ihl + 8) { continue; }
        Igmp m;
        std::copy_n(f.begin(), 6, m.dstMac.octets.begin());
        std::copy_n(f.begin() + 14 + 12, 4, m.src.octets.begin());
        std::copy_n(f.begin() + 14 + 16, 4, m.dst.octets.begin());
        m.ttl              = u8(f, 14 + 8);
        m.routerAlert      = ihl == 24 && u8(f, 14 + 20) == 148 && u8(f, 14 + 21) == 4
                          && u8(f, 14 + 22) == 0 && u8(f, 14 + 23) == 0;
        m.headerChecksumOk = ipChecksum(std::span<std::byte const>{f}.subspan(14, ihl)) == 0;
        auto const message = std::span<std::byte const>{f}.subspan(14 + ihl, 8);
        m.type             = std::to_integer<std::uint8_t>(message[0]);
        m.maxResponse      = std::to_integer<std::uint8_t>(message[1]);
        m.checksumOk       = ipChecksum(message) == 0;
        std::copy_n(message.begin() + 4, 4, m.group.octets.begin());
        found.push_back(m);
    }
    return found;
}

// An IGMPv2 General Query (RFC 2236 sections 2, 3): type 0x11, to 224.0.0.1, group 0.
Bytes generalQuery() {
    Bytes f(14 + 20 + 8, std::byte{0});
    std::ranges::copy(MacAddress{"01:00:5e:00:00:01"}.octets, f.begin());
    std::ranges::copy(peerMac.octets, f.begin() + 6);
    storeBigEndian<std::uint16_t>(f, 12, 0x0800);
    f[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(f, 14 + 2, 28);
    f[14 + 8] = std::byte{1};
    f[14 + 9] = std::byte{2};
    std::ranges::copy(peerV4.octets, f.begin() + 14 + 12);
    std::ranges::copy(allHostsMulticast.octets, f.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(f,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{f}.subspan(14, 20)));
    f[14 + 20]     = std::byte{0x11};
    f[14 + 20 + 1] = std::byte{100};   // 10 s
    storeBigEndian<std::uint16_t>(f,
                                  14 + 20 + 2,
                                  ipChecksum(std::span<std::byte const>{f}.subspan(34, 8)));
    return f;
}

// A UDP datagram to the group (RFC 1112 section 6.4 group MAC), zero checksum (RFC 768: none).
Bytes v4Datagram(Ipv4Address group) {
    Bytes f(14 + 20 + 8 + 4, std::byte{0x5a});
    std::ranges::copy(group.toMulticastMac().octets, f.begin());
    std::ranges::copy(peerMac.octets, f.begin() + 6);
    storeBigEndian<std::uint16_t>(f, 12, 0x0800);
    f[14] = std::byte{0x45};
    f[15] = std::byte{0};
    storeBigEndian<std::uint16_t>(f, 14 + 2, 32);
    storeBigEndian<std::uint32_t>(f, 14 + 4, 0);
    f[14 + 8] = std::byte{1};
    f[14 + 9] = std::byte{17};
    storeBigEndian<std::uint16_t>(f, 14 + 10, 0);
    std::ranges::copy(peerV4.octets, f.begin() + 14 + 12);
    std::ranges::copy(group.octets, f.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(f,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{f}.subspan(14, 20)));
    storeBigEndian<std::uint16_t>(f, 34, 40001);
    storeBigEndian<std::uint16_t>(f, 36, port);
    storeBigEndian<std::uint16_t>(f, 38, 12);
    storeBigEndian<std::uint16_t>(f, 40, 0);
    return f;
}

// ---- MLDv1 ------------------------------------------------------------------------------------------------

struct Mld {
    MacAddress   dstMac{};
    Ipv6Address  src{}, dst{}, group{};
    std::uint8_t type{}, hopLimit{};
    std::size_t  length{};
    bool         routerAlert{false}, checksumOk{false}, zeroes{false};
};

std::vector<Mld> mldMessages(NetFuzz::NullLink const& link) {
    std::vector<Mld> found;
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 40 + 8 + 24 || loadBigEndian<std::uint16_t>(f, 12) != 0x86dd) {
            continue;
        }
        if(u8(f, 14 + 6) != 0 || u8(f, 14 + 40) != 58) { continue; }   // Hop-by-Hop, then ICMPv6
        auto const type = u8(f, 14 + 40 + 8);
        if(type != 131 && type != 132) { continue; }
        Mld m;
        std::copy_n(f.begin(), 6, m.dstMac.octets.begin());
        std::copy_n(f.begin() + 14 + 8, 16, m.src.bytes.begin());
        std::copy_n(f.begin() + 14 + 24, 16, m.dst.bytes.begin());
        m.hopLimit = u8(f, 14 + 7);
        m.length   = loadBigEndian<std::uint16_t>(f, 14 + 4) - 8U;
        // The Hop-by-Hop header's options: Router Alert (RFC 2711: 5, 2, value 0 = MLD), then PadN.
        m.routerAlert      = u8(f, 14 + 40 + 2) == 5 && u8(f, 14 + 40 + 3) == 2
                          && u8(f, 14 + 40 + 4) == 0 && u8(f, 14 + 40 + 5) == 0;
        auto const message = std::span<std::byte const>{f}.subspan(14 + 40 + 8, m.length);
        m.type             = type;
        m.zeroes     = u8(f, 14 + 48 + 1) == 0 && loadBigEndian<std::uint32_t>(f, 14 + 48 + 4) == 0;
        m.checksumOk = l4ChecksumV6(m.src, m.dst, 58, message) == 0;
        std::copy_n(message.begin() + 8, 16, m.group.bytes.begin());
        found.push_back(m);
    }
    return found;
}

// An MLDv1 General Query (RFC 2710 sections 3, 4): type 130, from a link-local router, to ff02::1, hop limit
// 1, address 0.
Bytes mldQuery() {
    Bytes msg(24, std::byte{0});
    msg[0] = std::byte{130};
    storeBigEndian<std::uint16_t>(msg, 4, 1000);
    storeBigEndian<std::uint16_t>(
      msg,
      2,
      l4ChecksumV6(peerV6, allNodesMulticast, 58, std::span<std::byte const>{msg}));
    Bytes f(14 + 40, std::byte{0});
    std::ranges::copy(MacAddress{"33:33:00:00:00:01"}.octets, f.begin());
    std::ranges::copy(peerMac.octets, f.begin() + 6);
    storeBigEndian<std::uint16_t>(f, 12, 0x86dd);
    f[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(f, 14 + 4, 24);
    f[14 + 6] = std::byte{58};
    f[14 + 7] = std::byte{1};
    std::ranges::copy(peerV6.bytes, f.begin() + 14 + 8);
    std::ranges::copy(allNodesMulticast.bytes, f.begin() + 14 + 24);
    f.insert(f.end(), msg.begin(), msg.end());
    return f;
}

Bytes v6Datagram(Ipv6Address group) {
    Bytes udp(8 + 4, std::byte{0x5a});
    storeBigEndian<std::uint16_t>(udp, 0, 40001);
    storeBigEndian<std::uint16_t>(udp, 2, port);
    storeBigEndian<std::uint16_t>(udp, 4, 12);
    storeBigEndian<std::uint16_t>(udp, 6, 0);
    storeBigEndian<std::uint16_t>(udp,
                                  6,
                                  l4ChecksumV6(peerV6, group, 17, std::span<std::byte const>{udp}));
    Bytes f(14 + 40, std::byte{0});
    std::ranges::copy(ipv6MulticastMac(group).octets, f.begin());
    std::ranges::copy(peerMac.octets, f.begin() + 6);
    storeBigEndian<std::uint16_t>(f, 12, 0x86dd);
    f[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(f, 14 + 4, 12);
    f[14 + 6] = std::byte{17};
    f[14 + 7] = std::byte{64};
    std::ranges::copy(peerV6.bytes, f.begin() + 14 + 8);
    std::ranges::copy(group.bytes, f.begin() + 14 + 24);
    f.insert(f.end(), udp.begin(), udp.end());
    return f;
}

struct Board {
    NetFuzz::NullLink                           link;
    decltype(std::declval<Stack&>().openUdp(0)) socket{link.stack.openUdp(port)};

    Board() { link.keepFrames = true; }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    void clear() {
        link.frames.clear();
        link.transmitted = 0;
    }

    // Whether a datagram to `group` reaches the bound port.
    template<typename Address>
    bool accepts(Address group) {
        auto const before = counter(link.stack, "udp_datagrams_received");
        auto       frame  = [&] {
            if constexpr(std::is_same_v<Address, Ipv4Address>) {
                return v4Datagram(group);
            } else {
                return v6Datagram(group);
            }
        }();
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        while(socket.receive()) {}
        return counter(link.stack, "udp_datagrams_received") == before + 1;
    }

    void play(Bytes frame) {
        clear();
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    }
};

void testLeavingAV4GroupSendsALeaveGroup() {
    std::puts(
      "IGMPv2: leaving the group sends one Leave Group to 224.0.0.2 (RFC 2236 sections 2, 3)");
    Board board;
    check(board.link.stack.joinMulticast(IpAddr{groupV4}), "239.1.2.3 is joined");
    check(board.accepts(groupV4), "and a datagram to it is delivered");
    board.clear();
    check(board.link.stack.leaveMulticast(IpAddr{groupV4}), "leaveMulticast says it was joined");
    auto const sent = igmpMessages(board.link);
    check(board.link.transmitted == 1 && sent.size() == 1, "one frame goes out, an IGMP message");
    if(sent.size() != 1) { return; }
    auto const& m = sent.front();
    check(m.type == 0x17, "type 0x17, Leave Group");
    check(m.group == groupV4, "naming the group left");
    check(m.dst == Ipv4Address{"224.0.0.2"}, "to the all-routers group, 224.0.0.2");
    check(m.dstMac == MacAddress{"01:00:5e:00:00:02"}, "in a frame to its MAC, 01:00:5e:00:00:02");
    check(m.src == board.link.stack.host.ip, "from our address");
    check(m.ttl == 1 && m.routerAlert, "TTL 1, with the Router Alert option (148, 4, 0)");
    check(m.maxResponse == 0, "max response time 0 (RFC 2236 section 2.2)");
    check(m.checksumOk && m.headerChecksumOk, "both checksums valid");
    check(!board.accepts(groupV4), "a datagram to the group is no longer delivered");
    board.play(generalQuery());
    check(igmpMessages(board.link).empty(), "and a General Query draws no report for it");
}

void testLeavingAV6GroupSendsADone() {
    std::puts("MLDv1: leaving the group sends one Done to ff02::2 (RFC 2710 sections 3, 4)");
    Board board;
    check(board.link.stack.joinMulticast(IpAddr{groupV6}), "ff02::1:3 is joined");
    check(board.accepts(groupV6), "and a datagram to it is delivered");
    board.clear();
    check(board.link.stack.leaveMulticast(IpAddr{groupV6}), "leaveMulticast says it was joined");
    auto const sent = mldMessages(board.link);
    check(board.link.transmitted == 1 && sent.size() == 1, "one frame goes out, an MLD message");
    if(sent.size() != 1) { return; }
    auto const& m = sent.front();
    check(m.type == 132, "type 132, Multicast Listener Done");
    check(m.group == groupV6, "naming the address it stops listening to");
    check(m.dst == allRoutersMulticast, "to the link-scope all-routers address, ff02::2");
    check(m.dstMac == MacAddress{"33:33:00:00:00:02"}, "in a frame to 33:33:00:00:00:02");
    check(m.src == board.link.stack.host.v6LinkLocal, "from our link-local address");
    check(m.hopLimit == 1 && m.routerAlert,
          "hop limit 1, a Hop-by-Hop Router Alert (5, 2, value 0)");
    check(m.length == 24 && m.zeroes, "24 octets, code, delay and reserved zero");
    check(m.checksumOk, "the ICMPv6 checksum valid");
    check(!board.accepts(groupV6), "a datagram to the group is no longer delivered");
    board.play(mldQuery());
    bool reported = false;
    for(auto const& r : mldMessages(board.link)) { reported = reported || r.group == groupV6; }
    check(!reported && !mldMessages(board.link).empty(),
          "and a General Query is answered for the other groups, not for it");
}

void testJoinsAreCounted() {
    std::puts("two joins, two leaves: the group is left on the second");
    Board board;
    (void)board.link.stack.joinMulticast(IpAddr{groupV4});
    (void)board.link.stack.joinMulticast(IpAddr{groupV4});
    (void)board.link.stack.joinMulticast(IpAddr{groupV6});
    (void)board.link.stack.joinMulticast(IpAddr{groupV6});
    board.clear();
    check(board.link.stack.leaveMulticast(IpAddr{groupV4})
            && board.link.stack.leaveMulticast(IpAddr{groupV6}),
          "the first leave of each is accepted");
    check(board.link.transmitted == 0, "and sends nothing: the other join stands");
    check(board.accepts(groupV4) && board.accepts(groupV6), "both groups still deliver");
    board.clear();
    check(board.link.stack.leaveMulticast(IpAddr{groupV4})
            && board.link.stack.leaveMulticast(IpAddr{groupV6}),
          "the second leave of each is accepted");
    check(igmpMessages(board.link).size() == 1 && mldMessages(board.link).size() == 1,
          "and leaves: one Leave Group, one Done");
    check(!board.accepts(groupV4) && !board.accepts(groupV6), "neither delivers now");
    board.clear();
    check(!board.link.stack.leaveMulticast(IpAddr{groupV4})
            && !board.link.stack.leaveMulticast(IpAddr{groupV6}),
          "a third leave is refused");
    check(board.link.transmitted == 0, "and sends nothing");
}

void testTheTableKeepsTheOtherGroups() {
    std::puts("leaving one group keeps the others, in their order");
    Board                            board;
    std::array<Ipv4Address, 3> const groups{Ipv4Address{"239.0.0.1"},
                                            Ipv4Address{"239.0.0.2"},
                                            Ipv4Address{"239.0.0.3"}};
    for(auto const& g : groups) { (void)board.link.stack.joinMulticast(IpAddr{g}); }
    (void)board.link.stack.leaveMulticast(IpAddr{groups[0]});
    check(!board.accepts(groups[0]) && board.accepts(groups[1]) && board.accepts(groups[2]),
          "the first left, the second and third still delivered");
    board.play(generalQuery());
    auto const reports = igmpMessages(board.link);
    check(reports.size() == 2 && reports[0].group == groups[1] && reports[1].group == groups[2],
          "and a General Query reports the two left, in the order they were joined");
    check(board.link.stack.joinMulticast(IpAddr{groupV4}) && board.accepts(groupV4),
          "and its slot is free for another join");
}

void testANeverJoinedGroupIsRefused() {
    std::puts("leaving a group never joined");
    Board board;
    board.clear();
    check(!board.link.stack.leaveMulticast(IpAddr{Ipv4Address{"239.9.9.9"}}), "v4: false");
    check(!board.link.stack.leaveMulticast(IpAddr{Ipv6Address{"ff02::1:9"}}), "v6: false");
    // A solicited-node group is listened on for an address, not joined: it cannot be left.
    check(
      !board.link.stack.leaveMulticast(IpAddr{board.link.stack.host.v6LinkLocal.solicitedNode()}),
      "our link-local's solicited-node group is no joined group either");
    check(board.link.transmitted == 0, "nothing is sent");
}

void testTheAllNodesGroupsAreNeitherReportedNorLeft() {
    std::puts(
      "224.0.0.1 and ff02::1: never reported, never left on the wire (RFC 2236 section 6, RFC 2710 "
      "section 5)");
    Board board;
    board.clear();
    check(board.link.stack.joinMulticast(IpAddr{allHostsMulticast})
            && board.link.stack.joinMulticast(IpAddr{allNodesMulticast}),
          "both can be joined");
    check(board.link.transmitted == 0, "and the join reports neither");
    check(board.link.stack.leaveMulticast(IpAddr{allHostsMulticast})
            && board.link.stack.leaveMulticast(IpAddr{allNodesMulticast}),
          "both can be left");
    check(board.link.transmitted == 0, "and the leave sends nothing");
    check(board.accepts(allHostsMulticast) && board.accepts(allNodesMulticast),
          "both are still listened on");
}

void testWithoutAnAddress() {
    std::puts("leaving before there is an address");
    {
        Board board;
        (void)board.link.stack.joinMulticast(IpAddr{groupV4});
        board.link.stack.host.ip = Ipv4Address{};
        board.clear();
        check(board.link.stack.leaveMulticast(IpAddr{groupV4}),
              "v4 without an address: the group is left");
        check(board.link.transmitted == 0,
              "with no Leave Group, which needs our address as its source");
    }
    {
        Board board;
        (void)board.link.stack.joinMulticast(IpAddr{groupV6});
        board.link.stack.host.v6LinkLocal = Ipv6Address{};
        board.clear();
        check(board.link.stack.leaveMulticast(IpAddr{groupV6}),
              "v6 without a link-local address: left");
        auto const sent = mldMessages(board.link);
        check(sent.size() == 1 && sent.front().type == 132 && sent.front().src.isUnspecified()
                && sent.front().checksumOk,
              "the Done goes from :: (RFC 3590)");
    }
}

// RFC 3590 section 4: "Once a valid link-local address is available, a node SHOULD generate new MLD Report
// messages for all multicast addresses joined on the interface." A group joined at boot, while the link-local
// address is still tentative (RFC 4862 section 5.4), was never reported: the join had no source to report it
// from, and nothing reported it once there was one - a snooping switch forwards a link-scope group only to the
// ports that reported it (RFC 4541 section 3; ff02::1 alone is flooded), so the group stayed deaf until the
// stack's minute re-report.
void testAGroupJoinedBeforeTheLinkLocalAddressIsReportedOnceItExists() {
    std::puts(
      "a group joined before the link-local address is reported once there is one (RFC 3590 4)");
    Board board;
    board.link.stack.host.v6LinkLocal = Ipv6Address{};
    board.link.stack.slaac.restart();
    board.clear();
    check(board.link.stack.joinMulticast(IpAddr{groupV6}) && mldMessages(board.link).empty(),
          "joined without an address: no report");
    for(int i = 0; i < 150; ++i) { board.link.tick(std::chrono::milliseconds{10}); }
    Ipv6Address const linkLocal = linkLocalFromMac(board.link.stack.host.mac);
    auto const        sent      = mldMessages(board.link);
    check(board.link.stack.host.v6LinkLocal == linkLocal,
          "precondition: the link-local address passed its test");
    check(std::ranges::count_if(sent,
                                [&](Mld const& m) {
                                    return m.type == 131 && m.group == groupV6 && m.src == linkLocal
                                        && m.dst == groupV6 && m.checksumOk;
                                })
            == 1,
          "then one Report for the group, from the link-local address, to the group");
    check(std::ranges::any_of(sent,
                              [&](Mld const& m) {
                                  return m.type == 131 && m.group == linkLocal.solicitedNode()
                                      && m.src == linkLocal;
                              }),
          "and one for the solicited-node group, reported from :: while the address was tested");
}

}   // namespace

int main() {
    FuzzClock::reset();
    testLeavingAV4GroupSendsALeaveGroup();
    testLeavingAV6GroupSendsADone();
    testJoinsAreCounted();
    testTheTableKeepsTheOtherGroups();
    testANeverJoinedGroupIsRefused();
    testTheAllNodesGroupsAreNeitherReportedNorLeft();
    testWithoutAnAddress();
    testAGroupJoinedBeforeTheLinkLocalAddressIsReportedOnceItExists();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

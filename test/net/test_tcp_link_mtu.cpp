// TCP's segment size on a link whose router said how much it carries (RFC 4861 section 6.3.4: the MTU option of a
// router advertisement, HostContext::v6LinkMtu).
//
// The IPv6 layer fragments what does not fit that MTU. Without TCP knowing it, every full segment of every
// connection would be two fragments for as long as the connection lasts; with it, the SYN offers what fits and the
// connection never sends more.
//
// And on a path narrower than the link, learned for one host (PathMtuCache.hpp). RFC 1191 section 6.4: "The TCP layer
// must track the PMTU for the destination of a connection; it should not send datagrams that would be larger than
// this." That holds for every connection to that host, not only for the one the router's report quoted.

#include "HostEnvironment.hpp"
#include "TcpTestHelpers.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t listening = 8080;
constexpr std::uint16_t peerPort  = 40000;

// The traits' segment size over IPv6: the link's MTU less forty octets of IPv6 and twenty of TCP.
constexpr std::uint16_t plain = static_cast<std::uint16_t>(FuzzTraits::ipMtu - 60);

struct Link {
    NetFuzz::NullLink link{};

    explicit Link(bool overIpv6) {
        FuzzClock::reset();
        peerOverIpv6 = overIpv6;
        meet(link.stack);
        (void)link.stack.tcpListen(listening);
    }

    Link(Link const&)            = delete;
    Link& operator=(Link const&) = delete;

    ~Link() { peerOverIpv6 = false; }

    // The peer's SYN, offering `theirs`; what our SYN-ACK offers back.
    [[nodiscard]] std::uint16_t offeredTo(std::uint16_t theirs) {
        auto const option = mssOption(theirs);
        auto syn = segmentWithOptions(peerPort, listening, 1000, 0, tcp_flag::syn, 65535, option);
        link.lastFrame.clear();
        deliver(link.stack, syn);
        auto const answer = lastTcpSegment(link.lastFrame);
        return answer ? answer->mss : std::uint16_t{0};
    }
};

// RFC 9293 section 3.7.1: the MSS option says what the sender of it can take - "the maximum receive segment size
// at the TCP endpoint that sends this segment" - which over a link of a smaller MTU is that MTU less the headers.
void testASynOffersWhatTheLinkCarries() {
    std::printf("the segment size a SYN offers\n");
    {
        Link over6{true};
        check(
          over6.offeredTo(1440) == plain,
          "over IPv6, nothing said about the link: the traits' size, the MTU less sixty octets");
    }
    {
        Link over6{true};
        over6.link.stack.host.v6LinkMtu = 1280;
        check(over6.offeredTo(1440) == 1220, "a router said 1280: the SYN-ACK offers 1220");
        auto* const       connection = findConn(over6.link.stack, peerPort, listening);
        auto const* const half       = findHalfOpen(over6.link.stack, peerPort, listening);
        check(connection != nullptr || half != nullptr, "precondition: the handshake is under way");
    }
    {
        Link over4{false};
        over4.link.stack.host.v6LinkMtu = 1280;
        check(over4.offeredTo(1460) == FuzzTraits::tcpMss,
              "over IPv4 the IPv6 link MTU says nothing: the traits' size");
    }
    {
        // Our own SYN, an active open.
        Link over6{true};
        over6.link.stack.host.v6LinkMtu = 1280;
        over6.link.lastFrame.clear();
        auto stream = over6.link.stack.connectTcp(inFamily(peerIp), 9000);
        over6.link.stack.serviceFast(FuzzClock::now());
        auto const syn = lastTcpSegment(over6.link.lastFrame);
        check(static_cast<bool>(stream) && syn && (syn->flags & tcp_flag::syn) != 0
                && syn->mss == 1220,
              "a SYN of ours offers 1220 as well");
        // And the peer's answer, which says it takes 1440, does not make the connection send that.
        if(!syn) { return; }
        auto answer = segmentWithOptions(9000,
                                         syn->sport,
                                         5000,
                                         syn->seq + 1,
                                         tcp_flag::syn | tcp_flag::ack,
                                         65535,
                                         mssOption(1440));
        deliver(over6.link.stack, answer);
        auto* const connection = findConn(over6.link.stack, 9000, syn->sport);
        check(connection != nullptr && connection->mss == 1220,
              "and the connection it opens sends 1220 at most, whatever the peer's SYN-ACK takes");
    }
}

// And what a connection sends: no more than the link carries, whatever the peer says it takes.
void testAConnectionSendsNoMoreThanTheLinkCarries() {
    std::printf("the segments a connection sends\n");
    for(bool const advertised : {false, true}) {
        Link over6{true};
        if(advertised) {
            over6.link.stack.host.v6LinkMtu = 1280;
            // Read long before the SYN, as an advertisement is: a service pass has seen it, and what caps this
            // connection is what its handshake did (followLinkMtu acts on a change only).
            over6.link.stack.serviceFast(FuzzClock::now());
        }
        auto syn
          = segmentWithOptions(peerPort, listening, 1000, 0, tcp_flag::syn, 65535, mssOption(1440));
        deliver(over6.link.stack, syn);
        auto const next = NetFuzz::halfOpenAck(over6.link.stack, peerPort);
        if(!next) {
            check(false, "the harness has a handshake");
            return;
        }
        auto third = segment(peerPort, listening, 1001, *next, tcp_flag::ack, 65535);
        deliver(over6.link.stack, third);
        auto* const connection = findConn(over6.link.stack, peerPort, listening);
        if(connection == nullptr) {
            check(false, "the harness has a connection");
            return;
        }
        over6.link.keepFrames = true;
        over6.link.frames.clear();
        std::vector<std::byte> const data(1000, std::byte{0x33});
        (void)connection->send(std::span<std::byte const>{data});
        over6.link.stack.serviceFast(FuzzClock::now());
        std::size_t longest = 0;
        for(auto const& frame : over6.link.frames) {
            if(auto const sent = lastTcpSegment(frame)) {
                longest = std::max(longest, sent->payloadSize);
            }
        }
        // The test stack's send buffer is a kilobyte, so one segment carries it all either way - and what is
        // asked here is the size the connection ALLOWS: its `mss`.
        check(longest == 1000, "precondition: the data went out");
        check(connection->mss == (advertised ? 1220 : std::min<std::uint16_t>(1440, plain)),
              advertised ? "with a link MTU of 1280 a connection's segments hold 1220 at most, "
                           "though the peer takes 1440"
                         : "without one: what the peer takes, or the traits' size");
    }
}

// A router lowers the MTU while a connection is open: an advertisement read after the handshake. What the connection
// sends from then on fits the link, as it would after a Packet Too Big - read only at the SYN, every full segment of
// it went out as two fragments for as long as it lasted.
void testALowerLinkMtuReachesAnOpenConnection() {
    std::printf("a router lowers the MTU under an open connection\n");
    Link over6{true};
    auto syn
      = segmentWithOptions(peerPort, listening, 1000, 0, tcp_flag::syn, 65535, mssOption(1440));
    deliver(over6.link.stack, syn);
    auto const next = NetFuzz::halfOpenAck(over6.link.stack, peerPort);
    if(!next) {
        check(false, "the harness has a handshake");
        return;
    }
    auto third = segment(peerPort, listening, 1001, *next, tcp_flag::ack, 65535);
    deliver(over6.link.stack, third);
    auto* const connection = findConn(over6.link.stack, peerPort, listening);
    if(connection == nullptr) {
        check(false, "the harness has a connection");
        return;
    }
    check(connection->mss == std::min<std::uint16_t>(1440, plain),
          "precondition: nothing said about the link, the connection sends what the peer takes");
    // Black-hole detection means to try these sizes again: the one it halved, and one on trial.
    connection->mssFull             = connection->mss;
    connection->mssOnTrial          = connection->mss;
    over6.link.stack.host.v6LinkMtu = 1280;   // what Slaac::onLinkMtu sets from the advertisement
    over6.link.stack.serviceFast(FuzzClock::now());
    check(connection->mss == 1220, "from the next pass on its segments hold 1220 at most");
    check(connection->mssFull <= 1220 && connection->mssOnTrial <= 1220,
          "and so do the sizes black-hole detection would try again");
    over6.link.stack.host.v6LinkMtu
      = 0;   // the next link, nothing said about it: no reason to grow back here
    over6.link.stack.serviceFast(FuzzClock::now());
    check(connection->mss == 1220, "and a link MTU forgotten does not make them larger again");
}

// What a path report about the peer's host teaches the IP layer (Icmp.hpp, onPathMtuReport) - by a UDP datagram, or
// by a segment of another connection.
void learnPath(Link&         over,
               Ipv4Address   host,
               std::uint16_t mtu) {
    if(peerOverIpv6) {
        over.link.stack.ipv6.learnPathMtu(inFamily(host).v6(), mtu, FuzzClock::now());
    } else {
        over.link.stack.ipv4.learnPathMtu(host, mtu, FuzzClock::now());
    }
}

// The peer opens a connection, taking segments of `theirs`.
[[nodiscard]] auto* opened(Link&         over,
                           std::uint16_t port,
                           std::uint16_t theirs) {
    auto syn
      = segmentWithOptions(port, listening, 1000, 0, tcp_flag::syn, 65535, mssOption(theirs));
    deliver(over.link.stack, syn);
    auto third = segment(port,
                         listening,
                         1001,
                         NetFuzz::halfOpenAck(over.link.stack, port).value_or(0),
                         tcp_flag::ack,
                         65535);
    deliver(over.link.stack, third);
    return findConn(over.link.stack, port, listening);
}

// The frames a kilobyte of data leaves in: how many are TCP segments whole, how many are fragments of a datagram, and
// the longest datagram.
struct Sent {
    std::size_t whole{};
    std::size_t fragments{};
    std::size_t longest{};
};

template<typename Conn>
[[nodiscard]] Sent sendAKilobyte(Link& over,
                                 Conn& connection) {
    over.link.keepFrames = true;
    over.link.frames.clear();
    std::vector<std::byte> const data(1000, std::byte{0x33});
    (void)connection.send(std::span<std::byte const>{data});
    over.link.stack.serviceFast(FuzzClock::now());
    Sent sent{};
    for(auto const& frame : over.link.frames) {
        auto const f        = std::span<std::byte const>{frame};
        bool const v6       = loadBigEndian<std::uint16_t>(f, 12) == 0x86dd;
        bool const fragment = v6 ? f[14 + 6] == std::byte{44}
                                 // RFC 8200 section 4.5: the Fragment header
                                 : (loadBigEndian<std::uint16_t>(f, 14 + 6) & 0x3fffU) != 0;
        ++(fragment ? sent.fragments : sent.whole);
        sent.longest = std::max<std::size_t>(sent.longest,
                                             v6 ? 40U + loadBigEndian<std::uint16_t>(f, 14 + 4)
                                                : loadBigEndian<std::uint16_t>(f, 14 + 2));
    }
    return sent;
}

void testAPathLearnedForAHostHoldsForEveryConnectionToIt() {
    std::printf("the path MTU learned for a host\n");
    for(bool const v6 : {false, true}) {
        // The least a path may be said to carry (RFC 1122 section 3.3.3, RFC 8200 section 5), and what it leaves TCP.
        std::uint16_t const mtu    = v6 ? 1280 : 576;
        std::uint16_t const fits   = v6 ? 1220 : 536;
        std::string const   family = v6 ? "IPv6: " : "IPv4: ";
        {
            Link over{v6};
            learnPath(over, peerIp, mtu);
            over.link.stack.serviceFast(FuzzClock::now());
            check(over.offeredTo(1440) > fits,
                  family + "what we take is no matter of the path from us: the SYN-ACK offers the link's size");
        }
        {
            Link over{v6};
            learnPath(over, peerIp, mtu);
            // Seen by a service pass long before the SYN: what caps the connection is its own handshake.
            over.link.stack.serviceFast(FuzzClock::now());
            auto* const connection = opened(over, peerPort, 1440);
            if(connection == nullptr) {
                check(false, "the harness has a connection");
                return;
            }
            check(connection->mss == fits,
                  family + "a connection opened after the report sends what fits the path");
            auto const sent = sendAKilobyte(over, *connection);
            check(sent.fragments == 0 && sent.whole >= 1 && sent.longest <= mtu,
                  family
                    + "and its data leaves in datagrams of that size, none of them in fragments");
        }
        {
            Link        over{v6};
            auto* const connection = opened(over, peerPort, 1440);
            auto* const other      = opened(over, peerPort + 1, 1440);
            if(connection == nullptr || other == nullptr) {
                check(false, "the harness has two connections");
                return;
            }
            check(connection->mss > fits && other->mss > fits,
                  "precondition: both send what the link carries");
            other->mssFull    = other->mss;   // black-hole detection means to try these sizes again
            other->mssOnTrial = other->mss;
            learnPath(over, peerIp, mtu);
            over.link.stack.serviceFast(FuzzClock::now());
            check(connection->mss == fits && other->mss == fits,
                  family + "a report reaches every connection open to that host");
            check(other->mssFull <= fits && other->mssOnTrial <= fits,
                  family + "and the sizes a probe would go back to");
            auto const sent = sendAKilobyte(over, *connection);
            check(sent.fragments == 0 && sent.longest <= mtu,
                  family + "whose data leaves in no fragments either");
            FuzzClock::advance(std::chrono::minutes{11});
            over.link.stack.serviceFast(FuzzClock::now());
            check(connection->mss == fits,
                  family + "the entry's end does not make its segments larger again");
            learnPath(over, Ipv4Address{"192.0.2.61"}, mtu);
            over.link.stack.serviceFast(FuzzClock::now());
            check(connection->mss == fits,
                  family + "nor does a report about another host, after it");
            auto* const later = opened(over, peerPort + 2, 1440);
            check(later != nullptr && later->mss > fits,
                  family + "and a connection opened after it sends what the link carries");
        }
        {
            Link        over{v6};
            auto* const connection = opened(over, peerPort, 1440);
            if(connection == nullptr) {
                check(false, "the harness has a connection");
                return;
            }
            learnPath(over, Ipv4Address{"192.0.2.61"}, mtu);
            over.link.stack.serviceFast(FuzzClock::now());
            check(connection->mss > fits,
                  family + "a report about another host is none about this one");
        }
        {
            // Our own SYN, an active open.
            Link over{v6};
            learnPath(over, peerIp, mtu);
            over.link.stack.serviceFast(FuzzClock::now());
            auto* const connection = connectAndEstablish(over.link, 9000, 5000, nullptr, 1440);
            check(connection != nullptr && connection->mss == fits,
                  family
                    + "a connection of ours sends what fits the path, whatever the SYN-ACK takes");
        }
    }
}

// A datagram that fits the path whole is sent whole: eight octets are the unit of a fragment's offset (RFC 791 section
// 3.1), no matter of a datagram that is not split. 576 less twenty is 556, which eight does not divide.
void testADatagramOfExactlyThePathsSizeIsNotSplit() {
    std::printf("a datagram of exactly the path's size\n");
    for(std::size_t const size : {std::size_t{555}, std::size_t{556}, std::size_t{557}}) {
        Link over{false};
        learnPath(over, peerIp, 576);
        over.link.keepFrames = true;
        over.link.frames.clear();
        std::vector<std::byte> payload(size, std::byte{0x11});
        storeBigEndian<std::uint16_t>(payload, 4, static_cast<std::uint16_t>(size));
        storeBigEndian<std::uint16_t>(payload, 6, 0);
        storeBigEndian<std::uint16_t>(payload,
                                      6,
                                      l4ChecksumIp(IpAddr{ourIp},
                                                   IpAddr{peerIp},
                                                   std::to_underlying(IpProto::udp),
                                                   std::span<std::byte const>{payload}));
        (void)over.link.stack.ipv4.send(peerIp,
                                        IpProto::udp,
                                        std::span<std::byte const>{payload},
                                        FuzzClock::now());
        bool eights = true;
        for(std::size_t i = 0; i + 1 < over.link.frames.size(); ++i) {
            auto const f = std::span<std::byte const>{over.link.frames[i]};
            eights       = eights && (loadBigEndian<std::uint16_t>(f, 14 + 2) - 20U) % 8U == 0;
        }
        check(over.link.frames.size() == (size <= 556 ? 1U : 2U) && eights,
              std::to_string(size) + " octets on a path that carries 556: "
                + (size <= 556 ? "one datagram" : "two fragments, the first a multiple of eight"));
    }
}

}   // namespace

int main() {
    std::printf("TCP and the link MTU a router advertised\n");
    testASynOffersWhatTheLinkCarries();
    testAConnectionSendsNoMoreThanTheLinkCarries();
    testALowerLinkMtuReachesAnOpenConnection();
    testAPathLearnedForAHostHoldsForEveryConnectionToIt();
    testADatagramOfExactlyThePathsSizeIsNotSplit();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

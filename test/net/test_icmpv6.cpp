// The ICMPv6 twins of test_icmp_path_mtu.cpp and test_icmp_echo.cpp.
//
// These two paths exist in both families and are written twice, once per
// address family, in two different files. That arrangement has already cost
// this stack one real bug: ICMPv4 went a long time without verifying its
// checksum while ICMPv6 always did, and the note in Icmp.hpp calls it "the kind
// of asymmetry nothing notices until the two are tested side by side". Until
// now only one side was tested at all - the v4 parsers had thirty-odd checks
// and the v6 ones had none.
//
// So this file deliberately mirrors the v4 files case for case, and where the
// two families genuinely differ it says so:
//
//   * IPv6 routers never fragment, so Packet Too Big is the ONLY path-MTU
//     signal there is - and the reported MTU is a 32-bit field at a different
//     offset from IPv4's 16-bit one.
//   * RFC 8200 section 5 / RFC 8201 section 4: an IPv6 path MTU may never be
//     estimated below 1280. IPv4's floor is 576 and means something different.
//   * v6 deliberately ANSWERS multicast echo where v4 refuses broadcast echo,
//     so the budget is the only thing standing between a forged packet to
//     ff02::1 and every device on the link replying to one victim.
//
// And where they must NOT differ, three checks pin the v6 side to the v4 one:
// a Packet Too Big teaches the IP layer the path MTU, not only
// TCP; it does so whatever protocol the quoted packet carried; and only when
// the quoted packet was ours and the report came to our unicast address. Each
// failed against the code before the fix.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <string_view>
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

constexpr std::uint16_t serverPort = 8080;
constexpr std::uint16_t peerPort   = 40011;
constexpr std::uint8_t  icmpv6     = 58;

MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  peerMac{"02:00:00:00:00:02"};
Ipv6Address const ourV6{"2001:db8::50"};
Ipv6Address const peerV6{"2001:db8::60"};
Ipv6Address const routerV6{"fe80::1"};

constexpr std::uint16_t echoId  = 0xcafe;
constexpr std::uint16_t echoSeq = 0x0011;

// ---------------------------------------------------------------------------
// Frame construction
// ---------------------------------------------------------------------------

// Ethernet + IPv6 carrying `payload`, from `from` to `to`.
std::vector<std::byte> v6Frame(std::span<std::byte const> payload,
                               std::uint8_t               nextHeader,
                               Ipv6Address const&         from,
                               Ipv6Address const&         to,
                               std::uint8_t               hopLimit = 64,
                               MacAddress const&          dstMac   = ourMac) {
    std::vector<std::byte> frame(14 + 40 + payload.size(), std::byte{0});
    std::ranges::copy(dstMac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);

    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(payload.size()));
    frame[14 + 6] = static_cast<std::byte>(nextHeader);
    frame[14 + 7] = static_cast<std::byte>(hopLimit);
    std::ranges::copy(from.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(to.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(payload, frame.begin() + 14 + 40);
    return frame;
}

// The quoted datagram inside a Packet Too Big: our IPv6 header, then enough of
// the TCP header to name the connection and carry the sequence number.
std::vector<std::byte> v6Quote(std::uint32_t seq,
                               std::uint8_t  nextHeader = 6,
                               std::size_t   tcpBytes   = 8) {
    std::vector<std::byte> quote(40 + tcpBytes, std::byte{0});
    quote[0] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(quote, 4, static_cast<std::uint16_t>(20));
    quote[6] = static_cast<std::byte>(nextHeader);
    quote[7] = std::byte{64};
    // The datagram that failed was ours: from us, to the peer.
    std::ranges::copy(ourV6.bytes, quote.begin() + 8);
    std::ranges::copy(peerV6.bytes, quote.begin() + 24);
    if(tcpBytes >= 8) {
        storeBigEndian<std::uint16_t>(quote, 40, serverPort);
        storeBigEndian<std::uint16_t>(quote, 42, peerPort);
        storeBigEndian<std::uint32_t>(quote, 44, seq);
    }
    return quote;
}

struct TooBigOptions {
    std::uint32_t mtu           = 1400;
    bool          validChecksum = true;
    std::uint8_t  hopLimit      = 64;
    std::size_t   truncateTo    = 0;
    Ipv6Address   to            = ourV6;   // where the router sent the report
    MacAddress    dstMac        = ourMac;
};

// A Packet Too Big message. RFC 4443 section 3.2: type 2, code 0, then the MTU
// as a 32-BIT field at bytes 4..7 - not the 16-bit field at 6..7 that IPv4 uses.
std::vector<std::byte> tooBigFrame(TooBigOptions const&       options,
                                   std::span<std::byte const> quote) {
    std::vector<std::byte> icmp(8 + quote.size(), std::byte{0});
    icmp[0] = std::byte{2};   // Packet Too Big
    icmp[1] = std::byte{0};
    storeBigEndian<std::uint32_t>(icmp, 4, options.mtu);
    std::ranges::copy(quote, icmp.begin() + 8);
    if(options.truncateTo != 0 && options.truncateTo < icmp.size()) {
        icmp.resize(options.truncateTo);
    }

    storeBigEndian<std::uint16_t>(icmp, 2, 0);
    auto const sum = l4ChecksumV6(routerV6, options.to, icmpv6, std::span<std::byte const>{icmp});
    storeBigEndian<std::uint16_t>(
      icmp,
      2,
      options.validChecksum ? sum : static_cast<std::uint16_t>(sum ^ 0xffffU));

    return v6Frame(icmp, icmpv6, routerV6, options.to, options.hopLimit, options.dstMac);
}

// An ICMPv6 echo request, checksummed over the v6 pseudo-header.
std::vector<std::byte> echoRequestFrame(std::size_t        payloadBytes,
                                        Ipv6Address const& to,
                                        MacAddress const&  dstMac = ourMac) {
    std::vector<std::byte> icmp(8 + payloadBytes, std::byte{0});
    icmp[0] = std::byte{128};   // Echo Request
    storeBigEndian<std::uint16_t>(icmp, 4, echoId);
    storeBigEndian<std::uint16_t>(icmp, 6, echoSeq);
    for(std::size_t i = 0; i < payloadBytes; ++i) {
        icmp[8 + i] = static_cast<std::byte>('A' + (i % 26));
    }
    storeBigEndian<std::uint16_t>(
      icmp,
      2,
      l4ChecksumV6(peerV6, to, icmpv6, std::span<std::byte const>{icmp}));
    return v6Frame(icmp, icmpv6, peerV6, to, 64, dstMac);
}

// ---------------------------------------------------------------------------
// A board with a v6 connection carrying data
// ---------------------------------------------------------------------------

struct Board {
    NetFuzz::NullLink link;

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    void deliverTcp(std::vector<std::byte>& seg) {
        IpAddr const src{peerV6};
        IpAddr const dst{ourV6};
        storeBigEndian<std::uint16_t>(seg, 16, 0);
        std::span<std::byte> const view{seg.data(), seg.size()};
        storeBigEndian<std::uint16_t>(seg,
                                      16,
                                      l4ChecksumIp(src,
                                                   dst,
                                                   std::to_underlying(IpProto::tcp),
                                                   std::span<std::byte const>{view}));
        link.stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                 FuzzClock::now());
    }

    [[nodiscard]] auto* connection() {
        for(auto& c : link.stack.tcp.conns) {
            if(c.state != TcpState::closed && c.remotePort == peerPort && c.localPort == serverPort)
            {
                return &c;
            }
        }
        return static_cast<decltype(link.stack.tcp.conns.data())>(nullptr);
    }

    static std::vector<std::byte> segment(std::uint32_t seq,
                                          std::uint32_t ack,
                                          std::uint8_t  flags) {
        std::vector<std::byte> out(20, std::byte{0});
        storeBigEndian<std::uint16_t>(out, 0, peerPort);
        storeBigEndian<std::uint16_t>(out, 2, serverPort);
        storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
        storeBigEndian<std::uint32_t>(out, 8, ack);
        out[12] = static_cast<std::byte>(5 << 4);
        out[13] = static_cast<std::byte>(flags);
        storeBigEndian<std::uint16_t>(out, 14, 65535);
        return out;
    }

    Board() {
        FuzzClock::reset();
        link.stack.host.secret      = NetFuzz::testKey(41 + KvasirTcpTest::keySalt);
        link.stack.host.v6LinkLocal = linkLocalFromMac(link.stack.host.mac);
        (void)link.stack.host.setStaticV6Address(ourV6);
        // The on-link prefix matters as much as the cache entry: Ipv6Layer
        // resolves next_hop(dst), and an address that is not on-link resolves
        // the ROUTER instead. Without this the peer looked off-link, the reply
        // went to an unset v6_router, and what came out was a Neighbor
        // Solicitation rather than the reply under test - which reads as
        // "answered" if a test only counts transmitted frames.
        link.stack.host.v6Prefix = Ipv6Address{"2001:db8::"};
        link.stack.ndp.insert(peerV6, peerMac, FuzzClock::now());
        link.stack.ndp.insert(routerV6, peerMac, FuzzClock::now());
        (void)link.stack.tcpListen(serverPort);

        auto syn = segment(7000, 0, tcp_flag::syn);
        deliverTcp(syn);
        auto ack
          = segment(7001, NetFuzz::halfOpenAck(link.stack, peerPort).value_or(0), tcp_flag::ack);
        deliverTcp(ack);
        if(auto* c = connection(); c != nullptr) {
            c->mss = 1440;   // what a real Ethernet v6 peer negotiates
            std::vector<std::byte> const payload(4096, std::byte{0x5a});
            (void)c->send(std::span<std::byte const>{payload});
            link.stack.tcp.service(FuzzClock::now());
        }
        link.transmitted = 0;
        link.lastFrame.clear();
    }

    void report(TooBigOptions const&       options,
                std::span<std::byte const> quote) {
        auto frame = tooBigFrame(options, quote);
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    }

    [[nodiscard]] std::uint32_t outstandingSeq() {
        auto const* c = connection();
        return c != nullptr ? c->sndUna.value() : 0;
    }

    [[nodiscard]] std::uint16_t mss() {
        auto const* c = connection();
        return c != nullptr ? c->mss : 0;
    }

    void receiveZeroCopy(std::vector<std::byte> const& frame) {
        auto packet = link.stack.host.pool->allocate(frame.size());
        if(!packet) {
            check(false, "the harness could allocate a packet for the zero-copy path");
            return;
        }
        std::ranges::copy(frame, packet.data().begin());
        link.stack.onFrame(std::move(packet), FuzzClock::now());
    }

    [[nodiscard]] std::span<std::byte const> lastIcmpv6() const {
        auto const& f = link.lastFrame;
        if(f.size() < 14 + 40 + 8) { return {}; }
        if(f[14 + 6] != static_cast<std::byte>(icmpv6)) { return {}; }
        auto const len = loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 14 + 4);
        if(14U + 40U + len > f.size()) { return {}; }
        return std::span<std::byte const>{f}.subspan(14 + 40, len);
    }
};

// ---------------------------------------------------------------------------
// Packet Too Big
// ---------------------------------------------------------------------------

void testAWellFormedReportReducesTheSegmentSize() {
    Board board;
    check(board.connection() != nullptr, "the v6 connection is established");
    check(board.mss() == 1440, "and starts at the negotiated segment size");

    board.report(TooBigOptions{.mtu = 1400}, v6Quote(board.outstandingSeq()));
    check(board.mss() == 1340, "a Packet Too Big of MTU 1400 gives an MSS of 1340 (1400 - 60)");
}

void testTheMtuIsA32BitFieldAtBytesFourToSeven() {
    // IPv4 puts a 16-bit MTU at bytes 6..7; IPv6 puts a 32-bit one at 4..7. A
    // parser that reused the v4 offset would read the low half of this field -
    // so send an MTU whose halves differ and check which one was believed.
    // 0x00000578 is 1400; reading bytes 6..7 alone also yields 1400, which
    // would not distinguish them. 0x0001_0578 (67960) has a non-zero high half
    // and a low half of 1400.
    Board board;
    board.report(TooBigOptions{.mtu = 0x00010578}, v6Quote(board.outstandingSeq()));
    check(board.mss() == 1440,
          "an MTU larger than the current path is ignored, high half included");

    // And the reverse: a value whose LOW half is huge but whose full value is
    // small must be read as the small one.
    Board other;
    other.report(TooBigOptions{.mtu = 1400}, v6Quote(other.outstandingSeq()));
    check(other.mss() == 1340, "while the full 32-bit value is what is acted on");
}

void testTheIpv6MinimumMtuIsNeverUndercut() {
    // RFC 8200 section 5: every IPv6 link carries at least 1280 bytes.
    // RFC 8201 section 4: a node MUST NOT reduce its Path MTU estimate below
    // that. A report claiming less is a broken router or a forgery.
    //
    // This inherited IPv4's floor - the v6 parser handed its reported value to
    // code written for v4, which falls back to 576 and otherwise believes
    // anything above 68. A Packet Too Big of 600 therefore drove the segment
    // size to 540, where it must hold at 1220.
    Board board;
    board.report(TooBigOptions{.mtu = 600}, v6Quote(board.outstandingSeq()));
    check(board.mss() == 1220,
          "a report below the 1280 IPv6 minimum is clamped to it (MSS 1220), not obeyed");

    Board zero;
    zero.report(TooBigOptions{.mtu = 0}, v6Quote(zero.outstandingSeq()));
    check(zero.mss() == 1220, "and so is a report of zero");

    Board exact;
    exact.report(TooBigOptions{.mtu = 1280}, v6Quote(exact.outstandingSeq()));
    check(exact.mss() == 1220, "1280 itself is honoured exactly");
}

void testABadIcmpv6ChecksumIsDiscarded() {
    Board board;
    board.report(TooBigOptions{.mtu = 1400, .validChecksum = false},
                 v6Quote(board.outstandingSeq()));
    check(board.mss() == 1440, "a report with a bad ICMPv6 checksum does not change the MSS");
}

void testAQuoteOfAnotherProtocolIsIgnored() {
    Board board;
    board.report(TooBigOptions{.mtu = 1400}, v6Quote(board.outstandingSeq(), 17));
    check(board.mss() == 1440, "a report quoting a UDP datagram does not touch a TCP connection");
}

void testATruncatedQuoteIsRefused() {
    {
        Board board;
        board.report(TooBigOptions{.mtu = 1400}, v6Quote(board.outstandingSeq(), 6, 0));
        check(board.mss() == 1440, "a quote carrying no TCP header at all is ignored");
    }
    {
        Board board;
        board.report(TooBigOptions{.mtu = 1400}, v6Quote(board.outstandingSeq(), 6, 6));
        check(board.mss() == 1440, "a quote stopping inside the sequence number is ignored");
    }
}

void testAForgedSequenceNumberIsRefused() {
    // RFC 5927 section 7.2, the same guard the v4 path has.
    Board       board;
    auto const* c = board.connection();
    check(c != nullptr, "the connection is findable");
    if(c == nullptr) { return; }
    board.report(TooBigOptions{.mtu = 1300}, v6Quote((c->sndNxt + 100000U).value()));
    check(board.mss() == 1440, "a report quoting a sequence outside the window is ignored");
}

void testPacketTooBigIsNotSubjectToTheHopLimit255Rule() {
    // RFC 4861 section 6.1.1 requires hop limit 255 for Neighbor Discovery,
    // because that is the only proof the sender is on-link. Packet Too Big is
    // NOT an NDP message - it legitimately comes from a router several hops
    // away, so applying the rule to it would disable path-MTU discovery
    // everywhere except the local link, which is the one place it is not
    // needed.
    Board board;
    board.report(TooBigOptions{.mtu = 1400, .hopLimit = 3}, v6Quote(board.outstandingSeq()));
    check(board.mss() == 1340, "a Packet Too Big from several hops away is still acted on");
}

void testReportsAreRateLimited() {
    Board      board;
    auto const quote = v6Quote(board.outstandingSeq());
    for(int i = 0; i < 80; ++i) { board.report(TooBigOptions{.mtu = 9000}, quote); }
    check(board.mss() == 1440, "harmless reports leave the segment size alone");

    auto const ignored = board.link.stack.host.stats.icmpPathMtuIgnored;
    board.report(TooBigOptions{.mtu = 1400}, quote);
    check(board.mss() == 1440, "a report arriving with the reply budget spent is dropped");
    check(board.link.stack.host.stats.icmpPathMtuIgnored == ignored + 1, "and counted");

    FuzzClock::advance(std::chrono::milliseconds{1'000});
    board.report(TooBigOptions{.mtu = 1400}, quote);
    check(board.mss() == 1340, "and the same report is acted on once the budget refills");
}

// ---------------------------------------------------------------------------
// The ICMPv6 error budget and its counters - the v4 twin is
// testAClosedPortFloodDoesNotBecomeAnUnreachableFlood in test_rate_limit.cpp
// ---------------------------------------------------------------------------

// A UDP datagram from the peer to a port nothing listens on.
std::vector<std::byte> udpToClosedPortV6(std::uint16_t sourcePort) {
    std::vector<std::byte> udp(8 + 4, std::byte{0x55});
    storeBigEndian<std::uint16_t>(udp, 0, sourcePort);
    storeBigEndian<std::uint16_t>(udp, 2, 8081);   // nothing bound there
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    storeBigEndian<std::uint16_t>(udp, 6, 0);
    auto sum = l4ChecksumV6(peerV6, ourV6, 17, std::span<std::byte const>{udp});
    if(sum == 0) { sum = 0xffff; }   // RFC 768: a computed 0 is sent as all ones
    storeBigEndian<std::uint16_t>(udp, 6, sum);
    return v6Frame(udp, 17, peerV6, ourV6);
}

// RFC 4443 section 2.4(e.4), (e.5): no ICMPv6 error answers "a packet sent as a link-layer multicast" or
// "broadcast" - here a datagram for our unicast address, at a closed port, in a frame to a group MAC. Each case on a
// fresh board (its own error budget); read by the counters, which see what routing would hide.
void testADatagramToAGroupMacIsNotAnswered() {
    struct Case {
        MacAddress  mac;
        char const* what;
        long        answered;
    };

    for(auto const& c :
        {
          Case{                         ourMac,               "to our MAC: a Port Unreachable", 1},
          Case{MacAddress{"33:33:00:00:00:50"}, "to a group MAC (33:33:00:00:00:50): no error", 0},
          Case{MacAddress{"ff:ff:ff:ff:ff:ff"},               "to the broadcast MAC: no error", 0}
    })
    {
        Board board;
        auto  frame = udpToClosedPortV6(40001);
        std::ranges::copy(c.mac.octets, frame.begin());
        board.link.receive(std::span<std::byte>{frame});
        auto const& stats = board.link.stack.host.stats;
        check(static_cast<long>(stats.icmpv6ErrorsSent)
                  + static_cast<long>(stats.icmpv6ErrorsRateLimited)
                == c.answered,
              std::string{"a datagram for our address at a closed port, "} + c.what);
    }
}

// A Neighbor Solicitation from the peer for our address (RFC 4861 section 4.3) with its source link-layer address,
// hop limit 255; `fragmented` puts a Fragment header in front of it - an atomic fragment (RFC 8200 section 4.5).
std::vector<std::byte> solicitationForUs(bool fragmented) {
    std::vector<std::byte> ns(32, std::byte{0});
    ns[0] = std::byte{135};
    std::ranges::copy(ourV6.bytes, ns.begin() + 8);
    ns[24] = std::byte{1};   // source link-layer address, 8 bytes
    ns[25] = std::byte{1};
    std::ranges::copy(peerMac.octets, ns.begin() + 26);
    storeBigEndian<std::uint16_t>(
      ns,
      2,
      l4ChecksumV6(peerV6, ourV6, icmpv6, std::span<std::byte const>{ns}));
    if(!fragmented) { return v6Frame(ns, icmpv6, peerV6, ourV6, 255); }
    std::vector<std::byte> packet(8 + ns.size(), std::byte{0});
    packet[0] = static_cast<std::byte>(icmpv6);
    storeBigEndian<std::uint32_t>(packet, 4, 0x6980);   // identification; offset 0, M clear
    std::ranges::copy(ns, packet.begin() + 8);
    return v6Frame(packet, 44, peerV6, ourV6, 255);
}

void testAFragmentedNeighborSolicitationIsIgnored() {
    // RFC 6980 section 5: "Nodes MUST silently ignore" NS, NA, RS, RA and Redirect "if the packets carrying them
    // include an IPv6 Fragmentation Header". The stack reassembled one and answered it.
    for(bool const fragmented : {false, true}) {
        Board board;
        auto  frame = solicitationForUs(fragmented);
        board.link.receive(std::span<std::byte>{frame});
        auto const& f        = board.link.lastFrame;
        bool const  answered = board.link.transmitted == 1 && f.size() > 14 + 40
                            && std::to_integer<std::uint8_t>(f[14 + 40]) == 136;
        long ignored = -1;   // by its report name: the old stack has no such counter, and reads -1
        board.link.stack.host.stats.forEach(
          [&](std::string_view n, std::string_view, std::uint32_t v) {
              if(n == "nd_fragmented_ignored") { ignored = static_cast<long>(v); }
          });
        if(fragmented) {
            check(!answered && board.link.transmitted == 0,
                  "an NS behind a Fragment header is not answered");
            check(ignored == 1, "  and counted (nd_fragmented_ignored)");
        } else {
            check(answered, "control: the same NS unfragmented is answered with an NA");
            check(ignored == 0, "  and not counted");
        }
    }
}

// A Neighbor Solicitation from the peer for `target`, sent to the target itself.
std::vector<std::byte> solicitationFor(Ipv6Address const& target) {
    std::vector<std::byte> ns(32, std::byte{0});
    ns[0] = std::byte{135};
    std::ranges::copy(target.bytes, ns.begin() + 8);
    ns[24] = std::byte{1};   // source link-layer address, 8 bytes
    ns[25] = std::byte{1};
    std::ranges::copy(peerMac.octets, ns.begin() + 26);
    storeBigEndian<std::uint16_t>(
      ns,
      2,
      l4ChecksumV6(peerV6, target, icmpv6, std::span<std::byte const>{ns}));
    return v6Frame(ns, icmpv6, peerV6, target, 255);
}

void testAnAssignedAddressAnswersItsNeighborSolicitation() {
    // RFC 4861 section 7.2.3: a solicitation is answered when its target is "a valid unicast or anycast address
    // assigned to the receiving interface". An address a DHCPv6 server assigned is one. It was left out: the
    // link-local address and the addresses formed from a prefix were looked at, the assigned one not - so a
    // neighbour that did not have this host's hardware address yet could not reach it at the address the
    // server had just given it. Seen in the simulation: the router's solicitations for the addresses of its own
    // pool went unanswered.
    Ipv6Address const assigned{"2001:db8::777"};
    for(bool const held : {true, false}) {
        Board board;
        board.link.stack.host.v6Dhcp    = assigned;
        board.link.stack.host.v6HasDhcp = held;
        auto frame                      = solicitationFor(assigned);
        board.link.receive(std::span<std::byte>{frame});
        auto const& f = board.link.lastFrame;
        // RFC 4861 section 4.4: type 136; flags in the fifth octet (R, S, O from the top); the target follows the
        // four reserved octets.
        bool const advertised = board.link.transmitted == 1 && f.size() >= 14 + 40 + 24
                             && std::to_integer<std::uint8_t>(f[14 + 40]) == 136;
        if(held) {
            bool const forIt
              = advertised
             && std::equal(assigned.bytes.begin(), assigned.bytes.end(), f.begin() + 14 + 40 + 8);
            bool const solicitedFlag
              = advertised && (std::to_integer<unsigned>(f[14 + 40 + 4]) & 0x40U) != 0;
            check(forIt,
                  "a solicitation for the address DHCPv6 assigned is answered with an "
                  "advertisement for it");
            check(solicitedFlag, "  with the Solicited flag: it answers a question");
        } else {
            check(
              !advertised && board.link.transmitted == 0,
              "control: the same address when it is not (or no longer) ours is not answered for");
        }
    }
}

// A counter by its report name: the stack before the counter has none, and reads -1.
[[nodiscard]] long countedAs(NetFuzz::NullLink const& link,
                             std::string_view         name) {
    long value = -1;
    link.stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

// A Neighbor Solicitation for our address whose source link-layer address is a group hardware address: no
// neighbour's own. Learned, every frame to the peer went to every station of the group, and the answer itself did -
// a unicast Neighbor Advertisement on a group MAC (a fuzz run found it by WireCheck,
// regressions/fuzz_ipv6/ns_with_a_group_link_layer_address). Refused like RFC 1812 section 3.3.2 has a router refuse
// it from ARP: not learned, not answered, counted (neighbor_group_mac_refused). Linux takes it
// (ndisc_recv_ns, neigh_update). Through every place a neighbour's address comes from: the option, an
// advertisement's target option; the frame's source is none (testASolicitationWithoutTheOptionTeachesNothing).
void testAGroupLinkLayerAddressIsNoNeighbours() {
    MacAddress const groups[] = {MacAddress{"03:00:00:00:00:02"}, MacAddress{"33:33:ff:00:00:60"}};
    for(MacAddress const& group : groups) {
        {
            Board board;
            auto  frame = solicitationForUs(false);
            // The option's address (RFC 4861 section 4.6.1) at 26 of the message; the checksum does not change with
            // it only if it is summed again.
            auto const at = std::size_t{14 + 40 + 26};
            std::ranges::copy(group.octets, frame.begin() + static_cast<std::ptrdiff_t>(at));
            storeBigEndian<std::uint16_t>(frame, 14 + 40 + 2, 0);
            storeBigEndian<std::uint16_t>(
              frame,
              14 + 40 + 2,
              l4ChecksumV6(peerV6,
                           ourV6,
                           icmpv6,
                           std::span<std::byte const>{frame}.subspan(14 + 40)));
            board.link.receive(std::span<std::byte>{frame});
            check(board.link.transmitted == 0,
                  "an NS whose option names a group address: not answered");
            // The board knows the peer at its own address (Board): the group address does not take its place.
            check(board.link.stack.ndp.lookup(peerV6) == peerMac,
                  "  not learned: the peer's entry stays");
            check(countedAs(board.link, "neighbor_group_mac_refused") == 1, "  counted once");
        }
        {
            // No option: the frame's source is no neighbour's address either (RFC 4861 section 7.2.3 learns from the
            // option alone) - not looked at, so not refused; the answer goes to the address the cache holds.
            Board board;
            auto  frame = solicitationForUs(false);
            frame.resize(14 + 40 + 24);
            storeBigEndian<std::uint16_t>(frame, 14 + 4, 24);
            std::ranges::copy(group.octets, frame.begin() + 6);
            storeBigEndian<std::uint16_t>(frame, 14 + 40 + 2, 0);
            storeBigEndian<std::uint16_t>(
              frame,
              14 + 40 + 2,
              l4ChecksumV6(peerV6,
                           ourV6,
                           icmpv6,
                           std::span<std::byte const>{frame}.subspan(14 + 40)));
            board.link.receive(std::span<std::byte>{frame});
            check(board.link.transmitted == 1 && board.link.lastFrame.size() >= 6
                    && std::equal(peerMac.octets.begin(),
                                  peerMac.octets.end(),
                                  board.link.lastFrame.begin())
                    && board.link.stack.ndp.lookup(peerV6) == peerMac
                    && countedAs(board.link, "neighbor_group_mac_refused") == 0,
                  "an NS without an option from a group source: answered at the cached address, "
                  "not learned");
        }
    }
    // Control: the same NS with the peer's own address is answered and learned - over another address the board
    // knew it at - and counts nothing.
    Board board;
    board.link.stack.ndp.insert(peerV6, MacAddress{"02:00:00:00:00:99"}, FuzzClock::now());
    auto frame = solicitationForUs(false);
    board.link.receive(std::span<std::byte>{frame});
    check(board.link.transmitted == 1 && board.link.stack.ndp.lookup(peerV6) == peerMac
            && countedAs(board.link, "neighbor_group_mac_refused") == 0,
          "control: an NS with the peer's own address is answered and learned");
}

// ---------------------------------------------------------------------------
// Neighbor Advertisements: the validity checks and an INCOMPLETE entry
// ---------------------------------------------------------------------------

Ipv6Address const neighbourV6{"2001:db8::61"};
MacAddress const  neighbourMac{"02:00:00:00:00:61"};
MacAddress const  otherSource{"02:00:00:00:00:66"};

constexpr std::uint8_t  solicitedOverride = 0x60;   // RFC 4861 section 4.4: R 0x80, S 0x40, O 0x20
constexpr std::uint8_t  overrideOnly      = 0x20;
constexpr std::uint16_t neighbourPort     = 9501;

// A Neighbor Advertisement from the neighbour for itself (RFC 4861 section 4.4: type 136, the flags in the fifth
// octet, the target after four reserved octets), with its link-layer address as the Target Link-Layer Address option
// (section 4.6.1, type 2) when `option` - to `to` at `dstMac`, the Ethernet source `ethernetSource`.
std::vector<std::byte> advertisementOfTheNeighbour(std::uint8_t       flags,
                                                   bool               option,
                                                   Ipv6Address const& to,
                                                   MacAddress const&  dstMac,
                                                   MacAddress const&  ethernetSource) {
    std::vector<std::byte> na(option ? 32 : 24, std::byte{0});
    na[0] = std::byte{136};
    na[4] = static_cast<std::byte>(flags);
    std::ranges::copy(neighbourV6.bytes, na.begin() + 8);
    if(option) {
        na[24] = std::byte{2};
        na[25] = std::byte{1};
        std::ranges::copy(neighbourMac.octets, na.begin() + 26);
    }
    storeBigEndian<std::uint16_t>(
      na,
      2,
      l4ChecksumV6(neighbourV6, to, icmpv6, std::span<std::byte const>{na}));
    auto frame = v6Frame(na, icmpv6, neighbourV6, to, 255, dstMac);
    std::ranges::copy(ethernetSource.octets, frame.begin() + 6);
    return frame;
}

// The neighbour unresolved, a datagram waiting for it: the cache's INCOMPLETE entry (RFC 4861 section 7.2.2).
void sendToTheNeighbour(Board& board) {
    auto                         port = board.link.stack.openUdp(neighbourPort);
    std::vector<std::byte> const datagram(16, std::byte{0x5d});
    (void)port.sendTo(UdpEndpoint{IpAddr{neighbourV6}, neighbourPort},
                      std::span<std::byte const>{datagram});
}

// RFC 4861 section 7.2.5: "If the target's Neighbor Cache entry is in the INCOMPLETE state when the advertisement is
// received, one of two things happens. If the link layer has addresses and no Target Link-Layer Address option is
// included, the receiving node SHOULD silently discard the received advertisement." The stack took the Ethernet
// source for the missing option and resolved the address to whatever station sent the frame. Linux v6.12 discards
// it (net/ipv6/ndisc.c ndisc_recv_na hands neigh_update no address; net/core/neighbour.c __neigh_update: "No
// address is supplied; if we know something, use it, otherwise discard the request").
void testAnAdvertisementWithoutTheOptionDoesNotResolve() {
    Board board;
    sendToTheNeighbour(board);
    check(board.link.stack.ndp.pendingFor(neighbourV6) && !board.link.stack.ndp.lookup(neighbourV6),
          "a datagram to an unresolved neighbour waits for its address");
    auto bare = advertisementOfTheNeighbour(solicitedOverride, false, ourV6, ourMac, otherSource);
    board.link.receive(std::span<std::byte>{bare});
    check(!board.link.stack.ndp.lookup(neighbourV6),
          "an advertisement without the target's link-layer address does not resolve it");
    check(board.link.stack.ndp.pendingFor(neighbourV6), "  the datagram still waits");
    check(countedAs(board.link, "nd_na_no_target_address") == 1, "  counted once");
    auto full = advertisementOfTheNeighbour(solicitedOverride, true, ourV6, ourMac, otherSource);
    board.link.receive(std::span<std::byte>{full});
    check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
            && !board.link.stack.ndp.pendingFor(neighbourV6)
            && countedAs(board.link, "nd_na_no_target_address") == 1,
          "control: with the option it resolves to the option's address, the datagram leaves");
}

// Section 7.2.5 for an entry in any other state: "If the Override flag is set, or the supplied link-layer address
// is the same as that in the cache, or no Target Link-Layer Address option was supplied, the received
// advertisement MUST update the Neighbor Cache entry" - and with no option there is no address to put in: "The
// link-layer address in the Target Link-Layer Address option MUST be inserted in the cache (if one is supplied
// ...)". Linux answers a unicast solicitation without the option (ndisc_recv_ns: inc_opt only for a multicast
// destination), and __neigh_update keeps the cached address then (lladdr = neigh->ha). The stack moved the entry to
// the frame's Ethernet source when the answer was one it had asked for and the Override flag was set.
void testAnAnswerWithoutTheOptionKeepsTheCachedAddress() {
    Board board;
    FuzzClock::advance(std::chrono::milliseconds{1});
    board.link.stack.ndp.insert(neighbourV6, neighbourMac, FuzzClock::now());
    // The neighbour learned last is asked again (the silent-link watch's question): its answer is invited.
    check(board.link.stack.ndp.probeLastHeard(FuzzClock::now())
            && board.link.stack.ndp.askedRecently(neighbourV6, FuzzClock::now()),
          "the neighbour is asked about");
    check(!board.link.stack.ndp.isReachable(neighbourV6, FuzzClock::now()),
          "  and nothing has confirmed it yet");
    auto bare = advertisementOfTheNeighbour(solicitedOverride, false, ourV6, ourMac, otherSource);
    board.link.receive(std::span<std::byte>{bare});
    check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac,
          "an answer without the option keeps the cached address, whatever the frame's source");
    // II.: "If the Solicited flag is set, the state of the entry MUST be set to REACHABLE."
    check(board.link.stack.ndp.isReachable(neighbourV6, FuzzClock::now()), "  and confirms it");
    check(countedAs(board.link, "nd_na_no_target_address") == 0,
          "  and is no discarded advertisement");
}

// The case the rule is there for: a probe of an entry in use (RFC 4861 section 7.3.3, PROBE: "a unicast Neighbor
// Solicitation message to the neighbor using the cached link-layer address"), which Linux answers without the option.
// The answer confirms the entry - "receipt of a solicited advertisement indicates that the forward path is working"
// (section 7.2.5) - and the probes stop; dropped, the entry would be deleted after its last probe and the
// traffic to it parked behind a new resolution.
void testAProbeAnsweredWithoutTheOptionConfirmsTheEntry() {
    Board board;
    FuzzClock::advance(std::chrono::milliseconds{1});
    board.link.stack.ndp.insert(neighbourV6, neighbourMac, FuzzClock::now());
    sendToTheNeighbour(board);   // STALE and in use: DELAY, the probe after neighborDelayFirstProbe
    board.link.tick(FuzzTraits::neighborDelayFirstProbe + std::chrono::milliseconds{1});
    check(board.link.stack.ndp.probing(neighbourV6, FuzzClock::now()),
          "an entry in use that nothing confirmed is probed");
    auto bare = advertisementOfTheNeighbour(solicitedOverride, false, ourV6, ourMac, otherSource);
    board.link.receive(std::span<std::byte>{bare});
    check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
            && board.link.stack.ndp.isReachable(neighbourV6, FuzzClock::now())
            && !board.link.stack.ndp.probing(neighbourV6, FuzzClock::now()),
          "the answer without the option confirms the cached address");
    // Past the time the remaining probes would have taken, unanswered, to give the entry up.
    for(int step = 0; step < FuzzTraits::neighborMaxProbes + 1; ++step) {
        board.link.tick(FuzzTraits::ndpRetry + std::chrono::milliseconds{1});
    }
    check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
            && board.link.stack.ndp.isReachable(neighbourV6, FuzzClock::now()),
          "  the entry stays, confirmed");
}

// RFC 4861 section 7.1.2: "A node MUST silently discard any received Neighbor Advertisement messages that do not
// satisfy all of the following validity checks: ... If the IP Destination Address is a multicast address the
// Solicited flag is zero." Not checked: such an advertisement resolved an INCOMPLETE entry and, for an address
// under its duplicate address test, was a defence. Linux v6.12 drops it first ("NA: solicited NA is multicasted",
// net/ipv6/ndisc.c ndisc_recv_na).
void testASolicitedAdvertisementToAGroupIsDiscarded() {
    Ipv6Address const allNodes{"ff02::1"};
    MacAddress const  allNodesMac{"33:33:00:00:00:01"};
    {
        Board board;
        sendToTheNeighbour(board);
        auto loud = advertisementOfTheNeighbour(solicitedOverride,
                                                true,
                                                allNodes,
                                                allNodesMac,
                                                neighbourMac);
        board.link.receive(std::span<std::byte>{loud});
        check(!board.link.stack.ndp.lookup(neighbourV6)
                && board.link.stack.ndp.pendingFor(neighbourV6),
              "a solicited advertisement to all nodes resolves nothing");
        check(countedAs(board.link, "nd_na_solicited_to_group") == 1, "  counted once");
    }
    {
        Board board;
        sendToTheNeighbour(board);
        auto quiet
          = advertisementOfTheNeighbour(overrideOnly, true, allNodes, allNodesMac, neighbourMac);
        board.link.receive(std::span<std::byte>{quiet});
        check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
                && countedAs(board.link, "nd_na_solicited_to_group") == 0,
              "control: the same without the Solicited flag resolves the waiting entry");
    }
    {
        Board board;
        sendToTheNeighbour(board);
        auto direct
          = advertisementOfTheNeighbour(solicitedOverride, true, ourV6, ourMac, neighbourMac);
        board.link.receive(std::span<std::byte>{direct});
        check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
                && countedAs(board.link, "nd_na_solicited_to_group") == 0,
              "control: and with it, to our unicast address, too");
    }
}

// ---------------------------------------------------------------------------
// The rest of RFC 4861's validity checks (sections 6.1.1, 6.1.2, 7.1.1, 7.1.2, 8.1) and section 7.2.3's learning
// ---------------------------------------------------------------------------

// A neighbour discovery `message` (RFC 4861 section 4: type, code, checksum, then the body) with its checksum, from
// `from` to `to` at `dstMac` from the Ethernet source `ethernetSource`, hop limit 255.
std::vector<std::byte> ndFrame(std::vector<std::byte> message,
                               Ipv6Address const&     from,
                               Ipv6Address const&     to,
                               MacAddress const&      dstMac,
                               MacAddress const&      ethernetSource) {
    storeBigEndian<std::uint16_t>(message, 2, 0);
    storeBigEndian<std::uint16_t>(
      message,
      2,
      l4ChecksumV6(from, to, icmpv6, std::span<std::byte const>{message}));
    auto frame = v6Frame(message, icmpv6, from, to, 255, dstMac);
    std::ranges::copy(ethernetSource.octets, frame.begin() + 6);
    return frame;
}

// A Neighbor Solicitation (RFC 4861 section 4.3: type 135, four reserved octets, the target) with `code`, and the
// sender's link-layer address as the Source Link-Layer Address option (section 4.6.1, type 1) when given.
std::vector<std::byte> solicitationMessage(Ipv6Address const&        target,
                                           std::optional<MacAddress> option,
                                           std::uint8_t              code = 0) {
    std::vector<std::byte> ns(option ? 32 : 24, std::byte{0});
    ns[0] = std::byte{135};
    ns[1] = static_cast<std::byte>(code);
    std::ranges::copy(target.bytes, ns.begin() + 8);
    if(option) {
        ns[24] = std::byte{1};
        ns[25] = std::byte{1};
        std::ranges::copy(option->octets, ns.begin() + 26);
    }
    return ns;
}

// The advertisement of the neighbour for itself with its option, solicited, to us - with `code` and `target`.
std::vector<std::byte> advertisementMessage(Ipv6Address const& target,
                                            std::uint8_t       code) {
    std::vector<std::byte> na(32, std::byte{0});
    na[0] = std::byte{136};
    na[1] = static_cast<std::byte>(code);
    na[4] = static_cast<std::byte>(solicitedOverride);
    std::ranges::copy(target.bytes, na.begin() + 8);
    na[24] = std::byte{2};
    na[25] = std::byte{1};
    std::ranges::copy(neighbourMac.octets, na.begin() + 26);
    return na;
}

// A Router Advertisement (RFC 4861 section 4.2: type 134, hop limit, flags, router lifetime at octet 6, reachable
// time, retrans timer - 16 octets) with the router's link-layer address in a Source Link-Layer Address option
// (section 4.6.1): `neighbourMac`, an address the board's router entry does not hold.
std::vector<std::byte> routerAdvertisementMessage(std::uint8_t code) {
    std::vector<std::byte> ra(24, std::byte{0});
    ra[0] = std::byte{134};
    ra[1] = static_cast<std::byte>(code);
    storeBigEndian<std::uint16_t>(ra, 6, 1800);
    ra[16] = std::byte{1};
    ra[17] = std::byte{1};
    std::ranges::copy(neighbourMac.octets, ra.begin() + 18);
    return ra;
}

[[nodiscard]] bool lastIsAdvertisementTo(Board const&      board,
                                         MacAddress const& mac) {
    auto const& f = board.link.lastFrame;
    return f.size() >= 14 + 40 + 24 && std::equal(mac.octets.begin(), mac.octets.end(), f.begin())
        && std::to_integer<std::uint8_t>(f[14 + 40]) == 136
        && std::equal(ourV6.bytes.begin(), ourV6.bytes.end(), f.begin() + 14 + 40 + 8);
}

// "ICMP Code is 0" is a validity check of every neighbour discovery message: RS (section 6.1.1), RA (6.1.2), NS
// (7.1.1), NA (7.1.2), Redirect (8.1) - "backward-incompatible changes may use different Code values". Not checked:
// a solicitation with code 1 was answered and learned from, an advertisement resolved, our router's advertisement
// moved its cache entry (section 6.3.4). Linux v6.12 drops them all, after the hop limit (net/ipv6/ndisc.c ndisc_rcv:
// "NDISC: invalid ICMPv6 code").
void testANeighbourDiscoveryMessageWithACodeIsDiscarded() {
    for(std::uint8_t const code : {std::uint8_t{1}, std::uint8_t{255}}) {
        std::string const with = " (code " + std::to_string(code) + ")";
        {
            Board board;
            auto  frame = ndFrame(solicitationMessage(ourV6, neighbourMac, code),
                                  neighbourV6,
                                  ourV6,
                                  ourMac,
                                  neighbourMac);
            board.link.receive(std::span<std::byte>{frame});
            check(board.link.transmitted == 0 && !board.link.stack.ndp.lookup(neighbourV6),
                  "a solicitation" + with + " is neither answered nor learned from");
            check(countedAs(board.link, "nd_code_ignored") == 1, "  counted once");
        }
        {
            Board board;
            sendToTheNeighbour(board);
            auto frame = ndFrame(advertisementMessage(neighbourV6, code),
                                 neighbourV6,
                                 ourV6,
                                 ourMac,
                                 neighbourMac);
            board.link.receive(std::span<std::byte>{frame});
            check(!board.link.stack.ndp.lookup(neighbourV6)
                    && board.link.stack.ndp.pendingFor(neighbourV6),
                  "an advertisement" + with + " resolves nothing");
            check(countedAs(board.link, "nd_code_ignored") == 1, "  counted once");
        }
        {
            Board board;
            board.link.stack.host.v6Router = routerV6;
            auto frame                     = ndFrame(routerAdvertisementMessage(code),
                                                     routerV6,
                                                     Ipv6Address{"ff02::1"},
                                                     MacAddress{"33:33:00:00:00:01"},
                                                     peerMac);
            board.link.receive(std::span<std::byte>{frame});
            check(board.link.stack.ndp.lookup(routerV6) == peerMac,
                  "our router's advertisement" + with + " does not move its entry");
            check(countedAs(board.link, "nd_code_ignored") == 1, "  counted once");
        }
        // A router solicitation and a redirect: a host does nothing with either (section 6.1.1: "Hosts MUST
        // silently discard"; redirects are not followed) - the count is what tells the check is there.
        for(std::uint8_t const type : {std::uint8_t{133}, std::uint8_t{137}}) {
            Board                  board;
            std::vector<std::byte> message(type == 133 ? 8 : 40, std::byte{0});
            message[0] = static_cast<std::byte>(type);
            message[1] = static_cast<std::byte>(code);
            auto frame = ndFrame(message, routerV6, ourV6, ourMac, peerMac);
            board.link.receive(std::span<std::byte>{frame});
            check(countedAs(board.link, "nd_code_ignored") == 1,
                  std::string{type == 133 ? "a router solicitation" : "a redirect"} + with
                    + " is counted as discarded");
        }
    }
    // Control: each with code 0 is taken and counts nothing.
    Board board;
    auto  ns = ndFrame(solicitationMessage(ourV6, neighbourMac, 0),
                       neighbourV6,
                       ourV6,
                       ourMac,
                       neighbourMac);
    board.link.receive(std::span<std::byte>{ns});
    check(lastIsAdvertisementTo(board, neighbourMac)
            && board.link.stack.ndp.lookup(neighbourV6) == neighbourMac,
          "control: the solicitation with code 0 is answered and learned from");
    auto ra                        = ndFrame(routerAdvertisementMessage(0),
                                             routerV6,
                                             Ipv6Address{"ff02::1"},
                                             MacAddress{"33:33:00:00:00:01"},
                                             peerMac);
    board.link.stack.host.v6Router = routerV6;
    board.link.receive(std::span<std::byte>{ra});
    check(
      board.link.stack.ndp.lookup(routerV6) == neighbourMac,
      "control: our router's advertisement with code 0 moves its entry to the option's address");
    check(countedAs(board.link, "nd_code_ignored") == 0, "  and nothing is counted");
}

// Sections 7.1.1 and 7.1.2: "Target Address is not a multicast address". Not checked: a solicitation for a group
// was learned from - a cache slot taken from one frame that asks about nothing - and an advertisement for one was
// handed to the cache. Linux v6.12 drops both first ("NS: multicast target address", "NA: target address is
// multicast"; net/ipv6/ndisc.c ndisc_recv_ns, ndisc_recv_na).
void testAMulticastTargetIsDiscarded() {
    Ipv6Address const group{"ff02::1:ff00:50"};
    {
        Board board;
        auto  frame = ndFrame(solicitationMessage(group, neighbourMac),
                              neighbourV6,
                              group,
                              MacAddress{"33:33:ff:00:00:50"},
                              neighbourMac);
        board.link.receive(std::span<std::byte>{frame});
        check(!board.link.stack.ndp.lookup(neighbourV6) && board.link.transmitted == 0,
              "a solicitation for a group address is not learned from");
        check(countedAs(board.link, "nd_target_multicast") == 1, "  counted once");
    }
    {
        Board board;
        auto  frame
          = ndFrame(advertisementMessage(group, 0), neighbourV6, ourV6, ourMac, neighbourMac);
        board.link.receive(std::span<std::byte>{frame});
        check(countedAs(board.link, "nd_target_multicast") == 1,
              "an advertisement for a group address is counted as discarded");
        check(countedAs(board.link, "neighbor_unsolicited_ignored") == 0,
              "  before the cache sees it");
    }
    // Control: a unicast target is taken.
    Board board;
    auto  frame = ndFrame(solicitationMessage(neighbourV6, neighbourMac),
                          neighbourV6,
                          neighbourV6.solicitedNode(),
                          ipv6MulticastMac(neighbourV6.solicitedNode()),
                          neighbourMac);
    board.link.receive(std::span<std::byte>{frame});
    check(countedAs(board.link, "nd_target_multicast") == 0,
          "control: a solicitation for a unicast address counts nothing");
}

// Section 7.2.3: "If the Source Address is not the unspecified address and, on link layers that have addresses, the
// solicitation includes a Source Link-Layer Address option, then the recipient SHOULD create or update the Neighbor
// Cache entry" - without the option nothing is learned. The stack took the frame's Ethernet source for the missing
// option: one frame from any station moved a neighbour's entry to itself, or created one. The answer is owed all
// the same (section 7.2.4: "a unicast advertisement to the source address of the solicitation"): to the address the
// cache holds, or behind a resolution of the source like any unicast frame. Linux v6.12 the same (net/ipv6/ndisc.c
// ndisc_recv_ns: neigh_update without an address keeps the entry's; ndisc_send_na leaves through the neighbour) - and
// a solicitation to a group without the option is answered only to a neighbour the cache has (__neigh_lookup with
// creat = 0).
void testASolicitationWithoutTheOptionTeachesNothing() {
    {
        // An unknown neighbour asks us directly, from another station's Ethernet address.
        Board board;
        auto  frame = ndFrame(solicitationMessage(ourV6, std::nullopt),
                              neighbourV6,
                              ourV6,
                              ourMac,
                              otherSource);
        board.link.receive(std::span<std::byte>{frame});
        check(!board.link.stack.ndp.lookup(neighbourV6),
              "a solicitation without the option creates no entry from the Ethernet source");
        auto const& f = board.link.lastFrame;
        bool const  asks
          = board.link.transmitted == 1 && f.size() >= 14 + 40 + 24
         && std::to_integer<std::uint8_t>(f[14 + 40]) == 135
         && std::equal(neighbourV6.bytes.begin(), neighbourV6.bytes.end(), f.begin() + 14 + 40 + 8);
        check(asks && board.link.stack.ndp.pendingFor(neighbourV6),
              "  the answer waits: the source is resolved first");
        check(countedAs(board.link, "nd_ns_no_source_address") == 1, "  counted once");
        auto answer
          = advertisementOfTheNeighbour(solicitedOverride, true, ourV6, ourMac, neighbourMac);
        board.link.receive(std::span<std::byte>{answer});
        check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
                && lastIsAdvertisementTo(board, neighbourMac),
              "  resolved, the answer goes to the neighbour's own address");
        check((std::to_integer<unsigned>(f[14 + 40 + 4]) & 0x40U) != 0, "  Solicited");
    }
    {
        // A neighbour the cache holds: its entry stays, the answer goes to it.
        Board board;
        board.link.stack.ndp.insert(neighbourV6, neighbourMac, FuzzClock::now());
        auto frame = ndFrame(solicitationMessage(ourV6, std::nullopt),
                             neighbourV6,
                             ourV6,
                             ourMac,
                             otherSource);
        board.link.receive(std::span<std::byte>{frame});
        check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac,
              "a solicitation without the option does not move a cached entry");
        check(board.link.transmitted == 1 && lastIsAdvertisementTo(board, neighbourMac),
              "  answered at the cached address");
    }
    {
        // To our solicited-node group: section 4.3's option "MUST be included in multicast solicitations".
        Board board;
        auto  frame = ndFrame(solicitationMessage(ourV6, std::nullopt),
                              neighbourV6,
                              ourV6.solicitedNode(),
                              ipv6MulticastMac(ourV6.solicitedNode()),
                              otherSource);
        board.link.receive(std::span<std::byte>{frame});
        check(!board.link.stack.ndp.lookup(neighbourV6) && board.link.transmitted == 0
                && !board.link.stack.ndp.pendingFor(neighbourV6),
              "a multicast solicitation without the option from an unknown neighbour: no entry, no "
              "answer");
        check(countedAs(board.link, "nd_ns_no_source_address") == 1, "  counted once");
    }
    {
        Board board;
        board.link.stack.ndp.insert(neighbourV6, neighbourMac, FuzzClock::now());
        auto frame = ndFrame(solicitationMessage(ourV6, std::nullopt),
                             neighbourV6,
                             ourV6.solicitedNode(),
                             ipv6MulticastMac(ourV6.solicitedNode()),
                             otherSource);
        board.link.receive(std::span<std::byte>{frame});
        check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
                && board.link.transmitted == 1 && lastIsAdvertisementTo(board, neighbourMac),
              "  from a cached one: answered at the cached address, the entry stays");
    }
    // Control: with the option the entry is learned from it and the answer leaves at once.
    Board board;
    auto  frame
      = ndFrame(solicitationMessage(ourV6, neighbourMac), neighbourV6, ourV6, ourMac, otherSource);
    board.link.receive(std::span<std::byte>{frame});
    check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac && board.link.transmitted == 1
            && lastIsAdvertisementTo(board, neighbourMac)
            && countedAs(board.link, "nd_ns_no_source_address") == 0,
          "control: with the option, learned from it and answered at once");
}

// Section 7.2.3: "A valid Neighbor Solicitation that does not meet any of the following requirements MUST be
// silently discarded": its target one of ours, one we are a proxy for, or one under its duplicate address test. Only
// then "the recipient SHOULD create or update the Neighbor Cache entry". The stack learned from every solicitation
// with the option before it looked at the target: one asking about another host - the solicited-node group of ours
// is shared by every address that ends in our last three octets - created an entry or moved one. Linux v6.12 drops
// it before neigh_update (net/ipv6/ndisc.c ndisc_recv_ns, SKB_DROP_REASON_IPV6_NDISC_NS_OTHERHOST).
void testASolicitationForAnotherHostTeachesNothing() {
    // Our last three octets under another prefix: the solicitation reaches our solicited-node group.
    Ipv6Address other = ourV6;
    other.bytes[0]    = std::byte{0xfd};
    for(bool const cached : {false, true}) {
        Board board;
        if(cached) { board.link.stack.ndp.insert(neighbourV6, otherSource, FuzzClock::now()); }
        auto frame = ndFrame(solicitationMessage(other, neighbourMac),
                             neighbourV6,
                             ourV6.solicitedNode(),
                             ipv6MulticastMac(ourV6.solicitedNode()),
                             neighbourMac);
        board.link.receive(std::span<std::byte>{frame});
        check(board.link.transmitted == 0,
              "a solicitation for another host's address is not answered");
        check(cached ? board.link.stack.ndp.lookup(neighbourV6) == otherSource
                     : !board.link.stack.ndp.lookup(neighbourV6),
              cached ? "  and does not move the sender's entry"
                     : "  and creates no entry for its sender");
        check(countedAs(board.link, "nd_ns_other_host") == 1, "  counted once");
    }
    // Control: the same for our address is learned from and answered, and counts nothing.
    Board board;
    auto  frame = ndFrame(solicitationMessage(ourV6, neighbourMac),
                          neighbourV6,
                          ourV6.solicitedNode(),
                          ipv6MulticastMac(ourV6.solicitedNode()),
                          neighbourMac);
    board.link.receive(std::span<std::byte>{frame});
    check(board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
            && lastIsAdvertisementTo(board, neighbourMac)
            && countedAs(board.link, "nd_ns_other_host") == 0,
          "control: a solicitation for our address is learned from and answered");
}

// A Router Solicitation (RFC 4861 section 4.1: type 133, four reserved octets) with the sender's link-layer address
// in a Source Link-Layer Address option when given.
std::vector<std::byte> routerSolicitationMessage(std::optional<MacAddress> option) {
    std::vector<std::byte> rs(option ? 16 : 8, std::byte{0});
    rs[0] = std::byte{133};
    if(option) {
        rs[8] = std::byte{1};
        rs[9] = std::byte{1};
        std::ranges::copy(option->octets, rs.begin() + 10);
    }
    return rs;
}

// Sections 6.2.6 and 6.3.4: a router creates or updates the entry for a soliciting host from the Source Link-Layer
// Address option ("installs the link-layer address"), a host the entry for its router from the advertisement's ("If
// the advertisement contains a Source Link-Layer Address option, the link-layer address SHOULD be recorded"); without
// it neither has an address to record. The stack took the frame's Ethernet source for the missing option - one frame
// from any station moved a router's entry to itself, or gave a soliciting host the sender's address. Linux v6.12
// learns from the option only (net/ipv6/ndisc.c ndisc_recv_rs, ndisc_router_discovery: lladdr stays NULL without it).
void testARouterMessageWithoutTheOptionTeachesNothing() {
    for(bool const option : {false, true}) {
        std::string const with = option ? " with the option" : " without the option";
        {
            // Our router (the board knows it at peerMac) advertises again from another station's address.
            Board board;
            board.link.stack.host.v6Router = routerV6;
            std::vector<std::byte> ra      = routerAdvertisementMessage(0);
            if(!option) { ra.resize(16); }
            auto frame = ndFrame(ra,
                                 routerV6,
                                 allNodesMulticast,
                                 ipv6MulticastMac(allNodesMulticast),
                                 otherSource);
            board.link.receive(std::span<std::byte>{frame});
            check(board.link.stack.ndp.lookup(routerV6) == (option ? neighbourMac : peerMac),
                  option ? "control: our router's advertisement with the option moves its entry to "
                           "the option's"
                         : "our router's advertisement without the option leaves its entry at the "
                           "cached address");
            check(countedAs(board.link, "nd_router_no_source_address") == (option ? 0 : 1),
                  "  counted" + with);
        }
        {
            // A router (the advertiser running) solicited by a host the cache does not hold.
            Board board;
            board.link.stack.advertiser.start({});
            auto frame = ndFrame(
              routerSolicitationMessage(option ? std::optional{neighbourMac} : std::nullopt),
              neighbourV6,
              allRoutersMulticast,
              ipv6MulticastMac(allRoutersMulticast),
              otherSource);
            board.link.receive(std::span<std::byte>{frame});
            check(option ? board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
                         : !board.link.stack.ndp.lookup(neighbourV6),
                  option
                    ? "control: a router solicitation with the option is learned from the option"
                    : "a router solicitation without the option creates no entry from the Ethernet "
                      "source");
            check(countedAs(board.link, "nd_router_no_source_address") == (option ? 0 : 1),
                  "  counted" + with);
        }
    }
    // From :: a solicitation carries no option (section 4.1) and teaches nothing either way: not counted.
    Board board;
    board.link.stack.advertiser.start({});
    auto frame = ndFrame(routerSolicitationMessage(std::nullopt),
                         Ipv6Address{},
                         allRoutersMulticast,
                         ipv6MulticastMac(allRoutersMulticast),
                         otherSource);
    board.link.receive(std::span<std::byte>{frame});
    check(countedAs(board.link, "nd_router_no_source_address") == 0,
          "control: a router solicitation from :: is no missing option");
}

// Section 7.1.1, two of the validity checks of a solicitation from the unspecified address (a duplicate address
// probe): "the IP destination address is a solicited-node multicast address", and "there is no source link-layer
// address option in the message". Neither was checked: one to all nodes, or one naming a link-layer address, was a
// competing probe for an address under its test (the address given up) and drew a defence to all nodes for an
// address of ours. Linux v6.12 drops both before it looks at the target ("NS: bad DAD packet (wrong destination)",
// "NS: bad DAD packet (link-layer address option)"; net/ipv6/ndisc.c ndisc_recv_ns).
void testADuplicateAddressProbeIsCheckedLikeOne() {
    // The valid probe's conflict.
    UcLogShim::allow("dhcpv6: DAD conflict on {} - it will be declined");

    // RFC 4291 section 2.7.1: a solicited-node group is ff02::1:ff00:0/104 - any address's. Read at run time: a
    // constant the compiler folds would make a broken predicate a warning, not a failed check.
    struct Group {
        std::string_view text;
        bool             solicitedNode;
    };

    Group const groups[] = {
      {  "ff02::1:ff00:50",  true},
      {"ff02::1:ffab:cdef",  true},
      {  "ff02::1:fe00:50", false},
      {  "ff02::2:ff00:50", false},
      {  "ff05::1:ff00:50", false},
      {"ff02:1::1:ff00:50", false},
      {          "ff02::1", false},
    };
    for(Group const& group : groups) {
        check(Ipv6Address{group.text}.isSolicitedNodeMulticast() == group.solicitedNode,
              std::string{group.text} + (group.solicitedNode ? " is" : " is not")
                + " a solicited-node group");
    }
    Ipv6Address const assigned{"2001:db8::777"};

    struct Probe {
        std::string_view          what;
        bool                      toGroupOfTarget;   // else to all nodes
        std::optional<MacAddress> option;
        std::string_view          counter;   // the drop's, or empty: valid
    };

    auto const probe = [](std::string_view          what,
                          bool                      toGroup,
                          std::optional<MacAddress> option,
                          std::string_view          counter) {
        return Probe{.what            = what,
                     .toGroupOfTarget = toGroup,
                     .option          = option,
                     .counter         = counter};
    };
    std::vector<Probe> const probes{
      probe("to all nodes", false, std::nullopt, "nd_dad_not_solicited_node"),
      probe("with a source link-layer address option",
            true,
            neighbourMac,
            "nd_dad_with_source_address"),
      probe("to the solicited-node group, without the option (control: valid)",
            true,
            std::nullopt,
            {}),
    };
    for(Probe const& tried : probes) {
        // For an address of ours: a valid probe is defended, to all nodes.
        {
            Board             board;
            Ipv6Address const to
              = tried.toGroupOfTarget ? ourV6.solicitedNode() : allNodesMulticast;
            auto frame = ndFrame(solicitationMessage(ourV6, tried.option),
                                 Ipv6Address{},
                                 to,
                                 ipv6MulticastMac(to),
                                 neighbourMac);
            board.link.receive(std::span<std::byte>{frame});
            bool const defended
              = board.link.transmitted == 1 && board.link.lastFrame.size() >= 14 + 40 + 24
             && std::to_integer<std::uint8_t>(board.link.lastFrame[14 + 40]) == 136;
            check(defended == (tried.counter.empty()),
                  std::string{"a probe for our address "} + std::string{tried.what}
                    + (tried.counter.empty() ? " is defended" : " is not defended"));
            if(!tried.counter.empty()) {
                check(countedAs(board.link, tried.counter) == 1, "  counted once");
            }
        }
        // For an address under its test: a valid probe is a conflict.
        {
            Board board;
            board.link.stack.host.v6Dhcp          = assigned;
            board.link.stack.host.v6HasDhcp       = true;
            board.link.stack.host.v6DhcpTentative = true;
            Ipv6Address const to
              = tried.toGroupOfTarget ? assigned.solicitedNode() : allNodesMulticast;
            auto frame = ndFrame(solicitationMessage(assigned, tried.option),
                                 Ipv6Address{},
                                 to,
                                 ipv6MulticastMac(to),
                                 neighbourMac);
            board.link.receive(std::span<std::byte>{frame});
            check(board.link.stack.host.v6DhcpConflict == (tried.counter.empty()),
                  std::string{"a probe for an address under its test "} + std::string{tried.what}
                    + (tried.counter.empty() ? " is a conflict" : " is no conflict"));
        }
    }
}

// Section 4.6: the option length "value 0 is invalid. Nodes MUST silently discard an ND packet that contains an
// option with length zero." The stack ended its walk of the options there and took what came before - a
// solicitation was learned from and answered, an advertisement resolved, a router's entry moved - or, with the zero
// first, went on without the options. Linux v6.12 drops the message (net/ipv6/ndisc.c ndisc_parse_options returns
// NULL for `l == 0`; each receiver drops on NULL).
void testAZeroLengthOptionDiscardsTheMessage() {
    // A nonce (RFC 3971 section 5.3.2, type 14) of `units` eight-octet units, put in at `at` of the message.
    auto const withNonce = [](std::vector<std::byte> message, std::size_t at, std::uint8_t units) {
        std::vector<std::byte> const nonce{std::byte{14}, std::byte{units}, {}, {}, {}, {}, {}, {}};
        message.insert(message.begin() + static_cast<std::ptrdiff_t>(at),
                       nonce.begin(),
                       nonce.end());
        return message;
    };
    for(bool const first : {false, true}) {
        for(bool const zero : {true, false}) {
            // The control: the same eight octets as a nonce of length one, a valid option nobody reads.
            auto const options = [&](std::vector<std::byte> message, std::size_t start) {
                std::size_t const at = first ? start : message.size();
                return withNonce(std::move(message), at, zero ? 0 : 1);
            };
            long const        counted = zero ? 1 : 0;
            std::string const what    = std::string{zero ? "" : "control: "}
                                      + (first ? "(the nonce first) " : "(the nonce last) ");
            {
                Board board;
                auto  frame = ndFrame(options(solicitationMessage(ourV6, neighbourMac), 24),
                                      neighbourV6,
                                      ourV6,
                                      ourMac,
                                      neighbourMac);
                board.link.receive(std::span<std::byte>{frame});
                bool const taken = board.link.stack.ndp.lookup(neighbourV6) == neighbourMac
                                && lastIsAdvertisementTo(board, neighbourMac);
                check(
                  zero ? board.link.transmitted == 0 && !board.link.stack.ndp.lookup(neighbourV6)
                       : taken,
                  what
                    + (zero ? "a solicitation with a zero-length option is neither answered nor "
                              "learned from"
                            : "the solicitation with a valid option is answered and learned from"));
                check(countedAs(board.link, "nd_option_zero_length") == counted,
                      "  counted " + std::to_string(counted));
            }
            {
                Board board;
                sendToTheNeighbour(board);
                auto frame = ndFrame(options(advertisementMessage(neighbourV6, 0), 24),
                                     neighbourV6,
                                     ourV6,
                                     ourMac,
                                     neighbourMac);
                board.link.receive(std::span<std::byte>{frame});
                check((board.link.stack.ndp.lookup(neighbourV6) == neighbourMac) != zero,
                      what
                        + (zero
                             ? "an advertisement with a zero-length option resolves nothing"
                             : "the advertisement with a valid option resolves the waiting entry"));
                check(countedAs(board.link, "nd_option_zero_length") == counted,
                      "  counted " + std::to_string(counted));
            }
            {
                Board board;
                board.link.stack.host.v6Router = routerV6;
                auto frame                     = ndFrame(options(routerAdvertisementMessage(0), 16),
                                                         routerV6,
                                                         allNodesMulticast,
                                                         ipv6MulticastMac(allNodesMulticast),
                                                         otherSource);
                board.link.receive(std::span<std::byte>{frame});
                auto const entry = board.link.stack.ndp.lookup(routerV6);
                check(
                  zero ? entry == peerMac : entry == neighbourMac,
                  what
                    + (zero
                         ? "our router's advertisement with a zero-length option leaves its entry"
                         : "our router's advertisement with a valid option moves its entry"));
                check(countedAs(board.link, "nd_option_zero_length") == counted,
                      "  counted " + std::to_string(counted));
            }
            {
                // A redirect (RFC 4861 section 4.5: options behind 40 octets): a host follows none, the count says
                // the check is there.
                Board                  board;
                std::vector<std::byte> redirect(40, std::byte{0});
                redirect[0] = std::byte{137};
                auto frame
                  = ndFrame(options(std::move(redirect), 40), routerV6, ourV6, ourMac, peerMac);
                board.link.receive(std::span<std::byte>{frame});
                check(countedAs(board.link, "nd_option_zero_length") == counted,
                      what + "a redirect: counted " + std::to_string(counted));
            }
            {
                // A router solicitation to a router (the advertiser running): not learned from either.
                Board board;
                board.link.stack.advertiser.start({});
                auto frame = ndFrame(options(routerSolicitationMessage(neighbourMac), 8),
                                     neighbourV6,
                                     allRoutersMulticast,
                                     ipv6MulticastMac(allRoutersMulticast),
                                     neighbourMac);
                board.link.receive(std::span<std::byte>{frame});
                check((board.link.stack.ndp.lookup(neighbourV6) == neighbourMac) != zero,
                      what
                        + (zero
                             ? "a router solicitation with a zero-length option is not learned from"
                             : "the router solicitation with a valid option is learned from"));
                check(countedAs(board.link, "nd_option_zero_length") == counted,
                      "  counted " + std::to_string(counted));
            }
        }
    }
    // A zero-length option header in the last two octets, too short for an eight-octet unit: still an option with
    // length zero (Linux v6.12 ndisc_parse_options reads the length once two octets are left).
    Board tail;
    auto  shortTail = solicitationMessage(ourV6, neighbourMac);
    shortTail.insert(shortTail.end(), {std::byte{14}, std::byte{0}});
    auto tailFrame = ndFrame(shortTail, neighbourV6, ourV6, ourMac, neighbourMac);
    tail.link.receive(std::span<std::byte>{tailFrame});
    check(tail.link.transmitted == 0 && !tail.link.stack.ndp.lookup(neighbourV6)
            && countedAs(tail.link, "nd_option_zero_length") == 1,
          "a zero-length option in the last two octets discards the solicitation");
}

// An option whose length runs past the end of the message (or a lone octet behind the last option, too short for an
// option's header): RFC 4861 says nothing, Linux v6.12 drops the whole message (net/ipv6/ndisc.c ndisc_parse_options
// returns NULL for `opt_len < l` and for `opt_len < sizeof(struct nd_opt_hdr)`; ndisc_recv_ns, ndisc_recv_na,
// ndisc_recv_rs, ndisc_router_discovery and ndisc_redirect_rcv each drop on NULL). The stack took the options in
// front of it and answered. Now it drops it too, counted as malformed - not as a zero-length option.
void testAnOptionPastTheEndDiscardsTheMessage() {
    // The solicitation's own Source Link-Layer Address option, then `tail`.
    auto const solicitationWith = [](std::vector<std::byte> const& tail) {
        auto message = solicitationMessage(ourV6, neighbourMac);
        message.insert(message.end(), tail.begin(), tail.end());
        return ndFrame(message, neighbourV6, ourV6, ourMac, neighbourMac);
    };
    // A nonce (RFC 3971 section 5.3.2, type 14) claiming 16 octets with 8 there; the control claims the 8 it has.
    std::vector<std::byte> const overrun{std::byte{14}, std::byte{2}, {}, {}, {}, {}, {}, {}};
    std::vector<std::byte> const fits{std::byte{14}, std::byte{1}, {}, {}, {}, {}, {}, {}};
    std::vector<std::byte> const loneOctet{std::byte{14}};

    struct Case {
        char const*                   what;
        std::vector<std::byte> const* tail;
        bool                          dropped;
    };

    for(auto const& [what, tail, dropped] :
        {
          Case{             "a solicitation whose last option runs past its end",   &overrun,  true},
          Case{           "a solicitation with one octet behind its last option", &loneOctet,  true},
          Case{"control: a solicitation whose last option ends with the message",      &fits, false}
    })
    {
        Board board;
        auto  frame = solicitationWith(*tail);
        board.link.receive(std::span<std::byte>{frame});
        bool const taken = lastIsAdvertisementTo(board, neighbourMac)
                        && board.link.stack.ndp.lookup(neighbourV6) == neighbourMac;
        check(
          dropped ? board.link.transmitted == 0 && !board.link.stack.ndp.lookup(neighbourV6)
                  : taken,
          std::string{what}
            + (dropped ? ": neither answered nor learned from" : ": answered and learned from"));
        check(countedAs(board.link, "nd_malformed") == (dropped ? 1 : 0)
                && countedAs(board.link, "nd_option_zero_length") == 0,
              std::string{"  counted as malformed: "} + (dropped ? "once" : "never"));
    }
    // An advertisement for the waiting neighbour, its target option followed by one running past the end: the
    // whole message goes, the target option in front of it too.
    Board board;
    sendToTheNeighbour(board);
    auto message = advertisementMessage(neighbourV6, 0);
    message.insert(message.end(), overrun.begin(), overrun.end());
    auto frame = ndFrame(message, neighbourV6, ourV6, ourMac, neighbourMac);
    board.link.receive(std::span<std::byte>{frame});
    check(!board.link.stack.ndp.lookup(neighbourV6) && board.link.stack.ndp.pendingFor(neighbourV6)
            && countedAs(board.link, "nd_malformed") == 1,
          "an advertisement with an option past its end resolves nothing, counted as malformed");
    // The router messages and the redirect go through the same walk (Linux: ndisc_router_discovery, ndisc_recv_rs,
    // ndisc_redirect_rcv), each with its control: the same option claiming the eight octets it has.
    for(bool const overruns : {true, false}) {
        auto const& tail = overruns ? overrun : fits;
        auto const  with = [&](std::vector<std::byte> body) {
            body.insert(body.end(), tail.begin(), tail.end());
            return body;
        };
        std::string const what    = overruns ? "" : "control: ";
        long const        counted = overruns ? 1 : 0;
        {
            Board router;
            router.link.stack.host.v6Router = routerV6;
            auto routed                     = ndFrame(with(routerAdvertisementMessage(0)),
                                                      routerV6,
                                                      allNodesMulticast,
                                                      ipv6MulticastMac(allNodesMulticast),
                                                      otherSource);
            router.link.receive(std::span<std::byte>{routed});
            auto const entry = router.link.stack.ndp.lookup(routerV6);
            check((overruns ? entry == peerMac : entry == neighbourMac)
                    && countedAs(router.link, "nd_malformed") == counted,
                  what
                    + (overruns
                         ? "our router's advertisement with an option past its end leaves its entry"
                         : "our router's advertisement whose last option fits moves its entry"));
        }
        {
            Board router;
            router.link.stack.advertiser.start({});
            auto routed = ndFrame(with(routerSolicitationMessage(neighbourMac)),
                                  neighbourV6,
                                  allRoutersMulticast,
                                  ipv6MulticastMac(allRoutersMulticast),
                                  neighbourMac);
            router.link.receive(std::span<std::byte>{routed});
            check((router.link.stack.ndp.lookup(neighbourV6) == neighbourMac) != overruns
                    && countedAs(router.link, "nd_malformed") == counted,
                  what
                    + (overruns
                         ? "a router solicitation with an option past its end is not learned from"
                         : "the router solicitation whose last option fits is learned from"));
        }
        {
            Board                  host;
            std::vector<std::byte> redirect(40, std::byte{0});
            redirect[0] = std::byte{137};
            auto routed = ndFrame(with(std::move(redirect)), routerV6, ourV6, ourMac, peerMac);
            host.link.receive(std::span<std::byte>{routed});
            check(countedAs(host.link, "nd_malformed") == counted,
                  what + "a redirect with "
                    + (overruns ? "an option past its end" : "its last option fitting")
                    + ": counted as malformed " + std::to_string(counted));
        }
    }
}

void testAClosedPortFloodOverIpv6IsBudgetedAndCounted() {
    // Port Unreachables are rate limited on v6 as on v4 (RFC 4443 2.4(f)), and while the budget had no accounting
    // a missing error could not be told apart from a refused one. The peer is resolved and on link here, so every
    // error the stack decides to send leaves at once.
    Board       board;
    auto const& stats = board.link.stack.host.stats;
    auto const  flood = 200;
    for(int i = 0; i < flood; ++i) {
        auto frame = udpToClosedPortV6(static_cast<std::uint16_t>(40000 + i));
        board.link.receive(std::span<std::byte>{frame});
    }
    auto const sent    = static_cast<long>(stats.icmpv6ErrorsSent);
    auto const limited = static_cast<long>(stats.icmpv6ErrorsRateLimited);
    check(sent + limited == flood,
          "every datagram at a closed port is answered or counted as refused ("
            + std::to_string(sent) + " + " + std::to_string(limited) + ")");
    check(sent > 0 && sent <= NetFuzz::FuzzTraits::icmpErrorRate.count,
          "at most the budget is answered, and some are (sent " + std::to_string(sent) + ")");
    check(static_cast<long>(board.link.transmitted) == sent,
          "each one counted as sent left the device (" + std::to_string(board.link.transmitted)
            + " frames)");
    check(stats.icmpErrorsSent + stats.icmpErrorsRateLimited == 0, "the v4 pair stays 0");
}

// ---------------------------------------------------------------------------
// Packet Too Big and the IP layer's path MTU - the v4 twin is
// testAUdpReportTeachesTheIpLayerThePathMtu in test_icmp_path_mtu.cpp
// ---------------------------------------------------------------------------

constexpr std::uint16_t udpPort = 9500;

// Send a 1400-byte UDP datagram to the peer; returns how many frames it took.
// 1408 bytes of UDP fit one 1500-byte link frame, and two fragments on any
// path narrower than 1448.
std::size_t sendBigUdp(Board& board) {
    auto                         port = board.link.stack.openUdp(udpPort);
    std::vector<std::byte> const big(1400, std::byte{0x5c});
    board.link.transmitted  = 0;
    board.link.largestFrame = 0;
    if(!ok(port.sendTo(UdpEndpoint{IpAddr{peerV6}, udpPort}, std::span<std::byte const>{big}))) {
        return 0;
    }
    return board.link.transmitted;
}

void testAPacketTooBigTeachesTheIpLayerThePathMtu() {
    // IPv6 routers never fragment, so a datagram larger than the path is
    // dropped and the Packet Too Big is the only word of it. The v4 layer
    // already kept a path MTU per destination; the v6 layer sent every
    // datagram at Traits::ipMtu whatever came back, and only TCP learned - so
    // UDP to a destination behind a narrower path was dropped for ever.
    //
    // The report here quotes the live TCP connection, which the old code did
    // act on: what this pins is that the IP layer learns from it too.
    Board board;
    check(sendBigUdp(board) == 1, "a 1400-byte v6 datagram leaves in one frame on a 1500 link");

    board.report(TooBigOptions{.mtu = 1300}, v6Quote(board.outstandingSeq()));
    check(board.mss() == 1240, "a Packet Too Big of 1300 still sets the TCP segment size (1240)");

    auto const frames = sendBigUdp(board);
    check(frames == 2,
          "the IP layer learned it too: the same datagram now leaves as two fragments (got "
            + std::to_string(frames) + ")");
    check(board.link.largestFrame <= 14 + 1300, "none of them larger than the reported path MTU");

    // RFC 8201 section 4: the estimate is tried at full size again after a
    // while (10 minutes recommended), as on the v4 side.
    FuzzClock::advance(std::chrono::minutes{11});
    board.link.stack.ndp.insert(peerV6, peerMac, FuzzClock::now());
    check(sendBigUdp(board) == 1, "after ten minutes the path is tried at full size again");
}

void testAPacketTooBigQuotingAnyProtocolIsLearned() {
    // The path MTU belongs to the DESTINATION. The v6 parser returned on any
    // quote that was not TCP, where the v4 one learns from UDP, ICMP,
    // anything - so a UDP sender, the one with no other way to adapt,
    // was the one that never could.
    {
        Board board;
        board.report(TooBigOptions{.mtu = 1280}, v6Quote(0, 17, 8));
        auto const frames = sendBigUdp(board);
        check(frames == 2,
              "a report quoting a UDP datagram teaches the path MTU (got " + std::to_string(frames)
                + " frames)");
        check(board.link.largestFrame <= 14 + 1280, "and every fragment fits 1280");
        check(board.mss() == 1440, "while the TCP connection to the same peer is left alone");
    }
    {
        // What a router really quotes when this stack's own fragments are too
        // big: the IPv6 header with next header 44, the Fragment header.
        Board board;
        board.report(TooBigOptions{.mtu = 1300}, v6Quote(0, 44, 8));
        check(sendBigUdp(board) == 2,
              "so does a report quoting one of our fragments (next header 44)");
    }
    {
        // RFC 8201 section 4: never below the IPv6 minimum link MTU (1280, RFC
        // 8200 section 5). At 600 the datagram would be three fragments.
        Board board;
        board.report(TooBigOptions{.mtu = 600}, v6Quote(0, 17, 8));
        check(sendBigUdp(board) == 2 && board.link.largestFrame > 14 + 600
                && board.link.largestFrame <= 14 + 1280,
              "a report below 1280 is held at 1280, not obeyed");
    }
}

// RFC 5927 section 4.1, the v6 twin of testATcpQuoteTheConnectionRefusesTeachesTheIpLayerNothing in
// test_icmp_path_mtu.cpp: a Packet Too Big quoting a TCP segment the connection refuses - past SND.NXT, behind
// SND.UNA, or of no connection - teaches the IP layer nothing (Linux v6.12 tcp_v6_err, net/ipv6/tcp_ipv6.c: it
// returns before tcp_v6_mtu_reduced updates the route). One quoting the segment in flight still does.
void testAPacketTooBigTheConnectionRefusesTeachesTheIpLayerNothing() {
    Board       board;
    auto const* c = board.connection();
    check(c != nullptr && c->sndNxt.value() != c->sndUna.value(),
          "precondition: a connection with data in flight");
    if(c == nullptr) { return; }
    auto const ignored = board.link.stack.host.stats.tcpPathMtuIgnored;
    board.report(TooBigOptions{.mtu = 1300}, v6Quote((c->sndNxt + 5000U).value()));
    FuzzClock::advance(std::chrono::seconds{1});   // a fresh reply-budget token for each report
    board.report(TooBigOptions{.mtu = 1300}, v6Quote((c->sndUna - 100U).value()));
    FuzzClock::advance(std::chrono::seconds{1});
    auto noConnection = v6Quote(board.outstandingSeq());
    storeBigEndian<std::uint16_t>(noConnection, 40 + 2, static_cast<std::uint16_t>(peerPort + 1));
    board.report(TooBigOptions{.mtu = 1300}, noConnection);
    check(board.mss() == 1440,
          "TCP refuses a quote past SND.NXT, one behind SND.UNA and one of no connection");
    check(board.link.stack.host.stats.tcpPathMtuIgnored == ignored + 3, "and counts the three");
    check(sendBigUdp(board) == 1,
          "the IP layer learned nothing from them: a 1400-byte datagram leaves in one frame");

    FuzzClock::advance(std::chrono::seconds{1});
    board.report(TooBigOptions{.mtu = 1300}, v6Quote(board.outstandingSeq()));
    check(board.mss() == 1300 - 60, "a quote of the segment in flight is taken");
    check(sendBigUdp(board) == 2,
          "and teaches the IP layer: the same datagram leaves in two fragments");
}

void testAPacketTooBigMustQuoteOurOwnPacket() {
    // The v4 path checks that the quote's source is our address and that the
    // report came to our unicast address; the v6 path checked
    // neither. RFC 8201 section 4: validate that a Packet Too Big answers
    // traffic we sent.
    Ipv6Address const stranger{"2001:db8::99"};
    {
        // A quote of the live connection - ports, sequence number, destination
        // all right - but from somebody else's address.
        Board board;
        auto  quote = v6Quote(board.outstandingSeq());
        std::ranges::copy(stranger.bytes, quote.begin() + 8);
        board.report(TooBigOptions{.mtu = 1300}, quote);
        check(board.mss() == 1440,
              "a report quoting a packet from another address leaves TCP alone");
        check(board.link.stack.host.stats.icmpPathMtuIgnored == 1,
              "and is counted as a report not acted on");
        check(sendBigUdp(board) == 1, "and teaches the IP layer nothing");
    }
    {
        Board board;
        auto  quote = v6Quote(0, 17, 8);
        std::ranges::copy(stranger.bytes, quote.begin() + 8);
        board.report(TooBigOptions{.mtu = 1280}, quote);
        check(sendBigUdp(board) == 1, "nor does such a report quoting UDP");
    }
    {
        // A well-formed report of our own packet, but sent to every node on
        // the link rather than to us.
        Board                             board;
        std::array<std::uint8_t, 6> const mcastMac{0x33, 0x33, 0, 0, 0, 1};
        MacAddress                        allNodesMac{};
        for(std::size_t i = 0; i < 6; ++i) {
            allNodesMac.octets[i] = static_cast<std::byte>(mcastMac[i]);
        }
        board.report(TooBigOptions{.mtu = 1300, .to = allNodesMulticast, .dstMac = allNodesMac},
                     v6Quote(board.outstandingSeq()));
        check(board.mss() == 1440, "a report sent to ff02::1 is ignored");
        check(sendBigUdp(board) == 1, "by the IP layer too");
    }
    {
        // The positive control for the three above: the same report, ours.
        Board board;
        board.report(TooBigOptions{.mtu = 1300}, v6Quote(board.outstandingSeq()));
        check(board.mss() == 1240 && sendBigUdp(board) == 2,
              "while the same report of our own packet, to us, is acted on");
    }
}

// ---------------------------------------------------------------------------
// Echo
// ---------------------------------------------------------------------------

void checkIsValidEchoReply(Board&             board,
                           std::size_t        payloadBytes,
                           std::string const& label) {
    auto const icmp = board.lastIcmpv6();
    if(icmp.size() < 8) {
        check(false, label + ": an ICMPv6 reply was emitted");
        return;
    }
    check(icmp[0] == std::byte{129}, label + ": the reply is an echo reply (type 129)");
    check(loadBigEndian<std::uint16_t>(icmp, 4) == echoId,
          label + ": the identifier is echoed back unchanged");
    check(loadBigEndian<std::uint16_t>(icmp, 6) == echoSeq, label + ": so is the sequence number");
    check(icmp.size() == 8 + payloadBytes, label + ": the payload length is preserved");
    bool intact = icmp.size() == 8 + payloadBytes;
    for(std::size_t i = 0; intact && i < payloadBytes; ++i) {
        if(icmp[8 + i] != static_cast<std::byte>('A' + (i % 26))) { intact = false; }
    }
    check(intact, label + ": and the payload comes back byte for byte");

    // The reply's checksum covers the pseudo-header, so it can only be verified
    // against the addresses the reply actually went out with.
    auto const& f = board.link.lastFrame;
    Ipv6Address src;
    Ipv6Address dst;
    std::copy_n(f.begin() + 14 + 8, 16, src.bytes.begin());
    std::copy_n(f.begin() + 14 + 24, 16, dst.bytes.begin());
    check(l4ChecksumV6(src, dst, icmpv6, icmp) == 0, label + ": the reply's checksum is valid");
}

void testAZeroCopyEchoRequestIsTurnedAround() {
    Board board;
    board.receiveZeroCopy(echoRequestFrame(32, ourV6));
    check(board.link.transmitted == 1, "a zero-copy echo request produces exactly one reply");
    checkIsValidEchoReply(board, 32, "zero-copy");
    check(board.link.stack.host.stats.icmpv6EchoReplies == 1
            && board.link.stack.host.stats.icmpv6EchoRepliesUnsent == 0,
          "and the reply is counted as handed to the link");
}

// As on the v4 side (test_icmp_echo.cpp): an echo that goes unanswered has to be somebody's.
void testAnEchoReplyTheLinkDoesNotTakeIsCounted() {
    Board board;
    auto& stats = board.link.stack.host.stats;

    board.link.refuseFrames = true;
    board.receiveZeroCopy(echoRequestFrame(32, ourV6));
    check(board.link.transmitted == 0, "control: the link refuses, no reply leaves");
    check(stats.icmpv6EchoRepliesUnsent == 1 && stats.icmpv6EchoReplies == 0,
          "a reply the link did not take is counted as unsent, and not as a reply");

    board.link.refuseFrames = false;
    board.receiveZeroCopy(echoRequestFrame(32, ourV6));
    check(board.link.transmitted == 1 && stats.icmpv6EchoReplies == 1
            && stats.icmpv6EchoRepliesUnsent == 1,
          "the next one leaves and is counted as a reply");
}

void testTheTurnAroundDoesNotAllocate() {
    // As on the v4 side: with the pool holding nothing free but the request
    // itself, a reply is only possible if the packet was turned around.
    Board      board;
    auto const frame   = echoRequestFrame(16, ourV6);
    auto       request = board.link.stack.host.pool->allocate(frame.size());
    check(static_cast<bool>(request), "a packet is available for the request");
    std::ranges::copy(frame, request.data().begin());

    std::vector<Packet<FuzzTraits>> hoarded;
    while(true) {
        auto p = board.link.stack.host.pool->allocate(64);
        if(!p) { break; }
        hoarded.push_back(std::move(p));
    }
    check(board.link.stack.host.pool->available() == 0, "the pool is empty but for the request");

    board.link.stack.onFrame(std::move(request), FuzzClock::now());
    check(board.link.transmitted == 1, "the ping is answered with an empty pool");
    checkIsValidEchoReply(board, 16, "empty pool");
}

void testMulticastEchoIsAnsweredButBudgeted() {
    // The deliberate v4/v6 difference. v4 refuses broadcast echo outright (the
    // smurf defence); v6 answers multicast echo because RFC 4443 permits it and
    // things depend on it. That makes the budget the ONLY thing between a
    // forged packet to ff02::1 and every device on the link replying to one
    // victim at line rate.
    Ipv6Address const                 allNodes{"ff02::1"};
    std::array<std::uint8_t, 6> const mcastMac{0x33, 0x33, 0, 0, 0, 1};
    MacAddress                        dstMac{};
    for(std::size_t i = 0; i < 6; ++i) { dstMac.octets[i] = static_cast<std::byte>(mcastMac[i]); }

    Board board;
    auto  first = echoRequestFrame(16, allNodes, dstMac);
    board.link.stack.onFrame(std::span<std::byte>{first}, FuzzClock::now());
    check(board.link.transmitted == 1, "a multicast echo request IS answered");
    check(board.lastIcmpv6().size() >= 8 && board.lastIcmpv6()[0] == std::byte{129},
          "and the answer is an echo reply");

    // The reply must be sourced from an address of ours, never from the
    // multicast group it was sent to.
    auto const& f = board.link.lastFrame;
    Ipv6Address src;
    std::copy_n(f.begin() + 14 + 8, 16, src.bytes.begin());
    check(!src.isMulticast(), "sourced from one of our own addresses, not the group");

    std::size_t answered = 0;
    for(int i = 0; i < 200; ++i) {
        auto       frame  = echoRequestFrame(16, allNodes, dstMac);
        auto const before = board.link.transmitted;
        board.link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        if(board.link.transmitted > before) { ++answered; }
    }
    check(answered < 200,
          "but two hundred of them in an instant do not produce two hundred replies (got "
            + std::to_string(answered) + ")");
    check(board.link.stack.host.stats.icmpv6EchoRateLimited == 200 - answered,
          "and every one that got no reply is counted");
}

// ---------------------------------------------------------------------------
// MLD (RFC 2710). An MLD-snooping switch forwards a group only to ports that
// keep re-reporting it, so a stack that never answers the querier goes deaf
// to its groups minutes after boot - including the solicited-node groups NDP
// itself depends on. The v4 twin (on_igmp) always answered; this side had
// nothing, and only a network with an MLD-snooping switch shows it - a wired
// test network without one never does.
// ---------------------------------------------------------------------------

// A Multicast Listener Query: type 130, code 0, max-response-delay, then the
// queried address (:: for a general query). Hop limit 1 per RFC 2710.
std::vector<std::byte> mldQueryFrame(std::uint8_t hopLimit = 1) {
    std::vector<std::byte> icmp(24, std::byte{0});
    icmp[0] = std::byte{130};
    storeBigEndian<std::uint16_t>(icmp, 4, 1000);   // max response delay, ms
    Ipv6Address const allNodes{"ff02::1"};

    storeBigEndian<std::uint16_t>(icmp, 2, 0);
    auto const sum = l4ChecksumV6(routerV6, allNodes, icmpv6, std::span<std::byte const>{icmp});
    storeBigEndian<std::uint16_t>(icmp, 2, sum);

    MacAddress                        dstMac{};
    std::array<std::uint8_t, 6> const mcastMac{0x33, 0x33, 0, 0, 0, 1};
    for(std::size_t i = 0; i < 6; ++i) { dstMac.octets[i] = static_cast<std::byte>(mcastMac[i]); }
    return v6Frame(icmp, icmpv6, routerV6, allNodes, hopLimit, dstMac);
}

// The groups an MLD report burst from `link` named, in order, with every
// frame checked for the shape RFC 2710 requires: Hop-by-Hop header (for the
// Router Alert), ICMPv6 type 131, full 24-byte message.
std::vector<Ipv6Address> reportedGroups(NetFuzz::NullLink const& link) {
    std::vector<Ipv6Address> groups;
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 40 + 8 + 24) { continue; }
        if(std::to_integer<std::uint8_t>(f[14 + 6]) != 0) { continue; }
        if(std::to_integer<std::uint8_t>(f[14 + 40 + 8]) != 131) { continue; }
        Ipv6Address reported;
        std::copy_n(f.begin() + 14 + 40 + 8 + 8, 16, reported.bytes.begin());
        groups.push_back(reported);
    }
    return groups;
}

bool namesGroup(std::vector<Ipv6Address> const& reports,
                Ipv6Address                     group) {
    return std::ranges::contains(reports, group);
}

void testAnMldQueryIsAnsweredWithAReportPerGroup() {
    // RFC 2710 section 4: a General Query is answered with a Report for every
    // group the node listens on - except ff02::1, which is never reported.
    //
    // "Every group" is more than the table join_multicast() fills. The
    // solicited-node groups of our own addresses (RFC 4291 section 2.7.1) are
    // memberships too, and they are the ones Neighbor Discovery depends on:
    // a snooping switch that ages them out makes this host unresolvable. The
    // previous version of this test asserted the report count against
    // host.v6_groups.count - the implementation's own table - and therefore
    // passed while exactly those groups went unreported.
    Board board;
    auto& stack           = board.link.stack;
    board.link.keepFrames = true;

    Ipv6Address const group{"ff02::1:3"};
    check(stack.joinMulticast(IpAddr{group}), "a v6 group can be joined");
    auto const solicited = stack.host.v6LinkLocal.solicitedNode();

    board.link.frames.clear();
    board.link.transmitted = 0;
    auto query             = mldQueryFrame();
    stack.onFrame(std::span<std::byte>{query}, FuzzClock::now());

    auto const reports = reportedGroups(board.link);
    check(reports.size() == board.link.transmitted,
          "everything sent in answer was a well-formed MLD report");
    check(namesGroup(reports, group), "the explicitly joined group is reported");
    check(namesGroup(reports, solicited),
          "the link-local address's solicited-node group is reported");
    check(!namesGroup(reports, allNodesMulticast),
          "ff02::1 is never reported (RFC 2710 section 5)");
    // The Board also holds the static global OurV6, whose interface
    // identifier differs from the link-local's - a third group.
    check(namesGroup(reports, ourV6.solicitedNode()), "so is the static global's");
    check(reports.size() == 3, "and nothing else is: one report per listened group, no duplicates");
}

void testASlaacAddressAddsItsSolicitedNodeGroupToTheReports() {
    // A global address whose interface identifier differs from the
    // link-local's has its own solicited-node group; one with the same
    // identifier shares it, and must not be reported twice.
    Board board;
    auto& stack           = board.link.stack;
    board.link.keepFrames = true;

    Ipv6Address const own{"2001:db8::1234"};
    (void)stack.host.setStaticV6Address(own);
    check(stack.host.ownsV6(own), "a global address is held");

    board.link.frames.clear();
    board.link.transmitted = 0;
    auto query             = mldQueryFrame();
    stack.onFrame(std::span<std::byte>{query}, FuzzClock::now());
    auto const reports = reportedGroups(board.link);
    check(namesGroup(reports, own.solicitedNode()), "its solicited-node group is reported");
    check(namesGroup(reports, stack.host.v6LinkLocal.solicitedNode()),
          "alongside the link-local's");
    check(reports.size() == 3, "and each exactly once (nothing joined; LL, OurV6 and this one)");
}

void testReannounceSaysEveryGroupAgain() {
    // The link coming back is a new association: the access point's snooping
    // state is gone, and the groups whose services hold their sockets across
    // link loss are re-joined by nobody. reannounce_multicast() must say
    // every membership again, in both families.
    Board board;
    auto& stack   = board.link.stack;
    stack.host.ip = Ipv4Address{"192.0.2.50"};   // has_ip, so v4 reports flow

    (void)stack.joinMulticast(IpAddr{Ipv4Address{"239.6.7.8"}});
    (void)stack.joinMulticast(IpAddr{Ipv6Address{"ff02::1:3"}});

    board.link.keepFrames  = true;
    board.link.transmitted = 0;
    stack.reannounceMulticast();
    // v4: the one joined group. v6: the joined group plus the solicited-node
    // groups of the link-local and of the Board's static global - the
    // memberships NDP needs and the ones a rejoin most certainly lost.
    auto const v6Reports = reportedGroups(board.link);
    check(v6Reports.size() == 3 && namesGroup(v6Reports, Ipv6Address{"ff02::1:3"})
            && namesGroup(v6Reports, stack.host.v6LinkLocal.solicitedNode())
            && namesGroup(v6Reports, ourV6.solicitedNode()),
          "every v6 membership is said again, solicited-node groups included");
    check(board.link.transmitted == 1 + v6Reports.size(),
          "plus one IGMP report for the v4 group, and nothing else (got "
            + std::to_string(board.link.transmitted) + ")");

    // And the periodic safety net re-says them without being asked: snooping
    // state can vanish with nothing the driver can see (a switch reboot).
    // The first service tick only ARMS the interval - a boot-time burst adds
    // nothing on top of the join-time reports - so tick once, then cross it.
    board.link.tick(std::chrono::milliseconds{1});
    board.link.transmitted = 0;
    board.link.tick(FuzzTraits::multicastRereport + std::chrono::milliseconds{100});
    check(board.link.transmitted >= 3, "the periodic re-report interval re-announces unsolicited");
}

void testAnMldQueryFloodIsBudgeted() {
    // One query, N reports: a multiplier any station can trigger. The answer
    // draws on the reply budget like every other provoked reply.
    Board board;
    (void)board.link.stack.joinMulticast(IpAddr{Ipv6Address{"ff02::1:3"}});
    board.link.transmitted = 0;
    for(int i = 0; i < 500; ++i) {
        auto query = mldQueryFrame();
        board.link.stack.onFrame(std::span<std::byte>{query}, FuzzClock::now());
    }
    // Three listened groups per answered query (see the report-per-group test).
    check(board.link.transmitted <= 3UZ * FuzzTraits::icmpReplyRate.count,
          "five hundred queries in an instant draw at most the budget's worth of reports");
    check(board.link.transmitted > 0, "and the first are answered");

    board.link.transmitted = 0;
    auto query             = mldQueryFrame();
    query.resize(14 + 40 + 8);   // truncated to the ICMPv6 header
    storeBigEndian<std::uint16_t>(query, 14 + 4, 8);
    board.link.stack.onFrame(std::span<std::byte>{query}, FuzzClock::now());
    check(board.link.transmitted == 0, "a query shorter than 24 octets draws nothing");
}

// An echo request carried in two IPv6 fragments (RFC 8200 section 4.5). Each
// fragment: IPv6 header (next header 44), an 8-byte Fragment header, then a
// slice of the ICMPv6 message. The ICMPv6 checksum covers the WHOLE message,
// so it is computed before slicing.
std::vector<std::vector<std::byte>> fragmentedEcho(std::uint32_t id,
                                                   std::size_t   payloadBytes,
                                                   bool          reversed) {
    std::vector<std::byte> icmp(8 + payloadBytes, std::byte{0});
    icmp[0] = std::byte{128};   // Echo Request
    storeBigEndian<std::uint16_t>(icmp, 4, 0x4242);
    for(std::size_t i = 0; i < payloadBytes; ++i) { icmp[8 + i] = static_cast<std::byte>(i); }
    storeBigEndian<std::uint16_t>(icmp, 2, 0);
    storeBigEndian<std::uint16_t>(
      icmp,
      2,
      l4ChecksumV6(peerV6, ourV6, icmpv6, std::span<std::byte const>{icmp}));

    // Split at a multiple of 8.
    std::size_t const cut  = ((icmp.size() / 2) / 8) * 8;
    auto const        make = [&](std::size_t offset, std::size_t len, bool more) {
        std::vector<std::byte> body(8 + len, std::byte{0});
        body[0] = static_cast<std::byte>(icmpv6);   // next header after the Fragment header
        storeBigEndian<std::uint16_t>(
          body,
          2,
          static_cast<std::uint16_t>((offset & 0xfff8U) | (more ? 1U : 0U)));
        storeBigEndian<std::uint32_t>(body, 4, id);
        std::copy_n(icmp.begin() + static_cast<std::ptrdiff_t>(offset), len, body.begin() + 8);
        return v6Frame(body, 44, peerV6, ourV6);
    };
    std::vector<std::vector<std::byte>> frames;
    frames.push_back(make(0, cut, true));
    frames.push_back(make(cut, icmp.size() - cut, false));
    if(reversed) { std::swap(frames[0], frames[1]); }
    return frames;
}

void testAFragmentedIpv6DatagramIsReassembled() {
    // RFC 8200 section 4.5. The Fragment extension header had no unit test
    // and no corpus case at all: the offset
    // mask, the M bit, the 32-bit identification and the bounds of the
    // fragment data were exercised by nothing.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    stack.ndp.insert(peerV6, peerMac, FuzzClock::now());

    for(bool const reversed : {false, true}) {
        link.transmitted = 0;
        auto frames      = fragmentedEcho(0x1234 + (reversed ? 1 : 0), 900, reversed);
        stack.onFrame(std::span<std::byte>{frames[0]}, FuzzClock::now());
        check(link.transmitted == 0,
              reversed ? "the tail fragment alone draws nothing"
                       : "the first fragment alone draws nothing");
        stack.onFrame(std::span<std::byte>{frames[1]}, FuzzClock::now());
        check(link.transmitted == 1,
              reversed ? "the reversed pair reassembles into one echo reply"
                       : "the second fragment completes it: one echo reply");
        // The reply carries the whole 908-byte ICMPv6 message back.
        auto const& f = link.lastFrame;
        check(f.size() == 14 + 40 + 8 + 900 && std::to_integer<std::uint8_t>(f[14 + 40]) == 129,
              "and the reply is an Echo Reply of the full reassembled length");
        check(std::to_integer<std::uint8_t>(f[14 + 40 + 8 + 899]) == static_cast<std::uint8_t>(899),
              "with the last payload byte intact");
    }

    // A lone fragment whose data is not a multiple of 8 with M set is refused.
    link.transmitted = 0;
    std::vector<std::byte> odd(8 + 13, std::byte{0});
    odd[0] = static_cast<std::byte>(icmpv6);
    storeBigEndian<std::uint16_t>(odd, 2, 0x0001);
    storeBigEndian<std::uint32_t>(odd, 4, 0x5555);
    auto oddf = v6Frame(odd, 44, peerV6, ourV6);
    stack.onFrame(std::span<std::byte>{oddf}, FuzzClock::now());
    auto tail = fragmentedEcho(0x5555, 5, false)[1];
    stack.onFrame(std::span<std::byte>{tail}, FuzzClock::now());
    check(link.transmitted == 0,
          "a non-final fragment whose length is not a multiple of 8 does not assemble");
}

void testAnOversizedIpv6DatagramIsSentInFragments() {
    // The v6 fragmenting send loop was reachable from no test. A UDP datagram
    // larger than the MTU goes out as fragments with the Fragment header,
    // same identification, M set on all but the last, offsets in 8-byte
    // units - which is what the peer needs to reassemble it.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    stack.ndp.insert(peerV6, peerMac, FuzzClock::now());
    link.keepFrames = true;
    link.frames.clear();
    auto                         port = stack.openUdp(9600);
    std::vector<std::byte> const big(2000, std::byte{0x77});
    check(ok(port.sendTo(UdpEndpoint{IpAddr{peerV6}, 9600}, std::span<std::byte const>{big})),
          "a 2000-byte v6 datagram is accepted");
    std::size_t   fragments = 0;
    std::uint32_t ident     = 0;
    bool          sameId    = true;
    bool          offsetsOk = true;
    bool          lastM     = true;
    std::size_t   total     = 0;
    std::size_t   expectOff = 0;
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 40 + 8
           || loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 12) != 0x86dd)
        {
            continue;
        }
        if(std::to_integer<std::uint8_t>(f[14 + 6]) != 44) { continue; }
        auto const frag  = std::span<std::byte const>{f}.subspan(14 + 40);
        auto const field = loadBigEndian<std::uint16_t>(frag, 2);
        auto const id    = loadBigEndian<std::uint32_t>(frag, 4);
        if(fragments == 0) { ident = id; }
        sameId          = sameId && id == ident;
        offsetsOk       = offsetsOk && (field & 0xfff8U) == expectOff;
        auto const data = f.size() - (14 + 40 + 8);
        expectOff += data;
        lastM = (field & 1U) != 0;
        total += data;
        ++fragments;
    }
    check(fragments == 2, "it goes out as two fragments");
    check(sameId, "sharing one identification");
    check(offsetsOk, "with contiguous 8-byte-unit offsets");
    check(!lastM, "and M clear on the last");
    check(total == 8 + 2000, "carrying the UDP header plus every payload byte between them");
}

// The Identification of the next datagram we fragment for `to`: the one its fragments carry, or nothing when
// none went out.
std::optional<std::uint32_t> fragmentIdentification(Board&      board,
                                                    Ipv6Address to) {
    auto& link = board.link;
    link.stack.ndp.insert(to, peerMac, FuzzClock::now());
    link.keepFrames = true;
    link.frames.clear();
    auto                         port = link.stack.openUdp(9601);
    std::vector<std::byte> const big(2000, std::byte{0x66});
    (void)port.sendTo(UdpEndpoint{IpAddr{to}, 9601}, std::span<std::byte const>{big});
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 40 + 8
           || loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 12) != 0x86dd
           || std::to_integer<std::uint8_t>(f[14 + 6]) != 44)
        {
            continue;
        }
        return loadBigEndian<std::uint32_t>(std::span<std::byte const>{f}.subspan(14 + 40), 4);
    }
    return std::nullopt;
}

void testFragmentIdentificationsAreNotACounter() {
    // RFC 8200 section 4.5: the Identification "must be different than that of
    // any other fragmented packet sent recently with the same Source Address
    // and Destination Address". RFC 7739 section 3: one that can be predicted
    // - a counter from zero, shared by every destination - lets an off-path
    // host forge a fragment that spoils the reassembly of ours, and tells
    // anyone who receives two of them how much we sent to others in between.
    // It was exactly that: 1, 2, 3 on every device.
    Board board;
    Board other;
    other.link.stack.host.secret = NetFuzz::testKey(42 + KvasirTcpTest::keySalt);
    Ipv6Address const elsewhere{"2001:db8::61"};

    // The board's first four fragmented datagrams: the counts 1 to 4 behind them.
    auto const first      = fragmentIdentification(board, peerV6);
    auto const otherFirst = fragmentIdentification(other, peerV6);
    auto const second     = fragmentIdentification(board, peerV6);
    auto const third      = fragmentIdentification(board, elsewhere);
    auto const fourth     = fragmentIdentification(board, peerV6);
    check(first && otherFirst && second && third && fourth, "each datagram goes out in fragments");
    if(!first || !otherFirst || !second || !third || !fourth) { return; }
    check(*first != *otherFirst,
          "the first identification depends on the stack's secret, not on how many went before");
    check(*second != *first, "two datagrams to one destination carry different identifications");
    check(*third != *second + 1U,
          "and one to another destination does not follow from the last one sent to the first");
    // What the peer sees: the first, second and fourth. Behind a fixed offset
    // per destination their differences are the counts, 1 and then 2 - the one
    // datagram sent elsewhere in between shows; behind a fixed mask their XOR is.
    check(*fourth - *second != 2U && *second - *first != 1U,
          "two identifications one destination receives do not tell how many went elsewhere in "
          "between");
    std::uint32_t const firstCount  = 1;
    std::uint32_t const secondCount = 2;
    check((*second ^ *first) != (secondCount ^ firstCount), "nor does their XOR");
    // Nor their low 16 bits, all of the identification a stateless translator passes on (RFC 7739 section 4,
    // RFC 7915 section 5.1.1).
    auto const low = [](std::uint32_t id) { return static_cast<std::uint16_t>(id); };
    check(static_cast<std::uint16_t>(low(*fourth) - low(*second)) != 2U
            && static_cast<std::uint16_t>(low(*second) - low(*first)) != 1U
            && (low(*second) ^ low(*first)) != (secondCount ^ firstCount),
          "nor do their low 16 bits");

    // And distinct they are, every one: the permutation of a counter cannot repeat a value - nor can its low
    // half, the permutation of the counter's low 16 bits (test_fragment_reassembly: 2^16 in a row).
    std::vector<std::uint32_t> seen{*first, *second, *third, *fourth};
    for(int i = 0; i < 60; ++i) {
        if(auto const id = fragmentIdentification(board, peerV6)) { seen.push_back(*id); }
    }
    std::vector<std::uint16_t> lows(seen.size());
    std::ranges::transform(seen, lows.begin(), low);
    std::ranges::sort(seen);
    std::ranges::sort(lows);
    check(seen.size() == 64 && std::ranges::adjacent_find(seen) == seen.end(),
          "64 datagrams to one destination carry 64 different identifications");
    check(std::ranges::adjacent_find(lows) == lows.end(), "and 64 different low 16 bits");
}

void testAnMldQueryWithAWrongHopLimitIsIgnored() {
    // RFC 2710 section 4: MLD messages travel with hop limit 1. A query that
    // arrives with anything else has been forwarded, and answering it lets an
    // off-link sender enumerate our groups.
    Board board;
    (void)board.link.stack.joinMulticast(IpAddr{Ipv6Address{"ff02::1:3"}});
    board.link.transmitted = 0;
    auto query             = mldQueryFrame(/*hopLimit=*/64);
    board.link.stack.onFrame(std::span<std::byte>{query}, FuzzClock::now());
    check(board.link.transmitted == 0, "a query with hop limit 64 draws no report");
}

}   // namespace

int main() {
    std::printf("ICMPv6 path MTU and echo\n");
    // The whole suite, once for each place in the sequence space the peer may be (TcpPeerShift.hpp).
    KvasirTcpTest::forEachPeerShift([] {
        testAWellFormedReportReducesTheSegmentSize();
        testTheMtuIsA32BitFieldAtBytesFourToSeven();
        testTheIpv6MinimumMtuIsNeverUndercut();
        testABadIcmpv6ChecksumIsDiscarded();
        testAQuoteOfAnotherProtocolIsIgnored();
        testATruncatedQuoteIsRefused();
        testAForgedSequenceNumberIsRefused();
        testPacketTooBigIsNotSubjectToTheHopLimit255Rule();
        testReportsAreRateLimited();
        testAPacketTooBigTeachesTheIpLayerThePathMtu();
        testAPacketTooBigQuotingAnyProtocolIsLearned();
        testAPacketTooBigTheConnectionRefusesTeachesTheIpLayerNothing();
        testAPacketTooBigMustQuoteOurOwnPacket();
        testAZeroCopyEchoRequestIsTurnedAround();
        testAnEchoReplyTheLinkDoesNotTakeIsCounted();
        testTheTurnAroundDoesNotAllocate();
        testMulticastEchoIsAnsweredButBudgeted();
        testAnMldQueryIsAnsweredWithAReportPerGroup();
        testASlaacAddressAddsItsSolicitedNodeGroupToTheReports();
        testAnMldQueryWithAWrongHopLimitIsIgnored();
        testAFragmentedIpv6DatagramIsReassembled();
        testAnOversizedIpv6DatagramIsSentInFragments();
        testFragmentIdentificationsAreNotACounter();
        testAnMldQueryFloodIsBudgeted();
        testReannounceSaysEveryGroupAgain();
        testAClosedPortFloodOverIpv6IsBudgetedAndCounted();
        testADatagramToAGroupMacIsNotAnswered();
        testAFragmentedNeighborSolicitationIsIgnored();
        testAnAssignedAddressAnswersItsNeighborSolicitation();
        testAGroupLinkLayerAddressIsNoNeighbours();
        testAnAdvertisementWithoutTheOptionDoesNotResolve();
        testAnAnswerWithoutTheOptionKeepsTheCachedAddress();
        testAProbeAnsweredWithoutTheOptionConfirmsTheEntry();
        testASolicitedAdvertisementToAGroupIsDiscarded();
        testANeighbourDiscoveryMessageWithACodeIsDiscarded();
        testAMulticastTargetIsDiscarded();
        testASolicitationWithoutTheOptionTeachesNothing();
        testASolicitationForAnotherHostTeachesNothing();
        testARouterMessageWithoutTheOptionTeachesNothing();
        testADuplicateAddressProbeIsCheckedLikeOne();
        testAZeroLengthOptionDiscardsTheMessage();
        testAnOptionPastTheEndDiscardsTheMessage();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

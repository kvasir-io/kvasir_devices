// What IPv6 extension headers and IPv4 options do to a datagram on receive.
//
// Both used to be stepped over unread: the v6 walk skipped Hop-by-Hop, Routing and Destination Options by their
// length and handed whatever followed to the upper layer, and the v4 layer skipped the options by the IHL. So a
// type 0 Routing header with addresses still to visit (RFC 5095) was delivered as if it had arrived, a source-
// routed IPv4 datagram too (RFC 7126 recommends dropping it), an unknown next header vanished without a counter
// or the Parameter Problem RFC 8200 section 4 asks for, and an option whose length could not be was ignored.
//
// Every frame here is built from the field layouts of the RFCs named beside it, and every expectation is the
// RFC's: the Parameter Problem's code and pointer (RFC 4443 section 3.4 - its own example, "a Pointer field of
// 40 would indicate that the IPv6 extension header following the IPv6 header of the original packet holds an
// unrecognized Next Header field value", is a case below), what it quotes (section 2.4(c)), and when none is
// sent (section 2.4(e)). The values 253 are RFC 3692-style experiment numbers (RFC 4727 sections 2.3 and 3.6):
// a protocol and a routing type nothing implements.
//
// Counters are read by name, so the file builds against a stack without the new ones and fails there.

#include "HostEnvironment.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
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
    std::printf("  %-90s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Stack = NetFuzz::NullLink::Stack;
using Bytes = std::vector<std::byte>;

MacAddress const  ourMac  = NetFuzz::FuzzConfig::mac;
MacAddress const  peerMac = "02:00:00:00:00:02"_mac;
Ipv4Address const ourV4   = NetFuzz::FuzzConfig::ipConfig.ownIp;
Ipv4Address const peerV4{"192.0.2.60"};
Ipv6Address const ourV6{"2001:db8::50"};
Ipv6Address const peerV6{"2001:db8::60"};

constexpr std::uint16_t peerPort = 40001;
constexpr std::uint16_t ourPort  = 9040;

constexpr std::uint8_t udp          = 17;
constexpr std::uint8_t icmpv6       = 58;
constexpr std::uint8_t hopByHop     = 0;
constexpr std::uint8_t routing      = 43;
constexpr std::uint8_t destOptions  = 60;
constexpr std::uint8_t fragment     = 44;    // RFC 8200 section 4.5
constexpr std::uint8_t ah           = 51;    // RFC 4302
constexpr std::uint8_t noNext       = 59;    // RFC 8200 section 4.7
constexpr std::uint8_t experimental = 253;   // RFC 4727 sections 2.3, 3.6

// A counter by its report name; -1 when the stack has no such counter.
long counter(Stack const&     stack,
             std::string_view name) {
    long value = -1;
    stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

void put(Bytes&       out,
         std::size_t  at,
         std::uint8_t value) {
    out[at] = static_cast<std::byte>(value);
}

void append(Bytes&                     out,
            std::span<std::byte const> more) {
    out.insert(out.end(), more.begin(), more.end());
}

// A UDP datagram (RFC 768) from the peer's port to ours, its checksum over the pseudo-header of `from` and `to`.
Bytes udpDatagram(IpAddr      from,
                  IpAddr      to,
                  std::size_t dataBytes = 4) {
    Bytes datagram(8 + dataBytes, std::byte{0x5a});
    storeBigEndian<std::uint16_t>(datagram, 0, peerPort);
    storeBigEndian<std::uint16_t>(datagram, 2, ourPort);
    storeBigEndian<std::uint16_t>(datagram, 4, static_cast<std::uint16_t>(datagram.size()));
    storeBigEndian<std::uint16_t>(datagram, 6, 0);
    storeBigEndian<std::uint16_t>(
      datagram,
      6,
      l4ChecksumIp(from, to, udp, std::span<std::byte const>{datagram}));
    return datagram;
}

// ---- IPv6 -------------------------------------------------------------------------------------------------

// Ethernet (to `dstMac`) + the IPv6 header (RFC 8200 section 3): version 6, payload length, `nextHeader`, hop
// limit 64, the addresses; then `payload`.
Bytes v6Frame(std::uint8_t               nextHeader,
              std::span<std::byte const> payload,
              Ipv6Address const&         from   = peerV6,
              Ipv6Address const&         to     = ourV6,
              MacAddress const&          dstMac = ourMac) {
    Bytes frame(14 + 40, std::byte{0});
    std::ranges::copy(dstMac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    put(frame, 14, 0x60);
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(payload.size()));
    put(frame, 14 + 6, nextHeader);
    put(frame, 14 + 7, 64);
    std::ranges::copy(from.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(to.bytes, frame.begin() + 14 + 24);
    append(frame, payload);
    return frame;
}

// A Hop-by-Hop or Destination Options header of 8 octets (RFC 8200 sections 4.3, 4.6): Next Header, Hdr Ext
// Len 0, and one PadN option (section 4.2: type 1, data length N - 2 = 4) for the six octets of options.
Bytes optionsHeader(std::uint8_t nextHeader) {
    Bytes header(8, std::byte{0});
    put(header, 0, nextHeader);
    put(header, 1, 0);
    put(header, 2, 1);   // PadN
    put(header, 3, 4);
    return header;
}

// A Routing header with one address (RFC 8200 section 4.4; the type 0 layout of RFC 2460 section 4.4: Next
// Header, Hdr Ext Len = 2 x addresses, Routing Type, Segments Left, 32 reserved bits, the addresses).
Bytes routingHeader(std::uint8_t nextHeader,
                    std::uint8_t routingType,
                    std::uint8_t segmentsLeft) {
    Bytes header(8 + 16, std::byte{0});
    put(header, 0, nextHeader);
    put(header, 1, 2);
    put(header, 2, routingType);
    put(header, 3, segmentsLeft);
    Ipv6Address const via{"2001:db8::99"};
    std::ranges::copy(via.bytes, header.begin() + 8);
    return header;
}

Bytes concat(std::initializer_list<Bytes> parts) {
    Bytes out;
    for(auto const& part : parts) { append(out, part); }
    return out;
}

// An ICMPv6 Parameter Problem the stack sent (RFC 4443 section 3.4): type 4, code, pointer, the quote.
struct ParameterProblem {
    std::uint8_t  code{};
    std::uint32_t pointer{};
    Ipv6Address   from{};
    Ipv6Address   to{};
    Bytes         quote{};
    std::size_t   ipPayload{};
    bool          checksumOk{false};
};

std::vector<ParameterProblem> parameterProblems(NetFuzz::NullLink const& link) {
    std::vector<ParameterProblem> found;
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 40 + 8) { continue; }
        if(loadBigEndian<std::uint16_t>(f, 12) != 0x86dd) { continue; }
        if(std::to_integer<std::uint8_t>(f[14 + 6]) != icmpv6) { continue; }
        if(std::to_integer<std::uint8_t>(f[14 + 40]) != 4) { continue; }
        ParameterProblem pp;
        pp.code      = std::to_integer<std::uint8_t>(f[14 + 40 + 1]);
        pp.pointer   = loadBigEndian<std::uint32_t>(f, 14 + 40 + 4);
        pp.ipPayload = loadBigEndian<std::uint16_t>(f, 14 + 4);
        std::copy_n(f.begin() + 14 + 8, 16, pp.from.bytes.begin());
        std::copy_n(f.begin() + 14 + 24, 16, pp.to.bytes.begin());
        auto const message = std::span<std::byte const>{f}.subspan(14 + 40, pp.ipPayload);
        pp.quote.assign(message.begin() + 8, message.end());
        pp.checksumOk = l4ChecksumV6(pp.from, pp.to, icmpv6, message) == 0;
        found.push_back(std::move(pp));
    }
    return found;
}

// Our stack on a NullLink: the v4 address of FuzzConfig, a static global v6 address on an on-link prefix, the
// peer in both neighbour caches (so an answer leaves at once instead of behind a solicitation), and a UDP port
// open to show what reached the transport.
struct Board {
    NetFuzz::NullLink                           link;
    decltype(std::declval<Stack&>().openUdp(0)) socket{link.stack.openUdp(ourPort)};

    Board() {
        link.keepFrames = true;
        (void)link.stack.host.setStaticV6Address(ourV6);
        link.stack.host.v6Prefix = Ipv6Address{"2001:db8::"};
        link.stack.ndp.insert(peerV6, peerMac, FuzzClock::now());
        link.stack.arp.insert(peerV4, peerMac, FuzzClock::now());
        link.frames.clear();
        link.transmitted = 0;
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    // Plays `frame`; what it did, as deltas.
    struct Outcome {
        long                          delivered{};
        long                          unknownProtocol{};
        long                          refusedHeaders{};
        long                          sourceRouted{};
        long                          malformed{};
        long                          martian{};
        long                          errorsSent{};
        long                          errorsRateLimited{};
        std::vector<ParameterProblem> problems{};
        std::size_t                   sent{};
    };

    Outcome play(Bytes frame) {
        Outcome before = snapshot();
        link.frames.clear();
        link.transmitted = 0;
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        Outcome after = snapshot();
        return Outcome{.delivered         = after.delivered - before.delivered,
                       .unknownProtocol   = after.unknownProtocol - before.unknownProtocol,
                       .refusedHeaders    = after.refusedHeaders - before.refusedHeaders,
                       .sourceRouted      = after.sourceRouted - before.sourceRouted,
                       .malformed         = after.malformed - before.malformed,
                       .martian           = after.martian - before.martian,
                       .errorsSent        = after.errorsSent - before.errorsSent,
                       .errorsRateLimited = after.errorsRateLimited - before.errorsRateLimited,
                       .problems          = parameterProblems(link),
                       .sent              = link.transmitted};
    }

    [[nodiscard]] Outcome snapshot() const {
        auto const& s = link.stack;
        // A missing counter reads -1 before and after: a delta of 0, never the 1 a check wants.
        return Outcome{.delivered         = counter(s, "udp_datagrams_received"),
                       .unknownProtocol   = counter(s, "ip_unknown_protocol"),
                       .refusedHeaders    = counter(s, "ipv6_ext_headers_refused"),
                       .sourceRouted      = counter(s, "ipv4_source_routed"),
                       .malformed         = counter(s, "frames_dropped_malformed"),
                       .martian           = counter(s, "frames_dropped_martian"),
                       .errorsSent        = counter(s, "icmpv6_errors_sent"),
                       .errorsRateLimited = counter(s, "icmpv6_errors_rate_limited")};
    }
};

Bytes v6Udp() { return udpDatagram(IpAddr{peerV6}, IpAddr{ourV6}); }

// The IPv6 packet inside an Ethernet frame: what a Parameter Problem quotes, from its first octet.
std::span<std::byte const> ipPart(Bytes const& frame) {
    return std::span<std::byte const>{frame}.subspan(14);
}

bool quotes(ParameterProblem const& pp,
            Bytes const&            frame) {
    auto const packet = ipPart(frame);
    return pp.quote.size() == packet.size() && std::ranges::equal(pp.quote, packet);
}

void testARoutingHeaderWithNoSegmentsLeftIsSkipped() {
    std::puts(
      "RFC 5095 section 3 / RFC 8200 section 4.4: Segments Left 0, the Routing header is ignored");
    Board      board;
    auto const out = board.play(v6Frame(routing, concat({routingHeader(udp, 0, 0), v6Udp()})));
    check(out.delivered == 1, "an RH0 with no segments left: the datagram behind it is delivered");
    check(out.problems.empty() && out.refusedHeaders == 0, "and nothing is refused or answered");
}

void testRh0WithSegmentsLeftIsRefused() {
    std::puts(
      "RFC 5095 section 3: RH0 with segments left - discard, Parameter Problem code 0 at the type");
    Board      board;
    auto const frame = v6Frame(routing, concat({routingHeader(udp, 0, 1), v6Udp()}));
    auto const out   = board.play(frame);
    check(out.delivered == 0, "the datagram behind an RH0 with a segment left is not delivered");
    check(out.refusedHeaders == 1, "ipv6_ext_headers_refused counts it");
    check(out.problems.size() == 1, "one Parameter Problem is sent");
    if(out.problems.size() != 1) { return; }
    auto const& pp = out.problems.front();
    check(pp.code == 0, "code 0, erroneous header field (RFC 4443 section 3.4)");
    check(pp.pointer == 40 + 2,
          "pointing at the Routing Type: octet 42 of the packet (header at 40, type at +2)");
    check(pp.from == ourV6 && pp.to == peerV6, "from the address it was sent to, to its source");
    check(quotes(pp, frame),
          "quoting the whole invoking packet from its IPv6 header (it fits 1280)");
    check(pp.checksumOk, "with a valid ICMPv6 checksum");
    check(out.errorsSent == 1, "icmpv6_errors_sent counts it");
}

void testAnyRoutingTypeWithSegmentsLeftIsRefused() {
    std::puts(
      "RFC 8200 section 4.4: this host recognises no routing type - an experimental one is refused "
      "too");
    Board      board;
    auto const out
      = board.play(v6Frame(routing, concat({routingHeader(udp, experimental, 3), v6Udp()})));
    check(out.delivered == 0 && out.refusedHeaders == 1,
          "routing type 253 with segments left: refused");
    check(out.problems.size() == 1 && out.problems.front().code == 0
            && out.problems.front().pointer == 42,
          "Parameter Problem code 0 at the Routing Type");
    auto const passed
      = board.play(v6Frame(routing, concat({routingHeader(udp, experimental, 0), v6Udp()})));
    check(passed.delivered == 1 && passed.problems.empty(), "and with none left it is ignored");
}

void testAnUnknownNextHeaderDrawsAParameterProblem() {
    std::puts(
      "RFC 8200 section 4: an unrecognised next header - discard, Parameter Problem code 1");
    Board      board;
    Bytes      body(12, std::byte{0x33});
    auto const frame = v6Frame(experimental, body);
    auto const out   = board.play(frame);
    check(out.unknownProtocol == 1, "ip_unknown_protocol counts next header 253");
    check(out.problems.size() == 1, "one Parameter Problem is sent");
    if(out.problems.size() != 1) { return; }
    check(out.problems.front().code == 1, "code 1, unrecognized Next Header type");
    check(out.problems.front().pointer == 6,
          "pointing at the IPv6 header's Next Header field (octet 6)");
    check(quotes(out.problems.front(), frame), "quoting the packet");
}

void testThePointerNamesTheHeaderThatHoldsIt() {
    std::puts(
      "RFC 4443 section 3.4's example: pointer 40 = the header after the IPv6 header holds the "
      "value");
    Board      board;
    Bytes      body(8, std::byte{0x33});
    auto const out = board.play(v6Frame(destOptions, concat({optionsHeader(experimental), body})));
    check(out.unknownProtocol == 1, "counted");
    check(out.problems.size() == 1 && out.problems.front().code == 1
            && out.problems.front().pointer == 40,
          "code 1, pointer 40: the Destination Options header's Next Header field");
}

void testAhIsAnsweredAsUnrecognised() {
    std::puts("AH (51) is not implemented: counted and answered as an unrecognised next header");
    Board      board;
    Bytes      body(16, std::byte{0});
    auto const out = board.play(v6Frame(ah, body));
    check(out.unknownProtocol == 1, "the AH drop is counted (it was silent)");
    check(out.problems.size() == 1 && out.problems.front().code == 1
            && out.problems.front().pointer == 6,
          "and answered: code 1 at the Next Header field");
}

void testNoNextHeaderIsNoError() {
    std::puts("RFC 8200 section 4.7: No Next Header (59) - nothing follows, no error");
    Board      board;
    Bytes      body(8, std::byte{0});
    auto const out = board.play(v6Frame(noNext, body));
    check(out.unknownProtocol == 1, "counted as a datagram nothing here takes");
    check(out.problems.empty() && out.sent == 0, "and not answered");
}

void testTheMulticastAndSourceRulesHold() {
    std::puts(
      "RFC 4443 section 2.4(e): no error to a multicast destination, a link multicast, an "
      "unspecified source");
    Bytes const body(8, std::byte{0});
    // Each case alone - the IP multicast destination in a frame to our own MAC, the link multicast with our
    // unicast address - so that no rule hides behind another; and nothing is even counted as sent: a reply
    // to :: would die unrouted, out of sight of a frame count.
    auto const unanswered
      = [](Board::Outcome const& out) { return out.problems.empty() && out.errorsSent == 0; };
    {
        Board      board;
        auto const out = board.play(v6Frame(experimental, body, peerV6, allNodesMulticast));
        check(out.unknownProtocol == 1 && unanswered(out),
              "(e.3) to ff02::1, in a frame to our MAC: counted, not answered");
    }
    {
        Board      board;
        auto const out
          = board.play(v6Frame(experimental, body, peerV6, ourV6, "ff:ff:ff:ff:ff:ff"_mac));
        check(out.unknownProtocol == 1 && unanswered(out),
              "(e.4, e.5) to our unicast address in a broadcast frame: not answered");
    }
    {
        Board      board;
        auto const out = board.play(v6Frame(experimental, body, Ipv6Address{}, ourV6));
        // Since nothing but a packet to a group is taken from :: (Ipv6Layer::receive, RFC 4861 section 7.1.1), one to
        // our unicast address is dropped as a martian before its next header is read: unanswered as (e.6) asks, by
        // the IP layer. The rule for a group from :: is test_ip_refusals'
        // (testNothingComesFromTheUnspecifiedIpv6Address).
        check(out.martian == 1 && out.unknownProtocol == 0 && unanswered(out),
              "(e.6) from ::: dropped as a martian, not answered");
    }
    {
        Board      board;
        auto const out = board.play(
          v6Frame(routing, concat({routingHeader(udp, 0, 1), v6Udp()}), peerV6, allNodesMulticast));
        check(out.refusedHeaders == 1 && out.delivered == 0 && unanswered(out),
              "an RH0 to ff02::1 is refused and not answered");
    }
}

void testNoErrorAboutAnIcmpv6Error() {
    std::puts(
      "RFC 4443 section 2.4(e.1): an ICMPv6 error behind a refused Routing header is not answered");
    Board board;
    // A Destination Unreachable (type 1, RFC 4443 section 3.1): type, code, checksum, unused, quote.
    Bytes unreachable(8 + 40, std::byte{0});
    put(unreachable, 0, 1);
    auto const out
      = board.play(v6Frame(routing, concat({routingHeader(icmpv6, 0, 1), unreachable})));
    check(out.refusedHeaders == 1, "the Routing header is refused");
    check(out.problems.empty() && out.sent == 0, "and no error answers the error");
    // An echo request in the same place is no error, and is answered.
    Bytes echo(8, std::byte{0});
    put(echo, 0, 128);
    auto const answered = board.play(v6Frame(routing, concat({routingHeader(icmpv6, 0, 1), echo})));
    check(answered.problems.size() == 1, "an echo request there is (it is no error message)");
    // An atomic fragment between them (RFC 8200 section 4.5, offset 0 and no more pieces; RFC 6946) hides nothing:
    // the error is found behind it, as Linux's is_ineligible finds it (v6.12 net/ipv6/icmp.c, through
    // ipv6_skip_exthdr, which walks a Fragment header of offset 0 like any other).
    Bytes atomic(8, std::byte{0});
    put(atomic, 0, icmpv6);
    put(atomic, 7, 1);   // the identification
    auto const behindAtomic
      = board.play(v6Frame(routing, concat({routingHeader(fragment, 0, 1), atomic, unreachable})));
    check(behindAtomic.refusedHeaders == 1 && behindAtomic.problems.empty()
            && behindAtomic.sent == 0,
          "behind an atomic fragment it is still not answered");
    // Nor behind a first piece (offset 0, M set): its ICMPv6 header is there, and ipv6_skip_exthdr tests the offset
    // alone, not the M flag (v6.12 net/ipv6/exthdrs_core.c: `ntohs(*frag_offp) & ~0x7`).
    Bytes first = atomic;
    put(first, 3, 1);   // M: more pieces follow
    auto const behindFirst
      = board.play(v6Frame(routing, concat({routingHeader(fragment, 0, 1), first, unreachable})));
    check(behindFirst.refusedHeaders == 1 && behindFirst.problems.empty() && behindFirst.sent == 0,
          "behind a first piece it is still not answered");
    // Behind a later piece's Fragment header the octets are a piece of data, not an ICMPv6 header: answered.
    Bytes later = atomic;
    put(later, 3, 8);   // offset 1 (eight octets)
    auto const behindLater
      = board.play(v6Frame(routing, concat({routingHeader(fragment, 0, 1), later, unreachable})));
    check(behindLater.problems.size() == 1,
          "behind a later piece the octets are no error message: answered");
}

void testTheErrorsAreBudgeted() {
    std::puts("RFC 4443 section 2.4(f): the Parameter Problems draw on the ICMPv6 error budget");
    Board       board;
    Bytes const body(8, std::byte{0});
    std::size_t problems = 0;
    long        limited  = 0;
    for(int i = 0; i < 200; ++i) {
        auto const out = board.play(v6Frame(experimental, body));
        problems += out.problems.size();
        limited += out.errorsRateLimited;
    }
    check(problems == FuzzTraits::icmpErrorRate.count,
          "two hundred at one instant draw exactly the budget's burst ("
            + std::to_string(FuzzTraits::icmpErrorRate.count) + "), got "
            + std::to_string(problems));
    check(limited == 200 - static_cast<long>(problems),
          "icmpv6_errors_rate_limited counts the rest");
}

void testAHopByHopHeaderAfterAnotherIsRefused() {
    std::puts("RFC 8200 section 4.1 / 4: Hop-by-Hop anywhere but first - Parameter Problem code 1");
    Board      board;
    auto const frame
      = v6Frame(destOptions, concat({optionsHeader(hopByHop), optionsHeader(udp), v6Udp()}));
    auto const out = board.play(frame);
    check(out.delivered == 0,
          "Destination Options, then Hop-by-Hop: the datagram is not delivered");
    check(out.refusedHeaders == 1, "ipv6_ext_headers_refused counts it");
    check(out.problems.size() == 1 && out.problems.front().code == 1
            && out.problems.front().pointer == 40,
          "code 1, pointing at the Next Header field that names Hop-by-Hop (octet 40)");
    auto const first = board.play(v6Frame(hopByHop, concat({optionsHeader(udp), v6Udp()})));
    check(first.delivered == 1 && first.problems.empty(),
          "Hop-by-Hop first is walked and the datagram delivered");
    auto const both = board.play(
      v6Frame(hopByHop, concat({optionsHeader(destOptions), optionsHeader(udp), v6Udp()})));
    check(both.delivered == 1, "and so is Hop-by-Hop, Destination Options, UDP");
}

void testTheQuoteStopsAtTheMinimumMtu() {
    std::puts(
      "RFC 4443 section 2.4(c): as much of the packet as keeps the error within 1280 octets");
    Board      board;
    Bytes      body(1400, std::byte{0x44});
    auto const frame = v6Frame(experimental, body);
    auto const out   = board.play(frame);
    check(out.problems.size() == 1, "a 1440-octet packet with an unknown next header is answered");
    if(out.problems.size() != 1) { return; }
    auto const& pp = out.problems.front();
    check(pp.ipPayload == 1280 - 40,
          "the error's IPv6 payload is 1240 octets: 1280 with its header");
    check(pp.quote.size() == 1280 - 40 - 8
            && std::ranges::equal(pp.quote, ipPart(frame).first(pp.quote.size())),
          "its quote is the packet's first 1232 octets");
    check(pp.checksumOk, "checksummed");
}

// ---- IPv4 -------------------------------------------------------------------------------------------------

// Ethernet + an IPv4 header (RFC 791 section 3.1) with `options` (a multiple of four octets) + `payload`;
// version 4, IHL from the options, DF, TTL 64, protocol UDP, the header checksum computed.
Bytes v4Frame(std::span<std::byte const> options,
              std::span<std::byte const> payload) {
    std::size_t const headerBytes = 20 + options.size();
    Bytes             frame(14 + headerBytes, std::byte{0});
    std::ranges::copy(ourMac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    put(frame, 14, static_cast<std::uint8_t>(0x40 | (headerBytes / 4)));
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 2,
                                  static_cast<std::uint16_t>(headerBytes + payload.size()));
    storeBigEndian<std::uint16_t>(frame, 14 + 6, 0x4000);
    put(frame, 14 + 8, 64);
    put(frame, 14 + 9, udp);
    std::ranges::copy(peerV4.octets, frame.begin() + 14 + 12);
    std::ranges::copy(ourV4.octets, frame.begin() + 14 + 16);
    std::ranges::copy(options, frame.begin() + 14 + 20);
    storeBigEndian<std::uint16_t>(
      frame,
      14 + 10,
      ipChecksum(std::span<std::byte const>{frame}.subspan(14, headerBytes)));
    append(frame, payload);
    return frame;
}

Bytes octets(std::initializer_list<std::uint8_t> values) {
    Bytes out;
    for(auto const v : values) { out.push_back(static_cast<std::byte>(v)); }
    return out;
}

Bytes v4Udp() { return udpDatagram(IpAddr{peerV4}, IpAddr{ourV4}); }

// A source route with one address (RFC 791 section 3.1, "Loose Source and Record Route" / "Strict Source and
// Record Route": type, length 7 = 3 + 4, pointer 4, the address), then End of Option List to fill the word.
Bytes sourceRoute(std::uint8_t type) { return octets({type, 7, 4, 192, 0, 2, 1, 0}); }

void testSourceRoutedDatagramsAreDropped() {
    std::puts("RFC 7126 sections 4.3.5, 4.4.5: LSRR and SSRR - the recommended default is drop");
    for(std::uint8_t const type : {std::uint8_t{131}, std::uint8_t{137}}) {
        Board             board;
        std::string const name = type == 131 ? "LSRR (131)" : "SSRR (137)";
        auto const        out  = board.play(v4Frame(sourceRoute(type), v4Udp()));
        check(out.delivered == 0, name + ": the datagram is not delivered");
        check(out.sourceRouted == 1, name + ": ipv4_source_routed counts it");
        check(out.sent == 0, name + ": and nothing is sent in reply");
    }
    Board      board;
    auto const out = board.play(v4Frame(octets({1, 1, 1, 1, 131, 7, 4, 192, 0, 2, 1, 0}), v4Udp()));
    check(out.delivered == 0 && out.sourceRouted == 1, "found behind No Operation padding too");
}

void testHarmlessOptionsAreIgnored() {
    std::puts(
      "RFC 7126 sections 4.1.5, 4.2.5, 4.8: No Operation, End of Option List, Router Alert are no "
      "reason to drop");

    struct Case {
        char const* what;
        Bytes       options;
    };

    for(auto const& c :
        {
          Case{                 "three No Operations and End of Option List",octets({1, 1, 1, 0})                                                                             },
          Case{            "Router Alert (RFC 2113: 148, length 4, value 0)",           octets({148, 4, 0, 0})},
          Case{"End of Option List, then padding that reads as a bad option",
               octets({0, 7, 1, 0xff})                                                                        },
          Case{                         "Record Route (7) of one empty slot", octets({7, 7, 4, 0, 0, 0, 0, 0})}
    })
    {
        Board      board;
        auto const out = board.play(v4Frame(c.options, v4Udp()));
        check(out.delivered == 1 && out.malformed == 0, std::string{c.what} + ": delivered");
    }
}

void testAMalformedOptionIsADrop() {
    std::puts(
      "RFC 1122 section 3.2.1.8: an option length outside the possible range is a malformed "
      "datagram");

    struct Case {
        char const* what;
        Bytes       options;
    };

    for(auto const& c :
        {
          Case{"a length of 1 (below the type and length octets)",  octets({7, 1, 0, 0})},
          Case{             "a length of 0 (would never advance)",  octets({7, 0, 0, 0})},
          Case{                        "a length past the header", octets({7, 40, 4, 0})},
          Case{        "a type octet with no room for its length", octets({1, 1, 1, 68})}
    })
    {
        Board      board;
        auto const out = board.play(v4Frame(c.options, v4Udp()));
        check(out.delivered == 0 && out.malformed == 1,
              std::string{c.what} + ": dropped, counted in frames_dropped_malformed");
    }
}

}   // namespace

int main() {
    FuzzClock::reset();
    testARoutingHeaderWithNoSegmentsLeftIsSkipped();
    testRh0WithSegmentsLeftIsRefused();
    testAnyRoutingTypeWithSegmentsLeftIsRefused();
    testAnUnknownNextHeaderDrawsAParameterProblem();
    testThePointerNamesTheHeaderThatHoldsIt();
    testAhIsAnsweredAsUnrecognised();
    testNoNextHeaderIsNoError();
    testTheMulticastAndSourceRulesHold();
    testNoErrorAboutAnIcmpv6Error();
    testTheErrorsAreBudgeted();
    testAHopByHopHeaderAfterAnotherIsRefused();
    testTheQuoteStopsAtTheMinimumMtu();
    testSourceRoutedDatagramsAreDropped();
    testHarmlessOptionsAreIgnored();
    testAMalformedOptionIsADrop();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

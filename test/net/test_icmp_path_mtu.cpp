// The ICMP parser that feeds path-MTU discovery.
//
// Tcp::on_path_mtu is already well covered (test_tcp_transfer.cpp) - but every
// one of those checks calls it DIRECTLY, with hand-picked arguments. Nothing
// tested the code that decides what those arguments are: the length checks, the
// IHL arithmetic, the protocol check, and the two bytes the next-hop MTU is
// read from (Icmp.hpp). That left the hardened core guarded by an unexamined
// parser, which is the worst possible split - a wrong offset there feeds a
// plausible number into code that will faithfully act on it, and every existing
// test still passes.
//
// So these tests deliver real Ethernet frames and assert on what the connection
// ends up believing. The parser is never called by name.
//
// WHAT THESE TESTS CAN AND CANNOT SEE. Each check below was confirmed by
// mutation: break the guard it names, and it - and only it - fails. Four of the
// parser's guards behave that way. Two do not, and it is worth saying which:
//
//   * `msg.size() < QuoteOffset + ihl + 8`, which makes sure the sequence
//     number is actually present
//   * `ihl < 20`, which rejects a quoted header shorter than an IPv4 header
//
// Removing either changes no OBSERVABLE behaviour, because the garbage that
// gets read then fails the RFC 5927 window check (or names a connection that
// does not exist) and the report is dropped anyway. What removing them really
// does is read past the end of the frame - which no black-box assertion can
// see, and which ASan catches immediately. That is the fuzzer's job, not this
// file's: see the frag-needed cases in frames/handwritten/icmp_path_mtu.json,
// and the seed of the same name under test/net_fuzz/corpus/fuzz_icmp/, which
// reproduces the overflow in one run with the `+ 8` guard removed.
//
// The message is RFC 1191 section 4:
//
//   0        type = 3 (Destination Unreachable)
//   1        code = 4 (Fragmentation Needed and DF Set)
//   2..3     checksum
//   4..5     unused (zero)
//   6..7     next-hop MTU          <-- the field under test
//   8..      the IP header and first 8 bytes of the datagram that failed

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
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
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t serverPort = 8080;
constexpr std::uint16_t peerPort   = 40007;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};
MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  peerMac{"02:00:00:00:00:02"};

// ---------------------------------------------------------------------------
// Building the frames
// ---------------------------------------------------------------------------

std::vector<std::byte> segment(std::uint16_t              sport,
                               std::uint16_t              dport,
                               std::uint32_t              seq,
                               std::uint32_t              ack,
                               std::uint8_t               flags,
                               std::uint16_t              window,
                               std::span<std::byte const> payload = {}) {
    std::vector<std::byte> out(20 + payload.size());
    storeBigEndian<std::uint16_t>(out, 0, sport);
    storeBigEndian<std::uint16_t>(out, 2, dport);
    storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
    storeBigEndian<std::uint32_t>(out, 8, ack);
    out[12] = static_cast<std::byte>(5 << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, window);
    if(!payload.empty()) { std::memcpy(out.data() + 20, payload.data(), payload.size()); }
    return out;
}

// The quote: the header of the datagram that was too big, plus enough of its
// TCP header to name the connection and carry the sequence number.
//
// `header_words` is the IHL. A real router quotes whatever header it saw, and a
// datagram carrying IP options has a header longer than 20 bytes - which is the
// case that catches a parser assuming a fixed offset.
std::vector<std::byte> quotedDatagram(std::uint32_t seq,
                                      std::uint8_t  protocol    = std::to_underlying(IpProto::tcp),
                                      std::size_t   headerWords = 5,
                                      std::size_t   tcpBytes    = 8) {
    std::size_t const      ihl = headerWords * 4;
    std::vector<std::byte> quote(ihl + tcpBytes, std::byte{0});
    quote[0] = static_cast<std::byte>((4 << 4) | (headerWords & 0x0f));
    storeBigEndian<std::uint16_t>(quote, 2, static_cast<std::uint16_t>(ihl + 20));
    quote[8] = std::byte{64};   // TTL
    quote[9] = static_cast<std::byte>(protocol);
    // The datagram that failed was ours: from us, to the peer.
    std::ranges::copy(ourIp.octets, quote.begin() + 12);
    std::ranges::copy(peerIp.octets, quote.begin() + 16);
    if(tcpBytes >= 8) {
        storeBigEndian<std::uint16_t>(quote, ihl + 0, serverPort);
        storeBigEndian<std::uint16_t>(quote, ihl + 2, peerPort);
        storeBigEndian<std::uint32_t>(quote, ihl + 4, seq);
    }
    return quote;
}

struct IcmpOptions {
    std::uint8_t  type          = 3;   // Destination Unreachable
    std::uint8_t  code          = 4;   // Fragmentation Needed and DF Set
    std::uint16_t nextHopMtu    = 576;
    std::uint16_t unusedHalf    = 0;   // bytes 4..5, which are NOT the MTU
    bool          validChecksum = true;
    std::size_t   truncateTo    = 0;   // 0 = leave whole
};

// A full Ethernet + IPv4 + ICMP frame, addressed to us from the peer.
std::vector<std::byte> icmpFrame(IcmpOptions const&         options,
                                 std::span<std::byte const> quote) {
    std::vector<std::byte> icmp(8 + quote.size(), std::byte{0});
    icmp[0] = static_cast<std::byte>(options.type);
    icmp[1] = static_cast<std::byte>(options.code);
    storeBigEndian<std::uint16_t>(icmp, 4, options.unusedHalf);
    storeBigEndian<std::uint16_t>(icmp, 6, options.nextHopMtu);
    std::ranges::copy(quote, icmp.begin() + 8);

    if(options.truncateTo != 0 && options.truncateTo < icmp.size()) {
        icmp.resize(options.truncateTo);
    }

    storeBigEndian<std::uint16_t>(icmp, 2, 0);
    auto const sum = ipChecksum(std::span<std::byte const>{icmp});
    storeBigEndian<std::uint16_t>(
      icmp,
      2,
      options.validChecksum ? sum : static_cast<std::uint16_t>(sum ^ 0xffffU));

    std::vector<std::byte> frame(14 + 20 + icmp.size(), std::byte{0});
    std::ranges::copy(ourMac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);

    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + icmp.size()));
    frame[14 + 8] = std::byte{64};   // TTL
    frame[14 + 9] = static_cast<std::byte>(std::to_underlying(IpProto::icmp));
    std::ranges::copy(peerIp.octets, frame.begin() + 14 + 12);
    std::ranges::copy(ourIp.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(icmp, frame.begin() + 14 + 20);
    return frame;
}

// ---------------------------------------------------------------------------
// A connection with data in flight, which is what a path-MTU report is about
// ---------------------------------------------------------------------------

struct Sender {
    NetFuzz::NullLink link;

    Sender(Sender const&)            = delete;
    Sender& operator=(Sender const&) = delete;

    void deliver(std::vector<std::byte>& seg) {
        IpAddr const src{peerIp};
        IpAddr const dst{ourIp};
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

    // Defined before the constructor deliberately: a member with a deduced
    // return type cannot be called until the compiler has seen its body.
    [[nodiscard]] auto* connection() {
        for(auto& c : link.stack.tcp.conns) {
            if(c.state != TcpState::closed && c.remotePort == peerPort && c.localPort == serverPort)
            {
                return &c;
            }
        }
        return static_cast<decltype(link.stack.tcp.conns.data())>(nullptr);
    }

    Sender() {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(23 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto syn = segment(peerPort, serverPort, 1000, 0, tcp_flag::syn, 65535);
        deliver(syn);
        auto ack = segment(peerPort,
                           serverPort,
                           1001,
                           NetFuzz::halfOpenAck(link.stack, peerPort).value_or(0),
                           tcp_flag::ack,
                           65535);
        deliver(ack);
        auto* c = connection();
        if(c != nullptr) {
            // The test's SYN carries no MSS option, so the connection sits at the
            // 536-byte default and there is nothing a report could reduce. Set
            // what a real Ethernet peer would have negotiated.
            c->mss = 1460;
            std::vector<std::byte> const payload(4096, std::byte{0x55});
            (void)c->send(std::span<std::byte const>{payload});
            link.stack.tcp.service(FuzzClock::now());
        }
    }

    // Send one ICMP frame in through the real receive path.
    void report(IcmpOptions const&         options,
                std::span<std::byte const> quote) {
        auto frame = icmpFrame(options, quote);
        link.receive(frame);
    }

    // The sequence number the report has to quote: RFC 5927 section 7.2 wants
    // it inside what is actually outstanding, and snd_una always is.
    [[nodiscard]] std::uint32_t outstandingSeq() {
        auto const* c = connection();
        return c != nullptr ? c->sndUna.value() : 0;
    }

    [[nodiscard]] std::uint16_t mss() {
        auto const* c = connection();
        return c != nullptr ? c->mss : 0;
    }
};

// ---------------------------------------------------------------------------

// Without this every "was ignored" below could be a harness that never reached
// the parser at all.
void testAWellFormedReportReducesTheSegmentSize() {
    Sender sender;
    check(sender.connection() != nullptr, "the connection is established");
    check(sender.mss() == 1460, "and starts at the negotiated segment size");

    sender.report(IcmpOptions{.nextHopMtu = 576}, quotedDatagram(sender.outstandingSeq()));
    check(sender.mss() == 536, "a frag-needed report of MTU 576 sets the segment size to 536");
}

// RFC 9293 section 3.9.2.2: "TCP implementations MUST silently discard any received ICMP Source Quench messages"
// (MUST-55); and of the soft errors - "Destination Unreachable -- codes 0, 1, 5; Time Exceeded -- codes 0, 1; and
// Parameter Problem" - "a TCP implementation MUST NOT abort the connection" (MUST-56). Each of them quotes the
// connection's own segment here, and carries 576 where a path-MTU report has its MTU: none may be read as one.
void testAnIcmpErrorThatIsNoPathMtuReportLeavesTheConnectionAlone() {
    struct Case {
        std::uint8_t type;
        std::uint8_t code;
        char const*  what;
    };

    Case const cases[]{
      { 4, 0,                                         "Source Quench"},
      { 4, 4,   "Source Quench with the code of Fragmentation Needed"},
      { 3, 0,             "Destination Unreachable, network (code 0)"},
      { 3, 1,                "Destination Unreachable, host (code 1)"},
      { 3, 5, "Destination Unreachable, source route failed (code 5)"},
      {11, 0,                              "Time Exceeded in transit"},
      {11, 1,                           "Time Exceeded in reassembly"},
      {12, 0,                                     "Parameter Problem"},
    };
    for(auto const& one : cases) {
        Sender      sender;
        auto const* before = sender.connection();
        if(before == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        auto const sent = sender.link.transmitted;
        auto const next = before->sndNxt;
        sender.report(IcmpOptions{.type = one.type, .code = one.code, .nextHopMtu = 576},
                      quotedDatagram(sender.outstandingSeq()));
        auto const* after = sender.connection();
        check(after != nullptr && after->state == TcpState::established && after->mss == 1460
                && after->sndNxt == next && sender.link.transmitted == sent,
              std::string{one.what} + ": the connection it names is as it was");
    }
}

void testTheMtuIsReadFromBytesSixAndSeven() {
    // The unused half (bytes 4..5) sits directly before the MTU and is the
    // offset a reader would land on by counting the header as two words instead
    // of one and a half. Put a value there that WOULD be obeyed if it were
    // read - 1200 gives an MSS of 1160, comfortably below the starting 1460 -
    // and a different one in the real field.
    Sender sender;
    sender.report(IcmpOptions{.nextHopMtu = 576, .unusedHalf = 1200},
                  quotedDatagram(sender.outstandingSeq()));
    check(sender.mss() == 536, "the next-hop MTU is taken from bytes 6..7, not 4..5");
}

void testABadIcmpChecksumIsDiscarded() {
    // RFC 1122 section 3.2.2. The frag-needed path sits after the checksum
    // gate, so this proves the gate covers it and not only echo.
    Sender sender;
    sender.report(IcmpOptions{.nextHopMtu = 576, .validChecksum = false},
                  quotedDatagram(sender.outstandingSeq()));
    check(sender.mss() == 1460, "a report with a bad ICMP checksum does not change the MSS");
}

void testTheQuotedHeaderLengthIsHonoured() {
    // A datagram carrying IP options has a header longer than 20 bytes, and the
    // ports live after it. A parser that assumes 20 reads four bytes of options
    // as the port pair, matches no connection, and silently does nothing - so
    // path-MTU discovery quietly stops working for exactly the paths that add
    // options. The failure mode is a hang, not an error.
    Sender sender;
    sender.report(IcmpOptions{.nextHopMtu = 576},
                  quotedDatagram(sender.outstandingSeq(), std::to_underlying(IpProto::tcp), 6));
    check(sender.mss() == 536, "a quote whose IHL is 6 words still names the connection");
}

void testANonsenseHeaderLengthIsRefused() {
    // IHL below five words cannot be a real IPv4 header; obeying it would read
    // the ports from inside the header itself.
    Sender sender;
    sender.report(IcmpOptions{.nextHopMtu = 576},
                  quotedDatagram(sender.outstandingSeq(), std::to_underlying(IpProto::tcp), 4));
    check(sender.mss() == 1460, "a quote claiming an IHL below 5 words is ignored");
}

void testAQuoteOfAnotherProtocolIsIgnored() {
    // The bytes after the header would parse as ports and a sequence number for
    // any protocol. Only TCP has a connection to reduce.
    Sender sender;
    sender.report(IcmpOptions{.nextHopMtu = 576},
                  quotedDatagram(sender.outstandingSeq(), std::to_underlying(IpProto::udp)));
    check(sender.mss() == 1460, "a report quoting a UDP datagram does not touch a TCP connection");
}

void testAUdpReportTeachesTheIpLayerThePathMtu() {
    // Every datagram leaves with DF set and only TCP learned from
    // the report, so UDP to a destination behind a narrower path was dropped
    // by the router, for ever. The IP layer now keeps a path MTU per
    // destination and fragments the next datagram to it (RFC 1191).
    Sender                       sender;
    auto&                        link  = sender.link;
    auto&                        stack = link.stack;
    auto                         port  = stack.openUdp(9400);
    std::vector<std::byte> const big(1400, std::byte{0x5c});
    UdpEndpoint const            peer{IpAddr{peerIp}, 9400};

    link.transmitted = 0;
    check(ok(port.sendTo(peer, std::span<std::byte const>{big})), "a 1400-byte datagram is sent");
    check(link.transmitted == 1, "in one frame on a 1500-byte link");

    sender.report(IcmpOptions{.nextHopMtu = 600},
                  quotedDatagram(0, std::to_underlying(IpProto::udp)));

    link.transmitted  = 0;
    link.largestFrame = 0;
    check(ok(port.sendTo(peer, std::span<std::byte const>{big})),
          "the same datagram is sent again");
    check(link.transmitted == 3,
          "now as three fragments that fit a 600-byte path (got " + std::to_string(link.transmitted)
            + ")");
    // Every fragment fits: Ethernet + IP + <= 576 of payload.
    check(link.largestFrame <= 14 + 600, "none of them larger than the reported MTU");

    // A report whose quote names a source that is not us is ignored.
    Sender other;
    auto   forged = quotedDatagram(0, std::to_underlying(IpProto::udp));
    std::ranges::copy(peerIp.octets, forged.begin() + 12);   // "your" datagram was from the peer?
    other.report(IcmpOptions{.nextHopMtu = 600}, forged);
    auto port2             = other.link.stack.openUdp(9401);
    other.link.transmitted = 0;
    (void)port2.sendTo(peer, std::span<std::byte const>{big});
    check(other.link.transmitted == 1, "a report quoting somebody else's datagram changes nothing");

    // And the entry ages out: after ten minutes the full size is tried again.
    FuzzClock::advance(std::chrono::minutes{11});
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    link.transmitted = 0;
    (void)port.sendTo(peer, std::span<std::byte const>{big});
    check(link.transmitted == 1,
          "after RFC 1191's ten minutes the path is tried at full size again");
}

void testATruncatedQuoteIsRefused() {
    // A router is only obliged to quote the header plus eight bytes, and a
    // damaged or hostile one may send less. Reading a sequence number that is
    // not there is what turns a short frame into a wrong decision.
    {
        Sender sender;
        // Header only, no TCP bytes at all.
        sender.report(
          IcmpOptions{.nextHopMtu = 576},
          quotedDatagram(sender.outstandingSeq(), std::to_underlying(IpProto::tcp), 5, 0));
        check(sender.mss() == 1460, "a quote carrying no TCP header at all is ignored");
    }
    {
        Sender sender;
        // Ports present, but the sequence number cut in half.
        sender.report(
          IcmpOptions{.nextHopMtu = 576},
          quotedDatagram(sender.outstandingSeq(), std::to_underlying(IpProto::tcp), 5, 6));
        check(sender.mss() == 1460, "a quote stopping inside the sequence number is ignored");
        check(sender.link.stack.host.stats.icmpPathMtuIgnored == 1,
              "and counted as a report not acted on");
    }
    {
        Sender sender;
        // The whole ICMP message chopped to the header and a few bytes.
        sender.report(IcmpOptions{.nextHopMtu = 576, .truncateTo = 12},
                      quotedDatagram(sender.outstandingSeq()));
        check(sender.mss() == 1460, "an ICMP message with almost no quote is ignored");
    }
}

// A report has to be about a datagram WE sent: the quote's source is our address. One that quotes somebody else's
// datagram is refused before anything looks at it - and that was said nowhere.
void testAReportQuotingAnotherHostsDatagramIsCounted() {
    Sender sender;
    auto   quote = quotedDatagram(sender.outstandingSeq());
    std::ranges::copy(Ipv4Address{"192.0.2.99"}.octets, quote.begin() + 12);
    sender.report(IcmpOptions{.nextHopMtu = 576}, quote);
    check(sender.mss() == 1460, "a report that quotes another host's datagram changes nothing");
    check(sender.link.stack.host.stats.icmpPathMtuIgnored == 1, "and is counted as not acted on");
    // A report about UDP with no MTU in it teaches nothing either.
    Sender other;
    other.report(IcmpOptions{.nextHopMtu = 0},
                 quotedDatagram(other.outstandingSeq(), std::to_underlying(IpProto::udp)));
    check(other.link.stack.host.stats.icmpPathMtuIgnored == 1,
          "a report about UDP that names no MTU: the same");
}

void testAReportNamingNoConnectionOfOursDoesNothing() {
    Sender sender;
    auto   quote = quotedDatagram(sender.outstandingSeq());
    // Rewrite the quoted destination to a host we have no connection to.
    Ipv4Address const stranger{"192.0.2.99"};
    std::ranges::copy(stranger.octets, quote.begin() + 16);
    sender.report(IcmpOptions{.nextHopMtu = 576}, quote);
    check(sender.mss() == 1460, "a report quoting a datagram to another host is ignored");
    check(sender.connection() != nullptr && sender.connection()->state == TcpState::established,
          "and the connection is unharmed");
}

void testALargerReportDoesNotRaiseALiveEstimate() {
    // RFC 1191 section 3 / RFC 8201 section 4: a report may lower the path
    // MTU estimate, never raise it - an increase only comes from the estimate
    // aging out. The cache used to take the larger value, so one
    // forged (or late) report of 1500 undid a real 600 and the next full-size
    // datagram was black-holed again.
    Sender                       sender;
    auto&                        link = sender.link;
    auto                         port = link.stack.openUdp(9402);
    std::vector<std::byte> const big(1400, std::byte{0x3a});
    UdpEndpoint const            peer{IpAddr{peerIp}, 9402};

    sender.report(IcmpOptions{.nextHopMtu = 600},
                  quotedDatagram(0, std::to_underlying(IpProto::udp)));
    FuzzClock::advance(std::chrono::milliseconds{1'000});   // a fresh reply-budget token
    sender.report(IcmpOptions{.nextHopMtu = 1500},
                  quotedDatagram(0, std::to_underlying(IpProto::udp)));

    link.transmitted  = 0;
    link.largestFrame = 0;
    check(ok(port.sendTo(peer, std::span<std::byte const>{big})), "a 1400-byte datagram is sent");
    check(link.transmitted == 3 && link.largestFrame <= 14 + 600,
          "still fragmented to the 600 learned first (frames " + std::to_string(link.transmitted)
            + ")");
}

// RFC 5927 section 4.1: a report about TCP is acted on when its quote is a segment of a connection still in flight,
// SND.UNA =< SEG.SEQ < SND.NXT. One the connection refuses - a sequence number past what was sent, one acknowledged
// already, or a connection that does not exist - is a forgery or stale, and teaches the IP layer's path cache nothing
// either: it used to be learned all the same, and every datagram to that host left in fragments and every connection
// to it capped its segments for ten minutes (PathMtuCache.hpp) on a report TCP had refused. Linux v6.12 tcp_v4_err
// (net/ipv4/tcp_ipv4.c) does the same: no socket, or `!between(seq, snd_una, snd_nxt)`, and it returns before
// tcp_v4_mtu_reduced updates the route.
void testATcpQuoteTheConnectionRefusesTeachesTheIpLayerNothing() {
    Sender      sender;
    auto* const c = sender.connection();
    check(c != nullptr && c->sndNxt != c->sndUna, "precondition: a connection with data in flight");
    if(c == nullptr) { return; }
    auto&                        link = sender.link;
    auto                         port = link.stack.openUdp(9403);
    std::vector<std::byte> const big(1400, std::byte{0x2e});
    UdpEndpoint const            peer{IpAddr{peerIp}, 9403};
    auto const                   bigLeavesIn = [&] {
        link.transmitted = 0;
        (void)port.sendTo(peer, std::span<std::byte const>{big});
        return link.transmitted;
    };
    auto const ignored = link.stack.host.stats.tcpPathMtuIgnored;

    sender.report(IcmpOptions{.nextHopMtu = 600}, quotedDatagram((c->sndNxt + 5000U).value()));
    FuzzClock::advance(std::chrono::seconds{1});   // a fresh reply-budget token for each report
    sender.report(IcmpOptions{.nextHopMtu = 600}, quotedDatagram((c->sndUna - 100U).value()));
    FuzzClock::advance(std::chrono::seconds{1});
    auto noConnection = quotedDatagram(sender.outstandingSeq());
    storeBigEndian<std::uint16_t>(noConnection, 20 + 2, static_cast<std::uint16_t>(peerPort + 1));
    sender.report(IcmpOptions{.nextHopMtu = 600}, noConnection);
    check(sender.mss() == 1460,
          "TCP refuses a quote past SND.NXT, one behind SND.UNA and one of no connection");
    check(link.stack.host.stats.tcpPathMtuIgnored == ignored + 3, "and counts the three");
    check(bigLeavesIn() == 1,
          "the IP layer learned nothing from them: a 1400-byte datagram leaves in one frame");

    FuzzClock::advance(std::chrono::seconds{1});
    sender.report(IcmpOptions{.nextHopMtu = 600}, quotedDatagram(sender.outstandingSeq()));
    check(sender.mss() == 600 - 40, "a quote of the segment in flight is taken");
    check(bigLeavesIn() == 3,
          "and teaches the IP layer: the same datagram leaves in three fragments");

    // Taken but asking no smaller segment of this connection (Linux tcp_v4_mtu_reduced updates the route all the
    // same): the path belongs to the host, and the IP layer learns it.
    Sender other;
    auto*  d = other.connection();
    check(d != nullptr, "precondition: a second connection");
    if(d == nullptr) { return; }
    d->mss         = 500;
    auto otherPort = other.link.stack.openUdp(9404);
    other.report(IcmpOptions{.nextHopMtu = 1000}, quotedDatagram(other.outstandingSeq()));
    check(d->mss == 500, "a quote in flight saying 1000 leaves a segment size of 500 alone");
    other.link.transmitted = 0;
    (void)otherPort.sendTo(UdpEndpoint{IpAddr{peerIp}, 9404}, std::span<std::byte const>{big});
    check(other.link.transmitted == 2,
          "but the IP layer learns it: a 1400-byte datagram leaves in two fragments");

    // Taken, but the segment size already sits at the floor a report may push it to: nothing changes for this
    // connection, and the IP layer learns all the same - at its own floor, 576 (RFC 1122 section 3.3.3).
    Sender floored;
    auto*  e = floored.connection();
    check(e != nullptr, "precondition: a third connection");
    if(e == nullptr) { return; }
    auto const floor = decltype(floored.link.stack.tcp)::minProbeMss;
    e->mss           = floor;
    auto flooredAt   = floored.link.stack.openUdp(9405);
    floored.report(IcmpOptions{.nextHopMtu = 100}, quotedDatagram(floored.outstandingSeq()));
    check(e->mss == floor,
          "a quote in flight below the floor leaves the floored segment size alone");
    floored.link.transmitted = 0;
    (void)flooredAt.sendTo(UdpEndpoint{IpAddr{peerIp}, 9405}, std::span<std::byte const>{big});
    check(floored.link.transmitted == 3,
          "but the IP layer learns its floor: a 1400-byte datagram leaves in three fragments");

    // Taken with no MTU in it (RFC 792 predates the field): TCP falls to 576, the IP layer learns no number.
    Sender silent;
    auto*  s = silent.connection();
    check(s != nullptr, "precondition: a fourth connection");
    if(s == nullptr) { return; }
    auto silentAt = silent.link.stack.openUdp(9406);
    silent.report(IcmpOptions{.nextHopMtu = 0}, quotedDatagram(silent.outstandingSeq()));
    check(s->mss == 576 - 40, "a quote in flight with no MTU is read as 576");
    silent.link.transmitted = 0;
    (void)silentAt.sendTo(UdpEndpoint{IpAddr{peerIp}, 9406}, std::span<std::byte const>{big});
    check(silent.link.transmitted == 1,
          "and the IP layer learns nothing from it: a 1400-byte datagram leaves in one frame");
}

void testAnAckForDataSentBeforeTheRewindIsAccepted() {
    // The report rewinds snd_nxt to snd_una to resend at the new size - but what
    // was already sent at the old size usually arrived (this report was forged,
    // or the path grew back), so the peer's next ACK covers bytes ABOVE the
    // rewound snd_nxt. That is data we sent, not "an ACK for something not yet
    // sent" (RFC 9293 3.10.7.4); judged against the rewound snd_nxt it was
    // dropped with a challenge ACK, data and all, and the connection could not
    // advance - a path-MTU test over the radio then ended in resets.
    Sender      sender;
    auto* const c = sender.connection();
    check(c != nullptr, "the connection is established, data in flight");
    if(c == nullptr) { return; }
    auto const sentBefore = c->sndNxt;
    check(sentBefore.value() != c->sndUna.value(), "something is outstanding");
    sender.report(IcmpOptions{.nextHopMtu = 576}, quotedDatagram(sender.outstandingSeq()));
    check(sender.mss() == 536, "the report took effect");

    auto const                   challengesBefore = sender.link.stack.host.stats.tcpChallengeAcks;
    std::vector<std::byte> const words{std::byte{'h'}, std::byte{'i'}};
    auto                         ack = segment(peerPort,
                                               serverPort,
                                               1001,
                                               sentBefore.value(),
                                               tcp_flag::ack | tcp_flag::psh,
                                               65535,
                                               std::span<std::byte const>{words});
    sender.deliver(ack);
    check(c->sndUna.value() == sentBefore.value(),
          "the ACK for everything sent before the rewind is taken");
    check(sender.link.stack.host.stats.tcpChallengeAcks == challengesBefore,
          "without a challenge ACK");
    check(c->rx.size() == words.size(), "and the data that came with it is delivered");
}

// The retransmission timer after a rewind goes by what is out, not by SND.NXT: "When all outstanding data has been
// acknowledged, turn off the retransmission timer" (RFC 6298 section 5.2), and octets past the rewound SND.NXT are
// outstanding. Looked at before the next pass, which sends from SND.NXT and would start the timer again.
void testAnAckInsideWhatARewindTookBackLeavesTheTimerOn() {
    Sender      sender;
    auto* const c = sender.connection();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    Seq const top = c->sndNxt;
    sender.report(IcmpOptions{.nextHopMtu = 576}, quotedDatagram(c->sndUna.value()));
    auto part
      = segment(peerPort, serverPort, 1001, c->sndUna.value() + 1000U, tcp_flag::ack, 65535);
    sender.deliver(part);
    check(c->sndUna == c->sndNxt && seqLt(c->sndUna, top),
          "precondition: SND.UNA at SND.NXT, octets past it out");
    check(c->rtoRunning, "the retransmission timer stays on for them");
    auto all = segment(peerPort, serverPort, 1001, top.value(), tcp_flag::ack, 65535);
    sender.deliver(all);
    check(c->sndUna == top && !c->rtoRunning, "all of it acknowledged: off");
}

// The user timeout (RFC 9293 section 3.8.3) goes by what is out as well. A report takes SND.NXT back to SND.UNA, and
// the retransmission timer runs out before the next pass has sent anything from there: that sends the oldest segment,
// which moves SND.MAX alone, and the window of one segment holds the rest until the peer acknowledges it. SND.NXT
// stays at SND.UNA with octets out - read as "nothing in flight", every pass started the timeout's clock afresh, and
// at a retransmission timeout of a minute a peer that had gone held the connection for the nine of the
// retransmission limit; established, the keepalive took it for idle and gave it up after 50 s (fuzz_tcp's way out,
// regression user_timeout_after_a_path_mtu_rewind).
void testTheUserTimeoutCountsOverARewind(bool closing) {
    Sender      sender;
    auto* const c = sender.connection();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    auto& stack = sender.link.stack;
    // Only TCP's pass: the link's own watchdog would restart a link this quiet (LinkSilence.hpp). The next hop is known
    // all along.
    auto const pass = [&](std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        stack.tcp.service(FuzzClock::now());
    };
    // Everything of the constructor's data acknowledged, then 900 octets more - and our FIN.
    for(int round = 0; round < 64 && !c->tx.empty(); ++round) {
        auto ack = segment(peerPort, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535);
        sender.deliver(ack);
        stack.tcp.service(FuzzClock::now());
    }
    std::vector<std::byte> const more(900, std::byte{0x67});
    (void)c->send(std::span<std::byte const>{more});
    if(closing) { c->close(); }
    stack.tcp.service(FuzzClock::now());

    auto const          start  = FuzzClock::now();   // owed from here on
    Seq const           top    = c->sndNxt;
    TcpState const      state  = closing ? TcpState::finWait1 : TcpState::established;
    std::string const   where  = closing ? "FIN-WAIT-1: " : "ESTABLISHED: ";
    std::uint32_t const before = stack.host.stats.tcpUserTimeouts;
    c->rto                     = FuzzTraits::tcpRtoMax;
    sender.report(IcmpOptions{.nextHopMtu = 576}, quotedDatagram(c->sndUna.value()));
    pass(std::chrono::seconds{2});
    check(c->state == state && c->retries == 1 && c->sndNxt == c->sndUna && seqLt(c->sndUna, top),
          where + "precondition: a timeout after the rewind, SND.NXT at SND.UNA");
    while(FuzzClock::now() - start < FuzzTraits::tcpUserTimeout - std::chrono::seconds{1}) {
        pass(std::chrono::seconds{1});
    }
    check(c->state == state, where + "still open a second before the user timeout");
    pass(std::chrono::seconds{1});
    check(c->state == TcpState::closed && c->reason() == TcpCloseReason::userTimeout
            && stack.host.stats.tcpUserTimeouts == before + 1U,
          where + "closed by the user timeout as it is over");
}

// The segments of ours among a link's frames (IPv4, no IP options): sequence number, flags, payload length.
struct Sent {
    std::uint32_t seq;
    std::uint8_t  flags;
    std::size_t   length;
};

[[nodiscard]] std::vector<Sent> sentSegments(NetFuzz::NullLink const& link) {
    std::vector<Sent> out;
    for(auto const& frame : link.frames) {
        auto const f = std::span<std::byte const>{frame};
        if(f.size() < 14 + 20 + 20 || f[14 + 9] != std::byte{6}) { continue; }
        auto const total  = loadBigEndian<std::uint16_t>(f, 14 + 2);
        auto const header = std::to_integer<std::size_t>(f[14 + 20 + 12] >> 4) * 4;
        out.push_back({loadBigEndian<std::uint32_t>(f, 14 + 20 + 4),
                       std::to_integer<std::uint8_t>(f[14 + 20 + 13]),
                       static_cast<std::size_t>(total) - 20 - header});
    }
    return out;
}

// CLOSING (both FINs crossed, ours unacknowledged) and a report: what it took back goes again at once - the data at
// the new size and our FIN behind it - as in FIN-WAIT-1 and LAST-ACK. It used to wait for the timer, and once an
// acknowledgement up to the rewound SND.NXT had stopped that, for ever: the connection never ended (fuzz_tcp's way
// out, regression closing_after_a_path_mtu_rewind).
void testClosingSendsWhatARewindTookBack() {
    Sender      sender;
    auto* const c = sender.connection();
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    // Everything of the constructor's data acknowledged, then 400 octets more and our FIN.
    for(int round = 0; round < 64 && !c->tx.empty(); ++round) {
        auto ack = segment(peerPort, serverPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535);
        sender.deliver(ack);
        sender.link.stack.tcp.service(FuzzClock::now());
    }
    std::vector<std::byte> const more(400, std::byte{0x66});
    (void)c->send(std::span<std::byte const>{more});
    c->close();
    sender.link.stack.tcp.service(FuzzClock::now());
    auto fin = segment(peerPort,
                       serverPort,
                       1001,
                       c->sndUna.value(),
                       tcp_flag::ack | tcp_flag::fin,
                       65535);
    sender.deliver(fin);
    if(c->state != TcpState::closing || c->tx.size() != more.size() || !c->finSent) {
        check(false, "precondition: CLOSING, 400 octets and our FIN unacknowledged");
        return;
    }
    Seq const una = c->sndUna;
    Seq const end = c->finSeq;
    sender.report(IcmpOptions{.nextHopMtu = 576}, quotedDatagram(una.value()));
    check(sender.mss() == 536 && c->sndNxt == una, "precondition: the report rewound SND.NXT");
    sender.link.keepFrames = true;
    sender.link.frames.clear();
    sender.link.stack.tcp.service(FuzzClock::now());
    auto const sent     = sentSegments(sender.link);
    bool const data     = std::ranges::any_of(sent, [&](Sent const& one) {
        return one.seq == una.value() && one.length == more.size();
    });
    bool const finAgain = std::ranges::any_of(sent, [&](Sent const& one) {
        return one.seq == end.value() && (one.flags & tcp_flag::fin) != 0;
    });
    check(data, "the next pass sends the 400 octets again, at the new size");
    check(finAgain && c->sndNxt == end + 1U, "and our FIN behind them");
}

// SYN-SENT, or SYN-RECEIVED after a simultaneous open, and a report: only our SYN is in flight, without data - the
// size goes down, nothing is taken back. The rewind put SND.NXT back on the SYN's own number, and the first data went
// out there: one octet early, every octet of the stream off by one (fuzz_tcp_board, regression
// syn_rewound_by_a_path_mtu_report).
void testAReportInTheHandshakeTakesNothingBack(bool simultaneous) {
    FuzzClock::reset();
    NetFuzz::NullLink link;
    link.stack.host.secret = NetFuzz::testKey(29 + KvasirTcpTest::keySalt);
    link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    auto* const c = link.stack.tcp.connect(IpAddr{peerIp}, peerPort, FuzzClock::now());
    if(c == nullptr || c->state != TcpState::synSent) {
        check(false, "precondition: SYN-SENT");
        return;
    }
    Seq const    iss = c->sndUna;
    IpAddr const src{peerIp};
    IpAddr const dst{ourIp};
    // A segment of the peer's, its checksum filled in.
    auto const fromPeer = [&](std::uint8_t flags, std::uint32_t ack) {
        std::uint32_t const seq = (flags & tcp_flag::syn) != 0 ? 5000U : 5001U;
        auto                seg = segment(peerPort, c->localPort, seq, ack, flags, 65535);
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
    };
    if(simultaneous) {
        // The peer's SYN crosses ours: SYN-RECEIVED, our SYN again as a SYN-ACK.
        fromPeer(tcp_flag::syn, 0);
        if(c->state != TcpState::synReceived) {
            check(false, "precondition: SYN-RECEIVED");
            return;
        }
    }
    c->mss     = 1460;
    auto quote = quotedDatagram(iss.value());
    storeBigEndian<std::uint16_t>(quote, 20, c->localPort);   // our port: the one connect chose
    auto tooBig = icmpFrame(IcmpOptions{.nextHopMtu = 576}, quote);
    link.receive(tooBig);
    check(c->mss == 536, "the report took effect");
    check(c->sndNxt == iss + 1U, "SND.NXT stays behind our SYN");
    // The SYN is in flight (SND.UNA =< ISS < SND.NXT): the IP layer learns from it, as Linux's tcp_v4_err lets a
    // SYN-SENT socket's report through to tcp_v4_mtu_reduced.
    check(link.stack.ipv4.payloadLimit(peerIp, FuzzClock::now()) == 576 - 20,
          "and the IP layer learned the path MTU from it");

    // The peer's SYN-ACK (or, after the crossing, its ACK), then our first data: it starts at ISS + 1.
    if(simultaneous) {
        fromPeer(tcp_flag::ack, iss.value() + 1U);
    } else {
        fromPeer(tcp_flag::syn | tcp_flag::ack, iss.value() + 1U);
    }
    if(c->state != TcpState::established) {
        check(false, "precondition: ESTABLISHED");
        return;
    }
    link.keepFrames = true;
    link.frames.clear();
    std::vector<std::byte> const payload(100, std::byte{0x77});
    (void)c->send(std::span<std::byte const>{payload});
    link.stack.tcp.service(FuzzClock::now());
    auto const sent  = sentSegments(link);
    bool const first = std::ranges::any_of(sent, [&](Sent const& one) {
        return one.length == payload.size() && one.seq == iss.value() + 1U;
    });
    check(first, "the first data goes out at ISS + 1");
}

void testReportsAreRateLimited() {
    // Icmp.hpp spends a reply-budget token before acting. The budget is
    // Traits::icmpReplyRate (50 a second), so a flood inside one instant runs
    // out - which is what stops a forged-ICMP stream from driving this path at
    // line rate.
    //
    // Note what this pins down: a frag-needed report consumes a token from the
    // same bucket that ECHO replies draw on, even though it emits nothing. That
    // is the current design, and the test says so rather than assuming it.
    Sender     sender;
    auto const quote = quotedDatagram(sender.outstandingSeq());

    // Drain the bucket with reports that cannot change anything (the MTU is
    // larger than the current path, so on_path_mtu returns without acting).
    for(int i = 0; i < 80; ++i) { sender.report(IcmpOptions{.nextHopMtu = 9000}, quote); }
    check(sender.mss() == 1460, "harmless reports leave the segment size alone");

    // Now a genuine reduction arrives while the budget is spent.
    auto const ignored = sender.link.stack.host.stats.icmpPathMtuIgnored;
    sender.report(IcmpOptions{.nextHopMtu = 576}, quote);
    check(sender.mss() == 1460, "a report arriving with the reply budget spent is dropped");
    check(sender.link.stack.host.stats.icmpPathMtuIgnored == ignored + 1, "and counted");

    // A second later there are tokens again.
    FuzzClock::advance(std::chrono::milliseconds{1'000});
    sender.report(IcmpOptions{.nextHopMtu = 576}, quote);
    check(sender.mss() == 536, "and the same report is acted on once the budget refills");
}

void testAnEchoRequestIsStillAnswered() {
    // The frag-needed branch returns early, before the echo path. A guard
    // written slightly wrong there would swallow ping for every host on the
    // link, and nothing else in this file would notice.
    Sender                       sender;
    std::vector<std::byte> const empty{};
    sender.link.lastFrame.clear();
    auto const before = sender.link.transmitted;
    sender.report(IcmpOptions{.type = 8, .code = 0, .nextHopMtu = 0}, empty);
    check(sender.link.transmitted > before, "an echo request still produces a reply");
    check(sender.link.lastFrame.size() >= 14 + 20 + 8
            && sender.link.lastFrame[14 + 20] == std::byte{0},
          "and the reply is an echo reply");
}

}   // namespace

int main() {
    std::printf("ICMP path-MTU parser\n");
    // The whole suite, once for each place in the sequence space the peer may be (TcpPeerShift.hpp).
    KvasirTcpTest::forEachPeerShift([] {
        testAWellFormedReportReducesTheSegmentSize();
        testTheMtuIsReadFromBytesSixAndSeven();
        testAnIcmpErrorThatIsNoPathMtuReportLeavesTheConnectionAlone();
        testABadIcmpChecksumIsDiscarded();
        testTheQuotedHeaderLengthIsHonoured();
        testANonsenseHeaderLengthIsRefused();
        testAQuoteOfAnotherProtocolIsIgnored();
        testAUdpReportTeachesTheIpLayerThePathMtu();
        testATruncatedQuoteIsRefused();
        testAReportQuotingAnotherHostsDatagramIsCounted();
        testAReportNamingNoConnectionOfOursDoesNothing();
        testALargerReportDoesNotRaiseALiveEstimate();
        testATcpQuoteTheConnectionRefusesTeachesTheIpLayerNothing();
        testAnAckForDataSentBeforeTheRewindIsAccepted();
        testAnAckInsideWhatARewindTookBackLeavesTheTimerOn();
        testTheUserTimeoutCountsOverARewind(false);
        testTheUserTimeoutCountsOverARewind(true);
        testClosingSendsWhatARewindTookBack();
        testAReportInTheHandshakeTakesNothingBack(false);
        testAReportInTheHandshakeTakesNothingBack(true);
        testReportsAreRateLimited();
        testAnEchoRequestIsStillAnswered();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

// The stub resolver's reply path — what it concludes, not whether it survives.
//
// `test_dns_sntp.cpp` covers the name codec and `fuzz_dns` now drives this
// component hard, but a fuzzer proves the resolver does not crash; it says
// nothing about whether the address it hands back is the right one. That is the
// whole question here, because a DNS response is an unauthenticated UDP
// datagram and the answer becomes the address the device connects to.
//
// The header states the threat model plainly: a stub resolver's security is
// almost entirely about how hard the identifying fields are to guess, and about
// refusing anything whose source, port, ID or QUESTION does not match. Most of
// what follows is therefore about refusal — and each refusal is checked by
// asserting the resolver stayed `pending` or went to a specific status, never
// by asserting it merely did not crash.
//
// Replies are built byte by byte and delivered through the real receive path,
// with the question read off the wire the way a server has to read it.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Dns.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace std::chrono_literals;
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

using Stack = NetFuzz::NullLink::Stack;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const serverIp{"192.0.2.1"};
Ipv4Address const strangerIp{"192.0.2.9"};
MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  serverMac{"02:00:00:00:00:aa"};

constexpr char const* askedName = "host.example";
constexpr char const* otherName = "evil.example";

// ---------------------------------------------------------------------------
// Building a reply
// ---------------------------------------------------------------------------

// Width in the type, order in the name, as in Endian.hpp:
// `append_big_endian<std::uint16_t>(out, value)`.
template<NetworkInteger Value>
void appendBigEndian(std::vector<std::byte>& out,
                     Value                   value) {
    std::array<std::byte, sizeof(Value)> bytes{};
    storeBigEndian<Value>(bytes, 0, value);
    out.insert(out.end(), bytes.begin(), bytes.end());
}

// A name in wire form: length-prefixed labels, terminated by a zero length.
void putName(std::vector<std::byte>& out,
             std::string_view        text) {
    std::vector<std::byte> wire;
    std::size_t            start = 0;
    while(start < text.size()) {
        std::size_t const dot = std::min(text.find('.', start), text.size());
        wire.push_back(static_cast<std::byte>(dot - start));
        for(std::size_t i = start; i < dot; ++i) {
            wire.push_back(static_cast<std::byte>(text[i]));
        }
        start = dot + 1;
    }
    wire.push_back(std::byte{0});
    out.insert(out.end(), wire.begin(), wire.end());
}

struct Answer {
    std::string_view owner{askedName};
    std::uint16_t    type{1};    // A
    std::uint16_t    klass{1};   // IN
    std::uint32_t    ttl{300};
    // For A/AAAA the address; for CNAME the target name.
    Ipv4Address      address{"93.184.216.34"};
    Ipv6Address      address6{"2001:db8::1"};
    std::string_view cnameTarget{};
    // An SOA's MINIMUM field (RFC 1035 section 3.3.13), the other half of a negative answer's lifetime.
    std::uint32_t minimum{60};
    // Override the record's rdlength without changing the data, to test the
    // bounds the reader puts on it.
    int rdlenOverride{-1};
};

// The SOA of the zone a negative answer comes from, as RFC 2308 section 3 has an authoritative server send it: TTL
// and MINIMUM are what the cache lifetime is made of.
[[nodiscard]] Answer soa(std::uint32_t ttl,
                         std::uint32_t minimum) {
    return Answer{.owner = "example", .type = 6, .ttl = ttl, .minimum = minimum};
}

struct ReplyOptions {
    bool                responseFlag = true;
    bool                truncated    = false;
    std::uint16_t       rcode        = 0;
    std::uint16_t       qdcount      = 1;
    std::string_view    question     = askedName;
    std::uint16_t       qtype        = 1;   // A
    std::uint16_t       qclass       = 1;   // IN
    bool                correctId    = true;
    std::vector<Answer> answers{};
    std::vector<Answer> authority{};
    Ipv4Address         source     = serverIp;
    std::uint16_t       sourcePort = 53;
};

struct Question {
    bool          present{false};
    std::uint16_t clientPort{};
    std::uint16_t id{};
    // The message as it went out, from its header on.
    std::vector<std::byte> message{};
};

struct Board {
    NetFuzz::NullLink                       link;
    DnsClient<Stack, FuzzClock, FuzzTraits> dns{link.stack};
    Question                                pending{};

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    Board() {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(0xd5a1);
        link.stack.arp.insert(serverIp, serverMac, FuzzClock::now());
        link.stack.arp.insert(strangerIp, serverMac, FuzzClock::now());
        // The server answers the stack's ARP requests for its address (tick, ask): a test of minutes outlasts
        // the entry.
        link.neighbors.answerFor(IpAddr{serverIp}, serverMac);
        dns.setServer(IpAddr{serverIp});
        dns.start();
    }

    // What the server answers to the stack's questions arrives first, before the clock moves.
    void tick(std::chrono::milliseconds by) {
        link.neighbors.answer(link.stack);
        FuzzClock::advance(by);
        link.stack.serviceFast(FuzzClock::now());
        link.stack.serviceSlow(FuzzClock::now());
    }

    // The question as it went out. Captured immediately, because the stack
    // emits IPv6 DAD and MLD traffic that would overwrite `last_frame`.
    [[nodiscard]] Question questionOnWire() const {
        Question    q{};
        auto const& f = link.lastFrame;
        if(f.size() < 14 + 20 + 8 + 12) { return q; }
        if(f[14 + 9] != static_cast<std::byte>(std::to_underlying(IpProto::udp))) { return q; }
        auto const view = std::span<std::byte const>{f};
        if(loadBigEndian<std::uint16_t>(view, 14 + 20 + 2) != 53) { return q; }
        q.present    = true;
        q.clientPort = loadBigEndian<std::uint16_t>(view, 14 + 20 + 0);
        q.id         = loadBigEndian<std::uint16_t>(view, 14 + 20 + 8);
        q.message.assign(view.begin() + 14 + 20 + 8, view.end());
        return q;
    }

    [[nodiscard]] DnsHandle ask(char const* name   = askedName,
                                bool        wantV6 = false) {
        link.lastFrame.clear();
        auto const handle = dns.resolve(name, wantV6);
        // A question that waits for the server's hardware address (an entry aged out over a long tick) leaves
        // with the server's answer to the stack's ARP request.
        link.neighbors.answer(link.stack);
        pending = questionOnWire();
        return handle;
    }

    void answer(ReplyOptions const& options) {
        if(!pending.present) {
            check(false, "the harness saw a question to answer");
            return;
        }
        deliver(reply(options, pending.id), options.source, options.sourcePort);
    }

    // The reply's message, to the question with `id`.
    [[nodiscard]] static std::vector<std::byte> reply(ReplyOptions const& options,
                                                      std::uint16_t       id) {
        std::vector<std::byte> msg;
        appendBigEndian<std::uint16_t>(msg,
                                       options.correctId ? id
                                                         : static_cast<std::uint16_t>(id ^ 0xffff));
        appendBigEndian<std::uint16_t>(
          msg,
          static_cast<std::uint16_t>((options.responseFlag ? 0x8000U : 0U)
                                     | (options.truncated ? 0x0200U : 0U) | options.rcode));
        appendBigEndian<std::uint16_t>(msg, options.qdcount);
        appendBigEndian<std::uint16_t>(msg, static_cast<std::uint16_t>(options.answers.size()));
        appendBigEndian<std::uint16_t>(msg, static_cast<std::uint16_t>(options.authority.size()));
        appendBigEndian<std::uint16_t>(msg, 0);   // arcount

        if(options.qdcount > 0) {
            putName(msg, options.question);
            appendBigEndian<std::uint16_t>(msg, options.qtype);
            appendBigEndian<std::uint16_t>(msg, options.qclass);
        }

        std::vector<Answer> records = options.answers;
        records.insert(records.end(), options.authority.begin(), options.authority.end());
        for(auto const& a : records) {
            putName(msg, a.owner);
            appendBigEndian<std::uint16_t>(msg, a.type);
            appendBigEndian<std::uint16_t>(msg, a.klass);
            appendBigEndian<std::uint32_t>(msg, a.ttl);
            std::vector<std::byte> rdata;
            if(a.type == 5) {
                putName(rdata, a.cnameTarget);
            } else if(a.type == 2) {   // NS: the server's name
                putName(rdata, "ns1.example");
            } else if(a.type == 6) {
                // SOA, RFC 1035 section 3.3.13: MNAME, RNAME, SERIAL, REFRESH, RETRY, EXPIRE, MINIMUM.
                putName(rdata, "ns1.example");
                putName(rdata, "hostmaster.example");
                for(std::uint32_t const field : {1U, 7200U, 3600U, 1209600U, a.minimum}) {
                    appendBigEndian<std::uint32_t>(rdata, field);
                }
            } else if(a.type == 28) {
                rdata.assign(a.address6.bytes.begin(), a.address6.bytes.end());
            } else {
                rdata.assign(a.address.octets.begin(), a.address.octets.end());
            }
            appendBigEndian<std::uint16_t>(msg,
                                           a.rdlenOverride >= 0
                                             ? static_cast<std::uint16_t>(a.rdlenOverride)
                                             : static_cast<std::uint16_t>(rdata.size()));
            msg.insert(msg.end(), rdata.begin(), rdata.end());
        }
        return msg;
    }

    void deliver(std::vector<std::byte> const& payload,
                 Ipv4Address                   from,
                 std::uint16_t                 fromPort) {
        std::vector<std::byte> udp(8 + payload.size(), std::byte{0});
        storeBigEndian<std::uint16_t>(udp, 0, fromPort);
        storeBigEndian<std::uint16_t>(udp, 2, pending.clientPort);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
        std::ranges::copy(payload, udp.begin() + 8);
        storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(from, ourIp, 17, udp));
        deliverIp(IpProto::udp, udp, from);
        dns.service(NetFuzz::tick());
    }

    // An IPv4 packet from `from` to us, in a frame from the server's hardware address.
    void deliverIp(IpProto                       protocol,
                   std::vector<std::byte> const& udp,
                   Ipv4Address                   from) {
        std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
        std::ranges::copy(ourMac.octets, frame.begin());
        std::ranges::copy(serverMac.octets, frame.begin() + 6);
        storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
        frame[14] = std::byte{0x45};
        storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
        frame[14 + 8] = std::byte{64};
        frame[14 + 9] = static_cast<std::byte>(std::to_underlying(protocol));
        std::ranges::copy(from.octets, frame.begin() + 14 + 12);
        std::ranges::copy(ourIp.octets, frame.begin() + 14 + 16);
        storeBigEndian<std::uint16_t>(
          frame,
          14 + 10,
          ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
        std::ranges::copy(udp, frame.begin() + 14 + 20);

        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    }

    // ---- the server's end of a TCP connection, by hand -------------------------------------------------------

    static constexpr std::uint8_t fin = 0x01;
    static constexpr std::uint8_t syn = 0x02;
    static constexpr std::uint8_t rst = 0x04;
    static constexpr std::uint8_t ack = 0x10;

    struct Segment {
        std::uint16_t          sourcePort{};
        std::uint32_t          sequence{};
        std::uint32_t          acknowledged{};
        std::uint8_t           flags{};
        std::vector<std::byte> payload{};
    };

    // Ten milliseconds of the stack and the resolver.
    void step(int times = 1) {
        for(int i = 0; i < times; ++i) {
            tick(std::chrono::milliseconds{10});
            dns.service(NetFuzz::tick());
            link.stack.serviceFast(FuzzClock::now());
        }
    }

    // The TCP segments the stack sent to port 53 of the server, from frame `from` of the link on. RFC 791: the
    // header's length is the low four bits of its first octet, in words; RFC 9293 section 3.1: ports, sequence
    // number, acknowledgement number, the data offset in the high four bits of octet 12, the flags in octet 13.
    [[nodiscard]] std::vector<Segment> sentToServer(std::size_t from = 0,
                                                    Ipv4Address to   = serverIp) const {
        std::vector<Segment> segments;
        for(std::size_t i = from; i < link.frames.size(); ++i) {
            auto const frame = std::span<std::byte const>{link.frames[i]};
            if(frame.size() < 14 + 20 + 20 || loadBigEndian<std::uint16_t>(frame, 12) != 0x0800) {
                continue;
            }
            auto const ip     = frame.subspan(14);
            auto const header = (std::to_integer<std::size_t>(ip[0]) & 0x0fU) * 4U;
            if(ip[9] != std::byte{6} || !std::ranges::equal(ip.subspan(16, 4), to.octets)) {
                continue;
            }
            auto const total = loadBigEndian<std::uint16_t>(ip, 2);
            if(total > ip.size() || header + 20 > total) { continue; }
            auto const tcp = ip.subspan(header, total - header);
            if(loadBigEndian<std::uint16_t>(tcp, 2) != 53) { continue; }
            auto const offset = (std::to_integer<std::size_t>(tcp[12]) >> 4U) * 4U;
            if(offset > tcp.size()) { continue; }
            segments.push_back(Segment{
              .sourcePort   = loadBigEndian<std::uint16_t>(tcp, 0),
              .sequence     = loadBigEndian<std::uint32_t>(tcp, 4),
              .acknowledged = loadBigEndian<std::uint32_t>(tcp, 8),
              .flags        = std::to_integer<std::uint8_t>(tcp[13]),
              .payload      = {tcp.begin() + static_cast<long>(offset), tcp.end()}
            });
        }
        return segments;
    }

    // A segment from the server's port 53: twenty octets of header, no options, a window of 65535.
    void sendTcp(std::uint16_t              toPort,
                 std::uint32_t              sequence,
                 std::uint32_t              acknowledged,
                 std::uint8_t               flags,
                 std::span<std::byte const> payload = {}) {
        std::vector<std::byte> tcp(20 + payload.size(), std::byte{0});
        storeBigEndian<std::uint16_t>(tcp, 0, 53);
        storeBigEndian<std::uint16_t>(tcp, 2, toPort);
        storeBigEndian<std::uint32_t>(tcp, 4, sequence);
        storeBigEndian<std::uint32_t>(tcp, 8, acknowledged);
        tcp[12] = std::byte{0x50};
        tcp[13] = static_cast<std::byte>(flags);
        storeBigEndian<std::uint16_t>(tcp, 14, 65535);
        std::ranges::copy(payload, tcp.begin() + 20);
        storeBigEndian<std::uint16_t>(tcp, 16, l4Checksum(serverIp, ourIp, 6, tcp));
        deliverIp(IpProto::tcp, tcp, serverIp);
    }

    // The server's first sequence number, wherever a test has it answer.
    static constexpr std::uint32_t serverStart = 7000;

    // A lookup up to the question on the connection: the reply over UDP says "truncated", the stack connects,
    // the server takes the connection, and the question arrives. What arrived, as one segment's payload - empty
    // when a step of that did not happen.
    struct OverTcp {
        std::uint16_t port{};   // the stack's end of the connection
        std::uint32_t next{};   // what the server acknowledges: the octet after the question
        std::vector<std::byte> question{};   // the two octets of length and the message
        std::size_t            segmentsWithData{0};
    };

    [[nodiscard]] OverTcp truncatedThenAsked(bool takeTheConnection = true) {
        OverTcp over{};
        link.keepFrames = true;
        link.frames.clear();
        answer(ReplyOptions{.truncated = true,
                            .answers   = {Answer{.address = Ipv4Address{"203.0.113.3"}}}});
        step(3);
        std::uint32_t first = 0;
        for(auto const& segment : sentToServer()) {
            if((segment.flags & syn) != 0) {
                over.port = segment.sourcePort;
                first     = segment.sequence;
            }
        }
        if(over.port == 0 || !takeTheConnection) { return over; }
        sendTcp(over.port, serverStart, first + 1, syn | ack);
        step(4);
        for(auto const& segment : sentToServer()) {
            if(segment.payload.empty()) { continue; }
            ++over.segmentsWithData;
            over.question = segment.payload;
        }
        over.next = first + 1 + static_cast<std::uint32_t>(over.question.size());
        return over;
    }

    // The id of the question that arrived on the connection: behind the two octets of length.
    [[nodiscard]] static std::uint16_t idOf(OverTcp const& over) {
        return over.question.size() >= 4
               ? loadBigEndian<std::uint16_t>(std::span<std::byte const>{over.question}, 2)
               : std::uint16_t{0};
    }

    // A message as a connection carries it (RFC 1035 section 4.2.2): its length in two octets, then the message.
    [[nodiscard]] static std::vector<std::byte> framed(std::vector<std::byte> const& message) {
        std::vector<std::byte> both;
        appendBigEndian<std::uint16_t>(both, static_cast<std::uint16_t>(message.size()));
        both.insert(both.end(), message.begin(), message.end());
        return both;
    }

    // Datagrams to port 53 among the frames kept (truncatedThenAsked starts keeping them).
    [[nodiscard]] std::size_t udpQuestionsSent() const {
        std::size_t questions = 0;
        for(auto const& kept : link.frames) {
            auto const frame = std::span<std::byte const>{kept};
            if(frame.size() >= 14 + 20 + 8 && loadBigEndian<std::uint16_t>(frame, 12) == 0x0800
               && frame[14 + 9] == std::byte{17}
               && loadBigEndian<std::uint16_t>(frame, 14 + 20 + 2) == 53)
            {
                ++questions;
            }
        }
        return questions;
    }

    [[nodiscard]] bool everyPacketIsBack() {
        return link.stack.pool.available() == PacketPool<FuzzTraits>::totalSlots;
    }
};

// ---------------------------------------------------------------------------

void testAWellFormedAnswerResolves() {
    // Positive control for every refusal below.
    Board      board;
    auto const handle = board.ask();
    check(board.dns.status(handle) == DnsStatus::pending, "the lookup is pending");

    board.answer(ReplyOptions{.answers = {Answer{}}});
    check(board.dns.status(handle) == DnsStatus::resolved, "a well-formed A answer resolves");
    auto const address = board.dns.address(handle);
    check(address.has_value() && address->isV4() && address->v4() == Ipv4Address{"93.184.216.34"},
          "and the address is the one the server gave");
}

void testAnAaaaLookupResolvesToTheV6Address() {
    Board      board;
    auto const handle = board.ask(askedName, true);
    board.answer(ReplyOptions{.qtype = 28, .answers = {Answer{.type = 28}}});
    auto const address = board.dns.address(handle);
    check(board.dns.status(handle) == DnsStatus::resolved, "an AAAA lookup resolves");
    check(address.has_value() && address->isV6() && address->v6() == Ipv6Address{"2001:db8::1"},
          "to the v6 address");
}

// ---- what it refuses. Each of these is an off-path poisoning attempt. -------

void testAReplyFromAnotherAddressIsRefused() {
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{}}, .source = strangerIp});
    check(board.dns.status(handle) == DnsStatus::pending,
          "a reply from an address we did not ask stays pending");
}

void testAReplyFromAnotherPortIsRefused() {
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{}}, .sourcePort = 1234});
    check(board.dns.status(handle) == DnsStatus::pending,
          "a reply from the wrong source port stays pending");
}

void testAReplyWithTheWrongTransactionIdIsRefused() {
    // One of the two 16-bit fields an off-path attacker has to guess.
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.correctId = false, .answers = {Answer{}}});
    check(board.dns.status(handle) == DnsStatus::pending,
          "a reply carrying someone else's transaction id stays pending");
}

void testAQueryReflectedBackIsRefused() {
    // The response flag clear means this is a question, not an answer. A
    // resolver that accepted one would believe its own query's contents.
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.responseFlag = false, .answers = {Answer{}}});
    check(board.dns.status(handle) == DnsStatus::pending,
          "a message with the response flag clear stays pending");
}

void testAReplyThatDoesNotEchoOurQuestionIsRefused() {
    // THE cache-poisoning defence, beyond the id and port: a response that does
    // not contain our question is not an answer to it, whatever its ID says.
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.question = otherName, .answers = {Answer{.owner = otherName}}});
    check(board.dns.status(handle) == DnsStatus::pending,
          "a reply echoing a different question stays pending");
}

void testAReplyWithTheWrongQuestionTypeIsRefused() {
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.qtype = 28, .answers = {Answer{}}});
    check(board.dns.status(handle) == DnsStatus::pending,
          "an A question answered as AAAA stays pending");
}

void testAReplyWithTheWrongQuestionClassIsRefused() {
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.qclass = 3, .answers = {Answer{}}});
    check(board.dns.status(handle) == DnsStatus::pending,
          "a question in a class we did not ask stays pending");
}

void testAReplyWithAWrongQuestionCountIsRefused() {
    // RFC 1035: a response echoes exactly the one question that was asked.
    //
    // Honest note on what this proves. Removing the `qd != 1` guard does not
    // make either case below resolve - the parse simply desynchronises and
    // fails anyway, because the question section and an answer record have
    // different shapes. So this is defence in depth, like the quote-length
    // guard in Icmp.hpp: it stops a malformed reply from being *interpreted*,
    // and no black-box assertion can distinguish "refused" from "misparsed and
    // then refused". The fuzzer is what covers the difference.
    {
        Board      board;
        auto const handle = board.ask();
        board.answer(ReplyOptions{.qdcount = 0, .answers = {Answer{}}});
        check(board.dns.status(handle) != DnsStatus::resolved,
              "a reply with no question section does not resolve");
    }
    {
        Board      board;
        auto const handle = board.ask();
        board.answer(ReplyOptions{.qdcount = 2, .answers = {Answer{}}});
        check(board.dns.status(handle) != DnsStatus::resolved,
              "nor does one claiming two questions");
    }
}

void testAnAnswerForANameWeDidNotAskAboutIsIgnored() {
    // The other half of the poisoning defence: a reply may legitimately carry
    // several records, and an attacker who can get one accepted would otherwise
    // inject an address for any name they liked alongside a valid answer.
    Board      board;
    auto const handle = board.ask();
    board.answer(
      ReplyOptions{.answers = {Answer{.owner = otherName, .address = Ipv4Address{"6.6.6.6"}}}});
    check(board.dns.status(handle) != DnsStatus::resolved,
          "an answer whose owner is another name does not resolve the query");
    auto const address = board.dns.address(handle);
    check(!address.has_value(), "and no address is handed back");
}

// ---- what the server says went wrong ---------------------------------------

void testNxdomainIsReportedAsNotFound() {
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.rcode = 3});
    check(board.dns.status(handle) == DnsStatus::notFound,
          "NXDOMAIN is reported as not_found, not as a failure to retry");
}

void testAnotherRcodeIsReportedAsFailed() {
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.rcode = 2});   // SERVFAIL
    check(board.dns.status(handle) == DnsStatus::failed, "SERVFAIL is reported as failed");
}

void testAReplyWithNoAnswerIsNoData() {
    // RFC 2308 section 2.2: NOERROR and no relevant answer is NODATA - the name exists, with nothing of this type.
    // Without an SOA it says nothing about how long that holds, so it is not cached (section 5).
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{});   // NOERROR, zero answers, zero authority: NODATA type 3
    check(board.dns.status(handle) == DnsStatus::noData,
          "a NOERROR reply carrying no address is NODATA, not resolved and not a failure");
    board.dns.release(handle);
    auto const again = board.ask();
    check(board.dns.status(again) == DnsStatus::pending && board.pending.present,
          "and without an SOA it is not cached: the next lookup asks");
}

void testAReferralIsFailed() {
    // RFC 2308 section 2.2: NS records and no SOA in the authority section is a referral, not NODATA - and a stub
    // that asked a recursive server for recursion has nothing to follow it with.
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.authority = {Answer{.owner = "example", .type = 2}}});
    check(board.dns.status(handle) == DnsStatus::failed, "a referral is failed, not NODATA");
}

// ---- record shapes ---------------------------------------------------------

void testACnameChainIsFollowed() {
    // A server may answer a CNAME and then the address of its target, in one
    // packet. Refusing to follow it means every name behind a CNAME - which is
    // most CDN-hosted names - fails to resolve.
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{
      .answers = {Answer{.owner = askedName, .type = 5, .cnameTarget = "real.example"},
                  Answer{.owner = "real.example", .address = Ipv4Address{"1.2.3.4"}}}
    });
    check(board.dns.status(handle) == DnsStatus::resolved, "a CNAME chain resolves");
    auto const address = board.dns.address(handle);
    check(address.has_value() && address->v4() == Ipv4Address{"1.2.3.4"},
          "to the address of the CNAME's target");
}

void testAnAddressRecordOfTheWrongLengthIsNotUsed() {
    // An A record claiming a length other than four is malformed; using it
    // would read the wrong four bytes, or read past the record.
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.rdlenOverride = 3}}});
    check(board.dns.status(handle) == DnsStatus::failed,
          "an A record with rdlength 3 does not resolve the query: a malformed answer, not NODATA");
}

void testARecordRunningPastTheMessageIsRefused() {
    // rdlength is attacker-controlled and is the classic overread.
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.rdlenOverride = 4000}}});
    check(board.dns.status(handle) == DnsStatus::pending,
          "a record whose rdlength runs past the message is refused");
}

void testAnARecordDoesNotSatisfyAnAaaaLookup() {
    Board      board;
    auto const handle = board.ask(askedName, true);
    board.answer(ReplyOptions{.qtype = 28, .answers = {Answer{.type = 1}}});
    check(board.dns.status(handle) != DnsStatus::resolved,
          "an A record does not resolve an AAAA lookup");
}

// ---- the cache -------------------------------------------------------------

void testASecondLookupIsServedFromTheCache() {
    // The whole point of the TTL is not to ask again.
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.ttl = 300}}});
    check(board.dns.status(first) == DnsStatus::resolved, "the first lookup resolves");
    board.dns.release(first);

    board.link.lastFrame.clear();
    auto const second = board.dns.resolve(askedName);
    check(board.dns.status(second) == DnsStatus::resolved,
          "the second lookup resolves immediately from the cache");
    check(!board.questionOnWire().present, "without a question going out");
    auto const address = board.dns.address(second);
    check(address.has_value() && address->v4() == Ipv4Address{"93.184.216.34"},
          "and gives the cached address");
}

void testTheCacheExpires() {
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.ttl = 2}}});
    check(board.dns.status(first) == DnsStatus::resolved, "the first lookup resolves");
    board.dns.release(first);

    board.tick(std::chrono::milliseconds{5'000});
    board.link.lastFrame.clear();
    auto const second = board.dns.resolve(askedName);
    check(board.dns.status(second) == DnsStatus::pending,
          "once the TTL has passed the name is asked again");
    check(board.questionOnWire().present, "and a question goes out");
}

void testAHugeTtlIsClamped() {
    // A hostile or broken server must not be able to pin an answer for a year.
    // 2^31 - 1 is the largest TTL RFC 2181 section 8 allows; dnsMaxTtl is
    // 3600 s, so an hour and a bit later it must ask again.
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.ttl = 0x7fffffffU}}});
    check(board.dns.status(first) == DnsStatus::resolved, "a reply with an enormous TTL resolves");
    board.dns.release(first);

    board.tick(std::chrono::milliseconds{3'500'000});
    auto const cached = board.dns.resolve(askedName);
    check(board.dns.status(cached) == DnsStatus::resolved, "is cached up to the clamp");
    board.dns.release(cached);

    board.tick(std::chrono::milliseconds{200'000});   // just over an hour
    board.link.lastFrame.clear();
    auto const second = board.dns.resolve(askedName);
    check(board.dns.status(second) == DnsStatus::pending,
          "but the entry is gone after the clamp, not after a year");
}

void testATtlWithTheTopBitSetCountsAsZero() {
    // RFC 2181 section 8: a TTL is at most 2^31 - 1, and "Implementations
    // should treat TTL values received with the most significant bit set as if
    // the entire value received was zero" - its section 3 makes that
    // "should" a requirement. Such a TTL used to be clamped to dnsMaxTtl and
    // the answer kept an hour.
    for(std::uint32_t const ttl : {0x8000'0000U, 0xffff'ffffU}) {
        Board      board;
        auto const first = board.ask();
        board.answer(ReplyOptions{.answers = {Answer{.ttl = ttl}}});
        check(board.dns.status(first) == DnsStatus::resolved,
              "an answer whose TTL has the top bit set resolves");
        board.dns.release(first);
        board.link.lastFrame.clear();
        auto const second = board.dns.resolve(askedName);
        check(board.dns.status(second) == DnsStatus::pending && board.questionOnWire().present,
              "but is not cached, as for TTL 0: the next lookup asks again");
    }
}

void testAChainIsCachedNoLongerThanItsCname() {
    // The address of a CNAME's target is cached under the name asked for: the
    // entry stands for the CNAME too, and RFC 2181 section 8 has a TTL of 0 -
    // which a TTL with the top bit set is read as - "not cached". It was cached
    // for the address record's 300 s, the CNAME's TTL never looked at.
    for(std::uint32_t const ttl : {0U, 0x8000'0000U}) {
        Board      board;
        auto const first = board.ask();
        board.answer(ReplyOptions{
          .answers
          = {Answer{.owner = askedName, .type = 5, .ttl = ttl, .cnameTarget = "real.example"},
             Answer{.owner = "real.example", .ttl = 300}}
        });
        check(board.dns.status(first) == DnsStatus::resolved,
              "a chain whose CNAME has TTL 0 resolves");
        board.dns.release(first);
        board.link.lastFrame.clear();
        auto const second = board.dns.resolve(askedName);
        check(board.dns.status(second) == DnsStatus::pending && board.questionOnWire().present,
              "but is not cached: the next lookup asks again");
    }
    // And a CNAME of 2 s in front of an address of 300 s: the entry is gone after 2 s.
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{
      .answers = {Answer{.owner = askedName, .type = 5, .ttl = 2, .cnameTarget = "real.example"},
                  Answer{.owner = "real.example", .ttl = 300}}
    });
    board.dns.release(first);
    auto const cached = board.dns.resolve(askedName);
    check(board.dns.status(cached) == DnsStatus::resolved, "a chain of 2 s is cached");
    board.dns.release(cached);
    board.tick(std::chrono::milliseconds{2'100});
    board.link.lastFrame.clear();
    auto const later = board.dns.resolve(askedName);
    check(board.dns.status(later) == DnsStatus::pending && board.questionOnWire().present,
          "and asked again after the CNAME's 2 s, not the address's 300");
}

void testATtlOfZeroIsNotCached() {
    // RFC 2181 section 8: TTL 0 means "use once, do not cache". It used to be
    // rounded up to one second.
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.ttl = 0}}});
    check(board.dns.status(first) == DnsStatus::resolved, "a TTL-0 answer resolves the query");
    board.dns.release(first);
    board.link.lastFrame.clear();
    auto const second = board.dns.resolve(askedName);
    check(board.dns.status(second) == DnsStatus::pending && board.questionOnWire().present,
          "but is not cached: the next lookup asks again");
}

void testACnameTargetMustFitItsRecord() {
    // The target name is read from RDATA; one that runs past rdlength is a
    // malformed record, and the reader used to follow it into whatever came
    // next in the message.
    Board      board;
    auto const handle = board.ask();
    board.answer(ReplyOptions{
      .answers
      = {Answer{.owner = askedName, .type = 5, .cnameTarget = "real.example", .rdlenOverride = 3},
         Answer{.owner = "real.example", .address = Ipv4Address{"1.2.3.4"}}}
    });
    check(board.dns.status(handle) != DnsStatus::resolved,
          "a CNAME whose target overruns its rdlength is refused");
}

void testACnameChainIsBounded() {
    // A chain of more than a handful of redirections is a loop or an attack;
    // it was followed as far as the answer count allowed.
    Board               board;
    auto const          handle = board.ask();
    std::vector<Answer> chain;
    chain.push_back(Answer{.owner = askedName, .type = 5, .cnameTarget = "a.example"});
    chain.push_back(Answer{.owner = "a.example", .type = 5, .cnameTarget = "b.example"});
    chain.push_back(Answer{.owner = "b.example", .type = 5, .cnameTarget = "c.example"});
    chain.push_back(Answer{.owner = "c.example", .type = 5, .cnameTarget = "d.example"});
    chain.push_back(Answer{.owner = "d.example", .type = 5, .cnameTarget = "e.example"});
    chain.push_back(Answer{.owner = "e.example", .type = 5, .cnameTarget = "f.example"});
    chain.push_back(Answer{.owner = "f.example", .address = Ipv4Address{"1.2.3.4"}});
    board.answer(ReplyOptions{.answers = chain});
    check(board.dns.status(handle) != DnsStatus::resolved, "six CNAME hops are too many");
}

void testARefreshedNameDoesNotLeaveAStaleDuplicate() {
    // Re-answering a cached name used to write a second entry into the first
    // free slot when the old entry sat further along.
    Board board;
    // Fill slots 0.. with other names, then the name under test, then free
    // slot 0 by letting it expire.
    auto const h1 = board.ask("first.example");
    board.answer(ReplyOptions{.question = "first.example",
                              .answers  = {Answer{.owner = "first.example", .ttl = 1}}});
    board.dns.release(h1);
    auto const h2 = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.ttl = 300, .address = Ipv4Address{"9.9.9.9"}}}});
    board.dns.release(h2);
    board.tick(std::chrono::milliseconds{2'500});   // first.example expired
    // Ask the name again with a new answer; the cache must hold ONE entry
    // for it, carrying the new address.
    auto const h3 = board.dns.resolve(askedName);
    check(board.dns.status(h3) == DnsStatus::resolved, "still cached");
    board.dns.release(h3);
    board.tick(std::chrono::milliseconds{301'000});   // and now expired
    auto const h4 = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.ttl = 300, .address = Ipv4Address{"8.8.8.8"}}}});
    board.dns.release(h4);
    check(board.dns.cachedEntriesFor(DnsName::fromText(askedName).value_or(DnsName{})) == 1,
          "one cache entry for the name, not two");
    auto const h5  = board.dns.resolve(askedName);
    auto const got = board.dns.address(h5);
    check(got.has_value() && got->v4() == Ipv4Address{"8.8.8.8"}, "and it is the fresh one");
}

void testAFallbackServerIsTriedWhenTheFirstIsSilent() {
    // One resolver, no second chance. With a fallback configured
    // the retransmission goes to it, and its answer is accepted.
    Board             board;
    Ipv4Address const secondIp{"192.0.2.2"};
    board.link.stack.arp.insert(secondIp, serverMac, FuzzClock::now());
    board.dns.setFallbackServer(IpAddr{secondIp});
    auto const handle = board.ask();
    auto const first  = board.questionOnWire();
    check(first.present, "the first question goes out");
    // No answer. The retransmission goes to the fallback.
    board.tick(std::chrono::milliseconds{2'100});
    board.dns.service(NetFuzz::tick());
    auto const& f = board.link.lastFrame;
    Ipv4Address dst{};
    if(f.size() >= 34) { std::copy_n(f.begin() + 14 + 16, 4, dst.octets.begin()); }
    check(dst == secondIp, "the retransmission goes to the fallback server");
    // And the fallback's answer counts (to the retransmission's fresh id).
    board.pending = board.questionOnWire();
    board.answer(
      ReplyOptions{.answers = {Answer{.address = Ipv4Address{"5.6.7.8"}}}, .source = secondIp});
    check(board.dns.status(handle) == DnsStatus::resolved,
          "the fallback's answer resolves the query");
}

// ---- the negative cache (RFC 2308) -------------------------------------------

void testAnNxdomainWithAnSoaIsCachedForEveryType() {
    Board      board;
    auto const first = board.ask();
    // SOA TTL 600, MINIMUM 60: the cache lifetime is the smaller (RFC 2308 section 3, 5).
    board.answer(ReplyOptions{.rcode = 3, .authority = {soa(600, 60)}});
    check(board.dns.status(first) == DnsStatus::notFound, "NXDOMAIN is not_found");
    board.dns.release(first);

    auto const again = board.ask();
    check(board.dns.status(again) == DnsStatus::notFound && !board.pending.present,
          "asked again, it is not_found from the cache, with no question on the wire");
    board.dns.release(again);
    auto const v6 = board.ask(askedName, true);
    check(board.dns.status(v6) == DnsStatus::notFound && !board.pending.present,
          "and for AAAA too: a name error is cached by name, for every type (RFC 2308 section 5)");
    board.dns.release(v6);

    board.tick(std::chrono::milliseconds{59'000});
    auto const before = board.ask();
    check(board.dns.status(before) == DnsStatus::notFound, "still cached at 59 s");
    board.dns.release(before);
    board.tick(std::chrono::milliseconds{2'000});
    auto const after = board.ask();
    check(board.dns.status(after) == DnsStatus::pending && board.pending.present,
          "and asked again after MINIMUM's 60 s, not the SOA TTL's 600");
}

void testTheSoaTtlBoundsTheNegativeAnswerToo() {
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{.rcode = 3, .authority = {soa(30, 600)}});
    board.dns.release(first);
    board.tick(std::chrono::milliseconds{29'000});
    auto const before = board.ask();
    check(board.dns.status(before) == DnsStatus::notFound, "cached for the SOA's TTL of 30 s");
    board.dns.release(before);
    board.tick(std::chrono::milliseconds{2'000});
    auto const after = board.ask();
    check(board.dns.status(after) == DnsStatus::pending && board.pending.present,
          "and not for MINIMUM's 600: the smaller of the two counts");
}

void testANegativeAnswerIsCappedByTheTrait() {
    // A day from the server; Traits::dnsMaxNegativeTtl is the cap.
    auto const cap = std::chrono::milliseconds{FuzzTraits::dnsMaxNegativeTtl};
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{.rcode = 3, .authority = {soa(86'400, 86'400)}});
    board.dns.release(first);
    board.tick(cap - std::chrono::seconds{1});
    auto const before = board.ask();
    check(board.dns.status(before) == DnsStatus::notFound, "cached up to dnsMaxNegativeTtl");
    board.dns.release(before);
    board.tick(std::chrono::seconds{2});
    auto const after = board.ask();
    check(board.dns.status(after) == DnsStatus::pending && board.pending.present,
          "and asked again after it, not after the server's day");
}

void testANegativeAnswerWithoutLifetimeIsNotCached() {
    // RFC 2308 section 5: "Negative responses without SOA records SHOULD NOT be cached"; a TTL of 0 is no
    // lifetime either; an SOA whose fields run past its rdlength is malformed.
    for(auto const& authority :
        {std::vector<Answer>{},
         std::vector<Answer>{soa(0, 60)},
         std::vector<Answer>{soa(0x8000'0000U, 60)},   // a TTL of zero (RFC 2181 section 8)
         std::vector<Answer>{soa(600, 0)},
         std::vector<Answer>{
           Answer{.owner = "example", .type = 6, .ttl = 600, .rdlenOverride = 40}}})
    {
        Board      board;
        auto const first = board.ask();
        board.answer(ReplyOptions{.rcode = 3, .authority = authority});
        check(board.dns.status(first) == DnsStatus::notFound, "NXDOMAIN is not_found");
        board.dns.release(first);
        auto const again = board.ask();
        check(board.dns.status(again) == DnsStatus::pending && board.pending.present,
              "and with no SOA, a zero lifetime or a short SOA it is not cached ("
                + std::to_string(authority.size()) + " authority record(s))");
    }
}

void testAnNxdomainBehindACnameIsNotCachedForTheName() {
    // RFC 2308 section 2.1, NXDOMAIN type 1 (a CNAME, then SOA and NS in the authority section): the name error is
    // about the CNAME's target. The name asked exists.
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{
      .rcode     = 3,
      .answers   = {Answer{.owner = askedName, .type = 5, .cnameTarget = "gone.example"}},
      .authority = {soa(600, 600), Answer{.owner = "example", .type = 2}}
    });
    check(board.dns.status(first) == DnsStatus::notFound,
          "an NXDOMAIN behind a CNAME is not_found");
    board.dns.release(first);
    auto const again = board.ask();
    check(board.dns.status(again) == DnsStatus::pending && board.pending.present,
          "but the name asked is not remembered as missing");
}

void testNoDataIsCachedForItsTypeOnly() {
    // RFC 2308 section 2.2 type 2 (SOA, no NS) and section 5: cached for <QNAME, QTYPE, QCLASS>.
    Board      board;
    auto const first = board.ask(askedName, true);
    board.answer(ReplyOptions{.qtype = 28, .authority = {soa(600, 120)}});
    check(board.dns.status(first) == DnsStatus::noData,
          "NOERROR with no AAAA and an SOA is NODATA");
    board.dns.release(first);
    auto const again = board.ask(askedName, true);
    check(board.dns.status(again) == DnsStatus::noData && !board.pending.present,
          "asked again for AAAA, it is NODATA from the cache");
    board.dns.release(again);
    auto const v4 = board.ask(askedName, false);
    check(board.dns.status(v4) == DnsStatus::pending && board.pending.present,
          "an A lookup of the same name still asks: NODATA is per type");
    board.answer(ReplyOptions{.answers = {Answer{}}});
    check(board.dns.status(v4) == DnsStatus::resolved, "and resolves");
}

void testNoDataBehindACnameIsNotCached() {
    // The NODATA is about the CNAME's target (RFC 2308 section 2.2), not the name asked.
    Board      board;
    auto const first = board.ask();
    board.answer(ReplyOptions{
      .answers   = {Answer{.owner = askedName, .type = 5, .cnameTarget = "real.example"}},
      .authority = {soa(600, 600)}});
    check(board.dns.status(first) == DnsStatus::noData, "a CNAME to a name without an A is NODATA");
    board.dns.release(first);
    auto const again = board.ask();
    check(board.dns.status(again) == DnsStatus::pending && board.pending.present,
          "and is not cached for the name asked");
}

void testANewerNameErrorReplacesACachedAddress() {
    // A cached A and then an NXDOMAIN for the name's AAAA: the name is gone, and its old address must not be
    // handed out beside that.
    Board      board;
    auto const a = board.ask();
    board.answer(ReplyOptions{.answers = {Answer{.ttl = 3000}}});
    check(board.dns.status(a) == DnsStatus::resolved, "the A lookup resolves");
    board.dns.release(a);
    auto const v6 = board.ask(askedName, true);
    board.answer(ReplyOptions{.rcode = 3, .qtype = 28, .authority = {soa(600, 600)}});
    check(board.dns.status(v6) == DnsStatus::notFound, "then the name is NXDOMAIN");
    board.dns.release(v6);
    auto const again = board.ask();
    check(board.dns.status(again) == DnsStatus::notFound,
          "an A lookup now gets the name error, not the stale address");
    check(board.dns.cachedEntriesFor(DnsName::fromText(askedName).value_or(DnsName{})) == 1,
          "one cache entry for the name");
}

// ---- retry and timeout -----------------------------------------------------

// The question for "host.example": a header of twelve octets, the name as labels (4 host 7 example 0: fourteen),
// type and class.
constexpr std::size_t questionBytes = 12 + 14 + 4;

// RFC 6891 section 6.1.2, the OPT record: "NAME - MUST be 0 (root domain); TYPE - OPT (41); CLASS - requestor's
// UDP payload size; TTL - extended RCODE and flags; RDLEN - length of all RDATA". One of them in the additional
// section (section 6.1.1), which is behind the question in a query. The size is the trait's default, 1232.
void testAQuestionAnnouncesTheReplySizeItTakes() {
    std::printf("EDNS(0): the question\n");
    Board       board;
    auto const  handle  = board.ask();
    auto const& message = board.pending.message;
    auto const  view    = std::span<std::byte const>{message};
    check(message.size() == questionBytes + 11,
          "behind the question there are eleven octets, and nothing behind them");
    check(message.size() >= 12 && loadBigEndian<std::uint16_t>(view, 4) == 1
            && loadBigEndian<std::uint16_t>(view, 6) == 0
            && loadBigEndian<std::uint16_t>(view, 8) == 0
            && loadBigEndian<std::uint16_t>(view, 10) == 1,
          "the header counts one question, no answer, no authority, one additional record");
    std::vector<std::byte> const expected{std::byte{0x00},   // the root name
                                          std::byte{0x00},
                                          std::byte{0x29},   // type 41
                                          std::byte{0x04},
                                          std::byte{0xd0},   // class: 1232 octets
                                          std::byte{0},
                                          std::byte{0},   // TTL: extended RCODE 0,
                                          std::byte{0},
                                          std::byte{0},   //   version 0, no flags
                                          std::byte{0},
                                          std::byte{0}};   // no options
    check(message.size() == questionBytes + 11
            && std::equal(expected.begin(), expected.end(), message.begin() + questionBytes),
          "the OPT record: the root name, type 41, class 1232, TTL 0, no data");
    board.dns.release(handle);
}

// What it is for: an answer above the classic 512 octets arrives whole. And it has to be TAKEN whole - the reply
// was copied into 512 bytes, the record behind the cut was unreadable, and the lookup timed out.
void testAnAnswerLongerThan512OctetsResolves() {
    std::printf("EDNS(0): a long answer\n");
    Board      board;
    auto const handle = board.ask();
    // Forty records about another name first - 28 octets each - and the one that answers the question last.
    std::vector<Answer> answers(40, Answer{.owner = otherName});
    answers.push_back(Answer{});
    board.answer({.answers = answers});
    check(board.dns.status(handle) == DnsStatus::resolved,
          "an answer of 1200 octets, the wanted record at its end, resolves");
    check(board.dns.address(handle) == IpAddr{Ipv4Address{"93.184.216.34"}},
          "to that record's address");
    board.dns.release(handle);
}

// RFC 6891 section 7: "Responders that choose not to implement the protocol extensions defined in this document
// MUST respond with a return code (RCODE) of FORMERR to messages containing an OPT record in the additional
// section". Such a server is asked again without the record, at once.
void testAServerWithoutEdnsIsAskedAgainWithoutTheRecord() {
    std::printf("EDNS(0): a server without it\n");
    {
        Board      board;
        auto const handle = board.ask();
        board.link.lastFrame.clear();
        board.answer({.rcode = 1});
        auto const again = board.questionOnWire();
        check(board.dns.status(handle) == DnsStatus::pending,
              "a FORMERR to a question with the OPT record does not end the lookup");
        check(again.present && again.message.size() == questionBytes
                && loadBigEndian<std::uint16_t>(std::span<std::byte const>{again.message}, 10) == 0,
              "the question goes out again at once, without the record");
        board.pending = again;
        board.answer({.answers = {Answer{}}});
        check(board.dns.status(handle) == DnsStatus::resolved, "and its answer resolves the name");
        board.dns.release(handle);
        // What one lookup learned is not the next one's: the slot is used again, the record is there again.
        auto const next = board.ask(otherName);
        check(board.pending.message.size() == questionBytes + 11,
              "the next lookup, in the same slot, announces its reply size again");
        board.dns.release(next);
    }
    {
        Board      board;
        auto const handle = board.ask();
        board.link.lastFrame.clear();
        board.answer({.rcode = 1});
        board.pending = board.questionOnWire();
        board.link.lastFrame.clear();
        board.answer({.rcode = 1});
        check(board.dns.status(handle) == DnsStatus::failed && !board.questionOnWire().present,
              "a FORMERR to the plain question is the server's answer: failed, and not asked a "
              "third time");
        board.dns.release(handle);
    }
}

// RFC 7766 section 5: "Stub resolver implementations ... MUST support TCP since to do otherwise would limit the
// interoperability between their own clients and upstream servers." RFC 1035 section 4.2.2: "The message is
// prefixed with a two byte length field which gives the message length, excluding the two byte length field."
//
// A truncated reply ended the lookup: `truncated`, and no address for a name that has one.
void testATruncatedReplyIsAskedAgainOverTcp() {
    std::printf("over TCP\n");
    Board       board;
    auto const  handle = board.ask();
    auto const  over   = board.truncatedThenAsked();
    auto const& stats  = board.link.stack.host.stats;
    check(over.port != 0,
          "after a truncated reply the stack opens a connection to port 53 of that server");
    auto const question = std::span<std::byte const>{over.question};
    // RFC 7766 section 8: the length and the message "to the TCP layer at the same time ... to make it more
    // likely that all the data will be transmitted in a single TCP segment".
    check(
      over.segmentsWithData == 1 && question.size() == 2 + questionBytes + 11
        && loadBigEndian<std::uint16_t>(question, 0) == questionBytes + 11,
      "the question arrives in one segment: two octets of length, then the message of that length");
    check(question.size() >= 2 + questionBytes && loadBigEndian<std::uint16_t>(question, 2 + 4) == 1
            && question[2 + 12] == std::byte{4} && question[2 + 12 + 1] == std::byte{'h'}
            && loadBigEndian<std::uint16_t>(question, 2 + 12 + 14) == 1,
          "and it is the question that was asked: one question, host.example, type A");
    check(board.dns.status(handle) == DnsStatus::pending && stats.dnsTcpQueries == 1,
          "the lookup is pending meanwhile, and the exchange is counted");

    // The answer, in two segments that cut the length field itself in half: a stream has no boundaries.
    auto const answer
      = Board::framed(Board::reply(ReplyOptions{.answers = {Answer{}}}, Board::idOf(over)));
    auto const bytes = std::span<std::byte const>{answer};
    board.sendTcp(over.port, Board::serverStart + 1, over.next, Board::ack, bytes.first(1));
    board.step();
    check(board.dns.status(handle) == DnsStatus::pending,
          "one octet of the reply is not a reply yet");
    board.sendTcp(over.port, Board::serverStart + 2, over.next, Board::ack, bytes.subspan(1));
    board.step(2);
    check(board.dns.status(handle) == DnsStatus::resolved
            && board.dns.address(handle) == IpAddr{Ipv4Address{"93.184.216.34"}},
          "the reply resolves the name - to the address of the reply over TCP, not the truncated "
          "one's");
    check(stats.dnsTcpFailures == 0 && stats.dnsTruncatedReplies == 1, "nothing failed");

    // RFC 7766 section 6.2.3: "DNS clients SHOULD close the TCP connection of an idle session".
    board.step(2);
    bool          closing  = false;
    std::uint32_t theirFin = 0;
    for(auto const& segment : board.sentToServer()) {
        if((segment.flags & Board::fin) != 0) {
            closing  = true;
            theirFin = segment.sequence + static_cast<std::uint32_t>(segment.payload.size());
        }
    }
    check(closing, "with its answer the stack closes the connection");
    board.sendTcp(over.port,
                  Board::serverStart + 1 + static_cast<std::uint32_t>(answer.size()),
                  theirFin + 1,
                  Board::fin | Board::ack);
    board.dns.release(handle);
    board.step(3);
    check(board.everyPacketIsBack(), "and the packet the reply was read into is back in the pool");
}

// What ends as `truncated` now: the connection brought no answer either. Each way is counted once.
void testALookupWithoutAnAnswerOverTcpIsTruncated() {
    std::printf("over TCP: no answer\n");
    {
        Board      board;
        auto const handle = board.ask();
        auto const over   = board.truncatedThenAsked(/*takeTheConnection=*/false);
        // RFC 9293 section 3.5.2: a SYN to a port nobody listens on is answered with a reset that acknowledges it.
        std::uint32_t first = 0;
        for(auto const& segment : board.sentToServer()) {
            if((segment.flags & Board::syn) != 0) { first = segment.sequence; }
        }
        board.sendTcp(over.port, 0, first + 1, Board::rst | Board::ack);
        board.step(2);
        check(over.port != 0 && board.dns.status(handle) == DnsStatus::truncated,
              "a server that refuses the connection: truncated");
        check(board.link.stack.host.stats.dnsTcpFailures == 1
                && !board.dns.address(handle).has_value(),
              "counted, and no address");
        board.dns.release(handle);
        board.step(2);
        check(board.everyPacketIsBack(), "the packet for the reply is back in the pool");
    }
    {
        Board      board;
        auto const handle = board.ask();
        auto const over   = board.truncatedThenAsked();
        auto const answer = Board::framed(
          Board::reply(ReplyOptions{.truncated = true, .answers = {Answer{}}}, Board::idOf(over)));
        board.sendTcp(over.port, Board::serverStart + 1, over.next, Board::ack, answer);
        board.step(2);
        check(
          board.dns.status(handle) == DnsStatus::truncated
            && !board.dns.address(handle).has_value(),
          "a reply that says \"truncated\" on the connection too: truncated, its records unused");
        check(board.link.stack.host.stats.dnsTruncatedReplies == 1,
              "and it is the datagram that is counted as truncated, once");
        board.dns.release(handle);
    }
    {
        Board      board;
        auto const handle = board.ask();
        auto const over   = board.truncatedThenAsked();
        // The server takes the question and closes: RFC 9293 section 3.6, a FIN. No reply will come.
        board.sendTcp(over.port, Board::serverStart + 1, over.next, Board::fin | Board::ack);
        board.step(2);
        check(over.port != 0 && board.dns.status(handle) == DnsStatus::truncated,
              "a server that closes the connection without a reply: truncated at once, not at the "
              "deadline");
        board.dns.release(handle);
    }
    {
        Board      board;
        auto const handle = board.ask();
        auto const over   = board.truncatedThenAsked();
        auto const answer = Board::framed(
          Board::reply(ReplyOptions{.correctId = false, .answers = {Answer{}}}, Board::idOf(over)));
        board.sendTcp(over.port, Board::serverStart + 1, over.next, Board::ack, answer);
        board.step(2);
        check(board.dns.status(handle) == DnsStatus::truncated
                && !board.dns.address(handle).has_value(),
              "a reply with another id: not an answer on a connection either");
        board.dns.release(handle);
    }
    {
        Board      board;
        auto const handle = board.ask();
        auto const over   = board.truncatedThenAsked();
        auto const began  = FuzzClock::now();
        for(int i = 0; i < 600 && board.dns.status(handle) == DnsStatus::pending; ++i) {
            board.step();
        }
        auto const waited = FuzzClock::now() - began;
        // The handshake had dnsTimeout, the question and its answer have as long again: four seconds from the
        // connect, of which a few steps are behind us.
        check(
          over.port != 0 && board.dns.status(handle) == DnsStatus::truncated && waited >= 3500ms
            && waited <= 4500ms,
          "a server that takes the question and says nothing: truncated after the four seconds an "
          "exchange has");
        // And asked nowhere else meanwhile: a question repeated over UDP would be a new one, with a new id -
        // the id the connection's reply answers.
        check(board.udpQuestionsSent() == 0,
              "while the question is on the connection it is not repeated over UDP");
        check(board.link.stack.host.stats.dnsTcpFailures == 1, "counted once");
        board.dns.release(handle);
        board.step(2);
        check(board.everyPacketIsBack(), "and the packet is back");
    }
}

// The connection goes to the server that said "truncated": with two servers that is the one that has the answer.
void testTheConnectionGoesToTheServerThatSaidTruncated() {
    std::printf("over TCP: the fallback server\n");
    Board             board;
    Ipv4Address const secondIp{"192.0.2.2"};
    board.link.stack.arp.insert(secondIp, serverMac, FuzzClock::now());
    board.dns.setFallbackServer(IpAddr{secondIp});
    auto const handle = board.ask();
    // The first server is silent; the question goes out again, to the second.
    board.tick(std::chrono::milliseconds{2'100});
    board.dns.service(NetFuzz::tick());
    board.pending         = board.questionOnWire();
    board.link.keepFrames = true;
    board.link.frames.clear();
    board.answer(ReplyOptions{.truncated = true, .answers = {Answer{}}, .source = secondIp});
    for(int i = 0; i < 3; ++i) { board.step(); }
    bool toSecond = false;
    for(auto const& segment : board.sentToServer(0, secondIp)) {
        toSecond = toSecond || (segment.flags & Board::syn) != 0;
    }
    check(
      toSecond && board.sentToServer(0, serverIp).empty(),
      "a truncated reply from the second server: the connection is opened to the second server");
    board.dns.release(handle);
}

// The application lets go of a lookup that is on a connection: the connection and the packet go with it.
void testALookupGivenUpDuringItsExchangeLeavesNothingBehind() {
    std::printf("over TCP: given up\n");
    Board      board;
    auto const handle = board.ask();
    auto const over   = board.truncatedThenAsked();
    board.dns.release(handle);
    board.step(3);
    bool closing = false;
    for(auto const& segment : board.sentToServer()) {
        if((segment.flags & (Board::fin | Board::rst)) != 0) { closing = true; }
    }
    check(over.port != 0 && closing, "the stack ends the connection of a lookup that was released");
    check(board.everyPacketIsBack(), "and the packet for its reply is back in the pool");
    // And the slot serves the next lookup, which is asked over UDP as ever.
    auto const next = board.ask(otherName);
    check(next.valid() && board.pending.present, "the next lookup is asked as ever");
    board.dns.release(next);
}

// What the resolver does not take, it counts: from outside, a resolver whose answers are not believed - or cannot
// be read - looks exactly like one that does not answer.
void testRepliesThatAreNotTakenAreCounted() {
    std::printf("replies that are not taken\n");
    Board       board;
    auto const  handle = board.ask();
    auto const& stats  = board.link.stack.host.stats;
    board.answer(ReplyOptions{.answers = {Answer{}}, .source = strangerIp});
    check(stats.dnsRepliesRejected == 1, "a reply from somebody who was not asked: rejected");
    board.answer(ReplyOptions{.correctId = false, .answers = {Answer{}}});
    check(stats.dnsRepliesRejected == 2, "one with an id no question of ours has");
    board.answer(ReplyOptions{.responseFlag = false});
    check(stats.dnsRepliesRejected == 3, "a question, back from the server");
    board.answer(ReplyOptions{.question = otherName, .answers = {Answer{.owner = otherName}}});
    check(stats.dnsRepliesRejected == 4, "an answer to another question under our id");
    board.answer(ReplyOptions{.qdcount = 0});
    check(stats.dnsRepliesRejected == 5, "a reply without a question");
    board.answer(ReplyOptions{.qclass = 3, .answers = {Answer{}}});
    check(stats.dnsRepliesRejected == 6 && stats.dnsRepliesMalformed == 0,
          "and one whose question is in another class: six rejected, none of them malformed");

    board.deliver(std::vector<std::byte>(6, std::byte{0}), serverIp, 53);
    check(stats.dnsRepliesMalformed == 1, "half a header: malformed");
    // A header that counts one question, and no question behind it.
    std::vector<std::byte> headerOnly(12, std::byte{0});
    storeBigEndian<std::uint16_t>(headerOnly, 0, board.pending.id);
    storeBigEndian<std::uint16_t>(headerOnly, 2, 0x8000);
    storeBigEndian<std::uint16_t>(headerOnly, 4, 1);
    board.deliver(headerOnly, serverIp, 53);
    check(stats.dnsRepliesMalformed == 2, "a header that promises a question it does not have");
    board.answer(ReplyOptions{.answers = {Answer{.rdlenOverride = 4000}}});
    check(stats.dnsRepliesMalformed == 3 && stats.dnsRepliesRejected == 6,
          "a record that runs past the message: three malformed, and no more rejected");

    check(board.dns.status(handle) == DnsStatus::pending, "none of them ended the lookup");
    board.answer(ReplyOptions{.answers = {Answer{}}});
    check(board.dns.status(handle) == DnsStatus::resolved && stats.dnsRepliesRejected == 6
            && stats.dnsRepliesMalformed == 3,
          "the server's answer resolves it, and is counted as neither");
    board.dns.release(handle);
}

void testAnUnansweredQueryIsRetriedThenTimesOut() {
    // dnsRetries is 3 at a dnsTimeout of 2000 ms, backed off 2/4/8 s
    // (RFC 1035 section 4.2.1): the third wait ends at 14 s.
    Board       board;
    auto const  handle    = board.ask();
    std::size_t questions = 1;
    for(int i = 0; i < 20; ++i) {
        board.link.lastFrame.clear();
        board.tick(std::chrono::milliseconds{1'000});
        board.dns.service(NetFuzz::tick());
        if(board.questionOnWire().present) { ++questions; }
        if(board.dns.status(handle) == DnsStatus::timedOut) { break; }
    }
    // ---- a truncated reply is not used -------------------------------------
    //
    // RFC 1035 4.1.1: TC means the datagram could not hold the answer and what
    // is present has been cut short. RFC 2181 section 9: the client "should
    // ignore that response" - the records that DID fit may be a partial RRset,
    // a prefix chosen by the server's packet budget, so believing one resolves
    // a name to whatever subset happened to fit and reports success. The
    // question is asked again over TCP (the tests below); until that has an
    // answer the lookup is pending, with nothing to hand back.
    {
        Board      tcBoard{};
        auto const tcHandle = tcBoard.ask();
        tcBoard.answer(
          ReplyOptions{.truncated = true, .answers = {Answer{.address = "203.0.113.3"_ip}}});
        check(tcBoard.dns.status(tcHandle) == DnsStatus::pending,
              "a truncated reply does not end the lookup, and does not resolve it");
        check(!tcBoard.dns.address(tcHandle).has_value(),
              "the address it carried is not handed back");
        check(tcBoard.link.stack.host.stats.dnsTruncatedReplies == 1, "and it is counted");
        tcBoard.dns.release(tcHandle);

        // The same reply without TC set IS accepted - otherwise the check above
        // would pass for a resolver that rejects everything. And it is asked
        // for again: nothing of the truncated reply went into the cache.
        auto const second = tcBoard.ask();
        check(tcBoard.pending.present,
              "the next lookup asks: the truncated records were not cached");
        tcBoard.answer(ReplyOptions{.answers = {Answer{.address = "203.0.113.3"_ip}}});
        check(tcBoard.dns.status(second) == DnsStatus::resolved,
              "the same reply without TC resolves");
    }

    // The server is there, only silent: it answers the stack's ARP requests (tick), so every repeat reaches it.
    check(questions > 1 && board.link.stack.host.stats.neighborUnreachable == 0,
          "an unanswered question is asked again (asked " + std::to_string(questions)
            + " times), each time to the server");
    check(board.dns.status(handle) == DnsStatus::timedOut,
          "and the lookup eventually times out rather than staying pending for ever");
}

void testAReleasedSlotCanBeReused() {
    // There are only a couple of query slots; leaking one wedges the resolver.
    Board board;
    for(int i = 0; i < 8; ++i) {
        auto const handle = board.ask();
        check(handle.valid(), "slot " + std::to_string(i) + " was granted");
        board.answer(ReplyOptions{.answers = {Answer{.ttl = 0}}});
        board.dns.release(handle);
        board.tick(std::chrono::milliseconds{1'500});
    }
    auto const last = board.ask();
    check(last.valid(), "after eight released lookups a slot is still available");
}

void testADroppedLookupGivesItsSlotBack() {
    // The owning form. Nothing here calls release(): the lookups go out of
    // scope, and that has to be enough - with two slots, a leak per cycle is
    // invisible on the first, marginal on the second and fatal from the
    // third, which is how the handle-based version wedged the resolver.
    Board board;
    for(int i = 0; i < 8; ++i) {
        auto const lookup = board.dns.lookup("example.test");
        check(static_cast<bool>(lookup), "cycle " + std::to_string(i) + ": a lookup starts");
        check(!lookup.done(), "and is pending, not done");
        // ...and just goes away here.
        board.tick(std::chrono::milliseconds{10});
    }
    auto last = board.dns.lookup("example.test");
    check(static_cast<bool>(last), "after eight dropped lookups a slot is still free");

    // Moving hands the slot over; the moved-from one releases nothing. Its
    // state is read through a reference taken before the move.
    auto const& source = last;
    auto        moved  = std::move(last);
    check(!source && static_cast<bool>(moved), "a moved lookup owns the slot; the source is empty");
    moved.reset();
    check(!moved && moved.status() == DnsStatus::idle,
          "reset() empties it and an empty lookup reports idle");
    auto const again = board.dns.lookup("example.test");
    check(static_cast<bool>(again), "and the slot reset() freed is granted again");
}

}   // namespace

int main() {
    // What these cases provoke on purpose (the shim fails a warning no test expected): a truncated answer
    // whose TCP retry gets no answer either.
    UcLogShim::allow("dns: no answer over TCP either");
    std::printf("DNS resolver\n");
    testAWellFormedAnswerResolves();
    testAnAaaaLookupResolvesToTheV6Address();
    testAReplyFromAnotherAddressIsRefused();
    testAReplyFromAnotherPortIsRefused();
    testAReplyWithTheWrongTransactionIdIsRefused();
    testAQueryReflectedBackIsRefused();
    testAReplyThatDoesNotEchoOurQuestionIsRefused();
    testAReplyWithTheWrongQuestionTypeIsRefused();
    testAReplyWithTheWrongQuestionClassIsRefused();
    testAReplyWithAWrongQuestionCountIsRefused();
    testAnAnswerForANameWeDidNotAskAboutIsIgnored();
    testNxdomainIsReportedAsNotFound();
    testAnotherRcodeIsReportedAsFailed();
    testAReplyWithNoAnswerIsNoData();
    testAReferralIsFailed();
    testACnameChainIsFollowed();
    testAnAddressRecordOfTheWrongLengthIsNotUsed();
    testARecordRunningPastTheMessageIsRefused();
    testAnARecordDoesNotSatisfyAnAaaaLookup();
    testASecondLookupIsServedFromTheCache();
    testTheCacheExpires();
    testAHugeTtlIsClamped();
    testATtlWithTheTopBitSetCountsAsZero();
    testATtlOfZeroIsNotCached();
    testAChainIsCachedNoLongerThanItsCname();
    testACnameTargetMustFitItsRecord();
    testACnameChainIsBounded();
    testARefreshedNameDoesNotLeaveAStaleDuplicate();
    testAFallbackServerIsTriedWhenTheFirstIsSilent();
    testAnNxdomainWithAnSoaIsCachedForEveryType();
    testTheSoaTtlBoundsTheNegativeAnswerToo();
    testANegativeAnswerIsCappedByTheTrait();
    testANegativeAnswerWithoutLifetimeIsNotCached();
    testAnNxdomainBehindACnameIsNotCachedForTheName();
    testNoDataIsCachedForItsTypeOnly();
    testNoDataBehindACnameIsNotCached();
    testANewerNameErrorReplacesACachedAddress();
    testAQuestionAnnouncesTheReplySizeItTakes();
    testAnAnswerLongerThan512OctetsResolves();
    testAServerWithoutEdnsIsAskedAgainWithoutTheRecord();
    testATruncatedReplyIsAskedAgainOverTcp();
    testALookupWithoutAnAnswerOverTcpIsTruncated();
    testTheConnectionGoesToTheServerThatSaidTruncated();
    testALookupGivenUpDuringItsExchangeLeavesNothingBehind();
    testRepliesThatAreNotTakenAreCounted();
    testAnUnansweredQueryIsRetriedThenTimesOut();
    testAReleasedSlotCanBeReused();
    testADroppedLookupGivesItsSlotBack();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

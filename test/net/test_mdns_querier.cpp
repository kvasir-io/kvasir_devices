// Tests for the mDNS querier (RFC 6762 section 5.1, MdnsQuerier in Mdns.hpp): a `.local` name to an address.
//
// The expected query is written out octet by octet from RFC 1035 section 4.1 and RFC 6762 section 18, not read back
// out of the querier's own offsets; the answers are what section 6.7 has a responder send a one-shot querier - its
// ID and question repeated, a TTL of at most ten seconds, no cache-flush bit. The last tests put our own responder
// on a second stack and let the two talk.

#include "HostEnvironment.hpp"
#include "kvasir/Net/HostServices.hpp"
#include "kvasir/Net/Mdns.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <span>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-72s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// Two lookups at once; everything else as the other host tests have it.
struct QuerierSizing : NetFuzz::FuzzSizing {
    static constexpr ServiceSizing services{.mdnsQueries = 2, .txStagingFrames = 4};
};

using QuerierTraits = ResolvedTraits<QuerierSizing>;
using Stack         = NetFuzz::NullLink::Stack;
using Querier       = MdnsQuerier<Stack, FuzzClock, QuerierTraits>;

// A DNS message, built from RFC 1035 section 4.1: the twelve-octet header, then questions and records.
struct Message {
    std::vector<std::byte> bytes{};

    Message& u8(std::uint8_t value) {
        bytes.push_back(static_cast<std::byte>(value));
        return *this;
    }

    Message& u16(std::uint16_t value) {
        return u8(static_cast<std::uint8_t>(value >> 8))
          .u8(static_cast<std::uint8_t>(value & 0xff));
    }

    Message& u32(std::uint32_t value) {
        return u16(static_cast<std::uint16_t>(value >> 16))
          .u16(static_cast<std::uint16_t>(value & 0xffff));
    }

    // Section 3.1: a name is a sequence of labels, each a length octet and that many octets, ended by the root's
    // zero octet.
    Message& name(std::string_view text) {
        while(!text.empty()) {
            auto const dot   = text.find('.');
            auto const label = text.substr(0, dot);
            u8(static_cast<std::uint8_t>(label.size()));
            for(char const c : label) { u8(static_cast<std::uint8_t>(c)); }
            text = dot == std::string_view::npos ? std::string_view{} : text.substr(dot + 1);
        }
        return u8(0);
    }

    // Section 4.1.1: ID, the flags word, QDCOUNT, ANCOUNT, NSCOUNT, ARCOUNT.
    Message& header(std::uint16_t id,
                    std::uint16_t flags,
                    std::uint16_t questions,
                    std::uint16_t answers,
                    std::uint16_t authority  = 0,
                    std::uint16_t additional = 0) {
        return u16(id).u16(flags).u16(questions).u16(answers).u16(authority).u16(additional);
    }

    // Section 4.1.2: QNAME, QTYPE, QCLASS.
    Message& question(std::string_view owner,
                      std::uint16_t    type,
                      std::uint16_t    klass = 1) {
        return name(owner).u16(type).u16(klass);
    }

    // Section 4.1.3: NAME, TYPE, CLASS, TTL, RDLENGTH, RDATA.
    Message& record(std::string_view           owner,
                    std::uint16_t              type,
                    std::uint32_t              ttl,
                    std::span<std::byte const> data,
                    std::uint16_t              klass = 1) {
        name(owner).u16(type).u16(klass).u32(ttl).u16(static_cast<std::uint16_t>(data.size()));
        bytes.insert(bytes.end(), data.begin(), data.end());
        return *this;
    }
};

constexpr std::uint16_t typeA    = 1;    // RFC 1035 section 3.2.2
constexpr std::uint16_t typeAaaa = 28;   // RFC 3596 section 2.1
constexpr std::uint16_t typeNsec = 47;   // RFC 4034 section 4
// RFC 1035 section 4.1.1: QR is the top bit of the flags word; RFC 6762 section 18.4: AA set in a response.
constexpr std::uint16_t responseFlags = 0x8400;

// The NSEC record of section 6.1 for `owner`: its own name as the Next Domain Name (uncompressed, as to a legacy
// querier: RFC 4034 section 4.1.1), window block 0, the bitmap of `types` (RFC 4034 section 4.1.2: bit N of the block
// is octet N / 8, bit N % 8 from the most significant one; trailing zero octets left out).
[[nodiscard]] std::vector<std::byte> nsecData(std::string_view                     owner,
                                              std::initializer_list<std::uint16_t> types) {
    Message rdata{};
    rdata.name(owner);
    std::array<std::uint8_t, 32> bitmap{};
    std::size_t                  used = 0;
    for(auto const type : types) {
        bitmap[type / 8] = static_cast<std::uint8_t>(bitmap[type / 8] | (0x80U >> (type % 8)));
        used             = std::max<std::size_t>(used, type / 8 + 1);
    }
    rdata.u8(0).u8(static_cast<std::uint8_t>(used));
    for(std::size_t i = 0; i < used; ++i) { rdata.u8(bitmap[i]); }
    return rdata.bytes;
}

// What left the stack for port 5353: from where, to where, from which source port, and the DNS message. IPv4 (RFC
// 791 section 3.1: protocol at octet 9, the addresses at 12 and 16, the header length in the low nibble of octet 0)
// and IPv6 (RFC 8200 section 3: next header at 6, the addresses at 8 and 24, forty octets); UDP (RFC 768: source
// port, destination port).
struct Sent {
    IpAddr                 from{};
    IpAddr                 to{};
    std::uint16_t          sourcePort{};
    std::vector<std::byte> message{};
};

[[nodiscard]] std::vector<Sent> queriesIn(std::vector<std::vector<std::byte>> const& frames) {
    std::vector<Sent> all;
    for(auto const& f : frames) {
        auto const frame = std::span<std::byte const>{f};
        if(frame.size() < 14 + 20 + 8) { continue; }
        auto const  type = loadBigEndian<std::uint16_t>(frame, 12);
        auto const  ip   = frame.subspan(14);
        Sent        sent{};
        std::size_t header = 0;
        if(type == 0x0800 && ip[9] == std::byte{17}) {
            header    = (std::to_integer<std::size_t>(ip[0]) & 0x0f) * 4;
            sent.from = IpAddr{Ipv4Address{ip.subspan(12).first<4>()}};
            sent.to   = IpAddr{Ipv4Address{ip.subspan(16).first<4>()}};
        } else if(type == 0x86dd && ip.size() >= 40 + 8 && ip[6] == std::byte{17}) {
            header    = 40;
            sent.from = IpAddr{Ipv6Address{ip.subspan(8).first<16>()}};
            sent.to   = IpAddr{Ipv6Address{ip.subspan(24).first<16>()}};
        } else {
            continue;
        }
        auto const udp = ip.subspan(header);
        if(loadBigEndian<std::uint16_t>(udp, 2) != 5353) { continue; }
        sent.sourcePort = loadBigEndian<std::uint16_t>(udp, 0);
        sent.message.assign(udp.begin() + 8, udp.end());
        all.push_back(sent);
    }
    return all;
}

// `message` over UDP from `source`:`sourcePort` to `host`'s address and port `to`, as a responder answers a one-shot
// query (section 6.7: "via unicast, to the query packet's source IP address and port"). RFC 791 section 3.1's header
// (protocol 17 at octet 9, the addresses at 12 and 16), RFC 768's (UDP checksum 0: "no checksum").
template<typename Host>
[[nodiscard]] std::vector<std::byte> answerFrame(Host const&                   host,
                                                 std::vector<std::byte> const& message,
                                                 Ipv4Address                   source,
                                                 std::uint16_t                 sourcePort,
                                                 std::uint16_t                 to) {
    std::vector<std::byte> f(14 + 20 + 8 + message.size(), std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f},
                           host.mac,
                           MacAddress{"02:00:00:00:00:02"},
                           EtherType::ipv4);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + 8 + message.size()));
    ip[8] = std::byte{255};
    ip[9] = std::byte{17};
    std::ranges::copy(source.octets, ip.subspan(12).begin());
    std::ranges::copy(host.ip.octets, ip.subspan(16).begin());
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));
    auto const udp = ip.subspan(20);
    storeBigEndian<std::uint16_t>(udp, 0, sourcePort);
    storeBigEndian<std::uint16_t>(udp, 2, to);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(8 + message.size()));
    std::ranges::copy(message, udp.subspan(8).begin());
    return f;
}

// One stack with a querier, and the answers of a responder that is not there.
struct Asking {
    Asking() {
        FuzzClock::reset();
        link.keepFrames = true;
    }

    NetFuzz::NullLink link{};
    Querier           querier{link.stack};

    Ipv4Address const peer{"192.0.2.60"};
    Ipv6Address const peer6{"fe80::200:ff:fe00:2"};
    MacAddress const  peerMac{"02:00:00:00:00:02"};

    [[nodiscard]] std::vector<Sent> sent() const { return queriesIn(link.frames); }

    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= std::chrono::milliseconds{10}) {
            FuzzClock::advance(std::chrono::milliseconds{10});
            querier.service(NetFuzz::tick());
        }
    }

    // `message` from `source`:`sourcePort` to the port the last query left from (answerFrame).
    void answer(std::vector<std::byte> const& message,
                Ipv4Address                   source,
                std::uint16_t                 sourcePort = 5353) {
        auto const queries = sent();
        auto frame = answerFrame(link.stack.host,
                                 message,
                                 source,
                                 sourcePort,
                                 queries.empty() ? std::uint16_t{0} : queries.back().sourcePort);
        link.receive(std::span<std::byte>{frame});
        querier.service(NetFuzz::tick());
    }

    // The same over IPv6, link-local to link-local, with the checksum IPv6 makes mandatory (RFC 8200 section 8.1).
    void answer6(std::vector<std::byte> const& message,
                 Ipv6Address                   source) {
        auto const             queries = sent();
        std::uint16_t const    to      = queries.empty() ? 0 : queries.back().sourcePort;
        Ipv6Address const      ours    = link.stack.host.v6LinkLocal;
        std::vector<std::byte> udp(8 + message.size(), std::byte{0});
        storeBigEndian<std::uint16_t>(udp, 0, 5353);
        storeBigEndian<std::uint16_t>(udp, 2, to);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
        std::ranges::copy(message, udp.begin() + 8);
        storeBigEndian<std::uint16_t>(udp, 6, l4ChecksumV6(source, ours, 17, udp));
        std::vector<std::byte> f(14 + 40 + udp.size(), std::byte{0});
        (void)
          EthHeader::write(std::span<std::byte>{f}, link.stack.host.mac, peerMac, EtherType::ipv6);
        f[14] = std::byte{0x60};
        storeBigEndian<std::uint16_t>(f, 14 + 4, static_cast<std::uint16_t>(udp.size()));
        f[14 + 6] = std::byte{17};
        f[14 + 7] = std::byte{255};
        std::ranges::copy(source.bytes, f.begin() + 14 + 8);
        std::ranges::copy(ours.bytes, f.begin() + 14 + 24);
        std::ranges::copy(udp, f.begin() + 14 + 40);
        link.receive(std::span<std::byte>{f});
        querier.service(NetFuzz::tick());
    }

    // The ID of the last query: what a legacy response repeats (section 6.7).
    [[nodiscard]] std::uint16_t lastId() const {
        auto const queries = sent();
        return queries.empty()
               ? std::uint16_t{0}
               : loadBigEndian<std::uint16_t>(std::span<std::byte const>{queries.back().message},
                                              0);
    }

    // Section 6.7's answer to a one-shot query for `name`: the ID and the question repeated, AA set, one record of
    // TTL ten and class IN alone.
    [[nodiscard]] Message legacyAnswer(std::string_view           name,
                                       std::uint16_t              type,
                                       std::span<std::byte const> data,
                                       std::uint32_t              ttl   = 10,
                                       std::uint16_t              klass = 1) const {
        Message m{};
        m.header(lastId(), responseFlags, 1, 1)
          .question(name, type)
          .record(name, type, ttl, data, klass);
        return m;
    }

    [[nodiscard]] long counter(std::string_view name) const {
        long value = -1;
        link.stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
            if(n == name) { value = static_cast<long>(v); }
        });
        return value;
    }
};

std::array<std::byte, 4> const printerV4{std::byte{192}, std::byte{0}, std::byte{2}, std::byte{77}};

// ---- the query (RFC 6762 sections 5.1, 18, 20) ------------------------------------------------------------------

// Section 5.1: "standard DNS queries" to 224.0.0.251:5353 (or [FF02::FB]:5353), from "a high-numbered ephemeral UDP
// source port", which "MUST NOT" be 5353. RFC 1035 section 4.1.1: the header - ID, flags (QR 0 by section 18.2, OPCODE
// 0 by 18.3, AA, TC, RD 0 by 18.4, 18.5, 18.6, RA, Z, AD, CD, RCODE 0 by 18.7 to 18.11), QDCOUNT 1 and nothing else;
// section 4.1.2: the name as labels, QTYPE A (1), QCLASS IN (1) without section 5.4's unicast-response bit. Section
// 20: a dual-stack host asks in both zones, to ff02::fb from its link-local address (RFC 6724 rule 2).
void testAQueryIsAStandardQuestionToBothGroups() {
    std::printf("one-shot query (5.1, 18, 20)\n");
    Asking     a;
    auto const handle = a.querier.resolve("printer.local");
    check(handle.valid() && a.querier.status(handle) == DnsStatus::pending,
          "a lookup of printer.local is pending");
    auto const queries = a.sent();
    check(queries.size() == 2, "one query in each zone");
    if(queries.size() != 2) { return; }
    auto const id = a.lastId();
    Message    expected{};
    expected.u16(id).u16(0x0000).u16(1).u16(0).u16(0).u16(0);
    // "\x07printer\x05local\x00": two labels and the root.
    for(char const octet : std::string_view{"\x07printer\x05local", 14}) {
        expected.u8(static_cast<std::uint8_t>(octet));
    }
    expected.u8(0);
    expected.u16(1).u16(1);
    check(queries[0].message == expected.bytes && queries[1].message == expected.bytes,
          "the question octet for octet: flags 0, QDCOUNT 1, A, IN");
    check(queries[0].to == IpAddr{Ipv4Address{"224.0.0.251"}}
            && queries[0].from == IpAddr{a.link.stack.host.ip},
          "the IPv4 one to 224.0.0.251 from our address");
    check(queries[1].to == IpAddr{Ipv6Address{"ff02::fb"}}
            && queries[1].from == IpAddr{a.link.stack.host.v6LinkLocal},
          "the IPv6 one to ff02::fb from the link-local address");
    check(queries[0].sourcePort >= ephemeralPortLow
            && queries[0].sourcePort == queries[1].sourcePort,
          "from one ephemeral port, never 5353");

    // RFC 3596 section 2.1: AAAA is type 28.
    auto const six = a.querier.resolve("printer.local", /*wantV6=*/true);
    auto const all = a.sent();
    check(six.valid() && all.size() == 4
            && loadBigEndian<std::uint16_t>(std::span<std::byte const>{all.back().message},
                                            all.back().message.size() - 4)
                 == typeAaaa,
          "an IPv6 lookup asks for AAAA");
    // The ID is the anti-spoofing half the port is not: drawn per query, not a constant.
    check(a.lastId() != id, "the second query has an ID of its own");
}

// Section 3: "any fully qualified name ending in ".local." is link-local" and goes to Multicast DNS - and only those.
// A name in the global DNS is the unicast resolver's (DnsClient); "local" alone names no host.
void testOnlyLocalNamesAreAsked() {
    std::printf("only .local names (3)\n");
    Asking a;
    check(!a.querier.resolve("printer.example").valid(), "printer.example is not asked");
    check(!a.querier.resolve("local").valid(), "\"local\" alone is not asked");
    check(!a.querier.resolve("printer.localnet").valid(), "printer.localnet is not asked");
    check(!a.querier.resolve("printer.mylocal").valid(), "printer.mylocal is not asked");
    // RFC 2181 section 11: a label may hold any octet - here 5, then "local": its wire form ends in the octets of the
    // label "local", but no label boundary is in front of them.
    check(!a.querier.resolve(std::string_view{"printer\x05local", 13}).valid(),
          "a label ending in octet 5 and \"local\" is not the domain");
    check(a.querier.resolve("Printer.LOCAL.").valid(),
          "Printer.LOCAL. is (names compare without case)");
    check(a.querier.resolve("a.b.local").valid(), "a.b.local is");
}

// ---- the answer (sections 6, 6.7, 11, 18) ---------------------------------------------------------------------

// Section 6.7: the responder's unicast answer repeats the ID and the question, TTL ten, no cache-flush bit.
void testALegacyAnswerResolves() {
    std::printf("legacy unicast answer (6.7)\n");
    Asking     a;
    auto const lookup = a.querier.lookup("printer.local");
    a.answer(a.legacyAnswer("printer.local", typeA, printerV4).bytes, a.peer);
    check(lookup.resolved() && lookup.address() == IpAddr{Ipv4Address{"192.0.2.77"}},
          "printer.local resolves to 192.0.2.77");
    // A done lookup asks nobody again.
    auto const before = a.sent().size();
    a.run(std::chrono::milliseconds{2000});
    check(a.sent().size() == before, "and is not asked again");

    // Section 6.2: a responder may put the other family beside it - the address asked for is the one taken.
    Asking            b;
    auto const        six = b.querier.lookup("printer.local", /*wantV6=*/true);
    Message           m{};
    Ipv6Address const address{"2001:db8::77"};
    m.header(b.lastId(), responseFlags, 1, 1, 0, 1)
      .question("printer.local", typeAaaa)
      .record("printer.local", typeA, 10, printerV4)
      .record("printer.local", typeAaaa, 10, address.bytes);
    b.answer(m.bytes, b.peer);
    check(six.resolved() && six.address() == IpAddr{address},
          "an AAAA lookup takes the AAAA record, wherever it is");
}

// Section 18.1: "In legacy unicast response messages ... the Query Identifier MUST match the ID from the query".
void testAnAnswerWithAnotherIdIsNotTaken() {
    std::printf("the ID (18.1)\n");
    Asking     a;
    auto const lookup = a.querier.lookup("printer.local");
    Message    m{};
    m.header(static_cast<std::uint16_t>(a.lastId() ^ 0x0101U), responseFlags, 1, 1)
      .question("printer.local", typeA)
      .record("printer.local", typeA, 10, printerV4);
    a.answer(m.bytes, a.peer);
    check(lookup.status() == DnsStatus::pending, "an answer with another ID is not taken");
}

// Section 6: "Multicast DNS implementations MUST silently ignore any Multicast DNS responses they receive where the
// source UDP port is not 5353."
void testAnAnswerFromAnotherPortIsNotTaken() {
    std::printf("the source port (6)\n");
    Asking     a;
    auto const lookup = a.querier.lookup("printer.local");
    a.answer(a.legacyAnswer("printer.local", typeA, printerV4).bytes, a.peer, 53);
    check(lookup.status() == DnsStatus::pending, "an answer from port 53 is not taken");
    a.answer(a.legacyAnswer("printer.local", typeA, printerV4).bytes, a.peer);
    check(lookup.resolved(), "the same from 5353 is");
}

// Section 11: a querier "MUST only accept responses to that query that originate from the local link"; a unicast
// one does when "(I & M) == (P & M)" - 198.51.100.7 is not on 192.0.2.50/24.
void testAnAnswerFromOffTheLinkIsNotTaken() {
    std::printf("the source check (11)\n");
    Asking     a;
    auto const lookup = a.querier.lookup("printer.local");
    auto const before = a.counter("mdns_off_link_ignored");
    a.answer(a.legacyAnswer("printer.local", typeA, printerV4).bytes, Ipv4Address{"198.51.100.7"});
    check(lookup.status() == DnsStatus::pending, "an answer from 198.51.100.7 is not taken");
    check(a.counter("mdns_off_link_ignored") == before + 1, "and counted (mdns_off_link_ignored)");

    // Over IPv6 a link-local source is on the link (the fe80::/64 prefix is on every link, RFC 4291 section 2.5.6).
    Asking            b;
    auto const        six = b.querier.lookup("printer.local", /*wantV6=*/true);
    Ipv6Address const address{"fe80::77"};
    b.answer6(b.legacyAnswer("printer.local", typeAaaa, address.bytes).bytes, b.peer6);
    check(six.resolved() && six.address() == IpAddr{address},
          "an answer from a link-local address is taken");
    Asking     c;
    auto const off = c.querier.lookup("printer.local", /*wantV6=*/true);
    c.answer6(c.legacyAnswer("printer.local", typeAaaa, address.bytes).bytes,
              Ipv6Address{"2001:db8:99::7"});
    check(off.status() == DnsStatus::pending, "one from an address of no prefix of ours is not");
}

// Section 18.2: a response has QR set - a query with the same ID is none; sections 18.3 and 18.11: an OPCODE or an
// RCODE other than zero "MUST be silently ignored".
void testOnlyAPlainResponseIsTaken() {
    std::printf("QR, OPCODE, RCODE (18.2, 18.3, 18.11)\n");
    for(std::uint16_t const flags :
        {std::uint16_t{0x0400}, std::uint16_t{0x8c00}, std::uint16_t{0x8403}})
    {
        Asking     a;
        auto const lookup = a.querier.lookup("printer.local");
        Message    m{};
        m.header(a.lastId(), flags, 1, 1)
          .question("printer.local", typeA)
          .record("printer.local", typeA, 10, printerV4);
        a.answer(m.bytes, a.peer);
        check(lookup.status() == DnsStatus::pending,
              flags == 0x0400   ? "a query (QR 0) is no answer"
              : flags == 0x8c00 ? "OPCODE 1: ignored"
                                : "RCODE 3: ignored");
    }
}

// What a record must be to answer: the name asked for (RFC 1035 section 2.3.3: compared without case), class IN, the
// type asked for, of its length (RFC 1035 section 3.4.1: "A 32 bit Internet address"), a TTL above zero (RFC 6762
// section 10.1: TTL 0 is a goodbye, the record gone). One answer with one record: is it taken?
struct OneRecord {
    std::string_view owner{"printer.local"};
    std::uint16_t    type{typeA};
    std::uint16_t    klass{1};
    std::uint32_t    ttl{10};
    std::size_t      length{4};
};

[[nodiscard]] bool taken(OneRecord const& record) {
    Asking                    a;
    auto const                lookup = a.querier.lookup("printer.local");
    std::array<std::byte, 16> data{};
    std::ranges::copy(printerV4, data.begin());
    auto const message = a.legacyAnswer(record.owner,
                                        record.type,
                                        std::span<std::byte const>{data}.first(record.length),
                                        record.ttl,
                                        record.klass);
    a.answer(message.bytes, a.peer);
    return lookup.resolved();
}

void testOnlyARecordOfTheNameAndTypeAnswers() {
    std::printf("the record (10.1, RFC 1035)\n");
    check(!taken({.owner = "scanner.local"}), "another name's A record: not taken");
    check(!taken({.klass = 3}), "another class's (CH, 3): not taken");
    check(!taken({.ttl = 0}), "a goodbye (TTL 0): not taken");
    check(!taken({.length = 5}), "an A record of five octets: not taken");
    check(!taken({.type = typeAaaa, .length = 16}), "an AAAA record for an A lookup: not taken");
    check(taken({.owner = "PRINTER.local"}), "PRINTER.local's (another case): taken");
    check(taken({.klass = 0x8001, .ttl = 120}), "with the cache-flush bit (10.2): taken");
}

// Section 6.1: the NSEC record says which types a name has - a bitmap without the one asked for is the answer
// "authoritatively knows that a particular record does not exist": NODATA. One that names it is no such answer.
void testAnNsecWithoutTheTypeIsNoData() {
    std::printf("negative answers (6.1)\n");
    {
        Asking     a;
        auto const six  = a.querier.lookup("printer.local", /*wantV6=*/true);
        auto const data = nsecData("printer.local", {typeA});
        a.answer(a.legacyAnswer("printer.local", typeNsec, data).bytes, a.peer);
        check(six.status() == DnsStatus::noData, "AAAA asked, NSEC names A alone: noData");
    }
    {
        Asking     a;
        auto const six  = a.querier.lookup("printer.local", /*wantV6=*/true);
        auto const data = nsecData("printer.local", {typeA, typeAaaa});
        a.answer(a.legacyAnswer("printer.local", typeNsec, data).bytes, a.peer);
        check(six.status() == DnsStatus::pending, "an NSEC that names AAAA: still pending");
    }
    {
        Asking     a;
        auto const four = a.querier.lookup("printer.local");
        auto const data = nsecData("printer.local", {typeAaaa});
        a.answer(a.legacyAnswer("printer.local", typeNsec, data).bytes, a.peer);
        check(four.status() == DnsStatus::noData, "A asked, NSEC names AAAA alone: noData");
    }
    {
        Asking     a;
        auto const four = a.querier.lookup("printer.local");
        auto const data = nsecData("scanner.local", {typeAaaa});
        a.answer(a.legacyAnswer("scanner.local", typeNsec, data).bytes, a.peer);
        check(four.status() == DnsStatus::pending, "another name's NSEC: still pending");
    }
    {
        // RFC 4034 section 4.1.2: a bitmap is per window block - "the low-order 8 bits of RR types within the window
        // block". A bitmap of window 1 alone (type 257, CAA: its bit is where A's is in window 0) has no A.
        Asking     a;
        auto const four = a.querier.lookup("printer.local");
        Message    rdata{};
        rdata.name("printer.local").u8(1).u8(1).u8(0x40);
        a.answer(a.legacyAnswer("printer.local", typeNsec, rdata.bytes).bytes, a.peer);
        check(four.status() == DnsStatus::noData, "A asked, NSEC of window 1 alone: noData");
    }
    {
        // RFC 1035 section 4.1.3: RDLENGTH bounds the RDATA. A block whose bitmap length runs past it is malformed -
        // the octet after it is the next record's (here x.local's first label length, 1: no A bit) - and denies
        // nothing.
        Asking     a;
        auto const four = a.querier.lookup("printer.local");
        Message    rdata{};
        rdata.name("printer.local").u8(0).u8(1);
        Message m{};
        m.header(a.lastId(), responseFlags, 1, 1, 0, 1)
          .question("printer.local", typeA)
          .record("printer.local", typeNsec, 10, rdata.bytes)
          .record("x.local", typeA, 10, printerV4);
        a.answer(m.bytes, a.peer);
        check(four.status() == DnsStatus::pending, "a bitmap past its RDATA: still pending");
    }
    {
        // The same for the Next Domain Name (RFC 4034 section 4.1.1): RDLENGTH 3 holds "\x07pr" alone, and the name
        // read on runs into the octets behind the record. Malformed: it denies nothing.
        Asking     a;
        auto const four = a.querier.lookup("printer.local");
        Message    rdata{};
        rdata.name("printer.local");
        Message m{};
        m.header(a.lastId(), responseFlags, 1, 1)
          .question("printer.local", typeA)
          .record("printer.local", typeNsec, 10, std::span<std::byte const>{rdata.bytes}.first(3));
        for(auto const octet : std::span<std::byte const>{rdata.bytes}.subspan(3)) {
            m.u8(std::to_integer<std::uint8_t>(octet));
        }
        a.answer(m.bytes, a.peer);
        check(four.status() == DnsStatus::pending,
              "a Next Domain Name past its RDATA: still pending");
    }
    {
        // RFC 4034 section 4.1.2: "a single octet bitmap length (from 1 to 32)" - a block of none is malformed.
        Asking     a;
        auto const four = a.querier.lookup("printer.local");
        Message    rdata{};
        rdata.name("printer.local").u8(0).u8(0);
        a.answer(a.legacyAnswer("printer.local", typeNsec, rdata.bytes).bytes, a.peer);
        check(four.status() == DnsStatus::pending, "a block of no octets: still pending");
    }
    {
        // RFC 4034 section 4.1.2: a block of more than 32 octets is malformed - it denies nothing.
        Asking     a;
        auto const four = a.querier.lookup("printer.local");
        Message    rdata{};
        rdata.name("printer.local").u8(0).u8(33);
        for(int i = 0; i < 33; ++i) { rdata.u8(0); }
        a.answer(a.legacyAnswer("printer.local", typeNsec, rdata.bytes).bytes, a.peer);
        check(four.status() == DnsStatus::pending, "a malformed bitmap: still pending");
    }
    {
        // Section 6.1's own example: the NSEC beside the address, in the same response - the address wins.
        Asking     a;
        auto const four = a.querier.lookup("printer.local");
        Message    m{};
        auto const data = nsecData("printer.local", {typeAaaa});
        m.header(a.lastId(), responseFlags, 1, 2)
          .question("printer.local", typeA)
          .record("printer.local", typeNsec, 10, data)
          .record("printer.local", typeA, 10, printerV4);
        a.answer(m.bytes, a.peer);
        check(four.resolved(), "an NSEC and the address in one response: resolved");
    }
}

// ---- time (sections 5.1, 5.2) ---------------------------------------------------------------------------------

// Section 5.2: "the interval between the first two queries MUST be at least one second, the intervals between
// successive queries MUST increase by at least a factor of two"; section 5.1: "the timeout would also be shortened to
// two or three seconds". Two queries per zone: at 0 and 1 s - the third would be due at 3 s, when the lookup ends.
void testAnUnansweredLookupAsksTwiceAndTimesOut() {
    std::printf("asking again and giving up (5.1, 5.2)\n");
    Asking     a;
    auto const lookup = a.querier.lookup("printer.local");
    a.run(std::chrono::milliseconds{990});
    check(a.sent().size() == 2, "nothing more within the first second");
    a.run(std::chrono::milliseconds{10});
    check(a.sent().size() == 4, "asked again (both zones) after one second");
    a.run(std::chrono::milliseconds{1990});
    check(a.sent().size() == 4 && lookup.status() == DnsStatus::pending,
          "nothing more before three seconds");
    a.run(std::chrono::milliseconds{10});
    check(lookup.status() == DnsStatus::timedOut && a.sent().size() == 4,
          "timed out at three seconds, unasked");
    auto const queries = a.sent();
    check(queries.size() == 4 && queries[2].message == queries[0].message,
          "the second query is the first again: its ID too");
}

// Section 5.1: a one-shot resolver "will typically just take the first response it receives. It will not listen for
// additional UDP responses" - an ended lookup stays as it ended: a second responder's answer does not replace the
// first address, and an answer that comes after the lookup timed out, or after an NSEC ended it, does not revive it.
void testAnEndedLookupStaysEnded() {
    std::printf("the first answer is the answer (5.1)\n");
    Asking     a;
    auto const lookup = a.querier.lookup("printer.local");
    a.answer(a.legacyAnswer("printer.local", typeA, printerV4).bytes, a.peer);
    std::array<std::byte, 4> const other{std::byte{192}, std::byte{0}, std::byte{2}, std::byte{78}};
    a.answer(a.legacyAnswer("printer.local", typeA, other).bytes, Ipv4Address{"192.0.2.61"});
    check(lookup.resolved() && lookup.address() == IpAddr{Ipv4Address{"192.0.2.77"}},
          "a second responder's answer does not replace the first");

    Asking     b;
    auto const late = b.querier.lookup("printer.local");
    b.run(std::chrono::milliseconds{3000});
    check(late.status() == DnsStatus::timedOut, "an unanswered lookup timed out");
    b.answer(b.legacyAnswer("printer.local", typeA, printerV4).bytes, b.peer);
    check(late.status() == DnsStatus::timedOut && !late.address(),
          "an answer after the end does not revive it");

    Asking     c;
    auto const denied = c.querier.lookup("printer.local");
    c.answer(c.legacyAnswer("printer.local", typeNsec, nsecData("printer.local", {typeAaaa})).bytes,
             c.peer);
    c.answer(c.legacyAnswer("printer.local", typeA, printerV4).bytes, c.peer);
    check(denied.status() == DnsStatus::noData, "nor does one after an NSEC ended it");
}

// Every error recovers by itself: a lookup started before the host has an address asks as soon as it has one,
// within its time (an IPv4 probe "would go from 0.0.0.0", RFC 1122 section 3.2.1.3 (a); an IPv6 one from ::, RFC
// 4291 section 2.5.2).
void testWithoutAnAddressTheQuestionWaitsForOne() {
    std::printf("no address yet\n");
    Asking a;
    a.link.stack.host.ip          = Ipv4Address{};
    a.link.stack.host.subnet      = SubnetMask{};
    a.link.stack.host.v6LinkLocal = Ipv6Address{};
    auto const lookup             = a.querier.lookup("printer.local");
    a.run(std::chrono::milliseconds{500});
    check(lookup.status() == DnsStatus::pending && a.sent().empty(), "pending, nothing sent");
    a.link.stack.host.v6LinkLocal = linkLocalFromMac(a.link.stack.host.mac);
    a.run(std::chrono::milliseconds{10});
    auto const queries = a.sent();
    check(queries.size() == 1 && queries[0].to == IpAddr{Ipv6Address{"ff02::fb"}},
          "the link-local address comes: asked in the IPv6 zone alone");
    a.answer6(a.legacyAnswer("printer.local", typeA, printerV4).bytes, a.peer6);
    check(lookup.resolved(), "and answered there");
}

// The socket is held while a lookup is outstanding or uncollected, and given back after (as DnsClient's): a
// querier nobody uses holds nothing. A stale handle reads nothing.
void testTheSocketIsHeldOnlyWhileNeeded() {
    std::printf("the socket and the slots\n");
    Asking a;
    check(!a.querier.started(), "no socket before a lookup");
    auto const handle = a.querier.resolve("printer.local");
    check(a.querier.started(), "one while it runs");
    a.answer(a.legacyAnswer("printer.local", typeA, printerV4).bytes, a.peer);
    a.run(std::chrono::milliseconds{10});
    check(a.querier.started() && a.querier.status(handle) == DnsStatus::resolved,
          "still held while the result is not collected");
    a.querier.release(handle);
    a.run(std::chrono::milliseconds{10});
    check(!a.querier.started() && a.querier.status(handle) == DnsStatus::idle,
          "given back, the handle stale");
    // QuerierSizing: two slots.
    auto const one   = a.querier.lookup("one.local");
    auto const two   = a.querier.lookup("two.local");
    auto const three = a.querier.lookup("three.local");
    check(one && two && !three, "two lookups at once, the third refused");
}

// Two lookups on one socket: each takes the answer with its ID and its name.
void testTwoLookupsTakeTheirOwnAnswers() {
    std::printf("two at once\n");
    Asking                         a;
    auto const                     printer   = a.querier.lookup("printer.local");
    auto const                     printerId = a.lastId();
    auto const                     scanner   = a.querier.lookup("scanner.local");
    std::array<std::byte, 4> const scannerV4{std::byte{192},
                                             std::byte{0},
                                             std::byte{2},
                                             std::byte{78}};
    a.answer(a.legacyAnswer("scanner.local", typeA, scannerV4).bytes, a.peer);
    check(scanner.address() == IpAddr{Ipv4Address{"192.0.2.78"}}
            && printer.status() == DnsStatus::pending,
          "the scanner's answer resolves the scanner alone");
    Message m{};
    m.header(printerId, responseFlags, 1, 1)
      .question("printer.local", typeA)
      .record("printer.local", typeA, 10, printerV4);
    a.answer(m.bytes, a.peer);
    check(printer.address() == IpAddr{Ipv4Address{"192.0.2.77"}}, "the printer's the printer");
}

// A handle carries its slot's generation (Dns.hpp's DnsHandle): one given back reads nothing of the lookup that took
// its slot next.
void testAReleasedHandleReadsNothing() {
    std::printf("a released handle\n");
    Asking     a;
    auto const first = a.querier.resolve("printer.local");
    a.answer(a.legacyAnswer("printer.local", typeA, printerV4).bytes, a.peer);
    check(a.querier.status(first) == DnsStatus::resolved, "the first lookup resolves");
    a.querier.release(first);
    auto const second = a.querier.resolve("scanner.local");
    check(second.slot == first.slot, "the next lookup takes its slot");
    check(a.querier.status(first) == DnsStatus::idle && !a.querier.address(first),
          "the old handle reads nothing of it");
    check(a.querier.status(second) == DnsStatus::pending, "the new one is running");
    a.querier.release(second);
}

// ---- against our own responder ----------------------------------------------------------------------------------

// Two stacks on one wire: every frame one sends, the other receives. The responder answers a one-shot query by
// unicast (section 6.7), which needs the querier's hardware address first (ARP, IPv6 neighbour discovery).
struct TwoHosts {
    TwoHosts() {
        FuzzClock::reset();
        asker.keepFrames    = true;
        answerer.keepFrames = true;
        auto& host          = answerer.stack.host;
        host.mac            = MacAddress{"02:00:00:00:00:05"};
        host.ip             = Ipv4Address{"192.0.2.51"};
        host.v6LinkLocal    = linkLocalFromMac(host.mac);
        (void)responder.start("node");
    }

    NetFuzz::NullLink                                    asker{};
    NetFuzz::NullLink                                    answerer{NetFuzz::testKey(0x77U)};
    Querier                                              querier{asker.stack};
    MdnsResponder<Stack, FuzzClock, NetFuzz::FuzzTraits> responder{answerer.stack};
    std::size_t                                          askerSeen{0};
    std::size_t                                          answererSeen{0};

    void ferry() {
        for(bool moved = true; moved;) {
            moved = false;
            for(; askerSeen < asker.frames.size(); ++askerSeen, moved = true) {
                auto frame = asker.frames[askerSeen];
                answerer.receive(std::span<std::byte>{frame});
            }
            for(; answererSeen < answerer.frames.size(); ++answererSeen, moved = true) {
                auto frame = answerer.frames[answererSeen];
                asker.receive(std::span<std::byte>{frame});
            }
        }
    }

    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= std::chrono::milliseconds{10}) {
            FuzzClock::advance(std::chrono::milliseconds{10});
            for(auto* stack : {&asker.stack, &answerer.stack}) {
                stack->serviceFast(FuzzClock::now());
                stack->serviceSlow(FuzzClock::now());
            }
            responder.service(NetFuzz::tick());
            querier.service(NetFuzz::tick());
            ferry();
        }
    }

    // Until the lookup is done, three seconds at most.
    template<typename Lookup>
    void until(Lookup const& lookup) {
        for(int i = 0; i < 300 && !lookup.done(); ++i) { run(std::chrono::milliseconds{10}); }
    }
};

void testOurResponderAnswersOurQuerier() {
    std::printf("our querier, our responder\n");
    TwoHosts both;
    both.run(std::chrono::milliseconds{1500});   // past the probing (section 8.1)
    check(both.responder.established(), "the responder holds node.local");
    {
        auto const lookup = both.querier.lookup("node.local");
        both.until(lookup);
        check(lookup.address() == IpAddr{Ipv4Address{"192.0.2.51"}},
              "node.local resolves to 192.0.2.51");
    }
    {
        auto const lookup = both.querier.lookup("NODE.local", /*wantV6=*/true);
        both.until(lookup);
        check(lookup.address() == IpAddr{both.answerer.stack.host.v6LinkLocal},
              "its AAAA to the responder's link-local address");
    }
    {
        auto const lookup = both.querier.lookup("nobody.local");
        both.until(lookup);
        check(lookup.status() == DnsStatus::timedOut, "a name nobody holds: timed out");
    }
    {
        // Section 6.1: our responder has no AAAA record without an IPv6 address, and says so with an NSEC.
        both.answerer.stack.host.v6LinkLocal = Ipv6Address{};
        both.run(std::chrono::milliseconds{10});
        auto const lookup = both.querier.lookup("node.local", /*wantV6=*/true);
        both.until(lookup);
        check(lookup.status() == DnsStatus::noData, "without its IPv6 address: noData");
    }
}

// ---- HostServices ---------------------------------------------------------------------------------------------

// The querier is the traits': with mdnsQueries zero there is none - not a byte of HostServices, not a function.
// Compared against the services of the same stack with a querier of two slots.
struct NoQuerierEth {
    using Clock  = FuzzClock;
    using Traits = NetFuzz::FuzzTraits;
    using Stack  = Kvasir::Net::NetStack<FuzzClock, NetFuzz::FuzzConfig>;
    Stack& stack;
};

struct QuerierConfig : NetFuzz::FuzzConfig {
    using Traits = QuerierTraits;
};

struct QuerierEth {
    using Clock  = FuzzClock;
    using Traits = QuerierTraits;
    using Stack  = Kvasir::Net::NetStack<FuzzClock, QuerierConfig>;
    Stack& stack;
};

template<typename Services>
concept HasMdnsResolver = requires(Services& services) { services.mdnsResolver(); };

static_assert(!HasMdnsResolver<HostServices<NoQuerierEth>>,
              "no querier without mdnsQueries");
static_assert(HasMdnsResolver<HostServices<QuerierEth>>,
              "a querier with mdnsQueries");

// The querier in HostServices: services() runs it, and mdnsResolver().lookup() is a lookup as dns().lookup() is.
void testHostServicesRunTheQuerier() {
    std::printf("HostServices\n");
    FuzzClock::reset();

    struct Board {
        QuerierEth::Stack                   stack{NetFuzz::testKey()};
        QuerierEth                          eth{stack};
        std::vector<std::vector<std::byte>> frames{};

        bool sink(Packet<QuerierTraits>&& frame) {
            frames.emplace_back(frame.data().begin(), frame.data().end());
            return true;
        }
    } board;

    auto& host                     = board.stack.host;
    host.packetSink                = PacketSink<QuerierTraits>::template bind<&Board::sink>(board);
    host.mac                       = NetFuzz::FuzzConfig::mac;
    host.ip                        = NetFuzz::FuzzConfig::ipConfig.ownIp;
    host.subnet                    = NetFuzz::FuzzConfig::ipConfig.subnetMask;
    host.v6LinkLocal               = linkLocalFromMac(host.mac);
    board.stack.dhcpClient.enabled = false;
    board.stack.dhcpv6.enabled     = false;
    HostServices<QuerierEth> services{board.eth, {.hostname = "board"}};

    auto const lookup = services.mdnsResolver().lookup("printer.local");
    auto const asked  = queriesIn(board.frames);
    check(lookup && asked.size() == 2, "a lookup through mdnsResolver() asks");
    if(asked.empty()) { return; }
    auto const id
      = loadBigEndian<std::uint16_t>(std::span<std::byte const>{asked.back().message}, 0);
    Message m{};
    m.header(id, responseFlags, 1, 1)
      .question("printer.local", typeA)
      .record("printer.local", typeA, 10, printerV4);
    auto frame
      = answerFrame(host, m.bytes, Ipv4Address{"192.0.2.60"}, 5353, asked.back().sourcePort);
    board.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    services.service(NetFuzz::tick());
    check(lookup.address() == IpAddr{Ipv4Address{"192.0.2.77"}},
          "and services.service() reads its answer");
}

}   // namespace

int main() {
    testAQueryIsAStandardQuestionToBothGroups();
    testOnlyLocalNamesAreAsked();
    testALegacyAnswerResolves();
    testAnAnswerWithAnotherIdIsNotTaken();
    testAnAnswerFromAnotherPortIsNotTaken();
    testAnAnswerFromOffTheLinkIsNotTaken();
    testOnlyAPlainResponseIsTaken();
    testOnlyARecordOfTheNameAndTypeAnswers();
    testAnNsecWithoutTheTypeIsNoData();
    testAnUnansweredLookupAsksTwiceAndTimesOut();
    testAnEndedLookupStaysEnded();
    testWithoutAnAddressTheQuestionWaitsForOne();
    testTheSocketIsHeldOnlyWhileNeeded();
    testTwoLookupsTakeTheirOwnAnswers();
    testAReleasedHandleReadsNothing();
    testOurResponderAnswersOurQuerier();
    testHostServicesRunTheQuerier();
    std::printf("\n%d failed\n", failures);
    return failures == 0 ? 0 : 1;
}

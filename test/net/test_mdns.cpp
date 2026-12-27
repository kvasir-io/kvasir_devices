// Tests for the mDNS responder (RFC 6762).
//
// The hard part of a multicast responder is not answering - it is staying
// quiet. Every device on the link sees every query, so a responder that
// answers for names it does not own, or for record types it does not have,
// turns a name lookup into a broadcast storm. Most of these tests check that
// nothing was sent.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Mdns.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <format>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-64s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

void put16(std::vector<std::byte>& v,
           std::uint16_t           x) {
    std::array const bytes{static_cast<std::byte>(x >> 8), static_cast<std::byte>(x & 0xff)};
    v.insert(v.end(), bytes.begin(), bytes.end());
}

void put32(std::vector<std::byte>& v,
           std::uint32_t           x) {
    put16(v, static_cast<std::uint16_t>(x >> 16));
    put16(v, static_cast<std::uint16_t>(x & 0xffff));
}

void putName(std::vector<std::byte>& v,
             std::string_view        n) {
    auto const e = DnsName::fromText(n);
    if(!e) { return; }
    auto const w = e->wire();
    v.insert(v.end(), w.begin(), w.end());
}

std::vector<std::byte> query(std::string_view name,
                             std::uint16_t    qtype  = 1,
                             std::uint16_t    qclass = 1,
                             std::uint16_t    id     = 0) {
    std::vector<std::byte> m;
    put16(m, id);       // 0 for mDNS proper; a legacy querier sets one
    put16(m, 0x0000);   // a query
    put16(m, 1);        // one question
    put16(m, 0);
    put16(m, 0);
    put16(m, 0);
    putName(m, name);
    put16(m, qtype);
    put16(m, qclass);
    return m;
}

std::vector<std::byte> answer(std::string_view name,
                              std::uint8_t     a,
                              std::uint8_t     b,
                              std::uint8_t     c,
                              std::uint8_t     d) {
    std::vector<std::byte> m;
    put16(m, 0);
    put16(m, 0x8400);   // response, authoritative
    put16(m, 0);
    put16(m, 1);   // one answer
    put16(m, 0);
    put16(m, 0);
    putName(m, name);
    put16(m, 1);   // A
    put16(m, 1);   // IN
    put32(m, 120);
    put16(m, 4);
    m.push_back(static_cast<std::byte>(a));
    m.push_back(static_cast<std::byte>(b));
    m.push_back(static_cast<std::byte>(c));
    m.push_back(static_cast<std::byte>(d));
    return m;
}

// An mDNS message wrapped in UDP/IP/Ethernet, as it arrives from the link.
std::vector<std::byte> mdnsFrame(MacAddress                 dstMac,
                                 Ipv4Address                srcIp,
                                 Ipv4Address                dstIp,
                                 std::span<std::byte const> payload,
                                 std::uint16_t              sourcePort = 5353) {
    std::vector<std::byte> f(14 + 20 + 8 + payload.size(), std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f},
                           dstMac,
                           MacAddress{"02:00:00:00:00:02"},
                           EtherType::ipv4);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + 8 + payload.size()));
    ip[8] = std::byte{255};
    ip[9] = std::byte{17};
    std::ranges::copy(srcIp.octets, ip.subspan(12).begin());
    std::ranges::copy(dstIp.octets, ip.subspan(16).begin());
    storeBigEndian<std::uint16_t>(ip, 10, 0);
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));
    auto const udp = ip.subspan(20);
    storeBigEndian<std::uint16_t>(udp, 0, sourcePort);
    storeBigEndian<std::uint16_t>(udp, 2, 5353);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(8 + payload.size()));
    std::ranges::copy(payload, udp.subspan(8).begin());
    return f;
}

// Read the A record out of whatever the responder last sent.
struct Sent {
    bool          found{false};
    DnsName       name{};
    std::uint16_t klass{};
    std::uint32_t ttl{};
    Ipv4Address   addr{};
    bool          authoritative{false};
    std::uint16_t id{};
    Ipv4Address   dst{};
    std::uint16_t dstPort{};
};

Sent parseAnswer(std::vector<std::byte> const& frame) {
    Sent s{};
    if(frame.size() < 14 + 20 + 8 + 12) { return s; }
    std::size_t const ihl = (std::to_integer<std::uint8_t>(frame[14]) & 0x0f) * 4UZ;
    auto const*       udp = frame.data() + 14 + ihl;
    auto const        msg = std::span<std::byte const>{udp + 8, frame.size() - (14 + ihl + 8)};
    if(msg.size() < dns::headerSize) { return s; }
    s.id = loadBigEndian<std::uint16_t>(msg, dns::idOffset);
    std::copy_n(frame.begin() + 14 + 16, 4, s.dst.octets.begin());
    s.dstPort       = loadBigEndian<std::uint16_t>(std::span<std::byte const>{frame}, 14 + ihl + 2);
    s.authoritative = (loadBigEndian<std::uint16_t>(msg, dns::flagsOffset) & 0x8400) == 0x8400;
    // The first answer: an A record, where there is one, comes before the AAAA ones.
    if(loadBigEndian<std::uint16_t>(msg, dns::anCountOffset) == 0) { return s; }

    // A legacy querier's answer repeats its question (RFC 6762 section 6.7): the record is behind it.
    DnsReader r{msg, dns::headerSize};
    for(std::uint16_t i = 0; i < loadBigEndian<std::uint16_t>(msg, dns::qdCountOffset); ++i) {
        if(!r.question()) { return s; }
    }
    if(!r.name(s.name)) { return s; }
    auto const type  = r.read<std::uint16_t>();
    auto const klass = r.read<std::uint16_t>();
    auto const ttl   = r.read<std::uint32_t>();
    auto const rdlen = r.read<std::uint16_t>();
    if(!type || !klass || !ttl || !rdlen || *type != 1 || *rdlen != 4) { return s; }
    if(r.pos + 4 > msg.size()) { return s; }
    s.klass = *klass;
    s.ttl   = *ttl;
    for(int i = 0; i < 4; ++i) {
        s.addr.octets[static_cast<std::size_t>(i)] = msg[r.pos + static_cast<std::size_t>(i)];
    }
    s.found = true;
    return s;
}

// Past the probing a start begins with (RFC 6762 section 8.1): at most 250 ms of delay, three probes 250 ms apart,
// 250 ms more - and the first announcement, which follows at once.
template<typename Responder>
void probed(Responder& mdns) {
    for(int i = 0; i < 120; ++i) {
        FuzzClock::advance(std::chrono::milliseconds{10});
        mdns.service(NetFuzz::tick());
    }
}

// ---- probing, ties and conflicts (RFC 6762 sections 8 and 9) -------------------------------------------------

// One resource record of a message, and a message, read with nothing of the stack's: names as labels, a
// compression pointer followed (RFC 1035 section 4.1.4: its two top bits set, the offset in the other fourteen).
struct ReadRecord {
    std::string            owner{};
    std::uint16_t          type{};
    std::uint16_t          klass{};
    std::uint32_t          ttl{};
    std::vector<std::byte> data{};
    std::size_t            dataAt{};   // where the data begins in the message
};

struct ReadMessage {
    bool                      response{false};
    std::uint16_t             id{};
    std::string               question{};
    std::uint16_t             questionType{};
    std::uint16_t             questionClass{};
    std::vector<ReadRecord>   answers{};
    std::vector<ReadRecord>   authority{};
    std::vector<ReadRecord>   additional{};
    std::vector<std::byte>    raw{};
    bool                      complete{false};   // every record read, and nothing behind the last
    std::chrono::milliseconds at{};              // when it left
    // Where it went, from where, and - over IPv6 - with which hop limit (RFC 8200 section 3: octet 7).
    IpAddr        from{};
    IpAddr        to{};
    std::uint8_t  hopLimit{};
    std::uint16_t dstPort{5353};
};

[[nodiscard]] std::string readName(std::span<std::byte const> message,
                                   std::size_t&               at) {
    std::string name;
    std::size_t here  = at;
    bool        moved = false;
    for(int hops = 0; here < message.size() && message[here] != std::byte{0} && hops < 8;) {
        auto const length = std::to_integer<std::size_t>(message[here]);
        if((length & 0xc0) == 0xc0) {
            if(here + 1 >= message.size()) { break; }
            if(!moved) { at = here + 2; }
            moved = true;
            here  = ((length & 0x3f) << 8) | std::to_integer<std::size_t>(message[here + 1]);
            ++hops;
            continue;
        }
        if(!name.empty()) { name += '.'; }
        for(std::size_t i = 0; i < length && here + 1 + i < message.size(); ++i) {
            name += static_cast<char>(std::to_integer<unsigned char>(message[here + 1 + i]));
        }
        here += 1 + length;
    }
    if(!moved) { at = here + 1; }
    return name;
}

[[nodiscard]] ReadMessage readMessage(std::span<std::byte const> message) {
    ReadMessage read{};
    if(message.size() < 12) { return read; }
    read.response        = (loadBigEndian<std::uint16_t>(message, 2) & 0x8000) != 0;
    auto const questions = loadBigEndian<std::uint16_t>(message, 4);
    auto const answers   = loadBigEndian<std::uint16_t>(message, 6);
    auto const authority = loadBigEndian<std::uint16_t>(message, 8);
    auto const extra     = loadBigEndian<std::uint16_t>(message, 10);
    read.id              = loadBigEndian<std::uint16_t>(message, 0);
    read.raw.assign(message.begin(), message.end());
    std::size_t at = 12;
    for(std::uint16_t i = 0; i < questions && at + 4 <= message.size(); ++i) {
        read.question = readName(message, at);
        if(at + 4 > message.size()) { return read; }
        read.questionType  = loadBigEndian<std::uint16_t>(message, at);
        read.questionClass = loadBigEndian<std::uint16_t>(message, at + 2);
        at += 4;
    }
    auto const records = [&](std::uint16_t count) {
        std::vector<ReadRecord> all;
        for(std::uint16_t i = 0; i < count && at < message.size(); ++i) {
            ReadRecord record{};
            record.owner = readName(message, at);
            if(at + 10 > message.size()) { break; }
            record.type       = loadBigEndian<std::uint16_t>(message, at);
            record.klass      = loadBigEndian<std::uint16_t>(message, at + 2);
            record.ttl        = loadBigEndian<std::uint32_t>(message, at + 4);
            auto const length = loadBigEndian<std::uint16_t>(message, at + 8);
            at += 10;
            if(at + length > message.size()) { break; }
            record.dataAt = at;
            record.data.assign(message.begin() + static_cast<long>(at),
                               message.begin() + static_cast<long>(at + length));
            at += length;
            all.push_back(record);
        }
        return all;
    };
    read.answers    = records(answers);
    read.authority  = records(authority);
    read.additional = records(extra);
    read.complete   = read.answers.size() == answers && read.authority.size() == authority
                   && read.additional.size() == extra && at == message.size();
    return read;
}

// Another host's answer for `name`: one address record.
[[nodiscard]] std::vector<std::byte> answerFor(std::string_view name,
                                               Ipv4Address      address) {
    return answer(name,
                  std::to_integer<std::uint8_t>(address.octets[0]),
                  std::to_integer<std::uint8_t>(address.octets[1]),
                  std::to_integer<std::uint8_t>(address.octets[2]),
                  std::to_integer<std::uint8_t>(address.octets[3]));
}

// Another host's probe for `name` (section 8.2): the question, type ANY, and in the Authority Section the address
// record it would use.
[[nodiscard]] std::vector<std::byte> probeFor(std::string_view name,
                                              Ipv4Address      address) {
    std::vector<std::byte> m;
    put16(m, 0);
    put16(m, 0);   // a query
    put16(m, 1);   // one question
    put16(m, 0);
    put16(m, 1);   // one record in the Authority Section
    put16(m, 0);
    putName(m, name);
    put16(m, 255);      // ANY
    put16(m, 0x8001);   // IN, and a unicast answer wanted
    putName(m, name);
    put16(m, 1);   // A
    put16(m, 1);   // IN
    put32(m, 120);
    put16(m, 4);
    m.insert(m.end(), address.octets.begin(), address.octets.end());
    return m;
}

struct ClockAtZero {
    ClockAtZero() { FuzzClock::reset(); }
};

struct Responding {
    ClockAtZero                                                    zero{};
    NetFuzz::NullLink                                              link{};
    MdnsResponder<NetFuzz::NullLink::Stack, FuzzClock, FuzzTraits> mdns{link.stack};
    // The datagrams to port 5353 the responder sent over IPv4, and over IPv6 (RFC 6762 section 20: two zones).
    std::vector<ReadMessage> sent{};
    std::vector<ReadMessage> sent6{};
    std::size_t              seen{0};

    Ipv4Address const peer{"192.0.2.60"};
    Ipv4Address const group{"224.0.0.251"};
    MacAddress const  groupMac{"01:00:5e:00:00:fb"};
    Ipv6Address const group6{"ff02::fb"};

    // Started with the link's IPv4 address (192.0.2.50/24) and its IPv6 link-local one, or without either.
    explicit Responding(bool withIpv4      = true,
                        bool withLinkLocal = true) {
        link.keepFrames = true;
        if(!withIpv4) {
            link.stack.host.ip     = Ipv4Address{};
            link.stack.host.subnet = SubnetMask{};
        }
        if(!withLinkLocal) { link.stack.host.v6LinkLocal = Ipv6Address{}; }
        (void)mdns.start("node");
    }

    // What the responder sent since the last look: the datagrams to port 5353, read. IPv4 (RFC 791 section 3.1:
    // protocol at octet 9, the addresses at 12 and 16) into `sent`; IPv6 with UDP as the next header (RFC 8200
    // section 3: next header at octet 6, hop limit at 7, the addresses at 8 and 24, forty octets) into `sent6`.
    void collect() {
        for(; seen < link.frames.size(); ++seen) {
            auto const frame = std::span<std::byte const>{link.frames[seen]};
            auto const at    = std::chrono::duration_cast<std::chrono::milliseconds>(
              FuzzClock::now().time_since_epoch());
            if(frame.size() >= 14 + 20 + 8 + 12 && loadBigEndian<std::uint16_t>(frame, 12) == 0x0800
               && frame[14 + 9] == std::byte{17}
               && loadBigEndian<std::uint16_t>(frame, 14 + 20 + 2) == 5353)
            {
                auto read = readMessage(frame.subspan(14 + 20 + 8));
                read.at   = at;
                read.from = IpAddr{Ipv4Address{frame.subspan(14 + 12).first<4>()}};
                read.to   = IpAddr{Ipv4Address{frame.subspan(14 + 16).first<4>()}};
                sent.push_back(read);
            }
            // Every datagram from port 5353 - a legacy querier's answer goes to the querier's port (section 6.7).
            if(frame.size() >= 14 + 40 + 8 + 12 && loadBigEndian<std::uint16_t>(frame, 12) == 0x86dd
               && frame[14 + 6] == std::byte{17}
               && loadBigEndian<std::uint16_t>(frame, 14 + 40) == 5353)
            {
                auto read     = readMessage(frame.subspan(14 + 40 + 8));
                read.at       = at;
                read.hopLimit = std::to_integer<std::uint8_t>(frame[14 + 7]);
                read.dstPort  = loadBigEndian<std::uint16_t>(frame, 14 + 40 + 2);
                Ipv6Address from{};
                Ipv6Address to{};
                std::ranges::copy(frame.subspan(14 + 8, 16), from.bytes.begin());
                std::ranges::copy(frame.subspan(14 + 24, 16), to.bytes.begin());
                read.from = IpAddr{from};
                read.to   = IpAddr{to};
                sent6.push_back(read);
            }
        }
    }

    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= std::chrono::milliseconds{10}) {
            FuzzClock::advance(std::chrono::milliseconds{10});
            mdns.service(NetFuzz::tick());
            collect();
        }
    }

    // Until `count` messages of a kind have been sent (probes: queries; or responses), or two seconds are over.
    void runUntil(std::size_t count,
                  bool        responses) {
        for(int i = 0; i < 200 && this->count(responses) < count; ++i) {
            run(std::chrono::milliseconds{10});
        }
    }

    [[nodiscard]] std::size_t count(bool responses) const {
        return static_cast<std::size_t>(std::ranges::count_if(sent, [&](ReadMessage const& m) {
            return m.response == responses;
        }));
    }

    void receive(std::vector<std::byte> const& message) {
        auto frame = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{message});
        link.receive(std::span<std::byte>{frame});
        mdns.service(NetFuzz::tick());
        collect();
    }

    // The same from `source` to `destination` - an address of ours, or the group.
    void receiveFrom(Ipv4Address                   source,
                     Ipv4Address                   destination,
                     std::vector<std::byte> const& message,
                     std::uint16_t                 sourcePort = 5353) {
        auto frame = mdnsFrame(destination == group ? groupMac : link.stack.host.mac,
                               source,
                               destination,
                               std::span<std::byte const>{message},
                               sourcePort);
        link.receive(std::span<std::byte>{frame});
        mdns.service(NetFuzz::tick());
        collect();
    }

    // Over IPv6: Ethernet + IPv6 (hop limit 255) + UDP with its checksum, which IPv6 makes mandatory.
    void receiveFromV6(Ipv6Address                   source,
                       Ipv6Address                   destination,
                       std::vector<std::byte> const& message,
                       std::uint16_t                 sourcePort = 5353) {
        std::vector<std::byte> udp(8 + message.size(), std::byte{0});
        storeBigEndian<std::uint16_t>(udp, 0, sourcePort);
        storeBigEndian<std::uint16_t>(udp, 2, 5353);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
        std::ranges::copy(message, udp.begin() + 8);
        storeBigEndian<std::uint16_t>(udp, 6, l4ChecksumV6(source, destination, 17, udp));

        std::vector<std::byte> frame(14 + 40 + udp.size(), std::byte{0});
        // RFC 2464 section 7: a group's hardware address is 33:33 and the group's last four octets.
        MacAddress to = link.stack.host.mac;
        if(destination.isMulticast()) {
            to = MacAddress{"33:33:00:00:00:00"};
            std::ranges::copy(std::span{destination.bytes}.subspan(12), to.octets.begin() + 2);
        }
        (void)EthHeader::write(std::span<std::byte>{frame},
                               to,
                               MacAddress{"02:00:00:00:00:02"},
                               EtherType::ipv6);
        frame[14] = std::byte{0x60};
        storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(udp.size()));
        frame[14 + 6] = std::byte{17};
        frame[14 + 7] = std::byte{255};
        std::ranges::copy(source.bytes, frame.begin() + 14 + 8);
        std::ranges::copy(destination.bytes, frame.begin() + 14 + 24);
        std::ranges::copy(udp, frame.begin() + 14 + 40);
        link.receive(std::span<std::byte>{frame});
        mdns.service(NetFuzz::tick());
        collect();
    }

    // A counter by its name, so that this test also builds against a stack without it (-1 then).
    [[nodiscard]] long counter(std::string_view name) const {
        long value = -1;
        link.stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
            if(n == name) { value = static_cast<long>(v); }
        });
        return value;
    }

    [[nodiscard]] bool renamed() const { return !(mdns.name() == DnsName::fromText("node.local")); }
};

// RFC 6762 section 8.1: "it MUST send a Multicast DNS query asking for those resource records, to see if any of
// them are already in use ... query type 'ANY' (255) ... 250 ms after the first query, the host should send a
// second; then, 250 ms after that, a third. If, by 250 ms after the third probe, no conflicting Multicast DNS
// responses have been received, the host may move to the next step, announcing." Section 8.2: the Authority
// Section holds "the record or records with the rdata that it would be proposing to use".
//
// The responder announced its name with its first pass, having asked nobody.
void testAStartIsThreeProbesAndThenTheAnnouncement() {
    std::printf("probing\n");
    Responding r;
    check(!r.mdns.established(), "a responder that has just started does not have its name yet");
    r.run(std::chrono::milliseconds{100});
    // Somebody asks for the name meanwhile: it is not ours to answer for.
    r.receive(query("node.local"));
    r.run(std::chrono::milliseconds{1200});
    check(r.sent.size() >= 4 && !r.sent[0].response && !r.sent[1].response && !r.sent[2].response
            && r.sent[3].response,
          "three queries go out, and then the first response: the announcement");
    if(r.sent.size() < 4) { return; }
    auto const& probe = r.sent[0];
    check(probe.question == "node.local" && probe.questionType == 255,
          "a probe asks for the name, with query type ANY");
    check(probe.questionClass == 0x8001,
          "in class IN, with the bit that asks for a unicast answer");
    Ipv4Address const ours{"192.0.2.50"};
    // Section 8.2: "the Authority Section must contain *all* the records and proposed rdata being probed for
    // uniqueness" - the A record and the AAAA RRSet, here the link-local address alone.
    Ipv6Address const linkLocal = linkLocalFromMac(r.link.stack.host.mac);
    check(probe.answers.empty() && probe.authority.size() == 2
            && probe.authority[0].owner == "node.local" && probe.authority[0].type == 1
            && probe.authority[0].klass == 1
            && std::ranges::equal(probe.authority[0].data, ours.octets)
            && probe.authority[1].owner == "node.local" && probe.authority[1].type == 28
            && probe.authority[1].klass == 1
            && std::ranges::equal(probe.authority[1].data, linkLocal.bytes),
          "and proposes our address records in its Authority Section, without the cache-flush bit");
    check(r.sent[0].at <= std::chrono::milliseconds{260},
          "the first within the 250 ms of the random delay");
    check(r.sent[1].at - r.sent[0].at == std::chrono::milliseconds{250}
            && r.sent[2].at - r.sent[1].at == std::chrono::milliseconds{250},
          "the second 250 ms after the first, the third 250 ms after the second");
    check(r.sent[3].at - r.sent[2].at == std::chrono::milliseconds{250} && r.mdns.established(),
          "250 ms after the third the name is ours, and announced");
    // Section 6.2: the announcement is a response with our address records, "all addresses that are valid on the
    // interface" - the A record and the link-local AAAA one.
    check(r.sent[3].answers.size() == 2 && r.sent[3].answers[0].type == 1
            && r.sent[3].answers[1].type == 28
            && std::ranges::all_of(r.sent[3].answers,
                                   [](ReadRecord const& record) {
                                       return record.owner == "node.local"
                                           && (record.klass & 0x8000) != 0;
                                   }),
          "the announcement has the A and the AAAA record, with the cache-flush bit");
    check(r.link.stack.host.stats.mdnsConflicts == 0 && r.link.stack.host.stats.mdnsRenames == 0,
          "nothing was contested");
}

// Section 10.1 has a responder say goodbye for the records it gives up. A name it was still asking for was never
// announced: there is nothing to take back, and a goodbye for it would flush the record of whoever has the name.
void testAResponderStoppedWhileItAsksSaysNothing() {
    std::printf("probing: stopped meanwhile\n");
    Responding r;
    r.runUntil(1, /*responses=*/false);
    r.mdns.stop();
    r.collect();
    check(r.count(/*responses=*/true) == 0 && !r.mdns.started(),
          "a responder stopped while it asks for its name sends no goodbye for it");
}

// Section 8.1: "if any conflicting Multicast DNS response is received, then the probing host MUST defer to the
// existing host, and SHOULD choose new names ... any answer containing a record with that name, of any type, MUST
// be considered a conflicting response". And: "Apparently conflicting Multicast DNS responses received *before*
// the first probe packet is sent MUST be silently ignored".
void testAnAnswerDuringProbingMeansAnotherName() {
    std::printf("probing: the name is taken\n");
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receive(answerFor("node.local", r.peer));
        check(r.mdns.name() == DnsName::fromText("node-2.local") && !r.mdns.established(),
              "an answer for the name while it is asked for: the next name is asked for instead");
        check(r.mdns.conflictDetected() && r.link.stack.host.stats.mdnsConflicts == 1
                && r.link.stack.host.stats.mdnsRenames == 1,
              "which is said and counted");
        auto const before = r.sent.size();
        r.run(std::chrono::milliseconds{1300});
        bool forTheNewName = r.sent.size() >= before + 4;
        for(std::size_t i = before; forTheNewName && i < before + 3; ++i) {
            forTheNewName = !r.sent[i].response && r.sent[i].question == "node-2.local";
        }
        check(forTheNewName && r.sent[before + 3].response
                && r.sent[before + 3].answers[0].owner == "node-2.local" && r.mdns.established(),
              "three probes for the new name, and then it is announced");
    }
    {
        Responding r;
        // Before its first pass: nothing has been asked yet.
        auto frame = mdnsFrame(r.groupMac, r.peer, r.group, answerFor("node.local", r.peer));
        r.link.receive(std::span<std::byte>{frame});
        r.run(std::chrono::milliseconds{1300});
        check(r.mdns.name() == DnsName::fromText("node.local") && r.mdns.established()
                && r.link.stack.host.stats.mdnsRenames == 0,
              "an answer from before the first probe is not an objection to it");
    }
}

// Section 8.2: "The two records are compared and the lexicographically later data wins. This means that if the
// host finds that its own data is lexicographically later, it simply ignores the other host's probe. If the host
// finds that its own data is lexicographically earlier, then it defers to the winning host by waiting one second,
// and then begins probing for this record again." Our address is 192.0.2.50.
void testASimultaneousProbeIsATieItsDataBreaks() {
    std::printf("probing: a tie\n");
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        auto const before = r.sent.size();
        auto const at     = FuzzClock::now();
        r.receive(probeFor("node.local", Ipv4Address{"192.0.2.60"}));
        r.run(std::chrono::milliseconds{990});
        check(r.sent.size() == before && r.mdns.name() == DnsName::fromText("node.local"),
              "another host's probe with later data: for a second nothing more is asked, and the "
              "name is kept");
        r.run(std::chrono::milliseconds{1300});
        check(
          r.sent.size() >= before + 4 && !r.sent[before].response
            && r.sent[before].at
                   - std::chrono::duration_cast<std::chrono::milliseconds>(at.time_since_epoch())
                 >= std::chrono::milliseconds{1000}
            && r.mdns.established() && r.link.stack.host.stats.mdnsRenames == 0,
          "then the probing starts again, from the first probe, and - nobody answering - ends with "
          "the name");
    }
    for(bool const same : {false, true}) {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receive(probeFor("node.local", Ipv4Address{same ? "192.0.2.50" : "192.0.2.10"}));
        r.run(std::chrono::milliseconds{800});
        check(
          r.mdns.established() && r.count(/*responses=*/false) == 3
            && r.mdns.name() == DnsName::fromText("node.local"),
          same
            ? "another host's probe with our A record alone: ours, the AAAA record beside it, win "
              "(section 8.2.1: the list with records remaining)"
            : "another host's probe with earlier data: ours go on as if there were none");
    }
}

// Section 9: "A conflict occurs when a Multicast DNS responder has a unique record for which it is currently
// authoritative, and it receives a Multicast DNS response message containing a record with the same name, rrtype
// and rrclass, but inconsistent rdata ... resource records with identical rdata are never considered
// inconsistent ... the Multicast DNS responder MUST immediately reset its conflicted unique record to probing
// state".
void testAConflictLaterGoesBackToProbing() {
    std::printf("a conflict after the start\n");
    {
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        check(r.mdns.established(), "precondition: the name is ours");
        auto const before = r.sent.size();
        r.receive(answerFor("node.local", Ipv4Address{"192.0.2.50"}));
        r.run(std::chrono::milliseconds{1300});
        check(r.sent.size() == before && r.mdns.established() && !r.mdns.conflictDetected(),
              "the same record from another host - a proxy, an echo - is no conflict");
        r.receive(answerFor("node.local", r.peer));
        check(!r.mdns.established() && r.mdns.conflictDetected()
                && r.mdns.name() == DnsName::fromText("node.local"),
              "the name with another address: back to asking for it - the same name, the probing "
              "decides");
        // The other host has it: it answers our probe.
        r.runUntil(r.count(false) + 1, /*responses=*/false);
        r.receive(answerFor("node.local", r.peer));
        r.run(std::chrono::milliseconds{1300});
        check(r.mdns.name() == DnsName::fromText("node-2.local") && r.mdns.established(),
              "and when the other host defends it, the next name is taken");
    }
}

// Section 8.1: "If fifteen conflicts occur within any ten-second period, then the host MUST wait at least five
// seconds before each successive additional probe attempt."
void testFifteenConflictsInTenSecondsSlowTheProbing() {
    std::printf("probing: a storm of conflicts\n");
    Responding                r;
    std::chrono::milliseconds lastConflict{};
    std::chrono::milliseconds longestEarlyGap{};
    for(int conflict = 1; conflict <= 15; ++conflict) {
        auto const probes = r.count(false);
        r.runUntil(probes + 1, /*responses=*/false);
        auto const probeAt = r.sent.back().at;
        if(conflict > 1) { longestEarlyGap = std::max(longestEarlyGap, probeAt - lastConflict); }
        // Whatever name is asked for, somebody has it.
        r.receive(answerFor(r.sent.back().question, r.peer));
        lastConflict = std::chrono::duration_cast<std::chrono::milliseconds>(
          FuzzClock::now().time_since_epoch());
    }
    check(r.link.stack.host.stats.mdnsConflicts == 15
            && longestEarlyGap <= std::chrono::milliseconds{260}
            && lastConflict < std::chrono::milliseconds{10'000},
          "fourteen names lost one after the other: each next one is asked for within the random "
          "delay");
    auto const probes = r.count(false);
    r.run(std::chrono::milliseconds{4900});
    check(r.count(false) == probes,
          "after the fifteenth conflict in ten seconds nothing is asked for five seconds");
    r.run(std::chrono::milliseconds{200});
    check(r.count(false) == probes + 1 && r.sent.back().question == "node-16.local",
          "and then the sixteenth name is asked for");
}

// ---- what comes from off the link (RFC 6762 sections 5.5 and 11) ---------------------------------------------

Ipv4Address const ourAddress{"192.0.2.50"};
Ipv4Address const offLink{"198.51.100.7"};   // outside 192.0.2.0/24, ours
char const* const offLinkIgnored = "mdns_off_link_ignored";

// Section 11: "A host sending Multicast DNS queries to a link-local destination address (including the 224.0.0.251
// and FF02::FB link-local multicast addresses) MUST only accept responses to that query that originate from the
// local link, and silently discard any other response packets. Without this check, it could be possible for remote
// rogue hosts to send spoof answer packets (perhaps unicast to the victim host)". The test: "All responses received
// with a destination address in the IP header that is the mDNS IPv4 link-local multicast address 224.0.0.251 or the
// mDNS IPv6 link-local multicast address FF02::FB are necessarily deemed to have originated on the local link,
// regardless of source IP address"; for one sent to a unicast address, the source must be on a local subnet - "(I &
// M) == (P & M)" for IPv4.
//
// The responder took answers from anywhere: one datagram sent to its address from any host that could route to it
// took its name.
void testAnAnswerFromOffTheLinkTakesNoName() {
    std::printf("an answer from off the link\n");
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receiveFrom(offLink, ourAddress, answerFor("node.local", offLink));
        check(!r.renamed() && r.link.stack.host.stats.mdnsConflicts == 0
                && !r.mdns.conflictDetected(),
              "an answer for the name, sent to our address from off our subnet, is no objection");
        check(r.counter(offLinkIgnored) == 1, "it is ignored, and counted as such");
        r.run(std::chrono::milliseconds{1300});
        check(r.mdns.established() && !r.renamed(), "and the name is ours on time");
    }
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receiveFrom(r.peer, ourAddress, answerFor("node.local", r.peer));
        check(r.mdns.name() == DnsName::fromText("node-2.local") && r.counter(offLinkIgnored) == 0,
              "the same answer from a source on our subnet: the next name is asked for");
    }
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receiveFrom(offLink, r.group, answerFor("node.local", offLink));
        check(r.mdns.name() == DnsName::fromText("node-2.local") && r.counter(offLinkIgnored) == 0,
              "sent to the group, an answer is from the link whatever its source");
    }
    {
        // Section 9's conflict, which sends a name that is ours back to probing.
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        r.receiveFrom(offLink, ourAddress, answerFor("node.local", offLink));
        check(r.mdns.established() && !r.mdns.conflictDetected() && r.counter(offLinkIgnored) == 1,
              "a name that is ours is not contested from off the link either");
    }
    {
        // "(one of) the address(es) configured on the interface": with none, no source is on our subnet - and with
        // no mask either, (I & M) == (P & M) would hold for every source. Sent to the limited broadcast, which the
        // IP layer takes while we have no address (one to 0.0.0.0 it does not: RFC 1122 section 3.2.1.3 (a)). The
        // name is ours first, and the answer is an AAAA record against our IPv6 address: an A record is judged only
        // while we have an IPv4 address.
        Responding        r;
        Ipv6Address const global{"2001:db8::50"};
        (void)r.link.stack.host.setStaticV6Address(global);
        r.run(std::chrono::milliseconds{3000});
        r.link.stack.host.ip         = Ipv4Address{};
        r.link.stack.host.subnet     = SubnetMask{};
        std::vector<std::byte> other = answerFor("node.local", offLink);
        storeBigEndian<std::uint16_t>(other, other.size() - 14, 28);   // AAAA
        storeBigEndian<std::uint16_t>(other, other.size() - 6, 16);
        other.resize(other.size() - 4);
        auto const elsewhere = Ipv6Address{"2001:db8::99"}.bytes;
        other.insert(other.end(), elsewhere.begin(), elsewhere.end());
        r.receiveFrom(offLink, Ipv4Address{"255.255.255.255"}, other);
        check(r.mdns.established() && !r.mdns.conflictDetected() && r.counter(offLinkIgnored) == 1,
              "without an IPv4 address of ours no IPv4 source is on our subnet");
    }
}

// RFC 1122 section 3.2.1.3 (a): 0.0.0.0 "MUST NOT be sent, except as a source address as part of an initialization
// procedure by which the host learns its own IP address". The responder starts once there is an IPv4 address
// (HostServices), so this is the address going later - a lease run out - while the name is in use: an AAAA query
// still arrives over IPv4, and an answer for the name sends it back to probing.
[[nodiscard]] std::size_t framesFromTheUnspecifiedAddress(Responding const& r) {
    return static_cast<std::size_t>(std::ranges::count_if(r.link.frames, [](auto const& frame) {
        auto const bytes = std::span<std::byte const>{frame};
        return bytes.size() >= 14 + 20 && loadBigEndian<std::uint16_t>(bytes, 12) == 0x0800
            && loadBigEndian<std::uint32_t>(bytes, 14 + 12) == 0;
    }));
}

void testWithoutAnIpv4AddressNothingLeavesFromTheUnspecifiedAddress() {
    Responding r;
    (void)r.link.stack.host.setStaticV6Address(Ipv6Address{"2001:db8::50"});
    r.run(std::chrono::milliseconds{3000});
    check(r.mdns.established(), "precondition: the name is in use");
    r.link.stack.host.ip     = Ipv4Address{};
    r.link.stack.host.subnet = SubnetMask{};
    r.receive(query("node.local", 28));
    r.run(std::chrono::milliseconds{1000});
    check(framesFromTheUnspecifiedAddress(r) == 0,
          "an AAAA query after the IPv4 address went: no answer from 0.0.0.0");
    // Our AAAA name claimed with other data: the A record is not judged without an IPv4 address.
    std::vector<std::byte> other = answerFor("node.local", r.peer);
    storeBigEndian<std::uint16_t>(other, other.size() - 14, 28);
    storeBigEndian<std::uint16_t>(other, other.size() - 6, 16);
    other.resize(other.size() - 4);
    auto const elsewhere = Ipv6Address{"2001:db8::99"}.bytes;
    other.insert(other.end(), elsewhere.begin(), elsewhere.end());
    r.receive(other);
    check(r.mdns.conflictDetected(), "precondition: the AAAA answer is a conflict");
    r.run(std::chrono::milliseconds{3000});
    check(framesFromTheUnspecifiedAddress(r) == 0, "nor a probe after a conflict");
}

// What may still go: a query sent to us directly over IPv6 is answered to its source (section 5.5), over IPv6.
void testWithoutAnIpv4AddressADirectQueryOverIpv6IsAnswered() {
    Responding        r;
    Ipv6Address const global{"2001:db8::50"};
    Ipv6Address const querier{"fe80::60"};
    (void)r.link.stack.host.setStaticV6Address(global);
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.host.ip     = Ipv4Address{};
    r.link.stack.host.subnet = SubnetMask{};
    std::size_t const before = r.link.frames.size();
    r.receiveFromV6(querier, global, query("node.local", 28));
    r.run(std::chrono::milliseconds{200});
    // The answer to fe80::60, or - its link address not known yet - the Neighbor Solicitation the answer waits on.
    std::size_t toTheQuerier = 0;
    for(std::size_t i = before; i < r.link.frames.size(); ++i) {
        auto const bytes = std::span<std::byte const>{r.link.frames[i]};
        if(bytes.size() < 14 + 40 + 24 || loadBigEndian<std::uint16_t>(bytes, 12) != 0x86dd) {
            continue;
        }
        bool const udpToIt
          = bytes[14 + 6] == std::byte{17}
         && std::ranges::equal(bytes.subspan(14 + 24, 16), std::span{querier.bytes});
        bool const askedFor
          = bytes[14 + 6] == std::byte{58} && bytes[14 + 40] == std::byte{135}
         && std::ranges::equal(bytes.subspan(14 + 40 + 8, 16), std::span{querier.bytes});
        if(udpToIt || askedFor) { ++toTheQuerier; }
    }
    check(toTheQuerier >= 1, "a direct AAAA query over IPv6 is answered to its source");
    check(framesFromTheUnspecifiedAddress(r) == 0, "and nothing leaves from 0.0.0.0");
}

// Section 11 for IPv6: "An IPv6 source address is determined to be on the local link if, for any of the on-link IPv6
// prefixes on the interface receiving the packet (learned via IPv6 router advertisements or otherwise configured on
// the host), the first 'n' bits of the IPv6 source address match the first 'n' bits of the prefix address".
void testAnAnswerFromOffTheLinkTakesNoNameOverIpv6() {
    std::printf("an answer from off the link, over IPv6\n");
    Ipv6Address const prefix{"2001:db8::"};
    Ipv6Address const elsewhere{"2001:db8:ffff::7"};
    for(Ipv6Address const source :
        {Ipv6Address{"fe80::60"}, Ipv6Address{"2001:db8::60"}, elsewhere})
    {
        Responding r;
        r.link.stack.host.v6Prefix = prefix;   // the role's on-link prefix
        r.runUntil(1, /*responses=*/false);
        r.receiveFromV6(source,
                        linkLocalFromMac(r.link.stack.host.mac),
                        answerFor("node.local", Ipv4Address{"192.0.2.60"}));
        if(source == elsewhere) {
            check(
              !r.renamed() && r.counter(offLinkIgnored) == 1,
              "an answer from outside every on-link prefix, to our link-local address: ignored");
        } else {
            check(r.mdns.name() == DnsName::fromText("node-2.local"),
                  source.isLinkLocal()
                    ? "one from a link-local source: the next name is asked for"
                    : "one from inside the on-link prefix: the next name is asked for");
        }
    }
    {
        // An application that joins ff02::fb hears the IPv6 group: what is sent there is from the link.
        Responding        r;
        Ipv6Address const group6{"ff02::fb"};
        (void)r.link.stack.joinMulticast(IpAddr{group6});
        r.runUntil(1, /*responses=*/false);
        r.receiveFromV6(elsewhere, group6, answerFor("node.local", Ipv4Address{"192.0.2.60"}));
        check(r.mdns.name() == DnsName::fromText("node-2.local") && r.counter(offLinkIgnored) == 0,
              "sent to ff02::fb, an answer is from the link whatever its source");
    }
}

// Section 5.5: "Since it is possible for a unicast query to be received from a machine outside the local link,
// responders SHOULD check that the source address in the query packet matches the local subnet for that link (or, in
// the case of IPv6, the source address has an on-link prefix) and silently ignore the packet if not." A probe is a
// query: from off the link, one a second held our name back for ever (section 8.2's tie, lost each time).
void testAQuerySentToUsFromOffTheLinkIsIgnored() {
    std::printf("a query sent to us from off the link\n");
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receiveFrom(offLink, ourAddress, probeFor("node.local", Ipv4Address{"192.0.2.60"}));
        r.run(std::chrono::milliseconds{800});
        check(
          r.mdns.established() && r.count(/*responses=*/false) == 3 && !r.renamed(),
          "a probe with later data sent to us from off the link: ours go on as if there were none");
    }
    {
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        r.link.stack.arp.insert(r.peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
        r.link.stack.arp.insert(Ipv4Address{"192.0.2.1"},
                                MacAddress{"02:00:00:00:00:03"},
                                FuzzClock::now());
        auto const before = r.link.frames.size();
        r.receiveFrom(offLink,
                      ourAddress,
                      query("node.local", 1, 1, /*id=*/0x1234),
                      /*sourcePort=*/40123);
        check(
          r.link.frames.size() == before && r.counter(offLinkIgnored) == 1,
          "a legacy query sent to our address from off the link draws no answer, and is counted");
        r.receiveFrom(r.peer,
                      ourAddress,
                      query("node.local", 1, 1, /*id=*/0x1234),
                      /*sourcePort=*/40123);
        check(r.link.frames.size() == before + 1 && parseAnswer(r.link.frames.back()).dst == r.peer,
              "the same query from our subnet is answered, to the querier");
    }
}

// Section 11: "If a responder receives a query addressed to the mDNS IPv4 link-local multicast address 224.0.0.251,
// from a source address not apparently on the same subnet as the responder ..., then even if the query indicates that
// a unicast response is preferred ..., the responder SHOULD elect to respond by multicast anyway, since it can
// reasonably predict that a unicast response with an apparently non-local source address will probably be ignored."
void testAUnicastAnswerOffOurSubnetIsMulticastInstead() {
    std::printf("a unicast answer wanted from off our subnet\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.arp.insert(r.peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    r.link.stack.arp.insert(Ipv4Address{"192.0.2.1"},
                            MacAddress{"02:00:00:00:00:03"},
                            FuzzClock::now());
    auto const before = r.link.frames.size();
    r.receiveFrom(offLink, r.group, query("node.local", 1, 0x8001));
    check(r.link.frames.size() == before + 1 && parseAnswer(r.link.frames.back()).found
            && parseAnswer(r.link.frames.back()).dst == r.group,
          "a question wanting a unicast answer, from off our subnet to the group: answered to the "
          "group");
    r.receiveFrom(r.peer, r.group, query("node.local", 1, 0x8001));
    check(r.link.frames.size() == before + 2 && parseAnswer(r.link.frames.back()).dst == r.peer,
          "from our subnet: answered to the querier");
}

// Section 6.7: for a query from a port other than 5353 "the Multicast DNS responder MUST send a UDP response directly
// back to the querier, via unicast, to the query packet's source IP address and port". Section 11's multicast for a
// question off our subnet is for one asking for a unicast answer (section 5.4), and does not lift that MUST: a
// one-shot resolver listens on its own port and hears nothing else.
void testALegacyQueryOffOurSubnetIsStillAnsweredToTheQuerier() {
    std::printf("a legacy query from off our subnet, to the group\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.arp.insert(Ipv4Address{"192.0.2.1"},
                            MacAddress{"02:00:00:00:00:03"},
                            FuzzClock::now());
    auto const before = r.link.frames.size();
    r.receiveFrom(offLink, r.group, query("node.local", 1, 1, /*id=*/0x4321), /*sourcePort=*/40123);
    auto const sent
      = r.link.frames.size() == before + 1 ? parseAnswer(r.link.frames.back()) : Sent{};
    check(sent.found && sent.dst == offLink && sent.dstPort == 40123 && sent.id == 0x4321,
          "answered to the querier's address and port, with its ID");
}

// Section 5.5: "When a Multicast DNS responder receives a query via direct unicast, it SHOULD respond as it would for
// "QU" questions" - and section 6 names "a direct unicast query" with the unicast-response bit and the legacy query
// as the cases whose response goes unicast. A query from port 5353 to our address was answered to the group.
void testAQuerySentToUsIsAnsweredToTheQuerier() {
    std::printf("a query sent to our address\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.arp.insert(r.peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    auto const before = r.link.frames.size();
    r.receiveFrom(r.peer, ourAddress, query("node.local"));
    auto const sent
      = r.link.frames.size() == before + 1 ? parseAnswer(r.link.frames.back()) : Sent{};
    check(sent.found && sent.dst == r.peer && sent.dstPort == 5353,
          "a question without the unicast-response bit, to our address: answered to the querier");
    r.receiveFrom(r.peer, ourAddress, query("node.local"));
    check(r.link.frames.size() == before + 2 && parseAnswer(r.link.frames.back()).dst == r.peer,
          "and again at once: a unicast answer is not held back");
}

// Section 6: "The source UDP port in all Multicast DNS responses MUST be 5353 ... Multicast DNS implementations MUST
// silently ignore any Multicast DNS responses they receive where the source UDP port is not 5353."
void testAnAnswerFromAnotherPortTakesNoName() {
    std::printf("an answer from a port other than 5353\n");
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receiveFrom(r.peer, r.group, answerFor("node.local", r.peer), /*sourcePort=*/40123);
        check(!r.renamed() && r.link.stack.host.stats.mdnsConflicts == 0,
              "an answer for the name we ask for, from port 40123: no objection");
        r.run(std::chrono::milliseconds{1300});
        check(r.mdns.established() && !r.renamed(), "and the name is ours on time");
    }
    {
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        r.receiveFrom(r.peer, r.group, answerFor("node.local", r.peer), /*sourcePort=*/40123);
        check(r.mdns.established() && !r.mdns.conflictDetected(),
              "an answer with other data for a name that is ours, from port 40123: no conflict");
    }
}

// Section 6: a record is multicast at most once a second, "except in the one special case of answering probe
// queries" - "answering such probe queries to defend a unique record is a high priority and needs to be done without
// delay". The probe here is from off our subnet, so its QU question is answered by multicast (section 11), and it
// comes 300 ms after another multicast answer: held back by the one-a-second rule, it went unanswered, and the
// prober took our name.
void testAProbeIsDefendedAtOnce() {
    std::printf("a probe for our name, soon after another answer\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    auto const asked = r.link.frames.size();
    r.receive(query("node.local"));
    auto const before = r.link.frames.size();
    check(before == asked + 1 && parseAnswer(r.link.frames.back()).dst == r.group,
          "precondition: a query to the group was answered to the group");
    r.run(std::chrono::milliseconds{300});
    r.receiveFrom(offLink, r.group, probeFor("node.local", offLink));
    auto const sent
      = r.link.frames.size() == before + 1 ? parseAnswer(r.link.frames.back()) : Sent{};
    check(sent.found && sent.dst == r.group && sent.addr == ourAddress,
          "a probe from off our subnet 300 ms later: defended at once, to the group");
    // The defence was a multicast of the record like any other: the second counts from it, not from the answer
    // before it, which is 1.1 s old by now.
    r.run(std::chrono::milliseconds{800});
    r.receive(query("node.local"));
    check(r.link.frames.size() == before + 1 && r.link.stack.host.stats.mdnsAnswersLimited == 1,
          "an ordinary query 800 ms after the defence is held back");
}

// The DNS message of a frame the responder sent (UDP over IPv4), or nothing.
[[nodiscard]] std::span<std::byte const> messageOf(std::vector<std::byte> const& frame) {
    if(frame.size() < 14 + 20 + 8 + 12) { return {}; }
    return std::span<std::byte const>{frame}.subspan(14 + 20 + 8);
}

// Section 6.7: "This unicast response MUST be a conventional unicast response as would be generated by a conventional
// Unicast DNS server; for example, it MUST repeat the query ID and the question given in the query message." And RFC
// 1035 section 4.1.1 says of RD: "this bit may be set in a query and is copied into the response". The answer had no
// Question Section: a stub resolver that matches the question to the one it asked drops it.
void testALegacyAnswerRepeatsTheQuestion() {
    std::printf("a legacy answer repeats the question\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.arp.insert(r.peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    // A stub resolver's query: its ID, RD set, one question - the name in another case than ours.
    auto one = query("Node.LOCAL", 1, 1, /*id=*/0x4d2e);
    storeBigEndian<std::uint16_t>(one, 2, 0x0100);
    auto const before = r.link.frames.size();
    r.receiveFrom(r.peer, r.group, one, /*sourcePort=*/40123);
    auto const msg   = r.link.frames.size() == before + 1 ? messageOf(r.link.frames.back())
                                                          : std::span<std::byte const>{};
    auto const asked = std::span<std::byte const>{one}.subspan(12);
    check(msg.size() > one.size() && loadBigEndian<std::uint16_t>(msg, 0) == 0x4d2e
            && loadBigEndian<std::uint16_t>(msg, 2) == 0x8500,
          "the answer has the query's ID, and QR, AA and the query's RD set");
    check(msg.size() > one.size() && loadBigEndian<std::uint16_t>(msg, 4) == 1
            && std::ranges::equal(msg.subspan(12, asked.size()), asked),
          "and one question, the query's octet for octet");
    auto const sent = parseAnswer(r.link.frames.back());
    check(sent.found && sent.addr == ourAddress && sent.ttl <= 10 && (sent.klass & 0x8000) == 0,
          "behind it our address record, as a legacy querier is answered");

    // Two questions, the second's name a compression pointer to the first's (RFC 1035 section 4.1.4). Copied as
    // they came, at the same offset, the pointer still names the first.
    std::vector<std::byte> two;
    for(std::uint16_t const field : std::array<std::uint16_t, 6>{0x1234, 0x0100, 2, 0, 0, 0}) {
        put16(two, field);
    }
    putName(two, "node.local");
    put16(two, 1);
    put16(two, 1);
    two.push_back(std::byte{0xc0});
    two.push_back(std::byte{12});
    put16(two, 28);
    put16(two, 1);
    r.receiveFrom(r.peer, r.group, two, /*sourcePort=*/40123);
    auto const both       = r.link.frames.size() == before + 2 ? messageOf(r.link.frames.back())
                                                               : std::span<std::byte const>{};
    auto const askedTwice = std::span<std::byte const>{two}.subspan(12);
    check(both.size() > two.size() && loadBigEndian<std::uint16_t>(both, 4) == 2
            && std::ranges::equal(both.subspan(12, askedTwice.size()), askedTwice)
            && parseAnswer(r.link.frames.back()).addr == ourAddress,
          "two questions, one compressed: both repeated, and the record behind them reads");

    // Five questions, four of them of 255 octets: written in the packet that is sent, all of them are repeated.
    std::vector<std::byte> many;
    for(std::uint16_t const field : std::array<std::uint16_t, 6>{0x5678, 0x0100, 5, 0, 0, 0}) {
        put16(many, field);
    }
    putName(many, "node.local");
    put16(many, 1);
    put16(many, 1);
    std::string const label(60, 'x');
    for(char const last : {'a', 'b', 'c', 'd'}) {
        putName(many, std::format("{0}.{0}.{0}.{1}{2}.local", label, label.substr(1), last));
        put16(many, 1);
        put16(many, 1);
    }
    r.receiveFrom(r.peer, r.group, many, /*sourcePort=*/40123);
    auto const all = r.link.frames.size() == before + 3 ? messageOf(r.link.frames.back())
                                                        : std::span<std::byte const>{};
    check(many.size() == 12 + 16 + 4 * 255 && all.size() > many.size()
            && std::ranges::equal(all.subspan(12, many.size() - 12),
                                  std::span<std::byte const>{many}.subspan(12)),
          "five questions, four of the longest name: all repeated");

    // Section 6: "Multicast DNS responses MUST NOT contain any questions in the Question Section."
    r.receive(query("node.local"));
    auto const multicast = r.link.frames.size() == before + 4 ? messageOf(r.link.frames.back())
                                                              : std::span<std::byte const>{};
    check(multicast.size() >= 12 && loadBigEndian<std::uint16_t>(multicast, 4) == 0
            && loadBigEndian<std::uint16_t>(multicast, 2) == 0x8400
            && parseAnswer(r.link.frames.back()).dst == r.group,
          "an answer to the group repeats nothing");
}

// Section 6: "A Multicast DNS querier MUST only accept unicast responses if they answer a recently sent query (e.g.,
// sent within the last two seconds) that explicitly requested unicast responses. A Multicast DNS querier MUST silently
// ignore all other unicast responses." The probes are the queries that ask for unicast answers (section 8.1), and the
// only ones the responder sends. A unicast answer with other data took our name back to probing at any time - from any
// host of our subnet, and seen by no other.
struct NoProbeSizing : NetFuzz::FuzzSizing {
    static constexpr ServiceSizing services{.mdnsProbe = false, .txStagingFrames = 4};
};

using NoProbeTraits = ResolvedTraits<NoProbeSizing>;

void testAUnicastAnswerIsTakenOnlySoonAfterAProbe() {
    std::printf("a unicast answer long after the last probe\n");
    for(auto const after : {std::chrono::milliseconds{1990}, std::chrono::milliseconds{2000}}) {
        for(bool const toTheGroup : {false, true}) {
            Responding r;
            r.runUntil(3, /*responses=*/false);
            r.run(after);   // after the third probe
            r.receiveFrom(r.peer,
                          toTheGroup ? r.group : ourAddress,
                          answerFor("node.local", r.peer));
            if(toTheGroup) {
                check(r.mdns.conflictDetected() && !r.mdns.established(),
                      after.count() == 1990
                        ? "an answer to the group 1.99 s after the last probe: a conflict"
                        : "an answer to the group 2 s after the last probe: a conflict");
            } else if(after.count() == 1990) {
                check(r.mdns.conflictDetected() && !r.mdns.established(),
                      "a unicast answer 1.99 s after the last probe: a conflict");
            } else {
                check(!r.mdns.conflictDetected() && r.mdns.established() && !r.renamed(),
                      "a unicast answer 2 s after the last probe: ignored");
            }
        }
    }
}

// The same without probing: nothing asks for a unicast answer, so none is taken - not even in the clock's first
// seconds, where the time of a probe never sent would lie.
void testWithoutProbingNoUnicastAnswerIsTaken() {
    std::printf("a unicast answer to a responder that does not probe\n");
    for(bool const toTheGroup : {false, true}) {
        FuzzClock::reset();
        NetFuzz::NullLink                                                 link{};
        MdnsResponder<NetFuzz::NullLink::Stack, FuzzClock, NoProbeTraits> mdns{link.stack};
        (void)mdns.start("node");
        FuzzClock::advance(std::chrono::milliseconds{10});
        mdns.service(NetFuzz::tick());
        auto frame = mdnsFrame(toTheGroup ? MacAddress{"01:00:5e:00:00:fb"} : link.stack.host.mac,
                               Ipv4Address{"192.0.2.60"},
                               toTheGroup ? Ipv4Address{"224.0.0.251"} : ourAddress,
                               answerFor("node.local", Ipv4Address{"192.0.2.60"}));
        link.receive(std::span<std::byte>{frame});
        mdns.service(NetFuzz::tick());
        check(mdns.conflictDetected() == toTheGroup,
              toTheGroup ? "an answer with other data to the group: a conflict"
                         : "the same answer sent to our address: ignored");
    }
}

// Our own multicast, echoed back ("some Ethernet switches and some 802.11 base stations", section 8.2), is no
// objection - and never reaches the responder: the IP layer drops what comes from our address. Without an IPv4 address
// nothing of ours leaves over IPv4, and a datagram from 0.0.0.0 is another host's, one that has no address either. The
// responder's own check for an echo took it for ours, so such a host claimed our name unnoticed.
void testAHostWithoutAnAddressIsNotUs() {
    std::printf("a response from 0.0.0.0 while we have no IPv4 address\n");
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receiveFrom(ourAddress, r.group, answerFor("node.local", r.peer));
        check(!r.renamed() && !r.mdns.conflictDetected()
                && r.counter("frames_dropped_martian") == 1,
              "an answer for the name from our own address, while we ask for it: dropped by IP, as "
              "our echo");
    }
    Responding r;
    (void)r.link.stack.host.setStaticV6Address(Ipv6Address{"2001:db8::50"});
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.host.ip         = Ipv4Address{};
    r.link.stack.host.subnet     = SubnetMask{};
    std::vector<std::byte> other = answerFor("node.local", r.peer);
    storeBigEndian<std::uint16_t>(other, other.size() - 14, 28);   // AAAA
    storeBigEndian<std::uint16_t>(other, other.size() - 6, 16);
    other.resize(other.size() - 4);
    auto const elsewhere = Ipv6Address{"2001:db8::99"}.bytes;
    other.insert(other.end(), elsewhere.begin(), elsewhere.end());
    r.receiveFrom(Ipv4Address{}, r.group, other);
    check(r.mdns.conflictDetected() && !r.mdns.established(),
          "an AAAA record of our name with other data from 0.0.0.0: a conflict");
}

// Section 8.1: before a name is used the host "MUST send a Multicast DNS query asking for those resource records".
// Without an IPv4 address and without the link-local one nothing is sent - not from 0.0.0.0 (RFC 1122 section
// 3.2.1.3 (a)), not from :: (RFC 4291 section 2.5.2) - and three probes that never left made the name ours, asked of
// nobody. A global IPv6 address is no source for ff02::fb (Host::sourceFor, RFC 6724 rule 2).
void testWithoutAnAddressTheNameIsNotTakenUnasked() {
    std::printf("probing without an address to send from\n");
    Responding r;
    (void)r.link.stack.host.setStaticV6Address(Ipv6Address{"2001:db8::50"});
    r.run(std::chrono::milliseconds{3000});
    auto const address            = r.link.stack.host.ip;
    auto const mask               = r.link.stack.host.subnet;
    r.link.stack.host.ip          = Ipv4Address{};
    r.link.stack.host.subnet      = SubnetMask{};
    r.link.stack.host.v6LinkLocal = Ipv6Address{};
    std::vector<std::byte> other  = answerFor("node.local", r.peer);
    storeBigEndian<std::uint16_t>(other, other.size() - 14, 28);   // AAAA
    storeBigEndian<std::uint16_t>(other, other.size() - 6, 16);
    other.resize(other.size() - 4);
    auto const elsewhere = Ipv6Address{"2001:db8::99"}.bytes;
    other.insert(other.end(), elsewhere.begin(), elsewhere.end());
    r.receive(other);
    check(r.mdns.conflictDetected() && !r.mdns.established(),
          "precondition: a conflict sends the name back to probing");
    r.run(std::chrono::milliseconds{3000});
    check(!r.mdns.established(), "without an address to send from it stays asked for, not taken");
    r.link.stack.host.ip     = address;
    r.link.stack.host.subnet = mask;
    auto const probes        = r.count(/*responses=*/false);
    r.run(std::chrono::milliseconds{1300});
    check(r.mdns.established() && r.count(/*responses=*/false) == probes + 3,
          "with the address back: three probes, and then the name is ours");
}

// A query in a zone the host has no address for (section 20) - another host asks on the segment, whatever we have - is
// not answered. The IP layers refuse an answer without a source and count it (ip_no_source): the responder hands them
// none, a query is no send of ours that failed.
void testAQueryInAZoneWithoutAnAddressDrawsNoAnswer() {
    std::printf("a query in a zone without an address of ours\n");
    for(bool const ipv6 : {false, true}) {
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        auto const ask = [&](bool overV6) {
            auto const question = query("node.local", /*ANY*/ 255);
            if(overV6) {
                r.receiveFromV6(Ipv6Address{"fe80::99"}, r.group6, question);
            } else {
                r.receive(question);
            }
        };
        if(ipv6) {
            r.link.stack.host.v6LinkLocal = Ipv6Address{};
        } else {
            r.link.stack.host.ip     = Ipv4Address{};
            r.link.stack.host.subnet = SubnetMask{};
        }
        r.run(std::chrono::milliseconds{
          3000});   // the change announced in the zone that is left (section 8.4)
        auto const refused = r.counter("ip_no_source");
        auto const frames  = r.link.frames.size();
        ask(ipv6);
        std::string const zone = ipv6 ? "over IPv6" : "over IPv4";
        check(r.link.frames.size() == frames && r.counter("ip_no_source") == refused,
              (zone + ": no answer, and none handed to IP for it to refuse").c_str());
        ask(!ipv6);
        check(r.link.frames.size() == frames + 1,
              (zone + ": the other zone's query is answered").c_str());
    }
}

// Section 18.3: "Multicast DNS messages received with an OPCODE other than zero MUST be silently ignored"; section
// 18.11: "Multicast DNS messages received with non-zero Response Codes MUST be silently ignored." An UPDATE for our
// name was answered, and a response with an error code was a conflict.
void testAnOpcodeOrAResponseCodeMeansSilence() {
    std::printf("an OPCODE or a response code other than zero\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.arp.insert(r.peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    // Questions that want a unicast answer, from our subnet: nothing holds one answer back after another.
    auto const ask = [&](std::uint16_t flags) {
        auto question = query("node.local", 1, 0x8001);
        storeBigEndian<std::uint16_t>(question, 2, flags);
        auto const before = r.link.frames.size();
        r.receiveFrom(r.peer, r.group, question);
        return r.link.frames.size() - before;
    };
    check(ask(0x0000) == 1, "precondition: the question is answered");
    check(ask(0x2800) == 0, "with OPCODE 5 (UPDATE) it is not");
    check(ask(0x0004) == 0, "nor with a response code of 4");
    auto other = answerFor("node.local", r.peer);
    storeBigEndian<std::uint16_t>(other, 2, 0x8402);
    r.receive(other);
    check(!r.mdns.conflictDetected(),
          "an answer with other data and a response code of 2: no conflict");
    storeBigEndian<std::uint16_t>(other, 2, 0x8400);
    r.receive(other);
    check(r.mdns.conflictDetected(), "the same answer without it: a conflict");
}

// Section 6: "the record rrclass must match the question qclass unless the qclass is "ANY" (255) ... should client
// software use classes other than 1, the matching rules described above MUST be used"; section 6.5: answered with
// "*ALL* of its records that match the query". A question in class ANY went unanswered.
void testAQuestionInClassAnyIsAnswered() {
    std::printf("a question in class ANY\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.arp.insert(r.peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    auto const before = r.link.frames.size();
    r.receiveFrom(r.peer, r.group, query("node.local", 1, 0x80ff));
    auto const sent
      = r.link.frames.size() == before + 1 ? parseAnswer(r.link.frames.back()) : Sent{};
    check(sent.found && sent.addr == ourAddress && sent.klass == 0x8001,
          "class ANY: answered with our address record, class IN");
    r.receiveFrom(r.peer, r.group, query("node.local", 1, 0x8003));
    check(r.link.frames.size() == before + 1, "class CH: no record of ours, no answer");
}

// Section 6: "Multicast DNS responses MUST NOT contain any questions in the Question Section. Any questions in the
// Question Section of a received Multicast DNS response MUST be silently ignored." Read as the first record, the
// question hid the answer behind it.
void testAResponseWithAQuestionIsJudgedByItsRecords() {
    std::printf("a response that repeats a question\n");
    Responding r;
    r.runUntil(1, /*responses=*/false);
    std::vector<std::byte> m;
    for(std::uint16_t const field : std::array<std::uint16_t, 6>{0, 0x8400, 1, 1, 0, 0}) {
        put16(m, field);
    }
    putName(m, "node.local");
    put16(m, 255);
    put16(m, 1);
    auto const record = answerFor("node.local", r.peer);
    m.insert(m.end(), record.begin() + 12, record.end());
    r.receive(m);
    check(r.mdns.name() == DnsName::fromText("node-2.local"),
          "an answer for the name behind a question, while we ask: the next name is asked for");
}

// Section 9: "Whenever a Multicast DNS responder receives any Multicast DNS response (solicited or otherwise)
// containing a conflicting resource record in any of the Resource Record Sections, the Multicast DNS responder MUST
// immediately reset its conflicted unique record to probing state". Only the Answer Section was read.
void testAConflictInAnyRecordSectionCounts() {
    std::printf("a conflicting record in the authority or the additional section\n");
    for(std::size_t const countAt : {std::size_t{8}, std::size_t{10}}) {
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        // An answer for another name, and our name with other data in the section that `countAt` counts.
        std::vector<std::byte> m = answerFor("printer.local", Ipv4Address{"192.0.2.78"});
        storeBigEndian<std::uint16_t>(m, countAt, 1);
        auto const ours = answerFor("node.local", r.peer);
        m.insert(m.end(), ours.begin() + 12, ours.end());
        r.receive(m);
        check(r.mdns.conflictDetected() && !r.mdns.established(),
              countAt == 8 ? "our name with other data in the Authority Section: a conflict"
                           : "our name with other data in the Additional Section: a conflict");
    }
}

// Section 6: "In this special case only, when responding via multicast to a probe, a Multicast DNS responder is only
// required to delay its transmission as necessary to ensure an interval of at least 250 ms since the last time the
// record was multicast on that interface." A probe within the 250 ms is not answered - its prober asks again 250 ms
// later (section 8.1). It was answered at once, whatever went before.
void testAProbeIsAnsweredAQuarterSecondAfterTheLastMulticast() {
    std::printf("a probe for our name right after another answer\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    auto const before = r.link.frames.size();
    r.receive(query("node.local"));
    check(r.link.frames.size() == before + 1, "precondition: a query to the group is answered");
    r.run(std::chrono::milliseconds{240});
    r.receiveFrom(offLink, r.group, probeFor("node.local", offLink));
    check(r.link.frames.size() == before + 1 && r.link.stack.host.stats.mdnsAnswersLimited == 1,
          "a probe 240 ms later is not answered by multicast yet");
    r.run(std::chrono::milliseconds{10});
    r.receiveFrom(offLink, r.group, probeFor("node.local", offLink));
    auto const sent
      = r.link.frames.size() == before + 2 ? parseAnswer(r.link.frames.back()) : Sent{};
    check(sent.found && sent.dst == r.group && sent.addr == ourAddress,
          "the next one, 250 ms after the answer, is");
}

// Section 6: a responder "MUST NOT ... multicast a record on a given interface until at least one second has elapsed
// since the last time that record was multicast" - and an announcement multicasts it, as an answer does. A query was
// answered right after the announcement, and the second announcement went out with an answer.
void testAnAnnouncementIsAMulticastOfTheRecord() {
    std::printf("an announcement and an answer\n");
    Responding r;
    r.runUntil(1, /*responses=*/true);
    auto const announced = r.sent.back().at;
    r.run(std::chrono::milliseconds{500});
    auto const before = r.count(/*responses=*/true);
    r.receive(query("node.local"));
    check(r.count(/*responses=*/true) == before && r.link.stack.host.stats.mdnsAnswersLimited == 1,
          "a query 500 ms after the announcement is not answered");
    r.run(std::chrono::milliseconds{490});
    // The second announcement is due now: the query of the same moment is answered, the announcement waits.
    FuzzClock::advance(std::chrono::milliseconds{10});
    r.receive(query("node.local"));
    check(r.count(/*responses=*/true) == before + 1,
          "a second after it, the query is answered - and the announcement due then waits");
    r.run(std::chrono::milliseconds{1100});
    check(r.count(/*responses=*/true) == before + 2
            && r.sent.back().at - announced == std::chrono::milliseconds{2000},
          "a second after the answer");
}

// ---- negative answers, the whole RRSet, known answers (RFC 6762 sections 6.1, 6.2, 6.6, 7.1, 8, 8.4) ----------

constexpr std::uint16_t typeTxt  = 16;
constexpr std::uint16_t typeAaaa = 28;
constexpr std::uint16_t typeNsec = 47;

// An NSEC record read as section 6.1 has a responder write it: "The 'Next Domain Name' field contains the record's
// own name ... The Type Bit Map block number is 0 ... The Type Bit Map block length byte is a value in the range
// 1-32 ... The Type Bit Map data is 1-32 bytes". The types are RFC 4034 section 4.1.2's bits: "Bit 0 of octet 0 is
// the most significant", type N is bit N % 8 of octet N / 8.
struct ReadNsec {
    bool        restricted{false};
    std::string next{};
    std::size_t nextOctets{};   // what the Next Domain Name takes in the record: 2 as a pointer
    std::size_t bitmapOctets{};
    std::vector<std::uint16_t> types{};
};

[[nodiscard]] ReadNsec readNsec(ReadMessage const& message,
                                ReadRecord const&  record) {
    ReadNsec    nsec{};
    auto const  bytes     = std::span<std::byte const>{message.raw};
    std::size_t at        = record.dataAt;
    nsec.next             = readName(bytes, at);
    nsec.nextOctets       = at - record.dataAt;
    std::size_t const end = record.dataAt + record.data.size();
    if(at + 2 > end) { return nsec; }
    auto const block  = std::to_integer<std::size_t>(bytes[at]);
    auto const length = std::to_integer<std::size_t>(bytes[at + 1]);
    nsec.bitmapOctets = length;
    nsec.restricted   = block == 0 && length >= 1 && length <= 32 && at + 2 + length == end;
    for(std::size_t octet = 0; octet < length && at + 2 + octet < end; ++octet) {
        auto const bits = std::to_integer<unsigned>(bytes[at + 2 + octet]);
        for(unsigned bit = 0; bit < 8; ++bit) {
            if((bits & (0x80U >> bit)) != 0) {
                nsec.types.push_back(static_cast<std::uint16_t>(octet * 8 + bit));
            }
        }
    }
    return nsec;
}

[[nodiscard]] bool isType(ReadRecord const& record,
                          std::uint16_t     type) {
    return record.type == type;
}

[[nodiscard]] std::size_t countType(std::vector<ReadRecord> const& records,
                                    std::uint16_t                  type) {
    return static_cast<std::size_t>(std::ranges::count_if(records, [&](ReadRecord const& record) {
        return isType(record, type);
    }));
}

// The AAAA records' addresses, in the order they came.
[[nodiscard]] std::vector<Ipv6Address> aaaaOf(std::vector<ReadRecord> const& records) {
    std::vector<Ipv6Address> addresses;
    for(auto const& record : records) {
        if(record.type != typeAaaa || record.data.size() != 16) { continue; }
        Ipv6Address address{};
        std::ranges::copy(record.data, address.bytes.begin());
        addresses.push_back(address);
    }
    return addresses;
}

// One record for a message: name, type, class IN, TTL, data.
void putRecord(std::vector<std::byte>&    m,
               std::string_view           name,
               std::uint16_t              type,
               std::uint32_t              ttl,
               std::span<std::byte const> data) {
    putName(m, name);
    put16(m, type);
    put16(m, 1);
    put32(m, ttl);
    put16(m, static_cast<std::uint16_t>(data.size()));
    m.insert(m.end(), data.begin(), data.end());
}

struct Known {
    std::string_view       name{};
    std::uint16_t          type{};
    std::uint32_t          ttl{};
    std::vector<std::byte> data{};
};

[[nodiscard]] std::vector<std::byte> bytesOf(Ipv4Address address) {
    return {address.octets.begin(), address.octets.end()};
}

[[nodiscard]] std::vector<std::byte> bytesOf(Ipv6Address address) {
    return {address.bytes.begin(), address.bytes.end()};
}

// A query with Known Answers (section 7.1): "When a Multicast DNS querier sends a query to which it already knows some
// answers, it populates the Answer Section of the DNS query message with those answers." Without the cache-flush bit
// (section 10.2: it "MUST NOT be set in any resource records in the Known-Answer list of any query message").
[[nodiscard]] std::vector<std::byte> queryKnowing(std::string_view                  name,
                                                  std::vector<std::uint16_t> const& types,
                                                  std::vector<Known> const&         known) {
    std::vector<std::byte> m;
    for(std::uint16_t const field :
        std::array<std::uint16_t, 6>{0,
                                     0,
                                     static_cast<std::uint16_t>(types.size()),
                                     static_cast<std::uint16_t>(known.size()),
                                     0,
                                     0})
    {
        put16(m, field);
    }
    for(auto const type : types) {
        putName(m, name);
        put16(m, type);
        put16(m, 1);
    }
    for(auto const& record : known) {
        putRecord(m, record.name, record.type, record.ttl, record.data);
    }
    return m;
}

// Another host's response with one record.
[[nodiscard]] std::vector<std::byte> responseWith(std::string_view           name,
                                                  std::uint16_t              type,
                                                  std::uint32_t              ttl,
                                                  std::span<std::byte const> data) {
    std::vector<std::byte> m;
    for(std::uint16_t const field : std::array<std::uint16_t, 6>{0, 0x8400, 0, 1, 0, 0}) {
        put16(m, field);
    }
    putRecord(m, name, type, ttl, data);
    return m;
}

// The responses the responder sent since `from`.
[[nodiscard]] std::vector<ReadMessage> responsesSince(Responding const& r,
                                                      std::size_t       from) {
    std::vector<ReadMessage> responses;
    for(std::size_t i = from; i < r.sent.size(); ++i) {
        if(r.sent[i].response) { responses.push_back(r.sent[i]); }
    }
    return responses;
}

// Section 6.1: "Any time a responder receives a query for a name for which it has verified exclusive ownership, for a
// type for which that name has no records, the responder MUST ... respond asserting the nonexistence of that record
// using a DNS NSEC record". The restricted form, the TTL a record would have had ("the TTL for address records in
// Multicast DNS is typically 120 seconds ... the negative cache lifetime ... should also be 120 seconds"), and "the
// synthesized Multicast DNS NSEC records MUST NOT have the NSEC bit set in the Type Bit Map". The responder was
// silent, and the querier asked again until it timed out.
void testATypeWeHaveNoRecordOfIsAnsweredWithAnNsec() {
    std::printf("negative answers (RFC 6762 section 6.1)\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    auto const before = r.sent.size();
    r.receive(query("node.local", typeTxt));
    auto const  responses = responsesSince(r, before);
    bool const  one       = responses.size() == 1 && responses[0].answers.size() == 1;
    auto const& nsec      = one ? responses[0].answers[0] : ReadRecord{};
    check(
      one && nsec.type == typeNsec && nsec.owner == "node.local" && nsec.klass == 0x8001
        && nsec.ttl == 120,
      "a TXT question for our name: an NSEC record, class IN with the cache-flush bit, TTL 120");
    auto const read = one ? readNsec(responses[0], nsec) : ReadNsec{};
    check(read.restricted && read.next == "node.local",
          "in the restricted form: our own name as the next one, block 0, a bitmap of 1-32 octets");
    check(read.types == std::vector<std::uint16_t>{1, typeAaaa},
          "the types the name has: A and AAAA (the link-local address), and no NSEC bit");
    check(
      read.nextOctets == 2 && read.bitmapOctets == 4,
      "the next name a two-octet pointer (sections 6.1, 18.14), the bitmap four octets, to AAAA's");
    check(one && responses[0].additional.empty() && responses[0].complete, "and nothing beside it");

    // "For example, a host with no IPv6 address, that has claimed sole ownership of the name "host.local." for all
    // rrtypes, MUST respond to AAAA queries for "host.local." by sending a negative answer".
    Responding v4;
    v4.link.stack.host.v6LinkLocal = Ipv6Address{};
    v4.run(std::chrono::milliseconds{3000});
    auto const quiet = v4.sent.size();
    v4.receive(query("node.local", typeAaaa));
    auto const negative = responsesSince(v4, quiet);
    bool const nsecOnly = negative.size() == 1 && negative[0].answers.size() == 1
                       && negative[0].answers[0].type == typeNsec;
    check(
      nsecOnly
        && readNsec(negative[0], negative[0].answers[0]).types == std::vector<std::uint16_t>{1},
      "a host without an IPv6 address answers an AAAA question with an NSEC that names A alone");
    // RFC 4034 section 4.1.2: "Trailing zero octets in the bitmap MUST be omitted".
    check(nsecOnly && readNsec(negative[0], negative[0].answers[0]).bitmapOctets == 1,
          "in a bitmap of one octet");
}

// Section 6.1 for the other family: without an IPv4 address the name has no A record, and an A question sent to us
// directly over IPv6 (section 5.5) is answered with the NSEC record that says so. The old responder stayed silent.
void testAnAQuestionWithoutAnIpv4AddressIsAnsweredWithAnNsec() {
    std::printf("an A question without an IPv4 address, over IPv6 (RFC 6762 sections 5.5, 6.1)\n");
    Responding        r;
    Ipv6Address const global{"2001:db8::50"};
    Ipv6Address const querier{"fe80::60"};
    (void)r.link.stack.host.setStaticV6Address(global);
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.host.ip     = Ipv4Address{};
    r.link.stack.host.subnet = SubnetMask{};
    // Its link address known: the answer leaves at once, not behind a Neighbor Solicitation.
    r.link.stack.ndp.insert(querier, MacAddress{"02:00:00:00:00:60"}, FuzzClock::now());
    std::size_t const before = r.link.frames.size();
    r.receiveFromV6(querier, global, query("node.local", 1));
    r.run(std::chrono::milliseconds{200});
    std::vector<ReadMessage> answers;
    for(std::size_t i = before; i < r.link.frames.size(); ++i) {
        auto const bytes = std::span<std::byte const>{r.link.frames[i]};
        if(bytes.size() >= 14 + 40 + 8 + 12 && loadBigEndian<std::uint16_t>(bytes, 12) == 0x86dd
           && bytes[14 + 6] == std::byte{17}
           && std::ranges::equal(bytes.subspan(14 + 24, 16), std::span{querier.bytes}))
        {
            answers.push_back(readMessage(bytes.subspan(14 + 40 + 8)));
        }
    }
    bool const nsec = answers.size() == 1 && answers[0].answers.size() == 1
                   && answers[0].answers[0].type == typeNsec;
    check(nsec
            && readNsec(answers[0], answers[0].answers[0]).types
                 == std::vector<std::uint16_t>{typeAaaa},
          "to its source over IPv6: an NSEC record naming AAAA alone, and no A record");
    check(nsec && answers[0].additional.empty() && answers[0].complete, "and nothing beside it");
}

// Section 6.1: a responder "can assert that a specified rrtype does not exist for one of its names ... if it
// previously claimed unique ownership of that name using probe queries for rrtype "ANY"". Without probing it never
// did: no negative answer.
void testWithoutProbingThereIsNoNegativeAnswer() {
    std::printf("no negative answer for a name never probed\n");
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    link.keepFrames             = true;
    link.stack.host.v6LinkLocal = Ipv6Address{};
    MdnsResponder<NetFuzz::NullLink::Stack, FuzzClock, NoProbeTraits> mdns{link.stack};
    (void)mdns.start("node");
    for(int i = 0; i < 300; ++i) {
        FuzzClock::advance(std::chrono::milliseconds{10});
        mdns.service(NetFuzz::tick());
    }
    auto const before = link.frames.size();
    auto       frame  = mdnsFrame(MacAddress{"01:00:5e:00:00:fb"},
                                  Ipv4Address{"192.0.2.60"},
                                  Ipv4Address{"224.0.0.251"},
                                  query("node.local", typeTxt));
    link.receive(std::span<std::byte>{frame});
    mdns.service(NetFuzz::tick());
    check(link.frames.size() == before,
          "a TXT question to a responder that never probed: no answer");
    FuzzClock::advance(std::chrono::milliseconds{1100});
    auto again = mdnsFrame(MacAddress{"01:00:5e:00:00:fb"},
                           Ipv4Address{"192.0.2.60"},
                           Ipv4Address{"224.0.0.251"},
                           query("node.local"));
    link.receive(std::span<std::byte>{again});
    mdns.service(NetFuzz::tick());
    auto const answer
      = link.frames.size() == before + 1
        ? readMessage(std::span<std::byte const>{link.frames.back()}.subspan(14 + 20 + 8))
        : ReadMessage{};
    check(answer.answers.size() == 1 && answer.additional.empty(),
          "and an A question: the A record, with no NSEC for the missing AAAA behind it");
    // A question it does not answer asks for nothing: its unicast-response bit (section 5.4) does not turn the
    // answer to the A question beside it into a unicast one.
    FuzzClock::advance(std::chrono::milliseconds{1100});
    std::vector<std::byte> both;
    for(std::uint16_t const field : std::array<std::uint16_t, 6>{0, 0, 2, 0, 0, 0}) {
        put16(both, field);
    }
    putName(both, "node.local");
    put16(both, typeTxt);
    put16(both, 0x8001);   // QU
    putName(both, "node.local");
    put16(both, 1);
    put16(both, 1);   // QM
    auto       mixed = mdnsFrame(MacAddress{"01:00:5e:00:00:fb"},
                                 Ipv4Address{"192.0.2.60"},
                                 Ipv4Address{"224.0.0.251"},
                                 both);
    auto const sent  = link.frames.size();
    link.receive(std::span<std::byte>{mixed});
    mdns.service(NetFuzz::tick());
    check(
      link.frames.size() == sent + 1
        && std::ranges::equal(std::span<std::byte const>{link.frames.back()}.subspan(14 + 16, 4),
                              Ipv4Address{"224.0.0.251"}.octets),
      "a TXT question with the unicast-response bit beside an A question: the answer still "
      "multicast");
}

// Section 6.2: a response with address records "MUST include all addresses that are valid on the interface", and
// "SHOULD also place any records of the other address type with the same name into the additional section ... In
// the event that a device has only IPv4 addresses but no IPv6 addresses, or vice versa, then the appropriate NSEC
// record SHOULD be placed into the additional section". The answer to an A question carried the A record alone.
void testAnAddressAnswerCarriesTheOtherFamily() {
    std::printf("the other address family in the Additional Section (RFC 6762 section 6.2)\n");
    {
        Responding r;
        r.link.stack.host.v6LinkLocal = Ipv6Address{};
        r.run(std::chrono::milliseconds{3000});
        // The announcement too (section 8.3: "all of its newly registered resource records" in the Answer Section -
        // the NSEC is none of them).
        auto const announced = responsesSince(r, 0);
        check(!announced.empty() && announced[0].answers.size() == 1
                && announced[0].answers[0].type == 1 && announced[0].additional.size() == 1
                && announced[0].additional[0].type == typeNsec,
              "without IPv6 the announcement: the A record, the NSEC in the Additional Section");
        auto const before = r.sent.size();
        r.receive(query("node.local"));
        auto const responses = responsesSince(r, before);
        bool const one       = responses.size() == 1;
        check(one && responses[0].answers.size() == 1 && responses[0].answers[0].type == 1
                && responses[0].additional.size() == 1
                && responses[0].additional[0].type == typeNsec
                && readNsec(responses[0], responses[0].additional[0]).types
                     == std::vector<std::uint16_t>{1},
              "without IPv6: the A record, and behind it the NSEC that says there is no AAAA");
    }
    Responding        r;
    Ipv6Address const global{"2001:db8::50"};
    Ipv6Address const linkLocal = linkLocalFromMac(r.link.stack.host.mac);
    (void)r.link.stack.host.setStaticV6Address(global);
    r.run(std::chrono::milliseconds{3000});
    auto before = r.sent.size();
    r.receive(query("node.local"));
    auto responses = responsesSince(r, before);
    check(responses.size() == 1 && responses[0].answers.size() == 1
            && responses[0].answers[0].type == 1
            && aaaaOf(responses[0].additional) == std::vector<Ipv6Address>{linkLocal, global}
            && countType(responses[0].additional, typeNsec) == 0 && responses[0].complete,
          "an A question: the A record, and both AAAA records in the Additional Section, no NSEC");
    r.run(std::chrono::milliseconds{1100});
    before = r.sent.size();
    r.receive(query("node.local", typeAaaa));
    responses = responsesSince(r, before);
    check(responses.size() == 1
            && aaaaOf(responses[0].answers) == std::vector<Ipv6Address>{linkLocal, global}
            && responses[0].answers.size() == 2 && responses[0].additional.size() == 1
            && responses[0].additional[0].type == 1,
          "an AAAA question: every address in the answer, the A record in the Additional Section");
}

// Section 6.7's legacy querier asking for a type the name has none of: the NSEC is the answer, as a conventional
// unicast response - the question repeated, TTL at most ten seconds, no cache-flush bit.
void testALegacyNegativeAnswer() {
    std::printf("a legacy question for a type we have no record of\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.arp.insert(r.peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    auto const before = r.link.frames.size();
    auto const asked  = query("node.local", typeTxt, 1, /*id=*/0x2a2a);
    r.receiveFrom(r.peer, r.group, asked, /*sourcePort=*/40123);
    auto const answer = r.link.frames.size() == before + 1
                        ? readMessage(messageOf(r.link.frames.back()))
                        : ReadMessage{};
    check(answer.id == 0x2a2a && answer.question == "node.local" && answer.questionType == typeTxt
            && answer.answers.size() == 1 && answer.answers[0].type == typeNsec
            && answer.answers[0].klass == 1 && answer.answers[0].ttl <= 10 && answer.complete,
          "the question repeated, an NSEC behind it: TTL ten seconds at most, no cache-flush bit");
    // RFC 4034 section 4.1.1: "A sender MUST NOT use DNS name compression on the Next Domain Name field" - for a
    // conventional resolver, the rule of unicast DNS: the name in full, its twelve octets.
    auto const nsec = answer.answers.size() == 1 ? readNsec(answer, answer.answers[0]) : ReadNsec{};
    check(nsec.next == "node.local" && nsec.nextOctets == 12 && nsec.restricted,
          "its next name written out, not compressed");
}

// Section 7.1: "A Multicast DNS responder MUST NOT answer a Multicast DNS query if the answer it would give is already
// included in the Answer Section with an RR TTL at least half the correct value. If the RR TTL of the answer as given
// in the Answer Section is less than half of the true RR TTL as known by the Multicast DNS responder, the responder
// MUST send an answer". The Answer Section of a query was never read: everything was answered.
void testAKnownAnswerIsNotAnsweredAgain() {
    std::printf("known-answer suppression (RFC 6762 section 7.1)\n");
    Responding        r;
    Ipv6Address const global{"2001:db8::50"};
    Ipv6Address const linkLocal = linkLocalFromMac(r.link.stack.host.mac);
    (void)r.link.stack.host.setStaticV6Address(global);
    r.run(std::chrono::milliseconds{3000});
    // Each question a second after the last: the one-a-second rule is not what is under test.
    auto const ask = [&](std::vector<std::byte> const& message) {
        r.run(std::chrono::milliseconds{1100});
        auto const before = r.sent.size();
        r.receive(message);
        auto const responses = responsesSince(r, before);
        return responses.empty() ? ReadMessage{} : responses[0];
    };
    auto const limited = r.link.stack.host.stats.mdnsAnswersLimited;
    check(!ask(queryKnowing("node.local",
                            {
                              1
    },
                            {{"node.local", 1, 120, bytesOf(ourAddress)}}))
             .response,
          "our A record known with the full TTL: not answered");
    check(!ask(queryKnowing("node.local",
                            {
                              1
    },
                            {{"node.local", 1, 60, bytesOf(ourAddress)}}))
             .response,
          "known with exactly half the TTL: not answered");
    check(r.link.stack.host.stats.mdnsAnswersLimited == limited,
          "and neither counted as an answer held back");
    check(ask(queryKnowing("node.local",
                           {
                             1
    },
                           {{"node.local", 1, 59, bytesOf(ourAddress)}}))
              .answers.size()
            == 1,
          "known with less than half the TTL: answered");
    check(ask(queryKnowing("node.local",
                           {
                             1
    },
                           {{"node.local", 1, 120, bytesOf(Ipv4Address{"192.0.2.99"})}}))
              .answers.size()
            == 1,
          "an A record with other data known: answered");
    check(ask(queryKnowing("node.local",
                           {
                             1
    },
                           {{"other.local", 1, 120, bytesOf(ourAddress)}}))
              .answers.size()
            == 1,
          "our address known for another name: answered");
    // The AAAA records are one RRSet: section 10.2 has a response that carries some members "send the entire
    // RRSet", so it is held back only when every member is known.
    auto const part = ask(queryKnowing("node.local",
                                       {
                                         typeAaaa
    },
                                       {{"node.local", typeAaaa, 120, bytesOf(linkLocal)}}));
    check(aaaaOf(part.answers) == std::vector<Ipv6Address>{linkLocal, global},
          "one of our two AAAA records known: both are answered");
    check(!ask(queryKnowing("node.local",
                            {
                              typeAaaa
    },
                            {{"node.local", typeAaaa, 120, bytesOf(global)},
                             {"node.local", typeAaaa, 100, bytesOf(linkLocal)}}))
             .response,
          "both known: not answered");
    auto const both = ask(queryKnowing("node.local",
                                       {
                                         1,
                                         typeAaaa
    },
                                       {{"node.local", 1, 120, bytesOf(ourAddress)}}));
    check(both.answers.size() == 2 && countType(both.answers, 1) == 0
            && aaaaOf(both.answers) == std::vector<Ipv6Address>{linkLocal, global},
          "A and AAAA asked, the A record known: the answer is the AAAA records");
    check(both.additional.empty(), "and the known A record does not come beside them either");
    // Beside an answer the same: the AAAA RRSet stays out of the Additional Section only when all of it is known.
    std::vector<Known> const everyAaaa{
      {"node.local", typeAaaa, 120,    bytesOf(global)},
      {"node.local", typeAaaa, 120, bytesOf(linkLocal)}
    };
    auto const aKnowingAaaa = ask(queryKnowing("node.local", {1}, everyAaaa));
    check(aKnowingAaaa.answers.size() == 1 && countType(aKnowingAaaa.answers, 1) == 1
            && aKnowingAaaa.additional.empty(),
          "the A record asked, every AAAA record known: the A record, no AAAA record beside it");
    auto const aKnowingOne = ask(queryKnowing("node.local",
                                              {
                                                1
    },
                                              {{"node.local", typeAaaa, 120, bytesOf(global)}}));
    check(aKnowingOne.answers.size() == 1
            && aaaaOf(aKnowingOne.additional) == std::vector<Ipv6Address>{linkLocal, global},
          "one AAAA record known: both beside the A record");
}

// Section 6.6: "If the TTL of B's resource record given in the message is less than half the true TTL from A's
// point of view, then A MUST mark its record to be announced via multicast. Queriers receiving the record from B would
// use the TTL given by B and, hence, may delete the record sooner than A expects." A proxy's record of ours with a
// short TTL - its goodbye among them - went uncorrected.
void testOurRecordWithAShortTtlIsAnnouncedAgain() {
    std::printf("our record from another host with a short TTL (RFC 6762 section 6.6)\n");
    for(std::uint32_t const ttl : {30U, 0U, 59U, 60U}) {
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        auto const before = r.sent.size();
        r.receive(responseWith("node.local", 1, ttl, bytesOf(ourAddress)));
        r.run(std::chrono::milliseconds{3000});
        auto const responses = responsesSince(r, before);
        bool const corrected = responses.size() == 1 && countType(responses[0].answers, 1) == 1
                            && responses[0].answers[0].ttl == 120
                            && (responses[0].answers[0].klass & 0x8000) != 0;
        if(ttl == 60) {
            check(responses.empty() && !r.mdns.conflictDetected(),
                  "our A record with half the TTL from another host: nothing to correct");
        } else {
            check(corrected && !r.mdns.conflictDetected(),
                  ttl == 0
                    ? "our A record from another host with TTL 0, a goodbye: announced once more"
                  : ttl == 59
                    ? "with a TTL of 59: announced once more"
                    : "with a TTL of 30: announced once more, with ours, and nothing after it");
        }
    }
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    auto const before = r.sent.size();
    r.receive(
      responseWith("node.local", typeAaaa, 10, bytesOf(linkLocalFromMac(r.link.stack.host.mac))));
    r.run(std::chrono::milliseconds{1500});
    auto const responses = responsesSince(r, before);
    check(responses.size() == 1 && !r.mdns.conflictDetected(),
          "our link-local AAAA record from another host with TTL 10: announced once more");
}

// Sections 6.2 and 10.2: the AAAA RRSet is every address valid on the interface - the link-local one, every SLAAC
// address past its test (a deprecated one is still valid, RFC 4862 section 5.5.4), the DHCPv6 one - and never a
// tentative one (RFC 4862 section 5.4: it "is not considered assigned"). It was the global address alone.
void testTheAaaaRecordsAreEveryValidAddress() {
    std::printf("the AAAA RRSet\n");
    Responding        r;
    auto&             host      = r.link.stack.host;
    Ipv6Address const linkLocal = linkLocalFromMac(host.mac);
    Ipv6Address const preferred{"2001:db8::50"};
    Ipv6Address const old{"2001:db8:1::50"};
    Ipv6Address const testing{"2001:db8:2::50"};
    Ipv6Address const leased{"2001:db8::d"};
    (void)host.setStaticV6Address(preferred);
    (void)host.setStaticV6Address(old);
    for(auto& entry : host.v6Addresses) {
        if(entry.inUse && entry.address == old) { entry.deprecated = true; }
    }
    (void)host.setV6Address(testing,
                            Ipv6Address{"2001:db8:2::"},
                            Kvasir::Net::HostContext<FuzzTraits>::infiniteLifetime,
                            Kvasir::Net::HostContext<FuzzTraits>::infiniteLifetime,
                            /*tentative=*/true);
    host.v6Dhcp    = leased;
    host.v6HasDhcp = true;
    r.run(std::chrono::milliseconds{3000});
    auto const expected  = std::vector<Ipv6Address>{linkLocal, preferred, old, leased};
    auto const announced = responsesSince(r, 0);
    check(!announced.empty() && aaaaOf(announced[0].answers) == expected,
          "announced: the link-local, the preferred, the deprecated and the DHCPv6 address - not "
          "the tentative one");
    auto const before = r.sent.size();
    r.receive(query("node.local", typeAaaa));
    auto const answered = responsesSince(r, before);
    check(answered.size() == 1 && aaaaOf(answered[0].answers) == expected
            && countType(answered[0].answers, typeAaaa) == 4,
          "and an AAAA question is answered with the same four records");
    // The DHCPv6 address while it is tested (RFC 4862 section 5.4 through RFC 8415 section 18.2.10.1), and once the
    // SLAAC table holds it too: one record for one address.
    auto const askAgain = [&] {
        r.run(std::chrono::milliseconds{3000});
        auto const from = r.sent.size();
        r.receive(query("node.local", typeAaaa));
        auto const responses = responsesSince(r, from);
        return responses.size() == 1 ? aaaaOf(responses[0].answers) : std::vector<Ipv6Address>{};
    };
    host.v6DhcpTentative = true;
    check(askAgain() == std::vector<Ipv6Address>{linkLocal, preferred, old},
          "a DHCPv6 address under test is no record");
    host.v6DhcpTentative = false;
    host.v6Dhcp          = preferred;
    check(askAgain() == std::vector<Ipv6Address>{linkLocal, preferred, old},
          "nor is it a second one where SLAAC holds the same address");
    // Section 9: "resource records with identical rdata are never considered inconsistent" - each of the set; one
    // that matches none is a conflict.
    r.receive(responseWith("node.local", typeAaaa, 120, bytesOf(old)));
    check(!r.mdns.conflictDetected(),
          "another host's AAAA record with one of our addresses: no conflict");
    r.receive(responseWith("node.local", typeAaaa, 120, bytesOf(testing)));
    check(r.mdns.conflictDetected(),
          "one with an address that is not valid here (still being tested): a conflict");
    // Section 10.1's goodbye takes back every record.
    Responding bye;
    (void)bye.link.stack.host.setStaticV6Address(preferred);
    bye.run(std::chrono::milliseconds{3000});
    auto const quiet = bye.sent.size();
    bye.mdns.stop();
    bye.collect();
    auto const goodbye = responsesSince(bye, quiet);
    check(goodbye.size() == 1 && goodbye[0].answers.size() == 3
            && std::ranges::all_of(goodbye[0].answers,
                                   [](ReadRecord const& record) { return record.ttl == 0; })
            && aaaaOf(goodbye[0].answers)
                 == std::vector<Ipv6Address>{linkLocalFromMac(bye.link.stack.host.mac), preferred}
            && goodbye[0].additional.empty(),
          "stop(): a goodbye for the A and both AAAA records, and no NSEC");
    // Without IPv6 the goodbye says only that the A record is gone: an NSEC is no record to take back.
    Responding v4;
    v4.link.stack.host.v6LinkLocal = Ipv6Address{};
    v4.run(std::chrono::milliseconds{3000});
    auto const silent = v4.sent.size();
    v4.mdns.stop();
    v4.collect();
    auto const v4Goodbye = responsesSince(v4, silent);
    check(v4Goodbye.size() == 1 && v4Goodbye[0].answers.size() == 1
            && v4Goodbye[0].answers[0].type == 1 && v4Goodbye[0].additional.empty(),
          "without IPv6, the goodbye for the A record alone, no NSEC beside it");
}

// Before, a host with only its link-local address had no AAAA record to defend: another host's AAAA record for our
// name was no conflict whatever its address.
void testALinkLocalAddressIsDefended() {
    std::printf("the link-local AAAA record defended\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    r.receive(
      responseWith("node.local", typeAaaa, 120, bytesOf(linkLocalFromMac(r.link.stack.host.mac))));
    check(!r.mdns.conflictDetected() && r.mdns.established(),
          "our link-local address in another host's AAAA record: no conflict");
    r.receive(responseWith("node.local", typeAaaa, 120, bytesOf(Ipv6Address{"fe80::99"})));
    check(r.mdns.conflictDetected() && !r.mdns.established(),
          "another link-local address for our name: a conflict, back to probing");
    // Section 9's conflict is a record of ours with other data: a host without IPv6 has no AAAA record to conflict.
    Responding v4;
    v4.link.stack.host.v6LinkLocal = Ipv6Address{};
    v4.run(std::chrono::milliseconds{3000});
    v4.receive(responseWith("node.local", typeAaaa, 120, bytesOf(Ipv6Address{"fe80::99"})));
    check(!v4.mdns.conflictDetected() && v4.mdns.established(),
          "without IPv6, another host's AAAA record for our name: no conflict");
}

// Section 8.4: "if the rdata of any of a host's Multicast DNS records changes, the host MUST repeat the Announcing
// step ... For example, if any of a host's IP addresses change, it MUST re-announce those address records." The
// Announcing step is section 8.3's "at least two unsolicited responses, one second apart". A global address SLAAC
// found after the name was established was never announced.
void testAnAddressChangeIsAnnounced() {
    std::printf("an address change is announced (RFC 6762 section 8.4)\n");
    Responding r;
    r.run(std::chrono::milliseconds{3000});
    auto const quiet = r.sent.size();
    r.run(std::chrono::milliseconds{3000});
    check(r.sent.size() == quiet, "precondition: nothing changes, nothing is announced");
    Ipv6Address const global{"2001:db8::50"};
    (void)r.link.stack.host.setStaticV6Address(global);
    r.run(std::chrono::milliseconds{3000});
    auto const announced = responsesSince(r, quiet);
    bool const withIt
      = announced.size() == 2 && std::ranges::all_of(announced, [&](ReadMessage const& m) {
            return std::ranges::contains(aaaaOf(m.answers), global) && countType(m.answers, 1) == 1;
        });
    check(withIt && announced[1].at - announced[0].at == std::chrono::milliseconds{1000},
          "a new global address: announced twice, a second apart, with every record");
    auto const after     = r.sent.size();
    r.link.stack.host.ip = Ipv4Address{"192.0.2.51"};
    r.run(std::chrono::milliseconds{3000});
    auto const moved = responsesSince(r, after);
    check(moved.size() == 2 && !moved[0].answers.empty()
            && std::ranges::equal(moved[0].answers[0].data, Ipv4Address{"192.0.2.51"}.octets),
          "a new IPv4 address: announced twice, with it");
    auto const settled = r.sent.size();
    r.run(std::chrono::milliseconds{5000});
    check(r.sent.size() == settled, "and then nothing more");
}

// The same section for every way an address changes: it comes, it goes, its valid lifetime ends (RFC 4862 section
// 5.5.4: "An address ... becomes invalid when its valid lifetime expires"), another takes its place. Nobody reports a
// change to the responder, which looks every mdns::addressLook: a change is on the wire within that time.
void testEveryAddressChangeIsNoticed() {
    std::printf(
      "every address change is noticed, within the look's interval (RFC 6762 section 8.4)\n");
    Ipv6Address const global{"2001:db8:1::50"};
    Ipv6Address const other{"2001:db8:2::50"};
    Ipv6Address const prefix{"2001:db8:1::"};
    Ipv6Address const linkLocal = linkLocalFromMac(NetFuzz::FuzzConfig::mac);
    using Addresses             = std::vector<Ipv6Address>;

    // Two announcements a second apart, the first within the interval, both with exactly these addresses.
    auto const noticed = [&](Responding& r, auto&& change, Addresses const& v6, Ipv4Address v4) {
        auto const from = r.sent.size();
        auto const at   = std::chrono::duration_cast<std::chrono::milliseconds>(
          FuzzClock::now().time_since_epoch());
        change();
        r.run(std::chrono::milliseconds{3000});
        auto const announced = responsesSince(r, from);
        return announced.size() == 2 && announced[0].at - at <= mdns::addressLook
            && announced[1].at - announced[0].at == mdns::announceInterval
            && std::ranges::all_of(announced, [&](ReadMessage const& m) {
                   return aaaaOf(m.answers) == v6 && !m.answers.empty()
                       && std::ranges::equal(m.answers[0].data, v4.octets);
               });
    };
    // A change every 10 ms of the interval, so that no place between two looks is left out.
    for(int phase = 0; phase < 10; ++phase) {
        Responding r;
        r.run(std::chrono::milliseconds{3000 + phase * 10});
        auto& host = r.link.stack.host;
        check(noticed(
                r,
                [&] { (void)host.setStaticV6Address(global); },
                {linkLocal, global},
                host.ip),
              "an address that comes");
        check(noticed(
                r,
                [&] {
                    host.removeV6Address(global);
                    (void)host.setStaticV6Address(other);
                },
                {linkLocal, other},
                host.ip),
              "another in its place: a prefix renumbered");
        check(noticed(
                r,
                [&] { host.removeV6Address(other); },
                {linkLocal},
                host.ip),
              "an address that goes");
        Ipv4Address const leased{"192.0.2.51"};
        check(noticed(r, [&] { host.ip = leased; }, {linkLocal}, leased), "another IPv4 address");
    }
    {
        // SLAAC's own clock ends the lifetime: nothing but the stack's pass touches the address.
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        auto&      host = r.link.stack.host;
        auto const ends = hostTime(FuzzClock::now() + std::chrono::seconds{4});
        (void)host.setV6Address(global, prefix, ends, ends);
        r.run(std::chrono::milliseconds{3500});
        auto const before = r.sent.size();
        check(aaaaOf(r.sent.back().answers) == Addresses{linkLocal, global},
              "precondition: announced while it is valid");
        for(int i = 0; i < 300; ++i) {
            r.link.stack.serviceSlow(FuzzClock::now());
            r.run(std::chrono::milliseconds{10});
        }
        auto const announced = responsesSince(r, before);
        auto const sinceEnd  = announced.empty()
                               ? std::chrono::milliseconds{-1}
                               : std::chrono::duration_cast<std::chrono::milliseconds>(
                                   hostTime(FuzzClock::time_point{announced[0].at}) - ends);
        check(!host.ownsV6(global) && announced.size() == 2
                && aaaaOf(announced[0].answers) == Addresses{linkLocal} && sinceEnd.count() >= 0
                && sinceEnd <= mdns::addressLook + std::chrono::milliseconds{10},
              "an address whose valid lifetime ends");
    }
    {
        // Gone and back between two looks: the records are what they were, and nobody was told otherwise.
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        auto&      host = r.link.stack.host;
        auto const from = r.sent.size();
        (void)host.setStaticV6Address(global);
        // The look that sees it is in the last of these passes: the next is a whole interval away.
        for(int i = 0; i < 100 && r.sent.size() == from; ++i) {
            r.run(std::chrono::milliseconds{10});
        }
        host.removeV6Address(global);
        r.run(mdns::addressLook - std::chrono::milliseconds{20});
        (void)host.setStaticV6Address(global);
        r.run(std::chrono::milliseconds{3000});
        auto const announced = responsesSince(r, from);
        check(announced.size() == 2
                && std::ranges::all_of(announced,
                                       [&](ReadMessage const& m) {
                                           return aaaaOf(m.answers) == Addresses{linkLocal, global};
                                       }),
              "gone and back between two looks: nothing announced for it");
    }
}

// ---- the IPv6 zone on ff02::fb (RFC 6762 sections 5, 6, 8, 11, 20) ------------------------------------------

// Section 20: "each physical link may have *two* unrelated ".local." zones, one for IPv4 and one for IPv6 ... A
// dual-stack (v4/v6) host can participate in both ".local." zones, and should register its name(s) and perform its
// lookups both using IPv4 and IPv6." The responder served the IPv4 zone alone: it never joined ff02::fb, probed,
// announced and answered on 224.0.0.251 only, and without an IPv4 address it sent nothing at all.

// One MLDv1 message (RFC 2710 section 3) as it left: an ICMPv6 message behind a Hop-by-Hop header (RFC 8200 section
// 4.3: its next header at octet 0, its length in 8-octet units, less the first, at octet 1), type 131 a Report and 132
// a Done, the Multicast Address at octet 8.
struct Mld {
    std::uint8_t type{};
    Ipv6Address  source{};
    Ipv6Address  destination{};
    Ipv6Address  group{};
    std::uint8_t hopLimit{};
};

[[nodiscard]] std::vector<Mld> mldOf(std::vector<std::vector<std::byte>> const& frames,
                                     std::size_t                                from = 0) {
    std::vector<Mld> messages;
    for(std::size_t i = from; i < frames.size(); ++i) {
        auto const f = std::span<std::byte const>{frames[i]};
        if(f.size() < 14 + 40 + 8 + 24 || loadBigEndian<std::uint16_t>(f, 12) != 0x86dd
           || f[14 + 6] != std::byte{0} || f[14 + 40] != std::byte{58})
        {
            continue;
        }
        auto const icmp = f.subspan(14 + 40 + (std::to_integer<std::size_t>(f[14 + 41]) + 1) * 8);
        if(icmp.size() < 24) { continue; }
        Mld m{};
        m.type     = std::to_integer<std::uint8_t>(icmp[0]);
        m.hopLimit = std::to_integer<std::uint8_t>(f[14 + 7]);
        std::ranges::copy(f.subspan(14 + 8, 16), m.source.bytes.begin());
        std::ranges::copy(f.subspan(14 + 24, 16), m.destination.bytes.begin());
        std::ranges::copy(icmp.subspan(8, 16), m.group.bytes.begin());
        messages.push_back(m);
    }
    return messages;
}

// The IGMP messages (RFC 2236 section 2: type at octet 0 - 0x16 a version 2 Report, 0x17 a Leave Group -, the group
// at octet 4), behind an IPv4 header of IHL words.
[[nodiscard]] std::size_t igmpLeavesFor(std::vector<std::vector<std::byte>> const& frames,
                                        std::size_t                                from,
                                        Ipv4Address                                group) {
    std::size_t leaves = 0;
    for(std::size_t i = from; i < frames.size(); ++i) {
        auto const f = std::span<std::byte const>{frames[i]};
        if(f.size() < 14 + 20 + 8 || loadBigEndian<std::uint16_t>(f, 12) != 0x0800
           || f[14 + 9] != std::byte{2})
        {
            continue;
        }
        auto const igmp = f.subspan(14 + (std::to_integer<std::size_t>(f[14]) & 0x0f) * 4);
        if(igmp.size() >= 8 && igmp[0] == std::byte{0x17}
           && std::ranges::equal(igmp.subspan(4, 4), group.octets)
           && std::ranges::equal(f.subspan(14 + 16, 4), Ipv4Address{"224.0.0.2"}.octets))
        {
            ++leaves;
        }
    }
    return leaves;
}

[[nodiscard]] std::vector<ReadMessage> ofKind(std::vector<ReadMessage> const& messages,
                                              std::size_t                     from,
                                              bool                            responses) {
    std::vector<ReadMessage> chosen;
    for(std::size_t i = from; i < messages.size(); ++i) {
        if(messages[i].response == responses) { chosen.push_back(messages[i]); }
    }
    return chosen;
}

// Section 5: queries go to "the mDNS IPv6 link-local multicast address FF02::FB"; RFC 2710 section 4: "When a node
// starts listening to a multicast address on an interface, it should immediately transmit an unsolicited Report for
// that address"; RFC 3590 section 4: "Once a valid link-local address is available, a node SHOULD generate new MLD
// Report messages for all multicast addresses joined on the interface." An MLD-snooping switch forwards a link-scope
// group only to the ports that reported it (RFC 4541 section 3: only ff02::1 is flooded).
void testTheIpv6GroupIsJoined() {
    std::printf("ff02::fb joined (RFC 6762 section 5, RFC 2710 section 4, RFC 3590 section 4)\n");
    {
        Responding        r;
        Ipv6Address const linkLocal = linkLocalFromMac(r.link.stack.host.mac);
        auto const        joined    = mldOf(r.link.frames);
        check(r.link.stack.host.v6Groups.contains(r.group6)
                && std::ranges::any_of(joined,
                                       [&](Mld const& m) {
                                           return m.type == 131 && m.group == r.group6
                                               && m.destination == r.group6 && m.source == linkLocal
                                               && m.hopLimit == 1;
                                       }),
              "start(): ff02::fb joined, its MLD Report from our link-local address");
        r.run(std::chrono::milliseconds{3000});
        auto const before = r.link.frames.size();
        r.mdns.stop();
        // RFC 2710 section 4: "When a node ceases to listen to a multicast address on an interface, it SHOULD send
        // a single Done message to the link-scope all-routers multicast address (FF02::2)"; RFC 2236 section 3: a
        // host leaving a group "SHOULD send a Leave Group message to the all-routers multicast group (224.0.0.2)".
        auto const left = mldOf(r.link.frames, before);
        check(std::ranges::count_if(left,
                                    [&](Mld const& m) {
                                        return m.type == 132 && m.group == r.group6
                                            && m.destination == Ipv6Address{"ff02::2"};
                                    })
                  == 1
                && !r.link.stack.host.v6Groups.contains(r.group6),
              "stop(): an MLD Done for ff02::fb, and the group is left");
        check(igmpLeavesFor(r.link.frames, before, r.group) == 1
                && !r.link.stack.host.v4Groups.contains(r.group),
              "and an IGMP Leave Group for 224.0.0.251");
    }
    {
        // Started at boot, before SLAAC's test of the link-local address ends (RFC 4862 section 5.4): the group was
        // joined with nothing to report it from.
        Responding r{/*withIpv4=*/true, /*withLinkLocal=*/false};
        auto const reportsOfTheGroup = [&](std::size_t from) {
            Ipv6Address const linkLocal = linkLocalFromMac(r.link.stack.host.mac);
            auto const        sent      = mldOf(r.link.frames, from);
            return std::ranges::count_if(sent, [&](Mld const& m) {
                return m.type == 131 && m.group == r.group6 && m.source == linkLocal;
            });
        };
        for(int i = 0; i < 220; ++i) { r.link.tick(std::chrono::milliseconds{10}); }
        check(r.link.stack.host.hasV6() && reportsOfTheGroup(0) == 1,
              "started before the link-local address: ff02::fb reported once the address is ours");
        // NetStack::onLinkLost: SLAAC starts over, the address is tested again.
        r.link.stack.onLinkLost(FuzzClock::now());
        auto const lost = r.link.frames.size();
        for(int i = 0; i < 220; ++i) { r.link.tick(std::chrono::milliseconds{10}); }
        check(r.link.stack.host.hasV6() && reportsOfTheGroup(lost) == 1,
              "the link lost and back: reported again with the address tested again");
    }
}

// Section 8.1: the probe "MUST send a Multicast DNS query"; section 8.3: "send at least two unsolicited responses, one
// second apart" - in each zone the name is registered in (section 20). Section 8.2: "for tiebreaking to work correctly
// in all cases, the Authority Section must contain *all* the records and proposed rdata being probed for uniqueness".
// The multicast leaves from our link-local address: the source for a link-scope destination (RFC 6724 rule 2, Host::
// sourceFor).
void testProbesAndAnnouncementsGoToBothZones() {
    std::printf("probes and announcements in both zones (RFC 6762 sections 8.1, 8.2, 8.3, 20)\n");
    Responding        r;
    Ipv6Address const global{"2001:db8::50"};
    Ipv6Address const linkLocal = linkLocalFromMac(r.link.stack.host.mac);
    (void)r.link.stack.host.setStaticV6Address(global);
    r.run(std::chrono::milliseconds{3000});
    auto const probes4 = ofKind(r.sent, 0, /*responses=*/false);
    auto const probes6 = ofKind(r.sent6, 0, /*responses=*/false);
    check(probes4.size() == 3 && probes6.size() == 3,
          "three probes to 224.0.0.251 and three to ff02::fb");
    bool twins = probes4.size() == probes6.size();
    for(std::size_t i = 0; twins && i < probes6.size(); ++i) {
        twins = probes6[i].at == probes4[i].at && probes6[i].raw == probes4[i].raw
             && probes6[i].to == IpAddr{r.group6} && probes6[i].from == IpAddr{linkLocal}
             && probes6[i].dstPort == 5353;
    }
    check(
      twins,
      "each to ff02::fb from our link-local address, at the time of its IPv4 twin and the same");
    check(
      !probes6.empty() && probes6[0].authority.size() == 3
        && countType(probes6[0].authority, 1) == 1
        && std::ranges::equal(probes6[0].authority[0].data, ourAddress.octets)
        && aaaaOf(probes6[0].authority) == std::vector<Ipv6Address>{linkLocal, global}
        && std::ranges::all_of(probes6[0].authority,
                               [](ReadRecord const& record) { return record.klass == 1; }),
      "proposing every record: the A record and the whole AAAA RRSet, without the cache-flush bit");
    auto const announced4 = ofKind(r.sent, 0, /*responses=*/true);
    auto const announced6 = ofKind(r.sent6, 0, /*responses=*/true);
    check(announced4.size() == 2 && announced6.size() == 2
            && announced6[1].at - announced6[0].at == std::chrono::milliseconds{1000},
          "announced twice in each zone, a second apart");
    check(announced6.size() == 2 && announced4.size() == 2 && announced6[0].raw == announced4[0].raw
            && announced6[0].at == announced4[0].at && countType(announced6[0].answers, 1) == 1
            && aaaaOf(announced6[0].answers) == std::vector<Ipv6Address>{linkLocal, global}
            && announced6[0].to == IpAddr{r.group6} && announced6[0].from == IpAddr{linkLocal},
          "the same records in both: the A record and the AAAA RRSet, to ff02::fb from link-local");
    // Section 10.1's goodbye takes the records back where they were announced.
    auto const quiet4 = r.sent.size();
    auto const quiet6 = r.sent6.size();
    r.mdns.stop();
    r.collect();
    auto const bye4 = ofKind(r.sent, quiet4, /*responses=*/true);
    auto const bye6 = ofKind(r.sent6, quiet6, /*responses=*/true);
    check(bye4.size() == 1 && bye6.size() == 1 && bye6[0].raw == bye4[0].raw
            && !bye6[0].answers.empty() && bye6[0].answers[0].ttl == 0,
          "stop(): the goodbye in both zones");
}

// Section 6: "the destination address MUST be the mDNS IPv4 link-local multicast address 224.0.0.251 or its IPv6
// equivalent FF02::FB, except when generating a reply to a query that explicitly requested a unicast response" - the
// unicast-response bit (section 5.4), a legacy query (section 6.7), a direct unicast query (section 5.5). Each zone is
// "a connection to the logical "IPv6 Ethernet segment"" (section 20): the query's zone hears the answer. Section 11:
// a QU question from a source "for which the responder does not have any address with the same prefix on that
// interface" is answered "by multicast anyway".
void testAQueryIsAnsweredInItsZone() {
    std::printf(
      "an answer goes to the zone of its query (RFC 6762 sections 5.4, 6, 6.7, 11, 20)\n");
    Responding        r;
    Ipv6Address const linkLocal = linkLocalFromMac(r.link.stack.host.mac);
    Ipv6Address const querier{"fe80::60"};
    r.link.stack.host.v6Prefix = Ipv6Address{"2001:db8::"};   // the on-link prefix
    r.run(std::chrono::milliseconds{3000});
    // Its link address known: a unicast answer leaves at once, not behind a Neighbor Solicitation.
    r.link.stack.ndp.insert(querier, MacAddress{"02:00:00:00:00:60"}, FuzzClock::now());
    auto const answered = [&](auto const& ask) {
        r.run(std::chrono::milliseconds{1100});
        auto const from4 = r.sent.size();
        auto const from6 = r.sent6.size();
        ask();
        return std::pair{ofKind(r.sent, from4, true), ofKind(r.sent6, from6, true)};
    };
    auto const [v4, v6]
      = answered([&] { r.receiveFromV6(querier, r.group6, query("node.local")); });
    check(
      v4.empty() && v6.size() == 1 && v6[0].to == IpAddr{r.group6}
        && v6[0].from == IpAddr{linkLocal} && countType(v6[0].answers, 1) == 1
        && aaaaOf(v6[0].additional) == std::vector<Ipv6Address>{linkLocal},
      "a query to ff02::fb: answered to ff02::fb from our link-local address, not to 224.0.0.251");
    auto const [back4, back6] = answered([&] { r.receive(query("node.local")); });
    check(back6.empty() && back4.size() == 1 && back4[0].to == IpAddr{r.group},
          "a query to 224.0.0.251: answered there alone");
    auto const [qu4, qu6]
      = answered([&] { r.receiveFromV6(querier, r.group6, query("node.local", 1, 0x8001)); });
    check(qu4.empty() && qu6.size() == 1 && qu6[0].to == IpAddr{querier} && qu6[0].dstPort == 5353,
          "a QU question to ff02::fb from the link: answered to the querier, over IPv6");
    auto const [far4, far6] = answered([&] {
        r.receiveFromV6(Ipv6Address{"2001:db8:ffff::7"}, r.group6, query("node.local", 1, 0x8001));
    });
    check(far4.empty() && far6.size() == 1 && far6[0].to == IpAddr{r.group6},
          "a QU question from outside every on-link prefix: answered to ff02::fb");
    auto const [old4, old6] = answered(
      [&] { r.receiveFromV6(querier, r.group6, query("node.local", 1, 1, /*id=*/0x4d2e), 40123); });
    check(old4.empty() && old6.size() == 1 && old6[0].to == IpAddr{querier}
            && old6[0].dstPort == 40123 && old6[0].id == 0x4d2e && old6[0].question == "node.local",
          "a legacy query to ff02::fb: answered to the querier's address and port, with its ID");
}

// Section 6: a responder "MUST NOT ... multicast a record on a given interface until at least one second has elapsed
// since the last time that record was multicast on that particular interface" - and the two zones are two logical
// interfaces (section 20). One time for both held an IPv6 querier back a second behind an IPv4 one.
void testTheSecondBetweenMulticastsIsPerZone() {
    std::printf("one multicast a second, in each zone (RFC 6762 sections 6, 20)\n");
    Responding        r;
    Ipv6Address const querier{"fe80::60"};
    r.run(std::chrono::milliseconds{3000});
    auto const answers = [&](auto const& ask) {
        auto const from4 = r.sent.size();
        auto const from6 = r.sent6.size();
        ask();
        return ofKind(r.sent, from4, true).size() + 10 * ofKind(r.sent6, from6, true).size();
    };
    auto const ask4 = [&] { r.receive(query("node.local")); };
    auto const ask6 = [&] { r.receiveFromV6(querier, r.group6, query("node.local")); };
    check(answers(ask4) == 1, "a question to 224.0.0.251: answered there");
    r.run(std::chrono::milliseconds{100});
    check(answers(ask6) == 10, "the same question to ff02::fb 100 ms later: answered there too");
    r.run(std::chrono::milliseconds{100});
    auto const limited = r.link.stack.host.stats.mdnsAnswersLimited;
    check(answers(ask4) == 0 && answers(ask6) == 0
            && r.link.stack.host.stats.mdnsAnswersLimited == limited + 2,
          "within each zone's second: neither is answered again, both counted");
    r.run(std::chrono::milliseconds{800});
    check(answers(ask4) == 1 && answers(ask6) == 0,
          "a second after the IPv4 answer, 900 ms after the IPv6 one: the IPv4 zone answers");
    r.run(std::chrono::milliseconds{100});
    check(answers(ask6) == 10, "and 100 ms later the IPv6 zone");
}

// Section 20: "An IPv4-only host and an IPv6-only host behave as "ships that pass in the night"": a host without an
// IPv4 address is in the IPv6 zone alone, and is found there. Without one the responder sent nothing - no probe, so
// never the name either. Section 6.2: without an A record "the appropriate NSEC record SHOULD be placed into the
// additional section". An IPv4 address that comes later opens the other zone: section 8's "any other reason to believe
// that its network connectivity may have changed in some relevant way" - the name is asked for there, while the IPv6
// zone, "unrelated", keeps it and is answered; then it is announced in both.
void testWithoutIpv4TheIpv6ZoneServesTheName() {
    std::printf("IPv6 alone (RFC 6762 sections 6.2, 8, 20)\n");
    Responding        r{/*withIpv4=*/false};
    Ipv6Address const linkLocal = linkLocalFromMac(r.link.stack.host.mac);
    Ipv6Address const querier{"fe80::60"};
    r.run(std::chrono::milliseconds{3000});
    check(r.sent.empty() && framesFromTheUnspecifiedAddress(r) == 0,
          "nothing over IPv4: no address to send from");
    auto const probes = ofKind(r.sent6, 0, /*responses=*/false);
    check(probes.size() == 3 && probes[0].authority.size() == 1
            && aaaaOf(probes[0].authority) == std::vector<Ipv6Address>{linkLocal},
          "three probes to ff02::fb, proposing the AAAA record - no A record without an address");
    auto const announced = ofKind(r.sent6, 0, /*responses=*/true);
    check(
      r.mdns.established() && announced.size() == 2 && announced[0].answers.size() == 1
        && aaaaOf(announced[0].answers) == std::vector<Ipv6Address>{linkLocal}
        && announced[0].additional.size() == 1 && announced[0].additional[0].type == typeNsec
        && readNsec(announced[0], announced[0].additional[0]).types
             == std::vector<std::uint16_t>{typeAaaa},
      "the name is ours, announced to ff02::fb: the AAAA record, the NSEC that says there is no A");
    r.run(std::chrono::milliseconds{1100});
    auto const before = r.sent6.size();
    r.receiveFromV6(querier, r.group6, query("node.local", 1));
    auto const negative = ofKind(r.sent6, before, true);
    check(negative.size() == 1 && negative[0].answers.size() == 1
            && negative[0].answers[0].type == typeNsec && negative[0].to == IpAddr{r.group6},
          "an A question to ff02::fb: the NSEC, to ff02::fb");
    // A lease: the IPv4 zone opens.
    r.run(std::chrono::milliseconds{1100});
    auto const from4         = r.sent.size();
    auto const from6         = r.sent6.size();
    r.link.stack.host.ip     = ourAddress;
    r.link.stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};
    r.run(std::chrono::milliseconds{10});
    r.receiveFromV6(querier, r.group6, query("node.local", typeAaaa));
    r.receive(query("node.local"));
    auto const meanwhile4 = ofKind(r.sent, from4, true);
    auto const meanwhile6 = ofKind(r.sent6, from6, true);
    // The answer to the AAAA question - its record, the new A record beside it -, and no announcement before it:
    // the address change is announced once the IPv4 zone has been asked (section 8.4's announcement is section
    // 8.3's, which comes after the probing).
    check(r.mdns.established() && meanwhile4.empty() && meanwhile6.size() == 1
            && meanwhile6[0].answers.size() == 1
            && aaaaOf(meanwhile6[0].answers) == std::vector<Ipv6Address>{linkLocal}
            && countType(meanwhile6[0].additional, 1) == 1,
          "an IPv4 address later: the IPv6 zone is answered still, the IPv4 one not yet");
    r.run(std::chrono::milliseconds{3000});
    auto const again4 = ofKind(r.sent, from4, false);
    auto const again6 = ofKind(r.sent6, from6, false);
    auto const both   = ofKind(r.sent, from4, true);
    check(again4.size() == 3 && again6.empty() && !again4.empty() && again4[0].authority.size() == 2
            && countType(again4[0].authority, 1) == 1,
          "three probes to 224.0.0.251 alone, the A record among the proposed");
    check(r.mdns.established() && both.size() == 2 && countType(both[0].answers, 1) == 1
            && aaaaOf(both[0].answers) == std::vector<Ipv6Address>{linkLocal}
            && ofKind(r.sent6, from6, true).size() == 3
            && ofKind(r.sent6, from6, true)[1].raw == both[0].raw,
          "and then the name announced in both zones, with the A and the AAAA record");
}

// A change while the name is still asked for is in the announcement that follows, and is not announced again after it
// - at the start, after a link loss however long the responder has not looked, and in a zone that opened.
void testAnAddressChangeWhileTheNameIsAskedFor() {
    std::printf("an address change while the name is asked for (RFC 6762 sections 8, 8.4)\n");
    Ipv6Address const global{"2001:db8:1::50"};
    Ipv6Address const other{"2001:db8:2::50"};
    Ipv6Address const linkLocal = linkLocalFromMac(NetFuzz::FuzzConfig::mac);
    using Addresses             = std::vector<Ipv6Address>;
    auto const onceWith         = [](Responding& r, std::size_t from, Addresses const& v6) {
        auto const announced = responsesSince(r, from);
        return announced.size() == 2 && announced[1].at - announced[0].at == mdns::announceInterval
            && std::ranges::all_of(announced,
                                   [&](ReadMessage const& m) { return aaaaOf(m.answers) == v6; });
    };
    Responding r;
    r.runUntil(1, /*responses=*/false);
    (void)r.link.stack.host.setStaticV6Address(other);
    r.run(std::chrono::milliseconds{100});
    r.link.stack.host.removeV6Address(other);
    (void)r.link.stack.host.setStaticV6Address(global);
    r.run(std::chrono::milliseconds{4000});
    check(onceWith(r, 0, {linkLocal, global}),
          "at the start: announced once, with the last addresses");

    // The link was down for an hour, in which the services do not run, and the addresses are others.
    auto const lost = r.sent.size();
    FuzzClock::advance(std::chrono::hours{1});
    r.link.stack.host.removeV6Address(global);
    (void)r.link.stack.host.setStaticV6Address(other);
    r.mdns.linkChanged();
    r.run(std::chrono::milliseconds{4000});
    check(onceWith(r, lost, {linkLocal, other}), "after a link loss: once, with the new ones");

    // The IPv4 zone opens, and nobody has asked anything for more than a second, so that no spacing holds an
    // announcement back: none leaves in the IPv6 zone before the probes in the other are through (three, 250 ms
    // apart, and 250 ms after the last).
    Responding opened{/*withIpv4=*/false};
    opened.run(std::chrono::milliseconds{5000});
    auto const before6            = opened.sent6.size();
    opened.link.stack.host.ip     = ourAddress;
    opened.link.stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};
    opened.run(3 * mdns::probeInterval - std::chrono::milliseconds{50});
    check(ofKind(opened.sent6, before6, /*responses=*/true).empty(),
          "a zone that opened is asked for: nothing announced in the other meanwhile");
    opened.run(std::chrono::milliseconds{3000});
    check(ofKind(opened.sent6, before6, /*responses=*/true).size() == 2
            && ofKind(opened.sent, 0, /*responses=*/true).size() == 2,
          "and then in both, once");

    // The IPv4 zone opens and closes again before it has been asked in; the IPv6 zone lost an address meanwhile.
    Responding late{/*withIpv4=*/false};
    (void)late.link.stack.host.setStaticV6Address(global);
    late.run(std::chrono::milliseconds{3000});
    late.link.stack.host.ip     = ourAddress;
    late.link.stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};
    late.run(std::chrono::milliseconds{10});
    late.link.stack.host.removeV6Address(global);
    late.run(std::chrono::milliseconds{10});
    late.link.stack.host.ip     = Ipv4Address{};
    late.link.stack.host.subnet = SubnetMask{};
    auto const from6            = late.sent6.size();
    late.run(std::chrono::milliseconds{3000});
    auto const announced6 = ofKind(late.sent6, from6, /*responses=*/true);
    check(late.count(/*responses=*/false) == 0 && announced6.size() == 2
            && aaaaOf(announced6[0].answers) == Addresses{linkLocal},
          "in a zone that opened and closed unasked: the other zone hears of the change");

    // The IPv4 address goes and is back between two looks: the records are the announced ones, but the zone was
    // closed. It is asked for the name again, and the name is announced there.
    Responding again;
    again.run(std::chrono::milliseconds{3000});
    auto const told = again.sent.size();
    (void)again.link.stack.host.setStaticV6Address(global);
    for(int i = 0; i < 100 && again.sent.size() == told; ++i) {
        again.run(std::chrono::milliseconds{10});
    }
    again.run(
      30
      * mdns::
        addressLook);   // the last of these passes looks: the next look is a whole interval away
    auto const settled       = again.sent.size();
    again.link.stack.host.ip = Ipv4Address{};
    again.run(std::chrono::milliseconds{10});
    again.link.stack.host.ip = ourAddress;
    again.run(std::chrono::milliseconds{4000});
    check(ofKind(again.sent, settled, /*responses=*/false).size() == mdns::probes
            && ofKind(again.sent, settled, /*responses=*/true).size() == 2,
          "an address gone and back between two looks: its zone is asked and announced in");
}

// Section 9: a conflicting record "in any of the Resource Record Sections" of "any Multicast DNS response"; section
// 8.1: "any answer containing a record with that name, of any type, MUST be considered a conflicting response";
// section 8.2's tie. Section 14: "In the event of a name conflict on *any* interface, a host should configure a new
// host name" - the IPv6 zone renames as the IPv4 one does. Not joined, the responder never heard the IPv6 zone.
void testAConflictInTheIpv6ZoneRenames() {
    std::printf("a conflict in the IPv6 zone (RFC 6762 sections 8.1, 8.2, 9, 14)\n");
    Ipv6Address const other{"fe80::60"};
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receiveFromV6(other, r.group6, answerFor("node.local", r.peer));
        check(r.mdns.name() == DnsName::fromText("node-2.local") && !r.mdns.established()
                && r.link.stack.host.stats.mdnsConflicts == 1
                && r.link.stack.host.stats.mdnsRenames == 1,
              "an answer for the name to ff02::fb while we ask for it: the next name is asked for");
        auto const from = r.sent6.size();
        r.run(std::chrono::milliseconds{1300});
        auto const announced = ofKind(r.sent6, from, true);
        check(r.mdns.established() && !announced.empty() && !announced[0].answers.empty()
                && announced[0].answers[0].owner == "node-2.local",
              "and the new name announced to ff02::fb");
    }
    {
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        r.receiveFromV6(
          other,
          r.group6,
          responseWith("node.local", typeAaaa, 120, bytesOf(Ipv6Address{"fe80::99"})));
        check(r.mdns.conflictDetected() && !r.mdns.established(),
              "our name with another AAAA record to ff02::fb once it is ours: back to probing");
    }
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        auto const before = r.count(/*responses=*/false);
        r.receiveFromV6(other, r.group6, probeFor("node.local", Ipv4Address{"192.0.2.60"}));
        r.run(std::chrono::milliseconds{990});
        check(r.count(/*responses=*/false) == before && !r.mdns.established(),
              "another host's probe to ff02::fb with later data: a second's wait");
    }
}

// A probe with the given records in its Authority Section, in the order given (section 8.2).
[[nodiscard]] std::vector<std::byte>
probeWith(std::string_view                                      name,
          std::vector<std::pair<std::uint16_t,
                                std::vector<std::byte>>> const& records) {
    std::vector<std::byte> m;
    for(std::uint16_t const field :
        std::array<std::uint16_t, 6>{0, 0, 1, 0, static_cast<std::uint16_t>(records.size()), 0})
    {
        put16(m, field);
    }
    putName(m, name);
    put16(m, 255);
    put16(m, 0x8001);
    for(auto const& [type, data] : records) { putRecord(m, name, type, 120, data); }
    return m;
}

// Section 8.2.1: "the host's records and the tiebreaker records from the message are each sorted into order, and then
// compared pairwise ... If either list of records runs out of records before any difference is found, then the list
// with records remaining is deemed to have won the tiebreak." Ours are the A record and the whole AAAA RRSet; the
// link-local address took no part, so a probe with our A record and any AAAA one won against us, and a host with the
// link-local address alone had no record to compare at all.
void testATieComparesEveryRecord() {
    std::printf("a tie broken by every record (RFC 6762 section 8.2.1)\n");
    Ipv6Address const before{"fe80::ff"};   // octet 11 0x00 against our link-local address's 0xff
    Ipv6Address const after{"fe80::1:0:0:0"};   // octet 9 0x01 against our 0x00
    auto const        keeps = [](Responding& r) {
        r.run(std::chrono::milliseconds{800});
        return r.mdns.established() && r.count(/*responses=*/false) == 3;
    };
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receive(probeWith("node.local",
                            {
                              {typeAaaa,     bytesOf(before)},
                              {       1, bytesOf(ourAddress)}
        }));
        check(keeps(r),
              "our A record and an earlier AAAA one, listed out of order: ours win, the probing "
              "goes on");
    }
    {
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receive(probeWith("node.local",
                            {
                              {       1, bytesOf(ourAddress)},
                              {typeAaaa,      bytesOf(after)}
        }));
        check(!keeps(r), "our A record and a later AAAA one: theirs win, ours wait");
    }
    {
        // Two AAAA records, ours sorted (2001:db8::50, then the link-local one) against theirs: the second pair
        // differs, ::50 before ::51.
        Responding r;
        (void)r.link.stack.host.setStaticV6Address(Ipv6Address{"2001:db8::50"});
        r.runUntil(1, /*responses=*/false);
        r.receive(probeWith("node.local",
                            {
                              {typeAaaa, bytesOf(linkLocalFromMac(r.link.stack.host.mac))},
                              {       1,                              bytesOf(ourAddress)},
                              {typeAaaa,             bytesOf(Ipv6Address{"2001:db8::51"})}
        }));
        check(!keeps(r), "the whole RRSet, sorted: a later global address of theirs wins");
    }
    {
        // Section 8.2: "If the host finds that its own data is lexicographically later ... it simply ignores the
        // other host's probe" - and identical data is no tie at all; a host whose probe echoes back proposes it.
        Responding r;
        r.runUntil(1, /*responses=*/false);
        r.receive(probeWith("node.local",
                            {
                              {typeAaaa, bytesOf(r.link.stack.host.v6LinkLocal)},
                              {       1,                    bytesOf(ourAddress)}
        }));
        check(keeps(r),
              "the same records as ours, listed out of order: no tie, the probing goes on");
    }
    {
        Responding r{/*withIpv4=*/false};
        r.run(std::chrono::milliseconds{260});   // the first probe, to ff02::fb
        r.receiveFromV6(
          Ipv6Address{
            "fe80::60"
        },
          r.group6,
          probeWith("node.local", {{typeAaaa, bytesOf(before)}}));
        r.run(std::chrono::milliseconds{800});
        check(r.mdns.established() && ofKind(r.sent6, 0, /*responses=*/false).size() == 3,
              "IPv6 alone, an earlier AAAA record against our link-local one: ours win");
    }
}

// Section 20: the zones are "unrelated", each "the logical "IPv4 Ethernet segment"" or the IPv6 one. One that opens
// while the name is ours in the other has it asked for there - its own probes (section 8.1), its own tie (8.2), its
// own conflict - while the other keeps it and is announced in. One that closes again before its probes is asked in no
// more: nothing leaves from 0.0.0.0 (RFC 1122 section 3.2.1.3 (a)).
void testAZoneThatOpensIsAskedInAlone() {
    std::printf("a zone that opens while the name is ours (RFC 6762 sections 8.1, 8.2, 20)\n");
    auto const lease = [](Responding& r) {
        r.link.stack.host.ip     = ourAddress;
        r.link.stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};
    };
    {
        Responding r{/*withIpv4=*/false};
        // The name ours in the IPv6 zone and its first announcement out: the second follows a second later.
        for(int i = 0; i < 300 && ofKind(r.sent6, 0, /*responses=*/true).empty(); ++i) {
            r.run(std::chrono::milliseconds{10});
        }
        lease(r);
        r.runUntil(1, /*responses=*/false);   // the first probe to 224.0.0.251
        r.receive(probeFor("node.local", Ipv4Address{"192.0.2.60"}));   // later data than ours
        r.run(std::chrono::milliseconds{990});
        check(r.count(/*responses=*/false) == 1 && r.count(/*responses=*/true) == 0
                && r.mdns.established() && ofKind(r.sent6, 0, /*responses=*/true).size() == 2,
              "a tie lost in the IPv4 zone: a second's wait there; the IPv6 zone keeps the name, "
              "its second "
              "announcement goes there alone");
        r.run(std::chrono::milliseconds{2000});
        check(r.count(/*responses=*/false) == 4 && r.count(/*responses=*/true) == 2
                && r.mdns.name() == DnsName::fromText("node.local"),
              "then three probes more, and the name announced there");
    }
    {
        Responding r{/*withIpv4=*/false};
        r.run(std::chrono::milliseconds{3000});
        lease(r);
        r.runUntil(1, /*responses=*/false);
        r.receive(answerFor("node.local", r.peer));
        check(r.mdns.name() == DnsName::fromText("node-2.local") && !r.mdns.established()
                && r.link.stack.host.stats.mdnsRenames == 1,
              "an answer for the name in the IPv4 zone while it is asked for there: the next name");
        auto const from6 = r.sent6.size();
        r.run(std::chrono::milliseconds{1300});
        check(r.mdns.established() && ofKind(r.sent6, from6, false).size() == 3,
              "asked for in both zones");
    }
    {
        Responding r{/*withIpv4=*/false};
        r.run(std::chrono::milliseconds{3000});
        lease(r);
        r.run(
          std::chrono::milliseconds{10});   // the zone opened; its first probe is up to 250 ms away
        r.link.stack.host.ip     = Ipv4Address{};
        r.link.stack.host.subnet = SubnetMask{};
        auto const from6         = r.sent6.size();
        auto const refused       = r.counter("ip_no_source");
        r.run(std::chrono::milliseconds{2000});
        check(framesFromTheUnspecifiedAddress(r) == 0 && r.count(/*responses=*/false) == 0
                && ofKind(r.sent6, from6, false).empty() && r.mdns.established(),
              "the IPv4 address gone again before its probes: nothing asked, the IPv6 zone keeps "
              "the name");
        check(r.counter("ip_no_source") == refused, "and nothing handed to IP for it to refuse");
    }
}

// Section 6.6 asks for a record "with the same name, rrtype, and rrclass as one of A's resource records, and
// *identical* rdata": a record of our name of a type we have no record of is no copy of ours, whatever its TTL.
void testARecordOfAnotherTypeIsNoCopyOfOurs() {
    std::printf("a record of another type with a short TTL (RFC 6762 section 6.6)\n");
    for(std::uint16_t const type : {std::uint16_t{16}, std::uint16_t{13}}) {   // TXT, HINFO
        Responding r;
        r.run(std::chrono::milliseconds{3000});
        auto const                   from4 = r.sent.size();
        auto const                   from6 = r.sent6.size();
        std::vector<std::byte> const data{std::byte{1}, std::byte{'x'}};
        r.receive(responseWith("node.local", type, 0, data));
        r.run(std::chrono::milliseconds{3000});
        check(responsesSince(r, from4).empty() && ofKind(r.sent6, from6, /*responses=*/true).empty()
                && !r.mdns.conflictDetected(),
              type == 16 ? "a TXT record of our name with TTL 0 from another host: no announcement"
                         : "an HINFO record of our name with TTL 0: no announcement");
    }
}

// Section 8.2: the host "consults the Authority Section of that query. If it finds any resource record(s) there which
// answers the query" - our name's. A host that probes for its name and a service in one message (section 8.1: "a host
// can simultaneously probe for uniqueness of its "A" record and all its SRV records [RFC6763] in the same query
// message") proposes records of the other name too; they take no part in our tie.
void testATieComparesTheRecordsOfOurNameAlone() {
    std::printf("a tie compares the records of our name alone (RFC 6762 sections 8.1, 8.2)\n");
    Responding r;
    r.runUntil(1, /*responses=*/false);
    std::vector<std::byte> m;
    for(std::uint16_t const field : std::array<std::uint16_t, 6>{0, 0, 2, 0, 3, 0}) {
        put16(m, field);
    }
    putName(m, "node.local");
    put16(m, 255);
    put16(m, 0x8001);
    putName(m, "printer._ipp._tcp.local");
    put16(m, 255);
    put16(m, 0x8001);
    putRecord(m, "node.local", 1, 120, bytesOf(ourAddress));
    putRecord(m, "node.local", typeAaaa, 120, bytesOf(r.link.stack.host.v6LinkLocal));
    // An SRV record (RFC 2782: priority, weight, port, target) - type 33 sorts behind ours.
    std::vector<std::byte> srv{std::byte{0},
                               std::byte{0},
                               std::byte{0},
                               std::byte{0},
                               std::byte{0x02},
                               std::byte{0x77}};
    putName(srv, "node.local");
    putRecord(m, "printer._ipp._tcp.local", 33, 120, srv);
    r.receive(m);
    r.run(std::chrono::milliseconds{800});
    check(r.mdns.established() && r.count(/*responses=*/false) == 3,
          "our own records and another name's SRV record: no tie, the probing goes on");
}

// Section 10.1: a goodbye takes back what was announced. In a zone that opened and is still being asked in, the name
// was never announced; the goodbye goes to the zone that has it.
void testTheGoodbyeSkipsAZoneStillAskedIn() {
    std::printf("stop() while a zone is asked in (RFC 6762 sections 10.1, 20)\n");
    Responding r{/*withIpv4=*/false};
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.host.ip     = ourAddress;
    r.link.stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};
    r.runUntil(1, /*responses=*/false);   // the first probe to 224.0.0.251
    auto const from4 = r.sent.size();
    auto const from6 = r.sent6.size();
    r.mdns.stop();
    r.collect();
    check(ofKind(r.sent, from4, /*responses=*/true).empty()
            && ofKind(r.sent6, from6, /*responses=*/true).size() == 1,
          "the goodbye to ff02::fb alone, not to 224.0.0.251 where the name is still asked for");
}

// Section 8.1 in a zone that opens: "first wait for a short random delay time, uniformly distributed in the range
// 0-250 ms", then "250 ms after the first query, the host should send a second; then, 250 ms after that, a third".
void testAZoneThatOpensProbesOnTime() {
    std::printf("the probes of a zone that opens (RFC 6762 section 8.1)\n");
    Responding r{/*withIpv4=*/false};
    r.run(std::chrono::milliseconds{3000});
    r.link.stack.host.ip     = ourAddress;
    r.link.stack.host.subnet = SubnetMask{Ipv4Address{"255.255.255.0"}};
    r.run(std::chrono::milliseconds{260});
    auto const first = ofKind(r.sent, 0, /*responses=*/false);
    r.run(std::chrono::milliseconds{500});
    auto const all = ofKind(r.sent, 0, /*responses=*/false);
    check(first.size() == 1 && all.size() == 3
            && all[1].at - all[0].at == std::chrono::milliseconds{250}
            && all[2].at - all[1].at == std::chrono::milliseconds{250},
          "the first probe to 224.0.0.251 within 250 ms of the lease, the next two 250 ms apart");
}

}   // namespace

int main() {
    std::printf("mDNS responder tests\n");
    testAStartIsThreeProbesAndThenTheAnnouncement();
    testAResponderStoppedWhileItAsksSaysNothing();
    testAnAnswerDuringProbingMeansAnotherName();
    testASimultaneousProbeIsATieItsDataBreaks();
    testAConflictLaterGoesBackToProbing();
    testFifteenConflictsInTenSecondsSlowTheProbing();
    testWithoutAnIpv4AddressNothingLeavesFromTheUnspecifiedAddress();
    testWithoutAnIpv4AddressADirectQueryOverIpv6IsAnswered();
    testAnAnswerFromOffTheLinkTakesNoName();
    testAnAnswerFromOffTheLinkTakesNoNameOverIpv6();
    testAQuerySentToUsFromOffTheLinkIsIgnored();
    testAUnicastAnswerOffOurSubnetIsMulticastInstead();
    testALegacyQueryOffOurSubnetIsStillAnsweredToTheQuerier();
    testAQuerySentToUsIsAnsweredToTheQuerier();
    testAnAnswerFromAnotherPortTakesNoName();
    testAProbeIsDefendedAtOnce();
    testALegacyAnswerRepeatsTheQuestion();
    testAUnicastAnswerIsTakenOnlySoonAfterAProbe();
    testWithoutProbingNoUnicastAnswerIsTaken();
    testAHostWithoutAnAddressIsNotUs();
    testWithoutAnAddressTheNameIsNotTakenUnasked();
    testAQueryInAZoneWithoutAnAddressDrawsNoAnswer();
    testAnOpcodeOrAResponseCodeMeansSilence();
    testAQuestionInClassAnyIsAnswered();
    testAResponseWithAQuestionIsJudgedByItsRecords();
    testAConflictInAnyRecordSectionCounts();
    testAProbeIsAnsweredAQuarterSecondAfterTheLastMulticast();
    testAnAnnouncementIsAMulticastOfTheRecord();
    testATypeWeHaveNoRecordOfIsAnsweredWithAnNsec();
    testAnAQuestionWithoutAnIpv4AddressIsAnsweredWithAnNsec();
    testWithoutProbingThereIsNoNegativeAnswer();
    testAnAddressAnswerCarriesTheOtherFamily();
    testALegacyNegativeAnswer();
    testAKnownAnswerIsNotAnsweredAgain();
    testOurRecordWithAShortTtlIsAnnouncedAgain();
    testTheAaaaRecordsAreEveryValidAddress();
    testALinkLocalAddressIsDefended();
    testAnAddressChangeIsAnnounced();
    testEveryAddressChangeIsNoticed();
    testAnAddressChangeWhileTheNameIsAskedFor();
    testTheIpv6GroupIsJoined();
    testProbesAndAnnouncementsGoToBothZones();
    testAQueryIsAnsweredInItsZone();
    testTheSecondBetweenMulticastsIsPerZone();
    testWithoutIpv4TheIpv6ZoneServesTheName();
    testAConflictInTheIpv6ZoneRenames();
    testATieComparesEveryRecord();
    testAZoneThatOpensIsAskedInAlone();
    testARecordOfAnotherTypeIsNoCopyOfOurs();
    testATieComparesTheRecordsOfOurNameAlone();
    testTheGoodbyeSkipsAZoneStillAskedIn();
    testAZoneThatOpensProbesOnTime();

    Ipv4Address const ours{"192.0.2.50"};
    Ipv4Address const peer{"192.0.2.60"};
    Ipv4Address const group{"224.0.0.251"};
    MacAddress const  groupMac{"01:00:5e:00:00:fb"};

    // ------------------------------------------------------- announcing
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        using Stack             = NetFuzz::NullLink::Stack;
        MdnsResponder<Stack, FuzzClock, FuzzTraits> mdns{stack};
        // The IPv4 zone alone (no link-local address, so no IPv6 one): what is read below is the last frame.
        stack.host.v6LinkLocal = Ipv6Address{};

        check(mdns.start("pico"), "the responder starts");
        check(mdns.name() == DnsName::fromText("pico.local"), "and claims <hostname>.local");

        probed(mdns);
        check(parseAnswer(link.lastFrame).found,
              "when it has asked for the name it announces itself without being asked");

        auto const sent = parseAnswer(link.lastFrame);
        check(sent.found, "the announcement carries an A record");
        check(sent.name == DnsName::fromText("pico.local"), "for our name");
        check(sent.addr == ours, "with our address");
        check(sent.authoritative, "marked authoritative");
        check((sent.klass & 0x8000) != 0,
              "with the cache-flush bit, so stale entries are replaced");
        check(sent.ttl == 120, "and the 120 s TTL RFC 6762 asks for");

        // A second announcement follows, because the first may be lost.
        FuzzClock::advance(std::chrono::milliseconds{1100});
        auto const before2 = link.transmitted;
        mdns.service(NetFuzz::tick());
        check(link.transmitted == before2 + 1, "a second announcement follows a second later");

        // ... and then it goes quiet.
        FuzzClock::advance(std::chrono::milliseconds{5000});
        auto const before3 = link.transmitted;
        mdns.service(NetFuzz::tick());
        check(link.transmitted == before3, "after which it stops announcing");
    }

    // ------------------------------------------------------- answering
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        using Stack             = NetFuzz::NullLink::Stack;
        MdnsResponder<Stack, FuzzClock, FuzzTraits> mdns{stack};
        (void)mdns.start("pico");
        probed(mdns);
        mdns.service(NetFuzz::tick());
        FuzzClock::advance(std::chrono::milliseconds{5000});
        mdns.service(NetFuzz::tick());
        FuzzClock::advance(std::chrono::milliseconds{5000});
        mdns.service(NetFuzz::tick());   // announcements done

        // Each query a second after the last: RFC 6762 section 6 allows one
        // multicast answer per record per second, and the responder enforces
        // it (see the rate-limit case below).
        auto const ask = [&](std::vector<std::byte> const& q) {
            FuzzClock::advance(std::chrono::milliseconds{1100});
            auto f = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{q});
            link.receive(std::span<std::byte>{f});
            mdns.service(NetFuzz::tick());
        };

        auto const before = link.transmitted;
        ask(query("pico.local"));
        check(link.transmitted == before + 1, "a query for our name is answered");
        auto const sent = parseAnswer(link.lastFrame);
        check(sent.found && sent.addr == ours, "with our address");

        // Everything below must produce silence.
        auto const quiet = link.transmitted;
        ask(query("other.local"));
        check(link.transmitted == quiet, "a query for someone else's name is ignored");

        // RFC 6762 section 6.2: "all addresses that are valid on the interface", the link-local one among them -
        // the querier on the same link can use it. Before, the responder stayed silent until there was a global one.
        ask(query("pico.local", /*qtype=*/28));   // AAAA, no global v6 yet
        check(link.transmitted == quiet + 1
                && loadBigEndian<std::uint16_t>(std::span<std::byte const>{link.lastFrame},
                                                14 + 20 + 8 + 6)
                     == 1,
              "an AAAA query with no global v6 address: answered with the link-local one");
        auto const silent = link.transmitted;

        ask(query("pico.local", 1, /*qclass=*/3));   // CHAOS class
        check(link.transmitted == silent, "a query in another class is ignored");

        // ANY (255) is how a querier asks for everything - that one we answer.
        ask(query("pico.local", 255));
        check(link.transmitted == silent + 1, "an ANY query is answered");

        // Give the host a global v6 address and the AAAA answer appears.
        Ipv6Address global{};
        global.bytes[0]  = std::byte{0x20};
        global.bytes[1]  = std::byte{0x01};
        global.bytes[15] = std::byte{0x42};
        check(stack.host.setStaticV6Address(global), "the fixture can set a global v6 address");

        auto const v6Before = link.transmitted;
        ask(query("pico.local", /*qtype=*/28));
        check(link.transmitted == v6Before + 1, "an AAAA query is answered once a global exists");
        {
            // Both addresses: the link-local one first, then the global one (sections 6.2 and 10.2).
            auto const msg = std::span<std::byte const>{link.lastFrame}.subspan(14 + 20 + 8);
            check(loadBigEndian<std::uint16_t>(msg, dns::anCountOffset) == 2,
                  "the AAAA answer carries two records");
            DnsReader r{msg, dns::headerSize};
            DnsName   owner{};
            check(r.name(owner) && owner == mdns.name(), "for our name");
            auto const type  = r.read<std::uint16_t>();
            auto const klass = r.read<std::uint16_t>();
            auto const ttl   = r.read<std::uint32_t>();
            auto const rdlen = r.read<std::uint16_t>();
            check(type && *type == 28 && rdlen && *rdlen == 16, "as a 16-byte AAAA record");
            (void)klass;
            (void)ttl;
            check(r.pos + 16 <= msg.size() && msg[r.pos] == std::byte{0xfe},
                  "the first carrying the link-local address");
            r.pos += 16;
            DnsName second{};
            check(r.name(second) && second == mdns.name() && r.read<std::uint16_t>() == 28
                    && r.read<std::uint16_t>() && r.read<std::uint32_t>()
                    && r.read<std::uint16_t>() == 16 && r.pos + 16 <= msg.size()
                    && msg[r.pos] == std::byte{0x20} && msg[r.pos + 15] == std::byte{0x42},
                  "the second the global address");
        }

        // ANY now carries both records in one message.
        auto const anyBefore = link.transmitted;
        ask(query("pico.local", 255));
        check(link.transmitted == anyBefore + 1, "an ANY query is still one message");
        {
            auto const msg = std::span<std::byte const>{link.lastFrame}.subspan(14 + 20 + 8);
            check(loadBigEndian<std::uint16_t>(msg, dns::anCountOffset) == 3,
                  "which now carries the A and both AAAA records");
        }
    }

    // ------------------------------------------------------ conflicts
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        using Stack             = NetFuzz::NullLink::Stack;
        MdnsResponder<Stack, FuzzClock, FuzzTraits> mdns{stack};
        (void)mdns.start("pico");
        probed(mdns);

        check(!mdns.conflictDetected(), "no conflict to begin with");

        // Someone else answering for our name, with a different address.
        auto const other = answer("pico.local", 192, 0, 2, 77);
        auto       f     = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{other});
        link.receive(std::span<std::byte>{f});
        mdns.service(NetFuzz::tick());
        check(mdns.conflictDetected(), "another host claiming our name is detected");
    }

    // A response for a *different* name is not a conflict.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        using Stack             = NetFuzz::NullLink::Stack;
        MdnsResponder<Stack, FuzzClock, FuzzTraits> mdns{stack};
        (void)mdns.start("pico");
        probed(mdns);

        auto const other = answer("printer.local", 192, 0, 2, 78);
        auto       f     = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{other});
        link.receive(std::span<std::byte>{f});
        mdns.service(NetFuzz::tick());
        check(!mdns.conflictDetected(), "another host's own name is not a conflict");
    }

    // ------------------------------------------- malformed input is survived
    // The same parser the DNS client uses, so the compression-pointer attacks
    // are already covered - but a responder reads attacker-controlled bytes
    // from the whole link, not just from a server it chose.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        using Stack             = NetFuzz::NullLink::Stack;
        MdnsResponder<Stack, FuzzClock, FuzzTraits> mdns{stack};
        (void)mdns.start("pico");
        probed(mdns);

        std::vector<std::vector<std::byte>> junk;
        junk.emplace_back();                  // empty
        junk.emplace_back(4, std::byte{0});   // truncated header
        {                                     // a question count that lies
            std::vector<std::byte> m;
            put16(m, 0);
            put16(m, 0);
            put16(m, 99);
            put16(m, 0);
            put16(m, 0);
            put16(m, 0);
            junk.push_back(m);
        }
        {   // a self-referential compression pointer
            std::vector<std::byte> m;
            put16(m, 0);
            put16(m, 0);
            put16(m, 1);
            put16(m, 0);
            put16(m, 0);
            put16(m, 0);
            m.push_back(std::byte{0xc0});
            m.push_back(std::byte{12});
            put16(m, 1);
            put16(m, 1);
            junk.push_back(m);
        }
        // Let the two startup announcements go out first, so the only frames
        // that could follow are replies to the junk.
        mdns.service(NetFuzz::tick());
        link.tick(std::chrono::seconds{2});
        mdns.service(NetFuzz::tick());
        auto const quiet = link.transmitted;
        for(auto const& j : junk) {
            auto f = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{j});
            link.receive(std::span<std::byte>{f});
            mdns.service(NetFuzz::tick());
        }
        // Surviving is what the sanitizers prove; what this asserts is that
        // none of it was *answered* - a malformed query that draws a
        // multicast reply is a reflector.
        check(link.transmitted == quiet, "malformed mDNS messages are survived and draw no reply");

        // And the responder still works afterwards - a second after the announcement, which multicast the
        // record as an answer would (RFC 6762 section 6).
        FuzzClock::advance(std::chrono::milliseconds{1000});
        auto const before = link.transmitted;
        auto       q      = query("pico.local");
        auto       f      = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{q});
        link.receive(std::span<std::byte>{f});
        mdns.service(NetFuzz::tick());
        check(link.transmitted > before, "and it still answers a valid query afterwards");
    }

    // ------------------------------------------- legacy unicast, rate, multi
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto&             stack = link.stack;
        using Stack             = NetFuzz::NullLink::Stack;
        MdnsResponder<Stack, FuzzClock, FuzzTraits> mdns{stack};
        (void)mdns.start("pico");
        probed(mdns);
        mdns.service(NetFuzz::tick());
        FuzzClock::advance(std::chrono::milliseconds{5000});
        mdns.service(NetFuzz::tick());
        FuzzClock::advance(std::chrono::milliseconds{5000});
        mdns.service(NetFuzz::tick());   // announcements done
        stack.arp.insert(peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());

        // RFC 6762 section 6.7: a query from a port other than 5353 is a
        // legacy resolver. Its answer is unicast to it, echoes its ID, has a
        // TTL of at most 10 and no cache-flush bit. All four were wrong
        // and the host suite's probe did not check.
        FuzzClock::advance(std::chrono::milliseconds{1100});
        link.lastFrame.clear();
        auto q = query("pico.local", 1, 1, /*id=*/0x4d2e);
        auto f = mdnsFrame(groupMac,
                           peer,
                           group,
                           std::span<std::byte const>{q},
                           /*sourcePort=*/40123);
        link.receive(std::span<std::byte>{f});
        mdns.service(NetFuzz::tick());
        auto const legacy = parseAnswer(link.lastFrame);
        check(legacy.found, "a legacy query is answered");
        check(legacy.id == 0x4d2e, "echoing its transaction id");
        check(legacy.dst == peer && legacy.dstPort == 40123,
              "unicast to the querier's address and port");
        check(legacy.ttl <= 10, "with a TTL of at most ten seconds");
        check((legacy.klass & 0x8000) == 0, "and no cache-flush bit");

        // Section 6: multicast answers for a record at most once per second.
        FuzzClock::advance(std::chrono::milliseconds{1100});
        auto const before = link.transmitted;
        for(int i = 0; i < 20; ++i) {
            auto qq = query("pico.local");
            auto ff = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{qq});
            link.receive(std::span<std::byte>{ff});
            mdns.service(NetFuzz::tick());
        }
        check(link.transmitted == before + 1,
              "twenty multicast queries in an instant draw one multicast answer");
        FuzzClock::advance(std::chrono::milliseconds{1100});
        auto qq = query("pico.local");
        auto ff = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{qq});
        link.receive(std::span<std::byte>{ff});
        mdns.service(NetFuzz::tick());
        check(link.transmitted == before + 2, "and one more a second later");

        // A and AAAA in one message: both records in one answer.
        Ipv6Address global{};
        std::ranges::copy(Ipv6Address{"2001:db8::"}.bytes, global.bytes.begin());
        global.bytes[15] = std::byte{0x50};
        (void)stack.host.setStaticV6Address(global);
        FuzzClock::advance(std::chrono::milliseconds{1100});
        std::vector<std::byte> two;
        put16(two, 0);
        put16(two, 0);
        put16(two, 2);   // two questions
        put16(two, 0);
        put16(two, 0);
        put16(two, 0);
        auto const name = DnsName::fromText("pico.local").value_or(DnsName{});
        for(int k = 0; k < 2; ++k) {
            auto const wire = name.wire();
            two.insert(two.end(), wire.begin(), wire.end());
            put16(two, k == 0 ? 1 : 28);
            put16(two, 1);
        }
        link.lastFrame.clear();
        auto f2 = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{two});
        link.receive(std::span<std::byte>{f2});
        mdns.service(NetFuzz::tick());
        auto const& ans = link.lastFrame;
        check(ans.size() > 14 + 20 + 8 + 12
                && loadBigEndian<std::uint16_t>(std::span<std::byte const>{ans}, 14 + 20 + 8 + 6)
                     == 3,
              "a message asking A and AAAA gets every record in one answer");

        // A latched conflict can be cleared by the application.
        auto const other = answer("pico.local", 192, 0, 2, 77);
        auto       f3    = mdnsFrame(groupMac, peer, group, std::span<std::byte const>{other});
        link.receive(std::span<std::byte>{f3});
        mdns.service(NetFuzz::tick());
        check(mdns.conflictDetected(), "a conflict is detected");
        mdns.clearConflict();
        check(!mdns.conflictDetected(), "and can be cleared by the application");

        // stop(): goodbye records with TTL 0 (RFC 6762 section 10.1), then
        // the port is given back.
        // The conflict above sent the responder back to asking for its name (section 9); nobody defends it
        // here, so a second later it is ours again - and only a name that is ours is taken back.
        probed(mdns);
        link.keepFrames = true;
        link.frames.clear();
        mdns.stop();
        // Two records (A and AAAA) in the goodbye, one to each zone, and behind them the Leave Group and the Done
        // for the two groups; read the first record's TTL of the one over IPv4 (RFC 791 section 3.1: protocol 17
        // at octet 9).
        bool bye = false;
        for(auto const& bf : link.frames) {
            if(bf.size() <= 14 + 20 + 8 + 12 || loadBigEndian<std::uint16_t>(bf, 12) != 0x0800
               || bf[14 + 9] != std::byte{17})
            {
                continue;
            }
            auto const msg = std::span<std::byte const>{bf}.subspan(14 + 20 + 8);
            auto const an  = loadBigEndian<std::uint16_t>(msg, dns::anCountOffset);
            DnsReader  r{msg, dns::headerSize};
            DnsName    n{};
            if(an >= 1 && r.name(n)) {
                (void)r.read<std::uint16_t>();
                (void)r.read<std::uint16_t>();
                auto const ttl = r.read<std::uint32_t>();
                bye            = ttl.has_value() && *ttl == 0;
            }
        }
        check(bye, "stop() sends a goodbye: our records with TTL 0");
        check(!mdns.started(), "and the responder is stopped");
        auto const reopened = stack.openUdp(5353, PortClass::service);
        check(static_cast<bool>(reopened), "and the port is free again");
    }

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

// Fuzz the application-protocol clients and responders that parse unauthenticated
// UDP from the whole link - SNTP, PTP, mDNS, the DHCPv6 client - plus the HTTP
// text helpers that decode a browser's form, and a bound UDP socket's own
// receive path. None of these had a fuzz target: fuzz_dns and
// fuzz_dhcp drive their state machines, the rest were trusted.
//
// One target, dispatched on the first input byte, because each component's
// harness is ten lines and a target per component would be eight near-identical
// files. Each component is driven through the REAL stack: the message arrives as
// an Ethernet frame and reaches the parser the way a peer's would, with the
// identifiers the parser keys on (SNTP originate timestamp, DHCPv6 txid, PTP
// identity) spliced in - the fuzz_dns lesson: without the splice the fuzzer
// spends its budget on one comparison.
//
// The mDNS responder has an oracle beyond the sanitizers: every message it sends is judged by RFC 6762's rules
// (MdnsJudge, at the mDNS case), and the responder is stepped past its probing so that a query is answered at all.
// The hand-made seeds that reach each rule: fuzz_services_seeds.py.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Dhcpv6.hpp"
#include "kvasir/Net/HttpText.hpp"
#include "kvasir/Net/Mdns.hpp"
#include "kvasir/Net/Ptp.hpp"
#include "kvasir/Net/Sntp.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

using Stack = NetFuzz::NullLink::Stack;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};
MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  peerMac{"02:00:00:00:00:02"};

// Ethernet + IPv4 + UDP from the peer to `dst`:`dport`, UDP checksum 0 (legal
// for IPv4, and one less thing the fuzzer has to get right).
[[nodiscard]] std::vector<std::byte> udp4(std::span<std::uint8_t const> payload,
                                          Ipv4Address                   dst,
                                          std::uint16_t                 sport,
                                          std::uint16_t                 dport,
                                          MacAddress const&             dstMac,
                                          Ipv4Address                   src = peerIp) {
    std::vector<std::byte> f(14 + 20 + 8 + payload.size(), std::byte{0});
    std::ranges::copy(dstMac.octets, f.begin());
    std::ranges::copy(peerMac.octets, f.begin() + 6);
    storeBigEndian<std::uint16_t>(f, 12, 0x0800);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + 8 + payload.size()));
    ip[8] = std::byte{64};
    ip[9] = std::byte{17};
    std::ranges::copy(src.octets, ip.subspan(12).begin());
    std::ranges::copy(dst.octets, ip.subspan(16).begin());
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));
    auto const udp = ip.subspan(20);
    storeBigEndian<std::uint16_t>(udp, 0, sport);
    storeBigEndian<std::uint16_t>(udp, 2, dport);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(8 + payload.size()));
    for(std::size_t i = 0; i < payload.size(); ++i) {
        udp[8 + i] = static_cast<std::byte>(payload[i]);
    }
    return f;
}

// Ethernet + IPv6 + UDP from `from` to `to`, checksummed; to our MAC, or to the group's (RFC 2464 section 7: 33:33 and
// the address's last four octets).
[[nodiscard]] std::vector<std::byte> udp6(std::span<std::uint8_t const> payload,
                                          Ipv6Address const&            from,
                                          Ipv6Address const&            to,
                                          std::uint16_t                 sport,
                                          std::uint16_t                 dport) {
    std::vector<std::byte> udp(8 + payload.size(), std::byte{0});
    storeBigEndian<std::uint16_t>(udp, 0, sport);
    storeBigEndian<std::uint16_t>(udp, 2, dport);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    for(std::size_t i = 0; i < payload.size(); ++i) {
        udp[8 + i] = static_cast<std::byte>(payload[i]);
    }
    storeBigEndian<std::uint16_t>(udp, 6, l4ChecksumV6(from, to, 17, udp));
    std::vector<std::byte> f(14 + 40 + udp.size(), std::byte{0});
    std::ranges::copy(to.isMulticast() ? ipv6MulticastMac(to).octets : ourMac.octets, f.begin());
    std::ranges::copy(peerMac.octets, f.begin() + 6);
    storeBigEndian<std::uint16_t>(f, 12, 0x86dd);
    f[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(f, 14 + 4, static_cast<std::uint16_t>(udp.size()));
    f[14 + 6] = std::byte{17};
    f[14 + 7] = std::byte{64};
    std::ranges::copy(from.bytes, f.begin() + 14 + 8);
    std::ranges::copy(to.bytes, f.begin() + 14 + 24);
    std::ranges::copy(udp, f.begin() + 14 + 40);
    return f;
}

void settle(NetFuzz::NullLink&        link,
            int                       ticks,
            std::chrono::milliseconds by) {
    for(int i = 0; i < ticks; ++i) { link.tick(by); }
}

// ---- SNTP -----------------------------------------------------------------
void fuzzSntp(NetFuzz::NullLink&            link,
              std::span<std::uint8_t const> data) {
    auto&                                    stack = link.stack;
    SntpClient<Stack, FuzzClock, FuzzTraits> sntp{stack};
    sntp.setServer(IpAddr{peerIp});
    sntp.start();
    link.lastFrame.clear();
    if(!sntp.query()) { return; }
    // The query's source port and its transmit timestamp, off the wire.
    auto const& q = link.lastFrame;
    if(q.size() < 14 + 20 + 8 + 48) { return; }
    auto const                qv    = std::span<std::byte const>{q};
    auto const                cport = loadBigEndian<std::uint16_t>(qv, 14 + 20);
    std::vector<std::uint8_t> reply(data.begin(), data.end());
    reply.resize(std::max<std::size_t>(reply.size(), 48));
    // Echo the originate timestamp (bytes 24..31 of the reply <- 40..47 of
    // the query) so the reply passes the gate that everything interesting
    // sits behind; the first data byte decides whether to.
    if(!data.empty() && (data[0] & 1)) {
        for(int i = 0; i < 8; ++i) {
            reply[24 + static_cast<std::size_t>(i)]
              = std::to_integer<std::uint8_t>(q[14 + 20 + 8 + 40 + static_cast<std::size_t>(i)]);
        }
    }
    auto frame = udp4(reply, ourIp, 123, cport, ourMac);
    stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    sntp.service(NetFuzz::tick());
    (void)sntp.last();
    settle(link, 3, std::chrono::seconds{5});
    sntp.service(NetFuzz::tick());
}

// ---- PTP ------------------------------------------------------------------
void fuzzPtp(NetFuzz::NullLink&            link,
             std::span<std::uint8_t const> data,
             bool                          general) {
    auto&                                  stack = link.stack;
    PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
    if(!ptp.start()) { return; }
    Ipv4Address const group{"224.0.1.129"};
    // An Announce from a fixed identity first, so Syncs from that identity
    // are followed; the fuzzer's bytes then arrive on either port.
    std::array<std::uint8_t, 64> announce{};
    announce[0] = 0x0b;
    announce[1] = 0x02;
    announce[2] = 0;
    announce[3] = 64;
    for(std::size_t i = 0; i < 8; ++i) { announce[20 + i] = static_cast<std::uint8_t>(0xa0 + i); }
    auto af = udp4(announce, group, 320, 320, MacAddress{"01:00:5e:00:01:81"});
    stack.onFrame(std::span<std::byte>{af}, FuzzClock::now());
    ptp.service(NetFuzz::tick());

    std::vector<std::uint8_t> msg(data.begin(), data.end());
    if(msg.size() >= 28 && !data.empty() && (data[0] & 0x80)) {
        for(std::size_t i = 0; i < 8; ++i) {
            msg[20 + i] = static_cast<std::uint8_t>(0xa0 + i);
        }   // our master
        msg[1] = 2;   // version
    }
    auto const port = general ? std::uint16_t{320} : std::uint16_t{319};
    auto       mf   = udp4(msg, group, port, port, MacAddress{"01:00:5e:00:01:81"});
    stack.onFrame(std::span<std::byte>{mf}, FuzzClock::now());
    ptp.service(NetFuzz::tick());
    (void)ptp.last();
    (void)ptp.synchronized(FuzzClock::now());
    // Let the Delay_Req go out and any timers run.
    settle(link, 4, std::chrono::seconds{1});
    ptp.service(NetFuzz::tick());
    // And the same bytes again on the other port, with the state advanced.
    auto mf2
      = udp4(msg, group, general ? 319 : 320, general ? 319 : 320, MacAddress{"01:00:5e:00:01:81"});
    stack.onFrame(std::span<std::byte>{mf2}, FuzzClock::now());
    ptp.service(NetFuzz::tick());
    ptp.stop();
}

// ---- mDNS -----------------------------------------------------------------
// THE INPUT: the UDP payload of one message, delivered to the zone's group and, 1.1 s later, to our address. Its first
// octet - the high octet of the ID, which mDNS proper ignores (RFC 6762 section 18.1) - also picks:
//   0x01  a global IPv6 address beside the link-local one: an AAAA RRSet of two records
//   0x02  a legacy querier: the message comes from port 40123 (section 6.7)
//   0x04  no IPv6 address at all - the link-local one taken away on every pass, before SLAAC's test gives it back:
//         an AAAA question is answered with an NSEC record (0x01 is then ignored)
//   0x08  the message arrives first while the name is still being probed (a tie, a conflict, a rename)
//   0x10  over IPv6 (section 20's IPv6 zone): to ff02::fb and to our link-local address, from a link-local querier
//   0x20  no IPv4 address: the IPv6 zone alone, the A question answered with an NSEC record
//   0x40  not the responder: the querier (fuzzMdnsQuerier), the message an answer to its lookup
//
// THE ORACLE (MdnsJudge), on every message the responder sends, each a trap:
//   * a response (section 18): QR and AA set, OPCODE, TC and RCODE zero; ID zero and no question (section 6),
//     except to a legacy querier, which gets its ID, its RD and its Question Section back, octet for octet
//     (section 6.7); at least one answer, no authority record, every section read to the last octet;
//   * every owner is our name; names compressed only by pointers to a prior occurrence (RFC 1035 section 4.1.4);
//   * an A record holds our address, an AAAA record one of ours, and a section with AAAA records holds every one
//     of them, each once (sections 6.2 and 10.2); no record twice;
//   * an NSEC record in the restricted form of section 6.1: our own name as the Next Domain Name - uncompressed to
//     a legacy querier (RFC 4034 section 4.1.1) -, block 0, the bitmap of exactly the types the name has (RFC 4034
//     section 4.1.2: trailing zero octets omitted), never the NSEC bit;
//   * class IN with the cache-flush bit, TTL 120 - to a legacy querier class IN alone and a TTL of at most ten
//     seconds; the goodbye of stop() TTL 0, every address record and no NSEC (section 10.1);
//   * an answer with an address record carries the other family too, or the NSEC that says there is none (section
//     6.2) - unless the query listed known answers (section 7.1 leaves those out);
//   * two multicast responses in a zone at least a second apart, 250 ms for the answer to a probe (section 6: "on
//     that particular interface", and the zones are two - section 20);
//   * a probe (section 8.1): one question for our name, type ANY, the unicast-response bit, and our records in the
//     Authority Section without the cache-flush bit - every one of them (section 8.2);
//   * where it goes (sections 6, 20): to 224.0.0.251 from our IPv4 address, never from 0.0.0.0 (RFC 1122 section
//     3.2.1.3 (a)); to ff02::fb from our link-local address (RFC 6724 rule 2), never from :: (RFC 4291 section
//     2.5.2); a unicast reply to the querier just delivered, from an address of ours; and a multicast answer to a
//     query in the zone the query came in - a multicast in the other zone, during that step, only as the twin of
//     one in the query's (an announcement goes to every zone, the same message).
// The known-answer suppression, the announcement of section 6.6 and the re-announcement of section 8.4 need a model
// of what the responder holds; test_mdns tests them.
using Responder = MdnsResponder<Stack, FuzzClock, FuzzTraits>;

void require(bool holds) {
    if(!holds) { __builtin_trap(); }
}

// A name read as RFC 1035 section 4.1.4 writes it: labels, ended by a zero octet or by "a pointer to a prior
// occurance of the same name". Returned uncompressed, in wire form; empty when it is malformed. `at` ends up past it.
[[nodiscard]] std::vector<std::byte> mdnsName(std::span<std::byte const> message,
                                              std::size_t&               at) {
    std::vector<std::byte> name;
    std::size_t            pos    = at;
    bool                   jumped = false;
    for(int hops = 0; hops < 128 && pos < message.size();) {
        auto const length = std::to_integer<std::size_t>(message[pos]);
        if((length & 0xc0) == 0xc0) {
            if(pos + 1 >= message.size()) { return {}; }
            auto const target
              = ((length & 0x3f) << 8) | std::to_integer<std::size_t>(message[pos + 1]);
            if(target >= pos) { return {}; }
            if(!jumped) { at = pos + 2; }
            jumped = true;
            pos    = target;
            ++hops;
            continue;
        }
        if((length & 0xc0) != 0 || pos + 1 + length > message.size()) { return {}; }
        name.insert(name.end(),
                    message.begin() + static_cast<std::ptrdiff_t>(pos),
                    message.begin() + static_cast<std::ptrdiff_t>(pos + 1 + length));
        if(name.size() > 255) { return {}; }
        pos += 1 + length;
        if(length == 0) {
            if(!jumped) { at = pos; }
            return name;
        }
    }
    return {};
}

struct MdnsJudge {
    NetFuzz::NullLink& link;
    Responder const&   mdns;
    std::size_t        judged{0};
    // The AAAA RRSet as the frame being judged left: every address valid on the interface (RFC 6762 section 6.2) -
    // in the host's terms the link-local one once tested, each SLAAC entry past its test, the tested DHCPv6 one (RFC
    // 4862 section 5.4: a tentative address "is not considered assigned"). Read when a frame is judged, in the pass
    // that sent it: SLAAC's own test of the link-local address runs in the same passes.
    std::vector<Ipv6Address> v6{};
    // The last multicast response in each zone: 224.0.0.251's, ff02::fb's.
    std::array<std::optional<FuzzClock::time_point>, 2> lastMulticast{};
    // The message just delivered, while its step is judged; empty otherwise. Where it came from, and in which zone
    // (0 IPv4, 1 IPv6).
    std::vector<std::byte> query{};
    IpAddr                 querier{};
    std::size_t            queryZone{};
    // The multicast responses of the step being judged: zone, message.
    std::vector<std::pair<std::size_t, std::vector<std::byte>>> multicasts{};

    [[nodiscard]] bool ours(std::span<std::byte const> name) const {
        return std::ranges::equal(name, mdns.name().wire());
    }

    void valid() {
        auto const& host = link.stack.host;
        v6.clear();
        auto const add = [&](Ipv6Address const& address) {
            if(std::ranges::find(v6, address) == v6.end()) { v6.push_back(address); }
        };
        if(!host.v6LinkLocal.isUnspecified()) { add(host.v6LinkLocal); }
        for(auto const& entry : host.v6Addresses) {
            if(entry.inUse && !entry.tentative) { add(entry.address); }
        }
        if(host.v6HasDhcp && !host.v6DhcpTentative) { add(host.v6Dhcp); }
    }

    void look(bool goodbye = false) {
        valid();
        auto const& host = link.stack.host;
        for(; judged < link.frames.size(); ++judged) {
            auto const frame = std::span<std::byte const>{link.frames[judged]};
            if(frame.size() < 14) { continue; }
            // RFC 791 section 3.1 (protocol at octet 9, the addresses at 12 and 16) and RFC 8200 section 3 (next
            // header at octet 6, the addresses at 8 and 24, forty octets).
            auto const  type = loadBigEndian<std::uint16_t>(frame, 12);
            bool const  ipv6 = type == 0x86dd;
            auto const  ip   = frame.subspan(14);
            std::size_t header{};
            IpAddr      from{};
            IpAddr      to{};
            if(type == 0x0800 && ip.size() >= 20 + 8 && ip[9] == std::byte{17}) {
                header = (std::to_integer<std::size_t>(ip[0]) & 0x0f) * 4;
                from   = IpAddr{Ipv4Address{ip.subspan(12).first<4>()}};
                to     = IpAddr{Ipv4Address{ip.subspan(16).first<4>()}};
            } else if(ipv6 && ip.size() >= 40 + 8 && ip[6] == std::byte{17}) {
                header = 40;
                Ipv6Address source{};
                Ipv6Address destination{};
                std::ranges::copy(ip.subspan(8, 16), source.bytes.begin());
                std::ranges::copy(ip.subspan(24, 16), destination.bytes.begin());
                from = IpAddr{source};
                to   = IpAddr{destination};
            } else {
                continue;
            }
            auto const udp = ip.subspan(header);
            if(loadBigEndian<std::uint16_t>(udp, 0) != 5353) { continue; }
            auto const        message = udp.subspan(8, loadBigEndian<std::uint16_t>(udp, 4) - 8);
            std::size_t const zone    = ipv6 ? 1 : 0;
            bool const        multicast
              = to == IpAddr{Ipv4Address{"224.0.0.251"}} || to == IpAddr{Ipv6Address{"ff02::fb"}};
            // From an address of ours: over IPv4 ours, over IPv6 the link-local one to the group, one of the RRSet
            // to a querier; a unicast one to the querier just delivered.
            if(ipv6) {
                require(!from.v6().isUnspecified()
                        && (multicast ? from.v6() == host.v6LinkLocal
                                      : std::ranges::find(v6, from.v6()) != v6.end()));
            } else {
                require(host.hasIp() && from.v4() == host.ip);
            }
            require(multicast || (!query.empty() && to == querier));
            require(message.size() >= dns::headerSize);
            if((loadBigEndian<std::uint16_t>(message, dns::flagsOffset) & dns::flagResponse) == 0) {
                require(multicast);
                probe(message);
                continue;
            }
            response(message, loadBigEndian<std::uint16_t>(udp, 2) != 5353, goodbye);
            if(multicast && !goodbye) {
                bool const toAProbe
                  = query.size() >= dns::headerSize
                 && loadBigEndian<std::uint16_t>(std::span<std::byte const>{query},
                                                 dns::nsCountOffset)
                      != 0;
                auto& last = lastMulticast[zone];
                if(last) {
                    require(FuzzClock::now() - *last >= (toAProbe
                                                           ? std::chrono::milliseconds{250}
                                                           : std::chrono::milliseconds{1000}));
                }
                last = FuzzClock::now();
                multicasts.emplace_back(zone,
                                        std::vector<std::byte>{message.begin(), message.end()});
            }
        }
    }

    // After the step of a query: a multicast in the other zone is an announcement, which has its twin in the
    // query's zone - when the host can send there at all.
    void zoneOfTheAnswer() const {
        auto const& host   = link.stack.host;
        bool const  usable = queryZone == 0 ? host.hasIp() : host.hasV6();
        if(query.size() < dns::headerSize || !usable
           || (loadBigEndian<std::uint16_t>(std::span<std::byte const>{query}, dns::flagsOffset)
               & dns::flagResponse)
                != 0)
        {
            return;
        }
        for(auto const& [zone, message] : multicasts) {
            if(zone == queryZone) { continue; }
            require(std::ranges::any_of(multicasts, [&](auto const& twin) {
                return twin.first == queryZone && twin.second == message;
            }));
        }
    }

    void probe(std::span<std::byte const> message) const {
        require(loadBigEndian<std::uint16_t>(message, dns::idOffset) == 0);
        require(loadBigEndian<std::uint16_t>(message, dns::flagsOffset) == 0);
        require(loadBigEndian<std::uint16_t>(message, dns::qdCountOffset) == 1);
        require(loadBigEndian<std::uint16_t>(message, dns::anCountOffset) == 0);
        require(loadBigEndian<std::uint16_t>(message, dns::arCountOffset) == 0);
        auto const  proposed = loadBigEndian<std::uint16_t>(message, dns::nsCountOffset);
        std::size_t at       = dns::headerSize;
        require(ours(mdnsName(message, at)) && at + 4 <= message.size());
        require(loadBigEndian<std::uint16_t>(message, at) == 255);
        require(loadBigEndian<std::uint16_t>(message, at + 2) == 0x8001);
        at += 4;
        // Section 8.2: "the Authority Section must contain *all* the records and proposed rdata being probed for
        // uniqueness" - the A record with an IPv4 address, every address of the AAAA RRSet; none twice.
        require(proposed == (link.stack.host.hasIp() ? 1U : 0U) + v6.size());
        std::vector<std::vector<std::byte>> seen;
        for(std::uint16_t i = 0; i < proposed; ++i) {
            require(ours(mdnsName(message, at)) && at + 10 <= message.size());
            auto const type   = loadBigEndian<std::uint16_t>(message, at);
            auto const length = loadBigEndian<std::uint16_t>(message, at + 8);
            require(loadBigEndian<std::uint16_t>(message, at + 2) == 1);
            require(loadBigEndian<std::uint32_t>(message, at + 4) == 120);
            at += 10;
            require(at + length <= message.size());
            auto const data = message.subspan(at, length);
            require(isOurAddress(type, data));
            require(
              std::ranges::find_if(seen,
                                   [&](auto const& one) { return std::ranges::equal(one, data); })
              == seen.end());
            seen.emplace_back(data.begin(), data.end());
            at += length;
        }
        require(at == message.size());
    }

    [[nodiscard]] bool isOurAddress(std::uint16_t              type,
                                    std::span<std::byte const> data) const {
        if(type == 1) {
            return link.stack.host.hasIp() && std::ranges::equal(data, link.stack.host.ip.octets);
        }
        if(type == 28) {
            return std::ranges::any_of(v6, [&](Ipv6Address const& a) {
                return std::ranges::equal(data, a.bytes);
            });
        }
        return false;
    }

    void response(std::span<std::byte const> message,
                  bool                       legacy,
                  bool                       goodbye) const {
        auto const asked = std::span<std::byte const>{query};
        // A legacy answer goes only to the query just delivered.
        require(!legacy || asked.size() >= dns::headerSize);
        auto const flags = loadBigEndian<std::uint16_t>(message, dns::flagsOffset);
        auto const rd
          = legacy ? (loadBigEndian<std::uint16_t>(asked, dns::flagsOffset) & 0x0100) : 0;
        require(flags == (0x8400 | rd));
        require(loadBigEndian<std::uint16_t>(message, dns::idOffset)
                == (legacy ? loadBigEndian<std::uint16_t>(asked, dns::idOffset) : 0));
        auto const qd = loadBigEndian<std::uint16_t>(message, dns::qdCountOffset);
        auto const an = loadBigEndian<std::uint16_t>(message, dns::anCountOffset);
        auto const ar = loadBigEndian<std::uint16_t>(message, dns::arCountOffset);
        require(an >= 1 && loadBigEndian<std::uint16_t>(message, dns::nsCountOffset) == 0);
        std::size_t at = dns::headerSize;
        if(legacy) {
            // The Question Section as it came: where the stack's reader found its end, the same octets.
            require(qd == loadBigEndian<std::uint16_t>(asked, dns::qdCountOffset));
            DnsReader reader{asked, dns::headerSize};
            for(std::uint16_t i = 0; i < qd; ++i) { require(reader.question().has_value()); }
            require(
              reader.pos <= message.size()
              && std::ranges::equal(message.subspan(dns::headerSize, reader.pos - dns::headerSize),
                                    asked.subspan(dns::headerSize, reader.pos - dns::headerSize)));
            at = reader.pos;
        } else {
            require(qd == 0);
        }

        bool const haveA = link.stack.host.hasIp();

        struct Seen {
            std::uint16_t          type{};
            std::vector<std::byte> data{};
            bool                   answer{};
        };

        std::vector<Seen> seen;
        for(std::uint32_t i = 0; i < std::uint32_t{an} + ar; ++i) {
            require(ours(mdnsName(message, at)) && at + 10 <= message.size());
            auto const type   = loadBigEndian<std::uint16_t>(message, at);
            auto const klass  = loadBigEndian<std::uint16_t>(message, at + 2);
            auto const ttl    = loadBigEndian<std::uint32_t>(message, at + 4);
            auto const length = loadBigEndian<std::uint16_t>(message, at + 8);
            at += 10;
            require(at + length <= message.size());
            auto const data = message.subspan(at, length);
            require(klass == (legacy ? 1 : 0x8001));
            require(goodbye ? ttl == 0 : legacy ? (ttl >= 1 && ttl <= 10) : ttl == 120);
            if(type == 47) {
                require(!goodbye);
                nsec(message, at, length, legacy, haveA);
            } else {
                require(isOurAddress(type, data));
            }
            for(auto const& before : seen) {
                require(!(before.type == type && std::ranges::equal(before.data, data)));
            }
            seen.push_back(Seen{
              type,
              {data.begin(), data.end()},
              i < an
            });
            at += length;
        }
        require(at == message.size());

        // The AAAA RRSet whole in the section it is in (section 10.2).
        auto const count = [&](std::uint16_t type, bool answer) {
            return static_cast<std::size_t>(std::ranges::count_if(seen, [&](Seen const& one) {
                return one.type == type && one.answer == answer;
            }));
        };
        for(bool const answer : {true, false}) {
            auto const aaaa = count(28, answer);
            require(aaaa == 0 || aaaa == v6.size());
        }
        // Section 6.2: the other family beside an address answer, or its NSEC; section 10.1: a goodbye for all.
        bool const addressAnswer = count(1, true) + count(28, true) != 0;
        bool const known         = asked.size() >= dns::headerSize
                                && loadBigEndian<std::uint16_t>(asked, dns::anCountOffset) != 0;
        if(goodbye) {
            require(count(1, true) == (haveA ? 1 : 0) && count(28, true) == v6.size()
                    && seen.size() == an);
        } else if(addressAnswer && !known) {
            require(!haveA || count(1, true) + count(1, false) == 1);
            require(v6.empty() || count(28, true) + count(28, false) == v6.size());
            require((haveA && !v6.empty()) || count(47, true) + count(47, false) == 1);
        }
    }

    void nsec(std::span<std::byte const> message,
              std::size_t                at,
              std::size_t                length,
              bool                       legacy,
              bool                       haveA) const {
        std::size_t const end  = at + length;
        std::size_t       next = at;
        if(legacy) {
            auto const own = mdns.name().wire();
            require(at + own.size() <= end
                    && std::ranges::equal(message.subspan(at, own.size()), own));
            next = at + own.size();
        } else {
            require(ours(mdnsName(message, next)) && next <= end);
        }
        // The bitmap of exactly the types the name has: A (bit 1 of octet 0), AAAA (bit 4 of octet 3).
        std::vector<std::byte> bitmap;
        if(!v6.empty()) {
            bitmap = {std::byte{haveA ? std::uint8_t{0x40} : std::uint8_t{0}},
                      std::byte{0},
                      std::byte{0},
                      std::byte{0x08}};
        } else {
            require(haveA);
            bitmap = {std::byte{0x40}};
        }
        require(next + 2 + bitmap.size() == end);
        require(message[next] == std::byte{0}
                && std::to_integer<std::size_t>(message[next + 1]) == bitmap.size());
        require(std::ranges::equal(message.subspan(next + 2, bitmap.size()), bitmap));
    }
};

void fuzzMdnsQuerier(NetFuzz::NullLink&            link,
                     std::span<std::uint8_t const> data);

void fuzzMdns(NetFuzz::NullLink&            link,
              std::span<std::uint8_t const> data) {
    auto&              stack = link.stack;
    std::uint8_t const pick  = data.empty() ? 0 : data[0];
    if((pick & 0x40) != 0) {
        fuzzMdnsQuerier(link, data);
        return;
    }
    if((pick & 0x04) != 0) {
        stack.host.v6LinkLocal = Ipv6Address{};
    } else if((pick & 0x01) != 0) {
        (void)stack.host.setStaticV6Address(Ipv6Address{"2001:db8::50"});
    }
    if((pick & 0x20) != 0) {
        stack.host.ip     = Ipv4Address{};
        stack.host.subnet = SubnetMask{};
    }
    link.keepFrames = true;
    Responder mdns{stack};
    MdnsJudge check{link, mdns};
    if(!mdns.start("pico")) { return; }

    auto const step = [&](std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= std::chrono::milliseconds{10}) {
            link.tick(std::chrono::milliseconds{10});
            if((pick & 0x04) != 0) { stack.host.v6LinkLocal = Ipv6Address{}; }
            mdns.service(NetFuzz::tick());
            check.look();
        }
    };
    std::vector<std::byte> const message
      = data.empty()
        ? std::vector<std::byte>{}
        : std::vector<std::byte>{reinterpret_cast<std::byte const*>(data.data()),
                                 reinterpret_cast<std::byte const*>(data.data()) + data.size()};
    bool const        overV6 = (pick & 0x10) != 0;
    Ipv6Address const peerLinkLocal{"fe80::200:ff:fe00:2"};
    auto const        deliver = [&](std::vector<std::byte> frame) {
        check.query     = message;
        check.querier   = overV6 ? IpAddr{peerLinkLocal} : IpAddr{peerIp};
        check.queryZone = overV6 ? 1 : 0;
        check.multicasts.clear();
        stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        mdns.service(NetFuzz::tick());
        check.look();
        check.zoneOfTheAnswer();
        check.query.clear();
    };
    Ipv4Address const group{"224.0.0.251"};
    // Multicast from 5353 (mDNS proper) or from an ephemeral port (legacy).
    bool const legacy     = (pick & 0x02) != 0;
    auto const sport      = legacy ? std::uint16_t{40123} : std::uint16_t{5353};
    auto const toTheGroup = [&] {
        return overV6 ? udp6(data, peerLinkLocal, Ipv6Address{"ff02::fb"}, sport, 5353)
                      : udp4(data, group, sport, 5353, MacAddress{"01:00:5e:00:00:fb"});
    };
    if((pick & 0x08) != 0) {
        step(std::chrono::milliseconds{300});
        deliver(toTheGroup());
    }
    // Section 8.1: up to 250 ms, three probes 250 ms apart, 250 ms more - and section 8.3's two announcements a
    // second apart, so that what follows is no announcement's.
    step(std::chrono::milliseconds{2500});
    deliver(toTheGroup());
    (void)mdns.conflictDetected();
    step(std::chrono::milliseconds{1100});
    // Unicast to us (section 5.5).
    deliver(overV6 ? udp6(data, peerLinkLocal, linkLocalFromMac(ourMac), 5353, 5353)
                   : udp4(data, ourIp, 5353, 5353, ourMac));
    step(std::chrono::milliseconds{1100});
    mdns.stop();
    check.look(/*goodbye=*/true);
}

// ---- the mDNS querier ---------------------------------------------------------------------------------------------
// THE INPUT, with 0x40 in the first octet (fuzzMdns): the UDP payload of one answer to a lookup of printer.local, sent
// to our address and the port the query left from. The first octet also picks:
//   0x01  an AAAA lookup, not an A one
//   0x02  the answer from port 40123, not 5353 (RFC 6762 section 6: not taken)
//   0x04  the answer from 198.51.100.7, off our subnet (section 11: not taken)
//   0x10  over IPv6: from fe80::200:ff:fe00:2 to our link-local address
//   0x80  the query's ID spliced into the first two octets (section 18.1: a legacy answer repeats it)
// THE ORACLE (QuerierJudge):
//   * every query: to 224.0.0.251 from our IPv4 address or to ff02::fb from our link-local one, port 5353, from one
//     ephemeral port that is not 5353 (section 5.1); the message RFC 1035 section 4.1's header with flags zero
//     (section 18), one question - printer.local, A or AAAA, IN - and nothing else; all of them the same ID;
//   * at most two per zone, the second at least a second after the first (section 5.2), and none after the lookup
//     ended; it ends within three seconds (section 5.1);
//   * resolved only by a response from port 5353 and the link, with the query's ID, QR set, OPCODE and RCODE zero,
//     whose records - read here with nothing of the stack's - hold the address as printer.local's, class IN (the
//     cache-flush bit aside), the type asked for, a TTL above zero; noData only with an NSEC record of the name
//     whose bitmap, read here (nsecNames), lacks the type.
struct QuerierSizing : NetFuzz::FuzzSizing {
    static constexpr ServiceSizing services{.mdnsQueries = 1, .txStagingFrames = 4};
};

using Querier = MdnsQuerier<Stack, FuzzClock, ResolvedTraits<QuerierSizing>>;

// RFC 1035 section 2.3.3: names compare without regard to case.
[[nodiscard]] bool sameName(std::vector<std::byte> const& name,
                            std::string_view              text) {
    std::vector<std::byte> wire;
    for(std::size_t at = 0; at < text.size();) {
        auto const dot = std::min(text.find('.', at), text.size());
        wire.push_back(static_cast<std::byte>(dot - at));
        for(; at < dot; ++at) { wire.push_back(static_cast<std::byte>(text[at])); }
        ++at;
    }
    wire.push_back(std::byte{0});
    auto const lower = [](std::byte octet) {
        auto const c = std::to_integer<unsigned char>(octet);
        return c >= 'A' && c <= 'Z' ? static_cast<unsigned char>(c + 32) : c;
    };
    return std::ranges::equal(name, wire, {}, lower, lower);
}

// RFC 4034 section 4.1.2, read here: does the bitmap of the NSEC record whose RDATA is message[at, at + length) name
// `type`? The Next Domain Name, then blocks - a window number, a length of 1 to 32, that many octets; type `w * 256
// + b` is bit `b % 8` of octet `b / 8`, "bit 0" the most significant; octets past the length are zero. A malformed
// record names every type (a querier that cannot read it learns nothing from it).
[[nodiscard]] bool nsecNames(std::span<std::byte const> message,
                             std::size_t                at,
                             std::size_t                length,
                             unsigned                   type) {
    std::size_t const end = at + length;
    if(mdnsName(message, at).empty() || at > end) { return true; }
    while(at + 2 <= end) {
        auto const window = std::to_integer<unsigned>(message[at]);
        auto const octets = std::to_integer<std::size_t>(message[at + 1]);
        if(octets == 0 || octets > 32 || at + 2 + octets > end) { return true; }
        if(window == type / 256) {
            std::size_t const octet = (type % 256) / 8;
            unsigned const    mask  = 0x80U >> (type % 8);
            return octet < octets
                && (std::to_integer<unsigned>(message[at + 2 + octet]) & mask) != 0;
        }
        at += 2 + octets;
    }
    return false;
}

void fuzzMdnsQuerier(NetFuzz::NullLink&            link,
                     std::span<std::uint8_t const> data) {
    auto&              stack  = link.stack;
    std::uint8_t const pick   = data.empty() ? 0 : data[0];
    bool const         wantV6 = (pick & 0x01) != 0;
    bool const         overV6 = (pick & 0x10) != 0;
    link.keepFrames           = true;
    Querier    querier{stack};
    auto const started = FuzzClock::now();
    auto       lookup  = querier.lookup("printer.local", wantV6);
    require(static_cast<bool>(lookup));

    // The queries so far, judged; their ID and port.
    std::uint16_t                                     id   = 0;
    std::uint16_t                                     port = 0;
    std::array<std::vector<FuzzClock::time_point>, 2> asked{};
    std::size_t                                       judged = 0;
    auto const                                        judge  = [&] {
        for(; judged < link.frames.size(); ++judged) {
            auto const frame = std::span<std::byte const>{link.frames[judged]};
            if(frame.size() < 14) { continue; }
            auto const  type = loadBigEndian<std::uint16_t>(frame, 12);
            auto const  ip   = frame.subspan(14);
            std::size_t zone = 0;
            std::size_t header{};
            if(type == 0x0800 && ip.size() >= 28 && ip[9] == std::byte{17}) {
                header = (std::to_integer<std::size_t>(ip[0]) & 0x0f) * 4;
                require(IpAddr{Ipv4Address{ip.subspan(12).first<4>()}} == IpAddr{ourIp});
                require(IpAddr{Ipv4Address{ip.subspan(16).first<4>()}}
                        == IpAddr{Ipv4Address{"224.0.0.251"}});
            } else if(type == 0x86dd && ip.size() >= 48 && ip[6] == std::byte{17}) {
                header = 40;
                zone   = 1;
                require(IpAddr{Ipv6Address{ip.subspan(8).first<16>()}}
                        == IpAddr{stack.host.v6LinkLocal});
                require(IpAddr{Ipv6Address{ip.subspan(24).first<16>()}}
                        == IpAddr{Ipv6Address{"ff02::fb"}});
            } else {
                continue;   // ARP, neighbour discovery, MLD: not the querier's
            }
            auto const udp     = ip.subspan(header);
            auto const message = udp.subspan(8);
            require(loadBigEndian<std::uint16_t>(udp, 2) == 5353);
            auto const from = loadBigEndian<std::uint16_t>(udp, 0);
            // Section 5.1: "a high-numbered ephemeral UDP source port" - the dynamic range, 5353 below it.
            require(from >= ephemeralPortLow && (port == 0 || from == port));
            port = from;
            std::array<std::uint8_t, 12 + 15 + 4> expected{0,
                                                           0,
                                                           0,
                                                           0,
                                                           0,
                                                           1,
                                                           0,
                                                           0,
                                                           0,
                                                           0,
                                                           0,
                                                           0,
                                                           7,
                                                           'p',
                                                           'r',
                                                           'i',
                                                           'n',
                                                           't',
                                                           'e',
                                                           'r',
                                                           5,
                                                           'l',
                                                           'o',
                                                           'c',
                                                           'a',
                                                           'l',
                                                           0,
                                                           0,
                                                           wantV6 ? std::uint8_t{28}
                                                                  : std::uint8_t{1},
                                                           0,
                                                           1};
            require(message.size() == expected.size());
            auto const queryId = loadBigEndian<std::uint16_t>(message, 0);
            require(asked[0].empty() && asked[1].empty() ? true : queryId == id);
            id = queryId;
            for(std::size_t i = 2; i < expected.size(); ++i) {
                require(std::to_integer<std::uint8_t>(message[i]) == expected[i]);
            }
            require(lookup.status() == DnsStatus::pending);
            asked[zone].push_back(FuzzClock::now());
            require(asked[zone].size() <= 2);
            require(asked[zone].size() < 2
                    || asked[zone][1] - asked[zone][0] >= std::chrono::seconds{1});
        }
    };
    judge();

    std::vector<std::uint8_t> answer(data.begin(), data.end());
    if((pick & 0x80) != 0 && answer.size() >= 2) {
        answer[0] = static_cast<std::uint8_t>(id >> 8);
        answer[1] = static_cast<std::uint8_t>(id & 0xff);
    }
    auto const        sourcePort = (pick & 0x02) != 0 ? std::uint16_t{40123} : std::uint16_t{5353};
    bool const        offLink    = (pick & 0x04) != 0;
    Ipv6Address const peerLinkLocal{"fe80::200:ff:fe00:2"};
    auto              frame = overV6 ? udp6(answer,
                                            offLink ? Ipv6Address{"2001:db8:99::7"} : peerLinkLocal,
                                            stack.host.v6LinkLocal,
                                            sourcePort,
                                            port)
                                     : udp4(answer,
                                            ourIp,
                                            sourcePort,
                                            port,
                                            ourMac,
                                            offLink ? Ipv4Address{"198.51.100.7"} : peerIp);
    stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    querier.service(NetFuzz::tick());

    if(lookup.done()) {
        auto const message
          = std::span<std::byte const>{reinterpret_cast<std::byte const*>(answer.data()),
                                       answer.size()};
        require(sourcePort == 5353 && !offLink && message.size() >= 12);
        require(loadBigEndian<std::uint16_t>(message, 0) == id);
        auto const flags = loadBigEndian<std::uint16_t>(message, 2);
        require((flags & 0x8000) != 0 && (flags & 0x780f) == 0);
        // RFC 1035 section 4.1: the questions stepped over, then every record of the three sections.
        std::size_t at = 12;
        for(std::uint16_t i = 0; i < loadBigEndian<std::uint16_t>(message, 4); ++i) {
            require(!mdnsName(message, at).empty() && at + 4 <= message.size());
            at += 4;
        }
        std::uint32_t const records = std::uint32_t{loadBigEndian<std::uint16_t>(message, 6)}
                                    + loadBigEndian<std::uint16_t>(message, 8)
                                    + loadBigEndian<std::uint16_t>(message, 10);
        bool                found   = false;
        bool                nsec    = false;
        for(std::uint32_t i = 0; i < records && !found; ++i) {
            auto const owner = mdnsName(message, at);
            if(owner.empty() || at + 10 > message.size()) { break; }
            auto const rtype  = loadBigEndian<std::uint16_t>(message, at);
            auto const rclass = loadBigEndian<std::uint16_t>(message, at + 2);
            auto const ttl    = loadBigEndian<std::uint32_t>(message, at + 4);
            auto const length = loadBigEndian<std::uint16_t>(message, at + 8);
            at += 10;
            if(at + length > message.size()) { break; }
            bool const mine = sameName(owner, "printer.local") && (rclass & 0x7fff) == 1
                           && (ttl & 0x7fff'ffffU) != 0 && (ttl & 0x8000'0000U) == 0;
            nsec
              = nsec || (mine && rtype == 47 && !nsecNames(message, at, length, wantV6 ? 28 : 1));
            if(lookup.resolved() && mine && rtype == (wantV6 ? 28 : 1)
               && length == (wantV6 ? 16U : 4U))
            {
                auto const address = lookup.address();
                found              = address.has_value()
                                  && (wantV6 ? IpAddr{Ipv6Address{message.subspan(at).first<16>()}} == *address
                                             : IpAddr{Ipv4Address{message.subspan(at).first<4>()}} == *address);
            }
            at += length;
        }
        require(lookup.resolved() ? found : (lookup.status() == DnsStatus::noData && nsec));
    }

    // Section 5.1's three seconds, and section 5.2's second between the two queries.
    for(int i = 0; i < 350; ++i) {
        link.tick(std::chrono::milliseconds{10});
        querier.service(NetFuzz::tick());
        judge();
        require(lookup.done() || FuzzClock::now() - started <= mdns::oneShotTimeout);
    }
    lookup.reset();
    link.tick(std::chrono::milliseconds{10});
    querier.service(NetFuzz::tick());
    require(!querier.started());
}

// ---- HTTP text ------------------------------------------------------------
void fuzzHttp(std::span<std::uint8_t const> data) {
    std::string_view const text{reinterpret_cast<char const*>(data.data()), data.size()};
    auto const             line = http::parseRequestLine(text);
    if(line) { (void)http::pathOf(line->target); }
    if(auto const end = http::headersEnd(text)) {
        auto const headers = text.substr(0, *end);
        (void)http::contentLength(headers);
        auto const            body = text.substr(*end);
        std::array<char, 128> out{};
        (void)http::formField(body, "ssid", std::span<char>{out});
        (void)http::formField(body, "pass", std::span<char>{out});
        std::array<char, 4> tiny{};
        (void)http::formField(body, "ssid", std::span<char>{tiny});
    }
    std::array<char, 64> out{};
    (void)http::formField(text, "x", std::span<char>{out});
}

// ---- DHCPv6 client ----------------------------------------------------------
// NullLink's config does not enable the DHCPv6 client (it compiles to the
// empty one), so this case builds its own stack with it on.
struct V6Config {
    using Traits = FuzzTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "fuzz";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};

    static constexpr bool enableDhcpv6 = true;
};

struct V6Link {
    using Stack = NetStack<FuzzClock, V6Config>;
    Stack stack{NetFuzz::testKey()};

    V6Link() {
        stack.host.packetSink    = PacketSink<FuzzTraits>::template bind<&V6Link::sink>(*this);
        stack.host.ip            = V6Config::ipConfig.ownIp;
        stack.host.mac           = V6Config::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
    }

    bool sink(Packet<FuzzTraits>&&) { return true; }

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }
};

void fuzzDhcpv6(std::span<std::uint8_t const> data) {
    V6Link link{};
    auto&  stack      = link.stack;
    stack.host.secret = NetFuzz::testKey(0x5e7U);
    stack.ndp.insert(Ipv6Address{"fe80::200:ff:fe00:2"}, peerMac, FuzzClock::now());
    for(int i = 0; i < 4; ++i) { link.tick(std::chrono::milliseconds{100}); }   // SOLICIT out
    std::vector<std::uint8_t> msg(data.begin(), data.end());
    msg.resize(std::max<std::size_t>(msg.size(), 4));
    // Splice our txid in: the gate everything else sits behind.
    auto const txid = stack.dhcpv6.txid;
    msg[1]          = static_cast<std::uint8_t>((txid >> 16) & 0xff);
    msg[2]          = static_cast<std::uint8_t>((txid >> 8) & 0xff);
    msg[3]          = static_cast<std::uint8_t>(txid & 0xff);
    Ipv6Address const serverLl{"fe80::200:ff:fe00:2"};
    auto              f = udp6(msg, serverLl, stack.host.v6LinkLocal, 547, 546);
    stack.onFrame(std::span<std::byte>{f}, FuzzClock::now());
    for(int i = 0; i < 4; ++i) { link.tick(std::chrono::milliseconds{100}); }
    // Whatever state that produced: the same bytes again with the new txid,
    // so a REQUEST's REPLY and a RENEW's REPLY are reachable too.
    auto const txid2 = stack.dhcpv6.txid;
    msg[1]           = static_cast<std::uint8_t>((txid2 >> 16) & 0xff);
    msg[2]           = static_cast<std::uint8_t>((txid2 >> 8) & 0xff);
    msg[3]           = static_cast<std::uint8_t>(txid2 & 0xff);
    auto f2          = udp6(msg, serverLl, stack.host.v6LinkLocal, 547, 546);
    stack.onFrame(std::span<std::byte>{f2}, FuzzClock::now());
    for(int i = 0; i < 8; ++i) { link.tick(std::chrono::seconds{30}); }
    stack.dhcpv6.restart();
}

// ---- a bound UDP socket -------------------------------------------------------
void fuzzUdpSocket(NetFuzz::NullLink&            link,
                   std::span<std::uint8_t const> data) {
    auto& stack = link.stack;
    auto  port  = stack.openUdp(9000);
    if(!port) { return; }
    // The bytes as a raw UDP header + payload, three times (queue wrap), then
    // a copying receive into a small buffer and a zero-copy receive.
    std::vector<std::byte> raw(data.size());
    if(!data.empty()) { std::memcpy(raw.data(), data.data(), data.size()); }
    for(int i = 0; i < 6; ++i) {
        std::vector<std::byte> f(14 + 20 + raw.size(), std::byte{0});
        std::ranges::copy(ourMac.octets, f.begin());
        std::ranges::copy(peerMac.octets, f.begin() + 6);
        storeBigEndian<std::uint16_t>(f, 12, 0x0800);
        auto const ip = std::span{f}.subspan(14);
        ip[0]         = std::byte{0x45};
        storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + raw.size()));
        ip[8] = std::byte{64};
        ip[9] = std::byte{17};
        std::ranges::copy(peerIp.octets, ip.subspan(12).begin());
        std::ranges::copy(ourIp.octets, ip.subspan(16).begin());
        storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));
        std::ranges::copy(raw, ip.subspan(20).begin());
        // Aim it at our port whatever the fuzzer wrote, half the time.
        if(raw.size() >= 8 && (i & 1)) { storeBigEndian<std::uint16_t>(ip, 22, 9000); }
        stack.onFrame(std::span<std::byte>{f}, FuzzClock::now());
        if(i == 2) {
            std::array<std::byte, 16> buf{};
            (void)port.receive(std::span<std::byte>{buf});
            (void)port.receive();
        }
    }
    while(port.receive()) {}
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(0x5e7U);
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    stack.ndp.insert(Ipv6Address{"fe80::200:ff:fe00:2"}, peerMac, FuzzClock::now());

    if(size == 0) { return 0; }
    std::span<std::uint8_t const> const rest{data + 1, size - 1};
    switch(data[0] % 7) {
    case 0:  fuzzSntp(link, rest); break;
    case 1:  fuzzPtp(link, rest, false); break;
    case 2:  fuzzPtp(link, rest, true); break;
    case 3:  fuzzMdns(link, rest); break;
    case 4:  fuzzHttp(rest); break;
    case 5:  fuzzDhcpv6(rest); break;
    default: fuzzUdpSocket(link, rest); break;
    }
    return 0;
}

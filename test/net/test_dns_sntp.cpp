// Tests for the two services that take answers from a server we cannot
// authenticate: DNS and SNTP.
//
// Both are UDP, both are trivially forgeable by anyone who can guess a couple
// of 16-bit fields, and DNS additionally hands the parser a pointer-based
// compression scheme to execute on attacker-controlled input. So the tests are
// in two halves: does it work, and does it refuse everything it should.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Dns.hpp"
#include "kvasir/Net/Sntp.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ranges>
#include <span>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-62s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// Append an uncompressed name to a message under construction.
void putName(std::vector<std::byte>& out,
             std::string_view        name) {
    auto const encoded = DnsName::fromText(name);
    if(!encoded) { return; }
    auto const w = encoded->wire();
    out.insert(out.end(), w.begin(), w.end());
}

void put16(std::vector<std::byte>& out,
           std::uint16_t           v) {
    std::array const bytes{static_cast<std::byte>(v >> 8), static_cast<std::byte>(v & 0xff)};
    out.insert(out.end(), bytes.begin(), bytes.end());
}

void put32(std::vector<std::byte>& out,
           std::uint32_t           v) {
    put16(out, static_cast<std::uint16_t>(v >> 16));
    put16(out, static_cast<std::uint16_t>(v & 0xffff));
}

// Captures the frames the stack emits, so a test can read the transaction ID
// and source port the resolver chose - which is exactly the information an
// off-path attacker does *not* have, and the reason the anti-spoofing checks
// work at all.
struct Capture {
    std::vector<std::vector<std::byte>> frames;

    bool sink(Packet<FuzzTraits>&& f) {
        auto const d = f.data();
        frames.emplace_back(d.begin(), d.end());
        return true;
    }

    // Pull the UDP source port and DNS payload out of the last captured frame.
    struct Query {
        std::uint16_t          sport{};
        std::uint16_t          id{};
        std::vector<std::byte> payload;
        bool                   found{false};
    };

    [[nodiscard]] Query lastUdpQuery(std::uint16_t toPort) const {
        Query q{};
        for(auto const& f : std::views::reverse(frames)) {
            if(f.size() < 14 + 20 + 8) { continue; }
            if(f[12] != std::byte{0x08} || f[13] != std::byte{0x00}) { continue; }
            std::size_t const ihl = (std::to_integer<std::uint8_t>(f[14]) & 0x0f) * 4UZ;
            if(std::to_integer<std::uint8_t>(f[14 + 9]) != 17) { continue; }
            std::size_t const udp = 14 + ihl;
            if(f.size() < udp + 8) { continue; }
            auto const sport = loadBigEndian<std::uint16_t>(f, udp);
            auto const dport = loadBigEndian<std::uint16_t>(f, udp + 2);
            if(dport != toPort) { continue; }
            q.sport = sport;
            q.payload.assign(f.begin() + static_cast<std::ptrdiff_t>(udp) + 8, f.end());
            if(q.payload.size() >= 2) { q.id = loadBigEndian<std::uint16_t>(q.payload, 0); }
            q.found = true;
            return q;
        }
        return q;
    }
};

// Wrap a DNS payload in UDP/IP/Ethernet so it arrives the way a real reply
// would - through every source-address and port check on the way in.
std::vector<std::byte> udpFrame(MacAddress                 dstMac,
                                Ipv4Address                srcIp,
                                Ipv4Address                dstIp,
                                std::uint16_t              sport,
                                std::uint16_t              dport,
                                std::span<std::byte const> payload) {
    std::vector<std::byte> f(14 + 20 + 8 + payload.size(), std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f},
                           dstMac,
                           MacAddress{"02:00:00:00:00:02"},
                           EtherType::ipv4);

    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + 8 + payload.size()));
    ip[8] = std::byte{64};
    ip[9] = std::byte{17};   // UDP
    std::ranges::copy(srcIp.octets, ip.subspan(12).begin());
    std::ranges::copy(dstIp.octets, ip.subspan(16).begin());
    storeBigEndian<std::uint16_t>(ip, 10, 0);
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));

    auto const udp = ip.subspan(20);
    storeBigEndian<std::uint16_t>(udp, 0, sport);
    storeBigEndian<std::uint16_t>(udp, 2, dport);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(8 + payload.size()));
    std::ranges::copy(payload, udp.subspan(8).begin());
    storeBigEndian<std::uint16_t>(udp, 6, 0);   // checksum optional in IPv4 UDP
    return f;
}

}   // namespace

int main() {
    std::printf("DNS and SNTP tests\n");

    // ------------------------------------------------------------ name codec
    {
        auto const n = DnsName::fromText("www.example.com");
        check(n.has_value(), "a normal name encodes");
        check(n && n->length == 1 + 3 + 1 + 7 + 1 + 3 + 1,
              "the wire form is length-prefixed labels");

        auto const dotted = DnsName::fromText("www.example.com.");
        check(dotted.has_value() && dotted == n, "a trailing dot names the same thing");

        check(!DnsName::fromText("").has_value(), "the empty name is rejected");
        check(!DnsName::fromText("a..b").has_value(), "an empty label is rejected");
        check(!DnsName::fromText(".").has_value(), "a bare dot is rejected");

        std::string const tooLongLabel(64, 'a');
        check(!DnsName::fromText(tooLongLabel).has_value(),
              "a label longer than 63 bytes is rejected");

        std::string tooLongName;
        for(int i = 0; i < 40; ++i) { tooLongName += "abcdef."; }
        check(!DnsName::fromText(tooLongName).has_value(),
              "a name longer than 255 bytes is rejected");

        auto const upper = DnsName::fromText("WWW.Example.COM");
        check(upper.has_value() && upper == n, "names compare case-insensitively");
    }

    // ------------------------------------------------- compression: the good
    {
        // "example.com" at offset 12, then a pointer back to it.
        std::vector<std::byte> msg(12, std::byte{0});
        std::size_t const      target = msg.size();
        putName(msg, "example.com");
        std::size_t const ptrAt = msg.size();
        msg.push_back(static_cast<std::byte>(0xc0 | (target >> 8)));
        msg.push_back(static_cast<std::byte>(target & 0xff));

        DnsReader r{std::span<std::byte const>{msg}, ptrAt};
        DnsName   got{};
        check(r.name(got), "a backward compression pointer resolves");
        check(got == DnsName::fromText("example.com"), "the pointed-to name is what was written");
        check(r.pos == ptrAt + 2,
              "the cursor lands just past the pointer, not past what it pointed at");
    }

    // -------------------------------------------- compression: the attacks
    {
        // A pointer to itself: the naive decompressor never returns.
        std::vector<std::byte> selfref(12, std::byte{0});
        std::size_t const      at = selfref.size();
        selfref.push_back(static_cast<std::byte>(0xc0 | (at >> 8)));
        selfref.push_back(static_cast<std::byte>(at & 0xff));
        DnsReader r1{std::span<std::byte const>{selfref}, at};
        DnsName   n1{};
        check(!r1.name(n1), "a pointer to itself is rejected rather than followed");

        // A pointer forwards, which is how you build a loop out of two.
        std::vector<std::byte> forward(12, std::byte{0});
        forward.push_back(std::byte{0xc0});
        forward.push_back(std::byte{20});   // points past itself
        forward.resize(24, std::byte{0});
        DnsReader r2{std::span<std::byte const>{forward}, 12};
        DnsName   n2{};
        check(!r2.name(n2), "a forward compression pointer is rejected");

        // Two pointers that point at each other.
        std::vector<std::byte> pingpong(12, std::byte{0});
        pingpong.push_back(std::byte{0xc0});
        pingpong.push_back(std::byte{14});
        pingpong.push_back(std::byte{0xc0});
        pingpong.push_back(std::byte{12});
        DnsReader r3{std::span<std::byte const>{pingpong}, 14};
        DnsName   n3{};
        check(!r3.name(n3), "a pair of pointers referring to each other terminates");

        // A label whose length runs past the end of the message.
        std::vector<std::byte> overrun(12, std::byte{0});
        overrun.push_back(std::byte{60});    // claims 60 bytes
        overrun.push_back(std::byte{'a'});   // provides one
        DnsReader r4{std::span<std::byte const>{overrun}, 12};
        DnsName   n4{};
        check(!r4.name(n4), "a label running past the end of the message is rejected");

        // A truncated message with nothing at all.
        std::vector<std::byte> empty{};
        DnsReader              r5{std::span<std::byte const>{empty}, 0};
        DnsName                n5{};
        check(!r5.name(n5), "an empty message is rejected");
    }

    // ------------------------------------------------------- resolving for real
    // The whole exchange, through the real UDP path, so every source-address,
    // port, ID and question check runs.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack   = NetFuzz::NullLink::Stack;
        auto&   stack = link.stack;
        Capture cap{};
        stack.host.packetSink = PacketSink<FuzzTraits>::template bind<&Capture::sink>(cap);
        stack.host.secret     = NetFuzz::testKey(0x1234abcd);

        Ipv4Address const serverIp{"192.0.2.1"};
        stack.arp.insert(serverIp, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());

        DnsClient<Stack, FuzzClock, FuzzTraits> dns{stack};
        dns.start();
        dns.setServer(IpAddr{serverIp});
        check(dns.started(), "the resolver opens a socket");

        auto const h = dns.resolve("example.com");
        check(h.valid() && dns.status(h) == DnsStatus::pending, "a lookup is pending");

        auto const q = cap.lastUdpQuery(53);
        check(q.found, "a query went out to port 53");
        check(q.sport >= 49152, "the query used a random high source port");

        auto const reply = [&](std::uint16_t    id,
                               std::string_view qname,
                               std::uint16_t    qtype,
                               bool             answer,
                               std::uint16_t    rcode = 0) {
            std::vector<std::byte> m;
            put16(m, id);
            put16(m, static_cast<std::uint16_t>(0x8180U | rcode));
            put16(m, 1);
            put16(m, answer ? 1 : 0);
            put16(m, 0);
            put16(m, 0);
            putName(m, qname);
            put16(m, qtype);
            put16(m, 1);
            if(answer) {
                putName(m, qname);
                put16(m, qtype);
                put16(m, 1);
                put32(m, 300);
                put16(m, 4);
                m.push_back(std::byte{93});
                m.push_back(std::byte{184});
                m.push_back(std::byte{216});
                m.push_back(std::byte{34});
            }
            return m;
        };

        auto const deliver = [&](std::vector<std::byte> const& dnsmsg,
                                 Ipv4Address                   fromIp,
                                 std::uint16_t                 fromPort,
                                 std::uint16_t                 toPort) {
            auto f = udpFrame(stack.host.mac,
                              fromIp,
                              stack.host.ip,
                              fromPort,
                              toPort,
                              std::span<std::byte const>{dnsmsg});
            link.receive(std::span<std::byte>{f});
            dns.service(NetFuzz::tick());
        };

        // --- every forgery an off-path attacker can actually produce ---

        deliver(reply(static_cast<std::uint16_t>(q.id + 1), "example.com", dns::typeA, true),
                serverIp,
                53,
                q.sport);
        check(dns.status(h) == DnsStatus::pending, "a wrong transaction ID is refused");

        deliver(reply(q.id, "example.com", dns::typeA, true),
                Ipv4Address{"192.0.2.99"},
                53,
                q.sport);
        check(dns.status(h) == DnsStatus::pending, "a reply from the wrong server is refused");

        deliver(reply(q.id, "example.com", dns::typeA, true), serverIp, 5353, q.sport);
        check(dns.status(h) == DnsStatus::pending, "a reply from the wrong port is refused");

        deliver(reply(q.id, "elsewhere.com", dns::typeA, true), serverIp, 53, q.sport);
        check(dns.status(h) == DnsStatus::pending,
              "a reply echoing a different question is refused");

        deliver(reply(q.id, "example.com", dns::typeAaaa, true), serverIp, 53, q.sport);
        check(dns.status(h) == DnsStatus::pending,
              "a reply answering a different record type is refused");

        // --- and the genuine article ---
        deliver(reply(q.id, "example.com", dns::typeA, true), serverIp, 53, q.sport);
        check(dns.status(h) == DnsStatus::resolved, "the matching reply resolves the name");
        auto const addr = dns.address(h);
        check(addr.has_value() && addr->isV4() && addr->v4() == Ipv4Address{"93.184.216.34"},
              "the address is the one the server sent");

        // --- the cache answers the next identical lookup without a query ---
        dns.release(h);
        auto const beforeCached = cap.frames.size();
        auto const h2           = dns.resolve("example.com");
        check(dns.status(h2) == DnsStatus::resolved, "a cached name resolves immediately");
        check(cap.frames.size() == beforeCached, "and sends no query at all");
        dns.release(h2);

        // --- NXDOMAIN is a real answer, not a failure to retry forever ---
        auto const h3 = dns.resolve("nothing.invalid");
        check(h3.valid(), "a second lookup starts");
        auto const q3 = cap.lastUdpQuery(53);
        deliver(reply(q3.id, "nothing.invalid", dns::typeA, false, dns::rcodeNxDomain),
                serverIp,
                53,
                q3.sport);
        check(dns.status(h3) == DnsStatus::notFound,
              "a name the server says does not exist is reported as such");
        dns.release(h3);

        // --- a server that never answers must give up rather than hang ---
        auto const h4 = dns.resolve("silent.invalid");
        check(h4.valid(), "a lookup against a silent server starts");
        // The waits back off (2, 4, 8 s), so walk the clock in dnsTimeout
        // steps for the whole schedule rather than one step per retry.
        for(int i = 0; i < (1 << FuzzTraits::dnsRetries) + 2; ++i) {
            FuzzClock::advance(FuzzTraits::dnsTimeout + std::chrono::milliseconds{10});
            dns.service(NetFuzz::tick());
        }
        check(dns.status(h4) == DnsStatus::timedOut, "and eventually times out");
    }

    // ------------------------------------------------------------ SNTP maths
    {
        // The four-timestamp calculation, with a deliberately asymmetric but
        // known path: server is 5000 ms ahead, round trip 40 ms.
        NtpDate const t1{std::chrono::seconds{1000}, 0};
        NtpDate const t2{std::chrono::seconds{1005},
                         static_cast<std::uint32_t>(0.020 * 4294967296.0)};
        NtpDate const t3{std::chrono::seconds{1005},
                         static_cast<std::uint32_t>(0.021 * 4294967296.0)};
        NtpDate const t4{std::chrono::seconds{1000},
                         static_cast<std::uint32_t>(0.041 * 4294967296.0)};

        auto const offset = (NtpDate::difference(t2, t1) + NtpDate::difference(t3, t4)) / 2;
        auto const delay  = NtpDate::difference(t4, t1) - NtpDate::difference(t3, t2);

        check(offset > std::chrono::milliseconds{4980} && offset < std::chrono::milliseconds{5020},
              "the offset recovers the server's lead");
        check(delay >= std::chrono::milliseconds{38} && delay <= std::chrono::milliseconds{42},
              "the round trip is recovered");
    }

    {
        // Epoch conversion. Unix time 1704067200 is midnight UTC on the first
        // of January 2024.
        NtpTimestamp const t{
          static_cast<std::uint32_t>(1704067200U + sntp::unixEpochOffset.count()),
          0};
        auto const unixTime = t.dated().unixTime();
        check(unixTime.has_value()
                && unixTime->time_since_epoch() == std::chrono::milliseconds{1704067200000LL},
              "an NTP timestamp converts to Unix time");

        // RFC 4330 section 3: without the top bit a stamp is in 2036-2104. Unix time 2208988800 is
        // 2040-01-01, NTP second 4417977600 - 123010304 in the 32-bit field.
        NtpTimestamp const secondEra{123'010'304U, 0};
        auto const         later = secondEra.dated().unixTime();
        check(later.has_value()
                && later->time_since_epoch() == std::chrono::milliseconds{2208988800000LL},
              "one from the second era converts too (2040, not before 1970)");

        NtpDate const beforeEpoch{std::chrono::seconds{100}, 0};
        check(!beforeEpoch.unixTime().has_value(),
              "a timestamp before 1970 is reported as unusable, not as a negative time");

        NtpTimestamp const zero{0, 0};
        check(zero.zero(), "the zero timestamp is recognised");
    }

    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack       = NetFuzz::NullLink::Stack;
        auto& stack       = link.stack;
        stack.host.secret = NetFuzz::testKey(0xfeedface);

        SntpClient<Stack, FuzzClock, FuzzTraits> sntp{stack};
        check(!sntp.configured(), "no server means nothing is sent");
        sntp.start();
        sntp.setServer(IpAddr{Ipv4Address{"192.0.2.1"}});
        check(sntp.configured(), "a configured server is reported");
        check(!sntp.last().has_value(), "there is no sample before the first exchange");

        auto const before = link.transmitted;
        (void)sntp.query();
        check(link.transmitted > before, "a query is transmitted");
    }

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

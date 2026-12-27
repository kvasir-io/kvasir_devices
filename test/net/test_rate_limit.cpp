// The reply rate limiter, and the amplification it exists to prevent.
//
// Every packet this stack emits *because* a remote peer sent one is a lever:
// one forged packet in, one packet out, with the attacker choosing the rate
// and - by spoofing the source address - the victim. ICMP echo replies and TCP
// challenge ACKs are the classic pair, and both are required by their RFCs to
// be rate limited (RFC 4443 section 2.4(f), RFC 5961 section 7).
//
// `TokenBucket` had no test. Neither did the property that actually matters,
// which is not "the bucket arithmetic is right" but "a flood of echo requests
// does not produce a flood of echo replies". Those are different claims: the
// second can fail because the limiter was never wired in, or was wired into
// one address family and not the other, and no amount of testing the bucket in
// isolation would notice.
//
// So this checks both ends - the arithmetic directly, and the whole stack
// under a flood.
#include "HostEnvironment.hpp"
#include "kvasir/Net/TokenBucket.hpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) {
        std::printf("    [FAIL] %s\n", what.c_str());
        ++failures;
    }
}

void checkEqual(long               got,
                long               want,
                std::string const& what) {
    ++checks;
    if(got != want) {
        std::printf("    [FAIL] %s (got %ld, want %ld)\n", what.c_str(), got, want);
        ++failures;
    }
}

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using namespace std::chrono_literals;

FuzzClock::time_point at(std::chrono::milliseconds sinceStart) {
    return FuzzClock::time_point{sinceStart};
}

// ---------------------------------------------------------------------------
// The bucket itself
// ---------------------------------------------------------------------------

void testBurstThenDenial() {
    TokenBucket<FuzzClock> bucket{Rate<std::chrono::seconds>{.count = 10}};
    int                    allowed = 0;
    for(int i = 0; i < 25; ++i) {
        if(bucket.allow(at(0ms))) { ++allowed; }
    }
    checkEqual(allowed, 10, "a burst is capped at the bucket's capacity");
    checkEqual(bucket.available(), 0, "and empties it");
}

void testRefillIsProportionalToElapsedTime() {
    TokenBucket<FuzzClock> bucket{Rate<std::chrono::seconds>{.count = 100}};
    for(int i = 0; i < 100; ++i) { (void)bucket.allow(at(0ms)); }
    checkEqual(bucket.available(), 0, "drained");

    (void)bucket.allow(at(500ms));   // half a second at 100/s
    check(bucket.available() >= 48 && bucket.available() <= 50,
          "half a second refills about half the capacity");

    (void)bucket.allow(at(5'000ms));
    checkEqual(bucket.available(), 99, "a long idle period refills to capacity and no further");
}

void testIdleTimeDoesNotAccumulateBeyondCapacity() {
    TokenBucket<FuzzClock> bucket{Rate<std::chrono::seconds>{.count = 5}};
    // An hour of silence must not buy an hour's worth of replies; that would
    // hand an attacker the whole backlog in one burst.
    (void)bucket.allow(at(3'600'000ms));
    int allowed = 0;
    for(int i = 0; i < 100; ++i) {
        if(bucket.allow(at(3'600'000ms))) { ++allowed; }
    }
    checkEqual(allowed, 4, "an idle hour still only buys one bucket");
}

void testFractionalIntervalsAreNotLost() {
    // The subtle one, and the reason `refill` only advances its timestamp when
    // it actually earns something.
    //
    // At 10 per second a token is worth 100 ms. Asked every 10 ms, the naive
    // implementation computes "0 tokens earned" and moves the clock forward
    // anyway - so 100 ms of 10 ms steps earns nothing, and the bucket never
    // refills at all while being polled frequently. Which is exactly when a
    // limiter is being polled: under a flood.
    TokenBucket<FuzzClock> bucket{Rate<std::chrono::seconds>{.count = 10}};
    for(int i = 0; i < 10; ++i) { (void)bucket.allow(at(0ms)); }
    checkEqual(bucket.available(), 0, "drained");

    bool granted = false;
    for(auto t = 10ms; t <= 200ms; t += 10ms) {
        if(bucket.allow(at(t))) { granted = true; }
    }
    check(granted, "small polling intervals still add up to a token");
}

void testARateOverALongerPeriodRefillsOverThatPeriod() {
    // Six a minute: one token per ten seconds, and the burst is six.
    TokenBucket<FuzzClock, std::chrono::minutes> bucket{Rate<std::chrono::minutes>{.count = 6}};
    for(int i = 0; i < 6; ++i) { (void)bucket.allow(at(0ms)); }
    checkEqual(bucket.available(), 0, "a minute's budget spent at once");

    check(!bucket.allow(at(9'999ms)), "nothing is earned back inside the first ten seconds");
    check(bucket.allow(at(10'000ms)), "a token after ten seconds");
    (void)bucket.allow(at(10min));
    checkEqual(bucket.available(), 5, "and ten idle minutes refill one burst, no more");
}

void testZeroCapacityDeniesEverything() {
    TokenBucket<FuzzClock> bucket{Rate<std::chrono::seconds>{.count = 0}};
    check(!bucket.allow(at(0ms)), "a zero-capacity bucket allows nothing");
    check(!bucket.allow(at(10'000ms)), "and no amount of time changes that");
}

// ---------------------------------------------------------------------------
// The property that matters: the stack does not amplify
// ---------------------------------------------------------------------------

// A frame builder that is deliberately not the stack's own, so what is fed in
// is a byte string rather than a call into the code under test.
std::vector<std::byte> ethernet(std::array<std::byte,
                                           6>          destination,
                                std::array<std::byte,
                                           6>          source,
                                std::uint16_t          ethertype,
                                std::vector<std::byte> payload) {
    std::vector<std::byte> frame;
    frame.insert(frame.end(), destination.begin(), destination.end());
    frame.insert(frame.end(), source.begin(), source.end());
    frame.push_back(static_cast<std::byte>(ethertype >> 8));
    frame.push_back(static_cast<std::byte>(ethertype & 0xff));
    frame.insert(frame.end(), payload.begin(), payload.end());
    return frame;
}

std::uint16_t onesComplement(std::span<std::byte const> data) {
    std::uint32_t total = 0;
    for(std::size_t at2 = 0; at2 + 1 < data.size(); at2 += 2) {
        total += (static_cast<std::uint32_t>(static_cast<std::uint8_t>(data[at2])) << 8)
               | static_cast<std::uint8_t>(data[at2 + 1]);
    }
    if(data.size() % 2 != 0) {
        total += static_cast<std::uint32_t>(static_cast<std::uint8_t>(data.back())) << 8;
    }
    while((total >> 16) != 0) { total = (total & 0xffff) + (total >> 16); }
    return static_cast<std::uint16_t>(~total & 0xffff);
}

std::array<std::byte, 6> const deviceMac{std::byte{0x02},
                                         std::byte{0},
                                         std::byte{0},
                                         std::byte{0},
                                         std::byte{0},
                                         std::byte{0x01}};
std::array<std::byte, 6> const peerMac{std::byte{0x02},
                                       std::byte{0},
                                       std::byte{0},
                                       std::byte{0},
                                       std::byte{0},
                                       std::byte{0x99}};
std::array<std::byte, 4> const deviceIp{std::byte{192}, std::byte{0}, std::byte{2}, std::byte{50}};
std::array<std::byte, 4> const peerIp{std::byte{192}, std::byte{0}, std::byte{2}, std::byte{1}};

// An ARP request from the peer for our address: the stack answers it, and -
// crucially - that is the only announcement it will create a cache entry from,
// so it is how a test gets the peer resolved without spoofing.
std::vector<std::byte> arpRequestForUs() {
    std::vector<std::byte> body{std::byte{0},
                                std::byte{1},
                                std::byte{8},
                                std::byte{0},
                                std::byte{6},
                                std::byte{4},
                                std::byte{0},
                                std::byte{1}};
    body.insert(body.end(), peerMac.begin(), peerMac.end());
    body.insert(body.end(), peerIp.begin(), peerIp.end());
    body.insert(body.end(), 6, std::byte{0});
    body.insert(body.end(), deviceIp.begin(), deviceIp.end());
    std::array<std::byte, 6> const broadcast{std::byte{0xff},
                                             std::byte{0xff},
                                             std::byte{0xff},
                                             std::byte{0xff},
                                             std::byte{0xff},
                                             std::byte{0xff}};
    return ethernet(broadcast, peerMac, 0x0806, body);
}

std::vector<std::byte> icmpEchoRequest(std::uint16_t sequence) {
    std::vector<std::byte> icmp{std::byte{8},
                                std::byte{0},
                                std::byte{0},
                                std::byte{0},
                                std::byte{0x12},
                                std::byte{0x34},
                                static_cast<std::byte>(sequence >> 8),
                                static_cast<std::byte>(sequence & 0xff)};
    icmp.insert(icmp.end(), 24, std::byte{0x61});
    auto const checksum = onesComplement(icmp);
    icmp[2]             = static_cast<std::byte>(checksum >> 8);
    icmp[3]             = static_cast<std::byte>(checksum & 0xff);

    std::uint16_t const    total = static_cast<std::uint16_t>(20 + icmp.size());
    std::vector<std::byte> ip{std::byte{0x45},
                              std::byte{0},
                              static_cast<std::byte>(total >> 8),
                              static_cast<std::byte>(total & 0xff),
                              std::byte{0x12},
                              std::byte{0x34},
                              std::byte{0},
                              std::byte{0},
                              std::byte{64},
                              std::byte{1},
                              std::byte{0},
                              std::byte{0}};
    ip.insert(ip.end(), peerIp.begin(), peerIp.end());
    ip.insert(ip.end(), deviceIp.begin(), deviceIp.end());
    auto const header = onesComplement(ip);
    ip[10]            = static_cast<std::byte>(header >> 8);
    ip[11]            = static_cast<std::byte>(header & 0xff);
    ip.insert(ip.end(), icmp.begin(), icmp.end());

    return ethernet(deviceMac, peerMac, 0x0800, ip);
}

// A UDP datagram to a port nobody listens on. UDP checksum 0 is legal for
// IPv4 (RFC 768), which keeps this builder to the IP header sum.
std::vector<std::byte> udpToClosedPort(std::uint16_t sourcePort) {
    std::vector<std::byte> udp{static_cast<std::byte>(sourcePort >> 8),
                               static_cast<std::byte>(sourcePort & 0xff),
                               std::byte{0x1f},
                               std::byte{0x90},   // 8080: nothing bound there
                               std::byte{0},
                               std::byte{8 + 4},
                               std::byte{0},
                               std::byte{0}};
    udp.insert(udp.end(), 4, std::byte{0x55});

    std::uint16_t const    total = static_cast<std::uint16_t>(20 + udp.size());
    std::vector<std::byte> ip{std::byte{0x45},
                              std::byte{0},
                              static_cast<std::byte>(total >> 8),
                              static_cast<std::byte>(total & 0xff),
                              std::byte{0x56},
                              std::byte{0x78},
                              std::byte{0},
                              std::byte{0},
                              std::byte{64},
                              std::byte{17},
                              std::byte{0},
                              std::byte{0}};
    ip.insert(ip.end(), peerIp.begin(), peerIp.end());
    ip.insert(ip.end(), deviceIp.begin(), deviceIp.end());
    auto const header = onesComplement(ip);
    ip[10]            = static_cast<std::byte>(header >> 8);
    ip[11]            = static_cast<std::byte>(header & 0xff);
    ip.insert(ip.end(), udp.begin(), udp.end());
    return ethernet(deviceMac, peerMac, 0x0800, ip);
}

void testAClosedPortFloodDoesNotBecomeAnUnreachableFlood() {
    // RFC 4443 section 2.4(f) / RFC 1812 section 4.3.2.8: ICMP ERRORS are
    // rate limited, for the same reason echo replies are - each is a packet
    // sent to whoever the attacker wrote in the source field. The echo path
    // had a budget; Destination Unreachable (Port) had none, and a UDP flood
    // at a closed port was a line-rate 1:1 reflector.
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto              arp = arpRequestForUs();
    link.receive(std::span<std::byte>{arp});
    link.transmitted = 0;

    constexpr int flood = 1000;
    for(int i = 0; i < flood; ++i) {
        auto frame = udpToClosedPort(static_cast<std::uint16_t>(40000 + i));
        link.receive(std::span<std::byte>{frame});
    }
    auto const limit = NetFuzz::FuzzTraits::icmpErrorRate.count;
    check(link.transmitted <= limit,
          "a flood at a closed UDP port draws at most `icmpErrorRate` unreachables");
    check(link.transmitted > 0, "but a closed port is still reported");
    // and both outcomes are counted (the budget once had no accounting, so a missing unreachable could not be
    // told apart from one the budget refused)
    auto const& stats = link.stack.host.stats;
    checkEqual(static_cast<long>(stats.icmpErrorsSent),
               static_cast<long>(link.transmitted),
               "icmp_errors_sent counts every unreachable that left");
    checkEqual(static_cast<long>(stats.icmpErrorsRateLimited),
               static_cast<long>(flood) - static_cast<long>(link.transmitted),
               "icmp_errors_rate_limited counts every one the budget refused");
    checkEqual(static_cast<long>(stats.icmpv6ErrorsSent)
                 + static_cast<long>(stats.icmpv6ErrorsRateLimited),
               0,
               "the v6 pair stays 0");
    std::printf("    %d datagrams in one instant -> %zu unreachables (budget %u)\n",
                flood,
                link.transmitted,
                limit);

    // And the error budget is its own: spending it must not silence echo,
    // or an attacker who floods a closed port has also made the device
    // unpingable (and vice versa - a ping flood must not hide real errors).
    link.transmitted = 0;
    auto ping        = icmpEchoRequest(1);
    link.receive(std::span<std::byte>{ping});
    checkEqual(static_cast<long>(link.transmitted),
               1,
               "an echo request is still answered after the error budget is spent");
}

// An IGMPv2 General Membership Query (RFC 2236) to 224.0.0.1, with or
// without a correct IGMP checksum, of the given length.
std::vector<std::byte> igmpQuery(bool        goodChecksum,
                                 std::size_t length = 8) {
    std::vector<std::byte> igmp(length, std::byte{0});
    if(length > 0) { igmp[0] = std::byte{0x11}; }
    if(length > 1) { igmp[1] = std::byte{100}; }   // max response time, 10 s
    if(length >= 4) {
        auto const sum = onesComplement(igmp);
        igmp[2]        = static_cast<std::byte>(sum >> 8);
        igmp[3]        = static_cast<std::byte>(sum & 0xff);
        if(!goodChecksum) { igmp[3] ^= std::byte{0x01}; }
    }
    std::array<std::byte, 4> const allHosts{std::byte{224},
                                            std::byte{0},
                                            std::byte{0},
                                            std::byte{1}};
    std::uint16_t const            total = static_cast<std::uint16_t>(20 + igmp.size());
    std::vector<std::byte>         ip{std::byte{0x45},
                                      std::byte{0},
                                      static_cast<std::byte>(total >> 8),
                                      static_cast<std::byte>(total & 0xff),
                                      std::byte{0x9a},
                                      std::byte{0xbc},
                                      std::byte{0},
                                      std::byte{0},
                                      std::byte{1},
                                      std::byte{2},   // IGMP
                                      std::byte{0},
                                      std::byte{0}};
    ip.insert(ip.end(), peerIp.begin(), peerIp.end());
    ip.insert(ip.end(), allHosts.begin(), allHosts.end());
    auto const header = onesComplement(ip);
    ip[10]            = static_cast<std::byte>(header >> 8);
    ip[11]            = static_cast<std::byte>(header & 0xff);
    ip.insert(ip.end(), igmp.begin(), igmp.end());
    std::array<std::byte, 6> const mcast{std::byte{0x01},
                                         std::byte{0x00},
                                         std::byte{0x5e},
                                         std::byte{0x00},
                                         std::byte{0x00},
                                         std::byte{0x01}};
    return ethernet(mcast, peerMac, 0x0800, ip);
}

void testAnIgmpQueryIsValidatedAndItsAnswerBudgeted() {
    // No test ever fed an IGMP query to the stack; the responder checked one
    // byte and answered with a report per joined group, unbudgeted. RFC 2236
    // section 2: eight octets and a checksum.
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.ip           = Kvasir::Net::Ipv4Address{"192.0.2.50"};
    (void)stack.joinMulticast(Kvasir::Net::IpAddr{Kvasir::Net::Ipv4Address{"239.1.2.3"}});
    (void)stack.joinMulticast(Kvasir::Net::IpAddr{Kvasir::Net::Ipv4Address{"239.1.2.4"}});

    link.transmitted = 0;
    auto good        = igmpQuery(true);
    link.receive(std::span<std::byte>{good});
    checkEqual(static_cast<long>(link.transmitted),
               2,
               "a valid general query draws one report per joined group");

    link.transmitted = 0;
    auto bad         = igmpQuery(false);
    link.receive(std::span<std::byte>{bad});
    checkEqual(static_cast<long>(link.transmitted),
               0,
               "a query with a bad IGMP checksum draws nothing");

    auto tiny = igmpQuery(true, 4);
    link.receive(std::span<std::byte>{tiny});
    checkEqual(static_cast<long>(link.transmitted),
               0,
               "a query shorter than eight octets draws nothing");

    for(int i = 0; i < 500; ++i) {
        auto q = igmpQuery(true);
        link.receive(std::span<std::byte>{q});
    }
    check(link.transmitted <= 2UZ * NetFuzz::FuzzTraits::icmpReplyRate.count,
          "five hundred queries in an instant draw at most the reply budget's worth of reports");
    check(link.transmitted > 0, "while the first of them are still answered");
}

void testAnEchoFloodDoesNotBecomeAReplyFlood() {
    FuzzClock::reset();
    NetFuzz::NullLink link{};

    auto arp = arpRequestForUs();
    link.receive(std::span<std::byte>{arp});
    link.transmitted = 0;   // the ARP reply is not what is being counted

    // One thousand echo requests inside a single millisecond. A stack without
    // a limiter answers every one of them, and an attacker who spoofed the
    // source has just pointed a thousand packets at somebody else.
    constexpr int flood = 1000;
    for(int i = 0; i < flood; ++i) {
        auto frame = icmpEchoRequest(static_cast<std::uint16_t>(i));
        link.receive(std::span<std::byte>{frame});
    }

    auto const limit = NetFuzz::FuzzTraits::icmpReplyRate.count;
    check(link.transmitted <= limit,
          "a flood of echo requests is answered at most `icmpReplyRate` times");
    check(link.transmitted > 0, "but the limiter does not silence the stack entirely");
    check(link.stack.host.stats.icmpEchoRateLimited == flood - link.transmitted,
          "and every request that got no answer is counted");
    std::printf("    %d requests in one instant -> %zu replies (budget %u)\n",
                flood,
                link.transmitted,
                limit);
}

void testTheBudgetRecoversOverTime() {
    FuzzClock::reset();
    NetFuzz::NullLink link{};

    auto arp = arpRequestForUs();
    link.receive(std::span<std::byte>{arp});
    link.transmitted = 0;

    auto const limit = NetFuzz::FuzzTraits::icmpReplyRate.count;
    for(int i = 0; i < 200; ++i) {
        auto frame = icmpEchoRequest(static_cast<std::uint16_t>(i));
        link.receive(std::span<std::byte>{frame});
    }
    auto const first = link.transmitted;
    check(first <= limit, "the first burst is capped");

    // A second later the budget is back, so a legitimate peer that pings once
    // a second is never refused. A limiter that latched would be a denial of
    // service of its own.
    FuzzClock::advance(std::chrono::milliseconds{1000});
    link.transmitted = 0;
    auto frame       = icmpEchoRequest(9999);
    link.receive(std::span<std::byte>{frame});
    checkEqual(static_cast<long>(link.transmitted),
               1,
               "a ping one second later is answered normally");
}

// RFC 1122 section 3.2.2 and RFC 1812 section 4.3.2.7: no ICMP error answers "a packet sent as a Link Layer broadcast
// or multicast" - whatever IP address it carries, every station on the link received it. Each case on a fresh link
// (its own error budget), the datagram to our unicast address and a closed port; the guard is told apart from the
// budget by the counters, not by frames.
void testADatagramToAGroupMacIsNotAnswered() {
    struct Case {
        std::array<std::byte, 6> mac;
        char const*              what;
        long                     answered;
    };

    for(auto const& c :
        {
          Case{                       deviceMac,"to our MAC: a Port Unreachable", 1                            },
          Case{{std::byte{0xff},
std::byte{0xff},
std::byte{0xff},
std::byte{0xff},
std::byte{0xff},
std::byte{0xff}},
               "to the broadcast MAC: no error", 0              },
          Case{{std::byte{0x01},
std::byte{0x00},
std::byte{0x5e},
std::byte{0x00},
std::byte{0x00},
std::byte{0x01}},
               "to a group MAC (01:00:5e:00:00:01): no error", 0}
    })
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        auto              arp = arpRequestForUs();
        link.receive(std::span<std::byte>{arp});
        auto frame = udpToClosedPort(40001);
        std::ranges::copy(c.mac, frame.begin());
        link.receive(std::span<std::byte>{frame});
        auto const& stats = link.stack.host.stats;
        checkEqual(static_cast<long>(stats.icmpErrorsSent)
                     + static_cast<long>(stats.icmpErrorsRateLimited),
                   c.answered,
                   std::string{"a datagram for our address at a closed port, "} + c.what);
    }
}

}   // namespace

int main() {
    std::printf("token bucket\n");
    testBurstThenDenial();
    testRefillIsProportionalToElapsedTime();
    testIdleTimeDoesNotAccumulateBeyondCapacity();
    testFractionalIntervalsAreNotLost();
    testARateOverALongerPeriodRefillsOverThatPeriod();
    testZeroCapacityDeniesEverything();

    std::printf("amplification, end to end\n");
    testAnEchoFloodDoesNotBecomeAReplyFlood();
    testAClosedPortFloodDoesNotBecomeAnUnreachableFlood();
    testADatagramToAGroupMacIsNotAnswered();
    testAnIgmpQueryIsValidatedAndItsAnswerBudgeted();
    testTheBudgetRecoversOverTime();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

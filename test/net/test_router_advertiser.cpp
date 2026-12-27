// The Router Advertisement sender - the piece that makes this device a router.
//
// Two things make it worth its own tests. It EMITS to the whole link's
// multicast group, so anything that can make it emit more often is an
// amplifier pointed at every station present. And what it advertises becomes
// the address of every station that hears it, so the contents have to agree
// with what the device itself believes.

#include "HostEnvironment.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <span>
#include <string>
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
    std::printf("  %-66s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

MacAddress const  stationMac{"02:00:00:00:00:55"};
Ipv6Address const stationLinkLocal{"fe80::ff:fe55:1"};

// A Router Solicitation as a station sends one: to ff02::2, hop limit 255.
std::vector<std::byte> routerSolicitation() {
    std::vector<std::byte> icmp(8, std::byte{0});
    icmp[0] = std::byte{133};   // Router Solicitation

    Ipv6Address const allRouters{"ff02::2"};
    storeBigEndian<std::uint16_t>(icmp, 2, l4ChecksumV6(stationLinkLocal, allRouters, 58, icmp));

    std::vector<std::byte>            frame(14 + 40 + icmp.size(), std::byte{0});
    std::array<std::uint8_t, 6> const dstMac{0x33, 0x33, 0, 0, 0, 2};
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = static_cast<std::byte>(dstMac[i]); }
    for(std::size_t i = 0; i < 6; ++i) { frame[6 + i] = stationMac.octets[i]; }
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);

    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};
    frame[14 + 7] = std::byte{255};
    std::ranges::copy(stationLinkLocal.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(allRouters.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    return frame;
}

// A device advertising a /64, with its link-local already configured.
struct Router {
    NetFuzz::NullLink link;

    explicit Router(Ipv6Address prefix = Ipv6Address{"2001:db8:aa:bb::"}) {
        FuzzClock::reset();
        link.stack.host.v6LinkLocal = linkLocalFromMac(link.stack.host.mac);
        link.stack.advertiser.start(typename decltype(link.stack.advertiser)::Config{
          .prefix   = prefix,
          .interval = std::chrono::milliseconds{15'000}});
        link.transmitted = 0;
    }

    Router(Router const&)            = delete;
    Router& operator=(Router const&) = delete;

    void tick(std::chrono::milliseconds by) { link.tick(by); }

    void solicit() {
        auto frame = routerSolicitation();
        link.receive(frame);
    }

    [[nodiscard]] std::size_t sent() const { return link.transmitted; }

    // Count ADVERTISEMENTS, not frames.
    //
    // `transmitted` counts everything the stack emits, and over any real span
    // of time that includes MLD reports, neighbour solicitations and DAD
    // probes. Asserting on it made "a stopped advertiser is silent" fail
    // against traffic that had nothing to do with the advertiser.
    std::size_t countAdvertisements(std::chrono::milliseconds over,
                                    std::chrono::milliseconds step) {
        std::size_t seen = 0;
        for(std::chrono::milliseconds elapsed{}; elapsed < over; elapsed += step) {
            link.lastFrame.clear();
            tick(step);
            if(!lastAdvertisement().empty()) { ++seen; }
        }
        return seen;
    }

    // The ICMPv6 body of the last frame emitted, if it was a Router
    // Advertisement.
    [[nodiscard]] std::span<std::byte const> lastAdvertisement() const {
        auto const& f = link.lastFrame;
        if(f.size() < 14 + 40 + 16) { return {}; }
        if(f[14 + 6] != std::byte{58}) { return {}; }
        std::span<std::byte const> body{f};
        body = body.subspan(14 + 40);
        if(body[0] != std::byte{134}) { return {}; }
        return body;
    }
};

// ---------------------------------------------------------------------------

void testItAdvertisesPeriodically() {
    Router router;
    router.tick(std::chrono::milliseconds{1});
    check(router.sent() >= 1, "a running advertiser emits on the first service pass");
    check(!router.lastAdvertisement().empty(), "and what it emits is a Router Advertisement");
}

void testTheAdvertisementCarriesHopLimit255() {
    // Every receiver checks this and discards the advertisement otherwise, so
    // getting it wrong makes the router silently invisible.
    Router router;
    router.tick(std::chrono::milliseconds{1});
    check(router.link.lastFrame.size() > 14 + 7 && router.link.lastFrame[14 + 7] == std::byte{255},
          "advertisements are sent with hop limit 255");
}

void testASolicitationIsAnsweredSoonerThanTheTimer() {
    // A solicitation must pull the next advertisement forward - that is what
    // it is for - but it cannot pull it inside MIN_DELAY_BETWEEN_RAS. With the
    // periodic interval at 15 s and the floor at 3 s, an answer has to arrive
    // in between: promptly, but not on demand.
    Router router;
    router.tick(std::chrono::milliseconds{1});   // the periodic one
    router.solicit();

    check(
      router.countAdvertisements(std::chrono::milliseconds{2'000}, std::chrono::milliseconds{100})
        == 0,
      "a solicitation does not produce an advertisement inside the 3 s floor");
    check(
      router.countAdvertisements(std::chrono::milliseconds{2'000}, std::chrono::milliseconds{100})
        >= 1,
      "but is answered well before the 15 s periodic interval");
}

void testSolicitationsCannotDriveUnboundedAdvertisements() {
    // RFC 4861 section 6.2.6: a router rate-limits solicited advertisements
    // (MIN_DELAY_BETWEEN_RAS, 3 seconds) and delays each one randomly. Without
    // a limit, an unauthenticated 70-byte solicitation - which any station on
    // the link can send, as fast as it likes - produces a 96-byte advertisement
    // to ff02::1, delivered to EVERY station present. That is the same
    // amplifier the ICMPv6 echo path already budgets against, pointed at the
    // whole network instead of one victim.
    Router router;
    router.tick(std::chrono::milliseconds{1});
    auto const before = router.sent();

    (void)before;
    // A hundred solicitations inside a second.
    std::size_t emitted = 0;
    for(int i = 0; i < 100; ++i) {
        router.solicit();
        router.link.lastFrame.clear();
        router.tick(std::chrono::milliseconds{10});
        if(!router.lastAdvertisement().empty()) { ++emitted; }
    }
    check(emitted <= 4,
          "a hundred solicitations in one second do not produce a hundred advertisements (got "
            + std::to_string(emitted) + ")");
}

void testTheAdvertisedPrefixIsMaskedToItsLength() {
    // The option says "prefix length 64" and then carries sixteen bytes. What
    // this device believes is on-link (host.v6_prefix) IS masked to /64 in
    // start(); what it TELLS everyone else was copied whole. A configuration
    // with interface bits set therefore advertises a prefix that disagrees with
    // the router's own on-link table, and stations SLAAC from the unmasked one.
    Router router{Ipv6Address{"2001:db8:aa:bb::dead:beef"}};
    router.tick(std::chrono::milliseconds{1});

    auto const body = router.lastAdvertisement();
    check(!body.empty(), "an advertisement was emitted");
    if(body.size() < 16 + 8 + 32) {
        check(false, "the advertisement carries a prefix information option");
        return;
    }
    // Prefix Information option starts at 16 + 8 (after the link-layer option);
    // its prefix is the last 16 bytes of the 32-byte option.
    auto const prefix     = body.subspan(16 + 8 + 16, 16);
    bool       tailIsZero = true;
    for(std::size_t i = 8; i < 16; ++i) {
        if(prefix[i] != std::byte{0}) { tailIsZero = false; }
    }
    check(tailIsZero, "the advertised /64 has its interface bits cleared");

    // And it must agree with what the router itself treats as on-link.
    bool agrees = true;
    for(std::size_t i = 0; i < 16; ++i) {
        if(prefix[i] != router.link.stack.host.v6AdvertisedPrefix.bytes[i]) { agrees = false; }
    }
    check(agrees, "and matches the prefix the router treats as on-link");
}

// The advertiser and SLAAC each own a prefix, and neither may take the other's.
//
// Measured on hardware before this was split: starting the advertiser on a
// device that had already autoconfigured replaced the SLAAC prefix with the
// advertised one, `stop()` never put it back, and for the rest of that boot
// every address in the device's OWN subnet was treated as off-link and sent to
// the router instead of to the neighbour.
void testTheAdvertiserDoesNotTakeTheSlaacPrefix() {
    Router router{Ipv6Address{"2001:db8:aa:bb::"}};
    auto&  host = router.link.stack.host;

    // As if an advertisement had been received: a global address on one prefix.
    host.v6Prefix = Ipv6Address{"2001:db8:cc:dd::"};
    (void)host.setV6Address(Ipv6Address{"2001:db8:cc:dd::1"},
                            Ipv6Address{"2001:db8:cc:dd::"},
                            std::remove_reference_t<decltype(host)>::infiniteLifetime,
                            std::remove_reference_t<decltype(host)>::infiniteLifetime);

    router.link.stack.advertiser.start(typename decltype(router.link.stack.advertiser)::Config{
      .prefix = Ipv6Address{"2001:db8:aa:bb::"}});

    check(host.v6Prefix == Ipv6Address{"2001:db8:cc:dd::"},
          "starting the advertiser leaves the SLAAC prefix alone");
    check(host.v6AdvertisedPrefix == Ipv6Address{"2001:db8:aa:bb::"},
          "and records its own prefix separately");

    // Both are on-link: one because we are a host on it, one because we route it.
    check(router.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:cc:dd::99"}),
          "a neighbour in the SLAAC prefix is on-link");
    check(router.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:aa:bb::99"}),
          "a station in the advertised prefix is on-link");
    check(!router.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:ee:ff::99"}),
          "an address in neither prefix is not");

    router.link.stack.advertiser.stop();
    check(host.v6Prefix == Ipv6Address{"2001:db8:cc:dd::"},
          "stopping the advertiser still leaves the SLAAC prefix alone");
    check(!router.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:aa:bb::99"}),
          "and the subnet it no longer routes stops being on-link");
}

// A pure router - an access point - never RECEIVES an advertisement, so it has
// no global address of its own. on_link() used to bail out on exactly that, so
// the prefix the router had just handed its stations was not on-link for the
// router itself and every reply went to `v6_router`, which a router has no
// reason to have set.
void testARouterWithoutAGlobalAddressIsOnLinkForWhatItAdvertises() {
    Router      router{Ipv6Address{"2001:db8:aa:bb::"}};
    auto const& host = router.link.stack.host;
    router.tick(std::chrono::milliseconds{1});

    check(!host.v6HasGlobal(), "this router has no global address of its own");
    check(router.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:aa:bb::99"}),
          "a station in the advertised prefix is still on-link");
    check(router.link.stack.ipv6.nextHop(Ipv6Address{"2001:db8:aa:bb::99"})
            == Ipv6Address{"2001:db8:aa:bb::99"},
          "so it is reached directly, not via a router this device does not have");
}

void testAStoppedAdvertiserIsSilent() {
    Router router;
    router.tick(std::chrono::milliseconds{1});
    router.link.stack.advertiser.stop();
    check(router.countAdvertisements(std::chrono::milliseconds{60'000},
                                     std::chrono::milliseconds{1'000})
            == 0,
          "a stopped advertiser emits nothing on its timer");
    router.solicit();
    router.link.lastFrame.clear();
    router.tick(std::chrono::milliseconds{1});
    check(router.lastAdvertisement().empty(), "nor when solicited");
}

void testItDoesNotAdvertiseBeforeItHasAnAddress() {
    // The source of an advertisement is our link-local address. Sending one
    // before that exists would advertise from ::.
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    link.stack.host.v6LinkLocal = Ipv6Address{};   // unconfigured
    link.stack.advertiser.start(
      typename decltype(link.stack.advertiser)::Config{.prefix = Ipv6Address{"2001:db8::"}});
    link.transmitted = 0;
    link.lastFrame.clear();
    link.tick(std::chrono::milliseconds{1});
    bool const wasAdvertisement = link.lastFrame.size() >= 14 + 40 + 16
                               && link.lastFrame[14 + 6] == std::byte{58}
                               && link.lastFrame[14 + 40] == std::byte{134};
    check(!wasAdvertisement, "no advertisement is sent before the router has a link-local");
}

}   // namespace

int main() {
    std::printf("Router advertiser\n");
    testItAdvertisesPeriodically();
    testTheAdvertisementCarriesHopLimit255();
    testASolicitationIsAnsweredSoonerThanTheTimer();
    testSolicitationsCannotDriveUnboundedAdvertisements();
    testTheAdvertisedPrefixIsMaskedToItsLength();
    testTheAdvertiserDoesNotTakeTheSlaacPrefix();
    testARouterWithoutAGlobalAddressIsOnLinkForWhatItAdvertises();
    testAStoppedAdvertiserIsSilent();
    testItDoesNotAdvertiseBeforeItHasAnAddress();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

// SLAAC and Router Advertisement handling, driven by real frames.
//
// The RA is the single most dangerous message this stack accepts. It is
// unauthenticated, it arrives before the device has any address to defend
// itself with, and one of them decides the device's global address, its prefix
// and its default router. The hop-limit-255 rule (checked in Icmpv6.hpp) proves
// only that the sender is on the same link - it says nothing about whether the
// sender is honest, and on a link with any untrusted device that is a low bar.
//
// So everything RFC 4862 section 5.5.3 tells a host to reject, it must reject.
// These tests build advertisements byte by byte, put them through the real
// receive path with a correct checksum, and ask what the stack configured.

#include "HostEnvironment.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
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
    std::printf("  %-66s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

MacAddress const routerMac{"02:00:00:00:00:aa"};

// A router's link-local source address, which is what RFC 4861 section 6.1.2
// requires an advertisement to come from.
Ipv6Address const routerLinkLocal{"fe80::ff:feaa:1"};

// Prefix Information option, RFC 4861 section 4.6.2. Thirty-two bytes:
// type, length-in-8-octet-units, prefix length, flags, valid lifetime,
// preferred lifetime, reserved, then the prefix itself.
struct PrefixOption {
    std::uint8_t  prefixLength = 64;
    std::uint8_t  flags        = 0xC0;   // on-Link | Autonomous, as routers send it
    std::uint32_t valid        = 86400;
    std::uint32_t preferred    = 14400;
    Ipv6Address   prefix{"2001:db8:1:2::"};
};

std::vector<std::byte> prefixOption(PrefixOption const& option) {
    std::vector<std::byte> out(32, std::byte{0});
    out[0] = std::byte{3};   // Prefix Information
    out[1] = std::byte{4};   // 4 * 8 = 32 bytes
    out[2] = static_cast<std::byte>(option.prefixLength);
    out[3] = static_cast<std::byte>(option.flags);
    storeBigEndian<std::uint32_t>(out, 4, option.valid);
    storeBigEndian<std::uint32_t>(out, 8, option.preferred);
    std::ranges::copy(option.prefix.bytes, out.begin() + 16);
    return out;
}

// A complete Ethernet + IPv6 + ICMPv6 Router Advertisement, checksummed.
// `router_lifetime` is a parameter rather than the hard-coded 1800 it used to
// be, so a test can send the zero that means "I am not a default router".
std::vector<std::byte> routerAdvertisement(PrefixOption const&           option,
                                           Ipv6Address                   source   = routerLinkLocal,
                                           std::uint8_t                  hopLimit = 255,
                                           std::uint16_t                 routerLifetime = 1800,
                                           std::vector<std::byte> const& more           = {}) {
    // RA body: cur hop limit, flags, router lifetime, reachable time,
    // retrans timer - 16 bytes with the ICMPv6 header - then the options.
    std::vector<std::byte> icmp(16, std::byte{0});
    icmp[0] = std::byte{134};   // Router Advertisement
    icmp[4] = std::byte{64};    // cur hop limit
    storeBigEndian<std::uint16_t>(icmp, 6, routerLifetime);
    auto const opt = prefixOption(option);
    icmp.insert(icmp.end(), opt.begin(), opt.end());
    icmp.insert(icmp.end(), more.begin(), more.end());

    Ipv6Address const allNodes{"ff02::1"};
    auto const        sum = l4ChecksumV6(source, allNodes, 58, icmp);
    storeBigEndian<std::uint16_t>(icmp, 2, sum);

    std::vector<std::byte> frame(14 + 40 + icmp.size(), std::byte{0});
    // Ethernet: to the all-nodes multicast MAC.
    std::array<std::uint8_t, 6> const dstMac{0x33, 0x33, 0, 0, 0, 1};
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = static_cast<std::byte>(dstMac[i]); }
    for(std::size_t i = 0; i < 6; ++i) { frame[6 + i] = routerMac.octets[i]; }
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);

    frame[14] = std::byte{0x60};   // version 6
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};   // next header: ICMPv6
    frame[14 + 7] = static_cast<std::byte>(hopLimit);
    std::ranges::copy(source.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(allNodes.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    return frame;
}

// A Recursive DNS Server option, RFC 8106 section 5.1: type 25; the length in units of eight octets - "the minimum
// value is 3 if one IPv6 address is contained in the option. Every additional RDNSS address increases the length
// by 2"; two reserved octets; the lifetime in seconds; the addresses.
std::vector<std::byte> resolverOption(std::uint32_t                   lifetime,
                                      std::vector<Ipv6Address> const& servers) {
    std::vector<std::byte> out(8 + 16 * servers.size(), std::byte{0});
    out[0] = std::byte{25};
    out[1] = static_cast<std::byte>(1 + 2 * servers.size());
    storeBigEndian<std::uint32_t>(out, 4, lifetime);
    for(std::size_t i = 0; i < servers.size(); ++i) {
        std::ranges::copy(servers[i].bytes, out.begin() + static_cast<long>(8 + 16 * i));
    }
    return out;
}

std::vector<std::byte> advertisementNaming(std::uint32_t                   lifetime,
                                           std::vector<Ipv6Address> const& servers) {
    return routerAdvertisement(PrefixOption{},
                               routerLinkLocal,
                               255,
                               1800,
                               resolverOption(lifetime, servers));
}

// A stack advanced to the point where it is soliciting a router - link-local
// DAD done - which is the only state in which an advertisement is accepted.
// Up to the test of the link-local address: its first messages wait a random time.
std::chrono::milliseconds untilProbing(NetFuzz::NullLink& link) {
    std::chrono::milliseconds waited{0};
    while(link.stack.slaac.tentative.isUnspecified() && waited < std::chrono::seconds{5}) {
        link.tick(std::chrono::milliseconds{10});
        waited += std::chrono::milliseconds{10};
    }
    return waited;
}

struct Soliciting {
    NetFuzz::NullLink link;

    Soliciting() {
        FuzzClock::reset();
        untilProbing(link);
        // Link-local DAD has to expire before the stack starts soliciting.
        link.tick(FuzzTraits::dadWait + std::chrono::milliseconds{100});
    }

    auto& slaac() { return link.stack.slaac; }

    auto& host() { return link.stack.host; }

    // Deliver an advertisement and let DAD on the derived address finish, so
    // the test observes the committed outcome rather than a tentative one.
    void deliver(std::vector<std::byte> frame) {
        link.receive(frame);
        link.tick(FuzzTraits::dadWait + std::chrono::milliseconds{100});
    }
};

// ---------------------------------------------------------------------------

void testTheHarnessReachesSoliciting() {
    Soliciting device;
    using SlaacState = std::remove_reference_t<decltype(device.slaac())>::State;
    check(device.slaac().state == SlaacState::soliciting,
          "the device solicits a router once link-local DAD passes");
    check(!device.host().v6LinkLocal.isUnspecified(),
          "and has committed a link-local address to configure from");
}

void testAWellFormedAdvertisementIsAccepted() {
    // The positive control. Without it, a test that asserts "rejected" proves
    // only that the harness never worked.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{}));

    check(device.host().v6HasGlobal(), "a well-formed advertisement configures a global address");
    check(device.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:1:2::77"}),
          "and records its prefix as on-link");
    check(device.host().v6Router == routerLinkLocal, "and its router");
    check(device.host().v6Global().bytes[0] == std::byte{0x20},
          "the configured address is built from the advertised prefix");
}

// The same packet with a Fragment header in front of the ICMPv6 message: an atomic fragment (RFC 8200 section 4.5,
// offset 0, M clear - one fragment that is the whole datagram). The upper-layer checksum does not change: its pseudo
// header has the same addresses and the same upper-layer length.
std::vector<std::byte> withFragmentHeader(std::vector<std::byte> frame) {
    std::array<std::byte, 8> fragment{};
    fragment[0] = frame[14 + 6];   // the next header behind it: ICMPv6
    storeBigEndian<std::uint32_t>(std::span<std::byte>{fragment}, 4, 0x6980);   // identification
    frame[14 + 6]     = std::byte{44};                                          // Fragment
    auto const length = loadBigEndian<std::uint16_t>(frame, 14 + 4);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 4,
                                  static_cast<std::uint16_t>(length + fragment.size()));
    frame.insert(frame.begin() + 14 + 40, fragment.begin(), fragment.end());
    return frame;
}

long stackCounter(NetFuzz::NullLink const& link,
                  std::string_view         name) {
    long value = -1;
    link.stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

void testAFragmentedAdvertisementIsIgnored() {
    // RFC 6980 section 5: "Nodes MUST silently ignore" a Router Advertisement "if the packets carrying them include
    // an IPv6 Fragmentation Header" - no router may fragment one, and a fragmented one is how RA-Guard is got past.
    // The positive control is testAWellFormedAdvertisementIsAccepted, the same advertisement unfragmented.
    Soliciting device;
    device.deliver(withFragmentHeader(routerAdvertisement(PrefixOption{})));
    check(!device.host().v6HasGlobal(),
          "an advertisement behind a Fragment header configures nothing");
    check(device.host().v6Router.isUnspecified(), "and installs no router");
    check(stackCounter(device.link, "nd_fragmented_ignored") == 1,
          "counted once (nd_fragmented_ignored)");
}

void testAPrefixThatIsNotAutonomousIsIgnored() {
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.flags = 0x80}));   // On-link only, no A bit
    check(!device.host().v6HasGlobal(), "a prefix without the Autonomous flag configures nothing");
}

void testAPrefixLengthOtherThan64IsIgnored() {
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.prefixLength = 48}));
    check(!device.host().v6HasGlobal(), "a prefix length SLAAC cannot use configures nothing");
}

void testTheLinkLocalPrefixIsRefused() {
    // RFC 4862 section 5.5.3 (a): "If the prefix is the link-local prefix,
    // silently ignore the Prefix Information option."
    //
    // Accepting it is not cosmetic. The derived address is an fe80:: address
    // stored as the GLOBAL one, with v6_has_global set - so source_for() hands
    // it out for off-link destinations, where it cannot be routed and cannot be
    // replied to. One advertisement from any device on the link is enough.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.prefix = Ipv6Address{"fe80::"}}));

    check(!device.host().v6HasGlobal(),
          "the link-local prefix must not configure a global address");
    check(!device.host().v6Global().isLinkLocal(),
          "and no link-local address is stored as the global one");
}

void testAMulticastPrefixIsRefused() {
    // Not spelled out as its own MUST, but a prefix out of ff00::/8 is not a
    // prefix at all, and an address built from one is unusable as a source.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.prefix = Ipv6Address{"ff02::"}}));
    check(!device.host().v6HasGlobal(), "a multicast prefix must not configure an address");
}

void testPreferredLongerThanValidIsRefused() {
    // RFC 4862 section 5.5.3 (c): "If the preferred lifetime is greater than
    // the valid lifetime, silently ignore the Prefix Information option." The
    // combination is nonsense - an address preferred after it has expired - and
    // is the documented signature of a malformed or hostile advertisement.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.valid = 600, .preferred = 6000}));
    check(!device.host().v6HasGlobal(),
          "a preferred lifetime beyond the valid lifetime configures nothing");
}

void testAZeroValidLifetimeIsRefused() {
    // A valid lifetime of zero means the prefix is not valid. Configuring an
    // address from it produces one that is expired the moment it exists.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.valid = 0, .preferred = 0}));
    check(!device.host().v6HasGlobal(), "a zero valid lifetime configures nothing");
}

void testAnAdvertisementFromANonLinkLocalSourceIsRefused() {
    // RFC 4861 section 6.1.2: the source of a Router Advertisement MUST be a
    // link-local address; a host discards it otherwise. The value ends up in
    // v6_router as the default router, which is then resolved through NDP.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{}, Ipv6Address{"2001:db8:99::1"}));
    check(device.host().v6Router != Ipv6Address{"2001:db8:99::1"},
          "a router that advertises from a non-link-local source is not adopted");
}

void testAForwardedAdvertisementIsRefused() {
    // The hop-limit rule. This one passes today - it is here so that a change
    // to the NDP dispatch cannot quietly remove the only proof of on-link
    // origin that RA has.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{}, routerLinkLocal, 64));
    check(!device.host().v6HasGlobal(), "an advertisement with a hop limit below 255 is discarded");
}

void testATruncatedPrefixOptionIsSurvived() {
    // The option claims 32 bytes and the packet ends early. Nothing should be
    // read past the buffer and nothing should be configured.
    Soliciting device;
    auto       frame = routerAdvertisement(PrefixOption{});
    frame.resize(frame.size() - 8);
    // Fix the IPv6 payload length so the truncation is in the option, not a
    // length mismatch the IP layer would reject first.
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 4,
                                  static_cast<std::uint16_t>(frame.size() - 14 - 40));
    device.link.receive(frame);
    device.link.tick(FuzzTraits::dadWait + std::chrono::milliseconds{100});
    check(!device.host().v6HasGlobal(), "a truncated prefix option configures nothing");
}

void testASecondPrefixIsAddedWithoutDroppingTheFirst() {
    // Renumbering, the way RFC 4862 intends it: the new prefix is configured
    // and the OLD address stays until its own lifetime runs out. Swapping it
    // out here would break every connection using it, which is precisely what
    // deprecation exists to avoid.
    //
    // This test used to assert the opposite - that a later advertisement was
    // ignored entirely - which was a description of the bug rather than of the
    // protocol.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{}));
    check(device.host().v6HasGlobal(), "configured from the first advertisement");
    auto const first = device.host().v6Global();

    device.deliver(routerAdvertisement(PrefixOption{.prefix = Ipv6Address{"2001:db8:dead::"}}));

    check(device.host().ownsV6(first),
          "the address from the first prefix is still ours after a second one");
    auto const second
      = addressFromPrefix(Ipv6Address{"2001:db8:dead::"}, device.host().v6LinkLocal);
    check(device.host().ownsV6(second), "and the second prefix produced an address too");
    // The on-link table was one field, so the second advertisement
    // overwrote it and everything in the FIRST prefix - still a source of
    // ours - went to the router instead of to the neighbour.
    check(device.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:1:2::9"}),
          "the first prefix is still on-link");
    check(device.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:dead::9"}), "and so is the second");
}

void testTheOnLinkFlagIsHonoured() {
    // RFC 4861 section 6.3.4: only a Prefix Information option with the L
    // flag makes its prefix on-link; A without L configures an address whose
    // neighbours are reached through the router. The flag was read into a
    // variable and ignored; every autonomous prefix became on-link and the
    // traffic to it black-holed on a link where it was not.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.flags = 0x40}));   // A only
    check(device.host().v6HasGlobal(), "an A-only prefix still configures an address");
    check(!device.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:1:2::9"}),
          "but is NOT on-link: its hosts are reached via the router");
    check(device.link.stack.ipv6.nextHop(Ipv6Address{"2001:db8:1:2::9"}) == routerLinkLocal,
          "so the next hop for one of them is the router");

    device.deliver(routerAdvertisement(
      PrefixOption{.flags = 0x80, .prefix = Ipv6Address{"2001:db8:55::"}}));   // L only
    check(device.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:55::1"}),
          "an L-only prefix is on-link");
    auto const wouldBe = addressFromPrefix(Ipv6Address{"2001:db8:55::"}, device.host().v6LinkLocal);
    check(!device.host().ownsV6(wouldBe), "without configuring an address from it");

    // And a prefix withdrawn with valid lifetime 0 leaves the on-link table.
    device.deliver(routerAdvertisement(PrefixOption{.flags     = 0x80,
                                                    .valid     = 0,
                                                    .preferred = 0,
                                                    .prefix    = Ipv6Address{"2001:db8:55::"}}));
    check(!device.link.stack.ipv6.onLink(Ipv6Address{"2001:db8:55::1"}),
          "a valid lifetime of zero withdraws it");
}

void testAnAdvertisementWithoutAPrefixStillNamesARouter() {
    // A router that advertises a default route and no prefix (DHCPv6-managed
    // links do this all the time) was ignored entirely: the router lifetime
    // travelled inside the prefix path and there was no prefix to carry it.
    Soliciting             device;
    std::vector<std::byte> icmp(24, std::byte{0});
    icmp[0] = std::byte{134};
    storeBigEndian<std::uint16_t>(icmp, 6, 1800);
    // The router's link-layer address in a Source Link-Layer Address option (RFC 4861 section 4.6.1): the only place
    // section 6.3.4 records it from - the frame's Ethernet source is not (Icmpv6.hpp).
    icmp[16] = std::byte{1};
    icmp[17] = std::byte{1};
    std::ranges::copy(routerMac.octets, icmp.begin() + 18);
    Ipv6Address const allNodes{"ff02::1"};
    storeBigEndian<std::uint16_t>(icmp, 2, l4ChecksumV6(routerLinkLocal, allNodes, 58, icmp));
    std::vector<std::byte>            frame(14 + 40 + icmp.size(), std::byte{0});
    std::array<std::uint8_t, 6> const dstMac{0x33, 0x33, 0, 0, 0, 1};
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = static_cast<std::byte>(dstMac[i]); }
    for(std::size_t i = 0; i < 6; ++i) { frame[6 + i] = routerMac.octets[i]; }
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};
    frame[14 + 7] = std::byte{255};
    std::ranges::copy(routerLinkLocal.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(allNodes.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    device.link.receive(std::span<std::byte>{frame});
    check(device.host().v6Router == routerLinkLocal,
          "a prefix-less advertisement installs the default router");
    check(device.link.stack.ndp.lookup(routerLinkLocal) == routerMac,
          "and its link-layer address is cached from the option");
}

// How much valid lifetime is left on `address`, for the lifetime tests below.
std::chrono::milliseconds remaining(Soliciting& device,
                                    Ipv6Address address) {
    for(auto const& entry : device.host().v6Addresses) {
        if(entry.inUse && entry.address == address) {
            auto const now = hostTime(FuzzClock::now());
            if(entry.validUntil <= now) { return std::chrono::milliseconds{0}; }
            return std::chrono::duration_cast<std::chrono::milliseconds>(entry.validUntil - now);
        }
    }
    return std::chrono::milliseconds{0};
}

void testAnAddressIsDeprecatedWhenItsPreferredLifetimeEnds() {
    // Deprecated is not gone: still ours, still answered on, just no longer the
    // source chosen for a NEW conversation. That distinction is the whole
    // mechanism by which a renumbering does not break live connections.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.valid = 86400, .preferred = 60}));
    auto const address = device.host().v6Global();
    check(!address.isUnspecified(), "configured");

    device.link.tick(std::chrono::milliseconds{61'000});

    check(device.host().ownsV6(address), "a deprecated address is still ours");
    check(device.link.stack.ipv6.isForUs(address), "and is still answered on");

    bool deprecated = false;
    for(auto const& entry : device.host().v6Addresses) {
        if(entry.inUse && entry.address == address) { deprecated = entry.deprecated; }
    }
    check(deprecated, "and is marked deprecated once the preferred lifetime passes");
}

void testAnAddressIsRemovedWhenItsValidLifetimeEnds() {
    // The failure this whole feature exists to remove: an address held for ever
    // after the prefix stopped being valid, with the device still sourcing
    // packets from it.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.valid = 120, .preferred = 60}));
    auto const address = device.host().v6Global();
    check(!address.isUnspecified(), "configured");

    device.link.tick(std::chrono::milliseconds{121'000});

    check(!device.host().ownsV6(address), "an expired address is no longer ours");
    check(!device.link.stack.ipv6.isForUs(address), "and is no longer answered on");
    check(!device.host().v6HasGlobal(), "and the device reports no global address");
}

void testASuddenReductionIsClampedToTwoHours() {
    // RFC 4862 section 5.5.3 (e)3. Without it, one forged advertisement with a
    // tiny lifetime deletes the address; with it, the most an attacker can do
    // is shorten it to two hours.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.valid = 86400, .preferred = 14400}));
    auto const address = device.host().v6Global();

    device.deliver(routerAdvertisement(PrefixOption{.valid = 60, .preferred = 30}));

    auto const                   left = remaining(device, address);
    constexpr std::chrono::hours twoHours{2};
    check(left > std::chrono::seconds{60}, "a sudden reduction does not take effect as sent");
    check(left <= twoHours + std::chrono::seconds{1} && left > twoHours - std::chrono::seconds{60},
          "it is clamped to two hours instead");
}

void testAReductionInsideTheLastTwoHoursIsIgnored() {
    // (e)2. Once inside the final two hours there is nothing left to protect by
    // clamping, so a reduction is refused outright.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.valid = 3600, .preferred = 1800}));
    auto const address = device.host().v6Global();
    auto const before  = remaining(device, address);

    device.deliver(routerAdvertisement(PrefixOption{.valid = 60, .preferred = 30}));

    auto const after = remaining(device, address);
    check(after + std::chrono::seconds{5} >= before,
          "a reduction inside the last two hours is ignored");
}

bool isDeprecated(Soliciting& device,
                  Ipv6Address address) {
    for(auto const& entry : device.host().v6Addresses) {
        if(entry.inUse && entry.address == address) { return entry.deprecated; }
    }
    return false;
}

void testAWithdrawnPrefixDeprecatesItsAddress() {
    // RFC 4862 section 5.5.3: (d) forms no address from a zero valid lifetime,
    // but (e) applies to an address already formed from the prefix whatever the
    // valid lifetime - "the preferred lifetime of the address is reset to the
    // Preferred Lifetime in the received advertisement", and the valid lifetime
    // follows the two-hour rule. A router withdrawing its prefix (valid 0,
    // preferred 0) therefore deprecates the address at once, and inside the last
    // two hours (e)2 leaves its valid lifetime alone.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.valid = 3600, .preferred = 1800}));
    auto const address = device.host().v6Global();
    check(!address.isUnspecified(), "configured");
    auto const before = remaining(device, address);

    device.deliver(routerAdvertisement(PrefixOption{.valid = 0, .preferred = 0}));
    device.link.tick(std::chrono::milliseconds{2'000});   // past DAD (Traits::dadWait)

    check(device.host().ownsV6(address), "a withdrawn prefix's address is still ours");
    check(device.link.stack.ipv6.isForUs(address), "and still answered on");
    check(isDeprecated(device, address),
          "and deprecated at once: (e) takes the preferred lifetime of 0");
    check(remaining(device, address) + std::chrono::seconds{5} >= before,
          "its valid lifetime is left alone inside the last two hours: (e)2");
}

void testAWithdrawalCutsAnInfiniteLifetimeToTwoHours() {
    // (e)3 for an address a router promised for ever (0xffffffff): its
    // RemainingLifetime is more than two hours, so one unauthenticated
    // advertisement with valid lifetime 0 may cut it to two hours, no further.
    Soliciting device;
    device.deliver(
      routerAdvertisement(PrefixOption{.valid = 0xffff'ffffU, .preferred = 0xffff'ffffU}));
    auto const address = device.host().v6Global();
    check(!address.isUnspecified(), "configured");

    device.deliver(routerAdvertisement(PrefixOption{.valid = 0, .preferred = 0}));
    device.link.tick(std::chrono::milliseconds{2'000});

    check(device.host().ownsV6(address), "the address survives the withdrawal");
    check(isDeprecated(device, address), "deprecated");
    auto const                   left = remaining(device, address);
    constexpr std::chrono::hours twoHours{2};
    check(left <= twoHours && left > twoHours - std::chrono::seconds{60},
          "and its valid lifetime is cut to two hours: (e)3");
}

void testALifetimeIncreaseIsAlwaysAccepted() {
    // (e)1. The rule protects against SHORTENING; a router extending its own
    // prefix is the ordinary case and must work, or every address decays.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{.valid = 3600, .preferred = 1800}));
    auto const address = device.host().v6Global();

    device.deliver(routerAdvertisement(PrefixOption{.valid = 86400, .preferred = 14400}));

    check(remaining(device, address) > std::chrono::seconds{3600},
          "a longer lifetime is taken as sent");
}

// RFC 8106 section 5.1. A network may name its resolver in the router advertisement and nowhere else - an IPv6
// network without DHCPv6 does - and the option was skipped as an unknown one: such a network had no resolver.
void testAnAdvertisementNamesTheResolver() {
    Ipv6Address const resolver{"2001:db8:1:2::53"};
    Ipv6Address const second{"2001:db8:1:2::54"};
    {
        Soliciting s;
        s.deliver(advertisementNaming(600, {resolver, second}));
        check(s.host().v6DnsServer == resolver && !s.host().v6DnsFromDhcp,
              "the first address of a Recursive DNS Server option is the resolver");
        check(s.host().v6HasGlobal(), "and the prefix beside it is taken as ever");

        // "The maximum time in seconds (relative to the time the packet is received) over which these RDNSS
        // addresses MAY be used for name resolution."
        s.link.tick(std::chrono::seconds{590});
        check(s.host().v6DnsServer == resolver,
              "it is still the resolver ten seconds before its lifetime ends");
        s.link.tick(std::chrono::seconds{20});
        check(s.host().v6DnsServer.isUnspecified(), "and not after it has ended");
    }
    {
        Soliciting s;
        s.deliver(advertisementNaming(600, {resolver}));
        s.link.tick(std::chrono::seconds{500});
        s.deliver(advertisementNaming(600, {resolver}));
        s.link.tick(std::chrono::seconds{200});
        check(s.host().v6DnsServer == resolver,
              "an advertisement that names it again gives it its lifetime again");
    }
    {
        // "A value of all one bits (0xffffffff) represents infinity."
        Soliciting s;
        s.deliver(advertisementNaming(0xffff'ffffU, {resolver}));
        s.link.tick(std::chrono::hours{12});
        check(s.host().v6DnsServer == resolver, "a lifetime of all ones does not end");
    }
    {
        // "A value of zero means that the RDNSS addresses MUST no longer be used."
        Soliciting s;
        s.deliver(advertisementNaming(600, {resolver}));
        s.deliver(advertisementNaming(0, {second}));
        check(s.host().v6DnsServer == resolver,
              "a lifetime of zero for another address leaves the resolver");
        s.deliver(advertisementNaming(0, {resolver}));
        check(s.host().v6DnsServer.isUnspecified(),
              "a lifetime of zero for the resolver withdraws it at once");
    }
    {
        // The link is lost: the next one has another resolver, or none.
        Soliciting s;
        s.deliver(advertisementNaming(600, {resolver}));
        s.slaac().restart();
        check(s.host().v6DnsServer.isUnspecified(),
              "the resolver of a link does not outlive the link");
    }
}

void testAResolverOptionThatNamesNobodyIsSkipped() {
    Ipv6Address const resolver{"2001:db8:1:2::53"};
    {
        // Eight octets: the header, the reserved field and the lifetime - "the minimum value is 3" was not met.
        Soliciting s;
        auto       short1 = resolverOption(600, {});
        s.deliver(routerAdvertisement(PrefixOption{}, routerLinkLocal, 255, 1800, short1));
        check(s.host().v6DnsServer.isUnspecified(),
              "an option without an address names no resolver");
        check(s.host().v6HasGlobal(), "and the rest of the advertisement is read all the same");
    }
    {
        Soliciting s;
        s.deliver(advertisementNaming(600, {Ipv6Address{"ff02::fb"}}));
        check(s.host().v6DnsServer.isUnspecified(), "a multicast address is no resolver");
        s.deliver(advertisementNaming(600, {Ipv6Address{}}));
        check(s.host().v6DnsServer.isUnspecified(), "nor is the unspecified address");
    }
    {
        // RFC 8106 section 5.3.1: "the DNS information from DHCP takes precedence over that from RAs".
        Soliciting        s;
        Ipv6Address const fromDhcp{"2001:db8:1:2::d"};
        s.host().v6DnsServer   = fromDhcp;
        s.host().v6DnsFromDhcp = true;
        s.deliver(advertisementNaming(600, {resolver}));
        s.link.tick(std::chrono::seconds{700});
        check(s.host().v6DnsServer == fromDhcp,
              "a resolver a DHCPv6 server named is not replaced by an advertisement's, and does "
              "not run out");
    }
}

// An ICMPv6 message from the router to all nodes, hop limit 255, with its checksum: for the messages no helper
// above builds - the ones that are too short.
std::vector<std::byte> fromTheRouter(std::vector<std::byte> icmp,
                                     Ipv6Address            source = routerLinkLocal) {
    Ipv6Address const allNodes{"ff02::1"};
    icmp[2] = std::byte{0};
    icmp[3] = std::byte{0};
    storeBigEndian<std::uint16_t>(icmp, 2, l4ChecksumV6(source, allNodes, 58, icmp));
    std::vector<std::byte>            frame(14 + 40 + icmp.size(), std::byte{0});
    std::array<std::uint8_t, 6> const dstMac{0x33, 0x33, 0, 0, 0, 1};
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = static_cast<std::byte>(dstMac[i]); }
    for(std::size_t i = 0; i < 6; ++i) { frame[6 + i] = routerMac.octets[i]; }
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};
    frame[14 + 7] = std::byte{255};
    std::ranges::copy(source.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(allNodes.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    return frame;
}

// What neighbour discovery drops, it counts. A router whose advertisements are refused, or a prefix that is not
// used, looked from outside like a network without a router.
void testWhatAnAdvertisementLosesIsCounted() {
    {
        Soliciting  s;
        auto const& stats = s.host().stats;
        s.deliver(routerAdvertisement(PrefixOption{}, Ipv6Address{"2001:db8::1"}));
        check(stats.ndRaRejected == 1 && !s.host().v6HasGlobal(),
              "an advertisement that is not from a link-local address: rejected, counted");

        s.deliver(routerAdvertisement(PrefixOption{.prefixLength = 48}));
        check(stats.slaacPrefixesIgnored == 1,
              "a prefix that is not 64 bits long: ignored, counted");
        s.deliver(routerAdvertisement(PrefixOption{.prefix = Ipv6Address{"fe80::"}}));
        check(stats.slaacPrefixesIgnored == 2, "the link-local prefix");
        s.deliver(routerAdvertisement(PrefixOption{.valid = 100, .preferred = 200}));
        check(stats.slaacPrefixesIgnored == 3 && !s.host().v6HasGlobal() && stats.ndMalformed == 0,
              "a preferred lifetime beyond the valid one: three ignored, none of them malformed");

        // Type 134 and twelve octets: RFC 4861 section 4.2 has sixteen before the options.
        std::vector<std::byte> shortAdvertisement(12, std::byte{0});
        shortAdvertisement[0] = std::byte{134};
        s.deliver(fromTheRouter(shortAdvertisement));
        check(stats.ndMalformed == 1, "an advertisement shorter than its fixed part: malformed");
        // A prefix option of 24 octets (length 3): section 4.6.2 has 32.
        std::vector<std::byte> shortOption(16 + 24, std::byte{0});
        shortOption[0]  = std::byte{134};
        shortOption[4]  = std::byte{64};
        shortOption[16] = std::byte{3};
        shortOption[17] = std::byte{3};
        s.deliver(fromTheRouter(shortOption));
        check(stats.ndMalformed == 2, "a prefix option shorter than a prefix option");
        // A solicitation and an advertisement of twenty octets: sections 4.3 and 4.4 have twenty-four.
        std::vector<std::byte> shortSolicitation(20, std::byte{0});
        shortSolicitation[0] = std::byte{135};
        s.deliver(fromTheRouter(shortSolicitation));
        check(stats.ndMalformed == 3, "a neighbour solicitation without all of its target");
        std::vector<std::byte> shortNeighbour(20, std::byte{0});
        shortNeighbour[0] = std::byte{136};
        s.deliver(fromTheRouter(shortNeighbour));
        check(
          stats.ndMalformed == 4 && stats.ndRaRejected == 1 && stats.slaacPrefixesIgnored == 3,
          "and a neighbour advertisement likewise: four malformed, the other counts as they were");
    }
    {
        // One prefix more than the tables hold.
        Soliciting  s;
        auto const& stats = s.host().stats;
        for(std::uint8_t n = 1; n <= FuzzTraits::slaacAddresses; ++n) {
            Ipv6Address prefix{"2001:db8:1::"};
            prefix.bytes[7] = static_cast<std::byte>(n);
            s.deliver(routerAdvertisement(PrefixOption{.prefix = prefix}));
        }
        check(stats.slaacNoRoom == 0, "as many prefixes as there is room for: nothing is lost");
        Ipv6Address oneMore{"2001:db8:1::"};
        oneMore.bytes[7] = std::byte{0x77};
        s.deliver(routerAdvertisement(PrefixOption{.prefix = oneMore}));
        check(stats.slaacNoRoom == 2,
              "one more: no room for the prefix and none for its address - counted, once each");
    }
}

// The MTU option, RFC 4861 section 4.6.4: type 5, length 1 (eight octets), two reserved octets, the MTU in four.
std::vector<std::byte> mtuOption(std::uint32_t mtu) {
    std::vector<std::byte> out(8, std::byte{0});
    out[0] = std::byte{5};
    out[1] = std::byte{1};
    storeBigEndian<std::uint32_t>(out, 4, mtu);
    return out;
}

// RFC 4861 section 6.3.4: "If the MTU option is present, hosts SHOULD copy the option's value into LinkMTU so
// long as the value is greater than or equal to the minimum link MTU [IPv6] and does not exceed the maximum
// LinkMTU value specified in the link-type-specific document". The option was skipped: behind a router that knew
// its link took 1280 octets, every larger packet was sent, dropped there, and learned about one destination at a
// time from the Packet Too Big that came back - where one came back.
void testAnAdvertisementSaysWhatTheLinkCarries() {
    auto const advertising = [](std::uint32_t mtu) {
        return routerAdvertisement(PrefixOption{}, routerLinkLocal, 255, 1800, mtuOption(mtu));
    };
    {
        Soliciting s;
        check(s.host().v6LinkMtu == 0,
              "without the option nothing is known of the link but its type");
        s.deliver(advertising(1280));
        check(s.host().v6LinkMtu == 1280 && s.host().v6HasGlobal(),
              "an MTU option of 1280: the link's MTU, and the prefix beside it is taken as ever");
        s.deliver(advertising(1000));
        check(s.host().v6LinkMtu == 1280, "one below IPv6's minimum of 1280 changes nothing");
        s.deliver(advertising(9000));
        check(s.host().v6LinkMtu == 1280, "nor does one above what this link's frames hold");
        s.deliver(advertising(1400));
        check(s.host().v6LinkMtu == 1400, "a later advertisement with another value replaces it");
        s.slaac().restart();
        check(s.host().v6LinkMtu == 0, "and a lost link takes it away");
    }
    {
        // What it is for, in the IPv6 layer: a datagram that does not fit the link is fragmented here (RFC 8200
        // section 4.5: only the source fragments) instead of being sent whole and dropped at the router.
        Soliciting        s;
        Ipv6Address const peer{"fe80::2"};
        s.link.stack.ndp.insert(peer, routerMac, FuzzClock::now());
        auto                         socket = s.link.stack.openUdp(5000, PortClass::service);
        std::vector<std::byte> const datagram(1400, std::byte{0x5a});
        auto const                   sizes = [&] {
            s.link.keepFrames = true;
            s.link.frames.clear();
            (void)socket.sendTo(UdpEndpoint{IpAddr{peer}, 9}, std::span<std::byte const>{datagram});
            s.link.tick(std::chrono::milliseconds{10});
            std::vector<std::size_t> packets;
            for(auto const& kept : s.link.frames) {
                auto const frame = std::span<std::byte const>{kept};
                // IPv6 to the peer: the packets of the datagram, whole (next header 17) or in fragments (44).
                if(frame.size() >= 14 + 40 && loadBigEndian<std::uint16_t>(frame, 12) == 0x86dd
                   && std::ranges::equal(frame.subspan(14 + 24, 16), peer.bytes)
                   && (frame[14 + 6] == std::byte{17} || frame[14 + 6] == std::byte{44}))
                {
                    packets.push_back(frame.size() - 14);
                }
            }
            return packets;
        };
        auto const whole = sizes();
        check(whole.size() == 1 && whole[0] == 40 + 8 + 1400,
              "1400 octets to a neighbour, nothing said about the link: one packet of 1448");
        s.deliver(advertising(1280));
        auto const pieces = sizes();
        check(pieces.size() == 2 && pieces[0] <= 1280 && pieces[1] <= 1280,
              "after an MTU option of 1280: two fragments, neither longer than 1280");
    }
}

void testARouterLifetimeOfZeroIsNotADefaultRouter() {
    // RFC 4861 section 4.2: a Router Lifetime of zero says "do not route
    // through me". It was ignored, so a box that had explicitly declined the
    // job became the default router anyway.
    Soliciting device;
    device.deliver(routerAdvertisement(PrefixOption{}, routerLinkLocal, 255, 0));

    check(device.host().v6HasGlobal(),
          "the prefix is still used - advertising one and routing are different jobs");
    check(device.host().v6Router.isUnspecified(),
          "but the sender is not installed as the default router");
}

// A Neighbor Advertisement claiming `target`, to all nodes, which is how another node
// defends an address during our Duplicate Address Detection: RFC 4861 section 7.2.4, "If the source of the
// solicitation is the unspecified address, the node MUST set the Solicited flag to zero and multicast the
// advertisement to the all-nodes address" - Override only. With `solicited` the flag is set anyway, which section
// 7.1.2 makes an advertisement every node discards.
std::vector<std::byte> neighborAdvertisement(Ipv6Address target,
                                             bool        solicited = false) {
    std::vector<std::byte> icmp(24, std::byte{0});
    icmp[0] = std::byte{136};                                  // Neighbor Advertisement
    icmp[4] = solicited ? std::byte{0x60} : std::byte{0x20};   // (Solicited |) Override
    std::ranges::copy(target.bytes, icmp.begin() + 8);
    // Target link-layer address option, so the receiver has somewhere to reply.
    icmp.push_back(std::byte{2});
    icmp.push_back(std::byte{1});
    for(std::size_t i = 0; i < 6; ++i) { icmp.push_back(routerMac.octets[i]); }

    Ipv6Address const allNodes{"ff02::1"};
    storeBigEndian<std::uint16_t>(icmp, 2, l4ChecksumV6(routerLinkLocal, allNodes, 58, icmp));

    std::vector<std::byte>            frame(14 + 40 + icmp.size(), std::byte{0});
    std::array<std::uint8_t, 6> const dstMac{0x33, 0x33, 0, 0, 0, 1};
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = static_cast<std::byte>(dstMac[i]); }
    for(std::size_t i = 0; i < 6; ++i) { frame[6 + i] = routerMac.octets[i]; }
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};
    frame[14 + 7] = std::byte{255};
    std::ranges::copy(routerLinkLocal.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(allNodes.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    return frame;
}

// The OTHER way a duplicate shows itself: not a defender answering, but a
// second host probing the same address at the same time - a DAD Neighbor
// Solicitation from :: to the solicited-node group, no source link-layer
// option (RFC 4862 section 5.4.3).
std::vector<std::byte> competingDadProbe(Ipv6Address target) {
    std::vector<std::byte> icmp(24, std::byte{0});
    icmp[0] = std::byte{135};   // Neighbor Solicitation
    std::ranges::copy(target.bytes, icmp.begin() + 8);
    Ipv6Address const unspecified{};
    Ipv6Address const group = target.solicitedNode();
    storeBigEndian<std::uint16_t>(icmp, 2, l4ChecksumV6(unspecified, group, 58, icmp));

    std::vector<std::byte> frame(14 + 40 + icmp.size(), std::byte{0});
    frame[0] = std::byte{0x33};
    frame[1] = std::byte{0x33};
    std::copy(group.bytes.begin() + 12, group.bytes.end(), frame.begin() + 2);
    for(std::size_t i = 0; i < 6; ++i) { frame[6 + i] = routerMac.octets[i]; }
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};
    frame[14 + 7] = std::byte{255};
    std::ranges::copy(unspecified.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(group.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    return frame;
}

void testACompetingProbeForTheLinkLocalIsAConflict() {
    // While the link-local was tentative it sat in
    // Slaac::tentative only: not in is_for_us (its solicited-node group was
    // not listened on) and, with host.v6_link_local still ::, a probe from
    // :: failed plausible_source as "ourselves". The DAD branch of the NS
    // handler was unreachable for the one address DAD is mandatory for, and
    // two hosts booting with the same MAC-derived link-local both kept it.
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    // NullLink pre-sets the link-local for the other tests; this one wants
    // the boot sequence, where it is unknown until DAD completes.
    link.stack.host.v6LinkLocal = Ipv6Address{};
    untilProbing(link);   // our probe goes out

    auto const tentative = link.stack.slaac.tentative;
    check(!tentative.isUnspecified(), "the stack is probing a tentative link-local");
    check(link.stack.host.v6LinkLocal.isUnspecified(), "which is not yet the host's address");

    auto frame = competingDadProbe(tentative);
    link.receive(frame);
    check(link.stack.slaac.conflict, "a competing probe for it is seen as a conflict at once");
    link.tick(FuzzTraits::dadWait + std::chrono::milliseconds{100});
    check(link.stack.host.v6DadConflict, "and recorded when DAD concludes");
}

void testTheSolicitedNodeGroupIsListenedOnBeforeTheProbe() {
    // RFC 4862 section 5.4.2: join the solicited-node group BEFORE sending
    // the probe, or the answer to it cannot be received. The MLD report went
    // out after DAD succeeded, i.e. after the window in which it mattered.
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    link.stack.host.v6LinkLocal = Ipv6Address{};
    link.keepFrames             = true;
    untilProbing(link);
    auto const tentative = link.stack.slaac.tentative;

    bool reportFirst = false;
    bool probeSeen   = false;
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 40 + 8) { continue; }
        auto const nh   = std::to_integer<std::uint8_t>(f[14 + 6]);
        auto const type = std::to_integer<std::uint8_t>(f[14 + 40 + (nh == 0 ? 8 : 0)]);
        if(nh == 0 && type == 131 && !probeSeen) { reportFirst = true; }   // MLD report (via HBH)
        if(nh == 58 && type == 135) { probeSeen = true; }                  // our NS
    }
    check(probeSeen, "the DAD probe was sent");
    check(reportFirst, "and the solicited-node group was reported before it");
    bool listened = false;
    link.stack.host.forEachV6ListenedGroup(
      [&](Ipv6Address g, std::size_t) { listened = listened || g == tentative.solicitedNode(); });
    check(listened, "and counts as a listened group while the address is tentative");
}

// RFC 4862 section 5.4.2: "If the Neighbor Solicitation is going to be the first message sent from an interface after
// interface (re)initialization, the node SHOULD delay joining the solicited-node multicast address by a random delay
// between 0 and MAX_RTR_SOLICITATION_DELAY" (1 s) - the report of the group with it.
void testTheFirstMessagesWaitARandomTime() {
    auto shortest = std::chrono::milliseconds::max();
    auto longest  = std::chrono::milliseconds{0};
    bool silent   = true;
    for(int i = 0; i < 24; ++i) {
        FuzzClock::reset();
        FuzzClock::advance(std::chrono::milliseconds{i});
        NetFuzz::NullLink link{};
        link.keepFrames   = true;
        auto const waited = [&](std::size_t before) {
            std::chrono::milliseconds time{0};
            while(link.stack.slaac.tentative.isUnspecified() && time < std::chrono::seconds{5}) {
                silent = silent && link.frames.size() == before;
                link.tick(std::chrono::milliseconds{10});
                time += std::chrono::milliseconds{10};
            }
            shortest = std::min(shortest, time);
            longest  = std::max(longest, time);
        };
        waited(0);
        link.tick(FuzzTraits::dadWait * 2);
        link.stack.slaac.restart();   // the link went down and came back
        waited(link.frames.size());
    }
    check(shortest >= std::chrono::milliseconds{200} && longest <= std::chrono::milliseconds{1020},
          "the test of the link-local address begins 0.2 to 1 s after the link, a link that came "
          "back too");
    check(longest - shortest >= std::chrono::milliseconds{500}, "at random");
    check(silent, "and nothing is sent before it, the group's report neither");
}

// The far end of the cable sees the link up after us - a switch or a host does, by tens of milliseconds - and what we
// send before that nobody hears. A host behind it that has our address is asked all the same.
void testADuplicateIsSeenWhereTheFarEndComesUpLater() {
    bool seen  = true;
    bool group = true;
    for(int i = 0; i < 24; ++i) {
        FuzzClock::reset();
        FuzzClock::advance(std::chrono::milliseconds{i});
        NetFuzz::NullLink link{};
        auto const&       slaac = link.stack.slaac;
        link.keepFrames         = true;
        for(int waited = 0; waited < 60; ++waited) { link.tick(std::chrono::milliseconds{1}); }
        link.frames.clear();   // lost: the far end is not up yet
        bool        reported = false;
        std::size_t heard    = 0;
        for(int waited = 0; waited < 2'500; ++waited) {
            link.tick(std::chrono::milliseconds{1});
            for(; heard < link.frames.size(); ++heard) {
                std::span<std::byte const> const frame{link.frames[heard]};
                if(loadBigEndian<std::uint16_t>(frame, 12) != 0x86dd) { continue; }
                // A report of the groups carries a hop-by-hop header (RFC 3810 section 5).
                if(frame[14 + 6] == std::byte{0}) { reported = true; }
                if(frame[14 + 6] == std::byte{58} && frame[14 + 40] == std::byte{135}) {
                    auto defence = neighborAdvertisement(slaac.tentative);
                    link.receive(defence);
                    break;
                }
            }
        }
        seen  = seen && link.stack.host.v6DadConflict;
        group = group && reported;
    }
    check(seen, "the far end up 60 ms after us: a host with our link-local address is found");
    check(group, "and the report of the address's group reaches it");
}

// An echo request from the router to `target`, a unicast address or a group (RFC 4443 section 4.1).
std::vector<std::byte> echoRequestTo(Ipv6Address target,
                                     MacAddress  mac) {
    std::vector<std::byte> icmp(8, std::byte{0});
    icmp[0] = std::byte{128};
    icmp[7] = std::byte{1};
    storeBigEndian<std::uint16_t>(icmp, 2, l4ChecksumV6(routerLinkLocal, target, 58, icmp));
    std::vector<std::byte> frame(14 + 40 + icmp.size(), std::byte{0});
    for(std::size_t i = 0; i < 6; ++i) {
        frame[i]     = mac.octets[i];
        frame[6 + i] = routerMac.octets[i];
    }
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};
    frame[14 + 7] = std::byte{64};
    std::ranges::copy(routerLinkLocal.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(target.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    return frame;
}

// The type of an ICMPv6 frame without extension headers, 0 for any other.
std::uint8_t icmpv6Type(std::span<std::byte const> frame) {
    if(frame.size() < 14 + 40 + 8 || loadBigEndian<std::uint16_t>(frame, 12) != 0x86dd
       || frame[14 + 6] != std::byte{58})
    {
        return 0;
    }
    return std::to_integer<std::uint8_t>(frame[14 + 40]);
}

// RFC 826: "who has `target`?", from 192.0.2.60.
std::vector<std::byte> arpRequestFor(Ipv4Address target) {
    std::vector<std::byte>            frame(14 + 28, std::byte{0});
    std::array<std::uint8_t, 8> const header{0, 1, 8, 0, 6, 4, 0, 1};
    std::array<std::uint8_t, 4> const sender{192, 0, 2, 60};
    std::fill_n(frame.begin(), 6, std::byte{0xff});
    storeBigEndian<std::uint16_t>(frame, 12, 0x0806);
    std::ranges::copy(std::as_bytes(std::span{header}), frame.begin() + 14);
    for(std::size_t i = 0; i < 6; ++i) {
        frame[6 + i]      = routerMac.octets[i];
        frame[14 + 8 + i] = routerMac.octets[i];
    }
    std::ranges::copy(std::as_bytes(std::span{sender}), frame.begin() + 14 + 14);
    std::ranges::copy(target.octets, frame.begin() + 14 + 24);
    return frame;
}

// A node that finds another one with its link-local address, and the wire between them.
struct Doubled {
    NetFuzz::NullLink link;
    bool              doubleIsThere{true};
    std::size_t       heard{0};
    std::size_t       probes{0};
    std::size_t otherIpv6{0};   // but for the probes and the reports of the group, both from ::

    explicit Doubled(std::uint64_t key) : link{NetFuzz::testKey(key)} {
        link.stack.host.v6LinkLocal = Ipv6Address{};   // as a link that came up has it
        link.keepFrames             = true;
    }

    // One step; the double answers a probe for the address it has.
    void step(std::chrono::milliseconds by) {
        link.tick(by);
        for(; heard < link.frames.size(); ++heard) {
            std::span<std::byte const> const frame{link.frames[heard]};
            if(loadBigEndian<std::uint16_t>(frame, 12) != 0x86dd) { continue; }
            Ipv6Address const source{frame.subspan(14 + 8).first<16>()};
            if(!source.isUnspecified()) {
                ++otherIpv6;
            } else if(icmpv6Type(frame) == 135) {
                ++probes;
                if(doubleIsThere) {
                    auto defence = neighborAdvertisement(link.stack.slaac.tentative);
                    link.receive(defence);
                }
            }
        }
    }

    // Does it answer for its IPv4 address?
    bool answersArp() {
        auto const before  = link.frames.size();
        auto       request = arpRequestFor(link.stack.host.ip);
        link.receive(request);
        return std::ranges::any_of(link.frames | std::views::drop(before), [](auto const& frame) {
            return loadBigEndian<std::uint16_t>(frame, 12) == 0x0806 && frame[21] == std::byte{2};
        });
    }

    // Does the board answer an echo request to `target`?
    bool answers(Ipv6Address target) {
        link.stack.ndp.insert(routerLinkLocal, routerMac, FuzzClock::now());
        auto const before  = link.frames.size();
        auto       request = echoRequestTo(target, link.stack.host.mac);
        link.receive(request);
        return std::ranges::any_of(link.frames | std::views::drop(before),
                                   [](auto const& frame) { return icmpv6Type(frame) == 129; });
    }
};

void testADefendedLinkLocalIsNotUsedAndTestedAgain() {
    // RFC 4862 section 5.4.5: the duplicate "MUST NOT be assigned to an interface", and since it was made from the
    // hardware address "IP operation on the interface SHOULD be disabled" - of IPv6 alone. It was used all the same,
    // and two nodes answered for one address. When the other one is gone the board is back by itself.
    std::chrono::milliseconds const step{10};
    auto                            longest = std::chrono::milliseconds{0};
    bool                            silent  = true;
    bool                            formed  = false;
    bool                            ipv4    = true;
    bool                            rare    = true;
    bool                            flagged = true;
    for(std::uint64_t key = 1; key <= 12; ++key) {
        FuzzClock::reset();
        Doubled           board{key};
        auto&             host = board.link.stack.host;
        Ipv6Address const own  = linkLocalFromMac(host.mac);
        for(auto waited = 0ms; waited < 5min; waited += step) {
            board.step(step);
            if(waited % 1s != 0ms) { continue; }
            silent = silent && !board.answers(own) && !board.answers(Ipv6Address{"ff02::1"});
            auto advertisement = routerAdvertisement(PrefixOption{});
            board.link.receive(advertisement);
            formed = formed || host.hasV6()
                  || std::ranges::any_of(host.v6Addresses, [](auto const& e) { return e.inUse; });
            ipv4   = ipv4 && board.answersArp();
        }
        silent  = silent && board.otherIpv6 == 0;
        flagged = flagged && host.v6DadConflict;
        // Five minutes of it: a test every 30 to 60 s, and the second each lasts.
        rare = rare && board.probes >= 5 && board.probes <= 11;

        board.doubleIsThere = false;
        auto waited         = 0ms;
        while(!board.answers(own) && waited < 5min) {
            board.step(step);
            waited += step;
        }
        longest = std::max(longest, waited);
    }
    check(flagged, "a defended link-local is recorded as a conflict");
    check(
      silent,
      "while another node has the link-local address nothing answers on it, and nothing of IPv6 "
      "is sent but its test");
    check(!formed, "and no address is formed from an advertisement");
    check(ipv4, "IPv4 goes on");
    check(rare, "the address is tested again every 30 to 60 s, no more often");
    check(longest <= FuzzTraits::dadRetry * 2 + FuzzTraits::dadWait + step * 2,
          "and answers within 61 s of the other node's leaving, at the latest after "
            + std::to_string(longest.count()) + " ms");

    // A link that comes back is tested at once, as any other.
    FuzzClock::reset();
    Doubled board{1};
    for(auto waited = 0ms; waited < 5s; waited += step) { board.step(step); }
    board.doubleIsThere = false;
    board.link.stack.onLinkLost(FuzzClock::now());
    for(auto waited = 0ms; waited < 2100ms; waited += step) { board.step(step); }
    check(board.answers(linkLocalFromMac(board.link.stack.host.mac)),
          "a link that came back has it after its first test");

    // An access point of our own enters it before the test (a new network): not kept either.
    FuzzClock::reset();
    NetFuzz::NullLink ahead{};
    check(ahead.stack.host.hasV6(), "an address entered before its test");
    untilProbing(ahead);
    auto defence = neighborAdvertisement(ahead.stack.slaac.tentative);
    ahead.receive(defence);
    ahead.tick(FuzzTraits::dadWait + 100ms);
    check(!ahead.stack.host.hasV6(), "goes when the test finds another node with it");
}

void testOurOwnProbeComeBackIsNoConflict() {
    // RFC 7527 section 2: a loop hands the probe back, and IPv6 is off with nobody else there. Every frame comes back
    // here, for as long as the link is up.
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto&             host = link.stack.host;
    host.v6LinkLocal       = Ipv6Address{};
    link.keepFrames        = true;
    std::size_t heard      = 0;
    auto const  run        = [&](std::chrono::milliseconds time) {
        for(auto waited = 0ms; waited < time; waited += 10ms) {
            link.tick(10ms);
            for(std::size_t const sent = link.frames.size(); heard < sent; ++heard) {
                auto frame = link.frames[heard];
                link.receive(frame);
            }
        }
    };
    run(3s);
    check(host.hasV6() && !host.v6DadConflict,
          "our own probe handed back is no other node's: the link-local address is used");
    check(host.stats.ndDadOwnProbe == FuzzTraits::dadTransmits, "and it is counted");
    auto advertisement = routerAdvertisement(PrefixOption{});
    link.receive(advertisement);
    run(3s);
    check(host.v6HasGlobal() && !host.v6DadConflict
            && host.stats.ndDadOwnProbe == 2 * FuzzTraits::dadTransmits,
          "a global address the same");
}

void testAProbeWithAnotherNonceIsAConflict() {
    // The same hardware address, the same target: the other node's probe is ours but for the number - or has none,
    // from a node that does not implement RFC 7527.
    for(bool const without : {false, true}) {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        link.stack.host.v6LinkLocal = Ipv6Address{};
        untilProbing(link);
        auto frame = link.lastFrame;
        check(icmpv6Type(frame) == 135 && frame.size() == 14 + 40 + 32
                && frame[14 + 40 + 24] == std::byte{14} && frame[14 + 40 + 25] == std::byte{1},
              "our probe carries a nonce of six octets (RFC 3971 section 5.3.2)");
        if(without) {
            frame.resize(14 + 40 + 24);
            storeBigEndian<std::uint16_t>(frame, 14 + 4, 24);
        } else {
            frame.back() ^= std::byte{1};
        }
        auto const icmp = std::span{frame}.subspan(14 + 40);
        storeBigEndian<std::uint16_t>(icmp, 2, 0);
        storeBigEndian<std::uint16_t>(
          icmp,
          2,
          l4ChecksumV6(Ipv6Address{}, link.stack.slaac.tentative.solicitedNode(), 58, icmp));
        link.receive(frame);
        link.tick(FuzzTraits::dadWait + 100ms);
        check(!link.stack.host.hasV6() && link.stack.host.stats.ndDadOwnProbe == 0,
              without ? "the probe of a node of our hardware address without a nonce is a conflict"
                      : "with another nonce it is a conflict");
    }
}

void testTwoNodesOfOneAddressDoNotBothStayOff() {
    // Two nodes of one hardware address, a secret each, that probe in the same moment: each hears the other's probe
    // (RFC 4862 section 5.4.3), so both are off. Tested again after the same time by both, neither would ever get the
    // address.
    bool both = true;
    bool one  = true;
    for(std::uint64_t key = 1; key <= 12; ++key) {
        FuzzClock::reset();
        NetFuzz::NullLink first{NetFuzz::testKey(2 * key)};
        NetFuzz::NullLink second{NetFuzz::testKey(2 * key + 1)};
        for(auto* link : {&first, &second}) {
            link->stack.host.v6LinkLocal = Ipv6Address{};
            link->stack.slaac.nextAt     = FuzzClock::now() + 500ms;
            link->keepFrames             = true;
        }
        std::size_t firstHeard  = 0;
        std::size_t secondHeard = 0;
        auto const  hand = [](NetFuzz::NullLink& from, std::size_t& next, NetFuzz::NullLink& to) {
            for(; next < from.frames.size(); ++next) {
                auto frame = from.frames[next];
                if(loadBigEndian<std::uint16_t>(frame, 12) == 0x86dd) { to.receive(frame); }
            }
        };
        auto const run = [&](std::chrono::milliseconds time) {
            for(auto waited = 0ms; waited < time; waited += 10ms) {
                first.tick(10ms);
                second.tick(0ms);
                hand(first, firstHeard, second);
                hand(second, secondHeard, first);
            }
        };
        run(3s);
        both = both && !first.stack.host.hasV6() && !second.stack.host.hasV6();
        run(5min);
        one = one && first.stack.host.hasV6() != second.stack.host.hasV6();
    }
    check(both,
          "two nodes of one hardware address that probe in the same moment both find the other");
    check(one, "and within 5 minutes one of them has the address, not both");
}

// RFC 4861 section 7.1.2: "If the IP Destination Address is a multicast address the Solicited flag is zero" - one
// with it set is discarded before anything reads it, so it defends nothing. Linux v6.12 drops it before its own
// duplicate address check (net/ipv6/ndisc.c ndisc_recv_na). Before the check it was a conflict.
void testASolicitedAdvertisementToAllNodesIsNoDefence() {
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    untilProbing(link);   // DAD probe goes out
    auto const tentative = link.stack.slaac.tentative;
    check(!tentative.isUnspecified(), "the stack is probing a tentative link-local");
    auto frame = neighborAdvertisement(tentative, true);
    link.receive(frame);
    link.tick(FuzzTraits::dadWait + std::chrono::milliseconds{100});
    check(!link.stack.host.v6DadConflict,
          "a solicited advertisement to all nodes for it is discarded, no conflict");
    check(link.stack.host.stats.ndNaSolicitedToGroup == 1, "  and counted");
}

void testADefendedGlobalAddressIsNotUsed() {
    // The global address is different: there is somewhere to fall back to, so a
    // duplicate must NOT be committed. Using it would put two nodes on the same
    // global address and break both.
    Soliciting device;
    device.link.receive(*[&] {
        static std::vector<std::byte> f;
        f = routerAdvertisement(PrefixOption{});
        return &f;
    }());
    device.link.tick(std::chrono::milliseconds{1});   // starts DAD on the global

    // The tentative GLOBAL address lives in the host's address table, not in
    // Slaac::tentative - that field is only the boot-time link-local probe,
    // because several global addresses can now be tentative at once.
    Ipv6Address tentative{};
    for(auto const& entry : device.host().v6Addresses) {
        if(entry.inUse && entry.tentative) { tentative = entry.address; }
    }
    check(!tentative.isUnspecified(), "DAD has begun on a tentative global address");

    auto frame = neighborAdvertisement(tentative);
    device.link.receive(frame);
    device.link.tick(FuzzTraits::dadWait + std::chrono::milliseconds{100});

    check(!device.host().v6HasGlobal(), "a defended global address is not configured");
    check(device.host().v6DadConflict, "and the conflict is recorded");
    using SlaacState = std::remove_reference_t<decltype(device.slaac())>::State;
    check(device.slaac().state == SlaacState::linkLocalOnly,
          "the stack falls back to link-local only");

    // RFC 4862 section 5.4.5: the next advertisement of the same
    // prefix - which a router sends every few seconds - must not recreate the
    // address and probe it again. An attacker answering every probe kept the
    // device probing for ever.
    device.deliver(routerAdvertisement(PrefixOption{}));
    bool retried = false;
    for(auto const& entry : device.host().v6Addresses) {
        if(entry.inUse && entry.address == tentative) { retried = true; }
    }
    check(!retried, "the failed address is not tried again on the next advertisement");
    device.deliver(routerAdvertisement(PrefixOption{.prefix = Ipv6Address{"2001:db8:77::"}}));
    check(device.host().ownsV6(
            addressFromPrefix(Ipv6Address{"2001:db8:77::"}, device.host().v6LinkLocal)),
          "while a different prefix is still configured from");

    // The other node leaves, and nothing tells us. It was remembered for good: on a link that stayed up the address
    // never came back.
    auto const comesBack = [&](std::chrono::milliseconds within) {
        auto waited = 0ms;
        while(!device.host().ownsV6(tentative) && waited < within) {
            device.deliver(routerAdvertisement(PrefixOption{}));
            waited += FuzzTraits::dadWait + 100ms;
        }
        return waited;
    };
    auto const waited = comesBack(5min);
    check(waited > 20s && waited <= FuzzTraits::dadRetry + 3 * FuzzTraits::dadWait,
          "the next advertisement after 30 s forms it again, and it is used when its test has "
          "ended: after "
            + std::to_string(waited.count()) + " ms");
}

void testALinkThatCameBackForgetsTheFailedAddress() {
    Soliciting device;
    auto       advertisement = routerAdvertisement(PrefixOption{});
    device.link.receive(advertisement);
    device.link.tick(1ms);
    auto const address = addressFromPrefix(PrefixOption{}.prefix, device.host().v6LinkLocal);
    auto       defence = neighborAdvertisement(address);
    device.link.receive(defence);
    device.link.tick(FuzzTraits::dadWait + 100ms);
    check(!device.host().ownsV6(address), "another node has our global address");

    device.link.stack.onLinkLost(FuzzClock::now());
    for(int i = 0; i < 25; ++i) { device.link.tick(100ms); }
    device.deliver(routerAdvertisement(PrefixOption{}));
    device.link.tick(FuzzTraits::dadWait + 100ms);
    check(device.host().ownsV6(address), "on the next link it is tested again, and used");
}

void testEachTentativeAddressKeepsItsOwnDadDeadline() {
    // One shared deadline was reset by every new advertisement, so an RA
    // every dadWait/2 kept every address tentative for ever - never a
    // source, never answered.
    // deliver() ticks past dadWait on its own; this test needs the timing,
    // so it feeds the frames and ticks by hand.
    Soliciting device;
    auto       ra1 = routerAdvertisement(PrefixOption{});
    device.link.receive(ra1);
    device.link.tick(FuzzTraits::dadWait / 2);
    // A second prefix arrives halfway through the first's DAD.
    auto ra2 = routerAdvertisement(PrefixOption{.prefix = Ipv6Address{"2001:db8:dead::"}});
    device.link.receive(ra2);
    device.link.tick(FuzzTraits::dadWait / 2 + std::chrono::milliseconds{50});
    auto const first = addressFromPrefix(Ipv6Address{"2001:db8:1:2::"}, device.host().v6LinkLocal);
    bool       firstDone     = false;
    bool       secondPending = false;
    for(auto const& entry : device.host().v6Addresses) {
        if(entry.inUse && entry.address == first && !entry.tentative) { firstDone = true; }
        if(entry.inUse && entry.address != first && entry.tentative) { secondPending = true; }
    }
    check(firstDone, "the first address passes DAD on its own schedule");
    check(secondPending, "while the second, younger one is still being probed");
}

void testSolicitingGivesUpAfterTheConfiguredRetries() {
    // No router on the link: the stack must stop soliciting and settle, rather
    // than sending Router Solicitations for ever.
    Soliciting device;
    using SlaacState = std::remove_reference_t<decltype(device.slaac())>::State;
    // Stepped, not jumped: the state machine advances at most one step per
    // service pass, so a single tick over the whole retry budget performs one
    // retry and proves nothing.
    for(int i = 0; i < FuzzTraits::slaacRsRetries + 2; ++i) {
        device.link.tick(FuzzTraits::slaacRsRetry + std::chrono::milliseconds{10});
    }
    check(device.slaac().state == SlaacState::linkLocalOnly,
          "with no router answering, the stack settles on link-local only");
    check(!device.host().v6HasGlobal(), "and has no global address");
}

// ---- a frame parked for a neighbour when the formed address goes ----------------------------------------------
//
// RFC 4862 section 5.5.4: "An invalid address MUST NOT be used as a source address in outgoing communications"; a
// deprecated one "SHOULD continue to be used as a source address in existing communications". A datagram from the
// formed address waiting for its neighbour's hardware address (NeighborCache) when the valid lifetime ends went out
// from it when the neighbour answered. It is dropped where it waits and counted (neighbor_parked_source_gone); one
// from a deprecated address goes.

Ipv6Address const onLinkNeighbour{"2001:db8:1:2::60"};
MacAddress const  onLinkNeighbourMac{"02:00:00:00:00:60"};

// The neighbour's solicited advertisement (RFC 4861 section 4.4: type 136, Solicited and Override, its address as
// the target, its link-layer address as option 2), to `to`.
std::vector<std::byte> answerFromTheNeighbour(Ipv6Address const& to) {
    std::vector<std::byte> icmp(32, std::byte{0});
    icmp[0] = std::byte{136};
    icmp[4] = std::byte{0x60};
    std::ranges::copy(onLinkNeighbour.bytes, icmp.begin() + 8);
    icmp[24] = std::byte{2};
    icmp[25] = std::byte{1};
    std::ranges::copy(onLinkNeighbourMac.octets, icmp.begin() + 26);
    storeBigEndian<std::uint16_t>(icmp, 2, l4ChecksumV6(onLinkNeighbour, to, 58, icmp));
    std::vector<std::byte> frame(14 + 40 + icmp.size(), std::byte{0});
    std::ranges::copy(NetFuzz::FuzzConfig::mac.octets, frame.begin());
    std::ranges::copy(onLinkNeighbourMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x86dd);
    frame[14] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(frame, 14 + 4, static_cast<std::uint16_t>(icmp.size()));
    frame[14 + 6] = std::byte{58};
    frame[14 + 7] = std::byte{255};
    std::ranges::copy(onLinkNeighbour.bytes, frame.begin() + 14 + 8);
    std::ranges::copy(to.bytes, frame.begin() + 14 + 24);
    std::ranges::copy(icmp, frame.begin() + 14 + 40);
    return frame;
}

// UDP datagrams to the discard port (9) that left from `from`.
std::size_t discardedFrom(Soliciting const&  device,
                          Ipv6Address const& from) {
    return static_cast<std::size_t>(
      std::ranges::count_if(device.link.frames, [&](auto const& kept) {
          std::span<std::byte const> const frame{kept};
          return frame.size() >= 14 + 40 + 8 && loadBigEndian<std::uint16_t>(frame, 12) == 0x86dd
              && frame[14 + 6] == std::byte{17}
              && loadBigEndian<std::uint16_t>(frame, 14 + 40 + 2) == 9
              && std::ranges::equal(frame.subspan(14 + 8, 16), from.bytes);
      }));
}

// `invalid`: the valid lifetime ends while the datagram waits; else only the preferred one (the control). With
// `atOnce` the neighbour answers right after the pass that ends it, before the cache's next look.
void testAFrameParkedWhenTheFormedAddressGoes(bool invalid,
                                              bool atOnce) {
    std::printf(
      "a datagram from the formed address waits for its neighbour when its %s lifetime ends%s\n",
      invalid ? "valid" : "preferred",
      atOnce ? "; the neighbour answers before the next pass" : "");
    Soliciting device;
    device.link.keepFrames = true;
    auto const heardAt     = FuzzClock::now();
    device.deliver(
      routerAdvertisement(PrefixOption{.valid = invalid ? 30U : 86400U, .preferred = 20}));
    auto const address = device.host().v6Global();
    check(!address.isUnspecified(), "precondition: configured");
    // To a second before the lifetime ends, then the datagram.
    auto const endsAt = heardAt + (invalid ? std::chrono::seconds{30} : std::chrono::seconds{20});
    while(FuzzClock::now() + std::chrono::seconds{1} < endsAt) {
        device.link.tick(std::chrono::milliseconds{100});
    }
    auto const deprecated = [&] {
        return std::ranges::any_of(device.host().v6Addresses, [&](auto const& entry) {
            return entry.inUse && entry.address == address && entry.deprecated;
        });
    };
    auto                           socket = device.link.stack.openUdp(5000, PortClass::service);
    std::array<std::byte, 8> const datagram{};
    (void)socket.sendTo(UdpEndpoint{IpAddr{onLinkNeighbour}, 9},
                        std::span<std::byte const>{datagram});
    check(device.link.stack.ndp.pendingFor(onLinkNeighbour) && discardedFrom(device, address) == 0,
          "precondition: a datagram from it waits for the neighbour's hardware address");
    auto const counted = device.host().stats.neighborParkedSourceGone;
    for(int i = 0; i < 40 && (invalid ? device.host().ownsV6(address) : !deprecated()); ++i) {
        device.link.tick(std::chrono::milliseconds{50});
    }
    if(!atOnce) {
        device.link.tick(std::chrono::milliseconds{50});
        if(invalid) {
            check(device.host().stats.neighborParkedSourceGone == counted + 1
                    && !device.link.stack.ndp.pendingFor(onLinkNeighbour),
                  "dropped on the first pass after the change, before any answer");
        }
    }
    auto answer = answerFromTheNeighbour(device.host().v6LinkLocal);
    device.link.receive(answer);
    for(int i = 0; i < 4; ++i) { device.link.tick(std::chrono::milliseconds{50}); }
    if(!invalid) {
        check(device.host().ownsV6(address) && discardedFrom(device, address) == 1
                && device.host().stats.neighborParkedSourceGone == counted,
              "the control - deprecated, still ours: the datagram leaves from it when the "
              "neighbour answers");
        return;
    }
    check(!device.host().ownsV6(address), "precondition: the address went");
    check(discardedFrom(device, address) == 0, "nothing leaves from the address that went");
    check(device.host().stats.neighborParkedSourceGone == counted + 1
            && !device.link.stack.ndp.pendingFor(onLinkNeighbour),
          "the datagram is dropped where it waited, and counted");
}

void testAFrameParkedWhenTheFormedAddressGoesIsDropped() {
    testAFrameParkedWhenTheFormedAddressGoes(/*invalid=*/true, /*atOnce=*/false);
    testAFrameParkedWhenTheFormedAddressGoes(/*invalid=*/true, /*atOnce=*/true);
    testAFrameParkedWhenTheFormedAddressGoes(/*invalid=*/false, /*atOnce=*/false);
}

}   // namespace

int main() {
    // Provoked on purpose: an advertisement with more than the tables hold, and addresses another station defends.
    UcLogShim::allow("SLAAC: no room for");
    UcLogShim::allow("SLAAC: {} is another node's too");
    UcLogShim::allow("SLAAC: DAD conflict on {}");
    std::printf("SLAAC / Router Advertisement\n");
    testTheHarnessReachesSoliciting();
    testAWellFormedAdvertisementIsAccepted();
    testAFragmentedAdvertisementIsIgnored();
    testAPrefixThatIsNotAutonomousIsIgnored();
    testAPrefixLengthOtherThan64IsIgnored();
    testTheLinkLocalPrefixIsRefused();
    testAMulticastPrefixIsRefused();
    testPreferredLongerThanValidIsRefused();
    testAZeroValidLifetimeIsRefused();
    testAnAdvertisementFromANonLinkLocalSourceIsRefused();
    testAForwardedAdvertisementIsRefused();
    testATruncatedPrefixOptionIsSurvived();
    testASecondPrefixIsAddedWithoutDroppingTheFirst();
    testTheOnLinkFlagIsHonoured();
    testAnAdvertisementWithoutAPrefixStillNamesARouter();
    testAnAddressIsDeprecatedWhenItsPreferredLifetimeEnds();
    testAnAddressIsRemovedWhenItsValidLifetimeEnds();
    testASuddenReductionIsClampedToTwoHours();
    testAReductionInsideTheLastTwoHoursIsIgnored();
    testAWithdrawnPrefixDeprecatesItsAddress();
    testAWithdrawalCutsAnInfiniteLifetimeToTwoHours();
    testALifetimeIncreaseIsAlwaysAccepted();
    testAnAdvertisementNamesTheResolver();
    testAResolverOptionThatNamesNobodyIsSkipped();
    testWhatAnAdvertisementLosesIsCounted();
    testAnAdvertisementSaysWhatTheLinkCarries();
    testAFrameParkedWhenTheFormedAddressGoesIsDropped();
    testARouterLifetimeOfZeroIsNotADefaultRouter();
    testTheFirstMessagesWaitARandomTime();
    testADuplicateIsSeenWhereTheFarEndComesUpLater();
    testADefendedLinkLocalIsNotUsedAndTestedAgain();
    testOurOwnProbeComeBackIsNoConflict();
    testAProbeWithAnotherNonceIsAConflict();
    testTwoNodesOfOneAddressDoNotBothStayOff();
    testASolicitedAdvertisementToAllNodesIsNoDefence();
    testACompetingProbeForTheLinkLocalIsAConflict();
    testTheSolicitedNodeGroupIsListenedOnBeforeTheProbe();
    testADefendedGlobalAddressIsNotUsed();
    testALinkThatCameBackForgetsTheFailedAddress();
    testEachTentativeAddressKeepsItsOwnDadDeadline();
    testSolicitingGivesUpAfterTheConfiguredRetries();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

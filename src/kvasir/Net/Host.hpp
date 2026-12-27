#pragma once
#include "kvasir/Net/Address.hpp"   // MacAddress, Ipv4Address, Gateway, SubnetMask
#include "kvasir/Net/Counters.hpp"
#include "kvasir/Net/Ethernet.hpp"
#include "kvasir/Net/FunctionRef.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Isn.hpp"   // SecretKey
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Packet.hpp"
#include "kvasir/Net/TxStagingRing.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <utility>

// Shared, mutable host identity + the single outbound-frame sink. Every protocol
// layer holds a HostContext<Traits>* so that a DHCP-driven IP/gateway/subnet change is
// immediately visible everywhere, and so that all layers emit frames through one
// type-erased callback (no std::function, no templating every layer on the
// driver type).

namespace Kvasir::Net {

// The driver's transmit callback: the driver takes ownership of a pool Packet<Traits>
// holding a complete Ethernet frame (with link-layer headroom still in front) and
// releases it back to the pool once it is on the wire. The packet is consumed
// either way; false means it was dropped ("not sent": TX staging full) - TCP
// relies on that to drive retransmission.
template<NetTraitsLike Traits = DefaultNetTraits>
using PacketSink = FunctionRef<bool(Packet<Traits>&&)>;

// The timeline HostContext keeps its times on. HostContext is shared by every
// layer and so is not templated on the stack's Clock; its instants are points
// on this stand-in instead: the Clock's own time since its epoch, in unsigned
// 64-bit milliseconds by default - unsigned because the all-ones
// `infiniteLifetime` costs no literal on a Cortex-M0+ where INT64_MAX does.
// Not a clock - nothing reads the time from it: whoever holds a
// Clock::time_point converts at the edge with hostTime().
struct HostTimeline {
    using rep                       = std::uint64_t;
    using period                    = std::milli;
    using duration                  = std::chrono::duration<rep, period>;
    using time_point                = std::chrono::time_point<HostTimeline>;
    static constexpr bool is_steady = true;
};

template<typename Duration = HostTimeline::duration>
using HostTime = std::chrono::time_point<HostTimeline, Duration>;

// A Clock::time_point on the host timeline, truncated to `Duration`. The cast
// runs in the clock's signed arithmetic, as a bare count was taken before;
// only the result takes Duration's rep.
template<typename Duration = HostTimeline::duration,
         typename Clock,
         typename ClockDuration>
[[nodiscard]] constexpr HostTime<Duration>
hostTime(std::chrono::time_point<Clock,
                                 ClockDuration> instant) {
    using Signed = std::chrono::duration<std::make_signed_t<typename Duration::rep>,
                                         typename Duration::period>;
    return HostTime<Duration>{
      Duration{std::chrono::duration_cast<Signed>(instant.time_since_epoch()).count()}};
}

// What leaving a joined multicast group did (HostContext::JoinedGroups::leave).
enum class GroupLeave : std::uint8_t {
    notJoined,     // the group was not in the table
    stillJoined,   // another join of it is still standing
    left           // the last join is undone: the group is gone from the table
};

// What became of a frame or datagram handed to the layers below (L3::send, Ipv4Layer/Ipv6Layer::send,
// NeighborCache::sendResolved). `parked`: it waits in the neighbour cache for its next hop's hardware address and
// leaves once that is known - or is dropped there, counted (neighbor_parked_dropped, the questions running out),
// which the layer above learns as it learns of a frame lost on the wire. `refused`: not taken at all - no route, no
// address of ours, no packet, the driver full, no place to park it. A parked frame counts as sent: Linux v6.12
// net/core/neighbour.c, __neigh_event_send queues the skb on an INCOMPLETE neighbour (dropping the oldest queued
// one when the queue is full) and neigh_resolve_output returns 0 for it, as for a frame that left. A `false` for it
// had TCP build the same segment again on every pass, and every copy left at once when the answer came. Ordered
// from best to worst: a datagram of several fragments is as far as its worst one (worse()).
enum class Dispatch : std::uint8_t { sent, parked, refused };

[[nodiscard]] constexpr bool handedOn(Dispatch d) { return d != Dispatch::refused; }

[[nodiscard]] constexpr Dispatch worse(Dispatch a,
                                       Dispatch b) {
    return std::max(a, b);
}

template<NetTraitsLike Traits = DefaultNetTraits>
struct HostContext {
    // The key comes in with the object: there is no host context, and so no
    // stack, without one (see `secret`).
    explicit HostContext(SecretKey key) : secret{key} {}

    // IPv4 identity
    MacAddress  mac{};
    Ipv4Address ip{};

    // The 128-bit key of every value an off-path attacker must not guess: the
    // RFC 6528 initial sequence numbers, the TCP timestamp offsets, ephemeral
    // ports, DNS/DHCP/DHCPv6 transaction ids (Isn.hpp). From a genuinely
    // unpredictable source - a hardware RNG, or failing that, entropy the
    // attacker cannot observe (EntropyPool.hpp): a fixed key makes the whole
    // construction decorative, because the attacker can compute the same hash
    // the device does. Set once, by the constructor.
    SecretKey secret;

    // Diagnostics (see Counters.hpp). Written by every layer, read by the
    // application; never affects behaviour. `Traits::metrics == false` makes
    // this an empty object and every increment in the stack a no-op, so it is
    // marked [[no_unique_address]] to give back the last byte too.
    [[no_unique_address]] NetCountersT<Traits::metrics> stats{};

    // A source was refused at its part of the staging ring (PacketPool::sourceFrames) since receiving's last turn was
    // due: it sends whenever it may, and that ring is never empty for long.
    bool sourceHeld{false};

    // For a driver that reads a batch when it has time for one, and all there is when a turn is due: whether the batch
    // that begins starts the interval to the next turn anew. One that is not due does as well - but not beside a
    // source: there each pass sends what is staged and has time for one such batch, which would put the turn off for
    // good, and where more comes than those batches read the chip's memory stay full.
    [[nodiscard]] bool countsAsTurn(bool due) {
        if(due) { sourceHeld = false; }
        return !sourceHeld;
    }

    // Learned from DHCP (options 6 and 42) or configured by the application.
    // The stack itself never uses them; DnsClient and SntpClient do.
    Ipv4Address dnsServer{};
    // A resolver learned over DHCPv6 (RFC 3646). Kept beside the v4 one; the
    // application chooses which to hand its DNS client.
    // The link's MTU as a router advertised it (RFC 4861 section 4.6.4), where it is less than this link type's
    // own: a network whose routers know that something behind them takes less says so here. Zero: none
    // advertised. The IPv6 layer fragments by it, and TCP sizes its segments by it.
    std::uint16_t v6LinkMtu{0};
    Ipv6Address   v6DnsServer{};
    // Who named it, and until when it may be asked (the host timeline, as the addresses' lifetimes). A router
    // advertisement's Recursive DNS Server option has a lifetime (RFC 8106 section 5.1); a DHCPv6 server's
    // answer has none of its own, and "the DNS information from DHCP takes precedence over that from RAs"
    // (section 5.3.1): while one from DHCPv6 is held, an advertisement's is not taken.
    // An address written here by the application has no lifetime either: the default is "never runs out".
    bool        v6DnsFromDhcp{false};
    HostTime<>  v6DnsUntil{infiniteLifetime};
    Ipv4Address ntpServer{};

    // When the frame currently being processed arrived, as close to the wire
    // as this driver can manage. Only PTP needs it, and it needs it badly: a
    // timestamp taken later - when the application happens to poll - carries
    // the whole scheduling jitter of the main loop, which is exactly the error
    // PTP exists to remove. It is still a *software* timestamp, so the residual
    // is the driver's receive path rather than nanoseconds; see Ptp.hpp.
    HostTime<std::chrono::nanoseconds> rxTimestamp{};
    Gateway                            gateway{};
    SubnetMask                         subnet{};

    // IPv6 identity (SLAAC)
    Ipv6Address v6LinkLocal{};
    Ipv6Address v6Router{};
    // When the default router stops being one, on the same timeline as the
    // address lifetimes below. RFC 4861 section 4.2: a Router Lifetime
    // of zero means the sender is NOT a default router, which this used to
    // ignore - every advertisement installed its sender as the router, so a
    // box explicitly saying "do not route through me" became the default.
    HostTime<> v6RouterUntil{};
    // TWO on-link prefixes, because a device can be on the link in two
    // different capacities and they are not the same prefix.
    //
    // This was one field, written by SLAAC and by RouterAdvertiser::start().
    // Seen on hardware: once the device served an address pool, it held a global
    // address in the SLAAC prefix while this field had been overwritten with
    // the advertised one, and `stop()` never put it back - so it stayed wrong
    // for the rest of the boot and everything in the SLAAC prefix was treated
    // as off-link and sent to the router instead of to the neighbour.
    // `v6Prefix` is the single on-link prefix set by a ROLE - the access
    // point's own /64, a static configuration. What Router Advertisements
    // teach goes in the LIST below: RFC 4861 section 5.1 keeps a Prefix List,
    // one entry per on-link prefix with its own lifetime. With this one field
    // standing in for it, the second prefix in a renumbering overwrote the
    // first while addresses in the first were still ours, and the L flag that
    // decides on-link-ness was not read at all. Writers: Cyw43 AP role and
    // tests for the field, SLAAC for the list; `Ipv6Layer::onLink` consults both.
    Ipv6Address v6Prefix{};             // the role's on-link prefix, if any
    Ipv6Address v6AdvertisedPrefix{};   // advertised by us, when we are the router

    struct OnLinkPrefix {
        Ipv6Address prefix{};
        HostTime<>  validUntil{};
        bool        inUse{false};
    };

    // Sized like the address table: a prefix that configured an address is
    // the common case, and a handful of L-only prefixes is the rest.
    std::array<OnLinkPrefix, Traits::slaacAddresses> v6Onlink{};

    // Add or refresh; false when the table is full.
    bool addOnlinkPrefix(Ipv6Address prefix,
                         HostTime<>  validUntil) {
        for(auto& entry : v6Onlink) {
            if(entry.inUse && entry.prefix == prefix) {
                entry.validUntil = validUntil;
                return true;
            }
        }
        for(auto& entry : v6Onlink) {
            if(entry.inUse) { continue; }
            entry = OnLinkPrefix{.prefix = prefix, .validUntil = validUntil, .inUse = true};
            return true;
        }
        return false;
    }

    void removeOnlinkPrefix(Ipv6Address prefix) {
        for(auto& entry : v6Onlink) {
            if(entry.inUse && entry.prefix == prefix) { entry = OnLinkPrefix{}; }
        }
    }

    void clearOnlinkPrefixes() {
        for(auto& entry : v6Onlink) { entry = OnLinkPrefix{}; }
    }

    // Drop prefixes whose valid lifetime has run out.
    void ageOnlinkPrefixes(HostTime<> now) {
        for(auto& entry : v6Onlink) {
            if(entry.inUse && entry.validUntil != infiniteLifetime && now >= entry.validUntil) {
                entry = OnLinkPrefix{};
            }
        }
    }

    [[nodiscard]] bool learnedOnlink(Ipv6Address dst) const {
        for(auto const& entry : v6Onlink) {
            if(entry.inUse && dst.sharesPrefix64(entry.prefix)) { return true; }
        }
        return false;
    }

    // For status displays: the role's prefix, else the first learned one.
    [[nodiscard]] Ipv6Address primaryOnlinkPrefix() const {
        if(!v6Prefix.isUnspecified()) { return v6Prefix; }
        for(auto const& entry : v6Onlink) {
            if(entry.inUse) { return entry.prefix; }
        }
        return Ipv6Address{};
    }

    bool v6DadConflict{false};   // DAD saw a duplicate of one of our addresses

    // ---- autoconfigured addresses -----------------------------------------
    //
    // A LIST, not one address, because RFC 4862 requires a host to hold several
    // at once and the single `v6Global` this replaced could not:
    //
    //   * renumbering overlaps by design. The old prefix is deprecated (still
    //     valid for connections already using it, no longer chosen for new
    //     ones) while the new one is preferred, and both must answer. With one
    //     slot the device had to drop one of them, and it dropped neither -
    //     it simply ignored the new prefix for ever.
    //   * a link may legitimately carry more than one prefix at a time.
    //
    // Lifetimes are deadlines on the host timeline (HostTime: the clock
    // driving Slaac, in milliseconds), because HostContext is not templated on
    // a Clock. `infiniteLifetime` is RFC 4862's 0xffffffff - a statically
    // configured address, or a router promising the prefix for ever.
    //
    // Slaac OWNS this table: it adds, refreshes, deprecates and removes. Every
    // other component reads it through the accessors below. That single
    // ownership is deliberate - the last field two components both wrote,
    // `v6Prefix`, produced a bug that survived a reboot.
    static constexpr HostTime<> infiniteLifetime = HostTime<>::max();

    struct Ipv6AddressEntry {
        Ipv6Address address{};
        Ipv6Address prefix{};
        HostTime<>  validUntil{};
        HostTime<>  preferredUntil{};
        bool        inUse{false};
        // DAD has not finished. RFC 4862 section 5.4: a tentative address must
        // not be used as a source and must not answer anything except the DAD
        // it is itself performing, or two hosts both keep an address they have
        // just proved is duplicated.
        bool tentative{false};
        // The probes of its DAD that have not left yet (NdpResolver::sendDadProbes).
        std::uint8_t probesLeft{0};
        // When this entry's own DAD concludes. Per address: one shared
        // deadline let every new Router Advertisement push back DAD for
        // every address still tentative.
        HostTime<> dadUntil{};
        // Past its preferred lifetime: still ours, still answers, but not
        // chosen as the source for a NEW conversation (RFC 4862 section 1,
        // "deprecated").
        bool deprecated{false};
    };

    std::array<Ipv6AddressEntry, Traits::slaacAddresses> v6Addresses{};

    // How many times an IPv6 address of ours has stopped being one: expired, withdrawn, released, declined,
    // replaced (SLAAC's table above, the DHCPv6 address below). RFC 4862 section 5.5.4: "An invalid address MUST
    // NOT be used as a source address in outgoing communications" - TCP looks at its connections when this has
    // moved and ends the ones whose address went (Tcp::followAddress); a deprecated address is still one of ours.
    // A count, not a flag, so that two losses between two passes still read as a change; only "moved" is asked,
    // so it may wrap.
    std::uint8_t v6AddressesLost{0};

    // Addresses whose DAD failed. RFC 4862 section 5.4.5: an address that
    // turned out to be a duplicate must not be assigned (and is not
    // retried on the next advertisement of the same prefix, which arrives
    // within seconds and used to recreate it for ever). Forgotten after
    // Traits::dadRetry and with the link (Slaac): the other node may have left.
    // A small ring: a real duplicate is rare and one is usually the whole story.
    std::array<Ipv6Address, 2> v6DadFailed{};
    std::size_t                v6DadFailedNext{0};

    void noteDadFailed(Ipv6Address address) {
        v6DadFailed[v6DadFailedNext] = address;
        v6DadFailedNext              = (v6DadFailedNext + 1) % v6DadFailed.size();
    }

    void forgetDadFailed() {
        v6DadFailed.fill(Ipv6Address{});
        v6DadFailedNext = 0;
    }

    [[nodiscard]] bool dadFailedBefore(Ipv6Address address) const {
        return std::ranges::contains(v6DadFailed, address);
    }

    [[nodiscard]] bool ownsV6(Ipv6Address address) const {
        return holdsV6(address, /*tentative=*/false);
    }

    [[nodiscard]] bool isTentativeV6(Ipv6Address address) const {
        return (v6HasDhcp && v6DhcpTentative && address == v6Dhcp)
            || holdsV6(address, /*tentative=*/true);
    }

    // The address a DHCPv6 server assigned is ours once it has passed its test, not before (RFC 4862 section
    // 5.4: a tentative address "is not considered 'assigned to an interface' in the traditional sense").
    [[nodiscard]] bool ownsDhcpV6(Ipv6Address address) const {
        return v6HasDhcp && !v6DhcpTentative && address == v6Dhcp;
    }

    // The IPv6 resolver is asked no more.
    void clearV6DnsServer() {
        v6DnsServer   = Ipv6Address{};
        v6DnsUntil    = infiniteLifetime;
        v6DnsFromDhcp = false;
    }

    // The DHCPv6 address is gone: expired, released, declined, or the link went down. The resolver its server named
    // goes with it, and a router advertisement's may take its place.
    void clearV6Dhcp() {
        if(v6DnsFromDhcp) { clearV6DnsServer(); }
        if(v6HasDhcp) { ++v6AddressesLost; }
        v6HasDhcp       = false;
        v6Dhcp          = Ipv6Address{};
        v6DhcpTentative = false;
        v6DhcpConflict  = false;
    }

    // The address to SHOW and to source new traffic from: a preferred one if
    // there is one, otherwise a deprecated one - deprecated beats nothing, and
    // during a renumbering it is the only global address that still works.
    [[NET_WARM]] [[nodiscard]] Ipv6Address v6Global() const {
        return bestAddress([](Ipv6AddressEntry const&) { return true; });
    }

    [[NET_WARM]] [[nodiscard]] bool v6HasGlobal() const { return !v6Global().isUnspecified(); }

    // Add, or refresh what is already there. Returns false when the table is
    // full, which is a configuration fault worth reporting rather than a
    // silently dropped prefix.
    bool setV6Address(Ipv6Address address,
                      Ipv6Address prefix,
                      HostTime<>  validUntil,
                      HostTime<>  preferredUntil,
                      bool        tentative = false) {
        for(auto& entry : v6Addresses) {
            if(entry.inUse && entry.address == address) {
                entry.prefix         = prefix;
                entry.validUntil     = validUntil;
                entry.preferredUntil = preferredUntil;
                return true;
            }
        }
        for(auto& entry : v6Addresses) {
            if(entry.inUse) { continue; }
            entry = Ipv6AddressEntry{.address        = address,
                                     .prefix         = prefix,
                                     .validUntil     = validUntil,
                                     .preferredUntil = preferredUntil,
                                     .inUse          = true,
                                     .tentative      = tentative,
                                     .deprecated     = false};
            return true;
        }
        return false;
    }

    // A statically configured address - an access point's own, or anything the
    // application sets. Never expires and never undergoes DAD here.
    bool setStaticV6Address(Ipv6Address address) {
        return setV6Address(address, Ipv6Address{}, infiniteLifetime, infiniteLifetime);
    }

    void removeV6Address(Ipv6Address address) {
        for(auto& entry : v6Addresses) {
            if(entry.inUse && entry.address == address) { dropV6Address(entry); }
        }
    }

    void clearV6Addresses() {
        for(auto& entry : v6Addresses) {
            if(entry.inUse) { dropV6Address(entry); }
        }
    }

    // An entry of the table is ours no longer: what SLAAC does when its valid lifetime is over, and the two
    // above.
    void dropV6Address(Ipv6AddressEntry& entry) {
        entry = Ipv6AddressEntry{};
        ++v6AddressesLost;
    }

    // The link-local address while Duplicate Address Detection is running on
    // it. Not yet `v6LinkLocal` - a tentative address is no source and
    // answers nothing - but its solicited-node group must already be
    // listened on, or the competing probe DAD exists to catch can never be
    // received (RFC 4862 section 5.4.2/5.4.3). Kept in the SLAAC state
    // machine only, it was invisible to isForUs and to plausibleSource, and
    // the DAD branch of the NS handler was unreachable for the one address
    // DAD is mandatory for.
    Ipv6Address v6LinkLocalTentative{};

    // IPv6 address leased via DHCPv6 (stateful), kept separate from the SLAAC
    // global so the two can coexist.
    Ipv6Address v6Dhcp{};
    bool        v6HasDhcp{false};
    // The address is being tested for a duplicate (RFC 8415 section 18.2.10.1: "before using the received
    // addresses for any traffic"; RFC 4862 section 5.4): held, and its solicited-node group listened on, but not
    // ours yet - no source of ours, no packet to it taken, no solicitation for it answered. v6DhcpConflict:
    // somebody else has it - set by the ICMPv6 handler (Slaac::noteConflict), taken by the DHCPv6 client, which
    // declines the address.
    bool v6DhcpTentative{false};
    bool v6DhcpConflict{false};

    // Joined multicast groups. The chip MAC filter is off so the frames already
    // reach software; these let the IP layer accept datagrams addressed to them.
    // One shape for both families - the array and its count cannot fall out of
    // step when nothing else can touch them separately.
    //
    // Each group counts its joins, so a group two users joined (an application and
    // a service on the mDNS or PTP group) stays joined until both have left; past
    // 255 joins are not counted, and such a group is never left.
    template<typename Address, std::size_t N>
    struct JoinedGroups {
        std::array<Address, N>      groups{};
        std::size_t                 count{0};
        std::array<std::uint8_t, N> joins{};

        [[nodiscard]] constexpr auto begin() const { return groups.begin(); }

        [[nodiscard]] constexpr auto end() const {
            return groups.begin() + static_cast<std::ptrdiff_t>(count);
        }

        [[nodiscard]] constexpr bool contains(Address group) const {
            return std::ranges::contains(*this, group);
        }

        // True when the group is already present (one more join) or was added;
        // false when the table is full.
        constexpr bool join(Address group) {
            for(std::size_t i = 0; i < count; ++i) {
                if(groups[i] == group) {
                    if(joins[i] != 0xff) { ++joins[i]; }
                    return true;
                }
            }
            if(count >= groups.size()) { return false; }
            groups[count] = group;
            joins[count]  = 1;
            ++count;
            return true;
        }

        // Undo one join. The last one takes the group out; the groups behind it
        // move up, so the table keeps its join order.
        constexpr GroupLeave leave(Address group) {
            for(std::size_t i = 0; i < count; ++i) {
                if(groups[i] != group) { continue; }
                if(joins[i] == 0xff) { return GroupLeave::stillJoined; }
                if(--joins[i] != 0) { return GroupLeave::stillJoined; }
                for(std::size_t j = i + 1; j < count; ++j) {
                    groups[j - 1] = groups[j];
                    joins[j - 1]  = joins[j];
                }
                --count;
                groups[count] = Address{};
                joins[count]  = 0;
                return GroupLeave::left;
            }
            return GroupLeave::notJoined;
        }
    };

    static constexpr std::size_t groupsPerFamily = 4;

    JoinedGroups<Ipv4Address, groupsPerFamily> v4Groups{};
    JoinedGroups<Ipv6Address, groupsPerFamily> v6Groups{};

    // Every IPv4 multicast group this host has to report, with its place in reportsOwed: the joined ones but
    // 224.0.0.1, for which RFC 2236 section 6 has a host never send a report.
    template<typename Visit>
    void forEachV4ReportedGroup(Visit&& visit) const {
        constexpr Ipv4Address allHosts{"224.0.0.1"};
        for(std::size_t place = 0; place < v4Groups.count; ++place) {
            if(v4Groups.groups[place] != allHosts) { visit(v4Groups.groups[place], place); }
        }
    }

    // Whether a joined IPv6 group is told to the routers at all. RFC 2710 section 5: a node "never sends a Report or
    // Done" for the link-scope all-nodes address, and "MLD messages are never sent for multicast addresses whose scope
    // is 0 (reserved) or 1 (node-local)". The scope is the low half of the second octet, the flags the high one
    // (RFC 4291 section 2.7). Spelled here rather than as Ipv6.hpp's allNodesMulticast: that header includes this one.
    [[nodiscard]] static constexpr bool isReported(Ipv6Address group) {
        return (std::to_integer<unsigned>(group.bytes[1]) & 0x0fU) > 1U
            && group != Ipv6Address{"ff02::1"};
    }

    // Every IPv6 multicast group this host listens on and must REPORT: the
    // explicitly joined table above plus the solicited-node group (RFC 4291
    // section 2.7.1) of every address it holds - link-local, SLAAC (tentative
    // ones included: RFC 4862 section 5.4.2 joins the group before the DAD
    // probe goes out), DHCPv6. The joined ones no Report may name are
    // absent (isReported).
    //
    // Each group is visited once, with its place in reportsOwed. Two addresses that share an interface
    // identifier - the link-local and a SLAAC global from the same MAC -
    // share a solicited-node group, and reporting it twice per query is
    // what an MLD-snooping switch counts as two listeners.
    //
    // This exists because the three places that re-announced memberships
    // (the MLD query responder, reannounceMulticast() on link-up, and the
    // periodic re-report) all iterated v6Groups alone. The solicited-node
    // groups - the memberships Neighbor Discovery cannot work without - were
    // reported exactly once, when the address was formed, and a snooping
    // switch aged them out after its timeout. The test that should have
    // caught it asserted the report count against v6Groups.count.
    template<typename Visit>
    void forEachV6ListenedGroup(Visit&& visit) const {
        walkV6ListenedGroups(FunctionRef<void(Ipv6Address, std::size_t)>{visit});
    }

    // One walk in the image, whoever visits: never on a hot path.
    [[NET_COLD]] void walkV6ListenedGroups(FunctionRef<void(Ipv6Address,
                                                            std::size_t)> visit) const {
        // Upper bound on distinct groups: the table, three kinds of own
        // address, and the SLAAC table.
        std::array<Ipv6Address, 4 + 2 + Traits::slaacAddresses> seen{};
        std::size_t                                             n = 0;
        auto const once = [&](Ipv6Address group, std::size_t place) {
            if(group.isUnspecified()) { return; }
            for(std::size_t i = 0; i < n; ++i) {
                if(seen[i] == group) { return; }
            }
            if(n < seen.size()) { seen[n++] = group; }
            visit(group, groupsPerFamily + place);
        };
        std::size_t place = 0;
        for(auto const& group : v6Groups) {
            if(isReported(group)) { once(group, place); }
            ++place;
        }
        place = groupsPerFamily;
        if(!v6LinkLocal.isUnspecified()) { once(v6LinkLocal.solicitedNode(), place); }
        ++place;
        if(!v6LinkLocalTentative.isUnspecified()) {
            once(v6LinkLocalTentative.solicitedNode(), place);
        }
        for(auto const& entry : v6Addresses) {
            ++place;
            if(entry.inUse) { once(entry.address.solicitedNode(), place); }
        }
        ++place;
        if(v6HasDhcp) { once(v6Dhcp.solicitedNode(), place); }
    }

    // The memberships whose report has not left, a bit each: v4Groups' places, then those of forEachV6ListenedGroup.
    // A report that finds no place, or that the link refuses, sets its own, and one that leaves clears it, whatever
    // it was sent for: the answer to a query says what an earlier one owed. NetStack::sayOwed says the others.
    std::uint32_t reportsOwed{0};

    static constexpr std::uint32_t v4ReportPlaces = (1U << groupsPerFamily) - 1U;
    static_assert(2 * groupsPerFamily + 3 + Traits::slaacAddresses <= 32,
                  "HostContext::reportsOwed has a bit for every membership");

    [[NET_COLD]] void reported(Ipv4Address group,
                               bool        left) {
        forEachV4ReportedGroup([&](Ipv4Address joined, std::size_t place) {
            if(joined == group) { reported(place, left); }
        });
    }

    [[NET_COLD]] void reported(Ipv6Address group,
                               bool        left) {
        forEachV6ListenedGroup([&](Ipv6Address listened, std::size_t place) {
            if(listened == group) { reported(place, left); }
        });
    }

    void reported(std::size_t place,
                  bool        left) {
        std::uint32_t const mark = std::uint32_t{1} << place;
        reportsOwed              = left ? reportsOwed & ~mark : reportsOwed | mark;
    }

    // Every group again: IPv4's with an address to report from, IPv6's with the link-local one - under test, its own
    // group is reported by Slaac.
    void oweReports() {
        if(hasIp()) { reportsOwed |= v4ReportPlaces; }
        if(hasV6()) { reportsOwed |= ~v4ReportPlaces; }
    }

    // The stack's shared buffer pool (set by NetStack) and the driver's TX
    // sink (set by the driver). Unset, every send returns false.
    PacketPool<Traits>* pool{};
    PacketSink<Traits>  packetSink{};

    // The driver's staging ring (stagesInto): what the stack sends waits there for the bus.
    TxStagingRing<Traits>* staging{};

    void stagesInto(TxStagingRing<Traits>& ring) { staging = &ring; }

    // A question of the stack's own (a neighbour's address, a probe) was refused since the last pass of
    // NetStack::serviceSlow began. Each pass starts without, and who still has something to ask is refused again or
    // finds the place: one no longer wanted keeps none.
    bool questionWaits{false};

    // Such a question was offered to the link; passes on whether it was taken.
    [[nodiscard]] bool asked(bool taken) {
        if(!taken) { questionWaits = true; }
        return taken;
    }

    // Whether such a question finds a place in the staging ring and a packet to be built in, asked before it is built.
    // One that waits is not offered: a driver's count of the frames it had no room for would go up with every pass of
    // a wait. Without a place it waits as a refused one does. `size` is what the packet is allocated with: a small
    // question leaves from a tiny slot while the frame slots are all in use.
    [[nodiscard]] [[NET_COLD]] bool placeToAsk(std::size_t size) {
        return asked(!stagingFull() && packetToAsk(size));
    }

    // A pool that has none is counted (packet_pool_exhausted), once until it has a frame slot again.
    [[nodiscard]] [[NET_COLD]] bool packetToAsk(std::size_t size) {
        if(pool == nullptr) { return true; }
        bool const found = pool->availableFor(size) != 0;
        if(!found && !askedDryPool_) { ++stats.packetPoolExhausted; }
        askedDryPool_ = !found || (askedDryPool_ && pool->availableFor(Traits::ethMtu) == 0);
        return found;
    }

    bool askedDryPool_{false};

    // New data leaves Traits::txStagingReserve of its frames free. Without a reserve nothing is kept, but one place
    // while a question waits for one: in front of a source that puts back whatever has left it never found any.
    [[gnu::always_inline]] [[nodiscard]] bool roomForNewData() const {
        constexpr std::size_t reserve = Traits::txStagingReserve;
        if(staging == nullptr || (reserve == 0 && !questionWaits)) { return true; }
        return staging->size() + (reserve == 0 ? 1 : reserve) < staging->capacity();
    }

    [[nodiscard]] bool stagingFull() const { return staging != nullptr && staging->full(); }

    // Whether a datagram of the application's own finds its place (PacketPool::sourceFrames).
    [[nodiscard]] bool roomForSource() const {
        return staging == nullptr || staging->size() < PacketPool<Traits>::sourceFrames;
    }

    [[nodiscard]] std::uint32_t newestStaged() const {
        return staging == nullptr ? 0U : staging->newest();
    }

    // Whether `frame` names a sender that is no address of ours: IPv4, IPv6 (RFC 791 section 3.1, RFC 8200 section 3) or
    // ARP (RFC 826). The unspecified address, a probe's, is nobody's; a frame of another kind is not judged.
    [[nodiscard]] [[NET_COLD]] bool sourceGone(std::span<std::byte const> frame) const {
        if(frame.size() < EthHeader::size) { return false; }
        auto const type   = EthHeader::ethertype(frame);
        auto const packet = frame.subspan(EthHeader::size);
        if(type == EtherType::ipv6) {
            if(packet.size() < 24) { return false; }
            Ipv6Address const source{packet.subspan(8).template first<16>()};
            return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
        }
        std::size_t const at = type == EtherType::arp ? 14 : 12;
        if((type != EtherType::ipv4 && type != EtherType::arp) || packet.size() < at + 4) {
            return false;
        }
        Ipv4Address const source{packet.subspan(at).template first<4>()};
        return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
    }

    // An address was taken from us - its lifetime over, refused, withdrawn or replaced by the server, somebody else's,
    // the link lost: what waits for the link with it as its sender is dropped and counted, as what waits for a
    // neighbour is (NeighborCache::dropFromGoneSource). RFC 2131 section 4.4.5: "MUST immediately stop any other
    // network processing"; RFC 4862 section 5.5.4. An answer would go to whoever has the address now, and an ARP
    // packet claims it. Not where the application gives one up (removeV6Address, a client's restart()): the address is
    // still ours when those frames were staged, they leave in front of a RELEASE, and a goodbye or a FIN is among them.
    [[NET_COLD]] void dropStagedFromGoneSource() {
        if(staging == nullptr) { return; }
        stats.stagedSourceGone += static_cast<std::uint32_t>(
          staging->drop([this](std::span<std::byte const> frame) { return sourceGone(frame); }));
    }

    // Whether the staged frame of that number (newestStaged) went to the link: before, nobody has heard of it.
    [[nodiscard]] bool stagedHasLeft(std::uint32_t number) const {
        return staging == nullptr || staging->hasLeft(number);
    }

    // A frame went to the driver since the silent-link watch last looked (LinkSilence.hpp, NetStack::serviceSlow).
    bool sentSinceLook{false};

    // Zero-copy send: ownership of the frame moves into the driver.
    [[NET_HOT]] bool sendPacket(Packet<Traits>&& frame) {
        bool const ok = packetSink(std::move(frame));
        if(ok) { noteSent(); }
        return ok;
    }

    [[gnu::always_inline]] void noteSent() {
        ++stats.framesSent;
        if constexpr(Traits::linkSilence.count() != 0) { sentSinceLook = true; }
    }

    // For layers that build frames in scratch buffers: one copy into a pool
    // packet, then the zero-copy path.
    bool sendFrame(std::span<std::byte const> frame) {
        if(!packetSink || pool == nullptr) { return false; }
        auto pkt = pool->allocate(frame.size());
        if(!pkt) {
            ++stats.packetPoolExhausted;
            return false;
        }
        std::ranges::copy(frame, pkt.data().begin());
        bool const ok = packetSink(std::move(pkt));
        if(ok) { noteSent(); }
        return ok;
    }

    [[nodiscard]] [[NET_HOT]] bool hasIp() const { return !ip.isUnspecified(); }

    // Was this datagram addressed to US specifically, rather than to a
    // broadcast or multicast group we happen to accept?
    //
    // `isForUs` deliberately accepts 255.255.255.255, the directed subnet
    // broadcast, 224.0.0.1 and joined groups, because ARP, DHCP, IGMP, mDNS
    // and NDP all need them. Connection-oriented and reply-generating
    // protocols must NOT: RFC 1122 section 4.2.3.10 requires TCP to discard
    // broadcast/multicast segments, and answering them turns one packet into
    // one reply from every device on the segment.
    [[nodiscard]] bool isOurUnicast(IpAddr dst) const {
        if(dst.isV4()) { return hasIp() && dst.v4() == ip; }
        if(dst.v6().isMulticast()) { return false; }
        // EVERY autoconfigured address, not just the preferred one. A
        // deprecated address is still ours and must still answer - that is the
        // whole point of deprecation, and dropping traffic to it would break
        // exactly the connections a renumbering is trying to keep alive.
        // Not ::, which `v6LinkLocal` is while the link-local address is under test (Ipv6Layer::isForUs).
        return (dst.v6() == v6LinkLocal && hasV6()) || ownsV6(dst.v6()) || ownsDhcpV6(dst.v6());
    }

    [[nodiscard]] [[NET_HOT]] bool hasV6() const { return !v6LinkLocal.isUnspecified(); }

    // Pick the source address to use when talking to `dst`. Prefer a DHCPv6
    // lease, then a SLAAC global, falling back to the link-local.
    //
    // Among the SLAAC addresses, prefer one in the SAME prefix as the
    // destination before falling back to the best global. RFC 6724 rule 8
    // (longest matching prefix), and on this stack it is what makes a
    // renumbering work: a peer still talking to us on the old prefix gets
    // answered from the old address, which is the one it has a connection to,
    // while new conversations start on the new one.
    [[nodiscard]] IpAddr sourceFor(IpAddr dst) const {
        if(dst.isV4()) { return IpAddr{ip}; }
        if(dst.v6().isLinkLocal() || dst.v6().isMulticast()) { return IpAddr{v6LinkLocal}; }
        if(v6HasDhcp && !v6DhcpTentative) { return IpAddr{v6Dhcp}; }
        if(auto const matching = v6SourceInPrefixOf(dst.v6()); !matching.isUnspecified()) {
            return IpAddr{matching};
        }
        if(auto const best = v6Global(); !best.isUnspecified()) { return IpAddr{best}; }
        return IpAddr{v6LinkLocal};
    }

    // Has the host an address to send to `dst` from? Not over IPv4 before the first lease or after one ended, not
    // over IPv6 for the destination's scope while the link-local address is under test: what an OPEN asks first
    // (Tcp::connect; TcpClient names the refusal noAddress).
    [[nodiscard]] bool hasSourceFor(IpAddr dst) const {
        IpAddr const local = sourceFor(dst);
        return local.isV4() ? !local.v4().isUnspecified() : !local.v6().isUnspecified();
    }

    // The source a packet to `remote` carries when it is to leave from `local`: the address a connection has, or
    // the address a request was sent to - RFC 1122 section 3.3.4.2 (1), "If the datagram is sent in response to
    // a received datagram, the source address for the response SHOULD be the specific-destination address of
    // the request". `local` itself where that names one address of ours: a unicast IPv6 address. Source
    // selection otherwise - over IPv4 the host has one address, and the layer writes it whatever it is asked; a
    // request sent to a group has no address of ours in it; an unset address asks for the choice.
    [[nodiscard]] IpAddr sourceFrom(IpAddr local,
                                    IpAddr remote) const {
        if(remote.isV4() || !local.isV6() || local.v6().isUnspecified() || local.v6().isMulticast())
        {
            return sourceFor(remote);
        }
        return local;
    }

    // A usable address sharing `dst`'s /64, preferring a non-deprecated one.
    [[nodiscard]] Ipv6Address v6SourceInPrefixOf(Ipv6Address dst) const {
        return bestAddress([&](Ipv6AddressEntry const& entry) {
            return !entry.prefix.isUnspecified() && dst.sharesPrefix64(entry.prefix);
        });
    }

private:
    // Is `address` held in the given DAD state? ownsV6 and isTentativeV6
    // are this one scan; RFC 4862 section 5.4 is why the two answers must
    // never overlap - an address is ours OR under DAD, not both.
    [[nodiscard]] bool holdsV6(Ipv6Address address,
                               bool        tentative) const {
        return std::ranges::any_of(v6Addresses, [&](Ipv6AddressEntry const& entry) {
            return entry.inUse && entry.tentative == tentative && entry.address == address;
        });
    }

    // The RFC 4862 selection rule, in one place: among the in-use,
    // non-tentative entries `accept` admits, a preferred (non-deprecated)
    // address wins outright and a deprecated one is kept as the fallback -
    // deprecated beats nothing.
    [[nodiscard]] Ipv6Address bestAddress(auto&& accept) const {
        Ipv6Address fallback{};
        for(auto const& entry : v6Addresses) {
            if(!entry.inUse || entry.tentative || !accept(entry)) { continue; }
            if(!entry.deprecated) { return entry.address; }
            fallback = entry.address;
        }
        return fallback;
    }
};

}   // namespace Kvasir::Net

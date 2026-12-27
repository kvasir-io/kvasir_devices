#pragma once
// IPv6 Stateless Address Autoconfiguration (RFC 4862). Derives the link-local
// address from the MAC immediately, solicits a router, and builds global
// addresses from the prefixes it advertises - with their lifetimes.
//
// LIFETIMES ARE THE POINT. This component used to latch the first prefix it saw
// and ignore every advertisement afterwards, which meant an address that never
// expired: if the router withdrew the prefix or the network renumbered, the
// device kept an address nobody routed and went on sourcing packets from it,
// looking healthy on the wire and being unreachable. What follows is section
// 5.5.3 of RFC 4862 implemented rather than summarised.
//
// The three states an address moves through, and why each exists:
//
//   TENTATIVE   Duplicate Address Detection has not finished. Not a source, not
//               answered on (section 5.4) - two hosts that both kept an address
//               they had just proved was duplicated would both be broken.
//   PREFERRED   Normal. Used for anything.
//   DEPRECATED  Past its preferred lifetime, before its valid lifetime. Still
//               ours and still answered on, but not chosen as the source for a
//               NEW conversation (section 1). This is what makes a renumbering
//               non-disruptive: existing connections finish on the old address
//               while new ones start on the new one.
//
// Then the valid lifetime expires and the address is gone.
//
// THE TWO-HOUR RULE (section 5.5.3 e). Refreshing an address does NOT simply
// take the advertised valid lifetime. If the remaining lifetime is two hours or
// less, a *reduction* is ignored. That looks arbitrary until you notice what it
// prevents: without it, one forged advertisement carrying a zero valid lifetime
// deletes every address on the link, and every host has to reconfigure from
// scratch. An attacker can shorten a lifetime to two hours and no further. This
// is also why "advertise lifetime 0 to withdraw a prefix" does not work and
// must not be tested for - the specification deliberately refuses it.

#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Ipv6.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/LeaseTimers.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <chrono>
#include <cstdint>
#include <functional>

namespace Kvasir::Net {

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct Slaac {
    using time_point = typename Clock::time_point;
    using Host       = HostContext<Traits>;

    // RFC 4862 section 5.5.3 (e): the floor a reduction cannot go below.
    static constexpr std::chrono::hours twoHours{2};

    // RFC 4862: 0xffffffff seconds means "for ever" rather than 136 years.
    static constexpr Seconds32 forever = Seconds32::max();

    // `dadLl` is the boot-time probe for the link-local address, which is the
    // one address nothing can proceed without. Global addresses are probed
    // individually in the table, so they need no state of their own here.
    enum class State { start, dadLl, soliciting, configured, linkLocalOnly };

    State        state{State::start};
    time_point   nextAt{};
    std::uint8_t rsCount{0};
    std::uint8_t linkLocalProbesLeft{0};

    Ipv6Address tentative{};   // the link-local address being probed at boot
    time_point  linkLocalDadUntil{};
    bool        conflict{false};

    Slaac(HostContext<Traits>& host,
          NdpResolver<Clock,
                      Traits>& n)
      : host_{host}
      , ndp_{n} {}

    [[nodiscard]] bool ready() const {
        return state == State::configured || state == State::linkLocalOnly;
    }

    [[nodiscard]] bool hasGlobal() const { return host().v6HasGlobal(); }

    // The ICMPv6 handler asks whether an address is one we are probing, and
    // reports a duplicate it saw (a defending NA, or a competing DAD NS from ::).
    [[nodiscard]] bool isTentative(Ipv6Address address) const {
        if(address.isUnspecified()) { return false; }
        if(state == State::dadLl && address == tentative) { return true; }
        return host().isTentativeV6(address);
    }

    // A duplicate was seen. Which address it was for matters now that several
    // can be tentative at once: the link-local one costs IPv6 (stayOff), a
    // global one only that prefix.
    void noteConflict(Ipv6Address address) {
        if(state == State::dadLl && address == tentative) {
            conflict = true;
            return;
        }
        // The address a DHCPv6 server assigned, while it is tested: its client declines it (Dhcpv6.hpp).
        if(host().v6HasDhcp && host().v6DhcpTentative && address == host().v6Dhcp) {
            NET_LOG_W("dhcpv6: DAD conflict on {} - it will be declined", address);
            host().v6DhcpConflict = true;
            return;
        }
        for(auto& entry : host().v6Addresses) {
            if(entry.inUse && entry.tentative && entry.address == address) {
                NET_LOG_W("SLAAC: DAD conflict on {} - dropping it", address);
                host().v6DadConflict = true;
                host().noteDadFailed(address);
                forgetFailedAt_ = time_point{};
                entry           = typename Host::Ipv6AddressEntry{};
            }
        }
    }

    // A Router Advertisement that carried no usable Prefix Information: it
    // still names (or withdraws) a default router. This used to be dropped
    // with the prefix it did not have.
    void onRouterOnly(Ipv6Address router,
                      Seconds32   routerLifetime,
                      time_point  now) {
        if(state != State::soliciting && state != State::linkLocalOnly
           && state != State::configured)
        {
            return;
        }
        updateDefaultRouter(router, routerLifetime, now);
    }

    // A Router Advertisement's Prefix Information option, already screened by
    // the ICMPv6 layer (autonomous flag set, not link-local, not multicast,
    // preferred <= valid).
    //
    // Accepted in EVERY state that has a link-local address, which is the
    // change that makes renumbering work: this used to return early unless the
    // device was still looking for its first router.
    void onRouterAdvert(PrefixAdvertisement const& advertisement,
                        time_point                 now) {
        if(state != State::soliciting && state != State::linkLocalOnly
           && state != State::configured)
        {
            return;
        }

        updateDefaultRouter(advertisement.router, advertisement.routerLifetime, now);

        auto const validUntil     = deadline(now, advertisement.validLifetime);
        auto const preferredUntil = deadline(now, advertisement.preferredLifetime);

        // RFC 4861 section 6.3.4: the L flag adds the prefix to the Prefix
        // List for its valid lifetime; a lifetime of zero removes it. This is
        // independent of whether an address is configured from it.
        if(advertisement.onLink) {
            if(advertisement.validLifetime == Seconds32{0}) {
                host().removeOnlinkPrefix(advertisement.prefix);
            } else if(!host().addOnlinkPrefix(advertisement.prefix, validUntil)) {
                ++host().stats.slaacNoRoom;
                NET_LOG_W("SLAAC: no room for on-link prefix {}", advertisement.prefix);
            }
        }
        // RFC 4862 section 5.5.3 (a). A zero valid lifetime is NOT screened here: (d) forms no address from it
        // (below), but (e) applies to an address already formed from the prefix whatever the lifetime - a router
        // withdrawing its prefix (valid 0, preferred 0) deprecates the address, and the two-hour rule keeps it.
        if(!advertisement.autonomous) { return; }

        auto const address = addressFromPrefix(advertisement.prefix, host().v6LinkLocal);
        if(host().dadFailedBefore(address)) { return; }   // RFC 4862 section 5.4.5

        if(auto* existing = find(address); existing != nullptr) {
            refresh(*existing, validUntil, preferredUntil, now);
            return;
        }

        // RFC 4862 section 5.5.3 (d): a new address is only worth creating if
        // the prefix is still valid - not from a zero valid lifetime, nor from
        // one that has already elapsed by the time we get here.
        if(validUntil != Host::infiniteLifetime && validUntil <= hostTime(now)) { return; }

        if(!host().setV6Address(address, advertisement.prefix, validUntil, preferredUntil, true)) {
            ++host().stats.slaacNoRoom;
            NET_LOG_W("SLAAC: no room for {} - Traits::slaacAddresses is {}",
                      address,
                      Traits::slaacAddresses);
            return;
        }
        // Group first, probe second (RFC 4862 section 5.4.2) - as for the
        // link-local. The report used to go out only once DAD had passed.
        ndp().sendMldReport(address.solicitedNode());
        if(auto* fresh = find(address)) {
            fresh->probesLeft = Traits::dadTransmits;
            fresh->dadUntil   = hostTime(now);
            (void)probed(*fresh, now);
            if(Traits::dadTransmits != 0 && fresh->probesLeft == Traits::dadTransmits) {
                ++host().stats.addressProbesRefused;
            }
        }
        NET_LOG_D("SLAAC: new address {} tentative, valid {} preferred {}",
                  address,
                  advertisement.validLifetime,
                  advertisement.preferredLifetime);
        if(state == State::soliciting || state == State::linkLocalOnly) {
            state = State::configured;
        }
    }

    // Back to the beginning, for a link that went down: RFC 4862 section
    // 5.4 runs Duplicate Address Detection when an interface is (re)enabled,
    // and every prefix, router and address learned on the old segment is
    // gone with it. The caller clears the host's address table; this clears
    // what the state machine remembers and re-probes the link-local.
    // A Recursive DNS Server option of a router advertisement (RFC 8106 section 5.1): `server` "MAY be used for
    // name resolution" for `lifetime` from now; "a value of all one bits (0xffffffff) represents infinity. A
    // value of zero means that the RDNSS addresses MUST no longer be used." Not while a DHCPv6 server's answer
    // is held (section 5.3.1: it "takes precedence").
    void onRecursiveDnsServer(Ipv6Address server,
                              Seconds32   lifetime,
                              time_point  now) {
        if(server.isUnspecified() || server.isMulticast()) { return; }
        if(host().v6DnsFromDhcp && !host().v6DnsServer.isUnspecified()) { return; }
        if(lifetime == Seconds32{0}) {
            if(host().v6DnsServer == server) { host().clearV6DnsServer(); }
            return;
        }
        host().v6DnsServer = server;
        host().v6DnsUntil  = deadline(now, lifetime);
    }

    // The MTU option of a router advertisement. RFC 4861 section 6.3.4: "hosts SHOULD copy the option's value
    // into LinkMTU so long as the value is greater than or equal to the minimum link MTU [IPv6] and does not
    // exceed the maximum LinkMTU value specified in the link-type-specific document" - 1280 (RFC 8200 section
    // 5), and what this link's frames hold. A value outside that changes nothing.
    void onLinkMtu(std::uint32_t mtu) {
        if(mtu < 1280 || mtu > Traits::ipMtu) { return; }
        host().v6LinkMtu = static_cast<std::uint16_t>(mtu);
    }

    void restart() {
        state                       = State::start;
        nextAt                      = time_point{};
        rsCount                     = 0;
        tentative                   = Ipv6Address{};
        linkLocalDadUntil           = time_point{};
        conflict                    = false;
        host().v6LinkLocal          = Ipv6Address{};
        host().v6LinkLocalTentative = Ipv6Address{};
        host().v6Router             = Ipv6Address{};
        host().v6RouterUntil        = HostTime<>{};
        host().v6Prefix             = Ipv6Address{};
        // The resolver of this link too, whoever named it: on the next one it is somebody else, or nobody.
        host().clearV6DnsServer();
        host().v6LinkMtu = 0;   // and what its routers said the link carries
        host().forgetDadFailed();
        forgetFailedAt_ = time_point{};
        host().clearOnlinkPrefixes();
    }

    void service(time_point now) {
        switch(state) {
        case State::start:
            // RFC 4862 section 5.4.2: the first message on a link that came up, the group's report included, is
            // delayed "by a random delay between 0 and MAX_RTR_SOLICITATION_DELAY" (1 s). Sent at once it is lost
            // where the far end sees the link up after us, and nobody was asked. Without a test there is no message.
            if(Traits::dadTransmits != 0) {
                if(nextAt == time_point{}) {
                    nextAt = now + firstQuestion(keyedDraw(host().secret, now, 0x4862'0542ULL));
                }
                if(now < nextAt) { break; }
            }
            beginLinkLocalDad(linkLocalFromMac(host().mac), now);
            break;

        case State::dadLl:
            if(linkLocalProbed(now) && now >= linkLocalDadUntil) {
                if(conflict) {
                    stayOff(now);
                    break;
                }
                host().v6LinkLocal          = tentative;   // commit
                host().v6LinkLocalTentative = Ipv6Address{};
                // RFC 3590 section 4: "Once a valid link-local address is
                // available, a node SHOULD generate new MLD Report messages
                // for all multicast addresses joined on the interface." The
                // solicited-node group was reported from :: when DAD began,
                // which a snooping switch may ignore, and a group joined
                // before now (mDNS's ff02::fb at boot) not at all. No report
                // for ff02::1 (RFC 2710 section 5).
                ndp().sendMldReports();
                NET_LOG_D("SLAAC: link-local DAD ok");
                nextAt  = now;
                rsCount = 0;
                state   = State::soliciting;
            }
            break;

        case State::soliciting:
            if(now >= nextAt) {
                if(rsCount >= Traits::slaacRsRetries) {
                    state = State::linkLocalOnly;
                    break;
                }
                if(!ndp().sendRs()) { break; }   // not sent: the next pass
                ++rsCount;
                nextAt = now + Traits::slaacRsRetry;
            }
            break;

        case State::configured:
        case State::linkLocalOnly: break;
        }

        // Independent of the state machine, because addresses acquire and lose
        // their status on their own timers once they exist.
        ageAddresses(now);
        forgetFailed(now);
        expireDefaultRouter(now);
        expireRecursiveDnsServer(now);
        settleState();
    }

private:
    std::reference_wrapper<HostContext<Traits>>        host_;
    std::reference_wrapper<NdpResolver<Clock, Traits>> ndp_;
    time_point                                         forgetFailedAt_{};

    [[nodiscard]] HostContext<Traits>& host() const { return host_.get(); }

    [[nodiscard]] NdpResolver<Clock,
                              Traits>&
    ndp() const {
        return ndp_.get();
    }

    static HostTime<> deadline(time_point now,
                               Seconds32  lifetime) {
        if(lifetime == forever) { return Host::infiniteLifetime; }
        return hostTime(now) + lifetime;
    }

    typename Host::Ipv6AddressEntry* find(Ipv6Address address) {
        for(auto& entry : host().v6Addresses) {
            if(entry.inUse && entry.address == address) { return &entry; }
        }
        return nullptr;
    }

    // RFC 4862 section 5.5.3 (e), in full.
    //
    // The preferred lifetime is simply taken - there is no rule protecting it,
    // because deprecating an address costs nothing that cannot be undone by the
    // next advertisement. The VALID lifetime is what an attacker would attack,
    // so a reduction below two hours is refused - an infinite one included: its
    // RemainingLifetime is more than two hours, so (e)3 cuts it to two hours.
    void refresh(typename Host::Ipv6AddressEntry& entry,
                 HostTime<>                       validUntil,
                 HostTime<>                       preferredUntil,
                 time_point                       now) {
        entry.preferredUntil = preferredUntil;

        HostTime<> const at = hostTime(now);
        auto const       remaining
          = entry.validUntil > at ? entry.validUntil - at : HostTimeline::duration{0};

        // (e)1: growing it, or setting it beyond two hours, is always allowed.
        if(validUntil == Host::infiniteLifetime || validUntil > at + twoHours
           || validUntil > entry.validUntil)
        {
            entry.validUntil = validUntil;
            return;
        }
        // (e)2: inside the last two hours, a reduction is ignored outright.
        if(remaining <= twoHours) { return; }
        // (e)3: otherwise the most it may be cut to is two hours.
        entry.validUntil = at + twoHours;
    }

    void ageAddresses(time_point now) {
        HostTime<> const at = hostTime(now);
        host().ageOnlinkPrefixes(at);
        for(auto& entry : host().v6Addresses) {
            if(!entry.inUse) { continue; }

            // One still tentative too: its probes may find no room for as long as it is valid.
            if(entry.validUntil != Host::infiniteLifetime && at >= entry.validUntil) {
                NET_LOG_D("SLAAC: {} expired", entry.address);
                host().dropV6Address(entry);
                host().dropStagedFromGoneSource();
                continue;
            }

            if(entry.tentative) {
                if(!probed(entry, now) || at < entry.dadUntil) { continue; }
                entry.tentative = false;
                NET_LOG_D("SLAAC: {} passed DAD", entry.address);
            }

            bool const deprecated
              = entry.preferredUntil != Host::infiniteLifetime && at >= entry.preferredUntil;
            if(deprecated && !entry.deprecated) {
                NET_LOG_D("SLAAC: {} deprecated - still answered, no longer preferred",
                          entry.address);
            }
            entry.deprecated = deprecated;
        }
    }

    // RFC 4861 section 4.2 / 6.3.4: Router Lifetime zero means the sender is
    // not a default router. It may still be advertising prefixes - being an
    // on-link prefix source and being a router are different jobs.
    void updateDefaultRouter(Ipv6Address router,
                             Seconds32   lifetime,
                             time_point  now) {
        if(lifetime == Seconds32{0}) {
            if(host().v6Router == router) {
                host().v6Router      = Ipv6Address{};
                host().v6RouterUntil = HostTime<>{};
            }
            return;
        }
        host().v6Router      = router;
        host().v6RouterUntil = deadline(now, lifetime);
    }

    void expireRecursiveDnsServer(time_point now) {
        if(host().v6DnsServer.isUnspecified() || host().v6DnsFromDhcp) { return; }
        // (`infiniteLifetime` is the largest value there is: "for ever" needs no case of its own.)
        if(hostTime(now) < host().v6DnsUntil) { return; }
        NET_LOG_D("SLAAC: the resolver {} of a router advertisement has run out",
                  host().v6DnsServer);
        host().clearV6DnsServer();
    }

    // A global address another node had is formed and tested again from the next advertisement after Traits::dadRetry:
    // remembered for good, it was not used again on a link that stayed up, whoever had left.
    void forgetFailed(time_point now) {
        // The ring's first place is taken first.
        if(host().v6DadFailed.front().isUnspecified()) { return; }
        if(forgetFailedAt_ == time_point{}) {
            forgetFailedAt_ = now + Traits::dadRetry;
        } else if(now >= forgetFailedAt_) {
            host().forgetDadFailed();
        }
    }

    void expireDefaultRouter(time_point now) {
        if(host().v6Router.isUnspecified()) { return; }
        if(host().v6RouterUntil == Host::infiniteLifetime) { return; }
        if(hostTime(now) < host().v6RouterUntil) { return; }
        NET_LOG_D("SLAAC: default router {} expired", host().v6Router);
        host().v6Router      = Ipv6Address{};
        host().v6RouterUntil = HostTime<>{};
    }

    // Keep the reported state honest about what the device actually has.
    //
    // `configured` means "there is a usable global address". When the last one
    // goes - a DAD conflict, or a valid lifetime that ran out - the device is
    // back to link-local only, and everything that watches this (the status
    // LED, AddressWatch, the admin port) has to see that. The state stays in
    // the set that accepts advertisements either way, so a later prefix is
    // still picked up; this only affects what the device SAYS about itself.
    void settleState() {
        if(state != State::configured && state != State::linkLocalOnly) { return; }

        bool any = false;
        for(auto const& entry : host().v6Addresses) {
            if(entry.inUse) { any = true; }
        }
        state = any ? State::configured : State::linkLocalOnly;
    }

    // Another node has our link-local address. RFC 4862 section 5.4.5: a duplicate "MUST NOT be assigned to an
    // interface", and for one "formed from an interface identifier based on the hardware address ... IP operation on
    // the interface SHOULD be disabled" - IP "means "IPv6""; IPv4 goes on. Without the address nothing of IPv6 is
    // sent, and no advertisement forms another from the same identifier: the state is `start` again. Its way out is
    // the whole test once more, later (Traits::dadRetry). Section 5.4 leaves the way out to a person, who assigns
    // another identifier; it asks for a test "prior to assigning" and forbids no second one. Off for good, a node
    // whose double had left, or whose own probe a looped wire had brought back, would wait for that person (RFC 7527
    // section 2: "IPv6 will remain in DAD-failed state until manual intervention").
    [[NET_COLD]] void stayOff(time_point now) {
        NET_LOG_W("SLAAC: {} is another node's too - no IPv6 until a test finds it free",
                  tentative);
        host().v6DadConflict        = true;
        host().v6LinkLocal          = Ipv6Address{};
        host().v6LinkLocalTentative = Ipv6Address{};
        tentative                   = Ipv6Address{};
        state                       = State::start;

        constexpr std::chrono::milliseconds retry{Traits::dadRetry};
        auto const                          draw = keyedDraw(host().secret, now, 0x4862'0545ULL);
        nextAt = now + retry
               + std::chrono::milliseconds{static_cast<std::int64_t>(
                 draw % (static_cast<std::uint64_t>(retry.count()) + 1U))};
    }

    void beginLinkLocalDad(Ipv6Address addr,
                           time_point  now) {
        tentative = addr;
        conflict  = false;
        // RFC 4862 section 5.4.2: join the solicited-node group BEFORE the
        // probe goes out, so a competing probe - or a defender's answer - can
        // be received at all. The host's tentative slot is what makes the
        // group listened on; the report tells a snooping switch.
        host().v6LinkLocalTentative = addr;
        if(Traits::dadTransmits != 0) { ndp().sendMldReport(addr.solicitedNode()); }
        // RFC 4862 section 5.1: DupAddrDetectTransmits probes, and zero means
        // do not perform DAD at all - a legitimate choice on a link where the
        // address cannot collide, and the only way to bring IPv6 up without
        // paying dadWait at boot.
        linkLocalProbesLeft = Traits::dadTransmits;
        linkLocalDadUntil   = now;
        state               = State::dadLl;
        (void)linkLocalProbed(now);
        if(Traits::dadTransmits != 0 && linkLocalProbesLeft == Traits::dadTransmits) {
            ++host().stats.addressProbesRefused;
        }
    }

    // Whether every probe of an address's test has left; sends those that have not.
    [[nodiscard]] bool linkLocalProbed(time_point now) {
        return ndp().sendDadProbes(tentative,
                                   linkLocalProbesLeft,
                                   linkLocalDadUntil,
                                   now >= linkLocalDadUntil,
                                   now + Traits::dadWait);
    }

    [[nodiscard]] bool probed(typename Host::Ipv6AddressEntry& entry,
                              time_point                       now) {
        return ndp().sendDadProbes(entry.address,
                                   entry.probesLeft,
                                   entry.dadUntil,
                                   hostTime(now) >= entry.dadUntil,
                                   hostTime(now + Traits::dadWait));
    }
};

}   // namespace Kvasir::Net

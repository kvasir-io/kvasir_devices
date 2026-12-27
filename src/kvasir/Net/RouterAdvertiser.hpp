#pragma once
// ICMPv6 Router Advertisement sender (RFC 4861 §4.2) - the piece that makes a
// device a *router* in IPv6 terms. When acting as an access point (or as the
// network master on a wired segment) the periodic RAs tell stations:
//   - the on-link /64 prefix, with the Autonomous flag so they SLAAC
//     themselves an address from it,
//   - the Managed/Other flags so they additionally consult the DHCPv6 server
//     (pair with Kvasir::Net::Dhcpv6Server) for an address and/or other options,
//   - our link-local address as their default router.
//
// Advertisements go to ff02::1 on a configurable interval and immediately in
// response to a Router Solicitation (dispatched by icmpv6OnReceive).

#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Ethernet.hpp"
#include "kvasir/Net/FrameBuilder.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Ipv6.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ranges>
#include <span>

namespace Kvasir::Net {

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct RouterAdvertiser {
    using time_point = typename Clock::time_point;

    struct Config {
        Ipv6Address               prefix{};           // on-link /64
        bool                      autonomous{true};   // stations SLAAC from the prefix
        bool                      managed{false};     // addresses also via DHCPv6
        bool                      other{false};       // other config via DHCPv6
        std::chrono::seconds      routerLifetime{1800};
        std::chrono::seconds      prefixValid{2 * 60 * 60};
        std::chrono::seconds      prefixPreferred{30 * 60};
        std::chrono::milliseconds interval{15'000};
    };

    HostContext<Traits>& host;

    explicit RouterAdvertiser(HostContext<Traits>& h) : host{h} {}

    Config     cfg{};
    bool       running{false};
    time_point nextAt{};
    time_point lastAt{};
    bool       hasAdvertised{false};

    void start(Config c) {
        cfg     = c;
        running = true;
        nextAt  = {};   // first advertisement on the next service()
        // A router must receive on the all-routers group: that is where
        // stations send their Router Solicitations.
        host.v6Groups.join(allRoutersMulticast);

        // And it is on-link for the prefix it advertises.
        //
        // Written to `v6AdvertisedPrefix`, which belongs to this component
        // alone. It used to be written to `host.v6Prefix` - the field SLAAC
        // fills in from a RECEIVED advertisement - and the two then fought:
        // measured on hardware, starting the advertiser on a device that had
        // already autoconfigured replaced the SLAAC prefix with this one and
        // `stop()` never put it back, so for the rest of that boot the device's
        // own subnet was treated as off-link. `onLink()` now consults both.
        //
        // Setting it at all, rather than assuming "my own /64 is on-link"
        // everywhere, is deliberate: RFC 4943 removed exactly that assumption,
        // because a host holding an address in a prefix is NOT entitled to
        // conclude the prefix is on-link. A *router advertising* it with the
        // on-link flag is - that is what the flag means - so this is the one
        // place the conclusion is sound.
        //
        // Masked on `cfg` itself, not on a copy. The option we emit says
        // "prefix length 64" and then carries sixteen bytes; those were copied
        // from `cfg.prefix` whole while only the host field was masked. A
        // configuration with interface bits set therefore advertised a prefix
        // that disagreed with this router's own on-link table, and every
        // station SLAAC'd itself an address out of the unmasked one.
        for(std::size_t i = 8; i < cfg.prefix.bytes.size(); ++i) {
            cfg.prefix.bytes[i] = std::byte{0};
        }
        host.v6AdvertisedPrefix = cfg.prefix;
    }

    // Give the prefix back too. A device that has stopped being a router is not
    // on-link for a subnet it no longer serves, and leaving the claim behind is
    // how `stop()` used to leave the on-link table wrong until the next reboot.
    void stop() {
        running                 = false;
        host.v6AdvertisedPrefix = Ipv6Address{};
    }

    // RFC 4861 section 6.2.6, MIN_DELAY_BETWEEN_RAS. A solicited advertisement
    // may be sent no sooner than this after the previous one.
    static constexpr std::chrono::milliseconds minDelayBetweenAdvertisements{3000};

    void service(time_point now) {
        if(!running || !host.hasV6()) { return; }
        if(now >= nextAt) {
            advertise();
            lastAt        = now;
            hasAdvertised = true;
            nextAt        = now + cfg.interval;
        }
    }

    // A station asked (Router Solicitation): answer promptly, but no faster
    // than MIN_DELAY_BETWEEN_RAS.
    //
    // This used to be a bare `nextAt = now`, which made an unauthenticated
    // 70-byte solicitation - one any station may send as fast as it likes -
    // produce an advertisement to ff02::1, delivered to EVERY station on the
    // link. A hundred solicitations in a second produced a hundred and two
    // advertisements. That is the amplifier the ICMPv6 echo path already
    // budgets against, aimed at the whole network rather than one victim, and
    // the rate limit is in the specification precisely for it.
    void onRouterSolicit(time_point now) {
        if(!running) { return; }
        auto const earliest = hasAdvertised ? lastAt + minDelayBetweenAdvertisements : now;
        nextAt              = now > earliest ? now : earliest;
    }

private:
    void advertise() {
        // RA body: 16 bytes header, then SLLA (8) + Prefix Information (32).
        static constexpr std::size_t raLen = 16 + 8 + 32;

        constexpr std::size_t frameLen = EthHeader::size + Ipv6Header::size + raLen;
        FrameBuilder<Traits>  f{host, frameLen};
        if(!f) { return; }
        Ipv6Address const dst = allNodesMulticast;
        auto const        afterEthernet
          = EthHeader::write(f.bytes(), ipv6MulticastMac(dst), host.mac, EtherType::ipv6);
        auto const q = afterEthernet.subspan(Ipv6Header::size);
        q[0]         = static_cast<std::byte>(icmp6::routerAdvert);
        q[1]         = std::byte{0};              // code
        storeBigEndian<std::uint16_t>(q, 2, 0);   // checksum (below)
        q[4] = std::byte{64};                     // current hop limit
        q[5] = static_cast<std::byte>((cfg.managed ? 0x80 : 0) | (cfg.other ? 0x40 : 0));
        // The wire field is uint16 seconds (RFC 4861 section 4.2).
        storeBigEndian<std::uint16_t>(q, 6, static_cast<std::uint16_t>(cfg.routerLifetime.count()));
        storeBigEndian<std::uint32_t>(q, 8, 0);    // reachable time: unspecified
        storeBigEndian<std::uint32_t>(q, 12, 0);   // retrans timer: unspecified

        // Source Link-Layer Address option
        writeLinkLayerOption(q.subspan(16), icmp6::optSrcLinkAddr, host.mac);

        // Prefix Information option
        q[24] = static_cast<std::byte>(icmp6::optPrefixInfo);
        q[25] = std::byte{4};
        q[26] = std::byte{64};                                                // prefix length
        q[27] = static_cast<std::byte>(0x80 | (cfg.autonomous ? 0x40 : 0));   // L | A
        // Wire fields are uint32 seconds (RFC 4861 section 4.6.2).
        storeBigEndian<std::uint32_t>(q, 28, static_cast<std::uint32_t>(cfg.prefixValid.count()));
        storeBigEndian<std::uint32_t>(q,
                                      32,
                                      static_cast<std::uint32_t>(cfg.prefixPreferred.count()));
        storeBigEndian<std::uint32_t>(q, 36, 0);   // reserved
        std::ranges::copy(cfg.prefix.bytes, q.begin() + 40);

        // IPv6 header (hop limit 255, mandatory for NDP) + ICMPv6 checksum
        (void)Ipv6Header::write(afterEthernet,
                                host.v6LinkLocal,
                                dst,
                                icmpv6Protocol,
                                raLen,
                                icmpv6HopLimit);
        storeBigEndian<std::uint16_t>(q,
                                      2,
                                      l4ChecksumV6(host.v6LinkLocal,
                                                   dst,
                                                   icmpv6Protocol,
                                                   std::span<std::byte const>{q.first(raLen)}));

        (void)f.send(frameLen);
    }
};

}   // namespace Kvasir::Net

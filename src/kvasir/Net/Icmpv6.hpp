#pragma once
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Icmp.hpp"   // echoReplyPacket and onPathMtuReport, shared with the v4 receive path
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Ipv6.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tcp.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <ranges>
#include <span>

namespace Kvasir::Net {

// An ICMPv6 echo reply is the request with the type changed and the checksum
// redone over the pseudo-header. Both paths below - turning the received packet
// around, and copying a reassembled one - end in exactly this.
//
// Same shape, line for line, as makeEchoReply (Icmp.hpp): type, code,
// checksum cleared, checksum computed. Zeroing the code byte here matches the
// v4 responder and is byte-identical for every conforming request, because an
// echo request's code is 0 by RFC 4443 section 4.1 - see the comment on
// makeEchoReply for why the store is written out anyway.
inline void makeIcmp6EchoReply(std::span<std::byte> message,
                               Ipv6Address const&   source,
                               Ipv6Address const&   destination) {
    message[0] = static_cast<std::byte>(icmp6::echoReply);
    message[1] = std::byte{0};
    storeBigEndian<std::uint16_t>(message, 2, 0);
    storeBigEndian<std::uint16_t>(
      message,
      2,
      l4ChecksumV6(source, destination, icmpv6Protocol, std::span<std::byte const>{message}));
}

// The quote in an ICMPv6 error: the invoking packet's IPv6 header and what
// followed it (RFC 4443 section 3.2 quotes as much as fits the minimum MTU).
// The next header is whatever the packet carried first - TCP for a segment, the
// Fragment header (44) for a datagram this stack fragmented - which is all a
// path-MTU report needs: the path is the destination's, whatever the protocol.
[[nodiscard]] inline std::optional<QuotedDatagram<Ipv6Address>>
quotedIpv6(std::span<std::byte const> quote) {
    if(quote.size() < Ipv6Header::size) { return std::nullopt; }
    return QuotedDatagram<Ipv6Address>{.src       = Ipv6Header::src(quote),
                                       .dst       = Ipv6Header::dst(quote),
                                       .protocol  = Ipv6Header::nextHeader(quote),
                                       .transport = quote.subspan(Ipv6Header::size)};
}

// One Neighbor Discovery option (RFC 4861 section 4.6).
struct NdpOption {
    std::uint8_t               type{};
    std::span<std::byte const> value{};   // the option without its two header octets
};

// A forward range over the NDP options in an ICMPv6 message. Malformed input
// ends iteration; it never reads out of bounds. The same contract as TlvRange
// (Tlv.hpp) and deliberately not an instance of it:
//
// every TLV dialect there reports the length of the VALUE, while NDP's field
// counts the WHOLE option in eight-octet units. `readLength` would have to be
// `olen * 8 - HeaderSize`, and for `olen == 0` that subtraction underflows to a
// huge std::size_t - whereupon TlvRange's `rest.size() < HeaderSize + length`
// bound wraps back around, passes, and iteration walks off the buffer. So a
// zero length is rejected before any arithmetic happens. RFC 4861 section 4.6
// says an option length of zero is invalid and the message MUST be discarded:
// icmpv6OnReceive does so before it walks one (ndpOptionsFault).
class NdpOptionRange {
public:
    constexpr NdpOptionRange(std::span<std::byte const> message,
                             std::size_t                start)
      : options_{start < message.size() ? message.subspan(start) : std::span<std::byte const>{}} {}

    class Iterator {
    public:
        using iterator_category = std::input_iterator_tag;
        using value_type        = NdpOption;
        using difference_type   = std::ptrdiff_t;

        static constexpr std::size_t headerSize = 2;
        static constexpr std::size_t unit       = 8;   // the length field's granularity

        constexpr Iterator() = default;

        explicit constexpr Iterator(std::span<std::byte const> rest) : rest_{rest} { advance(); }

        constexpr NdpOption const& operator*() const { return current_; }

        constexpr NdpOption const* operator->() const { return &current_; }

        constexpr Iterator& operator++() {
            advance();
            return *this;
        }

        constexpr void operator++(int) { advance(); }

        constexpr bool operator==(std::default_sentinel_t) const { return done_; }

    private:
        constexpr void advance() {
            if(rest_.size() >= headerSize) {
                auto const type   = std::to_integer<std::uint8_t>(rest_[0]);
                auto const length = std::to_integer<std::size_t>(rest_[1]) * unit;
                // The length is a multiple of Unit, so the first test rejects
                // exactly the zero the header comment is about - and rejecting
                // it here is what makes `length - HeaderSize` a subtraction and
                // not an underflow.
                if(length >= headerSize && length <= rest_.size()) {
                    current_ = NdpOption{type, rest_.subspan(headerSize, length - headerSize)};
                    rest_    = rest_.subspan(length);
                    return;
                }
            }
            done_ = true;
        }

        std::span<std::byte const> rest_{};
        NdpOption                  current_{};
        bool                       done_{false};
    };

    [[nodiscard]] constexpr Iterator begin() const { return Iterator{options_}; }

    [[nodiscard]] constexpr std::default_sentinel_t end() const { return {}; }

private:
    std::span<std::byte const> options_;
};

// The link-layer address carried by the first option of `optionType`, if the
// sender sent one. Three NDP messages read exactly this and all three copied
// the six octets out by hand.
[[nodiscard]] inline std::optional<MacAddress> ndpLinkLayerAddress(std::span<std::byte const> msg,
                                                                   std::size_t                start,
                                                                   std::uint8_t optionType) {
    for(auto const option : NdpOptionRange{msg, start}) {
        if(option.type == optionType && option.value.size() >= 6) {
            return MacAddress{option.value.first<6>()};
        }
    }
    return std::nullopt;
}

// Does the solicitation carry `nonce` in a Nonce option (RFC 3971 section 5.3.2)?
[[nodiscard]] inline bool isDadProbeWith(std::span<std::byte const> msg,
                                         NdpNonce const&            nonce) {
    for(auto const option : NdpOptionRange{msg, 24}) {
        if(option.type == icmp6::optNonce && std::ranges::equal(option.value, nonce)) {
            return true;
        }
    }
    return false;
}

// Where the options of a Neighbor Discovery message of `type` begin: behind its fixed part (RFC 4861 sections 4.1
// to 4.5), or nothing for another type.
[[nodiscard]] constexpr std::optional<std::size_t> ndpOptionsStart(std::uint8_t type) {
    switch(type) {
    case icmp6::routerSolicit:   return 8;
    case icmp6::routerAdvert:    return 16;
    case icmp6::neighborSolicit:
    case icmp6::neighborAdvert:  return 24;
    case icmp6::redirect:        return 40;
    default:                     return std::nullopt;
    }
}

// Why a Neighbor Discovery message's options make it one to discard, walked from `start`, as Linux v6.12
// net/ipv6/ndisc.c ndisc_parse_options does (NULL for `l == 0`, for `opt_len < l` and for `opt_len <
// sizeof(struct nd_opt_hdr)`; each receiver drops the message on NULL):
//   * zeroLength: RFC 4861 section 4.6, "Nodes MUST silently discard an ND packet that contains an option with
//     length zero";
//   * pastTheEnd: an option whose length runs past the message's end, or a lone octet left behind the last option
//     (no room for an option's two header octets). RFC 4861 says nothing about it; Linux drops the message.
// NdpOptionRange ends its walk at either and gives what came before; this says whether there is one.
enum class NdpOptionsFault : std::uint8_t { none, zeroLength, pastTheEnd };

[[nodiscard]] constexpr NdpOptionsFault ndpOptionsFault(std::span<std::byte const> msg,
                                                        std::size_t                start) {
    std::span<std::byte const> rest
      = start < msg.size() ? msg.subspan(start) : std::span<std::byte const>{};
    while(!rest.empty()) {
        if(rest.size() < NdpOptionRange::Iterator::headerSize) {
            return NdpOptionsFault::pastTheEnd;
        }
        auto const length = std::to_integer<std::size_t>(rest[1]) * NdpOptionRange::Iterator::unit;
        if(length == 0) { return NdpOptionsFault::zeroLength; }
        if(length > rest.size()) { return NdpOptionsFault::pastTheEnd; }
        rest = rest.subspan(length);
    }
    return NdpOptionsFault::none;
}

// What icmpv6OnReceive asks of the SLAAC state machine: accept a screened
// Router Advertisement, and answer/record Duplicate Address Detection.
template<typename S, typename Clock>
concept SlaacLike = requires(S                          slaac,
                             Ipv6Address                address,
                             PrefixAdvertisement const& advertisement,
                             typename Clock::time_point now) {
    { slaac.isTentative(address) } -> std::convertible_to<bool>;
    { slaac.noteConflict(address) };
    { slaac.onRouterAdvert(advertisement, now) };
    { slaac.onRecursiveDnsServer(address, Seconds32{}, now) };
    { slaac.onLinkMtu(std::uint32_t{}) };
};

// What it asks of the router advertiser: be told a solicitation arrived.
template<typename A, typename Clock>
concept AdvertiserLike = requires(A advertiser, typename Clock::time_point now) {
    { advertiser.onRouterSolicit(now) };
};

// Process an inbound ICMPv6 message (echo + Neighbor Discovery). A neighbour's link-layer address is learned from
// the message's option alone, never from the frame's Ethernet source (RFC 4861 sections 6.2.6, 6.3.4, 7.2.3,
// 7.2.5). `slaac` receives Router Advertisements and the Duplicate Address Detection traffic; `advertiser` receives
// Router Solicitations. The two concepts above state exactly what each must expose.
template<ClockLike             Clock,
         NetTraitsLike         Traits,
         SlaacLike<Clock>      SlaacT,
         AdvertiserLike<Clock> AdvertiserT>
[[NET_COLD]] inline void icmpv6OnReceive(Ipv6Layer<Clock,
                                                   Traits>&         ipv6,
                                         NdpResolver<Clock,
                                                     Traits>&       ndp,
                                         SlaacT&                    slaac,
                                         AdvertiserT&               advertiser,
                                         Tcp<Clock,
                                             Traits>&               tcp,
                                         L4In const&                pkt,
                                         typename Clock::time_point now,
                                         Packet<Traits>*            owner = nullptr) {
    std::span<std::byte> const msg = pkt.payload;
    if(msg.size() < 4) {
        ++ipv6.host().stats.framesDroppedMalformed;
        return;
    }

    if(l4ChecksumV6(pkt.src.v6(),
                    pkt.dst.v6(),
                    icmpv6Protocol,
                    std::span<std::byte const>{msg.data(), msg.size()})
       != 0)
    {
        // Counted so that the v4 and v6 paths report the same event the same
        // way; this test was always here, the counter was not.
        ++ipv6.host().stats.framesDroppedChecksum;
        return;
    }
    ++ipv6.host().stats.icmpv6Received;

    HostContext<Traits> const& host = ipv6.host();
    std::uint8_t const         type = std::to_integer<std::uint8_t>(msg[0]);

    // Packet Too Big (RFC 8201). IPv6 routers never fragment, so this is the
    // *only* signal that the path cannot carry what we sent - ignoring it
    // black-holes every full-size segment while the handshake sails through,
    // and every UDP datagram past the narrow hop for good.
    if(type == icmp6::packetTooBig) {
        constexpr std::size_t quoteOffset = 8;   // ICMPv6 header + MTU word
        if(msg.size() < quoteOffset) { return; }
        auto const quoted = quotedIpv6(std::span<std::byte const>{msg}.subspan(quoteOffset));
        if(!quoted) { return; }
        // The quote must name a packet WE sent - its source one of our
        // addresses - and the report must have come to one of our unicast
        // addresses, not a group: the v4 path's two checks,
        // and RFC 8201 section 4's "validate the payload of ICMPv6 PTB messages
        // to ensure these are received in response to transmitted traffic".
        // Without them a report about somebody else's packet, or one sent to
        // the whole link, shrank our path toward its destination; now a forger
        // must at least name our address (and, for TCP, hit the window).
        if(!host.isOurUnicast(pkt.dst) || !host.isOurUnicast(IpAddr{quoted->src})) {
            ++ipv6.host().stats.icmpPathMtuIgnored;
            return;
        }
        // A 32-bit field at bytes 4..7 (RFC 4443 section 3.2), not v4's 16 bits
        // at 6..7. Nothing above 65535 is a reduction of anything we send.
        auto const mtu = static_cast<std::uint16_t>(
          std::min<std::uint32_t>(loadBigEndian<std::uint32_t>(msg, 4), 0xffffU));
        // Overhead a TCP segment carried: IPv6 header + TCP header.
        onPathMtuReport(ipv6, tcp, *quoted, mtu, Ipv6Header::size + 20, now);
        return;
    }

    // What ends an open that nobody will ever answer, under the same two checks.
    if(type == icmp6::destUnreachable
       && (std::to_integer<std::uint8_t>(msg[1]) == icmp6::administrativelyProhibited
           || std::to_integer<std::uint8_t>(msg[1]) == icmp6::portUnreachable))
    {
        constexpr std::size_t quoteOffset = 8;   // ICMPv6 header + unused word
        auto const quoted = msg.size() < quoteOffset
                            ? decltype(quotedIpv6(std::span<std::byte const>{msg})){}
                            : quotedIpv6(std::span<std::byte const>{msg}.subspan(quoteOffset));
        if(!quoted || !host.isOurUnicast(pkt.dst) || !host.isOurUnicast(IpAddr{quoted->src})) {
            ++ipv6.host().stats.icmpErrorsIgnored;
            return;
        }
        onHardErrorReport(ipv6, tcp, *quoted, now);
        return;
    }

    // RFC 4861 section 7.1.1 / 6.1.1: every Neighbor Discovery message must
    // have arrived with a hop limit of 255. Routers decrement, so a packet
    // that still reads 255 cannot have been forwarded - it is the only proof
    // available that the sender is really on our link. Without this check an
    // attacker anywhere on the internet can solicit us, advertise themselves
    // as a neighbour, or feed us router advertisements, because nothing else
    // in NDP is authenticated.
    bool const isNdp = type == icmp6::routerSolicit || type == icmp6::routerAdvert
                    || type == icmp6::neighborSolicit || type == icmp6::neighborAdvert
                    || type == icmp6::redirect;
    if(isNdp && pkt.hopLimit != 255) {
        ++ipv6.host().stats.ndHopLimitIgnored;
        return;
    }
    // RFC 6980 section 5: "Nodes MUST silently ignore" RS, RA, NS, NA and Redirect "if the packets carrying them
    // include an IPv6 Fragmentation Header" - no sender may fragment them, and the fragments are the way around
    // RA-Guard and the like. Silently on the wire; counted here.
    if(isNdp && pkt.fragmented) {
        ++ipv6.host().stats.ndFragmentedIgnored;
        return;
    }
    // RFC 4861 sections 6.1.1, 6.1.2, 7.1.1, 7.1.2 and 8.1, each: "ICMP Code is 0" - "backward-incompatible changes
    // may use different Code values". Linux v6.12 the same, after the hop limit (net/ipv6/ndisc.c, ndisc_rcv).
    if(isNdp && msg[1] != std::byte{0}) {
        ++ipv6.host().stats.ndCodeIgnored;
        return;
    }
    // Section 4.6: an option of length zero discards the whole message (every type's validity checks list it too:
    // "All included options have a length that is greater than zero"). One running past the message's end too,
    // as Linux v6.12 does (ndpOptionsFault): what the RFC leaves open is malformed here.
    if(isNdp) {
        auto const fault = ndpOptionsFault(msg, ndpOptionsStart(type).value_or(msg.size()));
        if(fault == NdpOptionsFault::zeroLength) {
            ++ipv6.host().stats.ndOptionZeroLength;
            return;
        }
        if(fault == NdpOptionsFault::pastTheEnd) {
            ++ipv6.host().stats.ndMalformed;
            return;
        }
    }

    switch(type) {
    case icmp6::mldQuery:
        // RFC 2710: a Multicast Listener Query asks who is still listening,
        // and an MLD-snooping switch drops any group nobody re-reports. The
        // v4 twin (Ipv4Router::onIgmp) has answered IGMP queries for a long
        // time; this side had NOTHING, so on a snooping network every v6
        // group - including the solicited-node groups NDP itself depends on -
        // aged out minutes after boot. Found on the radio: the wire of the
        // isolated test network has no snooping switch to show it.
        //
        // Re-reporting every joined group on any query (general or
        // group-specific) matches the v4 responder; the extra reports on a
        // specific query are valid and cost a frame each.
        if(pkt.hopLimit != 1) { return; }   // RFC 2710 section 4: link-local only
        if(msg.size() < 24) { return; }     // RFC 2710 section 3: 24 octets
        // One query draws one report per group - a small multiplier, from a
        // frame anyone on the link can send. Budgeted like every other
        // provoked reply.
        if(!ipv6.replyBudget.allow(now)) { return; }
        ndp.sendMldReports();
        break;

    case icmp6::echoRequest:
        {
            // Budgeted, and multicast echo doubly so.
            //
            // Unlike the v4 path - which refuses broadcast echo outright as
            // the smurf defence - this deliberately ANSWERS multicast echo,
            // and did so with no limit at all. One forged packet to ff02::1
            // with a spoofed source therefore made every device on the link
            // reply to the victim, at line rate: an amplifier whose gain is
            // the number of devices present. RFC 4443 section 2.4(f) asks for
            // this budget.
            Ipv6Address const rsrc
              = pkt.dst.v6().isMulticast() ? host.sourceFor(pkt.src).v6() : pkt.dst.v6();
            // Not from ::: its reply left TO :: through the router, and :: "must not be used as the destination
            // address of IPv6 packets" (RFC 4291 section 2.5.2) - a request to a group, the only one the IP layer
            // takes from there (Ipv6Layer::receive). And a reply that cannot leave - no source for a request to a
            // group while the link-local address is under test, no route - spends no token
            // (Ipv6Layer::canSendFrom). Both are an echo the stack did not answer.
            if(pkt.src.v6().isUnspecified() || !ipv6.canSendFrom(rsrc, pkt.src.v6())) {
                ++ipv6.host().stats.icmpv6EchoRepliesUnsent;
                return;
            }
            if(!ipv6.replyBudget.allow(now)) {
                ++ipv6.host().stats.icmpv6EchoRateLimited;
                return;
            }

            // Like ICMPv4: a reply is the request with the type changed and the
            // checksum recomputed, so the received packet is turned around
            // rather than copied into a datagram-sized stack buffer; only a
            // reassembled request is copied, into a pool packet. Both are
            // echoReplyPacket (Icmp.hpp), shared with the v4 responder so the
            // two cannot drift apart.
            Packet<Traits> reply = echoReplyPacket(ipv6.host(), owner, msg);
            if(!reply) { return; }
            makeIcmp6EchoReply(reply.data(), rsrc, pkt.src.v6());
            // Counted either way, as in Icmp.hpp.
            if(handedOn(ipv6.sendFrom(rsrc, pkt.src.v6(), icmpv6Protocol, std::move(reply), now))) {
                ++ipv6.host().stats.icmpv6EchoReplies;
            } else {
                ++ipv6.host().stats.icmpv6EchoRepliesUnsent;
            }
        }
        break;

    case icmp6::neighborSolicit:
        {
            if(msg.size() < 24) {
                ++ipv6.host().stats.ndMalformed;
                return;
            }
            Ipv6Address const target{std::span<std::byte const>{msg}.subspan(8).first<16>()};
            // Section 7.1.1: "Target Address is not a multicast address" - first, as Linux v6.12's ndisc_recv_ns.
            if(target.isMulticast()) {
                ++ipv6.host().stats.ndTargetMulticast;
                return;
            }

            Ipv6Address const srcaddr = pkt.src.v6();
            // Section 7.1.1 for a duplicate address probe (src ::): "the IP destination address is a solicited-node
            // multicast address" - the group of the address it tests is where every holder of it listens.
            if(srcaddr.isUnspecified() && !pkt.dst.v6().isSolicitedNodeMulticast()) {
                ++ipv6.host().stats.ndDadNotSolicitedNode;
                return;
            }
            std::optional<MacAddress> const smac
              = ndpLinkLayerAddress(std::span<std::byte const>{msg}, 24, icmp6::optSrcLinkAddr);
            // And "there is no source link-layer address option in the message": a sender without an address of its
            // own names no hardware address either. Both before the target is looked at, as Linux v6.12's
            // ndisc_recv_ns ("NS: bad DAD packet").
            if(srcaddr.isUnspecified() && smac) {
                ++ipv6.host().stats.ndDadWithSourceAddress;
                return;
            }
            // A DAD probe (src ::) for an address we're tentatively claiming
            // means someone else is configuring it too - report a conflict.
            if(srcaddr.isUnspecified() && slaac.isTentative(target)) {
                // WHICH address, because more than one can be tentative at
                // once now: a conflict on the link-local address costs IPv6
                // until a later test, one on a global address only that
                // prefix and must not take the others down with it.
                //
                // Not our own probe, come back over a loop: RFC 7527 section 4.2, "If a match is found, the node ...
                // MUST drop the received message".
                if(isDadProbeWith(std::span<std::byte const>{msg}, ndp.dadNonce(target))) {
                    ++ipv6.host().stats.ndDadOwnProbe;
                    return;
                }
                slaac.noteConflict(target);
                return;
            }

            // Any address we hold answers a Neighbor Solicitation for itself,
            // deprecated ones included - a peer still using the old prefix has
            // to be able to resolve us. And the one a DHCPv6 server assigned
            // (RFC 4861 section 7.2.3: "assigned to the receiving interface"):
            // it was not asked about here, and a neighbour that did not have
            // our hardware address yet could not reach us at it.
            bool const ours
              = !target.isUnspecified()
             && (target == host.v6LinkLocal || host.ownsV6(target) || host.ownsDhcpV6(target));
            // Section 7.2.3: a solicitation for any other target "MUST be silently discarded" - before anything is
            // learned from it. Linux v6.12 the same (ndisc_recv_ns, SKB_DROP_REASON_IPV6_NDISC_NS_OTHERHOST).
            if(!ours) {
                ++ipv6.host().stats.ndNsOtherHost;
                return;
            }
            // Section 7.2.3: the entry for the source is created or updated "If the Source Address is not the
            // unspecified address and ... the solicitation includes a Source Link-Layer Address option" - from the
            // option alone. The Ethernet source is not the sender's address: taken for it, one frame from any
            // station moved a neighbour's entry to itself. Linux v6.12 the same (ndisc_recv_ns hands neigh_update no
            // address; net/core/neighbour.c __neigh_update keeps the entry's).
            if(!srcaddr.isUnspecified()) {
                if(smac) {
                    ndp.onNeighbor(srcaddr, *smac, now);
                } else {
                    ++ipv6.host().stats.ndNsNoSourceAddress;
                }
            }
            // Not to a group hardware address the solicitation named as its own (learn refused and counted it): the
            // unicast answer would reach every station of the group.
            if(srcaddr.isUnspecified()) {
                // The unsolicited case answers to ff02::1 - every station on
                // the link - from one spoofable frame nobody authenticated.
                // Same budget as an echo reply, for the same reason.
                if(!ipv6.replyBudget.allow(now)) { return; }
                ndp.sendNa(target, allNodesMulticast, ipv6MulticastMac(allNodesMulticast), false);
            } else if(smac) {
                if(!isGroupMac(*smac)) { ndp.sendNa(target, srcaddr, *smac, true); }
            } else if(!pkt.dst.v6().isMulticast() || ndp.lookup(srcaddr)) {
                // Section 7.2.4 owes "a unicast advertisement to the source address of the solicitation" all the
                // same: to the cache's entry, or behind a resolution like any unicast frame (section 7.2.2) - for a
                // solicitation to us. One to a group without the option (section 4.3: it "MUST be included in
                // multicast solicitations") is answered only to a neighbour the cache holds: Linux v6.12's
                // ndisc_recv_ns creates no entry for it (__neigh_lookup, creat = 0) and answers only through one.
                ndp.sendNaResolved(target, srcaddr, now);
            }
        }
        break;

    case icmp6::neighborAdvert:
        {
            if(msg.size() < 24) {
                ++ipv6.host().stats.ndMalformed;
                return;
            }
            Ipv6Address const target{std::span<std::byte const>{msg}.subspan(8).first<16>()};
            // Section 7.1.2: "Target Address is not a multicast address" - first, as Linux v6.12's ndisc_recv_na.
            if(target.isMulticast()) {
                ++ipv6.host().stats.ndTargetMulticast;
                return;
            }
            // RFC 4861 section 4.4: Router, Solicited, Override.
            bool const solicitedFlag = (msg[4] & std::byte{0x40}) != std::byte{0};
            // Section 7.1.2: "A node MUST silently discard any received Neighbor Advertisement messages that do
            // not satisfy all of the following validity checks: ... If the IP Destination Address is a multicast
            // address the Solicited flag is zero." Before anything reads it - a defence of a tentative address
            // included, as Linux's ndisc_recv_na drops it first.
            if(solicitedFlag && pkt.dst.v6().isMulticast()) {
                ++ipv6.host().stats.ndNaSolicitedToGroup;
                return;
            }
            // An NA for an address we're probing = someone defends it = conflict.
            if(slaac.isTentative(target)) { slaac.noteConflict(target); }
            // Without the Target Link-Layer Address option an advertisement names no address (section 7.2.5): an
            // entry the cache holds keeps its own ("The link-layer address in the Target Link-Layer Address
            // option MUST be inserted in the cache (if one is supplied ...)"), and one it does not hold - an
            // INCOMPLETE entry - "SHOULD silently discard the received advertisement". The Ethernet source is
            // not the target's address: it resolved a waiting address to whichever station sent the frame.
            // Linux v6.12 the same (net/core/neighbour.c __neigh_update, no address supplied).
            auto const option
              = ndpLinkLayerAddress(std::span<std::byte const>{msg}, 24, icmp6::optTgtLinkAddr);
            std::optional<MacAddress> const mac = option ? option : ndp.lookup(target);
            if(!mac) {
                ++ipv6.host().stats.ndNaNoTargetAddress;
                return;
            }
            // Override is what decides whether a DIFFERENT link-layer address may replace
            // the one cached (section 7.2.5); it was never read, so during a
            // resolution anyone racing the real peer won the entry.
            bool const override = (msg[4] & std::byte{0x20}) != std::byte{0};
            // An advertisement is only allowed to create a cache entry when we
            // actually solicited it (NeighborCache::tracking covers that case);
            // an unsolicited NA for an address we never asked about is the NDP
            // spelling of a gratuitous ARP flood.
            ndp.onNeighbor(target,
                           *mac,
                           now,
                           /*mayCreate=*/false,
                           override,
                           /*answer=*/solicitedFlag);
        }
        break;

    case icmp6::routerSolicit:
        {
            if(msg.size() < 8) { return; }
            if(!pkt.src.v6().isUnspecified()) {
                // Section 6.2.6: the router "installs the link-layer address" of the option; without one there is
                // none to install - the Ethernet source is not the solicitor's (Linux v6.12 ndisc_recv_rs the same).
                auto const smac
                  = ndpLinkLayerAddress(std::span<std::byte const>{msg}, 8, icmp6::optSrcLinkAddr);
                if(smac) {
                    // The solicitor's address is worth a cache slot only if we
                    // are going to answer it. Otherwise this is the NDP spelling
                    // of the ARP flood: any host can send one, and each took a
                    // slot from a real neighbour.
                    ndp.onNeighbor(pkt.src.v6(), *smac, now, /*mayCreate=*/advertiser.running);
                } else {
                    ++ipv6.host().stats.ndRouterNoSourceAddress;
                }
            }
            advertiser.onRouterSolicit(now);
        }
        break;

    case icmp6::routerAdvert:
        {
            if(msg.size() < 16) {
                ++ipv6.host().stats.ndMalformed;
                return;
            }

            // RFC 4861 section 6.1.2: a host MUST discard an advertisement
            // whose IP source is not link-local. This address becomes the
            // default router - everything off-link is then sent to whoever
            // sent this - so a router that cannot even name itself in the
            // scope routers live in does not get to be ours.
            if(!pkt.src.v6().isLinkLocal()) {
                ++ipv6.host().stats.ndRaRejected;
                return;
            }

            // RFC 4861 section 4.2. Zero means "I am NOT a default router" - a
            // legitimate thing for a box that advertises a prefix without
            // offering to route off-link. This used to be ignored entirely, so
            // every advertiser became the default router including one that had
            // explicitly said not to.
            Seconds32 const routerLifetime{loadBigEndian<std::uint16_t>(msg, 6)};

            // Every Prefix Information option (RFC 4861 section 6.3.4 walks
            // them all; this used to stop at the first because the on-link
            // table held one prefix).
            bool anyPrefix = false;
            for(auto const option : NdpOptionRange{std::span<std::byte const>{msg}, 16}) {
                if(option.type == icmp6::optRecursiveDnsServer) {
                    // RFC 8106 section 5.1: two reserved octets, the lifetime, then the addresses, sixteen
                    // octets each - "the number of addresses is equal to (Length - 1) / 2". One resolver is
                    // kept: the first. An option too short for one address names none.
                    if(option.value.size() < 6 + 16) { continue; }
                    slaac.onRecursiveDnsServer(
                      Ipv6Address{option.value.subspan(6).first<16>()},
                      Seconds32{loadBigEndian<std::uint32_t>(option.value, 2)},
                      now);
                    continue;
                }
                if(option.type == icmp6::optMtu) {
                    // RFC 4861 section 4.6.4: two reserved octets, then the MTU in four - the six octets every
                    // option has behind its type and length (its length counts units of eight).
                    slaac.onLinkMtu(loadBigEndian<std::uint32_t>(option.value, 2));
                    continue;
                }
                if(option.type != icmp6::optPrefixInfo) { continue; }
                // RFC 4861 section 4.6.2: prefix length, flags, valid,
                // preferred, reserved, prefix - thirty octets past the header.
                if(option.value.size() < 30) {
                    ++ipv6.host().stats.ndMalformed;
                    break;
                }
                std::uint8_t const  preflen = std::to_integer<std::uint8_t>(option.value[0]);
                std::byte const     flags = option.value[1];   // bit7 = on-Link, bit6 = Autonomous
                std::uint32_t const valid = loadBigEndian<std::uint32_t>(option.value, 2);
                std::uint32_t const preferred  = loadBigEndian<std::uint32_t>(option.value, 6);
                bool const          onLink     = (flags & std::byte{0x80}) != std::byte{0};
                bool const          autonomous = (flags & std::byte{0x40}) != std::byte{0};
                if(!onLink && !autonomous) { continue; }
                // The only length this host configures or routes.
                if(preflen != 64) {
                    ++ipv6.host().stats.slaacPrefixesIgnored;
                    continue;
                }
                Ipv6Address const prefix{option.value.subspan(14).first<16>()};

                // RFC 4862 section 5.5.3, the checks a host performs before it
                // will build an address out of what it was handed:
                //
                // (a) the link-local prefix is silently ignored. Accepting it
                //     derives an fe80:: address and stores it as the GLOBAL
                //     one, so sourceFor() hands it out for off-link
                //     destinations, which cannot route and cannot be answered.
                // (c) a preferred lifetime beyond the valid lifetime is
                //     silently ignored - an address preferred after it has
                //     expired is a contradiction, and the signature of a
                //     malformed or hostile advertisement.
                //
                // A multicast prefix is not a prefix at all. A zero valid
                // lifetime is passed through: for an on-link prefix it is the
                // withdrawal (section 6.3.4); SLAAC forms no address from it
                // (5.5.3 d) and deprecates one already formed from it (e).
                bool const usable
                  = !prefix.isLinkLocal() && !prefix.isMulticast() && preferred <= valid;
                if(!usable) {
                    ++ipv6.host().stats.slaacPrefixesIgnored;
                    continue;
                }
                anyPrefix = true;
                slaac.onRouterAdvert(PrefixAdvertisement{.prefix            = prefix,
                                                         .router            = pkt.src.v6(),
                                                         .validLifetime     = Seconds32{valid},
                                                         .preferredLifetime = Seconds32{preferred},
                                                         .routerLifetime    = routerLifetime,
                                                         .onLink            = onLink,
                                                         .autonomous        = autonomous},
                                     now);
            }
            if(!anyPrefix) { slaac.onRouterOnly(pkt.src.v6(), routerLifetime, now); }

            // The router's link-layer address, recorded AFTER the
            // advertisement has been judged: RFC 4861 section 6.3.4 has the
            // host create the entry "for the router", and a box that is not
            // our router - forged source, lifetime zero, nothing we accepted
            // - gets no slot. Creating it first, for every RA on the link, let
            // eight forged advertisements evict every real neighbour.
            // From the Source Link-Layer Address option only ("If the advertisement contains a Source Link-Layer
            // Address option, the link-layer address SHOULD be recorded"): the Ethernet source is not the router's
            // address, and taken for it one frame from any station moved our router's entry to itself. Linux v6.12
            // the same (ndisc_router_discovery).
            auto const rmac
              = ndpLinkLayerAddress(std::span<std::byte const>{msg}, 16, icmp6::optSrcLinkAddr);
            if(!rmac) {
                ++ipv6.host().stats.ndRouterNoSourceAddress;
                return;
            }
            bool const ourRouter = host.v6Router == pkt.src.v6();
            ndp.onNeighbor(pkt.src.v6(), *rmac, now, /*mayCreate=*/ourRouter);
        }
        break;

    default: break;
    }
}

}   // namespace Kvasir::Net

#pragma once
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Ethernet.hpp"
#include "kvasir/Net/FragmentReassembly.hpp"
#include "kvasir/Net/FrameBuilder.hpp"
#include "kvasir/Net/FrameWriter.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/NeighborCache.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/PathMtuCache.hpp"
#include "kvasir/Net/TokenBucket.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <type_traits>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// IPv6 fixed header (RFC 8200, 40 bytes, no header checksum).
// ---------------------------------------------------------------------------
struct Ipv6Header {
    static constexpr std::size_t size = 40;

    // Field offsets (RFC 8200 section 3).
    static constexpr std::size_t payloadLengthOffset = 4;
    static constexpr std::size_t nextHeaderOffset    = 6;
    static constexpr std::size_t hopLimitOffset      = 7;
    static constexpr std::size_t sourceOffset        = 8;
    static constexpr std::size_t destinationOffset   = 24;

    [[nodiscard]] static constexpr std::uint16_t payloadLen(std::span<std::byte const> header) {
        return loadBigEndian<std::uint16_t>(header, payloadLengthOffset);
    }

    [[nodiscard]] static constexpr std::uint8_t nextHeader(std::span<std::byte const> header) {
        return std::to_integer<std::uint8_t>(header[nextHeaderOffset]);
    }

    [[nodiscard]] static constexpr std::uint8_t hopLimit(std::span<std::byte const> header) {
        return std::to_integer<std::uint8_t>(header[hopLimitOffset]);
    }

    [[nodiscard]] static constexpr Ipv6Address src(std::span<std::byte const> header) {
        return Ipv6Address{header.subspan(sourceOffset).first<16>()};
    }

    [[nodiscard]] static constexpr Ipv6Address dst(std::span<std::byte const> header) {
        return Ipv6Address{header.subspan(destinationOffset).first<16>()};
    }

    // Writes the 40-byte header at the front of `frame` and returns what
    // follows it.
    static constexpr std::span<std::byte> write(std::span<std::byte> frame,
                                                Ipv6Address const&   source,
                                                Ipv6Address const&   destination,
                                                std::uint8_t         nextHeader,
                                                std::uint16_t        payloadLen,
                                                std::uint8_t         hopLimit) {
        auto const header = frame.first(size);
        header[0]         = static_cast<std::byte>(0x60);   // version 6, traffic class 0
        header[1]         = std::byte{0};
        header[2]         = std::byte{0};
        header[3]         = std::byte{0};   // flow label 0
        storeBigEndian<std::uint16_t>(header, payloadLengthOffset, payloadLen);
        header[nextHeaderOffset] = static_cast<std::byte>(nextHeader);
        header[hopLimitOffset]   = static_cast<std::byte>(hopLimit);
        std::ranges::copy(source.bytes, header.begin() + sourceOffset);
        std::ranges::copy(destination.bytes, header.begin() + destinationOffset);
        return frame.subspan(size);
    }
};

// ICMPv6 rides directly on IPv6 (next header 58) and neighbour-discovery
// messages must arrive with the hop limit untouched (RFC 4861 section 11.2),
// which is what proves they came from the local link.
inline constexpr std::uint8_t icmpv6Protocol     = 58;
inline constexpr std::uint8_t fragmentNextHeader = 44;
inline constexpr std::uint8_t icmpv6HopLimit     = 255;

// Extension headers the receive walk recognises (RFC 8200 section 4).
inline constexpr std::uint8_t hopByHopNextHeader           = 0;
inline constexpr std::uint8_t routingNextHeader            = 43;
inline constexpr std::uint8_t destinationOptionsNextHeader = 60;
inline constexpr std::uint8_t noNextHeader                 = 59;   // nothing follows (section 4.7)

// The upper layers NetStack hands an IPv6 payload to, with icmpv6Protocol; a walk that ends on any other value
// (AH and ESP among them: not implemented) has met a next header this host does not recognise (RFC 8200 section
// 4). Numbers for the reason icmpv6Protocol is one; NetStack.hpp holds them to IpProto.
inline constexpr std::uint8_t tcpNextHeader = 6;
inline constexpr std::uint8_t udpNextHeader = 17;

inline constexpr Ipv6Address allNodesMulticast{"ff02::1"};
inline constexpr Ipv6Address allRoutersMulticast{"ff02::2"};

namespace icmp6 {
    inline constexpr std::uint8_t routerSolicit   = 133;
    inline constexpr std::uint8_t routerAdvert    = 134;
    inline constexpr std::uint8_t neighborSolicit = 135;
    inline constexpr std::uint8_t neighborAdvert  = 136;
    inline constexpr std::uint8_t echoRequest     = 128;
    inline constexpr std::uint8_t echoReply       = 129;
    inline constexpr std::uint8_t packetTooBig    = 2;
    // Destination Unreachable (RFC 4443 section 3.1) and the two codes that end an open (Icmp.hpp).
    inline constexpr std::uint8_t destUnreachable            = 1;
    inline constexpr std::uint8_t administrativelyProhibited = 1;
    inline constexpr std::uint8_t portUnreachable            = 4;
    inline constexpr std::uint8_t mldQuery  = 130;   // RFC 2710 Multicast Listener Query
    inline constexpr std::uint8_t mldReport = 131;   // ... Report
    inline constexpr std::uint8_t mldDone   = 132;   // ... Done
    inline constexpr std::uint8_t redirect  = 137;
    // Parameter Problem (RFC 4443 section 3.4) and the two codes this host sends.
    inline constexpr std::uint8_t parameterProblem       = 4;
    inline constexpr std::uint8_t erroneousHeaderField   = 0;
    inline constexpr std::uint8_t unrecognizedNextHeader = 1;
    inline constexpr std::uint8_t optSrcLinkAddr         = 1;
    inline constexpr std::uint8_t optTgtLinkAddr         = 2;
    inline constexpr std::uint8_t optPrefixInfo          = 3;
    inline constexpr std::uint8_t optMtu                 = 5;    // RFC 4861 section 4.6.4
    inline constexpr std::uint8_t optNonce               = 14;   // RFC 3971 section 5.3.2
    inline constexpr std::uint8_t optRecursiveDnsServer  = 25;   // RFC 8106 section 5.1
}   // namespace icmp6

// The source/target link-layer address option (RFC 4861 section 4.6.1): the
// option type, a length of 1 meaning eight octets whole, then the six MAC
// octets. Four NDP messages carry one and they must agree on it byte for byte,
// so the triple is spelled once rather than at each builder.
inline void writeLinkLayerOption(std::span<std::byte> option,
                                 std::uint8_t         optionType,
                                 MacAddress const&    mac) {
    option[0] = static_cast<std::byte>(optionType);
    option[1] = std::byte{1};   // length: 1 * 8 octets
    std::ranges::copy(mac.octets, option.begin() + 2);
}

// The random number of a Nonce option (RFC 3971 section 5.3.2: "at least 6 bytes", the option whole octets of eight).
using NdpNonce = std::array<std::byte, 6>;

// A Prefix Information option that has already passed the RFC 4862 section
// 5.5.3 screening, on its way from the ICMPv6 receive path to SLAAC.
//
// One struct rather than five arguments because three of them are adjacent
// lifetimes of the same type. Transposing valid and preferred compiles
// silently, no concept can tell them apart, and the two-hour rule then protects whichever
// one it was handed - so the swap would stay invisible until a renumbering
// went wrong. The fields are named at the call site instead.
struct PrefixAdvertisement {
    Ipv6Address prefix{};
    Ipv6Address router{};
    Seconds32   validLifetime{};
    Seconds32   preferredLifetime{};
    Seconds32   routerLifetime{};
    bool        onLink{false};       // RFC 4861 section 4.6.2, the L flag
    bool        autonomous{false};   // the A flag: configure an address
};

// The NDP half of the shared neighbor-resolution knobs (NeighborCache.hpp).
template<NetTraitsLike Traits>
struct NdpNeighborPolicy {
    static constexpr std::size_t               cacheEntries    = Traits::ndpCacheEntries;
    static constexpr std::size_t               pendingFrames   = Traits::ndpPending;
    static constexpr std::chrono::milliseconds entryTtl        = Traits::ndpEntryTtl;
    static constexpr std::chrono::milliseconds retryInterval   = Traits::ndpRetry;
    static constexpr std::uint8_t              maxRetries      = Traits::ndpRetries;
    static constexpr bool                      reachability    = Traits::neighborReachability;
    static constexpr std::chrono::milliseconds reachableTime   = Traits::neighborReachableTime;
    static constexpr std::chrono::milliseconds delayFirstProbe = Traits::neighborDelayFirstProbe;
    static constexpr std::uint8_t              maxProbes       = Traits::neighborMaxProbes;
};

// ---------------------------------------------------------------------------
// Neighbor Discovery: the v6 ARP. The neighbor cache, the parked frames and
// their retry logic are the shared NeighborCache; what lives here are the
// ICMPv6 messages - NS, NA, RS, the DAD probe and the MLD report. Their
// destinations need no prior resolution (NS goes to a solicited-node
// multicast, NA/RS to a known unicast/all-routers multicast), so they are
// built and sent directly rather than through sendResolved().
// ---------------------------------------------------------------------------
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct NdpResolver : NeighborCache<Ipv6Address, Clock, Traits, NdpNeighborPolicy<Traits>> {
    using Base       = NeighborCache<Ipv6Address, Clock, Traits, NdpNeighborPolicy<Traits>>;
    using time_point = typename Base::time_point;

    using Base::Base;
    using Base::host;

    // Ethernet + IPv6 header + an ICMPv6 body of `icmpBytes`. Every NDP and
    // MLD frame is under 120 bytes; asking the pool for one this size instead
    // of a whole ethMtu is what lets it come from the tiny slot class, which
    // existed for exactly these frames and which nothing could use while
    // every IP-layer builder asked for the default. Whether the class then
    // pays for itself is a measurement, not an assumption.
    static constexpr std::size_t ndpFrameBytes(std::size_t icmpBytes) {
        return EthHeader::size + Ipv6Header::size + icmpBytes;
    }

    // Learn a neighbor (from NA/NS/RA link-layer options) and flush parked frames.
    void onNeighbor(Ipv6Address ip,
                    MacAddress  mac,
                    time_point  now,
                    bool        mayCreate = true,
                    bool        override  = true,
                    bool        answer    = false) {
        this->learn(ip, mac, now, mayCreate, override, answer);
    }

    // NeighborCache hook: "who has this IPv6 address?"
    [[nodiscard]] bool solicitNeighbor(Ipv6Address target) { return sendNs(target); }

    // NeighborCache hook: "are you still there?" - RFC 4861 section 7.3.3, "a unicast Neighbor Solicitation
    // message to the neighbor using the cached link-layer address".
    [[nodiscard]] bool probeNeighbor(Ipv6Address       target,
                                     MacAddress const& hardwareAddress) {
        return sendNs(target, hardwareAddress);
    }

    // ---- message builders --------------------------------------------------

    // To the neighbour's solicited-node group - or, with `unicastTo`, to the neighbour itself at the hardware
    // address the cache has: the probe of RFC 4861 section 7.3.3. False: not sent - no address of ours to ask from, no
    // packet, or the link did not take it.
    [[nodiscard]] bool sendNs(Ipv6Address               target,
                              std::optional<MacAddress> unicastTo = std::nullopt) {
        if(!host().hasV6() || !host().placeToAsk(ndpFrameBytes(32))) { return false; }
        Ipv6Address const    dst = unicastTo ? target : target.solicitedNode();
        Ipv6Address const    src = host().v6LinkLocal;
        FrameBuilder<Traits> f{host(), ndpFrameBytes(32)};
        if(!f) { return false; }
        auto const message
          = beginNdp(f, unicastTo ? *unicastTo : ipv6MulticastMac(dst), icmp6::neighborSolicit);
        storeBigEndian<std::uint32_t>(message, 4, 0);           // reserved
        std::ranges::copy(target.bytes, message.begin() + 8);   // target address
        writeLinkLayerOption(message.subspan(24), icmp6::optSrcLinkAddr, host().mac);
        return host().asked(finishIcmp6(f, src, dst, 32));
    }

    // One the link does not take is gone, and counted: whoever asked asks again.
    void sendNa(Ipv6Address advertised,
                Ipv6Address destination,
                MacAddress  dstMac,
                bool        solicited) {
        if(!advertise(advertised, destination, dstMac, solicited)) {
            ++host().stats.neighborAnswersRefused;
        }
    }

    // A Neighbor Advertisement; false: not sent, and nothing counted.
    [[nodiscard]] bool advertise(Ipv6Address advertised,
                                 Ipv6Address destination,
                                 MacAddress  dstMac,
                                 bool        solicited) {
        FrameBuilder<Traits> f{host(), ndpFrameBytes(32)};
        if(!f) { return false; }
        writeNa(f, advertised, dstMac, solicited);
        return finishIcmp6(f, advertised, destination, 32);
    }

    // The answer to a solicitation that named no link-layer address of its sender (RFC 4861 section 7.2.3: nothing
    // to learn; section 7.2.4: "a unicast advertisement to the source address of the solicitation"): through the
    // cache like any unicast frame - at the entry's address, or parked behind a resolution of `destination` (section
    // 7.2.2). Linux v6.12's ndisc_send_na leaves through the destination's neighbour the same way.
    [[NET_COLD]] void sendNaResolved(Ipv6Address advertised,
                                     Ipv6Address destination,
                                     time_point  now) {
        FrameBuilder<Traits> f{host(), ndpFrameBytes(32)};
        if(f) {
            // The hardware address stays empty: the cache writes it.
            writeNa(f, advertised, MacAddress{}, true);
            sealIcmp6(f, advertised, destination, 32);
            if(handedOn(this->sendResolved(destination, f.take(ndpFrameBytes(32)), now))) {
                return;
            }
        }
        ++host().stats.neighborAnswersRefused;
    }

    // False: not sent, as sendNs.
    [[nodiscard]] bool sendRs() {
        if(!host().hasV6() || !host().placeToAsk(ndpFrameBytes(16))) { return false; }
        Ipv6Address const    src = host().v6LinkLocal;
        Ipv6Address const    dst = allRoutersMulticast;
        FrameBuilder<Traits> f{host(), ndpFrameBytes(16)};
        if(!f) { return false; }
        auto const message = beginNdp(f, ipv6MulticastMac(dst), icmp6::routerSolicit);
        storeBigEndian<std::uint32_t>(message, 4, 0);   // reserved
        writeLinkLayerOption(message.subspan(8), icmp6::optSrcLinkAddr, host().mac);
        return host().asked(finishIcmp6(f, src, dst, 16));
    }

    // One solicitation outside SLAAC's own series, which repeats itself (NetStack::attachmentChanged): one the link
    // does not take is owed.
    void solicitRouters() { routersOwed_ = host().hasV6() && !sendRs(); }

    // Every pass of NetStack::serviceSlow.
    void sendOwed() {
        if(routersOwed_) { solicitRouters(); }
    }

    // The `left` probes of `target`'s duplicate address detection still to go, each when it is due and the link takes
    // it; true once every one has left. One the link refused asked nobody. `next` is when the next is due, and with
    // none left the end of the test: `after` with each that leaves, "separated by RetransTimer milliseconds", as the
    // test ends "RetransTimer milliseconds after having sent DupAddrDetectTransmits Neighbor Solicitations" (RFC 4862
    // sections 5.4.2 and 5.4).
    template<typename Until>
    [[nodiscard]] bool sendDadProbes(Ipv6Address                 target,
                                     std::uint8_t&               left,
                                     Until&                      next,
                                     bool                        due,
                                     std::type_identity_t<Until> after) {
        if(left != 0 && due && sendDadNs(target)) {
            --left;
            next = after;
        }
        return left == 0;
    }

    // The nonce of our probes for `target` (RFC 7527): it tells our own probe, handed back by a loop, from the probe of
    // another node for the same address. Two nodes have one link-local address because they have one hardware address,
    // so nothing else in the two frames differs. Not a new one for each probe, as section 4.1 has it: computed from
    // the address it needs no store, however many addresses are tested at a time.
    //
    // It holds only where the other node's secret is another one (HostContext::secret, from a random source at every
    // start). With a key that is a constant of the image two boards of it have one number, each takes the other's
    // probe for its own, and both use the address.
    [[nodiscard]] NdpNonce dadNonce(Ipv6Address const& target) const {
        auto const drawn
          = std::bit_cast<std::array<std::byte, 8>>(sipHash24(host().secret, target.bytes));
        NdpNonce nonce{};
        std::ranges::copy(std::span{drawn}.template first<6>(), nonce.begin());
        return nonce;
    }

    // Duplicate Address Detection probe: NS for `target` from the unspecified
    // address (::), with no source link-layer option (RFC 4862). A defending
    // NA (or a competing DAD NS) tells us the address is already in use.
    [[nodiscard]] bool sendDadNs(Ipv6Address target) {
        if(!host().placeToAsk(ndpFrameBytes(32))) { return false; }
        Ipv6Address const    dst = target.solicitedNode();
        Ipv6Address const    src{};   // ::
        FrameBuilder<Traits> f{host(), ndpFrameBytes(32)};
        if(f) {
            auto const message = beginNdp(f, ipv6MulticastMac(dst), icmp6::neighborSolicit);
            storeBigEndian<std::uint32_t>(message, 4, 0);   // reserved
            std::ranges::copy(target.bytes,
                              message.begin() + 8);   // target; no source-link-layer option
            message[24] = std::byte{icmp6::optNonce};
            message[25] = std::byte{1};   // length: 1 * 8 octets
            std::ranges::copy(dadNonce(target), message.begin() + 26);
            return host().asked(finishIcmp6(f, src, dst, 32));
        }
        return host().asked(false);
    }

    // MLDv1 Multicast Listener Report (RFC 2710): announce membership in `group`.
    // Sent to the group with hop limit 1 and a Hop-by-Hop Router Alert option so
    // MLD-snooping routers/switches forward that group to us.
    //
    // RFC 3590: a node with no link-local address yet - one whose link-local
    // is still under DAD, which is exactly when the solicited-node group
    // first has to be reported - sends MLD with the unspecified source.
    // The `hasV6()` gate that used to be here silently dropped that report.
    // False: not sent, and owed (HostContext::reportsOwed).
    bool sendMldReport(Ipv6Address group) {
        bool const left = host().placeToAsk(mldFrameBytes)
                       && host().asked(sendMld(icmp6::mldReport, group, group));
        host().reported(group, left);
        return left;
    }

    // A Report for every group listened on (Host::forEachV6ListenedGroup) - for a query (RFC 2710 section 4), the
    // link back (NetStack::reannounceMulticast) and the link-local address committed (Slaac; RFC 3590 section 4:
    // "Once a valid link-local address is available, a node SHOULD generate new MLD Report messages for all
    // multicast addresses joined on the interface"). One visitor for the three: one instantiation of the walk.
    void sendMldReports() {
        host().forEachV6ListenedGroup(
          [this](Ipv6Address group, std::size_t) { sendMldReport(group); });
    }

    // MLDv1 Multicast Listener Done: we stopped listening to `group`. RFC 2710 section 4: "it SHOULD send a
    // single Done message to the link-scope all-routers multicast address (FF02::2), carrying in its Multicast
    // Address field the address to which it is ceasing to listen". It MAY stay silent when its last Report was
    // suppressed by another's; this host never suppresses one, so it always sends.
    void sendMldDone(Ipv6Address group) { sendMld(icmp6::mldDone, allRoutersMulticast, group); }

private:
    bool routersOwed_{false};

    static constexpr std::size_t mldFrameBytes = ndpFrameBytes(8 + 24);

    // One MLDv1 message (RFC 2710 section 3: link-local source - :: before there is one, RFC 3590 -, hop limit
    // 1, a Router Alert option in a Hop-by-Hop header; 24 octets) to `destination`, naming `group`.
    bool sendMld(std::uint8_t type,
                 Ipv6Address  destination,
                 Ipv6Address  group) {
        Ipv6Address const src
          = host().hasV6() ? host().v6LinkLocal : Ipv6Address{};   // :: per RFC 3590
        FrameBuilder<Traits> f{host(), mldFrameBytes};
        if(!f) { return false; }
        auto const afterEthernet
          = EthHeader::write(f.bytes(), ipv6MulticastMac(destination), host().mac, EtherType::ipv6);
        // next header = 0 (Hop-by-Hop), payload = 8 (HBH) + 24 (MLD), hop limit 1
        auto const hbh
          = Ipv6Header::write(afterEthernet, src, destination, hopByHopNextHeader, 8 + 24, 1);
        hbh[0] = static_cast<std::byte>(icmpv6Protocol);   // next header = ICMPv6
        hbh[1] = std::byte{0};                      // hdr ext len 0 -> this header is 8 bytes
        hbh[2] = static_cast<std::byte>(5);         // Router Alert option
        hbh[3] = static_cast<std::byte>(2);         // option data length
        storeBigEndian<std::uint16_t>(hbh, 4, 0);   // value 0 = MLD
        hbh[6] = static_cast<std::byte>(1);         // PadN
        hbh[7] = std::byte{0};                      // PadN length 0

        auto const m = hbh.subspan(8);
        m[0]         = static_cast<std::byte>(type);
        m[1]         = std::byte{0};
        storeBigEndian<std::uint16_t>(m, 2, 0);          // checksum placeholder
        storeBigEndian<std::uint16_t>(m, 4, 0);          // max response delay (0 but in a query)
        storeBigEndian<std::uint16_t>(m, 6, 0);          // reserved
        std::ranges::copy(group.bytes, m.begin() + 8);   // multicast address
        std::uint16_t const cs
          = l4ChecksumV6(src, destination, icmpv6Protocol, std::span<std::byte const>{m.first(24)});
        storeBigEndian<std::uint16_t>(m, 2, cs);
        return f.send(mldFrameBytes);
    }

    // The prologue every NDP send above shares, the mirror of finishIcmp6:
    // Ethernet header, then the ICMPv6 type with a zero code and a cleared
    // checksum. Returns the message span, which the caller fills from byte 4 on.
    //
    // The builder is taken by reference because FrameBuilder owns the pool
    // packet and is deliberately non-movable - a helper that returned one would
    // not compile, and one that returned only the span would leave the packet
    // ownerless.
    [[nodiscard]] std::span<std::byte> beginNdp(FrameBuilder<Traits>& builder,
                                                MacAddress const&     destination,
                                                std::uint8_t          type) {
        (void)EthHeader::write(builder.bytes(), destination, host().mac, EtherType::ipv6);
        auto const message = icmp6Message(builder.bytes());
        message[0]         = static_cast<std::byte>(type);
        message[1]         = std::byte{0};   // code
        storeBigEndian<std::uint16_t>(message, 2, 0);
        return message;
    }

    // Fill the IPv6 header (hop limit 255 for NDP), checksum the ICMPv6 body and
    // ship the frame.
    // Every ICMPv6 send below ends here: write the IPv6 header in front of the
    // message, checksum the message over the pseudo-header, hand it over. False: the link did not take it.
    [[nodiscard]] bool finishIcmp6(FrameBuilder<Traits>& builder,
                                   Ipv6Address           source,
                                   Ipv6Address           destination,
                                   std::size_t           messageLen) {
        sealIcmp6(builder, source, destination, messageLen);
        return builder.send(EthHeader::size + Ipv6Header::size + messageLen);
    }

    // The IPv6 header and the checksum of finishIcmp6, for a frame that leaves some other way (sendNaResolved).
    void sealIcmp6(FrameBuilder<Traits>& builder,
                   Ipv6Address           source,
                   Ipv6Address           destination,
                   std::size_t           messageLen) {
        auto const frame   = builder.bytes();
        auto const message = icmp6Message(frame).first(messageLen);
        (void)Ipv6Header::write(frame.subspan(EthHeader::size),
                                source,
                                destination,
                                icmpv6Protocol,
                                static_cast<std::uint16_t>(messageLen),
                                icmpv6HopLimit);
        storeBigEndian<std::uint16_t>(
          message,
          2,
          l4ChecksumV6(source, destination, icmpv6Protocol, std::span<std::byte const>{message}));
    }

    // A Neighbor Advertisement for `advertised` (RFC 4861 section 4.4) to `dstMac`: Override set, Solicited as asked,
    // our Target Link-Layer Address option.
    void writeNa(FrameBuilder<Traits>& builder,
                 Ipv6Address           advertised,
                 MacAddress const&     dstMac,
                 bool                  solicited) {
        auto const message = beginNdp(builder, dstMac, icmp6::neighborAdvert);
        std::byte  flags   = std::byte{0x20};         // Override
        if(solicited) { flags |= std::byte{0x40}; }   // Solicited
        message[4] = flags;
        message[5] = std::byte{0};
        message[6] = std::byte{0};
        message[7] = std::byte{0};
        std::ranges::copy(advertised.bytes, message.begin() + 8);
        writeLinkLayerOption(message.subspan(24), icmp6::optTgtLinkAddr, host().mac);
    }

    // Where the ICMPv6 message sits in a frame this layer builds.
    [[nodiscard]] static constexpr std::span<std::byte> icmp6Message(std::span<std::byte> frame) {
        return frame.subspan(EthHeader::size + Ipv6Header::size);
    }
};

// ---------------------------------------------------------------------------
// IPv6 layer: receive/demux + send (next-hop resolution via NDP).
// ---------------------------------------------------------------------------
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct Ipv6Layer {
    using time_point = typename Clock::time_point;

    // How many datagrams this layer has fragmented: the counter of fragmentIdentification().
    std::uint32_t fragId{0};

    // Fragment reassembly, several datagrams at a time (the Fragment ext
    // header). See FragmentReassembly.hpp - shared with IPv4.
    IpReassemblerFor<Ipv6Address, std::uint32_t, Clock, Traits> reasm{};

    Ipv6Layer(HostContext<Traits>& h,
              NdpResolver<Clock,
                          Traits>& n)
      : host_{h}
      , ndp_{n} {}

    // Public: required by Icmpv6.hpp which accesses ipv6.host() directly.
    [[nodiscard]] HostContext<Traits>& host() const { return host_.get(); }

    // Budget for replies emitted BECAUSE a peer asked, mirroring the v4 layer.
    //
    // The v6 side had none, so ICMPv6 echo - which deliberately answers
    // MULTICAST echo, unlike v4 - was an unrate-limited amplifier: one forged
    // packet to ff02::1 makes every device on the link reply to the victim, at
    // line rate. RFC 4443 section 2.4(f) asks for exactly this limit.
    TokenBucket<Clock> replyBudget{Traits::icmpReplyRate};
    // Budget for ICMP errors (Destination Unreachable ...), separate from the
    // reply budget so neither flood can spend the other's allowance.
    TokenBucket<Clock> errorBudget{Traits::icmpErrorRate};

    // EVERY address we hold, not just the preferred one.
    //
    // A deprecated address is still ours and must still be answered on - that
    // is what deprecation means, and refusing traffic to it would break exactly
    // the connections a renumbering exists to preserve. Tentative addresses are
    // excluded by `ownsV6` itself (RFC 4862 section 5.4: an address under DAD
    // answers nothing but its own probe).
    //
    // Nothing is for ::. RFC 4291 section 2.5.2: "The unspecified address must not be used as the destination address
    // of IPv6 packets" - and while the link-local address is under test (Slaac::restart) `v6LinkLocal` IS ::, so
    // the first line used to take such a packet as ours: it reached sockets and was answered. Linux has no rule of
    // its own for it (v6.12 net/ipv6/ip6_input.c, ip6_rcv_core): :: is no local address there.
    [[NET_HOT]] [[nodiscard]] bool isForUs(Ipv6Address dst) const {
        if(dst == host().v6LinkLocal) { return !dst.isUnspecified(); }
        if(host().ownsV6(dst)) { return true; }
        // Not while it is tested: "Other packets addressed to the tentative address should be silently
        // discarded" (same section). Its solicited-node group, below, is listened on all the same.
        if(host().ownsDhcpV6(dst)) { return true; }
        if(dst == allNodesMulticast) { return true; }
        if(host().v6Groups.contains(dst)) { return true; }   // a multicast group we joined
        if(dst == host().v6LinkLocal.solicitedNode()) { return true; }
        // The link-local under DAD: its group is where a competing probe
        // arrives.
        if(!host().v6LinkLocalTentative.isUnspecified()
           && dst == host().v6LinkLocalTentative.solicitedNode())
        {
            return true;
        }
        if(host().v6HasDhcp && dst == host().v6Dhcp.solicitedNode()) { return true; }
        // The solicited-node group of any address we hold, INCLUDING a tentative
        // one: that group is where its own DAD probe arrives, and not listening
        // there is how two hosts both end up keeping a duplicate address.
        for(auto const& entry : host().v6Addresses) {
            if(entry.inUse && dst == entry.address.solicitedNode()) { return true; }
        }
        return false;
    }

    // Is `dst` on this link, or does it have to go via a router?
    //
    // BOTH prefixes count, and each is gated on itself being known rather than
    // on owning a global address:
    //
    //   * the prefix a Router Advertisement told us about - we are a host on it
    //   * the prefix we advertise - we are the router for it
    //
    // The `v6HasGlobal` test that used to stand here was wrong twice over. It
    // made the advertised prefix unusable for a device that is ONLY a router:
    // an access point never receives an advertisement, so it has no global
    // address, so nothing was ever on-link, and every reply to a station it had
    // just handed a prefix to went to `v6Router` - which for a router is
    // unset. And it tied the SLAAC prefix's validity to the wrong fact, since
    // what makes a prefix usable is knowing it, not owning an address in it.
    //
    // Checking `isUnspecified()` per prefix is also what stops an UNSET prefix
    // matching: comparing against eight zero bytes would otherwise put every
    // address beginning 0:0:0:0 on-link.
    static bool inPrefix(Ipv6Address dst,
                         Ipv6Address prefix) {
        if(prefix.isUnspecified()) { return false; }
        return dst.sharesPrefix64(prefix);
    }

    [[nodiscard]] bool onLink(Ipv6Address dst) const {
        if(dst.isLinkLocal() || dst.isMulticast()) { return true; }
        return inPrefix(dst, host().v6Prefix) || inPrefix(dst, host().v6AdvertisedPrefix)
            || host().learnedOnlink(dst);
    }

    [[nodiscard]] Ipv6Address nextHop(Ipv6Address dst) const {
        if(onLink(dst)) { return dst; }
        return host().v6Router;
    }

    // Whether a frame waits in the neighbour cache for the next hop towards `dst` (NeighborCache::pendingFor).
    [[nodiscard]] bool waitsForNeighbour(Ipv6Address dst) const {
        return ndp().pendingFor(nextHop(dst));
    }

    // Ipv4Layer::neighbourKnown's twin.
    [[NET_COLD]] [[nodiscard]] bool neighbourKnown(Ipv6Address               dst,
                                                   std::chrono::milliseconds waited,
                                                   time_point                now) {
        Ipv6Address const hop = nextHop(dst);
        if(hop.isUnspecified()) { return true; }
        return ndp().resolve(hop, waited, now);
    }

    // Advice from above that what was sent to `dst` arrived: the next hop towards it is reachable
    // (NeighborCache::confirm).
    void confirmReachable(Ipv6Address dst,
                          time_point  now) {
        ndp().confirm(nextHop(dst), now);
    }

    // Advice from above that nothing answers what is sent to `dst`: the next hop towards it is asked
    // (NeighborCache::doubt).
    void doubtReachable(Ipv6Address dst,
                        time_point  now) {
        ndp().doubt(nextHop(dst), now);
    }

    // Off-link with no default router: nothing to solicit. This used to
    // send a Neighbor Solicitation for :: and park the frame.
    [[nodiscard]] bool routable(Ipv6Address dst) {
        if(onLink(dst) || !host().v6Router.isUnspecified()) { return true; }
        ++host().stats.ipNoRoute;
        return false;
    }

    // Would a packet from `src` to `dst` leave? The questions dispatchFrame asks, in its order, asked by an answer
    // before it spends a token of its budget and counts itself sent - a refusal is counted once, here, as the send
    // would have counted it (ip_no_source, ip_no_route): Ipv4Layer::canSendTo's twin. A group is on-link, so
    // routable passes it as dispatchFrame does.
    [[NET_COLD]] [[nodiscard]] bool canSendFrom(Ipv6Address const& src,
                                                Ipv6Address const& dst) {
        if(src.isUnspecified()) { return handedOn(unaddressed()); }
        return routable(dst);
    }

    // ::1, out of the hot path: an ordinary source - link-local, global - starts with a nonzero octet.
    [[NET_COLD]] [[nodiscard]] static bool fromLoopback(Ipv6Address const& src) {
        return src.isLoopback();
    }

    // Source addresses that may not appear in a packet arriving from the wire.
    //
    // A multicast source is forbidden outright (RFC 4291 section 2.7: multicast
    // addresses must never appear in the Source Address field). Answering one
    // means our reply is aimed at a whole group rather than a host - free
    // amplification for whoever sent it. The unspecified address is judged with
    // the destination (receive). Nor the loopback address: it "must not be used as the source address in IPv6
    // packets that are sent outside of a single node" (RFC 4291 section 2.5.3); Linux drops it from any interface
    // but loopback (v6.12 net/ipv6/ip6_input.c, ip6_rcv_core), as Ipv4Layer::plausibleSource does 127/8.
    [[NET_HOT]] [[nodiscard]] bool plausibleSource(Ipv6Address src) const {
        if(src.isMulticast() || (src.bytes[0] == std::byte{0} && fromLoopback(src))) {
            return false;
        }
        // It used to be refused here by accident: with no link-local committed
        // yet, `src == v6LinkLocal` was `:: == ::`.
        if(src.isUnspecified()) { return true; }
        if(src == host().v6LinkLocal) { return false; }   // ourselves
        if(host().ownsV6(src)) { return false; }
        return true;
    }

    // `linkMulticast`: the frame came to a group or the broadcast MAC, which no ICMPv6 error may answer (RFC
    // 4443 section 2.4(e.4), (e.5)); this layer does not see the Ethernet header.
    [[NET_HOT]] std::optional<L4In> receive(std::span<std::byte> p,
                                            bool                 linkMulticast,
                                            time_point           now) {
        // Same meaning as the IPv4 side: structural nonsense, as opposed to a
        // packet that is well formed and merely not ours or not supported.
        auto const malformed = [this]() -> std::nullopt_t {
            ++host().stats.framesDroppedMalformed;
            return std::nullopt;
        };

        if(p.size() < Ipv6Header::size) { return malformed(); }
        if((std::to_integer<std::uint8_t>(p[0]) >> 4) != 6) { return malformed(); }

        std::uint16_t const plen = Ipv6Header::payloadLen(p);
        std::size_t const   end  = Ipv6Header::size + plen;
        if(end > p.size()) { return malformed(); }

        Ipv6Address const dst = Ipv6Header::dst(p);
        if(!isForUs(dst)) {
            // Counted here for the same reason it is counted on the IPv4 path.
            // It was not, and the asymmetry meant a device drowning in someone
            // else's IPv6 multicast showed nothing at all in its metrics while
            // the identical IPv4 situation showed a rising counter.
            ++host().stats.framesDroppedNotForUs;
            return std::nullopt;
        }

        // From ::, only to a group. The unspecified address is the source "of any IPv6 packets sent by an
        // initializing host before it has learned its own address" (RFC 4291 section 2.5.2): a duplicate address
        // probe, to a solicited-node group (RFC 4861 section 7.1.1: "If the IP source address is the unspecified
        // address, the IP destination address is a solicited-node multicast address"), an MLD report (RFC 3590),
        // a Router Solicitation (RFC 4861 section 6.3.7) - all to groups. A unicast packet from :: is a martian:
        // whatever answered it would leave TO ::, which "must not be used as the destination address" (same
        // section). Linux has no rule of its own for it (v6.12 net/ipv6/ip6_input.c, ip6_rcv_core); its IPv4 twin
        // is ip_route_input_slow's zeronet martian (Ipv4Layer::fromNowhereAllowed).
        Ipv6Address const src = Ipv6Header::src(p);
        if(!plausibleSource(src) || (src.isUnspecified() && !dst.isMulticast())) {
            ++host().stats.framesDroppedMartian;
            return std::nullopt;
        }

        std::uint8_t const hop = Ipv6Header::hopLimit(p);

        // Walk the extension headers to the upper-layer protocol, strictly in order (RFC 8200 section 4).
        // `nextHeaderAt` is where the current `nh` was read - the IPv6 header's Next Header, then each extension
        // header's first octet: what a Parameter Problem about it points at.
        std::uint8_t nh           = Ipv6Header::nextHeader(p);
        std::size_t  nextHeaderAt = Ipv6Header::nextHeaderOffset;
        std::size_t  off          = Ipv6Header::size;
        while(nh == hopByHopNextHeader || nh == routingNextHeader
              || nh == destinationOptionsNextHeader)
        {
            if(off + 2 > end) { return malformed(); }
            // `std::size_t`, and that is the whole point.
            //
            // This was `std::uint8_t`, so the length was computed as an int and
            // then truncated into a byte. A header length field of 31 gives
            // (31 + 1) * 8 == 256, which is ZERO in a byte - and so does every
            // other multiple of 32 up to 255. `off` then never advances, and if
            // the next-header field at that offset also names a skippable
            // header the loop reads the same two bytes for ever: the device
            // stops answering anything, permanently, and only a reset recovers
            // it.
            //
            // One 62-byte packet from any host on the link was enough, with no
            // prior state and nothing to authenticate against. Found by the
            // frame corpus; `ipv6-hop-by-hop-length-truncates-to-zero`
            // is the reproducer. What bounds this loop now is that `extlen` is
            // at least 8, so `off` always advances towards `end`.
            std::size_t const extlen
              = (static_cast<std::size_t>(std::to_integer<std::uint8_t>(p[off + 1])) + 1) * 8;
            if(off + extlen > end) { return malformed(); }
            // Two headers are refused here (`refuse`): a Hop-by-Hop header anywhere but first, and a
            // Routing header with segments left. 8 octets are there: extlen is at least 8.
            if((nh == hopByHopNextHeader && off != Ipv6Header::size)
               || (nh == routingNextHeader && p[off + 3] != std::byte{0})) [[unlikely]]
            {
                return refuse(p.first(end), nextHeaderAt, off, linkMulticast, now);
            }
            nextHeaderAt = off;
            nh           = std::to_integer<std::uint8_t>(p[off]);
            off += extlen;
        }

        if(nh == fragmentNextHeader) {   // Fragment extension header (8 bytes): reassemble
            if(off + 8 > end) { return malformed(); }
            std::uint8_t const  fragNh = std::to_integer<std::uint8_t>(p[off]);
            std::uint16_t const field  = loadBigEndian<std::uint16_t>(p, off + 2);
            std::size_t const   foff   = static_cast<std::size_t>(field & 0xfff8U);   // bytes
            bool const          more   = (field & 0x1U) != 0;
            std::uint32_t const id     = loadBigEndian<std::uint32_t>(p, off + 4);
            auto const          fdata  = p.subspan(off + 8, end - (off + 8));
            auto out = reasm.reassemble(src, dst, id, fragNh, foff, more, fdata, now, host().stats);
            if(out) {
                out->hopLimit = hop;
                // What RFC 6980 section 5 asks of Neighbor Discovery (Icmpv6.hpp).
                out->fragmented = true;
            }
            return out;
        }
        if(nh != tcpNextHeader && nh != udpNextHeader && nh != icmpv6Protocol) [[unlikely]] {
            return refuse(p.first(end), nextHeaderAt, off, linkMulticast, now);
        }

        return L4In{IpAddr{src}, IpAddr{dst}, nh, p.subspan(off, end - off), hop};
    }

    // ---- path MTU per destination (RFC 8201) -------------------------------
    //
    // IPv6 routers never fragment: a datagram larger than the path is dropped
    // and a Packet Too Big is the only word of it. This layer used to send at
    // Traits::ipMtu whatever came back, and only TCP learned from the report,
    // so a UDP datagram to a destination behind a narrower path was dropped
    // for ever - the same bug the v4 layer had, once fixed on that side only.
    // Same cache as the v4 layer (PathMtuCache.hpp) with
    // the IPv6 floor: RFC 8201 section 4, a node must not reduce its estimate
    // below the IPv6 minimum link MTU, which RFC 8200 section 5 sets at 1280.
    // Icmpv6.hpp feeds it through onPathMtuReport (Icmp.hpp), the same
    // function that feeds the v4 one.
    static constexpr std::uint16_t minPathMtu = 1280;
    PathMtuCache<Ipv6Address, Clock, minPathMtu, static_cast<std::uint16_t>(Traits::ipMtu)>
      pathMtu{};

    void learnPathMtu(Ipv6Address const& dst,
                      std::uint16_t      mtu,
                      time_point         now) {
        pathMtu.learn(dst, mtu, now);
    }

    // The largest upper-layer payload one unfragmented datagram to `dst` may
    // carry right now. Asked by every zero-copy send, hence inlined.
    [[nodiscard]] [[gnu::always_inline]] std::size_t payloadLimit(Ipv6Address const& dst,
                                                                  time_point         now) const {
        // No more than the link carries, where a router said how much that is (host().v6LinkMtu).
        std::size_t const link = host().v6LinkMtu != 0 ? host().v6LinkMtu : Traits::ipMtu;
        return std::min<std::size_t>(pathMtu.mtuFor(dst, now), link) - Ipv6Header::size;
    }

    // Build eth + IPv6 header around `l4` and send it, choosing the source
    // address with the usual rule. Callers that compute an L4 checksum must use
    // the same source: either match host().sourceFor(dst), or use sendFrom.
    [[NET_HOT]] Dispatch send(Ipv6Address                dst,
                              std::uint8_t               nextHeader,
                              std::span<std::byte const> l4,
                              time_point                 now) {
        return sendFrom(host().sourceFor(IpAddr{dst}).v6(), dst, nextHeader, l4, now);
    }

    // Zero-copy variant: pkt.data() is the upper-layer payload; the IPv6 and
    // Ethernet headers are prepended into the packet's headroom. Falls back to
    // the copying path for payloads that need fragmenting. The packet is
    // always consumed.
    // Zero-copy send with an explicit source address. An ICMPv6 echo reply
    // needs this: the reply's source must be the address the request was sent
    // to, and the checksum is computed over it - letting the layer pick a
    // source could produce one the checksum does not match.
    Dispatch sendFrom(Ipv6Address      src,
                      Ipv6Address      dst,
                      std::uint8_t     nextHeader,
                      Packet<Traits>&& pkt,
                      time_point       now) {
        constexpr std::size_t hdr = EthHeader::size + Ipv6Header::size;

        std::size_t const l4len = pkt.size();
        if(l4len > payloadLimit(dst, now) || !pkt.prepend(hdr)) {
            Packet<Traits> const local{std::move(pkt)};
            return sendFrom(src, dst, nextHeader, local.data(), now);
        }
        MacAddress const dmac = dst.isMulticast() ? ipv6MulticastMac(dst) : MacAddress{};
        (void)writeHeaders(pkt.data(), dmac, src, dst, nextHeader, l4len);
        return dispatchFrame(src, dst, std::move(pkt), now);
    }

    // `send` is `sendFrom` with the usual source rule - the same relation the
    // two span overloads have. This used to be a second copy of the whole
    // body differing only in the source argument, which is exactly the twin
    // shape that has drifted here before (the drop counters, the checksum
    // verification); now there is one body to be wrong in.
    [[NET_HOT]] Dispatch send(Ipv6Address      dst,
                              std::uint8_t     nextHeader,
                              Packet<Traits>&& pkt,
                              time_point       now) {
        return sendFrom(host().sourceFor(IpAddr{dst}).v6(), dst, nextHeader, std::move(pkt), now);
    }

    // Send with an explicit source address (used for replies that must come from
    // the exact address that was addressed, e.g. an echo reply).
    Dispatch sendFrom(Ipv6Address                src,
                      Ipv6Address                dst,
                      std::uint8_t               nextHeader,
                      std::span<std::byte const> l4,
                      time_point                 now) {
        MacAddress const dmac = dst.isMulticast() ? ipv6MulticastMac(dst) : MacAddress{};

        // Largest upper-layer payload that fits one datagram on this path.
        std::size_t const limit = payloadLimit(dst, now);

        if(l4.size() <= limit) {
            FrameBuilder<Traits> frame{host()};
            if(!frame) { return Dispatch::refused; }
            FrameWriter writer{frame.bytes()};
            writer.advanceTo(
              writeHeaders(writer.remaining(), dmac, src, dst, nextHeader, l4.size()));
            writer.write(l4);
            if(writer.overflowed()) { return Dispatch::refused; }
            auto const len = writer.written();
            return dispatchFrame(src, dst, std::move(frame), len, now);
        }

        // Oversized: emit Fragment-header (next-header 44) fragments, 8-byte
        // aligned, all sharing one identification. dispatchFrame re-derives
        // the next hop per fragment; nextHop is a pure function of routing
        // state, which nothing in this loop changes, so every fragment still
        // takes the same hop it did when the hop was hoisted out.
        constexpr std::size_t fragmentHeaderSize = 8;   // RFC 8200 section 4.5
        std::size_t const     fmax               = (limit - fragmentHeaderSize) & ~std::size_t{7};
        std::uint32_t const   id                 = fragmentIdentification();
        Dispatch              outcome            = Dispatch::sent;
        for(std::size_t off = 0; off < l4.size(); off += fmax) {
            std::size_t const chunk = std::min(fmax, l4.size() - off);
            bool const        more  = (off + chunk) < l4.size();

            FrameBuilder<Traits> frame{host()};
            if(!frame) { return Dispatch::refused; }
            FrameWriter writer{frame.bytes()};
            writer.advanceTo(writeHeaders(writer.remaining(),
                                          dmac,
                                          src,
                                          dst,
                                          fragmentNextHeader,
                                          fragmentHeaderSize + chunk));
            auto const fragment = writer.carve(fragmentHeaderSize);
            fragment[0]         = static_cast<std::byte>(nextHeader);
            fragment[1]         = std::byte{0};
            storeBigEndian<std::uint16_t>(
              fragment,
              2,
              static_cast<std::uint16_t>((off & 0xfff8U) | (more ? 1U : 0U)));
            storeBigEndian<std::uint32_t>(fragment, 4, id);
            writer.write(l4.subspan(off, chunk));
            if(writer.overflowed()) { return Dispatch::refused; }
            auto const len = writer.written();
            outcome        = worse(dispatchFrame(src, dst, std::move(frame), len, now), outcome);
        }
        return outcome;
    }

private:
    std::reference_wrapper<HostContext<Traits>>        host_;
    std::reference_wrapper<NdpResolver<Clock, Traits>> ndp_;

    // The Identification of a datagram we fragment. RFC 8200 section 4.5: it "must be different than that of any
    // other fragmented packet sent recently with the same Source Address and Destination Address". RFC 7739
    // section 4: behind a stateless translator only the low-order 16 bits of it reach the IPv4 host (RFC 7915
    // section 5.1.1, as RFC 6145 had it: the IPv4 Identification is "Copied from the low-order 16 bits in the
    // Identification field in the Fragment Header"), and such a host's address looks like any other, so those 16
    // bits have to differ on their own. Two keyed permutations (keyedPermutation16, Isn.hpp) of the count of
    // datagrams fragmented so far, one per half:
    //   - the low half is the count's low 16 bits, its place in a cycle of 2^16, through the permutation of
    //     Ipv4Layer::fragmentIdentification under a tweak of its own: no value comes twice within 2^16 fragmented
    //     datagrams in a row, wherever the row starts. Whatever does that repeats with the count's low 16 bits -
    //     the row one datagram later holds the same values, so the datagram 2^16 on has the low half of this one.
    //     Its own tweak: our IPv4 identifications say nothing about these.
    //   - the high half is the count's high 16 bits, its cycle, through a permutation the place selects: two
    //     datagrams 2^16 apart share the low half and differ in this one, so no Identification comes twice within
    //     2^32 fragmented datagrams, as with the permutation of all 32 bits this was; and the high halves of one
    //     cycle say nothing about those of the next.
    // Keyed, so neither half says anything about the count. RFC 7739 section 3: the bare counter before - 1, 2, 3
    // on every device - let an off-path host forge a fragment into the reassembly of ours, and one shared counter
    // behind a per-destination offset (section 5.3 with a single counter) would still tell a destination, by the
    // difference of two values it receives, how many datagrams went to others in between; section 5.3's remedy,
    // thousands of counters, is RAM a device does not have. A random value (section 5.2) repeats in 16 bits within
    // a few hundred datagrams, and so did the low half of the 32-bit permutation. What is left: whoever has seen
    // the 2^16 low halves of one cycle in order - any host we sent 65536 fragmented datagrams in a row, natively or
    // through a translator - knows those of the next: how many went elsewhere between two it receives (modulo
    // 2^16), and the 16 bits a translated host sees of ours; the full 32 bits to a host reached natively still need
    // the high half. Sixteen SipHash calls on 8
    // bytes per fragmented datagram, no state beyond the counter.
    [[nodiscard]] std::uint32_t fragmentIdentification() {
        std::uint32_t const count = ++fragId;
        auto const          place = static_cast<std::uint16_t>(count);
        std::uint16_t const low   = keyedPermutation16(host().secret, fragmentLowTweak, place);
        std::uint16_t const high  = keyedPermutation16(host().secret,
                                                       fragmentHighTweak(place),
                                                       static_cast<std::uint16_t>(count >> 16));
        return (std::uint32_t{high} << 16) | low;
    }

    // "V6FRAG": the tweak of the low half's permutation, not the IPv4 layer's "V4FRAG".
    static constexpr std::array<std::byte, 6> fragmentLowTweak{std::byte{'V'},
                                                               std::byte{'6'},
                                                               std::byte{'F'},
                                                               std::byte{'R'},
                                                               std::byte{'A'},
                                                               std::byte{'G'}};

    // "V6HI" and the place in the cycle: the tweak of the high half's permutation, one for every place.
    [[nodiscard]] static constexpr std::array<std::byte,
                                              6>
    fragmentHighTweak(std::uint16_t place) {
        return {std::byte{'V'},
                std::byte{'6'},
                std::byte{'H'},
                std::byte{'I'},
                static_cast<std::byte>(place >> 8),
                static_cast<std::byte>(place)};
    }

    [[nodiscard]] NdpResolver<Clock,
                              Traits>&
    ndp() const {
        return ndp_.get();
    }

    // The walk stopped at the header at `header`, named by the Next Header field at `field`, and the packet is
    // discarded, counted and - but for No Next Header - answered with a Parameter Problem. The value at `field`
    // says why; Hop-by-Hop and Routing come only from inside the walk (it never ends on either):
    //   - Hop-by-Hop not first. RFC 8200 section 4.1: it is "restricted to appear immediately after an IPv6
    //     header only"; section 4: a Next Header of zero in any other header is answered as an unrecognised
    //     one - code 1, pointing at `field`.
    //   - A Routing header with segments left. Section 4.4, a Routing Type the node does not recognise:
    //     Segments Left 0, "ignore the Routing header and proceed"; otherwise "discard the packet and send an
    //     ICMP Parameter Problem, Code 0 ... pointing to the unrecognized Routing Type" (`header` + 2). Every
    //     type is one here - this host routes none - and RFC 5095 section 3 has RH0 processed exactly so.
    //   - Any other value: a next header no layer here takes. Section 4: "discard the packet and send an ICMP
    //     Parameter Problem message ... with an ICMP Code value of 1 ... and the ICMP Pointer field containing
    //     the offset of the unrecognized value". No Next Header (section 4.7) is no error, only counted.
    // One function for the three, so the two places that call it share one call.
    [[NET_COLD]] std::nullopt_t refuse(std::span<std::byte const> packet,
                                       std::size_t                field,
                                       std::size_t                header,
                                       bool                       linkMulticast,
                                       time_point                 now) {
        auto const nextHeader = std::to_integer<std::uint8_t>(packet[field]);
        if(nextHeader == routingNextHeader) {
            ++host().stats.ipv6ExtHeadersRefused;
            sendParameterProblem(packet,
                                 icmp6::erroneousHeaderField,
                                 header + 2,
                                 linkMulticast,
                                 now);
        } else if(nextHeader == hopByHopNextHeader) {
            ++host().stats.ipv6ExtHeadersRefused;
            sendParameterProblem(packet, icmp6::unrecognizedNextHeader, field, linkMulticast, now);
        } else {
            ++host().stats.ipUnknownProtocol;
            if(nextHeader != noNextHeader) {
                sendParameterProblem(packet,
                                     icmp6::unrecognizedNextHeader,
                                     field,
                                     linkMulticast,
                                     now);
            }
        }
        return std::nullopt;
    }

    // ICMPv6 Parameter Problem (RFC 4443 section 3.4) about `invoking`, the received packet from its IPv6
    // header to its payload's end: type 4, `code`, the `pointer` to the offending octet, then as much of the
    // packet as keeps the error within the minimum IPv6 MTU (section 2.4(c); RFC 8200 section 5: 1280), from
    // the address it was sent to (section 2.2(a)). Section 2.4(e) names what is never answered - a packet to a
    // multicast address, or in a link-layer multicast or broadcast frame (its exception is code 2, which this
    // host never sends), an ICMPv6 error or Redirect, a source that is no single node (::) - and 2.4(f) the
    // rate limit: the error budget the Port Unreachable draws on (L3.hpp), counted the same way.
    [[NET_COLD]] void sendParameterProblem(std::span<std::byte const> invoking,
                                           std::uint8_t               code,
                                           std::size_t                pointer,
                                           bool                       linkMulticast,
                                           time_point                 now) {
        Ipv6Address const peer = Ipv6Header::src(invoking);
        Ipv6Address const us   = Ipv6Header::dst(invoking);
        // A source of :: is a group's (receive): the first test refuses it.
        if(us.isMulticast() || linkMulticast || carriesIcmpv6Error(invoking)) { return; }
        // One that cannot leave spends no token and is not counted as sent.
        if(!canSendFrom(us, peer)) { return; }
        if(!errorBudget.allow(now)) {
            ++host().stats.icmpv6ErrorsRateLimited;
            return;
        }
        constexpr std::size_t headerBytes = 8;   // type, code, checksum, pointer
        std::size_t const     room   = std::min<std::size_t>(minPathMtu, pathMtu.mtuFor(peer, now))
                                     - Ipv6Header::size - headerBytes;
        std::size_t const     length = headerBytes + std::min(invoking.size(), room);
        std::size_t const     frameLength = EthHeader::size + Ipv6Header::size + length;
        FrameBuilder<Traits>  frame{host(), frameLength};
        if(!frame) { return; }
        auto const message
          = writeHeaders(frame.bytes(), MacAddress{}, us, peer, icmpv6Protocol, length)
              .first(length);
        message[0] = static_cast<std::byte>(icmp6::parameterProblem);
        message[1] = static_cast<std::byte>(code);
        storeBigEndian<std::uint16_t>(message, 2, 0);
        storeBigEndian<std::uint32_t>(message, 4, static_cast<std::uint32_t>(pointer));
        std::ranges::copy(invoking.first(length - headerBytes), message.begin() + headerBytes);
        storeBigEndian<std::uint16_t>(
          message,
          2,
          l4ChecksumV6(us, peer, icmpv6Protocol, std::span<std::byte const>{message}));
        if(handedOn(dispatchFrame(us, peer, std::move(frame), frameLength, now))) {
            ++host().stats.icmpv6ErrorsSent;
        }
    }

    // RFC 4443 section 2.4(e.1), (e.2): does `packet` carry an ICMPv6 error message (type below 128) or a
    // Redirect? The upper layer is found past the Hop-by-Hop, Routing and Destination Options headers and a Fragment
    // header of offset 0; behind a later piece's, a truncated header or an unknown one there is no ICMPv6 message to
    // see.
    [[nodiscard]] static bool carriesIcmpv6Error(std::span<std::byte const> packet) {
        std::uint8_t nh  = Ipv6Header::nextHeader(packet);
        std::size_t  off = Ipv6Header::size;
        // Every extension header is walked, wherever it stands, and a Fragment header of offset 0 too (an atomic
        // fragment, RFC 6946, or a first piece): the error is the packet's, however malformed its chain - Linux's
        // is_ineligible walks it so (v6.12 net/ipv6/icmp.c, ipv6_skip_exthdr).
        while(nh == hopByHopNextHeader || nh == routingNextHeader
              || nh == destinationOptionsNextHeader || nh == fragmentNextHeader)
        {
            bool const piece = nh == fragmentNextHeader;
            if(off + (piece ? 4 : 2) > packet.size()) { return false; }
            if(piece && (loadBigEndian<std::uint16_t>(packet, off + 2) & 0xfff8U) != 0) {
                return false;
            }
            nh = std::to_integer<std::uint8_t>(packet[off]);
            off += piece
                   ? 8
                   : (static_cast<std::size_t>(std::to_integer<std::uint8_t>(packet[off + 1])) + 1)
                       * 8;
        }
        if(nh != icmpv6Protocol || off >= packet.size()) { return false; }
        auto const type = std::to_integer<std::uint8_t>(packet[off]);
        return type < 128 || type == icmp6::redirect;
    }

    // The Ethernet and IPv6 headers at the front of `out`; returns what
    // follows them. The three send paths (zero-copy, single frame, fragment)
    // differ only in these arguments - the twin of Ipv4Layer::writeHeaders,
    // and inlined for the same reason: the zero-copy send is every UDP
    // datagram's path, where a call measured 5 % of throughput on v4.
    [[nodiscard]] [[gnu::always_inline]] std::span<std::byte>
    writeHeaders(std::span<std::byte> out,
                 MacAddress const&    dmac,
                 Ipv6Address const&   src,
                 Ipv6Address const&   dst,
                 std::uint8_t         nextHeader,
                 std::size_t          payloadLength) const {
        return Ipv6Header::write(EthHeader::write(out, dmac, host().mac, EtherType::ipv6),
                                 src,
                                 dst,
                                 nextHeader,
                                 static_cast<std::uint16_t>(payloadLength),
                                 Traits::ipv6HopLimit);
    }

    // Hand a finished frame to the link the right way for the destination -
    // the v6 spelling of Ipv4Layer::dispatchFrame. A multicast frame already
    // carries its derived MAC (written into the Ethernet header when the
    // frame was built, RFC 2464 section 7), so it goes straight out; unicast
    // goes through the neighbour cache, which may park the packet itself -
    // not a copy - until the address resolves. This ternary used to be
    // spelled out at every send site, and a fix landing in one copy but not
    // the others is exactly how the v4/v6 halves of this stack have drifted
    // before. Always inlined: on every zero-copy datagram's path.
    //
    // `src`, the source the frame carries, is asked first: the unspecified address goes out only on a duplicate
    // address probe and an MLD message before the link-local address is ours (RFC 4862 section 5.4.2, RFC 3590
    // section 4), and those are built and sent by sendDadNs and sendMld, never through here. Anything else from ::
    // is refused and counted (unaddressed) - a datagram source selection found no address for: none for the scope
    // of its destination while the link-local address is under test (Slaac's restart after a link change), or a
    // connection's or a request's address that is no address.
    [[gnu::always_inline]] Dispatch dispatchFrame(Ipv6Address const& src,
                                                  Ipv6Address const& dst,
                                                  Packet<Traits>&&   pkt,
                                                  time_point         now) {
        if(src.isUnspecified()) [[unlikely]] { return unaddressed(); }
        if(dst.isMulticast()) {
            return host().sendPacket(std::move(pkt)) ? Dispatch::sent : Dispatch::refused;
        }
        if(!routable(dst)) { return Dispatch::refused; }
        return ndp().sendResolved(nextHop(dst), std::move(pkt), now);
    }

    // FrameBuilder variant: nothing is copied on either path - the frame
    // leaves the builder sized to what was written and takes the one path
    // above, to the driver or into the neighbour cache.
    [[NET_HOT]] Dispatch dispatchFrame(Ipv6Address const&     src,
                                       Ipv6Address const&     dst,
                                       FrameBuilder<Traits>&& builder,
                                       std::size_t            len,
                                       time_point             now) {
        return dispatchFrame(src, dst, builder.take(len), now);
    }

    // No address to send from (dispatchFrame): Ipv4Layer::unaddressed's twin, on the same counter.
    [[NET_COLD]] Dispatch unaddressed() {
        ++host().stats.ipNoSource;
        return Dispatch::refused;
    }
};

}   // namespace Kvasir::Net

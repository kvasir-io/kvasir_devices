#pragma once
#include "kvasir/Net/Arp.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Ethernet.hpp"
#include "kvasir/Net/FragmentReassembly.hpp"
#include "kvasir/Net/FrameBuilder.hpp"
#include "kvasir/Net/FrameWriter.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/PathMtuCache.hpp"
#include "kvasir/Net/TokenBucket.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <ranges>
#include <span>
#include <utility>

namespace Kvasir::Net {

// Icmpv6 lives here rather than in a v6-only header so that both families
// dispatch on one enumeration.
enum class IpProto : std::uint8_t { icmp = 1, igmp = 2, tcp = 6, udp = 17, icmpv6 = 58 };

// Ethernet multicast MAC for an IPv4 group: 01:00:5e + low 23 bits of the
// group (RFC 1112 section 6.4). The free-function spelling mirrors
// ipv6MulticastMac (Ethernet.hpp).
[[nodiscard]] constexpr MacAddress ipv4MulticastMac(Ipv4Address group) {
    return group.toMulticastMac();
}

inline constexpr Ipv4Address limitedBroadcast{"255.255.255.255"};
inline constexpr Ipv4Address allHostsMulticast{"224.0.0.1"};
// The all-routers group, where an IGMPv2 Leave Group goes (RFC 2236 section 3); ff02::2 is its v6 twin.
inline constexpr Ipv4Address ipv4AllRoutersMulticast{"224.0.0.2"};

// IGMPv2 message types (RFC 2236 section 2.1).
namespace igmp {
    inline constexpr std::uint8_t membershipQuery    = 0x11;
    inline constexpr std::uint8_t v2MembershipReport = 0x16;
    inline constexpr std::uint8_t leaveGroup         = 0x17;
}   // namespace igmp

struct Ipv4Header {
    static constexpr std::size_t minSize = 20;
    // A fallback for callers that do not care. The POLICY lives in
    // `Traits::ipv4DefaultTtl`, which every layer call site passes explicitly -
    // the same shape as Traits::ipv6HopLimit on the v6 side, which was a knob
    // while this was hard-coded.
    static constexpr std::uint8_t defaultTtl = 64;

    // Field offsets (RFC 791).
    static constexpr std::size_t totalLengthOffset = 2;
    static constexpr std::size_t identOffset       = 4;
    static constexpr std::size_t flagsOffset       = 6;
    static constexpr std::size_t ttlOffset         = 8;
    static constexpr std::size_t protocolOffset    = 9;
    static constexpr std::size_t checksumOffset    = 10;
    static constexpr std::size_t sourceOffset      = 12;
    static constexpr std::size_t destinationOffset = 16;

    // Flag bits within the flags/fragment-offset word (RFC 791 section 3.1).
    static constexpr std::uint16_t flagDontFragment   = 0x4000;
    static constexpr std::uint16_t flagMoreFragments  = 0x2000;
    static constexpr std::uint16_t fragmentOffsetMask = 0x1fff;

    // Option types, the octet whole (RFC 791 section 3.1: copied flag, class, number).
    static constexpr std::uint8_t optionEndOfList         = 0;
    static constexpr std::uint8_t optionNoOperation       = 1;
    static constexpr std::uint8_t optionLooseSourceRoute  = 131;
    static constexpr std::uint8_t optionStrictSourceRoute = 137;

    enum class Options : std::uint8_t { accepted, sourceRouted, malformed };

    // What a received header's options - the octets between the fixed 20 and the IHL - make of the datagram.
    // RFC 791 section 3.1: an option is a single type octet (End of Option List, No Operation), or a type
    // octet, a length octet that "counts the option-type octet and the option-length octet as well as the
    // option-data octets", and the data; End of Option List ends the list, and what follows it is padding.
    // RFC 1122 section 3.2.1.8: "The IP layer must not crash as the result of an option length that is
    // outside the possible range" - a length below 2 or past the header, or no room for the length octet,
    // is malformed. Any other option is ignored, as that section asks of options a layer does not
    // understand; the source routes are not: RFC 7126 sections 4.3.5 and 4.4.5 make "drop" the default for
    // LSRR and SSRR. That default is the only setting here - this host does not route, nor does it reverse
    // the recorded route for its replies (RFC 1122 section 3.2.1.8(c) asks a host to).
    [[nodiscard]] static constexpr Options screenOptions(std::span<std::byte const> options) {
        std::size_t at = 0;
        while(at < options.size()) {
            auto const type = std::to_integer<std::uint8_t>(options[at]);
            if(type == optionEndOfList) { break; }
            if(type == optionNoOperation) {
                ++at;
                continue;
            }
            if(options.size() - at < 2) { return Options::malformed; }
            auto const length = std::to_integer<std::size_t>(options[at + 1]);
            if(length < 2 || length > options.size() - at) { return Options::malformed; }
            if(type == optionLooseSourceRoute || type == optionStrictSourceRoute) {
                return Options::sourceRouted;
            }
            at += length;
        }
        return Options::accepted;
    }

    // Every field read below lives in the fixed 20-byte part of the header, so
    // the accessors take exactly that: the length they depend on is carried by
    // the extent instead of being left to each caller to remember, and a
    // datagram too short to hold a header cannot be passed to them at all.
    // What sits past the fixed part - options, payload - is addressed off
    // headerLength, on the whole datagram.
    [[nodiscard]] static constexpr std::uint8_t version(ByteField<minSize> header) {
        return static_cast<std::uint8_t>(std::to_integer<std::uint8_t>(header[0]) >> 4);
    }

    // The IHL field counts 32-bit words; callers want the byte length of the
    // header (options included), so that is what this returns.
    [[nodiscard]] static constexpr std::size_t headerLength(ByteField<minSize> header) {
        return static_cast<std::size_t>(std::to_integer<std::uint8_t>(header[0]) & 0x0f) * 4;
    }

    [[nodiscard]] static constexpr std::uint16_t totalLength(ByteField<minSize> header) {
        return loadBigEndian<std::uint16_t>(header, totalLengthOffset);
    }

    [[nodiscard]] static constexpr std::uint16_t identification(ByteField<minSize> header) {
        return loadBigEndian<std::uint16_t>(header, identOffset);
    }

    [[NET_WARM]] [[nodiscard]] static constexpr std::uint16_t
    flagsAndFragmentOffset(ByteField<minSize> header) {
        return loadBigEndian<std::uint16_t>(header, flagsOffset);
    }

    [[nodiscard]] static constexpr bool dontFragment(ByteField<minSize> header) {
        return (flagsAndFragmentOffset(header) & flagDontFragment) != 0;
    }

    [[nodiscard]] static constexpr bool moreFragments(ByteField<minSize> header) {
        return (flagsAndFragmentOffset(header) & flagMoreFragments) != 0;
    }

    // Fragment offset in 8-byte units, exactly as it sits on the wire -
    // multiply by 8 for a byte offset (FragmentReassembly does).
    [[nodiscard]] static constexpr std::uint16_t fragmentOffsetUnits(ByteField<minSize> header) {
        return static_cast<std::uint16_t>(flagsAndFragmentOffset(header) & fragmentOffsetMask);
    }

    [[nodiscard]] static constexpr std::uint8_t timeToLive(ByteField<minSize> header) {
        return std::to_integer<std::uint8_t>(header[ttlOffset]);
    }

    [[nodiscard]] static constexpr std::uint8_t protocol(ByteField<minSize> header) {
        return std::to_integer<std::uint8_t>(header[protocolOffset]);
    }

    [[nodiscard]] static constexpr std::uint16_t headerChecksum(ByteField<minSize> header) {
        return loadBigEndian<std::uint16_t>(header, checksumOffset);
    }

    [[nodiscard]] static constexpr Ipv4Address src(ByteField<minSize> header) {
        return Ipv4Address{header.subspan<sourceOffset, 4>()};
    }

    [[nodiscard]] static constexpr Ipv4Address dst(ByteField<minSize> header) {
        return Ipv4Address{header.subspan<destinationOffset, 4>()};
    }

    // Writes a 20-byte header (no options) at the front of `frame`, computes
    // the header checksum, and returns what follows the header.
    [[NET_WARM]]
    static std::span<std::byte> write(std::span<std::byte> frame,
                                      Ipv4Address          source,
                                      Ipv4Address          destination,
                                      IpProto              protocol,
                                      std::uint16_t        payloadLen,
                                      std::uint16_t        ident,
                                      std::uint16_t flagsOff = flagDontFragment,   // offset 0
                                      std::uint8_t  ttl      = defaultTtl) {
        auto const header = frame.first(minSize);
        header[0]         = static_cast<std::byte>(0x45);   // version 4, IHL 5
        header[1]         = static_cast<std::byte>(0x00);   // DSCP/ECN
        storeBigEndian<std::uint16_t>(header,
                                      totalLengthOffset,
                                      static_cast<std::uint16_t>(minSize + payloadLen));
        storeBigEndian<std::uint16_t>(header, identOffset, ident);
        storeBigEndian<std::uint16_t>(header, flagsOffset, flagsOff);
        header[ttlOffset]      = static_cast<std::byte>(ttl);
        header[protocolOffset] = static_cast<std::byte>(std::to_underlying(protocol));
        storeBigEndian<std::uint16_t>(header, checksumOffset, 0);
        std::ranges::copy(source.octets, header.begin() + sourceOffset);
        std::ranges::copy(destination.octets, header.begin() + destinationOffset);
        storeBigEndian<std::uint16_t>(header,
                                      checksumOffset,
                                      ipChecksum(std::span<std::byte const>{header}));
        return frame.subspan(minSize);
    }
};

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct Ipv4Layer {
    using time_point = typename Clock::time_point;

    // Identification for datagrams we will never fragment (DF set, offset 0,
    // no MF). RFC 6864 section 4.1: the field is meaningless for those, and
    // MUST NOT be used for anything else - so it is sent as zero.
    //
    // The alternative, a global counter, is what a stack ends up with by
    // accident, and it leaks: the value increments once per packet the device
    // sends *to anyone*, so an attacker can count our traffic to third parties
    // and use us as an idle-scan reflector to port-scan someone else in our
    // name. nmap reports it as `TI=I` in the OS fingerprint.
    static constexpr std::uint16_t atomicIdent = 0;

    // How many datagrams this layer has fragmented: the counter of fragmentIdentification().
    std::uint16_t fragCount{0};

    // Fragment reassembly, several datagrams at a time. See
    // FragmentReassembly.hpp for why more than one context is not optional.
    IpReassemblerFor<Ipv4Address, std::uint16_t, Clock, Traits> reasm{};

    Ipv4Layer(HostContext<Traits>& h,
              ArpResolver<Clock,
                          Traits>& a)
      : host_{h}
      , arp_{a} {}

    // Public: required by L3.hpp which accesses v4().host().ip.
    [[nodiscard]] HostContext<Traits>& host() const { return host_.get(); }

    [[nodiscard]] [[NET_HOT]] bool sameSubnet(Ipv4Address a,
                                              Ipv4Address b) const {
        return ((toUint32(a) ^ toUint32(b)) & toUint32(host().subnet)) == 0;
    }

    [[nodiscard]] [[NET_HOT]] Ipv4Address nextHop(Ipv4Address dst) const {
        if(sameSubnet(host().ip, dst)) { return dst; }
        return host().gateway;
    }

    // Whether a frame waits in the neighbour cache for the next hop towards `dst` (NeighborCache::pendingFor).
    [[nodiscard]] bool waitsForNeighbour(Ipv4Address dst) const {
        return arp().pendingFor(nextHop(dst));
    }

    // Whether nothing sent to `dst` now would wait in the neighbour cache: the next hop towards it is known, or there
    // is none to know. Asked for when it is not (NeighborCache::resolve).
    [[NET_COLD]] [[nodiscard]] bool neighbourKnown(Ipv4Address               dst,
                                                   std::chrono::milliseconds waited,
                                                   time_point                now) {
        Ipv4Address const hop = nextHop(dst);
        if(!host().hasIp() || hop.isUnspecified()) { return true; }
        return arp().resolve(hop, waited, now);
    }

    // Advice from above that what was sent to `dst` arrived: the next hop towards it is reachable
    // (NeighborCache::confirm).
    void confirmReachable(Ipv4Address dst,
                          time_point  now) {
        arp().confirm(nextHop(dst), now);
    }

    // Advice from above that nothing answers what is sent to `dst`: the next hop towards it is asked
    // (NeighborCache::doubt).
    void doubtReachable(Ipv4Address dst,
                        time_point  now) {
        arp().doubt(nextHop(dst), now);
    }

    // Whether `dst` is a broadcast on this link: 255.255.255.255, or the
    // subnet-directed broadcast of our own network. Neither has a host to
    // ARP for; the frame goes to ff:ff:ff:ff:ff:ff. Falling through to ARP
    // asks the link who has 255.255.255.255, parks the frame, and drops it
    // after the retries - so no application could send a broadcast at all.
    [[nodiscard]] bool isBroadcast(Ipv4Address dst) const {
        if(toUint32(dst) == 0xffff'ffffU) { return true; }
        if(host().hasIp() && toUint32(host().subnet) != 0
           && toUint32(dst) == (toUint32(host().ip) | ~toUint32(host().subnet)))
        {
            return true;
        }
        return false;
    }

    // How a destination's hardware address is found. One decision, made in
    // one place: the three dispatch paths below used to each spell the
    // multicast test and fall through to ARP for everything else.
    enum class Route : std::uint8_t { derivedMulticast, broadcast, resolve, none };

    [[NET_WARM]] [[nodiscard]] Route routeFor(Ipv4Address dst) const {
        // First, whatever the destination: every datagram leaves from host().ip.
        if(!host().hasIp()) [[unlikely]] { return unaddressed(); }
        if(isMulticast(dst)) { return Route::derivedMulticast; }
        if(isBroadcast(dst)) { return Route::broadcast; }
        if(!sameSubnet(host().ip, dst) && host().gateway.isUnspecified()) {
            // Off-link and nowhere to send it. This used to ARP for 0.0.0.0
            // and burn a parking slot on every datagram.
            ++host().stats.ipNoRoute;
            return Route::none;
        }
        return Route::resolve;
    }

    // No address of ours to send from: before the first lease, and from a NAK or an expired lease on (DhcpClient
    // sets host().ip to 0.0.0.0 and keeps the gateway, the mask and the resolver). RFC 1122 section 3.2.1.3: "When a
    // host sends any datagram, the IP source address MUST be one of its own IP addresses", and 0.0.0.0 "MUST NOT be
    // sent, except as a source address as part of an initialization procedure by which the host learns its own IP
    // address" - the DHCP client's own messages, which leave through sendWithMac and never come here. Refused, as a
    // send to nowhere is: the resolver's retransmissions after a lease ran out left from 0.0.0.0 to the old resolver,
    // through the gateway that stayed. The sender sees `false` (the socket SendResult::refused) and asks again on its
    // own schedule - an address back, and its next datagram leaves from it.
    [[NET_COLD]] [[nodiscard]] Route unaddressed() const {
        ++host().stats.ipNoSource;
        return Route::none;
    }

    // Would a datagram to `dst` leave? The question dispatchFrame asks (routeFor), asked by an answer before it spends
    // a token of its budget and counts itself sent - a refusal is counted once, here, as the send would have counted
    // it (ip_no_source, ip_no_route). Asked before, not read from the send's Dispatch after: the token is spent first.
    [[NET_COLD]] [[nodiscard]] bool canSendTo(Ipv4Address dst) const {
        return routeFor(dst) != Route::none;
    }

    static constexpr MacAddress broadcastMac{"ff:ff:ff:ff:ff:ff"};

    // 224.0.0.0/4. A multicast destination has no host to ask: the hardware
    // address is derived from the group itself (RFC 1112 section 6.4), so
    // trying to resolve it would park the frame forever waiting for a reply
    // nobody is going to send.
    [[NET_WARM]]
    static bool isMulticast(Ipv4Address a) {
        return (toUint32(a) & 0xf000'0000U) == 0xe000'0000U;
    }

    // Nothing is for 0.0.0.0, with or without an address of ours. RFC 1122 section 3.2.1.3 (a): { 0, 0 } "MUST NOT
    // be sent, except as a source address" - and while the host has no address, `host().ip` IS 0.0.0.0, so the
    // first line used to take it as ours: such a datagram reached sockets, took a half-open slot and was answered.
    // The directed subnet broadcast, the same: under the mask kept after a lease ran out, 0.0.0.255 had all host
    // bits set on "our" subnet 0.0.0.0. Linux takes 0.0.0.0 only from 0.0.0.0, as a broadcast, and from any other
    // source as a martian destination (v6.12 net/ipv4/route.c, ip_route_input_slow). The 4.2BSD forms with 0
    // for -1 (RFC 1122 section 3.3.6, a SHOULD) are not taken - a stated deviation (docs/Net/Ipv4.md). While
    // unaddressed the limited broadcast, all-hosts and the joined groups still are: DHCP asks for broadcast replies.
    [[NET_HOT]] [[nodiscard]] bool isForUs(Ipv4Address dst) const {
        if(dst == host().ip) { return host().hasIp(); }
        if(dst == limitedBroadcast) { return true; }
        if(dst == allHostsMulticast) { return true; }        // all-hosts (IGMP queries)
        if(host().v4Groups.contains(dst)) { return true; }   // a multicast group we joined
        // directed subnet broadcast: host bits all ones
        bool const subnetBcast = (toUint32(dst) | toUint32(host().subnet)) == 0xffff'ffffU;
        return subnetBcast && host().hasIp() && sameSubnet(host().ip, dst);
    }

    // Source addresses that cannot legitimately appear in a packet arriving
    // from the wire. Dropping them early is what stops a peer from claiming to
    // be us (and short-circuiting anything that trusts the source), and from
    // using a broadcast or multicast source address to make our replies fan out
    // to a whole subnet.
    [[NET_HOT]] [[nodiscard]] bool plausibleSource(Ipv4Address src) const {
        if(host().hasIp() && src == host().ip) { return false; }   // we are not out there
        std::uint32_t const value = toUint32(src);
        if((value & 0xff00'0000U) == 0x7f00'0000U) { return false; }   // loopback on the wire
        // Multicast/reserved as source; 255.255.255.255 is >= this too.
        if(value >= 0xe000'0000U) { return false; }
        // The broadcast address of our own subnet. RFC 1122 section 3.2.1.3 (e): "Directed broadcast to the
        // specified subnet. It MUST NOT be used as a source address" - and an answer to it goes to every station
        // of the link. A subnet with fewer than two bits for the host has none: of a 31-bit one both addresses
        // "MUST be interpreted as host addresses" (RFC 3021 section 2.1).
        std::uint32_t const hostBits = ~toUint32(host().subnet);
        // 0.0.0.0 is judged with the destination (fromNowhereAllowed): a DHCP client has no address yet.
        return !(host().hasIp() && hostBits > 1 && (value & hostBits) == hostBits
                 && sameSubnet(host().ip, src));
    }

    // May a datagram from 0.0.0.0 go to `dst`? Only what a host without an address sends: 0.0.0.0 "MUST NOT be
    // sent, except as a source address as part of an initialization procedure by which the host learns its own IP
    // address" (RFC 1122 section 3.2.1.3 (a)) - DHCP to the limited broadcast (RFC 2131 section 4.1). Linux takes
    // it to the limited broadcast only (v6.12 net/ipv4/route.c, ip_route_input_slow: "Accept zero addresses only
    // to limited broadcast", ipv4_is_zeronet(saddr) -> martian_source), and to a group only to one in
    // 224.0.0.0/24 or as IGMP (ip_mc_validate_source) - the same here. Every other datagram from there is a
    // martian, to our address and to our subnet's broadcast address too: whatever answered it - an echo reply, a
    // Port Unreachable, a reset, an application - would leave TO 0.0.0.0 through the gateway, which "MUST NOT be
    // sent". 0.0.0.0 alone, not 0.0.0.0/8: ipv4_is_zeronet is `addr == 0` (v6.12 include/linux/in.h), and Linux
    // takes the rest of 0.0.0.0/8 like any unicast source. Out of line: a frame from 0.0.0.0 is the rare one.
    [[NET_COLD]] [[nodiscard]] static bool fromNowhereAllowed(Ipv4Address  dst,
                                                              std::uint8_t proto) {
        if(dst == limitedBroadcast) { return true; }
        if(!isMulticast(dst)) { return false; }
        return (toUint32(dst) & 0xffff'ff00U) == 0xe000'0000U
            || proto == std::to_underlying(IpProto::igmp);
    }

    // True when the datagram currently being handled was sent to our own
    // unicast address rather than to a broadcast or multicast group.
    [[nodiscard]] bool destinationWasUnicast() const { return lastDstWasUnicast_; }

    // Budget for replies the stack emits *because* a remote peer asked (ICMP
    // echo). Shared by v4 ICMP; see TokenBucket.hpp for why it exists.
    TokenBucket<Clock> replyBudget{Traits::icmpReplyRate};
    // Budget for ICMP errors (Destination Unreachable ...), separate from the
    // reply budget so neither flood can spend the other's allowance.
    TokenBucket<Clock> errorBudget{Traits::icmpErrorRate};

    // Validate and demultiplex an inbound IPv4 datagram (the Ethernet payload).
    [[NET_HOT]] std::optional<L4In> receive(std::span<std::byte> datagram,
                                            time_point           now) {
        // The four structural checks below are what `frames_dropped_malformed`
        // means: too short, wrong version, an IHL that does not fit a header,
        // a total length the frame cannot contain - and a fifth after the
        // checksum, an option whose length cannot be (optionsRefused). Every OTHER reason this
        // function returns nothing has its own counter, which is what makes it
        // safe to count all of these as one thing.
        auto const malformed = [this]() -> std::nullopt_t {
            ++host().stats.framesDroppedMalformed;
            return std::nullopt;
        };

        if(datagram.size() < Ipv4Header::minSize) { return malformed(); }
        auto const header = std::span<std::byte const>{datagram}.first<Ipv4Header::minSize>();
        if(Ipv4Header::version(header) != 4) { return malformed(); }
        std::size_t const ihl = Ipv4Header::headerLength(header);
        if(ihl < Ipv4Header::minSize || datagram.size() < ihl) { return malformed(); }

        std::uint16_t const total = Ipv4Header::totalLength(header);
        if(total < ihl || total > datagram.size()) { return malformed(); }

        // Options are covered too, so the checksum runs over the whole header
        // and not just the fixed part the accessors read.
        if(ipChecksum(std::span<std::byte const>{datagram}.first(ihl)) != 0) {
            ++host().stats.framesDroppedChecksum;
            return std::nullopt;
        }

        Ipv4Address const src = Ipv4Header::src(header);
        Ipv4Address const dst = Ipv4Header::dst(header);
        if(!isForUs(dst)) {
            ++host().stats.framesDroppedNotForUs;
            return std::nullopt;
        }
        std::uint8_t const proto = Ipv4Header::protocol(header);
        if(!plausibleSource(src) || (src.isUnspecified() && !fromNowhereAllowed(dst, proto))) {
            ++host().stats.framesDroppedMartian;
            return std::nullopt;
        }
        // Options, read only when the IHL says there are any (Ipv4Header::screenOptions).
        if(ihl > Ipv4Header::minSize && optionsRefused(datagram, ihl)) { return std::nullopt; }

        // Was this addressed to us personally, or to everyone? Protocols that
        // answer (ICMP echo) must know the difference - see broadcast_target.
        lastDstWasUnicast_ = (dst == host().ip);

        bool const          moreFragments  = Ipv4Header::moreFragments(header);
        std::uint16_t const fragmentOffset = Ipv4Header::fragmentOffsetUnits(header);
        auto const          payload = datagram.subspan(ihl, static_cast<std::size_t>(total) - ihl);

        if(moreFragments || fragmentOffset != 0) {
            // The offset field counts 8-byte units; the reassembler takes bytes.
            return reasm.reassemble(src,
                                    dst,
                                    Ipv4Header::identification(header),
                                    proto,
                                    static_cast<std::size_t>(fragmentOffset) * 8,
                                    moreFragments,
                                    payload,
                                    now,
                                    host().stats);
        }
        return L4In{IpAddr{src}, IpAddr{dst}, proto, payload};
    }

    // Largest L4 payload that fits one frame; fragment offsets must be a
    // multiple of 8, so round down.
    static constexpr std::size_t mtuPayload
      = (Traits::ipMtu - Ipv4Header::minSize) & ~std::size_t{7};

    // ---- path MTU per destination (RFC 1191) -------------------------------
    //
    // Every datagram leaves with DF set, and only TCP ever learned from the
    // "fragmentation needed" that came back: a UDP datagram to a destination
    // behind a narrower path was dropped by the router, the ICMP was refused
    // here because its quote was not TCP, and the next one was dropped the
    // same way, for ever. The cache - four
    // destinations, ten minutes - is PathMtuCache.hpp, shared with the IPv6
    // layer; Icmp.hpp's onPathMtuReport feeds it.
    static constexpr std::uint16_t minPathMtu = 576;   // RFC 1122 section 3.3.3
    PathMtuCache<Ipv4Address, Clock, minPathMtu, static_cast<std::uint16_t>(Traits::ipMtu)>
      pathMtu{};

    void learnPathMtu(Ipv4Address   dst,
                      std::uint16_t mtu,
                      time_point    now) {
        pathMtu.learn(dst, mtu, now);
    }

    // The largest L4 payload one unfragmented datagram to `dst` may carry
    // right now. Asked by every zero-copy send, hence inlined.
    [[nodiscard]] [[gnu::always_inline]] std::size_t payloadLimit(Ipv4Address dst,
                                                                  time_point  now) const {
        return pathMtu.mtuFor(dst, now) - Ipv4Header::minSize;
    }

    // Build eth + IPv4 header around `l4` and send it (resolving the next-hop
    // MAC via ARP). Sent, parked behind ARP (as good as sent: Dispatch), or
    // refused - no route, no address, no packet, TX staging full - which the
    // caller must treat as "not sent".
    [[NET_HOT]] [[nodiscard]] Dispatch send(Ipv4Address                dst,
                                            IpProto                    proto,
                                            std::span<std::byte const> l4,
                                            time_point                 now) {
        std::size_t const whole = payloadLimit(dst, now);
        if(l4.size() <= whole) {
            FrameBuilder<Traits> frame{host()};
            if(!frame) { return Dispatch::refused; }
            FrameWriter writer{frame.bytes()};
            // The destination MAC is patched in by ARP once it is known.
            writer.advanceTo(writeHeaders(writer.remaining(),
                                          MacAddress{},
                                          host().ip,
                                          dst,
                                          proto,
                                          l4.size(),
                                          atomicIdent,
                                          Ipv4Header::flagDontFragment));
            writer.write(l4);
            if(writer.overflowed()) { return Dispatch::refused; }
            return dispatchFrame(dst, std::move(frame), writer.written(), now);
        }

        // Oversized: split into <= MtuPayload fragments sharing one ident.
        // A datagram missing one fragment can never reassemble, so a fragment
        // that cannot even be BUILT (pool empty, writer overflow) abandons the
        // whole datagram - emitting the tail anyway is pure TX waste. Both
        // families agree: the v6 loop (Ipv6.hpp) has the same shape. A
        // fragment dispatchFrame parks or refuses is different - parked it
        // leaves later, refused the driver may take the next - so the loop
        // keeps going and reports the worst.
        //
        // Every fragment but the last holds a multiple of eight octets, the
        // unit of the offset field (RFC 791 section 3.1).
        std::size_t const   limit   = whole & ~std::size_t{7};
        std::uint16_t const ipId    = fragmentIdentification();
        Dispatch            outcome = Dispatch::sent;
        for(std::size_t off = 0; off < l4.size(); off += limit) {
            std::size_t const   chunk    = std::min(limit, l4.size() - off);
            bool const          more     = (off + chunk) < l4.size();
            std::uint16_t const flagsOff = static_cast<std::uint16_t>(
              (more ? Ipv4Header::flagMoreFragments : 0U) | (off / 8U));

            FrameBuilder<Traits> frame{host()};
            if(!frame) { return Dispatch::refused; }
            FrameWriter writer{frame.bytes()};
            writer.advanceTo(writeHeaders(writer.remaining(),
                                          MacAddress{},
                                          host().ip,
                                          dst,
                                          proto,
                                          chunk,
                                          ipId,
                                          flagsOff));
            writer.write(l4.subspan(off, chunk));
            if(writer.overflowed()) { return Dispatch::refused; }
            outcome = worse(dispatchFrame(dst, std::move(frame), writer.written(), now), outcome);
        }
        return outcome;
    }

    // Zero-copy variant: pkt.data() is the L4 payload; the IPv4 and Ethernet
    // headers are prepended into the packet's headroom, so the payload is
    // never copied. Falls back to the copying path for datagrams that need
    // fragmenting. The packet is always consumed.
    [[NET_HOT]] [[nodiscard]] Dispatch send(Ipv4Address      dst,
                                            IpProto          proto,
                                            Packet<Traits>&& pkt,
                                            time_point       now) {
        constexpr std::size_t hdr = EthHeader::size + Ipv4Header::minSize;

        std::size_t const l4len = pkt.size();
        if(l4len > payloadLimit(dst, now) || !pkt.prepend(hdr)) {
            Packet<Traits> const local{std::move(pkt)};   // keep alive across the copying send
            return send(dst, proto, local.data(), now);
        }
        // The destination MAC is filled in by dispatchFrame, or by ARP once it
        // is known.
        (void)writeHeaders(pkt.data(),
                           MacAddress{},
                           host().ip,
                           dst,
                           proto,
                           l4len,
                           atomicIdent,
                           Ipv4Header::flagDontFragment);
        return dispatchFrame(dst, std::move(pkt), now);
    }

    // Send with an explicitly given destination MAC, bypassing ARP. Used by
    // DHCP endpoints talking to hosts that have no address yet: the client
    // broadcasts before it owns an IP (src may be 0.0.0.0), the server
    // unicasts an OFFER to the not-yet-configured client's hardware address.
    //
    // `fill` writes the datagram's `l4Length` bytes into the span it is given:
    // the frame itself, a pool packet (FrameBuilder.hpp). The datagram used to
    // be built in a stack buffer of ipMtu and copied into a stack frame of
    // ethMtu, both live at once - 3 KB on the DHCP client's path, the deepest
    // frame of a network core's stack.
    template<typename Fill>
    [[nodiscard]] bool sendWithMac(Ipv4Address src,
                                   Ipv4Address dst,
                                   IpProto     proto,
                                   std::size_t l4Length,
                                   Fill&&      fill,
                                   MacAddress  dstMac = broadcastMac) {
        if(!host().packetSink) { return false; }
        FrameBuilder<Traits> frame{host()};
        if(!frame) { return false; }
        FrameWriter writer{frame.bytes()};
        writer.advanceTo(writeHeaders(writer.remaining(),
                                      dstMac,
                                      src,
                                      dst,
                                      proto,
                                      l4Length,
                                      atomicIdent,
                                      Ipv4Header::flagDontFragment));
        auto const l4 = writer.carve(l4Length);
        if(writer.overflowed()) { return false; }
        std::forward<Fill>(fill)(l4);
        return frame.send(writer.written());
    }

    // IGMPv2 Membership Report for `group` (RFC 2236): an IGMP packet (proto 2)
    // to the group, TTL 1, with the IP Router Alert option so snooping switches
    // forward the group to us. The multicast MAC needs no ARP.
    // False: not sent, and owed (HostContext::reportsOwed) where there is an address to send it from.
    bool sendIgmpReport(Ipv4Address group) {
        if(!host().hasIp()) { return false; }
        bool const left = host().placeToAsk(igmpFrameBytes)
                       && host().asked(sendIgmp(igmp::v2MembershipReport, group, group));
        host().reported(group, left);
        return left;
    }

    // IGMPv2 Leave Group for `group`. RFC 2236 section 3: the host that leaves "SHOULD send a Leave Group
    // message to the all-routers multicast group (224.0.0.2)" if it was the last to report; one that keeps no
    // such flag "MAY always send" it. This host never suppresses a report, so it always sends. Section 6 skips
    // it while an IGMPv1 querier is present; that is not tracked.
    void sendIgmpLeave(Ipv4Address group) {
        sendIgmp(igmp::leaveGroup, ipv4AllRoutersMulticast, group);
    }

    // On an IGMP Membership Query, re-report every group we have joined so a
    // snooping switch keeps forwarding them (otherwise membership ages out).
    //
    // RFC 2236 section 2: eight octets, and a checksum over the message. Both
    // were unchecked, and the response was unbudgeted - one forged byte 0x11
    // per attacker packet drew a report per joined group, at any rate. The
    // reports answer a query from the LINK's querier, so
    // they draw on the reply budget like any other answer a peer can provoke.
    [[NET_COLD]] void onIgmp(std::span<std::byte const> message,
                             time_point                 now) {
        // Length and checksum first and counted, whatever the type: a message that fails them is a dropped frame,
        // one that passes was received - also when it is no query and nothing is done with it.
        if(message.size() < 8) {
            ++host().stats.framesDroppedMalformed;
            return;
        }
        if(ipChecksum(message) != 0) {
            ++host().stats.framesDroppedChecksum;
            return;
        }
        ++host().stats.igmpReceived;
        if(std::to_integer<std::uint8_t>(message[0]) != igmp::membershipQuery) { return; }
        if(host().v4Groups.count == 0) { return; }
        if(!replyBudget.allow(now)) { return; }
        host().forEachV4ReportedGroup(
          [this](Ipv4Address group, std::size_t) { sendIgmpReport(group); });
    }

private:
    // The header with the Router Alert option's four octets, and the message's eight.
    static constexpr std::size_t igmpFrameBytes = EthHeader::size + Ipv4Header::minSize + 4 + 8;

    // One IGMPv2 message (RFC 2236 section 2: TTL 1, the IP Router Alert option of RFC 2113, eight octets) of
    // `type` to `destination`, naming `group`.
    bool sendIgmp(std::uint8_t type,
                  Ipv4Address  destination,
                  Ipv4Address  group) {
        if(!host().hasIp()) { return false; }
        // Ipv4Header::write cannot build this header: RFC 2236 requires the IP
        // Router Alert option (RFC 2113), which makes the IHL 6 words, while
        // write() hard-codes the optionless 5 - so the header is built by hand
        // from the named field offsets.
        constexpr std::size_t messageSize = 8;
        constexpr std::size_t headerSize  = igmpFrameBytes - EthHeader::size - messageSize;
        std::array<std::byte, igmpFrameBytes> frame{};
        auto const                            ip
          = EthHeader::write(frame, ipv4MulticastMac(destination), host().mac, EtherType::ipv4);
        ip[0] = std::byte{0x46};   // version 4, IHL 6 (Router Alert option)
        ip[1] = std::byte{0x00};   // DSCP/ECN
        storeBigEndian<std::uint16_t>(ip,
                                      Ipv4Header::totalLengthOffset,
                                      static_cast<std::uint16_t>(headerSize + messageSize));
        storeBigEndian<std::uint16_t>(ip, Ipv4Header::identOffset, 0);
        storeBigEndian<std::uint16_t>(ip, Ipv4Header::flagsOffset, 0);
        ip[Ipv4Header::ttlOffset]      = std::byte{1};   // TTL 1: never routed off-link
        ip[Ipv4Header::protocolOffset] = static_cast<std::byte>(std::to_underlying(IpProto::igmp));
        storeBigEndian<std::uint16_t>(ip, Ipv4Header::checksumOffset, 0);   // placeholder
        std::ranges::copy(host().ip.octets, ip.begin() + Ipv4Header::sourceOffset);
        std::ranges::copy(destination.octets, ip.begin() + Ipv4Header::destinationOffset);
        ip[Ipv4Header::minSize + 0]
          = std::byte{0x94};   // Router Alert option (copied, control, 20)
        ip[Ipv4Header::minSize + 1] = std::byte{0x04};   // length 4
        ip[Ipv4Header::minSize + 2] = std::byte{0};
        ip[Ipv4Header::minSize + 3] = std::byte{0};   // value 0: "routers shall examine"
        storeBigEndian<std::uint16_t>(ip,
                                      Ipv4Header::checksumOffset,
                                      ipChecksum(std::span<std::byte const>{ip.first(headerSize)}));

        auto const report = ip.subspan(headerSize, messageSize);
        report[0]         = static_cast<std::byte>(type);
        report[1]         = std::byte{0};              // max response time: 0 but in a query
        storeBigEndian<std::uint16_t>(report, 2, 0);   // checksum placeholder
        std::ranges::copy(group.octets, report.begin() + 4);
        storeBigEndian<std::uint16_t>(report, 2, ipChecksum(std::span<std::byte const>{report}));
        return host().sendFrame(std::span<std::byte const>{frame});
    }

    // The verdict of the options - the octets of the header past its fixed 20 - on a datagram, counted: true
    // when it is dropped. Out of line - the hot path only compares the IHL.
    [[NET_COLD]] bool optionsRefused(std::span<std::byte const> datagram,
                                     std::size_t                headerLength) {
        auto const options
          = datagram.subspan(Ipv4Header::minSize, headerLength - Ipv4Header::minSize);
        switch(Ipv4Header::screenOptions(options)) {
        case Ipv4Header::Options::accepted:     return false;
        case Ipv4Header::Options::sourceRouted: ++host().stats.ipv4SourceRouted; return true;
        case Ipv4Header::Options::malformed:    ++host().stats.framesDroppedMalformed; return true;
        }
        return true;
    }

    // The Ethernet and IPv4 headers at the front of `out`; returns what follows
    // them. The four send paths differ only in these arguments - the twin of
    // Ipv6Layer::writeHeaders. Always inlined: the zero-copy send is every UDP
    // datagram's path, and as a call at -Oz it measured 25.2 Mbit/s of UDP
    // download against 26.6 written in place.
    [[nodiscard]] [[gnu::always_inline]] std::span<std::byte>
    writeHeaders(std::span<std::byte> out,
                 MacAddress const&    dstMac,
                 Ipv4Address          src,
                 Ipv4Address          dst,
                 IpProto              proto,
                 std::size_t          payloadLength,
                 std::uint16_t        id,
                 std::uint16_t        flagsOffset) const {
        return Ipv4Header::write(EthHeader::write(out, dstMac, host().mac, EtherType::ipv4),
                                 src,
                                 dst,
                                 proto,
                                 static_cast<std::uint16_t>(payloadLength),
                                 id,
                                 flagsOffset,
                                 Traits::ipv4DefaultTtl);
    }

    // Hand a finished frame to the link, resolving the destination hardware
    // address the right way for the destination: derived for multicast and
    // broadcast, ARP for everything else - the twin of
    // Ipv6Layer::dispatchFrame. The zero-copy send used to spell this switch
    // out a second time. Always inlined for the same reason as writeHeaders:
    // it is on every UDP datagram's path.
    [[nodiscard]] [[gnu::always_inline]] Dispatch dispatchFrame(Ipv4Address      dst,
                                                                Packet<Traits>&& pkt,
                                                                time_point       now) {
        switch(routeFor(dst)) {
        case Route::derivedMulticast:
            std::ranges::copy(ipv4MulticastMac(dst).octets, pkt.data().begin());
            return host().sendPacket(std::move(pkt)) ? Dispatch::sent : Dispatch::refused;
        case Route::broadcast:
            std::ranges::copy(broadcastMac.octets, pkt.data().begin());
            return host().sendPacket(std::move(pkt)) ? Dispatch::sent : Dispatch::refused;
        case Route::resolve: return arp().sendResolved(nextHop(dst), std::move(pkt), now);
        case Route::none:    break;
        }
        return Dispatch::refused;
    }

    // FrameBuilder variant, for the copying send: the frame leaves the builder
    // sized to what was written and takes the one path above.
    [[NET_HOT]] [[nodiscard]] Dispatch dispatchFrame(Ipv4Address            dst,
                                                     FrameBuilder<Traits>&& builder,
                                                     std::size_t            len,
                                                     time_point             now) {
        return dispatchFrame(dst, builder.take(len), now);
    }

    std::reference_wrapper<HostContext<Traits>>        host_;
    std::reference_wrapper<ArpResolver<Clock, Traits>> arp_;

    bool lastDstWasUnicast_{false};

    // The Identification of a datagram we fragment. RFC 6864 section 4.3: "Sources emitting non-atomic datagrams
    // MUST NOT repeat IPv4 ID values within one MDL for a given source address/destination address/protocol tuple".
    // It is the count of datagrams fragmented so far put through a keyed permutation of the 16-bit values,
    // keyedPermutation16 (Isn.hpp: eight Feistel rounds over two 8-bit halves, the stack's SipHash as the round
    // function) - the one Ipv6Layer::fragmentIdentification takes for its low half, under another tweak. A
    // permutation, so no value comes twice within 2^16 fragmented datagrams to anyone, as with the counter; keyed,
    // so it says nothing about the count. RFC 7739 section 3 (whose notes trace the attacks to IPv4): one counter
    // from zero for every destination - 0, 1, 2 on every device - told anyone who received two identifications how
    // many datagrams went elsewhere between, and let an off-path host forge a fragment into the reassembly of ours.
    // A random value (RFC 7739 section 5.2) would repeat within a few hundred datagrams in 16 bits; a counter per
    // destination (section 5.1) is RAM. What is left: whoever has seen all 2^16 values of one cycle in order knows
    // the next one - a cycle of 65536 fragmented datagrams sent to it. Eight SipHash calls on 8 bytes per
    // fragmented datagram, no state beyond the counter.
    [[nodiscard]] std::uint16_t fragmentIdentification() {
        return keyedPermutation16(host().secret, fragmentTweak, ++fragCount);
    }

    // "V4FRAG": the tweak of fragmentIdentification's permutation, its own.
    static constexpr std::array<std::byte, 6> fragmentTweak{std::byte{'V'},
                                                            std::byte{'4'},
                                                            std::byte{'F'},
                                                            std::byte{'R'},
                                                            std::byte{'A'},
                                                            std::byte{'G'}};

    [[nodiscard]] ArpResolver<Clock,
                              Traits>&
    arp() const {
        return arp_.get();
    }
};

}   // namespace Kvasir::Net

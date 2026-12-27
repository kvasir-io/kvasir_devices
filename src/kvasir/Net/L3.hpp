#pragma once
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Ipv4.hpp"
#include "kvasir/Net/Ipv6.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <utility>

namespace Kvasir::Net {

// Family dispatcher the transport layer sends through, so UDP/TCP stay written
// once for both IPv4 and IPv6.
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct L3 {
    using time_point = typename Clock::time_point;

    L3(Ipv4Layer<Clock,
                 Traits>& ipv4,
       Ipv6Layer<Clock,
                 Traits>& ipv6)
      : v4_{ipv4}
      , v6_{ipv6} {}

    // An address a connection can be with: one host's. Not the unspecified address, and nothing that may not be a
    // source on the wire - a group, a broadcast address, a loopback address, this host itself (plausibleSource
    // of the family). RFC 9293 section 3.9.2.3: "A TCP implementation MUST reject as an error a local OPEN call
    // for an invalid remote IP address (e.g., a broadcast or multicast address)" (MUST-46).
    [[nodiscard]] bool mayBePeer(IpAddr const& remote) const {
        if(remote.isV6()) {
            return !remote.v6().isUnspecified() && v6().plausibleSource(remote.v6());
        }
        return !remote.v4().isUnspecified() && v4().plausibleSource(remote.v4());
    }

    // Advice from the layer above that what it sent to `remote` arrived (RFC 4861 section 7.3.1): for the
    // neighbour cache of that family, about the next hop towards it.
    void confirmReachable(IpAddr const& remote,
                          time_point    now) const {
        if(remote.isV6()) {
            v6().confirmReachable(remote.v6(), now);
        } else {
            v4().confirmReachable(remote.v4(), now);
        }
    }

    // Advice from above that nothing answers what is sent to `remote`: to the neighbour cache of that family, about
    // the next hop towards it.
    [[NET_COLD]] void doubtReachable(IpAddr const& remote,
                                     time_point    now) const {
        if(remote.isV6()) {
            v6().doubtReachable(remote.v6(), now);
        } else {
            v4().doubtReachable(remote.v4(), now);
        }
    }

    // The largest datagram's worth of transport payload to `remote` that leaves unfragmented right now: the link's
    // MTU, or the path MTU learned for that host (PathMtuCache.hpp), less the IP header.
    [[nodiscard]] std::size_t payloadLimit(IpAddr const& remote,
                                           time_point    now) const {
        if(remote.isV6()) { return v6().payloadLimit(remote.v6(), now); }
        return v4().payloadLimit(remote.v4(), now);
    }

    // Changes with every path MTU learned, of either family.
    [[nodiscard]] std::uint16_t pathMtuRevision() const {
        return static_cast<std::uint16_t>(v4().pathMtu.revision + v6().pathMtu.revision);
    }

    // Whether a frame waits in that family's neighbour cache for the next hop towards `remote`.
    [[NET_COLD]] [[nodiscard]] bool waitsForNeighbour(IpAddr const& remote) const {
        if(remote.isV6()) { return v6().waitsForNeighbour(remote.v6()); }
        return v4().waitsForNeighbour(remote.v4());
    }

    // Whether that family's neighbour cache knows the next hop towards `remote`, or there is none to know; asked for
    // when it does not (NeighborCache::resolve).
    [[NET_COLD]] [[nodiscard]] bool neighbourKnown(IpAddr const&             remote,
                                                   std::chrono::milliseconds waited,
                                                   time_point                now) const {
        if(remote.isV6()) { return v6().neighbourKnown(remote.v6(), waited, now); }
        return v4().neighbourKnown(remote.v4(), waited, now);
    }

    // What became of it: Dispatch (Host.hpp) - sent, parked behind the next hop's resolution, or refused.
    [[NET_HOT]] [[nodiscard]] Dispatch send(IpAddr                     dst,
                                            std::uint8_t               proto,
                                            std::span<std::byte const> l4,
                                            time_point                 now) {
        if(dst.isV4()) { return v4().send(dst.v4(), static_cast<IpProto>(proto), l4, now); }
        return v6().send(dst.v6(), proto, l4, now);
    }

    // Zero-copy variant: pkt.data() is the L4 datagram; IP and Ethernet
    // headers are prepended in place. The packet is always consumed.
    [[NET_HOT]] [[nodiscard]] Dispatch send(IpAddr           dst,
                                            std::uint8_t     proto,
                                            Packet<Traits>&& pkt,
                                            time_point       now) {
        if(dst.isV4()) {
            return v4().send(dst.v4(), static_cast<IpProto>(proto), std::move(pkt), now);
        }
        return v6().send(dst.v6(), proto, std::move(pkt), now);
    }

    // The same with the source given: what has to leave from one particular address of ours - a TCP connection's
    // segments, from the address the connection has. Over IPv4 the host has one address and the layer writes it;
    // an unset source is the usual choice.
    [[NET_HOT]] [[nodiscard]] Dispatch sendFrom(IpAddr                     src,
                                                IpAddr                     dst,
                                                std::uint8_t               proto,
                                                std::span<std::byte const> l4,
                                                time_point                 now) {
        if(dst.isV4()) { return v4().send(dst.v4(), static_cast<IpProto>(proto), l4, now); }
        if(!src.isV6() || src.v6().isUnspecified()) { return v6().send(dst.v6(), proto, l4, now); }
        return v6().sendFrom(src.v6(), dst.v6(), proto, l4, now);
    }

    [[NET_HOT]] [[nodiscard]] Dispatch sendFrom(IpAddr           src,
                                                IpAddr           dst,
                                                std::uint8_t     proto,
                                                Packet<Traits>&& pkt,
                                                time_point       now) {
        if(dst.isV4()) {
            return v4().send(dst.v4(), static_cast<IpProto>(proto), std::move(pkt), now);
        }
        if(!src.isV6() || src.v6().isUnspecified()) {
            return v6().send(dst.v6(), proto, std::move(pkt), now);
        }
        return v6().sendFrom(src.v6(), dst.v6(), proto, std::move(pkt), now);
    }

    // Would a segment from `src`, an address of ours, to `dst` leave? The family's question (Ipv4Layer::canSendTo,
    // Ipv6Layer::canSendFrom): an answer asks it before it spends a token of its budget and counts itself sent, and a
    // refusal is counted there, once. Over IPv6 about `src` as given - a TCP connection's own address, never :: (a
    // connection is opened on an address, Tcp::connect, and ends when it goes, Tcp::followAddress); asked about ::,
    // the answer is no, as for a frame that carries it (Ipv6Layer::dispatchFrame).
    [[NET_COLD]] [[nodiscard]] bool canSendFrom(IpAddr const& src,
                                                IpAddr const& dst) const {
        if(dst.isV4()) { return v4().canSendTo(dst.v4()); }
        return v6().canSendFrom(src.isV6() ? src.v6() : Ipv6Address{}, dst.v6());
    }

    // Reply to a datagram that hit no listener with an ICMP/ICMPv6
    // Destination Unreachable (Port). `offending` is the L4 datagram that hit
    // no listener; the error quotes a reconstructed IP header + the datagram's
    // first 8 bytes (enough for the peer to match it to a socket).
    //
    // The message mechanics are written once (fillUnreachable below); what
    // stays per family - deliberately - is the guard on which destinations
    // get an answer at all. The two guards are DIFFERENT and must not be
    // unified: each encodes its family's own way of being abused.
    void sendPortUnreachable(L4In const& offending,
                             time_point  now) {
        // Common to both families, ahead of their own guards: a datagram that came in a frame to a group or the
        // broadcast MAC is not answered, whatever IP address it carries - it reached every station on the link
        // (RFC 1122 section 3.2.2 and RFC 1812 section 4.3.2.7, "a packet sent as a Link Layer broadcast or
        // multicast"; RFC 4443 section 2.4(e.4), (e.5)).
        if(offending.linkMulticast) { return; }
        if(offending.dst.isV4()) {
            // v4 guard: only a datagram addressed to our unicast address is
            // answered. IPv4 has broadcasts (limited and subnet-directed)
            // that also reach us, and an ICMP error in reply to one is the
            // smurf amplifier - so anything that is not exactly our address
            // is refused, multicast included.
            if(!(offending.dst.v4() == v4().host().ip)) { return; }
            // An answer that cannot leave spends no token and is not counted as sent (Ipv4Layer::canSendTo). None
            // answers "a datagram whose source address does not define a single host -- e.g., a zero address" (RFC
            // 1122 section 3.2.2): to our address, the IP layer drops one from 0.0.0.0 as a martian.
            if(!v4().canSendTo(offending.src.v4())) { return; }
            // RFC 1812 section 4.3.2.8 / RFC 4443 section 2.4(f): errors are
            // rate limited. Checked after the guard, so a refused datagram
            // costs no token.
            if(!v4().errorBudget.allow(now)) {
                ++v4().host().stats.icmpErrorsRateLimited;
                return;
            }
            std::array<std::byte, 8 + Ipv4Header::minSize + 8> msg{};
            // Quoted original IPv4 header (src=peer, dst=us) + 8 payload bytes.
            (void)Ipv4Header::write(std::span<std::byte>{msg}.subspan(8),
                                    offending.src.v4(),
                                    offending.dst.v4(),
                                    IpProto::udp,
                                    static_cast<std::uint16_t>(offending.payload.size()),
                                    0);
            std::size_t const total   = fillUnreachable(msg,
                                                        /*type=*/3,   // Destination Unreachable
                                                        /*code=*/3,   // Port Unreachable
                                                        offending.payload,
                                                        Ipv4Header::minSize);
            auto const        message = std::span<std::byte>{msg}.first(total);
            storeBigEndian<std::uint16_t>(message,
                                          2,
                                          ipChecksum(std::span<std::byte const>{message}));
            // Parked behind ARP, if the peer is not resolved, is sent.
            if(handedOn(v4().send(offending.src.v4(),
                                  IpProto::icmp,
                                  std::span<std::byte const>{message},
                                  now)))
            {
                ++v4().host().stats.icmpErrorsSent;
            }
            return;
        }

        // v6 guard: never answer a multicast destination (RFC 4443 section
        // 2.4(e.3)). IPv6 has no broadcast, so this one test covers
        // everything the v4 unicast-only test exists for; unicast addresses
        // that are not ours never reach this function in the first place.
        if(offending.dst.v6().isMulticast()) { return; }
        // The rest as above. A source of ::, which identifies no single node (RFC 4443 section 2.4(e.6)), comes
        // only to a group (Ipv6Layer::receive), refused by the first test.
        if(!v6().canSendFrom(offending.dst.v6(), offending.src.v6())) { return; }
        if(!v6().errorBudget.allow(now)) {
            ++v6().host().stats.icmpv6ErrorsRateLimited;
            return;
        }
        std::array<std::byte, 8 + Ipv6Header::size + 8> msg{};
        (void)Ipv6Header::write(std::span<std::byte>{msg}.subspan(8),
                                offending.src.v6(),
                                offending.dst.v6(),
                                std::to_underlying(IpProto::udp),
                                static_cast<std::uint16_t>(offending.payload.size()),
                                Traits::ipv6HopLimit);
        std::size_t const total = fillUnreachable(msg,
                                                  /*type=*/1,   // Destination Unreachable
                                                  /*code=*/4,   // Port Unreachable
                                                  offending.payload,
                                                  Ipv6Header::size);
        storeBigEndian<std::uint16_t>(msg,
                                      2,
                                      l4ChecksumV6(offending.dst.v6(),
                                                   offending.src.v6(),
                                                   icmpv6Protocol,
                                                   std::span<std::byte const>{msg.data(), total}));
        if(handedOn(v6().sendFrom(offending.dst.v6(),
                                  offending.src.v6(),
                                  icmpv6Protocol,
                                  std::span<std::byte const>{msg.data(), total},
                                  now)))
        {
            ++v6().host().stats.icmpv6ErrorsSent;
        }
    }

private:
    std::reference_wrapper<Ipv4Layer<Clock, Traits>> v4_;
    std::reference_wrapper<Ipv6Layer<Clock, Traits>> v6_;

    // The family-independent half of a Port Unreachable, written once for
    // both halves of sendPortUnreachable above: the 8-byte ICMP error
    // header (type, code, cleared checksum, zeroed unused word) and the first
    // 8 bytes of the offending datagram, placed after the reconstructed IP
    // header the caller has already written at msg[8..8+ipHeaderSize).
    // Returns the message length; the caller computes its family's checksum
    // over exactly that many bytes, last. This block used to be spelled twice
    // in one function, and the twice-spelled v4/v6 blocks in this stack are
    // the ones with a documented record of drifting (checksum, counters,
    // reply budget) - only the guards above are meant to differ.
    static std::size_t fillUnreachable(std::span<std::byte>       msg,
                                       std::uint8_t               type,
                                       std::uint8_t               code,
                                       std::span<std::byte const> offendingPayload,
                                       std::size_t                ipHeaderSize) {
        msg[0] = static_cast<std::byte>(type);
        msg[1] = static_cast<std::byte>(code);
        storeBigEndian<std::uint16_t>(msg, 2, 0);   // checksum, filled by the caller last
        storeBigEndian<std::uint32_t>(msg, 4, 0);   // unused
        std::size_t const quotedBytes = std::min<std::size_t>(offendingPayload.size(), 8);
        std::copy_n(offendingPayload.begin(),
                    quotedBytes,
                    msg.begin() + static_cast<std::ptrdiff_t>(8 + ipHeaderSize));
        return 8 + ipHeaderSize + quotedBytes;
    }

    [[nodiscard]] Ipv4Layer<Clock,
                            Traits>&
    v4() const {
        return v4_.get();
    }

    [[nodiscard]] Ipv6Layer<Clock,
                            Traits>&
    v6() const {
        return v6_.get();
    }
};

}   // namespace Kvasir::Net

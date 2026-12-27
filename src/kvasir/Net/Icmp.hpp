#pragma once
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Ipv4.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tcp.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>

namespace Kvasir::Net {

struct IcmpHeader {
    static constexpr std::size_t  size            = 8;
    static constexpr std::uint8_t typeEchoReply   = 0;
    static constexpr std::uint8_t typeEchoRequest = 8;
    static constexpr std::uint8_t typeDestUnreach = 3;
    // RFC 792, RFC 1122 section 3.2.2.1
    static constexpr std::uint8_t codeProtocolUnreachable = 2;
    static constexpr std::uint8_t codePortUnreachable     = 3;
    static constexpr std::uint8_t codeFragNeeded          = 4;
};

// An echo reply IS the request with the type changed and the checksum redone.
// Both paths below - turning the received packet around, and copying a
// reassembled one - end in exactly this.
//
// Deliberately the same shape, line for line, as makeIcmp6EchoReply
// (Icmpv6.hpp): type, code, checksum cleared, checksum computed. The code
// byte of a conforming echo request is already 0 (RFC 792 for v4, RFC 4443
// section 4.1 for v6), so zeroing it rewrites the byte it already holds and
// the reply is byte-identical either way - what the explicit store buys is
// that a nonzero code in a malformed request is not echoed back as if it
// meant something, in BOTH families the same way.
inline void makeEchoReply(std::span<std::byte> message) {
    message[0] = static_cast<std::byte>(IcmpHeader::typeEchoReply);
    message[1] = std::byte{0};
    storeBigEndian<std::uint16_t>(message, 2, 0);
    storeBigEndian<std::uint16_t>(message, 2, ipChecksum(std::span<std::byte const>{message}));
}

// Turn the packet that carried a request into the packet that will carry the
// reply, in place: when `message` still lives inside `owner`'s frame, take
// the packet and trim its window down to exactly the message. Returns an
// empty packet - and leaves `owner` untouched - when there is no owner or the
// message was reassembled elsewhere; echoReplyPacket below then copies into a
// pool packet instead.
//
// Written once for both echo responders: icmpOnReceive below and
// icmpv6OnReceive in Icmpv6.hpp. This block used to be spelled twice, byte
// for byte, and every twice-spelled v4/v6 block in this stack has drifted
// sooner or later (the checksum verification, the drop counters, the reply
// budget - each was present on one side and missing on the other until
// tested side by side). The containment test is spanContains (Packet.hpp);
// the remove_prefix/shrink pair lives here and nowhere else, bound to both
// callers by this file.
template<NetTraitsLike Traits>
[[nodiscard]] inline Packet<Traits> takeReplyInPlace(Packet<Traits>*            owner,
                                                     std::span<std::byte const> message) {
    if(owner == nullptr || !*owner) { return {}; }
    auto const frame = owner->data();
    if(!spanContains(frame, message)) { return {}; }
    Packet<Traits> reply = std::move(*owner);
    reply.remove_prefix(static_cast<std::size_t>(message.data() - frame.data()));
    reply.shrink(message.size());
    return reply;
}

// The packet that will carry the reply to `message`: the request's own packet
// turned around (takeReplyInPlace) when it still holds the message, else a
// pool packet with the message copied in - a reassembled request does not live
// in a frame packet, and copying it onto the stack would take a datagram-sized
// array. Empty when neither is possible. Both echo responders end in exactly
// this; the copy fallback used to be spelled once per family below the shared
// turnaround.
template<NetTraitsLike Traits>
[[nodiscard]] inline Packet<Traits> echoReplyPacket(HostContext<Traits>&       host,
                                                    Packet<Traits>*            owner,
                                                    std::span<std::byte const> message) {
    if(Packet<Traits> reply = takeReplyInPlace(owner, message); reply) { return reply; }
    if(host.pool == nullptr) { return {}; }
    Packet<Traits> copy = host.pool->allocate(message.size());
    if(!copy) {
        // The ping goes unanswered, and it is the pool that says why.
        ++host.stats.packetPoolExhausted;
        return {};
    }
    std::ranges::copy(message, copy.data().begin());
    return copy;
}

// What an ICMP error quotes of the datagram that caused it: the addresses and
// protocol from its IP header, and whatever of the transport header followed
// (RFC 792: at least eight bytes; RFC 4443 section 3.2: as much as fits).
template<typename Address>
struct QuotedDatagram {
    Address                    src{};
    Address                    dst{};
    std::uint8_t               protocol{};
    std::span<std::byte const> transport{};
};

// The quote in an ICMPv4 error: an IPv4 header - its IHL honoured, since a
// datagram that carried options has a longer one and the ports sit after it -
// and at least four bytes past it. nullopt when the bytes cannot be that: an
// IHL below five words would put the ports inside the header itself.
[[nodiscard]] inline std::optional<QuotedDatagram<Ipv4Address>>
quotedIpv4(std::span<std::byte const> quote) {
    if(quote.size() < Ipv4Header::minSize + 4) { return std::nullopt; }
    auto const        header = quote.first<Ipv4Header::minSize>();
    std::size_t const ihl    = Ipv4Header::headerLength(header);
    if(ihl < Ipv4Header::minSize || quote.size() < ihl + 4) { return std::nullopt; }
    return QuotedDatagram<Ipv4Address>{.src       = Ipv4Header::src(header),
                                       .dst       = Ipv4Header::dst(header),
                                       .protocol  = Ipv4Header::protocol(header),
                                       .transport = quote.subspan(ihl)};
}

// A path-MTU report, either family - ICMP Fragmentation Needed (RFC 1191) or
// ICMPv6 Packet Too Big (RFC 8201) - once the family has parsed the quote, read
// its MTU field and checked that the quote names a datagram WE sent. This half
// used to be written twice and had drifted: the v6 one ignored every quote but
// TCP's and told only TCP, so its IP layer never learned a path MTU at all.
//
// The path MTU is a property of the DESTINATION, so a quoted datagram of any
// protocol teaches the IP layer (`learnPathMtu`), which then fragments the next
// datagram to fit. A TCP quote, which carries the sequence number, goes to the
// connection first, and the IP layer learns from it only if TCP accepts it:
// RFC 5927 section 4.1 has TCP check that the quote is a segment still in
// flight, SND.UNA =< SEG.SEQ < SND.NXT, and a report that fails it - or quotes
// no connection - is a guess or stale, not acted on at all (Linux v6.12
// tcp_v4_err / tcp_v6_err the same: the route learns in tcp_v4_mtu_reduced /
// tcp_v6_mtu_reduced, after their own window check). Section 4.1: "If an ICMP
// error message does not pass this check, it is discarded." Learned all the
// same, one refused report fragmented every datagram to that host and capped
// every connection to it (Tcp::followPathMtu) for the cache's ten minutes. A
// quote of another protocol carries nothing to check it by but its source,
// which the caller checked.
//
// Budgeted like every reply-or-react path: an off-path sender must not be able
// to drive this at line rate. An `mtu` of 0 is a router reporting none (RFC 792
// predates the field): TCP still reads it as "too big" and applies its floor;
// the IP layer learns nothing from it.
template<typename IpLayer,
         typename TcpT,
         typename Address>
inline void onPathMtuReport(IpLayer&                       ip,
                            TcpT&                          tcp,
                            QuotedDatagram<Address> const& quoted,
                            std::uint16_t                  mtu,
                            std::size_t                    tcpHeaderOverhead,
                            typename IpLayer::time_point   now) {
    if(quoted.protocol != std::to_underlying(IpProto::tcp)) {
        if(mtu == 0 || !ip.replyBudget.allow(now)) {
            ++ip.host().stats.icmpPathMtuIgnored;
            return;
        }
        ip.learnPathMtu(quoted.dst, mtu, now);
        return;
    }
    // At least 8 bytes of TCP header, so the SEQUENCE NUMBER is there for
    // Tcp::onPathMtu to check.
    if(quoted.transport.size() < 8) {
        ++ip.host().stats.icmpPathMtuIgnored;
        return;
    }
    std::uint16_t const sport
      = loadBigEndian<std::uint16_t>(quoted.transport, tcp_offset::sourcePort);
    std::uint16_t const dport
      = loadBigEndian<std::uint16_t>(quoted.transport, tcp_offset::destinationPort);
    Seq const qseq
      = Seq{loadBigEndian<std::uint32_t>(quoted.transport, tcp_offset::sequenceNumber)};
    if(!ip.replyBudget.allow(now)) {
        ++ip.host().stats.icmpPathMtuIgnored;
        return;
    }
    if(tcp.onPathMtu(IpAddr{quoted.dst}, sport, dport, mtu, tcpHeaderOverhead, qseq) && mtu != 0) {
        ip.learnPathMtu(quoted.dst, mtu, now);
    }
}

// A hard error, either family: the port, the protocol or the way to it does not exist (RFC 1122 section 4.2.3.9:
// Destination Unreachable codes 2 to 4 - 4 is the path MTU's). For IPv6 RFC 9293 section 3.9.2.2 names only the soft
// codes, 0 and 3; taken as hard are the two of RFC 4443 section 3.1 that a host or a filter answers a SYN with, 1 and 4.
// RFC 9293 has TCP abort the connection; for one that is established RFC 5927 section 5.2 says otherwise, and so does
// this: an error anybody can forge ends an OPEN only, whose SYN's sequence number it has to quote (Tcp::onHardError).
// Budgeted as the path-MTU reports are.
template<typename IpLayer,
         typename TcpT,
         typename Address>
inline void onHardErrorReport(IpLayer&                       ip,
                              TcpT&                          tcp,
                              QuotedDatagram<Address> const& quoted,
                              typename IpLayer::time_point   now) {
    if(quoted.protocol != std::to_underlying(IpProto::tcp) || quoted.transport.size() < 8
       || !ip.replyBudget.allow(now))
    {
        ++ip.host().stats.icmpErrorsIgnored;
        return;
    }
    tcp.onHardError(IpAddr{quoted.dst},
                    loadBigEndian<std::uint16_t>(quoted.transport, tcp_offset::sourcePort),
                    loadBigEndian<std::uint16_t>(quoted.transport, tcp_offset::destinationPort),
                    Seq{loadBigEndian<std::uint32_t>(quoted.transport, tcp_offset::sequenceNumber)},
                    now);
}

// Reply to ICMP echo requests (ping). `msg` is the ICMP message (header + data)
// carried in the IPv4 payload. Anything that is not an echo request is ignored.
template<ClockLike     Clock,
         NetTraitsLike Traits = DefaultNetTraits>
[[NET_COLD]] inline void icmpOnReceive(Ipv4Layer<Clock,
                                                 Traits>&         ip,
                                       Tcp<Clock,
                                           Traits>&               tcp,
                                       L4In const&                pkt,
                                       typename Clock::time_point now,
                                       Packet<Traits>*            owner = nullptr) {
    std::span<std::byte> const msg = pkt.payload;
    if(msg.size() < IcmpHeader::size) {
        ++ip.host().stats.framesDroppedMalformed;
        return;
    }

    // RFC 1122 section 3.2.2: an ICMP message with a bad checksum MUST be
    // silently discarded.
    //
    // This was missing, so a corrupted echo request was answered - and the
    // reply carried the corrupted payload back, with a freshly computed
    // checksum making it look correct to the peer. The ICMPv6 path (see
    // Icmpv6.hpp) always verified; only IPv4 did not, which is the kind of
    // asymmetry nothing notices until the two are tested side by side.
    // Found by the frame corpus.
    if(ipChecksum(std::span<std::byte const>{msg}) != 0) {
        ++ip.host().stats.framesDroppedChecksum;
        return;
    }
    ++ip.host().stats.icmpReceived;

    // "Fragmentation needed and DF set" - the path MTU is smaller than the
    // segment we sent. Ignoring it means every full-size segment vanishes
    // silently while small ones get through, so connections open and then
    // hang: the classic path-MTU black hole. RFC 1191 carries the next hop's
    // MTU in the low half of word 1, followed by the IP header and first eight
    // bytes of the datagram that failed - enough to name the connection.
    if(std::to_integer<std::uint8_t>(msg[0]) == IcmpHeader::typeDestUnreach
       && std::to_integer<std::uint8_t>(msg[1]) == IcmpHeader::codeFragNeeded)
    {
        // The original IP header starts after the ICMP header.
        auto const quoted = quotedIpv4(std::span<std::byte const>{msg}.subspan(IcmpHeader::size));
        if(!quoted) { return; }
        // The quote must name a datagram WE sent: its source is our address
        // (this was never checked) and it arrived at our unicast
        // address, not a broadcast.
        if(!ip.destinationWasUnicast() || quoted->src != ip.host().ip) {
            ++ip.host().stats.icmpPathMtuIgnored;
            return;
        }
        // The router's suggested MTU sits in the low half of the unused word.
        // Overhead a TCP segment carried: IPv4 header + TCP header.
        onPathMtuReport(ip,
                        tcp,
                        *quoted,
                        loadBigEndian<std::uint16_t>(msg, 6),
                        Ipv4Header::minSize + 20,
                        now);
        return;
    }

    // What ends an open that nobody will ever answer.
    if(std::to_integer<std::uint8_t>(msg[0]) == IcmpHeader::typeDestUnreach
       && (std::to_integer<std::uint8_t>(msg[1]) == IcmpHeader::codeProtocolUnreachable
           || std::to_integer<std::uint8_t>(msg[1]) == IcmpHeader::codePortUnreachable))
    {
        auto const quoted = quotedIpv4(std::span<std::byte const>{msg}.subspan(IcmpHeader::size));
        if(!quoted || !ip.destinationWasUnicast() || quoted->src != ip.host().ip) {
            ++ip.host().stats.icmpErrorsIgnored;
            return;
        }
        onHardErrorReport(ip, tcp, *quoted, now);
        return;
    }

    if(std::to_integer<std::uint8_t>(msg[0]) != IcmpHeader::typeEchoRequest) { return; }

    // Never answer a ping that was addressed to a broadcast or multicast
    // group. One such packet, with the source address forged to name a victim,
    // makes every host on the subnet reply to that victim at once - the smurf
    // amplifier. RFC 1122 section 3.2.2.6 allows ignoring these, and every
    // modern stack does.
    if(!ip.destinationWasUnicast()) {
        ++ip.host().stats.icmpEchoBroadcastIgnored;
        return;
    }

    // A reply that cannot leave spends no token (Ipv4Layer::canSendTo): an echo the stack did not answer. None comes
    // from 0.0.0.0 to our address - the IP layer drops it as a martian (Ipv4Layer::fromNowhereAllowed).
    if(!ip.canSendTo(pkt.src.v4())) {
        ++ip.host().stats.icmpEchoRepliesUnsent;
        return;
    }

    // Even unicast echo is one reply per request with an attacker-chosen
    // destination, so it gets a budget (RFC 4443 section 2.4(f)).
    if(!ip.replyBudget.allow(now)) {
        ++ip.host().stats.icmpEchoRateLimited;
        return;
    }

    // An echo reply IS the request with two bytes changed and the checksum
    // recomputed. So when the request still lives in the packet the driver
    // handed us, that packet is turned around instead of building a new one:
    // the payload never moves, and the 2.5 KiB stack buffer this used to need
    // is gone. Ping is the one ICMP path a remote peer can drive at will, so
    // not allocating a datagram-sized array per packet on it matters. A
    // reassembled (possibly fragmented) request is copied into a pool packet;
    // ip.send() re-fragments the reply if it exceeds the path MTU.
    Packet<Traits> reply = echoReplyPacket(ip.host(), owner, msg);
    if(!reply) { return; }
    makeEchoReply(reply.data());
    // Counted either way: an echo that goes unanswered is then the stack's (the counters above, the pool, or
    // this one) - or, with a reply handed over, the wire's.
    // A reply parked behind ARP is handed over: it leaves with the answer (Dispatch).
    if(handedOn(ip.send(pkt.src.v4(), IpProto::icmp, std::move(reply), now))) {
        ++ip.host().stats.icmpEchoReplies;
    } else {
        ++ip.host().stats.icmpEchoRepliesUnsent;
    }
}

}   // namespace Kvasir::Net

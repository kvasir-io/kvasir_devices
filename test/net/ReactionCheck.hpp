#pragma once
// ReactionCheck: may the stack answer this frame at all?
//
// WireCheck.hpp judges every frame the stack sends by its form, and says nothing on whether it should have been sent.
// This judges what the stack does while it takes one received frame: some frames the RFCs forbid a host to answer - a
// TCP segment to a broadcast address made every station on a link a reflector, an ICMP error about a broadcast the
// "broadcast storm" of RFC 1122 - and a frame that was refused at its checksum never asked the question. With
// FrameRepair.hpp behind the fuzz mutator such frames arrive with right checksums.
//
// The rules, each judged on the frames sent while the stack takes the frame (`begin` .. `end`) and on the stack's own
// claims of what it decided to send then - a reset or an error waiting in a neighbour cache for its next hop counts
// as decided (SendAccount, HostEnvironment.hpp) -, and on the TCP connections and handshakes it holds:
//
//   TCP behind either IP:
//     - to a group: no segment answers it, no handshake or connection is made of it. RFC 9293 section 3.9.2.3: "A TCP
//       implementation MUST silently discard an incoming SYN segment that is addressed to a broadcast or multicast
//       address (MUST-57)", "applicable to all incoming segments, not just SYNs"; RFC 1122 section 4.2.3.10.
//     - from a source that names no single host (below): the same. RFC 9293 section 3.9.2.3, "An incoming SYN with
//       an invalid source address MUST be ignored either by TCP or by the IP layer (MUST-63)"; RFC 1122 section
//       3.2.1.3.
//     - carrying RST: no reset answers it. RFC 9293 sections 3.10.7.1 ("An incoming segment containing a RST is
//       discarded"), 3.10.7.2 (LISTEN: "An incoming RST segment could not be valid ... should be ignored") and
//       3.10.7.4 (not acceptable: "unless the RST bit is set, if so drop the segment and return"); RFC 5961 section 3
//       answers one with an ACK, never a reset.
//   ICMP errors (RFC 792 types 3, 4, 5, 11, 12) - RFC 1122 section 3.2.2, "An ICMP error message MUST NOT be sent as
//   the result of receiving: an ICMP error message, or a datagram destined to an IP broadcast or IP multicast address,
//   or a datagram sent as a link-layer broadcast, or a non-initial fragment, or a datagram whose source address does
//   not define a single host". A non-initial fragment that completes a datagram is judged as that datagram: the
//   stack's fragments_reassembled moving excuses that one rule.
//   ICMPv6 errors (RFC 4443 types 1-4) - RFC 4443 section 2.4 (e): none as a result of an ICMPv6 error or a Redirect
//   (e.1, e.2), of a packet to a multicast address (e.3) or in a link-layer multicast or broadcast frame (e.4, e.5) -
//   but a Packet Too Big and a Parameter Problem code 2 there (the exceptions of e.3) -, of a packet whose source
//   names no single node (e.6). The errors judged are those the stack decided while it took the packet
//   (icmpv6_errors_sent), not the ICMPv6 errors the link was handed meanwhile: a packet the stack had queued for a
//   neighbour still being resolved goes out when a Neighbor Solicitation or Advertisement brings that neighbour's
//   link-layer address (RFC 4861 section 7.2.2, "Once address resolution completes, the node transmits any queued
//   packets"; appendix C), and an error queued so about an earlier packet is not the answer to that one. The frames
//   seen only tell an exception: as many of the errors decided are excused as Packet Too Big and Parameter Problem
//   code 2 messages were seen. Deviations: an exception decided but waiting for its next hop is not seen, so it is
//   judged as no exception (this stack sends neither of them); an exception released from the queue excuses one
//   error decided now.
//   Any frame: none to a source that names no single host. RFC 1122 section 3.2.1.3: "A host MUST silently discard
//   an incoming datagram containing an IP source address that is invalid by the rules of this section"; RFC 4291
//   section 2.7, "Multicast addresses must not be used as source addresses".
//
// A source that names no single host: over IPv4 0.0.0.0, 127/8, a group (224/4), 240/4 and the limited broadcast,
// and the broadcast address of our subnet (RFC 1122 section 3.2.1.3; RFC 1112 section 4 for groups, RFC 3021 for a
// subnet of 31 or 32 bits, which has none); over IPv6 ::, ::1 and ff00::/8 (RFC 4291 sections 2.5.2, 2.5.3, 2.7).
// A group destination: over IPv4 the limited broadcast, our subnet's broadcast address and 224/4; over IPv6 ff00::/8.
//
// Written from the RFCs, sharing no code with the stack, like WireCheck. It reads the frames, never the stack's
// structures; the counts of what the stack claims and holds are handed in by the link (HostEnvironment.hpp).

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace ReactionCheck {

// Where the host is: its IPv4 address and subnet mask (all zero without one), for its subnet's broadcast address.
struct Ours {
    std::array<std::uint8_t, 4> ip{};
    std::array<std::uint8_t, 4> mask{};
};

// What the stack claims and holds, before and after it took the frame.
struct Counts {
    std::uint64_t tcpSegmentsSent{};    // data segments decided (tcp_segments_sent)
    std::uint64_t tcpResetsSent{};      // resets decided (tcp_resets_sent)
    std::uint64_t icmpErrorsSent{};     // icmp_errors_sent
    std::uint64_t icmpv6ErrorsSent{};   // icmpv6_errors_sent
    std::uint64_t reassembled{};        // fragments_reassembled
    std::uint64_t tcpHeld{};            // connections not CLOSED plus handshakes in the backlog
};

namespace Detail {
    using Address = std::array<std::uint8_t, 16>;

    [[nodiscard]] constexpr unsigned octet(std::span<std::byte const> b,
                                           std::size_t                at) {
        return at < b.size() ? std::to_integer<unsigned>(b[at]) : 0U;
    }

    [[nodiscard]] constexpr unsigned u16(std::span<std::byte const> b,
                                         std::size_t                at) {
        return (octet(b, at) << 8U) | octet(b, at + 1);
    }

    [[nodiscard]] constexpr Address address(std::span<std::byte const> b,
                                            std::size_t                at,
                                            std::size_t                length) {
        Address a{};
        for(std::size_t i = 0; i < length; ++i) {
            a[i] = static_cast<std::uint8_t>(octet(b, at + i));
        }
        return a;
    }

    [[nodiscard]] constexpr bool v4SubnetBroadcast(Address const& a,
                                                   Ours const&    ours) {
        if(ours.ip == std::array<std::uint8_t, 4>{}) { return false; }
        unsigned hostBits = 0;
        for(std::size_t i = 0; i < 4; ++i) {
            auto const inverted = static_cast<std::uint8_t>(~ours.mask[i]);
            hostBits += static_cast<unsigned>(std::popcount(inverted));
            if((a[i] & ours.mask[i]) != (ours.ip[i] & ours.mask[i])) { return false; }
            if((a[i] & inverted) != inverted) { return false; }
        }
        return hostBits > 1;   // a /31 or /32 has no broadcast address (RFC 3021 section 2.1)
    }

    [[nodiscard]] constexpr bool v4Group(Address const& a,
                                         Ours const&    ours) {
        bool const limited = a[0] == 255 && a[1] == 255 && a[2] == 255 && a[3] == 255;
        return (a[0] >= 224 && a[0] <= 239) || limited || v4SubnetBroadcast(a, ours);
    }

    [[nodiscard]] constexpr bool v4NoSingleHost(Address const& a,
                                                Ours const&    ours) {
        bool const zero = a[0] == 0 && a[1] == 0 && a[2] == 0 && a[3] == 0;
        return zero || a[0] == 127 || a[0] >= 224 || v4SubnetBroadcast(a, ours);   // 240/4 too
    }

    [[nodiscard]] constexpr bool v6NoSingleNode(Address const& a) {
        bool upperZero = true;
        for(std::size_t i = 0; i < 15; ++i) { upperZero = upperZero && a[i] == 0; }
        return a[0] == 0xff || (upperZero && a[15] <= 1);   // ff00::/8, ::, ::1
    }

    [[nodiscard]] constexpr bool icmpError(unsigned type) {
        return type == 3 || type == 4 || type == 5 || type == 11 || type == 12;   // RFC 792
    }
}   // namespace Detail

// A received frame, read from its own octets.
struct Inbound {
    bool     ip{};
    bool     v6{};
    bool     linkBroadcast{};   // ff:ff:ff:ff:ff:ff
    bool     linkGroup{};       // any group address (I/G bit), broadcast included
    bool     toGroup{};         // the IP destination is a group (above)
    bool     fromNoOne{};       // the IP source names no single host (above)
    bool     laterPiece{};      // a fragment past the first: no upper-layer header of its own
    unsigned protocol{
      256};   // the upper layer, 256 when it cannot be seen (a piece, a walk cut short)
    unsigned        tcpFlags{};
    bool            carriesError{};   // an ICMP error, an ICMPv6 error or Redirect
    Detail::Address src{};
    Detail::Address dst{};
    unsigned        srcPort{};
    unsigned        dstPort{};
};

[[nodiscard]] constexpr Inbound read(std::span<std::byte const> frame,
                                     Ours const&                ours) {
    using namespace Detail;
    Inbound in{};
    if(frame.size() < 14) { return in; }
    in.linkGroup     = (octet(frame, 0) & 1U) != 0;
    in.linkBroadcast = true;
    for(std::size_t i = 0; i < 6; ++i) {
        in.linkBroadcast = in.linkBroadcast && octet(frame, i) == 0xff;
    }
    // The datagram ends where its IP header says, not with the frame: what follows is the link's padding ("not part
    // of the IP packet and is not included in the total length field", RFC 894) or garbage.
    auto        ip = frame.subspan(14);
    std::size_t upper{};
    switch(u16(frame, 12)) {
    case 0x0800:
        {
            if(ip.size() < 20 || (octet(ip, 0) >> 4U) != 4) { return in; }
            if(std::size_t const total = u16(ip, 2); total >= 20 && total < ip.size()) {
                ip = ip.first(total);
            }
            in.ip         = true;
            in.src        = address(ip, 12, 4);
            in.dst        = address(ip, 16, 4);
            in.toGroup    = v4Group(in.dst, ours);
            in.fromNoOne  = v4NoSingleHost(in.src, ours);
            in.laterPiece = (u16(ip, 6) & 0x1fffU) != 0;
            if(!in.laterPiece) {
                in.protocol = octet(ip, 9);
                upper       = std::size_t{octet(ip, 0) & 0xfU} * 4;
            }
            break;
        }
    case 0x86dd:
        {
            if(ip.size() < 40 || (octet(ip, 0) >> 4U) != 6) { return in; }
            if(std::size_t const total = 40 + u16(ip, 4); total < ip.size()) {
                ip = ip.first(total);
            }
            in.ip        = true;
            in.v6        = true;
            in.src       = address(ip, 8, 16);
            in.dst       = address(ip, 24, 16);
            in.toGroup   = in.dst[0] == 0xff;
            in.fromNoOne = v6NoSingleNode(in.src);
            // The extension headers (RFC 8200 section 4): hop-by-hop 0, routing 43, destination options 60, and a
            // Fragment header 44 - past it the upper layer only in the first piece.
            unsigned    next = octet(ip, 6);
            std::size_t at   = 40;
            while(next == 0 || next == 43 || next == 60 || next == 44) {
                if(at + 8 > ip.size()) { return in; }
                if(next == 44) {
                    if((u16(ip, at + 2) & 0xfff8U) != 0) {
                        in.laterPiece = true;
                        return in;
                    }
                    next = octet(ip, at);
                    at += 8;
                    continue;
                }
                next = octet(ip, at);
                at += (std::size_t{octet(ip, at + 1)} + 1) * 8;
            }
            in.protocol = next;
            upper       = at;
            break;
        }
    default: return in;
    }
    if(upper + 4 <= ip.size() && (in.protocol == 6 || in.protocol == 17)) {
        in.srcPort = u16(ip, upper);
        in.dstPort = u16(ip, upper + 2);
    }
    // A first piece may end inside the TCP header (RFC 791 section 2.3: the data is divided "on a 8 octet (64 bit)
    // boundary"): past the datagram octet() reads 0, its flags come with a later piece and no reset is judged on it.
    if(in.protocol == 6) { in.tcpFlags = octet(ip, upper + 13); }
    if(upper < ip.size()) {
        unsigned const type = octet(ip, upper);
        if(in.protocol == 1 && !in.v6) { in.carriesError = icmpError(type); }
        if(in.protocol == 58 && in.v6) { in.carriesError = type < 128 || type == 137; }
    }
    return in;
}

// A frame the stack sent, as far as these rules care.
struct Outbound {
    enum class Kind : std::uint8_t { other, tcp, icmpError, icmpv6Error };
    Kind            kind{Kind::other};
    bool            ip{};
    unsigned        tcpFlags{};
    unsigned        type{};
    unsigned        code{};
    Detail::Address dst{};
};

// No extension header: this stack sends TCP and its errors without (WireCheck judges that).
[[nodiscard]] constexpr Outbound readSent(std::span<std::byte const> frame) {
    using namespace Detail;
    Outbound    out{};
    auto const  ip = frame.size() > 14 ? frame.subspan(14) : std::span<std::byte const>{};
    std::size_t upper{};
    unsigned    protocol{};
    switch(u16(frame, 12)) {
    case 0x0800:
        if(ip.size() < 20) { return out; }
        out.ip   = true;
        out.dst  = address(ip, 16, 4);
        upper    = std::size_t{octet(ip, 0) & 0xfU} * 4;
        protocol = (u16(ip, 6) & 0x1fffU) == 0 ? octet(ip, 9) : 256;
        break;
    case 0x86dd:
        if(ip.size() < 40) { return out; }
        out.ip   = true;
        out.dst  = address(ip, 24, 16);
        upper    = 40;
        protocol = octet(ip, 6);
        break;
    default: return out;
    }
    out.type = octet(ip, upper);
    out.code = octet(ip, upper + 1);
    if(protocol == 6) {
        out.kind     = Outbound::Kind::tcp;
        out.tcpFlags = octet(ip, upper + 13);
    } else if(protocol == 1 && icmpError(out.type)) {
        out.kind = Outbound::Kind::icmpError;
    } else if(protocol == 58 && out.type >= 1 && out.type <= 4) {
        out.kind = Outbound::Kind::icmpv6Error;
    }
    return out;
}

// One received frame and what the stack did while it took it.
class Judge {
public:
    void begin(std::span<std::byte const> frame,
               Ours const&                ours,
               Counts const&              before) {
        in_     = read(frame, ours);
        before_ = before;
        seen_   = Seen{};
        active_ = true;
    }

    // A frame the link was handed; noted only between begin and end, and only when it goes to the frame's source.
    void sent(std::span<std::byte const> frame) {
        if(!active_ || !in_.ip) { return; }
        auto const out = readSent(frame);
        if(!out.ip || out.dst != in_.src) { return; }
        seen_.any = true;
        switch(out.kind) {
        case Outbound::Kind::tcp:
            seen_.tcp   = true;
            seen_.reset = seen_.reset || (out.tcpFlags & 0x04U) != 0;
            break;
        case Outbound::Kind::icmpError: seen_.icmpError = true; break;
        case Outbound::Kind::icmpv6Error:
            // The exceptions of RFC 4443 section 2.4 (e.3): Packet Too Big, Parameter Problem code 2.
            if(out.type == 2 || (out.type == 4 && out.code == 2)) { ++seen_.icmpv6Excepted; }
            break;
        case Outbound::Kind::other: break;
        }
    }

    // The rule broken while the stack took the frame, or nothing.
    [[nodiscard]] std::optional<std::string_view> end(Counts const& after) {
        active_ = false;
        if(!in_.ip) { return std::nullopt; }
        if(in_.fromNoOne && seen_.any) {
            return "a frame answers one from a source that names no single host "
                   "(RFC 1122 section 3.2.1.3, RFC 4291 section 2.7: silently discarded)";
        }
        bool const tcp = in_.protocol == 6;
        if(tcp && (in_.toGroup || in_.fromNoOne)) {
            if(seen_.tcp || after.tcpResetsSent != before_.tcpResetsSent
               || after.tcpSegmentsSent != before_.tcpSegmentsSent)
            {
                return "TCP: a segment answers one to a group or from no single host "
                       "(RFC 9293 section 3.9.2.3, MUST-57, MUST-63)";
            }
            if(after.tcpHeld > before_.tcpHeld) {
                return "TCP: a handshake or connection was made of a segment to a group or from "
                       "no single host (RFC 9293 section 3.9.2.3, MUST-57, MUST-63)";
            }
        }
        if(tcp && (in_.tcpFlags & 0x04U) != 0
           && (seen_.reset || after.tcpResetsSent != before_.tcpResetsSent))
        {
            return "TCP: a reset answers a reset (RFC 9293 sections 3.10.7.1, 3.10.7.2, 3.10.7.4)";
        }
        // A later piece that completes a datagram is judged as the datagram.
        bool const reassembled   = after.reassembled != before_.reassembled;
        bool const icmpForbidden = in_.toGroup || in_.linkBroadcast || in_.fromNoOne
                                || in_.carriesError || (in_.laterPiece && !reassembled);
        if(!in_.v6 && icmpForbidden
           && (seen_.icmpError || after.icmpErrorsSent != before_.icmpErrorsSent))
        {
            return "ICMP: an error answers a datagram it must not (RFC 1122 section 3.2.2)";
        }
        if(in_.v6) {
            bool const excepted
              = !in_.carriesError && !in_.fromNoOne;   // (e.3) - (e.5) have the exceptions
            bool const forbidden
              = in_.toGroup || in_.linkGroup || in_.fromNoOne || in_.carriesError;
            std::uint64_t const decided = after.icmpv6ErrorsSent - before_.icmpv6ErrorsSent;
            std::uint64_t const allowed = excepted ? seen_.icmpv6Excepted : 0;
            if(forbidden && decided > allowed) {
                return "ICMPv6: an error answers a packet it must not (RFC 4443 section 2.4 (e))";
            }
        }
        return std::nullopt;
    }

    [[nodiscard]] Inbound const& inbound() const { return in_; }

private:
    // What went to the received frame's source meanwhile.
    struct Seen {
        bool          any{};
        bool          tcp{};
        bool          reset{};
        bool          icmpError{};
        std::uint64_t icmpv6Excepted{};   // Packet Too Big, Parameter Problem code 2
    };

    Inbound in_{};
    Counts  before_{};
    Seen    seen_{};
    bool    active_{};
};

}   // namespace ReactionCheck

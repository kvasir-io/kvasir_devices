#pragma once
// FrameRepair: make a mutated Ethernet frame's lengths and checksums right again.
//
// A fuzzer that changes a byte inside a checksummed region makes a frame the stack drops at the checksum: the parser
// behind it never sees the malformed field, only the checksum test does. The frame mutator of the frame targets
// (FrameMutator.hpp) mutates a field and then hands the frame here, so a malformed frame reaches the code that has to
// refuse it - or answer it, which ReactionCheck.hpp judges.
//
// Written from the RFCs, like WireCheck.hpp, and sharing no code with the stack: the sum is its own (RFC 1071), the
// header walks are their own. What it repairs:
//   - IPv4 (RFC 791 section 3.1): Total Length to the bytes the frame carries behind the Ethernet header (with
//     `lengths`), the header checksum over IHL words.
//   - IPv6 (RFC 8200 section 3): Payload Length to the bytes behind the fixed header (with `lengths`).
//   - Behind a datagram that is not a piece (IPv4: MF clear and offset 0; IPv6: no Fragment header, or an atomic one,
//     RFC 6946): UDP's length field (RFC 768, with `lengths`) and its checksum (RFC 768; zero over IPv4 is left
//     zero: "no checksum"), TCP's (RFC 9293 section 3.1), ICMP's (RFC 792), IGMP's (RFC 2236 section 2.3) and
//     ICMPv6's (RFC 4443 section 2.3). The pseudo headers: RFC 9293 section 3.1 / RFC 768 for IPv4, RFC 8200
//     section 8.1 for IPv6.
// A piece of a datagram carries no transport header to sum alone: left as it is. So is anything it cannot walk (an
// IHL past the frame, an extension header past it, an unknown next header).

#include <cstddef>
#include <cstdint>
#include <span>

namespace FrameRepair {

// What to repair: the checksums always, the length fields only when asked - a length that disagrees with the frame
// is a malformation worth sending as it is.
enum class Mode : std::uint8_t { checksums, lengthsAndChecksums };

// What was found to repair, for the tests: the transport protocol whose checksum was written (0: none).
struct Repaired {
    bool          ipHeader{};
    std::uint8_t  transport{};
    std::uint16_t transportLength{};
};

namespace Detail {
    [[nodiscard]] constexpr unsigned octet(std::span<std::byte const> b,
                                           std::size_t                at) {
        return std::to_integer<unsigned>(b[at]);
    }

    [[nodiscard]] constexpr unsigned u16(std::span<std::byte const> b,
                                         std::size_t                at) {
        return (octet(b, at) << 8U) | octet(b, at + 1);
    }

    constexpr void put16(std::span<std::byte> b,
                         std::size_t          at,
                         unsigned             value) {
        b[at]     = static_cast<std::byte>((value >> 8U) & 0xffU);
        b[at + 1] = static_cast<std::byte>(value & 0xffU);
    }

    // RFC 1071 section 1: the one's complement sum of 16-bit words, an odd last byte padded with zero on the right.
    [[nodiscard]] constexpr std::uint32_t sum(std::span<std::byte const> b,
                                              std::uint32_t              acc) {
        std::size_t i = 0;
        for(; i + 1 < b.size(); i += 2) { acc += u16(b, i); }
        if(i < b.size()) { acc += octet(b, i) << 8U; }
        return acc;
    }

    // The checksum field's value: the complement of the folded sum (RFC 1071 section 1).
    [[nodiscard]] constexpr unsigned complement(std::uint32_t acc) {
        while((acc >> 16U) != 0) { acc = (acc & 0xffffU) + (acc >> 16U); }
        return ~acc & 0xffffU;
    }

    // Where a transport protocol keeps its checksum, or 0 for one this does not repair behind that IP version.
    [[nodiscard]] constexpr std::size_t checksumAt(unsigned protocol,
                                                   bool     v6) {
        switch(protocol) {
        case 1:                        // ICMP (RFC 792)
        case 2:   return v6 ? 0 : 2;   // IGMP (RFC 2236 section 2.3)
        case 6:   return 16;           // TCP (RFC 9293 section 3.1)
        case 17:  return 6;            // UDP (RFC 768)
        case 58:  return v6 ? 2 : 0;   // ICMPv6 (RFC 4443 section 2.1)
        default:  return 0;
        }
    }

    // The transport header's checksum, `pseudo` the pseudo header's sum (0 for ICMP and IGMP over IPv4, which have
    // none). The smallest header a protocol needs to hold its checksum is checked first.
    constexpr bool repairTransport(std::span<std::byte> l4,
                                   unsigned             protocol,
                                   std::uint32_t        pseudo,
                                   bool                 v6,
                                   Mode                 mode) {
        std::size_t const at = checksumAt(protocol, v6);
        if(at == 0 || l4.size() < at + 2) { return false; }
        if(protocol == 17) {
            if(mode == Mode::lengthsAndChecksums && l4.size() >= 8 && l4.size() <= 0xffff) {
                put16(l4, 4, static_cast<unsigned>(l4.size()));
            }
            // RFC 768: over IPv4 an all-zero checksum means none was computed - a malformation of its own over IPv6
            // (RFC 8200 section 8.1), left as it is over both.
            if(u16(l4, 6) == 0) { return true; }
        }
        put16(l4, at, 0);
        unsigned value = complement(sum(l4, pseudo));
        // RFC 768: a computed zero is sent as all ones (UDP alone; the others have no "none").
        if(protocol == 17 && value == 0) { value = 0xffff; }
        put16(l4, at, value);
        return true;
    }

    constexpr Repaired ipv4(std::span<std::byte> ip,
                            Mode                 mode) {
        Repaired done{};
        if(ip.size() < 20 || (octet(ip, 0) >> 4U) != 4) { return done; }
        std::size_t const ihl = std::size_t{octet(ip, 0) & 0xfU} * 4;
        if(ihl < 20 || ihl > ip.size()) { return done; }
        if(mode == Mode::lengthsAndChecksums && ip.size() <= 0xffff) {
            put16(ip, 2, static_cast<unsigned>(ip.size()));
        }
        put16(ip, 10, 0);
        put16(ip, 10, complement(sum(ip.first(ihl), 0)));
        done.ipHeader           = true;
        std::size_t const total = u16(ip, 2);
        if(total < ihl || total > ip.size()) { return done; }
        bool const piece = (u16(ip, 6) & 0x3fffU) != 0;   // MF or an offset (RFC 791 section 3.1)
        if(piece) { return done; }
        unsigned const protocol = octet(ip, 9);
        auto const     l4       = ip.subspan(ihl, total - ihl);
        std::uint32_t  pseudo   = 0;
        if(protocol == 6 || protocol == 17) {
            pseudo = sum(ip.subspan(12, 8), protocol + static_cast<std::uint32_t>(l4.size()));
        }
        if(repairTransport(l4, protocol, pseudo, false, mode)) {
            done.transport       = static_cast<std::uint8_t>(protocol);
            done.transportLength = static_cast<std::uint16_t>(l4.size());
        }
        return done;
    }

    constexpr Repaired ipv6(std::span<std::byte> ip,
                            Mode                 mode) {
        Repaired done{};
        if(ip.size() < 40 || (octet(ip, 0) >> 4U) != 6) { return done; }
        if(mode == Mode::lengthsAndChecksums && ip.size() - 40 <= 0xffff) {
            put16(ip, 4, static_cast<unsigned>(ip.size() - 40));
        }
        done.ipHeader           = true;
        std::size_t const total = 40 + u16(ip, 4);
        if(total > ip.size()) { return done; }
        // The extension headers before the upper layer (RFC 8200 section 4): hop-by-hop 0, routing 43, destination
        // options 60 - (length + 1) units of 8 - and the Fragment header 44, 8 bytes: an atomic one (offset 0, M
        // clear) has the whole upper layer behind it, any other a piece.
        unsigned    next = octet(ip, 6);
        std::size_t at   = 40;
        while(next == 0 || next == 43 || next == 60 || next == 44) {
            if(at + 8 > total) { return done; }
            if(next == 44) {
                if((u16(ip, at + 2) & 0xfff9U) != 0) { return done; }   // a piece
                next = octet(ip, at);
                at += 8;
                continue;
            }
            next = octet(ip, at);
            at += (std::size_t{octet(ip, at + 1)} + 1) * 8;
        }
        if(at > total) { return done; }
        auto const          l4 = ip.subspan(at, total - at);
        std::uint32_t const pseudo
          = sum(ip.subspan(8, 32), next + static_cast<std::uint32_t>(l4.size()));
        if(repairTransport(l4, next, pseudo, true, mode)) {
            done.transport       = static_cast<std::uint8_t>(next);
            done.transportLength = static_cast<std::uint16_t>(l4.size());
        }
        return done;
    }
}   // namespace Detail

// Repair `frame` (an Ethernet frame, no VLAN tag) in place; what was repaired.
constexpr Repaired repair(std::span<std::byte> frame,
                          Mode                 mode = Mode::lengthsAndChecksums) {
    if(frame.size() < 14) { return {}; }
    switch(Detail::u16(frame, 12)) {
    case 0x0800: return Detail::ipv4(frame.subspan(14), mode);
    case 0x86dd: return Detail::ipv6(frame.subspan(14), mode);
    default:     return {};
    }
}

}   // namespace FrameRepair

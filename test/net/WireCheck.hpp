#pragma once
// WireCheck: is this a frame a host may send?
//
// Every test link hands each frame the stack emits to WireCheck::broken(), and so do the fuzz targets and the stack
// as a process: whatever the test was about, the frame has to be one the RFCs allow a host to put on the wire. The
// stack's own tests ask "did it answer"; this asks "is the answer well-formed", for every frame and for nothing.
//
// It is written from the RFCs and shares no code with the stack - no header of it is included here, the checksum is
// summed again, the option walks are its own. A checker that asks the code under test what a frame looks like cannot
// disagree with it. Each rule names its source. What it does not judge: whether the frame should have been sent at
// all, or its payload.
//
// The rules follow what a host SENDS, which is stricter than what it must accept: no reserved bit set, no byte
// behind the datagram (a frame longer than its IP datagram carries whatever was in the buffer), checksums present
// and right.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace WireCheck {

using Mac = std::array<std::uint8_t, 6>;

namespace Detail {

    class Bytes {
    public:
        explicit constexpr Bytes(std::span<std::byte const> bytes) : bytes_{bytes} {}

        [[nodiscard]] constexpr std::size_t size() const { return bytes_.size(); }

        [[nodiscard]] constexpr std::uint8_t u8(std::size_t at) const {
            return at < bytes_.size() ? std::to_integer<std::uint8_t>(bytes_[at]) : std::uint8_t{0};
        }

        [[nodiscard]] constexpr std::uint16_t u16(std::size_t at) const {
            return static_cast<std::uint16_t>((u8(at) << 8) | u8(at + 1));
        }

        [[nodiscard]] constexpr Bytes from(std::size_t at) const {
            return Bytes{at <= bytes_.size() ? bytes_.subspan(at) : std::span<std::byte const>{}};
        }

        [[nodiscard]] constexpr Bytes first(std::size_t count) const {
            return Bytes{bytes_.first(count < bytes_.size() ? count : bytes_.size())};
        }

        // RFC 1071: the one's complement sum of the 16-bit words, an odd last byte padded with zero on the right.
        [[nodiscard]] constexpr std::uint32_t sum(std::uint32_t start = 0) const {
            std::uint32_t total = start;
            for(std::size_t at = 0; at + 1 < bytes_.size(); at += 2) { total += u16(at); }
            if(bytes_.size() % 2 != 0) {
                total += static_cast<std::uint32_t>(u8(bytes_.size() - 1)) << 8;
            }
            return total;
        }

    private:
        std::span<std::byte const> bytes_;
    };

    // A summed region is right when the folded sum, checksum field included, is all ones (RFC 1071 section 1).
    [[nodiscard]] constexpr bool sumsToOnes(std::uint32_t sum) {
        while((sum >> 16) != 0) { sum = (sum & 0xffff) + (sum >> 16); }
        return sum == 0xffff;
    }

    constexpr std::uint8_t protocolIcmp   = 1;
    constexpr std::uint8_t protocolTcp    = 6;
    constexpr std::uint8_t protocolUdp    = 17;
    constexpr std::uint8_t protocolIcmpv6 = 58;

    using Finding = std::optional<std::string_view>;

    // ----- TCP (RFC 9293), behind either IP ---------------------------------------------------------------------
    [[nodiscard]] constexpr Finding tcp(Bytes         segment,
                                        std::uint32_t pseudoHeaderSum) {
        if(segment.size() < 20) { return "TCP: shorter than its header (RFC 9293 3.1)"; }
        if(!sumsToOnes(segment.sum(pseudoHeaderSum))) {
            return "TCP: checksum wrong (RFC 9293 3.1)";
        }
        // Port 0 is reserved (RFC 6335 section 6). A reset too: this stack drops a segment from or to port 0
        // unanswered (Tcp::noConnection), where Linux would answer it from port 0 (tcp_v4_rcv to no_tcp_socket,
        // tcp_v4_send_reset).
        if(segment.u16(0) == 0 || segment.u16(2) == 0) {
            return "TCP: port 0 (RFC 6335 section 6)";
        }
        std::size_t const header = static_cast<std::size_t>(segment.u8(12) >> 4) * 4;
        if(header < 20 || header > segment.size()) {
            return "TCP: data offset outside the segment (RFC 9293 3.1)";
        }
        if((segment.u8(12) & 0x0f) != 0) {
            return "TCP: reserved bits set (RFC 9293 3.1: must be zero in generated segments)";
        }
        std::uint8_t const flags = segment.u8(13);
        bool const         fin   = (flags & 0x01) != 0;
        bool const         syn   = (flags & 0x02) != 0;
        bool const         rst   = (flags & 0x04) != 0;
        bool const         ack   = (flags & 0x10) != 0;
        if(syn && fin) { return "TCP: SYN and FIN together"; }
        if(syn && rst) { return "TCP: SYN and RST together"; }
        if(!syn && !rst && !ack) {
            return "TCP: neither SYN, RST nor ACK (RFC 9293 3.1: ACK is always sent once a "
                   "connection is "
                   "established)";
        }
        // The options: a list of kind, length, value; kind 0 ends it and kind 1 is one byte (RFC 9293 3.1).
        for(std::size_t at = 20; at < header;) {
            std::uint8_t const kind = segment.u8(at);
            if(kind == 0) {
                // RFC 9293 section 3.1: "The content of the header beyond the End of Option List Option MUST be
                // header padding of zeros" (MUST-69).
                for(std::size_t rest = at + 1; rest < header; ++rest) {
                    if(segment.u8(rest) != 0) {
                        return "TCP: something behind End of Option List (RFC 9293 3.1)";
                    }
                }
                break;
            }
            if(kind == 1) {
                ++at;
                continue;
            }
            if(at + 1 >= header) { return "TCP: an option without its length byte"; }
            std::size_t const length = segment.u8(at + 1);
            if(length < 2 || at + length > header) { return "TCP: an option runs past the header"; }
            switch(kind) {
            case 2:
                if(length != 4) { return "TCP: MSS option not 4 bytes (RFC 9293 3.2)"; }
                if(!syn) { return "TCP: MSS option outside a SYN (RFC 9293 3.7.1)"; }
                break;
            case 3:
                if(length != 3) { return "TCP: window scale option not 3 bytes (RFC 7323 2.2)"; }
                if(!syn) { return "TCP: window scale option outside a SYN (RFC 7323 2.2)"; }
                if(segment.u8(at + 2) > 14) { return "TCP: window scale above 14 (RFC 7323 2.3)"; }
                break;
            case 4:
                if(length != 2) {
                    return "TCP: SACK-permitted option not 2 bytes (RFC 2018 section 2)";
                }
                if(!syn) { return "TCP: SACK-permitted option outside a SYN (RFC 2018 section 2)"; }
                break;
            case 5:
                if(length < 10 || (length - 2) % 8 != 0) {
                    return "TCP: SACK option not 2 + 8n bytes (RFC 2018 section 3)";
                }
                if(syn) { return "TCP: SACK blocks in a SYN"; }
                break;
            case 8:
                if(length != 10) { return "TCP: timestamps option not 10 bytes (RFC 7323 3.2)"; }
                break;
            default: break;
            }
            at += length;
        }
        return std::nullopt;
    }

    // ----- UDP (RFC 768), behind either IP ----------------------------------------------------------------------
    [[nodiscard]] constexpr Finding udp(Bytes         datagram,
                                        std::uint32_t pseudoHeaderSum,
                                        bool          checksumRequired) {
        if(datagram.size() < 8) { return "UDP: shorter than its header (RFC 768)"; }
        if(datagram.u16(4) != datagram.size()) {
            return "UDP: its length is not the IP payload's (RFC 768)";
        }
        if(datagram.u16(2) == 0) { return "UDP: destination port 0"; }
        if(datagram.u16(6) == 0) {
            // RFC 1122 4.1.3.4: checksumming is on by default. RFC 8200 8.1: over IPv6 it is not optional.
            return checksumRequired ? Finding{"UDP: no checksum over IPv6 (RFC 8200 8.1)"}
                                    : Finding{"UDP: no checksum (RFC 1122 4.1.3.4)"};
        }
        if(!sumsToOnes(datagram.sum(pseudoHeaderSum))) { return "UDP: checksum wrong (RFC 768)"; }
        return std::nullopt;
    }

    // ----- IPv4 (RFC 791) ------------------------------------------------------------------------------------------
    [[nodiscard]] constexpr Finding ipv4(Bytes      packet,
                                         Mac const& destinationMac) {
        if(packet.size() < 20) { return "IPv4: shorter than its header (RFC 791 3.1)"; }
        if((packet.u8(0) >> 4) != 4) { return "IPv4: version is not 4"; }
        std::size_t const header = static_cast<std::size_t>(packet.u8(0) & 0x0f) * 4;
        if(header < 20 || header > packet.size()) {
            return "IPv4: header length outside the packet";
        }
        std::size_t const total = packet.u16(2);
        if(total < header) { return "IPv4: total length below the header length"; }
        if(total > packet.size()) { return "IPv4: total length past the end of the frame"; }
        if(total < packet.size()) {
            return "IPv4: bytes behind the datagram - whatever the buffer held goes out with it";
        }
        if(!sumsToOnes(packet.first(header).sum())) {
            return "IPv4: header checksum wrong (RFC 791 3.1)";
        }
        if((packet.u8(6) & 0x80) != 0) { return "IPv4: reserved flag set (RFC 791 3.1)"; }
        if(packet.u8(8) == 0) { return "IPv4: time to live 0 (RFC 791 3.2)"; }

        std::uint8_t const protocol = packet.u8(9);
        std::array const   source{packet.u8(12), packet.u8(13), packet.u8(14), packet.u8(15)};
        std::array const   destination{packet.u8(16), packet.u8(17), packet.u8(18), packet.u8(19)};
        bool const         fromNowhere = source == std::array<std::uint8_t, 4>{};
        // RFC 1122 3.2.1.3: a source is never a multicast, broadcast or loopback address, and 0.0.0.0 only while
        // the host is finding out its own address - which here is the DHCP client (UDP 68 to 67).
        if(source[0] >= 224) {
            return "IPv4: source is a multicast or broadcast address (RFC 1122 3.2.1.3)";
        }
        if(source[0] == 127) { return "IPv4: source is a loopback address (RFC 1122 3.2.1.3)"; }
        // RFC 1122 3.2.1.3 (a): { 0, 0 } "MUST NOT be sent, except as a source address".
        if(destination == std::array<std::uint8_t, 4>{}) {
            return "IPv4: destination 0.0.0.0 (RFC 1122 3.2.1.3 (a))";
        }

        // RFC 1112 6.4: a group address goes to 01:00:5e and its low 23 bits; the limited broadcast to all ones.
        bool const toGroup = destination[0] >= 224 && destination[0] < 240;
        Mac const  groupMac{0x01,
                            0x00,
                            0x5e,
                            static_cast<std::uint8_t>(destination[1] & 0x7f),
                            destination[2],
                            destination[3]};
        // Any group hardware address but the broadcast one (a subnet's broadcast goes there): this stack learns none
        // as a neighbour's (NeighborCache::learn), so none carries a datagram to one host.
        bool const macIsV4Group = (destinationMac[0] & 1U) != 0
                               && destinationMac != Mac{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
        if(toGroup && destinationMac != groupMac) {
            return "IPv4: a group destination not on its group hardware address (RFC 1112 6.4)";
        }
        if(macIsV4Group && !toGroup) {
            return "IPv4: a group hardware address under a destination that is no group (RFC 1112 "
                   "6.4)";
        }
        if(destination == std::array<std::uint8_t, 4>{255, 255, 255, 255}
           && destinationMac != Mac{0xff, 0xff, 0xff, 0xff, 0xff, 0xff})
        {
            return "IPv4: the limited broadcast not on the broadcast hardware address (RFC 1122 "
                   "3.3.6)";
        }

        std::uint16_t const fragment      = packet.u16(6);
        bool const          moreFragments = (fragment & 0x2000) != 0;
        std::size_t const   offset        = static_cast<std::size_t>(fragment & 0x1fff) * 8;
        Bytes const         payload       = packet.first(total).from(header);
        if(moreFragments && payload.size() % 8 != 0) {
            return "IPv4: a fragment that is not the last is not a multiple of 8 bytes (RFC 791 "
                   "3.2)";
        }
        if(offset + payload.size() > 65535 - header) {
            return "IPv4: a fragment past the largest datagram (RFC 791 3.1)";
        }
        if(fromNowhere
           && !(protocol == protocolUdp && !moreFragments && offset == 0 && payload.u16(0) == 68
                && payload.u16(2) == 67))
        {
            return "IPv4: source 0.0.0.0 outside address configuration (RFC 1122 3.2.1.3)";
        }
        if(moreFragments || offset != 0) {
            return std::nullopt;
        }   // a piece: no transport header to judge

        // The pseudo header: source, destination, zero, protocol, transport length (RFC 768, RFC 9293 3.1).
        std::uint32_t const pseudo
          = packet.from(12).first(8).sum() + protocol + static_cast<std::uint32_t>(payload.size());
        switch(protocol) {
        case protocolTcp: return tcp(payload, pseudo);
        case protocolUdp: return udp(payload, pseudo, false);
        case protocolIcmp:
            if(payload.size() < 8) { return "ICMP: shorter than its header (RFC 792)"; }
            if(!sumsToOnes(payload.sum())) { return "ICMP: checksum wrong (RFC 792)"; }
            return std::nullopt;
        case 2:   // IGMP (RFC 2236): eight bytes, its own checksum, TTL 1
            if(payload.size() < 8) { return "IGMP: shorter than 8 bytes (RFC 2236 section 2)"; }
            if(!sumsToOnes(payload.sum())) { return "IGMP: checksum wrong (RFC 2236 2.3)"; }
            if(packet.u8(8) != 1) { return "IGMP: time to live is not 1 (RFC 2236 section 2)"; }
            return std::nullopt;
        default: return "IPv4: a protocol this stack does not speak";
        }
    }

    // ----- IPv6 (RFC 8200) ----------------------------------------------------------------------------------------
    [[nodiscard]] constexpr Finding icmpv6(Bytes         message,
                                           std::uint32_t pseudoHeaderSum,
                                           std::uint8_t  hopLimit,
                                           bool          routerAlert) {
        if(message.size() < 4) { return "ICMPv6: shorter than its header (RFC 4443 2.1)"; }
        if(!sumsToOnes(message.sum(pseudoHeaderSum))) {
            return "ICMPv6: checksum wrong (RFC 4443 2.3)";
        }
        std::uint8_t const type = message.u8(0);
        // Neighbor discovery: router solicitation 133 to redirect 137.
        if(type >= 133 && type <= 137) {
            if(hopLimit != 255) {
                return "ICMPv6: a neighbor discovery message without hop limit 255 (RFC 4861 "
                       "section 4)";
            }
            if(message.u8(1) != 0) {
                return "ICMPv6: a neighbor discovery message with a code (RFC 4861)";
            }
            constexpr std::array<std::size_t, 5> fixedBytes{8, 16, 24, 24, 40};
            std::size_t const fixed = fixedBytes[static_cast<std::size_t>(type - 133)];
            if(message.size() < fixed) { return "ICMPv6: a neighbor discovery message cut short"; }
            // Options: type, length in units of 8 bytes, never 0 (RFC 4861 4.6).
            for(std::size_t at = fixed; at < message.size();) {
                std::size_t const length = static_cast<std::size_t>(message.u8(at + 1)) * 8;
                if(length == 0) {
                    return "ICMPv6: a neighbor discovery option of length 0 (RFC 4861 4.6)";
                }
                if(at + length > message.size()) {
                    return "ICMPv6: a neighbor discovery option past the message (RFC 4861 4.6)";
                }
                at += length;
            }
        }
        // Multicast listener discovery: query 130, report 131, done 132 (RFC 2710), version 2 report 143.
        if((type >= 130 && type <= 132) || type == 143) {
            if(hopLimit != 1) {
                return "ICMPv6: an MLD message without hop limit 1 (RFC 2710 section 3)";
            }
            if(!routerAlert) {
                return "ICMPv6: an MLD message without the router alert option (RFC 2710 section "
                       "3)";
            }
        }
        return std::nullopt;
    }

    // RFC 4861 4.3, RFC 3590: the unspecified source only on a duplicate address probe and on MLD; RFC 4861 4.1: and on
    // a router solicitation from an interface with no address assigned yet.
    inline constexpr std::string_view unspecifiedSource
      = "IPv6: unspecified source outside a duplicate address probe, a router solicitation or MLD "
        "(RFC 4861 "
        "4.1, 4.3, RFC 3590)";

    // RFC 4861 4.1 and 4.3: a router or neighbor solicitation from the unspecified address carries no source
    // link-layer address option (type 1): there is no address to bind it to.
    [[nodiscard]] constexpr bool sourceLinkLayerOption(Bytes       message,
                                                       std::size_t fixed) {
        for(std::size_t at = fixed; at + 2 <= message.size();) {
            std::size_t const length = static_cast<std::size_t>(message.u8(at + 1)) * 8;
            if(message.u8(at) == 1) { return true; }
            if(length == 0) { return false; }
            at += length;
        }
        return false;
    }

    [[nodiscard]] constexpr Finding ipv6(Bytes      packet,
                                         Mac const& destinationMac) {
        if(packet.size() < 40) { return "IPv6: shorter than its header (RFC 8200 section 3)"; }
        if((packet.u8(0) >> 4) != 6) { return "IPv6: version is not 6"; }
        std::size_t const payloadLength = packet.u16(4);
        if(40 + payloadLength > packet.size()) {
            return "IPv6: payload length past the end of the frame";
        }
        if(40 + payloadLength < packet.size()) {
            return "IPv6: bytes behind the packet - whatever the buffer held goes out with it";
        }
        std::uint8_t const hopLimit = packet.u8(7);
        if(hopLimit == 0) { return "IPv6: hop limit 0"; }
        // RFC 4291 2.7: "Multicast addresses must not be used as source addresses".
        if(packet.u8(8) == 0xff) { return "IPv6: source is a multicast address (RFC 4291 2.7)"; }
        bool fromNowhere = true;
        for(std::size_t at = 8; at < 24; ++at) { fromNowhere = fromNowhere && packet.u8(at) == 0; }
        bool isLoopback = packet.u8(23) == 1;
        for(std::size_t at = 8; at < 23; ++at) { isLoopback = isLoopback && packet.u8(at) == 0; }
        if(isLoopback) { return "IPv6: source is the loopback address (RFC 4291 2.5.3)"; }
        // RFC 4291 2.5.2: "The unspecified address must not be used as the destination address of IPv6 packets".
        bool toNowhere = true;
        for(std::size_t at = 24; at < 40; ++at) { toNowhere = toNowhere && packet.u8(at) == 0; }
        if(toNowhere) { return "IPv6: destination is the unspecified address (RFC 4291 2.5.2)"; }

        // RFC 2464 section 7: a multicast destination goes to 33:33 and its last four bytes.
        bool const toGroup = packet.u8(24) == 0xff;
        Mac const  groupMac{0x33, 0x33, packet.u8(36), packet.u8(37), packet.u8(38), packet.u8(39)};
        // Any group hardware address, not only 33:33: this stack learns none as a neighbour's (NeighborCache::learn).
        bool const macIsV6Group = (destinationMac[0] & 1U) != 0;
        if(toGroup && destinationMac != groupMac) {
            return "IPv6: a multicast destination not on its group hardware address (RFC 2464 "
                   "section 7)";
        }
        if(macIsV6Group && !toGroup) {
            return "IPv6: a group hardware address under a unicast destination (RFC 2464 section "
                   "7)";
        }

        // The extension headers this stack sends: hop-by-hop options (MLD's router alert) and fragment.
        std::uint8_t next        = packet.u8(6);
        std::size_t  at          = 40;
        bool         routerAlert = false;
        if(next == 0) {
            std::size_t const length = (static_cast<std::size_t>(packet.u8(at + 1)) + 1) * 8;
            if(at + length > packet.size()) {
                return "IPv6: hop-by-hop header past the packet (RFC 8200 4.3)";
            }
            // Its options: Pad1 is one byte of 0; the others are type, length, value (RFC 8200 4.2).
            for(std::size_t option = at + 2; option < at + length;) {
                std::uint8_t const type = packet.u8(option);
                if(type == 0) {
                    ++option;
                    continue;
                }
                std::size_t const optionLength = packet.u8(option + 1);
                if(option + 2 + optionLength > at + length) {
                    return "IPv6: a hop-by-hop option past its header (RFC 8200 4.2)";
                }
                if(type == 5 && optionLength == 2) { routerAlert = true; }   // RFC 2711
                option += 2 + optionLength;
            }
            next = packet.u8(at);
            at += length;
        }
        if(next == 44) {
            if(at + 8 > packet.size()) {
                return "IPv6: fragment header past the packet (RFC 8200 4.5)";
            }
            std::uint16_t const offsetAndFlags = packet.u16(at + 2);
            bool const          more           = (offsetAndFlags & 1) != 0;
            std::size_t const   offset         = offsetAndFlags >> 3;
            if(packet.u8(at + 1) != 0 || (offsetAndFlags & 0x6) != 0) {
                return "IPv6: reserved bits of the fragment header set (RFC 8200 4.5)";
            }
            if(more && (packet.size() - at - 8) % 8 != 0) {
                return "IPv6: a fragment that is not the last is not a multiple of 8 bytes (RFC "
                       "8200 4.5)";
            }
            // A piece: no transport header to judge - and no duplicate address probe or MLD message, which are
            // never cut in pieces, so none of them may come from ::.
            if(more || offset != 0) {
                if(fromNowhere) { return unspecifiedSource; }
                return std::nullopt;
            }
            next = packet.u8(at);
            at += 8;
        }

        Bytes const payload = packet.from(at);
        // RFC 4861 4.1, 4.3, RFC 3590: the unspecified source only on a router solicitation, a duplicate address
        // probe and on MLD.
        if(fromNowhere) {
            std::uint8_t const type = next == protocolIcmpv6 ? payload.u8(0) : std::uint8_t{0};
            if(!(type == 133 || type == 135 || type == 131 || type == 132 || type == 143)) {
                return unspecifiedSource;
            }
            if((type == 133 || type == 135) && sourceLinkLayerOption(payload, type == 133 ? 8 : 24))
            {
                return "ICMPv6: a solicitation from the unspecified address with a source "
                       "link-layer address option "
                       "(RFC 4861 4.1, 4.3)";
            }
        }
        // The pseudo header: source, destination, upper-layer length, next header (RFC 8200 8.1).
        std::uint32_t const pseudo
          = packet.from(8).first(32).sum() + static_cast<std::uint32_t>(payload.size()) + next;
        switch(next) {
        case protocolTcp:    return tcp(payload, pseudo);
        case protocolUdp:    return udp(payload, pseudo, true);
        case protocolIcmpv6: return icmpv6(payload, pseudo, hopLimit, routerAlert);
        case 59:             return std::nullopt;   // no next header
        default:             return "IPv6: a next header this stack does not speak";
        }
    }

    // ----- ARP (RFC 826) ------------------------------------------------------------------------------------------
    [[nodiscard]] constexpr Finding arp(Bytes      packet,
                                        Mac const& sourceMac,
                                        Mac const& destinationMac) {
        if(packet.size() < 28) { return "ARP: shorter than 28 bytes (RFC 826)"; }
        if(packet.u16(0) != 1 || packet.u16(2) != 0x0800 || packet.u8(4) != 6 || packet.u8(5) != 4)
        {
            return "ARP: not Ethernet and IPv4 with 6- and 4-byte addresses (RFC 826)";
        }
        if(packet.u16(6) != 1 && packet.u16(6) != 2) {
            return "ARP: neither request nor reply (RFC 826)";
        }
        for(std::size_t i = 0; i < 6; ++i) {
            if(packet.u8(8 + i) != sourceMac[i]) {
                return "ARP: the sender hardware address is not the frame's source (RFC 826)";
            }
        }
        // A reply goes to the one host that asked, or to all (an announcement): never to a group hardware address,
        // which this stack learns as no neighbour's (NeighborCache::learn; RFC 1812 section 3.3.2).
        bool const toAll = destinationMac == Mac{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
        if(packet.u16(6) == 2 && (destinationMac[0] & 1U) != 0 && !toAll) {
            return "ARP: a reply to a group hardware address (RFC 1812 3.3.2)";
        }
        return std::nullopt;
    }

}   // namespace Detail

// The rule `frame` breaks, or nothing. `ourMac` is the hardware address of the host that is said to have sent it.
[[nodiscard]] constexpr std::optional<std::string_view> broken(std::span<std::byte const> frame,
                                                               Mac const&                 ourMac) {
    Detail::Bytes const bytes{frame};
    if(bytes.size() < 14) { return "Ethernet: shorter than its header"; }
    if(bytes.size() > 1514) { return "Ethernet: longer than 1500 bytes of payload (IEEE 802.3)"; }
    Mac destination{};
    Mac source{};
    for(std::size_t i = 0; i < 6; ++i) {
        destination[i] = bytes.u8(i);
        source[i]      = bytes.u8(6 + i);
    }
    if((source[0] & 1) != 0) { return "Ethernet: a group address as source (IEEE 802.3)"; }
    if(source != ourMac) { return "Ethernet: the source is not this host's hardware address"; }
    switch(bytes.u16(12)) {
    case 0x0800: return Detail::ipv4(bytes.from(14), destination);
    case 0x0806: return Detail::arp(bytes.from(14), source, destination);
    case 0x86dd: return Detail::ipv6(bytes.from(14), destination);
    default:     return "Ethernet: a type this stack does not speak";
    }
}

}   // namespace WireCheck

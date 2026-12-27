#pragma once
#include "kvasir/Net/Address.hpp"   // Ipv4Address, MacAddress
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Hot.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <ranges>
#include <span>
#include <string_view>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// IPv6 address (16 bytes, network order) + a unified IpAddr that holds either
// family, so the UDP/TCP code is written once for both.
// ---------------------------------------------------------------------------

struct Ipv6Address {
    std::array<std::byte, 16> bytes{};

    [[nodiscard]] static constexpr bool isHexDigit(char digit) {
        return (digit >= '0' && digit <= '9') || (digit >= 'a' && digit <= 'f')
            || (digit >= 'A' && digit <= 'F');
    }

    // Only ever called behind an isHexDigit check. It used to answer 0 for
    // anything else, which is how a typo in a literal silently became a
    // DIFFERENT address rather than a diagnostic.
    [[nodiscard]] static constexpr int hexDigitValue(char digit) {
        if(digit >= '0' && digit <= '9') { return digit - '0'; }
        if(digit >= 'a' && digit <= 'f') { return digit - 'a' + 10; }
        return digit - 'A' + 10;
    }

    // One colon-separated run of hex groups, e.g. "2001:db8:1". Returns how
    // many it wrote. Shared by both halves of a "::" address, which is why it
    // is a named function rather than a lambda inside the parser.
    //
    // Strict, like the v4/MAC parsers in Address.hpp: every group is one to
    // four hex digits and every ':' sits between two groups. Each assert marks
    // something the old parser accepted silently.
    //
    // Returns nullopt on anything malformed; the asserting entry points wrap
    // this, so a literal still fails the build and run-time text (see
    // from_text) is refused rather than misread.
    [[nodiscard]] static constexpr std::optional<std::size_t> parseGroups(std::string_view text,
                                                                          std::array<std::uint16_t,
                                                                                     8>&   into) {
        std::size_t written = 0;
        std::size_t cursor  = 0;
        while(cursor < text.size()) {
            std::uint16_t group  = 0;
            std::size_t   digits = 0;
            while(cursor < text.size() && text[cursor] != ':') {
                if(!isHexDigit(text[cursor])) { return std::nullopt; }   // junk used to parse as 0
                group = static_cast<std::uint16_t>((group << 4) | hexDigitValue(text[cursor]));
                ++digits;
                ++cursor;
            }
            if(digits < 1) { return std::nullopt; }   // empty group: stray ':' or a second "::"
            if(digits > 4) { return std::nullopt; }   // overflow used to keep only the low 16 bits
            if(written >= into.size()) {
                return std::nullopt;
            }   // a ninth group used to be ignored
            into[written++] = group;
            if(cursor < text.size()) {
                ++cursor;   // step over the ':'
                if(cursor >= text.size()) {
                    return std::nullopt;
                }   // trailing ':' used to be skipped
            }
        }
        return written;
    }

    // Where the "::" run starts, or npos.
    [[nodiscard]] static constexpr std::size_t findDoubleColon(std::string_view text) {
        return text.find("::");
    }

    // A textual IPv6 address with at most one "::" run. (No embedded IPv4 and
    // no zone id - enough for literals and configuration; both now assert
    // instead of quietly parsing to something else.) Malformed text asserts,
    // exactly as the v4/MAC parsers do: evaluated at compile time - the
    // intended use - that is a failed build, not a different address.
    [[nodiscard]] static constexpr std::optional<std::array<std::byte,
                                                            16>>
    tryFromString(std::string_view text) {
        std::array<std::uint16_t, 8> groups{};
        auto const                   doubleColon = findDoubleColon(text);

        if(doubleColon == std::string_view::npos) {
            // Without "::" nothing may be elided: all eight groups, spelled
            // out. Short text used to zero-fill the tail, so "2001:db8:1"
            // quietly meant "2001:db8:1::".
            auto const count = parseGroups(text, groups);
            if(!count || *count != groups.size()) { return std::nullopt; }
        } else {
            // The groups before "::" sit at the front, the ones after it at the
            // back, and the gap between them stays zero.
            std::array<std::uint16_t, 8> before{};
            std::array<std::uint16_t, 8> after{};
            auto const beforeCount = parseGroups(text.substr(0, doubleColon), before);
            auto const afterCount  = parseGroups(text.substr(doubleColon + 2), after);
            if(!beforeCount || !afterCount) { return std::nullopt; }
            // RFC 4291 section 2.2: "::" stands for one or more zero groups,
            // so at most seven may be spelled out. More used to make the two
            // halves silently overlap. (A second "::" never gets here - its
            // left half ends in an empty group, which parseGroups rejects.)
            if(*beforeCount + *afterCount >= groups.size()) { return std::nullopt; }
            for(std::size_t index = 0; index < *beforeCount; ++index) {
                groups[index] = before[index];
            }
            for(std::size_t index = 0; index < *afterCount; ++index) {
                groups[groups.size() - *afterCount + index] = after[index];
            }
        }

        std::array<std::byte, 16> octets{};
        for(std::size_t group = 0; group < groups.size(); ++group) {
            storeBigEndian<std::uint16_t>(std::span{octets}, group * 2, groups[group]);
        }
        return octets;
    }

    [[nodiscard]] static constexpr std::array<std::byte,
                                              16>
    fromString(std::string_view text) {
        auto const parsed = tryFromString(text);
        assert(parsed.has_value());
        return parsed.value_or(std::array<std::byte, 16>{});
    }

    // The checked parse for run-time text. Nullopt for anything the literal
    // form would have asserted on; never reads past `text`.
    [[nodiscard]] static constexpr std::optional<Ipv6Address> fromText(std::string_view text) {
        auto const parsed = tryFromString(text);
        if(!parsed) { return std::nullopt; }
        return Ipv6Address{std::span<std::byte const, 16>{*parsed}};
    }

    constexpr Ipv6Address() = default;

    constexpr explicit Ipv6Address(std::span<std::byte const,
                                             16> octets) {
        std::ranges::copy(octets, bytes.begin());
    }

    // constexpr rather than consteval for the same reason the v4/MAC string
    // constructors are - see Detail::parseOctets in Address.hpp: the frame-
    // corpus harness parses a device identity out of device.json at run time,
    // and there the asserts in the parser are all the checking that exists.
    constexpr Ipv6Address(std::string_view text) : bytes{fromString(text)} {}

    constexpr bool operator==(Ipv6Address const&) const = default;

    [[nodiscard]] constexpr bool isMulticast() const { return bytes[0] == std::byte{0xff}; }

    [[nodiscard]] constexpr bool isLinkLocal() const {
        return bytes[0] == std::byte{0xfe} && (bytes[1] & std::byte{0xc0}) == std::byte{0x80};
    }

    [[nodiscard]] [[NET_HOT]] constexpr bool isUnspecified() const {
        return std::ranges::all_of(bytes, [](std::byte octet) { return octet == std::byte{0}; });
    }

    // ::1 (RFC 4291 section 2.5.3).
    [[nodiscard]] constexpr bool isLoopback() const {
        constexpr std::array<std::byte, 16> loopback{
          {{}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, std::byte{1}}
        };
        return bytes == loopback;
    }

    // Same /64 prefix? Every prefix comparison in this stack is exactly this
    // length - on-link tests and source selection alike - so it is spelled
    // once. The unspecified address shares a /64 with itself; callers for whom
    // an UNSET prefix must not match test isUnspecified first.
    [[nodiscard]] constexpr bool sharesPrefix64(Ipv6Address const& other) const {
        return std::ranges::equal(std::span{bytes}.first<8>(), std::span{other.bytes}.first<8>());
    }

    // A solicited-node multicast address, ff02::1:ff00:0/104 (RFC 4291 section 2.7.1) - any address's, not only
    // one of ours.
    [[nodiscard]] constexpr bool isSolicitedNodeMulticast() const {
        constexpr Ipv6Address group{"ff02::1:ff00:0"};
        return std::ranges::equal(std::span{bytes}.first<13>(), std::span{group.bytes}.first<13>());
    }

    // The solicited-node multicast address ff02::1:ffXX:XXXX for this address.
    [[nodiscard]] constexpr Ipv6Address solicitedNode() const {
        Ipv6Address solicited{"ff02::1:ff00:0"};
        solicited.bytes[13] = bytes[13];
        solicited.bytes[14] = bytes[14];
        solicited.bytes[15] = bytes[15];
        return solicited;
    }

    template<std::contiguous_iterator Iterator>
    constexpr Iterator write(Iterator first,
                             Iterator last) const {
        assert(static_cast<std::size_t>(std::distance(first, last)) >= bytes.size());
        return std::copy(bytes.begin(), bytes.end(), first);
    }
};

consteval Ipv6Address operator""_ip6(char const* text,
                                     std::size_t length) {
    return Ipv6Address{
      std::string_view{text, length}
    };
}

// Link-local address fe80::/64 with a modified-EUI-64 interface identifier
// derived from a MAC address.
[[nodiscard]] constexpr Ipv6Address linkLocalFromMac(MacAddress const& mac) {
    Ipv6Address address{"fe80::"};
    // RFC 4291 appendix A: the EUI-64 interface identifier is the MAC with
    // ff:fe inserted in the middle and the universal/local bit flipped.
    address.bytes[8]  = mac.octets[0] ^ std::byte{0x02};
    address.bytes[9]  = mac.octets[1];
    address.bytes[10] = mac.octets[2];
    address.bytes[11] = std::byte{0xff};
    address.bytes[12] = std::byte{0xfe};
    address.bytes[13] = mac.octets[3];
    address.bytes[14] = mac.octets[4];
    address.bytes[15] = mac.octets[5];
    return address;
}

// Build a global/ULA address by combining a /64 prefix with the EUI-64 from a
// link-local address (which already holds the interface identifier in [8..16)).
[[nodiscard]] constexpr Ipv6Address addressFromPrefix(Ipv6Address const& prefix64,
                                                      Ipv6Address const& linkLocal) {
    Ipv6Address address{};
    std::copy_n(prefix64.bytes.begin(), 8, address.bytes.begin());
    std::copy(linkLocal.bytes.begin() + 8, linkLocal.bytes.end(), address.bytes.begin() + 8);
    return address;
}

enum class IpFamily : std::uint8_t { v4, v6 };

// Tagged address used throughout the transport layer. v4 lives in bytes[0..4).
struct IpAddr {
    IpFamily                  family{IpFamily::v4};
    std::array<std::byte, 16> bytes{};

    constexpr IpAddr() = default;

    // Either family from run-time text: a colon means v6, otherwise v4.
    // Nullopt for anything malformed; never reads past `text`.
    [[nodiscard]] static constexpr std::optional<IpAddr> fromText(std::string_view text) {
        if(text.contains(':')) {
            if(auto const v6 = Ipv6Address::fromText(text)) { return IpAddr{*v6}; }
            return std::nullopt;
        }
        if(auto const v4 = Ipv4Address::fromText(text)) { return IpAddr{*v4}; }
        return std::nullopt;
    }

    constexpr IpAddr(Ipv4Address address) { std::ranges::copy(address.octets, bytes.begin()); }

    constexpr IpAddr(Ipv6Address address)
      : family{IpFamily::v6}
      , bytes{address.bytes} {}

    [[nodiscard]] constexpr bool isV4() const { return family == IpFamily::v4; }

    [[nodiscard]] constexpr bool isV6() const { return family == IpFamily::v6; }

    // A link-local address of either family: fe80::/10 (RFC 4291 section 2.5.6) or 169.254/16 (RFC 3927 section 1).
    // Neither is forwarded by a router (RFC 4291 2.5.6, RFC 3927 2.7), so a packet from one came from this link.
    [[nodiscard]] constexpr bool isLinkLocal() const {
        if(isV6()) { return v6().isLinkLocal(); }
        return bytes[0] == std::byte{169} && bytes[1] == std::byte{254};
    }

    [[nodiscard]] constexpr Ipv4Address v4() const {
        return Ipv4Address{std::span{bytes}.first<4>()};
    }

    [[nodiscard]] constexpr Ipv6Address v6() const {
        Ipv6Address address;
        address.bytes = bytes;
        return address;
    }

    // Only the significant bytes are compared: a v4 address carries sixteen but
    // means four, and the twelve behind it are whatever was there before.
    [[NET_WARM]] [[nodiscard]] constexpr bool operator==(IpAddr const& other) const {
        if(family != other.family) { return false; }
        std::size_t const significant = isV4() ? 4U : 16U;
        return std::equal(bytes.begin(),
                          bytes.begin() + static_cast<std::ptrdiff_t>(significant),
                          other.bytes.begin());
    }
};

// An address block: the leading `length` bits of `base`, written "198.51.100.0/24" (RFC 4632 section 3.1) or
// "2001:db8::/32" (RFC 4291 section 2.3). The bits of `base` past the length are not compared.
struct IpPrefix {
    IpAddr       base{};
    std::uint8_t length{0};

    // Nullopt for anything malformed: no '/', a length that is not decimal or wider than the family (32, 128).
    [[nodiscard]] static constexpr std::optional<IpPrefix> fromText(std::string_view text) {
        auto const slash = text.find('/');
        if(slash == std::string_view::npos) { return std::nullopt; }
        auto const address = IpAddr::fromText(text.substr(0, slash));
        auto const digits  = text.substr(slash + 1);
        if(!address || digits.empty() || digits.size() > 3) { return std::nullopt; }
        unsigned bits = 0;
        for(char const digit : digits) {
            if(digit < '0' || digit > '9') { return std::nullopt; }
            bits = bits * 10 + static_cast<unsigned>(digit - '0');
        }
        if(bits > (address->isV4() ? 32U : 128U)) { return std::nullopt; }
        return IpPrefix{.base = *address, .length = static_cast<std::uint8_t>(bits)};
    }

    [[nodiscard]] constexpr bool contains(IpAddr const& address) const {
        if(address.family != base.family) { return false; }
        std::size_t const whole = length / 8U;
        if(!std::equal(base.bytes.begin(),
                       base.bytes.begin() + static_cast<std::ptrdiff_t>(whole),
                       address.bytes.begin()))
        {
            return false;
        }
        unsigned const rest = length % 8U;
        if(rest == 0) { return true; }
        auto const mask = static_cast<std::byte>(0xffU << (8U - rest));
        return (base.bytes[whole] & mask) == (address.bytes[whole] & mask);
    }
};

// A demultiplexed inbound transport datagram, family-agnostic. Produced by both
// Ipv4Layer::receive and Ipv6Layer::receive and consumed by UDP/TCP/ICMP*.
// An address kept beside another of the same family - a connection's own beside its peer's: the family is said
// once, there, and the sixteen octets are enough here (an IpAddr is seventeen bytes).
struct SameFamilyAddress {
    std::array<std::byte, 16> octets{};

    [[nodiscard]] constexpr IpAddr as(IpFamily family) const {
        IpAddr address{};
        address.family = family;
        address.bytes  = octets;
        return address;
    }

    constexpr void set(IpAddr const& address) { octets = address.bytes; }
};

struct L4In {
    IpAddr               src;
    IpAddr               dst;
    std::uint8_t         proto;
    std::span<std::byte> payload;
    // IPv4 TTL / IPv6 hop limit as it arrived. Neighbor Discovery needs it:
    // RFC 4861 requires NDP messages to have arrived with 255, which is the
    // only way to prove a packet was not forwarded by a router and therefore
    // really came from the local link.
    std::uint8_t hopLimit{0};
    // The frame came to a group or the broadcast MAC (NetStack::onFrameImpl): no ICMP error answers it (RFC 1812
    // section 4.3.2.7, RFC 4443 section 2.4(e.4), (e.5)).
    bool linkMulticast{false};
    // IPv6: the packet carried a Fragment header (Ipv6Layer::receive reassembled it). A Neighbor Discovery message
    // in one is ignored (RFC 6980 section 5).
    bool fragmented{false};
};

}   // namespace Kvasir::Net

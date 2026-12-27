#pragma once
// Hardware-agnostic network address types (MAC / IPv4) and the IP-configuration
// structs used to seed the stack. They have no dependency on any driver, so
// the protocol layers in Net/* use them directly and a driver re-exports them
// for the application that configures it.

#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Hot.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <ranges>
#include <span>
#include <string_view>
#include <system_error>

namespace Kvasir::Net {

namespace Detail {

    // One parser for both address forms: N octets, a fixed radix, one
    // separator. Written once because MAC and IPv4 differ only in those three
    // things, and two copies of a parser is two places for an off-by-one.
    //
    // The string constructors that call this are constexpr (not consteval) and
    // implicit, intended for build-time literals: evaluated at compile time,
    // the asserts below fail the BUILD when a literal is malformed. They stay
    // constexpr rather than consteval because one runtime caller is load-
    // bearing: the frame-corpus harness (test/net/FrameCases.hpp) parses the
    // captured device identity out of device.json while the tests run. At run
    // time the asserts are all the checking that exists - under NDEBUG a call
    // with invalid text parses garbage silently. The IPv6 parser in IpAddr.hpp
    // makes exactly the same bargain, with the same asserts.
    //
    // The checked form. Every rejection is a returned nullopt, never a read
    // past `text`: this is the parser for text that arrives at run time (a
    // command line, a form field, a DNS answer), where the assert-only form
    // below used to read one byte past the end under NDEBUG.
    template<std::size_t OctetCount,
             int         Radix,
             char        Separator>
    [[nodiscard]] constexpr std::optional<std::array<std::byte,
                                                     OctetCount>>
    tryParseOctets(std::string_view text) {
        std::array<std::byte, OctetCount> octets{};
        auto const*                       cursor = text.data();
        auto const* const                 end    = text.data() + text.size();
        for(std::size_t index = 0; index < OctetCount; ++index) {
            if(cursor == end) { return std::nullopt; }
            // from_chars accepts a leading '-' for signed types only, and
            // uint8_t is unsigned - but it also accepts nothing else odd, so
            // "1.2.3.4" and "01.2.3.4" both parse (RFC 3986 allows no leading
            // zeros in a dec-octet; it is tolerated here as every inet_aton
            // does).
            std::uint8_t value  = 0;
            auto const   parsed = std::from_chars(cursor, end, value, Radix);
            if(parsed.ec != std::errc{}) { return std::nullopt; }
            octets[index] = static_cast<std::byte>(value);
            cursor        = parsed.ptr;
            if(index + 1 < OctetCount) {
                if(cursor == end || *cursor != Separator) { return std::nullopt; }
                ++cursor;
            }
        }
        if(cursor != end) { return std::nullopt; }
        return octets;
    }

    template<std::size_t OctetCount,
             int         Radix,
             char        Separator>
    [[nodiscard]] constexpr std::array<std::byte,
                                       OctetCount>
    parseOctets(std::string_view text) {
        auto const parsed = tryParseOctets<OctetCount, Radix, Separator>(text);
        assert(parsed.has_value());
        return parsed.value_or(std::array<std::byte, OctetCount>{});
    }

}   // namespace Detail

struct MacAddress {
    std::array<std::byte, 6> octets;

    [[nodiscard]] static constexpr std::array<std::byte,
                                              6>
    addressStringToOctets(std::string_view addressString) {
        return Detail::parseOctets<6, 16, ':'>(addressString);
    }

    constexpr MacAddress(std::string_view addressString)
      : octets{addressStringToOctets(addressString)} {}

    // The checked parse for text that did not come from a literal.
    [[nodiscard]] static constexpr std::optional<MacAddress> fromText(std::string_view text) {
        auto const parsed = Detail::tryParseOctets<6, 16, ':'>(text);
        if(!parsed) { return std::nullopt; }
        return MacAddress{std::span<std::byte const, 6>{*parsed}};
    }

    constexpr explicit MacAddress(std::span<std::byte const,
                                            6> bytes) {
        std::ranges::copy(bytes, octets.begin());
    }

    constexpr MacAddress() = default;

    // Writes the six octets at `first` and returns one past the last written,
    // so callers can chain fields. Range-checked against `last`.
    template<std::contiguous_iterator Iterator>
    [[nodiscard]] constexpr Iterator write(Iterator first,
                                           Iterator last) const {
        assert(static_cast<std::size_t>(std::distance(first, last)) >= octets.size());
        return std::copy(octets.begin(), octets.end(), first);
    }

    constexpr bool operator==(MacAddress const&) const = default;
};

consteval MacAddress operator""_mac(char const* text,
                                    std::size_t length) {
    return MacAddress{
      std::string_view{text, length}
    };
}

struct Ipv4Address {
    std::array<std::byte, 4> octets;

    [[nodiscard]] static constexpr std::array<std::byte,
                                              4>
    addressStringToOctets(std::string_view addressString) {
        return Detail::parseOctets<4, 10, '.'>(addressString);
    }

    template<std::contiguous_iterator Iterator>
    constexpr Ipv4Address(Iterator first,
                          Iterator last) {
        assert(static_cast<std::size_t>(std::distance(first, last)) >= octets.size());
        std::copy_n(first, octets.size(), octets.begin());
    }

    constexpr explicit Ipv4Address(std::span<std::byte const,
                                             4> bytes) {
        std::ranges::copy(bytes, octets.begin());
    }

    constexpr Ipv4Address(std::string_view addressString)
      : octets{addressStringToOctets(addressString)} {}

    constexpr Ipv4Address() = default;

    // The checked parse for text that did not come from a literal: a
    // command argument, a form field. Returns nullopt for anything that is
    // not exactly four decimal octets; never reads past `text`.
    [[nodiscard]] static constexpr std::optional<Ipv4Address> fromText(std::string_view text) {
        auto const parsed = Detail::tryParseOctets<4, 10, '.'>(text);
        if(!parsed) { return std::nullopt; }
        return Ipv4Address{std::span<std::byte const, 4>{*parsed}};
    }

    template<std::contiguous_iterator Iterator>
    constexpr Iterator write(Iterator first,
                             Iterator last) const {
        assert(static_cast<std::size_t>(std::distance(first, last)) >= octets.size());
        return std::copy(octets.begin(), octets.end(), first);
    }

    constexpr bool operator==(Ipv4Address const&) const = default;

    // The unspecified address 0.0.0.0 - the stack-wide "no address here yet"
    // sentinel. The mirror of Ipv6Address::isUnspecified (IpAddr.hpp), spelled
    // the same way for the same reason: every place that used to compare
    // against a freshly parsed Ipv4Address{"0.0.0.0"} is really asking this.
    [[nodiscard]] [[NET_HOT]] constexpr bool isUnspecified() const {
        return std::ranges::all_of(octets, [](std::byte octet) { return octet == std::byte{0}; });
    }

    // RFC 1112 section 6.4: the low 23 bits of the group address go into the
    // low 23 bits of 01:00:5e:00:00:00.
    [[nodiscard]] constexpr MacAddress toMulticastMac() const {
        auto multicast = "01:00:5e:00:00:00"_mac;
        std::copy(octets.begin() + 1, octets.end(), multicast.octets.begin() + 3);
        multicast.octets[3] = multicast.octets[3] & std::byte{0x7F};
        return multicast;
    }
};

struct SubnetMask : Ipv4Address {};

// Could this address legally be OUR OWN?
//
// Distinct from Ipv4Layer::plausibleSource, which asks whether an address may
// appear as the SOURCE of an arriving datagram - and which deliberately allows
// 0.0.0.0, because a DHCP client that has no address yet must send from it.
// Nothing may be *configured* as 0.0.0.0, so the two predicates differ in
// exactly that case and cannot be shared.
//
// This exists because the DHCP client committed whatever a server offered
// straight into host.ip, and host.ip is the source address of every packet the
// device sends. RFC 1122 section 3.2.1.3: a host's address is never the
// unspecified address, never loopback, never multicast or reserved, and never
// a broadcast address.
[[nodiscard]] constexpr bool isUsableHostAddress(Ipv4Address address) {
    auto const first = std::to_integer<std::uint8_t>(address.octets[0]);
    if(first == 0) { return false; }     // 0.0.0.0/8 - unspecified
    if(first == 127) { return false; }   // loopback
    // Multicast and reserved. This also covers 255.255.255.255: the limited
    // broadcast address begins with 255, so it is rejected here. There used to
    // be an explicit all-ones test on the next line, which could therefore
    // never fire - and, worse, it read as though broadcast addresses were
    // handled, which is exactly what hid the fact that the DIRECTED broadcast
    // was not. That one needs the subnet mask; see the overload below.
    return first < 224;
}

// The whole address as a number. Both predicates below are bit arithmetic on
// it, and spelling the loop twice is how the two drift apart.
[[NET_WARM]] [[nodiscard]] constexpr std::uint32_t toUint32(Ipv4Address address) {
    return loadBigEndian<std::uint32_t>(std::span{address.octets});
}

// The inverse: a number back into its four network-order octets, for code
// that computed an address with the same bit arithmetic.
[[nodiscard]] constexpr Ipv4Address fromUint32(std::uint32_t value) {
    Ipv4Address address{};
    storeBigEndian<std::uint32_t>(std::span{address.octets}, 0, value);
    return address;
}

// A subnet mask must be a run of ones followed by a run of zeroes.
//
// The on-link test - which decides whether a packet goes to ARP or to the
// gateway - is a bitwise AND against this. A mask like 255.0.255.0 makes that
// test answer nonsense for most of the address space, and it does so silently:
// traffic simply goes to the wrong place for hosts whose address happens to
// differ in the wrong bits.
[[nodiscard]] constexpr bool isContiguousMask(Ipv4Address mask) {
    // Adding one to a mask of the form 1..10..0 carries all the way out,
    // leaving a power of two (or zero on the all-ones mask).
    std::uint32_t const inverted = ~toUint32(mask);
    return (inverted & (inverted + 1)) == 0;
}

// The same question as isUsableHostAddress, asked once the subnet is known -
// and it can refuse two addresses the mask-free version cannot see.
//
// RFC 1122 section 3.3.6: the all-zeroes and all-ones host parts of a subnet
// are that subnet's network and broadcast addresses. Neither is ever a host's
// own address, and the broadcast one is the dangerous half: a DHCP server that
// offers 192.0.2.255 with mask 255.255.255.0 passes every mask-free check
// there is, and the device then sources every packet it sends from the address
// the whole subnet answers to. That is not a lease that fails visibly - it is
// one that makes the device answer for its neighbours.
//
// The mask is screened here rather than trusted, because a mask that is not a
// run of ones makes "the host part" meaningless and the two tests below would
// answer nonsense.
[[nodiscard]] constexpr bool isUsableHostAddress(Ipv4Address address,
                                                 Ipv4Address mask) {
    if(!isUsableHostAddress(address)) { return false; }
    if(!isContiguousMask(mask)) { return false; }

    std::uint32_t const hostBits = ~toUint32(mask);
    // RFC 3021: a /31 has no network or broadcast address - both of its
    // addresses are usable hosts - and a /32 is a single host route. Applying
    // the tests below to either would reject every address on the link.
    if(hostBits <= 1) { return true; }

    std::uint32_t const hostPart = toUint32(address) & hostBits;
    if(hostPart == 0) { return false; }          // the network address
    if(hostPart == hostBits) { return false; }   // the directed broadcast
    return true;
}

struct Gateway : Ipv4Address {};

consteval Ipv4Address operator""_ip(char const* text,
                                    std::size_t length) {
    return Ipv4Address{
      std::string_view{text, length}
    };
}

consteval SubnetMask operator""_subnet_mask(char const* text,
                                            std::size_t length) {
    return SubnetMask{
      std::string_view{text, length}
    };
}

consteval Gateway operator""_gateway(char const* text,
                                     std::size_t length) {
    return Gateway{
      std::string_view{text, length}
    };
}

struct StaticIpConfig {
    Ipv4Address ownIp;
    Gateway     gateway;
    SubnetMask  subnetMask;
};

struct DhcpIpConfig : StaticIpConfig {
    constexpr DhcpIpConfig()
      : StaticIpConfig{"0.0.0.0"_ip,
                       "0.0.0.0"_gateway,
                       "0.0.0.0"_subnet_mask} {}
};

}   // namespace Kvasir::Net

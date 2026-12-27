#pragma once
// DHCPv6 wire-format: message types, option codes, DUID constants and the
// fixed message header (RFC 8415). The v6 counterpart to DhcpMessage.hpp:
// these numbers used to live twice, once in the client (Net/Dhcpv6.hpp) and
// once in the server (Net/Dhcpv6Server.hpp), as untyped integers - and the two
// copies had already drifted on the DUID cap (130 vs 128). Hardware-agnostic;
// the option block itself is walked and written with the shared TLV codec in
// Net/Tlv.hpp (Dhcpv6Options / Dhcpv6OptionWriter).

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Endian.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace Kvasir::Net {

// RFC 8415 section 7.3. Only the client/server message types - the relay
// types (Relay-forward 12, Relay-reply 13) are deliberately absent, because
// nothing in this stack speaks to or through a relay agent.
enum class Dhcpv6MessageType : std::uint8_t {
    solicit            = 1,
    advertise          = 2,
    request            = 3,
    confirm            = 4,
    renew              = 5,
    rebind             = 6,
    reply              = 7,
    release            = 8,
    decline            = 9,
    reconfigure        = 10,
    informationRequest = 11,
};

// RFC 8415 section 21 option codes - the subset the client and server speak,
// not the whole IANA registry.
enum class Dhcpv6Option : std::uint16_t {
    clientId      = 1,
    serverId      = 2,
    iaNa          = 3,
    iaAddr        = 5,
    optionRequest = 6,
    elapsedTime   = 8,
    statusCode    = 13,
    rapidCommit   = 14,
    dnsServers    = 23,   // RFC 3646
};

// RFC 8415 section 21.13 status codes - the ones a server that only hands out
// IA_NA leases ever needs to say. A server that answers "no" with silence is
// indistinguishable from one that is not there, and the client keeps
// retransmitting at its maximum interval; these are what let it move on.
enum class Dhcpv6StatusCode : std::uint16_t {
    success      = 0,
    unspecFail   = 1,
    noAddrsAvail = 2,
    noBinding    = 3,
    notOnLink    = 4,
    useMulticast = 5,
};

// A Status Code option value: the two-octet code and a UTF-8 message "for a
// user". The message is required by the layout, not by any client, so it is
// the shortest thing that is still a word.
[[nodiscard]] inline std::array<std::byte,
                                4>
makeStatusCode(Dhcpv6StatusCode code) {
    std::array<std::byte, 4> value{};
    storeBigEndian<std::uint16_t>(value, 0, std::to_underlying(code));
    value[2] = std::byte{'n'};
    value[3] = std::byte{'o'};
    return value;
}

// DUID-LL (RFC 8415 section 11.4): a 2-octet DUID type code, a 2-octet
// hardware type from the ARP registry (RFC 826: 1 = Ethernet), then the
// link-layer address. Both sides of this stack identify themselves that way.
inline constexpr std::uint16_t duidTypeLinkLayer    = 3;
inline constexpr std::uint16_t hardwareTypeEthernet = 1;

// RFC 8415 section 11.1: the identifier part of a DUID is at most 128 octets,
// which the 2-octet type code brings to 130 as an option value on the wire.
//
// Named once, because the two components that store or refuse a peer's DUID
// each had their own number: the client buffered 130 octets while the server
// refused anything over 128 - i.e. it refused a conforming client whose
// identifier was 127 or 128 octets long. One limit, cited, used by both.
inline constexpr std::size_t maxDuidIdentifierOctets = 128;
inline constexpr std::size_t duidTypeCodeOctets      = 2;
inline constexpr std::size_t maxDuidOctets           = maxDuidIdentifierOctets + duidTypeCodeOctets;

// This device's own DUID-LL for `mac`: the 2-octet type code, the 2-octet
// hardware type, then the six link-layer octets - ten on the wire. Both roles
// identify themselves with one and each used to build its own; the client's
// copy also hardcoded the resulting length as an option header field.
[[nodiscard]] inline std::array<std::byte,
                                10>
makeDuidLl(MacAddress const& mac) {
    std::array<std::byte, 10> duid{};
    storeBigEndian<std::uint16_t>(duid, 0, duidTypeLinkLayer);
    storeBigEndian<std::uint16_t>(duid, 2, hardwareTypeEthernet);
    std::ranges::copy(mac.octets, duid.begin() + 4);
    return duid;
}

// Fixed header of every client/server message (RFC 8415 section 8): one
// message-type octet, a three-octet transaction id, then options to the end
// of the UDP payload - no cookie, no terminator. Named offsets for the same
// reason as `namespace bootp` in DhcpMessage.hpp: advancing a span by literal
// amounts and checking afterwards reads one field past a truncated message.
namespace dhcpv6_header {
    inline constexpr std::size_t messageType         = 0;
    inline constexpr std::size_t transactionId       = 1;
    inline constexpr std::size_t transactionIdOctets = 3;
    inline constexpr std::size_t options             = 4;
    inline constexpr std::size_t minimumSize         = options;
}   // namespace dhcpv6_header

// The two fixed layouts nested inside an address assignment, in octets from
// the start of the enclosing option's VALUE. The client parses both and the
// server builds both, and each side spelled the offsets as bare literals -
// which is the drift this file exists to prevent, and the reason the header
// offsets above are named at all.

// Identity Association for Non-temporary Addresses (RFC 8415 section 21.4):
// IAID, T1, T2, then an option block of its own.
namespace ia_na {
    inline constexpr std::size_t iaid       = 0;
    inline constexpr std::size_t t1         = 4;
    inline constexpr std::size_t t2         = 8;
    inline constexpr std::size_t options    = 12;
    inline constexpr std::size_t headerSize = 12;
}   // namespace ia_na

// IA Address (RFC 8415 section 21.6), carried inside an IA_NA's option block:
// the address, then its preferred and valid lifetimes in seconds.
namespace ia_addr {
    inline constexpr std::size_t address       = 0;
    inline constexpr std::size_t addressOctets = 16;
    inline constexpr std::size_t preferred     = 16;
    inline constexpr std::size_t valid         = 20;
    inline constexpr std::size_t size          = 24;
}   // namespace ia_addr

}   // namespace Kvasir::Net

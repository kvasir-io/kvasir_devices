#pragma once
// DHCP wire-format: option enums/structs, the BOOTP/DHCP request layout and the
// reply parser. Hardware-agnostic (operates on byte spans); it previously lived
// by the DHCP client state machine in Net/Dhcp.hpp.

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/Tlv.hpp"

#include <array>
#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <ranges>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

namespace Kvasir::Net {

enum class DHCPMessageType : std::uint8_t {
    discover = 1,
    offer    = 2,
    request  = 3,
    decline  = 4,
    ack      = 5,
    nak      = 6,
    release  = 7,
    inform   = 8
};
enum class DHCPOptions : std::uint8_t {
    pad                           = 0,
    subnetMask                    = 1,
    router                        = 3,
    dnsNameServers                = 6,
    hostName                      = 12,
    domainName                    = 15,
    maximumDatagramReassemblySize = 22,
    ntpServers                    = 42,
    requestedIPAddress            = 50,
    ipAddressLeaseTime            = 51,
    optionOverload                = 52,
    messageType                   = 53,
    serverIdentifier              = 54,
    parameterRequestList          = 55,
    message                       = 56,
    maximumDHCPMessageSize        = 57,
    renewalTimerValue             = 58,
    rebindTimerValue              = 59,
    vendorClassIdentifier         = 60,
    clientIdentifier              = 61,
    tftpServerName                = 66,
    bootFileName                  = 67,
    end                           = 255,
};

namespace OptionFields {
    // Each modelled option carries BOTH the code it answers to and how its
    // value is read. The two are one fact, and holding them apart - an ID here,
    // a switch case there, a decoder somewhere else - is what lets a code be
    // routed to the wrong reader without anything failing to compile.
    //
    // Fixed-width fields are read explicitly rather than memcpy'd over the
    // struct, so the wire layout does not depend on the host's padding rules.

    // The two value shapes: four octets of address, or four octets of seconds
    // (a lease time, T1, T2), which become a Seconds32 here.
    [[nodiscard]] inline std::optional<Ipv4Address>
    decodeAddress(std::span<std::byte const> value) {
        if(value.size() < 4) { return std::nullopt; }
        return Ipv4Address{value.first<4>()};
    }

    [[nodiscard]] inline std::optional<Seconds32> decodeDuration(std::span<std::byte const> value) {
        if(value.size() < 4) { return std::nullopt; }
        return Seconds32{loadBigEndian<std::uint32_t>(value, 0)};
    }

    struct Pad {
        static constexpr std::uint8_t id{0};
    };

    struct End {
        static constexpr std::uint8_t id{255};
    };

    struct Unknown {};

    struct Router {
        static constexpr std::uint8_t id{3};
        Gateway                       address;

        static std::optional<Router> decode(std::span<std::byte const> value) {
            auto const decoded = decodeAddress(value);
            if(!decoded) { return std::nullopt; }
            return Router{Gateway{*decoded}};
        }
    };

    struct RequestedIPAddress {
        static constexpr std::uint8_t id{50};
        Ipv4Address                   address;

        static std::optional<RequestedIPAddress> decode(std::span<std::byte const> value) {
            auto const decoded = decodeAddress(value);
            if(!decoded) { return std::nullopt; }
            return RequestedIPAddress{*decoded};
        }
    };

    struct DomainNameServer {
        static constexpr std::uint8_t id{6};
        Ipv4Address                   address;

        static std::optional<DomainNameServer> decode(std::span<std::byte const> value) {
            auto const decoded = decodeAddress(value);
            if(!decoded) { return std::nullopt; }
            return DomainNameServer{*decoded};
        }
    };

    struct SubnetMask {
        static constexpr std::uint8_t id{1};
        Kvasir::Net::SubnetMask       address;

        static std::optional<SubnetMask> decode(std::span<std::byte const> value) {
            auto const decoded = decodeAddress(value);
            if(!decoded) { return std::nullopt; }
            return SubnetMask{Kvasir::Net::SubnetMask{*decoded}};
        }
    };

    struct ServerIdentifier {
        static constexpr std::uint8_t id{54};
        Ipv4Address                   address;

        static std::optional<ServerIdentifier> decode(std::span<std::byte const> value) {
            auto const decoded = decodeAddress(value);
            if(!decoded) { return std::nullopt; }
            return ServerIdentifier{*decoded};
        }
    };

    struct IPAddressLeaseTime {
        static constexpr std::uint8_t id{51};
        Seconds32                     leaseTime{};

        static std::optional<IPAddressLeaseTime> decode(std::span<std::byte const> value) {
            auto const decoded = decodeDuration(value);
            if(!decoded) { return std::nullopt; }
            return IPAddressLeaseTime{*decoded};
        }
    };

    struct RenewalTimerValue {
        static constexpr std::uint8_t id{58};
        Seconds32                     renewalTime{};

        static std::optional<RenewalTimerValue> decode(std::span<std::byte const> value) {
            auto const decoded = decodeDuration(value);
            if(!decoded) { return std::nullopt; }
            return RenewalTimerValue{*decoded};
        }
    };

    struct RebindTimerValue {
        static constexpr std::uint8_t id{59};
        Seconds32                     rebindTime{};

        static std::optional<RebindTimerValue> decode(std::span<std::byte const> value) {
            auto const decoded = decodeDuration(value);
            if(!decoded) { return std::nullopt; }
            return RebindTimerValue{*decoded};
        }
    };

    struct MessageType {
        static constexpr std::uint8_t id{53};
        DHCPMessageType               messageType;

        static std::optional<MessageType> decode(std::span<std::byte const> value) {
            if(value.empty()) { return std::nullopt; }
            return MessageType{static_cast<DHCPMessageType>(value[0])};
        }
    };

    struct ParameterRequestList {
        static constexpr std::uint8_t id{55};
        // The wire value, not decoded: the stack never needs to inspect a peer's
        // request list, and a fixed view keeps the no-allocation guarantee.
        std::span<std::byte const> codes;

        static std::optional<ParameterRequestList> decode(std::span<std::byte const> value) {
            return ParameterRequestList{value};
        }
    };

}   // namespace OptionFields
enum class Opcode : std::uint8_t { request = 1, reply = 2 };
enum class HType : std::uint8_t { ethernet = 1, ieee802Network = 6 };
// The broadcast bit is the most significant bit of the big-endian wire field
// (0x8000). It is spelled 0x0080 because `struct dhcp` is emitted as its raw
// object representation on a little-endian host - the same trick as
// magicCookieBytes below.
enum class Flags : std::uint16_t { notBroadcast = 0x0, broadcast = 0x0080 };
static constexpr std::uint32_t magicCookieValue{0x63538263U};

// The cookie AS IT APPEARS ON THE WIRE: 63 82 53 63.
//
// `magicCookieValue` above is those same four bytes written as an integer's OBJECT
// REPRESENTATION, which is not the number a big-endian load produces - reading
// the wire that way yields 0x63825363 and matches nothing. Every user has to
// know that, and DhcpServer did not: it compared a big-endian load against
// `magicCookieValue` and so rejected every request it ever received, then wrote the
// constant back with a big-endian store and put 63 53 82 63 - a corrupt cookie
// - into every reply. Access-point mode never handed out a single lease.
//
// So the bytes are named once, here, and nothing needs to reason about
// representation again. Compare and copy these.
inline constexpr std::array<std::byte, 4> magicCookieBytes
  = std::bit_cast<std::array<std::byte, 4>>(magicCookieValue);
static constexpr std::uint8_t hardwareAddressLength{6};

struct Dhcp {
    Opcode                        opcode{Opcode::request};
    HType                         htype{HType::ethernet};
    std::uint8_t                  hlen{hardwareAddressLength};
    std::uint8_t                  hops{};
    std::uint32_t                 xid{};
    std::uint16_t                 secs{};
    Flags                         flags{Flags::broadcast};
    std::uint32_t                 ciaddr{};
    std::uint32_t                 yiaddr{};
    std::uint32_t                 siaddr{};
    std::uint32_t                 giaddr{};
    std::array<std::byte, 16>     chaddr{};
    std::array<std::uint8_t, 64>  sname{};   // left empty (no Option Overload)
    std::array<std::uint8_t, 128> file{};    // left empty (no Option Overload)
    std::uint32_t                 magicCookie{magicCookieValue};
    // Standard DHCP options go HERE, after the magic cookie, terminated by the
    // End option (255). We deliberately do NOT use Option Overload (option 52)
    // to stash options in the BOOTP file/sname fields: that feature is poorly
    // supported and some servers (e.g. UniFi gateways) silently drop a DISCOVER
    // whose mandatory message-type option (53) is hidden there.
    std::array<std::byte, 128> options{};

    Dhcp() { options[0] = static_cast<std::byte>(optionCode(DHCPOptions::end)); }

    Dhcp(std::uint32_t    xid_,
         std::string_view hostname,
         MacAddress       mac)
      : xid{xid_} {
        std::ranges::copy(mac.octets, chaddr.begin());
        auto writer = buildOptions(DHCPMessageType::discover, hostname);
        static_cast<void>(writer.finish());
    }

    // Turn the message into the REQUEST that accepts one particular offer.
    // Deliberately no host name: this is the DISCOVER's block plus the two
    // addresses that identify the offer, and nothing else changes.
    void changeToRequest(Ipv4Address server,
                         Ipv4Address myIp) {
        auto writer = buildOptions(DHCPMessageType::request, {});
        static_cast<void>(writer.put(optionCode(DHCPOptions::serverIdentifier), server.octets));
        static_cast<void>(writer.put(optionCode(DHCPOptions::requestedIPAddress), myIp.octets));
        static_cast<void>(writer.finish());
    }

    // The REQUEST of INIT-REBOOT (RFC 2131 section 4.3.2, table 4): the
    // address we held last time in option 50, NO server identifier, ciaddr
    // zero - "any server that has a binding for me, please confirm it".
    void changeToRebootRequest(Ipv4Address previousIp) {
        ciaddr      = 0;
        auto writer = buildOptions(DHCPMessageType::request, {});
        static_cast<void>(
          writer.put(optionCode(DHCPOptions::requestedIPAddress), previousIp.octets));
        static_cast<void>(writer.finish());
    }

    // The REQUEST of RENEWING and REBINDING (same table): ciaddr is the
    // address being extended, no option 50, no server identifier.
    void changeToExtendRequest(Ipv4Address ourIp) {
        ciaddr      = std::bit_cast<std::uint32_t>(ourIp.octets);
        auto writer = buildOptions(DHCPMessageType::request, {});
        static_cast<void>(writer.finish());
    }

    // DECLINE (RFC 2131 section 4.4.1): the address the server offered is in
    // use by somebody else. Names the server and the address; the server
    // marks the address unavailable.
    void changeToDecline(Ipv4Address server,
                         Ipv4Address declinedIp) {
        ciaddr      = 0;
        auto writer = buildOptions(DHCPMessageType::decline, {});
        static_cast<void>(writer.put(optionCode(DHCPOptions::serverIdentifier), server.octets));
        static_cast<void>(
          writer.put(optionCode(DHCPOptions::requestedIPAddress), declinedIp.octets));
        static_cast<void>(writer.finish());
    }

    // RFC 2131 section 3.1 / 4.4.1: seconds since the client began trying.
    // Relays and secondary servers use it to decide whether to step in; it
    // was always zero here.
    void setElapsed(Seconds32 elapsed) {
        // Big-endian on the wire; the struct is emitted raw, so store the
        // object representation of the swapped value.
        auto const clamped
          = static_cast<std::uint16_t>(std::min<std::uint32_t>(elapsed.count(), 0xffffU));
        std::array<std::byte, 2> be{};
        storeBigEndian<std::uint16_t>(be, 0, clamped);
        secs = std::bit_cast<std::uint16_t>(be);
    }

private:
    [[nodiscard]] static constexpr std::uint8_t optionCode(DHCPOptions option) {
        return std::to_underlying(option);
    }

    // The options every client message carries: what it is, the largest reply
    // it can take, what it wants back, and who it is. Handed back UNTERMINATED,
    // as the writer that wrote them, so a REQUEST can append before the End
    // option rather than having to reach back over one already written.
    [[nodiscard]] Dhcpv4OptionWriter buildOptions(DHCPMessageType  type,
                                                  std::string_view hostname) {
        // Everything after the options is Pad on the wire: the whole struct is
        // emitted, not just the part the writer filled.
        options.fill(std::byte{});

        // What a reply may tell us. RFC 2132 section 9.8.
        static constexpr std::array<std::byte, 8> wanted{
          static_cast<std::byte>(optionCode(DHCPOptions::subnetMask)),
          static_cast<std::byte>(optionCode(DHCPOptions::router)),
          static_cast<std::byte>(optionCode(DHCPOptions::dnsNameServers)),
          static_cast<std::byte>(optionCode(DHCPOptions::ntpServers)),
          static_cast<std::byte>(optionCode(DHCPOptions::ipAddressLeaseTime)),
          static_cast<std::byte>(optionCode(DHCPOptions::serverIdentifier)),
          static_cast<std::byte>(optionCode(DHCPOptions::renewalTimerValue)),
          static_cast<std::byte>(optionCode(DHCPOptions::rebindTimerValue))};

        Dhcpv4OptionWriter writer{options};
        static_cast<void>(
          writer.putByte(optionCode(DHCPOptions::messageType), std::to_underlying(type)));
        // 576 bytes: the smallest datagram every IPv4 host must accept, and so
        // the largest reply this client can promise to take (RFC 2132 9.10).
        static_cast<void>(
          writer.putBigEndian<std::uint16_t>(optionCode(DHCPOptions::maximumDHCPMessageSize), 576));
        static_cast<void>(writer.put(optionCode(DHCPOptions::parameterRequestList), wanted));
        if(!hostname.empty() && hostname.size() <= 63) {
            static_cast<void>(
              writer.put(optionCode(DHCPOptions::hostName), std::as_bytes(std::span{hostname})));
        }
        return writer;
    }
};

// The message goes on the wire as the struct's bytes (Dhcp.hpp): the BOOTP fields and the magic cookie in their
// places (RFC 2131 section 2, figure 1: 236 bytes, then the cookie), no byte of it padding.
static_assert(std::has_unique_object_representations_v<Dhcp>,
              "no padding in the DHCP message");
static_assert(sizeof(Dhcp) == 236 + 4 + 128,
              "236 bytes of BOOTP, the cookie, 128 bytes of options");

// Hand `opt` to `cb` as whichever of `Fields...` answers to its code. At most
// one can - the IDs are distinct - and the fold stops at the first match. An
// option nothing models is simply not reported.
template<typename... Fields,
         typename Callback>
void dispatchOption(TlvOption<Dhcpv4Tlv> const& opt,
                    Callback&                   cb) {
    auto const as = [&]<typename Field>() {
        if(opt.code != Field::id) { return false; }
        if(auto const field = Field::decode(opt.value)) { cb(*field); }
        return true;
    };
    static_cast<void>((as.template operator()<Fields>() || ...));
}

// Walk a DHCPv4 option block, handing every option we model to `cb`. Returns
// nullopt when the message is not of the accepted type; the TLV cursor itself
// stops at the End option or at the first malformed one.
template<DHCPMessageType AcceptedMessageType,
         typename Callback>
std::optional<std::span<std::byte const>> parseOptions(std::span<std::byte const> buffer,
                                                       Callback                   cb) {
    bool typeMatches = false;

    for(auto const opt : Dhcpv4Options{buffer}) {
        // The message type is the one option that decides whether the rest is
        // read at all, so it is handled here rather than routed like the others.
        if(opt.code == OptionFields::MessageType::id) {
            auto const field = OptionFields::MessageType::decode(opt.value);
            if(!field) { return std::nullopt; }
            cb(*field);
            if(field->messageType != AcceptedMessageType) { return std::nullopt; }
            typeMatches = true;
            continue;
        }
        dispatchOption<OptionFields::SubnetMask,
                       OptionFields::DomainNameServer,
                       OptionFields::ServerIdentifier,
                       OptionFields::RequestedIPAddress,
                       OptionFields::IPAddressLeaseTime,
                       OptionFields::RenewalTimerValue,
                       OptionFields::RebindTimerValue,
                       OptionFields::ParameterRequestList,
                       OptionFields::Router>(opt, cb);
    }
    return typeMatches ? std::optional{buffer} : std::nullopt;
}

// Fixed-field offsets of the BOOTP header a DHCP message starts with
// (RFC 951 / RFC 2131). Named rather than walked, because advancing a span by
// literal amounts and checking the size afterwards reads one field past the
// end of a truncated message - which is exactly what a hostile or simply
// broken server sends.
namespace bootp {
    inline constexpr std::size_t opcode_               = 0;
    inline constexpr std::size_t hardwareLen           = 2;
    inline constexpr std::size_t transactionId         = 4;
    inline constexpr std::size_t flags                 = 10;
    inline constexpr std::size_t clientAddress         = 12;   // ciaddr
    inline constexpr std::size_t yourAddress           = 16;
    inline constexpr std::size_t clientHardwareAddress = 28;   // chaddr
    inline constexpr std::size_t magicCookie           = 236;
    inline constexpr std::size_t options               = 240;
    inline constexpr std::size_t minimumSize           = options;
}   // namespace bootp

// Validate a DHCP reply and hand its options to `cb`. Returns the option
// block on success, nullopt when the message is malformed, not a reply, not
// ours, or not the message type we are waiting for.
template<DHCPMessageType AcceptedMessageType,
         typename Callback>
std::optional<std::span<std::byte const>> dhcpParse(std::span<std::byte const> buffer,
                                                    std::uint32_t              xid,
                                                    Callback                   cb) {
    // One bounds check up front: every fixed field below is inside this.
    if(buffer.size() < bootp::minimumSize) { return std::nullopt; }

    if(static_cast<Opcode>(buffer[bootp::opcode_]) != Opcode::reply) { return std::nullopt; }

    if(std::to_integer<std::uint8_t>(buffer[bootp::hardwareLen]) != hardwareAddressLength) {
        return std::nullopt;
    }

    // Both of these are compared as BYTES, not as numbers, and that is not a
    // detail: `xid` is placed in the message by copying its object
    // representation, and `magicCookieValue` is spelled here in the order those
    // bytes end up in (0x63538263 on a little-endian host - the wire order is
    // 63 82 53 63). Reading either one with a big-endian load compares two
    // different numbers and rejects every reply, which is exactly what happened
    // when this was first "modernised": the device never got a lease.
    //
    // std::bit_cast gives the object representation without a memcpy and
    // without caring which order that is.
    if(!std::ranges::equal(buffer.subspan(bootp::transactionId, 4),
                           std::bit_cast<std::array<std::byte, 4>>(xid)))
    {
        return std::nullopt;
    }
    if(!std::ranges::equal(buffer.subspan(bootp::magicCookie, 4),
                           std::bit_cast<std::array<std::byte, 4>>(magicCookieValue)))
    {
        return std::nullopt;
    }

    Ipv4Address const offered{buffer.subspan(bootp::yourAddress).first<4>()};
    cb(OptionFields::RequestedIPAddress{offered});

    return parseOptions<AcceptedMessageType>(buffer.subspan(bootp::options), cb);
}

}   // namespace Kvasir::Net

#pragma once
#include "kvasir/Net/Address.hpp"   // MacAddress
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"   // Ipv6Address

#include <algorithm>
#include <cstddef>
#include <optional>
#include <span>

namespace Kvasir::Net {

enum class EtherType : std::uint16_t { ipv4 = 0x0800, arp = 0x0806, ipv6 = 0x86DD };

inline constexpr MacAddress broadcastMac{"ff:ff:ff:ff:ff:ff"};

// Is this a group (multicast/broadcast) MAC? (LSB of the first octet.)
[[nodiscard]] constexpr bool isGroupMac(MacAddress const& mac) {
    return (mac.octets[0] & std::byte{0x01}) != std::byte{0};
}

// Ethernet multicast MAC for an IPv6 multicast address: 33:33:<low 4 bytes>.
[[nodiscard]] constexpr MacAddress ipv6MulticastMac(Ipv6Address const& group) {
    MacAddress mac;
    mac.octets[0] = std::byte{0x33};
    mac.octets[1] = std::byte{0x33};
    std::copy(group.bytes.begin() + 12, group.bytes.end(), mac.octets.begin() + 2);
    return mac;
}

// destination(6) source(6) ethertype(2).
struct EthHeader {
    static constexpr std::size_t size            = 14;
    static constexpr std::size_t sourceOffset    = 6;
    static constexpr std::size_t etherTypeOffset = 12;

    [[nodiscard]] static constexpr MacAddress destination(std::span<std::byte const> frame) {
        return MacAddress{frame.first<6>()};
    }

    [[nodiscard]] static constexpr MacAddress source(std::span<std::byte const> frame) {
        return MacAddress{frame.subspan(sourceOffset).first<6>()};
    }

    [[nodiscard]] static constexpr EtherType ethertype(std::span<std::byte const> frame) {
        // NOLINTNEXTLINE(clang-analyzer-optin.core.EnumCastOutOfRange) // any wire value is valid
        return static_cast<EtherType>(loadBigEndian<std::uint16_t>(frame, etherTypeOffset));
    }

    // Writes the header into the front of `frame` and returns what follows it.
    [[NET_WARM]] [[nodiscard]] static constexpr std::span<std::byte>
    write(std::span<std::byte> frame,
          MacAddress const&    destination,
          MacAddress const&    source,
          EtherType            ethertype) {
        auto cursor = destination.write(frame.begin(), frame.end());
        cursor      = source.write(cursor, frame.end());
        storeBigEndian<std::uint16_t>(WritableByteField<2>{cursor, 2},
                                      static_cast<std::uint16_t>(ethertype));
        return frame.subspan(size);
    }
};

struct EthFrame {
    MacAddress           dst;
    MacAddress           src;
    EtherType            ethertype;
    std::span<std::byte> payload;
};

[[nodiscard]] constexpr std::optional<EthFrame> parseEth(std::span<std::byte> frame) {
    if(frame.size() < EthHeader::size) { return std::nullopt; }
    return EthFrame{EthHeader::destination(frame),
                    EthHeader::source(frame),
                    EthHeader::ethertype(frame),
                    frame.subspan(EthHeader::size)};
}

}   // namespace Kvasir::Net

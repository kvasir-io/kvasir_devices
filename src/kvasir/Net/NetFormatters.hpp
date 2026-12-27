#pragma once
// remote_fmt formatter specializations for the Net address types so they can
// be used directly in UC_LOG_D / UC_LOG_I etc. without any conversion boilerplate.
//
// Include this header alongside uc_log.hpp at your usage site:
//   #include "kvasir/Net/NetFormatters.hpp"
//
// After that, all four address types work as format arguments:
//   NET_LOG_D("ip={}, mac={}", eth.host.ip, eth.host.mac);
//   NET_LOG_D("peer={}", conn.remote_ip);   // IpAddr, dispatches v4/v6
//
// The rendering itself is in AddressText.hpp and has no logging dependency:
// this file is only the glue. It used to hold both, which put the code that
// decides what every address in every log line looks like behind an include of
// uc_log - so nothing could test it, and nothing did.

#include "kvasir/Net/AddressText.hpp"

#if defined(KVASIR_LOG_FORMATTERS) && __has_include(<remote_fmt/remote_fmt.hpp>)

    #include "remote_fmt/remote_fmt.hpp"

    #include <array>
    #include <cstddef>

namespace remote_fmt {

// The one thing that differs between the four formatters: how much text the
// rendering can need. toText itself is one overload set, so the buffer size
// is the whole reason four near-identical specializations used to exist here.
template<typename T>
inline constexpr std::size_t textSizeFor = 0;

template<>
inline constexpr std::size_t textSizeFor<Kvasir::Net::Ipv4Address> = Kvasir::Net::ipv4TextSize;

template<>
inline constexpr std::size_t textSizeFor<Kvasir::Net::Ipv6Address> = Kvasir::Net::ipv6TextSize;

template<>
inline constexpr std::size_t textSizeFor<Kvasir::Net::MacAddress> = Kvasir::Net::macTextSize;

// Dual-stack IpAddr: toText dispatches v4/v6, so the buffer must hold the
// larger rendering.
template<>
inline constexpr std::size_t textSizeFor<Kvasir::Net::IpAddr> = Kvasir::Net::ipv6TextSize;

// An address type is exactly one with a declared text size above.
template<typename T>
concept NetAddressLike = (textSizeFor<T> > 0);

template<NetAddressLike T>
struct formatter<T> {
    // the address as its text: a string on the wire (written through string_view's formatter, so declared as one)
    static consteval auto descriptor() { return descriptorOf<std::string_view>(); }

    template<typename Printer>
    constexpr auto format(T const& address,
                          Printer& printer) const {
        std::array<char, textSizeFor<T>> text{};
        return formatter<std::string_view>{}.format(Kvasir::Net::toText(address, text), printer);
    }
};

// The strong Ipv4 types (the Host's `subnet` and `gateway`) are aggregates, unlike
// Ipv4Address, so aglio's reflected-struct formatter took them: the log read
// "@TYPENAME(Kvasir::Net::SubnetMask){Ipv4Address::octets: [...]}". A partial specialisation here
// would tie with aglio's (neither constraint subsumes the other); a full one wins.
template<>
struct formatter<Kvasir::Net::SubnetMask> : formatter<Kvasir::Net::Ipv4Address> {};

template<>
struct formatter<Kvasir::Net::Gateway> : formatter<Kvasir::Net::Ipv4Address> {};
}   // namespace remote_fmt

#endif

#pragma once
// Addresses as text.
//
// Split out of NetFormatters.hpp, which is where this used to live. That header
// exists to specialise `remote_fmt::formatter`, so it includes uc_log - and
// that dragged the whole of this, which is pure arithmetic on bytes, behind a
// logging dependency the host test build has no reason to want. The result was
// a file at 0% coverage containing the code that decides what an address LOOKS
// like in every log line the device emits.
//
// So the rendering lives here, depends on nothing but the address types, and is
// entirely constexpr. NetFormatters.hpp is now four formatters that call it.
//
// Every function takes the caller's buffer and returns a view of the filled
// prefix. `*TextSize` below is what to size that buffer as; passing a smaller
// one truncates rather than overruns, but there is no reason to.

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/IpAddr.hpp"

#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <ranges>
#include <string_view>
#include <system_error>

namespace Kvasir::Net {

// "255.255.255.255" is 15 characters; the extra byte is slack for a NUL, which
// toText never writes but a caller who needs a C string can add without a
// bigger buffer.
inline constexpr std::size_t ipv4TextSize = 16;
// Eight groups of four hex digits and seven colons - 39 characters, plus the
// same one byte of NUL slack. This renders the full form - no "::" compression
// - which is RFC 5952 section 4.2's SHOULD rather than a MUST, and matches
// what the device's logs have always shown.
inline constexpr std::size_t ipv6TextSize = 40;
// "xx:xx:xx:xx:xx:xx" is 17 characters, plus one byte of NUL slack.
inline constexpr std::size_t macTextSize = 18;

namespace Detail {

    // Every address here prints as "numbers with a separator between them", and
    // each formatter used to spell that out again with a char array and a
    // moving pointer. This is that loop, once.
    template<std::size_t              Capacity,
             std::ranges::input_range Values>
    [[nodiscard]] constexpr std::string_view joinNumbers(std::array<char,
                                                                    Capacity>& into,
                                                         Values const&         values,
                                                         char                  separator,
                                                         int                   base,
                                                         bool                  padToTwo) {
        std::size_t used  = 0;
        bool        first = true;
        for(auto const value : values) {
            if(!first && used < into.size()) { into[used++] = separator; }
            first = false;
            if(padToTwo && value < 0x10 && used < into.size()) { into[used++] = '0'; }
            auto const [end, error]
              = std::to_chars(into.data() + used, into.data() + into.size(), value, base);
            // Only a buffer smaller than `*TextSize` fails here. to_chars then returns the buffer's end and leaves
            // what lies before it "in an unspecified state" ([charconv.to.chars]), so the view stops at the last
            // number written: a truncated address is a prefix of the full text, never bytes nobody wrote.
            if(error != std::errc{}) { break; }
            used = static_cast<std::size_t>(end - into.data());
        }
        return std::string_view{into.data(), used};
    }

    // The eight 16-bit groups of an IPv6 address, in printing order.
    [[nodiscard]] constexpr std::array<std::uint16_t,
                                       8>
    groupsOf(Ipv6Address const& address) {
        std::array<std::uint16_t, 8> groups{};
        for(std::size_t group = 0; group < groups.size(); ++group) {
            groups[group] = loadBigEndian<std::uint16_t>(address.bytes, group * 2);
        }
        return groups;
    }

    // The octets as plain integers, which is what to_chars wants.
    template<std::size_t Count>
    [[nodiscard]] constexpr std::array<std::uint8_t,
                                       Count>
    valuesOf(std::array<std::byte,
                        Count> const& octets) {
        std::array<std::uint8_t, Count> values{};
        for(std::size_t index = 0; index < Count; ++index) {
            values[index] = std::to_integer<std::uint8_t>(octets[index]);
        }
        return values;
    }

}   // namespace Detail

// "192.0.2.1"
template<std::size_t Capacity>
[[nodiscard]] constexpr std::string_view toText(Ipv4Address           address,
                                                std::array<char,
                                                           Capacity>& into) {
    return Detail::joinNumbers(into, Detail::valuesOf(address.octets), '.', 10, false);
}

// "2001:db8:0:0:0:0:0:1" - full form, groups not zero-padded.
template<std::size_t Capacity>
[[nodiscard]] constexpr std::string_view toText(Ipv6Address const&    address,
                                                std::array<char,
                                                           Capacity>& into) {
    return Detail::joinNumbers(into, Detail::groupsOf(address), ':', 16, false);
}

// "de:ad:be:ef:00:01" - octets padded to two digits, which is what makes a MAC
// readable as a MAC rather than as six unrelated numbers.
template<std::size_t Capacity>
[[nodiscard]] constexpr std::string_view toText(MacAddress const&     mac,
                                                std::array<char,
                                                           Capacity>& into) {
    return Detail::joinNumbers(into, Detail::valuesOf(mac.octets), ':', 16, true);
}

// Dual-stack: whichever family it holds.
template<std::size_t Capacity>
[[nodiscard]] constexpr std::string_view toText(IpAddr const&         address,
                                                std::array<char,
                                                           Capacity>& into) {
    if(address.isV4()) { return toText(address.v4(), into); }
    return toText(address.v6(), into);
}

}   // namespace Kvasir::Net

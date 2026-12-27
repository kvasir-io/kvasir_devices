// The address text parsers and their formatters: MacAddress::fromText, Ipv4Address::fromText,
// Ipv6Address::fromText, IpAddr::fromText (Address.hpp, IpAddr.hpp) and toText (AddressText.hpp).
//
// WHY THIS TARGET EXISTS
//
// These parsers take text that arrives at run time - a command line, a form field, a configuration value - and
// they are the strict, checked half of a pair whose other half (the literal constructors) only asserts. Every
// rejection must be a returned nullopt, never a read past the text; and what one side prints, the other must read.
//
// WHAT THE INPUT MEANS
//
// The whole input is offered as text to every parser, and its first 16 bytes (zero-padded) are also taken as raw
// octets for the formatters. Nothing is lost by running both on every input - each is a few hundred nanoseconds.
//
// THE ORACLE
//
// ASan/UBSan and the library's bounds checks for the parsing, and four properties, each a trap:
//   * a parse that succeeds formats back to text that parses to the same address (parse(format(parse(t))) ==
//     parse(t)): the formatter prints nothing the parser cannot read;
//   * any address formats to text that parses back to it (parse(format(x)) == x), for MAC, IPv4 and IPv6 - the
//     IPv6 formatter prints the full form, so this holds without the "::" rules;
//   * IpAddr::fromText agrees with the family parser its text picks (a colon means IPv6);
//   * a buffer smaller than `*TextSize` gets a prefix of the full text, never more than it holds.

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/AddressText.hpp"
#include "kvasir/Net/IpAddr.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

using namespace Kvasir::Net;

namespace {

void require(bool holds) {
    if(!holds) { __builtin_trap(); }
}

// A smaller buffer gets a prefix of what the full-sized one gets, and never more than it holds.
template<std::size_t Small,
         std::size_t Full,
         typename Address>
void truncatesToAPrefix(Address const& address) {
    std::array<char, Full>  full{};
    std::array<char, Small> small{};
    auto const              whole = toText(address, full);
    auto const              cut   = toText(address, small);
    require(cut.size() <= Small);
    require(cut.data() == small.data());
    require(whole.starts_with(cut));
}

void parsedFormatsBack(std::string_view text) {
    if(auto const mac = MacAddress::fromText(text)) {
        std::array<char, macTextSize> buffer{};
        auto const                    again = MacAddress::fromText(toText(*mac, buffer));
        require(again.has_value() && *again == *mac);
    }
    if(auto const v4 = Ipv4Address::fromText(text)) {
        std::array<char, ipv4TextSize> buffer{};
        auto const                     again = Ipv4Address::fromText(toText(*v4, buffer));
        require(again.has_value() && *again == *v4);
    }
    if(auto const v6 = Ipv6Address::fromText(text)) {
        std::array<char, ipv6TextSize> buffer{};
        auto const                     again = Ipv6Address::fromText(toText(*v6, buffer));
        require(again.has_value() && *again == *v6);
    }

    // The dual-stack parser is the family parser its text picks, nothing more.
    auto const any = IpAddr::fromText(text);
    if(text.contains(':')) {
        auto const v6 = Ipv6Address::fromText(text);
        require(any.has_value() == v6.has_value());
        if(any) { require(v6 && any->isV6() && any->v6() == *v6); }
    } else {
        auto const v4 = Ipv4Address::fromText(text);
        require(any.has_value() == v4.has_value());
        if(any) { require(v4 && any->isV4() && any->v4() == *v4); }
    }
    if(any) {
        std::array<char, ipv6TextSize> buffer{};
        auto const                     again = IpAddr::fromText(toText(*any, buffer));
        require(again.has_value() && *again == *any);
    }
}

void formattedParsesBack(std::span<std::byte const,
                                   16> octets) {
    MacAddress const  mac{octets.first<6>()};
    Ipv4Address const v4{octets.first<4>()};
    Ipv6Address const v6{octets};

    std::array<char, macTextSize>  macText{};
    std::array<char, ipv4TextSize> v4Text{};
    std::array<char, ipv6TextSize> v6Text{};
    auto const                     macBack = MacAddress::fromText(toText(mac, macText));
    auto const                     v4Back  = Ipv4Address::fromText(toText(v4, v4Text));
    auto const                     v6Back  = Ipv6Address::fromText(toText(v6, v6Text));
    require(macBack.has_value() && *macBack == mac);
    require(v4Back.has_value() && *v4Back == v4);
    require(v6Back.has_value() && *v6Back == v6);

    truncatesToAPrefix<5, macTextSize>(mac);
    truncatesToAPrefix<7, ipv4TextSize>(v4);
    truncatesToAPrefix<11, ipv6TextSize>(v6);
    truncatesToAPrefix<1, ipv6TextSize>(v6);
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    // The text is its own allocation of exactly `size` bytes, so a read one past its end is AddressSanitizer's.
    std::string_view const text{reinterpret_cast<char const*>(data), size};
    parsedFormatsBack(text);

    std::array<std::byte, 16> octets{};
    std::ranges::copy(std::as_bytes(std::span{data, std::min<std::size_t>(size, 16)}),
                      octets.begin());
    formattedParsesBack(octets);
    return 0;
}

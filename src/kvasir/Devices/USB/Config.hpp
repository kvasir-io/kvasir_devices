#pragma once

#include "kvasir/Util/Config.hpp"

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace Kvasir::USB {

/// What the device and its backend both read out of the application's config struct, with the
/// defaults for what it leaves out. What only one chip knows (an interrupt priority, double
/// buffering) the backend reads itself.
///
///   startOfFrameCallback(std::uint16_t)   its presence turns the start-of-frame interrupt on
///   busPower                              mA, 500
///   busPowered                            true
///   interfaceString(std::size_t n)        interface n's own string (iInterface), "" or missing: none
template<typename ConfigT>
struct ConfigTraits {
    static constexpr bool useSof = requires { ConfigT::startOfFrameCallback(std::uint16_t{}); };

    static constexpr auto busPower = KVASIR_CONFIG_OR(ConfigT, busPower, 500);

    static constexpr auto busPowered = KVASIR_CONFIG_OR(ConfigT, busPowered, true);
};

/// The string indices: 1 to 3 are the device's (manufacturer, product, serial number: Device.hpp), interface n's own
/// string is firstInterfaceString + n.
inline constexpr std::uint8_t firstInterfaceString{4};

/// Interface `n`'s own string as the config says it (`interfaceString(n)`): empty without one. A host shows it as the
/// interface's name; some find an interface by it (CMSIS-DAP v2: "CMSIS-DAP" in it).
template<typename ConfigT>
constexpr std::string_view interfaceStringOf(std::size_t n) {
    if constexpr(requires { ConfigT::interfaceString(n); }) {
        return std::string_view{ConfigT::interfaceString(n)};
    } else {
        return {};
    }
}

/// iInterface of interface `n` (USB 2.0 Table 9-12): 0 without a string of its own.
template<typename ConfigT>
constexpr std::uint8_t interfaceStringIndex(std::size_t n) {
    return interfaceStringOf<ConfigT>(n).empty()
           ? std::uint8_t{0}
           : static_cast<std::uint8_t>(firstInterfaceString + n);
}
}   // namespace Kvasir::USB

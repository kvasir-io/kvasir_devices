#pragma once
// WiFi credentials, and what can be wrong with them.
//
// Kept away from the driver because none of it touches the radio: it is a
// fixed-size store for an SSID and a passphrase, the list of ways a caller can
// get them wrong, and the one function that decides the limits. The driver is
// long enough without them, and this is the part worth reading closely - a
// device with no console cannot tell you that your passphrase is one character
// short unless somebody wrote that down here.
//
// Credentials are never a Config member and never a build flag: they arrive at
// runtime through connect() / startAp(). Nothing in this file writes them to a
// log, and the driver's accessor for the passphrase is deliberately private.

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <string_view>

namespace Kvasir::CYW43 {

// ----- what can be wrong with a set of credentials -----------------------
//
// These used to be a single `false`, which told a caller that something was
// wrong with one of four fields but not which - and on a device with no
// console, "connect failed" and "your passphrase is one character short"
// are very different problems.
enum class ConfigError : std::uint8_t {
    ssidEmpty,
    ssidTooLong,
    passphraseTooLong,
    passphraseTooShort,   // WPA2 requires at least 8 characters
    addressUnspecified,   // an access point needs an address to serve on
    roleDisabled,         // that role was compiled out (see Roles)
    // Not about credentials at all, and here anyway: the driver's API returns
    // one error type, and a caller that asks the chip to do something it is
    // not in a position to do needs to be told which of the two it is. A scan
    // asked for during firmware download is worth retrying in a second; one
    // asked for while a scan is already running is not.
    radioNotReady,    // the chip is not up yet
    scanInProgress,   // one scan at a time
};

constexpr std::string_view describe(ConfigError e) {
    switch(e) {
    case ConfigError::ssidEmpty:          return "SSID is empty";
    case ConfigError::ssidTooLong:        return "SSID exceeds 32 characters";
    case ConfigError::passphraseTooLong:  return "passphrase exceeds 64 characters";
    case ConfigError::passphraseTooShort: return "WPA2 passphrase is under 8 characters";
    case ConfigError::addressUnspecified: return "no IPv4 address for the access point";
    case ConfigError::roleDisabled:       return "that radio role is not compiled in";
    case ConfigError::radioNotReady:      return "the radio is not up yet";
    case ConfigError::scanInProgress:     return "a scan is already running";
    }
    return "unknown";
}

struct Credentials {
    std::array<char, 32> ssid{};
    std::array<char, 64> pass{};
    std::uint8_t         ssidLen{0};
    std::uint8_t         passLen{0};
    bool                 valid{false};

    [[nodiscard]] std::string_view ssidView() const { return {ssid.data(), ssidLen}; }

    [[nodiscard]] std::string_view passView() const { return {pass.data(), passLen}; }

    void store(std::string_view newSsid,
               std::string_view newPass) {
        std::ranges::copy(newSsid, ssid.begin());
        ssidLen = static_cast<std::uint8_t>(newSsid.size());
        std::ranges::copy(newPass, pass.begin());
        passLen = static_cast<std::uint8_t>(newPass.size());
        valid   = true;
    }
};

// The one place credential limits are decided, so station and access-point
// mode cannot drift apart on what they accept.
[[nodiscard]] inline std::optional<ConfigError> checkCredentials(std::string_view newSsid,
                                                                 std::string_view newPassphrase,
                                                                 bool             ap) {
    if(newSsid.empty()) { return ConfigError::ssidEmpty; }
    if(newSsid.size() > Credentials{}.ssid.size()) { return ConfigError::ssidTooLong; }
    if(newPassphrase.size() > Credentials{}.pass.size()) { return ConfigError::passphraseTooLong; }
    // Only an access point can reject a short passphrase up front: as a
    // station we hand whatever we were given to the radio and let the AP
    // decide, which is how a wrong passphrase becomes `badauth`.
    if(ap && !newPassphrase.empty() && newPassphrase.size() < 8) {
        return ConfigError::passphraseTooShort;
    }
    return std::nullopt;
}

}   // namespace Kvasir::CYW43

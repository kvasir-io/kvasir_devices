#pragma once
// The radio's two networks as a cell in the flash: the one definition of the cell's layout and of its place.
//
// Credentials are given at run time (connect(), configureStation(), startAp()), never by the source or the build
// (Cyw43Credentials.hpp). Between two boots they are kept in a Kvasir::Flash::CellStore of a StoredNetworks (the SDK's
// kvasir/Runtime/CellStore.hpp) over the chip package's flash region:
//
//   using Kvasir::CYW43::StoredNetworks;
//   using Networks
//     = Kvasir::Flash::CellStore<Kvasir::Flash::Region<StoredNetworks::flashOffset, StoredNetworks::flashSectors>,
//                                StoredNetworks>;
//
//   StoredNetworks stored{};
//   if(Networks::load(stored) && stored.station.present()) {
//       eth.connect(stored.station.ssidView(), stored.station.passphraseView());
//   }
//
// tools/cyw43_networks.py writes the same cell from a credentials file, as an Intel hex to flash through a debug probe:
// how a board that is on no network yet gets one. Every firmware that takes the layout and the place from here reads
// the cell another one stored, so a board keeps its networks when its firmware is replaced.
//
// What is in a cell passed the writer's checks; the driver's own (checkCredentials) run again on whatever it is given.

#include "kvasir/Util/PaddingFree.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace Kvasir::CYW43 {

// One role's network. An SSID is at most 32 octets (IEEE 802.11), a passphrase at most 64 (63 characters, or the PSK as
// 64 hexadecimal digits); the octets behind either are zero.
struct StoredNetwork {
    std::array<char, 32> ssid{};
    std::array<char, 64> passphrase{};
    std::uint8_t         ssidLength{0};
    std::uint8_t         passphraseLength{0};

    [[nodiscard]] constexpr bool present() const { return ssidLength != 0; }

    [[nodiscard]] constexpr std::string_view ssidView() const {
        return {ssid.data(), std::min<std::size_t>(ssidLength, ssid.size())};
    }

    [[nodiscard]] constexpr std::string_view passphraseView() const {
        return {passphrase.data(), std::min<std::size_t>(passphraseLength, passphrase.size())};
    }

    // Longer values are cut: what is too long is the caller's to refuse before (checkCredentials).
    constexpr void set(std::string_view newSsid,
                       std::string_view newPassphrase) {
        *this = StoredNetwork{};
        std::ranges::copy(newSsid.substr(0, ssid.size()), ssid.begin());
        std::ranges::copy(newPassphrase.substr(0, passphrase.size()), passphrase.begin());
        ssidLength = static_cast<std::uint8_t>(std::min(newSsid.size(), ssid.size()));
        passphraseLength
          = static_cast<std::uint8_t>(std::min(newPassphrase.size(), passphrase.size()));
    }
};

// The cell's payload, and where the cell is.
//
// Two sectors of 4096 bytes, 507 and 508 of the flash (0x1FB000..0x1FCFFF): inside a 2 MiB flash, the smallest the
// boards with this radio have, far behind an image (~0.5 MiB with the radio's firmware; Region::outsideImage refuses an
// image that reaches them), and clear of a 2 MiB flash's last three sectors, which the RP2350 data sheet keeps for
// BTstack's flash bank and for the block the RP2350-E10 workaround erases (5.10.4, the note).
struct StoredNetworks {
    static constexpr std::uint32_t flashOffset  = 0x1F'B000U;   // bytes from the start of the flash
    static constexpr std::uint32_t flashSectors = 2;

    StoredNetwork station;       // the network the radio joins
    StoredNetwork accessPoint;   // the network it serves
};

static_assert(sizeof(StoredNetwork) == 98 && sizeof(StoredNetworks) == 196,
              "the cell's layout is tools/cyw43_networks.py's too");
static_assert(Kvasir::PaddingFree<StoredNetworks>,
              "a cell's CRC runs over every byte of it");

}   // namespace Kvasir::CYW43

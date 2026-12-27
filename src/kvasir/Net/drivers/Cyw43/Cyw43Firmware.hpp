#pragma once
// CYW43439 firmware + NVRAM blobs, exposed as spans.
//
// The blobs are vendor data that runs *on the WLAN chip* (downloaded into its
// RAM at power-up) - they are not host driver code and cannot be self-written.
// The combined image is the main firmware followed by the CLM (regulatory) blob
// at the next 512-byte boundary.
//
// The images are not part of this repository: they come from the cyw43-driver's firmware/ (its
// licence: use and redistribution only with Raspberry Pi semiconductor devices, the notice kept -
// docs/Net/NOTICE.md). An application that uses the radio links `kvasir::cyw43_firmware`
// (cmake/cyw43_firmware.cmake: `kvasir_cyw43_firmware()`), which fetches the driver at a pinned tag
// and has `tools/cyw43_blob_to_header.py` turn the vendor's C headers into
// `<kvasir_cyw43_firmware/Cyw43CombinedImage.hpp>` and `Cyw43NvramImage.hpp`, the same bytes as
// `constexpr std::array<std::uint32_t, N>`:
//
//   - a word array is 4-aligned because of what it is, so the vendor headers' alignment attribute
//     and the macro that spelled it are not needed;
//   - the lengths are constants, not the vendor headers' length macros;
//   - and the data is `constexpr` - a value the compiler knows - rather than a static object it
//     merely places.

#include <array>
#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <kvasir_cyw43_firmware/Cyw43CombinedImage.hpp>
#include <kvasir_cyw43_firmware/Cyw43NvramImage.hpp>
#include <span>

namespace Kvasir::CYW43 {

// The generator packed each word low byte first, so the object representation
// of the arrays is the image the chip expects only on a little-endian part.
// Re-run the generator if this ever needs to build for a big-endian host.
static_assert(std::endian::native == std::endian::little,
              "the blob words are packed little-endian; regenerate them for this host");

// Rounds up to a multiple of `alignment`, which the chip requires for every
// transfer length and for where the CLM starts inside the combined image.
[[nodiscard]] constexpr std::size_t alignUp(std::size_t value,
                                            std::size_t alignment) {
    return ((value + alignment - 1) / alignment) * alignment;
}

inline constexpr std::size_t clmAlignment = 512;

inline constexpr std::size_t wifiFirmwareBytes = Blobs::FirmwareBytes;
inline constexpr std::size_t wifiClmBytes      = Blobs::ClmBytes;
inline constexpr std::size_t wifiNvramBytes    = Blobs::NvramImageBytes;

namespace Detail {

    // The one place a blob is viewed as bytes rather than as the words it is
    // stored in. There is no other way to spell that: `std::as_bytes` would
    // give `std::span<std::byte const>` and the driver's buffers are
    // `std::uint8_t`, so the cast happens either way. It is well defined rather
    // than merely tolerated - `unsigned char` is one of the types allowed to
    // alias any object - and the static_assert below is what makes that true
    // for `std::uint8_t` on this target.
    static_assert(std::same_as<std::uint8_t,
                               unsigned char>);

    template<std::size_t Words>
    [[nodiscard]] inline std::span<std::uint8_t const> imageBytes(std::array<std::uint32_t,
                                                                             Words> const& words,
                                                                  std::size_t              bytes) {
        return std::span<std::uint8_t const>{reinterpret_cast<std::uint8_t const*>(words.data()),
                                             4 * Words}
          .first(bytes);
    }

}   // namespace Detail

// Views rather than constants: forming the byte view of a word array is not a
// constant expression, and a function costs nothing at run time where a
// namespace-scope span would have cost a static initialiser.
[[nodiscard]] inline std::span<std::uint8_t const> wifiFirmware() {
    return Detail::imageBytes(Blobs::CombinedImageWords, wifiFirmwareBytes);
}

[[nodiscard]] inline std::span<std::uint8_t const> wifiClm() {
    return Detail::imageBytes(Blobs::CombinedImageWords, Blobs::CombinedImageBytes)
      .subspan(alignUp(wifiFirmwareBytes, clmAlignment), wifiClmBytes);
}

[[nodiscard]] inline std::span<std::uint8_t const> wifiNvram() {
    return Detail::imageBytes(Blobs::NvramImageWords, wifiNvramBytes);
}

}   // namespace Kvasir::CYW43

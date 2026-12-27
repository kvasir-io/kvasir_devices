#pragma once
// The three-byte header that starts every W5500 SPI transaction.
//
//     [address hi][address lo][control]
//
// The control byte says which block the address is in (common registers, or
// one of eight sockets' registers / TX buffer / RX buffer), whether this is a
// read or a write, and how many data bytes follow - `variable` meaning "for as
// long as chip select stays low", which is the only mode this tree uses (the
// fixed-length modes were observed to return corrupt data for multi-byte
// transfers on this part).
//
// A `BlockSelect` can only be made by naming what it selects, so the 5-bit
// field cannot be built by hand from an arithmetic expression that happens to
// compile.

#include "kvasir/Net/Hot.hpp"

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <span>
#include <type_traits>

namespace Kvasir::Wiznet {

struct Header {
    static constexpr std::size_t size = 3;

    // How many data bytes follow. `variable` is the one this tree uses.
    enum class Size : std::uint8_t { variable = 0, one = 1, two = 2, four = 3 };

    enum class ReadWrite : std::uint8_t { read, write };

    class BlockSelect {
    public:
        [[nodiscard]] static constexpr BlockSelect commonRegister() { return BlockSelect{0}; }

        [[NET_WARM]] [[nodiscard]] static constexpr BlockSelect socketRegister(std::size_t socket) {
            return forSocket(socket, 1);
        }

        [[nodiscard]] static constexpr BlockSelect socketTxBuffer(std::size_t socket) {
            return forSocket(socket, 2);
        }

        [[nodiscard]] static constexpr BlockSelect socketRxBuffer(std::size_t socket) {
            return forSocket(socket, 3);
        }

        [[nodiscard]] constexpr std::uint8_t value() const { return bits_; }

    private:
        explicit constexpr BlockSelect(std::uint8_t bits) : bits_{bits} {}

        // Each socket owns four consecutive block numbers: registers, TX
        // buffer, RX buffer, and one the chip leaves unused.
        [[NET_WARM]] [[nodiscard]] static constexpr BlockSelect forSocket(std::size_t  socket,
                                                                          std::uint8_t within) {
            assert(socket <= 7);
            return BlockSelect{static_cast<std::uint8_t>(4 * socket + within)};
        }

        std::uint8_t bits_{};
    };

    constexpr Header(std::uint16_t      address,
                     ReadWrite          direction,
                     BlockSelect const& block,
                     Size               sizeArg)
      : address_{address}
      , control_{static_cast<std::uint8_t>((block.value() << 3)
                                           | ((direction == ReadWrite::read ? 0 : 1) << 2)
                                           | static_cast<std::uint8_t>(sizeArg))} {}

    // Register addresses are named as enumerators or as bytes; both mean the
    // same 16-bit offset.
    template<typename Address>
        requires(sizeof(Address) <= sizeof(std::uint16_t))
    constexpr Header(Address            address,
                     ReadWrite          direction,
                     BlockSelect const& block,
                     Size               sizeArg)
      : Header{static_cast<std::uint16_t>(address),
               direction,
               block,
               sizeArg} {}

    // Writes the three bytes at `first` and returns what follows, so a caller
    // can carry on building the transaction.
    template<std::contiguous_iterator Iterator>
    [[nodiscard]] constexpr Iterator write(Iterator first,
                                           Iterator last) const {
        using Element = std::remove_cvref_t<decltype(*first)>;
        assert(std::distance(first, last) >= static_cast<std::ptrdiff_t>(size));
        *first++ = static_cast<Element>((address_ & 0xff00) >> 8);
        *first++ = static_cast<Element>(address_ & 0x00ff);
        *first++ = static_cast<Element>(control_);
        return first;
    }

private:
    std::uint16_t address_{};
    std::uint8_t  control_{};
};

}   // namespace Kvasir::Wiznet

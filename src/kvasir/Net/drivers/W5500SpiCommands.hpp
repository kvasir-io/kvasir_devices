#pragma once
// The steps a W5500 driver queues onto its SPI bus.
//
// A driver for this chip runs a little machine: a queue of steps -
// assert chip select, write these bytes, read those, call me back, yield - that
// the poll loop retires one transfer at a time, so no call ever blocks waiting
// for the bus. What each driver adds is its own callback alternatives, because
// those name member functions of the driver itself; everything else was written
// out twice.
//
// The `Call_*` alternatives stay with the driver, and so does the variant that
// lists them: a shared variant would have to carry every alternative any driver
// might want.

#include "kvasir/Util/concepts.hpp"

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <span>
#include <type_traits>

namespace Kvasir::Wiznet {

namespace Detail {

    // A byte pointer from a contiguous iterator. When the iterator already
    // walks std::byte - which every buffer in these drivers does - this is
    // std::to_address and no cast happens at all. The cast survives only for
    // the char/uint8_t buffers the SDK still hands over, where there is no
    // other way to reach a std::byte pointer.
    template<Kvasir::ContiguousByteIterator Iterator>
    [[nodiscard]] constexpr std::byte const* bytePointer(Iterator first) {
        if constexpr(std::same_as<std::remove_cvref_t<decltype(*first)>, std::byte>) {
            return std::to_address(first);
        } else {
            return reinterpret_cast<std::byte const*>(std::to_address(first));
        }
    }

    template<Kvasir::ContiguousByteIterator Iterator>
    [[nodiscard]] constexpr std::byte* writableBytePointer(Iterator first) {
        if constexpr(std::same_as<std::remove_cvref_t<decltype(*first)>, std::byte>) {
            return std::to_address(first);
        } else {
            return reinterpret_cast<std::byte*>(std::to_address(first));
        }
    }

}   // namespace Detail

using Detail::bytePointer;
using Detail::writableBytePointer;

// Drive chip select low for the following steps, and high again.
struct SpiSelect {};

struct SpiDeselect {};

// Give the bus back for one poll iteration. The queue is not a transaction:
// something else may need a turn.
struct SpiYield {};

// Start the driver's state machine over.
struct SpiReset {};

// Bytes out of caller-owned memory. The buffer is NOT copied - it must outlive
// the queued step, which is why every driver here writes into its own scratch
// buffers and never into a temporary.
struct SpiWrite {
    std::byte const* buffer;
    std::uint16_t    size;

    template<Kvasir::ContiguousByteIterator Iterator>
    SpiWrite(Iterator first,
             Iterator last)
      : SpiWrite{first,
                 std::distance(first,
                               last)} {}

    template<Kvasir::ContiguousByteIterator Iterator,
             typename Size>
    SpiWrite(Iterator first,
             Size     size_)
      : buffer{bytePointer(first)}
      , size{static_cast<std::uint16_t>(size_)} {}

    SpiWrite(std::byte const* bytes,
             std::uint16_t    count)
      : buffer{bytes}
      , size{count} {}

    // The preferred form: the span carries the length, so a caller cannot
    // queue a transfer longer than the buffer it named.
    explicit SpiWrite(std::span<std::byte const> bytes)
      : buffer{bytes.data()}
      , size{static_cast<std::uint16_t>(bytes.size())} {}
};

// Bytes into caller-owned memory, same lifetime rule.
struct SpiRead {
    std::byte*    buffer;
    std::uint16_t size;

    template<Kvasir::ContiguousByteIterator Iterator>
    SpiRead(Iterator first,
            Iterator last)
      : SpiRead{first,
                std::distance(first,
                              last)} {}

    template<Kvasir::ContiguousByteIterator Iterator,
             typename Size>
    SpiRead(Iterator first,
            Size     size_)
      : buffer{writableBytePointer(first)}
      , size{static_cast<std::uint16_t>(size_)} {}

    SpiRead(std::byte*    bytes,
            std::uint16_t count)
      : buffer{bytes}
      , size{count} {}

    explicit SpiRead(std::span<std::byte> bytes)
      : buffer{bytes.data()}
      , size{static_cast<std::uint16_t>(bytes.size())} {}
};

}   // namespace Kvasir::Wiznet

#pragma once
#include "kvasir/Net/Hot.hpp"

#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>

// Network byte-order access.
//
// Frames live unaligned inside a driver's receive buffer, so multi-byte fields
// are NEVER read by reinterpret_cast'ing a packed struct onto the wire - that
// would be both an alignment and an endianness bug on a little-endian
// Cortex-M33. Every multi-byte field goes through the functions below.
//
// The width is in the TYPE, never in the name. `loadBigEndian<std::uint16_t>`
// and `loadBigEndian<std::uint32_t>` are one overload set selected by the
// type you asked for, and the store is selected by the type you passed - so a
// field cannot be read as one width and written as another, and adding a
// 64-bit field later adds no new names.
//
// The spans are fixed-extent, so the width of the field is checked at compile
// time rather than trusted from the caller's arithmetic, and all of it is
// constexpr: a header built at compile time costs nothing at run time.

namespace Kvasir::Net {

template<typename Value>
concept NetworkInteger
  = std::unsigned_integral<Value> && (sizeof(Value) == 2 || sizeof(Value) == 4);

// A field of `Width` bytes somewhere in a frame.
template<std::size_t Width>
using ByteField = std::span<std::byte const, Width>;

template<std::size_t Width>
using WritableByteField = std::span<std::byte, Width>;

template<NetworkInteger Value>
using FieldFor = ByteField<sizeof(Value)>;

template<NetworkInteger Value>
using WritableFieldFor = WritableByteField<sizeof(Value)>;

// ---- whole-value byte order ----------------------------------------------

template<std::unsigned_integral Value>
[[nodiscard]] constexpr Value hostToNetwork(Value value) noexcept {
    if constexpr(std::endian::native == std::endian::little) { return std::byteswap(value); }
    return value;
}

template<std::unsigned_integral Value>
[[nodiscard]] constexpr Value networkToHost(Value value) noexcept {
    return hostToNetwork(value);
}

// ---- fields in a frame ----------------------------------------------------

template<NetworkInteger Value>
[[NET_HOT]] [[nodiscard]] constexpr Value loadBigEndian(FieldFor<Value> field) noexcept {
    Value value{};
    for(std::byte const octet : field) {
        value = static_cast<Value>((value << 8) | std::to_integer<Value>(octet));
    }
    return value;
}

template<NetworkInteger Value>
[[NET_HOT]] constexpr void storeBigEndian(WritableFieldFor<Value> field,
                                          Value                   value) noexcept {
    for(std::size_t index = field.size(); index-- > 0;) {
        field[index] = static_cast<std::byte>(value & 0xff);
        value        = static_cast<Value>(value >> 8);
    }
}

// The same, at an offset in a larger frame. Most call sites want this, and
// spelling it once keeps the subspan arithmetic - the part that is easy to get
// wrong - out of the protocol code.
template<NetworkInteger Value>
[[NET_HOT]] [[nodiscard]] constexpr Value loadBigEndian(std::span<std::byte const> frame,
                                                        std::size_t offset) noexcept {
    return loadBigEndian<Value>(frame.subspan(offset).template first<sizeof(Value)>());
}

template<NetworkInteger Value>
[[NET_HOT]] constexpr void storeBigEndian(std::span<std::byte> frame,
                                          std::size_t          offset,
                                          Value                value) noexcept {
    storeBigEndian<Value>(frame.subspan(offset).template first<sizeof(Value)>(), value);
}

// ---- little-endian fields -------------------------------------------------
//
// The byte ORDER cannot be deduced from a type, so it stays in the name; the
// WIDTH is deduced, so it does not. Used by the CYW43 bus protocol, whose
// headers are little-endian while everything on the network side is not.

// Reading a field in the opposite order is reading it in this one and
// reversing the result, so these carry no loop of their own: a second pair of
// hand-written index walks is a second place for an off-by-one to live, and
// the swap is one instruction on this core.
template<NetworkInteger Value>
[[nodiscard]] constexpr Value loadLittleEndian(FieldFor<Value> field) noexcept {
    return std::byteswap(loadBigEndian<Value>(field));
}

template<NetworkInteger Value>
constexpr void storeLittleEndian(WritableFieldFor<Value> field,
                                 Value                   value) noexcept {
    storeBigEndian<Value>(field, std::byteswap(value));
}

}   // namespace Kvasir::Net

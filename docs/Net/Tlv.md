# Tlv.hpp

## Purpose

`Tlv.hpp` is the type-length-value codec shared by every option-carrying protocol in the
stack. DHCPv4 and DHCPv6 speak the same shape in two dialects — one-byte code and length
with `Pad(0)`/`End(255)` specials, versus two-byte big-endian code and length — so a
single cursor and a single writer serve both, and any future TLV protocol, instead of a
hand-rolled parser per component. The reading side never trusts the wire: a truncated
option ends iteration rather than reading past the buffer, and every value span is bounded
by the remaining input.

## Key types / API

### Dialects

| Type | Members |
|---|---|
| `Dhcpv4Tlv` | `using Code = std::uint8_t`, `HeaderSize = 2`, `padCode = 0`, `endCode = 255`, `hasPadding = true`, `readCode`, `readLength`, `writeHeader` |
| `Dhcpv6Tlv` | `using Code = std::uint16_t`, `HeaderSize = 4`, `hasPadding = false`, `readCode`, `readLength`, `writeHeader` |

```cpp
template<typename D>
concept TlvDialect = requires(std::byte* p, std::byte const* cp) {
    typename D::Code;
    { D::HeaderSize }      -> std::convertible_to<std::size_t>;
    { D::readCode(cp) }   -> std::same_as<typename D::Code>;
    { D::readLength(cp) } -> std::convertible_to<std::size_t>;
    D::writeHeader(p, typename D::Code{}, std::size_t{});
};
```

### Reading

`template<TlvDialect Dialect> struct TlvOption`

| Member | Signature |
|---|---|
| data | `Code code`, `std::span<std::byte const> value` |
| fixed-width accessors | `template<NetworkInteger Value> std::optional<Value> as_big_endian() const` (called as `as_big_endian<std::uint16_t>()` / `as_big_endian<std::uint32_t>()`), `std::optional<std::uint8_t> asByte() const` |
| bulk copy | `template<std::size_t N> bool copyTo(std::span<std::byte, N> out) const` |

The accessors return `std::nullopt` when the value is too short. They exist to keep
endianness inside the codec rather than leaking `loadBigEndian<std::uint32_t>` calls to every call site.

`template<TlvDialect Dialect> class TlvRange`

| Member | Signature |
|---|---|
| construct | `explicit constexpr TlvRange(std::span<std::byte const> buffer)` |
| iterate | `constexpr iterator begin() const`, `constexpr std::default_sentinel_t end() const` |

`TlvRange::iterator` is an `std::input_iterator_tag` iterator with `value_type = Option`,
`operator*`, `operator->`, pre- and post-increment, and
`constexpr bool operator==(std::default_sentinel_t) const`.

Aliases: `using Dhcpv4Options = TlvRange<Dhcpv4Tlv>;` `using Dhcpv6Options = TlvRange<Dhcpv6Tlv>;`

### Writing

`template<TlvDialect Dialect> class TlvWriter`

| Member | Signature | Meaning |
|---|---|---|
| construct | `explicit constexpr TlvWriter(std::span<std::byte> buffer)` | Buffer is caller-owned. |
| generic put | `bool put(Code code, std::span<std::byte const> value)` | `false` and sticky overflow when it would not fit. |
| convenience | `bool putEmpty(Code)`, `bool putByte(Code, std::uint8_t)`, `template<NetworkInteger Value> bool putBigEndian(Code, Value)` (called as `putBigEndian<std::uint32_t>(...)`) | |
| enum codes | the same four, constrained by `std::is_scoped_enum_v<Enum> && std::same_as<std::underlying_type_t<Enum>, Code>` | A protocol's option-code enum goes straight in, without `std::to_underlying` at the call site — and a `DHCPOptions` handed to a `Dhcpv6OptionWriter` is ill-formed rather than silently widened. |
| terminate | `bool finish()` | Appends the DHCPv4 End option; a no-op for dialects without one. Returns `ok()`. |
| query | `[[nodiscard]] bool ok() const`, `[[nodiscard]] std::size_t size() const`, `[[nodiscard]] std::span<std::byte const> written() const` | |

Aliases: `using Dhcpv4OptionWriter = TlvWriter<Dhcpv4Tlv>;`
`using Dhcpv6OptionWriter = TlvWriter<Dhcpv6Tlv>;`

## How to use it

Reading, from `DhcpMessage.hpp`:

```cpp
for(auto const opt : Dhcpv4Options{buffer}) {
    switch(static_cast<DHCPOptions>(opt.code)) {
    case DHCPOptions::MessageType: /* ... opt.value ... */ break;
    case DHCPOptions::SubnetMask:  /* ... */ break;
    default: break;
    }
}
```

and from `Dhcpv6Server.hpp`, where the four-byte message header is skipped first:

```cpp
for(auto const opt : Dhcpv6Options{in.subspan(4)}) { /* ... */ }
```

Writing, from `DhcpServer.hpp` — note that individual `put` results are ignored and the
final `options.size()` is what bounds the emitted payload:

```cpp
Dhcpv4OptionWriter options{std::span<std::byte>{r}.subspan(OffOptions)};
auto const putIp = [&](DHCPOptions code, Ipv4Address ip) {
    options.put(std::to_underlying(code), ip.octets);
};

options.putByte(std::to_underlying(DHCPOptions::MessageType), std::to_underlying(type));
putIp(DHCPOptions::ServerIdentifier, drv.host.ip);
if(type != DHCPMessageType::Nak) {
    options.putBigEndian<std::uint32_t>(std::to_underlying(DHCPOptions::IPAddressLeaseTime),
                                          static_cast<std::uint32_t>(cfg.leaseTime.count()));
    putIp(DHCPOptions::SubnetMask, drv.host.subnet);
    putIp(static_cast<DHCPOptions>(3) /*router*/, drv.host.ip);
    putIp(DHCPOptions::DNSNameServers, dns);
}
options.finish();

std::span<std::byte const> const payload{r.data(), OffOptions + options.size()};
```

## Invariants & gotchas

- `TlvOption::value` aliases the buffer the `TlvRange` was constructed over. It does not
  own anything, so the buffer must outlive every option derived from it, and options must
  not be stored across a call that reuses the receive buffer.
- Iteration silently stops on malformed input: an unknown-but-well-formed option is
  yielded, a truncated header or a length that runs past the end simply ends the range.
  There is no way to distinguish "clean end of options" from "the peer sent garbage". Any
  required option must therefore be tracked by the caller (as `DhcpMessage.hpp` does with
  its `typeMatches` flag).
- The iterator's constructor already parses the first option, so `begin()` performs work.
  It compares only against `std::default_sentinel_t`; two iterators are not comparable to
  each other, which is why range-`for` is the only supported traversal.
- `TlvWriter` overflow is sticky. `put` returns `false` and sets an internal flag; the
  intended usage is to ignore the individual results and check `ok()` (or the return of
  `finish()`) once at the end. `size()` and `written()` still reflect only the options that
  actually fit, so a truncated block is emitted rather than a corrupt one — but only if the
  caller bounds the payload by `size()`.
- `finish()` must be called for DHCPv4 to append the `End` (255) option; it is a no-op for
  DHCPv6 whose option block simply ends with the message.
- `TlvWriter` does not emit `Pad` options and never aligns; DHCPv4 clients that require
  padding must add it themselves.
- Nothing here allocates, and the range is a view — construction is `constexpr` and free.

## Known limitations

- **The header does not compile standalone.** It uses `std::optional`, `std::copy`,
  `std::copy_n` and `std::array` but includes only `Endian.hpp`, `<concepts>`, `<cstddef>`,
  `<cstdint>`, `<iterator>` and `<span>`. It works today purely because every real
  translation unit pulls `<optional>`, `<algorithm>` and `<array>` in first.
- `Dhcpv4Tlv::writeHeader` casts the length to `std::byte` without checking. A `put` of
  more than 255 bytes on the DHCPv4 dialect passes the buffer-space check and then writes a
  truncated length, producing a corrupt option block. DHCPv4's own 255-byte option limit is
  not enforced.
- The `TlvDialect` concept does not require `hasPadding`, `padCode` or `endCode`, yet
  `TlvRange::iterator::advance` and `TlvWriter::finish` both use `Dialect::hasPadding`. A
  dialect satisfying the concept without that member fails to instantiate.
- `TlvOption::copyTo` takes a fixed-extent `std::span<std::byte, N>`; there is no
  dynamic-extent overload.
- The iterator is tagged `std::input_iterator_tag` but the class comment describes a
  forward range; post-increment returns `void`, so it does not model
  `std::forward_iterator`.

## See also

- [Primitives.md](Primitives.md) — `loadBigEndian<std::uint16_t>` / `storeBigEndian<std::uint16_t>` / `loadBigEndian<std::uint32_t>` / `storeBigEndian<std::uint32_t>`, on which both dialects and all the accessors are built.
- [Addressing.md](Addressing.md) — `Ipv4Address::octets` is the usual `put` payload for address options.

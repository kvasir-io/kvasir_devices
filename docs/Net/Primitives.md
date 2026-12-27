# Endian.hpp + Checksum.hpp

## Purpose

These two headers hold the byte-level primitives every protocol layer builds on.

`Endian.hpp` provides network byte-order conversion and, more importantly, *unaligned*
big-endian load/store helpers. Frames live unaligned inside the W5500 receive buffer (and
inside pool packets whose window has been shifted by an arbitrary header length), so
multi-byte wire fields are never accessed by `reinterpret_cast`ing a packed struct onto the
buffer — that would be both an alignment fault and an endianness bug on the little-endian
Cortex-M33. Every multi-byte field goes through `loadBigEndian` / `storeBigEndian`.

`Checksum.hpp` implements the Internet one's-complement checksum shared by IPv4, ICMP,
ICMPv6, UDP and TCP, including the IPv4 and IPv6 pseudo-headers, so the checksum rules live
in one place instead of being re-derived per protocol.

## Key types / API

### Endian.hpp

| Function | Signature |
|---|---|
| host↔network | `template<std::unsigned_integral Value> constexpr Value hostToNetwork(Value) noexcept` |
| network↔host | `template<std::unsigned_integral Value> constexpr Value networkToHost(Value) noexcept` |
| load a field | `template<NetworkInteger Value> constexpr Value loadBigEndian(std::span<std::byte const> frame, std::size_t offset) noexcept` |
| store a field | `template<NetworkInteger Value> constexpr void storeBigEndian(std::span<std::byte> frame, std::size_t offset, Value) noexcept` |
| little-endian | `loadLittleEndian` / `storeLittleEndian`, same shape — used by the CYW43 bus protocol, whose headers are little-endian |

**The width is in the TYPE, never in the name.** `loadBigEndian<std::uint16_t>` and
`loadBigEndian<std::uint32_t>` are one overload set selected by the type asked for, and the
store is selected by the type passed — so a field cannot be read as one width and written as
another, and adding a 64-bit field later adds no new names. (These were once width-suffixed
— load_be16, store_be32 and so on; docs referring to those names are out of date.)

There is also a fixed-extent form taking the field itself rather than a frame and an offset,
so the width is checked at compile time rather than trusted from the caller's arithmetic.
Everything is `constexpr`: a header built at compile time costs nothing at run time.

`hostToNetwork` is `std::byteswap` under an
`if constexpr(std::endian::native == std::endian::little)`; the load/store helpers assemble
bytes explicitly and are therefore alignment- and endianness-independent by construction.

### Checksum.hpp

```cpp
struct Checksum {
    std::uint32_t acc{0};
    template<NetworkInteger Value>
        requires(sizeof(Value) == 2)
    void          addBigEndian(Value v);       // addBigEndian<std::uint16_t>(...)
    void          add(std::span<std::byte const> data);
    void          addIpv4(Ipv4Address a);
    std::uint16_t finish() const;
};
```

`add` sums 16-bit big-endian words; an odd trailing byte is padded in the low half with
zero. `finish` folds the carries and returns the one's complement. `addBigEndian` is
constrained to the 16-bit instantiation because the Internet checksum's summation domain
*is* 16-bit words (RFC 1071) — a 32-bit quantity is its two words added separately, as
`l4ChecksumV6` does with the payload length.

| Free function | Signature | Use |
|---|---|---|
| header checksum | `std::uint16_t ipChecksum(std::span<std::byte const> header)` | Over e.g. a 20-byte IPv4 header. Returns 0 when the span already contains a valid checksum field. |
| IPv4 transport | `std::uint16_t l4Checksum(Ipv4Address src, Ipv4Address dst, std::uint8_t proto, std::span<std::byte const> l4)` | Includes the IPv4 pseudo-header. `l4` is the full transport header + payload with its own checksum field already zeroed. |
| IPv6 transport | `std::uint16_t l4ChecksumV6(Ipv6Address src, Ipv6Address dst, std::uint8_t nextHeader, std::span<std::byte const> l4)` | RFC 8200 §8.1 pseudo-header: src(16) dst(16) upper-layer-length(32) zero(24) next-header(8). |
| family dispatcher | `std::uint16_t l4ChecksumIp(IpAddr src, IpAddr dst, std::uint8_t proto, std::span<std::byte const> l4)` | Dispatches on `src.isV4()`; used by the transport layer. |

## How to use it

Reading and writing wire fields — on the application side and in `W5500_raw.hpp` (driver
side):

```cpp
std::array<std::byte, 8> rep{};
Kvasir::Net::storeBigEndian<std::uint32_t>(rep, 0, udpSinkBytes);
Kvasir::Net::storeBigEndian<std::uint32_t>(rep, 4, udpSinkPkts);
udpSink.sendTo(d->from, rep, udpNow);
```

```cpp
std::uint16_t const fsr = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 0);   // W5500 Sn_TX_FSR
txWr                   = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 4);   // Sn_TX_WR
```

The canonical checksum sequence, from `UdpSocket::sendTo` — zero the field, compute over
the whole L4 datagram with the pseudo-header, then store the result:

```cpp
storeBigEndian<std::uint16_t>(p, 0, localPort);
storeBigEndian<std::uint16_t>(p, 2, to.port);
storeBigEndian<std::uint16_t>(p, 4, total);
storeBigEndian<std::uint16_t>(p, 6, 0);        // must be zero while computing
std::uint16_t cs = l4ChecksumIp(host->sourceFor(to.ip),
                                  to.ip,
                                  std::to_underlying(IpProto::Udp),
                                  pkt.data());
if(cs == 0) { cs = 0xffff; }                // 0 means "no checksum" on the wire
storeBigEndian<std::uint16_t>(p, 6, cs);
```

## Invariants & gotchas

- Never `reinterpret_cast` a struct onto a frame. This is the rule the whole header exists
  to enforce: wire buffers are unaligned and big-endian, the MCU is neither.
- The checksum field must be zeroed *before* computing the checksum over a span that
  includes it, and only written afterwards.
- For UDP a computed checksum of `0x0000` must be transmitted as `0xffff`, because `0` on
  the wire means "no checksum". `Checksum` itself does not do this — the call site must.
  (For TCP, `0` is a legitimate checksum and must not be remapped.)
- Verifying a received header is done by summing the span *including* its checksum field:
  `ipChecksum(header) == 0` means valid.
- `Checksum::add` treats an odd trailing byte as the high half of a 16-bit word (padded with
  zero), which is the standard behaviour; do not pre-pad the buffer yourself.
- `Checksum` accumulates into a `std::uint32_t` and only folds in `finish()`. That is safe
  for any realistic frame (overflow would need on the order of 128 KB of input) but the
  accumulator is not fold-safe if you keep adding indefinitely.
- `l4ChecksumIp` selects the family from `src` alone. `src` and `dst` must be the same
  family; a mismatch is not detected and silently produces a wrong checksum.
- `hostToNetwork`/`networkToHost` operate on values already in registers; they are *not*
  interchangeable with `loadBigEndian`/`storeBigEndian`, which operate on
  possibly-unaligned memory. Use the latter for anything touching a frame.
- `std::byteswap` is a C++23 facility; these headers assume a C++23-or-later toolchain.

## Known limitations

- The load/store helpers are byte-at-a-time and rely on the optimiser to fuse them into a
  `rev`/`ldr` pair. There are no 64-bit variants — `NetworkInteger` admits only 16- and
  32-bit unsigned types.
- `Checksum` has no incremental-update operation (RFC 1624), so a header field change
  requires recomputing the checksum over the whole span.
- `Checksum::addIpv4` exists for `Ipv4Address` but there is no matching `add` over the address bytes; the IPv6
  path goes through `add(std::span{addr.bytes})`.
- `l4Checksum` and `l4ChecksumV6` cast `l4.size()` to `std::uint16_t` for the
  pseudo-header length, so a datagram larger than 65535 bytes would be mis-summed. The MTU
  makes this unreachable in practice.

## See also

- [Addressing.md](Addressing.md) — `Ipv4Address`, `Ipv6Address` and `IpAddr`, the checksum functions' address parameters.
- [Tlv.md](Tlv.md) — the option codec is built entirely on `loadBigEndian` / `storeBigEndian`.
- [Packet.md](Packet.md) — the unaligned buffers these helpers exist to read and write safely.

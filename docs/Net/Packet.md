# Packet.hpp

## Purpose

`Packet.hpp` provides the zero-copy buffer substrate for the whole stack. A
`PacketPool<Traits>` owns a fixed array of frame-sized slots; a `Packet<Traits>` is a
move-only RAII handle to exactly one slot. Ownership moves and is never shared, so there
is no reference counting, no dynamic allocation, and no ambiguity about who frees a
buffer — letting a `Packet` go out of scope returns its slot to the pool.

The design point is the *window*: a `Packet` describes the range `[offset, offset+len)`
inside its slot, and the space in front of the window (the headroom) lets each layer
prepend its header in place — UDP, then IP, then Ethernet, then the link driver. An
application payload is therefore written once and never copied on its way to the wire.
On receive the driver reads bus data straight into a slot and the stack narrows the
window down to the payload, so the application reads the bytes DMA wrote. A received
packet can be sent straight back: the stripped headers are exactly the headroom the
reply's headers need.

## Key types / API

`template<NetTraitsLike Traits = DefaultNetTraits> class [[nodiscard]] Packet`

| Operation | Signature | Meaning |
|---|---|---|
| construct empty | `Packet()` | Falsy, owns nothing. |
| move | `Packet(Packet&&) noexcept`, `operator=(Packet&&) noexcept` | Copy construction and copy assignment are `= delete`d. |
| release | `void reset()` | Returns the slot to the pool; also run by the destructor. |
| validity | `explicit operator bool() const` | True while a slot is owned. |
| payload | `std::span<std::byte> data()` / `std::span<std::byte const> data() const` | The current window; empty span when the packet is empty. |
| sizes | `std::size_t size() const`, `headroom() const`, `tailroom() const` | `headroom()` is the current offset, `tailroom()` is this slot's size `- offset - len`. |
| grow front | `[[nodiscard]] bool prepend(std::size_t n)` | Fails if the packet is empty or `n > headroom()`. |
| shrink front | `void remove_prefix(std::size_t n)` | `n` is clamped to `size()`. |
| shrink back | `void shrink(std::size_t n)` | Keeps the first `n` bytes; a no-op when `n >= size()`. |
| grow back | `[[nodiscard]] bool append(std::size_t n)` | Fails if the packet is empty or `n > tailroom()`. |
| raw slot | `std::span<std::byte> storage()` | The entire slot, for drivers that DMA into it. |
| place window | `void view(std::size_t offset, std::size_t len)` | Absolute placement inside the slot; both values are clamped to this slot's size. |

`template<NetTraitsLike Traits = DefaultNetTraits> class PacketPool`

| Member | Signature | Meaning |
|---|---|---|
| `slotSize` | `static constexpr std::size_t slotSize` | The largest slot the pool hands out: `largeSlotSize` (`packetHeadroom` + the larger of `ethMtu` and `reassemblyBytes`) when there are large slots, else `smallSlotSize` (`packetHeadroom + ethMtu`); `tinySlotSize` is `packetHeadroom + packetTinyBytes`. A `static_assert` keeps it at most 65535 bytes and the slot count at most 65535: a `Packet` holds its slot index, offset and length in 16 bits. |
| allocate | `[[nodiscard]] Packet<Traits> allocate(std::size_t size, std::size_t headroom = Traits::packetHeadroom)` | Returns an empty `Packet` when the pool is exhausted or `headroom + size` exceeds the largest slot. |
| capacity probe | `[[nodiscard]] std::size_t available() const` | Free slot count. |

`PacketPool` is non-copyable and non-assignable. Slots are `alignas(4)`.

## How to use it

The transmit path on the application side — acquire a packet, write the payload once, hand
ownership to the socket:

```cpp
auto pkt = udpSrc.allocate(kUdpDatagram);         // pool packet with header headroom
if(!pkt) { break; }                              // pool drained - resume next poll
Kvasir::Net::storeBigEndian<std::uint32_t>(pkt.data().data(), udpSrcSeq);
if(!udpSrc.sendTo(udpSrcPeer, std::move(pkt), udpNow)) {
    break;                                       // staging full - resume next poll
}
```

The receive path from `Cyw43Raw::pumpRx` — allocate a slot with a bus-header reservation,
let the link layer fill it, then narrow the window down to the Ethernet frame:

```cpp
Kvasir::Net::Packet<Traits> pkt
  = host.pool != nullptr
    ? host.pool->allocate(Kvasir::Net::PacketPool<Traits>::slotSize - rxBusOffset, rxBusOffset)
    : Kvasir::Net::Packet<Traits>{};
...
auto const off = static_cast<std::size_t>(
  rx.payload.data() - reinterpret_cast<std::uint8_t*>(pkt.data().data()));
pkt.remove_prefix(off);
pkt.shrink(rx.payload.size());
stack.onFrame(std::move(pkt), Clock::now());
```

And the in-place header prepend, from `Ipv6Layer::send`:

```cpp
constexpr std::size_t hdr = EthHeader::Size + Ipv6Header::Size;
if(l4len > mtu || !pkt.prepend(hdr)) {
    Packet<Traits> const local{std::move(pkt)};   // keep alive across the copying send
    return send(dst, nextHeader, local.data(), now);
}
std::byte* p = pkt.data().data();
EthHeader::write(p, dmac, host().mac, EtherType::Ipv6);
Ipv6Header::write(p + EthHeader::Size, /* ... */);
```

## Invariants & gotchas

- `Packet` is move-only. There is no shared ownership and no way to duplicate a handle;
  every slot has exactly one owner at any moment.
- Headroom must be reserved *at allocation time*. `prepend(n)` only succeeds while
  `n <= headroom()`, and each successful prepend permanently consumes headroom. Layers
  that prepend must therefore be called outermost-last (UDP, then IP, then Ethernet, then
  link).
- Dropping a `Packet` returns its slot to the pool. An empty pool is not an error
  condition: `allocate` returns a falsy `Packet` and every caller treats that exactly like
  a full TX queue — "not sent, retry". Never assert on it.
- An exhausted pool is the stack's backpressure mechanism. Holding packets longer than
  necessary (for example parking received datagrams in application state) starves the
  receive path.
- The receive queues the application empties never take the last
  `PacketPool::receiveReserve` (2) frame slots - one for the next frame a driver reads,
  one for the answer built to it. Those queues are sized for bursts and windows, not by
  the pool (every shipped profile's could hold several times its pool), and with no
  packet the stack answers nothing: no ARP reply, no acknowledgement, no DHCP renewal.
  `leavesReserve(size, taken)` is the rule: a packet already out of the pool (a frame
  kept) may leave exactly the reserve, one still to be taken must leave it after - unless
  it comes from a tiny slot, which leaves the frame slots alone. UDP queues
  (`UdpDemux::makeRoom`, `udp_evicted`, `udp_dropped_pool_reserve`) are held to it.
  TCP's kept segments (`tryKeepSegment`, `tcp_rx_copied_pool_reserve`) leave what
  out-of-order parking leaves (`TcpOutOfOrder::oooPoolReserve`, 6): a queued datagram
  gives way to another, a kept segment to nothing, and copied it costs nothing. Kept
  down to the reserve itself, connections nobody read had every datagram dropped there,
  a DHCP server's ACK with them; down to one slot above it, the ACK was given up for the
  next datagram to arrive.
- `PacketPool` must outlive every `Packet` handed out from it: a `Packet` stores a raw
  `PacketPool*`. The pool is a member of `NetStack`, which drivers own for the program's
  duration; do not create pools on the stack frame.
- Single-context use only, on the main poll loop. Neither `Packet` nor `PacketPool` is
  interrupt-safe or thread-safe — the free list is a plain LIFO array with a non-atomic
  count.
- `allocate` does not clear the slot. A newly allocated packet's bytes are whatever the
  previous user left; write every byte you intend to transmit.
- Built with AddressSanitizer (`__SANITIZE_ADDRESS__`), every slot carries a guard tail of
  at least one 8-byte granule behind its bytes (the slot class aligned to 8), poisoned for
  good, and a slot on the free list is poisoned whole until `allocate` takes it again: a
  write past a slot's size or a use of a packet's bytes after its release is reported where
  it happens (`test/net/test_packet_pool.cpp`, its mutants the overrun of an unchecked
  `append` among them). Without AddressSanitizer the slots are laid out as before.
- `prepend` and `append` are `[[nodiscard]]`. Ignoring the result silently produces a
  malformed frame, so always branch on it.
- `Packet<Traits>` with different `Traits` are unrelated types. Bare `Packet` means
  `Packet<DefaultNetTraits>` and will not bind to a custom-traits pool.

## Known limitations

- `view(offset, len)` clamps its arguments to the slot but performs no consistency check
  against the previous window; it is an unchecked escape hatch intended for drivers only.
- `PacketPool::release` does not validate the slot index or detect a double release. This
  cannot happen through the public API — `reset()` nulls the pool pointer first — but a
  hand-constructed `Packet` would corrupt the free list.
- `remove_prefix` clamps `n` to `len_` only; it never inspects ownership, so calling it on
  an empty packet is a harmless no-op rather than an error.

## See also

- [NetTraits.md](NetTraits.md) — supplies `packetPoolSize`, `packetHeadroom` and `ethMtu`.
- [Host.md](Host.md) — `HostContext::pool` and the `PacketSink` that consumes packets.
- [TxStagingRing.md](TxStagingRing.md) — where a driver parks owned packets until the bus drains them.
- [Handles.md](Handles.md) — `UdpSocket::acquire` / `sendTo` expose the packet API to applications.

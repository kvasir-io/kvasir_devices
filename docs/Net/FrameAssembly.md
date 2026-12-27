# FrameWriter.hpp + FrameBuilder.hpp

## Purpose

The two pieces every outgoing frame in the stack is built through. They exist to remove the
same two habits from the send paths: raw pointer arithmetic, and a kilobyte and a half of
stack per call.

`FrameBuilder` answers *where the frame lives* — a pool packet rather than a local array.
`FrameWriter` answers *how it is filled* — a cursor that cannot be written past.

## Key types / API

### FrameWriter

A cursor over a caller-owned span. Header writers take `remaining()` and return what follows
their own field; the length falls out of the cursor instead of being pointer arithmetic.

| Member | Meaning |
|---|---|
| `std::span<std::byte> remaining()` | what is still free |
| `void take(std::span<std::byte> rest)` | accept a header writer's return value as the new cursor |
| `void write(std::span<std::byte const>)` | copy bytes in; anything that does not fit is dropped and recorded |
| `std::span<std::byte> carve(std::size_t)` | room for a field the caller fills itself, e.g. a checksum slot |
| `std::size_t written()` | how many bytes have been used |
| `std::span<std::byte> bytes()` | everything written so far, for a checksum over the finished frame |
| `bool overflowed()` | whether anything was dropped |

### FrameBuilder&lt;Traits&gt;

Takes a packet from the pool and hands out its storage.

| Member | Meaning |
|---|---|
| `explicit operator bool()` | false when the pool is empty — treat exactly like a full transmit queue |
| `std::span<std::byte> bytes()` | the packet's storage |
| `std::size_t capacity()` | how much there is |
| `bool send(std::size_t written)` | hand the packet to the driver |
| `Packet<Traits> take(std::size_t written)` | take ownership instead, for a caller that will send it later |

## How to use it

```cpp
FrameBuilder<Traits> frame{host()};
if(!frame) { return false; }            // pool empty: same as a full queue

FrameWriter writer{frame.bytes()};
writer.advanceTo(EthHeader::write(writer.remaining(), ...));
writer.advanceTo(Ipv4Header::write(writer.remaining(), ...));
writer.write(payload);
if(writer.overflowed()) { return false; }
return frame.send(writer.written());
```

## Invariants & gotchas

- **Writing past the end is impossible rather than merely unlikely.** `write` copies what fits
  and records the shortfall; the caller checks `overflowed()` once at the end instead of
  bounding every field. A write that *exactly* fills the buffer is not an overflow, and once
  the flag is set it stays set — a later write that happens to fit must not clear it.
- An empty `FrameBuilder` is backpressure, not an error. The caller retries on the next
  service pass, exactly as it would for a full staging ring.
- `carve()` clamps an oversized request rather than returning a span longer than the buffer
  it points into.

## Known limitations

- `FrameWriter` does not know what a header *is*; it counts bytes. Field layout lives in the
  per-protocol header writers.
- There is no scatter-gather: a frame is one contiguous packet.

## See also

- [Packet](Packet.md) — the pool `FrameBuilder` draws from
- [ZeroCopy](ZeroCopy.md) — the receive-side counterpart
- `test/net/test_constexpr.cpp` — `FrameWriter` is fully `constexpr` and is tested at compile time

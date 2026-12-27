# ByteRing.hpp

## Purpose

`ByteRing<N>` is a fixed-capacity byte FIFO with random-access peek. It backs the TCP send
and receive streams. The existing `Kvasir::Atomic::Queue` was not usable here because it
only exposes a single-element `front()`, which is not enough to build a segment from — or
to retransmit one — without popping the data first. TCP must be able to read a window of
unacknowledged bytes at an arbitrary offset and only consume them once the peer
acknowledges, which is exactly what `peek(off, out)` plus `consume(n)` provides.

## Key types / API

```cpp
template<std::size_t N>
struct ByteRing {
    std::array<std::byte, N> buf{};
    std::size_t              head{0};    // logical offset 0 (front / oldest byte)
    std::size_t              count{0};
};
```

| Member | Signature | Meaning |
|---|---|---|
| occupancy | `std::size_t size() const` | Bytes currently stored. |
| capacity | `static constexpr std::size_t capacity()` | `N`. |
| room | `std::size_t free_space() const` | `N - count`. |
| predicates | `bool empty() const`, `bool full() const` | |
| reset | `void clear()` | O(1): resets `head` and `count`, leaves `buf` untouched. |
| append | `std::size_t push_back(std::span<std::byte const> d)` | Returns bytes actually stored, clamped to `free_space()`. |
| random-access read | `std::size_t peek(std::size_t off, std::span<std::byte> out) const` | Copies up to `out.size()` bytes starting at logical offset `off` (0 == front) **without** removing them. Returns 0 when `off >= count`. |
| drop | `void consume(std::size_t n)` | Removes `n` bytes from the front; `n` is clamped to `count`. |

The members are public and `TcpConnection` manipulates them directly — this is a plain
aggregate, not an encapsulated container.

## How to use it

`TcpConnection` (`Tcp.hpp`) holds one ring per direction, sized from the traits:

```cpp
ByteRing<TxN> tx{};   // front byte has seq == sndUna
ByteRing<RxN> rx{};   // in-order received data for the app
```

The application-facing operations are thin wrappers:

```cpp
std::size_t available() const { return rx.size(); }
std::size_t writable()  const { return tx.free_space(); }

std::size_t send(std::span<std::byte const> data) { /* state checks */ return tx.push_back(data); }

std::span<std::byte> receive(std::span<std::byte> buffer) {
    std::size_t const n = std::min(buffer.size(), rx.size());
    rx.peek(0, buffer.subspan(0, n));
    rx.consume(n);
    /* ... */
}
```

The transmit engine builds a segment from the *unsent* part of the ring without disturbing
the in-flight bytes, and only consumes on ACK:

```cpp
std::uint32_t dataInFlight = std::min<std::uint32_t>(inFlight, c.tx.size());
std::size_t   unsent         = c.tx.size() - dataInFlight;
...
c.tx.peek(dataInFlight, std::span<std::byte>{tmp.data(), seglen});   // build segment
...
c.tx.consume(dataAcked);                                             // on ACK
```

Retransmission is the same call with offset 0: `c.tx.peek(0, ...)`.

## Invariants & gotchas

- `head` is the *logical* front, and `peek`'s `off` is measured from it, not from the start
  of `buf`. Offset 0 is always the oldest unconsumed byte — for the TX ring that is the byte
  whose sequence number is `sndUna`. That correspondence is the invariant the whole TCP
  transmit path is built on: never `consume()` bytes that have not been acknowledged.
- `push_back` is a partial write. It stores as much as fits and returns the count; the
  caller must handle a short write (`TcpStream::send` propagates it upward).
- `peek` does not remove anything. Forgetting the matching `consume` leaks window space and
  stalls the connection.
- `clear()` deliberately does not touch `buf`. `TcpConnection::resetState` relies on this:
  it is called every poll for each Closed and unused slot, and re-value-initialising the
  rings would zero kilobytes of memory on every tick.
- Single-producer / single-consumer is assumed, and in practice all mutation happens on the
  poll loop. There is no atomicity, no memory ordering, and nothing here is interrupt-safe.
- `N` is a compile-time constant and there is no dynamic growth. A full ring is normal
  operation, not an error.

## Known limitations

- `push_back` and `peek` compute `% N` per byte. `N` is not required to be a power of two
  (`tcpRxBytes`/`tcpTxBytes` default to 8192, which is), so on a Cortex-M33 without a
  hardware divider this can degenerate into a division per byte instead of two `memcpy`
  runs around the wrap point.
- `buf` is `{}`-initialised, so every ring costs a zeroing pass at construction. With the
  default traits (20 connections × 8 KiB × 2) that is a non-trivial amount of startup work
  and of `.bss`.
- All members are public with no invariant enforcement: nothing prevents a caller from
  writing `head` or `count` directly into an inconsistent state.
- `N == 0` produces a division by zero in `push_back`/`peek`; there is no `static_assert`.
- There is no zero-copy interface — no way to obtain the contiguous writable region and fill
  it in place — so every byte in and out of a TCP stream is copied at least once.

## See also

- [Handles.md](Handles.md) — `TcpStream::send` / `receive` / `available` / `writable` are the public face of these rings.
- [NetTraits.md](NetTraits.md) — `tcpRxBytes` and `tcpTxBytes` choose `N`.
- [Packet.md](Packet.md) — the zero-copy path used for UDP, in contrast to the copying TCP streams.

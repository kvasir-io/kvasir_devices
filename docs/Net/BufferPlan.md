# Buffer configuration and sharing — a plan

The stack currently uses **448.6 KiB of RAM on a 520 KiB chip** (94% of BSS, ~30 KiB
headroom). Almost all of it is buffers, almost all of those are reserved for a
worst case that never happens at the same time, and the knobs that control them
are fifty loose constants in one flat struct.

This document is a plan for fixing both halves: how buffer sizes are
*configured*, and how the buffers themselves are *shared*.

**Status: implemented.** A1-A5 and B1-B4 are all in the tree and running on
hardware. The measured result is at the end of this document, along with the
three bugs the work introduced and what caught each one.

## Where the memory actually goes

Measured with `nm --size-sort` on the release build, modelled from the traits:

| Component | KiB | % | Shape |
|---|---:|---:|---|
| TCP send/receive rings | 320.0 | 74% | 20 connections × (8 KiB rx + 8 KiB tx) |
| Packet pool | 83.0 | 19% | 32 slots × 2656 B |
| Neighbour pending frames | 12.0 | 3% | 2 resolvers × 4 × ethMtu, **copies** |
| Out-of-order blocks | 11.5 | 3% | 8 × MSS, already pooled |
| Reassembly buffers | 5.0 | 1% | one for IPv4, one for IPv6 |
| TCP per-connection state | 2.3 | 1% | sequence numbers, timers, cwnd |
| **Total modelled** | **433.9** | | linker reports `main::eth` = 448.6 KiB |

Three observations drive everything below.

**The TCP rings are 74% of the stack and are the least used.** Every one of the
20 connections permanently owns 16 KiB whether it is streaming, idle, or has
never been used. The soak measurements show the real workload is mostly short
request/response exchanges: 240 connections came and went in eight minutes
while bulk data flowed on one or two.

**The packet pool pays for reassembly on every slot.** `SlotSize` is
`headroom + max(ethMtu, ipReassemblyBytes)` = 2656 B, because a reassembled
datagram is delivered in a pool packet. So all 32 slots carry 1024 B they will
essentially never use — **32 KiB wasted** to accommodate a case that is rare and
already has its own dedicated buffer.

**Neighbour pending frames are copies.** `NeighborCache::Pending` holds a full
`std::array<std::byte, ethMtu>` per parked frame. The packet pool exists exactly
to avoid this.

There is also a fourth, invisible consumer: roughly a dozen functions build
frames in a stack-local `std::array<std::byte, ethMtu>`. The stack protector
reserves 25.3 KiB, and nested send paths (TCP emit → IPv4 send → ARP resolve)
stack several of them.

## What is wrong with the configuration today

`DefaultNetTraits` is one flat struct of ~50 constants. It works, but:

- **Sizing, timing and policy are mixed together.** `tcpRxBytes` sits next to
  `tcpRtoMin` next to `neighborUnsolicitedMayCreate`. Nothing signals which
  knobs cost RAM.
- **There is no memory accounting.** You cannot ask "what will this cost?"
  without building and running `nm`. That is how a 448 KiB footprint crept up
  unnoticed.
- **Inconsistent combinations compile happily.** Two real bugs this session were
  exactly that: `PacketPool::SlotSize` disagreeing with `ipReassemblyBytes`
  silently dropped every reassembled datagram, and `udpSockets = 8` being one
  short meant PTP silently never opened its ports.
- **Every application starts from a 20-connection default** that suits neither a
  sensor sending one datagram a minute nor a server streaming to two clients.

---

# Part A — configuring buffers

Four ideas, intended to be adopted together but each independently useful.

## A1. Group the knobs into purposeful structs

Replace the flat list with small aggregates, configured with designated
initialisers. The grouping itself documents what costs memory.

```cpp
struct TcpSizing {
    std::size_t connections   = 8;
    std::size_t rxBytes      = 4096;
    std::size_t txBytes      = 4096;
    std::size_t listeners     = 4;
    std::size_t oooBlocks    = 8;
};

struct PacketSizing {
    std::size_t count            = 24;
    std::size_t frameBytes      = 1536;
    std::size_t headroom         = 96;    // see A4: should be derived
    std::size_t reassemblyBytes = 2560;
    std::size_t reassemblyContexts = 2;
};

struct MyTraits : Kvasir::Net::DefaultNetTraits {
    static constexpr TcpSizing    tcp{ .connections = 4, .rxBytes = 16384 };
    static constexpr PacketSizing packets{ .count = 16 };
};
```

Timing and policy knobs stay where they are; only the ones that allocate move.
The flat names go in the same change, and every Traits that sets one moves with
it (no forwarding names).

## A2. A compile-time footprint report

The feature that would have prevented this situation. A `constexpr` function
that returns the breakdown, usable in three ways:

```cpp
constexpr auto fp = Kvasir::Net::footprint<MyTraits>();

static_assert(fp.total <= 200 * 1024, "network buffers exceed the budget");

// and at boot, for the log:
UC_LOG_D("net buffers: {} KiB total, {} tcp, {} pool", fp.total/1024, ...);
```

```cpp
struct Footprint {
    std::size_t tcpRings, packetPool, ooo, neighbour, reassembly, misc;
    std::size_t total;
};
```

A build that asks for more than the chip has should fail at `static_assert`
with a number, not at link time with `region RAM overflowed`.

## A3. Consistency checks as static assertions

Turn every silent misconfiguration found this session into a compile error, in
one place, with a message that says what to do:

| Check | Bug it would have caught |
|---|---|
| `pool.slotSize() >= reassemblyBytes + headroom` | reassembled datagrams silently dropped |
| `udpSockets >= required_sockets<Config>()` | PTP silently never opened |
| `tcp.rxBytes >= mss` | a window below one segment cannot make progress |
| `packets.count >= tx_staging_depth + 2` | staging ring can starve the receive path |
| `headroom >= Driver::txHeadroom + max_header` | the "fits exactly" comment in Cyw43 |

`required_sockets<Config>()` counts the services the config enables (DHCPv4,
DHCPv6, DNS, SNTP, PTP×2) so the "one short" failure becomes impossible.

## A4. Derive what can be derived

Several knobs are really consequences of others and should not be typed by hand:

- `tcpMss` from `ipMtu` minus header sizes.
- `packetHeadroom` from the driver's declared `txHeadroom` plus the largest
  header combination. The current 96 was hand-computed with a comment saying it
  "fits exactly" — precisely the kind of constant that breaks silently when a
  header grows.
- `SlotSize` from the frame size alone once A/B2 separates reassembly out.

## A5. Profiles

Most applications want one of four shapes. Ship them, keep them overridable:

```cpp
using Traits = Kvasir::Net::Profile::Sensor;      // UDP only, 2 KiB total TCP
using Traits = Kvasir::Net::Profile::Server;      // many short connections, small rings
using Traits = Kvasir::Net::Profile::Streaming;   // 2-4 connections, large rings
using Traits = Kvasir::Net::Profile::Minimal;     // one connection, smallest workable
```

Each is a struct with the A1 aggregates filled in, so
`struct MyTraits : Kvasir::Net::Profile::Server { static constexpr auto tcp = ...; }`
still works.

---

# Part B — sharing buffers

Ordered by payoff per unit of risk. B1–B3 are contained changes with immediate
wins; B4 is the big one.

## B1. Stop making every pool slot carry the reassembly size — **saves 32 KiB**

*Risk: low. Effort: small.*

Reassembly already has its own dedicated buffer; the pool slot only has to be
large because the finished datagram is **copied into a pool packet for
delivery**. Two ways out:

- **Two-class pool.** Most slots at `headroom + ethMtu` (1632 B), plus
  `ipReassemblyContexts` large ones at `headroom + ipReassemblyBytes`. Allocation
  takes a size and picks a class.
- **Deliver from the reassembly buffer directly.** Hand the upper layer a span
  borrowed from the reassembly context, valid until the next poll. Zero copy and
  zero extra memory, at the cost of a lifetime rule that has to be documented
  and enforced.

The two-class pool is the safer first step; it also generalises to "small
packets for ACKs" later.

## B2. Park frames as pool packets, not copies — **saves ~12 KiB**

*Risk: low. Effort: small.*

`NeighborCache::Pending` holds `std::array<std::byte, ethMtu>` per entry. It
should hold a `Packet<Traits>` handle, exactly as `TxStagingRing` already does.
Frames waiting on ARP then come out of the shared pool, and the number that can
be parked becomes elastic instead of a fixed 4 per resolver.

Bonus: this removes a full-frame `memcpy` from every ARP-pending send.

## B3. Build frames in pool packets, not on the stack — **saves stack, removes copies**

*Risk: low-medium. Effort: medium (about a dozen call sites).*

Roughly twelve functions do:

```cpp
std::array<std::byte, Traits::ethMtu> frame{};   // 1.5 KiB of stack
... build headers and payload ...
host().sendFrame(std::span{frame.data(), len});  // then copied again
```

A zero-copy path already exists (`Packet` with headroom) and is used for TCP
data and CYW43 transmit. Extending it to ICMP, ARP, NDP, DHCP and the
advertisers removes both the stack cost and a copy per packet. The 25.3 KiB
stack reservation should fall substantially.

Do this *after* B1, because it increases pool pressure and B1 is what creates
the room.

## B4. Share the TCP ring memory — **the 320 KiB question**

*Risk: medium-high. Effort: large. Payoff: 3–4× reduction, or 4× larger windows
for the same memory.*

Today each connection owns a contiguous 8 KiB rx ring and 8 KiB tx ring for its
whole life. The proposal: a slab of fixed-size blocks that connections acquire
and release on demand.

```cpp
// e.g. 96 KiB of 1 KiB blocks, shared by all connections
BufferArena<BlockBytes = 1024, Blocks = 96> arena;
```

`ByteRing` becomes a **segmented ring** — a short list of block indices plus
head/tail offsets — instead of a contiguous array.

**Why this is attractive beyond the raw saving:** it inverts the current
trade-off. Today, supporting 20 connections forces every connection down to
8 KiB. With an arena, 20 mostly-idle connections cost almost nothing, and a
single bulk transfer can hold 32 KiB — which is *better* than today for the case
that actually needs it, at a third of the memory.

**The risks, honestly:**

- **Allocation failure mid-stream.** Mitigated by reserving one block per
  established connection so every connection can always make progress, and by
  treating exhaustion as backpressure — advertise a smaller window, or zero.
  This is now safe to do: the persist-timer work means a zero window no longer
  deadlocks or aborts a connection.
- **Fragmentation.** Fixed-size blocks avoid external fragmentation entirely;
  the cost is internal waste of up to one block per ring.
- **Complexity in the hottest code.** `ByteRing::push_back`/`peek`/`consume`
  become loops over blocks. This is the part that needs careful unit tests —
  and the existing ring already has them.
- **Non-contiguous peek.** `sendData` peeks a segment to build a frame;
  spanning a block boundary needs either a copy into the frame (which already
  happens) or a scatter-gather emit. The copy already exists, so this is
  cheaper than it looks.

**Suggested first step:** implement `BufferArena` and segmented `ByteRing`
behind the existing interface, with a traits flag to choose between
`ByteRing` (today) and `ArenaRing` (new). Ship both, default to the
old one, switch after the scenario suite and soak pass on the new one.

## B5. Per-role ring sizing

*Risk: low. Effort: small. Only worthwhile without B4.*

A sink connection needs a large rx ring and almost no tx; a source is the
opposite. Today both get 8 KiB of each. Let a listener declare its shape:

```cpp
eth.tcpListen(kSinkPort,   {.rx = 16_KiB, .tx = 512});
eth.tcpListen(kSourcePort, {.rx = 512,    .tx = 16_KiB});
```

With B4 this falls out for free, which is an argument for going straight to B4.

## B6. Pool the reassembly contexts across families

*Risk: low. Effort: small. Also fixes a denial of service.*

Today: `ipReassemblyContexts` (4) contexts per family, each family its own
array; when all of a family's are busy a new datagram evicts the oldest
(documented in [Readiness](Readiness.md#what-is-not-there)). Replacing the two
arrays with one shared array of contexts, tagged by family, would let the
family that needs them use them all, and an attacker would have to occupy every
context of both.

---

# Suggested sequencing

| Phase | Contents | Expected RAM | Risk |
|---|---|---:|---|
| 0 | Measure: add `footprint<Traits>()` (A2) and log it at boot | — | none |
| 1 | A1 grouping + A3 assertions + A4 derivation | — | low |
| 2 | B1 two-class pool + B2 pooled pending frames | **−44 KiB** | low |
| 3 | B3 build frames in pool packets | −stack, −copies | low-med |
| 4 | B6 shared reassembly contexts | ±0, fixes a DoS | low |
| 5 | A5 profiles | — | none |
| 6 | B4 arena + segmented rings, behind a traits flag | **−200 KiB** or 4× windows | med-high |

Phases 0–2 are worth doing on their own: they pay for themselves in a day and
make the footprint visible so it stops drifting.

## How each phase gets verified

The test infrastructure to prove these already exists, which is the main reason
to attempt B4 at all:

- **`footprint<Traits>()` vs `nm`** — the model in this document is within 3% of
  the linker; phase 0 should make that check automatic.
- **`net_scenarios.py`** — `pool-saturation`, `mixed-load` and `slow-reader` are
  precisely the workloads a shared arena can break. `slow-reader` in particular
  exercises the backpressure path that B4 depends on.
- **`net_rawtest.py -t initial-window`** — measures the real congestion window
  from outside; would catch a segmented ring quietly changing send behaviour.
- **`test_tcp_transfer.cpp`** — the ring is the component under test in half of
  these already.
- **The 8-minute soak** — an arena's failure mode is gradual (fragmentation,
  leaks), which is exactly what drift measurement catches.

## What this does not address

- The stack is 320 KiB of TCP rings because it supports 20 simultaneous
  connections. If an application genuinely needs 20 *active* streams, no amount
  of sharing helps; it needs more RAM.
- The 220 KiB CYW43 firmware blob is in flash, not RAM, and is not affected.
- Sharing does not make the stack faster. B2 and B3 remove copies, but B4 is
  neutral at best on CPU and slightly worse on the hot path.

---

# What was built, and what it cost

## Result

| Configuration | `main::eth` |
|---|---:|
| Before | 448.6 KiB |
| After A1-A5 + B1-B3 (same sizing) | 410.1 KiB |
| After B4 (shared arena, same 20 connections and 8 KiB windows) | **188.0 KiB** |

**A 58% reduction**, with the connection count and per-connection window
unchanged. The arena is 192 blocks of 512 B = 96 KiB, replacing 320 KiB of
per-connection rings.

Throughput did not regress - it improved slightly. Full-duplex byte-exact
transfer measured 12.6-12.7 Mbit/s with the arena against 9.0-11.9 Mbit/s with
contiguous rings, which is within the run-to-run spread of this radio link but
certainly not worse.

`footprint<Traits>()` is logged at boot:

```
net buffers: 175 KiB total (tcp 96 KiB, pool 56 KiB, ooo 11 KiB)
```

## Three bugs, and what caught them

Worth recording, because each was caught by a different layer and two of them
would have been shipped by a less complete test suite.

**1. `FrameBuilder` allocated packets with no headroom.** Protocol code used to
hand the driver a `span`, which the driver copied into a properly-reserved
packet; B3 hands it a packet directly, and the CYW43 prepends 22 bytes of gSPI,
SDPCM and BDC framing *in front of* the Ethernet header. With no headroom to
prepend into, frames were built correctly and then silently never reached the
wire. **Caught by:** the device failing to get a DHCP lease, and a sniffer
showing zero frames from its MAC.

**2. `ArenaRing::free_space()` ignored `head_`.** The offset of the oldest byte
inside the first block was counted as free space, so the queue promised more
room than it had. TCP believes that number - it advertises it as the window and
advances `rcvNxt` by what it was told it could store - so the shortfall came
straight out of the middle of the stream. **Caught by:** `net_scenarios.py`
`integrity` (sha256 mismatch) and `full-duplex`, on hardware. Every unit test
passed. There is now a unit test that would have caught it, plus a change to
TCP so it advances by what `push_back` *returned* rather than by what
`free_space` promised - defence in depth against any future queue that
over-reports.

**3. Deriving `ipMtu` from the frame buffer.** A4 said derive what can be
derived, and I derived the link MTU from `frameBytes` - but `ethMtu` (1536)
deliberately carries slack above the standard 1500. The result was 1522, so
fragments went out as 1516-byte datagrams that the link dropped. TCP survived
only because MSS negotiation clamped it back to the peer's 1460; fragmented UDP
did not. **Caught by:** `net_robustness.py` `frag-single`, 0/20 datagrams
echoed. The MTU is now an explicit field, because it is a property of the link
and not of a buffer - with a `static_assert` that it fits in a frame.

The lesson in all three: derivation is only safe when the two quantities really
are the same thing. Headroom, link MTU and buffer size are related but not
identical, and treating them as identical is how each of these got in.

## What changed from the plan

- **B5 (per-role ring sizing)** was not implemented and is no longer needed:
  with a shared arena, a sink connection that only receives simply holds more
  receive blocks and almost no send blocks. It falls out.
- **B6 (pooled reassembly contexts)** was out of scope for this pass. The
  single-context denial of service described in [Readiness](Readiness.md)
  stands.
- **A4** turned out to be the most dangerous idea in the plan, not the safest.
  Two of the three bugs above came from deriving something that looked
  derivable. The surviving derivations (`tcpMss` from `ipMtu`, `packetHeadroom`
  with a driver-checked floor) are ones where the relationship is exact.

## Verification

Everything below ran against the arena build on hardware:

| Suite | Result |
|---|---|
| `net_test.py` (IPv4 + IPv6) | 22/22 |
| `net_scenarios.py` | 13/13 |
| `net_robustness.py` | 12/12 |
| `net_rawtest.py` | 21/21 |
| unit tests (incl. new `test_arena`) | 6/6 |
| fuzzers | clean |

---

# Follow-up: further sharing and the zero-copy audit

Two more rounds after the ones above.

**Out-of-order segments now share the packet pool.** They used to sit in a
dedicated array of `tcpOooBlocks x MSS` (11.5 KiB) that was empty except during
loss recovery. They now borrow pool packets, with `oooPoolReserve` packets kept
back so parking a segment can never consume the last buffer the transmit path
needs - holding data we cannot then acknowledge is worse than dropping it.

**TCP transmit went from four copies of every byte to one.** See
[ZeroCopy](ZeroCopy.md) for the full trace. `emit` now builds the segment
directly in a pool packet with header headroom reserved, so the send ring
copies straight into the frame and IP prepends in place.

| Stage | `main::eth` | Full-duplex throughput |
|---|---:|---:|
| Original | 448.6 KiB | - |
| Two-class pool, pooled pending frames, FrameBuilder | 410.1 KiB | - |
| Shared TCP ring arena | 188.0 KiB | 12.6-12.7 Mbit/s |
| Out-of-order segments share the pool | 176.7 KiB | - |
| TCP transmit copies removed | 176.7 KiB | **13.0-14.8 Mbit/s** |

**61% less RAM and measurably faster**, at the same connection count and window
size. What remains is two shared pools: a 96 KiB arena for TCP queues and a
56 KiB packet pool for everything else.

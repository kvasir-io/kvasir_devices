# Zero copy: what is actually true

"Zero copy" is a claim worth checking rather than repeating. This traces every
copy of a payload byte on each path, says which are removable and which are
structural, and gives the measured effect of removing the ones that were.

Short version: **UDP is genuinely zero copy end to end. TCP is not, and cannot
fully be — but it went from four copies per transmitted byte to two, and then
to one for applications that use the borrowing API.**

## UDP receive — zero copies

```
radio → driver allocates a pool packet → NetStack::onFrame(Packet&&)
      → Ipv4::receive parses in place, returns a span into that packet
      → UdpSocket::onRx narrows the same packet to the payload
      → application receives the packet
```

`UdpSocket::onRx` checks whether the payload actually lies inside the frame
packet and, if so, moves the packet into the receive queue and narrows it with
`remove_prefix` / `shrink`. No bytes move. The application gets the buffer the
radio filled.

Two documented exceptions:

- **A reassembled datagram** points into the reassembly buffer, not into a
  frame packet, so it is copied into a fresh pool packet. Unavoidable without
  making reassembly itself allocate from the pool.
- **`receive(buffer)`** copies by definition. DNS, SNTP and PTP use it
  because they want a plain buffer to parse; the echo service uses
  `receive()` and is genuinely zero copy.

## UDP transmit — zero copies

```
application acquires a pool packet with headroom → fills it
      → UdpSocket::sendTo(Packet&&) prepends the UDP header in place
      → Ipv4::send(Packet&&) prepends IP and Ethernet in place
      → driver prepends its own framing in the remaining headroom → bus
```

Nothing is copied, which is what the 96-byte `packetHeadroom` exists for. The
convenience overload `sendTo(endpoint, span, now)` copies once, into a fresh
packet — that is the price of not managing a packet yourself.

The demo's UDP echo does `receive()` then `sendTo(from, std::move(pkt))`: a
datagram arrives from the radio and goes back out **in the same buffer**, never
copied.

## TCP transmit — was four copies, now one

Before:

| # | Copy | Why |
|---|---|---|
| 1 | `send()` → `tx.push_back` | into the send ring |
| 2 | `tx.peek` → `tmp` | a 1460-byte stack scratch buffer |
| 3 | `tmp` → `buf` | a 1536-byte stack frame buffer in `emit` |
| 4 | `buf` → pool packet | `Ipv4::send` building the frame |

`emit` now allocates the pool packet up front, writes the TCP header into it,
and has the send ring copy **straight into its final position** in the frame.
IP and Ethernet headers are then prepended in place. Copies 2, 3 and 4 are
gone, along with roughly 3 KiB of stack per send call:

| # | Copy | Why it stays |
|---|---|---|
| 1 | `send()` → `tx.push_back` | the application hands over a buffer it owns |
| 2 | `tx.peek` → frame payload | the ring is segmented, the frame must be contiguous |

Copy 2 cannot be removed. TCP is a byte stream: data must survive in a
retransmission queue until it is acknowledged, which may be long after the
application's buffer is gone, and it must be re-segmented on retransmission if
the window or path MTU changed. The ring *is* that queue.

**Measured:** full-duplex byte-exact transfer went from 12.6 to **14.6 Mbit/s**
on the same link.

## TCP receive — the hybrid

The receive queue keeps large segments in the packet they arrived in and copies
only the small ones (`HybridRxQueue`). A segment of at least
`rxKeepPacketBytes` (default 512) is retained as a pool packet; anything
smaller is copied into the ring, where it packs tightly against its neighbours.
The two live in one ordered queue, with a chunk list recording which run came
from where, so the stream reads back exactly as it arrived.

The reason for the threshold rather than keeping everything: a copy into a ring
*compacts*. Memory then tracks the bytes buffered rather than the number of
packets they arrived in — a 1-byte segment would otherwise hold a whole pool
slot. Below the threshold the copy is cheaper than the slot.

Every fallback is a copy, never a drop: too small, no chunk slot, no packet, a
pool down to the frame slots it keeps for answers (`PacketPool::receiveReserve`,
`tcp_rx_copied_pool_reserve`), or a window too tight to take the whole segment
all end up on the copying path.

### What it actually does, measured

During a bulk upload on hardware:

```
rx kept/copied 4448/2288
```

**Two thirds of segments arrive without a copy.** The remaining third is not a
threshold effect — raising `rxChunks` from 4 to 12 moved it only from 66% to
68%. It is partial-window acceptance: when the queue is nearly full, only the
copy path can take *part* of a segment, because keeping a packet is all or
nothing.

**Throughput did not change measurably** (upload 7.9-8.2 Mbit/s before and
after, full-duplex 12.4-13.2 against 13.0-14.8 — all within the run-to-run
spread of this radio). That is the honest result: on this hardware the SPI path
to the radio dominates, not the memcpy. The hybrid buys CPU headroom that this
link cannot convert into throughput, and would matter on a faster one.

It is off with `rxKeepPacketBytes = 0`, which leaves a plain ring.

### What still copies, and why

| # | Copy | Why it stays |
|---|---|---|
| 1 | small segment → receive queue | compaction: the alternative is a pool slot per tiny payload |
| 2 | receive queue → application | only when using `receive(span)`; `receiveView()` avoids it |

With the hybrid and the borrowing view, a large segment now travels from the
radio to the application **without being copied at all**.

## TCP receive — the copies before the hybrid

| # | Copy | Why it stays |
|---|---|---|
| 1 | segment → `rx.push_back` | reassembly into a contiguous stream |
| 2 | `rx.peek` → application buffer | the `receive(span)` API |

Copy 1 is the same argument as the send ring: segments arrive out of order, may
overlap, and must become one ordered stream. Copy 2 is the API — an
application that wanted to avoid it would need a scatter-gather receive that
hands back pool packets and their offsets, which is a different (and much
sharper) interface than `receive(span)`.

Out-of-order segments used to be copied into a *dedicated* array pool; they are
now copied into a pool packet instead. Same one copy, but the memory is shared
rather than reserved.

## The borrowing interface — TCP down to one copy each way

Both remaining application-side copies exist only because the application
insists on working in *its* memory. `TcpStream` now offers views into the
stack's:

```cpp
while(auto in = conn.receiveView()) {   // borrow the received bytes
    process(in.bytes());
    in.commit();                          // consumed when the view dies
}

if(auto out = conn.sendView()) {         // borrow space in the send queue
    auto const n = buildReplyInto(out.bytes());
    out.commit(n);
}
```

That removes the `rx.peek → application buffer` copy on receive and the
`application buffer → tx.push_back` copy on send. TCP is then at **one copy in
each direction**, and both are structural:

| Direction | Remaining copy | Why it cannot go |
|---|---|---|
| Receive | segment → receive queue | segments arrive out of order and must become one ordered stream that outlives the frame |
| Transmit | send queue → frame | the queue is segmented, the frame must be contiguous for the driver to bus-write it |

### Committing

The two views commit differently, and the asymmetry is deliberate:

- **A `ReadView` consumes what it offered when it is destroyed.** The stack
  knows exactly how many bytes it handed you, this matches `receive(span)`
  (which also consumes what it copied), and it is what makes
  `while(auto in = ...)` terminate. A view needing an explicit commit would
  re-offer the same bytes forever if you forgot - a hang, not a stall.
- **A `WriteView` queues nothing unless committed.** The stack cannot know how
  many bytes you wrote, and committing the whole window would put
  uninitialised memory on the wire.

`commit(n)` takes part of a window; `keep()` puts a read view back untouched.

### The hazard that follows, and how to avoid it

Auto-commit means **abandoning a read view throws its bytes away**. That is
right for "I have read them" and wrong for "I could not use them yet", and the
difference bit immediately: the demo's echo took a read view, found the send
queue full, and broke out of the loop - silently dropping everything the view
held. It showed up as a failed sha256 in `net_scenarios.py integrity`.

The discipline is one line of ordering:

```cpp
auto out = conn.sendView();     // take the WRITE view first
if(!out) { break; }              //   bailing here queues nothing - free
auto in = conn.receiveView();
if(!in) { break; }               //   empty view, consumes nothing
```

Acquire the write view first and every exit from the loop is safe without a
single `keep()`. There is a unit test for the hazard itself, so the reasoning
does not have to be rediscovered.

### The other two rules

- **A view must not outlive the poll iteration.** The next `poll()` may append
  to, drain, or re-block the queue. Nor the handle it came from: what is unread
  goes back to the pool in the call that lets go of the connection.
- **A view hands back one contiguous run**, which may be shorter than
  `available()` when the queue wraps or spans arena blocks. Loop until it comes
  back empty.

The demo's TCP echo uses both views, so a byte arriving from the radio is
written once into the receive queue, once into the send queue, and once into
the outgoing frame - with no application buffer anywhere in the path.

## The utility protocols

Audited rather than assumed. The answer differs by protocol, and by whether the
traffic is something a remote peer can drive.

| Protocol | Receive | Transmit | Why |
|---|---|---|---|
| ICMP / ICMPv6 echo | **zero copy** | **zero copy** | the reply *is* the request with two bytes changed - the received packet is turned around |
| DHCPv4/v6 server | zero copy | copy | serves many clients in AP mode, so receive matters |
| DHCPv4/v6 client | copy | copy | a handful of packets per lease |
| DNS, SNTP, PTP | copy | copy | a few hundred bytes, seconds to minutes apart |

**ICMP echo was the one that mattered**, and it was the worst offender: it built
its reply in a `std::array<std::byte, ipReassemblyBytes>` - 2.5 KiB of stack -
and copied the request into it. Ping is the only ICMP path a remote peer can
drive at will, so that was 2.5 KiB of stack and a full copy per packet, at
whatever rate an attacker chose. Both are gone: the received packet is now
narrowed to the ICMP message, mutated in place, and sent back. A *reassembled*
request does not live in a frame packet and is still copied - into a pool
packet, not onto the stack.

The rest are left copying on purpose. DNS, SNTP and PTP move a few hundred
bytes every several seconds; converting them would add the packet-lifetime
rules to four more files to save work that does not appear in any measurement.
`receive` is also simply the right interface for them - they parse a
buffer, they do not forward it.

## Sockets are held only while needed

DNS and SNTP used to hold a UDP socket for the life of the device to send a
handful of packets a minute. They now open one when they need it and release it
when the exchange is done:

- **DNS** opens on the first `resolve()` and releases once no lookup is
  outstanding.
- **SNTP** opens just before a poll and releases once the sample is in.
- **PTP keeps both its sockets**, and must: it listens continuously for
  multicast Sync, so there is no idle moment to release them in.
- **The DHCP clients keep theirs** - port 68 is well known rather than
  ephemeral, and the renewal path needs it on a schedule the stack does not
  control.

That took the demo's socket count from 12 to 9. It also *improves* the
anti-spoofing story for DNS: a fresh random source port per idle period is
strictly better than one port reused for every lookup, which is half the
entropy thrown away.

The failure mode to know about: if the socket pool is empty when DNS or SNTP
wants one, the lookup or poll is skipped and retried, rather than failing. That
is the same backpressure every other allocation in the stack applies.

## Frame construction — zero copies

Every protocol that builds a frame (ARP, ICMP, NDP, MLD, DHCP, router
advertisements) now uses `FrameBuilder`, which writes directly into a pool
packet with driver headroom reserved. Previously each built into a
`std::array<std::byte, ethMtu>` on the stack and copied into a packet
afterwards.

One subtlety that cost a debugging session: **the headroom is not optional**.
The CYW43 prepends 22 bytes of gSPI/SDPCM/BDC framing in front of the Ethernet
header by claiming headroom from the packet it is handed. A frame built with
none looks perfectly correct and simply never reaches the wire.

## Both drivers — zero copies on the data path

Everything above is written as "radio → driver", but the claim holds for the
W5500 as well, and by a slightly different route.

**W5500 (`W5500_raw.hpp`) — no copy anywhere in the driver.** The file contains
no `std::copy` and no `memcpy` at all.

```
chip RX ring → SPI DMA reads straight into a pool packet (rxPkt)
             → stack.onFrame(Packet&&, now)
pool packet  → SPI DMA writes straight out of it into the chip TX ring
             → released once it is written there (the chip sends from its own memory)
```

`rxHaveLen` allocates the packet and hands the SPI engine
`rxPkt.data().data()` as the destination, so the frame is DMA'd into its final
home; `rxHaveFrame` then moves that packet into the stack. `txHaveFsr`
queues `Commands::Write{frame.data(), len}` pointing into the staged packet, and
`txStagedWritten` pops it once its octets are in the chip. Both go to the
queued SPI master as one request with the header as `command` and the packet
as `rx` / `tx`, so nothing is staged through an intermediate buffer even inside
the SPI layer.

A frame that wraps the chip's ring boundary is split into two SPI transactions
against two halves of the *same* packet, rather than being reassembled in
scratch first.

The one copying path is the fallback: when the packet pool is dry the frame is
read into `rxFrameBuf` and dispatched as a span. That is the same degradation
strategy used everywhere else in the stack — exhaustion costs a copy, never a
drop or a failure.

**CYW43 (`Cyw43Raw.hpp`) — copies exist, but none on the data path.** All
thirteen `memcpy`/`std::copy` calls are control plane: storing the SSID and
passphrase, streaming the firmware and CLM blobs at start-up, and marshalling
IOCTL parameters. The 22 bytes of gSPI/SDPCM/BDC framing are *prepended into
headroom*, not copied around it.

So the two drivers differ in how they reach the bus, not in how many times a
payload byte is touched: **zero, in both.**

## Where the memory goes now

`main::eth`, measured with `nm`:

| Stage | KiB |
|---|---:|
| Original | 448.6 |
| Two-class pool, pooled pending frames, `FrameBuilder` | 410.1 |
| Shared TCP ring arena | 188.0 |
| Out-of-order segments share the pool | **176.7** |

A 61% reduction overall, with the connection count and window size unchanged.
What remains is almost entirely two shared pools:

```
net buffers: 164 KiB total (tcp 96 KiB, pool 56 KiB, ooo 0 KiB)
```

- **96 KiB arena** — TCP send and receive queues for all 20 connections
- **56 KiB packet pool** — every frame in flight, every parked frame, every
  out-of-order segment, every datagram queued for the application

## Could there be one arena for everything?

The obvious next step is to fuse the 96 KiB ring arena and the 56 KiB packet
pool into a single allocator, so neither can be short while the other is idle.
It is the right instinct and it does not work, for one hard reason and one
soft one.

**Packets must be contiguous.** The CYW43 bus-writes straight out of a packet,
and the whole zero-copy transmit path depends on that. A frame assembled from
scattered 512-byte blocks would have to be gathered into a contiguous buffer
before the bus sees it - reintroducing exactly the copy this work removed, on
every frame.

So a unified allocator would have to hand out **variable-size contiguous runs**:
one block for a ring, three or four adjacent ones for a frame. That is external
fragmentation, on a device with no compaction that is expected to run for
months. Today fragmentation is impossible by construction, because every
allocation in each pool is the same size. Trading a guarantee for an
optimisation is a poor trade on a device you cannot reboot.

There is a middle design that would work: a slab allocator where the arena is
divided into aligned *pages* the size of one frame, and a page is either serving
as one packet or subdivided into ring blocks. Fragmentation stays bounded
(worst case, a page holding one live ring block cannot serve a frame), and both
pools become elastic. The cost is a second allocation level, a reserve of whole
pages so frames cannot be starved by rings, and the loss of the current property
that the two subsystems fail independently.

That is a real option, not a dismissal - but the win is elasticity between two
pools that are each already right-sized, not a reduction in total memory. It is
not worth the coupling today.

## What else is deliberately not shared

**Reassembly keeps its own buffer** (2 × 2560 B). Making it allocate from the
pool would hold a large slot for up to `ipReassembly`, and there are only two
large slots. 5 KiB is not worth that coupling.

**The out-of-order pool keeps a reserve** (`oooPoolReserve`). Parking a segment
must never consume the last packet the transmit path needs: holding data we
cannot then acknowledge is strictly worse than dropping it and letting the peer
resend.

**So do the queues the application empties** (`PacketPool::receiveReserve`,
two frame slots). A UDP socket keeps its datagrams in the frames they came in,
a connection its large segments; an application that does not read them held
the whole pool - every shipped profile's queues can hold several times its
slots (`test_udp_pool` prints the table). A datagram makes room by taking the
oldest of the socket holding the most, or is dropped; a segment is copied
instead of kept, already where out-of-order parking stops (`oooPoolReserve`) -
a kept segment gives way to no datagram.

## How to check these claims yourself

- `grep -c "std::array<std::byte, Traits::ethMtu>"` across `Net/` — frame-sized
  stack buffers. Should only appear in receive-side parsing, never on a send
  path.
- `grep -n "std::copy\|memcpy" Devices/W5500_raw.hpp` — must stay empty. For
  `Cyw43Raw.hpp` the hits must all be control plane (SSID, firmware/CLM
  download, IOCTL parameters); a new one inside `rx_*`/`tx_*` is a regression.
- `net_scenarios.py -t integrity` — 4 MB echoed and sha256-compared. Any copy
  that is wrong rather than merely wasteful shows up here.
- `net_scenarios.py -t full-duplex` — the throughput number that moved when the
  copies came out.
- The boot log line above — `footprint<Traits>()` computed at compile time.

# TxStagingRing.hpp

## Purpose

`TxStagingRing<Traits, Capacity>` is the outbound frame queue shared by every link driver.
It decouples the synchronous protocol code — which builds a frame and wants an immediate
accepted/rejected answer — from the asynchronous bus engine, which drains frames as the
hardware allows. Frames are held as owning pool packets, so enqueueing is a pointer move
and nothing is copied on the way to the wire. A full ring is not an error condition: a
`push()` returning `false` is precisely the backpressure signal the rest of the stack
expects ("not sent" — TCP retransmits, UDP drops).

## Key types / API

```cpp
template<NetTraitsLike Traits, std::size_t Capacity = Traits::txStagingFrames>
class TxStagingRing;
```

| Member | Signature | Meaning |
|---|---|---|
| `Frame` | `using Frame = Packet<Traits>` | Element type. |
| enqueue | `[[nodiscard]] bool push(Frame&& frame)` | Takes ownership. `false` when full. |
| inspect | `[[nodiscard]] Frame* front()` | The frame the bus should transmit next, or `nullptr` when idle. Stays valid and owned by the ring until `pop()`. |
| dequeue | `void pop()` | `reset()`s the front frame, releasing its slot back to the pool. No-op when empty. |
| begin | `void begin()` | The driver's bus reads the front's octets from its packet while the main loop runs on, or part of the frame is out: it stays until `pop()`. A driver that hands a frame over whole within one call never says so. |
| drop | `template<typename Unwanted> [[nodiscard]] std::size_t drop(Unwanted&& unwanted)` | Drops the frames `unwanted(std::span<std::byte const>)` names, but a front that has begun; returns how many. Their packets are free at once, and the numbers of the others hold: a place behind a frame that stays is free when that one leaves. |
| flush | `std::size_t clear()` | Drops every frame (restart, lost link); returns how many: the driver's `stage_lost`. |
| supersede | `[[nodiscard]] std::uint32_t newest() const`, `[[nodiscard]] std::uint32_t left() const`, `[[nodiscard]] bool supersede(std::uint32_t number)` | Frames have numbers, counted from 1 as they are pushed: the newest one's, and that of the last one that left. `supersede()` puts the newest frame in the place of the older one `number` and frees that one's packet; false, and nothing changes, when it has left or is the front. Kept with `txStagingReserve` only. |
| query | `[[nodiscard]] std::size_t size() const`, `[[nodiscard]] bool empty() const`, `[[nodiscard]] bool full() const`, `static constexpr std::size_t capacity()` | |

Storage is a `std::array<Frame, Capacity>` plus a `head_` index and a `count_`; there is no
head/tail wraparound ambiguity because the occupancy is tracked explicitly.

## How to use it

The driver installs a `PacketSink` that simply pushes into the ring, and the bus engine
drains it. From `W5500_raw.hpp`:

```cpp
Kvasir::Net::TxStagingRing<Traits> txStage{};

bool stagePacket(Kvasir::Net::Packet<Traits>&& frame) { return txStage.push(std::move(frame)); }

W5500Raw() {
    stack.host.packetSink
      = Kvasir::Net::PacketSink<Traits>::template bind<&W5500Raw::stagePacket>(*this);
}
```

The W5500 driver keeps the frame in the ring while its octets go to the chip, pops it once they are
there (the chip sends from its own memory), and gives the `SEND` when the frame before it is out:

```cpp
void txStagedWritten() {               // the front frame's octets are in the chip
    txStage.pop();                      // releases the pool slot
    if(sendInflight_) {
        txPollSent();                   // reads Sn_TX_RD until the frame before is out
    } else {
        txCommitStaged();               // Sn_TX_WR, SEND
    }
}
```

A driver whose bus accepts frames synchronously drains in a loop instead
(`Cyw43Raw::drainTx`):

```cpp
while(Kvasir::Net::Packet<Traits>* slot = txStage.front()) {
    if(!ll.sendEthernet(dataItf_, *slot)) { break; }   // no bus credit - retry next poll
    txStage.pop();
}
```

and `txStage.clear()` is called on a link reset, its count added to the driver's `stage_lost`.

## Invariants & gotchas

- The ring owns the packets it holds. Every occupied slot pins one buffer from the pool, so
  `Capacity` must be comfortably smaller than `Traits::packetPoolSize` or the staging ring
  alone can starve the receive path.
- `push()` is `[[nodiscard]]`. Its `false` result is the only backpressure signal the stack
  has; swallowing it turns a retransmittable "not sent" into a silent loss.
- The pointer from `front()` stays valid across `push()` and `supersede()` (the array is fixed, the slot
  index does not move, and the front is never replaced) but is invalidated by `pop()` and `clear()`. Do not cache it across
  a pop, and in particular do not keep it while an asynchronous transfer that may complete
  and pop is in flight.
- `pop()` releases the packet. Anything the bus engine still needs from the frame — its
  length, its data pointer — must be captured before popping.
- `clear()` drops frames without transmitting them and is only appropriate when the link is
  being reset; the peers will see the loss.
- Single-context use, on the poll loop. There is no atomicity anywhere; `push` from an
  interrupt while `pop` runs on the main loop corrupts the ring.
- `Capacity` defaults to `Traits::txStagingFrames` but is an independent template
  parameter, so a driver can size its ring separately from the traits.

## A reserve for what cannot wait

Where the ring drains slower than TCP fills it - the radio hands a frame to its chip only against
the chip's bus credit, and learns of the credit only from the frames it reads - a full ring
refused one segment after another: TCP built it, the ring said no, and the next pass built it
again (`tcp_segments_refused`, the driver's `tx_drops`); the acknowledgements and echoes queued
behind that data were refused with it. `Traits::txStagingReserve` keeps the ring's last frames
from TCP's new data: the driver hands the stack its ring (`HostContext::stagesInto`, in every
driver's constructor), and while no more than the reserve is free, new data waits in its send
queue unbuilt and is counted as `tcp_send_backpressure` (new data held back), as a
refused one was. A datagram of a bulk UDP port leaves them free too, refused (`SendResult::refused`,
`udp_send_refused`) while no more than the reserve is: a UDP echo under a flood refills the ring in
every pass, and the answer to a neighbour's question found it full nearly every time. The driver
never hears of such a datagram: its own count of refused frames (`tx_drops` of the CYW43, `stage_drops`
elsewhere) stays still, `udp_send_refused` is the one to watch. What is on a
service port (`PortClass::service`: the stack's own DHCP, DNS, mDNS, SNTP) may take the last frames.
Everything else still finds room. In the simulation's radio (test_sim_ring_radio `theRadiosStagingRing`, five
seeds; the `--radio` table) 4 of 16 frames kept cut a mixed load's refusals to a quarter
(on a board to a fiftieth) and moved as much; a deeper ring instead (24, 32 frames) refused about as often and moved
less, and each frame more pins a packet of the pool. 0 (the default) keeps nothing, with one
exception: while a question of the stack's own waits for a place - a neighbour's address, a probe for
an address or a name, a message of the address clients, refused in the last pass of
`serviceSlow()` (`HostContext::questionWaits`) - new data leaves one free. Nor is what waits offered while the
ring is full or the pool has no packet of its size (`HostContext::placeToAsk()`): it is not built, `stage_drops`
says what was lost and not for how many passes something waited, and `packet_pool_exhausted` counts a pool run dry
once. A source that puts back
whatever has left kept every probe from leaving, for as long as it ran. The answers to a
neighbour's questions get no such place, whoever sends many could take it from the data for good:
where they have to leave under a flood, keep a reserve. Nor does the place hold back a source on a
service port, which may take the last frames: beside one that never pauses, in a model where the ring
empties by one frame a millisecond, an address of a prefix waited 12 s for its probe and a leased one 53 s,
and a name asked for behind it was not ours in a minute.

A datagram refused for want of room is lost, and that takes no flood: a burst longer than the ring has
places does it, the sooner the larger the reserve. A service that answers waits instead
([`UdpPort::answer`](UdpPort.md)), and then the reserve costs no answer, whatever its size.

### Acknowledgements in the ring

The reserve holds back data; the ring of a device that only receives fills with acknowledgements
all the same: one for every second segment, of connections whose peers send on without waiting for
them, into a ring that drains one frame for a credit. Each further one was then built, refused and
built again on every pass, and every slot that came free went to the next of them - a SYN's answer or
an echo beside eight uploads found none for seconds.

An acknowledgement says where a connection stands, not what happened: of two in the ring the peer
learns nothing from the first that the second does not say. So with a reserve the newer one takes
the older one's place (`Tcp::takeOlderAcksPlace`, `TxStagingRing::supersede`), whose packet goes back
to the pool: a connection has one there, whatever its peer sends, and it leaves when the older one
would have, with the newer number, window and time stamp. Linux v6.12's CAKE queue does the same, on
request (`ack-filter`, in sch_cake.c: a pure acknowledgement is dropped for a newer one
of its connection behind it, never one of two duplicates). The ring numbers its frames, and a connection
keeps the number of its last one. Left as they are:

- The ring's front. A driver may have begun with it: the W5500's and the CH390's write it into the chip while the
  main loop runs on (until `pop()`), the LAN8651's sends it chunk by chunk. (The radio's waits for its bus,
  and would not mind.) `test_link_contract_<driver>` streams into each driver while its chip takes frames now
  and then and reads every checksum.
- One the connection sent another segment behind: its frames leave in the order it sent them.
- What tells the peer of a loss - a duplicate, one for data out of order or a hole filled (RFC 5681
  section 3.2 has the peer count them) - and every one with SACK blocks; and a keepalive probe, which the peer refuses.

Waiting instead until the older one has left, and building the next one then, needs no exchange in
the ring and refuses as little, but each connection's acknowledgements then pass the whole ring one
after the other: the slowest of four uploads fell to half the mean, and one upload behind four
downloads from 8 to 4.5 Mbit/s. Counting them as data (they wait while no more than the reserve is
free) starved uploads behind downloads altogether.

### Frames from an address that went

A frame in the ring has its source address in it. When that address is taken from the host - a lease over, a
DHCP NAK, another address in its place, a valid lifetime at its end, a DHCPv6 address withdrawn or declined, the
link lost - the frames that name it as their sender (IPv4, IPv6, and ARP's sender) are dropped there and then
(`HostContext::dropStagedFromGoneSource`), and counted: `staged_source_gone`. RFC 2131 section 4.4.5 has the client
"immediately stop any other network processing", RFC 4862 section 5.5.4 forbids the address as a source; an answer
would go to whoever has it by then. Before, everything that waited left, however long the link had taken nothing.
`frames_sent` has counted these frames: it counts what the ring took.

One frame may still leave, the front, if the driver has begun with it (`begin()`):

| driver | begun |
|---|---|
| W5500, CH390 | from the write of its octets into the chip until `pop()`: the bus reads them from the packet |
| LAN8651 | from its first chunk until its last |
| CYW43439, `FdLink` | never between two passes: the bus, or the descriptor, takes a frame whole within a call or not at all |

What the chip has already is its own: a frame handed over leaves.

An address the application gives up (`HostContext::removeV6Address`, `restart()` of a DHCP client) takes nothing
from the ring: it was the host's when those frames were sent, a goodbye or a FIN may be among them, and they
leave in front of DHCPv6's RELEASE. Frames that wait for a neighbour's address go in both cases
([NeighborCache](NeighborCache.md)): how long that takes nobody knows.

### A full ring

With or without a reserve, the stack knows the driver's ring (`HostContext::stagesInto`). Into a full one
no acknowledgement is built at all: it stays owed and the next pass asks again (`Tcp::sendAck`). A SYN's
answer is owed as well (`synAckOwed` in `TcpBacklog.hpp`): several leave as frames do, in the order their SYNs came,
ahead of the connections' frames (`Tcp::sendOwedSynAcks`), and do not count as `tcp_syn_ack_dropped`. The
handshake's timer counts no try while the ring is full, and its time and the round trip start as the
SYN-ACK leaves. Before, each waited a second for the timer. In the simulation's 10BASE-T1S segment, twelve
frames without a reserve, four uploads opened beside four downloads had one that lost that second in ten
runs of 34, and in none since.

Our own SYN, a simultaneous open's SYN-ACK and our FIN are owed in the same way (`controlOwed` in
`TcpConnection.hpp`, `Tcp::sendOwedControl`): they leave with the first room, once, without a try
counted, and the timer starts then (our SYN also while the neighbour's address is not known,
[Tcp](Tcp.md)). Left to the timer, a SYN waited a second and a FIN its timeout,
doubled (`test_tcp_transfer`). Only for a full ring: refused for another reason - no packet in the
pool -, nothing says when it would be taken, and it is the timer's. `test_sim_standstill` watches
for the whole of it: connections that open and close beside running transfers, and none of them
stands still for a second.

## Known limitations

- There is no bulk drain, no peek beyond the head, and no way to inspect or - `supersede` aside - reorder
  queued frames — deliberate, but it means priority queueing (for example ARP before bulk TCP) is
  not expressible.

## See also

- [Packet.md](Packet.md) — the owned element type and the pool the ring returns slots to.
- [Host.md](Host.md) — `PacketSink`, the callback that feeds the ring.
- [NetTraits.md](NetTraits.md) — `txStagingFrames`, `txStagingReserve` and `packetPoolSize`.
- [FunctionRef.md](FunctionRef.md) — how `stagePacket` is bound without templating the stack on the driver.

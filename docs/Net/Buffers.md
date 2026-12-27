# BufferArena.hpp + ArenaRing.hpp + HybridRxQueue.hpp

## Purpose

The three headers that decide where a TCP connection's bytes actually live. `BufferPlan.md`
argues about how much RAM to spend and why; this is the code that spends it.

The problem they exist to solve: giving every connection its own contiguous send and receive
arrays is simple and predictable, and it is why the stack once spent 320 KiB of a 520 KiB
chip on buffers that were mostly idle — supporting twenty connections meant every one of them
permanently owned sixteen kilobytes whether it was streaming or had never been used.

`BufferArena` is a slab of fixed-size blocks. `ArenaRing` is a byte queue built from a chain
of them, so a connection holds only what it is currently using. `HybridRxQueue` is the
receive side, which can additionally *keep* a large arriving segment in the pool packet it
came in rather than copying it anywhere.

## Key types / API

### BufferArena&lt;BlockBytes, Blocks, Faults = false, Promised = 0&gt;

| Member | Meaning |
|---|---|
| `std::uint16_t acquire()` | a block index, or `Invalid` when the slab is empty or `table_full` refuses it |
| `void release(std::uint16_t)` | give one back; ignores `Invalid`, a foreign index, or a double release |
| `std::span<std::byte> block_bytes_of(std::uint16_t)` | the block's storage; **empty** for an out-of-range index |
| `std::size_t available()` / `availableBytes()` | free blocks / free bytes |
| `std::uint16_t peakInUse()` | high-water mark, for deciding whether the arena is the right size |
| `std::size_t owed()` | blocks promised to reserving rings that no such ring holds yet; a ring growing past its reservation leaves them free |
| `void reservationHeld(before, after)` | a ring tells how many blocks of its reservation it holds (`ArenaRing`) |

`Faults` is the traits' `faultInjection`: an armed `table_full` ([FaultInjection](FaultInjection.md)) refuses a
block there as an empty slab does. `Promised` is what the reservations add up to with every place among the reserving
connections taken (`ResolvedTraits::tcpArenaPromised`: `arenaReservingConnections` x (`arenaReservedBlocksPerConn` for
the send ring + `arenaReservedRxBlocksPerConn` for the receive ring, the same unless set); 0 without a floor, and then
nothing is counted).

`NullArena` is the empty stand-in for a configuration that does not use an arena. The
`ArenaLike` concept in the same header asserts the two have the same interface — they are
selected between by a `std::conditional_t` in `TcpConnection.hpp`, so a divergence is
otherwise invisible until somebody changes the configuration.

### ArenaRing&lt;Arena, MaxBytes, Reserved, Floor, FirstBlocks&gt;

A byte queue over a chain of arena blocks. `push_back` / `consume` / `size` / `free_space`
behave as `ByteRing`'s do, so TCP is written against the interface and never learns which it
has. `Reserved` is the number of blocks this ring may always claim, which is what stops one
streaming connection from starving every other. It is only where the ring starts:
`setReserved()` changes it, and TCP's rings start at 0 and take theirs when the connection is
established (`TcpConnection::reserveBuffers`, below).

`Floor` (`starvationFloor`, from `tcp.arenaFloorBlocks`) is what `Reserved` alone could not
cover. A ring holding storage may not take the arena's last `Floor` blocks; a ring holding
**none** may always take one, down to the last block. Without it the arena was first-come: a
peer that stopped reading grew its rings to their whole window, and the next connection to
establish got nothing at all — accepted, answering pings, and unable to queue a single byte,
because `free_space()` on a queue with no block is exactly what the arena has spare and
`reserve()` had already given up silently. On hardware that was a download the device
accepted and never sourced, plus an admin port that stopped answering.

The floor is **spent, not merely reserved**: a ring that takes its one block keeps it, so the
size to configure is two blocks per connection that must be able to *arrive* while the arena
is held and has no place among the reserving ones — one for each of its rings. That is the limit
for those, not more: with a floor of four, two may arrive beside connections whose applications
read nothing, and the next one is refused (below). The reserving ones find what they were promised (below; `tcp_opened_short` counts the
connections that opened with room for less than a segment). `free_space()` applies the same rule as `grow()`, so the
advertised receive window never promises room the ring would then be refused - counted as
`grow()` takes them, one block at a time: a ring holding none gets `spare - Floor` blocks in
all, or the one. It used to be promised its first block ON TOP of `spare - Floor`, one more than
`grow()` handed out once it had taken the first; under load that was a short accept a few
hundred times a run, and rcvNxt inside data a SACK block had reported (test_arena walks every
state of a small arena: spare blocks, reservation, fill, floor 0 to 3).

**What is promised stays for whom it was promised to.** The floor is spent by the first who come.
Rings nobody reads used to grow down to it whatever had been promised to connections yet to come:
three or four such connections held 28 of 32 blocks, two connections that said nothing took a block
a ring, and the next one, a place among the reserving ones its own, held nothing. Its handshake
offered a window of nothing, so the peer kept its request back (sent all the same it was dropped,
`tcp_rx_no_chunk`), and an answer had no room, for as long as the others stayed open. So a ring
growing past its reservation leaves the floor AND the blocks owed to reservations
(`BufferArena::owed`, `ArenaRing::lendableTo`). A ring short of its reservation takes the rest of it
whenever a block is spare, the floor's too; and a ring without one takes its first block from the
floor, never from what is owed. The price is what connections may borrow while the reserving places are
empty: of 32 blocks with eight places and a floor of four, one connection alone may hold 14 (its own
two and twelve lent) where it held 28. A connection with one direction ended keeps its place, and
the block of the ended ring stays owed until the place goes. An arena with no more blocks than floor
and promises lends nothing at all.

**Who is let in can be answered.** Connections past the reserving ones have no promise: of twelve
opened together and then filled the four without a place took the floor, and the thirteenth was open,
held nothing and was not answered, though its peer had been told that it was connected. So a
connection is not let in while there is no block for either of its rings (`Tcp::arenaTakesOneMore`):
an open of the application's own fails at once, and a peer's SYN waits unanswered in the listen
backlog. It takes no block there and is answered in the pass that has a pair, and all that wait
with it (`Tcp::sendOwedSynAcks`): a SYN-ACK takes none either, and the pair goes to whose request
comes first. Most waits are short: downloads grow until just the
pair is left, and an upload's segment borrows of it until it is read. Refused at once, one opening in
eight beside eight uploads and eight downloads, in the model of a 10BASE-T1S device, waited the
second until its peer sent the SYN again; one that waits so long all the same is dropped, for that
SYN begins anew (both are counted `tcp_arena_refused`). SYNs that wait keep nobody out: a full
backlog gives them up first, and the service class's pair is there for its own. The third step
of a handshake asks for no block: its peer was told that it is connected. Several that come at once
are answered over the same pair, and those that found it taken lost that step and the request
right behind it, which each peer sent again after its timeout, 200 ms and more. What a connection
sends first and there is no block for stays in the frame it came in until the application has read
it (`HybridRxQueue::canKeepFirst`): one frame a connection, only while its queue is empty, and only
while the pool keeps the frames that out-of-order parking leaves (`PacketPool::tcpParkReserve`). Not
one that fills a hole: the acknowledgement would stop at data a SACK block has reported.
Nothing is offered beyond what the SYN-ACK said while there is no block, and what comes behind the
held segment waits for the peer's retransmission (`test_tcp_first_request`). With
everything lent and read by nobody one is let in for each reserving place and for every two blocks of the floor: ten with eight
places and a floor of four; nine where a block is smaller than a segment, a place's receive ring
taking its second from the floor. That is said of the moment it opens. A connection past the
reserving ones that says nothing holds nothing - it takes nothing from those that move data, and as
many may be open as there are slots - and when it asks after others have spent the floor it waits.
What comes free is its before a ring that holds some grows (that needs more than the floor), and
its peer's retransmission finds it.

**A pair for the service class.** Once a port of that class listens two blocks of the floor are its
own (`BufferArena::keepPair`): one connection of it at a time reserves them (`Tcp::takePair`), and
while none does no other takes them. The way in when something is wrong stays open however many
connections hold the arena; one fewer of the others is let in then. From then on the last free
connection slot is kept too (`Tcp::alloc`), for a client that comes in at such a port: clients that
open and say nothing hold no blocks, and as many as there are slots shut the port all the same. It
is kept beside an open service connection as well: when that one's peer is gone its slot comes free
only after the last retransmission, and the client that comes back needs another (where the others
held them all before the first came, it takes that one's: Tcp.md, TIME-WAIT). An open of the
application's own never gets it, of whatever class. A second service connection is a connection as
any past the places. The SYN-ACK counts both blocks of the pair
as gone, to its own connection or to that of a service handshake answered before it
(`ArenaRing::freshFreeSpace`): what it tells is there once the connection is. Not when handshakes end
in another order, or another connection borrows in between: a window is no reservation, and what
finds no block is sent again. `test_arena` (the rings), `test_arena_starvation` (up to six connections
nobody reads, of either kind, and up to nine silent ones before the one that asks; every way to
hold the arena with up to nineteen: the next is answered or refused).

`FirstBlocks` (`firstBlocks`, default one) is up to how many blocks a ring may complete its
first take from the floor: TCP's receive ring one segment's worth (`tcpArenaRxFirst`, `tcpMss`
rounded up to whole blocks), its send ring one block. The floor's last two (`newcomerBlocks`,
one connection's pair of rings) only a ring holding nothing takes. The more of the rules
counts, so a ring is still promised exactly what `grow()` hands out. And a ring that holds two
first takes (`grownBlocks`) leaves the rest of one above the floor (`grownFloor`): the next
connection takes a block for either ring first, and its receive ring then finds the rest of
its segment above the last two. With a first take of one block none of this applies.

`freeSpace(growUntil)`, `push_back(data, growUntil)` and `writable(growUntil)` take new blocks
only for the queue's first `growUntil` octets, counted from its head; past them the ring fills
only what it holds (TCP's send ring: `TcpConnection::sendGrowth`, below). Without the argument
they are the whole ring's.

### HybridRxQueue

The receive queue. Small segments are copied into arena blocks; a segment large enough to be
worth a packet slot is kept in the packet it arrived in, and `free_space()` reports what can
actually be accepted either way. Not while keeping it would take the frame slots the pool
keeps for answers (`PacketPool::receiveReserve`) or the ones above them datagrams need -
it leaves what out-of-order parking leaves (`TcpOutOfOrder::oooPoolReserve`): then it is
copied, counted in `tcp_rx_copied_pool_reserve` - connections nobody reads held a whole
pool before. A frame waiting for a neighbour's address leaves the reserve too
([NeighborCache](NeighborCache.md), `mayPark`): it is not parked in it.

## How to use it

Nothing outside `TcpConnection` constructs these directly. What a caller sees is a byte
queue; the choice between per-connection arrays and the shared arena is made by
`Traits::tcpSharedArena` and the sizing knobs beside it in `NetTraits.hpp`.

## Invariants & gotchas

- **A receive ring may take a segment from the floor.** Where an arena block is smaller than
  `tcpMss`, a receive ring holding less than one segment may take the rest from the floor
  (`tcpArenaRxFirst`, at most the ring's window), as far as two blocks stay for rings holding
  nothing. Its reservation of one block of 1 KiB backed no segment of 1448 octets, and a ring
  holding a block took nothing from the floor: three connections whose application reads
  nothing grew their rings down to it, and the upload beside them, a window of 1024 octets a
  round trip, moved 3.99 Mbit/s against 8.34 alone; now 6.39 (`test_sim_arena_close`, the
  10BASE-T1S sizing). With the three rings full before the upload came, the first take alone
  changed nothing (4.08): the upload's reservation had taken two blocks of the four, and the
  other two are kept. Grown rings leave one block more (`ArenaRing::grownFloor`): 6.30. A
  reservation of one such block is still less than a segment: four uploads opened beside three or
  four such rings move, since what is owed to them stays (above), but beside six they get a block
  each, a window no peer fills, and move next to nothing until one of the six is read or closes.
  Connections that leave the device's answers unread as well fill both rings, and then four are
  enough to do that to a single upload: more to lend (`arenaBlocks`) moves that limit, it does not
  take it away.
  Without the two blocks kept, the rings of connections nobody
  reads emptied the floor, and the next connection could not queue an octet
  (`test_arena_starvation`). The reservation itself is not rounded up by itself: that took eight
  blocks more from the pool the send rings grow into, and beside each other eight downloads moved
  7.01 Mbit/s against 9.00, eight echoes 3.32 against 4.42 (`test_sim_ring_segment --device`).
  A configuration that has the RAM asks for it: `tcp.arenaReservedRxBlocksPerConn` = 2 with a
  block more in `tcp.arenaBlocks` for every reserving connection leaves that pool as it is. An
  upload then has a window of a segment whatever the other seven hold (6.4 Mbit/s beside seven
  echoes nobody reads, 4.0 without; `test_sim_arena_close`), and in the simulation the downloads
  move as before.
  Linux guarantees a socket tcp_rmem[0] under memory pressure, whatever its use
  (net/core/sock.c, __sk_mem_raise_allocated).
- **A send ring grows no further than a segment past the peer's window.** What the application
  queues takes new blocks only up to `sndWnd + tcpMss` octets past SND.UNA
  (`TcpConnection::sendGrowth`, in `sendSpace`, `send` and `sendView`); beyond, it fills only
  the blocks it holds - octets past the right edge cannot leave before the peer reads, and
  blocks queued data holds go back no sooner than it is acknowledged. An echo connection whose
  peer had stopped reading held 16 blocks of a 32-block arena in its send ring and 12 in its
  receive ring, and an upload beside it moved 4.22 Mbit/s against 8.34 alone; bounded, the send
  ring held 2 and the upload moved 8.28 (`test_sim_arena_close`). A window that opens lets the
  ring grow again. Linux bounds a socket's send queue by sk_sndbuf (include/net/sock.h,
  __sk_stream_memory_free), raised for a writer waiting for room to twice the congestion window
  (net/ipv4/tcp_input.c, tcp_check_space -> tcp_new_space -> tcp_sndbuf_expand) but not under
  memory pressure (tcp_should_expand_sndbuf); under pressure a socket is guaranteed
  tcp_wmem[0], more only while it uses less than the average (net/core/sock.c,
  __sk_mem_raise_allocated). An arena of a few dozen blocks shared by every connection is
  always under pressure by that measure, and octets past the peer's window cannot leave: what
  they are guaranteed is a segment. Without a shared arena the ring owns its storage and
  nothing is bounded.

- **A reservation is claimed by the service pass, not only at establishment.**
  `reserveBuffers()` runs once, when the connection becomes established, and takes what it
  can; `Tcp::restoreReservation()` asks again on every service pass, because both halves of
  the guarantee could be missed exactly once and never revisited — a connection that arrived
  while the reserving cap was full was given a reservation of zero, and one that arrived while
  the slab was empty was given a reservation it could not take.
- **Only a taken reservation holds a place.** `tcp.arenaReservingConnections` connections may
  keep their reservation (`Tcp::mayReserve`), and a connection counts among them once
  `reserveBuffers()` has given it one (`holdsReservation()`) - not before: a connection's rings
  start with no reservation (`TcpConnection::resetState`, and a slot never used). They used to
  start with one, and then an open in SYN-SENT or SYN-RECEIVED, holding no block, took a place:
  two unanswered opens (243 s of SYN retries) kept every established connection out with a cap
  of two, and one that queued into the whole arena left the others unable to queue an octet
  (`test_tcp_reserving`); and the connection asking at its third leg counted itself, finding one
  place fewer than the service pass after it. A handshake in the listen backlog is no connection
  and takes no place either, however long its peer keeps it alive by repeating its SYN (each
  SYN-ACK that draws restarts its timer, `Tcp::processHalfOpen`): its third leg asks like any
  other (`testAHandshakeKeptAliveTakesNoPlace`). Linux charges a handshake as little: a request
  sock's SYN-ACK is charged to no memory account (tcp_output.c, tcp_make_synack; sock.c,
  skb_set_owner_w), an open in SYN-SENT the one SYN it queues (tcp_connect), and a child starts
  with nothing reserved (sock.c, sk_clone_lock). Over `test_sim_tcp` and the option pairs
  (`test/net/SimOptions.hpp`) the
  give-ups went from 21 to 1 (the late reader's at 5 % loss, as before); 'scarce, ten clients'
  at 5 % loss ended at 15.5 s at the latest, not 202.7 s. On the clean wire the same cell went
  1.5 -> 3.5 s over IPv6 and 4.2 -> 2.4 s over IPv4: its time is the number of segments dropped
  inside the window for want of a block (below - every connection's window counts the same spare
  blocks), 8 -> 35 and 32 -> 20 there, which depends on which connections hold blocks when. The
  1.5 s was a lucky draw: at 29 transfer sizes from 100 000 to 200 000 octets (seed 1, IPv6) 13
  did not finish within the clean wire's 15 s while handshakes counted - a connection refused at
  its third leg held no receive block, its window shut, until the server's user timeout - and
  none since, median 3.5 s (`test_sim_tcp`, `tenClientsFinishAtOtherSizes`). Linux too drops
  in-window data when its memory is short (tcp_input.c, tcp_data_queue: tcp_try_rmem_schedule
  fails, TCPRcvQDrop), and RFC 9293 section 3.8.6 says as much of a large window ("If more data
  arrives than can be accepted, it will be discarded").
- **Failing to get a block is not an error.** A connection that cannot grow simply advertises
  a smaller receive window, or holds data in the send queue a little longer. That is ordinary
  TCP flow control, and it is only safe because the persist timer is correct: a zero window
  stalls a transfer until room appears and never kills it.
- **A window the arena cannot honour is not a zero window.** The receive window never moves
  its right edge left (`Tcp::receiveWindow`), so a receive ring that cannot get the blocks it
  was counting on refuses the data at RCV.NXT behind an open window, and holds nothing back
  (`TcpOutOfOrder::storable` with no room). The peer retransmits into it and counts that: it
  gives up at its retransmission limit (`tcpMaxRetries`, 102.7 s at a short round trip) or at its user
  timeout (`tcpUserTimeout`, 120 s without progress), whichever comes first - never by the
  persist timer. That is what ends a transfer in the scarce cells of `test_sim_tcp`, where
  send queues hold the arena that the other node cannot take from them.
- **An aborted connection keeps of the arena only the blocks its unread octets lie in.** When it
  ends in any way but in order (`Tcp::abort` -> `TcpConnection::abortBuffers`: a reset, the
  retransmission limit, the user timeout, keep-alive, FIN-WAIT-2's deadline, the link or the
  address gone, the application's `abort()`, an open that timed out or was refused), from any
  state - FIN-WAIT-1, CLOSING and LAST-ACK included, where the data before our FIN may still
  wait - its send queue goes back at once - what was never sent, what the peer never
  acknowledged, the reserved block - and the receive queue loses its
  reservation: each block goes back as the application reads the octets in it, the last with the
  last octet, though the handle is still held, and the connection no longer counts among the
  reserving ones (`holdsReservation()`, `tcp.arenaReservingConnections`). RFC 9293 section 3.10.4
  (ABORT) flushes "all segments queued for transmission ... or retransmission", and Linux ends a
  connection the same way (tcp_input.c, tcp_done_with_error: tcp_write_queue_purge, then
  tcp_done - the write queue alone). Both rings used to keep everything until the application
  released the handle: in seed 98 of `test_sim_tcp`'s 'scarce, late reader' (5 % loss, IPv4) a
  client connection the server reset at its retransmission limit held 13 of the client's 32
  blocks, 10976 octets it would never send, until its handle was released (`test_tcp_abort_purge`,
  each way a connection is aborted; that seed's result line is the same either way, peerRst at
  the retransmission limit). Nothing can be queued on it either: `send()` takes nothing and `sendSpace()` says 0,
  as everywhere `send()` takes nothing. An orderly close gives each ring's reservation back as
  its direction ends (below).
- **A direction that has ended keeps no reservation.** The send ring's goes when the application
  closes (RFC 9293 section 3.10.2: SEND after CLOSE is "connection closing"), the receive ring's
  when the peer's FIN comes (section 3.10.7.4, seventh step: after it, segment text is ignored),
  both when the application lets go of the handle (`TcpConnection::finishReservations`,
  `sendsMore()`, `receivesMore()`) - also an open let go in its handshake, which the next service
  pass aborts: a SYN-ACK before that pass established it, and its send ring took a reservation
  beside the cap's until then. What a ring still holds - octets not yet acknowledged, octets
  not yet read - stays, each block going back as that happens; the empty ring keeps none, and a block of
  the reservation that no octet lies in goes back at once (`ArenaRing::shrinkToReserved`). Octets not
  yet read stay only while somebody can read them: they go with the handle (`TcpConnection::stopReading`). So
  CLOSE-WAIT keeps the send ring's reservation (the application may still send), FIN-WAIT-1 and
  FIN-WAIT-2 the receive ring's (the peer may still send, a half-close), and CLOSING, LAST-ACK,
  TIME-WAIT and CLOSED none; with neither left the connection gives its place among the reserving
  ones up (`holdsReservation()`), and the next connection takes it on the next service pass. Both
  used to stay to the end of the close: LAST-ACK held both rings' reservation until the FIN was
  acknowledged, TIME-WAIT for its linger, a connection closed in order until its handle went - and
  a connection whose handle was gone, not counted among the reserving ones, kept its reservation
  beside the connections that took theirs in its place: more than the cap bounds the arena for
  (`test_tcp_reserving`, both shapes of reservation; `test_sim_arena_close`, the 10BASE-T1S
  device after the throughput matrix's mixed cell). Linux keeps no queue for a connection in
  TIME-WAIT (tcp_minisocks.c, tcp_time_wait) and flushes the receive queue of a socket its
  application closes (tcp.c, __tcp_close).
- **A connection whose peer has stopped delivering keeps its place only while nobody needs it.** Nothing
  heard from the peer for the connection's retransmission timeout (RFC 6298), nothing unacknowledged or queued,
  nothing unread (`Tcp::peerStopped`): when every place among the reserving connections is taken and another
  connection has none, the stopped one gives both rings' reservations back (`TcpConnection::idleReservations`) and
  the other takes the place and the blocks in the same pass (`Tcp::yieldPlace`). The stopped one, sending again,
  moves through the floor as a service connection does, and reserves again once a place is free; so only where the
  arena keeps a floor (`tcp.arenaFloorBlocks`). Kept, four uploads whose sender had stopped held four of the six places
  of a 2 x 6 arena for as long as they stayed open, and two of the uploads opened next got no reservation. Given back
  unasked, the blocks went to the rings of connections whose application reads nothing - they grow down to the floor -
  and four of six connections sending again moved nothing for 10 s beside two that took the floor
  (`test_sim_arena_close`). A connection with both directions ended, its FIN waiting behind octets it could not send
  yet, asks for no place: it can hold no reservation, and took one for nothing in every pass (`test_tcp_reserving`).
  Linux keeps no memory for an idle socket (include/net/sock.h, sk_mem_uncharge ->
  sk_mem_reclaim) but guarantees every socket tcp_rmem[0] / tcp_wmem[0] under pressure, idle or not
  (net/core/sock.c, __sk_mem_raise_allocated).
- **A peer that went away holds its connection's blocks as long as the connection lasts.** With
  the default traits it ends: with data or our FIN unacknowledged, at the retransmission limit - 102.7 s
  after the segment left at a round trip of a millisecond and less - or by the user timeout
  (`tcpUserTimeout`, 120 s) where it is longer than 34 ms; behind a window the peer keeps
  shut, by the user timeout; idle, by keep-alive after 50 s of silence (`tcpKeepaliveIdle`
  30 s, then `tcpKeepaliveProbes` probes `tcpKeepaliveInterval` apart); in FIN-WAIT-2 60 s
  after the peer's last acceptable segment, or the last one before the handle was released
  (`tcpFinWait2`); in TIME-WAIT, which holds no block,
  after 10 s (`tcpTimeWait`) or sooner when a new connection needs the slot.
  All but the last are aborts: from then on the connection holds only the blocks of what it
  received and nobody read (above). The user timeout counts in
  ESTABLISHED, CLOSE-WAIT, FIN-WAIT-1, CLOSING and LAST-ACK: CLOSING (both FINs crossed) was
  left out, and data queued there behind a window the peer had shut was probed for ever - the
  persist timer counts no retries - holding the slot for good once the peer fell silent
  (fuzz_tcp's way out). In SYN-RECEIVED the retransmission limit alone ends it, 243 s from a
  timer of 1 s. An open
  nobody answers holds its slot for 243 s, unless the caller gave it a deadline
  (`connect(..., timeout)`; `TcpClient`, 10 s). Sizing the arena for a link whose peers vanish
  under load means sizing it for that long.
- **`release()` and `block_bytes_of()` are the only two places in the stack where a mistake
  is memory corruption rather than a dropped packet.** Everywhere else failure degrades. Here
  a wrong index writes outside the arena's arrays, and since the arena is one static
  allocation what it lands in is another connection's queue — corrupt bytes on the wire with
  nothing to trace them to. Both are bounds-checked; the checks run per *block*, not per
  packet or per byte.
- Fixed-size blocks mean no external fragmentation, ever. The cost is internal waste of up to
  one block per queue.
- `peakInUse()` is the number to look at before resizing. Throughput only tells you whether
  a size *hurt*; the peak tells you how much of it was ever reached.

## Known limitations

- A queue is no longer contiguous, so anything wanting one flat span must go through
  `runAt`, which returns the contiguous run within a single block and is looped over.
- The arena is sized at compile time. There is no growth path at run time and deliberately so.

## See also

- [BufferPlan](BufferPlan.md) — where the RAM goes and why
- [Packet](Packet.md) — the pool the zero-copy receive path keeps segments in
- [Tcp](Tcp.md) — the only consumer
- `test/net/test_arena.cpp`, `test/net/test_arena_starvation.cpp`, `test/net/test_port_classes.cpp`

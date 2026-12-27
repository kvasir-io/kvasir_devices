# FaultInjection.hpp

## Purpose

Deliberate faults, so that the recovery paths real hardware almost never exercises get
exercised on purpose.

This device is full of recovery code — a 5 ms SPI soft recovery, a command-queue watchdog, a
send timeout, an RX batch stall detector, DHCP lease expiry, pool and staging-ring
exhaustion. Every one exists because a real failure was seen once, and almost none of them
runs during a normal test pass. That is the worst possible state for recovery code: the code
most likely to be wrong, and the least likely to be executed before it matters.

## Key types / API

| Name | Meaning |
|---|---|
| `enum class FaultKind` | what can be broken; each maps to exactly one recovery path |
| `fault_names()` | the kind↔name table, read in both directions |
| `faultName(FaultKind)` | name for a kind, or `"?"` |
| `faultFromName(std::string_view)` | kind for a name, or `FaultKind::none` |
| `FaultInjectorT<Enabled>` | `arm(kind, count, after = 0)`, `disarm()`, `armed(kind)`, `fire(kind)`; `consulted` |

The faults, and the path each is aimed at:

| Fault | Recovery path |
|---|---|
| `spi_wedge` | abandon an SPI transfer → 5 ms soft recovery |
| `cmd_q_stall` | a request that never completes → 250 ms command-queue watchdog + chip reset |
| `send_ok_lost` | swallow the frame's end → TX send-timeout path |
| `rx_stall` | stop the RX batch → RX batch watchdog |
| `rx_corrupt_len` | corrupt a frame length → bad-length flush + resync |
| `pool_exhaust` | hold every pool packet → allocation-failure paths |
| `table_full` | refuse a slot of a bounded table → that table's full path |
| `stage_overflow` | refuse to drain TX → staging-ring backpressure |
| `dhcp_expire` | expire the lease now → DHCP re-acquisition |
| `tx_drop` | silently drop TX frames → peer-driven retransmission |
| `rx_drop` | silently drop RX frames → our retransmission logic |

## How to use it

Faults are injected from the admin port and driven by `scripts/net_faults.py`, which is part
of `devcheck.sh`. Each test asserts **two** things: that the device recovered, and that the
specific recovery path actually *ran* — its counter moved. A recovery that silently did not
happen, because the fault never reached the code or because some other bound caught it first,
is a test failure, not a pass.

## Invariants & gotchas

- **Compiled out entirely unless `Traits::faultInjection` is true.** Every `armed()` call
  folds to `false` and the whole facility costs nothing. A release image cannot be told to
  break itself — the admin port is guarded by an address check and an optional clear-text
  token at most ([LineCommandServer](LineCommandServer.md#who-may-ask)), and a device that can
  be asked to drop frames on request has no business doing so in the field.
- One table drives both directions, so the admin port cannot accept a name the log then
  prints differently.
- An unknown name resolves to `FaultKind::none`, never to a real fault. "A typo arms
  something else" is the worst possible behaviour for a facility whose job is to break the
  device.

## What one count is

`arm(kind, n)` fires on the next *n* opportunities, and every link driver counts the same kind
of opportunity: an **event**, the thing the recovery path exists for - never a poll pass or a
look at a status bit. So a count means the same on a slow loop and a fast one, in a sanitize
image and a release one.

| fault | one count is | asked (`armed()`) | used up (`fire()`) |
|---|---|---|---|
| `spi_wedge` | one abandoned transfer | - | where the transfer would start |
| `cmd_q_stall` | one stall of the command queue, held until its watchdog answers: the next request the queue hands to the bus is put in flight and never completes | every pass of the queue engine | at the queue watchdog (W5500Raw, Tc6Raw, Ch390Raw: 250 ms of that request in flight) |
| `send_ok_lost` | one transmit completion that never shows, held until the transmit deadline answers | every look at the completion | at the deadline |
| `rx_stall` | one receive turn left open | - | where the turn would end |
| `rx_corrupt_len` | one corrupted record length | - | where the length is read |
| `tx_drop`, `rx_drop` | one frame | - | where the frame is handed over - on every receive path: the radio's frames met inside a blocking ioctl wait (`Cyw43Raw::onData`) too, else they end a silent-link verdict the fault is meant to hold |
| `pool_exhaust`, `stage_overflow` | one refused allocation / push | - | at the allocation / push |
| `table_full` | one refused slot | - | where a table hands one out (below, "The k-th allocation") |
| `dhcp_expire` | one service pass of the DHCPv4 client: the lease it holds then expires | - | at that pass, held lease or not |

### The k-th allocation

`arm(kind, count, after)` lets `after` consultations of the kind pass before the first firing, and `consulted`
counts every `fire()` of the armed kind, fired or not (`armed()` is not one). So a test finds every refusal a
scenario can meet: it runs the scenario armed with a count of 0 - nothing fires, `consulted` is the number of
places C - and then C more times, armed with `count = 1, after = k` for k in 0 .. C-1. A fault still letting
consultations pass is not `armed()` yet.

`table_full` is asked where a bounded table hands out a slot: an arena block (`BufferArena::acquire`), a connection
(`Tcp::alloc`), a listen-backlog entry (`Tcp::passiveOpen`), a place to park a frame for its neighbour
(`NeighborCache::mayPark`), a UDP socket (`NetStack::udpBind`), a DNS query (`DnsClient::allocate`). A refusal takes
the table's real full path and is counted where a full table counts: a fault refuses nothing a full table could
not. Not consulted: the reassembly contexts (a busy table
gives up its oldest datagram, it never refuses), the DHCP servers' leases (a client keeps the lease it holds).

`test/net/test_fault_points.cpp` sweeps `pool_exhaust`, `table_full` and `stage_overflow` (the test board's frames
pass a staging ring of one slot, `TcpLossBoard.hpp`) that way over two connections (one with SACK and losses both
ways, one without SACK and data of the peer's only, furthest first) and one round of services (a UDP socket, a frame
parked for a new neighbour, a fragmented datagram, a DNS question). Every run has to finish by itself, hold nothing
afterwards - the census of every bounded table (`NetFuzz::censusOf`, `test/net/HostEnvironment.hpp`) equal to the
one before - and owe no acknowledgement longer than the delay.

Where the two faults that have to outlast a deadline are asked and used up, per driver:

| driver | `cmd_q_stall` | `send_ok_lost`: what is withheld, and its deadline |
|---|---|---|
| `W5500Raw` | `processCommandQ` / the 250 ms command-queue watchdog in `poll()` | Sn_TX_RD at the SEND's end (`txCheckSent`) / the 20 ms send timeout |
| `Tc6Raw` | `processCommandQ` / the 250 ms command-queue watchdog in `poll()` | the transmit credit of every footer / the 5 s transmit-stall deadline |
| `Ch390Raw` | `processCommandQ` / the 250 ms command-queue watchdog in `poll()` | TCR.TXREQ reading clear / the 500 ms transmit deadline |
| `Cyw43Raw` | not consumed (no command queue) | the bus credit for staged frames (`drainStaged`) / the 2 s transmit-stall bound |

Consequences worth knowing:

- An armed `send_ok_lost` with nothing to send waits for a frame, and an armed `cmd_q_stall`
  waits for a queued command: only the event uses the count up.
- The queue watchdog counts only the time a request has been in flight, never the gaps
  between the application's `poll()` calls: the stall starts when its request goes to the bus,
  and the application may stay away from `poll()` before that as long as it likes. On a master
  with no completion interrupt (the SAM's) the driver looks for the request's end before it
  judges, so a request that ended in a gap is no stall either, and a data part that a look in
  the gap's last moment (the application's `turn()`) put on the bus is in flight from the
  first pass that sees it there.
- The bounds are ordered so that the one named above answers first: the soft resync of
  W5500Raw and Ch390Raw stands aside while a `cmd_q_stall` is armed, and a chain's or
  transaction's own bound only judges one whose next steps are no longer queued - one held by
  the stalled request is the queue's. Where another bound's chip reset does come first, the
  count stays armed, and the bring-up that reset starts queues commands that hold the stall
  until the queue watchdog answers.
- On W5500Raw a chain confirms the previous chain's last SEND, so the SEND whose end is
  lost is the one before the next frame, and that next frame - already written into the chip
  behind the unconfirmed SEND - is dropped with it: one count costs two frames.

W5500Raw, Tc6Raw and Cyw43Raw used to take one count per look (a poll pass for
`cmd_q_stall`, a status read or a footer for `send_ok_lost`): *n* had to span the deadline at
the loop's speed, and a faster loop broke the fault suite each time the loop got cheaper.

## Known limitations

- One fault armed at a time.
- Faults are counted, not scheduled: a count is a number of events, not a rate or a duration.

## See also

- [Drivers](Drivers.md) — the recovery paths themselves
- `scripts/net_faults.py`, `scripts/devcheck.sh`
- `test/net/test_text_and_null_variants.cpp` — the name table and the compiled-out injector
- `test/net/test_w5500_raw.cpp`, `test_tc6_datapath.cpp`, `test_ch390_raw.cpp`,
  `test_cyw43_transmit_stall.cpp` — one count, one event: each fault fires once at its
  deadline, a second count is a second event, and an armed fault waits for its event

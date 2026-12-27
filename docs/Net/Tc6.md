# TC6 / LAN8650 — 10BASE-T1S MAC-PHY

> **Runs on a LAN8651 (RP2350 host).** Bring-up is clean:
> `tc6: ready (revision 2, ...)`, IPv6 link-local formed, a DAD
> probe on the wire. So the PHYID check, the DEVID read, the undocumented OTP trim
> arithmetic and the whole vendor register sequence are confirmed against a real part —
> the half of this driver no host test can reach, because the host test feeds it canned
> answers. Past bring-up, the data path has carried the device suites, frames that end on
> a chunk edge and multi-megabyte TCP in both directions against a peer on the segment,
> and PLCA has run with the device as a follower.
>
> Still not verified: the timing constants, the PLCA coordinator role, burst mode and
> coordinator-loss recovery. See [What is not verified](#what-is-not-verified).

## Purpose

`Kvasir::Tc6::Tc6Raw` is one of the four link drivers in this tree, alongside
[W5500Raw](W5500Raw.md), [Cyw43](Cyw43.md) and [Ch390Raw](Ch390Raw.md). It implements the same
[driver contract](Drivers.md) — owns a `NetStack`, feeds it received frames, drains
staged frames onto SPI, re-exports the handle API — over the OPEN Alliance
10BASE-T1x MAC-PHY Serial Interface, usually called TC6.

The medium is 10BASE-T1S: 10 Mbit/s, half duplex, single twisted pair, and **shared**.
A segment is a multidrop bus with up to eight or so nodes on it, not a point-to-point
link, which is the single most important thing to keep in mind when reading anything
about performance here.

## Files

| File | What it is |
|---|---|
| `Tc6/Tc6Protocol.hpp` | The wire protocol. The three 32-bit words on this bus, parity, register addressing, MMS0. Pure, constexpr, no hardware. |
| `Tc6/Tc6Raw.hpp` | The driver: chunk pump, reassembly, staging ring, command queue, poll loop, health. |
| `Tc6/Lan8650Registers.hpp` | The LAN8650's own register map, plus the vendor default-configuration table. |
| `Tc6/Lan8650BringUp.hpp` | The bring-up sequence as a state machine with no I/O. |
| `Tc6/Lan8650.hpp` | The chip policy and the `Lan8650Raw` alias. What an application includes. |
| `test/net/test_tc6_lan8650.cpp` | Host tests for the protocol words and the whole bring-up sequence. |
| `test/net/Lan8650Model.hpp` | The chip's registers as a model; `test_tc6_lan8650_model.cpp` runs the driver on it. |

The split is the point: a second TC6 part would be a second `Lan8650*.hpp` and would
reuse `Tc6Protocol.hpp` and `Tc6Raw.hpp` unchanged.

## Key types / API

```cpp
using Eth = Kvasir::Tc6::Lan8650Raw<Clock, Spi, HW::Pin::eth_cs, HW::Pin::eth_rst, NetCfg>;
```

The application-facing half is identical to the other drivers — `poll()`, `ready()`,
`openUdp`, `tcpListen`, `accept`, `connectTcp`, `joinMulticast`, `leaveMulticast`,
`host`, `stack`, `txStage`, `health()`, `healthy()`, `faults()`. Two extras:

```cpp
bool         linkUp() const;         // see "ready() is not linkUp()" below
std::uint8_t chipRevision() const;   // read from DEVID during bring-up

// The link options the chip is configured with. They START as the
// compiled-in NetCfg::tc6Link and may be REPLACED at runtime:
// configureLink() stores the new options and re-runs bring-up, which is
// the only code that writes the PLCA and cut-through registers. The chip is
// unconfigured for a few milliseconds and frames in its buffers are lost -
// TCP retransmits, UDP tolerates it, the same contract as SYNC loss.
// Host-tested (test_tc6_datapath, mutation-verified); it is what lets a PLCA
// measurement compare settings without a reflash.
LinkConfiguration const& linkOptions() const;
void                     configureLink(LinkConfiguration const& options);
```

A transmit loss asked for by fault injection is `injected_drops`, apart from `stage_drops` (the
staging ring refused the frame), as on the other drivers.

`health()` also carries five accounting counters beyond the error ones:
`chunks` (data-path chunks clocked), `chunks_tx` and `chunks_rx` (chunks that
carried payload in each direction) and `exchanges` (SPI exchanges, one CS_N
each, carrying up to `chunksPerExchange` chunks). They exist to turn a
throughput number into a per-chunk cost - counted, so no placement sweep - and
they are what measured the ~70 us/exchange figure below; `chunks / exchanges`
is the batch the traffic actually filled. The fifth, `credit_polls`, counts the
exchanges made only to ask whether transmit credit is back, with a frame staged
and none left - at most one every `Timing::backpressurePoll`, so n polls of one wait
span at least n - 1 of them.

`DriverTraits::chunksPerExchange` (default 16) is how many data chunks one
exchange may carry - "Multiple Ethernet data frames may be transmitted under a
single CS_N assertion" (LAN8650/1 DS60001734F 5.1), control transactions keep a
CS_N of their own. A batch is as many chunks as the transmit credits fill, then
idle chunks up to what the last footer said is waiting (RCA), at least one;
each chunk's footer is taken in order (a corrupt one costs its chunk, a lost
SYNC ends the batch). The measured table is at `DefaultTraits` in Tc6Raw.hpp:
16 against 1 took UDP receive from 5.6 to 9.4 Mbit/s and TCP upload from ~4 to
~8.8, and all but removed the receive-buffer overflows.

`NetCfg` may declare one optional member beyond the usual ones:

```cpp
static constexpr Kvasir::Tc6::LinkOptions tc6Link{
    .plca = {.enable = true, .nodeIdentifier = 0, .nodeCount = 8},
    .transmitCutThrough = false,
    .receiveCutThrough  = false,
};
```

Omit it and the chip runs plain CSMA/CD with store-and-forward, which is the safe
default — see [PLCA](#plca) below.

## How it works

### One transaction type

TC6 has no read and no write on the data path. It has one operation: a full-duplex
68-byte **chunk** exchange. MOSI carries a 4-byte header and 64 payload bytes; MISO
carries 64 payload bytes and a 4-byte footer. Both directions always move together.

Two consequences shape the whole driver:

* **There is no RX/TX arbitration problem.** The starvation traps that dominate
  `W5500_raw.hpp`'s poll loop — one RX turn draining the whole ring while one TX turn
  sends one frame — cannot arise, because transmitting *is* receiving.
* **Receiving costs a transaction even when nothing has arrived.** The only way to learn
  that a frame is waiting is to exchange a chunk and read `RBA` out of the footer. This
  is why `Timing::idlePoll` exists.

Frames are split across chunks: the first has `SV` set, the last has `EV` and names the
final valid byte, everything between is a continuation.

### Copy at the chunk boundary

Both other drivers land bus data directly inside a pool packet. This one cannot: the
footer sits immediately after the payload in the same buffer, so a DMA aimed into a
packet would write four bytes of footer past every chunk. The payload is copied out of
a chunk buffer into the packet instead, 64 bytes at a time.

That is ~1.25 MB/s of `memcpy` at line rate, which is nothing on this part. Everything
above the chunk boundary is still zero-copy — a received datagram lives in one pool slot
all the way to the application, and a transmitted frame is never copied except into the
chunk being clocked out.

### Bring-up as a state machine

Starting a LAN8650 takes about sixty control transactions in a fixed order, several of
which are computed from values read out of the chip's OTP. Written as continuations that
would be sixty functions; written as a blocking loop — what the vendor library does — it
would not fit a driver that must never block.

So `Lan8650::BringUp` answers one question repeatedly: *given everything you have been
told so far, what is the next control transaction?* The driver performs it and hands back
what the chip returned.

```cpp
BringUp bringUp{options};
while(auto operation = bringUp.next()) {
    bringUp.complete(perform(*operation));
}
```

The sequence is therefore a pure function of the chip's answers, and
`test_tc6_lan8650.cpp` drives the whole thing against a simulated chip — checking the
ordering, the computed trim values against numbers derived by hand from the vendor
source, and every failure path — with no board attached.

### Provenance of the register writes

`Lan8650Registers.hpp::DefaultConfiguration` and the trim computation in
`Lan8650BringUp.hpp` come from Microchip's reference driver (`oa-tc6-lib`,
`tc6-regs.c`). **None of it is in the data sheet**; the values, their order and the trim
formulas are Microchip's AN1760 (DS60001760). Most of these registers have no
published meaning; the trim procedure reads factory calibration out of OTP and applies
it to five analogue configuration registers, and a part that skips it is out of
specification on the wire.

They are transcribed as data and arithmetic, deliberately keeping the vendor's own
expressions — including one that truncates a read to eight bits before masking it with
`0xC0C0`, which looks like a mistake and is reproduced exactly, because that arithmetic
is what is validated on silicon and nothing else is.

### Deliberate departures from the vendor driver

| | Vendor | Here | Why |
|---|---|---|---|
| `CONFIG0.PROTE` | set | clear | Protected control transactions follow every word with its ones' complement. This driver's control path sends plain words; a `static_assert` binds the two together. |
| `MAC_NCFGR.RFCS` | not set | set | Without it the MAC forwards the 4-byte frame check sequence to the host and every frame arrives four bytes longer than it is. |
| `MAC_NCFGR.CAF` | optional | always | The hardware address filter is off and the stack filters in software — the same posture as the other two drivers, and required because IPv6 NDP arrives on `33:33:…` multicast that changes as addresses change. |
| Footer parity | not checked | checked | A footer that fails its own parity is a corrupt word; believing its credit count or frame boundaries desynchronises reassembly. |
| The trims' reads | once, under `PROTE` | twice | With `PROTE` clear the value of a read has no second copy, and a trim holds until the next reset. |
| Control echo | not checked | checked | The chip repeats our command header in the second MISO word, and a write's data in the third. Comparing them is a free end-to-end check that the bus is wired and clocked correctly — the most useful diagnostic there is on a board nobody has tested. |

### PLCA

PLCA (IEEE 802.3 Clause 148) replaces collisions with a rotation of transmit
opportunities. Node 0 is the coordinator and sends the beacon; everyone else follows.
It is strictly better than CSMA/CD on a multidrop segment — and it only works if
**every** node agrees on the node count and holds a **distinct** identifier.

That is why the default is CSMA/CD. Enabling PLCA without knowing what else is on the
wire produces a segment that is worse than no PLCA at all.

With PLCA enabled and no beacon the chip runs CSMA/CD, and collision detection must be on
then (data sheet 8.5): the driver writes CDCTL0 whenever the link poll finds `PLCA_STS.PST`
changed, off with the beacon, on without it.

### `ready()` is not `linkUp()`

`ready()` means the chip is configured and holding `SYNC` — the point at which the stack
may run. `linkUp()` means the medium is usable, which with PLCA enabled follows the
beacon.

They are deliberately separate. A PLCA follower that boots before its coordinator has no
beacon yet; gating `ready()` on that would mean the device never runs DHCP and looks dead
rather than merely unattached. With PLCA disabled there is no link state on a shared bus
at all, and `linkUp()` is always true.

## Invariants & gotchas

* **Every wait is bounded**, inherited from `W5500_raw.hpp` and for the same reason: a
  state machine that waits for a bit "until it appears" turns one lost SPI completion
  into a permanently dead device that still looks alive. The command queue, both
  transaction types, reset completion and the whole bring-up each have a deadline, and
  each reports through `health()` when it fires.
* **The command watchdog counts time in flight, not the gaps between polls.** It measures how
  long the request in flight has been on the bus (`inFlightSince_`); a queue that holds work
  with nothing in flight waits for the next `poll()`, however long the application stays away.
  The transaction bounds judge only a transaction with nothing of it left in the queue (its
  continuation lost). Measured from the last command that retired, 6 s between two polls with
  a register read queued counted a stall and re-initialised a healthy chip
  (`test_tc6_datapath`). `poll()` looks for the end of the exchange in flight before the
  watchdog judges (`SPI::pollCompletion()`, `SPI/QueuedFront.hpp`): a master with no
  completion interrupt - the SAM's Sercom_SPIQueued (chip_atsam_common) - leaves an exchange
  that ended while the application was away in flight until somebody looks. An exchange is one
  part on a bus whose CS is the driver's, so any look that finds an end - this one or the
  application's `turn()` - ends it. A request that never ends is still a stall 250 ms after it
  went out. Where an interrupt finds the end the master has no look and the driver no code for
  it. The bring-up deadlines are wall time still.
* **The transmit verdict is the footers'.** A staged frame with no credit and no chunk out
  for 5 s (`tx_stalls`) is judged on footers read past that deadline - those of an exchange
  begun after it - not on the clock of the pass. Judged at the top of the first pass back, on
  the footers of the pass before the gap, 6 s away from `poll()` re-initialised a chip whose
  next footer granted credit (`test_tc6_datapath`). After a gap the first pass back exchanges
  and an idle pass after it judges; polled steadily, the verdict costs one exchange.
* **A transmit episode is one chip's.** The transmit watch - its deadline, the question
  it asks every 250 ms (STATS8, then OA_BUFSTS), the probes it counted and whether the
  footers' missing credit was said - starts over at each unit of progress and at each
  bring-up (`startTransmitEpisode`). Kept from the chip before a re-initialisation, its
  question was overdue: a frame staged while the chip came up had the new chip's first
  pass, before one chunk was exchanged, ask the stall questions and say "footers reported
  no transmit credit" about footers that had granted none yet (`test_tc6_datapath`).
* **Bring-up retries rather than latching.** A corrupt read of `PHYID` looks exactly like
  the wrong chip. Genuinely wrong silicon therefore retries every second for ever, which
  is visible in `bringup_failures` and in the log, rather than silently giving up.
* **`SYNC` clearing means the chip reset itself.** It can only be cleared by a reset, so
  seeing it clear in a footer forces a full re-initialisation.
* **`0xC0000001` is no footer.** A header the chip received with bad parity is answered with
  that constant to the end of the transaction (TC6 7.5.1): `HDRB` set and `SYNC` clear, which
  is not the chip's `SYNC`. It costs the exchange (`header_bad`, once); the frame begun is
  sent again from its start. Read as a footer it said "SYNC lost" and reset a healthy chip.
* **A control write is done when its data came back.** Without PROTE the chip writes a value as
  it arrived, and only the echo of the data tells (TC6 7.4.2, 7.4.4). The bring-up repeats a
  write whose echo differs; where the wrong bit turned PROTE on, the chip refuses the repeat
  too, and the bring-up's deadline resets it.
* **A read's value has no second copy** without PROTE, so what must not rest on one word is read
  twice. The bring-up reads everything the trims are computed from - the three OTP values and the
  five registers - in two rounds, and a difference in a bit that is used fails it
  (`bringup_failures`, "the trim values read differently twice"): the chip is reset and all of it
  starts over a second later. A trim register the vendor's arithmetic keeps nothing of but two
  bits is compared in those two. Believed at once, one bit turned over on the bus left the
  transceiver trimmed wrong until the next reset. The other reads of the bring-up (`PHYID`, `DEVID`,
  the `CONFIG0` read back) can only refuse a good chip, which is asked again.
* **An error only a reset ends is answered with one.** `STATUS1` has four bits of which the data
  sheet says "the host controller must perform a hardware or software reset of the device"
  (DS60001734F 11.1.7): `BUSER`, `FSMSTER`, `TXNER`, `RXNER`; with the last two "the transfer of
  Ethernet frames through the device is halted" (4.6.2) while the bus and its footers go on. A
  reset leaves them masked (11.1.10), so the bring-up unmasks these four, and no other, in
  `IMASK1`: they raise `EXST`. `STATUS1` is read behind every `STATUS0` read `EXST` asks for,
  because a halted receiver on a busy segment has `RXBOE` in every one; an error is read a second
  time before it is believed (a bit turned over on the bus must not reset a chip that is well),
  counted (`chip_errors`), and the chip re-initialised, which clears `STATUS1`. An error that is
  back within `Timing::chipErrorRestartInterval` (1 s) of the last such restart waits for the rest
  of it, masked, with the chip running as well as it still can: a chip whose error returns at once
  is reset once a second, not kept in its bring-up, and in use for the rest of the time where the
  error leaves it frames. It is never given up. Connections come through as through a reset of the
  chip's own (`test_tc6_lan8650_model`).
* **The SPI bus cannot be the bottleneck.** 25 MHz is the part's documented maximum;
  at the 20.83 MHz the PL022's even divisors give at 250 MHz, one chunk carries 64 bytes
  in 26 µs — 19.7 Mbit/s of payload capacity against a 10 Mbit/s medium. Tuning the bus
  clock here is pointless.
* **Traits sized for the W5500 are wrong for this link.** A T1S build wants receive
  windows of about 4 KiB where a W5500 build may use 16 KiB, because at 10 Mbit/s a 5 ms
  round trip holds about 6 KB in flight *across the whole segment*.

## What is not verified

Bring-up and the data path are verified (see the note at the top). What is still open
below is written from the data sheet and the vendor source; the struck items have since
been settled.

* The four errors of `STATUS1` and the restart they cause, and the second reading of the trims:
  run on a model of the chip only. A part has never been seen to set one of the four.
* The constants in `Tc6::Timing`. `backpressurePoll` (50 µs) has been measured on a PLCA
  segment and holds (10 µs was worth ~1 % of bulk transmit, because credits are discovered
  by the footer of every exchange during a drain); `idlePoll` (200 µs) is still underived.
  Neither caused the receive-buffer overflows they were once blamed for: those were
  measured to be a ceiling effect, not a cadence one — see below. The rest of the table is
  still underived.
* SPI mode. Mode 0 is what the data sheet describes ("on the rising edge of SCLK the data
  is captured", SCLK idle low in figure 5-1) and mode 0 is what brought the part up.
  Mode 3 samples on the same edge and differs only in idle level, and would recover the
  PL022's back-to-back clocking — worth ~12 % on the W5500. Still untried.
* The bus clock, drive strength and slew, which are the application's board
  configuration. A clock set far below the part's 25 MHz maximum (as a board on flying
  leads needs) makes the bus the bottleneck rather than the wire: check the SPI clock
  before taking any throughput number from this backend (the batching table at
  `DefaultTraits` was measured at 15.6 MHz).
* ~~Whether one chunk per CS assertion is enough~~ — it was not: the per-exchange
  software cost (~70 us on an RP2350 at 250 MHz, from the `chunks` and `exchanges`
  counters) exceeded the wire's ~52 us a chunk, so the receive buffer overflowed at line
  rate. Hence the batching (`chunksPerExchange`, see above).
* ~~Anything past bring-up~~ — the data path has run against silicon and a peer: the
  device suites, the chunk-edge cases, and multi-megabyte TCP in both directions.
* ~~PLCA in any form~~ — verified on a three-node segment (two EVB-LAN8670-USB adapters
  plus the device as follower, node id 2), enabled at runtime via `configureLink`. The
  beacon is reported through `linkUp()` and TCP ran loss-free. Not yet exercised: the
  device as PLCA *coordinator*, burst mode, and coordinator-loss recovery.

### The receive window fits the chip's buffer

The LAN8650 holds every frame it has received and not yet handed over in one 8 kB SRAM, shared with
the frames waiting to be sent and the structures that queue both (data sheet DS60001734F 4.6.2.1:
2 k words of 32 data bits). The transmit side keeps 48 buffers of the 64-byte block payload with
nothing queued (11.1.8, OA_BUFSTS.TXC's reset value; 11.6.1 QTXCFG.BUFSZ): 3072 bytes. The data sheet
does not size the receive side; read on the part it holds **48 buffers of 64 bytes** too, 3072 bytes
(the rest of the SRAM, 5120 bytes, was the bound taken before). How: the device's loop held (by a
command of the application) while numbered UDP datagrams arrived, then what came out counted - 48 frames
of 64 octets, 12 of 246, 5 of 518, 4 of 746, 2 of 1046, 2 of 1518 (one when an ACK came with them),
RXBOE once per burst. A full frame takes 24 buffers of 64 (1514 octets and the check sequence; with
32-byte buffers 48 of 32, not measured): **two full frames** (`Lan8650::receiveBufferFrames`,
`Lan8650Registers.hpp`).

What the TCP receive window lets the peers send beyond that, while the driver has not read the chip
yet, the chip drops (RXBOE below, `data_path`) and TCP repairs at its retransmission timer. Tc6Raw
asserts the window fits (`Device::receiveBufferBytes`, as W5500Raw and Ch390Raw assert it of their
rings: [NetTraits](NetTraits.md) `tcpWindowFrames`); a traits set for a T1S node shares the buffer
with `tcp.linkRxBytes = 2 * 1448` or keeps `tcp.rxBytes` within two of the smallest full segments.
A ring of two frames also asks for `tcp.linkRxFills = Lan8650::receiveBufferFills`, the time the line
takes to fill those 3072 bytes (2458 us at 10 Mbit/s). That is also what an application's own work may
take between two polls: while the loop is away for longer, a line that stays busy fills the buffer, and
every frame after that is lost until the next read (`data_path`). TCP repairs it, a datagram is gone. A
loop with longer turns of its own gives the driver a poll in between, or lives with the loss; a build
that runs several times slower (the sanitizers) loses frames where the release build loses none.
A poll that ends on its budget with receive
blocks waiting (RBA) tells TCP so (`Tcp::ringLeftUnread`): the buffer starts out full then, however
soon the next poll comes, and [TCP](Tcp.md) keeps one of the two frames free.
While uploads take turns on it, the driver has TCP tell the turn a frame freed before it reads the
next one (`Tcp::tellTurns`), in the exchange that brings that one's first chunks. Reading a full
frame takes about as long as the line needs for the next: told behind both, the two next turns left
together, their two segments came back to back again, and the line stood still while the second was
read (`test_application_shapes`, `test_sim_both_directions`).
It has a price where something else wants the line. Uploads and downloads that fill it together
share it differently: the uploads get more and the downloads that much less, about a tenth with eight
of each, the sum unchanged. And an echo beside uploads that fill the line waits about a full frame's
time on it longer (1.2 ms), while the uploads move as much beside it as before.
Such a poll goes on for as long as the line does not pause, so beside datagrams TCP keeps a frame
free only after a poll that read for longer than `tcpLinkRxFills` for each segment and a sixteenth of
it (154 us) for each other frame: a device that keeps up takes about 1.4 ms for a full frame.
(`2 * 1460` where the traits switch timestamps off: the buffer is counted in frames of the traits'
full segment, and 2896 octets are one of those, half the throughput.)

### RXBOE is a ceiling, not a defect

Measured with one chunk per exchange, before exchanges were batched.

`STATUS0 0x08` — the chip's receive buffer overflowing — is the loudest thing in the log
under load, and it was assumed to mean the driver was not draining chunks fast enough.
It does not. Offered UDP at a fixed rate into the device, counting `drv.data_path`:

| offered | device RX | loss | RXBOE events |
|---|---|---|---|
| 4 Mbit/s | 4.00 | 0.0 % | **0** |
| 6 Mbit/s | 6.00 | 0.0 % | 1 |
| 8 Mbit/s | 7.98 | 0.2 % | 19 |
| 12 Mbit/s | 7.95 | 28.1 % | 1385 |
| 20 Mbit/s | 7.95 | 28.2 % | 1385 |

Below the device's ~7.95 Mbit/s ceiling it never fires; above it the delivered rate is
flat and the overflow count is how the excess is reported. For 1024-byte payloads the
medium's usable rate after preamble and interframe gap is ~9.4 Mbit/s, so the receiver
is at ~85 % of what the wire can deliver. A test that paces UDP at 20 Mbit/s — twice line
rate — provokes this deliberately.

What WAS wrong is that each event wrote a log line: 1385 of them in eight seconds, so an
overloaded device spent its time reporting that it was overloaded. The counter is the
reporting channel (`dataPathErrors` in `health()`: exact, and a test can assert on it);
the log now says "it started" once per episode and rearms after five quiet seconds.
Those seconds are timed from the errors themselves (an episode ends 5 s after its last
one). The rearm once waited for a STATUS0 read that showed no error, and the reads
behind EXST on a link at its ceiling are the errors: after the first episode, none was
said again (`test_tc6_datapath`).

Testing it also needs a way to reach the segment from the host. A 10BASE-T1S wire does
not go into an RJ45, so a host-side device suite needs either a T1S-to-host adapter (an
EVB-LAN8670-USB makes the host an ordinary node on the segment, at which point
everything works unchanged) or a second node to talk to. What a suite for this link
has to judge: bring-up, footer parity, control-echo, SYNC stability and frames that land
on a chunk boundary.

## See also

* [Drivers](Drivers.md) — the contract this implements.
* [W5500Raw](W5500Raw.md) — the wired reference implementation and where the poll-loop
  and bounded-wait lessons come from.
* [Cyw43](Cyw43.md) — the other driver with a long chip-specific bring-up.
* [NetStack](NetStack.md), [Packet](Packet.md), [TxStagingRing](TxStagingRing.md).

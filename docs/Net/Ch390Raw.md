# Ch390Raw

## Purpose

`Ch390Raw` drives a WCH CH390H or CH390D — a 10/100 Ethernet MAC and PHY behind SPI — as a raw
frame pipe under the software stack (`Kvasir::Net::NetStack`). It has the same place and the same
application API as [W5500Raw](W5500Raw.md) and [Tc6Raw](Tc6.md); see the
[driver contract](Drivers.md).

The chip stores received frames as *records* in a 13 KiB ring of its own memory and takes
frames to send through a 3 KiB buffer. Everything is reached through one-byte registers and two
"memory" registers that stream. The driver does not use the chip's interrupt or reset pins: it
polls, and it resets the chip through a register.

## Files

| File | What it is |
|---|---|
| [`Ch390/Ch390Raw.hpp`](../../src/kvasir/Net/drivers/Ch390/Ch390Raw.hpp) | the driver: step queue, bring-up, receive, transmit, recovery, the application API |
| [`Ch390/Ch390Registers.hpp`](../../src/kvasir/Net/drivers/Ch390/Ch390Registers.hpp) | register addresses and bits, the SPI command byte, the memory layout, the record format |
| [`test/net/Ch390Harness.hpp`](../../test/net/Ch390Harness.hpp) | a register-level model of the chip and a fake SPI master, for the host |
| [`test/net/test_ch390_raw.cpp`](../../test/net/test_ch390_raw.cpp) | the driver against the model |
| [`test/net_fuzz/fuzz_ch390.cpp`](../../test/net_fuzz/fuzz_ch390.cpp) | the driver against a chip that answers anything |

Sources: the CH390 datasheet (CH390DS1 V1.8) for every address, bit, reset value and time — the
code cites the section per item. A few behaviours are not in the datasheet and come from the
manufacturer's own reference driver; they are marked "vendor driver" in the code and listed
under [What is not verified](#what-is-not-verified).

## Key types / API

```cpp
namespace Kvasir::Ch390 {

struct Timing { /* every wait and every deadline, as std::chrono durations */ };

struct DefaultTraits {
    static constexpr int    receiveBatchFrames      = 8;
    static constexpr int    transmitBatchFrames     = 4;
    static constexpr int    readyWithoutRecordLimit = 64;
    static constexpr bool   pauseFrames             = true;   // flow control, below
    static constexpr Timing timings{};
};

template<typename Clock_, typename SPI, typename Cs, typename Config_,
         typename DriverTraits = DefaultTraits>
struct Ch390Raw {
    Stack                     stack;   // takes the key
    Kvasir::Net::HostContext<Traits>& host{stack.host};

    explicit Ch390Raw(Kvasir::Net::SecretKey key);   // the stack's 128-bit secret (Isn.hpp)

    void poll();                 // pump the bus and the stack; call every loop iteration
    bool ready() const;          // configured, and the link is up
    Kvasir::Link link() const;   // answering / starting

    Health health() const;       // the counters below
    bool   healthy() const;

    UdpSocket openUdp(std::uint16_t port, Kvasir::Net::PortClass = bulk);
    bool      joinMulticast(Kvasir::Net::IpAddr group);
    bool      leaveMulticast(Kvasir::Net::IpAddr group);
    TcpStream connectTcp(Kvasir::Net::IpAddr, std::uint16_t port, Kvasir::Net::PortClass = bulk,
                         std::chrono::milliseconds connectTimeout = 0);
    bool      tcpListen(std::uint16_t port, Kvasir::Net::PortClass = bulk);
    TcpStream accept(std::uint16_t port);
};

}
```

`SPI` is a queued SPI master (kvasir_devices `SPI/QueuedFront.hpp` shape); the application's
loop calls its `turn()`. `Cs` is the chip-select pin, driven by the driver. `Config` is the
usual one (`mac`, `ipConfig`, `hostname`, `Traits`) plus **`spiCeiling`**, the fastest SCK the
board gives the chip; the driver asks for SPI mode 3.

On an RP2040/RP2350 the master can also be the PIO one (chip_rp_common `PioSpiQueued.hpp`, the
same queued shape, DMA both ways): mode 3 at clk_sys divided by a whole number of machine
cycles a bit (3 to 16, no fractional divider), MISO sampled during the next bit at the cycle the
board's configured MISO round trip leaves inside it. It reaches the chip's typical 50 MHz (CH390DS1
V1.8, 9.4.1, Table 9-5, T1: 50 typical, 72 at most) as 150 MHz / 3 or 250 MHz / 5, a rate a
PL022 does not have there: its prescaler divides by an even number only (PL022 TRM DDI0194H,
2.2.3), which leaves 62.5, 41.67 and 31.25 MHz at 250 MHz.
`spiCeiling` is then the PIO rate.

A board with a slower bus or a different part overrides one field:

```cpp
struct MyTraits : Kvasir::Ch390::DefaultTraits {
    static constexpr Kvasir::Ch390::Timing timings{.linkPatience = std::chrono::seconds{10}};
};
using Eth = Kvasir::Ch390::Ch390Raw<Clock, Spi, Pin::eth_cs, NetCfg, MyTraits>;
```

## How it works

### Bus access

Every access to the chip is one CS frame: a command byte (bit 7 = write, bits 6:0 = register)
and the data behind it — one byte for a register, as many as are clocked for the two memory
registers. The driver queues `Transfer` steps (command, transmit, receive), each of which becomes
one request on the queued master with CS low around it, and `CallSelf` steps that continue a
chain when the transfers before them have ended. Registers are never accessed in bursts: the
datasheet does not say what a second data byte does.

`processCommandQ()` drains the queue under a time budget per `poll()` (`Timing::commandBudget`,
1 ms). A call that ends on it, its chain not over (a step queued, or its last request still in
flight), leaves the rest to the next pass, after the application's turn, and counts it
(`chainCuts`, `chain_cuts`): weather, and the count the device model (`DeviceTime.hpp`
`driverChainCuts`) predicts. A chain that waits for `TXREQ` yields instead (a step of its own)
and is no cut.

### Bring-up

1. Wait out the chip's power-on time (once, from the first `poll()`).
2. Software reset, and wait for the reset bit to read back as cleared.
3. Read vendor id, product id and revision. Anything but a CH390H/D is retried with a back-off
   that doubles from 10 ms to 1 s — for ever, so a chip that is absent, unpowered or late is
   picked up when it appears.
4. Switch the PHY on. After a reset it is powered down; without this the link never comes.
5. With `pauseFrames`: write the PHY's advertisement with pause (ANAR 05E1h), then restart its
   negotiation (BMCR 3300h) - each through EPAR, EPDRL/EPDRH and EPCR, EPCR read until ERRE
   clears (DS 5.12 - 5.14). A write whose ERRE never clears is given up after 64 reads, counted
   in `phyWatch.accessTimeouts` and logged; bring-up goes on, the next one writes it again.
6. Write the configuration (`configuration` in the driver, one register per SPI frame): the
   station address, broadcast and all multicast admitted, the chip's checksum offloads off, flow
   control on (or off without `pauseFrames`), the memory addresses reset and set to wrap inside
   their areas, reception on last.
7. Wait for the link. If it does not come within `Timing::linkPatience` the chip is reset and
   bring-up starts over — a chip that lost its configuration (a brown-out) reads "link down" for
   ever, and only the reset gets it out of that.
8. Log speed and duplex, apply the IP configuration, and `ready()` becomes true.

### Receive

An idle pass costs **one register read**: the status register says whether the link is up,
whether a record waits and whether the ring overflowed.

`pumpRx()` then reads up to `receiveBatchFrames` records per turn: the byte at the read
address without moving it (twice — the first read returns a stale value), a 4-byte header
(marker, status, length), and the frame with its 4-byte check sequence straight into a pool
packet (`rxPkt`), which is then shrunk by the check sequence and handed to
`NetStack::onFrame`. When the pool is dry the frame lands in `rxScratch` and is parsed in
place. The stack takes the packet away only for a datagram it keeps; for every other frame
the driver gives the slot back as soon as `onFrame` returns, and every record is assigned its
own packet or none — a record that is dropped goes into `rxScratch`, never into the packet
of the frame before it, which is only as long as that frame was.

**The ring is only looked at when the chip says a record is in it.** A reset of the receive
addresses — the software reset of bring-up, or the read-address reset below — moves the
addresses and leaves the memory as it was: no "empty" byte is written at the ring's start. The
byte under the read address is then the marker of an old record, or a byte from the middle of
an old frame. A driver that looks there without being told delivers old frames a second time,
or resets the address again with every look on a quiet link.

* A record the chip marked bad, or one longer than a 1514-byte frame, is read and dropped
  (`rxErrors`): reading is what moves the chip's read address past it.
* A byte that is not a record's start, or a length no frame can have, means the read address is
  lost: reception off, the receive addresses reset, reception on (`rxPointerResets`). Everything
  in the ring is lost with it.
* An overflow (`rxOverflows`) costs the frames there was no room for and nothing else. The ring
  still parses, the status bit goes back by itself as the ring is read, and the chip stores the
  next frame as soon as there is room: with the ring kept overflowing, some 9000 frames dropped,
  every record behind an overflow parsed. So the driver reads on. The vendor's driver resets the
  receive addresses once the ring has been read empty; the datasheet asks for nothing (DS 5.2,
  5.7, 5.8). That reset is not free: reception is off for a millisecond and more, and a partner
  that is sending loses its whole flight in it. Only a ring that stops parsing before it was
  read empty gets the reset, under the overflow's counter. `rxOverflows` counts overflow
  *states* the status read saw - once a turn - so a burst that fills the ring between two turns
  loses frames without moving it. The frames themselves are counted by the chip, in an eight-bit
  register the read clears; the housekeeping turn adds it to `rxOverflowFrames`. It is a floor,
  not the loss: against bursts of known size it showed 60 to 85 % of the frames lost, and under
  a long flood the register wraps between two reads.
* The status promising a record that is not there for `readyWithoutRecordLimit` turns in a row
  gets the same reset - and what it is counted as is decided by the chip's two addresses, which
  the report reads first. Apart, something is stored that the read address does not see: the
  read address is lost (`rxPointerResets`). At one place, and at the place the driver itself has
  the next record, the ring is empty and nothing went astray: the status bit is what is wrong
  (`rxReadyStale`, a debug line). The part does that where traffic stops - the bit reads set
  turn after turn with nothing stored - and it was not seen again once the addresses had been
  reset, which is why the reset is issued all the same. No frame is lost by it.
* The opposite disagreement — a record there, the status silent — is looked for by the
  housekeeping turn, which reads the chip's own write address: with nothing waiting it stands
  where the read address stands. Away from it at the same place on two housekeeping turns in a
  row, with the status bit clear both times, is a record the bit does not show: it is read and
  counted (`rxReadyMisses`). One turn alone is not acted on, because a frame may be arriving.
  If nothing parses there, the read address is the one that is wrong and it is reset.
* The log line of a read-address reset says which of these it was and carries the chip's read
  and write address beside the place the driver itself has the record's start: that tells a read
  address that went astray from a ring whose contents do not parse, and either from a driver
  whose own account of the address is the one that is wrong.

### Transmit

`drainTx()` clocks the staged packet into the transmit memory as it is (zero copy), reads the
transmit control register until the previous request has cleared, writes the two length bytes
and sets the request. The frame is released from the staging ring (`txStage`) only then.

The chip pads short frames and appends the check sequence. A request that stays pending past
`Timing::transmitDeadline` is a transmitter that stopped: counted (`txTimeouts`) and the chip is
re-initialised. The deadline is judged on when the TCR read went to the bus (`requestSentAt`),
not on the clock of the step that reads its answer: a read sent before a loop gap and found
after it - on a master with no completion interrupt, the SAM's, that is the usual case -
answers for before the gap (`test_ch390_raw`, "a master that finds a request's end only by
looking").

**The write address is checked against the frames written.** The chip sends each frame from
where the one before it ended, by its own account, which the host cannot read; the frame is
written at the chip's write address (MWRL/MWRH, DS 5.48). The two agree for as long as every
byte written lands. A memory write the chip takes short - an SPI frame that ends inside a byte,
counted in `spiAlignErrors` - leaves the write address behind for good: every frame after it is
written in one place and sent from another, so what reaches the wire is the middle of older
frames, the request still clears and frames keep arriving. Neither the transmit deadline nor
the stack's silent-link watch can see that (seen on the part under a transmit flood; the
datasheet says nothing of what such a frame does). So the driver keeps its own account of the
write address - 0 after a reset of the transmit addresses, moved on by each frame's length,
returning to 0 at the end of the transmit memory (IMR.PAR, DS 8.3) - and the housekeeping turn,
with no transmit turn open, reads the write address back. Not where the frames put it: counted
(`txAddressResets`, a warning with both addresses), and the transmit addresses are reset
(MPTRCR.RST_TX, DS 5.40: "TX write/read memory address") before the next frame is written,
once no request is pending - the path a dropped transmit chain takes. Up to one
`Timing::statusPoll` of frames is lost to it; the chip is not re-initialised.

### Link and status

The status read of every receive turn carries the link bit. A lost link tells the stack
(`NetStack::onLinkLost`: addresses, connections and neighbour caches go) and restarts
bring-up, which waits for the link.

Sending goes first while a frame is staged, but a receive turn is due 20 ms after the last one
began (`rxTurnInterval`), whatever is staged: beside a source that keeps the staging ring from ever
being empty only the housekeeping turn was left, one in half a second, and the ring dropped nearly
all that came. A turn that was due reads all the ring held when it began, not one batch: 8 records
(`receiveBatchFrames`) every 20 ms are 400 a second, and a peer that sends more small datagrams than
that filled the ring all the same, with no room for the neighbour's answer. How much that is the
chip's receive write address says (RWPA, DS 5.21), read with the status; what arrives meanwhile is
for the next turn, and a turn longer than the queue's budget goes over several passes. Beside such a
source the ring takes one filling in 20 ms, 8 full frames or 195 of 60 octets; of a peer that sends
more the chip drops the rest (`test_ch390_raw`, `test_sim_full_ring`).

**The interval to the next turn** counts from the start of any batch, due or not - except beside a
source the stack holds to its part of the staging ring (`HostContext::countsAsTurn`, [Udp](Udp.md)):
there a pass has time for one batch behind the frames it sends, and that batch, in every pass, would
put the turn that reads all the memory holds off for good. Where more comes than those batches read,
the memory would stay full, the acknowledgements of a download among what it drops.

Every `Timing::statusPoll` the turn is also the housekeeping one: it reads the chip's count of SPI
frames that ended inside a byte (`spiAlignErrors`), its receive write address, against which the
status bit is checked, and its transmit write address, which is checked against the frames written
(Transmit, above).

**A reset of the receive addresses is checked before reception goes on again.** Switching
reception off does not stop a frame that has begun to arrive, and a reset issued while one
arrives does not leave the chip's write address at the ring's start: it reads the number of that
frame's octets that came after the reset, counted from 0000h - below the ring, in the transmit
area - and stays there (seen on the part; the datasheet describes the reset in one line). With
reception on from that state the status says a record waits, because the two addresses differ,
while the ring's start holds what an earlier pass left there: old frames are delivered a second
time, the place behind them parses as nothing, and what arrives meanwhile is stored from the
wrong address on. Under a flood a frame is arriving more often than not. So after the pause the
driver reads the write address back; if it is not the ring's start the reset is issued again,
with reception still off (`rxResetRepeats`, a debug line). A frame is on the wire for at most
1.2 ms and a try takes the pause of 1 ms, so the third reset at the latest meets none.
`receiveResetTries` (4) repeats that all fail are not a frame: the chip is brought up anew
(`rxPointerResets`).

### What recovers what

| Event | Recovery | Counter |
|---|---|---|
| a request the bus failed (overrun, lost completion, refused) | `resync()`: bus reset, chain dropped; the next chain puts the chip's read address back to the start of the record and rewrites the staged frame | `spiOverruns`, `spiWedges` |
| a request in flight past `Timing::softResync` | the same | `spiWedges` |
| the step queue has work and the request it waits on is in flight past `Timing::commandQueueDeadline` | `restart()` | `cmdQStalls` |
| a receive or transmit chain open with no progress and nothing of it left in the queue | `restart()` | `chainStalls` |
| transmit request never clears | `restart()` | `txTimeouts` |
| the transmit write address, read at a housekeeping turn, is not where the frames written since the last reset of the transmit addresses put it | transmit-address reset before the next frame | `txAddressResets` |
| ring unparseable | read-address reset | `rxPointerResets` |
| the status promises a record for `readyWithoutRecordLimit` turns over an empty ring | read-address reset | `rxReadyStale` |
| the reset of the receive addresses met an arriving frame (the write address is not at the ring's start) | the reset again, reception still off | `rxResetRepeats` |
| the write address not at the ring's start after `receiveResetTries` repeats | `restart()` | `rxPointerResets` |
| ring overflowed | none needed: the ring is read on | `rxOverflows`; the frames lost in `rxOverflowFrames` |
| ring unparseable behind an overflow, before it was read empty | read-address reset | the same `rxOverflows` |
| no link within the patience | `restart()` | `linkTimeouts` |
| frames out and none in for the stack's `linkSilence`, the neighbour heard from last asked and silent ([NetStack](NetStack.md#the-silent-link)) | `restart()` from the software reset; the addresses stay | the stack's `link_silent_restarts` |

`restart()` is bring-up from the top, software reset included. `healthy()` is false once any of
`txTimeouts`, `txAddressResets`, `rxPointerResets`, `linkTimeouts`, `cmdQStalls` or `chainStalls` has moved; a
failed bus request, a full staging ring, a dropped bad record, an overflow under a flood, a
chain cut at the queue's budget, a reset that had to be issued again and a status bit set over
an empty ring are weather, not malfunction.

## How to use it

```cpp
#include <kvasir/Net/drivers/Ch390/Ch390Raw.hpp>

struct NetCfg {
    using Traits = Kvasir::Net::ResolvedTraits<MyNetTraits>;
    static constexpr Kvasir::Net::MacAddress  mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "node";
    static constexpr auto             spiCeiling = Kvasir::Units::hertz(12'500'000);
    static constexpr Kvasir::Net::DhcpIpConfig ipConfig{};
};

using Eth = Kvasir::Ch390::Ch390Raw<Clock, Spi, Pin::eth_cs, NetCfg>;
```

`Eth` goes into the Startup list behind the pin configuration and the SPI master; the loop calls
`eth.poll()` and the master's `turn()`.

**Size the TCP receive window to the chip's ring.** A peer may put a whole window in flight,
and what does not fit the ring is dropped by the chip and shows only as out-of-order segments:

```cpp
.rxBytes = Kvasir::Ch390::receiveRingBytes / Kvasir::Ch390::fullFrameInRing * segmentPayload
```

(13312 / 1522 = 8 full frames.)

## Invariants & gotchas

* **Every wait is bounded, and every bound that fires is counted.** No loop re-arms itself
  without a deadline or an attempt cap; `Timing` holds them all.
* The bounds nest and each fault is reported by the first one that sees it: a stalled queue as
  `cmdQStalls` before the chain it stalls becomes a `chainStalls`. A fault suite can therefore
  tell them apart.
* **The bus bounds count time in flight, not the gaps between polls.** The soft resync and the
  queue watchdog measure how long the request in flight has been on the bus; a queue that
  holds work with nothing in flight waits for the next `poll()`, however long the application
  stays away. The chain bound judges only a chain whose steps have left the queue (its
  continuation lost). Measured from the last step that retired, 6 s between two polls with the
  transmit wait queued counted a stall and re-initialised a healthy chip (`test_ch390_raw`).
* **`poll()` looks for the end of the request in flight before it judges**
  (`SPI::pollCompletion()`, `SPI/QueuedFront.hpp`). A master with no completion interrupt -
  the SAM's Sercom_SPIQueued (chip_atsam_common), whose `turn()` finds the DMA's end - leaves
  a request that ended while the application was away in flight until somebody looks, and the
  bounds read the gap as time on the bus: the look finds that end first. A look that ends the
  command part puts the data part on the bus, and that look may be the application's `turn()`
  at the end of the gap, with the data part still on the wire at the pass behind it: the
  master counts the ends its looks found, and a count that moved since the last pass starts
  the request's time in flight again at that pass. A request that never ends is still resynced
  `Timing::softResync` after it went out, or after the first pass that saw its data part on
  the wire, polled steadily with or without the master's `turn()` (`test_ch390_raw`, "a master
  that finds a request's end only by looking"). Where an interrupt finds the end the master
  has no look and the driver no code for it.
* An injected `sendOkLost` or `cmdQStall` is counted in events, not poll passes: the driver
  only asks `armed()` while it waits and uses the count up where the deadline answers it. A
  count of one is one frame whose completion never shows, or one stall held until the
  watchdog fires, on a slow loop and a fast one alike.
* The chip's read address counts up by itself with every byte read. The driver mirrors where
  the current record starts (`rxRecordStart_`) only so that it can write the address back after
  a failed request; the chip stays the authority, and a mirror that is ever wrong produces a
  read-address reset, which sets both right.
* `Traits::ethMtu` below 1518 sends full-size frames through the copying path: the record is
  read with its check sequence into one packet.
* Unicast is filtered by the chip against `Config::mac`; multicast is not filtered by the chip at
  all (the stack does it). The chip's multicast hash table is unused.
* The chip's own factory MAC address is overwritten with `Config::mac`.

## Known limitations

* **No hardware reset.** The reset pin is not driven; a board ties it high. A chip whose SPI
  interface no longer answers cannot be recovered by the driver: it shows as `link()` staying at
  starting and the "no chip answers" log line, and takes a power cycle. Adding the pin would be
  one more template parameter in `Claims` and one bring-up step (at least 1 ms low, 4 ms before
  the first access).
* **No interrupt line.** Reception is found by polling the status register every pass.
* **Flow control** (`DriverTraits::pauseFrames`, on by default). At 100 Mbit/s the wire fills the
  ring far faster than SPI drains it. FCR.TXPEN and FLCE (DS 5.11) make the chip send a pause
  frame (pause time FFFFh) when its free receive memory falls below 4 KiB and one with 0000h once
  it is above 8 KiB again (FCTR 48h, DS 5.10; the reset value 38h pauses below 3 KiB), on a
  full-duplex link only, and honour the partner's. At 3 KiB the frames still arriving after the
  pause left overflowed the ring under a flood; 4 KiB stopped those overflows and halved the
  host's retransmissions at the same throughput, 5 KiB bought nothing more and paused the
  partner more often. Its PHY advertises symmetric pause (ANAR bit 10, CH182DS1
  5.5), and bring-up restarts the negotiation so that the partner learns it. A flood still
  overflows the ring (counted), less often: under the same load on a CH390D the frames lost to
  overflows fell about six-fold, the throughput a few per cent (uploads are limited by the
  receive window, not by loss). The datasheet ties TXPEN to full duplex and to nothing else, so
  the chip sends pauses whatever the partner advertised; one without pause support drops them.
  A partner forced without auto-negotiation is detected as half duplex (below): no pauses. Off,
  FCR is 0 and the PHY keeps its reset values.
* **Vendor sequences, one request per access.** A received frame costs four requests, a sent one
  five. The chip offers an auto-transmit burst that would cut the second, and its readable write
  address would allow reading several records in one request; neither is used.

### Link modes

* Half duplex works but collides whenever both directions are busy; the link line
  (`ch390: link up, 100 Mbit full duplex`: NSR.SPEED, DS 5.2, and NCR.FDX, DS 5.1, read at
  link-up) says which was negotiated - checked on the chip model in all four modes, and on a
  CH390D against the host's port in all four negotiated ones.
* Against a partner that is forced to a speed without auto-negotiation the chip's PHY detects
  the speed and takes half duplex, as the standard has it (parallel detection, CH182DS1 6.3).
  A partner forced to *full* duplex is then a duplex mismatch, and such a link can come up
  passing nothing in the chip-to-partner direction while the chip counts its frames as sent.
  **This is the one case with no lever.** No reset on the device's side clears it - the
  driver's re-initialisation (software reset, PHY power cycle) and a microcontroller reset
  came back to the same dead link on the board; the partner's setting does. The stack's
  silent-link watch does not see it either: frames from the partner keep coming in. The
  manufacturer's examples run a PHY "link process" (a polarity check and a shorter link time
  while the link is down; while it is up at 100 Mbit/s, a PHY reset when register 10h bit 9
  reads 0 five times in a row) on PHY registers the CH390 and CH182 datasheets do not list -
  they refer to "the CH182DS2 manual", which WCH does not publish (its download pages carry
  CH182DS1 and CH182DS3, the latter pinouts only). The driver has none of it: the registers
  are undocumented, and the one step that acts on a link that is up is a PHY reset, which the
  re-initialisation already does without curing this. Nor would that check fire: read every
  20 ms on a CH390D (`watchPhy`, below), bit 9 of 10h stayed 1 on the dead 100 Mbit/s link as
  on a healthy one, and reads 0 on every 10 Mbit/s link, dead or not. The dead link (partner
  forced to 100 full) and a working one (partner forced to 100 half) read the same in 00h
  (3000h), 01h (786Dh), 05h (0081h) and 10h (CF13h): no PHY register tells them apart.
* `watchPhy(every)` reads the internal PHY's registers 00h, 01h, 05h and 10h every `every`
  while the link is up (EPAR/EPCR/EPDR, DS 5.12 - 5.14), keeps the last values in `phyWatch`
  and counts the readings of 10h bit 9 = 0 and their longest run; an access whose EPCR.ERRE
  does not clear within 64 reads is given up and counted (so are bring-up's writes). A
  diagnostic, off by default; it never writes the PHY.

## What is not verified

The unit suite runs the driver against a model of the chip written from the datasheet, with its
own addresses, and the fuzz target against arbitrary answers. What the model takes from
somewhere else:

From the manufacturer's reference driver, and since seen on a CH390D:

* the peek register returns a stale value on its first read, the byte itself on the second (the
  second peek register, 71h, returns the same stale value and fetches nothing);
* behind the last record the chip stored, the byte at the read address is 00h.

Seen on a CH390D, in neither the datasheet nor the reference driver:

* a reset of the receive addresses leaves the memory as it was: no 00h is written at the ring's
  start, and the chip's own write address reads 0C00h. What the reset does to the host's read
  address the datasheet does not say ("Reset RX write/read memory address", DS 5.40): after the
  vendor's sequence - the reset, then MRRH written 0Ch - it read 0C00h. The model takes the
  register's default (0000h, Table 5-1), so the driver has to write MRRH itself, as it does;
* the status bit "a record waits" reads 1 exactly while the read address is not where the chip's
  write address is — also after the read address has been moved along old records.
* the PHY written right after it is switched on - ANAR with the pause bit, then BMCR with the
  restart - takes the advertisement: the partner negotiated pause both ways and counted the
  chip's pause frames. Each write was then given a fixed 1 ms, not the ERRE poll the driver
  does (as the reference driver does): that form is not yet seen on the part.
  Whether a write while the PHY is powered down takes (the manufacturer's examples write BMCR
  and ANAR then, their reset values only), and what a software reset or a power-down keeps of
  the PHY's registers, is not known: bring-up writes them every time.

* a memory write whose SPI frame ended inside a byte (the bus error counter moved by 3) left the
  write address 287 bytes behind the lengths of the frames written, and the transmit read
  address (TRPAL/TRPAH, DS 5.20) went on where those lengths put it: the chip sends from its own
  account, not from the write address. The model takes such a write as one whose first bytes
  land nowhere (`shortMemoryWrite`). With no request pending the transmit read address read
  the write address, or 4 more where that was 2 mod 4: it is not what the driver compares.

Seen on a CH390D, against the datasheet:

* the receive overflow counter (07h) counts every frame dropped for want of receive memory, in
  all eight bits, and wraps; the datasheet describes seven bits counting one per two frames
  with a run-over flag.

From the reference driver only, not seen on the part:

* a byte other than 00h or 01h at the read address means the address is lost;
* the read-address reset sequence (that an overflow needs it, as the reference driver has it, the
  part does not bear out: above);
* which status bits make a record unusable.

Not exercised at all: the CH390H's GPIO and EEPROM pins, wake-on-LAN, the PHY's other registers,
the parallel-bus CH390L and CH390F (a different product id; the driver refuses them).

## See also

* [Drivers](Drivers.md) — the contract this driver implements.
* [W5500Raw](W5500Raw.md), [Tc6](Tc6.md) — the other wired drivers.
* [FaultInjection](FaultInjection.md) — the injected faults and the recovery each one drives.
* [CounterFields](CounterFields.md) — how `health()` is walked by name.
* [Fuzzing](Fuzzing.md) — the bus-facing fuzz targets.

# Cyw43PioSpi and its programs

## Purpose

`Kvasir::CYW43::PioSpi<Clock, Config>` is the CYW43439's gSPI as a half-duplex bus on one RP2040 /
RP2350 PIO state machine (`Kvasir::Pio::StateMachine`, chip_rp_common `PioStateMachine.hpp`): a
write, and a write + read that clocks a command out and the response back in one gapless
state-machine run. It exists because, wired the way Raspberry Pi's reference boards wire the
module, the CYW43439 simply cannot be reached by the SPI peripheral: CLK is on GPIO29 (whose SPI
mux function is SPI1 *CSn*, not SCK), a single shared DATA line on GPIO24 (SPI1 RX only), and the
PL022 is full-duplex-only.

On a board where the chip sits on a real SPI peripheral, `Kvasir::CYW43::QueuedSpi<Clock, Master,
BusSetup>` (`Cyw43QueuedSpi.hpp`) gives a queued master (`Kvasir::SPI::SPIQueued`) the same two
calls; its host test (`test/net/test_cyw43_queued_spi.cpp`) shows that path.

Sources: `src/kvasir/Net/drivers/Cyw43/Cyw43PioSpi.hpp`, `Cyw43PioSpiProgram.hpp` (the programs) and
`Cyw43QueuedSpi.hpp`.

## Key types / API

### Transport

```cpp
template<typename Clock, typename Config>
struct PioSpi : Kvasir::Pio::StartupOf<Sm> {   // the Startup members are the state machine's
    // Shift tx out, release DATA.
    static bool write(std::span<std::byte const> tx);
    // Command out, line turnaround, response in - ONE state-machine run.
    static bool transceive(std::span<std::byte const> tx, std::span<std::byte> rx);

    // DATA doubles as the gSPI-vs-SDIO mode strap.
    static void holdDataLow();
    static void releaseData();
};
```

Everything is static: there is no object to hold. Both calls are synchronous (the CPU feeds and
drains the FIFOs) and return false when no word moves for 20 ms, with a log line.

Required `Config` members:

```cpp
struct WifiSpiConfig {
    static constexpr auto clockSpeed      = 150'000'000;   // PIO input clock
    static constexpr auto baudRate        = 37'500'000;
    static constexpr auto dataPinLocation = Pin::wl_data{};
    static constexpr auto sclkPinLocation = Pin::wl_clk{};
    static constexpr auto pioInstance     = 0;
    static constexpr auto smInstance      = 0;
    // optional: gpioBase, only to agree with another driver on the same PIO instance
};
```

### The bus a CYW43 driver takes

`Cyw43Raw.hpp`'s concept `Cyw43SpiLike`: `Spi::write(span) -> bool` and `Spi::transceive(span,
span) -> bool`. `Cyw43Ll` calls exactly these two, under its own chip select.

## How it works

### The programs

`Cyw43PioSpiProgram.hpp` builds two programs with the chip package's compile-time assembler
(`chip/rp_common/pio/Asm.hpp`), one per RX sampling phase, for `Half` PIO cycles per clock half
(a bit is two equal halves; the chip wants a 45..55 % duty); the compiler picks the phase from
the bit rate. The slow-phase one (`Cyw43GapProgramSlow<Half>`, after the pico-sdk's
`spi_gap0_sample1`):

```
tx:      out pins, 1        side 0 [Half-1]  ; shift a command bit out, clock low
         jmp x--, tx        side 1 [Half-1]  ; rising edge - the chip samples
lp1End:  set pindirs, 0     side 0 [Half-1]  ; turn the DATA line around
rx:      in pins, 1         side 1           ; sample while the clock is high
         push iffull block  side 1 [Half-2]  ; a whole word: into the RX FIFO
         jmp y--, rx        side 0 [Half-1]  ; next response bit
         jmp tx             side 0           ; park on the stalled out
loader:  out x, 32          side 0           ; the bit counts arrive
         out y, 32          side 0           ;   as the first two TX FIFO words
         jmp tx             side 0
```

The fast-phase one (`Cyw43GapProgramFast<Half>`) inserts a `nop side 1 [Half-1]` after the
turnaround and samples with the clock low, shifting the sample point to the falling edge. Both
say `.sideSet 1`, `.out 1 left auto 32` and `.in 32 left manual 32`, so the state machine sets
SHIFTCTRL from them. The words of the three variants the boards use (fast 2 and 3, slow 2) are
`static_assert`ed against encodings worked out by hand: a builder slip fails the compile, not
the bus.

**The push is an instruction of its own, never an autopush.** A stalled instruction
drives its side-set on its first cycle but keeps executing - sampling - until the stall clears
(RP2350 datasheet 11.2.5). With autopush, the fast program's `in` stalled on a full RX FIFO after
driving the falling edge, on which the chip puts the next bit out, so the last bit of the word
became the next word's first bit whenever the CPU fell four words behind (an interrupt): ~1 % of
1.5 KiB frames, a single bit each, a few passing the TCP checksum - seen as "one word replaced by
its predecessor" in a counter-pattern echo, because clearing an odd counter's low bit gives the
even one before it. `push iffull block` stalls after the sample, so a late reader only stretches
the clock.

X and Y hold `(bits - 1)` for the TX and RX loops. They are loaded by the **loader prologue**:
the two counts are pushed into the TX FIFO, the disabled state machine is pointed at the
prologue with a forced `jmp`, and once enabled it loads both scratch registers via autopull and
falls into the TX loop. Forced-`INSTR` preloads did not survive the enable edge reliably.

Bits shift MSB-first in 32-bit words, so `pushWord`/`popWord` byteswap between memory and FIFO
(the wire carries plain byte order). One bit costs `2 * Half` PIO cycles at divider 1, hence
`baud = clockSpeed / (2 * Half)` with `Half >= 2` (a divider takes over only for a half above
16 cycles, the delay field's limit). Every phase deliberately ends with the state machine stalled
on the `out` at instruction 0 - that stall is how TX completion is detected, and the RX path
parks there via the `jmp tx` - so each new phase starts from a known state.

### Compile-time choice of the sampling phase

The chip presents each response bit on a falling clock edge, with a clock-to-output plus pad
round trip of roughly 17 ns; the predicates are in nanoseconds (`detail::PioSpiTiming`):

* slow phase (sample on the high phase) when half a bit period covers the round trip + 3 ns,
* else fast phase (sample at the next falling edge) when one bit period does,
* neither: a compile error. So is a rate above the chip's 50 MHz, above `clockSpeed / 4`, and a
  clock half of a fractional number of cycles.

### Phases

* **`write(tx)`** - wrap before `lp1End`, drive DATA, queue `(bits-1, 0)`, enable, feed words
  while the TX FIFO has room, then wait for the FDEBUG TX-stall flag, disable, release DATA.
* **`transceive(tx, rx)`** - wrap before `loader`, one gapless run: loader -> TX loop -> turnaround
  -> RX loop -> park. The FIFO is primed before the state machine is enabled, and the drain loop
  interleaves pushing remaining command words with popping response words.

Both give a phase up that stands still: 20 ms, and then 20 ms more in which no word went into or came out
of a FIFO. The time alone gives nothing up, because it also passes while an interrupt keeps the processor
away: the machine goes on meanwhile, or waits with the clock low. They log a diagnostic (`pio tx stuck`,
`pio txrx timeout`, ...) with the FIFO levels and the machine's address. Given up means: DATA released, so
that the chip's interrupt shows, and the machine stopped at the loader with nothing left to shift, so
that the next phase's brief enable clocks nothing.

Each phase starts the same way (`startPhase<End>()`): machine stopped, `Sm::setWrap<0, End - 1>()`,
`Sm::clearFifos()`, then enabled, `Sm::restartState()` (SM_RESTART | CLKDIV_RESTART, no jmp), and
stopped again.

### Hardware handling worth knowing

* The state machine's Startup steps load the program, set the divider, SHIFTCTRL, the pin
  mapping (DATA: set, out and in pin; CLK: side-set), the input synchroniser bypass on DATA (one
  store to the SET alias of a register the four machines share), the pads (PIO function, 12 mA,
  fast slew, pull-down on both) and the directions: DATA is an output from the start, driven low
  (its PIO output latch is 0 after the block's reset).
* `clearFifos` flips `SHIFTCTRL.FJOIN_RX` and puts it back, which flushes both FIFOs.
  `FJOIN_TX` would momentarily disable the RX FIFO instead.
* `startPhase` restarts the state machine while it is **briefly enabled**: a restart requested
  while disabled is applied at the next enable edge, where it resets the PC and would undo the
  phase setup performed in between. While enabled it applies immediately, and the machine sits
  stalled on the parked `out`, so nothing executes.
* `endPhase` leaves the DATA output register low (`mov pins, null`).
* The DATA pad's pull-down lets it serve as an active-high IRQ line while the bus is idle.

### The host test on the wire

`test/net/test_cyw43_gspi_wire.cpp` runs `PioSpi` and its programs' words cycle by cycle on
chip_rp_common's simulated PIO block (its `tests/PioSim.hpp`), under `Ll`'s register access, against
a chip that sees nothing but the clock, the data line and chip select (`Cyw43GspiWire.hpp`: the
command, the word modes, the response delay and Table 42's numbers from the CYW43439 datasheet).
Only the state machine's registers are replaced (`test/net/pio_shims`). At 37.5, 41.67 and
31.25 MHz it checks:

* every kind of transaction, after every other, in the chip's 16-bit and 32-bit word modes;
* setup and hold, the clock's period and halves, the clock low at both edges of chip select;
* that host and chip never drive the line together, and that the interrupt on it neither spoils a
  transaction nor is missed after one;
* that whoever serves the FIFOs may stay away at any word - with the program that autopushed kept in
  the test as the proof that the check sees that fault;
* that a processor away for 21 or 200 ms, at any word and at any look at the clock, loses nothing;
* that a machine that stands still has its phase given up within 50 ms, which leaves the line to the
  chip and nothing to the next one;
* the round trips the sample point reads right, which are its place in the bit and nothing else.

The last one has two answers, because the chip's edge is not settled. The datasheet's Table 6 says
that high-speed mode, which the driver sets, puts bits out on the **rising** edge; its figures (13 and
31) show the falling edge, and so does the choice of the phase above. Table 42 does not decide it: of
the chip's output it only says valid 5 ns before a rising edge and for 5 ns after it (T8, T9). At the
three rates above the transport's 17 ns lie in both windows:

| rate | phase | bits on the rising edge | bits on the falling edge |
|---|---|---|---|
| 41.67 MHz | fast | 13 .. 35 ns | up to 23 ns |
| 37.5 MHz | fast | 15 .. 38 ns | up to 25 ns |
| 31.25 MHz | fast | 17 .. 47 ns | up to 31 ns |
| 25 MHz | fast | 21 .. 59 ns | up to 39 ns |
| 25 MHz | slow | up to 39 ns | up to 19 ns |

(1 ns kept from either end of the bit.) The lower limits are the rising edge's: the first bit then
goes out half a period earlier and is gone a period later, and the fast phase, which samples one and a
half periods after that edge, needs a round trip of more than half a period. At 25 MHz that is more
than the 17 ns the transport reckons with, so from there down `highSpeedSampling` picks the slow phase,
which reads right on either edge. With bits on the rising edge the turnaround does not fit there,
whichever the phase: the first response bit is on the line 17 ns after the edge that takes the command's
last bit, and the host lets go of it after half a period, 20 ns.

## How to use it

The bus is a template parameter of the WLAN driver, in the application's configuration:

```cpp
using WifiSpi = Kvasir::CYW43::PioSpi<Clock, HW::WifiSpiConfig>;

using Eth = Cyw43Raw<Clock, WifiSpi, HW::Pin::wl_cs, HW::Pin::wl_on, HW::Pin::wl_data, NetCfg>;

using Startup = Kvasir::Startup::Startup<HW::ClockSettings, Clock, HW::ComBackend, Runtime,
                                         HW::PinConfig, Dma, WifiSpi, Adc, Eth>;   // WifiSpi: its Startup steps
```

On a queued master instead:

```cpp
using Master = Kvasir::SPI::SPIQueued<SpiConfig, Clock, Dma, Kvasir::SPI::QueuedDma<Dma, ch0, ch1, low>>;
using WifiSpi = Kvasir::CYW43::QueuedSpi<Clock, Master,
                                         Master::setup(Kvasir::Hal::ClockMode::mode0,
                                                       Kvasir::Units::hertz(25'000'000))>;
```

`QueuedSpi::write` submits `{.tx}`, `transceive` `{.command = tx, .rx = rx}` (the master clocks
0xFF while it reads); each call waits for its callback, running `Master::turn()`, and resets the
master after twice 20 ms without one. Chip select stays `Cyw43Ll`'s (empty `Lines`).

`Cyw43Raw` uses the strap helpers through detected capabilities:

```cpp
if constexpr(requires { Spi::holdDataLow(); }) { Spi::holdDataLow(); }   // in powerOff
if constexpr(requires { Spi::releaseData();  }) { Spi::releaseData();  } // after test pattern
```

## Invariants & gotchas

* **Every buffer must be a non-empty multiple of four bytes.** The phases assert it; the state
  machine shifts whole 32-bit words.
* `holdDataLow()` must be in effect across the WL_REG_ON rising edge: the DATA line is the
  gSPI-vs-SDIO mode strap and the chip's internal pull-up beats the pad pull-down. DATA is driven
  low from the Startup on, and the WLAN driver re-asserts it on every power cycle.
* `releaseData()` must be called after bring-up, otherwise the line cannot serve as the
  host-wake IRQ input the driver polls.
* Chip select is *not* handled here. It is a manually driven GPIO framed by `Ll::ChipSelect`,
  exactly as in `W5500Raw`.
* One driver per PIO state machine; the program occupies instruction slots 0..8 (or 0..9) of its
  PIO instance, and another program on those slots is a build error (`Pio::Provides`).
* Changing `baudRate` can change which program is compiled in. The `static_assert`s are the
  guardrail; do not silence them.

## Known limitations

* Blocking and CPU-bound: a 2 KB transfer at 37.5 MHz occupies the core for the whole transfer.
  No DMA path exists.
* No error recovery beyond the 20 ms timeouts: a wedged state machine is reported and the
  operation fails; the caller (the CYW43 bring-up) recovers by restarting the whole chip.

## See also

* [Cyw43](Cyw43.md) - the driver that instantiates this transport, and the strap requirement it
  depends on.
* [Drivers](Drivers.md) - how a transport reaches a driver through its template parameters.
* [W5500Raw](W5500Raw.md) - the same manual-CS pattern over a real SPI peripheral.

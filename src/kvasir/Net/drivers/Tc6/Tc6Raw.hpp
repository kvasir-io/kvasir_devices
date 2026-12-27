#pragma once
// OPEN Alliance TC6 10BASE-T1x MAC-PHY driver.
//
// Owns a hardware-agnostic Kvasir::Net::NetStack, feeds it the frames the chip
// delivers, and drains the frames it produces onto the SPI bus - the same
// contract W5500Raw and Cyw43Raw implement, so application code compiles
// unchanged against any of the three (see docs/Net/Drivers.md).
//
// WHAT IS DIFFERENT ABOUT THIS BUS
//
// TC6 has no read transaction and no write transaction on the data path. There
// is one transaction: a full-duplex 68-byte *chunk* exchange, which carries a
// header and up to 64 bytes towards the chip and up to 64 bytes and a footer
// back, always both at once. Sending and receiving are therefore not two
// activities to arbitrate between - they are the same activity, and the
// starvation problems that shaped the W5500 driver's poll loop cannot arise
// here. What replaces them is that receiving costs a transaction even when
// there is nothing to receive: the only way to learn that a frame arrived is
// to exchange a chunk and read the footer.
//
// Frames are split across chunks. A frame's first chunk has SV set, its last
// has EV set and names the final byte, and everything between is a
// continuation. So a frame is reassembled on the way in and cut up on the way
// out, 64 bytes at a time.
//
// COPY, NOT ZERO-COPY, AT THE CHUNK BOUNDARY
//
// Both other drivers land bus data directly inside a pool packet. That is not
// possible here: the footer arrives immediately after the payload in the same
// buffer, so a DMA aimed into a packet would write four bytes of footer past
// every chunk. The payload is therefore copied out of a chunk buffer into the
// packet, 64 bytes at a time. At the 10 Mbit/s this wire runs at that is at
// most ~1.25 MB/s of memcpy, which is nothing on this part - and everything
// above the chunk boundary is still zero-copy: a received datagram lives in
// one pool slot from here to the application, and a transmitted frame is
// never copied except into the chunk being clocked out.
//
// CHIP-SPECIFIC BRING-UP
//
// The spec says how to move bytes and nothing about how to make a given
// MAC-PHY work. Every part needs its own start-up sequence, which is why the
// `Device` policy is a template parameter: it supplies a bring-up state
// machine (see Lan8650BringUp.hpp) that this driver walks one control
// transaction at a time, and names the register that reports link state.
//
// UNPROTECTED CONTROL TRANSACTIONS
//
// The chip can be told to protect register access by following every word with
// its ones' complement (CONFIG0.PROTE). This driver does not use it and the
// bring-up policy does not enable it; the two must agree, and there is a
// static assertion on that below. Protection covers the register bus, which is
// exercised once at start-up, and not frame data. Without it the value of a
// register READ has no second copy: what must not rest on one such word is
// read twice - the factory's trims (Lan8650BringUp.hpp), and an error the chip
// asks to be reset for (chipErrorConfirmed).
//
// THE INVARIANT THIS DRIVER MUST HOLD, inherited from W5500Raw and for the
// same reason: EVERY WAIT IS BOUNDED. A state machine that waits for a bit
// "until it appears" turns one lost SPI completion into a permanently dead
// device that still looks perfectly alive from the outside. No loop in this
// file re-arms itself without a deadline, and each bound reports through
// `health()` when it fires.
//
// Naming: DV, SV, SWO, EV, EBO, RBA, TXC, EXST, SYNC and MMS are the spec's
// own vocabulary and keep their spelling in the bit-level types (Tc6Protocol.hpp).
// Everything here spells them out.

#include "kvasir/Atomic/Queue.hpp"
#include "kvasir/Devices/Log.hpp"
#include "kvasir/Hal/Spi.hpp"
#include "kvasir/Io/Claims.hpp"
#include "kvasir/Net/CounterFields.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/TxStagingRing.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"
#include "kvasir/Util/Link.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <ratio>
#include <span>
#include <string_view>
#include <utility>
#include <variant>

namespace Kvasir::Tc6 {

// ---------------------------------------------------------------------------
// Timing
//
// A configuration structure rather than constants scattered through the driver
// body, so a board with a slower part overrides one field instead of forking
// the file. Every one of these is a bound on something that must not wait for
// ever.
// ---------------------------------------------------------------------------
struct Timing {
    // Reset. The chip needs its reset pin held, then time to come out of it.
    std::chrono::milliseconds resetPulse{1};
    std::chrono::milliseconds resetSettle{2};

    // How often to re-read STATUS0 while waiting for RESETC, and how long to
    // wait before giving up and starting over. The data sheet puts reset at
    // well under a millisecond; a hundred is a bus fault, not a slow chip.
    std::chrono::milliseconds resetCompletePoll{1};
    std::chrono::milliseconds resetCompleteDeadline{100};

    // The whole bring-up sequence is around seventy-five control transactions
    // of about ten microseconds each. Half a second is four orders of
    // magnitude of slack and still catches a bus that has stopped answering.
    std::chrono::milliseconds bringUpDeadline{500};

    // After a failed bring-up, how long to wait before trying again. Long
    // enough that a genuinely wrong or absent chip does not saturate the bus
    // with retries, short enough to recover from a transient on its own.
    std::chrono::milliseconds retryDelay{1000};

    // The least time between two resets of the chip for an internal error it
    // reports (Device::chipErrors). The first is answered at once. One that is
    // back within this time of the last reset for one waits for it to pass,
    // and the chip runs on meanwhile as well as it still can: with an error
    // that returns at once, a reset for each would be a chip that is always in
    // its bring-up.
    std::chrono::milliseconds chipErrorRestartInterval{1000};

    // Housekeeping. `slowService` matches both other drivers: running ARP,
    // NDP, SLAAC and DHCP every poll cost about 0.6 ms per iteration there.
    std::chrono::milliseconds slowService{4};
    std::chrono::milliseconds linkPoll{1000};

    // Bounds on bus work per poll() call.
    std::chrono::milliseconds commandBudget{1};
    std::chrono::milliseconds chunkBudget{2};

    // Watchdogs. A chunk exchange is ~30 us and a control transaction ~10 us
    // at 25 MHz, so anything still outstanding after this is wedged, not slow.
    //
    // Neither counts a gap between the application's poll() calls in which
    // work merely waited in the queue: `commandQueueDeadline` is how long one
    // request may stay in flight without its completion, `transactionDeadline`
    // how long a transaction may stay open with nothing of it left in the
    // queue (its continuation lost). Work queued behind a pass that ended is
    // waiting for the driver, not stalled.
    std::chrono::milliseconds commandQueueDeadline{250};
    std::chrono::milliseconds transactionDeadline{250};

    // How often to exchange a chunk when nothing is certain to be waiting.
    //
    // There is no interrupt line in use, so the ONLY way to discover that a
    // frame arrived - or that a transmit buffer freed up - is to exchange a
    // chunk and read the footer. Exchanging on every poll() call would put a
    // 68-byte transaction on the bus for every main-loop iteration for ever;
    // these two bound that, at a rate set by what is being waited for.
    //
    // Both started as derivations from the wire; `backpressurePoll` has since
    // been measured on hardware (a PLCA segment)
    // and the default holds: 50 -> 10 us was worth ~1 % of bulk transmit,
    // because credits are DISCOVERED by the footer of every exchange during a
    // drain - the poll interval only prices the first exchange after a dry
    // spell. `idlePoll` is still underived.
    //
    // `idlePoll`: nothing staged and nothing pending, so all we are watching
    // for is an arriving frame. 10BASE-T1S carries a minimum frame in ~67 us
    // and the chip buffers a couple of kilobytes, so its receive buffer cannot
    // overflow inside this window; the cost is up to 200 us of extra latency
    // on an otherwise idle link.
    //
    // `backpressurePoll`: frames ARE staged but the chip has no credit left,
    // so we are watching for its transmit buffer to drain - which it does at
    // line rate, one 64-byte chunk every 51 us. Polling at the idle rate here
    // would cap transmission at roughly a quarter of the wire, which is the
    // whole reason these are two numbers and not one.
    //
    // If bulk throughput disappoints, look at `chunkBudget` TOGETHER WITH the
    // TCP window before either of these: the measured cap on the first real
    // board was two constraints at once, and each knob alone read as "no
    // effect".
    std::chrono::microseconds idlePoll{200};
    std::chrono::microseconds backpressurePoll{50};

    // How long the chip may hold a staged frame without ever granting a
    // transmit credit before the driver treats it as wedged rather than busy.
    //
    // MEASURED FAILURE: a board sat in exactly this state for
    // TWENTY-SIX MINUTES. It was alive, `uc_time` monotonic, receiving frames
    // and answering nothing; bring-up had succeeded, no counter moved, no
    // deadline fired, and the driver considered itself healthy the whole time.
    // The two watchdogs that existed both watch for a transaction that never
    // completes - and every transaction was completing perfectly. What had
    // stopped was the chip granting credit, which nothing was watching.
    //
    // Five seconds is far beyond any legitimate backpressure: the staging ring
    // is a dozen frames and drains in about 14 ms at line rate, and even a
    // segment saturated by other nodes returns credit within a few hundred
    // milliseconds. It is also three orders of magnitude below the observed
    // wedge, so recovery is in seconds rather than never.
    std::chrono::milliseconds transmitStallDeadline{5000};

    // While a frame is staged and every footer says zero credit, ask the MAC every so often
    // whether it has aborted a transmission internally (STATS8.TXAIE). MEASURED on a
    // CSMA/CD segment with a second talker: 7 stalls in 40 cycles, and at every one TXAIE had
    // become 1 with a frame staged and TXC 0 - seen up to two seconds BEFORE the credit-based
    // probe could fire - while 140 excessive collisions (STATS10.XCOL) came and went without a
    // stall, and zero TXAIE events happened without one. That is LAN8650/1 erratum s4 ("packet
    // transmission halts on occurrence of excessive collisions", DS80001075F, B0 and B1), seen
    // here with one frame per chunk, which the erratum's wording says should be immune; holding
    // the chip to one frame in its buffer at a time did not prevent it either (9 stalls in 40).
    // Only a re-init recovers the part. TXAIE is deterministic and immediate, so it replaces
    // waiting: legitimate backpressure never sets it, which is what lets this probe run at a
    // quarter of the "one second is backpressure" floor the unit suite pins. The same probe
    // also reads BUFSTS, so credit the footers lost is adopted (that would be a driver bug).
    std::chrono::milliseconds transmitStallProbe{250};

    // How long the data-path condition must stay clear before it is worth
    // another log line. See the report site: these fire in the thousands under
    // overload and the counter, not the log, is what reports them.
    std::chrono::milliseconds dataPathReportRearm{5000};
};

struct DefaultTraits {
    // Chunk payload size. The chip also supports 32, selected by CONFIG0.BPS -
    // which the bring-up policy writes from ITS own copy of this number, so
    // the two cannot drift apart (there is a static assertion below).
    static constexpr std::size_t chunkPayloadBytes = 64;

    // Data chunks per SPI exchange (one CS_N assertion), at most. "Multiple Ethernet data frames
    // may be transmitted under a single CS_N assertion" (LAN8650/1 DS60001734F 5.1); a control
    // transaction always gets its own. An exchange carries as many chunks as the transmit
    // credits fill and the chip has waiting (the last footer's RCA), up to this - so a batch
    // never writes past the chip's buffer and never clocks more idle chunks than one.
    //
    // Why it matters: the per-EXCHANGE software cost (queue the steps, the DMA's start and
    // completion, CS) was ~70 us against the ~51 us the medium needs for one chunk, so with one
    // chunk per exchange the device could not drain its receive buffer at line rate and the chip
    // overflowed it (STATUS0.RXBOE). Measured with a LAN8651 on a PLCA segment, 15.6 MHz
    // SPI, RP2350 at 250 MHz, `release`, Mbit/s (3 x 10 s each):
    //
    //   batch | TCP up    | TCP down  | UDP up (loss) | UDP down | RXBOE-type errors
    //     1   | 3.94-4.03 | 6.07-6.08 | 5.63 (51 %)   | 6.64     | 6077
    //     2   | 5.76-5.94 | 7.11-7.13 | 7.08 (38 %)   | 7.82     | 6192
    //     4   | 4.41-5.18 | 7.81-7.83 | 8.33 (27 %)   | 9.01     | 4436
    //     8   | 7.12-7.66 | 8.24-8.25 | 9.00 (22 %)   | 9.22     | 1901
    //    16   | 8.64-8.89 | 8.32-8.34 | 9.39 (18 %)   | 9.22     |  263
    //    31   | 7.80-8.24 | 8.30-8.33 | 9.39 (18 %)   | 9.22     |  493
    //
    // 16 is the knee. The cost is two buffers of 16 chunks (2 x 1088 bytes).
    static constexpr std::size_t chunksPerExchange = 16;

    static constexpr Timing timings{};
};

// ---------------------------------------------------------------------------
// The driver
// ---------------------------------------------------------------------------
template<typename Clock_,
         typename SPI,
         typename Cs,
         typename Rst,
         typename Config_,
         typename Device_,
         typename DriverTraits = DefaultTraits>
struct Tc6Raw
  : Kvasir::Net::LinkDriverBase<Tc6Raw<Clock_, SPI, Cs, Rst, Config_, Device_, DriverTraits>,
                                Kvasir::Net::NetStack<Clock_, Config_>> {
    // Startup: CS and RST are driven here and configured in the application's pin list; a
    // pin missing there is a build error (kvasir/StartUp/Resources.hpp).
    using Claims = Kvasir::Io::PinClaims<Cs, Rst>;

    using Config     = Config_;
    using Clock      = Clock_;
    using Device     = Device_;
    using time_point = typename Clock::time_point;
    using Stack      = Kvasir::Net::NetStack<Clock, Config>;
    using Traits     = Kvasir::Net::net_traits_of_t<Config>;
    // Whatever the chip policy configures its part from (Lan8650::Options
    // here). The driver never looks inside it; it only stores the current
    // value and hands it back to the policy.
    using LinkConfiguration = decltype(Device::options());

    static_assert(Kvasir::Net::validateMacIsAValue<Config>());
    static_assert(
      requires { Config::spiCeiling; },
      "Config::spiCeiling: the SPI clock ceiling for the MAC-PHY (no default: say what the board "
      "runs)");
    /// SPI mode 0: data captured on SCLK rising, changed on falling (LAN8650/1 DS60001734F 5.1 "SPI Format", the
    /// converted datasheet's l.2096); a queued SPI master (kvasir_devices SPI/QueuedFront.hpp shape), one request per
    /// transaction: the transaction is already one full-duplex transfer under its CS, which stays this driver's.
    static constexpr auto busSetup = SPI::setup(Kvasir::Hal::ClockMode::mode0, Config::spiCeiling);

    static constexpr bool hasDhcp    = Stack::hasDhcp;
    static constexpr bool wantDhcpv6 = Stack::wantDhcpv6;

    static constexpr std::size_t chunkPayloadBytes = DriverTraits::chunkPayloadBytes;
    static constexpr std::size_t headerBytes       = 4;
    static constexpr std::size_t chunkBytes        = headerBytes + chunkPayloadBytes;
    static constexpr std::size_t batchChunks       = DriverTraits::chunksPerExchange;
    static constexpr Timing      timings           = DriverTraits::timings;
    // TXC and RCA are five-bit footer fields (Tc6Protocol.hpp): a batch above 31 could never be filled.
    static_assert(batchChunks >= 1 && batchChunks <= 31,
                  "chunksPerExchange is 1..31");

    // A control transaction is always three words, both directions:
    //   MOSI [header][value][padding]
    //   MISO [ignored][echoed header][value]
    // The chip's answer is two words late, which is why a read is the same
    // length as a write and why the value is at offset 8 rather than 4.
    static constexpr std::size_t controlWordBytes   = 4;
    static constexpr std::size_t controlBytes       = 3 * controlWordBytes;
    static constexpr std::size_t controlEchoOffset  = 1 * controlWordBytes;
    static constexpr std::size_t controlValueOffset = 2 * controlWordBytes;

    // Smallest thing that can be an Ethernet frame at all. Anything shorter is
    // a chunk-reassembly error, not a frame.
    static constexpr std::size_t minimumFrameBytes = 14;

    // The poll intervals below are microsecond quantities, so a clock whose
    // own duration is coarser cannot hold `now() + interval` and the
    // assignment fails deep inside the poll loop with an unhelpful message.
    // Said here instead. Every clock this actually runs on is far finer.
    static_assert(std::ratio_less_equal_v<typename Clock::duration::period,
                                          std::micro>,
                  "the TC6 driver needs a clock with at least microsecond resolution");

    // The payload size this driver builds buffers for and the size the chip is
    // told to use must be the same number.
    static_assert(chunkPayloadBytes == (std::size_t{1} << Device::blockPayloadSizeShift),
                  "the chunk buffers and CONFIG0.BPS disagree about the payload size");

    // The full frames the chip's receive side holds (Device::receiveBufferBytes), each in whole buffers of one block
    // payload with its check sequence (LAN8650: Lan8650Registers.hpp, two - read on the part).
    static constexpr std::size_t receiveBufferFrames
      = Device::receiveBufferBytes
      / ((14 + Traits::ipMtu + 4 + chunkPayloadBytes - 1) / chunkPayloadBytes * chunkPayloadBytes);

    // The receive window fits them: what the peers send beyond it while the driver has not read the chip yet is
    // dropped there (STATUS0.RXBOE, counted as data_path), and TCP repairs it at its retransmission timer.
    static_assert(
      Kvasir::Net::tcpWindowFrames<Traits>() <= receiveBufferFrames,
      Kvasir::Net::assertMessage(
        "The TCP receive window lets the peers have ",
        Kvasir::Net::tcpWindowFrames<Traits>(),
        " full frames under way, the LAN8650's receive buffer holds ",
        receiveBufferFrames,
        ": the chip would drop the rest. Share the buffer (tcp.linkRxBytes = frames it holds * "
        "the payload of a full frame), or count tcp.rxBytes in the smallest full segments (IPv6, "
        "with the timestamp option where that is on: tcpWindowFrames)."));
    // Protected control transactions would put a ones'-complement word after
    // every word on the control bus. This driver sends plain words.
    static_assert(!Device::usesProtectedControl,
                  "this driver's control path does not implement CONFIG0.PROTE");

    // ===================================================================
    // Command queue - one SPI step at a time, drained under a time budget.
    // Every buffer named by a queued step is a driver member, never a
    // temporary: the step outlives the call that queued it.
    // ===================================================================
    struct Commands {
        struct Yield {};

        struct Select {};

        struct Deselect {};

        // TC6 is full duplex in both directions at once, so there is one
        // transfer type rather than a read and a write. The two spans are
        // equal in length by construction.
        struct FullDuplex {
            std::span<std::byte const> transmit;
            std::span<std::byte>       receive;
        };

        struct CallSelf {
            void (Tc6Raw::*function)();
        };

        using Command = std::variant<Yield, Select, Deselect, FullDuplex, CallSelf>;
    };

    // SyncSignal explicitly, as in W5500_raw.hpp: producer and consumer are one core's
    // thread and interrupt, so a multicore build's default cross-core ordering (a dmb per
    // push and pop, measured at ~2 Mbit/s of UDP download on the W5500) buys nothing.
    Kvasir::Atomic::Queue<typename Commands::Command,
                          64,
                          Kvasir::Atomic::OverflowPolicyAssert,
                          Kvasir::Atomic::SyncSignal>
                      commandQ;
    std::atomic<bool> commandInProgress{false};
    // The bus's answer to the transfer in flight, from its completion (the DMA interrupt, or inside submit() for a short
    // one). A failure is counted and the chain carries on (every word read is checked downstream: footers by parity,
    // control replies by the header echo); a reset of the bus by this driver bumps the generation, so the `failed`
    // callbacks the reset fires for what was queued are ignored.
    std::atomic<bool>          busFailed{false};
    std::atomic<std::uint32_t> busGeneration{0};

    struct BusDone {
        Tc6Raw*       self;
        std::uint32_t generation;

        template<typename Result>
        void operator()(Result r) const {
            if(generation != self->busGeneration.load(std::memory_order_relaxed)) { return; }
            if(r != Result::ok) { self->busFailed.store(true, std::memory_order_relaxed); }
            self->commandInProgress.store(false, std::memory_order_release);
        }
    };

    static_assert(sizeof(BusDone) <= SPI::Core::callbackSize,
                  "the master's CallbackSize must hold a pointer and a generation");

    // The bus back to idle before the chain is dropped: a transfer still on the wire must not run into the next one.
    void resetBus() {
        busGeneration.store(busGeneration.load(std::memory_order_relaxed) + 1,
                            std::memory_order_relaxed);
        SPI::reset();
        busFailed.store(false, std::memory_order_relaxed);
        commandInProgress = false;
    }

    // ===================================================================
    // The software stack
    // ===================================================================
    Stack stack;

    Kvasir::Net::HostContext<Traits>& host{stack.host};

    // The application API - openUdp, connectTcp, tcpListen, accept, the multicast joins - is LinkDriverBase's
    // (LinkDriver.hpp), the same on every driver.

    // `key`: the stack's 128-bit secret (NetStack's constructor; from the platform's entropy, EntropyPool.hpp).
    explicit Tc6Raw(Kvasir::Net::SecretKey key) : stack{key} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&Tc6Raw::stagePacket>(*this);
        stack.host.stagesInto(txStage);
    }

    // ===================================================================
    // Outbound frames
    // ===================================================================
    Kvasir::Net::TxStagingRing<Traits> txStage{};

    bool stagePacket(Kvasir::Net::Packet<Traits>&& frame) {
        // Fault injection: lose the frame as if the wire ate it, and report
        // success so the loss is invisible to us. What is under test is the
        // peer's retransmission and our own congestion response. Counted
        // apart from a real staging drop, as on the other drivers: one is the
        // ring saying no under load, the other a test asking for a loss.
        if(faults().fire(Kvasir::Net::FaultKind::txDrop)) {
            ++injectedDrops_;
            return true;
        }
        if(txStage.push(std::move(frame))) { return true; }
        ++stageDrops_;
        return false;
    }

    // ===================================================================
    // SPI scratch (must outlive each async transfer)
    // ===================================================================
    std::array<std::byte, controlBytes>             controlMosi_{};
    std::array<std::byte, controlBytes>             controlMiso_{};
    std::array<std::byte, chunkBytes * batchChunks> chunkMosi_{};
    std::array<std::byte, chunkBytes * batchChunks> chunkMiso_{};
    std::size_t chunksInFlight_{0};   // in the exchange on the bus

    // ===================================================================
    // Receive reassembly
    // ===================================================================
    Kvasir::Net::Packet<Traits>           rxPacket_{};
    std::array<std::byte, Traits::ethMtu> rxScratch_{};   // when the pool is dry
    std::size_t                           rxLength_{0};
    bool                                  rxInFrame_{false};
    bool                                  rxOverflowed_{false};
    bool frameRead_{false};   // and the stack not asked for turns since (run)

    // Transmit position within the frame at the head of the staging ring.
    std::size_t txOffset_{0};

    // ===================================================================
    // Runtime state
    // ===================================================================
    enum class HardwareState : std::uint8_t {
        reset,
        resetPulse,
        resetSettle,
        softwareReset,
        awaitResetComplete,
        clearResetComplete,
        configure,
        running,
        retryWait,
    };

    HardwareState hardware_{HardwareState::reset};
    Device        device_{};
    // The compiled-in options are the starting point, not the law: the PLCA
    // role is a property of the SEGMENT, and a segment whose other nodes are
    // reconfigured at runtime needs this node to follow without a
    // reflash. configureLink() replaces this and re-runs bring-up.
    LinkConfiguration        options_{Device::options()};
    typename Device::BringUp bringUp_{options_};

    bool ready_{false};
    bool dataBusy_{false};
    bool controlBusy_{false};
    bool extendedStatusPending_{false};
    bool chipRestartDue_{false};   // for a chip error, chipErrorRestartInterval after the last one

    std::uint8_t transmitCredits_{0};
    time_point   transmitStallProbeAt_{};   // next STATS8/BUFSTS question while credit is withheld
    bool         creditDiscrepancyLogged_{false};
    // When the discrepancy was last said; not set: never. Not the clock's epoch for "never": that read as "said at
    // the clock's start", and nothing was said in the first dataPathReportRearm after boot.
    Kvasir::Net::Instant<Clock> creditDiscrepancyAt_{};
    std::uint8_t                lastFooterCredits_{
      0};   // raw TXC of the last valid footer, for the discrepancy log
    std::uint32_t chunksAtProgress_{0};
    std::uint32_t chunksTxAtProgress_{0};   // a data chunk out since is progress too
    std::uint32_t probesSinceProgress_{0};
    ReceiveFooter lastFooter_{};
    std::uint32_t footersWithData_{0};
    std::uint32_t footersWithDataAtProgress_{0};
    // When the transmit side last had somewhere to go: either nothing staged,
    // or credit to send it with. See transmitStallDeadline.
    time_point   transmitProgressAt_{};
    std::uint8_t receiveBlocksAvailable_{0};
    bool         linkUp_{false};
    bool         linkWritten_{false};   // the chip was told of linkUp_ (Device::linkStatusWrite)

    time_point timeout_{};
    time_point deadline_{};
    time_point slowServiceAt_{};
    time_point linkPollAt_{};
    time_point nextPollAt_{};
    time_point dataStarted_{};
    time_point controlStarted_{};
    // When the request in flight went to the bus. Read only while `commandInProgress` says one is in flight: the
    // command watchdog counts that time and nothing else (poll()).
    time_point inFlightSince_{};

    [[nodiscard]] bool ready() const { return ready_; }

    // Where the driver is with the chip NOW, as a Kvasir::Link: answering while ready(), starting while it brings the
    // chip up, waits for the link or re-initialises it after a wedge. Never built from the life-long counters
    // healthy() reads (one recovered event would make it false for good): a Health check on it goes back to beating
    // by itself once the driver is ready again. Absent is not reported - the driver keeps resetting and trying; the
    // check's maxInterval is the budget for "not ready for too long".
    [[nodiscard]] Kvasir::Link link() const {
        return ready_ ? Kvasir::Link::answering : Kvasir::Link::starting;
    }

    // Whether the chip reports a usable medium.
    //
    // Deliberately NOT what `ready()` means. On a PLCA segment this follows
    // the beacon, and a follower that comes up before its coordinator would
    // never become ready at all - so it would never DHCP, and the device would
    // look dead rather than merely unattached. With PLCA disabled there is no
    // link concept on a shared bus and this is always true.
    [[nodiscard]] bool linkUp() const { return linkUp_; }

    [[nodiscard]] std::uint8_t chipRevision() const { return bringUp_.revision(); }

    // The options the chip is (being) configured with - the runtime truth,
    // which starts as Config::tc6Link and may have been replaced since. The
    // admin `link` report reads this rather than remembering what was
    // compiled, because after configureLink() the two differ.
    [[nodiscard]] LinkConfiguration const& linkOptions() const { return options_; }

    // Replace the link options and re-initialise the chip to apply them.
    // Bring-up is the only code that writes the PLCA and cut-through
    // registers, so re-running it IS the application mechanism; the chip is
    // unconfigured for a few milliseconds and frames in its buffers are lost
    // - TCP retransmits, UDP tolerates it, the same contract as SYNC loss.
    //
    // Callers start from link_options() and change what they mean to change:
    // `mac` and `blockPayloadSizeShift` also live in this struct, and the
    // driver's buffers are sized from the compiled payload shift, so a value
    // invented here rather than copied would desynchronise the chunk pump.
    void configureLink(LinkConfiguration const& options) {
        options_ = options;
        UC_LOG_D("tc6: link options replaced - re-initialising to apply them");
        restart();
    }

    // ===================================================================
    // Health
    // ===================================================================
    std::uint32_t stageDrops_{0};
    std::uint32_t injectedDrops_{0};
    std::uint32_t footerParityErrors_{0};
    std::uint32_t controlEchoErrors_{0};
    bool          echoReported_{false};
    std::uint32_t headerBad_{0};
    std::uint32_t syncLosses_{0};
    std::uint32_t dataPathErrors_{0};
    std::uint32_t excessiveCollisions_{0};
    std::uint32_t transmitAborts_{0};
    // Frames the staging ring held at a re-initialisation: push() had taken each, so the stack counted it sent, and
    // only this says it never reached the wire. A lost PLCA beacon keeps them: the chip still sends without one.
    std::uint32_t stageLost_{0};

    // Re-initialisations the chip asked for: STATUS1 named an error only a reset ends (Device::chipErrors).
    std::uint32_t chipErrors_{0};
    // The last of them; not set: none yet.
    Kvasir::Net::Instant<Clock> chipErrorRestartAt_{};

    // The last data-path error STATUS0 reported; not set: none yet. See extendedStatusRead.
    Kvasir::Net::Instant<Clock> dataPathErrorAt_{};

    std::uint32_t framesDropped_{0};
    std::uint32_t oversizeFrames_{0};
    std::uint32_t truncatedFrames_{0};
    std::uint32_t malformedChunks_{0};
    std::uint32_t poolExhausted_{0};
    std::uint32_t bringupFailures_{0};
    std::uint32_t bringupTimeouts_{0};
    std::uint32_t commandQStalls_{0};
    std::uint32_t transactionStalls_{0};
    std::uint32_t transmitStalls_{0};
    std::uint32_t spiErrors_{0};
    // Accounting, not errors: how many exchanges the pump performed and how
    // many of them carried payload in each direction. These exist to turn a
    // throughput number into a per-chunk cost - chunks per second is counted,
    // so unlike a timed A/B it needs no placement sweep. tx + rx do not sum
    // to the total: one chunk
    // can carry both directions, and an idle chunk carries neither. An
    // exchange carries up to chunksPerExchange chunks.
    std::uint32_t chunks_{0};
    std::uint32_t chunksTx_{0};
    std::uint32_t chunksRx_{0};
    std::uint32_t exchanges_{0};
    std::uint32_t creditPolls_{0};

    struct Health {
        std::uint32_t stageDrops{};
        std::uint32_t injectedDrops{};
        std::uint32_t footerParityErrors{};
        std::uint32_t controlEchoErrors{};
        std::uint32_t headerBad{};
        std::uint32_t syncLosses{};
        std::uint32_t dataPathErrors{};
        std::uint32_t framesDropped{};
        std::uint32_t oversizeFrames{};
        std::uint32_t truncatedFrames{};
        std::uint32_t malformedChunks{};
        std::uint32_t poolExhausted{};
        std::uint32_t bringupFailures{};
        std::uint32_t bringupTimeouts{};
        std::uint32_t commandQStalls{};
        std::uint32_t transactionStalls{};
        std::uint32_t transmitStalls{};
        std::uint32_t spiErrors{};
        std::uint32_t chunks{};
        std::uint32_t chunksTx{};
        std::uint32_t chunksRx{};
        std::uint32_t exchanges{};
        // MAC STATS10.XCOL, read-clear, accumulated at every link poll: frames the MAC gave up on
        // after 16 collisions. LAN8650/1 erratum s4 (DS80001075F) says the part may stop
        // transmitting after exactly that event; this is the counter that dates it.
        std::uint32_t excessiveCollisions{};
        // MAC STATS8.TXAIE: a transmission the MAC abandoned internally. The s4 halt signature.
        std::uint32_t transmitAborts{};
        std::uint32_t stageLost{};
        // STATUS1's BUSER, FSMSTER, TXNER, RXNER (LAN8650/1 DS60001734F 11.1.7), each answered with a reset.
        std::uint32_t chipErrors{};
        // Exchanges made only to learn whether credit is back, a frame staged and none left: at most one every
        // Timing::backpressurePoll. How often, not how long: a wait's first poll goes out at once.
        std::uint32_t creditPolls{};

        // What each counter means lives here, once, beside the name a report
        // prints - so a log line and a reader cannot disagree about it.
        static constexpr auto fields() {
            using F = Kvasir::Net::CounterField<Health>;
            return std::array{
              F{"stage_drops", &Health::stageDrops, "outbound frame dropped, staging full"},
              F{"injected_drops",
                &Health::injectedDrops,
                "outbound frame dropped by fault injection"},
              F{"footer_parity", &Health::footerParityErrors, "chunk footer failed its parity"},
              F{"control_echo", &Health::controlEchoErrors, "chip echoed a different header"},
              F{"header_bad", &Health::headerBad, "chip rejected our chunk header"},
              F{"sync_losses", &Health::syncLosses, "SYNC cleared; the chip reset itself"},
              F{"data_path", &Health::dataPathErrors, "chip reported a buffer/framing error"},
              F{"frames_dropped", &Health::framesDropped, "MAC marked a received frame bad"},
              F{"oversize", &Health::oversizeFrames, "received frame exceeded the MTU"},
              F{"truncated", &Health::truncatedFrames, "a frame started before the last ended"},
              F{"malformed", &Health::malformedChunks, "footer described an impossible window"},
              F{"pool_exhausted", &Health::poolExhausted, "no packet slot; used the copy path"},
              F{"bringup_failures", &Health::bringupFailures, "chip refused configuration"},
              F{"bringup_timeouts", &Health::bringupTimeouts, "configuration never completed"},
              F{"cmd_q_stalls", &Health::commandQStalls, "SPI command queue stopped retiring"},
              F{"txn_stalls", &Health::transactionStalls, "a bus transaction never completed"},
              F{"tx_stalls", &Health::transmitStalls, "chip granted no transmit credit"},
              F{"spi_errors", &Health::spiErrors, "SPI transfers failed (overrun, lost, refused)"},
              F{"chunks", &Health::chunks, "data-path chunks clocked", true},
              F{"chunks_tx", &Health::chunksTx, "chunks that carried a tx payload", true},
              F{"chunks_rx", &Health::chunksRx, "chunks that delivered a rx payload", true},
              F{"exchanges", &Health::exchanges, "data-path SPI exchanges (chunks per CS_N)", true},
              F{"xcol", &Health::excessiveCollisions, "MAC dropped a frame after 16 collisions"},
              F{"tx_aborts", &Health::transmitAborts, "MAC abandoned a transmission (erratum s4)"},
              F{"stage_lost", &Health::stageLost, "staged frames dropped at a re-initialisation"},
              F{"chip_errors",
                &Health::chipErrors,
                "chip reported an internal error; reset for it"},
              F{"credit_polls",
                &Health::creditPolls,
                "polls while a staged frame waited for transmit credit", true}
            };
        }
    };

    [[nodiscard]] Kvasir::Net::FaultInjectorT<Traits::faultInjection>& faults() {
        return Kvasir::Net::FaultInjectorT<Traits::faultInjection>::instance();
    }

    [[nodiscard]] Health health() const {
        return Health{stageDrops_,
                      injectedDrops_,
                      footerParityErrors_,
                      controlEchoErrors_,
                      headerBad_,
                      syncLosses_,
                      dataPathErrors_,
                      framesDropped_,
                      oversizeFrames_,
                      truncatedFrames_,
                      malformedChunks_,
                      poolExhausted_,
                      bringupFailures_,
                      bringupTimeouts_,
                      commandQStalls_,
                      transactionStalls_,
                      transmitStalls_,
                      spiErrors_,
                      chunks_,
                      chunksTx_,
                      chunksRx_,
                      exchanges_,
                      excessiveCollisions_,
                      transmitAborts_,
                      stageLost_,
                      chipErrors_,
                      creditPolls_};
    }

    // "Healthy" means nothing forced a re-initialisation and nothing was lost
    // that upper layers cannot recover. Deliberately excluded: `stage_drops`
    // and `frames_dropped` (backpressure and a bad frame on the wire - both
    // working as designed), `pool_exhausted` (the copy path did its job), and
    // `spi_errors` (a counted, recovered bus event).
    [[nodiscard]] bool healthy() const {
        return syncLosses_ == 0 && dataPathErrors_ == 0 && bringupFailures_ == 0
            && bringupTimeouts_ == 0 && commandQStalls_ == 0 && transactionStalls_ == 0
            && malformedChunks_ == 0 && chipErrors_ == 0;
    }

    // ===================================================================
    // Main pump - call every application loop iteration
    // ===================================================================
    // noinline: the application calls this once a pass from code in flash (net/Hot.hpp)
    [[NET_HOT,
      gnu::noinline]] void
    poll() {
        auto const now = Clock::now();

        // Look before judging. The watchdogs below count the time the request in flight has been on the bus, and a
        // master with no completion interrupt (the SAM's Sercom_SPIQueued) finds a request's end only when somebody
        // looks: one still on the wire when the last pass returned reads as in flight across the whole loop gap
        // behind it. This look finds an end that came in the gap. This driver's exchanges are one part each (tx and
        // rx together) on a bus whose CS is its own, so an end any look finds is its request's, and nothing of it is
        // in flight after that (W5500Raw and Ch390Raw restart the clock for a data part a look put on the bus). Not
        // there (no code) where an interrupt finds the end.
        if constexpr(requires { SPI::pollCompletion(); }) { (void)SPI::pollCompletion(); }

        // The command queue is the one thing every state depends on, so its
        // watchdog runs before the state machine rather than inside it. A
        // queue that stops retiring - one lost SPI completion is enough - would
        // otherwise leave the device looking alive and answering nothing.
        //
        // In-flight time only: the request the queue waits on has been on the
        // bus for the whole deadline. A queue that holds work with nothing in
        // flight waits for this driver, however long the application stayed
        // away from poll() - measured from the last command that retired, 6 s
        // between two polls with a register read queued counted a stall and
        // re-initialised a healthy chip.
        if(commandInProgress && !commandQ.empty()
           && now - inFlightSince_ > timings.commandQueueDeadline)
        {
            ++commandQStalls_;
            // An injected stall ends here (processCommandQ); not armed, this does nothing.
            (void)faults().fire(Kvasir::Net::FaultKind::cmdQStall);
            UC_LOG_W("tc6: command queue stalled - re-initialising");
            restart();
            return;
        }
        // Likewise for a transaction whose continuation never ran: open, and
        // nothing left in the queue that could end it. While its steps are
        // queued it is the queue's - in flight, the watchdog above; waiting for
        // the next pass, nobody's.
        if(dataBusy_ && commandQ.empty() && now - dataStarted_ > timings.transactionDeadline) {
            ++transactionStalls_;
            UC_LOG_W("tc6: chunk exchange stalled - re-initialising");
            restart();
            return;
        }
        if(controlBusy_ && commandQ.empty() && now - controlStarted_ > timings.transactionDeadline)
        {
            ++transactionStalls_;
            UC_LOG_W("tc6: control transaction stalled - re-initialising");
            restart();
            return;
        }
        // And for the transmit side, which the other two cannot see.
        //
        // Both watchdogs above ask "did a transaction I started ever finish".
        // The wedge this one catches answers yes to that every time: chunks
        // keep being exchanged, footers keep arriving, receive keeps working -
        // and every footer reports zero transmit credit, so a staged frame
        // simply never goes out. Nothing else notices, because nothing else is
        // waiting on anything. Observed lasting 26 minutes on hardware with
        // every existing counter at zero.
        //
        // "Progress" is deliberately generous: the stage is empty, the chip
        // has granted credit, or a data chunk went out since the last check.
        // The last is not optional: sending against a full chip buffer (the
        // wire is the limit - with chunk batching, a whole download long)
        // spends every credit inside the pass that got it and ends each pass
        // on a footer granting nothing, so the first two never hold at the
        // check while data moves the whole time. Without it this watchdog
        // re-initialised a healthy chip every 5 s of a long upload from the
        // device (6 such "stalls", 18 TCP retransmit timeouts in
        // one throughput set), and the 250 ms probe reported "credit gaps"
        // that were steady sending. Only a staged frame, no credit AND no
        // data chunk out, held for the whole deadline, count as stuck.
        if(ready_
           && (txStage.front() == nullptr || transmitCredits_ > 0
               || chunksTx_ != chunksTxAtProgress_))
        {
            startTransmitEpisode(now);
        } else if(ready_ && busIdle() && now >= transmitStallProbeAt_
                  && now - transmitProgressAt_ <= timings.transmitStallDeadline)
        {
            transmitStallProbeAt_ = now + timings.transmitStallProbe;
            ++probesSinceProgress_;
            // readRegister only queues; the queue has to be pumped, as the
            // extended-status read below does. Left queued, the command-queue
            // watchdog fires first and books this as a queue stall.
            readRegister(RegisterAddress{MemoryMap::mac, macStatistics8},
                         &Tc6Raw::transmitStallAbortRead);
            processCommandQ();
            return;
        } else if(ready_ && busIdle()
                  && dataStarted_ - transmitProgressAt_ > timings.transmitStallDeadline)
        {
            // The verdict is the footers', so it waits for footers read past the deadline: the last exchange
            // began after it (dataStarted_ is never later than now). Judged with now instead, on the footers of the
            // pass before a loop gap longer than the deadline, it re-initialised a chip whose next footer granted
            // credit. After a gap the first pass back exchanges and an idle pass after it judges; polled steadily,
            // that is one exchange past the deadline.
            //
            // Before the re-init, one question for the chip: BUFSTS is its own
            // view of TXC (and RCA). "Chip says 0" and "chip says 32 while every
            // footer said 0" are different bugs - the first is the part, the
            // second is this driver's accounting - and the re-init erases the
            // evidence. Seen after an unpaced UDP flood that
            // overflowed the receive buffer 686 times: credit went to zero for
            // the whole 5 s deadline. busIdle() so the read can go out;
            // the bus watchdogs above cover the other case.
            ++transmitStalls_;
            // An injected withheld credit ends here (footer parse); not armed, this does nothing.
            (void)faults().fire(Kvasir::Net::FaultKind::sendOkLost);
            transmitProgressAt_ = now;   // one read per episode, not one per poll
            readRegister(addressOf(StandardRegister::bufferStatus),
                         &Tc6Raw::transmitStallBufferStatusRead);
            processCommandQ();
            return;
        }

        switch(hardware_) {
        case HardwareState::reset:       beginReset(now); break;
        case HardwareState::resetPulse:  finishResetPulse(now); break;
        case HardwareState::resetSettle: finishResetSettle(now); break;

        case HardwareState::softwareReset:
            processCommandQ();
            if(controlBusy_) { break; }
            writeRegister(addressOf(StandardRegister::resetControl),
                          ResetControlBits::softwareReset,
                          &Tc6Raw::softwareResetIssued);
            hardware_ = HardwareState::awaitResetComplete;
            deadline_ = now + timings.resetCompleteDeadline;
            break;

        case HardwareState::awaitResetComplete:
            processCommandQ();
            // The read's continuation may have run just now and moved the state on (RESETC
            // seen): this case is over then - reading again sent a second STATUS0 read per
            // reset, and past the deadline it would have discarded the RESETC it had seen.
            if(hardware_ != HardwareState::awaitResetComplete) { break; }
            if(now > deadline_) {
                ++bringupTimeouts_;
                UC_LOG_W("tc6: RESETC never appeared - starting over");
                hardware_ = HardwareState::retryWait;
                timeout_  = now + timings.retryDelay;
                break;
            }
            if(controlBusy_ || now < timeout_) { break; }
            readRegister(addressOf(StandardRegister::status0), &Tc6Raw::resetCompleteRead);
            break;

        case HardwareState::clearResetComplete:
            processCommandQ();
            if(controlBusy_) { break; }
            // RESETC is write-1-to-clear, and clearing it is what releases the
            // chip's interrupt line.
            writeRegister(addressOf(StandardRegister::status0),
                          Status0Bits::resetComplete,
                          &Tc6Raw::resetCompleteCleared);
            break;

        case HardwareState::configure:
            processCommandQ();
            if(now > deadline_) {
                ++bringupTimeouts_;
                UC_LOG_W("tc6: configuration did not finish in time - starting over");
                hardware_ = HardwareState::retryWait;
                timeout_  = now + timings.retryDelay;
                break;
            }
            configureStep();
            break;

        case HardwareState::running: run(now); break;

        case HardwareState::retryWait:
            if(now >= timeout_) { hardware_ = HardwareState::reset; }
            break;
        }
    }

    // ===================================================================
    // Reset and bring-up
    // ===================================================================
    void restart() {
        ready_    = false;
        hardware_ = HardwareState::reset;
        // Whatever was in flight is gone; nothing may wait on it.
        resetBus();
        dataBusy_    = false;
        controlBusy_ = false;
        // Drop the queue HERE and not in beginReset(), even though that
        // clears it too. This is reached from inside processCommandQ() - a
        // footer that reports SYNC lost arrives in a CallSelf step - and
        // leaving the queue populated lets the rest of an abandoned chain
        // execute before the next poll() gets to beginReset(). Clearing it
        // also ends the drain loop immediately, which is what we want.
        commandQ.clear();
    }

    void beginReset(time_point now) {
        resetBus();
        commandQ.clear();
        ready_                  = false;
        dataBusy_               = false;
        controlBusy_            = false;
        extendedStatusPending_  = false;
        chipRestartDue_         = false;
        linkUp_                 = false;
        transmitCredits_        = 0;
        receiveBlocksAvailable_ = 0;
        txOffset_               = 0;
        transmitProgressAt_     = now;
        stageLost_ += static_cast<std::uint32_t>(txStage.clear());
        abandonReceive();
        bringUp_      = typename Device::BringUp{options_};
        echoReported_ = false;

        apply(clear(Rst{}), set(Cs{}));
        timeout_  = now + timings.resetPulse;
        hardware_ = HardwareState::resetPulse;
    }

    void finishResetPulse(time_point now) {
        if(now < timeout_) { return; }
        apply(set(Rst{}));
        timeout_  = now + timings.resetSettle;
        hardware_ = HardwareState::resetSettle;
    }

    void finishResetSettle(time_point now) {
        if(now < timeout_) { return; }
        hardware_ = HardwareState::softwareReset;
    }

    void softwareResetIssued() {
        controlBusy_ = false;
        // The chip is resetting; the first STATUS0 read is worth delaying.
        timeout_ = Clock::now() + timings.resetCompletePoll;
    }

    void resetCompleteRead() {
        controlBusy_ = false;
        // The echo check guards every READ this driver acts on, not only the
        // bring-up sequence: a corrupt reply here could show RESETC on a chip
        // still mid-reset and start configuring into the void. (The write
        // completions stay unchecked on purpose - a lost write is caught by
        // the bounded retry above each one, and its echoed value proves
        // nothing a retry would not.)
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            timeout_ = Clock::now() + timings.resetCompletePoll;
            return;
        }
        auto const status = registerValue();
        if(!isSet(status, Status0Bits::resetComplete)) {
            timeout_ = Clock::now() + timings.resetCompletePoll;
            return;
        }
        UC_LOG_D("tc6: reset complete (STATUS0 {:#010x})", status);
        hardware_ = HardwareState::clearResetComplete;
    }

    void resetCompleteCleared() {
        controlBusy_ = false;
        hardware_    = HardwareState::configure;
        deadline_    = Clock::now() + timings.bringUpDeadline;
    }

    // Walk the chip policy's bring-up sequence, one control transaction per
    // step. The policy decides everything; this only performs and reports.
    void configureStep() {
        if(controlBusy_) { return; }
        auto const operation = bringUp_.next();
        if(!operation) {
            if(bringUp_.failed()) {
                ++bringupFailures_;
                UC_LOG_E("tc6: bring-up failed - {}", describeFailure());
                // Retry rather than latch. A corrupt read of PHYID looks
                // exactly like the wrong chip, and a device that gives up for
                // ever on one bad word is worse than one that retries slowly.
                hardware_ = HardwareState::retryWait;
                timeout_  = Clock::now() + timings.retryDelay;
                return;
            }
            finishBringup();
            return;
        }
        if(operation->write) {
            writeRegister(operation->address, operation->value, &Tc6Raw::configureCompleted);
        } else {
            readRegister(operation->address, &Tc6Raw::configureCompleted);
        }
    }

    void configureCompleted() {
        controlBusy_ = false;
        // The chip echoes our command header back in the second word, and a
        // write's data in the third. If one comes back different, the control
        // bus is not carrying our words and acting on the value would be
        // acting on noise - so do not tell the policy anything, and let the
        // same operation be retried. The configuration deadline is what
        // bounds that.
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
        bringUp_.complete(registerValue());
    }

    void finishBringup() {
        applyIpConfig();
        // Credits are learned from the first footer rather than assumed: a
        // wrong guess here transmits into a full buffer.
        transmitCredits_        = 0;
        receiveBlocksAvailable_ = 0;
        auto const now          = Clock::now();
        linkPollAt_             = now + timings.linkPoll;
        slowServiceAt_          = now;
        nextPollAt_             = now;
        linkUp_                 = !Device::linkStatusRegister(options_).has_value();
        linkWritten_            = false;
        // The stall watch is the new chip's: kept from the one before, its probe was overdue, and the first pass
        // asked the stall questions before a chunk had been exchanged.
        startTransmitEpisode(now);
        ready_    = true;
        hardware_ = HardwareState::running;
        UC_LOG_D("tc6: ready (revision {}, {} configuration transactions)",
                 bringUp_.revision(),
                 bringUp_.operationsIssued());
        // A chip whose link is read says so when it is up (linkStatusRead); one that has none to read is up now.
        if(linkUp_) { stack.onLinkUp(now); }
    }

    [[nodiscard]] std::string_view describeFailure() const {
        return Device::describe(bringUp_.failure());
    }

    void applyIpConfig() {
        host.mac = Config::mac;
        if constexpr(!hasDhcp) {
            host.ip      = Config::ipConfig.ownIp;
            host.gateway = Config::ipConfig.gateway;
            host.subnet  = Config::ipConfig.subnetMask;
        }
    }

    // ===================================================================
    // Running
    // ===================================================================
    [[NET_HOT]] void run(time_point now) {
        processCommandQ();
        if(!ready_) { return; }

        // Acknowledge whatever the chip flagged through EXST before moving
        // data: a receive-buffer overflow that is never cleared keeps being
        // reported and hides the next one.
        if(extendedStatusPending_ && busIdle()) {
            readRegister(addressOf(StandardRegister::status0), &Tc6Raw::extendedStatusRead);
            processCommandQ();
        }

        // Exchange chunks while either direction has something to do, bounded
        // so one busy link cannot monopolise the loop. There is no arbitration
        // to do here and no starvation to design around, which is the one way
        // this bus is kinder than the W5500's: every exchange serves both
        // directions at once, so transmitting IS receiving.
        auto const budget = now + timings.chunkBudget;
        while(ready_ && busIdle() && Clock::now() < budget) {
            // The turn that a frame freed is told before the next one is read: it goes out in the exchange that brings
            // that one's first chunks, and costs the bus nothing (Tcp::tellTurns).
            if(std::exchange(frameRead_, false)) { stack.tcp.tellTurns(now); }
            bool const canTransmit = txStage.front() != nullptr && transmitCredits_ > 0;
            bool const canReceive  = receiveBlocksAvailable_ > 0;
            if(canTransmit || canReceive) {
                pumpDataChunk();
                processCommandQ();
                continue;
            }
            // Nothing certain to do. An exchange is still the only way to
            // learn otherwise, so poll - at the rate set by whichever thing we
            // are waiting for. Having reached the interval, exchange one chunk
            // and go round again: if it found work, the branch above drains it
            // immediately rather than waiting for the next poll().
            bool const waitsForCredit = txStage.front() != nullptr;
            auto const interval = waitsForCredit ? timings.backpressurePoll : timings.idlePoll;
            if(Clock::now() < nextPollAt_) { break; }
            nextPollAt_ = Clock::now() + interval;
            if(waitsForCredit) { ++creditPolls_; }
            pumpDataChunk();
            processCommandQ();
        }
        // An exchange found the chip reset (takeChunk): nothing more for it until it is configured. The loop went on
        // while a frame was staged, and counted and logged one reset once for every batch of it.
        if(!ready_) { return; }

        if(receiveBlocksAvailable_ > 0) { stack.tcp.ringLeftUnread(); }
        frameRead_ = false;   // the service below tells its turn
        // TCP drives the data path - service it every poll for latency.
        stack.serviceFast(now);
        // ARP, NDP, SLAAC, DHCP: second-scale housekeeping, rate-limited
        // because running it every iteration costs far more than it is worth.
        if(now >= slowServiceAt_) {
            slowServiceAt_ = now + timings.slowService;
            stack.serviceSlow(now);
            // Frames out, nothing in, the neighbour asked and silent (Net/LinkSilence.hpp; counted by the stack):
            // the chip reset and brought up again.
            if(stack.silentLinkRestart()) {
                UC_LOG_W("tc6: nothing received - restarting the chip");
                restart();
                return;
            }
            if(chipRestartDue_) {
                chipRestartIfDue(now);
                if(!ready_) { return; }
            }
        }

        if(now >= linkPollAt_ && busIdle()) {
            linkPollAt_ = now + timings.linkPoll;
            if(auto const reg = Device::linkStatusRegister(options_)) {
                readRegister(*reg, &Tc6Raw::linkStatusRead);   // chains the STATS10 read
            } else {
                // No link register to poll on this device/mode: the collision counter still
                // needs its once-a-second read (it was silent through 8 stalls with 2..73
                // excessive collisions each when it only hung off the link read).
                readRegister(RegisterAddress{MemoryMap::mac, macStatistics10},
                             &Tc6Raw::excessiveCollisionsRead);
            }
        }
    }

    [[nodiscard]] bool busIdle() const { return !dataBusy_ && !controlBusy_; }

    // Transmit had somewhere to go (poll()), or a chip was brought up (finishBringup): the stall watch starts over -
    // its deadline, its probe schedule and what it counts. Inlined: poll() runs it every pass.
    [[gnu::always_inline]] void startTransmitEpisode(time_point now) {
        chunksTxAtProgress_        = chunksTx_;
        transmitProgressAt_        = now;
        transmitStallProbeAt_      = now + timings.transmitStallProbe;
        creditDiscrepancyLogged_   = false;
        chunksAtProgress_          = chunks_;
        probesSinceProgress_       = 0;
        footersWithDataAtProgress_ = footersWithData_;
    }

    void transmitStallAbortRead() {
        controlBusy_ = false;
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;   // the next probe interval asks again
        }
        auto const aborts = registerValue() & 0xffU;
        if(aborts != 0) {
            transmitAborts_ += aborts;
            ++transmitStalls_;
            UC_LOG_W(
              "tc6: MAC aborted a transmission internally ({} TXAIE) with a frame staged and no "
              "credit - the erratum s4 halt; {} after the last credit - re-initialising",
              aborts,
              std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()
                                                                    - transmitProgressAt_));
            restart();
            return;
        }
        readRegister(addressOf(StandardRegister::bufferStatus), &Tc6Raw::transmitStallProbeRead);
    }

    void transmitStallProbeRead() {
        controlBusy_ = false;
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
        auto const bufsts = registerValue();
        // OA_BUFSTS: TXC in bits 15:8, RBA (receive blocks available) in 7:0 (LAN8650/1
        // DS60001734F 11.1.8; reset value 0x3000 - 48 credits). Not bits 7:0: those are the
        // receive blocks, not the credit count.
        auto const txc = static_cast<std::uint8_t>((bufsts >> 8U) & 0xffU);
        if(txc == 0) {
            return;
        }   // chip agrees there is no credit yet; wait, TXAIE or the deadline decides

        // The chip's register says credit, the footers said none. NOT adopted: a version of this
        // that did sent chunks on that number and the MAC aborted every time, one
        // probe interval later - 46 self-inflicted "halts" in 40 cycles. (That version read the
        // field from bits 7:0, which are RBA - so what it adopted was the receive count, not a
        // credit; the 40..47 it saw "above the footer field's 5 bits" was the real TXC field's
        // neighbourhood.) Measured with the field read right: the "gaps" this logged
        // under load (footer TXC 0, BUFSTS TXC 24) were steady sending against a full chip
        // buffer that the progress check above did not count as progress - the register is read
        // microseconds after the last footer, by when the chip has sent a frame. With data chunks
        // counted as progress there are none (0 in 20 s of each traffic mode). Adopting the
        // register's TXC was harmless then (267 times, no abort, no overflow) but changed
        // nothing. So still not adopted; the footer is the one the chunk protocol is defined on.
        // Logged once per episode, so a real discrepancy stays visible.
        // ... and no more than once per dataPathReportRearm: under contention these episodes
        // come and go every few hundred milliseconds (a device battery logged 15 in 40 s).
        if(!creditDiscrepancyLogged_
           && (!creditDiscrepancyAt_.set()
               || Clock::now() - creditDiscrepancyAt_.at() > timings.dataPathReportRearm))
        {
            creditDiscrepancyLogged_ = true;
            creditDiscrepancyAt_     = Clock::now();
            UC_LOG_W(
              "tc6: footers reported no transmit credit for {}, BUFSTS {:#010x} says TXC {} "
              "(last footer TXC {} RCA {}, {} exchanges since; staged frame {} bytes, {} sent) - "
              "not "
              "adopted",
              std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()
                                                                    - transmitProgressAt_),
              bufsts,
              txc,
              lastFooterCredits_,
              lastFooter_.receiveBlocksAvailable,
              chunks_ - chunksAtProgress_,
              txStage.front() != nullptr ? txStage.front()->data().size() : 0U,
              txOffset_);
        }
    }

    void transmitStallBufferStatusRead() {
        controlBusy_ = false;
        // maybe_unused: the log below is the only reader, and the no-log variants compile it out.
        [[maybe_unused]] auto const bufsts = controlEchoMatches() ? registerValue() : 0xffffffffU;
        UC_LOG_W(
          "tc6: no transmit credit for {} with a frame staged - BUFSTS {:#010x} "
          "(chip TXC {}, RBA {}; driver TXC {}; {} probes, {} exchanges since progress) - autopsy, "
          "then re-initialising",
          timings.transmitStallDeadline,
          bufsts,
          (bufsts >> 8U) & 0xffU,   // OA_BUFSTS: TXC 15:8, RBA 7:0 (DS60001734F 11.1.8)
          bufsts & 0xffU,
          transmitCredits_,
          probesSinceProgress_,
          chunks_ - chunksAtProgress_);
        // The receive side, which is what a shared 8 kB buffer makes the transmit side wait on:
        // what the last footer said, whether any exchange since progress carried data, and
        // whether the driver is mid-frame with nowhere to put it.
        UC_LOG_W(
          "tc6:   rx side: last footer DV {} SV {} EV {} RCA {} dropped {} sync {}; {} data "
          "footers since progress; "
          "in_frame {} rx_length {} pool_packet {} overflowed {}",
          lastFooter_.dataValid ? 1 : 0,
          lastFooter_.startValid ? 1 : 0,
          lastFooter_.endValid ? 1 : 0,
          lastFooter_.receiveBlocksAvailable,
          lastFooter_.frameDropped ? 1 : 0,
          lastFooter_.synchronised ? 1 : 0,
          footersWithData_ - footersWithDataAtProgress_,
          rxInFrame_ ? 1 : 0,
          rxLength_,
          rxPacket_ ? 1 : 0,
          rxOverflowed_ ? 1 : 0);
        readRegister(addressOf(StandardRegister::status0), &Tc6Raw::transmitStallStatus0Read);
    }

    // STATUS0 and STATUS1 as the stall found them: a transmit buffer overflow or protocol error
    // pending (STATUS0), or STATUS1.TXNER - "an internal non-recoverable transmit error ... the
    // host controller must perform a hardware or software reset" (DS60001734F 11.1.7) - which
    // the EXST path answers by itself: seen here, it did not get to.
    void transmitStallStatus0Read() {
        controlBusy_    = false;
        stallStatus_[0] = controlEchoMatches() ? registerValue() : 0xffffffffU;
        readRegister(addressOf(StandardRegister::status1), &Tc6Raw::transmitStallStatus1Read);
    }

    void transmitStallStatus1Read() {
        controlBusy_    = false;
        stallStatus_[1] = controlEchoMatches() ? registerValue() : 0xffffffffU;
        UC_LOG_W(
          "tc6:   tx side: STATUS0 {:#010x} STATUS1 {:#010x}; staged frame {} bytes, {} of "
          "it already clocked out",
          stallStatus_[0],
          stallStatus_[1],
          txStage.front() != nullptr ? txStage.front()->data().size() : 0U,
          txOffset_);
        readRegister(RegisterAddress{MemoryMap::mac, macStatistics8},
                     &Tc6Raw::transmitStallStats8Read);
    }

    void extendedStatusRead() {
        controlBusy_ = false;
        // A corrupt STATUS0 read is doubly dangerous here: garbage bits would
        // be written straight back as write-1-to-clear, wiping real pending
        // events unseen. Refuse it; extended_status_pending_ stays set, so the
        // very next run() asks again.
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
        auto const status = registerValue();
        if(isSet(status, Status0Bits::dataPathErrors)) {
            ++dataPathErrors_;
            // ONE line per episode, not one per event, and the distinction is
            // not cosmetic on this part.
            //
            // The commonest of these bits by far is RXBOE - the chip's receive
            // buffer overflowing - and MEASURED (on a 10BASE-T1S link) that is
            // not a fault at all: it is what a receiver at its ceiling looks
            // like. Offered 4 and 6 Mbit/s it never fires; at 8 Mbit/s it fires
            // 19 times; above the device's ~7.95 Mbit/s ceiling it fires 1385
            // times in EIGHT SECONDS while the delivered rate stays flat. A
            // line each meant an overloaded device spending its time writing
            // about being overloaded, which is the one thing it must not do.
            //
            // The counter is the real reporting channel - it is exact, it is on
            // the admin port and the diagnostics page, and a test can assert on
            // it. This log exists only to say "it started", so it rearms when
            // the condition has been clear for a while rather than on every
            // event.
            //
            // Decided here, at the error: the first, or the first after dataPathReportRearm without one. It was
            // decided by a STATUS0 read that showed no data-path error, and on a link at its ceiling the reads
            // behind EXST are the errors themselves - after the first episode none was said.
            auto const now = Clock::now();
            if(!dataPathErrorAt_.set() || now - dataPathErrorAt_.at() > timings.dataPathReportRearm)
            {
                UC_LOG_W(
                  "tc6: chip reported a data-path error (STATUS0 {:#010x}) - "
                  "further occurrences are counted in drv.data_path, not logged",
                  status);
            }
            dataPathErrorAt_ = now;
        }
        // HDRE is not counted here: the reply that carried it was, as header_bad (takeChunk) or control_echo.
        auto const clearing = status & Status0Bits::allWriteOneToClear;
        if(clearing == 0) {
            readChipStatus();
            return;
        }
        writeRegister(addressOf(StandardRegister::status0),
                      clearing,
                      &Tc6Raw::extendedStatusCleared);
    }

    void extendedStatusCleared() {
        controlBusy_ = false;
        readChipStatus();
    }

    // STATUS1, behind every STATUS0 read an EXST asked for - not only behind one that showed nothing. RXNER halts the
    // receive side, its buffer fills, and each frame on the medium then raises RXBOE: on a busy segment STATUS0 has
    // something to say at every look, and an error asked for only when it has not would never be found.
    void readChipStatus() {
        if constexpr(requires { Device::chipErrors; }) {
            readRegister(addressOf(StandardRegister::status1), &Tc6Raw::chipStatusRead);
        } else {
            extendedStatusPending_ = false;
        }
    }

    void chipStatusRead() {
        controlBusy_ = false;
        // As for STATUS0: refused, and extendedStatusPending_ has the next run() ask again.
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
        // Nothing here asks for a reset - or it is known, masked, and the reset for it on its way.
        if(chipRestartDue_ || !isSet(registerValue(), Device::chipErrors)) {
            extendedStatusPending_ = false;
            return;
        }
        // A reset costs every frame in the chip, and one bit of this word turned over on the bus looks the same
        // (nothing protects the value of a read): the bits stay set until they are cleared, so ask once more.
        readRegister(addressOf(StandardRegister::status1), &Tc6Raw::chipErrorConfirmed);
    }

    // The chip has met an error that only a reset ends. Nothing in STATUS1 is cleared for it: the reset does that,
    // and until then the bits are the truth.
    void chipErrorConfirmed() {
        controlBusy_ = false;
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
        auto const status = registerValue();
        // Gone: it was the bus. Asked again from STATUS0 on.
        if(!isSet(status, Device::chipErrors)) { return; }
        auto const now = Clock::now();
        if(chipErrorRestartAt_.set()
           && now - chipErrorRestartAt_.at() < timings.chipErrorRestartInterval)
        {
            // Back so soon: the reset waits (run()). Masked until then, because the bits hold EXST in every footer
            // and each would have the driver ask all of this again; STATUS0's events are still seen.
            UC_LOG_W(
              "tc6: internal chip error again (STATUS1 {:#010x}) - re-initialising {} after the "
              "last one",
              status,
              timings.chipErrorRestartInterval);
            writeRegister(addressOf(StandardRegister::interruptMask1),
                          Device::chipErrorsMasked,
                          &Tc6Raw::chipErrorsMasked);
            return;
        }
        UC_LOG_W("tc6: internal chip error (STATUS1 {:#010x}) - re-initialising", status);
        restartForChipError(now);
    }

    void chipErrorsMasked() {
        controlBusy_ = false;
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
        extendedStatusPending_ = false;
        chipRestartDue_        = true;
    }

    [[NET_COLD]] void chipRestartIfDue(time_point now) {
        if(now - chipErrorRestartAt_.at() < timings.chipErrorRestartInterval) { return; }
        restartForChipError(now);
    }

    void restartForChipError(time_point now) {
        ++chipErrors_;
        chipErrorRestartAt_ = now;
        restart();
    }

    // MMS 1, STATS0 at 0x0208 (DS60001734F §11.2.26; the overview text's "0x288" is a typo -
    // reading 0x0290.. returned zeros through twenty stalls).
    static constexpr std::uint16_t macStatistics8{0x0210};    // TXAIE
    static constexpr std::uint16_t macStatistics9{0x0211};    // TXAEE/TXFUR/TXBUR/...
    static constexpr std::uint16_t macStatistics10{0x0212};   // XCOL in bits 7:0

    void excessiveCollisionsRead() {
        controlBusy_ = false;
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
        auto const xcol = registerValue() & 0xffU;
        if(xcol != 0) {
            excessiveCollisions_ += xcol;
            UC_LOG_W("tc6: {} frame(s) dropped after 16 collisions (total {})",
                     xcol,
                     excessiveCollisions_);
        }
        // STATS8 (TXAIE) is deliberately NOT read here: it is read-clear, and a periodic reader
        // consumed the wedge signature before the stall probe could act on it (9 of 55 wedges in
        // one run went to the 5 s deadline that way). The probe is its only reader.
    }

    // The stall autopsy, one register per step: BUFSTS said TXC 0, now the
    // MAC's own transmit statistics before the re-init wipes them.
    std::uint32_t stallStats_[3]{};
    std::uint32_t stallStatus_[2]{};   // STATUS0, STATUS1 at a transmit stall

    void transmitStallStats8Read() {
        controlBusy_   = false;
        stallStats_[0] = controlEchoMatches() ? registerValue() : 0xffffffffU;
        readRegister(RegisterAddress{MemoryMap::mac, macStatistics9},
                     &Tc6Raw::transmitStallStats9Read);
    }

    void transmitStallStats9Read() {
        controlBusy_   = false;
        stallStats_[1] = controlEchoMatches() ? registerValue() : 0xffffffffU;
        readRegister(RegisterAddress{MemoryMap::mac, macStatistics10},
                     &Tc6Raw::transmitStallStats10Read);
    }

    void transmitStallStats10Read() {
        controlBusy_   = false;
        stallStats_[2] = controlEchoMatches() ? registerValue() : 0xffffffffU;
        // Not counted again: poll() counted this stall where the deadline found it, before the autopsy
        // began (one episode moved tx_stalls by 2 until a test counted it exactly).
        UC_LOG_W(
          "tc6: no transmit credit for {} with a frame staged - "
          "STATS8 {:#010x} STATS9 {:#010x} STATS10 {:#010x} (xcol {} now, {} since boot) - "
          "re-initialising",
          timings.transmitStallDeadline,
          stallStats_[0],
          stallStats_[1],
          stallStats_[2],
          stallStats_[2] & 0xffU,
          excessiveCollisions_ + (stallStats_[2] & 0xffU));
        restart();
    }

    void linkStatusRead() {
        controlBusy_ = false;
        // A corrupt read must not flap the link state; the next linkPoll is
        // never more than a second away.
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
        bool const wasUp = linkUp_;
        linkUp_          = Device::linkIsUp(registerValue());
        if(linkUp_ != wasUp) { linkWritten_ = false; }
        writeLinkStatus();
        if(linkUp_ != wasUp) {
            UC_LOG_D("tc6: link {}", linkUp_ ? std::string_view{"up"} : std::string_view{"down"});
            // This driver had no link-lost handling at all: a cable moved to
            // another segment kept the old address, neighbours and
            // connections. Same call as the other two.
            if(!linkUp_) { stack.onLinkLost(Clock::now()); }
            if(linkUp_) { stack.onLinkUp(Clock::now()); }
        }
    }

    // Tell a chip that wants to know (Device::linkStatusWrite) what its link is, once a change, then go on with the
    // link poll.
    void writeLinkStatus() {
        if constexpr(requires { Device::linkStatusWrite(true); }) {
            if(!linkWritten_) {
                auto const operation = Device::linkStatusWrite(linkUp_);
                writeRegister(operation.address, operation.value, &Tc6Raw::linkStatusWritten);
                return;
            }
        }
        readExcessiveCollisions();
    }

    void linkStatusWritten() {
        controlBusy_ = false;
        // Not taken for written on a corrupt echo: the next link poll writes it again.
        linkWritten_ = controlEchoMatches();
        if(!linkWritten_) { noteEchoMismatch(); }
        readExcessiveCollisions();
    }

    // Piggy-back on the link poll: STATS10 is read-clear, so each read is
    // the count since the last one, and once a second is often enough to
    // date a transmit stall against the collision that (erratum s4) causes it.
    void readExcessiveCollisions() {
        readRegister(RegisterAddress{MemoryMap::mac, macStatistics10},
                     &Tc6Raw::excessiveCollisionsRead);
    }

    // ===================================================================
    // Control register access
    // ===================================================================
    void writeRegister(RegisterAddress address,
                       std::uint32_t   value,
                       void (Tc6Raw::*done)()) {
        controlBusy_    = true;
        controlStarted_ = Clock::now();
        Kvasir::Net::storeBigEndian<std::uint32_t>(
          controlMosi_,
          0,
          ControlHeader{.write = true, .address = address}.word());
        Kvasir::Net::storeBigEndian<std::uint32_t>(controlMosi_, controlWordBytes, value);
        Kvasir::Net::storeBigEndian<std::uint32_t>(controlMosi_, controlValueOffset, 0);
        exchange(controlBytes, done, controlMosi_, controlMiso_);
    }

    void readRegister(RegisterAddress address,
                      void (Tc6Raw::*done)()) {
        controlBusy_    = true;
        controlStarted_ = Clock::now();
        Kvasir::Net::storeBigEndian<std::uint32_t>(
          controlMosi_,
          0,
          ControlHeader{.write = false, .address = address}.word());
        Kvasir::Net::storeBigEndian<std::uint32_t>(controlMosi_, controlWordBytes, 0);
        Kvasir::Net::storeBigEndian<std::uint32_t>(controlMosi_, controlValueOffset, 0);
        exchange(controlBytes, done, controlMosi_, controlMiso_);
    }

    [[nodiscard]] std::uint32_t registerValue() const {
        return Kvasir::Net::loadBigEndian<std::uint32_t>(std::span<std::byte const>{controlMiso_},
                                                         controlValueOffset);
    }

    // The chip repeats our command header in the second MISO word. Comparing
    // it against what we sent is the cheapest end-to-end check there is that
    // the bus is wired and clocked correctly - and it costs nothing, because
    // the word is already in the buffer.
    // Count an echo mismatch, and say what actually came back the FIRST time
    // after each reset.
    //
    // The counter on its own cannot tell the two failures apart, and they
    // have nothing in common but the symptom: a chip that is unpowered, not
    // wired, or held in reset leaves MISO undriven, so the word reads all
    // zeroes or all ones depending on which way the line is pulled - whereas
    // a bus that is clocked wrongly, or has SDI and SDO swapped, returns a
    // word that is neither. One line of log decides which, and the first
    // bring-up on a new board is exactly when nobody knows.
    void noteEchoMismatch() {
        ++controlEchoErrors_;
        if(echoReported_) { return; }
        echoReported_ = true;
        UC_LOG_W("tc6: control echo mismatch - MOSI {::#04x} MISO {::#04x}",
                 std::span<std::byte const>{controlMosi_}.first(controlBytes),
                 std::span<std::byte const>{controlMiso_}.first(controlBytes));
    }

    // The header's echo, and of a write its data's too: that comes back a word
    // behind like the header (OPEN Alliance TC6 7.4.2). A value with a bit
    // turned over on the bus is written as it arrived - PROTE is off - and the
    // header's echo says nothing of it. Taken for done, one such bit in the
    // bring-up left a chip configured wrong until the next reset.
    [[nodiscard]] bool controlEchoMatches() const {
        std::span<std::byte const> const sent{controlMosi_};
        std::span<std::byte const> const reply{controlMiso_};
        auto const header = Kvasir::Net::loadBigEndian<std::uint32_t>(sent, 0);
        if(header != Kvasir::Net::loadBigEndian<std::uint32_t>(reply, controlEchoOffset)) {
            return false;
        }
        return !isSet(header, ControlHeader::writeBit)
            || Kvasir::Net::loadBigEndian<std::uint32_t>(sent, controlWordBytes) == registerValue();
    }

    // ===================================================================
    // Data chunks
    // ===================================================================
    void pumpDataChunk() {
        if(dataBusy_) { return; }
        dataBusy_    = true;
        dataStarted_ = Clock::now();

        // Abandon the bus with the transfer marked in flight: no completion
        // will ever arrive, which is what a lost DMA completion looks like
        // from here. `data_busy_` stays set, `busIdle()` stays false, and the
        // 250 ms transaction watchdog in poll() is the only thing that can
        // clear it. Returning BEFORE the exchange is the point - starting it
        // would let the completion arrive and unwedge the driver.
        if(faults().fire(Kvasir::Net::FaultKind::spiWedge)) {
            UC_LOG_W("tc6: FAULT spi_wedge - abandoning a chunk exchange");
            return;
        }

        // As many chunks as the transmit credits fill, then idle ones up to what the chip has
        // waiting - each chunk is full duplex, so a transmit chunk receives too.
        std::size_t transmitting = 0;
        while(transmitting < batchChunks && transmitCredits_ != 0
              && buildTransmitChunk(transmitting))
        {
            ++transmitting;
        }
        std::size_t const waiting = std::min<std::size_t>(receiveBlocksAvailable_, batchChunks);
        chunksInFlight_           = std::max({transmitting, waiting, std::size_t{1}});
        for(std::size_t i = transmitting; i < chunksInFlight_; ++i) { buildIdleChunk(i); }
        chunks_ += static_cast<std::uint32_t>(chunksInFlight_);
        chunksTx_ += static_cast<std::uint32_t>(transmitting);
        ++exchanges_;

        exchange(chunkBytes * chunksInFlight_, &Tc6Raw::dataChunkDone, chunkMosi_, chunkMiso_);
    }

    void buildIdleChunk(std::size_t index) {
        writeChunkHeader(index, TransmitHeader::idle());
        std::ranges::fill(chunkPayload(index), std::byte{0});
    }

    // Fill the chunk from the head of the staging ring. Returns false when
    // there is nothing staged, in which case the caller sends an idle chunk -
    // which still pulls the receive side, and is the only reason this bus ever
    // moves when we have nothing to say.
    bool buildTransmitChunk(std::size_t index) {
        Kvasir::Net::Packet<Traits>* slot = txStage.front();
        if(slot == nullptr) { return false; }

        auto const frame   = slot->data();
        auto const pending = frame.subspan(std::min(txOffset_, frame.size()));
        auto const sending = pending.first(std::min(pending.size(), chunkPayloadBytes));
        bool const isFirst = txOffset_ == 0;
        bool const isLast  = sending.size() == pending.size();

        // SWO is always zero: a frame we build starts at word 0 of the payload.
        // EBO names the last valid byte with EV set and is zero without it (TC6 7.3.6).
        writeChunkHeader(index,
                         TransmitHeader{.dataValid       = true,
                                        .startValid      = isFirst,
                                        .startWordOffset = 0,
                                        .endValid        = isLast,
                                        .endByteOffset   = static_cast<std::uint8_t>(
                                          isLast ? sending.size() - 1 : 0)});

        auto const payload = chunkPayload(index);
        std::ranges::copy(sending, payload.begin());
        std::ranges::fill(payload.subspan(sending.size()), std::byte{0});

        txStage.begin();
        txOffset_ += sending.size();
        if(isLast) {
            // The bytes are on their way into the chip's buffer; the pool slot
            // can go back now. If the exchange is corrupted the frame is lost,
            // which is the same contract every driver here has: TCP
            // retransmits, UDP tolerates it.
            txStage.pop();
            txOffset_ = 0;
        }
        // One credit is now spent. The next footer replaces this estimate with
        // the chip's own count; until then, do not overrun it.
        if(transmitCredits_ > 0) { --transmitCredits_; }
        return true;
    }

    [[NET_HOT]] void writeChunkHeader(std::size_t           index,
                                      TransmitHeader const& header) {
        Kvasir::Net::storeBigEndian<std::uint32_t>(chunkMosi_, index * chunkBytes, header.word());
    }

    [[nodiscard]] std::span<std::byte> chunkPayload(std::size_t index) {
        return std::span{chunkMosi_}.subspan(index * chunkBytes + headerBytes, chunkPayloadBytes);
    }

    // MISO of a chunk: its payload, then its footer.
    [[nodiscard]] std::span<std::byte const> receivedChunk(std::size_t index) const {
        return std::span<std::byte const>{chunkMiso_}.subspan(index * chunkBytes, chunkBytes);
    }

    [[NET_HOT]] void dataChunkDone() {
        dataBusy_ = false;
        // In bus order: each footer says what the chip held after its own chunk, so the last
        // one read is the newest view of the credits and of what is waiting.
        for(std::size_t i = 0; i < chunksInFlight_; ++i) {
            if(!takeChunk(receivedChunk(i))) { return; }
        }
    }

    // One chunk's reply. False when the rest of the batch is meaningless: the driver restarted, or the chip stopped
    // listening at this chunk's header.
    bool takeChunk(std::span<std::byte const> chunk) {
        auto const word = Kvasir::Net::loadBigEndian<std::uint32_t>(chunk, chunkPayloadBytes);
        // The footer carries its own odd parity. A footer that fails it is a
        // corrupt word, and every field in it - the credit count, the frame
        // boundaries, the SYNC bit - would be a lie. Believing one would
        // desynchronise reassembly or transmit into a full buffer, so the
        // whole chunk is discarded instead. The payload that came with it is
        // dropped too: without a trustworthy footer there is no way to know
        // which of its bytes were frame data.
        if(!hasOddParity(word)) {
            ++footerParityErrors_;
            abandonReceive();
            // Forget the credit counts as well, and this is the part that is
            // easy to miss: they came from EARLIER footers and are now simply
            // unknown. Leaving them is worse than clearing them in both
            // directions. A stale `receiveBlocksAvailable` makes the drain
            // loop below keep exchanging chunks at full rate for its whole
            // budget, every poll, believing data is waiting - and if footers
            // keep failing it never learns otherwise. A stale
            // `transmitCredits` is worse still: it authorises writing into a
            // chip buffer whose occupancy we no longer know, which is how a
            // transmit overflow happens.
            //
            // Zero is the safe value for both. The next chunk of the batch, or
            // the very next exchange - an idle chunk within `idlePoll` at the
            // latest - re-learns them from a footer that does pass its parity.
            transmitCredits_        = 0;
            receiveBlocksAvailable_ = 0;
            return true;
        }

        auto const footer = ReceiveFooter::parse(word);

        // The chip could not read one of our headers. It answers every word behind it, footers included, with one
        // constant: EXST and HDRB set and all else clear, SYNC too (OPEN Alliance TC6 7.5.1). That is no state of the
        // chip's: taken for a footer it said "SYNC lost", and one bit error on the bus reset a healthy chip. It has
        // dropped the frame coming in, which is still staged unless its last chunk went out, and goes from its start
        // again; it has ended the one going out; and it ignored the rest of this exchange. HDRE comes with the next
        // footer's EXST.
        if(footer.headerBad) {
            ++headerBad_;
            transmitCredits_        = 0;
            receiveBlocksAvailable_ = 0;
            txOffset_               = 0;
            abandonReceive();
            return false;
        }

        // Pretend the chip granted no credit, however much it actually did.
        //
        // This is the LAN8651's version of a lost completion: the bus keeps
        // working, footers keep arriving, receive keeps flowing, and a staged
        // frame simply never leaves. It is the exact state a board sat in for
        // twenty-six minutes while every counter read zero - so
        // the fault reproduces the real failure rather than an invented one,
        // and it is the only way the transmit-stall watchdog added afterwards
        // gets exercised on hardware instead of only in a host test.
        //
        // Named `send_ok_lost` because that is what the kind already means on
        // the other two drivers: the completion that authorises the next frame
        // never arrives. The radio spells the same idea as withheld credit too.
        // Note what this does NOT do: it takes the credit away and lets every
        // other field through. Returning early here would stop receive as well,
        // which is a different failure and a much more obvious one - the whole
        // character of this wedge is that everything except transmit keeps
        // working, so a fault that also kills RX would not reproduce it.
        //
        // Only asked here: the count is used up where the transmit-stall
        // deadline answers it (poll()), so one count is one stall held until
        // then, however many footers arrive meanwhile.
        transmitCredits_   = faults().armed(Kvasir::Net::FaultKind::sendOkLost)
                             ? std::uint8_t{0}
                             : footer.transmitCredits;
        lastFooterCredits_ = footer.transmitCredits;
        lastFooter_        = footer;
        if(footer.dataValid) { ++footersWithData_; }
        receiveBlocksAvailable_ = footer.receiveBlocksAvailable;

        if(footer.extendedStatus) { extendedStatusPending_ = true; }

        // SYNC only clears on a reset of the chip, so seeing it clear while
        // running means the chip restarted underneath us and has lost its
        // whole configuration. Nothing short of a full re-initialisation puts
        // that right.
        if(!footer.synchronised) {
            ++syncLosses_;
            UC_LOG_W("tc6: SYNC lost - the chip reset itself, re-initialising");
            restart();
            return false;
        }

        if(footer.dataValid) {
            ++chunksRx_;
            processReceiveChunk(footer, chunk.first(chunkPayloadBytes));
        }
        return true;
    }

    // ===================================================================
    // Receive reassembly
    //
    // A frame arrives with SV set on its first chunk - its bytes starting SWO
    // words into the payload - and EV set on its last, ending at EBO.
    // Zero-aligned receive is requested during bring-up, which makes SWO
    // always zero, but the general case is handled anyway: a chip that did not
    // take the setting must not silently corrupt every frame.
    // ===================================================================
    void processReceiveChunk(ReceiveFooter const&       footer,
                             std::span<std::byte const> payload) {
        auto const begin = footer.payloadBegin();
        auto const end   = footer.payloadEnd(chunkPayloadBytes);

        // A window that runs backwards or past the payload cannot be acted on.
        if(begin > end || end > chunkPayloadBytes) {
            ++malformedChunks_;
            abandonReceive();
            return;
        }

        if(footer.startValid) {
            // A frame started while another was still open: the previous one
            // never got its EV and its bytes are meaningless.
            if(rxInFrame_) { ++truncatedFrames_; }
            beginReceiveFrame();
        }

        // A continuation with no frame open - the start was lost, so its bytes
        // belong to nothing.
        if(!rxInFrame_) { return; }

        appendReceive(payload.subspan(begin, end - begin));

        if(footer.endValid) { deliverReceiveFrame(footer.frameDropped); }
    }

    void beginReceiveFrame() {
        // Land the frame in a pool packet so a UDP payload reaches the
        // application without another copy; fall back to the scratch buffer
        // when the pool is dry, which is the copying path both other drivers
        // also keep.
        rxPacket_ = host.pool != nullptr ? host.pool->allocate(Traits::ethMtu)
                                         : Kvasir::Net::Packet<Traits>{};
        if(!rxPacket_) { ++poolExhausted_; }
        rxLength_     = 0;
        rxOverflowed_ = false;
        rxInFrame_    = true;
    }

    [[nodiscard]] std::span<std::byte> receiveWindow() {
        return rxPacket_ ? rxPacket_.data() : std::span<std::byte>{rxScratch_};
    }

    void appendReceive(std::span<std::byte const> bytes) {
        auto const room = receiveWindow();
        if(rxLength_ + bytes.size() > room.size()) {
            // Longer than anything this link may carry. Keep consuming the
            // chunks so reassembly stays aligned, and drop the frame at EV.
            rxOverflowed_ = true;
            return;
        }
        std::ranges::copy(bytes, room.subspan(rxLength_).begin());
        rxLength_ += bytes.size();
    }

    void deliverReceiveFrame(bool droppedByMac) {
        frameRead_ = true;
        if(droppedByMac) { ++framesDropped_; }
        if(rxOverflowed_) { ++oversizeFrames_; }

        bool const usable = !droppedByMac && !rxOverflowed_ && rxLength_ >= minimumFrameBytes;
        // Fault injection sits here, where both delivery paths meet, rather
        // than inside either of them - an injector on one path alone never
        // fires when the other is in use.
        if(usable && !faults().fire(Kvasir::Net::FaultKind::rxDrop)) {
            if(rxPacket_) {
                rxPacket_.shrink(rxLength_);
                stack.onFrame(std::move(rxPacket_), Clock::now());
            } else {
                stack.onFrame(std::span{rxScratch_}.first(rxLength_), Clock::now());
            }
        }
        abandonReceive();
    }

    void abandonReceive() {
        rxPacket_.reset();
        rxLength_     = 0;
        rxInFrame_    = false;
        rxOverflowed_ = false;
    }

    // ===================================================================
    // SPI command-queue engine
    // ===================================================================
    [[NET_HOT]] void processCommandQ() {
        // The command queue stops retiring, exactly as one lost SPI completion
        // would leave it, and the 250 ms watchdog in poll() has to notice: the
        // first pass with work puts a request in flight that no completion will
        // ever end (none is handed to the bus), and every pass after it waits
        // on that - returning at once, where a real one spins out its budget.
        //
        // This fault once reported `fired 0` on every hardware run:
        // the kind existed, the admin port armed it happily, and no driver code
        // ever asked - so the test failed while looking like a device defect.
        // A fault kind nothing consumes is worse than a missing one, because it
        // reports success at being armed.
        //
        // The count is used up where the watchdog answers it (poll()), so one
        // count is one stall held until then, however many passes that is -
        // the same meaning it has on the W5500 and the CH390.
        if(faults().armed(Kvasir::Net::FaultKind::cmdQStall)) {
            if(!commandInProgress && !commandQ.empty()) {
                inFlightSince_    = Clock::now();
                commandInProgress = true;
            }
            return;
        }
        auto const end = Clock::now() + timings.commandBudget;
        while(!commandQ.empty() && end > Clock::now()) {
            // The transfer in flight ends at its completion (a short one inside submit(): no spin at all).
            if(commandInProgress) {
                continue;   // in flight - spin briefly, bounded by the budget
            }
            if(busFailed.exchange(false, std::memory_order_relaxed)) {
                // An overrun, the master's timeout or a refusal: the bytes just read may be garbage, the bus is not
                // broken (the master ended the transfer). Every word this driver reads is validated downstream -
                // footers by parity, control replies by the header echo - so count it and carry on.
                ++spiErrors_;
            }
            auto const command = commandQ.front();
            commandQ.pop();
            if(std::holds_alternative<typename Commands::Yield>(command)) { return; }
            std::visit([&](auto const& step) { handle(step); }, command);
        }
    }

    void handle(typename Commands::Yield) {}

    void handle(typename Commands::Select) { apply(clear(Cs{})); }

    void handle(typename Commands::Deselect) {
        apply(set(Cs{}));
        // CS_N high time: 40 ns minimum (LAN8650/1 DS60001734F, table 9-9,
        // tcht). This driver issues transactions back to back - a chunk
        // exchange followed immediately by the next one - so nothing else
        // guarantees that gap, and at 250 MHz forty nanoseconds is ten
        // instructions. 50 ns rather than 40 because the delay is a lower
        // bound on a clock this cheap to spend.
        Clock::template delay<std::chrono::nanoseconds, 50>();
    }

    void handle(typename Commands::FullDuplex const& step) {
        if(step.transmit.empty()) {
            return;
        }   // nothing to clock (the queued master refuses an empty request)
        typename SPI::Request r{};
        r.setup           = busSetup;
        r.tx              = step.transmit;
        r.rx              = step.receive;
        r.callback        = BusDone{this, busGeneration.load(std::memory_order_relaxed)};
        inFlightSince_    = Clock::now();
        commandInProgress = true;   // before submit(): a short transfer ends inside it
        if(!SPI::submit(r)) {
            busFailed.store(true, std::memory_order_relaxed);
            commandInProgress = false;
        }
    }

    void handle(typename Commands::CallSelf const& step) { std::invoke(step.function, this); }

    // One transaction: chip select low for whatever `queue` puts in.
    template<typename QueueSteps>
    void selected(QueueSteps&& queue) {
        commandQ.push(typename Commands::Select{});
        std::forward<QueueSteps>(queue)();
        commandQ.push(typename Commands::Deselect{});
    }

    void exchange(std::size_t bytes,
                  void (Tc6Raw::*done)(),
                  std::span<std::byte const> transmit,
                  std::span<std::byte>       receive) {
        selected([&]() {
            commandQ.push(
              typename Commands::FullDuplex{transmit.first(bytes), receive.first(bytes)});
        });
        commandQ.push(typename Commands::CallSelf{done});
    }
};

}   // namespace Kvasir::Tc6

#pragma once
// W5500 driven in MACRAW mode (raw Ethernet frames on socket 0) with a
// self-written TCP/IP stack (ARP + IPv4 + ICMP + UDP + TCP) running in software
// on the host MCU. (The chip can also run TCP/UDP in its own hardware sockets;
// chip's built-in hardware sockets. The two cannot be used at the same time.
//
// It uses: the SPI `Header` builder (W5500Header.hpp), the address types
// (MacAddress / Ipv4Address / Gateway / SubnetMask) and IP-config types, and the
// same async SPI command-queue pattern. The protocol stack lives in Net/*.hpp
// and is hardware-agnostic; this file is the only part that talks SPI.

#include "kvasir/Atomic/Queue.hpp"
#include "kvasir/Devices/Log.hpp"
#include "kvasir/Hal/Spi.hpp"
#include "kvasir/Io/Claims.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/CounterFields.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/TxStagingRing.hpp"
#include "kvasir/Net/drivers/W5500Header.hpp"
#include "kvasir/Net/drivers/W5500Registers.hpp"
#include "kvasir/Net/drivers/W5500SpiCommands.hpp"
#include "kvasir/Util/Link.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <variant>

/// SPI: a queued SPI master (kvasir_devices SPI/QueuedFront.hpp shape: Request, Result, submit, reset, setup, turn -
/// the application's loop calls its turn()). One request per bus access: a header and the data behind it under one CS,
/// the header as the request's `command`; CS stays this driver's (Lines{}). Config::spiCeiling: the fastest SCK the
/// application gives the chip (W5500 datasheet 1.1.0, 5.5.4 SPI Timing: FSCK 80 MHz design, 33.3 MHz guaranteed).
template<typename Clock_, typename SPI, typename Cs, typename Rst, typename Config_>
struct W5500Raw
  : Kvasir::Net::LinkDriverBase<W5500Raw<Clock_, SPI, Cs, Rst, Config_>,
                                Kvasir::Net::NetStack<Clock_, Config_>> {
    // Startup: CS and RST are driven here and configured in the application's pin list; a
    // pin missing there is a build error (kvasir/StartUp/Resources.hpp).
    using Claims = Kvasir::Io::PinClaims<Cs, Rst>;

    using Config = Config_;
    // TC6-specific link options on this driver are a config error, not a
    // no-op: they would compile fine and configure nothing, and a PLCA role
    // the running image silently lacks is the misconfiguration every PLCA
    // document here warns produces a mute node.
    static_assert(
      !requires { Config::tc6Link; },
      "Config::tc6Link is TC6-specific (LAN8650) - this driver ignores it");
    using Clock = Clock_;
    static_assert(
      requires { Config::spiCeiling; },
      "Config::spiCeiling: the SPI clock ceiling for the W5500 (no default: say what the board "
      "runs)");
    /// SPI mode 3 (CPOL 1, CPHA 1): the W5500 takes mode 0 and mode 3 (datasheet 1.1.0, 2.1 "SPI Operation Mode"); 3 is
    /// what every firmware here ran.
    static constexpr auto busSetup = SPI::setup(Kvasir::Hal::ClockMode::mode3, Config::spiCeiling);

    // ----- chip register addresses (socket 0 + common) ----------------------
    //
    // Short local names for the handful this driver touches; the ADDRESSES
    // come from W5500Registers.hpp, which both drivers for this chip share.
    // They used to be spelled out here as well, which is how two files ended
    // up describing one piece of silicon.
    using Header         = Kvasir::Wiznet::Header;
    using CommonRegister = Kvasir::Wiznet::CommonRegister;
    using SocketRegister = Kvasir::Wiznet::SocketRegister;

    static constexpr std::uint16_t snMr        = addressOf(SocketRegister::mode);
    static constexpr std::uint16_t snCr        = addressOf(SocketRegister::command);
    static constexpr std::uint16_t snSr        = addressOf(SocketRegister::status);
    static constexpr std::uint16_t snRxbufSize = addressOf(SocketRegister::receiveBufferSize);
    static constexpr std::uint16_t snTxbufSize = addressOf(SocketRegister::transmitBufferSize);
    static constexpr std::uint16_t snTxFsr     = addressOf(SocketRegister::txFreeSize);
    static constexpr std::uint16_t snTxRd      = addressOf(SocketRegister::txReadPointer);
    static constexpr std::uint16_t snTxWr      = addressOf(SocketRegister::txWritePointer);
    static constexpr std::uint16_t snRxRsr     = addressOf(SocketRegister::rxReceivedSize);
    static constexpr std::uint16_t snRxRd      = addressOf(SocketRegister::rxReadPointer);

    static constexpr std::uint16_t commonMr      = addressOf(CommonRegister::mode);
    static constexpr std::uint16_t commonShar    = addressOf(CommonRegister::sourceHardwareAddress);
    static constexpr std::uint16_t commonPhycfgr = addressOf(CommonRegister::phyConfiguration);
    static constexpr std::uint16_t commonVersionr = addressOf(CommonRegister::chipVersion);

    // socket commands / status
    static constexpr std::byte cmdOpen    = Kvasir::Wiznet::SocketCommand::open;
    static constexpr std::byte cmdClose   = Kvasir::Wiznet::SocketCommand::close;
    static constexpr std::byte cmdSend    = Kvasir::Wiznet::SocketCommand::send;
    static constexpr std::byte cmdRecv    = Kvasir::Wiznet::SocketCommand::receive;
    static constexpr std::byte sockMacRaw = Kvasir::Wiznet::SocketStatus::macRaw;
    // MACRAW with NO chip MAC filter: IPv6 NDP/RA arrive on 33:33 multicast which
    // a MAC filter would drop, so we receive everything and filter in software.
    static constexpr std::byte modeMacRaw = Kvasir::Wiznet::SocketMode::macRaw;

    static constexpr std::uint16_t bufMask = Kvasir::Wiznet::socket0BufferMask;

    using Stack  = Kvasir::Net::NetStack<Clock, Config>;
    using Traits = Kvasir::Net::net_traits_of_t<Config>;

    // The receive window fits socket 0's 16 KiB ring (W5500 datasheet 3.3; MACRAW: a 2-octet length before each
    // frame, W5500Registers.hpp): what does not fit the chip drops unseen (NetTraits.hpp tcpWindowFrames).
    static_assert(
      Kvasir::Net::tcpWindowFrames<Traits>()
        <= Kvasir::Net::ringFrames<Traits>(Kvasir::Wiznet::socket0BufferBytes,
                                           Kvasir::Wiznet::macRawLengthBytes),
      Kvasir::Net::assertMessage(
        "The TCP receive window lets the peers have ",
        Kvasir::Net::tcpWindowFrames<Traits>(),
        " full frames under way, the W5500's receive ring holds ",
        Kvasir::Net::ringFrames<Traits>(Kvasir::Wiznet::socket0BufferBytes,
                                        Kvasir::Wiznet::macRawLengthBytes),
        ": the chip would drop the rest. Share the ring (tcp.linkRxBytes = ring octets / "
        "octets of a full frame there * its payload), or count tcp.rxBytes in the smallest "
        "full segments (IPv6, with the timestamp option where that is on: tcpWindowFrames)."));

    static constexpr bool hasDhcp    = Stack::hasDhcp;
    static constexpr bool wantDhcpv6 = Stack::wantDhcpv6;

    // ----- command queue ----------------------------------------------------
    //
    // The steps themselves are shared with the offload driver (see
    // W5500SpiCommands.hpp); only the callback into THIS driver is local,
    // because it names member functions of this class.
    struct Commands {
        using Yield    = Kvasir::Wiznet::SpiYield;
        using Reset    = Kvasir::Wiznet::SpiReset;
        using Select   = Kvasir::Wiznet::SpiSelect;
        using Deselect = Kvasir::Wiznet::SpiDeselect;
        using Write    = Kvasir::Wiznet::SpiWrite;
        using Read     = Kvasir::Wiznet::SpiRead;

        struct CallSelf {
            void (W5500Raw::*function)();
        };

        using Command = std::variant<Yield, Reset, Select, Deselect, Write, Read, CallSelf>;
    };

    // SyncSignal explicitly: the producer (poll loop) and the consumer (the SPI DMA
    // completion chain) are the same core's thread and interrupt, whichever core that
    // is, so the cross-core ordering a multicore build otherwise defaults to (a dmb per
    // push and pop) buys nothing here and this queue is on the per-frame path.
    Kvasir::Atomic::Queue<typename Commands::Command,
                          128,
                          Kvasir::Atomic::OverflowPolicyAssert,
                          Kvasir::Atomic::SyncSignal>
                      commandQ;
    std::atomic<bool> commandInProgress{false};
    // The bus's answer to the request in flight, from its completion (the DMA interrupt, or inside submit() for a
    // short one): only flags, the recovery runs in poll(). A reset of the bus by this driver bumps the generation, so
    // the `failed` callbacks the reset itself fires for what was queued are ignored.
    std::atomic<bool>          busFailed{false};
    std::atomic<std::uint32_t> busGeneration{0};

    struct BusDone {
        W5500Raw*     self;
        std::uint32_t generation;

        template<typename Result>
        [[NET_HOT]] void operator()(Result r) const {
            if(generation != self->busGeneration.load(std::memory_order_relaxed)) { return; }
            if(r != Result::ok) { self->busFailed.store(true, std::memory_order_relaxed); }
            self->commandInProgress.store(false, std::memory_order_release);
        }
    };

    static_assert(sizeof(BusDone) <= SPI::Core::callbackSize,
                  "the master's CallbackSize must hold a pointer and a generation");

    // The bus back to idle, whatever it was doing: every later completion of what was queued is stale.
    void resetBus() {
        busGeneration.store(busGeneration.load(std::memory_order_relaxed) + 1,
                            std::memory_order_relaxed);
        SPI::reset();
        busFailed.store(false, std::memory_order_relaxed);
        commandInProgress = false;
    }

    template<typename F>
    [[NET_HOT]] void selected(F&& f) {
        commandQ.push(typename Commands::Select{});
        std::forward<F>(f)();
        commandQ.push(typename Commands::Deselect{});
    }

    void appendYield() { commandQ.push(typename Commands::Yield{}); }

    // ----- the software stack (hardware-agnostic protocol layers) ----------
    Stack stack;

    // Expose host directly for application code that reads eth.host.ip etc.
    Kvasir::Net::HostContext<Traits>& host{stack.host};

    // The application API - openUdp, connectTcp, tcpListen, accept, the multicast joins - is LinkDriverBase's
    // (LinkDriver.hpp), the same on every driver.

    // `key`: the stack's 128-bit secret (NetStack's constructor; from the platform's entropy, EntropyPool.hpp).
    explicit W5500Raw(Kvasir::Net::SecretKey key) : stack{key} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&W5500Raw::stagePacket>(*this);
        stack.host.stagesInto(txStage);
    }

    // ----- outbound frame queue (zero copy: the pool packet the protocol
    // code built is handed to the SPI engine as-is and released once it is written) --
    Kvasir::Net::TxStagingRing<Traits> txStage{};

    // Outbound frames the staging ring had no room for. Every one of these is a
    // segment the stack believes it sent, so it costs an RTO rather than a
    // retransmit - which is why a full staging ring shows up as a collapsed
    // cwnd rather than as a slow link.
    std::uint32_t txStageDrops{0};
    // Frames dropped because a test asked for it, never because of load.
    std::uint32_t txInjectedDrops{0};

    bool stagePacket(Kvasir::Net::Packet<Traits>&& frame) {
        // Fault injection: drop the frame as if the wire ate it. The peer's
        // retransmission and our own congestion response are what is under
        // test - this is the only way to exercise them without a lossy link.
        if(faults().fire(Kvasir::Net::FaultKind::txDrop)) {
            // Counted apart from a real staging drop. Both are frames that
            // never reached the wire, but one is the ring saying no under load
            // and the other is a test asking for a loss - adding them together
            // made `stage_drops` after a fault run unreadable as a measure of
            // backpressure, which is the only thing it is useful for.
            ++txInjectedDrops;
            return true;   // report success: the loss must be invisible to us
        }
        if(txStage.push(std::move(frame))) { return true; }
        ++txStageDrops;
        return false;
    }

    // ----- scratch buffers used by the SPI step chains ----------------------
    std::array<std::byte, 64> cmdBuf{};
    std::array<std::byte, 8>  ptrBuf{};   // scratch for register reads (RSR+RD, FSR+RD+WR)
    std::array<std::byte, Traits::ethMtu> rxFrameBuf{};   // fallback when the pool is dry
    Kvasir::Net::Packet<Traits>           rxPkt{};
    // Dedicated header/result scratch for the link poll, so it can run in the
    // same poll() tick as an RX/TX transaction without aliasing cmdBuf/ptrBuf.
    std::array<std::byte, 4> linkCmd{};
    std::byte                linkBuf{};
    std::array<std::byte, 8> diagBuf{};

    bool ready_{false};
    bool rxBusy{false};
    bool txBusy{false};
    bool linkBusy{false};
    bool rxGotFrame{false};   // set per pumpRx that actually pulled a frame
    // The longest poll() sends without a look at the chip's receive ring, from the start of one receive turn to the
    // next. Well inside what the peer's answers are waited for - a neighbour is asked three times a second apart (RFC
    // 4861 section 10, RETRANS_TIMER, MAX_UNICAST_SOLICIT), a TCP segment is sent again after a second (RFC 6298 (2.4))
    // -, and rare enough to cost little: one that finds nothing is two reads of a register. Such a turn reads all the
    // ring held when it began: at rxBatchMaxFrames frames a turn a peer that sends more than 400 a second would fill
    // the ring all the same, and the answers waited for would be dropped with the rest.
    static constexpr auto       rxTurnInterval = std::chrono::milliseconds{20};
    typename Clock_::time_point rxTurnAt{};
    bool                        rxTakesRing{false};   // this turn was due - see rxHaveFrame
    std::uint16_t               rxRd{};
    std::uint16_t               rxRsr{};
    std::uint16_t               rxConsumed{};      // bytes pulled so far in the current RSR batch
    int                         rxBatchFrames{};   // frames pulled in this batch - see rxHaveFrame
    // Frames one RX turn may pull before yielding the bus back to TX. Sized so
    // an RX turn and a handful of TX frames cost roughly the same.
    static constexpr int rxBatchMaxFrames
      = 8;   // was 4; A/B: 8 beats 4 and 12 on udp-echo and upload
    // Deadlines for the TX and link chains, mirroring RxBatchTimeout.
    typename Clock_::time_point txStarted{};
    typename Clock_::time_point linkStarted{};
    static constexpr auto       chainTimeout = std::chrono::milliseconds{250};
    std::uint32_t               chainStalls{0};
    std::uint16_t               rxFrameLen{};
    std::uint16_t               rxRsrHi{};   // high-water mark of unread RX bytes (overflow watch)
    std::uint16_t               txWr{};
    std::size_t                 zeroSock_{1};   // socket index while zeroing sockets 1..7 at init

    // A send turn that had to wait for the chip: the service loop receives next, whatever is staged. Without it the
    // staged frame is due in every turn and nothing is received until the wait is over.
    bool txWaited_{false};
    // TX turnaround instrumentation: time + frame length per transmit.
    typename Clock::time_point txStart{};
    std::uint16_t              txLen{};
    // Bound on the wait for a frame's end - see txCheckSent. Generous: a full frame at
    // the slowest supported SPI clock plus the wire time is well under this.
    static constexpr auto txSendTimeout = std::chrono::milliseconds{20};
    std::uint32_t         txSendTimeouts{0};
    // Sn_TX_WR is host-owned: the chip never moves it, only we do. So it does
    // not have to be read back per frame - we seed it once from the chip after
    // OPEN and advance our own copy. Sn_TX_FSR likewise needs no per-frame read:
    // SEND transmits the whole Sn_TX_RD..Sn_TX_WR window and once the two are equal it is
    // gone, so at the point we compose a frame the entire 16 KB buffer is free
    // and an Ethernet frame is at most 1514 B. That removes one SPI transaction
    // (~7 us of fixed cost) from every single frame. `txWrValid` is the escape
    // hatch: anything that can desynchronise the pointer - a dropped SEND, a
    // socket reopen, a reset - clears it and the next transmit re-reads
    // Sn_TX_FSR/Sn_TX_WR from the chip exactly as before.
    bool txWrValid{false};
    // TX pre-staging state - see txStageNext()/txCommitStaged(). At most
    // one SEND is in flight (`send_inflight_`, survives across chains) and at
    // most one further frame is fully written past the committed Sn_TX_WR
    // (`staged_len_`). Committed pointer = txWr - staged_len_.
    bool          sendInflight_{false};
    std::uint16_t stagedLen_{0};
    // SENDs one TX chain may commit before yielding the bus back to the
    // service loop - the transmit mirror of RxBatchMaxFrames, same fairness
    // argument.
    static constexpr int txBatchMaxSends = 4;
    int                  txChainSends{0};
    // Bounds for the two RX loops that could otherwise run forever.
    static constexpr int       rxRsrMaxTries          = 8;
    static constexpr int       rxFullPollsBeforeFlush = 64;
    int                        rxRsrTries{0};
    int                        rxFullPolls{0};
    std::uint16_t              rxFullLastRd{0};
    static constexpr auto      rxBatchTimeout    = std::chrono::milliseconds{250};
    static constexpr auto      rxFullLogInterval = std::chrono::milliseconds{1000};
    typename Clock::time_point rxFullLogAt{};
    typename Clock::time_point rxStarted{};
    std::uint32_t              rxStalls{0};
    // Command-queue watchdog. processCommandQ() bounds ITSELF to 1 ms, but it
    // has no bound ACROSS calls: if `commandInProgress` is never cleared -
    // a lost DMA completion is enough - or the SPI peripheral stops reporting
    // `succeeded`, it spins that millisecond on every poll and returns having
    // done nothing, for ever. The device then looks perfectly alive (the main
    // loop runs, the ADC reads, the LED blinks) and answers nothing at all.
    //
    // That is the exact failure this driver's stated invariant exists to
    // prevent - "no loop may re-arm itself without a deadline or an attempt
    // cap" - and the command queue was the one place still violating it. It was
    // caught in the act: `loops/500ms` pinned at 499, i.e. one millisecond burnt
    // per iteration, with the queue non-empty and not one command retiring.
    //
    // It counts in-flight time only: `inFlightSince` is when the request in
    // flight went to the bus, read only while `commandInProgress` says one is.
    // A queue that holds work with nothing in flight waits for this driver,
    // however long the application stays away from poll() - measured from the
    // last command that retired, 6 s between two polls in the link wait
    // counted a stall and reset a healthy chip.
    typename Clock_::time_point inFlightSince{};
    static constexpr auto       commandQTimeout = std::chrono::milliseconds{250};
    std::uint32_t               cmdQStalls{0};
    // The master's count of the ends its looks found (SPI::pollCompletion(), a master with no completion interrupt)
    // as poll() last saw it.
    std::uint32_t endsSeen{0};
    // When the last request went to the bus, never moved after (inFlightSince is, for a data part a look put on the
    // bus): what a read brought back is from no earlier. A continuation judges the read in front of it by this.
    typename Clock_::time_point requestSentAt{};
    // TWO different events, deliberately counted separately.
    //
    // They shared one counter, and the difference between them is three orders
    // of magnitude of cost: an overrun is noticed and cleared inline within one
    // command, while a wedge costs a 5 ms soft timeout plus an abort, a queue
    // flush and a resync. `spi_errors +1777` in a soak could therefore have
    // been 1777 free events or nine seconds of stalled bus per cycle, and there
    // was no way to tell which - so there was no way to say whether it was
    // worth fixing.
    std::uint32_t spiOverruns{
      0};                         // SPI requests the bus failed (overrun, lost completion, refused)
    std::uint32_t spiWedges{0};   // resyncs: a failed request or a transfer past cmdSoftTimeout
    // First line of defence, well before the 250 ms watchdog: a single SPI
    // command that stops making progress. The longest legitimate transfer here
    // is a full-frame read, ~450 us on the bus; a command still in flight after
    // this long is wedged, not slow. See poll() for what wedges one and why
    // the recovery is cheap.
    static constexpr auto cmdSoftTimeout = std::chrono::milliseconds{5};
    // Bytes in the transfer currently on the bus, and the point past which
    // waiting for it is worth giving the CPU back for - see processCommandQ.
    std::uint16_t                  inFlightBytes{0};
    static constexpr std::uint16_t longTransferBytes = 128;
    // Bound on the init link-wait; see initCheckLink. Not set: no wait running. Cleared by the reset pulse that
    // begins each bring-up: one started over in the middle of a wait has a PHY starting from nothing, and gets the
    // whole patience again.
    static constexpr auto        initLinkPatience = std::chrono::milliseconds{4000};
    Kvasir::Net::Instant<Clock_> initLinkDeadline{};
    // A chip that does not answer its version register: retried after these, see initCheckVersion.
    static constexpr auto firstRetryBackoff = std::chrono::milliseconds{10};
    static constexpr auto maxRetryBackoff   = std::chrono::milliseconds{1000};
    static_assert(firstRetryBackoff * (1U << 7) >= maxRetryBackoff,
                  "the doubling reaches the cap");
    std::uint32_t               initBadVersions{0};
    typename Clock_::time_point resetHoldoff{};
    std::uint32_t               initLinkTimeouts{0};
    std::uint32_t               rxRsrUnstable{0};
    std::uint32_t               rxForcedFlushes{0};
    std::uint32_t               rxFlushedOctets{0};
    std::byte                   linkSr{};
    std::uint32_t               socketReopens{0};
    // Sends to observe before judging the pin. A single miss proves nothing -
    // the chip can set Sn_IR just after our last sample and before the SPI read
    // lands - but a pin that is genuinely dead never hits once.
    static constexpr std::uint32_t intPinTrialSends = 64;

    // ----- driver health ----------------------------------------------------
    //
    // THE INVARIANT THIS DRIVER MUST HOLD: every wait is bounded. The chip is
    // reached over a bus that can drop a byte, and a state machine that waits
    // for a bit "until it appears" turns any single lost completion into a
    // permanently dead device - which is exactly what happened here, and what
    // made a perfectly good 37.5 MHz clock look like it corrupted the bus.
    //
    // So: no loop in this file may re-arm itself without either a deadline or
    // an attempt cap. These three counters are what each bound reports when it
    // fires. All zero is the healthy state; any of them climbing means the bus
    // is marginal - but the device keeps serving either way, which is the
    // whole point.
    // The field table below is what lets an application walk these by name -
    // one report path for both drivers, and one that cannot fall behind the
    // struct the way a hand-written format string does (which is exactly what
    // happened here twice). See Net/CounterFields.hpp.
    struct Health {
        std::uint32_t sendTimeouts{};
        std::uint32_t rsrUnstable{};
        std::uint32_t forcedFlushes{};
        std::uint32_t flushedOctets{};
        std::uint32_t socketReopens{};
        std::uint32_t rxStalls{};
        std::uint32_t stageDrops{};
        std::uint32_t injectedDrops{};
        std::uint32_t linkTimeouts{};
        std::uint32_t cmdQStalls{};
        std::uint32_t spiOverruns{};
        std::uint32_t spiWedges{};
        std::uint32_t chainStalls{};
        std::uint32_t stageLost{};
        std::uint32_t chainCuts{};
        std::uint32_t ringFullSeen{};

        // What each counter means lives in the table below, once, next to the
        // name a report prints - so a reader and a log line cannot disagree.

        static constexpr auto fields() {
            using F = Kvasir::Net::CounterField<Health>;
            return std::array{
              F{ "send_timeouts",&Health::sendTimeouts,"a frame never got out; dropped"                                                         },
              F{  "rsr_unstable",   &Health::rsrUnstable,              "RX size register never settled"},
              F{"forced_flushes", &Health::forcedFlushes,                    "RX ring stopped draining"},
              F{"flushed_octets", &Health::flushedOctets,      "octets the flushes of the RX ring lost"},
              F{"socket_reopens", &Health::socketReopens,           "socket 0 left MACRAW, was rebuilt"},
              F{     "rx_stalls",      &Health::rxStalls,                 "an RX batch never completed"},
              F{   "stage_drops",    &Health::stageDrops,        "outbound frame dropped, staging full"},
              F{"injected_drops",
                &Health::injectedDrops,
                "outbound frame dropped by fault injection"                                            },
              F{ "link_timeouts",  &Health::linkTimeouts,              "link never came up; chip reset"},
              F{  "cmd_q_stalls",    &Health::cmdQStalls,          "SPI command queue stopped retiring"},
              F{  "spi_overruns",
                &Health::spiOverruns,
                "SPI request failed (overrun, lost, refused)"                                          },
              F{    "spi_wedges",     &Health::spiWedges, "bus reset and chain resynced, no chip reset"},
              F{  "chain_stalls",   &Health::chainStalls,         "a TX/link chain stopped progressing"},
              F{    "stage_lost",
                &Health::stageLost,
                "frames dropped unsent at a chip reset (or link loss)"                                 },
              F{    "chain_cuts",
                &Health::chainCuts,
                "a chain cut at the queue's 1 ms, resumed next pass"                                   },
              F{"ring_full_seen",
                &Health::ringFullSeen,
                "RX ring seen without room for a full frame"                                           }
            };
        }
    };

    // Fault injection state (compiled out unless Traits::faultInjection).

    [[nodiscard]] Kvasir::Net::FaultInjectorT<Traits::faultInjection>& faults() {
        return Kvasir::Net::FaultInjectorT<Traits::faultInjection>::instance();
    }

    [[nodiscard]] Health health() const {
        return Health{txSendTimeouts,
                      rxRsrUnstable,
                      rxForcedFlushes,
                      rxFlushedOctets,
                      socketReopens,
                      rxStalls,
                      txStageDrops,
                      txInjectedDrops,
                      initLinkTimeouts,
                      cmdQStalls,
                      spiOverruns,
                      spiWedges,
                      chainStalls,
                      txStageLost,
                      chainCuts,
                      rxRingFullSeen};
    }

    // "Healthy" means no malfunction of the chip or of a chain since the driver started, whatever ended it: one makes
    // this false for good, a record for a person. How it is NOW is link()'s. The counters deliberately EXCLUDED here
    // are bounded recoveries and backpressure working as designed:
    // `spi_overruns` (a failed bus request, recovered at once) and `spi_wedges`
    // (the resync that recovers it, or the 5 ms soft recovery in poll()),
    // `rsr_unstable` (the RSR sampler's attempt cap under back-to-back
    // reception; the accepted value is length-validated downstream),
    // `stage_drops` (the staging ring saying no - the backpressure signal the
    // stack expects), `send_timeouts` (one dropped frame, upper layers
    // retransmit), `chain_cuts` (the 1 ms bound of one call, the chain goes on)
    // and `ring_full_seen` (a flood or a full receive window). Including them
    // made a device that recovered PERFECTLY report itself unhealthy after
    // every UDP flood.
    [[nodiscard]] bool healthy() const {
        return rxForcedFlushes == 0 && socketReopens == 0 && rxStalls == 0 && initLinkTimeouts == 0
            && cmdQStalls == 0 && chainStalls == 0;
    }

    std::uint32_t txLogCount{};

    [[nodiscard]] bool ready() const { return ready_; }

    // Before the first poll(), after a restart the application itself planned (not after a power-on, a fault or a
    // watchdog): the chip running since the run before is kept if it answers and has its link - no RSTn pulse, no
    // MR.RST, so its PHY and the link partner's stay up (warmBegin). The cold path otherwise, as always.
    void startWarm() {
        if(hw != HwState::reset || ready_) { return; }
        hw = HwState::warm;
    }

    // Where the driver is with the chip NOW, as a Kvasir::Link: answering while ready(), starting while it brings the
    // chip up, waits for the link or re-initialises it after a wedge. Never built from the life-long counters
    // healthy() reads (one recovered event would make it false for good): a Health check on it goes back to beating
    // by itself once the driver is ready again. Absent is not reported - the driver keeps resetting and trying; the
    // check's maxInterval is the budget for "not ready for too long".
    [[nodiscard]] Kvasir::Link link() const {
        return ready_ ? Kvasir::Link::answering : Kvasir::Link::starting;
    }

    // =======================================================================
    // SPI register helpers (build into cmdBuf / target buffers and enqueue)
    // =======================================================================
    // All accesses use the W5500 Variable Data Mode (OM=00): the chip streams
    // bytes for as long as CS is held low, and the byte count is governed purely
    // by the SPI transfer length. The Fixed Data Length modes (OM=01/10/11) were
    // observed to return corrupt data for multi-byte transfers on this part, so
    // they are not used.
    [[NET_HOT]] void readRegister(std::uint16_t              address,
                                  Header::BlockSelect const& block,
                                  std::span<std::byte>       into) {
        auto const headerEnd
          = Header{address, Header::ReadWrite::read, block, Header::Size::variable}.write(
            cmdBuf.begin(),
            cmdBuf.end());
        selected([&]() {
            commandQ.push(typename Commands::Write{cmdBuf.begin(), headerEnd});
            commandQ.push(
              typename Commands::Read{into.data(), static_cast<std::uint16_t>(into.size())});
        });
    }

    // Write a single command/value byte to a socket-0 register (its own CS frame).
    [[NET_HOT]] void writeRegisterByte(std::uint16_t        address,
                                       std::byte            value,
                                       std::span<std::byte> scratch) {
        auto valueEnd = Header{address,
                               Header::ReadWrite::write,
                               Header::BlockSelect::socketRegister(0),
                               Header::Size::variable}
                          .write(scratch.begin(), scratch.end());
        *valueEnd++   = value;
        selected([&]() { commandQ.push(typename Commands::Write{scratch.begin(), valueEnd}); });
    }

    // Write a 16-bit value to a socket-0 register (its own CS frame).
    [[NET_HOT]] void writeRegisterWord(std::uint16_t        address,
                                       std::uint16_t        value,
                                       std::span<std::byte> scratch) {
        (void)Header{address,   // the value goes at Header::Size, below
                     Header::ReadWrite::write,
                     Header::BlockSelect::socketRegister(0),
                     Header::Size::variable}
          .write(scratch.begin(), scratch.end());
        Kvasir::Net::storeBigEndian<std::uint16_t>(scratch, Header::size, value);
        auto const transaction = scratch.first(Header::size + sizeof(std::uint16_t));
        selected([&]() { commandQ.push(typename Commands::Write{transaction}); });
    }

    // Write a single byte to a register of an arbitrary socket's register block.
    void writeSocketRegisterByte(std::size_t          socket,
                                 std::uint16_t        address,
                                 std::byte            value,
                                 std::span<std::byte> scratch) {
        auto valueEnd = Header{address,
                               Header::ReadWrite::write,
                               Header::BlockSelect::socketRegister(socket),
                               Header::Size::variable}
                          .write(scratch.begin(), scratch.end());
        *valueEnd++   = value;
        selected([&]() { commandQ.push(typename Commands::Write{scratch.begin(), valueEnd}); });
    }

    // =======================================================================
    // Hardware reset + init state machine
    // =======================================================================
    enum class HwState { reset, resetWait, resetWait2, init, warm };

    HwState                    hw{HwState::reset};
    typename Clock::time_point timeout{};
    typename Clock::time_point linkCheck{};
    typename Clock::time_point slowServiceAt{};   // next run of the low-rate services

    static constexpr auto resetPulseTime = std::chrono::milliseconds{1};
    static constexpr auto resetWaitTime  = std::chrono::milliseconds{2};
    // How often, once running, to re-check the PHY link so an unplugged cable is
    // noticed and the chip is taken back to "waiting for link".
    static constexpr auto linkCheckInterval = std::chrono::milliseconds{500};
    // How long after the last SEND the transmit memory may lack the room for a frame (txHaveFsr). Longer than a link
    // check: a lost cable is found there, and told to the stack.
    static constexpr auto txStoppedTimeout = 2 * linkCheckInterval;

    void hwResetPulse() {
        // Reclaim the bus BEFORE forgetting about it.
        //
        // This clears the command queue and `commandInProgress`, and if an SPI
        // transfer is in flight at that moment, doing so silently abandons a
        // live DMA channel: the sequence runs on, its completion fires into a
        // driver that has moved on, and the next transfer starts on a channel
        // that never actually stopped. From then on no transfer ever completes,
        // `commandInProgress` is stuck true for ever, and the driver's own
        // watchdog resets a perfectly healthy W5500 every 250 ms without ever
        // touching the real fault - which is on this side of the bus. Observed
        // exactly that way: 2362 consecutive command-queue stalls with every
        // other counter, including the SPI error counter, reading zero.
        //
        // Aborting is the only correct order, and it is cheap: the channels are
        // stopped, the RX FIFO is drained, and the peripheral is genuinely idle
        // before anything is reset.
        resetBus();
        commandQ.clear();
        ready_        = false;
        rxBusy        = false;
        txBusy        = false;
        linkBusy      = false;   // a reset mid-link-check must not freeze the service loop
        txWrValid     = false;   // pointer is only ours again once re-seeded from the chip
        sendInflight_ = false;
        txStandstill_.reset();
        dropStaged();
        rxPkt.reset();
        apply(clear(Rst{}), set(Cs{}));
        initLinkDeadline.clear();
        timeout = Clock::now() + resetPulseTime;
        hw      = HwState::resetWait;
    }

    // ----- warm start: the chip kept, its link kept -------------------------
    // RSTn resets the PHY too (W5500 datasheet 4.1, PHYCFGR OPMD: the mode taken from the PMODE pins "after HW reset"),
    // so the link partner sees the link go and autonegotiates again - after a restart the application planned, a
    // host's DHCP server then misses the first DISCOVER. A chip that answers with VERSIONR 0x04 and its link up keeps
    // its PHY: socket 0 is closed and opened again in MACRAW, everything else is the cold path's init from SHAR on.
    // Any other answer, or a socket that does not close, takes the cold path (the pulse, MR.RST).
    static constexpr std::uint32_t warmCloseTries = 64;
    // Sn_SR reads after the MACRAW OPEN before the chip counts as stuck (one per poll; SOCK_MACRAW at once on a chip)
    static constexpr std::uint32_t macrawOpenTries = 64;
    std::uint32_t                  macrawOpenLeft{};
    std::uint32_t                  warmCloseLeft{};
    // Frames dropped unsent when the chip was reset (a link loss resets it too): the staging ring's, and the one
    // written into the chip behind a SEND not yet confirmed (stagedLen_: out of the ring, its SEND not issued). push()
    // had taken each, so the stack counted it sent, and only this says it never reached the wire. Behind the members
    // the receive path reads, whose offsets it would otherwise move (that path runs from RAM).
    std::uint32_t txStageLost{0};

    // The read pointer a send timeout found, and when the SEND it waited for was given (txJudgeStandstill).
    struct TxStandstill {
        std::uint16_t              readPointer{};
        typename Clock::time_point since{};
    };

    std::optional<TxStandstill> txStandstill_{};
    // Calls of processCommandQ that ended on its 1 ms with steps of the chain still queued: the chain goes on in the
    // next pass, after the application's turn - the drivers' regime the device model predicts (`chain_cuts`).
    std::uint32_t chainCuts{0};
    // Receive batches that found socket 0's ring without room for one more full-size frame (rxRingFull).
    std::uint32_t rxRingFullSeen{0};

    // Out of line: the reset is inlined into the receive path.
    [[NET_COLD]] void dropStaged() {
        std::uint32_t const writtenUnsent = stagedLen_ != 0 ? 1U : 0U;
        stagedLen_                        = 0;
        txStageLost += static_cast<std::uint32_t>(txStage.clear()) + writtenUnsent;
    }

    void warmBegin() {
        readRegister(commonVersionr,
                     Header::BlockSelect::commonRegister(),
                     std::span{cmdBuf}.first(1));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::warmCheckVersion});
    }

    void warmCold([[maybe_unused]] std::string_view why) {   // only the log line reads it
        UC_LOG_I("w5500 raw: no warm start ({}, {:#04x}) - full reset", why, cmdBuf[0]);
        ready_ = false;
        hw     = HwState::reset;
    }

    void warmCheckVersion() {
        if(cmdBuf[0] != std::byte{0x04}) { return warmCold("VERSIONR"); }
        readRegister(commonPhycfgr,
                     Header::BlockSelect::commonRegister(),
                     std::span{cmdBuf}.first(1));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::warmCheckLink});
    }

    void warmCheckLink() {
        if((cmdBuf[0] & std::byte{0x01}) == std::byte{0}) { return warmCold("no link, PHYCFGR"); }
        UC_LOG_I("w5500 raw: warm start, link kept, {} Mbit {} duplex (PHYCFGR {:#04x})",
                 (cmdBuf[0] & std::byte{0x02}) != std::byte{0} ? 100 : 10,
                 (cmdBuf[0] & std::byte{0x04}) != std::byte{0} ? "full" : "HALF",
                 cmdBuf[0]);
        warmCloseLeft = warmCloseTries;
        // in cmdBuf's second block: the reads that follow build their header in its first, before this is sent
        writeRegisterByte(snCr, cmdClose, std::span{cmdBuf}.subspan(8, 8));
        warmReadClosed();
    }

    void warmReadClosed() {
        // Sn_MR, Sn_CR, Sn_IR, Sn_SR in one frame (offsets 0x00..0x03)
        readRegister(snMr, Header::BlockSelect::socketRegister(0), std::span{ptrBuf}.first(4));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::warmCheckClosed});
    }

    void warmCheckClosed() {
        if(ptrBuf[3] == Kvasir::Wiznet::SocketStatus::closed) {
            UC_LOG_D("w5500 raw: socket 0 closed after {} reads",
                     warmCloseTries - warmCloseLeft + 1);
            initWriteMac();
        } else if(--warmCloseLeft != 0) {
            appendYield();
            warmReadClosed();
        } else {
            UC_LOG_I("w5500 raw: Sn_MR..Sn_SR {::#04x}",
                     std::span<std::byte const>{ptrBuf.data(), 4});
            cmdBuf[0] = ptrBuf[3];
            warmCold("socket 0 did not close, Sn_SR");
        }
    }

    // ----- init chain (driven by CallSelf continuations) -------------------
    void initBegin() {
        // soft-reset via common MR bit7, then verify it self-cleared
        auto pos = Header{commonMr,
                          Header::ReadWrite::write,
                          Header::BlockSelect::commonRegister(),
                          Header::Size::variable}
                     .write(cmdBuf.begin(), cmdBuf.end());
        *pos++   = std::byte{0x80};
        selected([&]() { commandQ.push(typename Commands::Write{cmdBuf.begin(), pos}); });
        commandQ.push(typename Commands::CallSelf{&W5500Raw::initReadVersion});
    }

    void initReadVersion() {
        readRegister(commonVersionr,
                     Header::BlockSelect::commonRegister(),
                     std::span{cmdBuf}.first(1));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::initCheckVersion});
    }

    void initCheckVersion() {
        if(cmdBuf[0] == std::byte{0x04}) {
            if(initBadVersions != 0) {
                UC_LOG_I("w5500 raw: the chip answers after {} tries", initBadVersions);
                initBadVersions = 0;
                resetHoldoff    = {};
            }
            initReadLink();
        } else {
            // No W5500 on the bus, or not powered: VERSIONR reads 0x00 or 0xFF. Said once, at
            // warn; the retries back off so a board without the chip is not reset every 3 ms.
            ++initBadVersions;
            if(initBadVersions == 1) {
                UC_LOG_W(
                  "w5500 raw: no chip answers (VERSIONR {:#04x}, wants 0x04) - retrying, "
                  "at most every {}",
                  cmdBuf[0],
                  maxRetryBackoff);
            }
            resetHoldoff = Clock::now() + retryBackoff(initBadVersions);
            commandQ.push(typename Commands::Reset{});
        }
    }

    // 10 ms after the first miss, doubling, at most MaxRetryBackoff.
    static constexpr auto retryBackoff(std::uint32_t misses) {
        auto const shift = std::min<std::uint32_t>(misses - 1, 7);
        return std::min(firstRetryBackoff * (1U << shift), maxRetryBackoff);
    }

    void initReadLink() {
        if(!initLinkDeadline.set()) { initLinkDeadline = Clock::now() + initLinkPatience; }
        readRegister(commonPhycfgr,
                     Header::BlockSelect::commonRegister(),
                     std::span{cmdBuf}.first(1));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::initCheckLink});
    }

    void initCheckLink() {
        if((cmdBuf[0] & std::byte{0x01}) != std::byte{0}) {
            // PHYCFGR bit 2 is duplex, bit 1 is speed. Only the link bit used to
            // be looked at, which hides the one link fault that matters most
            // here: a HALF-duplex link collides whenever both directions are
            // active at once, so one-directional transfers look perfect and any
            // simultaneous send+receive loses frames in both directions with no
            // counter anywhere to show it.
            UC_LOG_D("w5500 raw: link up, {} Mbit {} duplex (PHYCFGR {:#04x})",
                     (cmdBuf[0] & std::byte{0x02}) != std::byte{0} ? 100 : 10,
                     (cmdBuf[0] & std::byte{0x04}) != std::byte{0} ? "full" : "HALF",
                     cmdBuf[0]);
            initLinkDeadline.clear();
            initWriteMac();
        } else if(!initLinkDeadline.reached(Clock::now())) {
            appendYield();
            initReadLink();
        } else {
            // "Wait for the link" was an UNBOUNDED retry, and that is the one
            // remaining way this driver could sit dead for ever: it assumes a
            // link-down reading means the cable is out, when it equally means
            // the PHYCFGR read itself came back wrong. A confused chip reports
            // link-down consistently, so the driver span here silently - main
            // loop running, nothing on the wire, not one log line - which is
            // exactly what a marginal bus produced on this board.
            //
            // Past the deadline, stop believing the register and go back
            // through the hardware reset pulse, which is the one action that
            // can actually unstick the chip. If the cable really is out this
            // costs a reset every few seconds and the log says so, which is far
            // better than a device that looks alive and answers nothing.
            ++initLinkTimeouts;
            UC_LOG_W("w5500 raw: no link after {} (PHYCFGR {:#04x}) - full reset",
                     initLinkPatience,
                     cmdBuf[0]);
            initLinkDeadline.clear();
            hw = HwState::reset;
        }
    }

    void initWriteMac() {
        auto const mac = Kvasir::Net::configMac<Config>();
        auto       pos = Header{commonShar,
                                Header::ReadWrite::write,
                                Header::BlockSelect::commonRegister(),
                                Header::Size::variable}
                           .write(cmdBuf.begin(), cmdBuf.end());
        pos            = mac.write(pos, cmdBuf.end());
        selected([&]() { commandQ.push(typename Commands::Write{cmdBuf.begin(), pos}); });
        zeroSock_ = 1;
        commandQ.push(typename Commands::CallSelf{&W5500Raw::initZeroBuffers});
    }

    // MACRAW only ever uses socket 0, so give it the chip's entire 16KB RX and
    // 16KB TX. That is only legal if the other sockets are sized to 0 (the total
    // across all 8 sockets must not exceed 16KB), so zero sockets 1..7 first.
    // One socket per call (2 writes / 2 cmdBuf slots), looping via CallSelf so
    // each batch is drained before cmdBuf is reused.
    void initZeroBuffers() {
        if(zeroSock_ > 7) {
            initOpenMacraw();
            return;
        }
        writeSocketRegisterByte(zeroSock_,
                                snRxbufSize,
                                std::byte{0},
                                std::span{cmdBuf}.subspan(0, 8));
        writeSocketRegisterByte(zeroSock_,
                                snTxbufSize,
                                std::byte{0},
                                std::span{cmdBuf}.subspan(8, 8));
        ++zeroSock_;
        commandQ.push(typename Commands::CallSelf{&W5500Raw::initZeroBuffers});
    }

    void initOpenMacraw() {
        // Full 16KB RX/TX to socket 0, MACRAW + MAC filter, OPEN. Each register
        // write is a separate CS frame (the W5500 auto-increments the address
        // within one frame, so they cannot be batched under a single select).
        writeRegisterByte(snRxbufSize, std::byte{16}, std::span{cmdBuf}.subspan(0, 8));
        writeRegisterByte(snTxbufSize, std::byte{16}, std::span{cmdBuf}.subspan(8, 8));
        writeRegisterByte(snMr, modeMacRaw, std::span{cmdBuf}.subspan(16, 8));
        writeRegisterByte(snCr, cmdOpen, std::span{cmdBuf}.subspan(24, 8));
        macrawOpenLeft = macrawOpenTries;
        commandQ.push(typename Commands::CallSelf{&W5500Raw::initCheckMacraw});
    }

    void initCheckMacraw() {
        readRegister(snSr, Header::BlockSelect::socketRegister(0), std::span{ptrBuf}.first(1));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::initMacrawDone});
    }

    void initMacrawDone() {
        if(ptrBuf[0] == sockMacRaw) {
            UC_LOG_D("w5500 raw: MACRAW open");
            initSeedTxwrBegin();
        } else if(--macrawOpenLeft != 0) {
            appendYield();
            initCheckMacraw();
        } else {
            // the OPEN did not take (a lost write, a chip not as the cold path expects): every Yield moves the queue's
            // progress mark, so no other watchdog sees this wait - the reset pulse instead
            UC_LOG_W("w5500 raw: socket 0 not MACRAW after OPEN (Sn_SR {:#04x}) - full reset",
                     ptrBuf[0]);
            ready_ = false;
            hw     = HwState::reset;
        }
    }

    // Seed our copy of Sn_TX_WR from the chip, once. From here the transmit
    // path owns the pointer and needs no register read to compose a frame.
    void initSeedTxwrBegin() {
        // Sn_TX_FSR/RD/WR are contiguous; we only want WR, at offset 4.
        readRegister(snTxFsr, Header::BlockSelect::socketRegister(0), std::span{ptrBuf}.first(6));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::initSeedTxwr});
    }

    void initSeedTxwr() {
        txWr      = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 4);
        txWrValid = true;
        diagBegin();
    }

    // One-shot SPI read diagnostic: read registers whose contents we KNOW, in
    // 1-byte / 2-byte / N-byte form, and dump the raw bytes. This isolates
    // whether multi-byte reads are corrupting and how (first byte vs later).
    //   VERSIONR (0x0039) = 0x04 always.
    //   SHAR     (0x0009) = our MAC (de:ad:be:ef:00:01).
    //   Sn_RXBUF_SIZE/TXBUF_SIZE (0x001E/0x001F, socket 0) = 16, 16.
    void diagBegin() {
        readRegister(commonVersionr,
                     Header::BlockSelect::commonRegister(),
                     std::span{diagBuf}.first(1));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::diagStep2});
    }

    void diagStep2() {
        UC_LOG_D("diag VERSIONR 1B (exp 04): {::#04x}",
                 std::span<std::byte const>{diagBuf.data(), 1});
        readRegister(commonVersionr,
                     Header::BlockSelect::commonRegister(),
                     std::span{diagBuf}.first(2));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::diagStep3});
    }

    void diagStep3() {
        UC_LOG_D("diag VERSIONR 2B (exp 04 xx): {::#04x}",
                 std::span<std::byte const>{diagBuf.data(), 2});
        readRegister(commonShar,
                     Header::BlockSelect::commonRegister(),
                     std::span{diagBuf}.first(6));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::diagStep4});
    }

    void diagStep4() {
        UC_LOG_D("diag SHAR 6B (exp de ad be ef 00 01): {::#04x}",
                 std::span<std::byte const>{diagBuf.data(), 6});
        readRegister(snRxbufSize,
                     Header::BlockSelect::socketRegister(0),
                     std::span{diagBuf}.first(2));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::diagDone});
    }

    void diagDone() {
        UC_LOG_D("diag RXBUF/TXBUF 2B (exp 10 10): {::#04x}",
                 std::span<std::byte const>{diagBuf.data(), 2});
        readRegister(snRxRsr, Header::BlockSelect::socketRegister(0), std::span{diagBuf}.first(2));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::diagRd});
    }

    void diagRd() {
        UC_LOG_D("diag RX_RSR 2B (live): {::#04x}", std::span<std::byte const>{diagBuf.data(), 2});
        readRegister(snRxRd, Header::BlockSelect::socketRegister(0), std::span{diagBuf}.first(2));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::diagFinish});
    }

    void diagFinish() {
        UC_LOG_D("diag RX_RD 2B (live): {::#04x}", std::span<std::byte const>{diagBuf.data(), 2});
        applyIpConfig();
        ready_ = true;
        // A configured address is announced, and the groups joined before the link came (back) again: a snooping
        // switch has forgotten them.
        stack.onLinkUp(Clock::now());
    }

    void applyIpConfig() {
        host.mac = Kvasir::Net::configMac<Config>();
        if constexpr(!hasDhcp) {
            host.ip      = Config::ipConfig.ownIp;
            host.gateway = Config::ipConfig.gateway;
            host.subnet  = Config::ipConfig.subnetMask;
        }
        // IPv6: form the link-local address from the MAC; SLAAC handles the rest.
        // In MACRAW the chip ignores SIPR/GAR/SUBR - the software stack owns
        // them; nothing more to write to the chip here.
    }

    // =======================================================================
    // RX: pull one Ethernet frame out of the socket-0 RX ring
    // =======================================================================
    [[NET_HOT]] void pumpRx() {
        if(rxBusy) { return; }
        rxBusy        = true;
        rxBatchFrames = 0;
        rxConsumed    = 0;
        rxStarted     = Clock::now();
        rxTakesRing   = rxStarted >= rxTurnAt;
        // The interval to the next turn counts from where a batch begins (HostContext::countsAsTurn).
        if(host.countsAsTurn(rxTakesRing)) { rxTurnAt = rxStarted + rxTurnInterval; }
        // Sn_RX_RSR (0x26) and Sn_RX_RD (0x28) are contiguous: one 4-byte read
        // gets both. RX_RD is host-controlled (stable), so the RSR-stability
        // double-read yields RD for free - no separate RD transaction needed.
        readRegister(snRxRsr, Header::BlockSelect::socketRegister(0), std::span{ptrBuf}.first(4));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::rxRsrSample});
    }

    // Sn_RX_RSR jumps when a frame has come in, and one that comes in between the two octets of a read leaves the
    // high octet of one value beside the low octet of the other: a size that never was. So it is read until two
    // reads agree (datasheet 4.2, Sn_RX_RSR).
    [[NET_HOT]] void rxRsrSample() {
        rxRsrTries = 0;
        rxRsr      = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 0);
        readRegister(snRxRsr, Header::BlockSelect::socketRegister(0), std::span{ptrBuf}.first(4));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::rxRsrConfirm});
    }

    [[NET_HOT]] void rxRsrConfirm() {
        std::uint16_t const again = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 0);
        // "Until they agree" is unbounded: while frames come in faster than two reads take, no two do. So the tries are
        // capped, and the smaller of the last two is taken. Between RECVs the size only grows, and two reads in a row
        // are not both torn upwards, so that much is there. But it may be torn, and then ends inside a record
        // (rxHaveLen).
        if(again != rxRsr && ++rxRsrTries < rxRsrMaxTries) {
            rxRsr = again;
            readRegister(snRxRsr,
                         Header::BlockSelect::socketRegister(0),
                         std::span{ptrBuf}.first(4));
            commandQ.push(typename Commands::CallSelf{&W5500Raw::rxRsrConfirm});
            return;
        }
        if(!rxRsrSettled()) { ++rxRsrUnstable; }
        rxRsr = std::min(rxRsr, again);
        // Overflow watch: rxRsr is the number of unread bytes the chip holds.
        // If it climbs toward the 16KB buffer the ring is filling faster than
        // poll() drains it and the chip will silently drop new frames (so a DHCP
        // OFFER buried behind a flood of foreign traffic never reaches us).
        if(rxRsr > rxRsrHi) {
            rxRsrHi = rxRsr;
            UC_LOG_D("w5500 raw: RX ring high-water {} / {} bytes", rxRsrHi, bufMask + 1);
        }
        if(rxRsr > (bufMask + 1) - rxFullRecordBytes) { rxRingFull(); }
        // A ring that is full but DRAINING is ordinary backpressure - it is
        // what a sustained upload looks like, and discarding it would be
        // throwing away exactly the data we are being asked to receive. Only a
        // ring that is full and NOT draining is a stall.
        //
        // The distinction is the read pointer. `rxRd` advances as frames are
        // consumed; if it has not moved across many consecutive polls while
        // the ring is full, nothing is being taken out and the only way back
        // is to discard. Testing fullness alone - which is what this did at
        // first - flushed the whole ring several times per second during a
        // normal upload and cost most of the receive throughput.
        if(rxRsr >= (bufMask + 1) - 1600 && rxRd == rxFullLastRd) {
            if(++rxFullPolls >= rxFullPollsBeforeFlush) {
                ++rxForcedFlushes;
                UC_LOG_W("w5500 raw: RX ring stuck full for {} polls (rd frozen at {}) - flushing",
                         rxFullPolls,
                         rxRd);
                rxFullPolls = 0;
                rxFlushAll();
                return;
            }
        } else {
            rxFullPolls  = 0;
            rxFullLastRd = rxRd;
        }
        if(rxRsr < 2) {
            rxDone();
            return;
        }
        rxRd = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 2);   // RD came with RSR (stable)
        // read the 2-byte length prefix at rxRd
        readRegister(rxRd, Header::BlockSelect::socketRxBuffer(0), std::span{ptrBuf}.first(2));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::rxHaveLen});
    }

    // Two reads of Sn_RX_RSR agreed: this batch's size ends where a record does.
    [[nodiscard]] [[NET_HOT]] bool rxRsrSettled() const { return rxRsrTries < rxRsrMaxTries; }

    // A full-size Ethernet frame (RFC 894: 1500 octets of data, 14 of header) in the ring, behind its MACRAW length.
    static constexpr std::uint16_t rxFullRecordBytes
      = 14 + 1500 + Kvasir::Wiznet::macRawLengthBytes;

    // The ring has no room for one more full-size frame. The W5500 says nothing when it drops a frame: no flag
    // (datasheet 4.1 IR, 4.2 Sn_IR: SEND_OK, TIMEOUT, RECV, DISCON, CON), and Sn_RX_RSR stops at the buffer's size
    // (4.2 Sn_RX_RSR). A frame that arrives now and does not fit is dropped unseen, so this is what the driver can
    // know: the batches that found the ring so - not the frames lost, and also a receive window as large as the ring,
    // full without a loss. Out of line: the receive path runs from RAM.
    [[NET_COLD]] void rxRingFull() {
        ++rxRingFullSeen;
        // Rate limited, and that is not cosmetic. This fired on EVERY receive
        // poll while the condition held - 240 critical messages in a ten-second
        // upload - and a log call is not free: under overload the logging
        // consumes exactly the time that should be draining the ring, so the
        // warning about congestion makes the congestion worse. The pool-full
        // warning in Tcp.hpp is edge-triggered for the same reason.
        if(Clock::now() >= rxFullLogAt) {
            rxFullLogAt = Clock::now() + rxFullLogInterval;
            UC_LOG_W("w5500 raw: RX ring near full ({} / {}) - frames being dropped",
                     rxRsr,
                     bufMask + 1);
        }
    }

    [[NET_HOT]] void rxHaveLen() {
        rxFrameLen
          = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 0);   // includes the 2 prefix bytes
        // Fault injection: a corrupt length prefix is what a glitching bus
        // looks like, and it drives the whole-ring flush + resync below.
        if(faults().fire(Kvasir::Net::FaultKind::rxCorruptLen)) {
            rxFrameLen = 0xfffe;
            UC_LOG_W("w5500 raw: FAULT rx_corrupt_len");
        }
        // A valid frame is at least the 2-byte prefix, fits our buffer, and can
        // never claim more bytes than remain unread in this RSR batch. Nor can more remain than the ring holds
        // (datasheet 4.2, Sn_RX_RSR): then the read pointer is past the write pointer, and what stands there are
        // records read long ago. The flush takes it back to the write pointer.
        std::uint16_t const remaining = static_cast<std::uint16_t>(rxRsr - rxConsumed);
        if(rxFrameLen < 2 || rxFrameLen > rxFrameBuf.size() + 2 || rxFrameLen > remaining
           || remaining > bufMask + 1)
        {
            // Not with a size that never settled: that one may end inside this record, and a flush to its end would
            // go on from there, in the middle of a frame. The batch ends in front of the record, and the next one
            // looks at the size again. It settles when the wire pauses, or at the latest when the ring is full.
            if(!rxRsrSettled()) {
                rxCommit();
                return;
            }
            // Corrupt length / desync: discard the whole RX ring and resync the
            // read pointer. (Just RECVing without advancing would re-read the
            // same bad offset forever.)
            // Counted, because a discarded RX ring is a real event with a
            // real cost (every frame in it is gone) and it was invisible:
            // `rxForcedFlushes` was only bumped on the stuck-full path, so a
            // bus glitch that desynced the read pointer showed up nowhere in
            // health(). Found by the fault-injection suite - rx_corrupt_len
            // fired, the device recovered, and no counter moved.
            ++rxForcedFlushes;
            UC_LOG_W("w5500 raw: bad frame len {} (rsr {})", rxFrameLen, rxRsr);
            rxFlushAll();
            return;
        }
        std::uint16_t const payload = static_cast<std::uint16_t>(rxFrameLen - 2);
        std::uint16_t const start   = static_cast<std::uint16_t>((rxRd + 2) & bufMask);

        // Land the frame straight in a pool packet so a UDP payload reaches
        // the application without a copy; fall back to the scratch buffer
        // (copying path) when the pool is exhausted.
        rxPkt = host.pool != nullptr ? host.pool->allocate(payload) : Kvasir::Net::Packet<Traits>{};
        auto const rxDst
          = rxPkt ? rxPkt.data().first(payload) : std::span<std::byte>{rxFrameBuf}.first(payload);

        if(static_cast<std::uint32_t>(start) + payload <= (bufMask + 1)) {
            readRegister(static_cast<std::uint16_t>(rxRd + 2),
                         Header::BlockSelect::socketRxBuffer(0),
                         rxDst);
        } else {
            std::uint16_t const first = static_cast<std::uint16_t>((bufMask + 1) - start);
            selected([&]() {
                auto const pos = Header{static_cast<std::uint16_t>(rxRd + 2),
                                        Header::ReadWrite::read,
                                        Header::BlockSelect::socketRxBuffer(0),
                                        Header::Size::variable}
                                   .write(cmdBuf.begin(), cmdBuf.end());
                commandQ.push(typename Commands::Write{cmdBuf.begin(), pos});
                commandQ.push(typename Commands::Read{rxDst.first(first)});
            });
            selected([&]() {
                auto const pos = Header{static_cast<std::uint16_t>(rxRd + 2 + first),
                                        Header::ReadWrite::read,
                                        Header::BlockSelect::socketRxBuffer(0),
                                        Header::Size::variable}
                                   .write(cmdBuf.begin() + 8, cmdBuf.end());
                commandQ.push(typename Commands::Write{cmdBuf.begin() + 8, pos});
                commandQ.push(typename Commands::Read{rxDst.subspan(first, payload - first)});
            });
        }
        commandQ.push(typename Commands::CallSelf{&W5500Raw::rxHaveFrame});
    }

    [[NET_HOT]] void rxHaveFrame() {
        std::uint16_t const payload = static_cast<std::uint16_t>(rxFrameLen - 2);
        rxGotFrame                  = true;
        // Fault injection HERE, not in dispatch(): dispatch() is only the
        // fallback COPYING path, and the pool-packet path calls
        // stack.on_frame directly - so an injector placed there never fired
        // once in practice, which is exactly what the fault suite reported
        // (fired 0). This is where both paths converge.
        if(faults().fire(Kvasir::Net::FaultKind::rxDrop)) {
            rxPkt.reset();
        } else if(rxPkt) {
            stack.onFrame(std::move(rxPkt), Clock::now());
        } else {
            dispatch(std::span<std::byte>{rxFrameBuf}.first(payload));
        }

        // Advance our running read pointer past this frame (the chip masks it to
        // the 16KB buffer; Sn_RX_RD is only written once, at batch end).
        rxRd       = static_cast<std::uint16_t>(rxRd + rxFrameLen);
        rxConsumed = static_cast<std::uint16_t>(rxConsumed + rxFrameLen);
        // The batch is making progress, so restart its watchdog. Without this
        // the watchdog measures wall time rather than progress, and a slow
        // APPLICATION - one that spends a long time in its own service pass
        // between poll() calls - is misreported as a stalled driver and the
        // chip is needlessly re-initialised.
        rxStarted = Clock::now();

        // Bound the batch. Without this, RX and TX are not comparable units of
        // work: one RX turn drains the ENTIRE ring - however many frames that
        // is - while one TX turn sends exactly one frame. Any arbitration
        // between them then starves TX no matter how it is written, which is
        // what both a plain alternation and a timed RX deadline did here (UDP
        // echo 8.8 -> 2.3 and -> 0.7 Mbit/s respectively, while the thing they
        // were meant to fix barely moved).
        //
        // Capping the batch makes an RX turn cost about the same as a few TX
        // turns, so the two interleave instead of taking turns at starving each
        // other. Nothing is lost by stopping early: the read pointer is
        // committed, RECV is issued, and whatever remains is picked up by the
        // next pump. Except in a turn that was due (rxTurnInterval): sending had the bus since the last one, and what
        // stays would be dropped. It ends at what the ring held at its start, however much comes in meanwhile.
        if(static_cast<std::uint16_t>(rxRsr - rxConsumed) >= 2
           && (++rxBatchFrames < rxBatchMaxFrames || rxTakesRing))
        {
            // More frames already queued: read the next length prefix at the
            // advanced pointer WITHOUT re-reading RSR/RD - pulling the whole
            // batch with one RSR/RD read instead of one per frame.
            readRegister(rxRd, Header::BlockSelect::socketRxBuffer(0), std::span{ptrBuf}.first(2));
            commandQ.push(typename Commands::CallSelf{&W5500Raw::rxHaveLen});
        } else {
            rxCommit();
        }
    }

    // The batch is over: what was read of the ring is given back, with one RECV.
    [[NET_HOT]] void rxCommit() {
        writeRegisterWord(snRxRd, rxRd, std::span{cmdBuf}.subspan(0, 8));
        writeRegisterByte(snCr, cmdRecv, std::span{cmdBuf}.subspan(8, 8));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::rxFinished});
    }

    [[NET_HOT]] void rxFinished() { rxDone(); }

    [[NET_HOT]] void rxDone() {
        // Fault injection: never finish the batch, so `rxBusy` stays set and
        // the RX batch watchdog (progress-based, see poll()) has to notice.
        if(faults().fire(Kvasir::Net::FaultKind::rxStall)) {
            UC_LOG_W("w5500 raw: FAULT rx_stall - leaving the batch open");
            return;
        }
        rxBusy = false;
    }

    // Drop everything currently in the RX ring: advance Sn_RX_RD past all
    // available bytes and RECV, so the next frame is read from a clean boundary.
    void rxFlushAll() {
        // rxRd has already advanced over rxConsumed bytes of this batch; drop
        // whatever remains unread so the next read starts on a clean boundary.
        std::uint16_t const remaining = static_cast<std::uint16_t>(rxRsr - rxConsumed);
        rxRd                          = static_cast<std::uint16_t>(rxRd + remaining);
        // More than the ring holds: the pointer was past the write pointer, and nothing is lost.
        if(remaining <= bufMask + 1) { rxFlushedOctets += remaining; }
        rxCommit();
    }

    // =======================================================================
    // Link monitoring: poll PHYCFGR while running so an unplugged cable takes
    // the chip back through a full re-init (which waits for the link to return).
    // Uses its own scratch so it can be queued alongside an RX/TX transaction.
    // =======================================================================
    void checkLinkBegin() {
        linkBusy    = true;
        linkStarted = Clock::now();
        auto pos    = Header{commonPhycfgr,
                             Header::ReadWrite::read,
                             Header::BlockSelect::commonRegister(),
                             Header::Size::variable}
                        .write(linkCmd.begin(), linkCmd.end());
        selected([&]() {
            commandQ.push(typename Commands::Write{linkCmd.begin(), pos});
            commandQ.push(typename Commands::Read{&linkBuf, 1});
        });
        commandQ.push(typename Commands::CallSelf{&W5500Raw::checkLinkDone});
    }

    // A link that comes back may be a DIFFERENT network - somebody moved the
    // cable. The address we hold belongs to the old one, and a DHCP client that
    // still believes it is bound will not ask again until the lease expires,
    // which here is a day: the device sits with an address nothing on this
    // segment routes, answering nobody, looking perfectly healthy. That is
    // exactly how it behaved when the board was moved to a test network.
    //
    // The radio driver has done this since role switching was added (same
    // reasoning, different trigger); the wired one simply never did.
    //
    // RFC 2131's INIT-REBOOT would be the refinement: REQUEST the old address
    // first and keep it if the server ACKs, rather than starting from DISCOVER.
    // The cost of not doing it is two extra packets on a link blip.
    //
    // The stack does the whole of it (NetStack::onLinkLost): clearing the
    // addresses and restarting DHCP and nothing else let TCP connections,
    // the ARP cache and the ND cache survive into the new segment.
    void onLinkLost() { stack.onLinkLost(Clock::now()); }

    void checkLinkDone() {
        if((linkBuf & std::byte{0x01}) == std::byte{0}) {
            linkBusy = false;
            UC_LOG_D("w5500 raw: link down, re-init");
            ready_ = false;
            hw     = HwState::reset;   // initCheckLink then waits for link
            onLinkLost();
            return;
        }
        // The PHY being up is not the same as the socket being open.
        //
        // Sn_SR was previously read exactly ONCE, during init, and never again.
        // If socket 0 ever leaves MACRAW at runtime - a glitch on the bus, a
        // brown-out, an unhandled error interrupt - the PHY still reads "link
        // up", this check was satisfied, and the device went silent forever
        // while looking perfectly healthy. Verifying the socket state is the
        // difference between a self-healing device and one that needs a human.
        readRegister(snSr,
                     Header::BlockSelect::socketRegister(0),
                     std::span<std::byte>{&linkSr, 1});
        commandQ.push(typename Commands::CallSelf{&W5500Raw::checkSocketDone});
    }

    void checkSocketDone() {
        linkBusy = false;
        if(linkSr != sockMacRaw) {
            ++socketReopens;
            UC_LOG_W("w5500 raw: socket left MACRAW (Sn_SR {:#x}) - re-initialising", linkSr);
            ready_ = false;
            hw     = HwState::reset;
        }
    }

    // =======================================================================
    // TX: a two-deep pipeline into the socket-0 TX ring.
    //
    // MACRAW transmits one Ethernet frame per SEND (the TX_RD..TX_WR window),
    // and SEND_OK only arrives when the frame has left on the WIRE - ~121 us
    // of bus-idle time per full frame that the old one-frame-at-a-time flow
    // simply lost. The datasheet allows the fix: SEND transmits only up to
    // the Sn_TX_WR it was issued with, so the NEXT frame's bytes can be
    // written into the chip's TX SRAM PAST that pointer while the current
    // SEND is still on the wire. Only the two-register commit (Sn_TX_WR
    // advance + SEND) has to wait for the end of the SEND before it: Sn_TX_RD == Sn_TX_WR (txPollSent).
    //
    // So the flow is: write frame n, commit+SEND it, immediately write frame
    // n+1 (this overlaps the wire time - the write takes longer than the
    // wire does, so the first poll finds frame n out), then commit
    // n+1 and write n+2, and so on. A chain ends after TxBatchMaxSends with
    // the last SEND still in flight; the NEXT chain starts by writing a new
    // frame (legal during the in-flight SEND) and confirms the old SEND
    // afterwards - so no wire wait is ever exposed as long as frames keep
    // coming. One SEND in flight at a time, always: the one hard rule
    // (SEND before the previous one is out merges frames) is kept by
    // construction, because commit happens only in txCheckSent's "sent"
    // branch or when nothing is in flight.
    //
    // Space needs no checking in steady state: at most one in-flight plus one
    // staged frame occupy the 16 KB buffer, and two Ethernet frames are at
    // most ~3 KB. The resync path (txWrValid == false) still reads
    // FSR/WR from the chip, and every path that clears txWrValid also
    // clears send_inflight_/staged_len_, so resync always starts clean.
    //
    // Packet lifetime: a frame's pool packet is released the moment its bytes
    // have been WRITTEN into the chip (txStagedWritten), not once it is out -
    // the chip transmits from its own SRAM. The corollary: a send timeout
    // or a bus resync loses the written-but-unconfirmed frames, and that is
    // fine - TCP retransmits, UDP tolerates drops. It is the same contract
    // the timeout path always had.
    // =======================================================================
    [[NET_HOT]] void drainTx() {
        if(txBusy || txStage.front() == nullptr) { return; }
        txBusy       = true;
        txStarted    = Clock::now();
        txChainSends = 0;
        if(txWrValid) {
            txStageNext();
            return;
        }
        // Resync path (first frame after init/reset/a dropped SEND). Sn_TX_FSR
        // (0x20), Sn_TX_RD (0x22) and Sn_TX_WR (0x24) are contiguous, so one
        // 6-byte read gets both the free size and the write pointer.
        readRegister(snTxFsr, Header::BlockSelect::socketRegister(0), std::span{ptrBuf}.first(6));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::txHaveFsr});
    }

    [[NET_HOT]] void txHaveFsr() {
        Kvasir::Net::Packet<Traits> const* slot = txStage.front();
        if(slot == nullptr) {
            txBusy = false;
            return;
        }
        std::uint16_t const fsr = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 0);
        // Not all is out (Sn_TX_FSR = the buffer - (Sn_TX_WR - Sn_TX_RD), datasheet 4.2): the SEND a resync forgot, and
        // one given with the next frame behind it would send its octets again, in one frame with the new ones. A SEND
        // the chip never got is waited for no longer than any other, room for the frame as long as a transmitter may
        // stand still.
        bool const hasRoom = fsr >= slot->size();
        if(fsr <= bufMask
           && requestSentAt - txStart <= (hasRoom ? txSendTimeout : txStoppedTimeout))
        {
            txBusy    = false;
            txWaited_ = true;
            return;
        }
        // Its transmitter stopped. Frames may go on arriving, so the stack's silent-link watch never asks.
        if(!hasRoom) {
            ++chainStalls;
            UC_LOG_W("w5500 raw: the transmit memory stays full - re-initialising");
            ready_ = false;
            hw     = HwState::reset;
            return;
        }
        txWr      = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 4);   // WR came with FSR
        txWrValid = true;
        // The pointers say whether anything is left: the frame may have got out behind the read of Sn_TX_FSR.
        auto const readPointer = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 2);
        if(readPointer != txWr) {
            txSendAgain(readPointer);
            return;
        }
        txStageNext();
    }

    // What the deadline found still in the transmit memory gets a SEND of its own, and the next frame waits for its
    // end: at worst it goes out twice, never in one frame with the next.
    [[NET_COLD]] void txSendAgain(std::uint16_t readPointer) {
        // Bus faults closer together than the deadline end every wait before txCheckSent judges it. A reset it asks for
        // clears what is queued here.
        txJudgeStandstill(readPointer);
        writeRegisterByte(snCr, cmdSend, std::span{cmdBuf}.subspan(32, 8));
        sendInflight_ = true;
        commandQ.push(typename Commands::CallSelf{&W5500Raw::txSentAgain});
    }

    [[NET_COLD]] void txSentAgain() {
        txStart = requestSentAt;
        txPollSent();
    }

    // Write the front frame's bytes into the TX SRAM at `txWr` - which is
    // PAST the committed pointer while a SEND is in flight, and that is the
    // whole point (see the block comment above).
    [[NET_HOT]] void txStageNext() {
        Kvasir::Net::Packet<Traits>* slot = txStage.front();
        if(slot == nullptr) {
            // Nothing to write. Finish confirming an in-flight SEND if there
            // is one; otherwise the chain is done.
            if(sendInflight_) {
                txPollSent();
            } else {
                txBusy = false;
            }
            return;
        }
        txStage.begin();
        auto const          frame = slot->data();
        std::uint16_t const len   = static_cast<std::uint16_t>(frame.size());
        std::uint16_t const start = static_cast<std::uint16_t>(txWr & bufMask);

        if(static_cast<std::uint32_t>(start) + len <= (bufMask + 1)) {
            selected([&]() {
                auto const pos = Header{txWr,
                                        Header::ReadWrite::write,
                                        Header::BlockSelect::socketTxBuffer(0),
                                        Header::Size::variable}
                                   .write(cmdBuf.begin(), cmdBuf.end());
                commandQ.push(typename Commands::Write{cmdBuf.begin(), pos});
                commandQ.push(typename Commands::Write{frame.data(), len});
            });
        } else {
            std::uint16_t const first = static_cast<std::uint16_t>((bufMask + 1) - start);
            selected([&]() {
                auto const pos = Header{txWr,
                                        Header::ReadWrite::write,
                                        Header::BlockSelect::socketTxBuffer(0),
                                        Header::Size::variable}
                                   .write(cmdBuf.begin(), cmdBuf.end());
                commandQ.push(typename Commands::Write{cmdBuf.begin(), pos});
                commandQ.push(typename Commands::Write{frame.first(first)});
            });
            selected([&]() {
                auto const pos = Header{static_cast<std::uint16_t>(txWr + first),
                                        Header::ReadWrite::write,
                                        Header::BlockSelect::socketTxBuffer(0),
                                        Header::Size::variable}
                                   .write(cmdBuf.begin() + 8, cmdBuf.end());
                commandQ.push(typename Commands::Write{cmdBuf.begin() + 8, pos});
                commandQ.push(typename Commands::Write{frame.subspan(first, len - first)});
            });
        }
        txWr       = static_cast<std::uint16_t>(txWr + len);
        stagedLen_ = len;
        commandQ.push(typename Commands::CallSelf{&W5500Raw::txStagedWritten});
    }

    // The payload writes queued above have EXECUTED by the time this runs
    // (the command queue is strictly ordered), so the bytes are in the chip's
    // SRAM and the pool packet can go back to the pool right now.
    [[NET_HOT]] void txStagedWritten() {
        txStage.pop();
        if(sendInflight_) {
            // The write just overlapped the in-flight SEND's wire time; now
            // confirm that SEND before committing what was staged.
            txPollSent();
        } else {
            txCommitStaged();
        }
    }

    // Advance Sn_TX_WR over the staged frame and SEND it, then immediately
    // start writing the next frame so ITS bytes overlap THIS wire time.
    //
    // Scratch offsets matter here: the WR commit (+16) and the SEND (+32) are pending together, so both live in
    // distinct regions of cmdBuf. The payload headers (+0/+8) are only reused after their commands executed.
    [[NET_HOT]] void txCommitStaged() {
        writeRegisterWord(snTxWr, txWr, std::span{cmdBuf}.subspan(16, 8));
        writeRegisterByte(snCr, cmdSend, std::span{cmdBuf}.subspan(32, 8));
        sendInflight_ = true;
        txLen         = stagedLen_;
        stagedLen_    = 0;
        ++txChainSends;
        commandQ.push(typename Commands::CallSelf{&W5500Raw::txSendGiven});
    }

    // The wait for the frame's end begins when SEND went to the bus, not at the commit: the queue's 1 ms may end
    // between the two and the application stay away, and a frame just given to the wire read as a lost one (two
    // dropped).
    [[NET_HOT]] void txSendGiven() {
        txStart = requestSentAt;
        if(txChainSends < txBatchMaxSends && txStage.front() != nullptr) {
            txStageNext();
        } else {
            // Chain ends with the SEND still in flight. The next chain (or,
            // if traffic stops, the timeout check on its first poll) confirms
            // it - nothing needs to watch a SEND nobody is waiting behind.
            txBusy = false;
        }
    }

    // Whether the frame is out is read from Sn_TX_RD, not from Sn_IR.SEND_OK: after the data is transmitted the SEND
    // moves it up to Sn_TX_WR (datasheet 4.2, Sn_TX_RD). A flag would have to be cleared for the next frame: behind
    // the SEND in its burst the clear can take the NEW frame's flag - the chip acts on SEND at its octet (measured),
    // a short frame is out in 6 us, and nothing bounds the pause between two octets of a polled request -, and in
    // front of it the clear is one bus access more a frame. The pointer needs none, whatever pauses.
    [[NET_HOT]] void txPollSent() {
        readRegister(snTxRd, Header::BlockSelect::socketRegister(0), std::span{ptrBuf}.first(2));
        commandQ.push(typename Commands::CallSelf{&W5500Raw::txCheckSent});
    }

    [[NET_HOT]] void txCheckSent() {
        // The SEND ends where the frame staged behind it begins. One read is enough, torn between its octets or not
        // (datasheet 4.2, Sn_TX_FSR's note): the high one is read first (Sn_TX_RD is 0x0022-0x0023, the offset counts
        // up, 2.2), and once it is the end's the pointer has less than 256 octets to go, so the low one is the end's
        // only there, over 65536 too. The low one first would say "out" too early for a pointer that climbs: from
        // 0x0000 to 0x0101 it reads 0x01 at 0x0001 and 0x01 again at 0x0100.
        auto const end  = static_cast<std::uint16_t>(txWr - stagedLen_);
        bool       sent = Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 0) == end;
        // Fault injection: swallow the completion so the send timeout below actually executes. That path drops a
        // frame, invalidates Sn_TX_WR and forces a resync - none of which any ordinary test reaches, because a healthy
        // chip always gets there. Only asked here; the count is used up where the deadline answers it (below), so one
        // count is one lost completion however many looks the wait takes.
        if(faults().armed(Kvasir::Net::FaultKind::sendOkLost)) { sent = false; }
        if(sent) {
            if((txLogCount++ & 0x1ff) == 0) {   // every 512th transmit
                // NOTE the meaning of this number changed with pre-staging:
                // it measures SEND to the look that found it out, and under load the
                // next frame's ~410 us write sits between the two - so a
                // saturated pipeline reads the WRITE time here, not the wire
                // wait, and an idle gap before a lazy confirmation inflates
                // it. Compare like with like against historical values.
                UC_LOG_D(
                  "tx done: {}, len {}",
                  std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - txStart),
                  txLen);
            }
            sendInflight_ = false;
            txStandstill_.reset();
            if(stagedLen_ != 0) {
                txCommitStaged();
            } else {
                txBusy = false;
            }
        } else if(requestSentAt - txStart > txSendTimeout) {
            // Judged on when the Sn_TX_RD read went to the bus - the request in front of this step - not on now: its
            // answer is from then. On a master with no completion interrupt (the SAM's) a read sent before a loop gap
            // is found after it, and judged with now a frame that got out in the gap read as lost (two frames
            // dropped). Polled steadily, the next read goes out a pass later.
            //
            // The wait was previously unbounded, and that is a permanent wedge rather than a slow frame: if the end
            // never shows - a dropped Sn_CR write, a marginal bus - the driver polls forever and nothing is ever
            // transmitted again. A frame is at most ~1.5 kB; anything past this deadline is a lost one, not a slow
            // one. Drop what is unconfirmed and carry on: the upper layers retransmit, which is a hiccup instead of
            // a dead device.
            ++txSendTimeouts;
            // An injected lost completion ends here (above); not armed, this does nothing.
            (void)faults().fire(Kvasir::Net::FaultKind::sendOkLost);
            UC_LOG_W("w5500 raw: send timeout after {} (len {}) - dropping frame",
                     std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - txStart),
                     txLen);
            // We do not know how much the chip actually transmitted, so our
            // copy of Sn_TX_WR can no longer be trusted - and the staged
            // frame's bytes sit in a region we can no longer place. Both the
            // in-flight and the staged frame are lost (their packets were
            // already released); the next transmit re-reads FSR/WR.
            txWrValid     = false;
            sendInflight_ = false;
            stagedLen_    = 0;
            txBusy        = false;
            txWaited_     = true;
            txJudgeStandstill(Kvasir::Net::loadBigEndian<std::uint16_t>(ptrBuf, 0));
        } else {
            // Not out yet - re-poll inline. (We previously drained RX
            // here to overlap the wire time, but that re-entered the RX path
            // while a TX was in flight and could wedge the stack under a heavy
            // bidirectional UDP blast. Pre-staging now provides the overlap
            // without re-entering anything.)
            txPollSent();
        }
    }

    // At a send timeout, and before the SEND that follows it (txSendAgain), with the read pointer found there. A
    // transmitter that stopped is told by this: two SENDs, more than txStoppedTimeout apart, that left the pointer
    // where it was, and no frame out between them. One alone may be a SEND the chip never got; a frame that is only
    // slow moves the pointer.
    void txJudgeStandstill(std::uint16_t readPointer) {
        if(!txStandstill_ || txStandstill_->readPointer != readPointer) {
            txStandstill_ = TxStandstill{readPointer, txStart};
            return;
        }
        if(txStart - txStandstill_->since <= txStoppedTimeout) { return; }
        ++chainStalls;
        UC_LOG_W("w5500 raw: the transmitter stands still - re-initialising");
        ready_ = false;
        hw     = HwState::reset;
    }

    // =======================================================================
    // Inbound frame dispatch — delegated to the hardware-agnostic NetStack
    // =======================================================================
    void dispatch(std::span<std::byte> frame) { stack.onFrame(frame, Clock::now()); }

    // =======================================================================
    // SPI command-queue engine
    // =======================================================================
    [[NET_HOT]] void processCommandQ() {
        auto const end = Clock::now() + std::chrono::milliseconds{1};
        // Drain the whole command chain in one pass. Each async DMA SPI op
        // completes in microseconds, so wait for it inline and issue the next
        // command immediately, instead of returning one op per poll() call -
        // which previously cost a full ~1 ms service iteration *per op* and was
        // the dominant throughput/latency bottleneck. Bounded by the 1 ms
        // budget so a stuck transfer can never wedge the loop.
        // Fault injection: stop retiring commands entirely. The first pass
        // with work puts a request in flight that no completion will ever end
        // (none is handed to the bus) and no resync clears (the 5 ms soft one
        // stands aside), every pass after it waits on that - returning at once,
        // where a real one spins out its budget - and the 250 ms command-queue
        // watchdog in poll() must notice and reset the chip. The count is used
        // up there, so one count is one stall held until the watchdog answers
        // it, however many passes that is - and a reset that another bound
        // starts first queues bring-up commands that hold it too.
        if(faults().armed(Kvasir::Net::FaultKind::cmdQStall)) {
            if(!commandInProgress && !commandQ.empty()) {
                inFlightSince = Clock::now();
                commandInProgress.store(true, std::memory_order_relaxed);
            }
            return;
        }
        while(!commandQ.empty()) {
            // The 1 ms is over with steps of the chain queued: it goes on in the next pass.
            if(end <= Clock::now()) {
                ++chainCuts;
                return;
            }
            // A failed request (an overrun, the master's own timeout, a refused submit) ends the chain here: poll()
            // resyncs before anything else runs (see there). The rest of the chain would read through a bus whose
            // last answer is not known.
            if(busFailed.load(std::memory_order_relaxed)) { return; }
            // The request in flight ends at its completion: the bus's last bit in, CS still ours. A short one
            // (QueueCore's polled path) has already ended inside submit() and never spins here.
            if(commandInProgress) {
                // Spin only through SHORT transfers; yield through long ones.
                //
                // Every register access here is 4-7 bytes - about a microsecond
                // - and spinning on those is cheaper than unwinding and coming
                // back. A frame payload is 1512-1514 bytes, ~300 us at
                // 41.67 MHz, and spinning through THAT serialises all protocol
                // work (checksums, copies, the TCP state machine, the whole
                // application service pass) with bus time instead of
                // overlapping it - which is why the bus sits at 58-71 %
                // utilisation while throughput is CPU-limited.
                //
                // Returning lets poll() finish and the application run while
                // the DMA is still moving bytes; the chain resumes on the next
                // processCommandQ() call. A main-loop iteration is 26 us beside
                // the chip work and 24 (in) to 47 us (out) for each TCP segment
                // it handles (cycle counter), a full frame's transfer 194 us at
                // 62.5 MHz: with a segment or two the loop is back before it ends.
                //
                // This is only safe because the busy flags now have watchdogs:
                // rxBusy/txBusy/linkBusy legitimately survive across polls
                // for longer now, so a chain that dies mid-transfer must be
                // caught by a deadline rather than by the next spin noticing.
                // TRIED AND FALSIFIED: `if(inFlightBytes >
                // LongTransferBytes) { return; }` here - yielding through the
                // ~300 us payload DMA instead of spinning, to let the
                // application overlap it. Measured, one variable changed:
                //
                //   upload    22.9 -> 16.5 Mbit/s
                //   download  17.7 -> 15.7
                //   echo      10.4 -> 8.0
                //
                // The reasoning was that the 120-215 us of non-bus work per
                // frame could hide inside the transfer. What it missed is that
                // a chain is driven by CallSelf continuations that ONLY
                // advance when processCommandQ runs, and one frame is several
                // commands. Returning adds a full application pass (26 us and
                // its segments, above) of latency to every chain step, and the
                // DMA completion is then noticed late rather than instantly.
                // Reacting late costs more than spinning wastes.
                //
                // Overlapping is still the right idea, and the prize is the
                // largest left in this driver: the bus sits at 57-71 %
                // utilisation, so ~226 us of every 526 us frame is CPU work
                // with the bus IDLE. Hiding that inside the transfer is worth
                // far more than anything else on the list.
                //
                // BUILT, MADE TO WORK, AND MEASURED - it does not
                // pay, and the reason is the useful part.
                //
                // The full mechanism ran correctly and stably: the DMA
                // completion continues the chain (bus ops only, never
                // CallSelf protocol work, which must not run in interrupt
                // context), an atomic `isr_pump` hands queue ownership between
                // poll loop and interrupt so there are never two consumers,
                // ownership is CLAIMED BEFORE the transfer is armed (claiming
                // after leaves a window where the completion fires first and
                // declines, and nothing restarts the chain), the recovery path
                // clears it (a flag surviving a reset turns one stall into a
                // permanent one - 822 watchdog resets in a row), and a 500 us
                // no-progress reclaim makes a lost handover self-healing.
                // DMA::onIsr also had to move the callable out of its slot
                // before invoking, or a handler that re-arms its own channel
                // overwrites the closure whose operator() is on the stack.
                //
                // Zero stalls. And measured against a same-session baseline of
                // 23.33 / 18.62 / 9.97 Mbit/s (upload/download/echo):
                //
                //   handover on TX and RX   17.97 / 17.96 / 8.52
                //   handover on TX only     22.73 / 17.84 / 9.70
                //
                // Parity at best. THE PREMISE WAS WRONG. The bus really is
                // idle ~217 us of every 527 us frame, but that idle time is
                // the CPU processing THE FRAME THE BUS JUST DELIVERED -
                // checksum, TCP, copy, application, staging - and the driver
                // handles one frame at a time (`rxBusy` gates the batch). It
                // cannot overlap with its own transfer because it depends on
                // it. Handing the chain to the interrupt removes poll-loop
                // latency BETWEEN commands of one chain, which the spin
                // already removed; it does nothing about the real
                // serialisation, and on RX it actively hurts because the
                // command after a payload read is the CallSelf that delivers
                // the frame, so yielding defers delivery by a whole
                // application pass.
                //
                // RX PIPELINING WAS THEN TRIED TOO, and is also falsified -
                // this time with a mechanism that explains the whole family of
                // failures. Holding each frame back one stage, so the next
                // frame's payload read is on the wire before the stack parses
                // the current one, measured (fresh flash, one 6 s upload each):
                //
                //   baseline    23.37 Mbit/s, tcp_rx_window_closed  1
                //   pipelined   19.78 Mbit/s, tcp_rx_window_closed 20
                //
                // Twenty times the window closures. The CPU time this was
                // trying to hide - delivering the frame - is EXACTLY what
                // reopens the receive window, so deferring it by one frame
                // throttles the sender directly. The bus idle time on RX is
                // not spare capacity waiting to be filled; it is the device
                // doing the one thing that keeps the peer sending.
                //
                // That also retires the premise behind the whole line of work:
                // on this driver the receive path is window-limited, not
                // bus-limited, so there is no overlap to win. TX pre-staging
                // (task #52, +12 %) worked because a staged frame has no such
                // feedback loop - nothing waits on it.
                continue;   // op still in flight - spin briefly (bounded)
            }
            // Fault injection: leave `commandInProgress` set with no
            // transfer behind it. That is exactly the state a lost DMA
            // completion produces, and the 5 ms soft recovery in poll() is
            // the only thing that can clear it.
            if(faults().fire(Kvasir::Net::FaultKind::spiWedge)) {
                inFlightSince     = Clock::now();
                commandInProgress = true;
                UC_LOG_W("w5500 raw: FAULT spi_wedge - abandoning the bus");
                return;
            }
            auto const cmd = commandQ.front();
            commandQ.pop();
            if(std::holds_alternative<typename Commands::Yield>(cmd)) { return; }
            std::visit([&](auto const& v) { handle(v); }, cmd);
        }
    }

    [[NET_HOT]] void handle(typename Commands::Yield) {}

    [[NET_HOT]] void handle(typename Commands::Select) { apply(clear(Cs{})); }

    [[NET_HOT]] void handle(typename Commands::Deselect) {
        apply(set(Cs{}));
        Clock::template delay<std::chrono::nanoseconds, 35>();
    }

    // One request per bus access: a Write followed by a Read (a register or buffer read) or by a second Write (the
    // data of a buffer write) under the same CS is ONE request - the first Write as `command`, the rest as rx / tx.
    // The chain builders always queue the pair together, so the second step is in the queue already.
    [[NET_HOT]] void handle(typename Commands::Write const& c) {
        typename SPI::Request r{};
        r.setup          = busSetup;
        auto const* next = commandQ.empty() ? nullptr : &commandQ.front();
        if(auto const* rd = next ? std::get_if<typename Commands::Read>(next) : nullptr) {
            r.command = std::span{c.buffer, c.size};
            r.rx      = std::span{rd->buffer, rd->size};
            commandQ.pop();
        } else if(auto const* wr = next ? std::get_if<typename Commands::Write>(next) : nullptr) {
            r.command = std::span{c.buffer, c.size};
            r.tx      = std::span{wr->buffer, wr->size};
            commandQ.pop();
        } else {
            r.tx
              = std::span{c.buffer, c.size};   // header and value in one buffer: a register write
        }
        submitBus(r);
    }

    // A Read with no header in front of it (MOSI 0xFF: the master's fill while reading).
    [[NET_HOT]] void handle(typename Commands::Read const& c) {
        typename SPI::Request r{};
        r.setup = busSetup;
        r.rx    = std::span{c.buffer, c.size};
        submitBus(r);
    }

    [[NET_HOT]] void submitBus(typename SPI::Request& r) {
        auto const bytes = r.command.size() + r.tx.size() + r.rx.size();
        if(bytes == 0) {
            return;
        }   // nothing to clock: done (the queued master refuses an empty request)
        // A command with an empty data part (the payload read of a 2-byte record) is a request of its own: the
        // header goes out, nothing comes back.
        inFlightBytes = static_cast<std::uint16_t>(bytes);
        r.callback    = BusDone{this, busGeneration.load(std::memory_order_relaxed)};
        inFlightSince = Clock::now();
        requestSentAt = inFlightSince;
        commandInProgress.store(
          true,
          std::memory_order_relaxed);   // before submit(): a short one ends inside it
        if(!SPI::submit(r)) {
            // refused (malformed, or the queue full - one request in flight on a depth-2 queue cannot fill it)
            busFailed.store(true, std::memory_order_relaxed);
            commandInProgress = false;
        }
    }

    [[NET_HOT]] void handle(typename Commands::CallSelf const& c) { std::invoke(c.function, this); }

    [[NET_HOT]] void handle(typename Commands::Reset) {
        hw                = HwState::reset;
        commandInProgress = true;
    }

    // The running chip's recovery from a bus fault (a failed request, or a transfer past cmdSoftTimeout): the bus
    // reset, the chain dropped, the chip left as it is.
    void resync() {
        ++spiWedges;
        resetBus();
        commandQ.clear();
        apply(set(Cs{}));   // end whatever burst the chip thinks is open
        // The chip hears where a batch got to at its end only (rxCommit). What the stack was handed of this one is
        // given back now, or the next batch would hand it over again. Every resync does so until it is through
        // (rxConsumed stays, rxDone ends the batch): a pointer written whose RECV failed is one the chip does not go
        // by.
        bool const owed = rxBusy && rxConsumed != 0;
        rxBusy          = owed;
        if(owed) { rxCommit(); }
        linkBusy = false;
        rxPkt.reset();
        // TX state: same semantics as the send timeout - anything
        // written or in flight is unplaceable now, so it is lost and the
        // upper layers retransmit. The FRONT frame is kept: if the wedge
        // hit during its payload write it was never popped, and after the
        // resync re-reads Sn_TX_WR it is simply rewritten in full.
        // What the chip got of it ends within the deadline from here (txHaveFsr). A fault in that wait does not begin
        // it anew: nothing was sent since, and faults closer together than the deadline would hold every frame back
        // for good.
        if(txWrValid) { txStart = Clock::now(); }
        txWrValid     = false;
        sendInflight_ = false;
        stagedLen_    = 0;
        txBusy        = false;
    }

    // =======================================================================
    // main pump - call this regularly from the application loop
    // =======================================================================
    // noinline: the application calls this once a pass from code in flash, and inlined there it would run from flash
    [[NET_HOT,
      gnu::noinline]] void
    poll() {
        auto const now = Clock::now();
        // Look before judging. The bounds below count the time the request in flight has been on the bus, and a
        // master with no completion interrupt (the SAM's Sercom_SPIQueued) finds a request's end only when somebody
        // looks: one still on the wire when the last pass returned reads as in flight across the whole loop gap
        // behind it. This look finds an end that came in the gap. A look that ends the header part puts the data
        // part on the bus - nobody could have seen the header end before it - and that look may be the
        // application's turn() at the end of the gap, with the data part still on the wire now: the master counts
        // the ends its looks found, and a count that moved since the last pass means the request in flight went on
        // the bus at a look this driver did not see, so its time in flight starts again here. Not there (no code)
        // where an interrupt finds the end.
        if constexpr(requires { SPI::pollCompletion(); }) {
            auto const ends = SPI::pollCompletion();
            if(ends != endsSeen && commandInProgress) { inFlightSince = now; }
            endsSeen = ends;
        }
        // A failed bus request (an overrun, the master's timeout of a lost completion, a refused submit; the flag
        // from the completion): recover at once. Running, the resync below - the chain is dropped and every restart
        // point is idempotent; during bring-up (`ready_` false, the init chain) bring-up starts over with a reset
        // pulse, as the 250 ms command-queue watchdog used to do only after its 250 ms.
        if(busFailed.load(std::memory_order_relaxed)) {
            ++spiOverruns;
            if(ready_) {
                UC_LOG_W("w5500 raw: SPI request failed - resync");
                resync();
            } else {
                UC_LOG_W("w5500 raw: SPI request failed during bring-up - reset and start over");
                hw = HwState::reset;
                hwResetPulse();
            }
            return;
        }
        // Soft recovery for a wedged SPI transfer, and the reason the 250 ms
        // watchdog below almost never fires any more.
        //
        // The wedge is physical, not a logic error, and was caught red-handed
        // by the stall-state dump: an SSP receive overrun DISCARDS a byte, the
        // discarded byte generates no RX DREQ, and the RX DMA channel - armed
        // for exactly `size` transfers - waits for a byte that no longer
        // exists ("ror 1, rxdma busy, left 1" at the moment of death). The
        // completion that would clear `commandInProgress` can never fire.
        // This is also why the completion callback's own overrun check never
        // counted anything: a real overrun PREVENTS the completion it would
        // have been detected in.
        //
        // Recovery is cheap because every chain restart point is idempotent:
        // Sn_RX_RD is only committed at the end of an RX chain, and resync()
        // commits what a chain cut short had read; dropping txWrValid makes the
        // next transmit re-seed Sn_TX_WR from the chip; the link chain is pure
        // reads. So: abort the transfer, drop the chain, resync - microseconds
        // and no chip reset, against the watchdog's 250 ms outage + full
        // re-init, which mid-run costs a TCP connection its whole window.
        //
        // An injected queue stall (cmd_q_stall) is a request no resync clears:
        // the 250 ms watchdog below answers it.
        if(ready_ && commandInProgress && now - inFlightSince > cmdSoftTimeout
           && !faults().armed(Kvasir::Net::FaultKind::cmdQStall))
        {
            UC_LOG_W("w5500 raw: SPI transfer wedged ({}) - abort and resync",
                     std::chrono::duration_cast<std::chrono::microseconds>(now - inFlightSince));
            resync();
            return;
        }
        // Command-queue watchdog. Deliberately OUTSIDE the state switch and not
        // gated on `ready_`: the wedge that motivated it happened during the
        // init chain, after an RX-stall re-init, where every other bound in this
        // driver is inactive. A watchdog that only guards the running state
        // guards the state that was already fine.
        //
        // In-flight time, not wall time: the request the queue waits on has
        // been on the bus for the whole deadline. A merely busy queue never
        // trips this, nor one that holds work while the application is away
        // from poll() - only one whose request never completes.
        if(commandInProgress && !commandQ.empty() && now - inFlightSince > commandQTimeout) {
            ++cmdQStalls;
            // An injected stall ends here (processCommandQ); not armed, this does nothing.
            (void)faults().fire(Kvasir::Net::FaultKind::cmdQStall);
            UC_LOG_W("w5500 raw: SPI command queue stalled ({}) - full reset",
                     std::chrono::duration_cast<std::chrono::milliseconds>(now - inFlightSince));
            // What exactly is stuck decides which bug this is, and it is only
            // visible now, before the abort wipes the evidence. rxdma stuck
            // with a nonzero count and the overrun flag set means the SSP
            // discarded a byte the DMA was armed to receive - a transfer that
            // can never complete, not a driver logic error.
            // the master's snapshot of its last timeout, when it keeps one (QueueFeatures::timeoutSnapshot)
            if constexpr(requires { SPI::logLastTimeout(); }) { SPI::logLastTimeout(); }
            ready_ = false;
            hw     = HwState::reset;
            hwResetPulse();
            return;
        }
        switch(hw) {
        case HwState::reset:
            if(now >= resetHoldoff) { hwResetPulse(); }
            break;
        case HwState::resetWait:
            if(now >= timeout) {
                apply(set(Rst{}));
                timeout = now + resetWaitTime;
                hw      = HwState::resetWait2;
            }
            break;
        case HwState::resetWait2:
            if(now >= timeout) {
                hw = HwState::init;
                initBegin();
            }
            break;
        case HwState::warm:
            hw = HwState::init;
            warmBegin();
            [[fallthrough]];
        case HwState::init:
            processCommandQ();
            if(ready_) {
                // Batch the chip servicing: drain every pending RX frame and
                // flush every staged TX frame within this poll() (bounded by a
                // time budget), instead of one frame per poll. RX/TX/link still
                // run one SPI chain at a time (shared cmdBuf/ptrBuf scratch and
                // a single bus), but processCommandQ() now drains each chain in
                // microseconds, so we can run many chains back-to-back here and
                // amortize the per-iteration service overhead across them.
                // An RX batch that never finishes is the receive-side twin of
                // the send hang: the chain breaks part way - a dropped
                // command when the queue is full is enough - `rxBusy` is never
                // cleared, `Sn_RX_RD` is never committed, and the chip's ring
                // fills and stays full. The symptom is "RX ring near full" for
                // ever with the read pointer frozen, which is exactly what this
                // board showed under a sustained upload.
                //
                // Same rule as everywhere else: bound the wait. A batch is at
                // most a ring's worth of frames and completes in microseconds
                // to milliseconds, so anything past this is broken, not slow.
                // txBusy and linkBusy had NO watchdog - only rxBusy did.
                // If either is left set (a chain that loses its CallSelf
                // continuation while the queue drains to empty), BOTH other
                // watchdogs are inactive: the 5 ms soft recovery and the
                // 250 ms one are gated on `commandInProgress`, the 250 ms one
                // on a non-empty queue too. The device then goes silent with
                // poll() still running, ready() true and healthy() true.
                //
                // So these three are for the chain whose queue drained with
                // its busy flag still set. A chain whose next steps are queued
                // - the 1 ms budget cut a long one short - belongs to the
                // queue: waiting for the next pass, however long the
                // application is away, or held by a request in flight, which
                // the queue's bounds answer first. The chain's own clock
                // started before that request went out.
                if(txBusy && commandQ.empty() && now - txStarted > chainTimeout) {
                    ++chainStalls;
                    UC_LOG_W("w5500 raw: TX chain stalled - re-initialising");
                    ready_ = false;
                    hw     = HwState::reset;
                    return;
                }
                if(linkBusy && commandQ.empty() && now - linkStarted > chainTimeout) {
                    ++chainStalls;
                    UC_LOG_W("w5500 raw: link chain stalled - re-initialising");
                    ready_ = false;
                    hw     = HwState::reset;
                    return;
                }
                if(rxBusy && commandQ.empty() && now - rxStarted > rxBatchTimeout) {
                    ++rxStalls;
                    UC_LOG_W(
                      "w5500 raw: RX batch stalled ({}) - re-initialising",
                      std::chrono::duration_cast<std::chrono::milliseconds>(now - rxStarted));
                    ready_ = false;
                    hw     = HwState::reset;
                    return;
                }

                auto const chipBudget = now + std::chrono::milliseconds{2};
                while(!rxBusy && !txBusy && !linkBusy && Clock::now() < chipBudget) {
                    bool const linkDue = Clock::now() >= linkCheck;
                    bool const staged  = txStage.front() != nullptr;
                    bool const rxDue   = staged && Clock::now() >= rxTurnAt;
                    bool const txDue   = !std::exchange(txWaited_, false) && staged && !rxDue;
                    // Sending goes first while a frame is staged, and a receive turn is due rxTurnInterval after
                    // the last one began.
                    //
                    // Sending first alone starves receiving: a source that puts a frame back for every one that
                    // left keeps the staging ring from ever being empty, and pumpRx() is not reached at all. The
                    // chip's ring fills and drops what comes in, and nothing counts it (rxRingFull): the stack gives
                    // up a neighbour whose answers are among it, and takes the link for silent (LinkSilence).
                    //
                    // Two other ways were tried. Plain alternation, with a receive turn that read the whole ring
                    // against a send turn of one frame: UDP echo fell from 8.8 to 2.3 Mbit/s. And a receive turn
                    // every 600 us, twice as often as the wire fills the ring from empty (~1.3 ms at 100 Mbit/s):
                    // about half the bus was gone from sending, UDP echo lost 56 % instead of 21 and TCP echo fell
                    // from 10.4 to 9.46 Mbit/s, more than the ring's overflow costs. So a flood does overflow the
                    // ring, and the turn below does not keep it from that. It bounds how long nothing is read at
                    // all, more than thirty times rarer than the one tried, and where receiving has its turns
                    // anyway it does not come due.
                    if(linkDue) {
                        linkCheck = Clock::now() + linkCheckInterval;
                        checkLinkBegin();
                    } else if(txDue) {
                        drainTx();
                    } else {
                        rxGotFrame = false;
                        pumpRx();
                    }
                    processCommandQ();   // drain the chain we just started
                    // Stop once there is nothing left to do: no RX frame came in
                    // and nothing is queued to send (link poll is rare).
                    if(!linkDue && !txDue && !rxDue && !rxGotFrame) { break; }
                }
                // TCP drives the data path - service it every poll for latency.
                stack.serviceFast(now);
                // ARP/NDP/SLAAC/DHCP are housekeeping with second-scale timers;
                // running them every poll wasted ~0.6 ms/iteration. Rate-limit to
                // a few ms so the loop spins faster (more frames/second).
                if(now >= slowServiceAt) {
                    slowServiceAt = now + std::chrono::milliseconds{4};
                    stack.serviceSlow(now);
                    // Frames out, nothing in, the neighbour asked and silent (Net/LinkSilence.hpp; counted by the
                    // stack): a chip reset and bring-up, as a stalled chain gets.
                    if(stack.silentLinkRestart()) {
                        UC_LOG_W("w5500 raw: nothing received - re-initialising");
                        ready_ = false;
                        hw     = HwState::reset;
                    }
                }
            }
            break;
        }
    }
};

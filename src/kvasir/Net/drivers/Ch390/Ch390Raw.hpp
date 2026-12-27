#pragma once
// WCH CH390H / CH390D: a 10/100 Ethernet MAC + PHY behind SPI, driven as a raw frame pipe under the software stack
// (NetStack) - the same place in the tree as W5500Raw and Tc6Raw, and the same application API.
//
// The chip keeps received frames as records in a 13 KiB ring of its own memory and takes frames to send through a
// 3 KiB buffer (Ch390Registers.hpp); everything goes through one-byte registers and two "memory" registers that
// stream. There is no interrupt line in use: the driver polls. One register read - NSR - says whether a frame
// waits, whether the link is up and whether the ring overflowed, so an idle pass costs one two-byte SPI frame.
//
// Sources: the CH390 datasheet, CH390DS1 V1.8 ("DS 5.2" = its section 5.2), for everything that has a section
// number below. What the datasheet does not say and the manufacturer's own reference driver does is marked "vendor
// driver": the peek register is read twice (its first read returns a stale latch), a ready byte that is neither 00h
// nor 01h means the read address is lost and how to get it back, and which status bits make a record unusable.
//
// SPI: a queued SPI master (kvasir_devices SPI/QueuedFront.hpp shape: Request, Result, submit, reset, setup, turn -
// the application's loop calls its turn()). One request per chip access: the command byte as the request's
// `command`, the data behind it under the same CS, which stays this driver's (Lines{}). Config::spiCeiling: the
// fastest SCK the application gives the chip (DS 9.4.1: 50 MHz typical, 72 MHz maximum at 3.3 V).
//
// THE INVARIANT, as in the other two drivers: every wait is bounded, and every bound that fires is counted in
// Health. Nothing here waits for a bit "until it appears".

#include "kvasir/Atomic/Queue.hpp"
#include "kvasir/Devices/Log.hpp"
#include "kvasir/Hal/Spi.hpp"
#include "kvasir/Io/Claims.hpp"
#include "kvasir/Net/CounterFields.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/TxStagingRing.hpp"
#include "kvasir/Net/drivers/Ch390/Ch390Registers.hpp"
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

namespace Kvasir::Ch390 {

// ---------------------------------------------------------------------------
// Timing. Every wait this driver ever performs, in one place: a board with a slower part or a longer bus overrides
// one field instead of forking the file. Every one of these is a bound on something that must not wait for ever.
// ---------------------------------------------------------------------------
struct Timing {
    // The chip is not to be accessed before this long after power-on (DS 9.4.3 note 3). Waited once, from the first
    // poll(): the driver cannot know when the supply came up, only that it was not after that.
    std::chrono::milliseconds powerOnSettle{25};

    // NCR.RST clears itself after 10 us (DS 5.1). How long to leave it before reading it back, and how long it may
    // keep reading as set before the answer is "no chip" (a bus that reads all ones has it set for ever).
    std::chrono::milliseconds resetSettle{1};
    std::chrono::milliseconds resetDeadline{100};

    // After the PHY is switched on (GPR.PHYPD = 0) the chip wants 100 us before the next access (DS 5.19).
    std::chrono::milliseconds phyPowerSettle{1};

    // A chip that does not answer with its identity: retried after the first, doubling, at most the second - so a
    // board without the chip does not hammer the bus, and one whose chip comes late is found within a second.
    std::chrono::milliseconds firstRetryBackoff{10};
    std::chrono::milliseconds maximumRetryBackoff{1000};

    // Waiting for the link during bring-up: how often NSR is read, and how long "no link" is believed before the
    // chip is reset again. A link-down reading equally means the chip lost its configuration (a brown-out puts its
    // PHY back into power-down, DS 5.19), and only the reset gets it out of that.
    std::chrono::milliseconds linkWaitPoll{10};
    std::chrono::milliseconds linkPatience{4000};

    // Housekeeping. `slowService` matches the other drivers (ARP, NDP, SLAAC and DHCP have second-scale timers);
    // `statusPoll` is how often the status is read even while frames to send keep the bus busy, so a pulled cable
    // or a waiting frame is noticed under a transmit flood - and how often the bus error counter is read.
    std::chrono::milliseconds slowService{4};
    std::chrono::milliseconds statusPoll{500};

    // Bounds on bus work per poll() call.
    std::chrono::milliseconds commandBudget{1};
    std::chrono::milliseconds chipBudget{2};

    // Watchdogs, all on progress and not on wall time. `softResync`: one SPI request still in flight - the longest
    // legitimate one is a full frame, about a millisecond at the slowest sensible SCK. `commandQueueDeadline`: the
    // queue has work and the request it waits on has been in flight this long - in-flight time only, so a queue that
    // holds work while the application is away from poll() is no stall. `chainDeadline`: a receive or transmit chain
    // is open, has made no step and has nothing left in the queue. The queue's bound is the shorter one, and the
    // chain's stands aside while the chain's steps are queued, so a stalled queue is reported as that, not as the
    // chain it stalls.
    std::chrono::milliseconds softResync{5};
    std::chrono::milliseconds commandQueueDeadline{250};
    std::chrono::milliseconds chainDeadline{300};

    // How long TCR.TXREQ may stay set for one frame. The chip clears it when the frame is out or abandoned; on a
    // half-duplex 10 Mbit segment that includes the back-off of up to 16 attempts, whose worst case is the sum of
    // the largest back-off of each attempt, (1 + 3 + ... + 1023, then 1023 six more times) slot times of 51.2 us =
    // 366 ms, plus 16 frame times of 1.2 ms. A frame still pending after this is a transmitter that stopped.
    std::chrono::milliseconds transmitDeadline{500};

    // Between switching reception off for a read-address reset and switching it on again (vendor driver: 1 ms).
    std::chrono::milliseconds pointerRecoverySettle{1};
};

struct DefaultTraits {
    // Records one receive turn takes before the bus goes back to transmit, and frames one transmit turn sends before
    // it goes back to receive: sized so the two turns cost about the same, as in W5500Raw.
    static constexpr int receiveBatchFrames  = 8;
    static constexpr int transmitBatchFrames = 4;

    // Receive turns in a row in which the status says a record waits and none is found at the read address,
    // before the read address is taken for lost. The two can disagree for a turn; they cannot disagree for good.
    static constexpr int readyWithoutRecordLimit = 64;

    // Pause frames (IEEE 802.3x flow control) on a full-duplex link: the chip sends them when its receive memory
    // runs short and honours the partner's, and its PHY advertises them (Ch390Raw::initPhyWrite). Off: neither.
    static constexpr bool pauseFrames = true;

    static constexpr Timing timings{};
};

// ---------------------------------------------------------------------------
// The driver
// ---------------------------------------------------------------------------
template<typename Clock_,
         typename SPI,
         typename Cs,
         typename Config_,
         typename DriverTraits = DefaultTraits>
struct Ch390Raw
  : Kvasir::Net::LinkDriverBase<Ch390Raw<Clock_, SPI, Cs, Config_, DriverTraits>,
                                Kvasir::Net::NetStack<Clock_, Config_>> {
    // Startup: CS is driven here and configured in the application's pin list; a pin missing there is a build error
    // (kvasir/StartUp/Resources.hpp). The chip's reset pin is not used: see restart().
    using Claims = Kvasir::Io::PinClaims<Cs>;

    using Config     = Config_;
    using Clock      = Clock_;
    using time_point = typename Clock::time_point;
    using Stack      = Kvasir::Net::NetStack<Clock, Config>;
    using Traits     = Kvasir::Net::net_traits_of_t<Config>;

    static_assert(Kvasir::Net::validateMacIsAValue<Config>());

    // The receive window fits the 13 KiB receive ring (CH390 DS 8.3 - 8.5: 4 octets of header and 4 of check
    // sequence around each frame, Ch390Registers.hpp): what does not fit the chip drops unseen (NetTraits.hpp
    // tcpWindowFrames).
    static_assert(
      Kvasir::Net::tcpWindowFrames<Traits>()
        <= Kvasir::Net::ringFrames<Traits>(receiveRingBytes,
                                           receiveHeaderBytes + frameCheckBytes),
      Kvasir::Net::assertMessage(
        "The TCP receive window lets the peers have ",
        Kvasir::Net::tcpWindowFrames<Traits>(),
        " full frames under way, the CH390's receive ring holds ",
        Kvasir::Net::ringFrames<Traits>(receiveRingBytes,
                                        receiveHeaderBytes + frameCheckBytes),
        ": the chip would drop the rest. Share the ring (tcp.linkRxBytes = ring octets / "
        "octets of a full frame there * its payload), or count tcp.rxBytes in the smallest "
        "full segments (IPv6, with the timestamp option where that is on: tcpWindowFrames)."));

    static_assert(
      !requires { Config::tc6Link; },
      "Config::tc6Link is TC6-specific (LAN8650) - this driver ignores it");
    static_assert(
      requires { Config::spiCeiling; },
      "Config::spiCeiling: the SPI clock ceiling for the CH390 (no default: say what the board "
      "runs)");
    /// SPI mode 3: the chip takes mode 0 and mode 3 (DS 8.1, DS 9.4.1 Table 9-5). Mode 3 lets a master whose
    /// peripheral inserts idle clocks between the bytes of a mode 0 frame run them back to back.
    static constexpr auto busSetup = SPI::setup(Kvasir::Hal::ClockMode::mode3, Config::spiCeiling);

    static constexpr bool hasDhcp    = Stack::hasDhcp;
    static constexpr bool wantDhcpv6 = Stack::wantDhcpv6;

    static constexpr Timing timings                 = DriverTraits::timings;
    static constexpr int    receiveBatchFrames      = DriverTraits::receiveBatchFrames;
    static constexpr int    transmitBatchFrames     = DriverTraits::transmitBatchFrames;
    static constexpr int    readyWithoutRecordLimit = DriverTraits::readyWithoutRecordLimit;
    static constexpr bool   pauseFrames             = DriverTraits::pauseFrames;

    // Resets of the receive addresses in a row that the chip's write address does not show (rxRecoveryChecked),
    // before the chip is brought up anew. One frame is on the wire for at most 1.2 ms (1518 octets at 10 Mbit/s)
    // and a try is pointerRecoverySettle long: the third reset meets no frame that began before reception went off.
    static constexpr int receiveResetTries = 4;

    static_assert(std::ratio_less_equal_v<typename Clock::duration::period,
                                          std::micro>,
                  "the CH390 driver needs a clock with at least microsecond resolution");
    static_assert(timings.softResync < timings.commandQueueDeadline
                    && timings.commandQueueDeadline < timings.chainDeadline,
                  "the bounds nest: a request, then the queue, then the chain");
    static_assert(receiveBatchFrames >= 1 && transmitBatchFrames >= 1,
                  "a turn moves at least one frame");

    // ----- frame sizes -------------------------------------------------------
    static constexpr std::size_t ethernetHeaderBytes = 14;
    // An Ethernet frame without its check sequence: what the stack stages and what it is handed.
    static constexpr std::size_t maximumFrameBytes = 1514;
    static_assert(Traits::ipMtu + ethernetHeaderBytes <= maximumFrameBytes,
                  "the stack would stage frames longer than this link carries");
    // The chip discards received packets longer than this itself (RLENCR, DS 5.37), in units of 64 bytes: the
    // smallest limit that passes a full frame with its check sequence.
    static constexpr std::size_t receiveLimitUnits = 24;
    static constexpr std::size_t receiveLimitBytes
      = receiveLimitUnits * ReceiveLengthControl::unitBytes;
    static_assert(receiveLimitBytes >= maximumFrameBytes + frameCheckBytes);

    // ===================================================================
    // Command queue - one chip access at a time, drained under a time budget. Every buffer named by a queued step is
    // a driver member (or the staged packet), never a temporary: the step outlives the call that queued it.
    // ===================================================================
    struct Commands {
        // Ends the pass: the rest of the chain runs on the next poll().
        struct Yield {};

        // One CS frame: CS low, the request, CS high once it has ended. Every access to this chip is exactly one
        // such frame (DS 8.1), so select and deselect are not steps of their own.
        struct Transfer {
            std::span<std::byte const> command;
            std::span<std::byte const> transmit;
            std::span<std::byte>       receive;
        };

        struct CallSelf {
            void (Ch390Raw::*function)();
        };

        using Command = std::variant<Yield, Transfer, CallSelf>;
    };

    // SyncSignal explicitly: producer (the poll loop) and consumer are the same core's thread, as in W5500Raw.
    Kvasir::Atomic::Queue<typename Commands::Command,
                          64,
                          Kvasir::Atomic::OverflowPolicyAssert,
                          Kvasir::Atomic::SyncSignal>
                      commandQ;
    std::atomic<bool> commandInProgress{false};
    // The bus's answer to the request in flight, from its completion (an interrupt, or inside submit() for a short
    // one): only flags, the recovery runs in poll(). A reset of the bus by this driver bumps the generation, so the
    // `failed` callbacks the reset itself fires for what was queued are ignored.
    std::atomic<bool>          busFailed{false};
    std::atomic<std::uint32_t> busGeneration{0};
    // CS is low for the request in flight; processCommandQ() raises it when the request has ended.
    bool frameOpen_{false};

    struct BusDone {
        Ch390Raw*     self;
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

    // ----- the software stack (hardware-agnostic protocol layers) ----------
    Stack stack;

    // Expose host directly for application code that reads eth.host.ip etc.
    Kvasir::Net::HostContext<Traits>& host{stack.host};

    // The application API - openUdp, connectTcp, tcpListen, accept, the multicast joins - is LinkDriverBase's
    // (LinkDriver.hpp), the same on every driver.

    // `key`: the stack's 128-bit secret (NetStack's constructor; from the platform's entropy, EntropyPool.hpp).
    explicit Ch390Raw(Kvasir::Net::SecretKey key) : stack{key} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&Ch390Raw::stagePacket>(*this);
        stack.host.stagesInto(txStage);
    }

    // ----- outbound frame queue (zero copy: the pool packet the protocol code built is clocked into the chip as it
    // is and released once the chip has been told to send it) --------------
    Kvasir::Net::TxStagingRing<Traits> txStage{};

    bool stagePacket(Kvasir::Net::Packet<Traits>&& frame) {
        // Fault injection: drop the frame as if the wire ate it. Counted apart from a real staging drop: one is the
        // ring saying no under load, the other a test asking for a loss.
        if(faults().fire(Kvasir::Net::FaultKind::txDrop)) {
            ++txInjectedDrops;
            return true;   // report success: the loss must be invisible to us
        }
        if(txStage.push(std::move(frame))) { return true; }
        ++txStageDrops;
        return false;
    }

    // ----- scratch used by the step chains ---------------------------------
    // A register access is two bytes: the command, then the value written, or the command alone with the value read
    // into a member. Slot i owns bytes 2i and 2i+1; a chain function uses each slot once per batch of steps it
    // queues, and the steps queued by one function have all run before its continuation (the CallSelf behind them).
    static constexpr std::size_t              registerSlots = 32;
    std::array<std::byte, 2 * registerSlots>  registerScratch{};
    static constexpr std::array<std::byte, 1> memoryReadCommand{readCommand(Register::memoryRead)};
    static constexpr std::array<std::byte, 1> memoryWriteCommand{
      writeCommand(Register::memoryWrite)};

    void queueWrite(std::size_t slot,
                    Register    reg,
                    std::byte   value) {
        registerScratch[2 * slot]     = writeCommand(reg);
        registerScratch[2 * slot + 1] = value;
        commandQ.push(typename Commands::Transfer{
          {},
          std::span<std::byte const>{registerScratch}.subspan(2 * slot, 2),
          {}});
    }

    void queueRead(std::size_t slot,
                   Register    reg,
                   std::byte&  into) {
        registerScratch[2 * slot] = readCommand(reg);
        commandQ.push(typename Commands::Transfer{
          std::span<std::byte const>{registerScratch}
           .subspan(2 * slot, 1),
          {},
          std::span<std::byte>{&into, 1}
        });
    }

    void then(void (Ch390Raw::*next)()) { commandQ.push(typename Commands::CallSelf{next}); }

    // A pause inside a chain: nothing on the bus until `duration` has passed, then `next`. One at a time (the chains
    // are exclusive); poll() runs it.
    bool       waiting_{false};
    time_point waitUntil_{};
    void (Ch390Raw::*afterWait_)(){nullptr};

    template<typename Duration>
    void waitThen(Duration duration,
                  void (Ch390Raw::*next)()) {
        waiting_   = true;
        waitUntil_ = Clock::now() + duration;
        afterWait_ = next;
    }

    // ----- state -------------------------------------------------------------
    enum class HardwareState {
        reset,    // not talking to the chip: waiting for `resetHoldoff`, then bring-up starts
        active,   // bring-up running, or (ready_) running
    };

    HardwareState hw{HardwareState::reset};
    bool          started_{false};
    bool          ready_{false};
    time_point    resetHoldoff{};
    time_point    slowServiceAt{};
    time_point    statusAt{};
    // When the request in flight went to the bus. Read only while `commandInProgress` says one is in flight: the
    // soft resync and the queue watchdog count that time and nothing else (poll()).
    time_point inFlightSince{};
    // The master's count of the ends its looks found (SPI::pollCompletion(), a master with no completion interrupt)
    // as poll() last saw it.
    std::uint32_t endsSeen{0};
    // When the last request went to the bus, never moved after (inFlightSince is, for a data part a look put on the
    // bus): what a read brought back is from no earlier. A continuation judges the read in front of it by this.
    time_point requestSentAt{};

    // bring-up
    std::array<std::byte, 8> identity_{};
    std::byte                resetRead_{};
    time_point               resetReadDeadline_{};
    std::size_t              configIndex_{0};
    std::size_t              phyWriteIndex_{0};
    // The end of the link wait; not set: no wait running. Cleared where each bring-up begins: one started over in
    // the middle of a wait has a PHY starting from nothing, and gets the whole patience again.
    Kvasir::Net::Instant<Clock> linkDeadline_{};
    std::uint32_t               identityMisses_{0};
    std::byte                   linkStatus_{};
    std::byte                   linkControl_{};

    // The longest poll() sends without a look at the chip's receive memory, from the start of one receive turn to the
    // next: a source that puts a frame back for every one that left keeps something staged for ever, and the memory
    // fills with the peer's answers unread. Well inside what those are waited for - a neighbour is asked three times a
    // second apart (RFC 4861 section 10, RETRANS_TIMER, MAX_UNICAST_SOLICIT), a TCP segment is sent again after a
    // second (RFC 6298 (2.4)) -, and rare enough to cost little: one that finds nothing is a read of the status. Such a
    // turn reads all the memory held when it began: at receiveBatchFrames records a turn a peer that sends more than
    // 400 a second would fill it all the same, and the answers waited for would be dropped with the rest. Not
    // `statusPoll`: that is how often the status turn looks at the link and the chip's counters as well.
    static constexpr auto rxTurnInterval = std::chrono::milliseconds{20};

    // receive
    bool                                      rxBusy{false};
    bool                                      rxGotFrame{false};
    time_point                                rxStarted{};
    time_point                                rxTurnAt_{};
    bool                                      rxTurnWasDue_{false};
    std::size_t                               rxTurnLeft_{0};   // octets: unreadOctets()
    int                                       rxBatchCount{0};
    std::byte                                 statusByte_{};
    std::byte                                 alignByte_{};
    std::byte                                 overflowCount_{};
    bool                                      housekeepingRead_{false};
    std::array<std::byte, 2>                  peek_{};
    std::array<std::byte, receiveHeaderBytes> header_{};
    std::size_t                               rxRecordLength_{0};
    bool                                      rxDropRecord_{false};
    Kvasir::Net::Packet<Traits>               rxPkt{};
    // Where a record that is not a frame for the stack goes, and where a frame goes when the pool is dry. Sized for
    // the longest packet the chip keeps (RLENCR); whether its count includes the check sequence the datasheet does
    // not say, so there is room for both readings.
    std::array<std::byte, receiveLimitBytes + 2 * frameCheckBytes> rxScratch{};
    // The chip's read address at the start of the record being read: it counts up by itself with every byte read
    // (DS 8.3), so a request that fails part way leaves it inside the record - and writing this back puts it at the
    // record's start again (MRRL/MRRH are writable, DS 5.45), which makes a receive chain restartable.
    std::uint16_t rxRecordStart_{receiveRingBegin};
    bool          rxPointerDirty_{false};
    // A read-address reset is under way (reception is switched off for it): if a bus fault cuts it short it starts
    // again from the top, so reception is never left off.
    bool rxRecoveryPending_{false};
    // Resets of the receive addresses issued in this recovery that did not take - see receiveResetTries.
    int rxResetTries_{0};
    // The chip reported an overflow and the ring has not been read empty since: if it stops parsing before that, the
    // overflow left it so (pointerLost).
    bool rxOverflowUnread_{false};
    bool rxOverflowSeen_{false};
    // Turns in a row that found no record although the status said one waits - see readyWithoutRecordLimit.
    int rxReadyWithoutRecord_{0};
    // The housekeeping turn's check of the status bit against the chip's own write address (rxHaveStatus): the
    // address as read (RWPAL, RWPAH), whether the last housekeeping turn found it away from the read address with
    // the bit clear and where, and whether this turn looks at the ring on that evidence.
    std::array<std::byte, 2> writeAddress_{};
    // The chip's read and write address when the ring stopped parsing, for the report (pointerLost).
    std::array<std::byte, 4> lostAt_{};
    bool                     rxBehindSeen_{false};
    std::uint16_t            rxBehindAt_{0};
    bool                     rxLookAnyway_{false};
    // What made the driver give the read address up, for the report (pointerLost), and whether that is still to
    // be counted: what only the status said is counted once the chip's two addresses are read.
    std::string_view rxLostBecause_{};
    bool             rxLostUncounted_{false};

    // transmit
    bool        txBusy{false};
    time_point  txStarted{};
    time_point  txWaitStarted{};
    int         txChainFrames{0};
    std::size_t txLength_{0};
    std::byte   txControl_{};
    // The chip's transmit write address is somewhere inside an abandoned frame: reset before the next write.
    bool txPointerDirty_{false};
    // Where the chip's write address (MWRL/MWRH, DS 5.48) stands by this driver's account: the transmit addresses'
    // reset puts it at 0 (DS 5.40), every frame written moves it on by the frame's length, wrapping at the end of the
    // transmit memory (IMR.PAR, DS 8.3). The chip sends each frame from where the one before it ended, by its own
    // account, which the host cannot read; the two agree for as long as every byte written lands. The housekeeping
    // turn reads the write address back (txAddressRead_) and compares (rxHaveStatus).
    std::uint16_t            txWriteAt_{0};
    std::array<std::byte, 2> txAddressRead_{};
    bool                     txAddressChecked_{false};

    // PHY watch (watchPhy): off while the interval is zero.
    std::chrono::milliseconds phyWatchEvery_{0};
    time_point                phyWatchAt_{};
    std::size_t               phyIndex_{0};
    int                       phyBusyReads_{0};
    std::byte                 phyControlRead_{};
    std::array<std::byte, 2>  phyData_{};

    // ----- counters ----------------------------------------------------------
    std::uint32_t txTimeouts{0};
    std::uint32_t txAddressResets{
      0};   // the transmit write address was not where the frames put it
    std::uint32_t rxPointerResets{0};
    std::uint32_t rxResetRepeats{0};   // an address reset that did not take, issued again
    std::uint32_t rxOverflows{0};
    std::uint32_t rxOverflowFrames{
      0};   // the chip's own count of frames it had no receive memory for
    std::uint32_t rxErrors{0};
    std::uint32_t rxReadyMisses{0};
    std::uint32_t rxReadyStale{0};      // the status promised a record over an empty ring
    std::uint32_t txStageDrops{0};      // the staging ring had no room: the stack sees backpressure
    std::uint32_t txInjectedDrops{0};   // dropped because a test asked for it
    std::uint32_t linkTimeouts{0};
    std::uint32_t cmdQStalls{0};
    std::uint32_t spiOverruns{
      0};                         // SPI requests the bus failed (overrun, lost completion, refused)
    std::uint32_t spiWedges{0};   // resyncs: a failed request, or one in flight past softResync
    std::uint32_t chainStalls{0};
    std::uint32_t spiAlignErrors{0};
    // Calls of processCommandQ that ended on its budget, the chain not over (a step queued, or its last request still
    // in flight): it goes on in the next pass, after the application's turn - the drivers' regime the device model
    // predicts (`chain_cuts`).
    std::uint32_t chainCuts{0};
    // Frames the staging ring held at a restart (a link loss restarts the chip too): push() had taken each, so the
    // stack counted it sent, and only this says it never reached the wire.
    std::uint32_t txStageLost{0};

    // Out of line: restart() is inlined into poll() and the receive path, which run from RAM.
    [[NET_COLD]] void dropStaged() { txStageLost += static_cast<std::uint32_t>(txStage.clear()); }

    // The field table is what lets an application walk these by name - one report path for every driver, and one
    // that cannot fall behind the struct. See net/CounterFields.hpp.
    struct Health {
        std::uint32_t txTimeouts{};
        std::uint32_t txAddressResets{};
        std::uint32_t rxPointerResets{};
        std::uint32_t rxResetRepeats{};
        std::uint32_t rxOverflows{};
        std::uint32_t rxOverflowFrames{};
        std::uint32_t rxErrors{};
        std::uint32_t rxReadyMisses{};
        std::uint32_t rxReadyStale{};
        std::uint32_t stageDrops{};
        std::uint32_t injectedDrops{};
        std::uint32_t linkTimeouts{};
        std::uint32_t cmdQStalls{};
        std::uint32_t spiOverruns{};
        std::uint32_t spiWedges{};
        std::uint32_t chainStalls{};
        std::uint32_t spiAlignErrors{};
        std::uint32_t stageLost{};
        std::uint32_t chainCuts{};

        static constexpr auto fields() {
            using F = Kvasir::Net::CounterField<Health>;
            return std::array{
              F{       "tx_timeouts",
                &Health::txTimeouts,
                "transmit request never cleared; chip re-initialised"                                          },
              F{ "tx_address_resets",
                &Health::txAddressResets,
                "transmit write address astray; addresses reset"                                               },
              F{ "rx_pointer_resets",
                &Health::rxPointerResets,
                "receive ring unparseable; read address reset"                                                 },
              F{  "rx_reset_repeats",
                &Health::rxResetRepeats,
                "address reset met an arriving frame; issued again"                                            },
              F{      "rx_overflows",  &Health::rxOverflows,        "chip reported its receive ring overflowed"},
              F{"rx_overflow_frames",
                &Health::rxOverflowFrames,
                "frames the chip dropped, ring full (a floor)"                                                 },
              F{         "rx_errors",     &Health::rxErrors, "record with an error status or oversize; dropped"},
              F{   "rx_ready_misses",
                &Health::rxReadyMisses,
                "a record waited while the status said none"                                                   },
              F{    "rx_ready_stale",
                &Health::rxReadyStale,
                "status promised a record, ring empty; addresses reset"                                        },
              F{       "stage_drops",   &Health::stageDrops,             "outbound frame dropped, staging full"},
              F{    "injected_drops",
                &Health::injectedDrops,
                "outbound frame dropped by fault injection"                                                    },
              F{     "link_timeouts", &Health::linkTimeouts,                   "link never came up; chip reset"},
              F{      "cmd_q_stalls",   &Health::cmdQStalls,               "SPI command queue stopped retiring"},
              F{      "spi_overruns",
                &Health::spiOverruns,
                "SPI request failed (overrun, lost, refused)"                                                  },
              F{        "spi_wedges",    &Health::spiWedges,      "bus reset and chain resynced, no chip reset"},
              F{      "chain_stalls",
                &Health::chainStalls,
                "a receive/transmit chain stopped progressing"                                                 },
              F{  "spi_align_errors",
                &Health::spiAlignErrors,
                "chip counted SPI frames that ended inside a byte"                                             },
              F{        "stage_lost",
                &Health::stageLost,
                "staged frames dropped at a restart (or link loss)"                                            },
              F{        "chain_cuts",
                &Health::chainCuts,
                "a chain cut at the queue's 1 ms, resumed next pass"                                           }
            };
        }
    };

    // Fault injection state (compiled out unless Traits::faultInjection).
    [[nodiscard]] Kvasir::Net::FaultInjectorT<Traits::faultInjection>& faults() {
        return Kvasir::Net::FaultInjectorT<Traits::faultInjection>::instance();
    }

    [[nodiscard]] Health health() const {
        return Health{txTimeouts,
                      txAddressResets,
                      rxPointerResets,
                      rxResetRepeats,
                      rxOverflows,
                      rxOverflowFrames,
                      rxErrors,
                      rxReadyMisses,
                      rxReadyStale,
                      txStageDrops,
                      txInjectedDrops,
                      linkTimeouts,
                      cmdQStalls,
                      spiOverruns,
                      spiWedges,
                      chainStalls,
                      spiAlignErrors,
                      txStageLost,
                      chainCuts};
    }

    // "Healthy" means no event that forced the chip to be re-initialised or its receive ring to be thrown away -
    // malfunction, not weather. Excluded, as bounded recoveries and backpressure working as designed: a failed bus
    // request and its resync, a staging ring saying no, a record the chip itself marked bad, an overflow under a
    // flood, a chain cut at the queue's budget, and the two bus-quality counters.
    [[nodiscard]] bool healthy() const {
        return txTimeouts == 0 && txAddressResets == 0 && rxPointerResets == 0 && linkTimeouts == 0
            && cmdQStalls == 0 && chainStalls == 0;
    }

    [[nodiscard]] bool ready() const { return ready_; }

    // Where the driver is with the chip NOW, as a Kvasir::Link: answering while ready(), starting while it brings the
    // chip up, waits for the link or re-initialises. Never built from the life-long counters healthy() reads. Absent
    // is not reported: the driver keeps trying, a check's maxInterval is the budget for "not ready for too long".
    [[nodiscard]] Kvasir::Link link() const {
        return ready_ ? Kvasir::Link::answering : Kvasir::Link::starting;
    }

    // ----- PHY watch: the internal PHY's registers, read while the link is up -----------------------------------
    // A diagnostic: every `every` while ready(), one turn reads the PHY registers below and keeps them, and counts
    // the readings of the undocumented 10h whose bit 9 is 0 (what the vendor driver takes for a dead 100 Mbit/s
    // link) and the longest run of them. Off by default: it costs eight bus requests per register.
    static constexpr std::array    watchedPhyRegisters{PhyRegister::control,
                                                       PhyRegister::status,
                                                       PhyRegister::partnerAbility,
                                                       PhyRegister::vendorLinkStatus};
    static constexpr std::uint16_t vendorLinkValid = 0x0200;   // 10h bit 9 (vendor driver)
    // EPCR.ERRE readings before an access is given up (counted in accessTimeouts).
    static constexpr int phyBusyReadLimit = 64;

    struct PhyWatch {
        std::array<std::uint16_t, watchedPhyRegisters.size()>
                      values{};   // the last reading, in that order
        std::uint32_t samples{};
        std::uint32_t linkValidLow{};   // samples with 10h bit 9 = 0
        std::uint32_t lowRun{};         // ... in a row, now
        std::uint32_t longestLowRun{};
        std::uint32_t accessTimeouts{};   // EPCR.ERRE never cleared
    };

    PhyWatch phyWatch{};

    /// Reads the PHY registers every `every` while the link is up; zero switches it off. The counts start over.
    void watchPhy(std::chrono::milliseconds every) {
        phyWatchEvery_ = every;
        phyWatchAt_    = Clock::now();
        phyWatch       = PhyWatch{};
    }

    [[nodiscard]] std::chrono::milliseconds phyWatchInterval() const { return phyWatchEvery_; }

    // =======================================================================
    // Stopping and starting over
    // =======================================================================
    // Everything the driver was doing with the chip, dropped: the bus idle, the queue empty, CS high, no chain open,
    // no wait pending. The bus is reclaimed BEFORE the queue is forgotten: clearing the queue with a request still in
    // flight would let its completion fire into a driver that has moved on.
    void abandon() {
        resetBus();
        commandQ.clear();
        apply(set(Cs{}));
        frameOpen_ = false;
        waiting_   = false;
        rxBusy     = false;
        txBusy     = false;
        rxPkt.reset();
    }

    // Bring-up from the top, not before `notBefore`. The chip is reset through its register (NCR.RST): the reset pin
    // is not driven by this driver, so a board ties it high (or leaves it to its pull-up, DS 4). What that cannot
    // recover is a chip that no longer answers on SPI at all; that stays visible as link() == starting and the
    // "no chip answers" line.
    void restart(time_point notBefore) {
        abandon();
        ready_ = false;
        dropStaged();
        hw           = HardwareState::reset;
        resetHoldoff = notBefore;
    }

    // The running chip's recovery from a bus fault (a failed request, or one in flight past softResync): the bus
    // reset, the chain dropped, the chip left as it is. What the dropped chain left half done in the chip is put
    // right by the next chain of its kind: the read address goes back to the start of the record (rxPointerDirty_),
    // the transmit write address is reset (txPointerDirty_) and the staged frame, never popped, is written again.
    void resync() {
        ++spiWedges;
        bool const receiving    = rxBusy;
        bool const transmitting = txBusy;
        abandon();
        if(receiving) { rxPointerDirty_ = true; }
        if(transmitting) { txPointerDirty_ = true; }
    }

    // =======================================================================
    // Bring-up (a chain of continuations)
    // =======================================================================
    void beginBringUp() {
        abandon();
        hw                    = HardwareState::active;
        rxPointerDirty_       = false;
        txPointerDirty_       = false;
        txWriteAt_            = 0;   // the configuration resets the transmit addresses
        rxRecoveryPending_    = false;
        rxLostUncounted_      = false;
        rxOverflowUnread_     = false;
        rxOverflowSeen_       = false;
        rxReadyWithoutRecord_ = 0;
        rxBehindSeen_         = false;
        rxRecordStart_        = receiveRingBegin;
        linkDeadline_.clear();
        // Software reset (DS 5.1). Everything below is written after it, so nothing of an earlier life survives.
        queueWrite(0, Register::networkControl, NetworkControl::softwareReset);
        then(&Ch390Raw::initResetWritten);
    }

    void initResetWritten() {
        resetReadDeadline_ = Clock::now() + timings.resetDeadline;
        waitThen(timings.resetSettle, &Ch390Raw::initReadReset);
    }

    void initReadReset() {
        queueRead(0, Register::networkControl, resetRead_);
        then(&Ch390Raw::initCheckReset);
    }

    void initCheckReset() {
        if((resetRead_ & NetworkControl::softwareReset) == std::byte{0}) {
            initReadIdentity();
        } else if(Clock::now() < resetReadDeadline_) {
            waitThen(timings.resetSettle, &Ch390Raw::initReadReset);
        } else {
            // The bit never read back as cleared: what answers is not this chip (an open bus reads all ones).
            identity_.fill(resetRead_);
            initNoChip();
        }
    }

    void initReadIdentity() {
        queueRead(0, Register::vendorIdLow, identity_[0]);
        queueRead(1, Register::vendorIdHigh, identity_[1]);
        queueRead(2, Register::productIdLow, identity_[2]);
        queueRead(3, Register::productIdHigh, identity_[3]);
        queueRead(4, Register::chipRevision, identity_[4]);
        then(&Ch390Raw::initCheckIdentity);
    }

    [[nodiscard]] static constexpr std::uint16_t wordOf(std::byte low,
                                                        std::byte high) {
        return static_cast<std::uint16_t>(std::to_integer<unsigned>(low)
                                          | (std::to_integer<unsigned>(high) << 8U));
    }

    void initCheckIdentity() {
        if(wordOf(identity_[0], identity_[1]) == vendorId
           && wordOf(identity_[2], identity_[3]) == productId)
        {
            if(identityMisses_ != 0) {
                UC_LOG_I("ch390: the chip answers after {} tries", identityMisses_);
                identityMisses_ = 0;
            }
            UC_LOG_D("ch390: id {:#06x} {:#06x} rev {:#04x}",
                     wordOf(identity_[0], identity_[1]),
                     wordOf(identity_[2], identity_[3]),
                     identity_[4]);
            initPowerPhy();
        } else {
            initNoChip();
        }
    }

    // No CH390 on the bus, or not powered. Said once, at warn; the retries back off.
    void initNoChip() {
        ++identityMisses_;
        if(identityMisses_ == 1) {
            UC_LOG_W(
              "ch390: no chip answers (id {:#06x} {:#06x}, wants {:#06x} {:#06x}) - retrying, at "
              "most every {}",
              wordOf(identity_[0], identity_[1]),
              wordOf(identity_[2], identity_[3]),
              vendorId,
              productId,
              timings.maximumRetryBackoff);
        }
        auto const now = Clock::now();
        restart(now + retryBackoff(identityMisses_));
    }

    // The first backoff after the first miss, doubling, at most the maximum.
    [[nodiscard]] static constexpr std::chrono::milliseconds retryBackoff(std::uint32_t misses) {
        auto const shift = std::min<std::uint32_t>(misses - 1, 7);
        return std::min(timings.firstRetryBackoff * (1U << shift), timings.maximumRetryBackoff);
    }

    static_assert(timings.firstRetryBackoff * (1U << 7) >= timings.maximumRetryBackoff,
                  "the doubling reaches the cap");

    // The PHY is powered down after a reset (GPR.PHYPD = 1, DS 5.19): without this write the link never comes.
    void initPowerPhy() {
        queueWrite(0, Register::generalPurpose, std::byte{0});
        then(&Ch390Raw::initPhyPowered);
    }

    void initPhyPowered() {
        configIndex_   = 0;
        phyWriteIndex_ = 0;
        waitThen(timings.phyPowerSettle,
                 pauseFrames ? &Ch390Raw::initPhyWrite : &Ch390Raw::initConfigure);
    }

    // The PHY's part of flow control: pause advertised (ANAR bit 10, CH182DS1 5.5) beside every mode of its reset
    // value, then BMCR's reset value with the negotiation restarted (bit 9, CH182DS1 5.1), so the partner learns it -
    // the PHY may have begun negotiating with its defaults when it was switched on. Written on every bring-up, after
    // the PHY is switched on: the datasheets do not say what a reset of the chip or a power-down keeps of the PHY's.
    // A partner without auto-negotiation is parallel-detected as half duplex (CH182DS1 6.3), where the chip sends
    // no pause frames (DS 5.11, TXPEN).
    struct PhyWrite {
        PhyRegister   reg;
        std::uint16_t value;
    };

    static constexpr PhyWrite   advertisePause{.reg   = PhyRegister::advertisement,
                                               .value = PhyAdvertisement::defaults
                                                      | PhyAdvertisement::pause};
    static constexpr PhyWrite   restartNegotiation{.reg   = PhyRegister::control,
                                                   .value = PhyBasicControl::defaults
                                                          | PhyBasicControl::restartNegotiation};
    static constexpr std::array phyConfiguration{advertisePause, restartNegotiation};

    // One PHY register write: the register number with the PHY's address into EPAR (DS 5.13), the value into
    // EPDRL/EPDRH (DS 5.14), EPOS and ERPRW into EPCR, EPCR read until ERRE is 0 (DS 5.12), EPCR cleared (vendor
    // driver, CH390EVT CH390.c ch390_write_phy).
    void initPhyWrite() {
        auto const& write = phyConfiguration[phyWriteIndex_];
        phyBusyReads_     = 0;
        queueWrite(0,
                   Register::phyAddress,
                   PhyAddress::internalPhy
                     | (static_cast<std::byte>(write.reg) & PhyAddress::registerNumber));
        queueWrite(1, Register::phyDataLow, static_cast<std::byte>(write.value & 0xFFU));
        queueWrite(2, Register::phyDataHigh, static_cast<std::byte>(write.value >> 8U));
        queueWrite(3, Register::phyControl, PhyControl::selectPhy | PhyControl::write);
        queueRead(4, Register::phyControl, phyControlRead_);
        then(&Ch390Raw::initPhyWriteDone);
    }

    void initPhyWriteDone() {
        if((phyControlRead_ & PhyControl::busy) != std::byte{0}) {
            if(++phyBusyReads_ < phyBusyReadLimit) {
                queueRead(0, Register::phyControl, phyControlRead_);
                then(&Ch390Raw::initPhyWriteDone);
                return;
            }
            initPhyWriteGivenUp();
        }
        queueWrite(0, Register::phyControl, std::byte{0});
        then(++phyWriteIndex_ < phyConfiguration.size() ? &Ch390Raw::initPhyWrite
                                                        : &Ch390Raw::initConfigure);
    }

    // An access that never ends: counted with the watch's, and bring-up goes on - the link comes with what the PHY
    // has, without pause frames from the partner; the next bring-up writes it again.
    void initPhyWriteGivenUp() {
        ++phyWatch.accessTimeouts;
        UC_LOG_W(
          "ch390: PHY register {:#04x} not written, EPCR busy {} reads - going on without it",
          std::to_underlying(phyConfiguration[phyWriteIndex_].reg),
          phyBusyReadLimit);
    }

    // What reception runs with (DS 5.6): frames with a bad check sequence are discarded by the chip, every multicast
    // frame passes - the stack filters groups itself, and the chip's hash filter is not used because the datasheet
    // does not define its hash - and unicast is matched against PAR.
    static constexpr std::byte receiveConfiguration
      = ReceiveControl::discardCrcError | ReceiveControl::allMulticast | ReceiveControl::enable;

    struct RegisterWrite {
        Register  reg;
        std::byte value;
    };

    // The configuration, in the order it is written. One register per SPI frame, as every access is.
    static constexpr auto configuration = [] {
        std::array<RegisterWrite, 29> table{};
        std::size_t                   count = 0;
        auto const                    add
          = [&](Register reg, std::byte value) { table[count++] = RegisterWrite{reg, value}; };
        // Normal operation: no loopback, no wake-up (DS 5.1, 5.15).
        add(Register::networkControl, std::byte{0});
        add(Register::wakeUpControl, std::byte{0});
        // The chip pads short frames and appends the check sequence (DS 5.3).
        add(Register::transmitControl, std::byte{0});
        // No checksum generation or checking in the chip: the stack does its own (DS 5.28, 5.29).
        add(Register::transmitChecksumControl, std::byte{0});
        add(Register::receiveChecksumControl, std::byte{0});
        // Flow control (DS 5.10, 5.11): pause frames at the thresholds, honoured from the partner, on a full-duplex
        // link (TXPEN, FLCE; the PHY advertises them, initPhyWrite). No back pressure (BKPA, BKPM: half duplex).
        add(Register::flowControlThreshold, FlowControlThreshold::pauseBelow4KiBResumeAbove8KiB);
        add(Register::flowControl,
            pauseFrames ? FlowControl::transmitPauses | FlowControl::enable : std::byte{0});
        // Longer packets than a full frame are discarded by the chip (DS 5.37).
        add(Register::receiveLengthControl,
            ReceiveLengthControl::enable | static_cast<std::byte>(receiveLimitUnits));
        // The station address (DS 5.16): unicast frames are matched against it.
        for(std::uint8_t i = 0; i < 6; ++i) {
            add(offsetOf(Register::physicalAddress, i), Config::mac.octets[i]);
        }
        // The multicast hash table (DS 5.17): empty except its last bit, which admits broadcast while BCASTCR
        // leaves broadcast to it (DS 5.38).
        for(std::uint8_t i = 0; i < 7; ++i) {
            add(offsetOf(Register::multicastHash, i), std::byte{0});
        }
        add(offsetOf(Register::multicastHash, 7), std::byte{0x80});
        add(Register::broadcastControl, std::byte{0});
        // Both memory areas from their start (DS 5.40), the status bits and the bus error counter cleared
        // (DS 5.2, 5.50; ALNCR clears on any write, DS 5.34).
        add(Register::memoryPointerControl,
            MemoryPointerControl::resetReceive | MemoryPointerControl::resetTransmit);
        add(Register::networkStatus,
            NetworkStatus::wakeEvent | NetworkStatus::transmitBEnd | NetworkStatus::transmitAEnd);
        add(Register::interruptStatus, Interrupt::allStatus);
        add(Register::spiAlignErrorCounter, std::byte{0});
        // The memory addresses wrap inside their areas (PAR, DS 5.51). The interrupt pin is not wired; the status
        // enables are set all the same, so the status bits latch whatever the chip makes of its mask.
        add(Register::interruptMask, Interrupt::pointerAutoReturn | Interrupt::allStatus);
        // Reception on, last.
        add(Register::receiveControl, receiveConfiguration);
        return table;
    }();

    static_assert(configuration.back().reg == Register::receiveControl,
                  "the table is filled to its end, and reception is switched on last");

    void initConfigure() {
        static constexpr std::size_t batch = 16;
        std::size_t                  slot  = 0;
        while(configIndex_ < configuration.size() && slot < batch) {
            auto const& write = configuration[configIndex_++];
            queueWrite(slot++, write.reg, write.value);
        }
        then(configIndex_ < configuration.size() ? &Ch390Raw::initConfigure
                                                 : &Ch390Raw::initReadLink);
    }

    void initReadLink() {
        if(!linkDeadline_.set()) { linkDeadline_ = Clock::now() + timings.linkPatience; }
        queueRead(0, Register::networkStatus, linkStatus_);
        queueRead(1, Register::networkControl, linkControl_);
        then(&Ch390Raw::initCheckLink);
    }

    void initCheckLink() {
        if((linkStatus_ & NetworkStatus::linkUp) != std::byte{0}) {
            // Speed and duplex of the internal PHY (DS 5.2, 5.1). A HALF-duplex link is the one worth seeing: it
            // collides whenever both directions are busy at once.
            UC_LOG_D("ch390: link up, {} Mbit {} duplex",
                     (linkStatus_ & NetworkStatus::speed10) != std::byte{0} ? 10 : 100,
                     (linkControl_ & NetworkControl::fullDuplex) != std::byte{0} ? "full" : "HALF");
            linkDeadline_.clear();
            applyIpConfig();
            statusAt  = Clock::now() + timings.statusPoll;
            rxTurnAt_ = Clock::now() + rxTurnInterval;
            ready_    = true;
            // A configured address is announced, and the groups joined before the link came (back) again: a snooping
            // switch has forgotten them.
            stack.onLinkUp(Clock::now());
        } else if(!linkDeadline_.reached(Clock::now())) {
            waitThen(timings.linkWaitPoll, &Ch390Raw::initReadLink);
        } else {
            // Past the patience, stop believing the register and reset the chip. If the cable really is out this
            // costs a reset every few seconds and the log says so - against a device that looks alive and has a
            // chip whose PHY went back into power-down.
            ++linkTimeouts;
            UC_LOG_W("ch390: no link after {} (NSR {:#04x}) - reset",
                     timings.linkPatience,
                     linkStatus_);
            linkDeadline_.clear();
            auto const now = Clock::now();
            restart(now);
        }
    }

    void applyIpConfig() {
        host.mac = Config::mac;
        if constexpr(!hasDhcp) {
            host.ip      = Config::ipConfig.ownIp;
            host.gateway = Config::ipConfig.gateway;
            host.subnet  = Config::ipConfig.subnetMask;
        }
        // IPv6: form the link-local address from the MAC; SLAAC handles the rest.
    }

    // =======================================================================
    // Receive
    // =======================================================================
    // One turn: the status, then up to receiveBatchFrames records. `housekeeping` adds the bus error counter and
    // the chip's write address, which is what the status bit is checked against (rxHaveStatus).
    [[NET_HOT]] void pumpRx(bool housekeeping) {
        rxBusy        = true;
        rxStarted     = Clock::now();
        rxTurnWasDue_ = rxStarted >= rxTurnAt_;
        rxTurnLeft_   = 0;
        // The interval to the next turn counts from where a batch begins (HostContext::countsAsTurn).
        if(host.countsAsTurn(rxTurnWasDue_)) { rxTurnAt_ = rxStarted + rxTurnInterval; }
        rxBatchCount = 0;
        if(rxRecoveryPending_) {
            startPointerRecovery();
            return;
        }
        std::size_t slot = 0;
        if(rxPointerDirty_) {
            queueWrite(slot++,
                       Register::memoryReadAddressLow,
                       static_cast<std::byte>(rxRecordStart_ & 0xFFU));
            queueWrite(slot++,
                       Register::memoryReadAddressHigh,
                       static_cast<std::byte>(rxRecordStart_ >> 8U));
            rxPointerDirty_ = false;
        }
        queueRead(slot++, Register::networkStatus, statusByte_);
        housekeepingRead_ = housekeeping;
        if(housekeeping) {
            statusAt = rxStarted + timings.statusPoll;
            queueRead(slot++, Register::spiAlignErrorCounter, alignByte_);
            queueRead(slot++, Register::receiveOverflowCounter, overflowCount_);
        }
        if(housekeeping || rxTurnWasDue_) {
            queueRead(slot++, Register::receiveWritePointerLow, writeAddress_[0]);
            queueRead(slot++, Register::receiveWritePointerHigh, writeAddress_[1]);
        }
        if(housekeeping) {
            // No transmit turn is open during this one, so the write address stands still while it is read. Not
            // while a reset of it is already due: the driver's account is then no account.
            txAddressChecked_ = !txPointerDirty_;
            if(txAddressChecked_) {
                queueRead(slot++, Register::memoryWriteAddressLow, txAddressRead_[0]);
                queueRead(slot++, Register::memoryWriteAddressHigh, txAddressRead_[1]);
            }
        }
        then(&Ch390Raw::rxHaveStatus);
    }

    [[NET_HOT]] void rxHaveStatus() {
        if((statusByte_ & NetworkStatus::linkUp) == std::byte{0}) {
            // A link that comes back may be a different network: the stack drops its addresses, connections and
            // neighbour caches (NetStack::onLinkLost), and the chip goes through bring-up, which waits for the link.
            UC_LOG_D("ch390: link down, re-init");
            auto const now = Clock::now();
            restart(now);
            stack.onLinkLost(now);
            return;
        }
        bool const overflow = (statusByte_ & NetworkStatus::receiveOverflow) != std::byte{0};
        if(overflow && !rxOverflowSeen_) {
            ++rxOverflows;
            rxOverflowUnread_ = true;
        }
        rxOverflowSeen_ = overflow;

        if(housekeepingRead_ && overflowCount_ != std::byte{0}) {
            // Frames the chip dropped because its receive memory was full, by its own count (ROCR, DS 5.8), which
            // the read clears. The datasheet describes seven bits that go up once per two frames and a run-over
            // flag; a CH390D counts dropped frames one by one in all eight bits and wraps. Against bursts of
            // known size it read 106 of 124 frames lost, 218 of 257, 113 of 179 - and 219 of 1814, wrapped. So it
            // is added as it reads and is a floor, not the loss. The overflow bit of the status above is a state,
            // sampled once a turn: the burst that lost 124 frames never showed there.
            rxOverflowFrames += std::to_integer<std::uint32_t>(overflowCount_);
        }
        if(housekeepingRead_ && alignByte_ != std::byte{0}) {
            // SPI frames that ended inside a byte (DS 5.34): the chip saw a clock edge too many or too few. Slot 8:
            // the peek below reuses the low slots while this write is still queued.
            spiAlignErrors += std::to_integer<std::uint32_t>(alignByte_);
            queueWrite(8, Register::spiAlignErrorCounter, std::byte{0});
        }
        if(housekeepingRead_ && txAddressChecked_) { checkTransmitAddress(); }
        bool const saysReady = (statusByte_ & NetworkStatus::receiveReady) != std::byte{0};
        // The ring is only looked at when the chip says a record is in it. A reset of the receive addresses leaves
        // the memory as it was and writes no "empty" byte at the ring's start (seen on the part; the datasheet is
        // silent), so the byte under the read address is then an old record's marker or the middle of an old
        // frame: looking without being told delivers frames a second time, or resets the address again and again
        // on a quiet link.
        //
        // What the idle pass relies on, the status bit, is checked against the chip's own write address instead
        // (RWPA, DS 5.21): with nothing waiting it stands where the read address stands. Away from it on two
        // housekeeping turns in a row, at the same place, with the bit clear both times, is a record the bit does
        // not show. One turn alone is not: a frame may be arriving.
        rxLookAnyway_ = false;
        if(housekeepingRead_) {
            auto const writeAddress = wordOf(writeAddress_[0], writeAddress_[1]);
            bool const behind       = !saysReady && writeAddress != rxRecordStart_;
            if(behind && rxBehindSeen_ && writeAddress == rxBehindAt_) {
                rxLookAnyway_ = true;
                rxBehindSeen_ = false;
            } else {
                rxBehindSeen_ = behind;
                rxBehindAt_   = writeAddress;
            }
        }
        if(saysReady || rxLookAnyway_) {
            if(rxTurnWasDue_) { rxTurnLeft_ = unreadOctets(); }
            rxPeek();
        } else {
            rxDone();
        }
    }

    // What the ring holds from the next record to where the chip writes (RWPA, DS 5.21), read at the turn's start: all
    // of it when the two are one and a record waits.
    [[nodiscard]] [[NET_HOT]] std::size_t unreadOctets() const {
        std::size_t const writeAddress = wordOf(writeAddress_[0], writeAddress_[1]);
        std::size_t const past         = writeAddress > rxRecordStart_ ? 0 : receiveRingBytes;
        return std::min(writeAddress + past - rxRecordStart_, receiveRingBytes);
    }

    // The first byte of the next record without moving the read address (MRCMDX, DS 5.42). Read twice: the first
    // read returns what the chip latched at the previous access (vendor driver), the second the byte itself.
    [[NET_HOT]] void rxPeek() {
        queueRead(0, Register::memoryPeek, peek_[0]);
        queueRead(1, Register::memoryPeek, peek_[1]);
        then(&Ch390Raw::rxHavePeek);
    }

    [[NET_HOT]] void rxHavePeek() {
        auto const ready = peek_[1];
        if(ready == std::byte{0}) {
            // The ring is read empty: it parsed to its end, behind an overflow too. The vendor's driver resets the
            // receive addresses here when there was one. The datasheet asks for nothing (DS 5.2, 5.7, 5.8), the chip
            // stores the next frame as soon as there is room, and the reset costs what arrives while reception is
            // off for it - with a partner that sends, its whole flight.
            rxOverflowUnread_ = false;
            if(rxBatchCount == 0
               && (rxLookAnyway_
                   || ((statusByte_ & NetworkStatus::receiveReady) != std::byte{0}
                       && ++rxReadyWithoutRecord_ >= readyWithoutRecordLimit)))
            {
                // Nothing is where the read address stands although the chip says a record is in the ring - by its
                // write address having moved on (the housekeeping turn's comparison), or by its status bit for
                // this many turns in a row: the read address is not where the chip's records are. Waiting on would
                // wait for ever - the chip appends behind its own address, never here.
                if(rxLookAnyway_) {
                    pointerLost(false, "the write address is ahead of an empty place");
                } else {
                    pointerLost(false, "the status keeps promising a record", true);
                }
            } else {
                rxDone();
            }
            return;
        }
        if(ready != receiveReadyMarker) {
            pointerLost(false, "no record marker");
            return;
        }
        rxReadyWithoutRecord_ = 0;
        if(rxBatchCount == 0 && rxLookAnyway_) {
            // A record was waiting and the status bit did not say so: counted, because the idle pass relies on that
            // bit, and found anyway because the housekeeping turn compares the addresses.
            ++rxReadyMisses;
        }
        commandQ.push(typename Commands::Transfer{memoryReadCommand, {}, header_});
        then(&Ch390Raw::rxHaveHeader);
    }

    [[NET_HOT]] void rxHaveHeader() {
        std::size_t length = wordOf(header_[2], header_[3]);
        // Fault injection: a corrupt length is what a glitching bus looks like, and it drives the reset below.
        if(faults().fire(Kvasir::Net::FaultKind::rxCorruptLen)) {
            length = 0xfffe;
            UC_LOG_W("ch390: FAULT rx_corrupt_len");
        }
        // A record starts with the marker and holds at least an Ethernet header and the check sequence, at most the
        // longest packet the chip keeps. Anything else is not a record: the read address is not at a record's start.
        if(header_[0] != receiveReadyMarker || length < ethernetHeaderBytes + frameCheckBytes
           || length > rxScratch.size())
        {
            pointerLost(true, "a header no record has");
            return;
        }
        rxRecordLength_ = length;
        // A record the chip marked bad, or one longer than a frame of ours, is read and dropped: reading it is what
        // moves the read address past it (vendor driver).
        rxDropRecord_ = (header_[1] & ReceiveStatus::unusable) != std::byte{0}
                     || length - frameCheckBytes > maximumFrameBytes;
        if(rxDropRecord_) { ++rxErrors; }
        // Straight into a pool packet, check sequence included, so a datagram reaches the application without a
        // copy; the scratch buffer (parsed in place) for a record that is dropped, when the pool is dry or when its
        // slots are smaller. Assigned for EVERY record: a record that gets no packet must not be read into one an
        // earlier record left here - that one is as long as the earlier frame, not as this record.
        rxPkt = !rxDropRecord_ && host.pool != nullptr && length <= Traits::ethMtu
                ? host.pool->allocate(length)
                : Kvasir::Net::Packet<Traits>{};
        auto const into
          = rxPkt ? rxPkt.data().first(length) : std::span<std::byte>{rxScratch}.first(length);
        commandQ.push(typename Commands::Transfer{memoryReadCommand, {}, into});
        then(&Ch390Raw::rxHaveFrame);
    }

    [[NET_HOT]] void rxHaveFrame() {
        // The chip's read address is past this record now, wrapped inside the ring (DS 8.3).
        std::size_t next = rxRecordStart_ + receiveHeaderBytes + rxRecordLength_;
        if(next >= receiveRingEnd) { next -= receiveRingBytes; }
        rxRecordStart_ = static_cast<std::uint16_t>(next);
        rxGotFrame     = true;
        if(!rxDropRecord_) {
            auto const frameBytes = rxRecordLength_ - frameCheckBytes;
            // Fault injection here, where both delivery paths meet.
            if(faults().fire(Kvasir::Net::FaultKind::rxDrop)) {
                rxPkt.reset();
            } else if(rxPkt) {
                rxPkt.shrink(frameBytes);
                stack.onFrame(std::move(rxPkt), Clock::now());
                // The stack takes the packet out of here only for a datagram it keeps. Every other frame was parsed
                // in place, and its slot goes back to the pool now, not when the next record happens to arrive.
                rxPkt.reset();
            } else {
                stack.onFrame(std::span<std::byte>{rxScratch}.first(frameBytes), Clock::now());
            }
        }
        // The turn is making progress, so its watchdog restarts: it measures progress, not how long the application
        // takes between two poll() calls.
        rxStarted = Clock::now();
        rxTurnLeft_ -= std::min(rxTurnLeft_, receiveHeaderBytes + rxRecordLength_);
        if(++rxBatchCount < receiveBatchFrames || rxTurnLeft_ != 0) {
            rxPeek();
        } else {
            rxDone();
        }
    }

    [[NET_HOT]] void rxDone() {
        // Fault injection: never finish the turn, so `rxBusy` stays set and the chain watchdog has to notice.
        if(faults().fire(Kvasir::Net::FaultKind::rxStall)) {
            UC_LOG_W("ch390: FAULT rx_stall - leaving the turn open");
            return;
        }
        rxBusy = false;
    }

    // The ring does not parse where the read address stands. An overflow that left it so is that overflow, already
    // counted; anything else is counted here, and reported with where the chip's two addresses stand (the read
    // address, DS 5.45, and its own write address, DS 5.21): that is what tells a read address that went astray
    // from a ring whose contents do not parse - and with where the driver itself has the record's start, which is
    // the chip's read address unless one of the two went astray. `headerRead`: the record's header was read this
    // turn, so the header in the line is this record's and not an earlier one's.
    //
    // `byStatusAlone`: nothing but the status bit says a record is there. Then the two addresses decide what it
    // was, and it is counted when they are read (pointerLostReported).
    void pointerLost(bool             headerRead,
                     std::string_view because,
                     bool             byStatusAlone = false) {
        rxLostBecause_ = because;
        rxPkt.reset();
        // From here on a bus fault restarts the recovery (pumpRx), report or no report.
        rxRecoveryPending_ = true;
        if(rxOverflowUnread_) {
            startPointerRecovery();
            return;
        }
        rxLostUncounted_ = byStatusAlone;
        if(!byStatusAlone) { ++rxPointerResets; }
        if(!headerRead) { header_.fill(std::byte{0}); }
        queueRead(0, Register::memoryReadAddressLow, lostAt_[0]);
        queueRead(1, Register::memoryReadAddressHigh, lostAt_[1]);
        queueRead(2, Register::receiveWritePointerLow, lostAt_[2]);
        queueRead(3, Register::receiveWritePointerHigh, lostAt_[3]);
        then(&Ch390Raw::pointerLostReported);
    }

    void pointerLostReported() {
        auto const readAddress  = wordOf(lostAt_[0], lostAt_[1]);
        auto const writeAddress = wordOf(lostAt_[2], lostAt_[3]);
        if(rxLostUncounted_ && readAddress == writeAddress && readAddress == rxRecordStart_) {
            // The status bit alone said a record waits, and the ring is empty: the chip's write address stands at
            // its read address, and that is where the driver has it too. Nothing is stored that could be lost,
            // and no address went astray - the bit is what is wrong (seen on the part where traffic stops: set
            // turn after turn with nothing stored; the datasheet's "a packet is in the receive memory" has no
            // more to say). The reset of the addresses ended that state there, so it is issued - and counted as
            // what it is, not as a ring that was thrown away.
            rxLostUncounted_ = false;
            ++rxReadyStale;
            UC_LOG_D("ch390: the status promised a record, the ring is empty at {:#06x} - reset",
                     readAddress);
            startPointerRecovery();
            return;
        }
        if(rxLostUncounted_) {
            rxLostUncounted_ = false;
            ++rxPointerResets;
        }
        UC_LOG_W(
          "ch390: receive ring unparseable: {} (ready {:#04x}, header {::#04x}, read address "
          "{:#06x}, expected at {:#06x}, write address {:#06x}) - read address reset",
          rxLostBecause_,
          peek_[1],
          std::span<std::byte const>{header_},
          readAddress,
          rxRecordStart_,
          writeAddress);
        startPointerRecovery();
    }

    // The read address back to the start of an empty ring (vendor driver): reception off, the receive addresses
    // reset (DS 5.40), the read address's high byte written, a pause, reception on. Everything in the ring is lost.
    //
    // And between the pause and reception, not in the vendor's sequence: the reset is checked. Switching reception
    // off does not stop a frame that has begun to arrive, and a reset issued while one arrives does not leave the
    // chip's write address (RWPA, DS 5.21) at the ring's start (seen on the part; the datasheet says nothing of
    // it): the address then counts that frame's remaining octets up from 0000h and stays there, in the transmit
    // area. With reception on from that state the status says a record waits - the two addresses differ - while
    // the ring's start holds what an earlier pass left: an old frame is delivered a second time, the next place
    // parses as nothing, and what arrives meanwhile is stored below the ring. So the write address is read back,
    // and a reset that did not take is issued again, with reception still off: by then the frame has ended.
    void startPointerRecovery() {
        // A report a bus fault cut short never read the two addresses: what could not be told apart counts as the
        // ring that was lost.
        if(rxLostUncounted_) {
            rxLostUncounted_ = false;
            ++rxPointerResets;
        }
        rxRecoveryPending_ = true;
        rxResetTries_      = 0;
        queueWrite(0, Register::receiveControl, receiveConfiguration & ~ReceiveControl::enable);
        resetReceiveAddresses();
    }

    void resetReceiveAddresses() {
        queueWrite(1, Register::memoryPointerControl, MemoryPointerControl::resetReceive);
        queueWrite(2,
                   Register::memoryReadAddressHigh,
                   static_cast<std::byte>(receiveRingBegin >> 8U));
        then(&Ch390Raw::rxRecoveryPause);
    }

    void rxRecoveryPause() {
        rxStarted = Clock::now();
        waitThen(timings.pointerRecoverySettle, &Ch390Raw::rxRecoveryCheck);
    }

    void rxRecoveryCheck() {
        queueRead(0, Register::receiveWritePointerLow, writeAddress_[0]);
        queueRead(1, Register::receiveWritePointerHigh, writeAddress_[1]);
        then(&Ch390Raw::rxRecoveryChecked);
    }

    void rxRecoveryChecked() {
        auto const writeAddress = wordOf(writeAddress_[0], writeAddress_[1]);
        if(writeAddress == receiveRingBegin) {
            queueWrite(0, Register::receiveControl, receiveConfiguration);
            then(&Ch390Raw::rxRecovered);
            return;
        }
        if(rxResetTries_ < receiveResetTries) {
            ++rxResetTries_;
            ++rxResetRepeats;
            UC_LOG_D("ch390: the receive addresses did not reset (write address {:#06x}) - again",
                     writeAddress);
            resetReceiveAddresses();
            return;
        }
        // A write address no reset moves is not a frame that was arriving: the chip is brought up anew, which
        // resets all of it. Counted with the rings that had to be thrown away - it is one.
        ++rxPointerResets;
        UC_LOG_W(
          "ch390: the receive addresses do not reset (write address {:#06x}, {} tries) - re-init",
          writeAddress,
          rxResetTries_ + 1);
        auto const now = Clock::now();
        restart(now);
    }

    void rxRecovered() {
        rxRecoveryPending_    = false;
        rxOverflowUnread_     = false;
        rxReadyWithoutRecord_ = 0;
        rxBehindSeen_         = false;
        rxPointerDirty_       = false;
        rxRecordStart_        = receiveRingBegin;
        rxStarted             = Clock::now();
        rxDone();
    }

    // =======================================================================
    // Transmit (DS 8.4): the frame into the transmit memory, wait for the previous request to clear, the length,
    // the request. The chip can hold a second frame while the first is on the wire, which is why the write comes
    // before the wait: at 100 Mbit a frame leaves faster than the next one is clocked in, so the wait is one read.
    // =======================================================================
    [[NET_HOT]] void drainTx() {
        if(txStage.front() == nullptr) { return; }
        txBusy        = true;
        txStarted     = Clock::now();
        txChainFrames = 0;
        if(txPointerDirty_) {
            // A dropped chain left the write address inside a frame. It may also have left a request pending, so
            // the addresses are reset only once the chip is not sending.
            txWaitStarted = txStarted;
            txRecoverPoll();
            return;
        }
        txWriteFront();
    }

    void txRecoverPoll() {
        queueRead(0, Register::transmitControl, txControl_);
        then(&Ch390Raw::txRecoverCheck);
    }

    void txRecoverCheck() {
        txStarted = Clock::now();
        if((txControl_ & TransmitControl::request) == std::byte{0}) {
            queueWrite(0, Register::memoryPointerControl, MemoryPointerControl::resetTransmit);
            txPointerDirty_ = false;
            txWriteAt_      = 0;
            then(&Ch390Raw::txWriteFront);
        } else if(requestSentAt - txWaitStarted > timings.transmitDeadline) {
            // judged on when the read went to the bus, as txCheckRequest says why
            transmitterStopped();
        } else {
            commandQ.push(typename Commands::Yield{});
            txRecoverPoll();
        }
    }

    [[NET_HOT]] void txWriteFront() {
        auto* const frame = txStage.front();
        if(frame == nullptr) {
            txBusy = false;
            return;
        }
        auto const data = frame->data();
        if(data.empty()) {
            // Nothing to send: the stack stages no empty frame, and an empty write would request a frame of whatever
            // the buffer holds.
            txStage.pop();
            txWriteFront();
            return;
        }
        txStage.begin();
        txLength_ = data.size();
        commandQ.push(typename Commands::Transfer{memoryWriteCommand, data, {}});
        then(&Ch390Raw::txWritten);
    }

    [[NET_HOT]] void txWritten() {
        txWriteAt_    = static_cast<std::uint16_t>((txWriteAt_ + txLength_) % transmitBufferBytes);
        txWaitStarted = Clock::now();
        txPollRequest();
    }

    [[NET_HOT]] void txPollRequest() {
        queueRead(0, Register::transmitControl, txControl_);
        then(&Ch390Raw::txCheckRequest);
    }

    [[NET_HOT]] void txCheckRequest() {
        bool pending = (txControl_ & TransmitControl::request) != std::byte{0};
        // Fault injection: the request never reads as cleared - a transmitter that stopped. Only asked here; the
        // count is used up where the deadline answers it (transmitterStopped), so one count is one lost
        // completion however many passes the wait takes.
        if(faults().armed(Kvasir::Net::FaultKind::sendOkLost)) { pending = true; }
        // The chain is alive (the read came back); whether the chip is, is the transmit deadline's question - judged on
        // when the TCR read went to the bus (the request in front of this step), not on now: its answer is from then.
        // On a master with no completion interrupt (the SAM's) a read sent before a loop gap is found after it, and
        // judged with now a request the chip cleared in the gap read as a stopped transmitter. Polled steadily, the
        // next read goes out a pass later.
        txStarted = Clock::now();
        if(!pending) {
            queueWrite(0, Register::transmitLengthLow, static_cast<std::byte>(txLength_ & 0xFFU));
            queueWrite(1, Register::transmitLengthHigh, static_cast<std::byte>(txLength_ >> 8U));
            queueWrite(2, Register::transmitControl, TransmitControl::request);
            then(&Ch390Raw::txCommitted);
        } else if(requestSentAt - txWaitStarted > timings.transmitDeadline) {
            transmitterStopped();
        } else {
            // Still sending the previous frame: look again on the next pass rather than spinning on the bus.
            commandQ.push(typename Commands::Yield{});
            txPollRequest();
        }
    }

    [[NET_HOT]] void txCommitted() {
        txStage.pop();
        txStarted = Clock::now();
        if(++txChainFrames < transmitBatchFrames && txStage.front() != nullptr) {
            txWriteFront();
        } else {
            txBusy = false;
        }
    }

    // The housekeeping turn's comparison of the chip's write address with where the frames written since the last
    // reset of the transmit addresses put it. A memory write the chip took short - an SPI frame that ended inside a
    // byte, where the chip took fewer bytes than were clocked (seen on the part under a transmit flood, the chip's
    // bus error counter moving with it; the datasheet is silent on what such a frame does) - leaves the write address
    // behind: every frame after it is written there while the chip sends from where the frames' lengths put it, and
    // what reaches the wire from then on is the middle of older frames. The request still clears, so the transmit
    // deadline never fires, and frames keep arriving, so the stack's silent-link watch never fires either: nothing
    // else would ever end it. A reset of the transmit addresses (DS 5.40) puts both at 0; it is issued where a
    // dropped transmit chain gets it, before the next frame is written, once no request is pending (drainTx).
    void checkTransmitAddress() {
        auto const writeAddress = wordOf(txAddressRead_[0], txAddressRead_[1]);
        if(writeAddress == txWriteAt_) { return; }
        ++txAddressResets;
        UC_LOG_W(
          "ch390: transmit write address {:#06x}, the frames written put it at {:#06x} - "
          "transmit addresses reset",
          writeAddress,
          txWriteAt_);
        txPointerDirty_ = true;
    }

    void transmitterStopped() {
        ++txTimeouts;
        // An injected lost completion ends here (txCheckRequest); not armed, this does nothing.
        (void)faults().fire(Kvasir::Net::FaultKind::sendOkLost);
        UC_LOG_W("ch390: transmit request pending for {} - re-initialising",
                 timings.transmitDeadline);
        auto const now = Clock::now();
        restart(now);
    }

    // =======================================================================
    // PHY registers (watchPhy). One read: the register number with the PHY's address into EPAR (DS 5.13), EPOS and
    // ERPRR into EPCR, EPCR read until ERRE is 0 (DS 5.12), EPCR cleared (vendor driver), the value from EPDRL and
    // EPDRH (DS 5.14). EPCR is cleared first as well, so a read cut short by a resync starts no access of its own.
    // The turn runs as a receive turn: the chain watchdog bounds it, a resync drops it.
    // =======================================================================
    void pumpPhy() {
        rxBusy      = true;
        rxStarted   = Clock::now();
        phyWatchAt_ = rxStarted + phyWatchEvery_;
        phyIndex_   = 0;
        phyRead();
    }

    void phyRead() {
        phyBusyReads_ = 0;
        queueWrite(0, Register::phyControl, std::byte{0});
        queueWrite(1,
                   Register::phyAddress,
                   PhyAddress::internalPhy
                     | (static_cast<std::byte>(watchedPhyRegisters[phyIndex_])
                        & PhyAddress::registerNumber));
        queueWrite(2, Register::phyControl, PhyControl::selectPhy | PhyControl::read);
        queueRead(3, Register::phyControl, phyControlRead_);
        then(&Ch390Raw::phyCheckBusy);
    }

    void phyCheckBusy() {
        if((phyControlRead_ & PhyControl::busy) != std::byte{0}) {
            if(++phyBusyReads_ < phyBusyReadLimit) {
                queueRead(0, Register::phyControl, phyControlRead_);
                then(&Ch390Raw::phyCheckBusy);
                return;
            }
            ++phyWatch.accessTimeouts;
            queueWrite(0, Register::phyControl, std::byte{0});
            rxBusy = false;
            return;
        }
        queueWrite(0, Register::phyControl, std::byte{0});
        queueRead(1, Register::phyDataLow, phyData_[0]);
        queueRead(2, Register::phyDataHigh, phyData_[1]);
        then(&Ch390Raw::phyHaveValue);
    }

    void phyHaveValue() {
        phyWatch.values[phyIndex_] = wordOf(phyData_[0], phyData_[1]);
        if(++phyIndex_ < watchedPhyRegisters.size()) {
            phyRead();
            return;
        }
        auto const linkValid = phyWatch.values.back();
        bool const low       = (linkValid & vendorLinkValid) == 0;
        ++phyWatch.samples;
        bool const changed = low == (phyWatch.lowRun == 0) || phyWatch.samples == 1;
        if(low) {
            ++phyWatch.linkValidLow;
            phyWatch.longestLowRun = std::max(phyWatch.longestLowRun, ++phyWatch.lowRun);
        } else {
            phyWatch.lowRun = 0;
        }
        if(changed) {
            UC_LOG_D("ch390: phy 10h bit 9 = {} (00h {:#06x} 01h {:#06x} 05h {:#06x} 10h {:#06x})",
                     low ? 0 : 1,
                     phyWatch.values[0],
                     phyWatch.values[1],
                     phyWatch.values[2],
                     phyWatch.values[3]);
        }
        rxBusy = false;
    }

    // =======================================================================
    // SPI command-queue engine
    // =======================================================================
    [[NET_HOT]] void processCommandQ() {
        auto const end = Clock::now() + timings.commandBudget;
        // Fault injection: stop retiring commands entirely. The first pass with work puts a request in flight that no
        // completion will ever end (none is handed to the bus) and no resync clears (the soft one stands aside), every
        // pass after it waits on that - returning at once, where a real one spins out its budget - and the
        // command-queue watchdog in poll() must notice and reset the chip. The count is used up there, so one count
        // is one stall held until the watchdog answers it, however many passes that is.
        if(faults().armed(Kvasir::Net::FaultKind::cmdQStall)) {
            if(!commandInProgress && !commandQ.empty()) {
                inFlightSince = Clock::now();
                commandInProgress.store(true, std::memory_order_relaxed);
            }
            return;
        }
        while(end > Clock::now()) {
            // A failed request ends the chain here: poll() recovers before anything else runs.
            if(busFailed.load(std::memory_order_relaxed)) { return; }
            // The request in flight ends at its completion. A short one has already ended inside submit(); a long
            // one is waited for here, bounded by the budget - reacting late to a completion costs more than the
            // spin does (measured on W5500Raw, see there).
            if(commandInProgress) { continue; }
            if(frameOpen_) {
                // The request has ended: so does its CS frame. The datasheet gives no minimum for CS high (DS 9.4.1
                // has the two CS-to-clock times only); the pause is a few clock periods at any rate the chip takes.
                apply(set(Cs{}));
                frameOpen_ = false;
                Clock::template delay<std::chrono::nanoseconds, 50>();
            }
            if(commandQ.empty()) { return; }
            // Fault injection: leave `commandInProgress` set with no transfer behind it - exactly what a lost
            // completion produces; the soft resync in poll() is what clears it.
            if(faults().fire(Kvasir::Net::FaultKind::spiWedge)) {
                inFlightSince     = Clock::now();
                commandInProgress = true;
                UC_LOG_W("ch390: FAULT spi_wedge - abandoning the bus");
                return;
            }
            auto const cmd = commandQ.front();
            commandQ.pop();
            if(std::holds_alternative<typename Commands::Yield>(cmd)) { return; }
            std::visit([&](auto const& v) { handle(v); }, cmd);
        }
        // Every other way out returns: the budget is over with the chain not, which goes on in the next pass.
        ++chainCuts;
    }

    [[NET_HOT]] void handle(typename Commands::Yield) {}

    [[NET_HOT]] void handle(typename Commands::Transfer const& c) {
        if(c.command.empty() && c.transmit.empty() && c.receive.empty()) { return; }
        typename SPI::Request r{};
        r.setup    = busSetup;
        r.command  = c.command;
        r.tx       = c.transmit;
        r.rx       = c.receive;
        r.callback = BusDone{this, busGeneration.load(std::memory_order_relaxed)};
        apply(clear(Cs{}));
        frameOpen_    = true;
        inFlightSince = Clock::now();
        requestSentAt = inFlightSince;
        commandInProgress.store(
          true,
          std::memory_order_relaxed);   // before submit(): a short one ends inside it
        if(!SPI::submit(r)) {
            // refused (malformed, or the master's queue full): the failure path
            busFailed.store(true, std::memory_order_relaxed);
            commandInProgress = false;
        }
    }

    [[NET_HOT]] void handle(typename Commands::CallSelf const& c) { std::invoke(c.function, this); }

    // =======================================================================
    // main pump - call this regularly from the application loop
    // =======================================================================
    // noinline: the application calls this once a pass from code in flash, and inlined there it would run from flash
    [[NET_HOT,
      gnu::noinline]] void
    poll() {
        auto const now = Clock::now();
        if(!started_) {
            started_     = true;
            resetHoldoff = now + timings.powerOnSettle;
        }
        // Look before judging. The bounds below count the time the request in flight has been on the bus, and a
        // master with no completion interrupt (the SAM's Sercom_SPIQueued) finds a request's end only when somebody
        // looks: one still on the wire when the last pass returned reads as in flight across the whole loop gap
        // behind it. This look finds an end that came in the gap. A look that ends the command part puts the data
        // part on the bus - nobody could have seen the command end before it - and that look may be the
        // application's turn() at the end of the gap, with the data part still on the wire now: the master counts
        // the ends its looks found, and a count that moved since the last pass means the request in flight went on
        // the bus at a look this driver did not see, so its time in flight starts again here. Not there (no code)
        // where an interrupt finds the end.
        if constexpr(requires { SPI::pollCompletion(); }) {
            auto const ends = SPI::pollCompletion();
            if(ends != endsSeen && commandInProgress) { inFlightSince = now; }
            endsSeen = ends;
        }
        // A failed bus request (an overrun, the master's timeout of a lost completion, a refused submit): recover at
        // once. Running, the resync; during bring-up, bring-up starts over.
        if(busFailed.load(std::memory_order_relaxed)) {
            ++spiOverruns;
            if(ready_) {
                UC_LOG_W("ch390: SPI request failed - resync");
                resync();
            } else {
                UC_LOG_W("ch390: SPI request failed during bring-up - starting over");
                restart(now);
            }
            return;
        }
        // One request that stopped making progress, well before the queue watchdog: its completion was lost. Cheap
        // because every chain can be started again (see resync()). An injected queue stall (cmd_q_stall) is a
        // request no resync clears: the queue watchdog below answers it.
        if(ready_ && commandInProgress && now - inFlightSince > timings.softResync
           && !faults().armed(Kvasir::Net::FaultKind::cmdQStall))
        {
            UC_LOG_W("ch390: SPI transfer wedged - abort and resync");
            resync();
            return;
        }
        // Command-queue watchdog, outside the state switch and not gated on ready_: in-flight time, not wall time -
        // the request the queue waits on has been on the bus for the whole deadline. A queue that holds work with
        // nothing in flight waits for this driver, however long the application stayed away from poll(): measured
        // from the last command that retired, 6 s between two polls counted a stall and re-initialised the chip.
        if(commandInProgress && !commandQ.empty()
           && now - inFlightSince > timings.commandQueueDeadline)
        {
            ++cmdQStalls;
            // An injected stall ends here (processCommandQ); not armed, this does nothing.
            (void)faults().fire(Kvasir::Net::FaultKind::cmdQStall);
            UC_LOG_W("ch390: SPI command queue stalled - re-initialising");
            if constexpr(requires { SPI::logLastTimeout(); }) { SPI::logLastTimeout(); }
            restart(now);
            return;
        }
        switch(hw) {
        case HardwareState::reset:
            if(now >= resetHoldoff) {
                beginBringUp();
                processCommandQ();
            }
            break;
        case HardwareState::active:
            processCommandQ();
            if(waiting_ && !commandInProgress && commandQ.empty() && now >= waitUntil_) {
                waiting_ = false;
                std::invoke(afterWait_, this);
                processCommandQ();
            }
            if(!ready_) { break; }
            // A chain that lost its continuation leaves its busy flag set with the queue empty and no request in
            // flight: neither watchdog above sees that. Bounded here, on the chain's own progress. A chain whose next
            // steps are still queued belongs to the queue: waiting for the next pass (a pass that ended on a Yield or
            // on the budget, however long the application is away), or held by a request in flight, which the
            // queue's bounds answer - the chain's clock started a pass before that request went out, so polls 80 ms
            // apart would hand a stalled request to this bound first.
            if(commandQ.empty()
               && ((rxBusy && now - rxStarted > timings.chainDeadline)
                   || (txBusy && now - txStarted > timings.chainDeadline)))
            {
                ++chainStalls;
                UC_LOG_W("ch390: {} chain stalled - re-initialising",
                         rxBusy ? std::string_view{"receive"} : std::string_view{"transmit"});
                restart(now);
                return;
            }
            {
                // Receive and transmit take turns of comparable cost while there is work, within a time budget.
                // Transmit goes first when frames are staged - the ladder W5500Raw arrived at by measurement - except
                // that a receive turn is due rxTurnInterval after the last one began, and a status turn every
                // statusPoll, whatever transmit has queued.
                auto const chipBudget = now + timings.chipBudget;
                while(ready_ && !rxBusy && !txBusy && Clock::now() < chipBudget) {
                    bool const statusDue = Clock::now() >= statusAt;
                    bool const rxDue     = Clock::now() >= rxTurnAt_;
                    bool const txDue     = txStage.front() != nullptr;
                    rxGotFrame           = false;
                    if(phyWatchEvery_.count() != 0 && Clock::now() >= phyWatchAt_) {
                        pumpPhy();
                    } else if(txDue && !statusDue && !rxDue) {
                        drainTx();
                    } else {
                        pumpRx(statusDue);
                    }
                    processCommandQ();   // drain the chain just started
                    // Stop once there is nothing left to do: no frame came in and nothing is staged.
                    if(!txDue && !rxGotFrame) { break; }
                }
            }
            if(!ready_) { break; }
            // TCP drives the data path - service it every poll for latency; the housekeeping layers at their rate.
            stack.serviceFast(now);
            if(now >= slowServiceAt) {
                slowServiceAt = now + timings.slowService;
                stack.serviceSlow(now);
                // Frames out, nothing in, the neighbour asked and silent (Net/LinkSilence.hpp; counted by the stack):
                // bring-up from the software reset, as a lost link gets - the addresses stay, the network is the same.
                if(stack.silentLinkRestart()) {
                    UC_LOG_W("ch390: nothing received - re-initialising");
                    restart(now);
                }
            }
            break;
        }
    }
};

}   // namespace Kvasir::Ch390

#pragma once
// A device's own time, for the simulation's server: a small controller in front of a link chip has one bus to it,
// and everything the stack does with the chip takes time on that bus - each frame read out of the chip's receive
// ring, each frame handed to it to send, and a fixed part of each pass of the main loop. While the bus is busy
// nothing is read, and what arrives meanwhile waits in the chip's ring; a frame that does not fit the ring is
// dropped there, and nobody is told. Without it the simulated device is infinitely fast and only the wire limits
// it: a change that costs device time (a held acknowledgement that makes the sender wait, one more frame per turn)
// shows nothing.
//
// DeviceIo is the Io of the device's link (FdLink), in front of the descriptor's own Io (the simulation's MemoryIo,
// or the kernel's socket pair in host_node): what arrives goes into the device's ring, what does not fit is dropped,
// and the link reads out of the ring only through the bus. A pass of the device starts with begin() - false
// while the bus is busy - and ends with passed(); in it the link reads at most `readBatch` frames, all at the time the
// pass began, as a driver's receive turn takes several records before the stack sees any: the pass, and what the
// stack does after it (an acknowledgement, an answer), comes after the whole batch's bus time. flush() before each
// pass of the wire hands over the frames whose bus time has come.
//
// All at that time - unless the world goes on while the bus is busy (Device::meanwhile): then each look at the ring
// comes when the bus is done with what the pass did before it, and finds the frames that arrived until then. The
// drivers look again after every frame (Ch390Raw.hpp rxHaveFrame reads the next record's head) or at every new batch
// (W5500_raw.hpp, Sn_RX_RSR), so a sender that keeps up with the bus makes its own frames part of the chain under way:
// a device that reads only what was there when its pass began ends the chain early, and its queue is never cut.
//
// The chip's transmit memory is an outbox with a cost (`txFrames`, `lineByteTime`): it holds so many frames - the one
// its PHY is sending and those written behind it - and sends them one after the other at the line's rate. A frame
// leaves the chip when its bus time is over and the PHY is free; a frame written while the memory is full waits on
// the bus until the oldest is out, and the driver's look at the chip's transmit status costs a read (`perTxPoll`).
// Without them (zero) the outbox takes every frame and hands it on when its bus time is over.
//
// What the board's loop and driver do around this (DeviceSpec's loop part; zero/none: the pass as above): a frame is
// sent only once the one before it is out (`sendWait`) - the W5500's SEND_OK, waited for on the bus after the next
// frame's octets are written behind it, or the CH390's TXREQ, looked at again in the next pass, which the written
// frame's chain holds up meanwhile; a pass starts no frame read or write more once its chip work reached
// `passBudget`, what is left waits for the next pass, behind the application's turn; the frames the stack staged
// before the pass are written before anything is read (`sendFirst`, DeviceIo::sendFirst); and the ring's room comes
// back only when a batch is over, where the driver writes the ring's read pointer once a batch (`freeAtBatchEnd`).
//
// And the drivers' command queue (`chainCut`, `txChain`): the chip's work comes in chains - a receive batch, or a
// transmit chain of at most `txChain` frames - and one call of the queue works on a chain for at most `chainCut`
// (processCommandQ's 1 ms in W5500_raw.hpp and Ch390Raw.hpp). The pass's budget is then asked only before a chain
// starts (the drivers' `while` around their chains): a chain started under it runs to its end or its cut, however
// long. A chain cut, or held for the next pass by `sendWait`, ends the pass's chip work - its driver is busy - and
// goes on first in the next pass, before anything staged or read anew; a receive batch cut keeps the ring's room it
// read until its end. The queue's grain is a step, not a frame: the 1 ms ends a call between two requests or in the
// wait on one, so a frame whose work crosses it leaves the rest of that work to the next call, which has only what
// is left of its own 1 ms for the chain's next frames - less the octets under way that the master moves while the
// application has its turn - the pass's work outside the chain, `perPass` and its segments' (both queues `continue`
// their wait inside `end > Clock::now()`) -, and a call that crosses it ends the pass's chip work even in a chain's
// last frame (the steps after it are still queued). Between chains the drivers' ladder holds: what is staged goes
// before every new receive batch, not only before the pass's first (DeviceIo::sendFirst, Device::stagedFirst). The
// stack's work on a segment it sends is the pass's time, not the transmit chain's: it built the segment before
// staging it; on one it receives, the chain's as far as the drivers deliver it from their receive chain
// (`perSegmentDelivered`), the pass's for the rest (`perSegmentReceived`).
//
// std and POSIX only; the time is the caller's clock.

#include "Impairment.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <sys/types.h>
#include <utility>
#include <vector>

namespace NetSim {

// What a driver does with a frame written while the one before it is still going out: nothing (the chip takes it,
// within txFrames), wait on the bus reading the chip's status until that one is out, or leave it to the next pass.
enum class SendWait : std::uint8_t { none, spin, nextPass };

// What the bus costs. The fixed parts are what a frame costs beside its octets: the chip's commands, its length
// and pointer registers, the driver's own work.
struct DeviceSpec {
    std::chrono::nanoseconds byteTime{};   // one octet over the bus
    std::chrono::nanoseconds perRead{};    // taking one frame out of the ring
    std::chrono::nanoseconds perWrite{};   // handing one frame to the chip
    std::chrono::nanoseconds
      perPass{};   // a pass of the main loop that reads or writes nothing still asks
    // The work of a TCP segment that carries octets (IPv4) beside the bus - what a UDP datagram of the same size does
    // not cost: outside the drivers' command queue, the pass's (the application's turn on what came, the segment
    // built out of the send queue before it was staged), and inside it, the stack's work on a segment the driver
    // delivers from its receive chain (both drivers call the stack's onFrame there: W5500_raw.hpp and Ch390Raw.hpp
    // rxHaveFrame) - taking the octets into the receive queue and the checksum.
    std::chrono::nanoseconds perSegmentReceived{};
    std::chrono::nanoseconds perSegmentSent{};
    std::chrono::nanoseconds perSegmentDelivered{};
    // And of an octet of a UDP datagram it sends (IPv4), written by the application and summed: the pass's.
    std::chrono::nanoseconds perDatagramOctet{};
    std::size_t              ringBytes{};   // the receive ring; 0: no limit
    std::size_t recordBytes{};   // what each frame takes in the ring beside its own octets
    // The ring's buffers: a frame and its record take whole ones (the LAN8650's 64 octets); 0: octets. On a medium
    // those of the transmit memory, too.
    std::size_t ringUnit{0};
    std::size_t readBatch{1};   // frames one pass reads out of the ring at most
    // The transmit side: frames the chip's transmit memory holds at once (0: no limit), one octet on its line (0: the
    // line is no limit), and the driver's read of the transmit status while it waits for room.
    std::size_t              txFrames{0};
    std::chrono::nanoseconds lineByteTime{};
    std::chrono::nanoseconds perTxPoll{};
    // The loop around the chip: what the driver does with a frame whose predecessor is still going out; the chip work
    // after which a pass starts no frame more (0: no limit; then `readBatch` frames a pass, else batches of
    // `readBatch` while the budget lasts); the staged frames before the reads; the ring's room back at the end of a
    // batch, not per frame.
    SendWait                 sendWait{SendWait::none};
    std::chrono::nanoseconds passBudget{};
    bool                     sendFirst{false};
    bool                     freeAtBatchEnd{false};
    // The command queue's cut of a chain (0: no chains - the budget is asked before every frame, and a pass's work
    // stops there), and the frames one transmit chain writes at most (0: no limit).
    std::chrono::nanoseconds chainCut{};
    std::size_t              txChain{0};
    // A receive batch reads only the frames the ring held when it began - the W5500's driver reads Sn_RX_RSR once, at
    // its start, and ends the batch when those octets are read (W5500_raw.hpp rxRsrConfirm, rxHaveFrame) - not those
    // that arrive while it reads.
    bool batchOfItsStart{false};
    // The line is a medium shared with a peer (Impairment.hpp, Medium), the device its side `mediumSide`: a frame
    // written goes on in its turn there, and while `txFrames` full ones are not through the driver writes no more - the
    // chip's transmit credits are spent (LAN8650/1 data sheet DS60001734F 11.1.8, OA_BUFSTS TXC). Small ones take
    // their own buffers alone (`ringUnit`; 0: each counts as a full one); `lineByteTime` is
    // the medium's then. None: a line of its own.
    Medium*     medium{nullptr};
    std::size_t mediumSide{1};
    // A radio's bus credit (0: none). The chip takes a frame only while the host holds credit for it, and the credit
    // reaches `creditFrames` past the frames the chip has sent on - but the host learns how far only from the header
    // of a frame it reads from the chip: SDPCM's maximum sequence number, in every frame of the chip's
    // (Cyw43Ll.hpp parseSdpcm; Linux v6.12 brcmfmac sdio.c brcmf_sdio_hdparse sets tx_max from each header read, and
    // data_ok() lets a frame out only while tx_seq is short of it). A host out of credit with nothing to read gets a
    // frame of the header alone (Cyw43Ll.hpp: "flow-control only"), which costs a read as any other. A write refused
    // for want of credit stays with the driver (the radio's drainTx: sendEthernet false, retried next pass).
    std::size_t creditFrames{0};
    // With sendFirst: a receive turn is due this long after the last one began, whatever is staged (the drivers'
    // rxTurnInterval), and reads all the ring held when it began, over as many passes as the chain's cut makes of it.
    // 0: none is, and nothing is read for as long as the ring of staged frames is never empty.
    std::chrono::nanoseconds receiveEvery{};
    std::chrono::nanoseconds perEmptyTurn{};   // such a turn that finds nothing
    // A turn that reads the chip's status is due this long after the last one, whatever is staged, and reads one batch
    // (Ch390Raw.hpp, Timings::statusPoll). 0: none is.
    std::chrono::nanoseconds statusEvery{};
};

// What a frame costs on an Ethernet line beside its own octets: the preamble and start delimiter (8), the frame check
// sequence the PHY adds (4) and the gap after it (12) - IEEE 802.3 clause 3.1.1, 4.4.2.
constexpr std::size_t lineOverheadBytes = 8 + 4 + 12;

// The bus of one device.
template<typename Clock>
class Device {
public:
    using time_point = typename Clock::time_point;

    explicit Device(DeviceSpec const& spec)
      : spec_{spec}
      , creditEnd_{spec.creditFrames} {}

    Device(Device const&)            = delete;
    Device& operator=(Device const&) = delete;

    // A pass begins, if the bus is free.
    [[nodiscard]] bool begin(time_point now) {
        if(now < busyUntil_) { return false; }
        inPass_      = true;
        passSpent_   = {};
        passOutside_ = {};
        cutNow_      = false;
        pastCut_     = false;
        // A chain the last pass cut or held goes on first; a batch the last pass's budget cut short goes on where it
        // stopped. The work the last pass's call left past its 1 ms is this pass's first call's (carry_) - of a chain
        // that goes on, or the last steps of one whose last frame crossed it -, and a call it fills is a cut more.
        carried_                            = chain_ != Chain::none;
        std::chrono::nanoseconds const left = carry_;
        carry_                              = {};
        chainSpent_                         = carried_ ? left : std::chrono::nanoseconds{};
        if(chains() && left >= spec_.chainCut) {
            ++driverChainCuts_;
            carry_      = left - spec_.chainCut;
            chainSpent_ = carried_ ? spec_.chainCut : std::chrono::nanoseconds{};
            cutNow_     = true;
        }
        if(batchHeld_ == 0 && chain_ != Chain::receive) { readsLeft_ = spec_.readBatch; }
        commitHeld(now);
        if(!cutNow_ && std::exchange(frontOpen_, false)) { released_ = true; }
        return true;
    }

    // When the bus is free again: where a device on the wall clock sleeps to.
    [[nodiscard]] time_point freeAt() const { return busyUntil_; }

    // On the wall clock (host_node) the loop wakes late - the kernel's latency, the host's own work - and each late
    // start would be bus time the chip never lost. Up to `lag` behind, the bus goes on from where it was free, not
    // from now. Zero (the simulation's manual clock): from now.
    void allowLag(std::chrono::nanoseconds lag) { lag_ = lag; }

    // From now on `world` lets the time go on to the given point - the peer, the wire, the clock - whenever the pass
    // looks at the ring and the bus is not done yet (catchUp).
    void meanwhile(std::function<void(time_point)> world) { world_ = std::move(world); }

    // From now on `told` is called whenever the pass is done with a frame, before it looks at the ring for the next: a
    // driver that asks its stack between two frames.
    void betweenFrames(std::function<void()> told) { told_ = std::move(told); }

    // True if the last look read a frame, and `told` was called for it.
    [[nodiscard]] bool toldOfFrame() {
        if(!inPass_ || !told_ || toldFrames_ == framesRead_) { return false; }
        toldFrames_ = framesRead_;
        told_();
        return true;
    }

    // The time goes on until the bus is done with what the pass did so far.
    void catchUp() {
        if(inPass_ && world_) { world_(busyUntil_); }
    }

    // Between two chains of a pass - the ring empty ends one - what is staged goes first (stagedFirst); true if any
    // was written: the time goes on once more before the driver looks at the ring for the next.
    [[nodiscard]] bool wroteBetweenChains() {
        if(!inPass_ || !world_) { return false; }
        if(ring_.empty()) { endBatch(); }
        // A turn that is due goes before what is staged here too.
        if(chain_ == Chain::receive || !staged_ || !mayStart() || turnDue(Clock::now())) {
            return false;
        }
        auto const before = sentFirst_;
        staged_();
        return sentFirst_ != before;
    }

    void passed(time_point now) {
        inPass_ = false;
        staged_ = {};
        // A chain that was not cut is over: the driver's call of its queue ran it to its end.
        if(!cutNow_) { chain_ = Chain::none; }
        if(batchHeld_ == 0 && chain_ != Chain::receive) { readsLeft_ = 0; }
        // What the master moved of a cut transfer while the application had its turn: the pass's work outside the
        // chain, its own and its segments'.
        carry_
          += std::max(transferLeft_ - (passOutside_ + spec_.perPass), std::chrono::nanoseconds{});
        transferLeft_ = {};
        take(now, spec_.perPass + (world_ ? passOutside_ : std::chrono::nanoseconds{}));
    }

    // Whether the pass may start one more frame, or with chains one more chain: no frame written and held for the
    // next pass (its chain is not over), no chain cut, and the budget not yet spent (outside a pass, always).
    [[nodiscard]] bool mayStart() const {
        return !inPass_ || (held_.empty() && !cutNow_ && !pastCut_ && budgetLeft());
    }

    // A transmit chain whose driver found nothing more staged is over (DeviceIo::sendFirst); one with a frame held
    // for the next pass is not.
    void transmitDrained() {
        if(inPass_ && chain_ == Chain::transmit && held_.empty()) { chain_ = Chain::none; }
    }

    // A transmit chain is under way: one the last pass left ends before a turn that is due.
    [[nodiscard]] bool transmitting() const { return inPass_ && chain_ == Chain::transmit; }

    // Chains the command queue's budget cut (DeviceSpec::chainCut), to go on in the next pass.
    [[nodiscard]] std::uint32_t chainsCut() const { return chainsCut_; }

    // What the drivers count as `chain_cuts` (W5500_raw.hpp, Ch390Raw.hpp processCommandQ): calls of the queue whose
    // chain reached its `chainCut` before the chain was over - a call ends then with the chain's steps still queued.
    // Each cut above, and a chain whose last frame ends past the cut too: the drivers leave its last steps (the
    // frame's delivery, the W5500's Sn_RX_RD and RECV, a SEND) to the next pass, where this model's grain - a frame -
    // ends it in this one; and a call the work carried into it takes whole (a step past 1 ms). The count a board's
    // `drv.chain_cuts` is compared with.
    [[nodiscard]] std::uint32_t driverChainCuts() const { return driverChainCuts_; }

    [[nodiscard]] DeviceSpec const& spec() const { return spec_; }

    // The bus time spent so far, of reads and writes and passes: against the run's length, how busy it was.
    [[nodiscard]] std::chrono::nanoseconds busy() const { return busy_; }

    // Frames the ring had no room for.
    [[nodiscard]] std::uint32_t ringDrops() const { return ringDrops_; }

    // Frames written while the chip's transmit memory was full, and the bus time they waited for room.
    [[nodiscard]] std::uint32_t txWaits() const { return txWaits_; }

    [[nodiscard]] std::chrono::nanoseconds txWaited() const { return txWaited_; }

    // Writes refused for want of bus credit (DeviceSpec::creditFrames), and the frames of the header alone the host
    // read to learn its credit.
    [[nodiscard]] std::uint32_t creditWaits() const { return creditWaits_; }

    [[nodiscard]] std::uint32_t creditReads() const { return creditReads_; }

    // Frames written behind one still on the line that then waited for it to be out (sendWait), and how long on the
    // bus (SendWait::spin; one held for the next pass waits without the bus).
    [[nodiscard]] std::uint32_t sendOkWaits() const { return sendOkWaits_; }

    [[nodiscard]] std::chrono::nanoseconds sendOkWaited() const { return sendOkWaited_; }

    // Frames a pass left for the next, its budget spent or a frame held up (mayStart): reads not started, writes
    // refused.
    [[nodiscard]] std::uint32_t leftToNext() const { return leftToNext_; }

    // A write the pass may not start (mayStart): counted, and the frame stays with the driver for the next pass.
    [[nodiscard]] bool refuseWrite() {
        if(admits(Chain::transmit)) { return false; }
        ++leftToNext_;
        return true;
    }

    // And on a medium (DeviceSpec::medium), while the chip's transmit memory has no room for a full frame at `now`:
    // counted as a wait for room, and the frame stays with the driver.
    [[nodiscard]] bool refuseWrite(time_point now) {
        if(spec_.creditFrames != 0 && written_ >= creditEnd_) {
            ++creditWaits_;
            return true;
        }
        if(spec_.medium != nullptr && spec_.txFrames != 0 && transmitFull(now)) {
            ++txWaits_;
            return true;
        }
        return refuseWrite();
    }

    // A frame written and not yet sent (SendWait::nextPass) stays the driver's oldest staged one until it is: the
    // CH390's takes it out of the ring behind the request that sends it (Ch390Raw.hpp txCommitted), and until then it
    // counts for whoever asks how many are staged. So does one the queue's 1 ms ended in the middle of: its last steps
    // are the next pass's.
    [[nodiscard]] bool holdsFront() const {
        return spec_.sendFirst && (!held_.empty() || frontOpen_);
    }

    // True once after such a frame was sent: it leaves the ring now.
    [[nodiscard]] bool released() { return std::exchange(released_, false); }

    // Frames written before the pass read anything (DeviceIo::sendFirst).
    [[nodiscard]] std::uint32_t sentFirst() const { return sentFirst_; }

    void countSentFirst() { ++sentFirst_; }

    // With chains, what the link has staged goes before every new receive chain of the pass, as before the pass's
    // first (DeviceIo::sendFirst): the drivers' loop takes transmit first whenever a frame is staged, each time it
    // starts a chain. Set for one pass.
    void stagedFirst(std::function<void()> write) { staged_ = std::move(write); }

    // Octets of the ring taken by frames waiting or read in a batch not yet over.
    [[nodiscard]] std::size_t ringHeld() const { return ringHeld_; }

    // Whether a receive turn goes before what is staged (DeviceSpec::receiveEvery).
    [[nodiscard]] bool receiveDue(time_point now) const {
        return spec_.receiveEvery != std::chrono::nanoseconds{}
            && now - lastTurn_ >= spec_.receiveEvery;
    }

    // Whether the turn that reads the chip's status goes before what is staged (DeviceSpec::statusEvery).
    [[nodiscard]] bool statusDue(time_point now) const {
        return spec_.statusEvery != std::chrono::nanoseconds{}
            && now - lastStatus_ >= spec_.statusEvery;
    }

    [[nodiscard]] bool turnDue(time_point now) const { return receiveDue(now) || statusDue(now); }

    // The link's stack sets `held` where it holds a source back; a turn that is due clears it.
    void sourceOf(bool& held) { sourceHeld_ = &held; }

    // Whether a batch starts the interval to the next turn anew (HostContext::countsAsTurn).
    [[nodiscard]] bool countsAsTurn(bool due) {
        if(sourceHeld_ == nullptr) { return true; }
        if(due) { *sourceHeld_ = false; }
        return !*sourceHeld_;
    }

    // Frames read out of the ring.
    [[nodiscard]] std::uint32_t framesRead() const { return framesRead_; }

    // The most chip work one pass did.
    [[nodiscard]] std::chrono::nanoseconds longestPass() const { return longestPass_; }

    // The driver takes the chip through a reset and its bring-up, which ends at `until` (a silent link's verdict,
    // LinkSilence.hpp): what the ring and the transmit memory hold is gone, and until then nothing arrives.
    void restart(time_point until) {
        ring_.clear();
        ringHeld_  = 0;
        batchHeld_ = 0;
        readsLeft_ = 0;
        chain_     = Chain::none;
        cutNow_    = false;
        carry_     = {};
        held_.clear();
        released_ = frontOpen_ = false;
        outbox_.clear();
        onLine_.clear();
        lineFree_  = until;
        busyUntil_ = until;
        deafUntil_ = until;
    }

    // A frame arrived at the chip: into the ring, or dropped when it does not fit.
    void arrive(std::span<std::byte const> frame) {
        if(Clock::now() < deafUntil_) { return; }
        std::size_t const takes = ringTakes(frame);
        if(spec_.ringBytes != 0 && ringHeld_ + takes > spec_.ringBytes) {
            ++ringDrops_;
            return;
        }
        ringHeld_ += takes;
        ring_.emplace_back(frame.begin(), frame.end());
    }

    // The next frame out of the ring into `into` (cut to its size), its length; nothing when the pass may read no more
    // or the ring is empty.
    [[nodiscard]] std::optional<std::size_t> take(time_point           now,
                                                  std::span<std::byte> into) {
        if(!inPass_) { return std::nullopt; }
        if(ring_.empty()) {
            endBatch();
            if(turnDue(now)) { take(now, spec_.perEmptyTurn); }
            if(statusDue(now)) { lastStatus_ = now; }
            lastTurn_ = now;
            if(creditOwed(now) && admits(Chain::receive)) {
                // The chip's frame of the header alone: a read over the bus, and nothing for the stack.
                ++creditReads_;
                take(now,
                     spec_.byteTime * static_cast<std::int64_t>(creditHeaderBytes) + spec_.perRead);
                learnCredit(now);
            }
            return std::nullopt;
        }
        if(chains() && chain_ != Chain::receive && staged_ && !turnDue(now)) { staged_(); }
        if(!admits(Chain::receive)) {
            ++leftToNext_;
            return std::nullopt;
        }
        if(readsLeft_ == 0) {
            // With a budget the pass goes on with the next batch; without, a pass reads one.
            if(spec_.passBudget == std::chrono::nanoseconds{}) { return std::nullopt; }
            readsLeft_ = spec_.readBatch;
        }
        if(chain_ != Chain::receive) {
            bool const due = receiveDue(now);
            if(countsAsTurn(due)) { lastTurn_ = now; }
            if(statusDue(now)) { lastStatus_ = now; }
            open(Chain::receive);
            if(due) { readsLeft_ = std::max(readsLeft_, ring_.size()); }
        }
        ++framesRead_;
        auto const&       frame = ring_.front();
        std::size_t const count = std::min(frame.size(), into.size());
        std::copy_n(frame.begin(), count, into.begin());
        charge(now, std::span<std::byte const>{frame});
        learnCredit(now);
        std::size_t const takes = ringTakes(frame);
        if(spec_.freeAtBatchEnd) {
            batchHeld_ += takes;
        } else {
            ringHeld_ -= takes;
        }
        ring_.pop_front();
        if(readsLeft_ == 0) { endBatch(); }
        return count;
    }

    // A frame read out of the ring: its octets and its record over the bus.
    // The octets first, then the frame's delivery (its onFrame, the record's pointer): what a cut in the octets leaves
    // to the next call (Part).
    void charge(time_point                 now,
                std::span<std::byte const> frame) {
        if(readsLeft_ != 0) { --readsLeft_; }
        take(now,
             spec_.byteTime * static_cast<std::int64_t>(frame.size() + spec_.recordBytes),
             Part::transfer);
        bool const octets = carriesOctets(frame);
        take(now,
             spec_.perRead + (octets ? spec_.perSegmentDelivered : std::chrono::nanoseconds{}));
        if(octets) { take(now, spec_.perSegmentReceived, Part::pass); }
    }

    // A frame handed to the chip: written over the bus once the chip's transmit memory has room (the oldest frame in
    // it out on the line), and on the line once that is free.
    void write(time_point                 now,
               std::span<std::byte const> frame) {
        if(inPass_) {
            open(Chain::transmit);
            ++chainFrames_;
        }
        ++written_;
        auto const start
          = std::max(busyUntil_, now - std::chrono::duration_cast<typename Clock::duration>(lag_));
        std::erase_if(onLine_, [&](time_point done) { return done <= start; });
        if(spec_.medium == nullptr && spec_.txFrames != 0 && onLine_.size() >= spec_.txFrames) {
            auto const room   = *std::ranges::min_element(onLine_);
            auto const waited = std::chrono::duration_cast<std::chrono::nanoseconds>(room - start);
            ++txWaits_;
            txWaited_ += waited;
            take(now, waited + spec_.perTxPoll);
            std::erase_if(onLine_, [&](time_point done) { return done <= room; });
        }
        take(now, spec_.byteTime * static_cast<std::int64_t>(frame.size()), Part::transfer);
        take(now, spec_.perWrite);
        // The stack built the segment before it staged it, outside the transmit chain: the pass's time, not the
        // chain's.
        if(carriesOctets(frame)) { take(now, spec_.perSegmentSent, Part::pass); }
        if(isDatagram(frame)) {
            take(now, spec_.perDatagramOctet * static_cast<std::int64_t>(frame.size()), Part::pass);
        }
        if(spec_.medium == nullptr && spec_.sendWait != SendWait::none
           && (lineFree_ > busyUntil_ || !held_.empty()))
        {
            // Written behind the frame on the line; sent when that one is out.
            ++sendOkWaits_;
            if(spec_.sendWait == SendWait::nextPass) {
                held_.emplace_back(frame.begin(), frame.end());
                // Its chain waits on it: carried into the next pass.
                if(inPass_ && chains()) { cutNow_ = true; }
                return;
            }
            // The driver reads the status until it says so.
            auto const waited
              = std::chrono::duration_cast<std::chrono::nanoseconds>(lineFree_ - busyUntil_);
            sendOkWaited_ += waited;
            take(now, waited + spec_.perTxPoll);
        }
        send(std::span<std::byte const>{frame});
        frontOpen_ = inPass_ && pastCut_;
        endTransmitChainIfFull();
        // And the rest of its chain, if any is left to it: cut here, not at the next frame.
        if(frontOpen_ && chain_ == Chain::transmit) { (void)admits(Chain::transmit); }
    }

    // Each frame whose bus time is over, in the order written.
    template<typename Hand>
    void flush(time_point now,
               Hand&&     hand) {
        if(spec_.medium != nullptr) {
            spec_.medium->through(
              spec_.mediumSide,
              now.time_since_epoch(),
              [&](std::span<std::byte const> frame, std::chrono::nanoseconds) { hand(frame); });
            return;
        }
        while(!outbox_.empty() && outbox_.front().at <= now) {
            hand(std::span<std::byte const>{outbox_.front().frame});
            outbox_.pop_front();
        }
    }

    // An IPv4 TCP segment with octets: Ethernet type 0800 at 12, IP header length at 14, total length at 16,
    // protocol at 23, the TCP header's length at 12 of it (RFC 791, RFC 9293 section 3.1).
    [[nodiscard]] static bool carriesOctets(std::span<std::byte const> frame) {
        if(frame.size() < 54 || frame[12] != std::byte{0x08} || frame[13] != std::byte{0x00}
           || frame[23] != std::byte{6})
        {
            return false;
        }
        auto const at
          = [&](std::size_t index) { return std::to_integer<std::size_t>(frame[index]); };
        std::size_t const ipHeader = (at(14) & 0x0FU) * 4U;
        std::size_t const total    = (at(16) << 8U) | at(17);
        std::size_t const tcpAt    = 14 + ipHeader;
        if(frame.size() < tcpAt + 13) { return false; }
        std::size_t const tcpHeader = (at(tcpAt + 12) >> 4U) * 4U;
        return total > ipHeader + tcpHeader;
    }

    // A UDP datagram over IPv4 (RFC 791, protocol 17).
    [[nodiscard]] static bool isDatagram(std::span<std::byte const> frame) {
        return frame.size() > 23 && frame[12] == std::byte{0x08} && frame[13] == std::byte{0x00}
            && frame[23] == std::byte{17};
    }

private:
    // What a cost is to the command queue's call (chainCut): a step of the chain - its requests and continuations, the
    // queue's 1 ms ends between two of them -, a transfer of a frame's octets - one request: the 1 ms ends the call's
    // wait on it, and the master goes on with it while the application has its turn; the next call waits for what is
    // left -, or the pass's own work outside the chain.
    enum class Part : std::uint8_t { step, transfer, pass };

    // What a frame takes of the ring: its octets and record, in whole buffers where the ring has them.
    // Two answers of a hundred octets filled a memory counted in frames, and the device waited for the line with room
    // for a full frame and more.
    [[nodiscard]] bool transmitFull(time_point now) const {
        auto const at = now.time_since_epoch();
        if(spec_.ringUnit == 0) {
            return spec_.medium->pending(spec_.mediumSide, at) >= spec_.txFrames;
        }
        std::size_t const full = (fullFrame + spec_.ringUnit - 1) / spec_.ringUnit * spec_.ringUnit;
        return spec_.medium->pendingOctets(spec_.mediumSide, at, spec_.ringUnit) + full
             > spec_.txFrames * full;
    }

    static constexpr std::size_t fullFrame = 1514;

    [[nodiscard]] std::size_t ringTakes(std::span<std::byte const> frame) const {
        std::size_t const octets = frame.size() + spec_.recordBytes;
        if(spec_.ringUnit == 0) { return octets; }
        return (octets + spec_.ringUnit - 1) / spec_.ringUnit * spec_.ringUnit;
    }

    void take(time_point               now,
              std::chrono::nanoseconds cost,
              Part                     part = Part::step) {
        if(inPass_ && world_ && part == Part::pass) {
            // Behind the chip's work, not between two of its frames nor in its budget: passed() takes it.
            passOutside_ += cost;
            return;
        }
        auto const from
          = std::max(busyUntil_, now - std::chrono::duration_cast<typename Clock::duration>(lag_));
        busyUntil_ = from + std::chrono::duration_cast<typename Clock::duration>(cost);
        busy_ += cost;
        if(inPass_) {
            passSpent_ += cost;
            longestPass_ = std::max(longestPass_, passSpent_);
            if(part == Part::pass) { passOutside_ += cost; }
            if(part != Part::pass) {
                bool const under = chainSpent_ < spec_.chainCut;
                chainSpent_ += cost;
                if(chains() && chain_ != Chain::none && under && chainSpent_ >= spec_.chainCut) {
                    // The call's 1 ms ran out in this cost: the rest of a step is the next call's; of a transfer,
                    // what the master has not moved by itself while the application had its turn (passed()).
                    ++driverChainCuts_;
                    pastCut_ = true;
                    if(part == Part::transfer) {
                        transferLeft_ = chainSpent_ - spec_.chainCut;
                    } else {
                        carry_ = chainSpent_ - spec_.chainCut;
                    }
                } else if(chains() && chain_ != Chain::none && !under) {
                    carry_ += cost;
                }
            }
        }
    }

    enum class Chain : std::uint8_t { none, receive, transmit };

    [[nodiscard]] bool chains() const { return spec_.chainCut != std::chrono::nanoseconds{}; }

    [[nodiscard]] bool budgetLeft() const {
        return spec_.passBudget == std::chrono::nanoseconds{} || passSpent_ < spec_.passBudget;
    }

    // Whether the pass may go on with a frame of `kind`: one more of the chain under way - with chains, until the
    // command queue's budget cuts it - or the first of a new chain, while the pass's budget lasts and no chain from
    // the last pass is still open.
    [[nodiscard]] bool admits(Chain kind) {
        if(!inPass_) { return true; }
        if(!held_.empty() || cutNow_) { return false; }
        if(chains() && chain_ == kind) {
            if(chainSpent_ < spec_.chainCut) { return true; }
            cutNow_ = true;
            ++chainsCut_;
            return false;
        }
        // The call that crossed its 1 ms - in the chain's last frame too - left steps queued: the pass is over.
        if(pastCut_) { return false; }
        if(chain_ != Chain::none && carried_) { return false; }
        return budgetLeft();
    }

    // The frame starts or goes on with a chain of `kind`.
    void open(Chain kind) {
        if(chain_ == kind) { return; }
        if(kind == Chain::receive && spec_.batchOfItsStart) {
            readsLeft_ = std::min(readsLeft_, ring_.size());
        }
        chain_       = kind;
        carried_     = false;
        chainSpent_  = {};
        chainFrames_ = 0;
    }

    void endTransmitChainIfFull() {
        if(inPass_ && chain_ == Chain::transmit && spec_.txChain != 0
           && chainFrames_ >= spec_.txChain)
        {
            chain_ = Chain::none;
        }
    }

    // A written frame onto the line once the bus is done with it and the line is free.
    void send(std::span<std::byte const> frame) {
        ++sent_;
        if(spec_.medium != nullptr) {
            spec_.medium->submit(spec_.mediumSide,
                                 busyUntil_.time_since_epoch(),
                                 std::vector<std::byte>(frame.begin(), frame.end()));
            return;
        }
        auto const leaves = std::max(busyUntil_, lineFree_);
        lineFree_
          = leaves
          + std::chrono::duration_cast<typename Clock::duration>(
              spec_.lineByteTime * static_cast<std::int64_t>(frame.size() + lineOverheadBytes));
        onLine_.push_back(lineFree_);
        if(spec_.creditFrames != 0) { lineDone_.push_back(lineFree_); }
        outbox_.push_back({leaves, std::vector<std::byte>(frame.begin(), frame.end())});
    }

    // At the start of a pass the driver looks at the transmit status again for the frame it held (SendWait::nextPass)
    // and sends it if the one before is out; if not, it looks again in the next pass, and this one starts nothing.
    void commitHeld(time_point now) {
        if(held_.empty()) { return; }
        take(now, spec_.perTxPoll);
        if(lineFree_ > busyUntil_) {
            if(chains()) { cutNow_ = true; }
            return;
        }
        send(std::span<std::byte const>{held_.front()});
        held_.pop_front();
        released_ = true;
        endTransmitChainIfFull();
    }

    // SDPCM's header: twelve octets (Cyw43Ll.hpp SdpcmHeader).
    static constexpr std::size_t creditHeaderBytes = 12;

    // The frames the chip has sent on by `now`: its transmit buffers they held are free, the credit for them granted.
    [[nodiscard]] std::size_t sentOn(time_point now) {
        if(spec_.medium != nullptr) {
            return sent_ - spec_.medium->pending(spec_.mediumSide, now.time_since_epoch());
        }
        while(!lineDone_.empty() && lineDone_.front() <= now) {
            lineDone_.pop_front();
            ++lineSent_;
        }
        return lineSent_;
    }

    // The host is out of credit and the chip has granted more than it last told: it has a frame of the header alone.
    [[nodiscard]] bool creditOwed(time_point now) {
        return spec_.creditFrames != 0 && written_ >= creditEnd_
            && sentOn(now) + spec_.creditFrames > creditEnd_;
    }

    // A frame read from the chip: its header carries the credit as far as the chip grants it now.
    void learnCredit(time_point now) {
        if(spec_.creditFrames == 0) { return; }
        creditEnd_ = std::max(creditEnd_, sentOn(now) + spec_.creditFrames);
    }

    // The batch is over: the driver writes the ring's read pointer, the room its frames took is the chip's again.
    void endBatch() {
        ringHeld_ -= batchHeld_;
        batchHeld_ = 0;
        if(chain_ == Chain::receive) { chain_ = Chain::none; }
    }

    struct Pending {
        time_point             at;
        std::vector<std::byte> frame;
    };

    DeviceSpec                         spec_;
    std::deque<std::vector<std::byte>> ring_{};
    std::size_t                        ringHeld_{};
    std::uint32_t                      ringDrops_{};
    std::uint32_t                      framesRead_{};
    std::chrono::nanoseconds           longestPass_{};
    time_point                         lastTurn_{};     // when the last receive turn began
    time_point                         lastStatus_{};   // when the last status turn began
    time_point                         deafUntil_{};    // a bring-up under way ends (restart)
    time_point                         busyUntil_{};
    std::chrono::nanoseconds           lag_{};
    std::chrono::nanoseconds           busy_{};
    std::deque<Pending>                outbox_{};
    std::vector<time_point>  onLine_{};   // when each frame in the chip's transmit memory is out
    time_point               lineFree_{};
    std::uint32_t            txWaits_{};
    std::chrono::nanoseconds txWaited_{};
    std::size_t              readsLeft_{};
    bool                     inPass_{false};
    std::chrono::nanoseconds passSpent_{};
    std::size_t batchHeld_{};   // octets of the ring the batch under way read and holds
    std::deque<std::vector<std::byte>>
                             held_{};   // written, sent in a later pass (SendWait::nextPass)
    bool                     released_{false};
    bool                     frontOpen_{false};
    std::uint32_t            sendOkWaits_{};
    std::chrono::nanoseconds sendOkWaited_{};
    std::uint32_t            leftToNext_{};
    std::uint32_t            sentFirst_{};
    Chain chain_{Chain::none};   // the chain under way, or cut or held and carried over
    bool  carried_{false};       // it came from the last pass and has to end first
    bool* sourceHeld_{nullptr};
    bool  cutNow_{false};    // this pass cut or held a chain: it starts nothing more
    bool  pastCut_{false};   // a call of the queue in this pass ran past its 1 ms: no new chain
    std::chrono::nanoseconds chainSpent_{};   // its work in this pass's call of the queue
    std::chrono::nanoseconds carry_{};        // its work past the call's 1 ms, the next call's
    std::chrono::nanoseconds
      transferLeft_{};   // of a transfer the 1 ms cut, before the application's turn
    std::chrono::nanoseconds passOutside_{};   // this pass's work outside the chain (Part::pass)
    std::size_t              chainFrames_{};
    std::uint32_t            chainsCut_{};
    std::uint32_t            driverChainCuts_{};
    std::function<void()>    staged_;   // the link's staged frames written (stagedFirst), in a pass
    std::function<void()>    told_;     // between two frames of a pass (betweenFrames)
    std::uint32_t            toldFrames_{};   // frames read when it was last called
    std::function<void(time_point)> world_;   // the time goes on while the bus is busy (meanwhile)
    // The bus credit (DeviceSpec::creditFrames): frames written and sent on, how far the host's credit reaches.
    std::size_t            written_{};
    std::size_t            sent_{};
    std::size_t            creditEnd_{};
    std::deque<time_point> lineDone_{};   // when each frame sent on its own line is through
    std::size_t            lineSent_{};
    std::uint32_t          creditWaits_{};
    std::uint32_t          creditReads_{};
};

// The Io of a device's link, in front of `Inner`, the descriptor's own: for a descriptor attached to a device, what
// waits there goes into the device's ring, the link reads out of the ring only in a pass (EAGAIN otherwise, as a
// driver that has not got to the chip), a write is taken at once and leaves after its bus time (flush). Other
// descriptors go straight through.
template<typename Clock, typename Inner>
struct DeviceIo {
    static int pair(std::array<int,
                               2>& ends) {
        return Inner::pair(ends);
    }

    // `descriptor` (the link's end) goes through `device` from now on.
    static void attach(int            descriptor,
                       Device<Clock>& device) {
        devices()[descriptor] = &device;
    }

    static void detach(int descriptor) { devices().erase(descriptor); }

    static ssize_t read(int                  descriptor,
                        std::span<std::byte> into) {
        Device<Clock>* const device = find(descriptor);
        if(device == nullptr) { return Inner::read(descriptor, into); }
        device->catchUp();
        if(device->toldOfFrame()) { device->catchUp(); }
        pump(descriptor, *device);
        if(device->wroteBetweenChains()) {
            device->catchUp();
            pump(descriptor, *device);
        }
        if(auto const count = device->take(Clock::now(), into)) {
            return static_cast<ssize_t>(*count);
        }
        errno = EAGAIN;
        return -1;
    }

    static ssize_t write(int                        descriptor,
                         std::span<std::byte const> from) {
        Device<Clock>* const device = find(descriptor);
        if(device == nullptr) { return Inner::write(descriptor, from); }
        if(device->refuseWrite(Clock::now())) {
            errno = EAGAIN;
            return -1;
        }
        device->write(Clock::now(), from);
        if(device->holdsFront()) {
            errno = EAGAIN;
            return -1;
        }
        return static_cast<ssize_t>(from.size());
    }

    // At the start of a pass, before the link reads: what `link` staged before it (its txStage), written first while
    // the pass's budget lets it, each frame shown to its observer as `out` - the board's loop sends before it
    // receives. Nothing where the device does not send first (DeviceSpec::sendFirst).
    template<typename Link,
             typename Direction>
    static void sendFirst(int       descriptor,
                          Link&     link,
                          Direction out) {
        Device<Clock>* const device = find(descriptor);
        if(device == nullptr || !device->spec().sendFirst) { return; }
        if(auto* const frame = device->released() ? link.txStage.front() : nullptr) {
            link.observer(frame->data(), out);
            link.txStage.pop();
        }
        // A link of a test's own may have no stack behind it.
        if constexpr(requires { link.host.sourceHeld; }) { device->sourceOf(link.host.sourceHeld); }
        if(!device->turnDue(Clock::now())) {
            writeStaged(*device, link, out);
        } else if(device->transmitting()) {
            writeStaged(*device, link, out, true);
        }
        device->stagedFirst([device, &link, out] { writeStaged(*device, link, out); });
    }

    // What `link` has staged, while the device takes it; `onlyItsChain`: no more than the chain under way.
    template<typename Link,
             typename Direction>
    static void writeStaged(Device<Clock>& device,
                            Link&          link,
                            Direction      out,
                            bool           onlyItsChain = false) {
        while(auto* const frame = link.txStage.front()) {
            if(onlyItsChain && !device.transmitting()) { return; }
            if(device.refuseWrite(Clock::now())) { return; }
            auto const bytes = frame->data();
            device.write(Clock::now(), bytes);
            device.countSentFirst();
            if(device.holdsFront()) { return; }
            link.observer(bytes, out);
            link.txStage.pop();
        }
        device.transmitDrained();
    }

    // What arrived for `descriptor`'s device into its ring, and the frames whose bus time has come onto the wire:
    // before every pass of the wire, so that the ring fills in the order the frames arrive.
    static void flush(int descriptor) {
        Device<Clock>* const device = find(descriptor);
        if(device == nullptr) { return; }
        pump(descriptor, *device);
        device->flush(Clock::now(), [&](std::span<std::byte const> frame) {
            (void)Inner::write(descriptor, frame);
        });
    }

    static void close(int descriptor) {
        detach(descriptor);
        Inner::close(descriptor);
    }

private:
    static void pump(int            descriptor,
                     Device<Clock>& device) {
        std::array<std::byte, 2048> frame{};
        for(;;) {
            auto const count = Inner::read(descriptor, std::span<std::byte>{frame});
            if(count <= 0) { return; }
            device.arrive(std::span<std::byte const>{frame}.first(static_cast<std::size_t>(count)));
        }
    }

    [[nodiscard]] static std::map<int,
                                  Device<Clock>*>&
    devices() {
        static std::map<int, Device<Clock>*> attached;
        return attached;
    }

    [[nodiscard]] static Device<Clock>* find(int descriptor) {
        auto const found = devices().find(descriptor);
        return found == devices().end() ? nullptr : found->second;
    }
};

}   // namespace NetSim

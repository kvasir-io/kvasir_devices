#pragma once
// Outbound frame queue shared by every link driver.
//
// It decouples the synchronous protocol code (which builds a frame and wants
// an immediate accepted/rejected answer) from the asynchronous bus engine
// (which drains frames as the hardware allows). Frames are held as owning
// pool packets, so queueing is a pointer move and nothing is copied on the
// way to the wire.
//
// A full ring is not an error: push() returning false is the backpressure
// signal the stack expects ("not sent" - TCP retransmits, UDP drops).

#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Packet.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace Kvasir::Net {

template<NetTraitsLike Traits, std::size_t Capacity = Traits::txStagingFrames>
class TxStagingRing {
    static_assert(Capacity > 0,
                  "a staging ring needs at least one slot");

public:
    using Frame = Packet<Traits>;

    // Take ownership of a frame. False means the ring is full; the frame was
    // NOT moved from, so the caller still owns it and may retry later.
    [[nodiscard]] bool push(Frame&& frame) {
        // Report full without being full.
        //
        // This started out in front(), refusing to hand the bus anything so the
        // ring would fill behind it, and that does not work: with nothing being
        // transmitted the peer stops acknowledging, TCP's window closes, and the
        // data waits in the connection's send queue instead. The ring never
        // fills. Measured - the fault fired twenty thousand times and neither
        // `drv.tx_drops` nor `net.tcp_send_backpressure` moved at all.
        //
        // What has to be exercised is not the ring's bookkeeping but every
        // CALLER that discovers a full one: the SYN-ACK that cannot be sent, the
        // retransmission with nowhere to go. Saying "full" here is exactly that
        // condition, and it is deterministic instead of depending on whether
        // enough traffic happened to be in flight.
        if(FaultInjectorT<Traits::faultInjection>::instance().fire(FaultKind::stageOverflow)) {
            return false;
        }
        if(full()) { return false; }
        slots_[(head_ + count_) % Capacity] = std::move(frame);
        ++count_;
        return true;
    }

    // The frame the bus should transmit next, or nullptr when idle. Stays
    // valid (and owned by the ring) until pop().
    [[NET_WARM]] [[nodiscard]] Frame* front() { return count_ != 0 ? &slots_[head_] : nullptr; }

    // The front is on its way: its octets are read from the packet while the main loop runs on, or part of it is out.
    // It stays until pop(). A driver that hands a frame over whole, within one call, never says so.
    void begin() { begun_ = true; }

    // Release the transmitted frame back to the pool.
    void pop() {
        if(count_ == 0) { return; }
        slots_[head_].reset();
        begun_ = false;
        step();
        if(emptied_ != 0) { passEmptied(); }
    }

    // Drops the frames `unwanted` names, but a front that has begun, and says how many. Their packets are free at once;
    // a place behind a frame that stays is free when that one leaves, for the numbers of the others hold.
    template<typename Unwanted>
    [[nodiscard]] [[NET_COLD]] std::size_t drop(Unwanted&& unwanted) {
        std::size_t dropped = 0;
        for(std::size_t i = begun_ ? 1 : 0; i < count_; ++i) {
            auto& slot = slots_[(head_ + i) % Capacity];
            if(slot && unwanted(std::span<std::byte const>{slot.data()})) {
                slot.reset();
                ++dropped;
            }
        }
        emptied_ += dropped;
        passEmptied();
        return dropped;
    }

    // Drop everything (link reset / chip restart), and say how many frames that was. push() took each of them, so
    // its sender was told "sent": nothing but the driver's count (`stage_lost`) says they never reached the wire.
    [[nodiscard]] [[NET_COLD]] std::size_t clear() {
        std::size_t held = 0;
        for(auto& slot : slots_) {
            held += slot ? 1U : 0U;
            slot.reset();
        }
        left_ += static_cast<std::uint32_t>(count_);
        head_    = 0;
        count_   = 0;
        begun_   = false;
        emptied_ = 0;
        return held;
    }

    [[nodiscard]] std::size_t size() const { return count_; }

    [[nodiscard]] bool empty() const { return count_ == 0; }

    [[nodiscard]] bool full() const { return count_ >= Capacity; }

    [[nodiscard]] static constexpr std::size_t capacity() { return Capacity; }

    // Frames have numbers, counted as they are pushed, from 1: the newest one's, and that of the last one that left.
    [[nodiscard]] std::uint32_t newest() const {
        return left_ + static_cast<std::uint32_t>(count_);
    }

    [[nodiscard]] std::uint32_t left() const { return left_; }

    [[nodiscard]] bool hasLeft(std::uint32_t number) const {
        return static_cast<std::int32_t>(left_ - number) >= 0;
    }

    // The newest frame takes the place of the older one `number`, which is dropped and its packet free. False, and
    // nothing changes, when that one has left - or is the front, which a driver may have begun with: its bytes go to
    // the chip while the main loop runs on (W5500, CH390: until pop()), or part of it is out (LAN8651: chunk by chunk).
    [[nodiscard]] bool supersede(std::uint32_t number) {
        std::uint32_t const behind = number - left_ - 1U;
        if(behind == 0 || behind >= count_) { return false; }
        slots_[(head_ + behind) % Capacity] = std::move(slots_[(head_ + count_ - 1) % Capacity]);
        --count_;
        return true;
    }

private:
    [[gnu::always_inline]] void step() {
        head_ = (head_ + 1) % Capacity;
        --count_;
        ++left_;
    }

    // The front is a frame, or there is none.
    [[NET_COLD]] void passEmptied() {
        while(count_ != 0 && !slots_[head_]) {
            step();
            --emptied_;
        }
    }

    std::array<Frame, Capacity> slots_{};
    std::size_t                 head_{0};
    std::size_t                 count_{0};
    std::uint32_t               left_{0};   // frames popped or dropped
    // Places whose frame was dropped behind one that stays.
    std::size_t emptied_{0};
    bool        begun_{false};
};

}   // namespace Kvasir::Net

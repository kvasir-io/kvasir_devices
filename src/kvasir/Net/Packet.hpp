#pragma once
// Zero-copy packet buffers for the software TCP/IP stack.
//
// A PacketPool<Traits> owns a fixed set of frame-sized slots; a Packet<Traits> is a move-only
// RAII handle to one slot. Whoever holds the Packet<Traits> owns the memory; letting
// it go out of scope returns the slot to the pool. There is no dynamic
// allocation and no reference counting - ownership moves, it is never shared.
//
// A Packet<Traits> is a *window* [offset, offset+len) into its slot. The space in
// front of the window (headroom) lets each layer prepend its header in place
// - UDP, then IP, then Ethernet, then the link driver - so a datagram is
// written once by the application and never copied again on its way to the
// wire. On receive the driver reads the bus data straight into a slot and the
// stack narrows the window down to the payload, so the application reads the
// bytes the DMA wrote. A received Packet<Traits> can be sent straight back (echo):
// the stripped headers become the headroom for the reply's headers.
//
// Single-context use only (the main poll loop) - not interrupt-safe.

#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <utility>

#ifdef __SANITIZE_ADDRESS__
    #include <sanitizer/asan_interface.h>
#endif

namespace Kvasir::Net {

// Does `inner` lie entirely inside `outer`? This is how a layer decides
// whether a payload still lives in the packet that carried it (zero-copy) or
// was rebuilt elsewhere (reassembly buffer) and must be copied. std::less_equal
// because raw >=/<= on pointers into unrelated objects is unspecified - and
// unrelated is exactly the case being detected.
[[nodiscard]] constexpr bool spanContains(std::span<std::byte const> outer,
                                          std::span<std::byte const> inner) {
    return std::less_equal<>{}(outer.data(), inner.data())
        && std::less_equal<>{}(inner.data() + inner.size(), outer.data() + outer.size());
}

template<NetTraitsLike Traits>
class PacketPool;

template<NetTraitsLike Traits = DefaultNetTraits>
class [[nodiscard]] Packet {
public:
    Packet() = default;

    Packet(Packet&& other) noexcept
      : pool_{std::exchange(other.pool_,
                            nullptr)}
      , slot_{other.slot_}
      , offset_{other.offset_}
      , len_{other.len_} {}

    [[NET_HOT]] Packet& operator=(Packet&& other) noexcept {
        if(this != &other) {
            reset();
            pool_   = std::exchange(other.pool_, nullptr);
            slot_   = other.slot_;
            offset_ = other.offset_;
            len_    = other.len_;
        }
        return *this;
    }

    Packet(Packet const&)            = delete;
    Packet& operator=(Packet const&) = delete;

    ~Packet() { reset(); }

    // give the slot back to the pool
    [[NET_HOT]] void reset();

    [[nodiscard]] explicit operator bool() const { return pool_ != nullptr; }

    [[NET_HOT]] [[nodiscard]] std::span<std::byte>       data();
    [[NET_HOT]] [[nodiscard]] std::span<std::byte const> data() const;

    [[nodiscard]] std::size_t size() const { return len_; }

    [[nodiscard]] std::size_t headroom() const { return offset_; }

    [[nodiscard]] std::size_t tailroom() const;

    // Grow the window at the front (for prepending a header in place).
    [[nodiscard]] [[NET_HOT]] bool prepend(std::size_t bytes) {
        if(!*this || bytes > offset_) { return false; }
        offset_ -= static_cast<std::uint16_t>(bytes);
        len_ += static_cast<std::uint16_t>(bytes);
        return true;
    }

    // Drop bytes at the front (headers that have been consumed).
    void remove_prefix(std::size_t bytes) {
        bytes = std::min<std::size_t>(bytes, len_);
        offset_ += static_cast<std::uint16_t>(bytes);
        len_ -= static_cast<std::uint16_t>(bytes);
    }

    // Reduce the window to the first n bytes.
    void shrink(std::size_t bytes) {
        if(bytes < len_) { len_ = static_cast<std::uint16_t>(bytes); }
    }

    // Grow the window at the back (into the tailroom).
    [[nodiscard]] bool append(std::size_t bytes) {
        if(!*this || bytes > tailroom()) { return false; }
        len_ += static_cast<std::uint16_t>(bytes);
        return true;
    }

    // The whole slot, and explicit window placement within it. For drivers
    // that DMA bus data into the slot and then mark where the frame sits.
    [[nodiscard]] std::span<std::byte> storage();

    void view(std::size_t offset,
              std::size_t len);

private:
    friend class PacketPool<Traits>;

    Packet(PacketPool<Traits>& pool,
           std::uint16_t       slot,
           std::uint16_t       offset,
           std::uint16_t       len)
      : pool_{&pool}
      , slot_{slot}
      , offset_{offset}
      , len_{len} {}

    PacketPool<Traits>* pool_{};
    std::uint16_t       slot_{};
    std::uint16_t       offset_{};
    std::uint16_t       len_{};
};

// Stands in for a metric member when metrics are off, so it costs nothing.
// Tagged because two adjacent [[no_unique_address]] members of the SAME empty
// type need distinct addresses - a distinct tag per member keeps them all
// elidable. Replaces what used to be one hand-written struct per member.
template<std::uint8_t Tag>
struct AbsentMetric {};

template<NetTraitsLike Traits = DefaultNetTraits>
class PacketPool {
public:
    // Three slot classes.
    //
    // Almost everything the stack handles is one Ethernet frame - but only
    // "almost", and it misses in both directions.
    //
    // Upwards: a *reassembled* datagram is delivered in a pool packet and can
    // be much larger. Sizing every slot for that exception is what the pool
    // used to do, and it cost (ipReassemblyBytes - ethMtu) on each of them -
    // 32 KiB of a 520 KiB chip for the shipped defaults, to accommodate a case
    // that is rare and already has its own dedicated reassembly buffer.
    //
    // Downwards: most frames carry little or nothing. A pure TCP
    // acknowledgement is 54-74 bytes and is the highest-rate frame on the link
    // during any bulk transfer; ARP, ICMP, DNS, SNTP and PTP all sit under 128.
    // Each of those held a 1536-byte slot and wasted about 1400 bytes of it for
    // as long as it lived.
    //
    // So: a few tiny slots, many small ones, a few large ones. `allocate` picks
    // the smallest class that fits and escalates only when that class is empty,
    // so the classes change which slot a packet comes from and never whether it
    // gets one. Escalation is one-way: a request never takes a slot too small
    // for it, and nothing demotes.
    static constexpr std::size_t tinySlotSize  = Traits::packetHeadroom + Traits::packetTinyBytes;
    static constexpr std::size_t smallSlotSize = Traits::packetHeadroom + Traits::ethMtu;
    static constexpr std::size_t largeSlotSize
      = Traits::packetHeadroom
      + (Traits::ethMtu > Traits::ipReassemblyBytes ? Traits::ethMtu : Traits::ipReassemblyBytes);

    static constexpr std::size_t tinySlots  = Traits::packetTinySlots;
    static constexpr std::size_t smallSlots = Traits::packetPoolSize;
    static constexpr std::size_t largeSlots = Traits::packetLargeSlots;
    static constexpr std::size_t totalSlots = tinySlots + smallSlots + largeSlots;

    // The largest payload the pool can hand out at all.
    static constexpr std::size_t slotSize = largeSlots > 0 ? largeSlotSize : smallSlotSize;

    // A Packet holds its slot index, offset and length in 16 bits each.
    static_assert(
      slotSize <= 0xffff,
      "a packet slot (packetHeadroom + the larger of ethMtu and reassemblyBytes) must stay "
      "below 64 KiB: Packet keeps its offset and length in 16 bits");
    static_assert(totalSlots <= 0xffff,
                  "a pool of more than 65535 slots: Packet keeps its slot index in 16 bits");

    PacketPool() = default;

    PacketPool(PacketPool const&)            = delete;
    PacketPool& operator=(PacketPool const&) = delete;

    // A packet of `size` bytes with `headroom` bytes reserved in front.
    // Returns an empty Packet<Traits> when the pool is exhausted - callers treat that
    // exactly like a full TX queue ("not sent, retry").
    [[NET_HOT]] [[nodiscard]] Packet<Traits> allocate(std::size_t size,
                                                      std::size_t headroom
                                                      = Traits::packetHeadroom) {
        std::size_t const needed = headroom + size;
        if(needed > slotSize) { return {}; }

        // An allocation that fails because the pool is empty, on demand.
        //
        // Every caller of this is supposed to cope with an empty Packet, and
        // "supposed to" is the whole problem: in testing the pool does not run
        // dry, so those branches are written and never taken. Refusing here
        // exercises them without having to generate the load that would empty
        // the pool for real - which on this device also perturbs everything
        // else being measured at the time.
        if(FaultInjectorT<Traits::faultInjection>::instance().fire(FaultKind::poolExhaust)) {
            return {};
        }

        auto const slot = takeSlot(needed);
        if(!slot) { return {}; }
        return Packet<Traits>{*this,
                              *slot,
                              static_cast<std::uint16_t>(headroom),
                              static_cast<std::uint16_t>(size)};
    }

    [[nodiscard]] std::size_t available() const {
        return tiny_.freeCount() + small_.freeCount() + large_.freeCount();
    }

    // Frame slots (small or large) that no receive queue the APPLICATION empties may take: a UDP socket's
    // datagrams, a TCP connection's segments kept in their packets. One for the next frame a driver reads, one for
    // the answer built to it - an ARP reply, an acknowledgement, a DHCP renewal: FrameBuilder asks for a frame.
    // Those queues are sized for bursts and windows, not by the pool - six UDP sockets of sixteen against sixteen
    // slots in Profile::Sensor - and an application that does not read them held every packet there was: the
    // datagrams sat queued and the device answered nothing, its lease ran out. The same two validateTraits leaves
    // the receive path beside a full transmit staging ring. TcpOutOfOrder keeps its own, larger reserve.
    static constexpr std::size_t receiveReserve = 2;

    // Frame slots TCP leaves free when it parks a segment that came out of order (TcpOutOfOrder): transmit needs them
    // more.
    static constexpr std::size_t tcpParkReserve = 6;

    // Frames waiting for the link from which on a datagram the application sends of its own accord is refused
    // (UdpSocketBase::sendTo): what is left of the pool then holds a full queue of arriving datagrams, receiveReserve
    // and tcpParkReserve. Where the pool is too small for that it is a third of the staging ring. A source that sends
    // whenever it may keeps that ring full, and with it most of the pool. The bound is on what waits for the link,
    // which goes by itself - not on the slots left free: those a queue nobody reads, a connection or the application
    // may hold for good, and the source would stand still as long.
    static constexpr std::size_t sourceFrames = [] {
        constexpr std::size_t slots   = Traits::packetPoolSize + Traits::packetLargeSlots;
        constexpr std::size_t others  = Traits::udpRxDatagrams + receiveReserve + tcpParkReserve;
        constexpr std::size_t staging = Traits::txStagingFrames;
        return std::clamp(slots > others ? slots - others : 0, (staging + 2) / 3, staging);
    }();

    // Whether a receive queue may hold one more packet and still leave receiveReserve frame slots free. `taken`:
    // the packet is out of the pool already (the frame a datagram or segment arrived in, kept); otherwise one for
    // `size` bytes would be taken - from a tiny slot when one fits, which leaves the frame slots alone.
    [[nodiscard]] bool leavesReserve(std::size_t size,
                                     bool        taken) const {
        std::size_t const frames = availableFor(Traits::ethMtu);
        if(taken || availableFor(size) > frames) { return frames >= receiveReserve; }
        return frames > receiveReserve;
    }

    // How many free slots could actually serve a request of `size` bytes.
    //
    // `available()` counts every free slot regardless of class, which is the
    // right answer to "is the pool empty" and the WRONG one to "can I still get
    // a buffer for a full segment". Introducing the tiny class turned that
    // difference into a live bug: TcpOutOfOrder keeps a reserve of packets back
    // from parking because "transmit needs them more", and gated it on
    // available(). Sixteen tiny slots inflated that count by sixteen while the
    // class that can hold an MSS-sized segment was nearly empty, so the reserve
    // stopped reserving anything and parking ate the buffers transmit was
    // owed. Any caller asking on behalf of a specific allocation wants this.
    [[nodiscard]] std::size_t availableFor(std::size_t size,
                                           std::size_t headroom = Traits::packetHeadroom) const {
        std::size_t const needed = headroom + size;
        if(needed > slotSize) { return 0; }
        return tiny_.freeFor(needed) + small_.freeFor(needed) + large_.freeFor(needed);
    }

    [[nodiscard]] std::size_t availableTiny() const { return tiny_.freeCount(); }

    [[nodiscard]] std::size_t availableSmall() const { return small_.freeCount(); }

    [[nodiscard]] std::size_t availableLarge() const { return large_.freeCount(); }

    // The most slots of each class ever in use at once, since boot.
    //
    // This exists to size the classes by measurement rather than by argument.
    // `packet_pool_exhausted` only says whether a configuration failed, which
    // is a yes/no long after the fact; the peak says how much of each class was
    // ever actually needed, which is what a sizing decision requires.
    //
    // It follows Traits::metrics, like every other counter in this stack, and
    // for the same reason: `notePeak` runs on EVERY allocation, which is the
    // hottest path there is. Off, the struct is empty, `notePeak` is an empty
    // function and the whole thing costs nothing.
    struct Peak {
        std::uint16_t tiny{};
        std::uint16_t small{};
        std::uint16_t large{};
    };

    [[nodiscard]] Peak peakInUse() const {
        if constexpr(Traits::metrics) {
            return peak_;
        } else {
            return {};
        }
    }

private:
    friend class Packet<Traits>;

#ifdef __SANITIZE_ADDRESS__
    // Under AddressSanitizer a slot carries a guard tail that stays poisoned, and a free slot is poisoned whole
    // (SlotClass::take / release). The slots of a class are one array, so without them a write past a small slot's
    // end landed in its neighbour - another packet's bytes - and ASan saw nothing: the small-slot tailroom bug wrote
    // the CYW43 bus pad there. The tail is at least one 8-byte shadow granule and ends on one, so the next slot
    // starts on a granule of its own; a packet's bytes stay where they are in the slot.
    static constexpr std::size_t asanGranule = 8;

    template<std::size_t N>
    struct alignas(asanGranule) SlotOf {
        std::array<std::byte, N>                                                           bytes;
        std::array<std::byte, asanGranule + (asanGranule - N % asanGranule) % asanGranule> guard;
    };
#else
    template<std::size_t N>
    struct SlotOf {
        alignas(4) std::array<std::byte,
                              N> bytes;
    };
#endif

    // One slot class: its slots, the free list over them, and every operation
    // the pool performs on a class. Storage, depth, escalation, release and
    // bounds are stated here once and only here, so the classes cannot drift
    // apart as they are added to or resized.
    //
    // `First` is where the class starts in the pool-wide index space and the
    // only place that space is translated. A slot index is what a Packet holds;
    // a position in `slots_` never leaves this struct.
    template<std::size_t SlotBytes, std::size_t SlotCount, std::size_t First>
    struct SlotClass {
        // Where the NEXT class starts. The partition of the index space is
        // whatever the classes say it is, and they say it here.
        static constexpr std::size_t end = First + SlotCount;

        SlotClass() {
            for(std::size_t index = 0; index < SlotCount; ++index) {
                freeList_[index] = static_cast<std::uint16_t>(First + index);
            }
            freeCount_ = SlotCount;
#ifdef __SANITIZE_ADDRESS__
            ASAN_POISON_MEMORY_REGION(slots_.data(), sizeof(slots_));
#endif
        }

#ifdef __SANITIZE_ADDRESS__
        // The memory goes back to whoever owns it (a stack frame, the heap) addressable, as it came.
        ~SlotClass() { ASAN_UNPOISON_MEMORY_REGION(slots_.data(), sizeof(slots_)); }

        SlotClass(SlotClass const&)            = delete;
        SlotClass& operator=(SlotClass const&) = delete;
#endif

        // Whether `slot` names one of this class's slots. Unsigned subtraction
        // folds the lower bound into the upper one: an index below `First`
        // wraps to a value far above `SlotCount`.
        [[nodiscard]] static constexpr bool contains(std::uint16_t slot) {
            return static_cast<std::size_t>(slot) - First < SlotCount;
        }

        // A free slot for a request of `needed` bytes, or nothing when this
        // class is too small for the request or has none left. Never a slot
        // smaller than the request - that refusal is the point of the classes.
        [[nodiscard]] std::optional<std::uint16_t> take(std::size_t needed) {
            if(needed > SlotBytes || freeCount_ == 0) { return std::nullopt; }
            auto const slot = freeList_[--freeCount_];
#ifdef __SANITIZE_ADDRESS__
            auto const bytes = bytesOf(slot);
            ASAN_UNPOISON_MEMORY_REGION(bytes.data(), bytes.size());
#endif
            return slot;
        }

        [[NET_HOT]] void release(std::uint16_t slot) {
#ifdef __SANITIZE_ADDRESS__
            auto const bytes = bytesOf(slot);
            ASAN_POISON_MEMORY_REGION(bytes.data(), bytes.size());
#endif
            freeList_[freeCount_++] = slot;
        }

        [[nodiscard]] std::size_t freeCount() const { return freeCount_; }

        [[nodiscard]] std::size_t freeFor(std::size_t needed) const {
            return needed <= SlotBytes ? freeCount_ : 0;
        }

        [[nodiscard]] std::size_t inUse() const { return SlotCount - freeCount_; }

        [[nodiscard]] std::span<std::byte> bytesOf(std::uint16_t slot) {
            return slots_[static_cast<std::size_t>(slot) - First].bytes;
        }

    private:
        std::array<SlotOf<SlotBytes>, SlotCount> slots_;
        std::array<std::uint16_t, SlotCount>     freeList_{};
        std::size_t                              freeCount_{};
    };

    // A class configured to no slots. Nothing is ever taken from it, returned
    // to it, or addressed inside it, so every operation folds to a constant and
    // it holds nothing at all. The general form above cannot do either: libc++'s
    // `std::array<T, 0>` is not an empty type - it reserves sizeof(T) so that
    // `data()` stays aligned - so a switched-off class would still cost a whole
    // slot of the size it was told not to have, and its depth would stay a
    // runtime value that `allocate` loads and tests on every call. `tinySlots`
    // defaults to zero, so that is the shipped configuration, not a corner.
    template<std::size_t SlotBytes, std::size_t First>
    struct SlotClass<SlotBytes, 0, First> {
        static constexpr std::size_t end = First;

        [[nodiscard]] static constexpr bool contains(std::uint16_t) { return false; }

        [[nodiscard]] static constexpr std::optional<std::uint16_t> take(std::size_t) {
            return std::nullopt;
        }

        static constexpr void release(std::uint16_t) {}

        [[nodiscard]] static constexpr std::size_t freeCount() { return 0; }

        [[nodiscard]] static constexpr std::size_t freeFor(std::size_t) { return 0; }

        [[nodiscard]] static constexpr std::size_t inUse() { return 0; }

        [[nodiscard]] static constexpr std::span<std::byte> bytesOf(std::uint16_t) { return {}; }
    };

    // One index space, partitioned by class: tiny occupies [0, TinyClass::End),
    // small runs from there to SmallClass::End and large to LargeClass::End. A
    // Packet therefore needs to know nothing about classes, and the class of a
    // slot is always recoverable from its index alone. Each class is told to
    // begin where the previous one ended, so no configuration can leave a hole
    // or an overlap in the space.
    using TinyClass  = SlotClass<tinySlotSize, tinySlots, 0>;
    using SmallClass = SlotClass<smallSlotSize, smallSlots, TinyClass::end>;
    using LargeClass = SlotClass<largeSlotSize, largeSlots, SmallClass::end>;

    static_assert(LargeClass::end == totalSlots,
                  "the three classes must cover the whole index space");

    // Which free slot serves a request of `needed` bytes, or nothing when the
    // pool is exhausted. A request may take a slot from a LARGER class when its
    // own is empty: losing traffic while memory sits idle is the worse outcome.
    // It may never take a smaller one, so a large request is still refused
    // while tiny slots are free - that is the point of the classes. The order
    // of these three lines IS the escalation rule; nothing else encodes it.
    [[nodiscard]] std::optional<std::uint16_t> takeSlot(std::size_t needed) {
        auto slot = tiny_.take(needed);
        if(!slot) { slot = small_.take(needed); }
        if(!slot) { slot = large_.take(needed); }
        if(slot) { notePeak(); }
        return slot;
    }

    // Called AFTER the slot has left its free list, so the counts already
    // reflect it. Taking the slot in the return expression instead - which is
    // how this was first written - reads the counts one allocation stale and
    // makes every peak under-report by one. A high-water mark that reads low is
    // worse than none: it would justify a pool too small to run.
    void notePeak() {
        if constexpr(Traits::metrics) {
            auto const raise = [](std::uint16_t& high, std::size_t const inUse) {
                if(inUse > high) { high = static_cast<std::uint16_t>(inUse); }
            };
            raise(peak_.tiny, tiny_.inUse());
            raise(peak_.small, small_.inUse());
            raise(peak_.large, large_.inUse());
        }
    }

    // THIS slot's bytes, all of them - never the pool-wide maximum.
    //
    // `slotSize` is the largest slot the pool can hand out, and using it for a
    // small slot over-reports by (largeSlotSize - smallSlotSize) - 1024 bytes
    // with the shipped traits. Every bound in Packet used to be computed from
    // it, so `tailroom()` on a small slot promised room that belongs to the
    // NEXT slot, and a caller that trusted it (Cyw43Ll's sendEthernet gates on
    // tailroom() then appends) wrote straight into another in-flight packet.
    // Slot class is a property of the slot INDEX, so both the address and the
    // length are always knowable here, and a span carries them together.
    [[nodiscard]] std::span<std::byte> slotBytes(std::uint16_t slot) {
        if(tiny_.contains(slot)) { return tiny_.bytesOf(slot); }
        if(small_.contains(slot)) { return small_.bytesOf(slot); }
        return large_.bytesOf(slot);
    }

    [[NET_HOT]] void release(std::uint16_t slot) {
        if(tiny_.contains(slot)) {
            tiny_.release(slot);
        } else if(small_.contains(slot)) {
            small_.release(slot);
        } else {
            large_.release(slot);
        }
    }

    // Declaration order is slot order: the storage of the three classes sits in
    // the same sequence as the index space that names it.
    [[no_unique_address]] TinyClass  tiny_;
    [[no_unique_address]] SmallClass small_;
    [[no_unique_address]] LargeClass large_;

    // Empty, and so free, when metrics are compiled out.
    [[no_unique_address]] std::conditional_t<Traits::metrics, Peak, AbsentMetric<0>> peak_{};
};

template<NetTraitsLike Traits>
inline void Packet<Traits>::reset() {
    if(pool_ != nullptr) {
        pool_->release(slot_);
        pool_ = nullptr;
    }
    offset_ = 0;
    len_    = 0;
}

template<NetTraitsLike Traits>
inline std::span<std::byte> Packet<Traits>::data() {
    if(!*this) { return {}; }
    return pool_->slotBytes(slot_).subspan(offset_, len_);
}

template<NetTraitsLike Traits>
inline std::span<std::byte const> Packet<Traits>::data() const {
    if(!*this) { return {}; }
    return pool_->slotBytes(slot_).subspan(offset_, len_);
}

// All four bounds below come from THIS slot's own span, never from the
// pool-wide maximum - see PacketPool::slotBytes().
template<NetTraitsLike Traits>
inline std::size_t Packet<Traits>::tailroom() const {
    if(!*this) { return 0; }
    std::size_t const cap  = pool_->slotBytes(slot_).size();
    std::size_t const used = static_cast<std::size_t>(offset_) + len_;
    return cap > used ? cap - used : 0;
}

template<NetTraitsLike Traits>
inline std::span<std::byte> Packet<Traits>::storage() {
    if(!*this) { return {}; }
    return pool_->slotBytes(slot_);
}

template<NetTraitsLike Traits>
inline void Packet<Traits>::view(std::size_t offset,
                                 std::size_t len) {
    if(!*this) { return; }
    std::size_t const cap = pool_->slotBytes(slot_).size();
    offset                = std::min(offset, cap);
    len                   = std::min(len, cap - offset);
    offset_               = static_cast<std::uint16_t>(offset);
    len_                  = static_cast<std::uint16_t>(len);
}

}   // namespace Kvasir::Net

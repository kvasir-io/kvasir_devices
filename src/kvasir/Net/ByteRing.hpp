#pragma once
#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <span>

// A fixed-capacity byte FIFO with random-access peek. Used for TCP send/receive
// streams (Kvasir::Atomic::Queue only exposes a single-element front(), which is
// not enough to build a segment from, or to retransmit, without popping).
//
// Single-producer/single-consumer is assumed; all mutation happens in poll().

namespace Kvasir::Net {

// The queue surface TCP relies on UNCONDITIONALLY, satisfied by ByteRing,
// ArenaRing and HybridRxQueue alike - which is what lets TcpConnection pick an
// implementation by traits and never learn which one it got. Deliberately not
// the whole interface: bind/setReserved/writable exist only on some queues
// and every caller already guards them behind a requires-clause.
template<typename Queue>
concept ByteQueueLike = requires(Queue                      queue,
                                 Queue const                constQueue,
                                 std::span<std::byte const> data,
                                 std::span<std::byte>       into,
                                 std::size_t                count) {
    { constQueue.size() } -> std::convertible_to<std::size_t>;
    { constQueue.freeSpace() } -> std::convertible_to<std::size_t>;
    { queue.push_back(data) } -> std::convertible_to<std::size_t>;
    { constQueue.peek(count, into) } -> std::convertible_to<std::size_t>;
    { constQueue.readable() } -> std::convertible_to<std::span<std::byte const>>;
    queue.consume(count);
    queue.clear();
};

template<std::size_t Capacity_>
class ByteRing {
public:
    [[nodiscard]] constexpr std::size_t size() const { return count_; }

    [[nodiscard]] static constexpr std::size_t capacity() { return Capacity_; }

    [[nodiscard]] constexpr std::size_t freeSpace() const { return Capacity_ - count_; }

    [[nodiscard]] constexpr bool empty() const { return count_ == 0; }

    [[nodiscard]] constexpr bool full() const { return count_ == Capacity_; }

    constexpr void clear() {
        head_  = 0;
        count_ = 0;
    }

    // Append; returns the number of bytes actually stored (clamped to free space).
    // A stored run crosses the wrap point at most once, so this is two block
    // copies, not a per-byte loop.
    constexpr std::size_t push_back(std::span<std::byte const> data) {
        std::size_t const stored = std::min(data.size(), freeSpace());
        std::size_t const tail   = wrap(head_ + count_);
        std::size_t const first  = std::min(stored, Capacity_ - tail);
        std::ranges::copy(data.first(first), buffer_.data() + tail);
        std::ranges::copy(data.subspan(first, stored - first), buffer_.data());
        count_ += stored;
        return stored;
    }

    // Copy up to into.size() bytes starting at logical offset `offset`
    // (0 == front) WITHOUT removing them. Returns the number copied.
    [[nodiscard]] constexpr std::size_t peek(std::size_t          offset,
                                             std::span<std::byte> into) const {
        if(offset >= count_) { return 0; }
        std::size_t const copied = std::min(into.size(), count_ - offset);
        std::size_t const start  = wrap(head_ + offset);
        std::size_t const first  = std::min(copied, Capacity_ - start);
        std::ranges::copy(std::span{buffer_.data() + start, first}, into.data());
        std::ranges::copy(std::span{buffer_.data(), copied - first}, into.data() + first);
        return copied;
    }

    // ---- borrowing interface -------------------------------------------
    //
    // The contiguous run of readable bytes starting at the front. A ring wraps
    // and (in the arena form) is made of separate blocks, so this may be
    // shorter than size() - the caller consumes it and asks again.
    [[nodiscard]] constexpr std::span<std::byte const> readable() const {
        if(count_ == 0) { return {}; }
        std::size_t const run = std::min(count_, Capacity_ - head_);
        return std::span<std::byte const>{buffer_.data() + head_, run};
    }

    // The contiguous run of writable bytes at the back, for a caller that
    // wants to build its data in place instead of handing over a buffer to
    // copy from. `commit` makes what was written part of the queue.
    [[nodiscard]] constexpr std::span<std::byte> writable() {
        std::size_t const room = freeSpace();
        if(room == 0) { return {}; }
        std::size_t const tail = wrap(head_ + count_);
        std::size_t const run  = std::min(room, Capacity_ - tail);
        return std::span<std::byte>{buffer_.data() + tail, run};
    }

    constexpr void commit(std::size_t written) { count_ += std::min(written, freeSpace()); }

    constexpr void consume(std::size_t taken) {
        taken = std::min(taken, count_);
        head_ = wrap(head_ + taken);
        count_ -= taken;
    }

private:
    // One place where the ring wraps, so no call site does the modulo itself.
    [[nodiscard]] static constexpr std::size_t wrap(std::size_t index) { return index % Capacity_; }

    std::array<std::byte, Capacity_> buffer_{};
    std::size_t                      head_{0};   // logical offset 0 (oldest byte)
    std::size_t                      count_{0};
};

static_assert(ByteQueueLike<ByteRing<64>>);

}   // namespace Kvasir::Net

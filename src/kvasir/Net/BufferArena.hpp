#pragma once
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Hot.hpp"

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// A slab of fixed-size blocks that TCP connections borrow their send and
// receive queues from.
//
// The alternative - and what this stack did for a long time - is to give every
// connection its own contiguous rings for its whole life. That is simple and
// predictable, and it is why the stack spent 320 KiB of a 520 KiB chip on
// buffers that were mostly idle: supporting twenty connections meant every one
// of them permanently owned sixteen kilobytes, whether it was streaming or had
// never been used.
//
// Sharing inverts that trade-off. Twenty idle connections cost almost nothing,
// and the one connection actually moving data can hold far more than an even
// split would ever have allowed. The cost is that a queue is no longer
// contiguous, and that growing it can fail.
//
// Failing to grow is deliberately *not* an error: a connection that cannot get
// another block simply advertises a smaller receive window, or holds data in
// the application's buffer a little longer. That is ordinary TCP flow control,
// and it is only safe because the persist timer is correct - a zero window
// stalls the transfer until room appears and never kills it.
//
// Fixed-size blocks mean there is no external fragmentation, ever. The cost is
// internal waste of up to one block per queue.
//
// `Faults`: the traits' faultInjection. An armed table_full refuses a block as
// an empty slab does (FaultInjection.hpp).
//
// `Promised`: the blocks the rings' reservations add up to when every place among the reserving connections is taken
// (ResolvedTraits::tcpArenaPromised). The arena counts how many of them are held, the rings tell it (ArenaRing), and
// what is owed no ring takes beyond its own reservation. Zero counts nothing.
//
// Beside them one pair of blocks may be kept for the connections of the service class (keepPair).
// ---------------------------------------------------------------------------

template<std::size_t BlockBytes, std::size_t Blocks, bool Faults = false, std::size_t Promised = 0>
class BufferArena {
public:
    static constexpr std::size_t   blockBytes = BlockBytes;
    static constexpr std::size_t   blockCount = Blocks;
    static constexpr std::uint16_t invalid    = 0xffff;
    static constexpr std::size_t   promised   = Promised;

    static_assert(Blocks < invalid,
                  "block index must fit in a uint16_t sentinel space");
    static_assert(Promised <= Blocks,
                  "more blocks promised than there are");

    BufferArena() {
        for(std::size_t block = 0; block < Blocks; ++block) {
            free_[block] = static_cast<std::uint16_t>(block);
        }
        freeCount_ = Blocks;
    }

    BufferArena(BufferArena const&)            = delete;
    BufferArena& operator=(BufferArena const&) = delete;

    // A block, or Invalid when the slab is empty. Callers must treat Invalid
    // as backpressure, never as a failure.
    [[nodiscard]] std::uint16_t acquire() {
        if(freeCount_ == 0 || FaultInjectorT<Faults>::instance().fire(FaultKind::tableFull)) {
            return invalid;
        }
        auto const block = free_[--freeCount_];
        if(Blocks - freeCount_ > peak_) { peak_ = static_cast<std::uint16_t>(Blocks - freeCount_); }
        return block;
    }

    // release() and block_bytes_of() are the only two places in this stack
    // where getting it wrong is memory corruption rather than a dropped packet.
    //
    // Everywhere else failure degrades: a full pool advertises a smaller
    // window, an exhausted arena holds data a little longer, a bad frame is
    // counted and discarded. Here, a block index that is out of range or
    // returned twice writes outside the arrays below, and the damage lands in
    // whatever is adjacent - which, this being one static allocation, is
    // another connection's queue. It would present as corrupted bytes on the
    // wire, with nothing to trace them back to.
    //
    // Both checks cost one comparison on a path that runs per BLOCK (a few
    // hundred bytes at a time), not per packet and not per byte, so this is not
    // where throughput lives. See Checksum.hpp for what measuring rather than
    // assuming did to a similar prediction.
    [[NET_WARM]]
    void release(std::uint16_t block) {
        if(block == invalid) { return; }
        // A foreign index, or a block released twice. Ignoring it keeps the
        // arena internally consistent; the alternative is a free list that
        // hands the same block to two connections at once.
        if(block >= Blocks || freeCount_ >= Blocks) { return; }
        free_[freeCount_++] = block;
    }

    // The block's storage. A span, so a caller cannot walk past the end of it
    // by arithmetic - but the INDEX still has to be one we own. `Invalid` is
    // 0xffff, so a caller that forgets to check acquire()'s result and passes
    // it straight in would read far outside the arena. An empty span makes that
    // a no-op that a caller notices, rather than a wild access that it does not.
    //
    // The extent is dynamic rather than BlockBytes for exactly that reason: a
    // fixed-extent span has no way to say "nothing".
    [[nodiscard]] std::span<std::byte> blockBytesOf(std::uint16_t block) {
        if(block >= Blocks) { return {}; }
        return std::span<std::byte>{storage_[block].bytes};
    }

    [[nodiscard]] std::size_t available() const { return freeCount_; }

    [[nodiscard]] std::size_t availableBytes() const { return freeCount_ * BlockBytes; }

    // The blocks promised to reserving rings and not held by one: what a ring growing past its reservation leaves
    // free. Counted from the side that starts at zero, so that the slab stays in memory cleared at start.
    [[nodiscard]] std::size_t owed() const {
        return Promised > promisedHeld_ ? Promised - promisedHeld_ : 0;
    }

    // Of its reservation a ring held `before` blocks and holds `after` now.
    void reservationHeld(std::size_t before,
                         std::size_t after) {
        if constexpr(Promised != 0) {
            promisedHeld_ = static_cast<std::uint16_t>(promisedHeld_ + after - before);
        }
    }

    // From now on two of the blocks are the service class's: one connection of it reserves them, and while none holds
    // them they are kept. For good: a port of that class is the way in when something is wrong.
    void keepPair() {
        if constexpr(Promised != 0) { pair_ = 2; }
    }

    // Whether they are, held or not: the class has a port that listens.
    [[nodiscard]] bool keepsPair() const { return pair_ != 0; }

    // The blocks kept for the service class and not held by a connection of it: no other ring's first block.
    [[nodiscard]] std::size_t kept() const { return pair_ > pairHeld_ ? pair_ - pairHeld_ : 0; }

    // Of the pair a ring held `before` blocks and holds `after` now.
    void pairHeld(std::size_t before,
                  std::size_t after) {
        if constexpr(Promised != 0) {
            pairHeld_ = static_cast<std::uint8_t>(pairHeld_ + after - before);
        }
    }

    // The most blocks ever held at once. The arena is sized against measured
    // throughput, but throughput only says whether a
    // size hurt - this says how much of it was ever reached, which is what
    // deciding to SPLIT the arena needs. Two bytes, and `acquire` runs per
    // block rather than per packet, so it is not on a hot path.
    [[nodiscard]] std::uint16_t peakInUse() const { return peak_; }

private:
    struct Block {
        alignas(4) std::array<std::byte,
                              BlockBytes> bytes;
    };

    std::array<Block, Blocks>         storage_;
    std::array<std::uint16_t, Blocks> free_{};
    std::size_t                       freeCount_{};
    std::uint16_t                     peak_{};
    std::uint16_t                     promisedHeld_{};
    std::uint8_t                      pair_{};
    std::uint8_t                      pairHeld_{};
};

// An arena that occupies no space, for the configuration that does not use one.
struct NullArena {
    static constexpr std::size_t   blockBytes = 0;
    static constexpr std::size_t   blockCount = 0;
    static constexpr std::uint16_t invalid    = 0xffff;
    static constexpr std::size_t   promised   = 0;

    [[nodiscard]] std::uint16_t acquire() { return invalid; }

    void release(std::uint16_t) {}

    // This used to be `std::byte* data(std::uint16_t)` - a name nothing calls,
    // while the name everything DOES call (block_bytes_of, from ArenaRing) was
    // missing entirely. The two arenas are chosen between by std::conditional_t
    // in TcpConnection.hpp and are supposed to be interchangeable; they were
    // not, and it compiled only because the ring's block accessor is never
    // instantiated when the arena is this one. The concept below is what turns
    // that back into a build error.
    [[nodiscard]] std::span<std::byte> blockBytesOf(std::uint16_t) { return {}; }

    [[nodiscard]] std::size_t available() const { return 0; }

    [[nodiscard]] std::size_t availableBytes() const { return 0; }

    [[nodiscard]] std::size_t owed() const { return 0; }

    void keepPair() {}

    [[nodiscard]] bool keepsPair() const { return false; }

    [[nodiscard]] std::size_t kept() const { return 0; }

    void pairHeld(std::size_t,
                  std::size_t) {}

    void reservationHeld(std::size_t,
                         std::size_t) {}

    [[nodiscard]] std::uint16_t peakInUse() const { return 0; }
};

// What ArenaRing actually requires of an arena.
//
// Worth stating because the two implementations above are selected by a
// std::conditional_t and only one of them is exercised in any given build - so
// a divergence between them is invisible until somebody changes the
// configuration, at which point it is a wall of template errors pointing at the
// ring rather than at the arena that is missing a function.
template<typename Arena>
concept ArenaLike = requires(Arena arena, std::uint16_t block) {
    { Arena::blockBytes } -> std::convertible_to<std::size_t>;
    { Arena::blockCount } -> std::convertible_to<std::size_t>;
    { Arena::invalid } -> std::convertible_to<std::uint16_t>;
    { Arena::promised } -> std::convertible_to<std::size_t>;
    { arena.acquire() } -> std::same_as<std::uint16_t>;
    { arena.release(block) };
    { arena.blockBytesOf(block) } -> std::convertible_to<std::span<std::byte>>;
    { arena.available() } -> std::convertible_to<std::size_t>;
    { arena.availableBytes() } -> std::convertible_to<std::size_t>;
    { arena.owed() } -> std::convertible_to<std::size_t>;
    { arena.kept() } -> std::convertible_to<std::size_t>;
    { arena.keepsPair() } -> std::convertible_to<bool>;
    { arena.pairHeld(std::size_t{}, std::size_t{}) };
    { arena.reservationHeld(std::size_t{}, std::size_t{}) };
    { arena.peakInUse() } -> std::convertible_to<std::uint16_t>;
};

static_assert(ArenaLike<NullArena>,
              "NullArena must satisfy the same interface as BufferArena - the two are chosen "
              "between by a std::conditional_t and a caller cannot tell which it has.");
static_assert(ArenaLike<BufferArena<64,
                                    4>>);

}   // namespace Kvasir::Net

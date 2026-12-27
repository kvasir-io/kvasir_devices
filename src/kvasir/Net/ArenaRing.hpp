#pragma once
#include "kvasir/Net/BufferArena.hpp"
#include "kvasir/Net/ByteRing.hpp"
#include "kvasir/Net/Hot.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <ranges>
#include <span>
#include <utility>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// A byte queue whose storage is a chain of arena blocks.
//
// Interface-compatible with ByteRing, so TCP does not know or care which one it
// has. The difference is where the bytes live: ByteRing owns a fixed array for
// the life of the connection, this borrows blocks from a shared arena as the
// queue grows and hands them back as it drains.
//
// Two consequences worth understanding before touching this:
//
//   * `free_space()` is not a constant. It is what this queue already holds
//     and has not filled, *plus* what it could still take from the arena. TCP
//     advertises it as the receive window, so the window now moves with demand
//     from other connections. That is the point.
//
//   * A queue keeps `Reserved` blocks even when empty. Without that, a
//     connection that drains completely could find the arena empty and be
//     unable to accept even one byte - a livelock where everyone waits for
//     someone else to release first.
// ---------------------------------------------------------------------------

template<ArenaLike   Arena,
         std::size_t MaxBytes,
         std::size_t Reserved    = 1,
         std::size_t Floor       = 0,
         std::size_t FirstBlocks = 1>
class ArenaRing {
public:
    static constexpr std::size_t blockBytes = Arena::blockBytes;

    // Blocks this queue will not take while it already holds storage, so that
    // a queue holding NOTHING can still get its first one.
    //
    // Without it one peer that stops reading owns the whole arena: its rings
    // grow to their window, every block is spoken for, and a connection that
    // arrives afterwards gets nothing - `reserve()` finds the slab empty and
    // gives up, `free_space()` is then zero for ever, and the application can
    // never queue its first byte. That is not backpressure on the greedy
    // connection, which is doing fine; it is a total stall of every other one,
    // and it is what made the device accept a download and source not one byte,
    // and the admin port stop answering at the same time.
    //
    // The floor is what a queue with none may still take: growth ABOVE the
    // first block stops while the arena is down to its last `Floor`, so a
    // newcomer always finds a block for each of its rings. Zero keeps the old
    // first-come behaviour.
    //
    // It is spent by the first who come, though. What the arena owes to reservations (BufferArena::owed) stays free
    // beside it, for the rings it was promised to: see lendableTo().
    static constexpr std::size_t starvationFloor = Floor;

    // What a ring holding fewer than this may take from the floor: its first block, or as many as one segment takes
    // where a block is smaller than a segment - a receive ring of one block of 1 KiB backs no segment of 1448 octets,
    // and at the floor it never got a second (ResolvedTraits::tcpArenaRxFirst). At least one, or a ring holding
    // nothing could never take its first.
    static constexpr std::size_t firstBlocks = FirstBlocks;
    static_assert(FirstBlocks >= 1,
                  "A ring holding nothing must be able to take its first block.");

    // The floor's last blocks, one connection's pair of rings: only a ring holding nothing takes them. One that holds
    // less than its first blocks takes the rest from the floor above them; down to none, the rings of connections
    // nobody reads emptied the floor, and the next connection could not queue an octet (test_arena_starvation).
    // (Over a floor of less, `spare - floor` in lendable() is the more.)
    static constexpr std::size_t newcomerBlocks = 2;

    // Where a first take is more than a block, a ring that holds two of them leaves the rest of one above the floor.
    // A connection takes its reservation, a block a ring, before its receive ring asks for the rest of a segment:
    // over a floor of four that leaves the newcomerBlocks, and beside three rings grown down to the floor before it
    // came an upload stayed at one block of 1 KiB (test_sim_arena_close). A ring holding less may still grow to the
    // floor: an upload beside two such rings has room for its next segment there.
    static constexpr std::size_t grownBlocks = 2 * FirstBlocks;
    static constexpr std::size_t grownFloor  = Floor == 0 ? 0 : Floor + FirstBlocks - 1;

    // How many blocks the window would need, and how many the queue can
    // actually hold.
    //
    // `blocks_` is a static array of block indices, so it costs two bytes for
    // every block this queue could ever own - which is the one place the arena
    // still charges a connection for its worst case rather than its use. At the
    // configured sizes that is noise, but the array grows with the window, and
    // window scaling makes large windows worth configuring: a 256 KiB cap over
    // 512-byte blocks would be 512 entries, a kilobyte per ring, two per
    // connection.
    //
    // Most of which could never be used. The arena has a fixed number of
    // blocks, and `acquire()` returns Invalid when they are gone, so no queue
    // can ever hold more than the whole slab however large its window. Bounding
    // the array by the arena as well as by the window is therefore free: it
    // only removes entries that were unreachable.
    static constexpr std::size_t windowBlocks = (MaxBytes + blockBytes - 1) / blockBytes;
    static constexpr std::size_t maxBlocks    = std::min(windowBlocks, Arena::blockCount);

    void bind(Arena& arena) { arena_ = &arena; }

    ArenaRing() = default;

    // The destructor hands blocks back, so two rings naming the same block
    // indices would release each one twice - and a double release is the free
    // list handing one block to two connections at once (see
    // BufferArena::release). Rings live embedded in their connection slot for
    // its whole life; nothing legitimately copies or moves one.
    ArenaRing(ArenaRing const&)            = delete;
    ArenaRing& operator=(ArenaRing const&) = delete;
    ArenaRing(ArenaRing&&)                 = delete;
    ArenaRing& operator=(ArenaRing&&)      = delete;

    ~ArenaRing() { releaseAll(); }

    // How many blocks this ring keeps even when empty.
    //
    // A runtime value rather than the template constant, because it is the one
    // thing that differs between a connection that moves data and one that
    // answers commands. The reservation is what stops a drained connection
    // finding the arena empty and being unable to accept a byte - and on the
    // shipped wired configuration it was 83 % of the whole arena, because
    // twenty connections x two rings x one block is forty of forty-eight
    // blocks reserved for connections that are mostly idle.
    //
    // A service connection sets this to zero and takes its chances: a ring of
    // it holding nothing takes a first block where one is spare that nobody
    // was promised, and waits where none is, until a connection reads, sends
    // or closes. Do not set every ring to zero.
    //
    // `ofPair`: the reservation is of the pair the arena keeps for the service
    // class (BufferArena::keepPair), not of those promised to the others.
    void setReserved(std::size_t blocks,
                     bool        ofPair = false) {
        std::size_t const before = reservedHeld();
        reserved_                = blocks;
        if(ofPair_ != ofPair) {
            tellArena(before, 0);
            ofPair_ = ofPair;
            tellArena(0, reservedHeld());
        } else {
            tellArena(before, reservedHeld());
        }
        shrinkToReserved();
    }

    [[nodiscard]] std::size_t reserved() const { return reserved_; }

    // Arena blocks this ring currently holds, for attributing arena occupancy
    // to the connections (and so the port classes) responsible for it.
    [[nodiscard]] std::size_t blocksHeld() const { return nblocks_; }

    // Take the reserved blocks up front, so an established connection can
    // always make progress.
    [[NET_WARM]]
    void reserve() {
        if(arena_ == nullptr) { return; }
        while(nblocks_ < reserved_ && grow()) {}
    }

    void clear() {
        head_  = 0;
        count_ = 0;
        shrinkToReserved();
    }

    void releaseAll() {
        if(arena_ == nullptr) { return; }
        while(nblocks_ > 0) { releaseFirst(); }
        head_  = 0;
        count_ = 0;
    }

    [[nodiscard]] std::size_t size() const { return count_; }

    [[nodiscard]] bool empty() const { return count_ == 0; }

    // Room here plus room we could still claim. Capped at MaxBytes so a single
    // connection cannot advertise more than its configured window. Asked several times in every service pass for every
    // open connection, so it has its place with the callers (Hot.hpp) where the compiler does not inline it.
    [[nodiscard]] [[NET_HOT]] std::size_t freeSpace() const { return freeSpaceWithin(maxBlocks); }

    // The same, taking new blocks only for the queue's first `growUntil` octets: what lies past them goes only into
    // blocks it already holds (TcpConnection::sendGrowth: a send ring whose octets reach past the peer's window).
    [[nodiscard]] std::size_t freeSpace(std::size_t growUntil) const {
        return freeSpaceWithin(blocksUntil(growUntil));
    }

    [[nodiscard]] bool full() const { return freeSpace() == 0; }

    std::size_t push_back(std::span<std::byte const> data) { return pushWithin(data, maxBlocks); }

    std::size_t push_back(std::span<std::byte const> data,
                          std::size_t                growUntil) {
        return pushWithin(data, blocksUntil(growUntil));
    }

    [[nodiscard]] std::size_t peek(std::size_t          offset,
                                   std::span<std::byte> into) const {
        if(offset >= count_) { return 0; }
        std::size_t const copying = std::min(into.size(), count_ - offset);
        std::size_t       copied  = 0;
        while(copied < copying) {
            auto const source = runAt(head_ + offset + copied, copying - copied);
            std::ranges::copy(source, into.begin() + static_cast<std::ptrdiff_t>(copied));
            copied += source.size();
        }
        return copying;
    }

    // ---- borrowing interface (mirrors ByteRing) ------------------------
    //
    // A run that lies inside ONE block. Callers loop: consume what they were
    // given and ask again. That is the price of the queue not being one
    // contiguous array, and it is why these return a span rather than a
    // promise about the whole queue.
    [[nodiscard]] std::span<std::byte const> readable() const {
        if(count_ == 0 || arena_ == nullptr) { return {}; }
        return runAt(head_, count_);
    }

    // Ensures there is somewhere to write, growing by a block if needed, and
    // returns the contiguous run available at the tail.
    [[nodiscard]] std::span<std::byte> writable() { return writableWithin(maxBlocks); }

    [[nodiscard]] std::span<std::byte> writable(std::size_t growUntil) {
        return writableWithin(blocksUntil(growUntil));
    }

    // Clamped to what is ACTUALLY writable right now, not to free_space().
    //
    // free_space() includes `growable` - blocks the arena would hand over if
    // asked - but writable() only ever returns a run inside a block already
    // held. Clamping a commit against free_space() therefore let count_ run
    // past heldCapacity(), and the next readable()/peek() indexed blocks_[]
    // entries that were never acquired: a wild pointer into the arena from
    // one over-large commit.
    void commit(std::size_t written) {
        std::size_t const room
          = heldCapacity() > head_ + count_ ? heldCapacity() - head_ - count_ : 0;
        count_ += std::min({written, room, MaxBytes - count_});
    }

    void consume(std::size_t requested) {
        std::size_t const taken = std::min(requested, count_);
        head_ += taken;
        count_ -= taken;
        // Hand back blocks the queue has moved past.
        while(head_ >= blockBytes && nblocks_ > 0) {
            releaseFirst();
            head_ -= blockBytes;
        }
        if(count_ == 0) {
            head_ = 0;
            shrinkToReserved();
        }
    }

private:
    // Room here plus room we could still claim, holding at most `capBlocks` blocks. These three are inlined into
    // the public functions, so the unbounded ones - the receive ring's, on every segment - fold `maxBlocks` in and
    // cost no more code or stack than before the bound existed. The bound is in freeSpaceWithin() alone: what it lets
    // in never needs a block past it.
    [[gnu::always_inline]] [[nodiscard]] std::size_t freeSpaceWithin(std::size_t capBlocks) const {
        // `head_` is the offset of the oldest byte inside the first block, so
        // the bytes before it are already spent. Counting them as free
        // over-reports the window, and TCP believes the number: it advances
        // rcv_nxt by what it was told it could store, so the difference comes
        // straight out of the middle of the stream.
        std::size_t const used     = head_ + count_;
        std::size_t const heldFree = heldCapacity() > used ? heldCapacity() - used : 0;
        std::size_t const growable
          = arena_ == nullptr || nblocks_ >= capBlocks
            ? 0
            : std::min((capBlocks - nblocks_) * blockBytes, lendableBlocks() * blockBytes);
        std::size_t const total = heldFree + growable;
        std::size_t const cap   = MaxBytes - count_;
        return std::min(total, cap);
    }

    [[gnu::always_inline]] std::size_t pushWithin(std::span<std::byte const> data,
                                                  std::size_t                capBlocks) {
        std::size_t const accepting = std::min(data.size(), freeSpaceWithin(capBlocks));
        std::size_t       written   = 0;
        while(written < accepting) {
            if(head_ + count_ >= heldCapacity() && !grow()) { break; }
            auto const destination = runAt(head_ + count_, accepting - written);
            std::ranges::copy(data.subspan(written, destination.size()), destination.begin());
            written += destination.size();
            count_ += destination.size();
        }
        return written;
    }

    [[gnu::always_inline]] [[nodiscard]] std::span<std::byte>
    writableWithin(std::size_t capBlocks) {
        if(arena_ == nullptr || freeSpaceWithin(capBlocks) == 0) { return {}; }
        std::size_t const pos = head_ + count_;
        if(pos >= heldCapacity() && !grow()) { return {}; }
        auto const room = std::min(freeSpaceWithin(capBlocks), MaxBytes - count_);
        return runAt(pos, room);
    }

    // The blocks the queue's first `octets` take where they lie now, or what it holds if that is more.
    [[nodiscard]] std::size_t blocksUntil(std::size_t octets) const {
        std::size_t const reach = std::min(octets, MaxBytes);
        return std::min(maxBlocks,
                        std::max(nblocks_, (head_ + reach + blockBytes - 1) / blockBytes));
    }

    // The contiguous run that logical position `position` falls in, at most
    // `wanted` bytes long. A queue made of blocks can never promise more than
    // one block at a time, and doing that arithmetic in one place is what
    // keeps push_back / peek / readable / writable agreeing about where a byte
    // lives.
    // Const because it does not change the ring - the storage it names belongs
    // to the arena, not to us, so there is one function here and no const_cast
    // to undo a constness that was never the arena's to begin with.
    [[NET_WARM]] [[nodiscard]] std::span<std::byte> runAt(std::size_t position,
                                                          std::size_t wanted) const {
        std::size_t const block  = (first_ + position / blockBytes) % maxBlocks;
        std::size_t const offset = position % blockBytes;
        std::size_t const run    = std::min(blockBytes - offset, wanted);
        return arena_->blockBytesOf(blocks_[block]).subspan(offset, run);
    }

    [[nodiscard]] std::size_t heldCapacity() const { return nblocks_ * blockBytes; }

    void tellArena(std::size_t before,
                   std::size_t after) {
        if(arena_ == nullptr) { return; }
        if(ofPair_) {
            arena_->pairHeld(before, after);
        } else {
            arena_->reservationHeld(before, after);
        }
    }

    // Of its reservation, the blocks this ring holds.
    [[nodiscard]] std::size_t reservedHeld() const { return std::min(nblocks_, reserved_); }

    // How many more blocks this queue may take right now. The first one is
    // always available while the arena has anything at all; everything after
    // it has to leave the floor alone. Kept in one place so free_space() -
    // which TCP turns straight into the advertised window - can never promise
    // room that grow() will refuse.
    [[nodiscard]] [[NET_HOT]] std::size_t lendableBlocks() const {
        if(arena_ == nullptr) { return 0; }
        return lendableTo(*arena_, nblocks_, reserved_, ofPair_);
    }

    // To a ring holding `held` blocks with `reserved` of its own: what is left of its reservation while there are
    // blocks, and past it what lendable() gives of those not owed to anyone. The floor is spent by the first who come
    // after rings nobody reads have grown down to it: over a floor of four, two connections that said nothing took a
    // block a ring, and the third, a place among the reserving ones its own, held nothing: it offered a window of
    // nothing, and had no room for an answer, for as long as the unread ones stayed open. A ring
    // holding nothing takes its first block from the floor, not from what is owed or kept for the service class: a
    // connection past the reserving ones waits until there is one, and gets it before a ring that holds some grows.
    // Counted as grow() takes them (below): a block of the reservation is one fewer spare and one fewer owed. One of
    // the service class's pair (`ofPair`) is one fewer spare only, for owed() does not count the pair: taken for one
    // fewer owed as well it promised a block more than grow() gave.
    // Inlined: lendableBlocks() is asked with every window and runs from RAM.
    [[gnu::always_inline]] [[nodiscard]] static std::size_t lendableTo(Arena const& arena,
                                                                       std::size_t  held,
                                                                       std::size_t  reserved,
                                                                       bool ofPair = false) {
        std::size_t const spare = arena.available();
        if constexpr(Arena::promised == 0) {
            return lendable(spare, held);
        } else {
            std::size_t const own  = held < reserved ? std::min(reserved - held, spare) : 0;
            std::size_t const owed = arena.owed();
            if(held + own == 0 && spare <= owed + arena.kept()) { return 0; }
            std::size_t const gone = owed + (ofPair ? own : 0);
            return own + lendable(spare > gone ? spare - gone : 0, held + own);
        }
    }

    // Counted as grow() takes them, one at a time and asking again after each: every block taken is one fewer spare.
    // So a ring holding nothing gets its first block, and then as many as leave the floor alone of what is left -
    // `spare - floor` in all, or the one. Counting the first ON TOP of `spare - floor` promised a block grow() then
    // refused: a short accept under load, and with it rcvNxt inside data a SACK block had reported. A ring holding
    // fewer than its first blocks (firstBlocks) gets what is left of them, as far as that leaves newcomerBlocks, where
    // it is more. Past grownBlocks a ring takes only what leaves grownFloor. A first take of one block is spelled
    // apart: the same rule, and the code it always compiled to.
    static std::size_t lendable(std::size_t spare,
                                std::size_t held) {
        if constexpr(firstBlocks == 1) {
            if(spare > starvationFloor) { return spare - starvationFloor; }
            return held == 0 && spare != 0 ? 1 : 0;
        } else {
            std::size_t const above = spare > starvationFloor ? spare - starvationFloor : 0;
            std::size_t const small = held < grownBlocks ? std::min(above, grownBlocks - held) : 0;
            std::size_t const grown = std::max(small, spare > grownFloor ? spare - grownFloor : 0);
            if(held >= firstBlocks) { return grown; }
            std::size_t const left = spare > newcomerBlocks ? spare - newcomerBlocks : 0;
            std::size_t const one  = held == 0 && spare != 0 ? 1 : 0;
            return std::max({grown, one, std::min(firstBlocks - held, left)});
        }
    }

public:
    // What freeSpace() says of a ring bound to `arena` that holds nothing:
    // the window a connection taken from the pool now would offer - which is
    // what the listen backlog's SYN-ACK promises (Tcp::synAckWindow).
    // Who takes the service class's pair by the time it is a connection matters: a block for the ring that receives and
    // one to send with, neither of them among the owed (lendableTo). Left out, it was told up to two blocks more than
    // it then had, and the last octets of its first window were refused.
    enum class PairGoes : std::uint8_t { nowhere, toIt, toOneBefore };

    [[nodiscard]] static std::size_t freshFreeSpace(Arena const& arena,
                                                    PairGoes     pair = PairGoes::nowhere) {
        std::size_t const spare = arena.available();
        std::size_t const gone  = arena.owed() + 2;
        std::size_t const left  = spare > gone ? spare - gone : 0;
        // The arena takes a connection only where there is a block for it (Tcp::arenaTakesOneMore), its own of those
        // owed or kept.
        std::size_t const one  = spare != 0 ? 1 : 0;
        std::size_t const lent = pair == PairGoes::toIt ? 1 + lendable(left, 1)
                               : pair == PairGoes::toOneBefore
                                 ? std::max(lendable(left, 0), one)
                                 : std::max(lendableTo(arena, 0, 0), one);
        return std::min({maxBlocks * blockBytes, lent * blockBytes, MaxBytes});
    }

private:
    bool grow() {
        if(arena_ == nullptr || nblocks_ >= maxBlocks) { return false; }
        if(lendableBlocks() == 0) { return false; }
        auto const block = arena_->acquire();
        if(block == Arena::invalid) { return false; }
        std::size_t const slot   = (first_ + nblocks_) % maxBlocks;
        blocks_[slot]            = block;
        std::size_t const before = reservedHeld();
        ++nblocks_;
        tellArena(before, reservedHeld());
        return true;
    }

    // The queue's first block goes back. Inlined: consume() runs with the acknowledgements, from RAM.
    [[gnu::always_inline]] void releaseFirst() {
        arena_->release(blocks_[first_]);
        first_                   = static_cast<std::uint16_t>((first_ + 1) % maxBlocks);
        std::size_t const before = reservedHeld();
        --nblocks_;
        tellArena(before, reservedHeld());
    }

    // Give back every block past the reservation that no octet of the queue lies in: all of them once it is empty.
    // With octets unread there are such where the reservation was of more than one block and has gone
    // (TcpConnection::finishReservations, abortBuffers).
    void shrinkToReserved() {
        if(arena_ == nullptr) { return; }
        std::size_t const used = (head_ + count_ + blockBytes - 1) / blockBytes;
        while(nblocks_ > std::max(reserved_, used)) {
            std::size_t const last = (first_ + nblocks_ - 1) % maxBlocks;
            arena_->release(blocks_[last]);
            --nblocks_;
        }
    }

    Arena*                               arena_{nullptr};
    std::size_t                          reserved_{Reserved};
    bool                                 ofPair_{false};
    std::array<std::uint16_t, maxBlocks> blocks_{};
    std::uint16_t                        first_{0};
    std::size_t                          nblocks_{0};
    std::size_t                          head_{0};   // offset into the first block
    std::size_t                          count_{0};
};

static_assert(ByteQueueLike<ArenaRing<BufferArena<64,
                                                  4>,
                                      256>>);

}   // namespace Kvasir::Net

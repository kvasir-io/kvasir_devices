#pragma once
#include "kvasir/Net/AssertMessage.hpp"
#include "kvasir/Net/ByteRing.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Packet.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <ranges>
#include <span>
#include <type_traits>
#include <utility>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// A TCP receive queue that keeps large segments where they landed and copies
// only the small ones.
//
// A plain ring copies every arriving byte into it. That copy is not waste - it
// *compacts*, so the memory a connection holds is proportional to the bytes it
// has buffered rather than to the number of packets they arrived in. Keeping
// packets instead is zero copy but pays for it: a 1-byte segment would hold a
// whole pool slot.
//
// So: both. A segment at or above `KeepBytes` is retained as the packet it
// arrived in - no copy at all. Anything smaller is copied into the ring, where
// it packs tightly against its neighbours. Bulk transfers, which arrive as
// full-size segments, take the zero-copy path; chatty protocols with tiny
// payloads take the compacting one.
//
// The two live in one ordered queue. A chunk list records which of the two each
// run of bytes came from, so the stream reads back exactly as it arrived. Ring
// chunks are in ring order among themselves, which is why the list only has to
// remember the kind and the length.
//
// The trade this makes explicit: a peer sending many small-but-above-threshold
// segments consumes packets faster than bytes. `KeepBytes` is the dial, and
// running out of chunk slots or pool packets simply falls back to copying, so
// the failure mode is a copy rather than a drop.
// ---------------------------------------------------------------------------

template<ByteQueueLike Ring,
         NetTraitsLike Traits,
         std::size_t   MaxBytes,
         std::size_t   Chunks    = 4,
         std::size_t   KeepBytes = 512>
class HybridRxQueue {
public:
    // ---- the ring interface, so TCP does not care which queue it has -----

    void bind(auto& arena)
        requires requires(Ring& r) { r.bind(arena); }
    {
        ring_.bind(arena);
    }

    void reserve() {
        if constexpr(requires(Ring& r) { r.reserve(); }) { ring_.reserve(); }
    }

    // Forwarded, and guarded the same way: a contiguous ByteRing has no
    // reservation to set, because it owns its storage outright.
    void setReserved(std::size_t blocks,
                     bool        ofPair = false) {
        if constexpr(requires(Ring& r) { r.setReserved(blocks, ofPair); }) {
            ring_.setReserved(blocks, ofPair);
        }
    }

    [[nodiscard]] std::size_t reserved() const {
        if constexpr(requires(Ring const& r) { r.reserved(); }) {
            return ring_.reserved();
        } else {
            return 0;
        }
    }

    [[nodiscard]] std::size_t blocksHeld() const {
        if constexpr(requires(Ring const& r) { r.blocksHeld(); }) {
            return ring_.blocksHeld();
        } else {
            return 0;
        }
    }

    void releaseAll() {
        dropPackets();
        if constexpr(requires(Ring& r) { r.releaseAll(); }) { ring_.releaseAll(); }
    }

    void clear() {
        dropPackets();
        ring_.clear();
    }

    // Nobody will read this queue again (TcpConnection::stopReading): the packets and the ring's octets go back now,
    // and its room stays what it was. The window is made of that (freeSpace), and so it closes on a sender that goes
    // on as it does before a reader that has stopped - what goes back would open it again, by the octets and by the
    // arena's blocks, and invite the sender to send the rest of what nobody wants. With clear(), when the slot is
    // recycled, the queue is empty for its next connection.
    void forget() {
        std::size_t const room = freeSpace();
        clear();
        total_ = MaxBytes - room;
    }

    // What arrives after forget(): counted, not kept, and so all of it is taken, whatever the arena has left.
    std::size_t pass(std::size_t octets) {
        total_ += std::min(octets, MaxBytes - total_);
        return octets;
    }

    [[nodiscard]] std::size_t size() const { return total_; }

    [[nodiscard]] bool empty() const { return total_ == 0; }

    // The window we advertise. It is the connection's byte budget, not the
    // ring's free space: bytes held in retained packets count against the same
    // allowance, so a peer cannot push us past `MaxBytes` by sending large
    // segments.
    [[nodiscard]] [[NET_HOT]] std::size_t freeSpace() const {
        // Bytes need a CHUNK to describe them. When nothing more can be
        // recorded, reporting the byte budget anyway advertises a window this
        // queue cannot honour - and a receiver lying about its window fails in
        // the worst possible shape: no counter fires anywhere, the segment is
        // silently dropped, and the peer retransmits at its RTO floor into the
        // same closed door. Measured on TCP echo at 0.3-1.0 Mbit/s before this
        // returned an honest zero.
        //
        // With one slot now reserved for the copy path (see tryPushPacket),
        // this state is unreachable by construction: the slot count can only
        // reach Chunks via a trailing Copied chunk, which merges. The check
        // stays as the honest answer should that invariant ever break - the
        // cost of a closed window is a pause, the cost of a lying one is the
        // failure above.
        if(!canNoteRing()) { return 0; }
        std::size_t const budget = MaxBytes > total_ ? MaxBytes - total_ : 0;
        // Bounded by what the ring could actually take, not just by the byte
        // budget. With a shared arena the ring's capacity moves with demand
        // from other connections, and advertising a window the arena cannot
        // supply just invites the peer to send data we then have to drop. It
        // only became visible with a window cap far above the arena size,
        // which is exactly the configuration window scaling makes attractive.
        return std::min(budget, ring_.freeSpace());
    }

    [[nodiscard]] bool full() const { return freeSpace() == 0; }

    // Copy path. Returns what was actually taken.
    std::size_t push_back(std::span<std::byte const> data) {
        std::size_t const room = std::min(data.size(), freeSpace());
        if(room == 0) { return 0; }
        // Ring bytes need a chunk to describe them, unless they can be merged
        // into a trailing ring chunk. With every slot holding a packet there is
        // nowhere to record them, and accepting bytes we cannot describe would
        // lose them silently.
        if(!canNoteRing()) { return 0; }
        std::size_t const took = ring_.push_back(data.first(room));
        if(took > 0) { noteRing(took); }
        return took;
    }

    // Zero-copy path: take ownership of the packet the segment arrived in.
    // Returns false when this segment should be copied instead - too small to
    // be worth a slot, no chunk free, or no room in the budget. On false the
    // packet was NOT moved from, so the caller still owns it and can copy.
    //
    // Kept packets may take at most Chunks-1 slots. One slot is RESERVED for
    // the copy path, and that reservation is what makes the advertised window
    // honourable: the window is denominated in bytes, but a kept packet costs
    // a SLOT, so a peer answering an honestly-advertised 8 KB with five
    // full-size segments used to exhaust all four slots on the first four and
    // leave the fifth with nowhere to go - not even the copy fallback, which
    // also needs a slot to describe its bytes. The segment was dropped
    // (tcp_rx_no_chunk, ~200 per echo run) and the peer retransmitted into a
    // window that had only now closed. With the last slot reserved, overflow
    // becomes a Copied chunk that every later segment MERGES into, bounded
    // only by ring space - which free_space() already accounts for. The
    // failure mode is a copy, never a drop, which is what the header of this
    // file always claimed.
    [[nodiscard]] bool tryPushPacket(Packet<Traits>&& packet,
                                     std::size_t      length) {
        if(!packet || !canKeepPacket(length)) { return false; }
        keepPacket(std::move(packet), length);
        return true;
    }

    // The two halves of tryPushPacket, for a caller that must not give a
    // packet away before it knows the queue takes it: would a packet of
    // `length` bytes be kept?
    [[nodiscard]] bool canKeepPacket(std::size_t length) const {
        if constexpr(KeepBytes == 0) {
            return false;
        } else {
            return length >= KeepBytes && length <= freeSpace() && count_ + 1 < Chunks;
        }
    }

    // Would a packet of `length` bytes be kept though the ring has no room for them - the first of an empty queue,
    // whatever its size? A shared arena may have lent the last block to others since the window was told: dropped, the
    // peer sent the packet again after its timeout, 200 ms and more, where the application reads it in the next pass.
    [[nodiscard]] bool canKeepFirst(std::size_t length) const {
        if constexpr(KeepBytes == 0) {
            return false;
        } else {
            return count_ == 0 && length > ring_.freeSpace() && length <= MaxBytes;
        }
    }

    // Keep a non-empty `packet` that canKeepPacket(length) or canKeepFirst(length) accepted.
    void keepPacket(Packet<Traits>&& packet,
                    std::size_t      length) {
        auto& chunk  = chunks_[(head_ + count_) % Chunks];
        chunk.packet = std::move(packet);
        chunk.offset = 0;
        chunk.length = static_cast<ChunkLength>(length);
        chunk.kind   = Chunk::Kind::kept;
        ++count_;
        total_ += length;
    }

    // The contiguous run at the front - one ring run, or one packet's
    // remainder. Callers loop.
    [[nodiscard]] std::span<std::byte const> readable() const {
        if(total_ == 0) { return {}; }
        auto const& chunk = chunks_[head_];
        if(chunk.kind == Chunk::Kind::kept) { return keptBytes(chunk); }
        auto const run = ring_.readable();
        return run.first(std::min<std::size_t>(run.size(), chunk.length));
    }

    [[nodiscard]] std::size_t peek(std::size_t          offset,
                                   std::span<std::byte> into) const {
        std::size_t produced    = 0;
        std::size_t stillToSkip = offset;
        std::size_t ringOffset  = 0;

        for(std::size_t position = 0; position < count_ && produced < into.size(); ++position) {
            auto const&       chunk  = chunks_[(head_ + position) % Chunks];
            std::size_t const length = chunk.length;

            if(stillToSkip >= length) {
                stillToSkip -= length;
                if(chunk.kind == Chunk::Kind::copied) { ringOffset += length; }
                continue;
            }
            std::size_t const from = stillToSkip;
            std::size_t const take = std::min(length - from, into.size() - produced);

            if(chunk.kind == Chunk::Kind::kept) {
                std::ranges::copy(keptBytes(chunk).subspan(from, take),
                                  into.begin() + static_cast<std::ptrdiff_t>(produced));
            } else {
                // sized: copies all of it
                (void)ring_.peek(ringOffset + from, into.subspan(produced, take));
            }
            if(chunk.kind == Chunk::Kind::copied) { ringOffset += length; }
            produced += take;
            stillToSkip = 0;
        }
        return produced;
    }

    [[NET_WARM]]
    void consume(std::size_t n) {
        std::size_t left = std::min(n, total_);
        while(left > 0 && count_ > 0) {
            auto&             c    = chunks_[head_];
            std::size_t const take = std::min<std::size_t>(left, c.length);

            if(c.kind == Chunk::Kind::copied) {
                ring_.consume(take);
            } else {
                c.offset = static_cast<ChunkLength>(c.offset + take);
            }
            c.length = static_cast<ChunkLength>(c.length - take);
            total_ -= take;
            left -= take;

            if(c.length == 0) {
                // Hand the packet back the moment its last byte is read; a
                // retained packet held one instant longer than necessary is a
                // packet some other connection cannot have.
                c.packet = Packet<Traits>{};
                head_    = (head_ + 1) % Chunks;
                --count_;
            }
        }
    }

    // Diagnostics: how many retained packets this queue is holding.
    [[nodiscard]] std::size_t retained() const {
        std::size_t n = 0;
        for(std::size_t i = 0; i < count_; ++i) {
            if(chunks_[(head_ + i) % Chunks].kind == Chunk::Kind::kept) { ++n; }
        }
        return n;
    }

private:
    // The bytes a kept chunk describes: the packet's window, narrowed to what
    // this chunk still owns. Both readable() and peek() need it, and computing
    // it in one place is what keeps them agreeing after a partial consume.
    [[nodiscard]] static std::span<std::byte const> keptBytes(auto const& chunk) {
        return chunk.packet.data().subspan(chunk.offset, chunk.length);
    }

    // A chunk extent can reach the whole byte budget: ring chunks MERGE (see
    // noteRing), so one Copied chunk may describe every buffered byte.
    // Sixteen bits therefore only suffice up to a 64 KiB window - and window
    // scaling makes larger windows worth configuring, so those widen to
    // thirty-two rather than truncating a merged length silently.
    using ChunkLength = std::conditional_t<(MaxBytes > 0xffff), std::uint32_t, std::uint16_t>;

    static_assert(MaxBytes <= std::numeric_limits<ChunkLength>::max(),
                  assertMessage("HybridRxQueue tracks chunk extents in ",
                                sizeof(ChunkLength) * 8,
                                " bits, but MaxBytes is ",
                                MaxBytes,
                                " - a merged chunk's length would silently truncate."));

    struct Chunk {
        enum class Kind : std::uint8_t { copied, kept };

        Packet<Traits> packet{};
        ChunkLength    offset{0};   // consumed prefix, packets only
        ChunkLength    length{0};
        Kind           kind{Kind::copied};
    };

    // Ring bytes are merged into the trailing ring chunk when there is one, so
    // a stream of small segments does not burn a chunk slot each.
    void noteRing(std::size_t n) {
        total_ += n;
        if(count_ > 0) {
            auto& back = chunks_[(head_ + count_ - 1) % Chunks];
            if(back.kind == Chunk::Kind::copied) {
                back.length = static_cast<ChunkLength>(back.length + n);
                return;
            }
        }
        auto& c  = chunks_[(head_ + count_) % Chunks];
        c.packet = Packet<Traits>{};
        c.offset = 0;
        c.length = static_cast<ChunkLength>(n);
        c.kind   = Chunk::Kind::copied;
        ++count_;
    }

    // Can ring bytes be recorded right now - either merged into a trailing
    // ring chunk, or given a slot of their own?
    [[nodiscard]] [[NET_HOT]] bool canNoteRing() const {
        if(count_ < Chunks) { return true; }
        return chunks_[(head_ + count_ - 1) % Chunks].kind == Chunk::Kind::copied;
    }

    void dropPackets() {
        // Only the chunks that hold one: an empty chunk's packet already IS a
        // default Packet (keepPacket moves a live packet in, every release
        // assigns Packet{}), so the skip changes nothing. It matters because
        // Tcp::service resets every idle connection on every pass, twice
        // through here: at -Oz each move-assignment is two out-of-line calls,
        // and the empty ones were a third of an idle service pass (PC samples
        // on an RP2350, 20 connections).
        for(auto& c : chunks_) {
            if(c.packet) { c.packet = Packet<Traits>{}; }
        }
        head_  = 0;
        count_ = 0;
        total_ = 0;
    }

    Ring                      ring_{};
    std::array<Chunk, Chunks> chunks_{};
    std::size_t               head_{0};
    std::size_t               count_{0};
    std::size_t               total_{0};
};

}   // namespace Kvasir::Net

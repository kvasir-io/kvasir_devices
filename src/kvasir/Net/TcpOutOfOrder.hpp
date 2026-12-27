#pragma once
// The out-of-order receive cache, and the SACK blocks it lets the receiver
// report.
//
// One loss should cost one retransmission, not a whole window's worth. That
// needs somewhere to hold the segments that arrived AFTER the hole while it is
// being repaired, and - so the peer resends only what is missing - a way to
// tell the peer what is being held. Both are here: the parking lot and the
// answer to "which blocks did I get?" are the same data, and separating them
// would mean maintaining two descriptions of one thing.
//
// It is a component rather than part of the engine because it is a container
// with a policy, and both are worth reading on their own: what it stores (pool
// packets, shared across all connections), what it evicts (the block furthest
// ahead of its connection's needs), and what it refuses to do (park with the
// last few packets, which transmit needs more).

#include "kvasir/Net/Check.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Packet.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace Kvasir::Net {

// `MaxSackBlocks` is what the sender's option area can carry; the cache reports
// at most that many, newest first.
template<NetTraitsLike Traits, typename Conn, std::size_t MaxSackBlocks>
class TcpOutOfOrder {
public:
    using Host = HostContext<Traits>;

    // Blocks are pooled across all connections rather than owned by each,
    // because only the connections actively transferring need one and
    // per-connection buffers for tcpConnections would cost more memory than
    // the rest of the stack put together. A connection that cannot get a block
    // simply drops the segment - which is exactly the old behaviour, so the
    // pool running dry degrades performance and never correctness.

    // Out-of-order segments are held in pool packets rather than in dedicated
    // MSS-sized arrays. The old form reserved tcpOooBlocks x MSS permanently
    // for a queue that is empty except during loss recovery; this borrows the
    // same buffers the rest of the stack uses and gives them straight back.
    //
    // The reserve below is what stops that sharing from backfiring: parking a
    // segment must never consume the last packet the *transmit* path needs,
    // because holding data we cannot acknowledge or forward is strictly worse
    // than dropping it and letting the peer resend.
    struct OooBlock {
        Conn*          owner{nullptr};
        Seq            seq{};
        std::uint16_t  len{};
        Packet<Traits> data{};
        // Arrival order, so the SACK option can put the most recently received
        // block first (RFC 2018 section 4). A peer that only reads one block
        // per ACK then learns something new each time instead of being told
        // about the same old range over and over.
        [[no_unique_address]] std::conditional_t<Traits::tcpSack, Seq, TcpAbsent> arrived{};
        // A SACK block has reported it: the peer takes it as arrived and will not send it again before its
        // retransmission timer runs out (RFC 2018 section 8). Such a block is kept until it is delivered or its
        // connection ends; set while the option is written, hence mutable.
        mutable bool told{false};
        // The peer's FIN lies right behind its last octet (keepFin): a segment that begins beyond RCV.NXT is held
        // for later processing (RFC 9293 section 3.10.7.4, SHLD-31) - all of it, the FIN too. Dropped, the FIN
        // came again only when the peer's timer ran out, with the end of the stream acknowledged one octet short
        // and nothing else in flight. Cleared by every park(), so a reused slot carries none over.
        bool fin{false};

        // Give the block up: hand the buffer back, not just the slot. Dropping
        // only the owner would leave a pool packet held by a block nothing can
        // reach until that slot happens to be reused.
        void releaseSlot() {
            data  = Packet<Traits>{};
            owner = nullptr;
            told  = false;
        }
    };

    // Counter feeding OooBlock::arrived. It wraps after 2^32 parked segments,
    // hence a Seq: arrival stamps are ordered with seq_lt/seq_gt, never with <.
    [[no_unique_address]] std::conditional_t<Traits::tcpSack, Seq, TcpAbsent> oooClock{};

    // Packets kept back from out-of-order parking, for transmit and receive.
    static constexpr std::size_t oooPoolReserve = PacketPool<Traits>::tcpParkReserve;

private:
    std::array<OooBlock, Traits::tcpOooBlocks> blocks_{};
    // How many of them have an owner. Mostly none, and then every segment in order and every service pass of every
    // open connection has its answer without a look at the table (holdsAny). Too low, a parked block would never be
    // delivered: only take() and letGo() give a block an owner or take it away.
    std::size_t held_{0};

    void take(OooBlock& block,
              Conn&     connection) {
        block.owner = &connection;
        ++held_;
    }

    void letGo(OooBlock& block) {
        block.releaseSlot();
        --held_;
    }

    [[nodiscard]] std::size_t counted() const {
        return static_cast<std::size_t>(std::ranges::count_if(blocks_, [](OooBlock const& block) {
            return block.owner != nullptr;
        }));
    }

public:
    // Whether data of any connection is parked.
    [[nodiscard]] bool holdsAny() const {
        NET_DCHECK(held_ == counted());
        return held_ != 0;
    }

    // Every block, to be looked at: its connection (none: free), where it begins, how long it is and whether a SACK
    // block has reported it.
    [[nodiscard]] std::span<OooBlock const> blocks() const { return blocks_; }

    // The block of `connection` that begins at `seq`, if one is parked.
    [[nodiscard]] OooBlock const* at(Conn const& connection,
                                     Seq         seq) const {
        for(auto const& block : blocks_) {
            if(block.owner == &connection && block.seq == seq) { return &block; }
        }
        return nullptr;
    }

    void park(Host&                      host,
              Conn&                      connection,
              Seq                        seq,
              std::span<std::byte const> data) {
        auto len = static_cast<std::uint16_t>(std::min<std::size_t>(data.size(), Traits::tcpMss));
        if(len == 0) { return; }

        // Never park with the last few packets: transmit needs them more.
        //
        // Asked of the class that can actually hold `len` bytes, not of the
        // pool as a whole - a free tiny slot is no use to a segment that needs
        // a full frame, and counting one here spends a buffer transmit is owed.
        // See PacketPool::availableFor.
        if(host.pool == nullptr || host.pool->availableFor(len) <= oooPoolReserve) {
            ++host.stats.tcpOutOfOrderDropped;
            return;
        }

        // Parked already from `seq` on: the octets that arrived twice, as far as a block of the same start holds
        // them, and the next block behind it. A peer re-segments what it sends again - Linux cuts a retransmission
        // to the receive window and later joins it to the segment behind (tcp_retrans_try_collapse) - so what is
        // parked short may come again longer: the rest is new, and is parked behind it like any segment ahead of a
        // hole.
        Seq const twiceFrom = seq;
        bool      repeat    = false;
        for(OooBlock const* parked = at(connection, seq); parked != nullptr;
            parked                 = at(connection, seq))
        {
            if(!repeat) { ++host.stats.tcpRxDuplicateSegments; }   // already have it
            repeat                    = true;
            std::uint16_t const twice = std::min(len, parked->len);
            // The D-SACK block is the octets that came twice, not the whole repeat (RFC 2883 section 4.2: of a
            // partial duplicate "the receiver reports only the already received subsegment"): the peer takes every
            // block above its SND.UNA as data held, a D-SACK's octets too (Linux's tcp_sacktag_one), and one reaching
            // past what is parked reported octets never stored - the next acknowledgement, at the end of what is
            // parked, reneged on them. Not for what waits at rcvNxt (held back, Tcp's in-order path): a block from
            // the acknowledgement on is no D-SACK (RFC 2883 section 4, (4): those lie below it, or inside a block
            // reported with it) - Linux takes it for a SACK of the segment at SND.UNA, and the next acknowledgement
            // for reneging.
            if constexpr(Traits::tcpDuplicateSack) {
                if(seqGt(twiceFrom, connection.rcvNxt)) {
                    connection.recovery.duplicate
                      = TcpSackBlock{twiceFrom, seq + static_cast<std::uint32_t>(twice)};
                }
            }
            if(twice == len) { return; }
            seq += static_cast<std::uint32_t>(twice);
            data = data.subspan(twice);
            len  = static_cast<std::uint16_t>(len - twice);
        }

        OooBlock* slot = nullptr;
        for(auto& block : blocks_) {
            if(block.owner == nullptr) {
                slot = &block;
                break;
            }
        }
        if(slot == nullptr) {
            // Full. Evict the block furthest ahead of its connection's needs:
            // it is the one whose delivery depends on the most other blocks
            // arriving first, so it is the least likely to be useful.
            //
            // Only one no SACK block has reported. Giving up a reported one is
            // reneging (RFC 2018 section 8): the peer counts it as arrived,
            // sends what lies before it, and finds out at its retransmission
            // timer. Against Linux on a lossy T1S segment that was one timeout
            // in every round of a window larger than the cache - a transfer at
            // a tenth of its speed for minutes. Refusing the newcomer instead
            // costs one segment the peer has NOT been told about, which its
            // loss detection repairs at once.
            for(auto& block : blocks_) {
                if(block.told) { continue; }
                if(slot == nullptr
                   || (block.seq - block.owner->rcvNxt) > (slot->seq - slot->owner->rcvNxt))
                {
                    slot = &block;
                }
            }
            // Compare distances in EACH block's own sequence space. The
            // victim's `seq` means nothing in `c`'s space when it belongs to
            // another connection, and these are already distances - so plain
            // unsigned comparison, not seq_gt (which is a signed 32-bit
            // wraparound test for sequence NUMBERS).
            if(slot == nullptr || (slot->seq - slot->owner->rcvNxt) <= (seq - connection.rcvNxt)) {
                ++host.stats.tcpOutOfOrderDropped;
                return;
            }
        }
        // Allocate BEFORE touching the victim.
        //
        // The eviction path used to release the victim's packet first and
        // allocate afterwards. When the allocation failed - and it can, the
        // pool check above is not a reservation - the slot was left with its
        // `owner`, `seq` and `len` intact but an EMPTY packet. Two things then
        // read it: drain_out_of_order subspans `block.data.data()`, which is
        // an empty span on a moved-from packet, and
        // collectSackBlocks reports the range as received - so we SACK data
        // we no longer hold and the sender never resends it. Allocating first
        // means a failure changes nothing at all.
        auto packet = host.pool->allocate(len);
        if(!packet) {
            ++host.stats.tcpOutOfOrderDropped;
            return;
        }
        // A block given up for this one was counted as parked, and its data has to come again.
        if(slot->owner != nullptr) {
            ++host.stats.tcpOutOfOrderEvicted;
            letGo(*slot);   // now safe: the replacement is in hand
        }
        ++host.stats.tcpOutOfOrderParked;
        take(*slot, connection);
        slot->seq  = seq;
        slot->len  = len;
        slot->fin  = false;
        slot->data = std::move(packet);
        if constexpr(Traits::tcpSack) { slot->arrived = oooClock++; }
        std::ranges::copy(data.first(len), slot->data.data().begin());
    }

    // The peer's FIN at `at`, ahead of data still missing: kept with every block of the connection that ends there -
    // the data of its own segment parked whole, or parked before it (a FIN alone, as Linux sends one when its
    // application closes after the last data went out; a FIN on a repeat of a parked segment). The drain hands it on
    // with the block's last octet. Not kept where no block ends at it: a segment cut to the size a block holds, one
    // that could not be parked, a FIN right behind the hole - the peer sends it again.
    void keepFin(Conn const& connection,
                 Seq         at) {
        for(auto& block : blocks_) {
            if(block.owner == &connection && block.seq + block.len == at) { block.fin = true; }
        }
    }

    // ---- SACK, receiver side (RFC 2018) -----------------------------------
    //
    // Everything needed to answer "which blocks did I get?" is already in
    // `ooo_` - the connection has been buffering out-of-order segments there
    // for a while. All that was missing was saying so on the wire.
    //
    // The blocks are MSS-granular and arrive in whatever order the network
    // chose, so they have to be sorted and coalesced before they describe
    // anything useful: three consecutive parked segments are one range, and
    // reporting them separately would waste two thirds of an option that only
    // holds three or four.

    // How many blocks fit in the option area alongside everything else we send.
    // The TCP header's 4-bit data offset caps options at 40 bytes; timestamps
    // take 12 of them, and the SACK option itself costs 4 plus 8 per block.
    static constexpr std::size_t sackBlocksThatFit
      = Traits::tcpSack
        ? std::min<std::size_t>((40U - (Traits::tcpTimestamps ? 12U : 0U) - 4U) / 8U, MaxSackBlocks)
        : 0U;

    [[nodiscard]] std::size_t collectSackBlocks(Conn const&             connection,
                                                std::span<TcpSackBlock> into) const {
        if constexpr(!Traits::tcpSack) {
            return 0;
        } else {
            struct Range {
                Seq left{};
                Seq right{};
                Seq seen{};   // newest arrival inside this range
            };

            std::array<Range, Traits::tcpOooBlocks> ranges{};
            std::size_t                             count = 0;

            for(auto const& block : blocks_) {
                if(block.owner != &connection) { continue; }
                Seq const end = block.seq + block.len;
                // Wholly delivered, or touching rcvNxt: a block is data with a gap before it (RFC 2018 section 3,
                // "contiguous and isolated"), and one that begins at the acknowledgement is none - Linux discards
                // it (TcpExt.TCPSACKDiscard). What lies there waits for room in the ring (drain), unreported.
                if(seqLeq(block.seq, connection.rcvNxt)) { continue; }
                Seq const left = block.seq;
                // Insertion sort by sequence: at eight entries this beats
                // anything cleverer, and it keeps the coalesce below a single
                // linear pass.
                std::size_t insertAt = count;
                while(insertAt > 0 && seqGt(ranges[insertAt - 1].left, left)) {
                    ranges[insertAt] = ranges[insertAt - 1];
                    --insertAt;
                }
                ranges[insertAt] = Range{left, end, block.arrived};
                ++count;
            }
            if(count == 0) { return 0; }

            // Coalesce touching or overlapping ranges, keeping the newest
            // arrival stamp of everything merged.
            std::size_t merged = 0;
            for(std::size_t index = 1; index < count; ++index) {
                if(seqLeq(ranges[index].left, ranges[merged].right)) {
                    if(seqGt(ranges[index].right, ranges[merged].right)) {
                        ranges[merged].right = ranges[index].right;
                    }
                    // seen is a wrapping arrival stamp: newer = ahead within half the range
                    if(seqGt(ranges[index].seen, ranges[merged].seen)) {
                        ranges[merged].seen = ranges[index].seen;
                    }
                } else {
                    ranges[++merged] = ranges[index];
                }
            }
            ++merged;

            // RFC 2018 section 4: most recently received first.
            for(std::size_t index = 1; index < merged; ++index) {
                Range const newest = ranges[index];
                std::size_t place  = index;
                while(place > 0 && seqLt(ranges[place - 1].seen, newest.seen)) {
                    ranges[place] = ranges[place - 1];
                    --place;
                }
                ranges[place] = newest;
            }

            std::size_t const reporting = std::min({merged, into.size(), sackBlocksThatFit});
            for(std::size_t index = 0; index < reporting; ++index) {
                into[index] = TcpSackBlock{ranges[index].left, ranges[index].right};
            }
            // What the peer is now told about stays (see OooBlock::told).
            for(auto const& block : blocks_) {
                if(block.owner != &connection || block.told) { continue; }
                Seq const end = block.seq + block.len;
                for(std::size_t index = 0; index < reporting; ++index) {
                    if(seqLeq(into[index].left, block.seq) && seqLeq(end, into[index].right)) {
                        block.told = true;
                        break;
                    }
                }
            }
            return reporting;
        }
    }

    // The right edge of the right-most SACK block: the furthest end of what is parked beyond rcvNxt - the blocks
    // collectSackBlocks reports, all of them, not only the newest an option has room for. Linux's
    // tcp_validate_incoming takes the furthest end of tp->selective_acks, the four newest blocks it keeps
    // (tcp_sack_new_ofo_skb forgets the oldest of a fifth); here the table holds every block it parked, so the edge
    // is where the peer's data really ends. A FIN kept with a block (keepFin) counts: it takes a sequence number, a
    // block's end in Linux is its segment's end_seq, which counts the FIN (tcp_data_queue_ofo; tcp_v4_fill_cb), and
    // a peer that closed and gave up resets one past its FIN (its SND.NXT). rcvNxt where nothing is parked beyond
    // it: no block, no edge.
    [[nodiscard]] Seq rightmostSackEdge(Conn const& connection) const {
        Seq edge = connection.rcvNxt;
        if(!holdsAny()) { return edge; }
        for(auto const& block : blocks_) {
            if(block.owner != &connection || seqLeq(block.seq, connection.rcvNxt)) { continue; }
            Seq const end = block.seq + block.len + (block.fin ? 1U : 0U);
            if(seqGt(end, edge)) { edge = end; }
        }
        return edge;
    }

    // ---- how far rcvNxt may move ------------------------------------------
    //
    // What a SACK block reported stays until the acknowledgement passes it (OooBlock::told). An acknowledgement
    // that stops at its first octet or inside it is reneging: the peer counted the data as arrived, sees the
    // acknowledgement stop in front of it, and Linux (TcpExt.TCPSACKReneging) takes all it sent as lost and sends it
    // again after a short timeout. It happened whenever the ring could not take the reported data behind a hole at
    // the moment the hole was filled - a window promised while a shared arena had blocks, the blocks taken by other
    // connections since (eight connections at a board's size and 9 % loss: 9 renegings and 218 SACK blocks Linux
    // discarded a run). So rcvNxt stops one octet short of reported data until that data fits whole. What is held
    // back - the octets up to the reported data - waits parked at rcvNxt, where no SACK block reports it
    // (collectSackBlocks), and drain() takes it together with the whole run behind it once the ring has room for
    // all: the application's read or another ring's block usually comes before the peer would resend it. The peer
    // resends only if not (Linux, short of memory, drops the in-order segment - and the peer has to; held and parked,
    // the same run had a fifth fewer retransmission timeouts than held and dropped).

    // How far rcvNxt may move, and whether that is less than the ring takes: reported data behind would not fit.
    struct Storable {
        std::size_t octets{0};
        bool        heldBack{false};
    };

    // `inOrder` octets from rcvNxt on are at hand (a segment's; 0 for what is parked alone), and behind them every
    // block contiguous with them, which drain delivers in the same pass; the ring takes `room`. All of that, or as
    // far as the ring goes - unless it would end at or inside reported data: then up to the octet before it.
    // Inlined as far as the question whether there is any block: mostly there is none (holdsAny).
    [[nodiscard]] [[gnu::always_inline]] Storable storable(Conn const& connection,
                                                           std::size_t inOrder,
                                                           std::size_t room) const {
        if(!holdsAny()) { return Storable{.octets = std::min(inOrder, room)}; }
        return storableBehind(connection, inOrder, room);
    }

    [[nodiscard]] [[NET_COLD]] Storable storableBehind(Conn const& connection,
                                                       std::size_t inOrder,
                                                       std::size_t room) const {
        Seq reach = connection.rcvNxt + static_cast<std::uint32_t>(inOrder);
        for(bool grew = true; grew;) {
            grew = false;
            for(auto const& block : blocks_) {
                if(block.owner != &connection) { continue; }
                Seq const end = block.seq + block.len;
                if(seqLeq(block.seq, reach) && seqGt(end, reach)) {
                    reach = end;
                    grew  = true;
                }
            }
        }
        std::size_t const wanted = std::min<std::size_t>(reach - connection.rcvNxt, room);
        std::size_t       octets = wanted;
        for(bool moved = true; moved && octets != 0;) {
            moved         = false;
            Seq const end = connection.rcvNxt + static_cast<std::uint32_t>(octets);
            for(auto const& block : blocks_) {
                // A reported block at or behind rcvNxt already is past saving; delivering it is all that helps.
                if(block.owner != &connection || !block.told
                   || seqLeq(block.seq, connection.rcvNxt))
                {
                    continue;
                }
                if(seqLeq(block.seq, end) && seqLt(end, block.seq + block.len)) {
                    octets = static_cast<std::size_t>(block.seq - connection.rcvNxt) - 1;
                    moved  = true;
                    break;
                }
            }
        }
        return Storable{.octets = octets, .heldBack = octets < wanted};
    }

    // What a drain did: whether it held data back, and whether it delivered the last octet of a block whose
    // segment carried the FIN (OooBlock::fin) - the end of the stream, for the engine to take as if the FIN had
    // come in order now (Tcp::takeFin). And whether data of the connection is parked after it still: a hole is
    // left behind RCV.NXT (`parked`; not asked where the drain ends at a FIN); and whether parked data was let go of
    // because the segment in order carried all of it (`covered`): that segment filled the hole.
    struct Drained {
        bool heldBack{false};
        bool fin{false};
        bool parked{false};
        bool covered{false};
    };

    // Deliver every parked block that has become contiguous with rcv_nxt - as far as storable() lets it: what was
    // held back at rcvNxt goes in with the reported run behind it, or stays. It stops at a FIN: nothing behind it
    // is data of the stream.
    [[gnu::always_inline]] Drained drain(Host& host,
                                         Conn& connection) {
        if(!holdsAny()) { return Drained{}; }
        return drainParked(host, connection);
    }

    [[NET_COLD]] Drained drainParked(Host& host,
                                     Conn& connection) {
        auto const  limit = storable(connection, 0, connection.rx.freeSpace());
        Drained     drained{.heldBack = limit.heldBack};
        std::size_t budget   = limit.octets;
        bool        progress = true;
        while(progress) {
            progress       = false;
            drained.parked = false;
            for(auto& block : blocks_) {
                if(block.owner != &connection) { continue; }
                if(seqLeq(block.seq + block.len, connection.rcvNxt)) {   // wholly stale
                    // Its data came again without the FIN behind it: the FIN is at rcvNxt now, in sequence (Linux's
                    // tcp_ofo_queue keeps such a segment for its FIN, whose number its end counts).
                    bool const finDue = block.fin && block.seq + block.len == connection.rcvNxt;
                    letGo(block);
                    drained.covered = true;
                    if(finDue) {
                        drained.fin = true;
                        return drained;
                    }
                    continue;
                }
                if(seqGt(block.seq, connection.rcvNxt)) {   // still a hole before it
                    drained.parked = true;
                    continue;
                }

                // Overlaps rcv_nxt: take the part we have not seen.
                std::uint32_t const skip = connection.rcvNxt - block.seq;
                std::size_t const   have = block.len - skip;
                std::size_t const   take = std::min({have, connection.rx.freeSpace(), budget});
                if(take == 0) {   // no room, or reported data behind: keep it parked
                    drained.parked = true;
                    break;
                }
                // Advance by what the queue ACTUALLY took, never by what it
                // said it could take. `free_space()` on an arena-backed queue
                // includes blocks not yet acquired, so push_back can store
                // less than it promised when another connection wins the race
                // for the last block. Advancing rcv_nxt by the promise
                // acknowledges bytes that were never stored - a hole in the
                // delivered stream that neither end can see, because the peer
                // considers them delivered and never resends. The in-order
                // path has been hardened against exactly this for a while;
                // this path was missed.
                std::size_t const stored = connection.queueReceived(
                  std::span<std::byte const>{block.data.data()}.subspan(skip, take));
                connection.rcvNxt += static_cast<std::uint32_t>(stored);
                budget -= stored;
                if(stored < take) { ++host.stats.tcpRxShortAccept; }
                if(stored == have) {
                    drained.fin = block.fin;
                    letGo(block);
                    if(drained.fin) { return drained; }
                } else if(stored < take) {
                    // The queue is genuinely full: leave the rest parked and
                    // stop, rather than spinning on a queue that cannot take
                    // more this pass.
                    progress = true;
                    break;
                }
                progress = true;
            }
        }
        return drained;
    }

    // Returns how many of the blocks it let go of held data rcvNxt has not reached - not those whose data came
    // again in order and is delivered already.
    std::size_t release(Conn const& connection) {
        std::size_t released = 0;
        for(auto& block : blocks_) {
            if(block.owner == &connection) {
                if(seqGt(block.seq + block.len, connection.rcvNxt)) { ++released; }
                letGo(block);
            }
        }
        return released;
    }
};

}   // namespace Kvasir::Net

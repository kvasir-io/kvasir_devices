#pragma once
// The sender's SACK scoreboard (RFC 2018, RFC 6675): folding the blocks an ACK
// reports into the TcpSackScoreboard a connection carries (TcpTypes.hpp), and
// reading back what is still in the network (`pipe`) and where the next hole
// is.
//
// Static helpers over a TcpConnection, and a private base of the engine
// (Tcp.hpp), which calls them as its own members. Sending the repairs -
// retransmitNextHole, sackRecovery, enterSackRecovery - stays in the engine.

#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpCongestion.hpp"
#include "kvasir/Net/TcpConnection.hpp"
#include "kvasir/Net/TcpOptions.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace Kvasir::Net {

template<ClockLike Clock, NetTraitsLike Traits>
struct TcpSack {
    using Conn       = TcpConnection<Clock, Traits>;
    using SackBlock  = TcpSackBlock;
    using Seg        = typename TcpOptions<Clock, Traits>::Seg;
    using Congestion = TcpCongestion<Clock, Traits>;

    // ---- SACK, sender side (RFC 6675) -------------------------------------
    //
    // The scoreboard is the set of ranges above sndUna that the peer has told
    // us arrived. Everything else between sndUna and snd_nxt is a hole, and
    // holes are what get retransmitted.
    //
    // That is the whole difference from NewReno. NewReno can only ever resend
    // the segment at sndUna and then wait a full round trip for the next
    // partial ACK to reveal the hole behind it, so a window with four separate
    // losses takes four round trips. Here every hole is known at once and the
    // window is repaired in one.

    static bool sackActive(Conn const& connection) {
        if constexpr(Traits::tcpSack) {
            return connection.sack.ok;
        } else {
            return false;
        }
    }

    // Merge one reported block into the scoreboard, keeping it sorted and
    // coalesced.
    static void insertSackBlock(Conn&     connection,
                                SackBlock block) {
        if constexpr(Traits::tcpSack) {
            if(!seqGt(block.right, block.left)) { return; }
            if(seqLeq(block.right, connection.sndUna)) { return; }   // nothing new
            // A block claiming data we never sent is either a broken peer or a
            // deliberate one. Believing it would make the hole walk compute an
            // offset past the end of the send ring, so it is rejected outright
            // rather than clamped - there is no honest reading of it.
            if(seqGt(block.right, connection.sndNxt)) { return; }
            if(seqLt(block.left, connection.sndUna)) { block.left = connection.sndUna; }

            auto& scoreboard = connection.sack;
            // Absorb every existing block this one touches, then insert the
            // union of all of them.
            std::size_t kept = 0;
            for(std::size_t i = 0; i < scoreboard.count; ++i) {
                auto const existing = scoreboard.blocks[i];
                if(seqLt(existing.right, block.left) || seqLt(block.right, existing.left)) {
                    scoreboard.blocks[kept++] = existing;
                } else {
                    if(seqLt(existing.left, block.left)) { block.left = existing.left; }
                    if(seqGt(existing.right, block.right)) { block.right = existing.right; }
                }
            }
            scoreboard.count = static_cast<std::uint8_t>(kept);

            if(scoreboard.count >= scoreboard.blocks.size()) {
                // Full of disjoint ranges. The hole walk starts at sndUna and
                // works upwards, so the lowest blocks are the ones it needs
                // first; the highest is the one to lose.
                std::size_t highest = 0;
                for(std::size_t i = 1; i < scoreboard.count; ++i) {
                    if(seqGt(scoreboard.blocks[i].left, scoreboard.blocks[highest].left)) {
                        highest = i;
                    }
                }
                if(!seqGt(scoreboard.blocks[highest].left, block.left)) { return; }
                scoreboard.blocks[highest] = scoreboard.blocks[scoreboard.count - 1];
                --scoreboard.count;
            }

            std::size_t pos = scoreboard.count;
            while(pos > 0 && seqGt(scoreboard.blocks[pos - 1].left, block.left)) {
                scoreboard.blocks[pos] = scoreboard.blocks[pos - 1];
                --pos;
            }
            scoreboard.blocks[pos] = block;
            ++scoreboard.count;
        }
    }

    // Take in what an ACK reported, and forget what the cumulative ACK has
    // already overtaken.
    static void updateScoreboard(Conn&      connection,
                                 Seg const& segment) {
        if constexpr(Traits::tcpSack) {
            if(!connection.sack.ok) { return; }
            std::size_t kept = 0;
            for(std::size_t index = 0; index < connection.sack.count; ++index) {
                auto block = connection.sack.blocks[index];
                if(seqLeq(block.right, connection.sndUna)) { continue; }
                if(seqLt(block.left, connection.sndUna)) { block.left = connection.sndUna; }
                connection.sack.blocks[kept++] = block;
            }
            connection.sack.count = static_cast<std::uint8_t>(kept);
            for(std::size_t index = 0; index < segment.sackN; ++index) {
                insertSackBlock(connection, segment.sack[index]);
            }
        }
    }

    static std::uint32_t sackedBytes(Conn const& connection) {
        if constexpr(!Traits::tcpSack) {
            return 0;
        } else {
            std::uint32_t total = 0;
            for(std::size_t i = 0; i < connection.sack.count; ++i) {
                total += connection.sack.blocks[i].right - connection.sack.blocks[i].left;
            }
            return total;
        }
    }

    // Of the range [from, to), the octets the peer has not reported holding. Empty unless `to` lies above `from`.
    static std::uint32_t notHeld(Conn const& connection,
                                 Seq         from,
                                 Seq         to) {
        if(!seqGt(to, from)) { return 0; }
        std::uint32_t octets = to - from;
        if constexpr(Traits::tcpSack) {
            for(std::size_t i = 0; i < connection.sack.count; ++i) {
                auto const& block = connection.sack.blocks[i];
                Seq const   left  = seqGt(block.left, from) ? block.left : from;
                Seq const   right = seqLt(block.right, to) ? block.right : to;
                if(seqGt(right, left)) { octets -= right - left; }
            }
        }
        return octets;
    }

    // RFC 6675 section 4: how much is actually outstanding in the network.
    //
    // This is the number NewReno approximates by inflating cwnd one MSS per
    // duplicate ACK. With a scoreboard it can be computed instead of guessed,
    // which is why SACK recovery leaves cwnd alone.
    //
    // SetPipe, for every octet the peer does not hold: "(a) If IsLost (S1) returns false: Pipe is incremented
    // by 1 octet. (b) If S1 <= HighRxt: Pipe is incremented by 1 octet." So a hole that is lost is NOT in the
    // network - only what was sent again of it is. Counting every hole as still on its way (this did) holds the second repair back until the first is acknowledged: with a quarter of a flight
    // missing, `pipe` stood at or above the halved window after one retransmission, and a window with several
    // losses was repaired one round trip a hole - which is what this function exists to avoid.
    static std::uint32_t pipe(Conn const& connection) { return pipe(connection, false); }

    // `allLost`: every hole below what the peer holds counts as lost, whether or not enough is held above it.
    //
    // And what a repair overtook is lost (overtaken): all that is not held up to `recover`, blocks above it or not.
    static std::uint32_t pipe(Conn const& connection,
                              bool        allLost) {
        if constexpr(!Traits::tcpSack) {
            return Congestion::flightSize(connection);
        } else {
            // Of the range [from, to), which the peer does not hold and above which `above` blocks lie.
            auto const inTheNetwork = [&](Seq from, Seq to, std::size_t above) -> std::uint32_t {
                std::uint32_t const length = to - from;
                bool const          lost
                  = (allLost && above < connection.sack.count) || holeIsLost(connection, above);
                std::uint32_t octets = lost ? 0U : length;   // (a)
                if(!lost && overtaken(connection) && seqGt(connection.recover, from)) {
                    octets -= std::min<std::uint32_t>(length, connection.recover - from);
                }
                if(seqGt(connection.sack.retxPtr, from)) {   // (b)
                    octets += std::min<std::uint32_t>(length, connection.sack.retxPtr - from);
                }
                return octets;
            };
            std::uint32_t total = 0;
            Seq           at    = connection.sndUna;
            for(std::size_t i = 0; i < connection.sack.count; ++i) {
                auto const& block = connection.sack.blocks[i];
                if(seqGt(block.left, at)) { total += inTheNetwork(at, block.left, i); }
                if(seqGt(block.right, at)) { at = block.right; }
            }
            // Above everything the peer reported: sent, not heard of, and nothing says it is lost.
            if(seqGt(connection.sndNxt, at)) {
                total += inTheNetwork(at, connection.sndNxt, connection.sack.count);
            }
            return total;
        }
    }

    // A repair of this recovery has arrived (Tcp::noteRepairArrived): what was in flight when it began left before.
    static bool overtaken([[maybe_unused]] Conn const& connection) {
        if constexpr(Traits::tcpLossProbe) {
            return connection.probe.overtaken;
        } else {
            return false;
        }
    }

    // RFC 6675 section 2, IsLost: "either DupThresh discontiguous SACKed sequences have arrived above 'SeqNum'
    // or more than (DupThresh - 1) * SMSS bytes with sequence numbers greater than 'SeqNum' have been SACKed".
    // For a hole that is: the blocks from `firstAbove` on, and their octets.
    static bool holeIsLost(Conn const& connection,
                           std::size_t firstAbove) {
        if constexpr(!Traits::tcpSack) {
            return false;
        } else {
            std::uint32_t held = 0;
            for(std::size_t i = firstAbove; i < connection.sack.count; ++i) {
                held += connection.sack.blocks[i].right - connection.sack.blocks[i].left;
            }
            return connection.sack.count - firstAbove >= Traits::tcpDupAckThreshold
                || held > (Traits::tcpDupAckThreshold - 1U)
                            * static_cast<std::uint32_t>(connection.mss);
        }
    }

    // A range of sequence space still to be repaired.
    struct Hole {
        Seq           start{};
        std::uint32_t length{};
    };

    // The first range at or after `from` that the peer has not reported,
    // bounded by snd_nxt. Empty when there is nothing left to repair.
    static std::optional<Hole> nextHole(Conn const& connection,
                                        Seq         from) {
        if constexpr(!Traits::tcpSack) {
            return std::nullopt;
        } else {
            if(seqLt(from, connection.sndUna)) { from = connection.sndUna; }
            // Blocks are sorted ascending, so one pass suffices: step over any
            // block containing `from`, and the hole runs to the next block's
            // left edge.
            for(std::size_t i = 0; i < connection.sack.count; ++i) {
                auto const& b = connection.sack.blocks[i];
                if(seqLeq(b.right, from)) { continue; }
                if(seqLeq(b.left, from)) {
                    from = b.right;
                    continue;
                }
                if(seqGeq(from, connection.sndNxt)) { return std::nullopt; }
                return Hole{from, b.left - from};
            }
            if(seqGeq(from, connection.sndNxt)) { return std::nullopt; }
            // Above everything the peer reported nothing says that data is lost: RFC 6675's NextSeg sends again
            // only what lies below "the highest octet covered by any received SACK". (It was taken for a hole,
            // and data sent a moment ago went out a second time as soon as `pipe` had room.) Without a block at
            // all - a recovery that plain duplicates began, a partial acknowledgement above every block - the
            // flight up to `recover` is the hole: what went out after the recovery began (rule 2, new data) lies
            // above it, nothing says that it is lost, and sent again a moment after its first sending it reached
            // the peer twice (a D-SACK for each).
            // The same flight once a repair has overtaken it: lost, whatever is reported (RFC 8985 section 6.2).
            if(connection.sack.count != 0 && !overtaken(connection)) { return std::nullopt; }
            Seq const end = seqLt(connection.recover, connection.sndNxt) ? connection.recover
                                                                         : connection.sndNxt;
            if(seqGeq(from, end)) { return std::nullopt; }
            return Hole{from, end - from};
        }
    }
};

}   // namespace Kvasir::Net

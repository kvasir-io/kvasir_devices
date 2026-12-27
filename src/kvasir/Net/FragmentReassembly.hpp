#pragma once
// IP fragment reassembly with several datagrams in flight at once, accepting
// fragments in ANY order. Shared by IPv4 and IPv6 - the two differ only in the
// address type and the width of the identification field, so both instantiate
// this.
//
// WHY MORE THAN ONE CONTEXT. Both layers used to keep exactly one: a single
// buffer plus a single (source, id, protocol) triple. A fragment belonging to
// any other datagram counted as "fresh" and RESET that buffer, so two peers
// fragmenting at the same time destroyed each other's traffic. Measured with
// two interleaving senders: 100 % on a wired link, where a switch
// delivers each datagram's fragments back-to-back so they rarely interleave,
// and 50 % on WiFi, which genuinely interleaves them - exactly what a
// single-context reassembler predicts for two concurrent senders.
//
// WHY OUT OF ORDER IS NOW SUPPORTED. This used to require fragments in order
// from offset 0 and dropped anything else, which the comment here defended as
// a considered trade. A CYW43439 radio link refuted it: EVERY
// two-fragment IPv6 datagram sent back-to-back arrived with the SECOND
// fragment first, so not one of them ever reassembled - a UDP fragment test
// scored 0/5, and injected pairs scored 0/10. Spacing the same two fragments
// 50 ms apart made it 10/10, which is what identified reordering rather than
// loss. The reorder window is sub-millisecond and sits upstream of us (host
// transmit steering and the air), and it is not size-dependent: two EQUAL
// 904-byte fragments reverse just as reliably. The in-order rule was never a
// trade against rare traffic - on a wireless path it dropped ALL of it, and
// RFC 8200 s4.5 requires reassembly to work regardless of arrival order.
//
// The cost turned out to be small: an 8-byte-granule bitmap of what has landed
// (40 bytes per context at a 2560-byte buffer), not the per-context hole list
// the old comment feared. Fragment offsets are 8-byte multiples in both IP
// versions by construction, so a granule is the natural unit.
//
// Fragment reassembly is a classic source of remote memory-corruption bugs, so
// the bounds here are worth stating: every fragment must end inside the buffer
// and start on a granule; the total is only ever taken from the length of the
// fragment that clears the more-fragments flag, and a second, disagreeing
// final fragment abandons the datagram; a fragment reaching past an already
// known total is refused; and completion is decided by CHECKING THE BITMAP for
// full coverage, never by a byte count that a crafted overlap could inflate.
// Overlapping fragments follow RFC 5722: an exact re-send of granules already
// held is ignored as the retransmission it usually is, but a partial overlap -
// the shape every fragmentation attack relies on - discards the whole
// datagram.

#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace Kvasir::Net {

// `Addr` is the address type (Ipv4Address / Ipv6Address), `Id` the width of the
// identification field (16-bit for IPv4, 32-bit for IPv6). Both are compared
// with `==`, which the constraints below state.
// The timeout arrives as a raw millisecond count only because the language
// requires it: a chrono duration is not a structural type, so it cannot be a
// non-type template parameter. It becomes the strong type on the next line
// and the count is never touched again.
template<std::equality_comparable Addr,
         std::equality_comparable Id,
         ClockLike                Clock,
         std::size_t              Contexts,
         std::size_t              Bytes,
         std::uint32_t            TimeoutMsCount>
struct FragmentReassembler {
    static constexpr std::chrono::milliseconds timeout{TimeoutMsCount};

    static_assert(Contexts > 0,
                  "at least one reassembly context is required");

    using time_point = typename Clock::time_point;

    // Fragment offsets are 8-byte multiples in both IP versions, so one bit per
    // 8 bytes describes exactly what has landed with no rounding slack.
    static constexpr std::size_t unitBytes = 8;
    static constexpr std::size_t units     = (Bytes + unitBytes - 1) / unitBytes;
    static constexpr std::size_t mapWords  = (units + 31) / 32;

    struct Context {
        std::array<std::byte, Bytes>        buf{};
        std::array<std::uint32_t, mapWords> got{};   // granules received
        bool                                active{false};
        Addr                                src{};
        Id                                  id{};
        std::uint8_t                        proto{};
        std::size_t                         have{};    // bytes stored (gate, never the verdict)
        std::size_t                         total{};   // final size once the last fragment lands
        time_point                          deadline{};
    };

    std::array<Context, Contexts> contexts{};

    // Feed one fragment. Returns the completed datagram when the last fragment
    // of some context lands, otherwise an empty span. What became of the
    // fragment is counted in `tally`, the caller's, in exactly one of two
    // members: `fragmentsDropped` (refused) or `fragmentsHeld` (taken into a
    // datagram still being put together, a repeat of a held piece included);
    // the fragment that completes a datagram counts in neither, its datagram
    // goes on. `reassemblyEvictions` is apart from that: a half-built datagram
    // given up for this one.
    // `tally` is a deduced type rather than a struct of `std::uint32_t&` so
    // that counters compiled out to no-op sinks still bind - the metrics
    // switch must not reach in here and change this signature.
    template<typename Tally>
    [[nodiscard]] std::span<std::byte> offer(Addr const&          src,
                                             Id                   id,
                                             std::uint8_t         proto,
                                             std::size_t          off,
                                             bool                 more,
                                             std::span<std::byte> payload,
                                             time_point           now,
                                             Tally&               tally) {
        // Held: nothing completed, nothing refused.
        auto const held = [&tally]() -> std::span<std::byte> {
            ++tally.fragmentsHeld;
            return {};
        };
        std::size_t const end = off + payload.size();

        // Bounds first, before anything is indexed by them. The granule check
        // is defensive: both IP layers mask the offset to a multiple of 8, so
        // it cannot fire from the wire - it exists so that a future caller
        // cannot quietly break the bitmap arithmetic below.
        if(end > Bytes || (off % unitBytes) != 0) {
            ++tally.fragmentsDropped;
            return {};
        }
        // A datagram must have some length, and a non-final fragment must carry
        // something; otherwise a peer can hold a context open with empty frames.
        if(end == 0 || (payload.empty() && more)) {
            ++tally.fragmentsDropped;
            return {};
        }

        Context* context = find(src, id, proto, now);
        if(context == nullptr) {
            // ANY fragment may open a context now, not only offset 0 - on a
            // reordering path the tail routinely arrives first.
            context = claim(now);
            if(context == nullptr) {
                ++tally.fragmentsDropped;   // every context busy with a younger datagram
                return {};
            }
            // Evicting a live, unexpired datagram discards every fragment it
            // held. That is the policy (see claim), but it used to be
            // invisible: four forged first-fragments could evict everything
            // in flight while every counter read zero. One count per evicted
            // datagram - in a counter of its own, because the fragment that
            // caused it is not dropped: it is held.
            if(context->active) {
                // Unexpired: given up for this one. Expired: a datagram whose fragments never all came - found
                // now, when its context is taken again, because nothing looks before.
                if(now < context->deadline) {
                    ++tally.reassemblyEvictions;
                } else {
                    ++tally.reassemblyTimeouts;
                }
            }
            context->active = true;
            context->src    = src;
            context->id     = id;
            context->proto  = proto;
            context->have   = 0;
            context->total  = 0;
            context->got.fill(0);
            context->deadline = now + timeout;
        }

        // Reaching past a total we already know is a forgery, not a late
        // fragment: the peer told us where the datagram ends.
        if(context->total != 0 && end > context->total) {
            context->active = false;
            ++tally.reassemblyAbandoned;
            ++tally.fragmentsDropped;
            return {};
        }

        if(!payload.empty()) {
            std::size_t const firstUnit = off / unitBytes;
            std::size_t const lastUnit  = (end - 1) / unitBytes;
            bool              any       = false;
            bool              all       = true;
            for(std::size_t unit = firstUnit; unit <= lastUnit; ++unit) {
                if(unitSet(*context, unit)) {
                    any = true;
                } else {
                    all = false;
                }
            }
            // RFC 5722: an exact re-send of granules we hold is the ordinary
            // retransmission and is ignored; a PARTIAL overlap is the shape
            // every fragmentation attack needs, and discards the datagram.
            if(any && all) { return held(); }
            if(any) {
                context->active = false;
                ++tally.reassemblyAbandoned;
                ++tally.fragmentsDropped;
                return {};
            }
            std::copy(payload.begin(), payload.end(), context->buf.data() + off);
            for(std::size_t unit = firstUnit; unit <= lastUnit; ++unit) { setUnit(*context, unit); }
            context->have += payload.size();
        }

        if(!more) {
            // Two different "last fragments" cannot both be right.
            if(context->total != 0 && context->total != end) {
                context->active = false;
                ++tally.reassemblyAbandoned;
                ++tally.fragmentsDropped;
                return {};
            }
            context->total = end;
        }

        // `have` is only a cheap gate - the verdict is full bitmap coverage, so
        // no arithmetic on attacker-controlled lengths can fake completion.
        if(context->total == 0 || context->have < context->total) { return held(); }
        std::size_t const need = (context->total + unitBytes - 1) / unitBytes;
        for(std::size_t unit = 0; unit < need; ++unit) {
            if(!unitSet(*context, unit)) { return held(); }
        }
        context->active = false;
        return std::span<std::byte>{context->buf.data(), context->total};
    }

private:
    [[nodiscard]] static constexpr bool unitSet(Context const& context,
                                                std::size_t    unit) {
        return (context.got[unit / 32] & (std::uint32_t{1} << (unit % 32))) != 0;
    }

    static constexpr void setUnit(Context&    context,
                                  std::size_t unit) {
        context.got[unit / 32] |= (std::uint32_t{1} << (unit % 32));
    }

    Context* find(Addr const&  src,
                  Id           id,
                  std::uint8_t proto,
                  time_point   now) {
        for(auto& candidate : contexts) {
            if(candidate.active && now < candidate.deadline && candidate.src == src
               && candidate.id == id && candidate.proto == proto)
            {
                return &candidate;
            }
        }
        return nullptr;
    }

    // A free context, or the least recently started one if all are busy.
    // Evicting the oldest rather than refusing outright means a stalled
    // datagram - one whose remaining fragments were lost - cannot hold a slot
    // until its timeout and lock out live traffic behind it.
    Context* claim(time_point now) {
        Context* oldest = nullptr;
        for(auto& candidate : contexts) {
            if(!candidate.active || now >= candidate.deadline) { return &candidate; }
            if(oldest == nullptr || candidate.deadline < oldest->deadline) { oldest = &candidate; }
        }
        return oldest;
    }
};

// The reassembler as the IP layers instantiate it: sized by the shared traits,
// differing only in address type and identification width. The timeout is
// passed as `.count()` because a chrono duration is not a structural type, so
// it cannot be a non-type template parameter - see the note on
// FragmentReassembler; the duration becomes a strong type again in there.
template<typename Addr, typename Id, ClockLike Clock, NetTraitsLike Traits>
struct IpReassemblerFor
  : FragmentReassembler<Addr,
                        Id,
                        Clock,
                        Traits::ipReassemblyContexts,
                        Traits::ipReassemblyBytes,
                        static_cast<std::uint32_t>(Traits::ipReassembly.count())> {
    using time_point = typename Clock::time_point;

    // One fragment from an IP layer's receive path: the completed datagram as
    // the L4In that path returns, once the last fragment lands, else nullopt.
    // `stats` is the host's counters; a drop counts in fragmentsDropped, a piece kept in fragmentsHeld (both inside
    // offer), a completion in fragmentsReassembled. Both layers had this as a
    // `reassemble` member of their own, line for line. `off` is in bytes - the
    // IPv4 layer converts its 8-byte units, IPv6's field already is bytes.
    template<typename Stats>
    [[nodiscard]] std::optional<L4In> reassemble(Addr const&          src,
                                                 Addr const&          dst,
                                                 Id                   id,
                                                 std::uint8_t         proto,
                                                 std::size_t          off,
                                                 bool                 more,
                                                 std::span<std::byte> payload,
                                                 time_point           now,
                                                 Stats&               stats) {
        auto const done = this->offer(src, id, proto, off, more, payload, now, stats);
        if(done.empty()) { return std::nullopt; }
        ++stats.fragmentsReassembled;
        return L4In{IpAddr{src}, IpAddr{dst}, proto, done};
    }
};

}   // namespace Kvasir::Net

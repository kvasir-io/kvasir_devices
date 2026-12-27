#pragma once
// The path MTU learned per destination, shared by IPv4 (RFC 1191, fed by ICMP
// Fragmentation Needed) and IPv6 (RFC 8201, fed by ICMPv6 Packet Too Big). The
// two differ only in the address type and the floor below which no report is
// believed, so both instantiate this.
//
// WHY ONE CACHE FOR BOTH. IPv4 had this and IPv6 did not: the v6 layer sent
// every datagram at Traits::ipMtu, and a Packet Too Big told TCP and nothing
// else, so a UDP datagram to a destination behind a narrower path was dropped
// by the router for ever - the same bug IPv4 had, fixed on one side only.
// Written twice, the cache would have drifted the same way.
//
// Four destinations is plenty for a device that talks to a handful of servers.
// An entry ages out after ten minutes, the timer both RFCs recommend for trying
// a larger path MTU again (RFC 1191 section 3, RFC 8201 section 4), so a path
// that widened is tried at full size again.

#include "kvasir/Net/NetTraits.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>

namespace Kvasir::Net {

// `Addr` is the address type (Ipv4Address / Ipv6Address); `MinMtu` the family's
// floor (IPv4 576, RFC 1122 section 3.3.3; IPv6 1280, RFC 8200 section 5) and
// `MaxMtu` the link's own MTU, which no report can raise a path above.
template<std::equality_comparable Addr,
         ClockLike                Clock,
         std::uint16_t            MinMtu,
         std::uint16_t            MaxMtu,
         std::size_t              Entries = 4>
struct PathMtuCache {
    using time_point = typename Clock::time_point;

    static constexpr std::chrono::minutes lifetime{10};
    // A link narrower than the family's floor (a configuration, not a report)
    // keeps its own MTU as the floor, so the clamp below stays well-formed.
    static constexpr std::uint16_t floorMtu = std::min(MinMtu, MaxMtu);

    static_assert(Entries > 0,
                  "at least one path-MTU entry is required");

    struct Entry {
        Addr          dst{};
        std::uint16_t mtu{};
        time_point    until{};
        bool          inUse{false};
    };

    std::array<Entry, Entries> entries{};

    // Counts what was learned: TCP compares it on every service pass and looks at its connections only after a change
    // (Tcp::followPathMtu).
    std::uint16_t revision{};

    // Remember `mtu` for `dst`, clamped to [floorMtu, MaxMtu]. The entry for `dst`
    // is replaced, else a free or expired one is taken, else the first.
    void learn(Addr const&   dst,
               std::uint16_t mtu,
               time_point    now) {
        mtu         = std::clamp<std::uint16_t>(mtu, floorMtu, MaxMtu);
        Entry* slot = nullptr;
        for(auto& entry : entries) {
            if(entry.inUse && entry.dst == dst) {
                slot = &entry;
                break;
            }
        }
        if(slot == nullptr) {
            for(auto& entry : entries) {
                if(!entry.inUse || now >= entry.until) {
                    slot = &entry;
                    break;
                }
            }
        }
        // A report never RAISES a live estimate (RFC 1191 section 3, RFC 8201 section 4: an increase comes only
        // from the estimate aging out). Otherwise a forged report with a large MTU undoes a real one and the next
        // full-size datagram is black-holed again; a stale report arriving late would do the same.
        if(slot != nullptr && slot->dst == dst && slot->inUse && now < slot->until
           && mtu >= slot->mtu)
        {
            return;
        }
        if(slot == nullptr) { slot = &entries.front(); }   // all busy and live: the first goes
        *slot = Entry{.dst = dst, .mtu = mtu, .until = now + lifetime, .inUse = true};
        ++revision;
    }

    // The path MTU to `dst` right now: a live learned value, else the link's.
    // Every datagram the IP layers send asks this, so it is inlined into them -
    // a call here would sit on the zero-copy UDP path (see Ipv4Layer::writeHeaders
    // for what one call there measured).
    [[nodiscard]] [[gnu::always_inline]] std::size_t mtuFor(Addr const& dst,
                                                            time_point  now) const {
        for(auto const& entry : entries) {
            if(entry.inUse && entry.dst == dst && now < entry.until) { return entry.mtu; }
        }
        return MaxMtu;
    }
};

}   // namespace Kvasir::Net

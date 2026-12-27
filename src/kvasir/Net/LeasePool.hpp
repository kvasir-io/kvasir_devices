#pragma once
// The lease bookkeeping the DHCPv4 and DHCPv6 servers share: a fixed table of
// slots where slot `i` MEANS "pool base + i" to the owning server, keyed by
// whatever identifies a client on that wire (the 6-byte MAC for v4, a DUID
// hash for v6), each held until an expiry instant.
//
// Only the bookkeeping lives here. What an index means as an address, whether
// an address may be handed out at all, and who is authorised to release one
// are the server's business - the pool asks about screening through the
// `leasable(index)` predicate its owner supplies and stores nothing but keys
// and deadlines.
//
// Whether a slot is held by anybody is a bit of its own, not a key with a
// value set aside for "nobody": every value of a key is one a client can send.
// A DECLINE was kept as the key Key{}, which is the chaddr 00:00:00:00:00:00 to
// the v4 server - and that client was handed the declined address as its own
// (RFC 2131 section 4.3.3: the server "MUST mark the network address as not
// available"). The bit lives beside the slots, not in them: in a slot, next to
// a 64-bit key and a 64-bit deadline, it padded a lease from the 16 bytes
// footprint() charges to 24.
//
// allocate() checks `leasable` on the find-by-key path too, not only when
// picking a fresh slot. An address that has become screened since it was
// issued - the pool was moved, the subnet changed underneath it - must not be
// re-handed to its old owner just because a lease still names it; the v4
// server had exactly that asymmetry once, and screening only what is OFFERED
// leaves the half a client simply asks for again unchecked.

#include <algorithm>
#include <array>
#include <bitset>
#include <concepts>
#include <cstddef>
#include <optional>

namespace Kvasir::Net {

template<std::equality_comparable Key, std::size_t MaxLeases, typename TimePoint>
class LeasePool {
public:
    static constexpr std::size_t capacity = MaxLeases;

    // Wipe everything and adopt the active pool size. A (re)configuration is a
    // FRESH pool: slot `i` names `base + i`, so a lease surviving a change of
    // base or size refers to an address it was never issued for - it blocks an
    // address in the new pool and attributes it to a client from the old one.
    constexpr void reset(std::size_t poolSize = MaxLeases) {
        size_   = std::min(poolSize, MaxLeases);
        leases_ = {};
        held_.reset();
    }

    [[nodiscard]] constexpr std::size_t size() const { return size_; }

    // Is slot `index` held at `now`? Expiry needs no sweep: an expired lease
    // simply stops being used, and allocate() reissues its slot.
    [[nodiscard]] constexpr bool used(std::size_t index,
                                      TimePoint   now) const {
        return index < size_ && now < leases_[index].until;
    }

    // Who slot `index` was last given to: nobody for a slot never given, given
    // back or declined - a declined slot is blocked, and its squatter cannot be
    // "matched" later. Who holds it NOW is this and used().
    [[nodiscard]] constexpr std::optional<Key> holder(std::size_t index) const {
        if(!held_[index]) { return std::nullopt; }
        return leases_[index].key;
    }

    // The slot `key` currently holds, if any.
    [[nodiscard]] constexpr std::optional<std::size_t> find(Key const& key,
                                                            TimePoint  now) const {
        for(std::size_t index = 0; index < size_; ++index) {
            if(used(index, now) && held_[index] && leases_[index].key == key) { return index; }
        }
        return std::nullopt;
    }

    // The slot to offer `key`: the one it already holds, else the first free
    // one. Pure lookup - nothing is held until commit() - and `leasable` is
    // consulted on BOTH paths (see the header comment for why an existing
    // lease does not exempt its address from screening).
    template<std::predicate<std::size_t> Leasable>
    [[nodiscard]] constexpr std::optional<std::size_t> allocate(Key const&      key,
                                                                TimePoint       now,
                                                                Leasable const& leasable) const {
        for(std::size_t index = 0; index < size_; ++index) {
            if(used(index, now) && held_[index] && leases_[index].key == key && leasable(index)) {
                return index;
            }
        }
        for(std::size_t index = 0; index < size_; ++index) {
            if(!used(index, now) && leasable(index)) { return index; }
        }
        return std::nullopt;
    }

    // Hold slot `index` for `key` until `until`. Renewal is the same call: the
    // deadline moves, the key stays.
    constexpr void commit(std::size_t index,
                          Key const&  key,
                          TimePoint   until) {
        if(index >= size_) { return; }
        leases_[index] = {key, until};
        held_[index]   = true;
    }

    // Free the slot immediately (a RELEASE): the address may be reissued at
    // once, to anyone.
    constexpr void release(std::size_t index) {
        if(index >= size_) { return; }
        leases_[index] = {};
        held_[index]   = false;
    }

    // Block the slot until `until` without an owner (a DECLINE: "the address
    // you gave me is already in use"). Someone unknown squats on the address,
    // so it must sit out a poison window - the v4 server uses five minutes -
    // rather than go straight to the next client and collide again.
    constexpr void decline(std::size_t index,
                           TimePoint   until) {
        if(index >= size_) { return; }
        leases_[index] = {Key{}, until};
        held_[index]   = false;
    }

    // Slots held right now, for status reporting.
    [[nodiscard]] constexpr std::size_t usedCount(TimePoint now) const {
        std::size_t held = 0;
        for(std::size_t index = 0; index < size_; ++index) {
            if(used(index, now)) { ++held; }
        }
        return held;
    }

private:
    // The key means something only while the slot's bit in `held_` is set.
    struct Lease {
        Key       key{};
        TimePoint until{};
    };

    std::array<Lease, MaxLeases> leases_{};
    std::bitset<MaxLeases>       held_{};
    std::size_t                  size_{MaxLeases};
};

}   // namespace Kvasir::Net

// Tests for LeasePool, the lease bookkeeping the DHCPv4 and DHCPv6 servers
// share. The container knows nothing about addresses or wire formats - what it
// owns is the slot table: find-by-key-else-first-free allocation, expiry by
// deadline, the release/decline distinction, and the rule that the owner's
// `leasable` screening applies on BOTH allocation paths. Each of those is a
// behaviour one of the servers once got wrong on its own, which is why the
// machinery is shared now and tested here once.

#include "kvasir/Net/LeasePool.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>

using namespace Kvasir::Net;
using namespace std::chrono_literals;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-68s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// The v4 shape: keys are hardware addresses. The v6 servers key on a DUID
// hash, which for the pool is just a different equality-comparable Key.
using Key       = std::array<std::uint8_t, 6>;
using TimePoint = std::chrono::steady_clock::time_point;
using Pool      = LeasePool<Key, 4, TimePoint>;

constexpr Key clientA{0x02, 0, 0, 0, 0, 0xa};
constexpr Key clientB{0x02, 0, 0, 0, 0, 0xb};
constexpr Key clientC{0x02, 0, 0, 0, 0, 0xc};
constexpr Key clientD{0x02, 0, 0, 0, 0, 0xd};
constexpr Key clientE{0x02, 0, 0, 0, 0, 0xe};

constexpr auto anyIndex = [](std::size_t) { return true; };

// What one more lease costs, read off two capacities. footprint() (NetTraits.hpp) charges 16 bytes per lease per
// family: the key and its deadline. The v6 server's key is 64 bits (Dhcpv6Server::clientKey), and the firmware's
// clocks count in 64 bits too, so whatever says "held by nobody" may not live in the slot: as a std::optional key it
// padded a v6 lease to 24 bytes.
template<typename K>
constexpr std::size_t bytesPerLease
  = (sizeof(LeasePool<K, 16, TimePoint>) - sizeof(LeasePool<K, 8, TimePoint>)) / 8;

// Everything the pool does is constant-expression material, so the whole
// lifecycle can run under consteval - which is also what proves no path hides
// undefined behaviour.
constexpr bool aLeaseLifecycleRunsAtCompileTime() {
    Pool       pool;
    auto const start = TimePoint{} + 1000s;
    pool.reset();

    auto const slot = pool.allocate(clientA, start, anyIndex);
    if(!slot || *slot != 0) { return false; }
    pool.commit(*slot, clientA, start + 60s);
    if(!pool.used(0, start) || pool.holder(0) != clientA) { return false; }
    if(pool.find(clientA, start) != std::optional<std::size_t>{0}) { return false; }
    pool.release(0);
    return !pool.used(0, start) && pool.find(clientA, start) == std::nullopt;
}

static_assert(aLeaseLifecycleRunsAtCompileTime());

}   // namespace

int main() {
    auto const start = TimePoint{} + 1000s;

    {
        Pool pool;
        pool.reset();

        auto const first = pool.allocate(clientA, start, anyIndex);
        check(first == std::optional<std::size_t>{0}, "a fresh pool allocates the first slot");
        if(first) { pool.commit(*first, clientA, start + 60s); }

        auto const second = pool.allocate(clientB, start, anyIndex);
        check(second == std::optional<std::size_t>{1}, "a second client gets the next free slot");
        if(second) { pool.commit(*second, clientB, start + 60s); }

        check(pool.allocate(clientA, start, anyIndex) == first,
              "re-allocating the same key returns the slot it already holds");
        check(pool.find(clientA, start) == first, "find locates a held key");
        check(pool.find(clientE, start) == std::nullopt, "find refuses an unknown key");
        check(pool.usedCount(start) == 2, "used_count sees both leases");
    }

    {
        Pool pool;
        pool.reset();
        for(auto const& key : {clientA, clientB, clientC, clientD}) {
            auto const slot = pool.allocate(key, start, anyIndex);
            if(slot) { pool.commit(*slot, key, start + 60s); }
        }
        check(pool.allocate(clientE, start, anyIndex) == std::nullopt,
              "a full pool refuses a fifth client");
        check(pool.allocate(clientB, start, anyIndex) == std::optional<std::size_t>{1},
              "but still finds an existing holder's slot");
    }

    {
        Pool pool;
        pool.reset();
        auto const slot = pool.allocate(clientA, start, anyIndex);
        if(slot) { pool.commit(*slot, clientA, start + 60s); }

        auto const later = start + 61s;
        check(!pool.used(0, later), "a lease past its deadline is no longer used");
        check(pool.allocate(clientB, later, anyIndex) == std::optional<std::size_t>{0},
              "expiry frees the slot for the next client");
        check(pool.usedCount(later) == 0, "used_count ignores expired leases");
    }

    {
        Pool pool;
        pool.reset();
        auto const slot = pool.allocate(clientA, start, anyIndex);
        if(slot) { pool.commit(*slot, clientA, start + 3600s); }

        pool.decline(0, start + 300s);
        check(pool.find(clientA, start) == std::nullopt,
              "a declined slot no longer answers to its old key");
        check(pool.allocate(clientB, start, anyIndex) == std::optional<std::size_t>{1},
              "the poison window keeps the declined slot out of allocation");
        check(pool.allocate(clientB, start + 300s, anyIndex) == std::optional<std::size_t>{0},
              "the poison window ends and the slot is reissued");

        pool.commit(0, clientB, start + 3600s);
        pool.release(0);
        check(pool.allocate(clientC, start, anyIndex) == std::optional<std::size_t>{0},
              "release frees the slot immediately, with no poison window");
    }

    {
        // A declined slot has no holder - and no key value may stand for "none", because every key value is one a
        // client can have: a chaddr of 00:00:00:00:00:00 for the v4 server, a DUID that hashes to 0 for the v6 one.
        // The pool once stored Key{} for a DECLINE, and the client whose key that was found the poisoned slot as its
        // own: allocate() offered it, and the servers' "the client holding it" read it as theirs.
        constexpr Key zero{};
        Pool          pool;
        pool.reset();
        pool.commit(0, clientA, start + 3600s);
        pool.decline(0, start + 300s);
        check(pool.allocate(zero, start, anyIndex) == std::optional<std::size_t>{1},
              "the key of all zeroes is not given the declined slot");
        check(pool.find(zero, start) == std::nullopt,
              "nor does it find the declined slot as its own");
        check(!pool.holder(0).has_value() && pool.used(0, start),
              "the declined slot is held by nobody, and out of service");

        pool.commit(1, zero, start + 3600s);
        check(pool.find(zero, start) == std::optional<std::size_t>{1} && pool.holder(1) == zero,
              "the key of all zeroes is an ordinary client once it holds a slot");
        pool.release(1);
        check(!pool.holder(1).has_value() && pool.find(zero, start) == std::nullopt,
              "and a released slot is held by nobody either");

        pool.commit(2, clientB, start + 3600s);
        pool.reset();
        check(!pool.holder(2).has_value(), "nor, after a reset, a slot held before it");
    }

    check(bytesPerLease<Key> <= 16 && bytesPerLease<std::uint64_t> <= 16,
          "a lease costs the 16 bytes footprint() charges, with a 64-bit key too");

    {
        // The screening rule: `leasable` is asked on the find-by-key path too.
        // An address that became screened after it was issued must not go back
        // to its old owner - the lease names it, the predicate outranks it.
        Pool pool;
        pool.reset();
        auto const slot = pool.allocate(clientA, start, anyIndex);
        if(slot) { pool.commit(*slot, clientA, start + 3600s); }

        auto const screened = [](std::size_t index) { return index != 0; };
        check(pool.allocate(clientA, start, screened) == std::optional<std::size_t>{1},
              "a screened slot is not re-handed to its own key");
        check(pool.allocate(clientB, start, screened) == std::optional<std::size_t>{1},
              "fresh allocation skips a screened slot");
        auto const nothing = [](std::size_t) { return false; };
        check(pool.allocate(clientB, start, nothing) == std::nullopt,
              "a predicate refusing everything empties the pool");
    }

    {
        Pool pool;
        pool.reset(2);
        check(pool.size() == 2, "reset adopts the active pool size");
        pool.commit(0, clientA, start + 60s);
        pool.commit(1, clientB, start + 60s);
        check(pool.allocate(clientC, start, anyIndex) == std::nullopt,
              "slots beyond the active size do not exist");
        pool.commit(3, clientC, start + 60s);
        check(!pool.used(3, start), "commit past the active size is refused");

        pool.reset(9);
        check(pool.size() == 4, "the active size is clamped to capacity");
        check(pool.usedCount(start) == 0, "reset wipes every lease");
    }

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

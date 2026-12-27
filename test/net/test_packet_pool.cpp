// Tests for the packet pool's slot bookkeeping, and the regression test for
// the small-slot overflow.
//
// The pool has two slot classes: many small ones sized for an Ethernet frame,
// and a few large ones sized for a reassembled datagram. That split is what
// keeps the pool affordable, but it means a Packet's real capacity depends on
// which class its slot came from - and every bound in Packet used to be
// computed from the pool-wide MAXIMUM instead.
//
// The consequence was not subtle: tailroom() on a small slot over-reported by
// (LargeSlotSize - SmallSlotSize), so a caller that asked "is there room?"
// and then wrote that much wrote straight into the NEXT slot - another
// in-flight packet. The CYW43 driver does exactly that (gate on tailroom(),
// then append the bus alignment pad).
//
// The clang tree builds these tests with ASan, and under ASan Packet.hpp keeps a poisoned guard tail behind every
// slot and poisons every free slot: a reintroduced overflow fails loudly rather than corrupting a neighbour and being
// blamed on the network later. ASan alone does not see it - the slots of a class are one array, so a write past one
// slot's end is a write inside the pool object (testGuardTailsAndFreeSlotsArePoisoned). The gcc tree has no ASan:
// there only the bounds checks below judge.

#include "HostEnvironment.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Packet.hpp"

#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <vector>

#ifdef __SANITIZE_ADDRESS__
    #include <sanitizer/asan_interface.h>
#endif

using namespace Kvasir::Net;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-62s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// Traits with BOTH slot classes present and clearly different sizes, which is
// the shipped shape (largeSlots = 2) and the only configuration in which the
// bug can appear. Resolved, so the flat names (packetHeadroom, ethMtu) exist.
struct SplitSizing : BaseNetTraits {
    static constexpr PacketSizing packets{.count = 4, .largeSlots = 2};
};

using SplitTraits = ResolvedTraits<SplitSizing>;
using Pool        = PacketPool<SplitTraits>;

static_assert(Pool::smallSlotSize < Pool::largeSlotSize,
              "these tests need the two slot classes to differ");

// ---------------------------------------------------------------------------

void testTailroomMatchesSlotClass() {
    Pool pool;

    // A small request lands in a small slot while small slots are free.
    auto small = pool.allocate(64);
    check(static_cast<bool>(small), "small allocation succeeds");
    // headroom + 64 used; the rest of THIS slot is what remains - not the
    // large-slot size.
    std::size_t const expect = Pool::smallSlotSize - SplitTraits::packetHeadroom - 64;
    check(small.tailroom() == expect, "tailroom reflects the small slot, not the pool maximum");
    check(small.storage().size() == Pool::smallSlotSize, "storage() spans the small slot only");
}

void testAppendUpToTailroomStaysInBounds() {
    // The regression proper: ask for the whole tailroom and write it. Under ASan, a wrong bound here writes into
    // the poisoned guard tail behind the slot (Packet.hpp) and stops the test - plain ASan would not: the next slot
    // is part of the same array.
    // A packet in the neighbouring slot first, as the CYW43 driver met it: the slot behind the one written is in use,
    // not the pool's own bookkeeping, so a spill is no out-of-range index the standard library would stop.
    Pool       pool;
    auto const neighbour = pool.allocate(64);
    auto       p         = pool.allocate(SplitTraits::ethMtu - 128);
    check(static_cast<bool>(p) && static_cast<bool>(neighbour), "near-MTU allocation succeeds");

    std::size_t const room = p.tailroom();
    check(p.append(room), "append of exactly tailroom() bytes is accepted");
    auto const d = p.data();
    std::memset(d.data(),
                0xAB,
                d.size());   // under ASan, the guard tail behind the slot catches a spill
    check(p.tailroom() == 0, "tailroom is zero once fully appended");
    check(!p.append(1), "one byte past the slot is refused");
}

void testFullFrameInASmallSlot() {
    // The exact CYW43 shape: a maximum-size frame in a small slot must report
    // no tailroom at all, so the driver's alignment pad is refused rather than
    // written into the neighbouring packet.
    Pool pool;
    auto p = pool.allocate(SplitTraits::ethMtu);
    check(static_cast<bool>(p), "full-MTU allocation succeeds");
    check(p.tailroom() == 0, "a full frame in a small slot reports NO tailroom");
    check(!p.append(4), "the 4-byte bus pad is refused on a full small slot");
}

void testLargeSlotKeepsItsLargerCapacity() {
    // The fix must not shrink the large slots: an oversize request still gets
    // the full reassembly-sized slot.
    Pool pool;
    auto big = pool.allocate(Pool::largeSlotSize - SplitTraits::packetHeadroom
                             - SplitTraits::packetHeadroom);
    check(static_cast<bool>(big), "large allocation succeeds");
    check(big.storage().size() == Pool::largeSlotSize, "storage() spans the whole large slot");
    check(big.tailroom() == SplitTraits::packetHeadroom, "large slot keeps its extra room");
}

void testViewClampsToTheSlot() {
    Pool pool;
    auto p = pool.allocate(64);
    // A driver placing a window past the end of a SMALL slot must be clamped
    // to that slot, not to the large-slot size.
    p.view(0, Pool::largeSlotSize);
    check(p.data().size() <= Pool::smallSlotSize, "view() is clamped to the small slot");
    auto const d = p.data();
    if(!d.empty()) { std::memset(d.data(), 0x5A, d.size()); }   // ASan again
    check(true, "writing the clamped view stays in bounds");
}

void testBorrowedLargeSlotReportsLargeCapacity() {
    // When small slots run out, a small request borrows a LARGE slot. Its
    // capacity is then genuinely the large one - the bound must follow the
    // slot actually handed out, not the size class that was asked for.
    Pool                             pool;
    std::vector<Packet<SplitTraits>> held;
    held.reserve(SplitTraits::packetPoolSize);
    for(std::size_t i = 0; i < SplitTraits::packetPoolSize; ++i) {
        held.push_back(pool.allocate(64));
    }
    auto borrowed = pool.allocate(64);   // no small slots left -> large slot
    check(static_cast<bool>(borrowed),
          "small request borrows a large slot when small ones are gone");
    check(borrowed.storage().size() == Pool::largeSlotSize,
          "a borrowed large slot reports the large capacity");
    std::size_t const room = borrowed.tailroom();
    check(borrowed.append(room), "the borrowed slot's full tailroom is writable");
    auto const d = borrowed.data();
    std::memset(d.data(), 0x33, d.size());
    check(true, "writing the borrowed slot's tailroom stays in bounds");
}

void testSlotsReturnToTheirOwnClass() {
    Pool              pool;
    std::size_t const small0 = pool.available() - pool.availableLarge();
    std::size_t const large0 = pool.availableLarge();
    {
        auto const a = pool.allocate(64);
        auto const b = pool.allocate(Pool::largeSlotSize - 2 * SplitTraits::packetHeadroom);
        check(pool.availableLarge() == large0 - 1, "the large request took a large slot");
        (void)a;
        (void)b;
    }
    check(pool.availableLarge() == large0, "large slot came back");
    check(pool.available() - pool.availableLarge() == small0, "small slot came back");
}

// ---------------------------------------------------------------------------
// The tiny class.
//
// Same shape of bug is available one class further down: a tiny slot is 352
// bytes where a small one is 1632, so anything that computes a bound from the
// wrong class over-reports by 1280 and writes into a neighbour. Every capacity
// test above is therefore repeated here against the smallest class, which is
// the one with the least room to absorb a mistake.

struct TinySizing : BaseNetTraits {
    static constexpr PacketSizing packets{.count      = 4,
                                          .tinySlots  = 3,
                                          .tinyBytes  = 256,
                                          .largeSlots = 2};
};

using TinyTraits = ResolvedTraits<TinySizing>;
using TinyPool   = PacketPool<TinyTraits>;

void testASmallFrameTakesATinySlot() {
    TinyPool pool;
    auto     ack = pool.allocate(64);   // a pure TCP acknowledgement
    check(static_cast<bool>(ack), "a 64-byte frame allocates");
    check(pool.availableTiny() == TinyPool::tinySlots - 1, "and it came from the tiny class");
    check(pool.availableSmall() == TinyPool::smallSlots, "leaving the small class untouched");
    check(ack.storage().size() == TinyPool::tinySlotSize, "storage() spans exactly the tiny slot");
}

void testTinySlotBoundsAreItsOwn() {
    TinyPool pool;
    auto     p = pool.allocate(64);
    // The 1280-byte lie: tailroom must come from TinySlotSize, never from the
    // small or pool-wide maximum.
    check(p.tailroom() == TinyPool::tinySlotSize - TinyTraits::packetHeadroom - 64,
          "tailroom is the tiny slot's own remaining room");

    std::size_t const room = p.tailroom();
    check(p.append(room), "the tiny slot's full tailroom is writable");
    auto const d = p.data();
    std::memset(d.data(), 0x7E, d.size());   // ASan catches a spill into slot n+1
    check(true, "writing a tiny slot's full tailroom stays in bounds");

    p.view(0, TinyPool::largeSlotSize);
    check(p.data().size() <= TinyPool::tinySlotSize, "view() is clamped to the tiny slot");
}

void testARequestEscalatesButNeverDemotes() {
    TinyPool                        pool;
    std::vector<Packet<TinyTraits>> held;
    held.reserve(TinyPool::tinySlots);

    // Escalate: with the tiny class empty, a tiny request takes a small slot
    // rather than failing. Memory sitting idle while traffic drops is worse.
    for(std::size_t i = 0; i < TinyPool::tinySlots; ++i) { held.push_back(pool.allocate(64)); }
    check(pool.availableTiny() == 0, "the tiny class is exhausted");
    auto escalated = pool.allocate(64);
    check(static_cast<bool>(escalated), "a tiny request still succeeds");
    check(escalated.storage().size() == TinyPool::smallSlotSize,
          "having escalated to a small slot, whose capacity it reports");
    held.push_back(std::move(escalated));

    // Never demote. Drain small and large, leave nothing but the fact that a
    // full frame does not fit in 256 bytes - the request must be REFUSED while
    // the pool still reports slots free, which is the whole point of classing.
    while(pool.availableSmall() > 0) { held.push_back(pool.allocate(TinyTraits::ethMtu)); }
    while(pool.availableLarge() > 0) { held.push_back(pool.allocate(TinyTraits::ethMtu)); }
    held.push_back(pool.allocate(64));   // frees nothing; takes the last tiny, if any

    auto const refused = pool.allocate(TinyTraits::ethMtu);
    check(!refused, "a full frame is refused rather than given a slot too small for it");
}

void testTinySlotsReturnToTheirOwnClass() {
    TinyPool pool;
    {
        auto const a = pool.allocate(64);
        auto const b = pool.allocate(1000);
        check(pool.availableTiny() == TinyPool::tinySlots - 1, "tiny taken");
        check(pool.availableSmall() == TinyPool::smallSlots - 1, "small taken");
        (void)a;
        (void)b;
    }
    check(pool.availableTiny() == TinyPool::tinySlots, "tiny slot came back to the tiny class");
    check(pool.availableSmall() == TinyPool::smallSlots, "small slot came back to the small one");
}

void testPeakReportsWhatEachClassActuallyNeeded() {
    // This is the measurement the sizing decision rests on, so it has to be
    // right: a peak that under-reports would justify a pool too small to run.
    TinyPool pool;
    {
        auto const a = pool.allocate(64);
        auto const b = pool.allocate(64);
        auto const c = pool.allocate(1000);
        (void)a;
        (void)b;
        (void)c;
    }
    // Released again - the PEAK must survive the release, or it measures the
    // instant rather than the high-water mark.
    auto const peak = pool.peakInUse();
    check(peak.tiny == 2, "peak tiny is the high-water mark, not the current count");
    check(peak.small == 1, "peak small likewise");
    check(peak.large == 0, "a class that was never used reports zero");
}

void testAPoolWithNoTinyClassIsUnchanged() {
    // tinySlots defaults to 0, so every existing configuration must behave
    // exactly as it did - including the index arithmetic, which now has a
    // partition boundary at zero.
    Pool pool;
    check(Pool::tinySlots == 0, "the tiny class is off by default");
    auto p = pool.allocate(64);
    check(static_cast<bool>(p), "a small frame still allocates");
    check(p.storage().size() == Pool::smallSlotSize, "from a small slot, as before");
}

// Under ASan: a taken slot is addressable to its last byte and not one byte further (the guard tail, poisoned while
// the neighbour is in use too), and a free slot is poisoned whole - a use after release is reported. This is what
// makes the overflow tests above fail: the small-slot tailroom bug wrote past a small slot into its neighbour, inside
// one array, and ASan without these poisoned bytes saw nothing.
template<typename P>
void checkPoisoning(char const* name) {
#ifdef __SANITIZE_ADDRESS__
    P                                        pool;
    std::vector<decltype(pool.allocate(64))> held;
    held.reserve(P::totalSlots);
    for(std::size_t i = 0; i < P::totalSlots; ++i) { held.push_back(pool.allocate(64)); }
    bool open    = true;
    bool guarded = true;
    for(auto& p : held) {
        auto const s = p.storage();
        open         = open && __asan_region_is_poisoned(s.data(), s.size()) == nullptr;
        guarded      = guarded && __asan_address_is_poisoned(s.data() + s.size()) != 0;
    }
    std::printf("  %s:\n", name);
    check(open, "every byte of a taken slot is addressable");
    check(guarded, "the byte behind every taken slot is poisoned (its neighbour taken too)");

    auto const freed = held.front().storage();
    held.front().reset();
    check(__asan_address_is_poisoned(freed.data()) != 0
            && __asan_address_is_poisoned(freed.data() + freed.size() - 1) != 0,
          "a released slot is poisoned, first byte to last");
    auto again = pool.allocate(64);
    check(again.storage().data() == freed.data()
            && __asan_region_is_poisoned(freed.data(), freed.size()) == nullptr,
          "taken again, the same slot is addressable again");

    // The pool's memory goes back to its owner addressable: another object built in the same bytes later is not
    // reported for touching what the pool poisoned.
    std::optional<P> place;
    place.emplace();
    place.reset();
    check(__asan_region_is_poisoned(&place, sizeof(place)) == nullptr,
          "a destroyed pool leaves its memory addressable");
#else
    std::printf("  %s: no AddressSanitizer in this build, nothing poisoned\n", name);
#endif
}

void testGuardTailsAndFreeSlotsArePoisoned() {
    checkPoisoning<Pool>("small and large slots");
    checkPoisoning<TinyPool>("tiny, small and large slots");
}

}   // namespace

int main() {
    std::printf("packet pool\n");
    testTailroomMatchesSlotClass();
    testAppendUpToTailroomStaysInBounds();
    testFullFrameInASmallSlot();
    testLargeSlotKeepsItsLargerCapacity();
    testViewClampsToTheSlot();
    testBorrowedLargeSlotReportsLargeCapacity();
    testSlotsReturnToTheirOwnClass();
    testASmallFrameTakesATinySlot();
    testTinySlotBoundsAreItsOwn();
    testARequestEscalatesButNeverDemotes();
    testTinySlotsReturnToTheirOwnClass();
    testPeakReportsWhatEachClassActuallyNeeded();
    testAPoolWithNoTinyClassIsUnchanged();
    testGuardTailsAndFreeSlotsArePoisoned();

    std::printf("%s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}

// The parts of the stack that are pure functions of their arguments, tested at
// compile time.
//
// A good deal of this stack is `constexpr` and never says so in a test:
// FrameWriter, Endian, and the address predicates are all evaluable by the
// compiler, and all of them were being covered only incidentally - by whatever
// happened to run through them while some other behaviour was under test.
// FrameWriter had 25% branch coverage that way, despite being the single class
// every outgoing frame in the stack is built through.
//
// Every case is a `constexpr` function asserted at compile time AND called
// again from main(). The static_assert is the real verification - a failure
// names the expression, and a case that is not constant-evaluable does not
// compile, which keeps the constexpr promise of these types honest.
//
// Running them a second time at run time looks redundant and is not: a
// `consteval`/static_assert-only file executes nothing, so llvm-cov credits it
// with nothing, and FrameWriter would still read 25% branch coverage while
// being thoroughly tested. The second call is what makes the coverage report
// tell the truth about what is checked.
//
// Deliberately NOT here: anything touching Checksum::add, which reads through
// an aligned std::uint32_t const* and cannot be constant-evaluated. See the
// note in Checksum.hpp for why that cast earns its keep.

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/FrameWriter.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <array>
#include <cstdio>
#include <span>

using namespace Kvasir::Net;

namespace {

// ---------------------------------------------------------------------------
// FrameWriter
// ---------------------------------------------------------------------------

// The buffer has to live inside the constant evaluation, so each case is its
// own function rather than a shared fixture.
constexpr std::size_t writtenByAFullFrame() {
    std::array<std::byte, 32>      storage{};
    FrameWriter                    writer{storage};
    std::array<std::byte, 6> const payload{};
    writer.write(payload);
    writer.write(payload);
    return writer.written();
}

static_assert(writtenByAFullFrame() == 12,
              "written() counts every byte accepted");

constexpr bool anEmptyWriterHasWrittenNothing() {
    std::array<std::byte, 8> storage{};
    FrameWriter const        writer{storage};
    return writer.written() == 0 && !writer.overflowed() && writer.remaining().size() == 8
        && writer.bytes().empty();
}

static_assert(anEmptyWriterHasWrittenNothing());

// The whole reason this class exists: writing past the end is recorded rather
// than done. The bytes that fit are still written - a truncated frame is
// useless, but a frame that scribbled past its buffer is a memory bug.
constexpr bool anOverlongWriteIsTruncatedAndRecorded() {
    std::array<std::byte, 4>       storage{};
    FrameWriter                    writer{storage};
    std::array<std::byte, 6> const payload{std::byte{1},
                                           std::byte{2},
                                           std::byte{3},
                                           std::byte{4},
                                           std::byte{5},
                                           std::byte{6}};
    writer.write(payload);
    return writer.overflowed() && writer.written() == 4 && writer.remaining().empty()
        && storage[0] == std::byte{1} && storage[3] == std::byte{4};
}

static_assert(anOverlongWriteIsTruncatedAndRecorded());

// A write that exactly fills the buffer is NOT an overflow. This is the
// boundary the flag is easiest to get wrong at, in either direction.
constexpr bool anExactFitIsNotAnOverflow() {
    std::array<std::byte, 4>       storage{};
    FrameWriter                    writer{storage};
    std::array<std::byte, 4> const payload{};
    writer.write(payload);
    return !writer.overflowed() && writer.written() == 4 && writer.remaining().empty();
}

static_assert(anExactFitIsNotAnOverflow());

// Once set, the flag stays set: a caller checks it once at the end rather than
// after every field, so a later write that happens to fit must not clear it.
constexpr bool theOverflowFlagIsSticky() {
    std::array<std::byte, 4>       storage{};
    FrameWriter                    writer{storage};
    std::array<std::byte, 6> const tooMuch{};
    writer.write(tooMuch);
    writer.write(std::span<std::byte const>{});   // fits trivially
    return writer.overflowed();
}

static_assert(theOverflowFlagIsSticky());

// carve() hands back a field the caller fills itself - a checksum slot, say.
constexpr bool carveYieldsAWritableFieldInsideTheFrame() {
    std::array<std::byte, 8> storage{};
    FrameWriter              writer{storage};
    auto const               field = writer.carve(2);
    if(field.size() != 2 || writer.written() != 2) { return false; }
    field[0] = std::byte{0xab};
    field[1] = std::byte{0xcd};
    return storage[0] == std::byte{0xab} && storage[1] == std::byte{0xcd}
        && writer.remaining().size() == 6;
}

static_assert(carveYieldsAWritableFieldInsideTheFrame());

// An oversized carve is clamped and recorded, exactly as a write is -
// otherwise a caller would get a span longer than the buffer it points into.
constexpr bool anOverlongCarveIsClampedAndRecorded() {
    std::array<std::byte, 4> storage{};
    FrameWriter              writer{storage};
    auto const               field = writer.carve(10);
    return writer.overflowed() && field.size() == 4 && writer.remaining().empty();
}

static_assert(anOverlongCarveIsClampedAndRecorded());

// advance_to() is how a header writer hands the cursor back. bytes() must then
// cover everything written so far, which is what a checksum over the frame
// needs.
constexpr bool advanceToMovesTheCursorAndBytesFollowsIt() {
    std::array<std::byte, 16> storage{};
    FrameWriter               writer{storage};
    writer.advanceTo(writer.remaining().subspan(6));   // as if a header wrote 6 bytes
    std::array<std::byte, 2> const payload{};
    writer.write(payload);
    return writer.written() == 8 && writer.bytes().size() == 8 && !writer.overflowed();
}

static_assert(advanceToMovesTheCursorAndBytesFollowsIt());

// ---------------------------------------------------------------------------
// Endian - the round trip, at every width and both orders
// ---------------------------------------------------------------------------

constexpr bool bigEndianRoundTrips() {
    std::array<std::byte, 4> storage{};
    storeBigEndian<std::uint16_t>(storage, 0, 0x1234);
    if(storage[0] != std::byte{0x12} || storage[1] != std::byte{0x34}) { return false; }
    if(loadBigEndian<std::uint16_t>(storage, 0) != 0x1234) { return false; }

    storeBigEndian<std::uint32_t>(storage, 0, 0xdeadbeef);
    return storage[0] == std::byte{0xde} && storage[3] == std::byte{0xef}
        && loadBigEndian<std::uint32_t>(storage, 0) == 0xdeadbeef;
}

static_assert(bigEndianRoundTrips());

constexpr bool littleEndianRoundTrips() {
    std::array<std::byte, 4> storage{};
    storeLittleEndian<std::uint32_t>(storage, 0xdeadbeef);
    return storage[0] == std::byte{0xef} && storage[3] == std::byte{0xde}
        && loadLittleEndian<std::uint32_t>(storage) == 0xdeadbeef;
}

static_assert(littleEndianRoundTrips());

// The two orders must disagree, or one of them is wrong in a way no round-trip
// test can see.
constexpr bool theTwoOrdersAreActuallyDifferent() {
    std::array<std::byte, 2> big{};
    std::array<std::byte, 2> little{};
    storeBigEndian<std::uint16_t>(big, 0, 0x00ff);
    storeLittleEndian<std::uint16_t>(little, 0x00ff);
    return big[0] != little[0];
}

static_assert(theTwoOrdersAreActuallyDifferent());

static_assert(hostToNetwork<std::uint16_t>(0x1234) == networkToHost<std::uint16_t>(0x1234),
              "the two names are one operation - it is its own inverse");

// ---------------------------------------------------------------------------
// Address predicates
// ---------------------------------------------------------------------------

static_assert(toUint32(Ipv4Address{"1.2.3.4"}) == 0x01020304U);
static_assert(toUint32(Ipv4Address{"255.255.255.255"}) == 0xffffffffU);

// RFC 1122 section 3.2.1.3 - what may never be a host's own address.
static_assert(isUsableHostAddress(Ipv4Address{"192.0.2.50"}));
static_assert(isUsableHostAddress(Ipv4Address{"1.0.0.1"}));
static_assert(!isUsableHostAddress(Ipv4Address{"0.0.0.0"}),
              "unspecified");
static_assert(!isUsableHostAddress(Ipv4Address{"0.1.2.3"}),
              "anything in 0/8");
static_assert(!isUsableHostAddress(Ipv4Address{"127.0.0.1"}),
              "loopback");
static_assert(!isUsableHostAddress(Ipv4Address{"224.0.0.5"}),
              "multicast");
static_assert(!isUsableHostAddress(Ipv4Address{"239.1.1.1"}),
              "multicast, top of the range");
static_assert(!isUsableHostAddress(Ipv4Address{"240.0.0.1"}),
              "reserved");
static_assert(!isUsableHostAddress(Ipv4Address{"255.255.255.255"}),
              "limited broadcast");
// The boundary: .223 is the last usable first octet, .224 the first multicast.
static_assert(isUsableHostAddress(Ipv4Address{"223.255.255.254"}));
static_assert(!isUsableHostAddress(Ipv4Address{"224.0.0.0"}));

static_assert(isContiguousMask(Ipv4Address{"255.255.255.0"}));
static_assert(isContiguousMask(Ipv4Address{"255.255.255.255"}),
              "a /32");
static_assert(isContiguousMask(Ipv4Address{"0.0.0.0"}),
              "a /0 - a run of zero ones");
static_assert(isContiguousMask(Ipv4Address{"255.255.254.0"}),
              "a /23");
static_assert(!isContiguousMask(Ipv4Address{"255.0.255.0"}),
              "holes in the middle");
static_assert(!isContiguousMask(Ipv4Address{"255.255.0.1"}),
              "a one below the run of zeroes");

// RFC 1122 section 3.3.6, the overload that knows the subnet.
static_assert(isUsableHostAddress(Ipv4Address{"192.0.2.50"},
                                  Ipv4Address{"255.255.255.0"}));
static_assert(!isUsableHostAddress(Ipv4Address{"192.0.2.255"},
                                   Ipv4Address{"255.255.255.0"}),
              "the subnet's directed broadcast");
static_assert(!isUsableHostAddress(Ipv4Address{"192.0.2.0"},
                                   Ipv4Address{"255.255.255.0"}),
              "the subnet's network address");
// The same address is an ordinary host under a shorter mask, which is why the
// predicate cannot be written without one.
static_assert(isUsableHostAddress(Ipv4Address{"192.0.2.255"},
                                  Ipv4Address{"255.255.0.0"}),
              ".255 is a normal host on a /16");
static_assert(!isUsableHostAddress(Ipv4Address{"192.0.255.255"},
                                   Ipv4Address{"255.255.0.0"}),
              "and the /16's own broadcast is still refused");
// A mask that is not a run of ones makes "the host part" meaningless.
static_assert(!isUsableHostAddress(Ipv4Address{"192.0.2.50"},
                                   Ipv4Address{"255.0.255.0"}));

// RFC 3021: a /31 point-to-point link has no network or broadcast address -
// BOTH of its addresses are usable hosts. Applying the /24 reasoning to one
// would reject every address on the link, so the exemption is not cosmetic.
static_assert(isUsableHostAddress(Ipv4Address{"203.0.113.0"},
                                  Ipv4Address{"255.255.255.254"}));
static_assert(isUsableHostAddress(Ipv4Address{"203.0.113.1"},
                                  Ipv4Address{"255.255.255.254"}));
// And a /32 is a single host route, not a subnet with ends to avoid.
static_assert(isUsableHostAddress(Ipv4Address{"203.0.113.7"},
                                  Ipv4Address{"255.255.255.255"}));

// RFC 1112 section 6.4: the low 23 bits of the group go into 01:00:5e:00:00:00.
// The 24th bit is dropped, which is why 224.0.0.1 and 225.0.0.1 share a MAC -
// a real ambiguity the stack has to tolerate, not a bug to fix here.
static_assert(Ipv4Address{"224.0.0.1"}.toMulticastMac() == MacAddress{"01:00:5e:00:00:01"});
static_assert(Ipv4Address{"239.255.255.250"}.toMulticastMac() == MacAddress{"01:00:5e:7f:ff:fa"});
static_assert(Ipv4Address{"224.0.0.1"}.toMulticastMac()
              == Ipv4Address{"225.0.0.1"}.toMulticastMac());

// ---------------------------------------------------------------------------
// The same cases again, at run time.
//
// The predicates are re-checked through a table walked with a runtime index, so
// the compiler cannot fold the calls away and the coverage build sees them
// actually execute.
// ---------------------------------------------------------------------------

struct AddressCase {
    Ipv4Address address;
    Ipv4Address mask;
    bool        usable;
    char const* what;
};

std::array<AddressCase, 12> const addressCases{
  {{Ipv4Address{"192.0.2.50"}, Ipv4Address{"255.255.255.0"}, true, "an ordinary host"},
   {Ipv4Address{"192.0.2.255"}, Ipv4Address{"255.255.255.0"}, false, "the subnet broadcast"},
   {Ipv4Address{"192.0.2.0"}, Ipv4Address{"255.255.255.0"}, false, "the network address"},
   {Ipv4Address{"192.0.2.255"}, Ipv4Address{"255.255.0.0"}, true, ".255 on a /16"},
   {Ipv4Address{"192.0.255.255"}, Ipv4Address{"255.255.0.0"}, false, "the /16's broadcast"},
   {Ipv4Address{"192.0.2.50"}, Ipv4Address{"255.0.255.0"}, false, "a non-contiguous mask"},
   {Ipv4Address{"203.0.113.0"}, Ipv4Address{"255.255.255.254"}, true, "the low half of a /31"},
   {Ipv4Address{"203.0.113.1"}, Ipv4Address{"255.255.255.254"}, true, "the high half of a /31"},
   {Ipv4Address{"203.0.113.7"}, Ipv4Address{"255.255.255.255"}, true, "a /32 host route"},
   {Ipv4Address{"0.0.0.0"}, Ipv4Address{"255.255.255.0"}, false, "the unspecified address"},
   {Ipv4Address{"127.0.0.1"}, Ipv4Address{"255.0.0.0"}, false, "loopback"},
   {Ipv4Address{"224.0.0.5"}, Ipv4Address{"255.255.255.0"}, false, "multicast"}}
};

// ---------------------------------------------------------------------------
// Seq: sequence space wraps, so it is compared within half the range and never
// with a plain <.
// ---------------------------------------------------------------------------

template<typename T>
concept LessComparable = requires(T a, T b) { a < b; };
template<typename T>
concept ImplicitFromRaw = std::convertible_to<std::uint32_t, T>;
static_assert(!LessComparable<Seq>,
              "a plain < on sequence numbers does not compile");
static_assert(!ImplicitFromRaw<Seq>,
              "a raw integer only becomes a Seq explicitly");
static_assert(!std::convertible_to<Seq,
                                   std::uint32_t>,
              "and only leaves through value()");

constexpr bool orderingHoldsAcrossTheWrap() {
    Seq const old{0xFFFF'FFF0U};
    Seq const young = old + 0x20;   // wrapped past zero
    return young.value() == 0x10U && seqLt(old, young) && seqGt(young, old) && before(old, young)
        && after(young, old) && seqLeq(old, old) && seqGeq(young, young);
}

constexpr bool distancesAreForwardAndModular() {
    Seq const una{0xFFFF'FF00U};
    Seq const nxt = una + 0x300;
    return nxt - una == 0x300U && una - nxt == 0xFFFF'FD00U && signedDistance(una, nxt) == -0x300
        && signedDistance(nxt, una) == 0x300;
}

constexpr bool theWindowTestSpansTheWrap() {
    Seq const first{0xFFFF'FFFEU};
    Seq const last = first + 4;
    return inWindow(Seq{0}, first, last) && inWindow(first, first, last)
        && inWindow(last, first, last) && !inWindow(last + 1, first, last)
        && !inWindow(first - 1, first, last);
}

constexpr bool incrementsWrap() {
    Seq       s{0xFFFF'FFFFU};
    Seq const was = s++;
    Seq       t{1};
    t -= 2;
    return was.value() == 0xFFFF'FFFFU && s.value() == 0 && t.value() == 0xFFFF'FFFFU;
}

static_assert(orderingHoldsAcrossTheWrap());
static_assert(distancesAreForwardAndModular());
static_assert(theWindowTestSpansTheWrap());
static_assert(incrementsWrap());

int failures = 0;
int checks   = 0;

void check(bool        ok,
           char const* what) {
    ++checks;
    std::printf("  %-62s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

}   // namespace

int main() {
    std::printf("Compile-time checks, run again at run time\n");

    check(writtenByAFullFrame() == 12, "FrameWriter counts every byte accepted");
    check(anEmptyWriterHasWrittenNothing(), "a fresh writer has written nothing");
    check(anOverlongWriteIsTruncatedAndRecorded(), "an overlong write is truncated and recorded");
    check(anExactFitIsNotAnOverflow(), "a write that exactly fills is not an overflow");
    check(theOverflowFlagIsSticky(), "the overflow flag is sticky");
    check(carveYieldsAWritableFieldInsideTheFrame(),
          "reserve() yields a writable field inside the frame");
    check(anOverlongCarveIsClampedAndRecorded(), "an overlong reserve is clamped and recorded");
    check(advanceToMovesTheCursorAndBytesFollowsIt(),
          "take() advances the cursor and bytes() follows it");

    check(bigEndianRoundTrips(), "big-endian fields round trip");
    check(littleEndianRoundTrips(), "little-endian fields round trip");
    check(theTwoOrdersAreActuallyDifferent(), "the two byte orders disagree");

    check(orderingHoldsAcrossTheWrap(), "sequence order holds across the 2^32 wrap");
    check(distancesAreForwardAndModular(), "sequence distances are forward and modular");
    check(theWindowTestSpansTheWrap(), "in_window() spans the wrap");
    check(incrementsWrap(), "sequence increments wrap");

    for(auto const& c : addressCases) {
        check(isUsableHostAddress(c.address, c.mask) == c.usable, c.what);
    }

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

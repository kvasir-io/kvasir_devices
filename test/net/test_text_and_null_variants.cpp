// Two things that had almost no coverage for the same reason: nothing had a
// reason to instantiate them.
//
//   * ADDRESS TEXT. What every address in every log line looks like. It used to
//     live inside NetFormatters.hpp behind an include of uc_log, so the host
//     build could not reach it and it sat at 0%. It is now AddressText.hpp,
//     depends on nothing but the address types, and is entirely constexpr.
//
//   * THE DISABLED VARIANTS. NullCounter, NullArena and the compiled-out fault
//     injector are what a `release` image actually contains: they exist so that
//     `Traits::metrics = false` costs nothing. Being no-ops is exactly why they
//     were untested, and exactly why a mistake in one is invisible - a
//     NullCounter that failed to convert to 0, or a NullArena that claimed to
//     have space, would break the shipping configuration and no test would say
//     so.
//
// Every case is asserted at compile time AND run again from main(). The
// static_assert is the real check; the second call is what makes llvm-cov
// report the truth, since a compile-time-only test executes nothing.

#include "kvasir/Net/AddressText.hpp"
#include "kvasir/Net/AssertMessage.hpp"
#include "kvasir/Net/BufferArena.hpp"
#include "kvasir/Net/Counters.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <array>
#include <cstdio>
#include <string>
#include <string_view>

using namespace Kvasir::Net;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// ---------------------------------------------------------------------------
// Address text
// ---------------------------------------------------------------------------

// Rendering into a fresh buffer and comparing, in one expression, so a case is
// one line. Returns true when the address prints as `expected`.
template<typename Address,
         std::size_t Capacity>
constexpr bool rendersAs(Address const&   address,
                         std::string_view expected) {
    std::array<char, Capacity> text{};
    return toText(address, text) == expected;
}

constexpr bool ipv4Renders() {
    return rendersAs<Ipv4Address, ipv4TextSize>(Ipv4Address{"192.0.2.1"}, "192.0.2.1")
        && rendersAs<Ipv4Address, ipv4TextSize>(Ipv4Address{"0.0.0.0"}, "0.0.0.0")
        // The widest value there is - this is what Ipv4TextSize is sized for.
        && rendersAs<Ipv4Address, ipv4TextSize>(Ipv4Address{"255.255.255.255"}, "255.255.255.255");
}

static_assert(ipv4Renders());

constexpr bool ipv6Renders() {
    return rendersAs<Ipv6Address, ipv6TextSize>(Ipv6Address{"2001:db8::1"}, "2001:db8:0:0:0:0:0:1")
        && rendersAs<Ipv6Address, ipv6TextSize>(Ipv6Address{"::"}, "0:0:0:0:0:0:0:0")
        && rendersAs<Ipv6Address, ipv6TextSize>(Ipv6Address{"fe80::1"}, "fe80:0:0:0:0:0:0:1")
        // Every group at its widest: 39 characters, the size the buffer exists
        // for. Getting this one wrong truncates the address that a log line
        // needs most.
        && rendersAs<Ipv6Address, ipv6TextSize>(
             Ipv6Address{"ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff"},
             "ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff");
}

static_assert(ipv6Renders());

constexpr bool macRenders() {
    // The padding is the point: without it 02:00:00:00:00:01 prints as
    // "2:0:0:0:0:1", which is not a MAC address anybody recognises.
    return rendersAs<MacAddress, macTextSize>(MacAddress{"de:ad:be:ef:00:01"}, "de:ad:be:ef:00:01")
        && rendersAs<MacAddress, macTextSize>(MacAddress{"02:00:00:00:00:01"}, "02:00:00:00:00:01")
        && rendersAs<MacAddress, macTextSize>(MacAddress{"ff:ff:ff:ff:ff:ff"}, "ff:ff:ff:ff:ff:ff");
}

static_assert(macRenders());

constexpr bool ipAddrDispatches() {
    return rendersAs<IpAddr, ipv6TextSize>(IpAddr{Ipv4Address{"203.0.113.1"}}, "203.0.113.1")
        && rendersAs<IpAddr, ipv6TextSize>(IpAddr{Ipv6Address{"2001:db8::2"}},
                                           "2001:db8:0:0:0:0:0:2");
}

static_assert(ipAddrDispatches());

// A buffer smaller than the address truncates rather than overrunning. Nothing
// should ever pass one, but "nothing should" is not a bounds check.
constexpr bool aShortBufferTruncates() {
    std::array<char, 4> text{};
    auto const          rendered = toText(Ipv4Address{"255.255.255.255"}, text);
    return rendered.size() <= text.size();
}

static_assert(aShortBufferTruncates());

// ---------------------------------------------------------------------------
// Address literals and the parser behind them
// ---------------------------------------------------------------------------

static_assert("192.0.2.1"_ip == Ipv4Address{"192.0.2.1"},
              "the literal and the string_view constructor agree");
static_assert("de:ad:be:ef:00:01"_mac == MacAddress{"de:ad:be:ef:00:01"});
static_assert(Ipv4Address{"255.255.255.255"}.octets[0] == std::byte{0xff});
static_assert(MacAddress{"00:11:22:33:44:55"}.octets[5] == std::byte{0x55});

// The IPv4 multicast MAC mapping, RFC 1112 section 6.4.
static_assert(Ipv4Address{"224.0.0.1"}.toMulticastMac() == MacAddress{"01:00:5e:00:00:01"});
static_assert(Ipv4Address{"239.255.255.250"}.toMulticastMac() == MacAddress{"01:00:5e:7f:ff:fa"});

// A DHCP configuration is all zeroes until a lease arrives, and the stack tests
// `own_ip == 0.0.0.0` to know it has none.
static_assert(DhcpIpConfig{}.ownIp == Ipv4Address{"0.0.0.0"});
static_assert(DhcpIpConfig{}.gateway.octets == Ipv4Address{"0.0.0.0"}.octets);
static_assert(DhcpIpConfig{}.subnetMask.octets == Ipv4Address{"0.0.0.0"}.octets);

// ---------------------------------------------------------------------------
// NullCounter - what a build with metrics turned off actually counts with
// ---------------------------------------------------------------------------

constexpr bool aNullCounterAbsorbsEveryOperation() {
    Detail::NullCounter counter{};
    ++counter;
    counter++;
    counter += 17;
    // The conversion is what matters: the metrics reporter, the admin port and
    // every comparison in the stack read a counter as a number, and code that
    // does not know metrics are off must still compile and still see zero.
    std::uint32_t const value = counter;
    return value == 0;
}

static_assert(aNullCounterAbsorbsEveryOperation());

static_assert(sizeof(Detail::NullCounter) <= 1,
              "the disabled counter must cost nothing worth measuring");

// ---------------------------------------------------------------------------
// NullArena - the arena a configuration without a shared arena is given
// ---------------------------------------------------------------------------

// The concept in BufferArena.hpp already asserts the two arenas have the same
// interface. What it cannot say is that the null one BEHAVES the way callers
// assume: acquire always fails, and every accessor reports empty rather than
// something a caller would act on.
bool aNullArenaIsConsistentlyEmpty() {
    NullArena arena{};
    bool      ok = arena.acquire() == NullArena::invalid;
    ok           = ok && arena.available() == 0;
    ok           = ok && arena.availableBytes() == 0;
    ok           = ok && arena.peakInUse() == 0;
    ok           = ok && arena.blockBytesOf(0).empty();
    ok           = ok && arena.blockBytesOf(NullArena::invalid).empty();
    // Releasing something it never handed out must be a no-op, not a write.
    arena.release(NullArena::invalid);
    arena.release(0);
    return ok && arena.available() == 0;
}

static_assert(NullArena::blockCount == 0);
static_assert(NullArena::blockBytes == 0);

// ---------------------------------------------------------------------------
// Fault injection - the name table, and the compiled-out injector
// ---------------------------------------------------------------------------

// One table, read in both directions, so the admin port cannot accept a name
// the log then prints differently.
constexpr bool faultNamesRoundTrip() {
    for(auto const& entry : faultNames()) {
        if(faultFromName(entry.name) != entry.kind) { return false; }
        if(faultName(entry.kind) != entry.name) { return false; }
    }
    return true;
}

static_assert(faultNamesRoundTrip());
static_assert(faultName(FaultKind::spiWedge) == "spi_wedge");
static_assert(faultFromName("rx_drop") == FaultKind::rxDrop);
// An unknown name must not resolve to a real fault - the admin port is
// unauthenticated, and "typo arms something else" is the worst possible
// behaviour for a facility whose whole job is to break the device.
static_assert(faultFromName("not_a_fault") == FaultKind::none);
static_assert(faultFromName("") == FaultKind::none);
static_assert(faultName(static_cast<FaultKind>(200)) == "?");

// The compiled-out injector: what a release image contains, and what makes
// `Traits::faultInjection = false` cost nothing. Every call must be inert, and
// `armed`/`fire` must answer false so the recovery paths they gate stay
// unreachable in a build that has no business breaking itself.
bool theDisabledInjectorIsInert() {
    using Off = FaultInjectorT<false>;
    Off::arm(FaultKind::spiWedge, 5);
    bool ok = !Off::armed(FaultKind::spiWedge);
    ok      = ok && !Off::fire(FaultKind::spiWedge);
    Off::disarm();
    ok = ok && !Off::armed(FaultKind::none) && !Off::fire(FaultKind::rxDrop);
    return ok && Off::remaining == 0 && Off::fired == 0 && Off::kind == FaultKind::none;
}

// forEachNonzero called `for_each`, renamed to forEach by the naming pass, and
// still compiled: nothing instantiated it until this test did.
bool onlyNonzeroCountersAreVisited() {
    NetCountersT<true> counters{};
    counters.framesReceived = 3;
    counters.ipNoRoute      = 1;
    std::size_t visited     = 0;
    bool        right       = true;
    counters.forEachNonzero([&](std::string_view name, std::string_view, std::uint32_t value) {
        ++visited;
        right
          = right
         && ((name == "frames_received" && value == 3) || (name == "ip_no_route" && value == 1));
    });
    return visited == 2 && right;
}

// ---------------------------------------------------------------------------
// The traits model itself
// ---------------------------------------------------------------------------

// validate_traits is a wall of static_asserts that only fire on a bad
// configuration; calling it here is what puts the good path on record.
static_assert(validateTraits<DefaultNetTraits>());

constexpr bool theFootprintModelAddsUp() {
    auto const bytes = footprint<DefaultNetTraits>();
    // The total is the sum of its parts. It is easy to add a component to the
    // breakdown and forget the total, and the total is the number anybody
    // actually reads.
    return bytes.total
        == bytes.tcpRings + bytes.tcpState + bytes.packetPool + bytes.outOfOrder + bytes.neighbours
             + bytes.slaacAddresses + bytes.dhcpLeases + bytes.reassembly + bytes.udp;
}

static_assert(theFootprintModelAddsUp());
static_assert(footprint<DefaultNetTraits>().total > 0,
              "a real configuration costs something");

// The message builder used by those asserts.
constexpr bool assertMessagesCarryTheirNumbers() {
    auto const message = [] {
        AssertMessage<128> m;
        m.append("needs ");
        m.append(48U);
        m.append(" of ");
        m.append(-7);
        return m;
    }();
    std::string_view const view{message.data(), message.size()};
    return view == "needs 48 of -7";
}

static_assert(assertMessagesCarryTheirNumbers());

constexpr bool anEmptyAssertMessageIsEmpty() {
    AssertMessage<16> const m;
    return m.size() == 0;
}

static_assert(anEmptyAssertMessageIsEmpty());

}   // namespace

int main() {
    std::printf("Address text, and the variants a release build ships\n");

    check(ipv4Renders(), "IPv4 addresses render, including the widest");
    check(ipv6Renders(), "IPv6 addresses render, including all-ffff");
    check(macRenders(), "MAC addresses render with each octet padded to two digits");
    check(onlyNonzeroCountersAreVisited(), "forEachNonzero visits exactly the counters that moved");
    check(ipAddrDispatches(), "IpAddr renders whichever family it holds");
    check(aShortBufferTruncates(), "a buffer that is too small truncates rather than overruns");
    // Truncated means a prefix of the full text, cut where a number no longer fits. std::to_chars leaves the
    // buffer "in an unspecified state" when the number does not fit ([charconv.to.chars]), and the view used to
    // reach over the bytes it never wrote: "255.\xff" here, from a buffer the caller had not cleared (the case
    // fuzz_address_text found, regressions/fuzz_address_text/). Filled with a byte no address prints, so a view
    // that reaches over an unwritten byte is seen.
    {
        std::array<char, 5> five{};
        five.fill('\xff');
        check(toText(Ipv4Address{"255.255.255.255"}, five) == "255.",
              "a truncated IPv4 address ends at the last number that fits");
        std::array<char, 6> six{};
        six.fill('\xff');
        check(toText(Ipv6Address{"2001:db8::1"}, six) == "2001:", "and so does an IPv6 address");
        std::array<char, 4> four{};
        four.fill('\xff');
        check(toText(MacAddress{"de:ad:be:ef:00:01"}, four) == "de:", "and a MAC");
    }

    // Parsed from a string_view the compiler cannot fold away, so the parser
    // behind the literals actually executes.
    {
        std::string const              dotted{"198.51.100.3"};
        std::string const              colons{"aa:bb:cc:dd:ee:ff"};
        Ipv4Address const              address{std::string_view{dotted}};
        MacAddress const               mac{std::string_view{colons}};
        std::array<char, ipv4TextSize> v4text{};
        std::array<char, macTextSize>  mactext{};
        check(toText(address, v4text) == "198.51.100.3",
              "an address parsed at run time round trips");
        check(toText(mac, mactext) == "aa:bb:cc:dd:ee:ff", "and so does a MAC");
        check(address.toMulticastMac().octets[0] == std::byte{0x01},
              "the multicast MAC mapping runs at run time too");

        // The v6 parser's happy paths, executed at run time - one per shape
        // the grammar distinguishes. The reject paths are below, through the
        // checked from_text entry points: the literal constructors assert
        // (build-time only by design), and those asserts used to be the only
        // checking, so under NDEBUG malformed run-time text was an
        // out-of-bounds read.
        std::array<char, ipv6TextSize> v6text{};
        for(auto const& [wire, canonical] :
            {
              std::pair<char const*, char const*>{"2001:db8:1:2:3:4:5:6", "2001:db8:1:2:3:4:5:6"},
              {         "2001:db8::7", "2001:db8:0:0:0:0:0:7"},
              {                 "::1",      "0:0:0:0:0:0:0:1"},
              {              "fe80::",   "fe80:0:0:0:0:0:0:0"},
              {                  "::",      "0:0:0:0:0:0:0:0"},
              {     "A:b:C:d:E:f:1:2",      "a:b:c:d:e:f:1:2"}
        })
        {
            std::string const text{wire};
            Ipv6Address const parsed{std::string_view{text}};
            check(toText(parsed, v6text) == canonical, "a run-time v6 parse round trips");
            check(Ipv6Address::fromText(std::string_view{text}) == parsed,
                  "and the checked parser agrees with the literal one");
        }

        // Every string below is rejected, and - more to the point of the
        // test - read without stepping past its end. Each is built on the
        // heap at exactly its length so the sanitizer sees any overrun.
        for(char const* bad : {"",
                               "1",
                               "1.2.3",
                               "1.2.3.",
                               ".1.2.3.4",
                               "1..2.3.4",
                               "1.2.3.4.5",
                               "1.2.3.256",
                               "1.2.3.4 ",
                               "a.b.c.d",
                               "1.2.3.-4",
                               "1,2,3,4"})
        {
            std::string const text{bad};
            check(!Ipv4Address::fromText(std::string_view{text}).has_value(),
                  std::string{"v4 from_text refuses \""} + bad + "\"");
        }
        for(char const* bad : {"",
                               ":",
                               ":::",
                               "1:2:3:4:5:6:7",
                               "1:2:3:4:5:6:7:8:9",
                               "1:2:3:4:5:6:7:",
                               ":1:2:3:4:5:6:7:8",
                               "12345::",
                               "g::",
                               "1::2::3",
                               "1:2:3:4:5:6:7:8::",
                               "::ffff:1.2.3.4",
                               "fe80::1%eth0",
                               "1:2:3:4:5:6:7:8 "})
        {
            std::string const text{bad};
            check(!Ipv6Address::fromText(std::string_view{text}).has_value(),
                  std::string{"v6 from_text refuses \""} + bad + "\"");
        }
        for(char const* bad : {"",
                               "aa:bb:cc:dd:ee",
                               "aa:bb:cc:dd:ee:ff:00",
                               "aa-bb-cc-dd-ee-ff",
                               "gg:bb:cc:dd:ee:ff"})
        {
            std::string const text{bad};
            check(!MacAddress::fromText(std::string_view{text}).has_value(),
                  std::string{"MAC from_text refuses \""} + bad + "\"");
        }
        check(MacAddress::fromText("aa:bb:cc:dd:ee:f0") == MacAddress{"aa:bb:cc:dd:ee:f0"},
              "MAC from_text accepts a well-formed address");
        check(Ipv4Address::fromText("192.0.2.50") == Ipv4Address{"192.0.2.50"},
              "v4 from_text accepts a well-formed address");
        check(IpAddr::fromText("::1") == IpAddr{Ipv6Address{"::1"}},
              "IpAddr::from_text picks v6 on a colon");
        check(IpAddr::fromText("203.0.113.1") == IpAddr{Ipv4Address{"203.0.113.1"}},
              "and v4 otherwise");
        check(!IpAddr::fromText("nonsense").has_value(), "and refuses anything else");
    }

    // Run again through values the compiler cannot fold, so the coverage report
    // reflects what is actually checked rather than what was constant-folded
    // away. Same cases, executed rather than proved.
    {
        std::array<char, ipv6TextSize> text{};
        IpAddr const                   v6{Ipv6Address{"2001:db8::2"}};
        IpAddr const                   v4{Ipv4Address{"203.0.113.1"}};
        check(toText(v6, text) == "2001:db8:0:0:0:0:0:2", "IpAddr dispatches to v6 at run time");
        check(toText(v4, text) == "203.0.113.1", "and to v4");

        std::array<char, macTextSize> mactext{};
        // An octet below 0x10 on each side of the padding branch.
        check(toText(MacAddress{"0f:10:00:ff:01:80"}, mactext) == "0f:10:00:ff:01:80",
              "octets either side of the padding boundary render correctly");

        auto const unknown = faultName(static_cast<FaultKind>(200));
        check(unknown == "?", "an unknown fault kind renders as '?' at run time");
    }

    check(aNullCounterAbsorbsEveryOperation(), "a disabled counter absorbs every operation");
    check(theDisabledInjectorIsInert(), "the compiled-out fault injector is inert");
    check(aNullArenaIsConsistentlyEmpty(), "a null arena reports empty through every accessor");
    check(faultNamesRoundTrip(), "every fault name round trips through the table");
    check(faultFromName("not_a_fault") == FaultKind::none, "an unknown fault name is refused");
    // Evaluated at compile time: g++ 16.2 (-std=gnu++26) folds this constexpr call into a run-time
    // initialiser that writes out of bounds (ASan SEGV at -O0); clang runs it either way.
    constexpr bool footprintAddsUp = theFootprintModelAddsUp();
    check(footprintAddsUp, "the footprint total is the sum of its parts");
    check(assertMessagesCarryTheirNumbers(), "assert messages carry their numbers");
    check(anEmptyAssertMessageIsEmpty(), "an empty assert message is empty");

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

// The small shared pieces every protocol sits on: the TLV codec, address
// parsing and formatting, the address predicates the DHCP client now screens
// offers with, and the entropy pool behind initial sequence numbers.
//
// None of these had direct tests. They are all reached through something else,
// which means a fault in them shows up as a misbehaving protocol somewhere
// further away, and gets debugged there.

#include "HostEnvironment.hpp"
#include "kvasir/Net/EntropyPool.hpp"
#include "kvasir/Net/Tlv.hpp"

#include <array>
#include <bit>
#include <cstdio>
#include <set>
#include <span>
#include <string>
#include <vector>

using namespace Kvasir::Net;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-66s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

std::vector<std::byte> bytesOf(std::initializer_list<int> values) {
    std::vector<std::byte> out;
    for(auto const value : values) { out.push_back(static_cast<std::byte>(value)); }
    return out;
}

// ---------------------------------------------------------------------------
// TLV reading

void testV4OptionsAreWalked() {
    auto const  buffer   = bytesOf({53, 1, 5, 51, 4, 0, 0, 14, 16, 255});
    std::size_t seen     = 0;
    bool        gotType  = false;
    bool        gotLease = false;
    for(auto const option : Dhcpv4Options{buffer}) {
        ++seen;
        if(option.code == 53) { gotType = option.asByte() == std::uint8_t{5}; }
        if(option.code == 51) {
            gotLease = option.asBigEndian<std::uint32_t>() == std::uint32_t{3600};
        }
    }
    check(seen == 2, "two options are found before the End marker");
    check(gotType, "a one-byte option reads back as a byte");
    check(gotLease, "a four-byte option reads back as a big-endian word");
}

void testV4PaddingIsSkippedAndEndTerminates() {
    auto const  buffer = bytesOf({0, 0, 53, 1, 1, 0, 255, 53, 1, 9});
    std::size_t seen   = 0;
    for(auto const option : Dhcpv4Options{buffer}) {
        ++seen;
        check(option.code == 53, "the only option reached is the one before End");
    }
    check(seen == 1, "padding is skipped and End stops iteration");
}

void testALengthThatRunsPastTheBufferEndsIteration() {
    // The whole point of the codec: a hostile length must stop the walk, not
    // hand out a span past the end of the input.
    auto const  buffer = bytesOf({53, 1, 5, 60, 200, 1, 2, 3});
    std::size_t seen   = 0;
    for(auto const option : Dhcpv4Options{buffer}) {
        ++seen;
        check(option.value.data() + option.value.size() <= buffer.data() + buffer.size(),
              "every value stays inside the buffer");
    }
    check(seen == 1, "an option claiming more than remains ends iteration");
}

void testAHeaderSplitByTheEndOfTheBufferIsRefused() {
    // One byte of a two-byte header.
    auto const  buffer = bytesOf({53});
    std::size_t seen   = 0;
    for(auto const option : Dhcpv4Options{buffer}) {
        (void)option;
        ++seen;
    }
    check(seen == 0, "a truncated v4 header yields nothing");

    // And for the four-byte v6 header, three bytes.
    auto const  short6 = bytesOf({0, 1, 0});
    std::size_t seen6  = 0;
    for(auto const option : Dhcpv6Options{short6}) {
        (void)option;
        ++seen6;
    }
    check(seen6 == 0, "a truncated v6 header yields nothing");
}

void testV6OptionsUseTwoByteCodesAndLengths() {
    auto const  buffer = bytesOf({0, 3, 0, 2, 0xab, 0xcd});
    std::size_t seen   = 0;
    for(auto const option : Dhcpv6Options{buffer}) {
        ++seen;
        check(option.code == 3, "the v6 code is a big-endian 16-bit value");
        check(option.asBigEndian<std::uint16_t>() == std::uint16_t{0xabcd},
              "and its value reads back big-endian");
    }
    check(seen == 1, "one v6 option is found");
}

void testV6HasNoPaddingOrTerminator() {
    // Code zero is Pad in v4 and an ordinary option code in v6. Treating it as
    // padding there would silently eat a legitimate option.
    auto const  buffer = bytesOf({0, 0, 0, 1, 0x7f});
    std::size_t seen   = 0;
    for(auto const option : Dhcpv6Options{buffer}) {
        ++seen;
        check(option.code == 0, "v6 option code 0 is an option, not padding");
    }
    check(seen == 1, "a v6 block is not terminated by a zero code");
}

void testAccessorsRefuseAValueThatIsTooShort() {
    auto const buffer = bytesOf({53, 1, 5, 255});
    for(auto const option : Dhcpv4Options{buffer}) {
        check(!option.asBigEndian<std::uint32_t>().has_value(),
              "as_big_endian<std::uint32_t> refuses a one-byte value");
        check(!option.asBigEndian<std::uint16_t>().has_value(),
              "as_big_endian<std::uint16_t> refuses a one-byte value");
        std::array<std::byte, 4> out{};
        check(!option.copyTo(std::span{out}), "copy_to refuses a value shorter than the field");
    }
}

// ---------------------------------------------------------------------------
// TLV writing

void testTheWriterRefusesToOverflow() {
    // Exactly nine bytes: a byte option costs 3 (code, length, value) and a
    // four-byte option costs 6, so the two together fill the buffer precisely
    // and anything after them must be refused.
    std::array<std::byte, 9> storage{};
    Dhcpv4OptionWriter       writer{storage};
    check(writer.putByte(53, 1), "a small option fits");
    check(writer.putBigEndian<std::uint32_t>(51, 3600),
          "and a four-byte one fills the buffer exactly");
    check(!writer.putByte(1, 0), "the next option is refused rather than truncated");
    check(!writer.ok(), "and the writer reports the overflow");
}

void testTheWriterRefusesAValueTheLengthFieldCannotExpress() {
    std::array<std::byte, 512> storage{};
    Dhcpv4OptionWriter         writer{storage};
    std::vector<std::byte>     huge(256, std::byte{0});
    check(!writer.put(60, huge), "a 256-byte value is refused in a dialect with a 1-byte length");
    check(!writer.ok(), "and marks the writer as overflowed rather than writing a wrapped length");
}

void testWhatTheWriterWritesTheReaderReads() {
    std::array<std::byte, 64> storage{};
    Dhcpv4OptionWriter        writer{storage};
    (void)writer.putByte(53, 3);
    (void)writer.putBigEndian<std::uint16_t>(57, 1500);
    (void)writer.putBigEndian<std::uint32_t>(51, 86400);
    check(writer.finish(), "the block terminates cleanly");

    std::size_t seen = 0;
    for(auto const option : Dhcpv4Options{writer.written()}) {
        ++seen;
        if(option.code == 53) { check(option.asByte() == std::uint8_t{3}, "byte round-trips"); }
        if(option.code == 57) {
            check(option.asBigEndian<std::uint16_t>() == std::uint16_t{1500},
                  "a 16-bit value round-trips");
        }
        if(option.code == 51) {
            check(option.asBigEndian<std::uint32_t>() == std::uint32_t{86400},
                  "a 32-bit value round-trips");
        }
    }
    check(seen == 3, "every written option is read back");
}

void testFinishReportsOverflowWhenThereIsNoRoomForTheTerminator() {
    std::array<std::byte, 3> storage{};
    Dhcpv4OptionWriter       writer{storage};
    check(writer.putByte(53, 1), "the option exactly fills the buffer");
    check(!writer.finish(), "finish refuses when the End marker will not fit");
}

// ---------------------------------------------------------------------------
// Address predicates - the screens the DHCP client applies to an offer.

void testUsableHostAddresses() {
    check(isUsableHostAddress(Ipv4Address{"192.0.2.50"}), "an ordinary address is usable");
    check(isUsableHostAddress(Ipv4Address{"1.2.3.4"}), "so is a low one");
    check(isUsableHostAddress(Ipv4Address{"223.255.255.254"}), "and the last unicast address");
    check(!isUsableHostAddress(Ipv4Address{"0.0.0.0"}), "the unspecified address is not");
    check(!isUsableHostAddress(Ipv4Address{"0.1.2.3"}), "nor anything in 0.0.0.0/8");
    check(!isUsableHostAddress(Ipv4Address{"127.0.0.1"}), "nor loopback");
    check(!isUsableHostAddress(Ipv4Address{"224.0.0.1"}), "nor multicast");
    check(!isUsableHostAddress(Ipv4Address{"240.0.0.1"}), "nor reserved space");
    check(!isUsableHostAddress(Ipv4Address{"255.255.255.255"}), "nor the broadcast address");
}

void testContiguousMasks() {
    check(isContiguousMask(Ipv4Address{"255.255.255.0"}), "a /24 is contiguous");
    check(isContiguousMask(Ipv4Address{"255.255.255.255"}), "a /32 is contiguous");
    check(isContiguousMask(Ipv4Address{"0.0.0.0"}), "and so, degenerately, is a /0");
    check(isContiguousMask(Ipv4Address{"255.255.254.0"}), "a /23 is contiguous");
    check(!isContiguousMask(Ipv4Address{"255.0.255.0"}), "a mask with a hole is not");
    check(!isContiguousMask(Ipv4Address{"255.255.0.255"}), "nor one with a trailing run");
    check(!isContiguousMask(Ipv4Address{"0.255.255.255"}), "nor an inverted one");
}

// ---------------------------------------------------------------------------
// IPv6 text

void testIpv6TextForms() {
    check(Ipv6Address{"::"}.isUnspecified(), "the all-zero address parses");
    check(Ipv6Address{"::1"}.bytes[15] == std::byte{1}, "a trailing group after :: lands last");
    check(Ipv6Address{"fe80::"}.isLinkLocal(), "a link-local prefix parses and is recognised");
    check(Ipv6Address{"ff02::1"}.isMulticast(), "a multicast address is recognised");

    // A fully written address, every group significant.
    auto const full = Ipv6Address{"2001:0db8:1234:5678:9abc:def0:1122:3344"};
    check(full.bytes[0] == std::byte{0x20} && full.bytes[1] == std::byte{0x01},
          "the first group of a full address is first");
    check(full.bytes[14] == std::byte{0x33} && full.bytes[15] == std::byte{0x44},
          "and the last group is last");

    // :: in the middle keeps both halves in place.
    auto const split = Ipv6Address{"2001:db8::1"};
    check(split.bytes[0] == std::byte{0x20} && split.bytes[15] == std::byte{0x01},
          ":: keeps the groups before it at the front and after it at the back");
    check(split.bytes[8] == std::byte{0} && split.bytes[9] == std::byte{0},
          "and leaves the gap zero");
}

void testSolicitedNodeIsDerivedFromTheLowBytes() {
    // The multicast group a neighbour solicitation for us is sent to. Getting
    // it wrong means never hearing that anyone is looking for us.
    auto const address = Ipv6Address{"2001:db8::11:2233:4455"};
    auto const group   = address.solicitedNode();
    check(group.isMulticast(), "a solicited-node address is multicast");
    check(group.bytes[0] == std::byte{0xff} && group.bytes[1] == std::byte{0x02},
          "in the ff02 scope");
    check(group.bytes[13] == address.bytes[13] && group.bytes[14] == address.bytes[14]
            && group.bytes[15] == address.bytes[15],
          "carrying the low three bytes of the address");
}

// ---------------------------------------------------------------------------
// Entropy

void testTheEntropyPoolMixes() {
    EntropyPool pool{};
    auto const  initial = pool.key();
    pool.stir(0x1234'5678'9abc'def0ULL);
    check(pool.key() != initial, "stirring a sample changes the key");

    // Two pools given different samples must not agree - that is the whole
    // point, since the key is the stack's secret.
    EntropyPool left{};
    EntropyPool right{};
    left.stir(1);
    right.stir(2);
    check(left.key() != right.key(), "different samples produce different keys");

    // A single flipped input bit must not leave either half of the 128-bit
    // key nearly unchanged: a 64-bit pool (the SplitMix one before) could fill
    // only one of them.
    EntropyPool a{};
    EntropyPool b{};
    a.stir(0);
    b.stir(1);
    auto const low  = std::popcount(a.key().k0 ^ b.key().k0);
    auto const high = std::popcount(a.key().k1 ^ b.key().k1);
    check(low > 16 && high > 16,
          "one flipped input bit changes many bits of both key halves (got " + std::to_string(low)
            + " and " + std::to_string(high) + ")");
}

void testStirBitsConsumesAOneBitSource() {
    EntropyPool pool{};
    auto const  before = pool.key();
    unsigned    calls  = 0;
    pool.stirBits([&] { return (++calls) & 1U; }, 64);
    check(calls == 64, "stirBits reads exactly the number of bits asked for");
    check(pool.key() != before, "and mixes them in");
}

void testThePoolDoesNotCollapseOverManyStirs() {
    // A mixing step that lost entropy would show up as repeats, in either half.
    EntropyPool             pool{};
    std::set<std::uint64_t> low;
    std::set<std::uint64_t> high;
    for(std::uint64_t i = 0; i < 4096; ++i) {
        pool.stir(i);
        low.insert(pool.key().k0);
        high.insert(pool.key().k1);
    }
    check(low.size() == 4096 && high.size() == 4096,
          "four thousand stirs produce four thousand distinct keys, both halves");
}

}   // namespace

int main() {
    std::printf("codecs and shared pieces\n");
    testV4OptionsAreWalked();
    testV4PaddingIsSkippedAndEndTerminates();
    testALengthThatRunsPastTheBufferEndsIteration();
    testAHeaderSplitByTheEndOfTheBufferIsRefused();
    testV6OptionsUseTwoByteCodesAndLengths();
    testV6HasNoPaddingOrTerminator();
    testAccessorsRefuseAValueThatIsTooShort();
    testTheWriterRefusesToOverflow();
    testTheWriterRefusesAValueTheLengthFieldCannotExpress();
    testWhatTheWriterWritesTheReaderReads();
    testFinishReportsOverflowWhenThereIsNoRoomForTheTerminator();
    testUsableHostAddresses();
    testContiguousMasks();
    testIpv6TextForms();
    testSolicitedNodeIsDerivedFromTheLowBytes();
    testTheEntropyPoolMixes();
    testStirBitsConsumesAOneBitSource();
    testThePoolDoesNotCollapseOverManyStirs();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

// FrameRepair (FrameRepair.hpp) and FrameMutator (FrameMutator.hpp) tested on their own.
//
// The frames are not this stack's: they are frames the Linux kernel sent to a node on a test network, the positives
// of test_wire_check.cpp. Whether a repaired frame's lengths and checksums are right is judged by WireCheck.hpp - its
// own RFC 1071 sum and header walks, no code shared with FrameRepair - and a repair of a frame Linux got right has to
// change nothing.

#include "FrameMutator.hpp"
#include "FrameRepair.hpp"
#include "WireCheck.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-90s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Bytes = std::vector<std::byte>;

struct Sample {
    std::string_view name;
    std::string_view hex;
    unsigned transport;   // the upper layer whose checksum a repair writes; 0: a piece, none
};

constexpr std::array samples{
  // TCP SYN with options
  Sample{           "tcpSyn",
         "02000000000202000000000108004500003cf5e140004006c046c0000201c0000292d1301f901468"
         "8d0d00000000a002fbe03bed0000020404d80402080a0605f43b000000000103030a",  6        },
  // TCP data
  Sample{          "tcpData",
         "02000000000202000000000108004500003af5e340004006c046c0000201c0000292d1301f901468"
         "8d0ed12322b68018003f557000000101080a0605f43bb8cc1f7168656c6c6f0a",  6            },
  // UDP datagram
  Sample{              "udp",
         "02000000000202000000000108004500002256b3400040115f84c0000201c00002928e592328000e"
         "85e068656c6c6f0a", 17                                                            },
  // DNS response
  Sample{      "dnsResponse",
         "02000000000202000000000108004500003afb3340004011baebc0000201c00002920035d1ae0026"
         "650e2dc68185000100000000000004706f6f6c036e7470036f72670000010001", 17            },
  // UDP over IPv6
  Sample{             "udp6",
         "02000000000202000000000186dd600d9fe7000e1140fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe000002a05c2328000efd6c68656c6c6f0a", 17                    },
  // ICMP echo request
  Sample{      "echoRequest",
         "020000000002020000000001080045000054148f40004001a186c0000201c00002920800930bbd21"
         "00018cd1066b000000004dc2080000000000101112131415161718191a1b1c1d1e1f202122232425"
         "262728292a2b2c2d2e2f3031323334353637",  1                                        },
  // ICMPv6 echo request
  Sample{     "echoRequest6",
         "02000000000202000000000186dd6006009100403a40fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe0000028000b7adbd2a00018dd1066b00000000b3970900000000001011"
         "12131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f3031323334353637", 58},
  // TCP data over IPv6
  Sample{         "tcp6Data",
         "02000000000202000000000186dd6003f09a00260640fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe000002e7dc1f90636745c22685142680180040d7fa00000101080a3c29"
         "badd1c6560e668656c6c6f0a",  6                                                    },
  // MLDv2 report behind a hop-by-hop header
  Sample{        "mldReport",
         "33330000001602000000000186dd600000000038000100000000000000000000000000000000ff02"
         "00000000000000000000000000163a000502000001008f006c6f0000000204000000ff0200000000"
         "0000000000000000000204000000ff0200000000000000000001ff000001", 58                },
  // IPv4 first fragment
  Sample{"ipv4FirstFragment",
         "0200000000020200000000010800450004fc17c320004001b9aac0000201c00002920800b5e7bd29"
         "00018dd1066b000000007c94090000000000101112131415161718191a1b1c1d1e1f202122232425"
         "262728292a2b2c2d2e2f303132333435363738393a3b3c3d3e3f404142434445464748494a4b4c4d"
         "4e4f505152535455565758595a5b5c5d5e5f606162636465666768696a6b6c6d6e6f707172737475"
         "767778797a7b7c7d7e7f808182838485868788898a8b8c8d8e8f909192939495969798999a9b9c9d"
         "9e9fa0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebfc0c1c2c3c4c5"
         "c6c7c8c9cacbcccdcecfd0d1d2d3d4d5d6d7d8d9dadbdcdddedfe0e1e2e3e4e5e6e7e8e9eaebeced"
         "eeeff0f1f2f3f4f5f6f7f8f9fafbfcfdfeff000102030405060708090a0b0c0d0e0f101112131415"
         "161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f303132333435363738393a3b3c3d"
         "3e3f404142434445464748494a4b4c4d4e4f505152535455565758595a5b5c5d5e5f606162636465"
         "666768696a6b6c6d6e6f707172737475767778797a7b7c7d7e7f808182838485868788898a8b8c8d"
         "8e8f909192939495969798999a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5"
         "b6b7b8b9babbbcbdbebfc0c1c2c3c4c5c6c7c8c9cacbcccdcecfd0d1d2d3d4d5d6d7d8d9dadbdcdd"
         "dedfe0e1e2e3e4e5e6e7e8e9eaebecedeeeff0f1f2f3f4f5f6f7f8f9fafbfcfdfeff000102030405"
         "060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d"
         "2e2f303132333435363738393a3b3c3d3e3f404142434445464748494a4b4c4d4e4f505152535455"
         "565758595a5b5c5d5e5f606162636465666768696a6b6c6d6e6f707172737475767778797a7b7c7d"
         "7e7f808182838485868788898a8b8c8d8e8f909192939495969798999a9b9c9d9e9fa0a1a2a3a4a5"
         "a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebfc0c1c2c3c4c5c6c7c8c9cacbcccd"
         "cecfd0d1d2d3d4d5d6d7d8d9dadbdcdddedfe0e1e2e3e4e5e6e7e8e9eaebecedeeeff0f1f2f3f4f5"
         "f6f7f8f9fafbfcfdfeff000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d"
         "1e1f202122232425262728292a2b2c2d2e2f303132333435363738393a3b3c3d3e3f404142434445"
         "464748494a4b4c4d4e4f505152535455565758595a5b5c5d5e5f606162636465666768696a6b6c6d"
         "6e6f707172737475767778797a7b7c7d7e7f808182838485868788898a8b8c8d8e8f909192939495"
         "969798999a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbd"
         "bebfc0c1c2c3c4c5c6c7c8c9cacbcccdcecfd0d1d2d3d4d5d6d7d8d9dadbdcdddedfe0e1e2e3e4e5"
         "e6e7e8e9eaebecedeeeff0f1f2f3f4f5f6f7f8f9fafbfcfdfeff000102030405060708090a0b0c0d"
         "0e0f101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f303132333435"
         "363738393a3b3c3d3e3f404142434445464748494a4b4c4d4e4f505152535455565758595a5b5c5d"
         "5e5f606162636465666768696a6b6c6d6e6f707172737475767778797a7b7c7d7e7f808182838485"
         "868788898a8b8c8d8e8f909192939495969798999a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9aaabacad"
         "aeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebfc0c1c2c3c4c5c6c7c8c9cacbcccdcecfd0d1d2d3d4d5"
         "d6d7d8d9dadbdcdddedf",  0                                                        },
};

Bytes bytesOf(std::string_view hex) {
    Bytes out;
    auto  nibble = [](char c) { return static_cast<unsigned>(c <= '9' ? c - '0' : c - 'a' + 10); };
    for(std::size_t i = 0; i + 1 < hex.size(); i += 2) {
        out.push_back(static_cast<std::byte>((nibble(hex[i]) << 4U) | nibble(hex[i + 1])));
    }
    return out;
}

WireCheck::Mac sourceOf(Bytes const& frame) {
    WireCheck::Mac mac{};
    for(std::size_t i = 0; i < mac.size(); ++i) {
        mac[i] = std::to_integer<std::uint8_t>(frame[6 + i]);
    }
    return mac;
}

// A length or checksum rule of WireCheck: the ones a repair answers for.
bool lengthOrChecksum(std::optional<std::string_view> rule) {
    if(!rule) { return false; }
    return rule->contains("checksum") || rule->contains("length") || rule->contains("behind")
        || rule->contains("shorter");
}

std::string said(std::optional<std::string_view> rule) {
    return rule ? std::string{*rule} : std::string{"nothing"};
}

// The offset of the upper layer in a sample (no IPv4 option, IPv6 extension headers as the sample has them).
std::size_t upperOf(Bytes const& f) {
    if(std::to_integer<unsigned>(f[12]) == 0x08) {
        return 14 + (std::to_integer<std::size_t>(f[14]) & 0xfU) * 4;
    }
    std::size_t at   = 54;
    unsigned    next = std::to_integer<unsigned>(f[20]);
    while(next == 0) {
        next = std::to_integer<unsigned>(f[at]);
        at += (std::to_integer<std::size_t>(f[at + 1]) + 1) * 8;
    }
    return at;
}

void testARightFrameStaysAsItIs() {
    std::printf("a frame Linux sent is right: the repair changes nothing\n");
    for(auto const& sample : samples) {
        Bytes const frame = bytesOf(sample.hex);
        check(!WireCheck::broken(frame, sourceOf(frame)),
              std::string{sample.name} + ": WireCheck passes it");
        Bytes      copy = frame;
        auto const done = FrameRepair::repair(copy);
        check(copy == frame, std::string{sample.name} + ": repaired, the same bytes");
        check(done.ipHeader && done.transport == sample.transport,
              std::string{sample.name} + ": repaired its IP header and upper layer "
                + std::to_string(sample.transport));
    }
}

void testAMutatedFieldIsRepaired() {
    std::printf(
      "a changed octet in a summed region: WireCheck names the checksum, the repair makes it "
      "right\n");
    for(auto const& sample : samples) {
        Bytes const frame = bytesOf(sample.hex);
        // the hop limit or TTL: in the IPv4 header checksum, outside every IPv6 one
        {
            Bytes copy = frame;
            if(std::to_integer<unsigned>(copy[12]) == 0x08) {
                copy[22] = std::byte{3};
                check(said(WireCheck::broken(copy, sourceOf(copy))).contains("header checksum"),
                      std::string{sample.name} + ": a TTL changed breaks the IPv4 header checksum");
                (void)FrameRepair::repair(copy, FrameRepair::Mode::checksums);
                check(!WireCheck::broken(copy, sourceOf(copy)),
                      std::string{sample.name} + ": repaired");
            }
        }
        if(sample.transport == 0) { continue; }
        // an octet of the upper layer past its checksum field
        Bytes             copy = frame;
        std::size_t const at   = std::min(upperOf(copy) + 18, copy.size() - 1);
        copy[at] ^= std::byte{0x5a};
        check(lengthOrChecksum(WireCheck::broken(copy, sourceOf(copy))),
              std::string{sample.name} + ": an upper-layer octet changed breaks its checksum ("
                + said(WireCheck::broken(copy, sourceOf(copy))) + ")");
        (void)FrameRepair::repair(copy, FrameRepair::Mode::checksums);
        check(!WireCheck::broken(copy, sourceOf(copy)), std::string{sample.name} + ": repaired");
        // the source address: in every pseudo header
        Bytes      moved = frame;
        bool const v4    = std::to_integer<unsigned>(moved[12]) == 0x08;
        moved[v4 ? 29 : 37] ^= std::byte{0x01};
        Bytes const before = moved;
        (void)FrameRepair::repair(moved, FrameRepair::Mode::checksums);
        check(!lengthOrChecksum(WireCheck::broken(moved, sourceOf(moved))),
              std::string{sample.name}
                + ": a source address moved is repaired in the pseudo header");
        // Any 16-bit field could balance the sum: the repair writes the checksum fields and nothing else - TCP's at
        // octet 16 (RFC 9293 section 3.1), UDP's at 6 (RFC 768), ICMP's, ICMPv6's and IGMP's at 2 (RFC 792, RFC
        // 4443 section 2.1, RFC 2236 section 2.3), the IPv4 header's at 10 (RFC 791 section 3.1).
        std::size_t const field         = upperOf(moved)
                                        + (sample.transport == 6    ? 16
                                           : sample.transport == 17 ? 6
                                                                    : 2);
        bool              onlyTheFields = moved.size() == before.size();
        for(std::size_t i = 0; onlyTheFields && i < moved.size(); ++i) {
            bool const checksum = i == field || i == field + 1 || (v4 && (i == 24 || i == 25));
            onlyTheFields       = checksum || moved[i] == before[i];
        }
        check(onlyTheFields, std::string{sample.name} + ": and only the checksum fields changed");
    }
}

// RFC 1071 section 1: "On a 2's complement machine, the 1's complement sum must be computed by means of an "end
// around carry"" - every carry, also the one the first fold makes: ffff + ffff + 0001 is 1ffff, folded 0001.
void testTheSumFoldsEveryCarry() {
    std::printf("the sum folds every carry\n");
    std::array<std::byte, 6> const words{std::byte{0xff},
                                         std::byte{0xff},
                                         std::byte{0xff},
                                         std::byte{0xff},
                                         std::byte{0x00},
                                         std::byte{0x01}};
    check(FrameRepair::Detail::complement(FrameRepair::Detail::sum(words, 0)) == 0xfffe,
          "ffff + ffff + 0001: the checksum is fffe");
}

void testLengthsFollowTheFrame() {
    std::printf("lengths repaired to the frame: grown, cut - and left alone when not asked\n");
    for(auto const& sample : samples) {
        if(sample.transport != 17 && sample.transport != 6) { continue; }
        Bytes frame = bytesOf(sample.hex);
        frame.insert(frame.end(), {std::byte{1}, std::byte{2}, std::byte{3}});
        Bytes asIs = frame;
        (void)FrameRepair::repair(asIs, FrameRepair::Mode::checksums);
        check(WireCheck::broken(asIs, sourceOf(asIs)).has_value(),
              std::string{sample.name}
                + ": three bytes more, lengths left: WireCheck still refuses it");
        (void)FrameRepair::repair(frame);
        check(!WireCheck::broken(frame, sourceOf(frame)),
              std::string{sample.name} + ": three bytes more, lengths repaired: well-formed ("
                + said(WireCheck::broken(frame, sourceOf(frame))) + ")");
    }
}

void testAPieceKeepsItsBytes() {
    std::printf("a piece of a datagram: its IP header repaired, its bytes not summed\n");
    Bytes const frame = bytesOf(samples[9].hex);
    Bytes       copy  = frame;
    copy[60] ^= std::byte{0xff};
    Bytes      before = copy;
    auto const done   = FrameRepair::repair(copy);
    check(done.transport == 0 && copy == before,
          "an octet inside the first piece stays as it is, nothing summed");
}

void testUdpWithoutChecksum() {
    std::printf("UDP over IPv4 without a checksum (RFC 768: zero) stays without one\n");
    Bytes frame = bytesOf(samples[2].hex);
    frame[40]   = std::byte{0};
    frame[41]   = std::byte{0};
    (void)FrameRepair::repair(frame);
    check(frame[40] == std::byte{0} && frame[41] == std::byte{0}, "the zero checksum is kept");
}

// A frame whose IPv4 header length claims more than the frame holds is no IPv4 frame to add options to: they went
// in behind its end.
void testAHeaderLongerThanTheFrameGetsNoOptions() {
    std::printf(
      "an IPv4 header longer than its frame: no options added, every field mutation in bounds\n");
    Bytes frame = bytesOf(samples[2].hex);
    frame.resize(34);
    frame[14]
      = std::byte{0x4c};   // 48 octets of header in a frame with 20 behind the Ethernet header
    Bytes const                  before = frame;
    FrameMutator::Detail::Rng    rng{7};
    FrameMutator::Identity const us{
      .mac  = {0x02, 0, 0, 0, 0, 0x02},
      .ip   = {192, 0, 2, 2},
      .mask = {255, 255, 255, 0}
    };
    bool added = false;
    for(int i = 0; i < 200; ++i) {
        Bytes copy = before;
        added      = FrameMutator::Detail::addIpv4Options(copy, rng) || added;
        copy       = before;
        (void)FrameMutator::Detail::mutateField(copy,
                                                rng,
                                                us);   // AddressSanitizer judges the bounds
    }
    check(!added && frame == before, "no options added behind the frame's end");
}

// The mutator over many seeds, libFuzzer's byte mutator played by a flip of one byte.
void testTheMutator() {
    std::printf("the mutator: deterministic, repaired but one in sixteen, every class reached\n");
    std::vector<std::uint8_t> input;
    for(auto const& sample : samples) {
        Bytes const frame = bytesOf(sample.hex);
        input.push_back(static_cast<std::uint8_t>(frame.size() >> 8U));
        input.push_back(static_cast<std::uint8_t>(frame.size() & 0xffU));
        for(auto const b : frame) { input.push_back(std::to_integer<std::uint8_t>(b)); }
    }
    FrameMutator::Identity const us{
      .mac  = {0x02, 0, 0, 0, 0, 0x02},
      .ip   = {192, 0, 2, 2},
      .mask = {255, 255, 255, 0}
    };
    // A flip of one byte, the same for the same bytes; it notes when it was handed the whole input.
    std::uint8_t const* whole = nullptr;
    bool                plain = false;
    auto                flip = [&whole, &plain](std::uint8_t* data, std::size_t size, std::size_t) {
        plain = plain || data == whole;
        if(size != 0) { data[size / 2] ^= 0x20U; }
        return size;
    };
    constexpr std::size_t capacity   = 1 << 15;
    std::size_t           mutated    = 0;
    std::size_t           broken     = 0;
    std::size_t           sameTwice  = 0;
    std::size_t           wholeInput = 0;
    std::set<std::string> reached;
    for(unsigned seed = 1; seed <= 4000; ++seed) {
        std::vector<std::uint8_t> a(capacity);
        std::vector<std::uint8_t> b(capacity);
        std::ranges::copy(input, a.begin());
        std::ranges::copy(input, b.begin());
        std::size_t const nb
          = FrameMutator::mutate(b.data(), input.size(), capacity, seed, us, flip);
        whole = a.data();
        plain = false;
        std::size_t const na
          = FrameMutator::mutate(a.data(), input.size(), capacity, seed, us, flip);
        whole = nullptr;
        if(std::equal(a.begin(),
                      a.begin() + static_cast<std::ptrdiff_t>(na),
                      b.begin(),
                      b.begin() + static_cast<std::ptrdiff_t>(nb)))
        {
            ++sameTwice;
        }
        if(plain) {
            ++wholeInput;
            continue;
        }
        auto const frames = FrameMutator::split({a.data(), na});
        ++mutated;
        bool anyBroken = false;
        for(auto const& f : frames) {
            Bytes const frame{f.begin(), f.end()};
            if(frame.size() < 14) { continue; }
            auto const rule = WireCheck::broken(frame, sourceOf(frame));
            anyBroken       = anyBroken || (rule && rule->contains("checksum"));
            unsigned const type
              = (std::to_integer<unsigned>(frame[12]) << 8U) | std::to_integer<unsigned>(frame[13]);
            if(std::to_integer<unsigned>(frame[0]) == 0xff) { reached.insert("link broadcast"); }
            if(type == 0x0800 && frame.size() >= 34) {
                // One of the mutator's groups, all four octets: a flipped byte makes no group of an address.
                std::array<std::uint8_t, 4> dst{};
                for(std::size_t i = 0; i < 4; ++i) {
                    dst[i] = std::to_integer<std::uint8_t>(frame[30 + i]);
                }
                using Octets = std::array<std::uint8_t, 4>;
                if(dst == Octets{224, 0, 0, 1} || dst == Octets{224, 0, 0, 251}
                   || dst == Octets{239, 255, 255, 250})
                {
                    reached.insert("IPv4 to a group");
                }
                if(std::to_integer<unsigned>(frame[26]) == 0) {
                    reached.insert("IPv4 from 0.0.0.0");
                }
                if((std::to_integer<unsigned>(frame[20]) & 0x3fU) != 0 || frame[21] != std::byte{0})
                {
                    reached.insert("IPv4 piece");
                }
                if((std::to_integer<unsigned>(frame[14]) & 0xfU) > 5) {
                    reached.insert("IPv4 options");
                }
            }
            if(type == 0x86dd && frame.size() >= 54) {
                if(frame[38] == std::byte{0xff}) { reached.insert("IPv6 to a group"); }
                unsigned const next = std::to_integer<unsigned>(frame[20]);
                if(next == 43) { reached.insert("IPv6 routing header"); }
                if(next == 44) { reached.insert("IPv6 fragment header"); }
                if(next == 60) { reached.insert("IPv6 destination options"); }
            }
        }
        if(anyBroken) { ++broken; }
    }
    check(sameTwice == 4000,
          "the same seed gives the same input (" + std::to_string(sameTwice) + " of 4000)");
    // One in eight by the draw, and about one in seven of the rest finds nothing to change: 995 of 4000.
    check(wholeInput > 750 && wholeInput < 1250,
          "about one in eight goes to the plain mutation of the whole input, and what no mutation "
          "could change ("
            + std::to_string(wholeInput) + ")");
    // One in sixteen of the repaired kinds stays broken, and a flip in a piece or a frame type nothing repairs.
    check(mutated > 0 && broken * 8 < mutated,
          "of the frames mutated and repaired, few carry a wrong checksum ("
            + std::to_string(broken) + " of " + std::to_string(mutated) + ")");
    check(broken > 0, "and some do: one in sixteen stays broken");
    for(auto const* kind : {"link broadcast",
                            "IPv4 to a group",
                            "IPv4 from 0.0.0.0",
                            "IPv4 piece",
                            "IPv4 options",
                            "IPv6 to a group",
                            "IPv6 routing header",
                            "IPv6 fragment header",
                            "IPv6 destination options"})
    {
        check(reached.contains(kind), std::string{"reached: "} + kind);
    }
}

}   // namespace

int main() {
    testARightFrameStaysAsItIs();
    testAMutatedFieldIsRepaired();
    testTheSumFoldsEveryCarry();
    testLengthsFollowTheFrame();
    testAPieceKeepsItsBytes();
    testUdpWithoutChecksum();
    testAHeaderLongerThanTheFrameGetsNoOptions();
    testTheMutator();
    std::printf("%d checks, %d failed\n%s\n", checks, failures, failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}

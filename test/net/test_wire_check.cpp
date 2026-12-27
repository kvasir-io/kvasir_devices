// WireCheck (WireCheck.hpp) tested on its own: does it pass what a host may send, and does it name what one may not?
//
// The frames it must pass are not this stack's: they are frames the Linux kernel sent to a node on a test network
// (hardware address 02:00:00:00:00:01, 192.0.2.1 and 2001:db8:0:1::1; dnsmasq's DHCP, DNS and router advertisements
// among them). A checker that passed only what the code under test emits would have been fitted to it; one that
// rejects what Linux sends has a wrong rule.
//
// The frames it must refuse are those same frames with one thing wrong each, and the rule it names has to be the
// one that was broken. Where a change would also break a checksum that is not the point, the checksum is made
// right again here - with this file's own sum, not WireCheck's and not the stack's.

#include "WireCheck.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-86s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Bytes = std::vector<std::byte>;

struct Sample {
    std::string_view name;
    std::string_view hex;
};

constexpr WireCheck::Mac kernel{0x02, 0, 0, 0, 0, 0x01};

constexpr std::array samples{
  // MLD version 2 report with its router alert (ICMPv6 143)
  Sample{            "mldReport",
         "33330000001602000000000186dd600000000038000100000000000000000000000000000000ff02"
         "00000000000000000000000000163a000502000001008f006c6f0000000204000000ff0200000000"
         "0000000000000000000204000000ff0200000000000000000001ff000001"                },
  // ARP request
  Sample{           "arpRequest",
         "ffffffffffff02000000000108060001080006040001020000000001c0000201000000000000c000"
         "0292"                                                                        },
  // ARP reply
  Sample{             "arpReply",
         "02000000000202000000000108060001080006040002020000000001c0000201020000000002c000"
         "0292"                                                                        },
  // neighbor solicitation from the unspecified address (duplicate address detection)
  Sample{"duplicateAddressProbe",
         "3333ff00000102000000000186dd6000000000203aff00000000000000000000000000000000ff02"
         "00000000000000000001ff0000018700a66000000000fe80000000000000000000fffe0000010e01"
         "e533e1a101e6"                                                                },
  // neighbor solicitation
  Sample{ "neighborSolicitation",
         "3333ff00000202000000000186dd6000000000203aff20010db8000000010000000000000001ff02"
         "00000000000000000001ff00000287004c5e00000000fe80000000000000000000fffe0000020101"
         "020000000001"                                                                },
  // router advertisement with prefix, MTU and link-layer options
  Sample{  "routerAdvertisement",
         "02000000000202000000000186dd6c0f52f300583aff20010db8000000010000000000000001fe80"
         "000000000000000000fffe00000286005d08400007080000000000000000030440c0000007080000"
         "07080000000020010db8000000010000000000000000050100000000050001010200000000011903"
         "000000000708fe80000000000000000000fffe000001"                                },
  // router solicitation
  Sample{   "routerSolicitation",
         "33330000000202000000000186dd6000000000103afffe80000000000000000000fffe000001ff02"
         "000000000000000000000000000285007b2c000000000101020000000001"                },
  // DHCP offer (UDP 67 to 68)
  Sample{            "dhcpOffer",
         "ffffffffffff020000000001080045c0014806cf00004011b015c0000201ffffffff004300440134"
         "6ff5020106007069a50f0000800000000000c0000292c00002010000000002000000000200000000"
         "00000000000000000000000000000000000000000000000000000000000000000000000000000000"
         "00000000000000000000000000000000000000000000000000000000000000000000000000000000"
         "00000000000000000000000000000000000000000000000000000000000000000000000000000000"
         "00000000000000000000000000000000000000000000000000000000000000000000000000000000"
         "00000000000000000000000000000000000000000000000000000000000000000000000000006382"
         "53633501023604c00002013304000002583a040000012c3b040000020d0104ffffff001c04c00002"
         "ff0304c00002010604c0000201ff0000000000000000"                                },
  // ICMP echo request
  Sample{          "echoRequest",
         "020000000002020000000001080045000054148f40004001a186c0000201c00002920800930bbd21"
         "00018cd1066b000000004dc2080000000000101112131415161718191a1b1c1d1e1f202122232425"
         "262728292a2b2c2d2e2f3031323334353637"                                        },
  // IPv4 first fragment (more fragments set)
  Sample{    "ipv4FirstFragment",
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
         "d6d7d8d9dadbdcdddedf"                                                        },
  // IPv4 last fragment
  Sample{     "ipv4LastFragment",
         "0200000000020200000000010800450000ac17c3009d4001dd5dc0000201c0000292e0e1e2e3e4e5"
         "e6e7e8e9eaebecedeeeff0f1f2f3f4f5f6f7f8f9fafbfcfdfeff000102030405060708090a0b0c0d"
         "0e0f101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f303132333435"
         "363738393a3b3c3d3e3f404142434445464748494a4b4c4d4e4f505152535455565758595a5b5c5d"
         "5e5f606162636465666768696a6b6c6d6e6f7071727374757677"                        },
  // ICMPv6 echo request
  Sample{         "echoRequest6",
         "02000000000202000000000186dd6006009100403a40fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe0000028000b7adbd2a00018dd1066b00000000b3970900000000001011"
         "12131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f3031323334353637"},
  // IPv6 first fragment
  Sample{    "ipv6FirstFragment",
         "02000000000202000000000186dd6006009104d82c40fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe0000023a000001ac2a28528000a41fbd2b00018dd1066b00000000159b"
         "090000000000101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f3031"
         "32333435363738393a3b3c3d3e3f404142434445464748494a4b4c4d4e4f50515253545556575859"
         "5a5b5c5d5e5f606162636465666768696a6b6c6d6e6f707172737475767778797a7b7c7d7e7f8081"
         "82838485868788898a8b8c8d8e8f909192939495969798999a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9"
         "aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebfc0c1c2c3c4c5c6c7c8c9cacbcccdcecfd0d1"
         "d2d3d4d5d6d7d8d9dadbdcdddedfe0e1e2e3e4e5e6e7e8e9eaebecedeeeff0f1f2f3f4f5f6f7f8f9"
         "fafbfcfdfeff000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f2021"
         "22232425262728292a2b2c2d2e2f303132333435363738393a3b3c3d3e3f40414243444546474849"
         "4a4b4c4d4e4f505152535455565758595a5b5c5d5e5f606162636465666768696a6b6c6d6e6f7071"
         "72737475767778797a7b7c7d7e7f808182838485868788898a8b8c8d8e8f90919293949596979899"
         "9a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebfc0c1"
         "c2c3c4c5c6c7c8c9cacbcccdcecfd0d1d2d3d4d5d6d7d8d9dadbdcdddedfe0e1e2e3e4e5e6e7e8e9"
         "eaebecedeeeff0f1f2f3f4f5f6f7f8f9fafbfcfdfeff000102030405060708090a0b0c0d0e0f1011"
         "12131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f30313233343536373839"
         "3a3b3c3d3e3f404142434445464748494a4b4c4d4e4f505152535455565758595a5b5c5d5e5f6061"
         "62636465666768696a6b6c6d6e6f707172737475767778797a7b7c7d7e7f80818283848586878889"
         "8a8b8c8d8e8f909192939495969798999a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1"
         "b2b3b4b5b6b7b8b9babbbcbdbebfc0c1c2c3c4c5c6c7c8c9cacbcccdcecfd0d1d2d3d4d5d6d7d8d9"
         "dadbdcdddedfe0e1e2e3e4e5e6e7e8e9eaebecedeeeff0f1f2f3f4f5f6f7f8f9fafbfcfdfeff0001"
         "02030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f20212223242526272829"
         "2a2b2c2d2e2f303132333435363738393a3b3c3d3e3f404142434445464748494a4b4c4d4e4f5051"
         "52535455565758595a5b5c5d5e5f606162636465666768696a6b6c6d6e6f70717273747576777879"
         "7a7b7c7d7e7f808182838485868788898a8b8c8d8e8f909192939495969798999a9b9c9d9e9fa0a1"
         "a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebfc0c1c2c3c4c5c6c7c8c9"
         "cacbcccdcecfd0d1d2d3d4d5d6d7d8d9dadbdcdddedfe0e1e2e3e4e5e6e7e8e9eaebecedeeeff0f1"
         "f2f3f4f5f6f7f8f9fafbfcfdfeff000102030405060708090a0b0c0d0e0f10111213141516171819"
         "1a1b1c1d1e1f202122232425262728292a2b2c2d2e2f303132333435363738393a3b3c3d3e3f4041"
         "42434445464748494a4b4c4d4e4f505152535455565758595a5b5c5d5e5f60616263646566676869"
         "6a6b6c6d6e6f707172737475767778797a7b7c7d7e7f808182838485868788898a8b8c8d8e8f9091"
         "92939495969798999a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9"
         "babbbcbdbebfc0c1c2c3c4c5c6c7"                                                },
  // IPv6 last fragment
  Sample{     "ipv6LastFragment",
         "02000000000202000000000186dd6006009100b82c40fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe0000023a0004d0ac2a2852c8c9cacbcccdcecfd0d1d2d3d4d5d6d7d8d9"
         "dadbdcdddedfe0e1e2e3e4e5e6e7e8e9eaebecedeeeff0f1f2f3f4f5f6f7f8f9fafbfcfdfeff0001"
         "02030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f20212223242526272829"
         "2a2b2c2d2e2f303132333435363738393a3b3c3d3e3f404142434445464748494a4b4c4d4e4f5051"
         "52535455565758595a5b5c5d5e5f606162636465666768696a6b6c6d6e6f7071727374757677"},
  // TCP SYN with MSS, SACK-permitted, timestamps and window scale
  Sample{               "tcpSyn",
         "02000000000202000000000108004500003cf5e140004006c046c0000201c0000292d1301f901468"
         "8d0d00000000a002fbe03bed0000020404d80402080a0605f43b000000000103030a"        },
  // TCP ACK with timestamps
  Sample{               "tcpAck",
         "020000000002020000000001080045000034f5e240004006c04dc0000201c0000292d1301f901468"
         "8d0ed12322b68010003f995a00000101080a0605f43bb8cc1f71"                        },
  // TCP data
  Sample{              "tcpData",
         "02000000000202000000000108004500003af5e340004006c046c0000201c0000292d1301f901468"
         "8d0ed12322b68018003f557000000101080a0605f43bb8cc1f7168656c6c6f0a"            },
  // TCP FIN
  Sample{               "tcpFin",
         "020000000002020000000001080045000034f5e440004006c04bc0000201c0000292d1301f901468"
         "8d14d12322b68011003f995300000101080a0605f43bb8cc1f71"                        },
  // TCP SYN over IPv6
  Sample{              "tcp6Syn",
         "02000000000202000000000186dd6003f09a00280640fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe000002e7dc1f90636745c100000000a002fc94a9b70000020404c40402"
         "080a3c29badd000000000103030a"                                                },
  // TCP data over IPv6
  Sample{             "tcp6Data",
         "02000000000202000000000186dd6003f09a00260640fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe000002e7dc1f90636745c22685142680180040d7fa00000101080a3c29"
         "badd1c6560e668656c6c6f0a"                                                    },
  // UDP datagram
  Sample{                  "udp",
         "02000000000202000000000108004500002256b3400040115f84c0000201c00002928e592328000e"
         "85e068656c6c6f0a"                                                            },
  // UDP datagram without payload
  Sample{             "udpEmpty",
         "02000000000202000000000108004500001c56b4400040115f89c0000201c00002928e5923280008"
         "c9c8"                                                                        },
  // UDP datagram over IPv6
  Sample{                 "udp6",
         "02000000000202000000000186dd600d9fe7000e1140fe80000000000000000000fffe000001fe80"
         "000000000000000000fffe000002a05c2328000efd6c68656c6c6f0a"                    },
  // DNS response (UDP 53)
  Sample{          "dnsResponse",
         "02000000000202000000000108004500003afb3340004011baebc0000201c00002920035d1ae0026"
         "650e2dc68185000100000000000004706f6f6c036e7470036f72670000010001"            },
};

// Frames lwIP 2.2.1 sent in the simulation (test_sim_lwip, LwipStation.hpp), from 02:00:00:00:00:0c.
constexpr WireCheck::Mac lwip{0x02, 0, 0, 0, 0, 0x0c};

constexpr std::array lwipSamples{
  // router solicitation from :: while its link-local address was still tentative, no options: RFC 4861 4.1 allows
  // "the unspecified address if no address is assigned to the sending interface"
  Sample{"lwipRouterSolicitation",
         "33330000000202000000000c86dd6000000000083aff00000000000000000000000000000000ff02"
         "000000000000000000000000000285007bb800000000"},
};

[[nodiscard]] Bytes decode(std::string_view hex) {
    Bytes      frame;
    auto const nibble = [](char digit) {
        return static_cast<unsigned>(digit <= '9' ? digit - '0' : digit - 'a' + 10);
    };
    for(std::size_t at = 0; at + 1 < hex.size(); at += 2) {
        frame.push_back(static_cast<std::byte>((nibble(hex[at]) << 4) | nibble(hex[at + 1])));
    }
    return frame;
}

[[nodiscard]] Bytes sample(std::string_view name) {
    for(auto const& candidate : samples) {
        if(candidate.name == name) { return decode(candidate.hex); }
    }
    std::printf("no sample called %.*s\n", static_cast<int>(name.size()), name.data());
    std::abort();
}

// ----- this file's own arithmetic ------------------------------------------------------------------------------

[[nodiscard]] unsigned at8(Bytes const& frame,
                           std::size_t  at) {
    return std::to_integer<unsigned>(frame[at]);
}

[[nodiscard]] unsigned at16(Bytes const& frame,
                            std::size_t  at) {
    return (at8(frame, at) << 8) | at8(frame, at + 1);
}

struct Edit {
    Bytes frame;

    void set8(std::size_t at,
              unsigned    value) {
        frame[at] = static_cast<std::byte>(value);
    }

    void set16(std::size_t at,
               unsigned    value) {
        set8(at, value >> 8);
        set8(at + 1, value & 0xff);
    }

    // RFC 1071 over [from, from + count), on top of `initial`; folded and complemented.
    [[nodiscard]] unsigned checksum(std::size_t from,
                                    std::size_t count,
                                    unsigned    initial = 0) const {
        unsigned long sum = initial;
        for(std::size_t at = from; at + 1 < from + count; at += 2) { sum += at16(frame, at); }
        if(count % 2 != 0) { sum += at8(frame, from + count - 1) << 8; }
        while((sum >> 16) != 0) { sum = (sum & 0xffff) + (sum >> 16); }
        return static_cast<unsigned>(~sum & 0xffff);
    }

    // The IPv4 header checksum, right again (RFC 791).
    void fixIpv4Header() {
        std::size_t const header = std::size_t{at8(frame, 14) & 0x0fU} * 4;
        set16(24, 0);
        set16(24, checksum(14, header));
    }

    // The transport checksum behind an IPv4 header, right again: ICMP sums its message, TCP and UDP theirs and a
    // pseudo header of the addresses, the protocol and the length (RFC 792, 768, 9293).
    void fixIpv4Transport() {
        std::size_t const header   = std::size_t{at8(frame, 14) & 0x0fU} * 4;
        std::size_t const start    = 14 + header;
        std::size_t const length   = frame.size() - start;
        unsigned const    protocol = at8(frame, 23);
        if(protocol == 1) {
            set16(start + 2, 0);
            set16(start + 2, checksum(start, length));
            return;
        }
        unsigned pseudo = protocol + static_cast<unsigned>(length);
        for(std::size_t at = 26; at < 34; at += 2) { pseudo += at16(frame, at); }
        std::size_t const field = start + (protocol == 6 ? 16 : 6);
        set16(field, 0);
        set16(field, checksum(start, length, pseudo));
    }

    // The same behind an IPv6 header without extension headers (RFC 8200 8.1).
    void fixIpv6Transport() {
        std::size_t const start  = 54;
        std::size_t const length = frame.size() - start;
        unsigned const    next   = at8(frame, 20);
        unsigned          pseudo = next + static_cast<unsigned>(length);
        for(std::size_t at = 22; at < 54; at += 2) { pseudo += at16(frame, at); }
        std::size_t const field = start + (next == 6 ? 16 : next == 17 ? 6 : 2);
        set16(field, 0);
        set16(field, checksum(start, length, pseudo));
    }
};

// ----- the cases --------------------------------------------------------------------------------------------------

void testWhatLwipSendsPasses() {
    std::printf("frames lwIP sent\n");
    for(auto const& candidate : lwipSamples) {
        auto const rule = WireCheck::broken(decode(candidate.hex), lwip);
        check(!rule.has_value(),
              std::string{candidate.name} + (rule ? std::string{": "} + std::string{*rule} : ""));
    }
}

void testWhatLinuxSendsPasses() {
    std::printf("frames the Linux kernel sent\n");
    for(auto const& candidate : samples) {
        auto const frame = sample(candidate.name);
        auto const rule  = WireCheck::broken(frame, kernel);
        check(!rule.has_value(),
              std::string{candidate.name} + (rule ? std::string{": "} + std::string{*rule} : ""));
    }
}

struct Wrong {
    std::string_view           from;   // the sample
    std::string_view           what;   // the one thing made wrong
    std::function<void(Edit&)> change;
    std::string_view           rule;   // a piece of the rule that has to be named
    WireCheck::Mac             identity = kernel;
};

void run(std::string_view          title,
         std::vector<Wrong> const& cases) {
    std::printf("%.*s\n", static_cast<int>(title.size()), title.data());
    for(auto const& wrong : cases) {
        Edit edit{sample(wrong.from)};
        wrong.change(edit);
        auto const        rule = WireCheck::broken(edit.frame, wrong.identity);
        std::string const said = rule ? std::string{*rule} : std::string{"(passed)"};
        check(rule && rule->contains(wrong.rule),
              std::string{wrong.from} + ", " + std::string{wrong.what} + " -> " + said);
    }
}

constexpr std::size_t ip = 14;        // where the IP header starts
constexpr std::size_t l4 = 14 + 20;   // the transport header behind an IPv4 header without options
constexpr std::size_t l4v6    = 14 + 40;   // and behind an IPv6 header without extension headers
constexpr std::size_t tcpOpts = l4 + 20;   // a TCP segment's options

// Twelve option bytes in place of an ACK's NOP, NOP, timestamps.
void options(Edit&                 edit,
             std::array<unsigned,
                        12> const& bytes) {
    for(std::size_t i = 0; i < bytes.size(); ++i) { edit.set8(tcpOpts + i, bytes[i]); }
    edit.fixIpv4Transport();
}

void testEthernetAndArp() {
    WireCheck::Mac const other{0x02, 0, 0, 0, 0, 0x99};
    run("ethernet and ARP",
        {
          {"arpRequest",
           "cut to ten bytes", [](Edit& e) { e.frame.resize(10); },
           "shorter than its header"},
          {"echoRequest",
           "a group bit in the source", [](Edit& e) { e.set8(6, 0x03); },
           "group address as source", WireCheck::Mac{0x03, 0, 0, 0, 0, 0x01}},
          {"echoRequest",
           "judged as another host's", [](Edit&) {},
           "not this host's hardware address", other},
          {"arpRequest",
           "type 0x88cc", [](Edit& e) { e.set16(12, 0x88cc); },
           "type this stack does not speak"},
          {"arpRequest",
           "cut inside the ARP packet", [](Edit& e) { e.frame.resize(14 + 20); },
           "shorter than 28"},
          {"arpRequest",
           "hardware address length 5", [](Edit& e) { e.set8(14 + 4, 5); },
           "not Ethernet and IPv4"},
          {"arpRequest",
           "protocol type IPv6", [](Edit& e) { e.set16(14 + 2, 0x86dd); },
           "not Ethernet and IPv4"},
          {"arpReply",
           "operation 3", [](Edit& e) { e.set16(14 + 6, 3); },
           "neither request nor reply"},
          {"arpReply",
           "another sender hardware address", [](Edit& e) { e.set8(14 + 13, 0x77); },
           "sender hardware address"},
    });
}

void testIpv4() {
    run("IPv4",
        {
          {      "echoRequest","version 5",                            [](Edit& e) { e.set8(ip, 0x55); },"version is not 4"                                                                                                                           },
          {      "echoRequest",
           "header length 16 bytes",                            [](Edit& e) { e.set8(ip, 0x44); },
           "header length"                                                                                                                                                               },
          {      "echoRequest",
           "total length one more than there is",                                                  [](Edit& e) {
                                                  e.set16(ip + 2, at16(e.frame, ip + 2) + 1);
                                                  e.fixIpv4Header();
                                                  },                                   "past the end of the frame"                      },
          {      "echoRequest",
           "total length below the header's",                                                  [](Edit& e) {
                                                  e.set16(ip + 2, 16);
                                                  e.fixIpv4Header();
                                                  },                                     "below the header length"                          },
          {      "echoRequest",
           "one byte behind the datagram",          [](Edit& e) { e.frame.push_back(std::byte{0x5a}); },
           "bytes behind the datagram"                                                                                                                                                   },
          {      "echoRequest",
           "header checksum off by one", [](Edit& e) { e.set8(ip + 11, at8(e.frame, ip + 11) ^ 1U); },
           "header checksum wrong"                                                                                                                                                       },
          {      "echoRequest",
           "the reserved flag",                                                  [](Edit& e) {
                                                  e.set8(ip + 6, at8(e.frame, ip + 6) | 0x80U);
                                                  e.fixIpv4Header();
                                                  },                                               "reserved flag"                                        },
          {      "echoRequest",
           "time to live 0",                                                  [](Edit& e) {
                                                  e.set8(ip + 8, 0);
                                                  e.fixIpv4Header();
                                                  },                                              "time to live 0"                                           },
          {      "echoRequest",
           "source 224.0.0.5",                                                  [](Edit& e) {
                                                  e.set8(ip + 12, 224);
                                                  e.fixIpv4Header();
                                                  },                                      "multicast or broadcast"                                         },
          {      "echoRequest",
           "source 255.255.255.255",                                                  [](Edit& e) {
                                                  for(std::size_t i = 0; i < 4; ++i) { e.set8(ip + 12 + i, 255); }
                                                  e.fixIpv4Header();
                                                  },                                      "multicast or broadcast"                                   },
          {      "echoRequest",
           "source 127.0.0.1",                                                  [](Edit& e) {
                                                  e.set8(ip + 12, 127);
                                                  e.fixIpv4Header();
                                                  },                                                    "loopback"                                         },
          {      "echoRequest",
           "source 0.0.0.0",                                                  [](Edit& e) {
                                                  for(std::size_t i = 0; i < 4; ++i) { e.set8(ip + 12 + i, 0); }
                                                  e.fixIpv4Header();
                                                  },                       "0.0.0.0 outside address configuration"                                           },
          {      "echoRequest",
           "destination 224.0.0.251 on a unicast hardware address",                                                  [](Edit& e) {
                                                  e.set8(ip + 16, 224);
                                                  e.set8(ip + 17, 0);
                                                  e.set8(ip + 18, 0);
                                                  e.set8(ip + 19, 251);
                                                  e.fixIpv4Header();
                                                  },         "group destination not on its group hardware address"    },
          {      "echoRequest",
           "a group hardware address under a unicast destination",                                                  [](Edit& e) {
                                                  e.set8(0, 0x01);
                                                  e.set8(1, 0x00);
                                                  e.set8(2, 0x5e);
                                                  }, "group hardware address under a destination that is no group"     },
          {      "echoRequest",
           "destination 255.255.255.255 on a unicast hardware address",                                                  [](Edit& e) {
                                                  for(std::size_t i = 0; i < 4; ++i) { e.set8(ip + 16 + i, 255); }
                                                  e.fixIpv4Header();
                                                  },     "limited broadcast not on the broadcast hardware address"},
          {"ipv4FirstFragment",
           "a first fragment one byte short of a multiple of 8",                                                  [](Edit& e) {
                                                  e.frame.pop_back();
                                                  e.set16(ip + 2, at16(e.frame, ip + 2) - 1);
                                                  e.fixIpv4Header();
                                                  },                                         "not a multiple of 8"       },
          { "ipv4LastFragment",
           "an offset that puts the datagram past 65535 bytes",                                                  [](Edit& e) {
                                                  e.set16(ip + 6, 0x1fff);
                                                  e.fixIpv4Header();
                                                  },                                   "past the largest datagram"        },
          {      "echoRequest",
           "ICMP checksum off by one",   [](Edit& e) { e.set8(l4 + 3, at8(e.frame, l4 + 3) ^ 1U); },
           "ICMP: checksum wrong"                                                                                                                                                        },
          {      "echoRequest",
           "protocol 47",                                                  [](Edit& e) {
                                                  e.set8(ip + 9, 47);
                                                  e.fixIpv4Header();
                                                  },                          "protocol this stack does not speak"                                              },
    });

    // The one sender that may say 0.0.0.0: a DHCP client, port 68 to port 67, to everyone. Made here from the
    // server's offer turned around; it has to pass.
    Edit discover{sample("dhcpOffer")};
    for(std::size_t i = 0; i < 6; ++i) { discover.set8(i, 0xff); }
    for(std::size_t i = 0; i < 4; ++i) {
        discover.set8(ip + 12 + i, 0);
        discover.set8(ip + 16 + i, 255);
    }
    discover.set16(l4, 68);
    discover.set16(l4 + 2, 67);
    discover.fixIpv4Header();
    discover.fixIpv4Transport();
    auto const rule = WireCheck::broken(discover.frame, kernel);
    check(!rule.has_value(),
          "a DHCP client's broadcast from 0.0.0.0 passes"
            + (rule ? ": " + std::string{*rule} : std::string{}));
}

void testUdp() {
    run("UDP",
        {
          { "udp",
           "its length field one more than the payload",    [](Edit& e) { e.set16(l4 + 4, at16(e.frame, l4 + 4) + 1); },
           "length is not the IP payload's"                                                                                                            },
          { "udp",
           "cut inside its header",                                                    [](Edit& e) {
                                                    e.frame.resize(l4 + 6);
                                                    e.set16(ip + 2, 20 + 6);
                                                    e.fixIpv4Header();
                                                    }, "UDP: shorter than its header"                               },
          { "udp",                        "no checksum",                            [](Edit& e) { e.set16(l4 + 6, 0); },        "no checksum (RFC 1122"},
          { "udp",
           "checksum off by one",     [](Edit& e) { e.set8(l4 + 7, at8(e.frame, l4 + 7) ^ 1U); },
           "UDP: checksum wrong"                                                                                                                       },
          { "udp",
           "destination port 0",                                                    [](Edit& e) {
                                                    e.set16(l4 + 2, 0);
                                                    e.fixIpv4Transport();
                                                    },           "destination port 0"                                  },
          {"udp6",
           "no checksum over IPv6",                          [](Edit& e) { e.set16(l4v6 + 6, 0); },
           "no checksum over IPv6"                                                                                                                     },
          {"udp6",
           "checksum off by one over IPv6", [](Edit& e) { e.set8(l4v6 + 7, at8(e.frame, l4v6 + 7) ^ 1U); },
           "UDP: checksum wrong"                                                                                                                       },
    });
}

void testTcp() {
    run("TCP",
        {
          { "tcpAck",
           "checksum off by one",         [](Edit& e) { e.set8(l4 + 17, at8(e.frame, l4 + 17) ^ 1U); },
           "TCP: checksum wrong"                                                                                                        },
          {"tcp6Syn",
           "checksum off by one over IPv6",     [](Edit& e) { e.set8(l4v6 + 17, at8(e.frame, l4v6 + 17) ^ 1U); },
           "TCP: checksum wrong"                                                                                                        },
          { "tcpAck",
           "cut inside its header",                                                          [](Edit& e) {
                                                          e.frame.resize(l4 + 16);
                                                          e.set16(ip + 2, 20 + 16);
                                                          e.fixIpv4Header();
                                                          },    "TCP: shorter than its header"       },
          { "tcpAck",
           "source port 0",                                                          [](Edit& e) {
                                                          e.set16(l4, 0);
                                                          e.fixIpv4Transport();
                                                          },                          "port 0"               },
          { "tcpAck",
           "data offset 16 bytes",                                                          [](Edit& e) {
                                                          e.set8(l4 + 12, 0x40);
                                                          e.fixIpv4Transport();
                                                          }, "data offset outside the segment"        },
          { "tcpAck",
           "data offset past the segment",                                                          [](Edit& e) {
                                                          e.set8(l4 + 12, 0xf0);
                                                          e.fixIpv4Transport();
                                                          }, "data offset outside the segment"},
          { "tcpAck",
           "a reserved bit",                                                          [](Edit& e) {
                                                          e.set8(l4 + 12, at8(e.frame, l4 + 12) | 0x02U);
                                                          e.fixIpv4Transport();
                                                          },               "reserved bits set"              },
          { "tcpSyn",
           "FIN beside SYN",                                                          [](Edit& e) {
                                                          e.set8(l4 + 13, 0x03);
                                                          e.fixIpv4Transport();
                                                          },            "SYN and FIN together"              },
          { "tcpSyn",
           "RST beside SYN",                                                          [](Edit& e) {
                                                          e.set8(l4 + 13, 0x06);
                                                          e.fixIpv4Transport();
                                                          },            "SYN and RST together"              },
          { "tcpAck",
           "no flag at all",                                                          [](Edit& e) {
                                                          e.set8(l4 + 13, 0);
                                                          e.fixIpv4Transport();
                                                          },        "neither SYN, RST nor ACK"              },
          { "tcpAck",
           "something behind the End of Option List",    [](Edit& e) { options(e, {1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1}); },
           "behind End of Option List"                                                                                                  },
          { "tcpAck",
           "an MSS option", [](Edit& e) { options(e, {2, 4, 5, 0xb4, 1, 1, 1, 1, 1, 1, 1, 1}); },
           "MSS option outside a SYN"                                                                                                   },
          { "tcpAck",
           "a window scale option",    [](Edit& e) { options(e, {3, 3, 7, 1, 1, 1, 1, 1, 1, 1, 1, 1}); },
           "window scale option outside a SYN"                                                                                          },
          { "tcpAck",
           "a SACK-permitted option",    [](Edit& e) { options(e, {4, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1}); },
           "SACK-permitted option outside a SYN"                                                                                        },
          { "tcpAck",
           "an option of length 0",    [](Edit& e) { options(e, {8, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1}); },
           "option runs past the header"                                                                                                },
          { "tcpAck",
           "an option longer than the header",   [](Edit& e) { options(e, {8, 20, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1}); },
           "option runs past the header"                                                                                                },
          { "tcpAck",
           "an option kind as the header's last byte",    [](Edit& e) { options(e, {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 8}); },
           "option without its length byte"                                                                                             },
          { "tcpAck",
           "a timestamps option of 12 bytes",   [](Edit& e) { options(e, {8, 12, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0}); },
           "timestamps option not 10 bytes"                                                                                             },
          { "tcpAck",
           "a SACK option of 11 bytes",   [](Edit& e) { options(e, {5, 11, 0, 0, 0, 1, 0, 0, 0, 2, 0, 1}); },
           "SACK option not 2 + 8n bytes"                                                                                               },
          { "tcpSyn",
           "a window scale of 15",                                                          [](Edit& e) {
                                                          // The SYN's options end in NOP, window scale (3, 3, shift).
                                                          e.set8(e.frame.size() - 1, 15);
                                                          e.fixIpv4Transport();
                                                          },           "window scale above 14"        },
          { "tcpSyn",
           "an MSS option of 3 bytes",                                                          [](Edit& e) {
                                                          e.set8(tcpOpts + 1, 3);
                                                          e.fixIpv4Transport();
                                                          },          "MSS option not 4 bytes"    },
    });

    // What is allowed and looks like some of the above: a SACK option with one block on an ACK.
    Edit sack{sample("tcpAck")};
    options(sack, {1, 1, 5, 10, 0, 0, 0, 1, 0, 0, 0, 2});
    auto const rule = WireCheck::broken(sack.frame, kernel);
    check(!rule.has_value(),
          "an ACK with one SACK block passes" + (rule ? ": " + std::string{*rule} : std::string{}));
}

// A reset from port 0 is a wrong frame too: this stack drops a segment from or to port 0 unanswered
// (Tcp::noConnection), where Linux's tcp_v4_send_reset would answer it from port 0.
void testAResetFromPortZero() {
    std::printf("a reset from port 0\n");
    Edit edit{sample("tcpAck")};
    edit.set16(l4, 0);
    edit.set8(l4 + 13, 0x14);
    edit.fixIpv4Transport();
    auto const rule = WireCheck::broken(edit.frame, kernel);
    check(rule && rule->contains("port 0"),
          std::string{"tcpAck made a reset from port 0 -> "}
            + (rule ? std::string{*rule} : "(passed)"));
}

// No group hardware address carries a datagram or an ARP reply to one host - whichever group: the stack learns
// none as a neighbour's (NeighborCache::learn). The broadcast address may (a subnet's broadcast, an announcement).
void testGroupHardwareAddresses() {
    run("group hardware addresses",
        {
          { "echoRequest",
           "03:00:00:00:00:01 under a unicast destination", [](Edit& e) { e.set8(0, 0x03); },
           "group hardware address under a destination that is no group"},
          {"echoRequest6",
           "03:00:00:00:00:01 under a unicast destination", [](Edit& e) { e.set8(0, 0x03); },
           "group hardware address under a unicast destination"         },
          {    "arpReply",
           "a reply to 03:00:00:00:00:01", [](Edit& e) { e.set8(0, 0x03); },
           "reply to a group hardware address"                          },
    });
    for(std::string_view const name : {"echoRequest", "arpReply"}) {
        Edit edit{sample(name)};
        for(std::size_t i = 0; i < 6; ++i) { edit.set8(i, 0xff); }
        auto const rule = WireCheck::broken(edit.frame, kernel);
        check(!rule.has_value(),
              std::string{name} + " to the broadcast hardware address passes"
                + (rule ? ": " + std::string{*rule} : std::string{}));
    }
}

void testIpv6() {
    run("IPv6",
        {
          {        "echoRequest6","version 5",                              [](Edit& e) { e.set8(ip, 0x50); },"version is not 6"                                                                                                                                   },
          {        "echoRequest6",
           "payload length one more than there is",    [](Edit& e) { e.set16(ip + 4, at16(e.frame, ip + 4) + 1); },
           "past the end of the frame"                                                                                                                                                       },
          {        "echoRequest6",
           "one byte behind the packet",            [](Edit& e) { e.frame.push_back(std::byte{0x5a}); },
           "bytes behind the packet"                                                                                                                                                         },
          {        "echoRequest6",                   "hop limit 0",                             [](Edit& e) { e.set8(ip + 7, 0); },                                             "hop limit 0"},
          {        "echoRequest6",
           "a multicast source",                                                    [](Edit& e) {
                                                    e.set8(ip + 8, 0xff);
                                                    e.fixIpv6Transport();
                                                    },                           "source is a multicast address"                                             },
          {        "echoRequest6",
           "source ::1",                                                    [](Edit& e) {
                                                    for(std::size_t i = 0; i < 15; ++i) { e.set8(ip + 8 + i, 0); }
                                                    e.set8(ip + 23, 1);
                                                    e.fixIpv6Transport();
                                                    },                                                "loopback"                                                     },
          {        "echoRequest6",
           "the unspecified source on an echo request",                                                    [](Edit& e) {
                                                    for(std::size_t i = 0; i < 16; ++i) { e.set8(ip + 8 + i, 0); }
                                                    e.fixIpv6Transport();
                                                    },                              "unspecified source outside"                      },
          {        "echoRequest6",
           "a multicast destination on a unicast hardware address",                                                    [](Edit& e) {
                                                    e.set8(ip + 24, 0xff);
                                                    e.fixIpv6Transport();
                                                    }, "multicast destination not on its group hardware address"          },
          {        "echoRequest6",
           "a group hardware address under a unicast destination",                                                    [](Edit& e) {
                                                    e.set8(0, 0x33);
                                                    e.set8(1, 0x33);
                                                    },      "group hardware address under a unicast destination"           },
          {        "echoRequest6",
           "ICMPv6 checksum off by one", [](Edit& e) { e.set8(l4v6 + 3, at8(e.frame, l4v6 + 3) ^ 1U); },
           "ICMPv6: checksum wrong"                                                                                                                                                          },
          {        "echoRequest6",
           "next header 47",                            [](Edit& e) { e.set8(ip + 6, 47); },
           "next header this stack does not speak"                                                                                                                                           },
          {"neighborSolicitation",
           "hop limit 64",                            [](Edit& e) { e.set8(ip + 7, 64); },
           "without hop limit 255"                                                                                                                                                           },
          {  "routerSolicitation",
           "hop limit 254",                           [](Edit& e) { e.set8(ip + 7, 254); },
           "without hop limit 255"                                                                                                                                                           },
          { "routerAdvertisement",
           "hop limit 1",                             [](Edit& e) { e.set8(ip + 7, 1); },
           "without hop limit 255"                                                                                                                                                           },
          {"neighborSolicitation",
           "a code",                                                    [](Edit& e) {
                                                    e.set8(l4v6 + 1, 1);
                                                    e.fixIpv6Transport();
                                                    },                                             "with a code"                                                         },
          {"neighborSolicitation",
           "an option of length 0",                                                    [](Edit& e) {
                                                    e.set8(l4v6 + 24 + 1, 0);
                                                    e.fixIpv6Transport();
                                                    },                                      "option of length 0"                                          },
          {"neighborSolicitation",
           "an option longer than the message",                                                    [](Edit& e) {
                                                    e.set8(l4v6 + 24 + 1, 2);
                                                    e.fixIpv6Transport();
                                                    },                                 "option past the message"                              },
          {"neighborSolicitation",
           "cut inside the target address",                                                    [](Edit& e) {
                                                    e.frame.resize(l4v6 + 16);
                                                    e.set16(ip + 4, 16);
                                                    e.fixIpv6Transport();
                                                    },                    "neighbor discovery message cut short"                                  },
          {           "mldReport",                   "hop limit 2",                             [](Edit& e) { e.set8(ip + 7, 2); },                                     "without hop limit 1"},
          {           "mldReport",
           "its router alert turned into padding",                                                    [](Edit& e) {
                                                    // The hop-by-hop header: next, length, then the router alert option 05 02 00 00 (RFC 2711).
                                                    e.set8(l4v6 + 2, 1);
                                                    },                         "without the router alert option"                           },
          {           "mldReport",
           "a hop-by-hop option past its header",                          [](Edit& e) { e.set8(l4v6 + 3, 40); },
           "hop-by-hop option past its header"                                                                                                                                               },
          {   "ipv6FirstFragment",
           "a first fragment one byte short of a multiple of 8",                                                    [](Edit& e) {
                                                    e.frame.pop_back();
                                                    e.set16(ip + 4, at16(e.frame, ip + 4) - 1);
                                                    },                                     "not a multiple of 8"             },
          {   "ipv6FirstFragment",
           "a reserved bit in the fragment header",                           [](Edit& e) { e.set8(l4v6 + 1, 1); },
           "reserved bits of the fragment header"                                                                                                                                            },
    });
}

// RFC 4861 4.3, RFC 3590: the unspecified source only on a duplicate address probe and MLD - never cut in pieces. The
// walk returned for any piece before the rule, so a fragment from :: passed; an IPv4 piece from 0.0.0.0 never did.
void testIpv6Pieces() {
    auto const fromNowhere = [](Edit& e) {
        for(std::size_t i = 0; i < 16; ++i) { e.set8(ip + 8 + i, 0); }
    };
    run(
      "IPv6 pieces",
      {
        {"ipv6FirstFragment", "the first piece from ::", fromNowhere, "unspecified source outside"},
        { "ipv6LastFragment",  "the last piece from ::", fromNowhere, "unspecified source outside"},
    });
}

// RFC 4861 4.1 and 4.3: a solicitation from :: carries no source link-layer address option - the kernel's router
// solicitation has one, from its link-local address; from :: it is refused.
void testSolicitationsFromNowhere() {
    run("solicitations from ::",
        {
          {  "routerSolicitation",
           "the source ::, the link-layer option kept", [](Edit& e) {
 for(std::size_t i = 0; i < 16; ++i) { e.set8(ip + 8 + i, 0); }
 e.fixIpv6Transport();
 }, "a solicitation from the unspecified address with a source link-layer address option"},
          {"neighborSolicitation",
           "the source ::, the link-layer option kept", [](Edit& e) {
 for(std::size_t i = 0; i < 16; ++i) { e.set8(ip + 8 + i, 0); }
 e.fixIpv6Transport();
 }, "a solicitation from the unspecified address with a source link-layer address option"},
    });
}

// RFC 1122 3.2.1.3 (a): 0.0.0.0 "MUST NOT be sent, except as a source address"; RFC 4291 2.5.2: "The unspecified
// address must not be used as the destination address of IPv6 packets". An echo reply to either passed every test.
void testUnspecifiedDestination() {
    run("the unspecified destination",
        {
          { "echoRequest",
           "to 0.0.0.0", [](Edit& e) {
 for(std::size_t i = 0; i < 4; ++i) { e.set8(ip + 16 + i, 0); }
 e.fixIpv4Header();
 },                    "destination 0.0.0.0"},
          {"echoRequest6",
           "to ::", [](Edit& e) {
 for(std::size_t i = 0; i < 16; ++i) { e.set8(ip + 24 + i, 0); }
 e.fixIpv6Transport();
 }, "destination is the unspecified address"     },
    });
}

}   // namespace

int main() {
    std::printf("WireCheck\n");
    testWhatLinuxSendsPasses();
    testWhatLwipSendsPasses();
    testEthernetAndArp();
    testIpv4();
    testUdp();
    testTcp();
    testAResetFromPortZero();
    testGroupHardwareAddresses();
    testIpv6();
    testIpv6Pieces();
    testSolicitationsFromNowhere();
    testUnspecifiedDestination();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

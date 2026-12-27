#pragma once
#include "kvasir/Net/Address.hpp"   // Ipv4Address
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

// Internet (one's-complement) checksum, shared by IPv4 / ICMP / UDP / TCP.

namespace Kvasir::Net {

class Checksum {
public:
    // One word into the sum, as it would appear big-endian on the wire. The
    // summation domain of the Internet checksum is 16-bit words (RFC 1071), so
    // only the 16-bit instantiation exists: a 32-bit quantity is its two words
    // added separately, keeping the fold explicit at the call site (see
    // l4ChecksumV6). Constrained rather than taking std::uint16_t directly so
    // a wider value cannot narrow its way in through an implicit conversion.
    template<NetworkInteger Value>
        requires(sizeof(Value) == 2)
    constexpr void addBigEndian(Value value) {
        accumulator_ += value;
    }

    // Word-at-a-time. RFC 1071 section 1.2B: the ones-complement sum is
    // byte-order independent, so native-endian 32-bit words can be summed and
    // the folded result byte-swapped once at the end.
    //
    // The head loop reaches a 4-byte boundary first, and the body then reads
    // through an aligned `std::uint32_t const*`. That last detail is the whole
    // difference: an earlier attempt used std::memcpy for the loads, which the
    // compiler did NOT turn into LDR, and it measured ~25 % SLOWER than the
    // byte-pair loop it replaced (upload 23.2 -> 17.4 Mbit/s).
    //
    // MEASURED GAIN, and it is much smaller than predicted. Three echo runs
    // each, same session, one variable:
    //
    //   this version   9.93 / 9.93 / 9.93 Mbit/s
    //   byte-pair loop 9.87 / 9.82 / 9.81
    //
    // About 1.2 %, against an estimate of 8 % built on the byte-pair loop
    // costing 4 cycles/byte. It evidently does not - the compiler already
    // makes a decent job of the byte-pair load - so the headroom was never there.
    // Kept because it is correct, reproducible and free, but nobody should
    // expect the checksum to be where the remaining performance lives.
    [[NET_HOT]] void add(std::span<std::byte const> data) {
        auto const untilAligned = bytesUntilWordAligned(data);
        addBytePairs(data.first(untilAligned));
        auto const aligned = data.subspan(untilAligned);
        auto const words   = aligned.size() & ~std::size_t{3};
        addWords(aligned.first(words));
        addBytePairs(aligned.subspan(words));
    }

    [[NET_WARM]]
    void addIpv4(Ipv4Address address) {
        auto const octets = std::span<std::byte const>{address.octets};
        addBigEndian<std::uint16_t>(loadBigEndian<std::uint16_t>(octets, 0));
        addBigEndian<std::uint16_t>(loadBigEndian<std::uint16_t>(octets, 2));
    }

    // The running sum before the final fold and complement. Only a test that
    // compares two ways of computing the same checksum needs this; everything
    // else wants finish().
    [[nodiscard]] constexpr std::uint32_t accumulated() const { return accumulator_; }

    [[NET_WARM]] [[nodiscard]] constexpr std::uint16_t finish() const {
        return static_cast<std::uint16_t>(~fold(accumulator_) & 0xffff);
    }

private:
    // Fold the carries down into sixteen bits. The whole algorithm is this
    // plus a sum, which is why it appears three times below.
    [[NET_WARM]] [[nodiscard]] static constexpr std::uint32_t fold(std::uint64_t sum) {
        while((sum >> 16) != 0) { sum = (sum & 0xffffU) + (sum >> 16); }
        return static_cast<std::uint32_t>(sum);
    }

    // How many bytes must be summed a pair at a time before the rest is
    // 32-bit aligned. The distance to the next 4-byte boundary is the
    // address's low bits, negated modulo the alignment - bit_cast to an
    // integer makes that plain arithmetic, with no cast on the data pointer
    // itself. This runs once per segment, so it stays this small.
    //
    // Returning data.size() means "all of it": either the buffer is too short
    // to contain an aligned word after the skip, or the skip is ODD (the
    // buffer starts at an odd address), and stepping two bytes at a time from
    // an odd address never reaches a 4-byte boundary. Saying 0 there instead
    // would hand the word loop a misaligned pointer - which is exactly what
    // the UBSan build caught when this function was first written that way.
    [[nodiscard]] static std::size_t bytesUntilWordAligned(std::span<std::byte const> data) {
        auto const address = reinterpret_cast<std::uintptr_t>(data.data());
        auto const skipped = static_cast<std::size_t>(-address & (alignof(std::uint32_t) - 1));
        if(skipped % 2 != 0) { return data.size(); }
        if(data.size() < skipped + sizeof(std::uint32_t)) { return data.size(); }
        return skipped;
    }

    [[NET_HOT]] void addBytePairs(std::span<std::byte const> data) {
        std::size_t offset = 0;
        for(; offset + 2 <= data.size(); offset += 2) {
            accumulator_ += (std::to_integer<std::uint32_t>(data[offset]) << 8)
                          | std::to_integer<std::uint32_t>(data[offset + 1]);
        }
        // A trailing odd byte is the high half of a notional pair.
        if(offset < data.size()) {
            accumulator_ += std::to_integer<std::uint32_t>(data[offset]) << 8;
        }
    }

    // Same measured LDR-vs-memcpy story as add() above - see that comment.
    [[NET_HOT]] void addWords(std::span<std::byte const> aligned) {
        // The one cast in this file: the whole point is to have the CPU load 32
        // bits at a time from bytes we have just proved are aligned. The bytes
        // are whatever the frame holds, and a std::uint32_t has no access to
        // them ([basic.lval]): the word type may alias. std::memcpy expresses
        // the same without the attribute and measured 25 % slower here, because
        // the compiler did not turn it into LDR (see the note above). Through
        // void* because gcc's -Wcast-align is strict on Cortex-M and cannot see
        // the alignment proof from a byte*->word* cast.
        using Word [[gnu::may_alias]] = std::uint32_t;
        auto const*   word = static_cast<Word const*>(static_cast<void const*>(aligned.data()));
        std::size_t   left = aligned.size();
        std::uint64_t sum  = 0;
        while(left >= 16) {
            sum += word[0];
            sum += word[1];
            sum += word[2];
            sum += word[3];
            word += 4;
            left -= 16;
        }
        while(left >= 4) {
            sum += *word++;
            left -= 4;
        }
        auto const folded = fold(sum);
        accumulator_ += hostToNetwork(static_cast<std::uint16_t>(folded));
    }

    std::uint32_t accumulator_{0};
};

// Header checksum over a span (e.g. a 20-byte IPv4 header). When the span
// already contains a valid checksum field the result is 0.
[[NET_HOT]] [[nodiscard]] inline std::uint16_t ipChecksum(std::span<std::byte const> header) {
    Checksum checksum;
    checksum.add(header);
    return checksum.finish();
}

// TCP/UDP checksum including the IPv4 pseudo-header. `l4` must be the full
// transport header + payload with its own checksum field already zeroed.
[[NET_WARM]] [[nodiscard]] inline std::uint16_t l4Checksum(Ipv4Address                source,
                                                           Ipv4Address                destination,
                                                           std::uint8_t               protocol,
                                                           std::span<std::byte const> transport) {
    Checksum checksum;
    checksum.addIpv4(source);
    checksum.addIpv4(destination);
    checksum.addBigEndian<std::uint16_t>(protocol);
    checksum.addBigEndian<std::uint16_t>(static_cast<std::uint16_t>(transport.size()));
    checksum.add(transport);
    return checksum.finish();
}

// TCP/UDP/ICMPv6 checksum including the IPv6 pseudo-header (RFC 8200 §8.1):
// src(16) dst(16) upper-layer-length(32) zero(24) next-header(8).
[[nodiscard]] inline std::uint16_t l4ChecksumV6(Ipv6Address                source,
                                                Ipv6Address                destination,
                                                std::uint8_t               nextHeader,
                                                std::span<std::byte const> transport) {
    Checksum checksum;
    checksum.add(std::span<std::byte const>{source.bytes});
    checksum.add(std::span<std::byte const>{destination.bytes});
    checksum.addBigEndian<std::uint16_t>(static_cast<std::uint16_t>(transport.size() >> 16));
    checksum.addBigEndian<std::uint16_t>(static_cast<std::uint16_t>(transport.size() & 0xffff));
    checksum.addBigEndian<std::uint16_t>(0);
    checksum.addBigEndian<std::uint16_t>(nextHeader);
    checksum.add(transport);
    return checksum.finish();
}

// Family-aware dispatcher used by the transport layer.
[[NET_HOT]] [[nodiscard]] inline std::uint16_t l4ChecksumIp(IpAddr                     source,
                                                            IpAddr                     destination,
                                                            std::uint8_t               protocol,
                                                            std::span<std::byte const> transport) {
    if(source.isV4()) { return l4Checksum(source.v4(), destination.v4(), protocol, transport); }
    return l4ChecksumV6(source.v6(), destination.v6(), protocol, transport);
}

}   // namespace Kvasir::Net

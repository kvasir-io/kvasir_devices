#pragma once
// FrameMutator: the custom libFuzzer mutator of the frame targets (fuzz_frame, fuzz_icmp, fuzz_ipv6).
//
// Their input is frames, each behind a 2-byte big-endian length. libFuzzer's own mutations change bytes with no idea
// where a checksum is, so nearly every mutation inside an IP datagram died at a checksum, and a malformed field the
// stack must refuse - or must not answer - never reached the code that decides. This mutates one thing the way a
// hostile or broken peer would, then repairs lengths and checksums (FrameRepair.hpp), leaving one input in 16 as it
// is, broken:
//   - a field: an address moved into another class (a group, a broadcast, 0.0.0.0, ::, loopback, ours), the link
//     destination made a group, TTL / hop limit, the fragment bits, the protocol or next header, TCP flags, numbers
//     and data offset, ports, ICMP and ICMPv6 type and code;
//   - a header: IPv4 options (record route, source routes, a timestamp, garbage), IPv6 extension headers (hop-by-hop,
//     destination options with an option of each action, a Routing header with or without segments left, an atomic
//     Fragment header);
//   - the frames: a datagram cut in two pieces - in order, reversed, overlapping -, a frame repeated, two swapped,
//     one dropped;
//   - the bytes: libFuzzer's own mutation of one frame, repaired like the rest - and one input in eight (and any
//     the mutations above cannot change) goes to libFuzzer's mutation of the whole input, unrepaired.
// Deterministic in libFuzzer's seed, so an input reproduces; what it writes is an ordinary input of the target.

#include "FrameRepair.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <random>
#include <span>
#include <utility>
#include <vector>

namespace FrameMutator {

using Frame = std::vector<std::byte>;

// The host the target's link plays: its addresses are among the classes a mutation picks.
struct Identity {
    std::array<std::uint8_t, 6> mac{};
    std::array<std::uint8_t, 4> ip{};
    std::array<std::uint8_t, 4> mask{};
};

inline constexpr std::size_t largestFrame = 1514;

// The frames of an input, read as the targets read them: a length, then that many bytes (fewer at the end).
[[nodiscard]] inline std::vector<Frame> split(std::span<std::uint8_t const> input) {
    std::vector<Frame> frames;
    std::size_t        at = 0;
    while(at + 2 <= input.size()) {
        std::size_t const want = static_cast<std::size_t>(input[at]) << 8U | input[at + 1];
        at += 2;
        std::size_t const length = std::min(want, input.size() - at);
        if(length == 0) { break; }
        Frame frame(length);
        std::memcpy(frame.data(), input.data() + at, length);
        frames.push_back(std::move(frame));
        at += length;
    }
    return frames;
}

// The input of `frames`, or 0 when it does not fit in `out`.
[[nodiscard]] inline std::size_t join(std::vector<Frame> const& frames,
                                      std::span<std::uint8_t>   out) {
    std::size_t at = 0;
    for(auto const& frame : frames) {
        if(frame.empty() || frame.size() > 0xffff || at + 2 + frame.size() > out.size()) {
            return 0;
        }
        out[at]     = static_cast<std::uint8_t>(frame.size() >> 8U);
        out[at + 1] = static_cast<std::uint8_t>(frame.size() & 0xffU);
        std::memcpy(out.data() + at + 2, frame.data(), frame.size());
        at += 2 + frame.size();
    }
    return at;
}

namespace Detail {
    using Rng = std::minstd_rand;

    [[nodiscard]] inline std::size_t pick(Rng&        rng,
                                          std::size_t n) {
        return static_cast<std::size_t>(rng()) % n;
    }

    [[nodiscard]] inline std::byte randomByte(Rng& rng) {
        return static_cast<std::byte>(rng() & 0xffU);
    }

    [[nodiscard]] inline unsigned u16(Frame const& f,
                                      std::size_t  at) {
        return (std::to_integer<unsigned>(f[at]) << 8U) | std::to_integer<unsigned>(f[at + 1]);
    }

    inline void put16(Frame&      f,
                      std::size_t at,
                      unsigned    value) {
        f[at]     = static_cast<std::byte>((value >> 8U) & 0xffU);
        f[at + 1] = static_cast<std::byte>(value & 0xffU);
    }

    template<std::size_t N>
    inline void put(Frame&               f,
                    std::size_t          at,
                    std::array<std::uint8_t,
                               N> const& bytes) {
        for(std::size_t i = 0; i < N; ++i) { f[at + i] = static_cast<std::byte>(bytes[i]); }
    }

    // Where the frame's parts are: the IP header, the upper layer behind it (after the IPv6 extension headers), and
    // which upper layer. `upper` is 0 when there is none to see.
    struct Layout {
        std::size_t ip{};
        std::size_t upper{};
        unsigned    protocol{256};
        bool        v4{};
        bool        v6{};
    };

    [[nodiscard]] inline Layout layout(Frame const& f) {
        Layout l{};
        if(f.size() < 14) { return l; }
        unsigned const type = u16(f, 12);
        l.ip                = 14;
        if(type == 0x0800 && f.size() >= 34) {
            l.v4                  = true;
            std::size_t const ihl = (std::to_integer<std::size_t>(f[14]) & 0xfU) * 4;
            if(ihl >= 20 && 14 + ihl <= f.size() && (u16(f, 20) & 0x1fffU) == 0) {
                l.upper    = 14 + ihl;
                l.protocol = std::to_integer<unsigned>(f[23]);
            }
        } else if(type == 0x86dd && f.size() >= 54) {
            l.v6             = true;
            unsigned    next = std::to_integer<unsigned>(f[20]);
            std::size_t at   = 54;
            while(next == 0 || next == 43 || next == 60 || next == 44) {
                if(at + 8 > f.size()) { return l; }
                if(next == 44 && (u16(f, at + 2) & 0xfff8U) != 0) { return l; }
                next = std::to_integer<unsigned>(f[at]);
                at += next == 44 ? 8 : (std::to_integer<std::size_t>(f[at + 1]) + 1) * 8;
            }
            if(at <= f.size()) {
                l.upper    = at;
                l.protocol = next;
            }
        }
        return l;
    }

    // An IPv4 address of another class: group, broadcast, nowhere, loopback, ours, a neighbour's.
    [[nodiscard]] inline std::array<std::uint8_t,
                                    4>
    v4Address(Rng&            rng,
              Identity const& us) {
        std::array<std::uint8_t, 4> subnetBroadcast{};
        std::array<std::uint8_t, 4> neighbour = us.ip;
        for(std::size_t i = 0; i < 4; ++i) {
            subnetBroadcast[i]
              = static_cast<std::uint8_t>(us.ip[i] | static_cast<std::uint8_t>(~us.mask[i]));
        }
        neighbour[3] = static_cast<std::uint8_t>(neighbour[3] ^ 1U);
        std::array<std::array<std::uint8_t, 4>, 10> const classes{
          {{0, 0, 0, 0},
           {127, 0, 0, 1},
           {255, 255, 255, 255},
           subnetBroadcast, {224, 0, 0, 1},
           {224, 0, 0, 251},
           {239, 255, 255, 250},
           {240, 0, 0, 1},
           us.ip,
           neighbour}
        };
        return classes[pick(rng, classes.size())];
    }

    // An IPv6 address of another class: ::, ::1, groups, link-local, ours, a global one.
    [[nodiscard]] inline std::array<std::uint8_t,
                                    16>
    v6Address(Rng&            rng,
              Identity const& us) {
        // Our link-local address, modified EUI-64 from the hardware address (RFC 4291 appendix A).
        std::array<std::uint8_t, 16> ours{0xfe, 0x80};
        ours[8]  = static_cast<std::uint8_t>(us.mac[0] ^ 0x02U);
        ours[9]  = us.mac[1];
        ours[10] = us.mac[2];
        ours[11] = 0xff;
        ours[12] = 0xfe;
        ours[13] = us.mac[3];
        ours[14] = us.mac[4];
        ours[15] = us.mac[5];
        std::array<std::uint8_t, 16> solicited{0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0xff};
        solicited[13] = us.mac[3];
        solicited[14] = us.mac[4];
        solicited[15] = us.mac[5];
        std::array<std::array<std::uint8_t, 16>, 8> const classes{
          {{},
           {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
           {0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
           {0xff, 0x05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 3},
           solicited, {0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
           ours, {0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1}}
        };
        return classes[pick(rng, classes.size())];
    }

    inline void insert(Frame&                     f,
                       std::size_t                at,
                       std::span<std::byte const> bytes) {
        f.insert(f.begin() + static_cast<std::ptrdiff_t>(at), bytes.begin(), bytes.end());
    }

    // IPv4 options behind the fixed header (RFC 791 section 3.1): record route 7, loose and strict source route 131
    // and 137, timestamp 68, router alert 148 (RFC 2113), or random octets - padded to a multiple of four.
    inline bool addIpv4Options(Frame& f,
                               Rng&   rng) {
        Layout const l = layout(f);
        if(!l.v4) { return false; }
        std::size_t const ihl = (std::to_integer<std::size_t>(f[14]) & 0xfU) * 4;
        if(ihl < 20 || ihl > 56 || 14 + ihl > f.size() || f.size() + 40 > largestFrame) {
            return false;
        }
        std::vector<std::byte> options;
        switch(pick(rng, 5)) {
        case 0: options = {std::byte{7}, std::byte{7}, std::byte{4}, {}, {}, {}, {}}; break;
        case 1:
            options = {std::byte{131},
                       std::byte{7},
                       std::byte{4},
                       std::byte{192},
                       std::byte{0},
                       std::byte{2},
                       std::byte{1}};
            break;
        case 2:
            options = {std::byte{137},
                       std::byte{7},
                       std::byte{4},
                       std::byte{192},
                       std::byte{0},
                       std::byte{2},
                       std::byte{1}};
            break;
        case 3: options = {std::byte{148}, std::byte{4}, {}, {}}; break;
        default:
            options.resize(1 + pick(rng, 40));
            for(auto& o : options) { o = randomByte(rng); }
            break;
        }
        while(options.size() % 4 != 0) { options.push_back(std::byte{0}); }
        if(ihl + options.size() > 60) { options.resize(60 - ihl); }
        insert(f, 14 + ihl, options);
        f[14] = static_cast<std::byte>(0x40U | ((ihl + options.size()) / 4));
        return true;
    }

    // One IPv6 extension header in front of the upper layer (RFC 8200 section 4): hop-by-hop or destination options
    // with one option of each action (the type's two high bits, section 4.2), a Routing header of type 0 with or
    // without segments left (RFC 5095), an atomic Fragment header (RFC 6946).
    inline bool addIpv6Header(Frame& f,
                              Rng&   rng) {
        if(!layout(f).v6 || f.size() + 24 > largestFrame) { return false; }
        auto const               first = f[20];
        std::array<std::byte, 8> header{first};
        switch(pick(rng, 4)) {
        case 0:
        case 1:
            {
                f[20]     = pick(rng, 2) == 0 ? std::byte{0} : std::byte{60};
                header[2] = static_cast<std::byte>(
                  0x1eU | (pick(rng, 4) << 6U));   // an unknown type, its action
                header[3] = std::byte{4};
                break;
            }
        case 2:
            f[20]     = std::byte{43};
            header[2] = std::byte{0};   // type 0
            header[3] = static_cast<std::byte>(pick(rng, 2));
            break;
        default: f[20] = std::byte{44}; break;
        }
        insert(f, 54, header);
        return true;
    }

    inline bool mutateField(Frame&          f,
                            Rng&            rng,
                            Identity const& us) {
        Layout const l = layout(f);
        switch(pick(rng, 12)) {
        case 0:
            {   // the link destination
                std::array<std::array<std::uint8_t, 6>, 4> const macs{
                  {{0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
                   {0x01, 0, 0x5e, 0, 0, 1},
                   {0x33, 0x33, 0, 0, 0, 1},
                   us.mac}
                };
                if(f.size() < 6) { return false; }
                put(f, 0, macs[pick(rng, macs.size())]);
                return true;
            }
        case 1:
        case 2:
            {   // an address moved into another class
                bool const source = pick(rng, 2) == 0;
                if(l.v4) {
                    put(f, source ? 26 : 30, v4Address(rng, us));
                    return true;
                }
                if(l.v6) {
                    put(f, source ? 22 : 38, v6Address(rng, us));
                    return true;
                }
                return false;
            }
        case 3:   // TTL, hop limit
            if(l.v4) {
                f[22] = static_cast<std::byte>(std::array{0U, 1U, 64U, 255U}[pick(rng, 4)]);
            }
            if(l.v6) {
                f[21] = static_cast<std::byte>(std::array{0U, 1U, 64U, 255U}[pick(rng, 4)]);
            }
            return l.v4 || l.v6;
        case 4:
            {   // the fragment bits: DF, MF, an offset, the reserved bit
                if(!l.v4) { return false; }
                auto const                    offset = static_cast<unsigned>(pick(rng, 64) + 1);
                std::array<unsigned, 5> const fields{0x4000U,
                                                     0x2000U,
                                                     0x2000U | offset,
                                                     offset,
                                                     0x8000U};
                put16(f, 20, fields[pick(rng, fields.size())]);
                return true;
            }
        case 5:
            {   // the protocol, the next header
                std::array<std::uint8_t, 8> const
                  protocols{1, 2, 6, 17, 41, 58, 59, static_cast<std::uint8_t>(rng())};
                if(l.v4) { f[23] = static_cast<std::byte>(protocols[pick(rng, protocols.size())]); }
                if(l.v6) { f[20] = static_cast<std::byte>(protocols[pick(rng, protocols.size())]); }
                return l.v4 || l.v6;
            }
        case 6:   return addIpv4Options(f, rng) || addIpv6Header(f, rng);
        case 7:   // TCP flags
            if(l.protocol != 6 || l.upper + 20 > f.size()) { return false; }
            f[l.upper + 13] = std::array{std::byte{0x02},
                                         std::byte{0x12},
                                         std::byte{0x04},
                                         std::byte{0x14},
                                         std::byte{0x03},
                                         std::byte{0x01},
                                         std::byte{0x10},
                                         randomByte(rng)}[pick(rng, 8)];
            return true;
        case 8:   // TCP numbers, data offset, window
            if(l.protocol != 6 || l.upper + 20 > f.size()) { return false; }
            f[l.upper + 4 + pick(rng, 16)] = randomByte(rng);
            return true;
        case 9:
            {   // ports
                if((l.protocol != 6 && l.protocol != 17) || l.upper + 4 > f.size()) {
                    return false;
                }
                std::array<unsigned, 12> const ports{7,
                                                     9,
                                                     53,
                                                     67,
                                                     68,
                                                     123,
                                                     319,
                                                     546,
                                                     547,
                                                     5353,
                                                     8080,
                                                     static_cast<unsigned>(rng() & 0xffffU)};
                put16(f, l.upper + (pick(rng, 2) * 2), ports[pick(rng, ports.size())]);
                return true;
            }
        case 10:
            {   // ICMP / ICMPv6 type and code
                if((l.protocol != 1 && l.protocol != 58) || l.upper + 2 > f.size()) {
                    return false;
                }
                std::array<std::uint8_t, 8> const
                  v4Types{0, 3, 4, 5, 8, 11, 12, static_cast<std::uint8_t>(rng())};
                std::array<std::uint8_t, 8> const
                  v6Types{1, 2, 3, 4, 128, 135, 137, static_cast<std::uint8_t>(rng())};
                f[l.upper]     = static_cast<std::byte>(l.protocol == 1 ? v4Types[pick(rng, 8)]
                                                                        : v6Types[pick(rng, 8)]);
                f[l.upper + 1] = pick(rng, 3) == 0 ? randomByte(rng) : std::byte{0};
                return true;
            }
        default: return false;
        }
    }

    // Cut an IPv4 datagram that is no piece into two (RFC 791 section 3.2), or an IPv6 packet behind a Fragment
    // header (RFC 8200 section 4.5): the second may start up to eight octets early (an overlap) and come first.
    inline bool cut(std::vector<Frame>& frames,
                    std::size_t         index,
                    Rng&                rng) {
        Frame whole = frames[index];
        (void)FrameRepair::repair(
          whole);   // the upper layer's checksum is over the whole, before the cut
        Layout const l = layout(whole);
        std::size_t  header{};
        if(l.v4 && l.upper != 0) {
            header = l.upper;
        } else if(l.v6) {
            header = 54;
        } else {
            return false;
        }
        std::size_t const payload = whole.size() - header;
        if(payload < 16) { return false; }
        std::size_t const at      = ((1 + pick(rng, payload / 8 - 1)) * 8);
        std::size_t const overlap = pick(rng, 3) == 0 ? 8 : 0;
        std::size_t const second  = at - overlap;
        Frame a(whole.begin(), whole.begin() + static_cast<std::ptrdiff_t>(header + at));
        Frame b(whole.begin(), whole.begin() + static_cast<std::ptrdiff_t>(header));
        b.insert(b.end(),
                 whole.begin() + static_cast<std::ptrdiff_t>(header + second),
                 whole.end());
        if(l.v4) {
            put16(a, 20, 0x2000U);   // MF, offset 0
            put16(b, 20, static_cast<unsigned>(second / 8));
        } else {
            // Next header, reserved, the offset in eight-octet units above three flag bits (M the last), the
            // identification.
            auto const               id = randomByte(rng);
            std::array<std::byte, 8> fa{whole[20], {}, std::byte{0}, std::byte{1}, {}, {}, {}, id};
            std::array<std::byte, 8> fb{whole[20],
                                        {},
                                        static_cast<std::byte>((second >> 8U) & 0xffU),
                                        static_cast<std::byte>(second & 0xf8U),
                                        {},
                                        {},
                                        {},
                                        id};
            insert(a, 54, fa);
            insert(b, 54, fb);
            a[20] = std::byte{44};
            b[20] = std::byte{44};
        }
        (void)FrameRepair::repair(a);
        (void)FrameRepair::repair(b);
        bool const reversed = pick(rng, 2) == 0;
        frames[index]       = reversed ? b : a;
        frames.insert(frames.begin() + static_cast<std::ptrdiff_t>(index) + 1, reversed ? a : b);
        return true;
    }

    // libFuzzer's byte mutation of one frame, which may grow it up to the largest frame.
    template<typename ByteMutate>
    void mutateBytes(Frame&       frame,
                     ByteMutate&& bytes) {
        std::vector<std::uint8_t> buffer(std::max(frame.size(), largestFrame));
        std::memcpy(buffer.data(), frame.data(), frame.size());
        std::size_t const length
          = std::clamp<std::size_t>(bytes(buffer.data(), frame.size(), buffer.size()),
                                    1,
                                    buffer.size());
        frame.assign(reinterpret_cast<std::byte const*>(buffer.data()),
                     reinterpret_cast<std::byte const*>(buffer.data()) + length);
    }
}   // namespace Detail

// Mutate the input in `data` (`size` of `capacity` bytes) with libFuzzer's `seed`; `bytes` is libFuzzer's own byte
// mutator (LLVMFuzzerMutate) - a test hands in its own. The new size.
template<typename ByteMutate>
std::size_t mutate(std::uint8_t*   data,
                   std::size_t     size,
                   std::size_t     capacity,
                   unsigned        seed,
                   Identity const& us,
                   ByteMutate&&    bytes) {
    Detail::Rng rng{seed == 0 ? 1U : seed};
    auto        frames = split({data, size});
    auto const  plain  = [&] { return bytes(data, size, capacity); };
    if(frames.empty() || Detail::pick(rng, 8) == 0) { return plain(); }

    std::size_t const index   = Detail::pick(rng, frames.size());
    bool              changed = false;
    bool repair = false;   // the frame at `index` (a cut repairs its two pieces itself)
    switch(Detail::pick(rng, 6)) {
    case 0:
    case 1:   // libFuzzer's bytes, one frame
        Detail::mutateBytes(frames[index], bytes);
        changed = repair = true;
        break;
    case 2:
    case 3:    changed = repair = Detail::mutateField(frames[index], rng, us); break;
    case 4:    changed = Detail::cut(frames, index, rng); break;
    default:   // the frames: repeated, swapped, dropped
        switch(Detail::pick(rng, 3)) {
        case 0:
            {
                Frame again = frames[index];
                frames.insert(frames.begin() + static_cast<std::ptrdiff_t>(index),
                              std::move(again));
                break;
            }
        case 1:
            if(index + 1 < frames.size()) { std::swap(frames[index], frames[index + 1]); }
            break;
        default:
            if(frames.size() > 1) {
                frames.erase(frames.begin() + static_cast<std::ptrdiff_t>(index));
            }
            break;
        }
        changed = true;
        break;
    }
    if(!changed) { return plain(); }
    // One in sixteen stays broken: a checksum or length that disagrees is a malformation too. The others are
    // repaired, their lengths half the time - a length field that disagrees with the frame is worth keeping too.
    if(repair && Detail::pick(rng, 16) != 0) {
        auto const mode = Detail::pick(rng, 2) == 0 ? FrameRepair::Mode::checksums
                                                    : FrameRepair::Mode::lengthsAndChecksums;
        (void)FrameRepair::repair(frames[index], mode);
    }
    std::size_t const joined = join(frames, {data, capacity});
    return joined != 0 ? joined : plain();
}

}   // namespace FrameMutator

#pragma once
// The hash arithmetic of the simulated RP2350 (SimRp2350.hpp), apart from its registers:
//   - Sha256: the SHA-256 core of the accelerator (RP2350 datasheet 12.13) as FIPS 180-4 defines it - the functions
//     of 4.1.2, the constants of 4.2.2, the initial hash value of 5.3.3, the computation of 6.2.2 - and, for the
//     tests, a whole message as 5.1.1 pads it and the padding block of a message of whole blocks as little-endian RAM
//     words (12.13.1);
//   - Sniff: the DMA sniffer's calculations (12.6.8.2, Table 1287 SNIFF_CTRL: CALC, BSWAP, OUT_REV, OUT_INV): what one
//     transfer of 1, 2 or 4 bytes does to the result register, and the register as the bus reads it.
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace SwdSim {

namespace Sha256 {
    using State = std::array<std::uint32_t, 8>;
    using Block
      = std::array<std::uint32_t, 16>;   // the message schedule's first 16 words, big-endian words

    /// H(0) (FIPS 180-4 5.3.3).
    inline constexpr State initial{0x6A09'E667U,
                                   0xBB67'AE85U,
                                   0x3C6E'F372U,
                                   0xA54F'F53AU,
                                   0x510E'527FU,
                                   0x9B05'688CU,
                                   0x1F83'D9ABU,
                                   0x5BE0'CD19U};

    /// K0..K63 (FIPS 180-4 4.2.2).
    inline constexpr std::array<std::uint32_t, 64> k{
      0x428A'2F98U, 0x7137'4491U, 0xB5C0'FBCFU, 0xE9B5'DBA5U, 0x3956'C25BU, 0x59F1'11F1U,
      0x923F'82A4U, 0xAB1C'5ED5U, 0xD807'AA98U, 0x1283'5B01U, 0x2431'85BEU, 0x550C'7DC3U,
      0x72BE'5D74U, 0x80DE'B1FEU, 0x9BDC'06A7U, 0xC19B'F174U, 0xE49B'69C1U, 0xEFBE'4786U,
      0x0FC1'9DC6U, 0x240C'A1CCU, 0x2DE9'2C6FU, 0x4A74'84AAU, 0x5CB0'A9DCU, 0x76F9'88DAU,
      0x983E'5152U, 0xA831'C66DU, 0xB003'27C8U, 0xBF59'7FC7U, 0xC6E0'0BF3U, 0xD5A7'9147U,
      0x06CA'6351U, 0x1429'2967U, 0x27B7'0A85U, 0x2E1B'2138U, 0x4D2C'6DFCU, 0x5338'0D13U,
      0x650A'7354U, 0x766A'0ABBU, 0x81C2'C92EU, 0x9272'2C85U, 0xA2BF'E8A1U, 0xA81A'664BU,
      0xC24B'8B70U, 0xC76C'51A3U, 0xD192'E819U, 0xD699'0624U, 0xF40E'3585U, 0x106A'A070U,
      0x19A4'C116U, 0x1E37'6C08U, 0x2748'774CU, 0x34B0'BCB5U, 0x391C'0CB3U, 0x4ED8'AA4AU,
      0x5B9C'CA4FU, 0x682E'6FF3U, 0x748F'82EEU, 0x78A5'636FU, 0x84C8'7814U, 0x8CC7'0208U,
      0x90BE'FFFAU, 0xA450'6CEBU, 0xBEF9'A3F7U, 0xC671'78F2U};

    [[nodiscard]] constexpr std::uint32_t byteSwap(std::uint32_t v) { return std::byteswap(v); }

    /// One block into the state (FIPS 180-4 6.2.2 steps 1-4; the functions of 4.1.2: Ch 4.2, Maj 4.3, the sigmas
    /// 4.4-4.7).
    constexpr void compress(State&       h,
                            Block const& m) {
        std::array<std::uint32_t, 64> w{};
        for(std::size_t t = 0; t < 16; ++t) { w[t] = m[t]; }
        for(std::size_t t = 16; t < 64; ++t) {
            std::uint32_t const s0
              = std::rotr(w[t - 15], 7) ^ std::rotr(w[t - 15], 18) ^ (w[t - 15] >> 3U);
            std::uint32_t const s1
              = std::rotr(w[t - 2], 17) ^ std::rotr(w[t - 2], 19) ^ (w[t - 2] >> 10U);
            w[t] = s1 + w[t - 7] + s0 + w[t - 16];
        }
        State v = h;
        for(std::size_t t = 0; t < 64; ++t) {
            std::uint32_t const e    = v[4];
            std::uint32_t const a    = v[0];
            std::uint32_t const sum1 = std::rotr(e, 6) ^ std::rotr(e, 11) ^ std::rotr(e, 25);
            std::uint32_t const ch   = (e & v[5]) ^ (~e & v[6]);
            std::uint32_t const t1   = v[7] + sum1 + ch + k[t] + w[t];
            std::uint32_t const sum0 = std::rotr(a, 2) ^ std::rotr(a, 13) ^ std::rotr(a, 22);
            std::uint32_t const maj  = (a & v[1]) ^ (a & v[2]) ^ (v[1] & v[2]);
            std::uint32_t const t2   = sum0 + maj;
            v[7]                     = v[6];
            v[6]                     = v[5];
            v[5]                     = v[4];
            v[4]                     = v[3] + t1;
            v[3]                     = v[2];
            v[2]                     = v[1];
            v[1]                     = v[0];
            v[0]                     = t1 + t2;
        }
        for(std::size_t i = 0; i < 8; ++i) { h[i] += v[i]; }
    }

    /// The digest of a whole message, padded as FIPS 180-4 5.1.1 says (the host's side in the tests).
    [[nodiscard]] inline State digest(std::span<std::uint8_t const> message) {
        std::vector<std::uint8_t> padded(message.begin(), message.end());
        std::uint64_t const       bits = std::uint64_t{message.size()} * 8U;
        padded.push_back(0x80);
        while(padded.size() % 64U != 56U) { padded.push_back(0); }
        for(unsigned i = 0; i < 8; ++i) {
            padded.push_back(static_cast<std::uint8_t>(bits >> (56U - (8U * i))));
        }
        State h = initial;
        for(std::size_t at = 0; at < padded.size(); at += 64U) {
            Block b{};
            for(std::size_t i = 0; i < 16; ++i) {
                std::size_t const p = at + (4U * i);
                b[i] = (std::uint32_t{padded[p]} << 24U) | (std::uint32_t{padded[p + 1U]} << 16U)
                     | (std::uint32_t{padded[p + 2U]} << 8U) | padded[p + 3U];
            }
            compress(h, b);
        }
        return h;
    }

    [[nodiscard]] inline State digest(std::vector<std::uint8_t> const& message) {
        return digest(std::span<std::uint8_t const>{message});
    }

    /// The one padding block behind a message of `bytes` bytes, a multiple of 64 (12.13.1: a 1 bit, zeros, the
    /// 64-bit big-endian bit count), as the 16 little-endian words a debugger writes into target RAM for the DMA to
    /// feed through BSWAP.
    [[nodiscard]] constexpr std::array<std::uint32_t,
                                       16>
    paddingWords(std::uint64_t bytes) {
        std::array<std::uint8_t, 64> b{};
        b[0]                     = 0x80;
        std::uint64_t const bits = bytes * 8U;
        for(unsigned i = 0; i < 8; ++i) {
            b[56U + i] = static_cast<std::uint8_t>(bits >> (56U - (8U * i)));
        }
        std::array<std::uint32_t, 16> w{};
        for(std::size_t i = 0; i < 16; ++i) {
            w[i] = std::uint32_t{b[4U * i]} | (std::uint32_t{b[(4U * i) + 1U]} << 8U)
                 | (std::uint32_t{b[(4U * i) + 2U]} << 16U)
                 | (std::uint32_t{b[(4U * i) + 3U]} << 24U);
        }
        return w;
    }
}   // namespace Sha256

namespace Sniff {
    // SNIFF_CTRL's fields (Table 1287).
    inline constexpr std::uint32_t en     = 1U << 0U;
    inline constexpr std::uint32_t bswap  = 1U << 9U;
    inline constexpr std::uint32_t outRev = 1U << 10U;
    inline constexpr std::uint32_t outInv = 1U << 11U;

    [[nodiscard]] constexpr std::uint32_t calcOf(std::uint32_t ctrl) { return (ctrl >> 5U) & 0xFU; }

    [[nodiscard]] constexpr std::uint32_t dmachOf(std::uint32_t ctrl) {
        return (ctrl >> 1U) & 0xFU;
    }

    [[nodiscard]] constexpr std::uint32_t reverseBits(std::uint32_t v,
                                                      unsigned      bits) {
        std::uint32_t r = 0;
        for(unsigned i = 0; i < bits; ++i) { r |= ((v >> i) & 1U) << (bits - 1U - i); }
        return r;
    }

    /// One observed transfer of `bytes` bytes (1, 2, 4) of `data` (its low bytes) into the result register `state`:
    /// SNIFF_CTRL.BSWAP reverses the bytes first; CALC 0 / 2 shift the data in MSB first, CALC 1 / 3 the data bit
    /// reversed ("with bit reversed data"), both with the IEEE 802.3 polynomial 04C11DB7h for CRC-32 and the CCITT
    /// one 1021h for CRC-16 in the low 16 bits; 14: even parity in bit 0; 15: a 32-bit sum. Other values: unchanged
    /// (reserved).
    [[nodiscard]] constexpr std::uint32_t feed(std::uint32_t state,
                                               std::uint32_t ctrl,
                                               std::uint32_t data,
                                               unsigned      bytes) {
        unsigned const      bits = 8U * bytes;
        std::uint32_t const mask = bits == 32U ? 0xFFFF'FFFFU : ((1U << bits) - 1U);
        data &= mask;
        if((ctrl & bswap) != 0 && bytes > 1U) {
            std::uint32_t swapped = 0;
            for(unsigned i = 0; i < bytes; ++i) {
                swapped |= ((data >> (8U * i)) & 0xFFU) << (8U * (bytes - 1U - i));
            }
            data = swapped;
        }
        std::uint32_t const calc = calcOf(ctrl);
        if(calc == 1U || calc == 3U) { data = reverseBits(data, bits); }
        if(calc <= 1U) {
            for(unsigned i = bits; i-- > 0;) {
                bool const top = (((state >> 31U) ^ (data >> i)) & 1U) != 0;
                state <<= 1U;
                if(top) { state ^= 0x04C1'1DB7U; }
            }
            return state;
        }
        if(calc <= 3U) {
            std::uint32_t crc = state & 0xFFFFU;
            for(unsigned i = bits; i-- > 0;) {
                bool const top = (((crc >> 15U) ^ (data >> i)) & 1U) != 0;
                crc            = (crc << 1U) & 0xFFFFU;
                if(top) { crc ^= 0x1021U; }
            }
            return (state & 0xFFFF'0000U) | crc;
        }
        if(calc == 14U) { return state ^ static_cast<std::uint32_t>(std::popcount(data) & 1); }
        if(calc == 15U) { return state + data; }
        return state;
    }

    /// SNIFF_DATA as the bus reads it: OUT_REV, then OUT_INV ("transformed on-the-fly between the result register and
    /// the bus").
    [[nodiscard]] constexpr std::uint32_t presented(std::uint32_t state,
                                                    std::uint32_t ctrl) {
        if((ctrl & outRev) != 0) { state = reverseBits(state, 32); }
        if((ctrl & outInv) != 0) { state = ~state; }
        return state;
    }
}   // namespace Sniff

}   // namespace SwdSim

#pragma once
// A LAN8650/1 behind an SPI bus, register by register and word by word, and a judge of what its host does with it.
//
// Tc6Harness.hpp is a bus: it takes any write to any address and answers data chunks from a script, so a wrong address,
// a reserved bit or a configuration in the wrong order passes there. This is the chip: the register map with what a
// reset leaves in it and what a write may change, the control and data transactions with their parity, echo and
// protection, the buffers and their credits, the medium (10 Mbit/s and the PLCA beacon), and the reset - the pin's, the
// register's and one the chip makes by itself.
//
// Nothing here is taken from the driver's headers: every number is the documents' own, cited where it stands, so that a
// constant wrong in the driver is wrong against this and not repeated in it. The documents:
//
//   DS    LAN8650/1 data sheet, DS60001734F
//   ER    LAN8650/1 silicon errata, DS80001075
//   AN    AN1760, LAN8650/1 configuration, DS60001760G
//   TC6   OPEN Alliance 10BASE-T1x MAC-PHY Serial Interface, V1.1
//
// Two kinds of answer. What the chip would do with a wrong transaction, it does: a header with bad parity is answered
// with the constant of TC6 7.5.1, a short transaction sets LOFE, a chunk without credit is dropped. What the chip would
// take in silence and the documents forbid is a line in Chip::violations: a reserved address or bit written, a step out
// of order, a step left out when SYNC is set. A test of a driver ends with that list empty.
//
// Not modelled: timing below a microsecond, the 32-byte block, time stamps, sleep, the PHY's diagnostics, frames other
// nodes collide with. The receive buffer's size is not in the data sheet; 48 blocks were counted on the part.

#include "Tc6Harness.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace Lan8650Model {

using Clock = Tc6Test::Clock;
using Bytes = std::vector<std::byte>;

// ---------------------------------------------------------------------------------------------------------------------
// The register map: DS chapter 11, the registers a host needs to run the part. An address that is not in it is reserved
// ("must not be written except as directed by Microchip", DS 11).

// A register's memory map and offset in one number: MMS in bits 31:16.
[[nodiscard]] constexpr std::uint32_t at(unsigned      map,
                                         std::uint16_t address) {
    return (static_cast<std::uint32_t>(map) << 16U) | address;
}

namespace Reg {
    // OPEN Alliance registers, MMS 0 (DS 11.1)
    inline constexpr auto oaId      = at(0, 0x0000);
    inline constexpr auto oaPhyId   = at(0, 0x0001);
    inline constexpr auto oaStdCap  = at(0, 0x0002);
    inline constexpr auto oaReset   = at(0, 0x0003);
    inline constexpr auto oaConfig0 = at(0, 0x0004);
    inline constexpr auto oaStatus0 = at(0, 0x0008);
    inline constexpr auto oaStatus1 = at(0, 0x0009);
    inline constexpr auto oaBufSts  = at(0, 0x000B);
    inline constexpr auto oaImask0  = at(0, 0x000C);
    inline constexpr auto oaImask1  = at(0, 0x000D);
    // The MAC, MMS 1 (DS 11.2)
    inline constexpr auto macNcr   = at(1, 0x0000);
    inline constexpr auto macNcfgr = at(1, 0x0001);
    inline constexpr auto macHrb   = at(1, 0x0020);
    inline constexpr auto macHrt   = at(1, 0x0021);
    inline constexpr auto macSab1  = at(1, 0x0022);   // SAB1, SAT1, SAB2 ... SAT4: eight in a row
    inline constexpr auto macSab2  = at(1, 0x0024);
    inline constexpr auto macSat2  = at(1, 0x0025);
    inline constexpr auto macTi    = at(1, 0x0077);
    inline constexpr auto stats0   = at(1, 0x0208);   // STATS0 ... STATS12
    inline constexpr auto stats8   = at(1, 0x0210);
    inline constexpr auto stats9   = at(1, 0x0211);
    inline constexpr auto stats10  = at(1, 0x0212);
    // The PHY's vendor registers, MMS 4 (DS 11.5)
    inline constexpr auto cdctl0    = at(4, 0x0087);
    inline constexpr auto otpIndex  = at(4, 0x00D8);
    inline constexpr auto otpData   = at(4, 0x00D9);
    inline constexpr auto otpRead   = at(4, 0x00DA);
    inline constexpr auto plcaCtrl0 = at(4, 0xCA01);
    inline constexpr auto plcaCtrl1 = at(4, 0xCA02);
    inline constexpr auto plcaSts   = at(4, 0xCA03);
    inline constexpr auto plcaBurst = at(4, 0xCA05);
    // Miscellaneous, MMS 10 (DS 11.6)
    inline constexpr auto qtxCfg = at(10, 0x0081);
    inline constexpr auto qrxCfg = at(10, 0x0082);
    inline constexpr auto devId  = at(10, 0x0094);
}   // namespace Reg

// OA_STATUS0 (DS 11.1.6)
namespace Status0 {
    inline constexpr std::uint32_t cpde   = 1U << 12U;
    inline constexpr std::uint32_t txfcse = 1U << 11U;
    inline constexpr std::uint32_t resetc = 1U << 6U;
    inline constexpr std::uint32_t hdre   = 1U << 5U;
    inline constexpr std::uint32_t lofe   = 1U << 4U;
    inline constexpr std::uint32_t rxboe  = 1U << 3U;
    inline constexpr std::uint32_t txbue  = 1U << 2U;
    inline constexpr std::uint32_t txboe  = 1U << 1U;
    inline constexpr std::uint32_t txpe   = 1U << 0U;
}   // namespace Status0

// OA_STATUS1 (DS 11.1.7). Of each of the first four: "the host controller must perform a hardware or software reset of
// the device".
namespace Status1 {
    inline constexpr std::uint32_t buser    = 1U << 20U;
    inline constexpr std::uint32_t fsmster  = 1U << 17U;
    inline constexpr std::uint32_t txner    = 1U << 1U;
    inline constexpr std::uint32_t rxner    = 1U << 0U;
    inline constexpr std::uint32_t sev      = 1U << 28U;
    inline constexpr std::uint32_t ttscmc   = 1U << 26U;
    inline constexpr std::uint32_t ttscmb   = 1U << 25U;
    inline constexpr std::uint32_t ttscma   = 1U << 24U;
    inline constexpr std::uint32_t ttscofc  = 1U << 23U;
    inline constexpr std::uint32_t ttscofb  = 1U << 22U;
    inline constexpr std::uint32_t ttscofa  = 1U << 21U;
    inline constexpr std::uint32_t uv18     = 1U << 19U;
    inline constexpr std::uint32_t eccError = 1U << 18U;
}   // namespace Status1

inline constexpr std::uint32_t syncBit          = 1U << 15U;     // OA_CONFIG0.SYNC, DS 11.1.5
inline constexpr std::uint32_t proteBit         = 1U << 5U;      // OA_CONFIG0.PROTE
inline constexpr std::uint32_t transmitEnable   = 1U << 3U;      // MAC_NCR.TXEN, DS 11.2.1
inline constexpr std::uint32_t receiveEnable    = 1U << 2U;      // MAC_NCR.RXEN
inline constexpr std::uint32_t removeFcs        = 1U << 17U;     // MAC_NCFGR.RFCS, DS 11.2.2
inline constexpr std::uint32_t copyAll          = 1U << 4U;      // MAC_NCFGR.CAF
inline constexpr std::uint32_t collisionDetect  = 1U << 15U;     // CDCTL0.CDEN, DS 11.5
inline constexpr std::uint32_t plcaEnable       = 1U << 15U;     // PLCA_CTRL0.EN
inline constexpr std::uint32_t plcaActive       = 1U << 15U;     // PLCA_STS.PST
inline constexpr std::uint32_t headerErrorReply = 0xC0000001U;   // TC6 7.5.1

struct Register {
    std::uint32_t    where{};
    std::string_view name{};
    std::uint32_t    reset{};
    std::uint32_t    writable{};     // the fields a host writes (R/W, W1S, SC)
    std::uint32_t    readOnly{};     // a write changes nothing here
    std::uint32_t    oneClears{};    // W1C
    std::uint32_t    readClears{};   // RC
    bool             directed{
      false};   // reserved, written "as directed by Microchip": the value AN gives and no other
    // What is in none of the four masks is reserved but writable: it keeps its default (DS 11.2: "Reserved fields must
    // be written with their default value"; AN "Enabling PLCA": no accidental modification of reserved fields).
};

inline constexpr std::uint32_t all32 = 0xFFFFFFFFU;
inline constexpr std::uint32_t high16
  = 0xFFFF0000U;   // a 16-bit register in its 32-bit word (DS Table 11-1)

inline constexpr std::array registers{
  Register{Reg::oaId, "OA_ID", 0x00000011, 0, all32, 0, 0}, // DS 11.1.1
  Register{Reg::oaPhyId, "OA_PHYID", 0x0007C1B3, 0, all32, 0, 0}, // DS 11.1.2
  Register{Reg::oaStdCap, "OA_STDCAP", 0x000005E5, 0, all32, 0, 0}, // DS 11.1.3
  Register{Reg::oaReset, "OA_RESET", 0, 0x1, 0xFFFFFFFE, 0, 0}, // DS 11.1.4
  Register{Reg::oaConfig0, "OA_CONFIG0", 0x00000006, 0xFFE7, 0xFFFF0018, 0, 0}, // DS 11.1.5
  Register{Reg::oaStatus0, "OA_STATUS0", 0, 0, 0xFFFFE080, 0x1F7F, 0}, // DS 11.1.6
  Register{Reg::oaStatus1, "OA_STATUS1", 0, 0, 0xF801FFFC, 0x07FE0003, 0}, // DS 11.1.7
  Register{Reg::oaBufSts, "OA_BUFSTS", 0x00003000, 0, all32, 0, 0}, // DS 11.1.8
  Register{Reg::oaImask0, "OA_IMASK0", 0x00003FBF, 0x1FBF, 0xFFFFE040, 0, 0}, // DS 11.1.9
  // Bits 29 and 27 are writable, one after a reset, and have no name: reserved
  Register{Reg::oaImask1, "OA_IMASK1", 0x3FFE0003, 0x17FE0003, 0xC001FFFC, 0, 0}, // DS 11.1.10
  Register{Reg::macNcr, "MAC_NCR", 0, 0x0000000E, 0, 0, 0}, // DS 11.2.1
  Register{Reg::macNcfgr, "MAC_NCFGR", 0x00080000, 0x260301F4, 0, 0, 0}, // DS 11.2.2
  Register{Reg::macHrb, "MAC_HRB", 0, all32, 0, 0, 0},
  Register{Reg::macHrt, "MAC_HRT", 0, all32, 0, 0, 0},
  // Specific Address 1 to 4 (DS 11.2.5 ...): the bottom half, then the top half with its filter fields
  Register{Reg::macSab1, "MAC_SAB1", 0, all32, 0, 0, 0},
  Register{Reg::macSab1 + 1, "MAC_SAT1", 0, 0x0001FFFF, 0, 0, 0},
  Register{Reg::macSab2, "MAC_SAB2", 0, all32, 0, 0, 0},
  Register{Reg::macSat2, "MAC_SAT2", 0, 0x3F01FFFF, 0, 0, 0},
  Register{Reg::macSab2 + 2, "MAC_SAB3", 0, all32, 0, 0, 0},
  Register{Reg::macSat2 + 2, "MAC_SAT3", 0, 0x3F01FFFF, 0, 0, 0},
  Register{Reg::macSab2 + 4, "MAC_SAB4", 0, all32, 0, 0, 0},
  Register{Reg::macSat2 + 4, "MAC_SAT4", 0, 0x3F01FFFF, 0, 0, 0},
  Register{Reg::macTi, "MAC_TI", 0, 0x000000FF, 0xFF000000, 0, 0}, // CNS, whole nanoseconds
  // STATS8 TXAIE, STATS9 TXAEE/TXFUR/TXBUR, STATS10 XCOL: cleared by reading (DS 11.2.34 to 11.2.36)
  Register{Reg::stats8, "STATS8", 0, 0, all32, 0, all32},
  Register{Reg::stats9, "STATS9", 0, 0, all32, 0, all32},
  Register{Reg::stats10, "STATS10", 0, 0, all32, 0, all32},
  Register{at(4, 0x0018), "STS1", 0, 0, all32, 0, 0xFFFF}, // DS 11.5.2
  Register{at(4, 0x0019), "STS2", 0, 0, all32, 0, 0x0760}, // DS 11.5.3
  Register{at(4, 0x001C), "IMSK1", 0xFFFF, 0xFFFF, high16, 0, 0}, // DS 11.5.5
  Register{at(4, 0x001D), "IMSK2", 0xF1FF, 0x0760, high16, 0, 0}, // DS 11.5.6
  Register{at(4, 0x0040), "TXMCTL", 0, 0x0006, 0xFFFFFF80, 0, 0}, // MACTXTSE, TXME
  Register{at(4, 0x0043), "TXMMSKH", 0, 0x00FF, 0xFFFFFF00, 0, 0},
  Register{at(4, 0x0044), "TXMMSKL", 0, 0xFFFF, high16, 0, 0},
  Register{at(4, 0x0045), "TXMLOC", 0x001E, 0x003F, high16, 0, 0},
  Register{at(4, 0x0050), "RXMCTL", 0, 0x0002, 0xFFFFFE40, 0, 0}, // RXME
  Register{at(4, 0x0053), "RXMMSKH", 0, 0x00FF, 0xFFFFFF00, 0, 0},
  Register{at(4, 0x0054), "RXMMSKL", 0, 0xFFFF, high16, 0, 0},
  Register{at(4, 0x0055), "RXMLOC", 0x001E, 0x003F, high16, 0, 0},
  Register{at(4, 0x0081), "SLPCTL1", 0, 0x00A7, 0xFFFFFF10, 0, 0},
  Register{Reg::cdctl0, "CDCTL0", 0x8083, 0x8000, 0xFFFF0E00, 0, 0},
  Register{at(4, 0xCA00), "MIDVER", 0x0A10, 0, all32, 0, 0},
  Register{Reg::plcaCtrl0, "PLCA_CTRL0", 0, 0xC000, 0xFFFF3FFF, 0, 0},
  Register{Reg::plcaCtrl1, "PLCA_CTRL1", 0x08FF, 0xFFFF, high16, 0, 0},
  Register{Reg::plcaSts, "PLCA_STS", 0, 0, all32, 0, 0},
  Register{at(4, 0xCA04), "PLCA_TOTMR", 0x0020, 0x00FF, 0xFFFFFF00, 0, 0},
  Register{Reg::plcaBurst, "PLCA_BURST", 0x0080, 0xFFFF, high16, 0, 0},
  Register{Reg::qtxCfg, "QTXCFG", 0x58100000, 0xC0780000, 0x0007FFFF, 0, 0}, // DS 11.6.1
  Register{Reg::qrxCfg, "QRXCFG", 0x18100030, 0x00700000, 0x000FE003, 0, 0}, // DS 11.6.2
  Register{Reg::devId, "DEVID", 0x00086512, 0, all32, 0, 0}, // LAN8651 B1 (ER, DS 11.6)
  // The window AN1760's indirect_read() goes through, and the registers its tables write. Not in the data sheet; what a
  // reset leaves in them is in neither document. The five AN computes from the part's OTP are as read on one part
  // behind a reset (its offsets: -3 and -1); another part may start elsewhere. AN computes them without reading them
  // first: a host that keeps more of what it reads than cfgparam1's 0x3 writes a wrong value.
  Register{Reg::otpIndex, "0x00D8 (AN indirect address)", 0, 0x000F, high16, 0, 0},
  Register{Reg::otpData, "0x00D9 (AN indirect data)", 0, 0, all32, 0, 0},
  Register{Reg::otpRead, "0x00DA (AN indirect control)", 0, 0x0002, high16, 0, 0},
  Register{at(4, 0x0084), "0x0084 (AN cfgparam1)", 0x18B3, 0, high16, 0, 0, true},
  Register{at(4, 0x008A), "0x008A (AN cfgparam2)", 0xCC00, 0, high16, 0, 0, true},
  Register{at(4, 0x00AD), "0x00AD (AN cfgparam3)", 0x0B11, 0, high16, 0, 0, true},
  Register{at(4, 0x00AE), "0x00AE (AN cfgparam4)", 0x1117, 0, high16, 0, 0, true},
  Register{at(4, 0x00AF), "0x00AF (AN cfgparam5)", 0x1C22, 0, high16, 0, 0, true},
  Register{at(4, 0x0091), "0x0091 (AN Table 1)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B0), "0x00B0 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B1), "0x00B1 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B2), "0x00B2 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B3), "0x00B3 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B4), "0x00B4 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B5), "0x00B5 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B6), "0x00B6 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B7), "0x00B7 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B8), "0x00B8 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00B9), "0x00B9 (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00BA), "0x00BA (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00BB), "0x00BB (AN Table 2)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00D0), "0x00D0 (AN Table 1)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00E0), "0x00E0 (AN Table 1)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00E9), "0x00E9 (AN Table 1)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00F4), "0x00F4 (AN Table 1)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00F5), "0x00F5 (AN Table 1)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00F8), "0x00F8 (AN Table 1)", 0, 0, high16, 0, 0, true},
  Register{at(4, 0x00F9), "0x00F9 (AN Table 1)", 0, 0, high16, 0, 0, true},
};

struct Write {
    std::uint32_t where{};
    std::uint32_t value{};
};

// AN Tables 1 and 2: "must be configured with the given values and in the order listed". The five values computed from
// the part's OTP are in Chip::trim(). AN puts 0x0084 and 0x008A behind 0x00E0 and 0x00AD to 0x00AF before 0x00B0;
// Microchip's own driver, whose order runs on the part, writes all five after the tables. So the constants are held to
// AN's order here, the computed ones to AN's order among themselves, and to "from this part's OTP, before SYNC".
inline constexpr std::array constantConfiguration{
  Write{at(4, 0x00D0), 0x3F31},
  Write{at(4, 0x00E0), 0xC000},
  Write{at(4, 0x00E9), 0x9E50},
  Write{at(4, 0x00F5), 0x1CF8},
  Write{at(4, 0x00F4), 0xC020},
  Write{at(4, 0x00F8), 0xB900},
  Write{at(4, 0x00F9), 0x4E53},
  Write{at(4, 0x0081), 0x0080},
  Write{at(4, 0x0091), 0x9660},
  Write{Reg::macTi, 0x0028},
  Write{at(4, 0x0043), 0x00FF},
  Write{at(4, 0x0044), 0xFFFF},
  Write{at(4, 0x0045), 0x0000},
  Write{at(4, 0x0053), 0x00FF},
  Write{at(4, 0x0054), 0xFFFF},
  Write{at(4, 0x0055), 0x0000},
  Write{at(4, 0x0040), 0x0002},
  Write{at(4, 0x0050), 0x0002},
  Write{at(4, 0x00B0), 0x0103},
  Write{at(4, 0x00B1), 0x0910},
  Write{at(4, 0x00B2), 0x1D26},
  Write{at(4, 0x00B3), 0x002A},
  Write{at(4, 0x00B4), 0x0103},
  Write{at(4, 0x00B5), 0x070D},
  Write{at(4, 0x00B6), 0x1720},
  Write{at(4, 0x00B7), 0x0027},
  Write{at(4, 0x00B8), 0x0509},
  Write{at(4, 0x00B9), 0x0E13},
  Write{at(4, 0x00BA), 0x1C25},
  Write{at(4, 0x00BB), 0x002B},
};

// In AN's order: cfgparam1 and 2 in Table 1, 3 to 5 in Table 2.
inline constexpr std::array trimRegisters{at(4, 0x0084),
                                          at(4, 0x008A),
                                          at(4, 0x00AD),
                                          at(4, 0x00AE),
                                          at(4, 0x00AF)};

// ---------------------------------------------------------------------------------------------------------------------
// Words on the bus

[[nodiscard]] constexpr bool oddParity(std::uint32_t word) { return std::popcount(word) % 2 == 1; }

// Bit 0 completes the word to odd parity (TC6 8.5.2).
[[nodiscard]] constexpr std::uint32_t sealed(std::uint32_t word) {
    return oddParity(word & ~1U) ? (word & ~1U) : (word | 1U);
}

[[nodiscard]] inline std::uint32_t wordAt(std::span<std::byte const> bytes,
                                          std::size_t                offset) {
    std::uint32_t value = 0;
    for(std::size_t i = 0; i < 4 && offset + i < bytes.size(); ++i) {
        value |= std::to_integer<std::uint32_t>(bytes[offset + i]) << (24U - (8U * i));
    }
    return value;
}

inline void putWord(std::span<std::byte> into,
                    std::size_t          offset,
                    std::uint32_t        value) {
    for(std::size_t i = 0; i < 4 && offset + i < into.size(); ++i) {
        into[offset + i] = static_cast<std::byte>((value >> (24U - (8U * i))) & 0xFFU);
    }
}

// A control command header (DS Table 5-4) and a transmit data header (DS Table 5-2), for a test that is its own host.
[[nodiscard]] constexpr std::uint32_t controlHeader(bool          write,
                                                    std::uint32_t where,
                                                    unsigned      registersMinusOne = 0) {
    return sealed((write ? 1U << 29U : 0U) | ((where >> 16U) << 24U) | ((where & 0xFFFFU) << 8U)
                  | (registersMinusOne << 1U));
}

[[nodiscard]] inline std::string hex(std::uint32_t value) {
    std::array<char, 12> text{};
    std::snprintf(text.data(), text.size(), "0x%04X", static_cast<unsigned>(value));
    return text.data();
}

// ---------------------------------------------------------------------------------------------------------------------
// The chip

class Chip {
public:
    static constexpr std::size_t blockBytes
      = 64;   // DS 5.2: the block payload a reset leaves (BPS 6)
    static constexpr std::size_t chunkBytes = blockBytes + 4;
    // OA_BUFSTS.TXC after a reset is 0x30 (DS 11.1.8). The receive side is not in the data sheet: counted on the part.
    static constexpr std::size_t transmitBlocks = 48;
    static constexpr std::size_t receiveBlocks  = 48;

    std::vector<std::string> violations{};
    std::vector<Bytes>       sent{};      // frames the medium took, complete
    std::vector<Write>       written{};   // every register write since the last reset, in order

    int resets{0};
    int statusReads{0};    // reads of OA_STATUS0
    int status1Reads{0};   // and of OA_STATUS1

    std::size_t transactions{0};   // with the chip selected and out of reset
    int         dataTransactions{0};
    int         headerErrors{0};
    int         unsynchronisedData{0};   // data transactions answered with SYNC clear

    // What the part's OTP holds (AN "Calculation of configuration parameters"): two signed 5-bit offsets, the bits
    // above them not part of the value. Index 5, the part's own check, is Microchip's driver's; AN does not name it.
    std::array<std::uint8_t, 16> otp{0x00, 0x00, 0x00, 0x00, 0xA3, 0x4F, 0x00, 0x00, 0xBE};

    // The next transaction as noise leaves it: one octet of MOSI or MISO changed, or CS_N high after `cutNextAt`
    // octets (TC6 7.5.2). The next one long enough to have that octet; until then it stays armed.
    struct Flip {
        std::size_t                  octet{};
        std::uint8_t                 mask{};
        std::optional<std::uint32_t> onlyWriteTo{};   // a control write of this register, or
        std::optional<std::uint32_t> onlyReadOf{};    // a read of this one; else any transaction
        std::size_t                  skip{0};   // of those it is for, how many pass as they are
    };

    std::optional<Flip>        flipMosi{};
    std::optional<Flip>        flipMiso{};
    std::optional<std::size_t> cutNextAt{};

    // OA_STATUS1 bits the chip sets by itself: once, with the transaction that brings `transactions` to this count, or
    // - a part that is broken - with every transaction, whatever cleared them.
    struct Upset {
        std::size_t   transaction{};
        std::uint32_t status1{};
    };

    std::optional<Upset> upsetAt{};
    std::uint32_t        defect{0};

    // A medium busier than the host's looks at the chip: this frame arrives before every transaction.
    std::optional<Bytes> flood{};

    // Whether the footers of a chip whose receive side has halted (RXNER) go on counting the blocks it holds is not in
    // the data sheet.
    bool haltedReceiveCounts{true};

    Chip() { loadResetValues(); }

    // --- pins --------------------------------------------------------------------------------------------------------

    void resetPin(bool high) {
        if(!high) {
            heldSince_ = Clock::current;
            held_      = true;
            return;
        }
        if(!held_) { return; }
        held_ = false;
        // DS Table 9-8: RESET_N low for at least 5 us.
        if(Clock::current - heldSince_ < std::chrono::microseconds{5}) {
            violation("RESET_N held low for less than 5 us (DS 9.6.3)");
        }
        reset();
    }

    void select() {
        selected_ = true;
        clocked_  = false;
    }

    void deselect() {
        selected_   = false;
        startsLeft_ = 1;
        if(softReset_) { reset(); }   // DS 11.1.4: the reset begins when CS_N is deasserted
    }

    // A reset, whichever asked for it - and one nobody asked for (TC6 7.6: "a reset or any other detectable event").
    void reset() {
        ++resets;
        loadResetValues();
        written.clear();
        onWire_.clear();
        received_.clear();
        building_.clear();
        transmit_             = Transmit::waiting;
        transmitFree_         = transmitBlocks;
        buildingBlocks_       = 0;
        receiveFree_          = receiveBlocks;
        receiveOffset_        = 0;
        receiveBroken_        = false;
        softReset_            = false;
        halted_               = false;
        receiveHalted_        = false;
        otpSeen_              = 0;
        addressActive_        = {};
        value(Reg::oaStatus0) = Status0::resetc;   // DS 4.1.2: RESETC set, SYNC clear
    }

    // --- the medium -------------------------------------------------------------------------------------------------

    // A beacon on the segment from another node, the coordinator.
    void beacon(bool present) { beacon_ = present; }

    // DS 7.2.4: a coordinator sends its own beacon; a follower is active while it hears one.
    [[nodiscard]] bool plcaIsActive() const {
        if((peek(Reg::plcaCtrl0) & plcaEnable) == 0) { return false; }
        auto const id = peek(Reg::plcaCtrl1) & 0xFFU;
        return id == 0 || (id != 0xFFU && beacon_);
    }

    // A frame from the medium, without its check sequence.
    void fromMedium(Bytes const& frame) {
        settle();
        if((peek(Reg::oaConfig0) & syncBit) == 0) { return; }   // DS 6.5.1.5: ignored
        if((peek(Reg::macNcr) & receiveEnable) == 0) { return; }
        if(!accepted(frame)) { return; }
        Bytes delivered = frame;
        if((peek(Reg::macNcfgr) & removeFcs) == 0) {
            delivered.resize(frame.size() + 4, std::byte{0xFC});
        }
        auto const blocks = blocksOf(delivered.size());
        if(blocks > receiveFree_) {   // TC6 7.3.8.4
            raise(Status0::rxboe);
            return;
        }
        receiveFree_ -= blocks;
        received_.push_back(std::move(delivered));
    }

    // ER s4: after excessive collisions transmission may halt. ER ties it to blocks that hold one frame's end and the
    // next one's start (take() refuses those) and says no more; that TXAIE counts, that no credit comes back and that
    // only a new initialisation ends it was seen on the part, not read in a document.
    void haltTransmit() {
        stopTransmitting();
        value(Reg::stats8) += 1;
        transmitFree_ = 0;
    }

    void excessiveCollision() { value(Reg::stats10) += 1; }

    // Everything the medium has taken by now.
    void settle() {
        while(!onWire_.empty() && onWire_.front().end <= Clock::current) {
            transmitFree_ += onWire_.front().blocks;
            sent.push_back(std::move(onWire_.front().bytes));
            onWire_.pop_front();
        }
    }

    // --- registers, as the test sees them (no side effect) ---------------------------------------------------------

    [[nodiscard]] std::uint32_t peek(std::uint32_t where) const {
        auto const found = values_.find(where);
        return found == values_.end() ? 0U : found->second;
    }

    void raise(std::uint32_t status0) { value(Reg::oaStatus0) |= status0; }

    // DS 4.6.2: with TXNER or RXNER "the transfer of Ethernet frames through the device is halted", and the host "must
    // then perform a hardware or software reset": clearing the bit starts nothing again. What a chip still does with
    // BUSER or FSMSTER set is not written; this one goes on, so that nothing but the bit says it.
    void raiseStatus1(std::uint32_t status1) {
        value(Reg::oaStatus1) |= status1;
        if((status1 & Status1::txner) != 0) { stopTransmitting(); }
        if((status1 & Status1::rxner) != 0) { receiveHalted_ = true; }
    }

    // DS 5.2.2 EXST: any status bit set and not masked.
    [[nodiscard]] bool extendedStatus() const {
        return (peek(Reg::oaStatus0) & ~peek(Reg::oaImask0)) != 0
            || (peek(Reg::oaStatus1) & ~peek(Reg::oaImask1)) != 0;
    }

    [[nodiscard]] std::size_t transmitFree() const { return transmitFree_; }

    [[nodiscard]] std::size_t receiveWaiting() const { return received_.size(); }

    // Whether Specific Address `index` (1 to 4) takes part in the filter: written bottom first, then top (DS 6.5.1.2).
    [[nodiscard]] bool addressActive(std::size_t index) const { return addressActive_[index - 1]; }

    void violation(std::string text) { violations.push_back(std::move(text)); }

    // --- one CS_N assertion -----------------------------------------------------------------------------------------

    void transaction(std::span<std::byte const> mosi,
                     std::span<std::byte>       miso) {
        std::ranges::fill(miso, std::byte{0});
        settle();
        if(held_) { return; }   // in reset: SDO is not driven
        if(!selected_) {
            violation("clocked with CS_N high");
            return;
        }
        // Every request of the driver is a transaction of its own.
        if(clocked_) {
            violation("clocked again with CS_N low since the last transaction (DS 5.1)");
        }
        clocked_ = true;
        ++transactions;
        if(flood) { fromMedium(*flood); }
        if(upsetAt && transactions >= upsetAt->transaction) {
            raiseStatus1(upsetAt->status1);
            upsetAt.reset();
        }
        if(defect != 0) { raiseStatus1(defect); }
        Bytes      seen{mosi.begin(), mosi.end()};
        auto const command = wordAt(mosi, 0);
        if(auto const hit = struck(flipMosi, seen.size(), command)) {
            seen[hit->octet] ^= std::byte{hit->mask};
        }
        if(cutNextAt && *cutNextAt < seen.size()) {
            seen.resize(*cutNextAt);
            cutNextAt.reset();
        }
        if(seen.size() >= 4 && !oddParity(wordAt(seen, 0))) {
            headerError(miso, 0);
        } else if(seen.size() < 4) {
            lossOfFraming();
        } else if((wordAt(seen, 0) >> 31U) != 0) {
            data(seen, miso);
        } else {
            control(seen, miso);
        }
        if(auto const hit = struck(flipMiso, miso.size(), command)) {
            miso[hit->octet] ^= std::byte{hit->mask};
        }
    }

private:
    // `flip`, taken, if it is armed and meets the transaction of `octets` octets that `header` begins. TC6 7.4.1: DNC
    // clear, WNR set for a write, MMS and ADDR in bits 27:8.
    [[nodiscard]] static std::optional<Flip> struck(std::optional<Flip>& flip,
                                                    std::size_t          octets,
                                                    std::uint32_t        header) {
        if(!flip || flip->octet >= octets) { return {}; }
        auto const where = (header >> 8U) & 0xFFFFFU;
        if(flip->onlyWriteTo && ((header >> 29U) != 1U || where != *flip->onlyWriteTo)) {
            return {};
        }
        if(flip->onlyReadOf && ((header >> 29U) != 0U || where != *flip->onlyReadOf)) { return {}; }
        if(flip->skip == 0) { return std::exchange(flip, std::nullopt); }
        --flip->skip;
        return {};
    }

    struct OnWire {
        Bytes             bytes{};
        std::size_t       blocks{};
        Clock::time_point end{};
    };

    enum class Transmit : std::uint8_t {
        waiting,   // for a chunk with SV
        inFrame,
        discarding,   // after an error, until the next SV (TC6 7.5.1)
    };

    std::map<std::uint32_t, std::uint32_t> values_{};
    std::deque<OnWire>                     onWire_{};
    std::deque<Bytes>                      received_{};
    Bytes                                  building_{};
    Transmit                               transmit_{Transmit::waiting};
    std::size_t                            transmitFree_{transmitBlocks};
    std::size_t                            buildingBlocks_{0};
    std::size_t                            receiveFree_{receiveBlocks};
    std::size_t                            receiveOffset_{0};
    int                 startsLeft_{1};   // CSARFE: one frame start per CS_N assertion
    bool                receiveBroken_{false};
    bool                softReset_{false};
    bool                selected_{false};
    bool                clocked_{false};   // since CS_N went low
    bool                held_{false};
    bool                beacon_{false};
    bool                halted_{false};
    bool                receiveHalted_{false};
    std::uint32_t       otpSeen_{0};   // bit n: index n was read since the reset
    Clock::time_point   heldSince_{};
    std::array<bool, 4> addressActive_{};

    static constexpr std::size_t blocksOf(std::size_t bytes) {
        return (bytes + blockBytes - 1) / blockBytes;
    }

    std::uint32_t& value(std::uint32_t where) { return values_[where]; }

    // No frame leaves any more, no credit comes back.
    void stopTransmitting() {
        settle();
        halted_ = true;
        for(auto& frame : onWire_) { frame.end = Clock::time_point::max(); }
    }

    void loadResetValues() {
        values_.clear();
        for(auto const& entry : registers) { values_[entry.where] = entry.reset; }
    }

    [[nodiscard]] static Register const* find(std::uint32_t where) {
        auto const found = std::ranges::find(registers, where, &Register::where);
        return found == registers.end() ? nullptr : &*found;
    }

    [[nodiscard]] static std::string named(std::uint32_t where) {
        auto const* entry = find(where);
        return "MMS" + std::to_string(where >> 16U) + " " + hex(where & 0xFFFFU)
             + (entry != nullptr ? " " + std::string{entry->name} : std::string{});
    }

    // --- errors of a transaction ---------------------------------------------------------------------------------

    // TC6 7.5.1: from the second word on the constant, everything on MOSI ignored until CS_N is high; the frame coming
    // in is dropped, the frame going out ended, which the next transaction's first footer says (DV, EV, FD).
    void headerError(std::span<std::byte> miso,
                     std::size_t          from) {
        ++headerErrors;
        raise(Status0::hdre);
        for(std::size_t offset = from + 4; offset < miso.size(); offset += 4) {
            putWord(miso, offset, headerErrorReply);
        }
        dropTransmit(Transmit::discarding);
        if(endReceive()) { receiveBroken_ = true; }
    }

    // TC6 7.5.2: the frame coming in is dropped, the one going out too.
    void lossOfFraming() {
        raise(Status0::lofe);
        dropTransmit(Transmit::discarding);
        (void)endReceive();
    }

    void dropTransmit(Transmit next) {
        transmitFree_ += buildingBlocks_;
        buildingBlocks_ = 0;
        building_.clear();
        if(transmit_ == Transmit::inFrame) { transmit_ = next; }
    }

    // The frame partly given to the host, if there is one, is gone.
    bool endReceive() {
        if(receiveOffset_ == 0) { return false; }
        receiveFree_ += blocksOf(received_.front().size());
        received_.pop_front();
        receiveOffset_ = 0;
        return true;
    }

    // --- control transactions, DS 5.3, TC6 7.4 ---------------------------------------------------------------------

    void control(std::span<std::byte const> mosi,
                 std::span<std::byte>       miso) {
        std::size_t offset = 0;
        while(offset < mosi.size()) {
            auto const header = wordAt(mosi, offset);
            if(offset + 4 > mosi.size()) {
                lossOfFraming();
                return;
            }
            if(!oddParity(header)) {
                headerError(miso, offset);
                return;
            }
            if((header >> 31U) != 0) {
                violation("a data chunk under a control transaction's CS_N (DS 5.1)");
                return;
            }
            // TC6 7.4 allows several, this part's data sheet does not.
            if(offset != 0) { violation("a second control command under one CS_N (DS 5.1)"); }
            if((header & (1U << 30U)) != 0) { violation("HDRB set by the host (TC6 7.4.1)"); }
            bool const          writes     = (header & (1U << 29U)) != 0;
            bool const          same       = (header & (1U << 28U)) != 0;   // AID
            bool const          protection = (peek(Reg::oaConfig0) & proteBit) != 0;
            std::size_t const   count      = ((header >> 1U) & 0x7FU) + 1;
            std::size_t const   dataWords  = protection ? 2 * count : count;
            std::uint32_t const first
              = at((header >> 24U) & 0xFU, static_cast<std::uint16_t>(header >> 8U));
            // The header, its echo a word behind, the data (each word's complement behind it when protected).
            putWord(miso, offset + 4, header);
            bool cut = false;
            for(std::size_t i = 0; i < count && !cut; ++i) {
                std::uint32_t const where  = same ? first : first + static_cast<std::uint32_t>(i);
                std::size_t const   stride = protection ? 8 : 4;
                std::size_t const   inAt   = offset + 4 + (i * stride);
                std::size_t const   outAt  = inAt + 4;
                cut                        = (writes ? inAt : outAt) + stride > mosi.size();
                if(cut) { break; }
                std::uint32_t word = 0;
                if(writes) {
                    word = wordAt(mosi, inAt);
                    if(protection && (word ^ wordAt(mosi, inAt + 4)) != all32) {
                        raise(Status0::cpde);   // TC6 7.4.4: not written
                    } else {
                        write(where, word);
                    }
                } else {
                    word = read(where);
                }
                putWord(miso, outAt, word);
                if(protection) { putWord(miso, outAt + 4, ~word); }
            }
            offset += 8 + (4 * dataWords);
            if(cut || offset > mosi.size()) {
                lossOfFraming();
                return;
            }
        }
    }

    [[nodiscard]] std::uint32_t read(std::uint32_t where) {
        auto const* entry = find(where);
        if(entry == nullptr) {   // TC6 7.4.3: reads as zero
            violation("read of " + named(where) + ", a reserved address");
            return 0;
        }
        if(where == Reg::oaStatus0) { ++statusReads; }
        if(where == Reg::oaStatus1) { ++status1Reads; }
        if(where == Reg::oaBufSts) {
            return (static_cast<std::uint32_t>(transmitFree_) << 8U)
                 | static_cast<std::uint32_t>(waitingBlocks());
        }
        if(where == Reg::plcaSts) { return plcaIsActive() ? plcaActive : 0U; }
        auto const now = peek(where);
        value(where) &= ~entry->readClears;
        // Bits 31:28 of these two have no reset value in the data sheet ("-", DS 11.1.5, 11.6.6): a host that takes
        // them for zero is wrong on a part where they are not.
        if(where == Reg::oaConfig0 || where == Reg::devId) { return now | 0xF0000000U; }
        return now;
    }

    void write(std::uint32_t where,
               std::uint32_t written32) {
        auto const* entry = find(where);
        auto const  what  = named(where) + " = " + hex(written32);
        if(entry == nullptr) {
            violation("write to " + what + ", a reserved address (DS 11)");
            return;
        }
        auto const before = peek(where);
        judge(*entry, what, before, written32);
        written.push_back({where, written32});

        auto const changeable = entry->directed ? 0xFFFFU : ~(entry->readOnly | entry->oneClears);
        auto       after      = (before & ~changeable) | (written32 & changeable);
        after &= ~(written32 & entry->oneClears);
        // W1S: only a reset clears SYNC (DS 11.1.5).
        if(where == Reg::oaConfig0) { after |= before & syncBit; }
        value(where) = after;
        act(where, written32);
    }

    // What the documents forbid and the chip would not say.
    void judge(Register const&    entry,
               std::string const& what,
               std::uint32_t      before,
               std::uint32_t      word) {
        auto const known = entry.writable | entry.readOnly | entry.oneClears;
        if((entry.writable | entry.oneClears) == 0 && !entry.directed) {
            violation("write to " + what + ", a read-only register");
            return;
        }
        if((word & entry.readOnly & ~before) != 0) {
            violation("write of " + what + " sets a read-only bit");
        }
        if(!entry.directed && (word & ~known) != (entry.reset & ~known)) {
            violation("write of " + what + " changes a reserved bit from its default "
                      + hex(entry.reset));
        }
        if(entry.directed) {
            auto const wanted = directedValue(entry.where);
            if(!wanted) {
                violation("write of " + what + " before the part's OTP was read (AN)");
            } else if(word != *wanted) {
                violation("write of " + what + ", not the " + hex(*wanted) + " of AN1760");
            }
        }
        judgeOrder(entry.where, what, before, word);
    }

    void judgeOrder(std::uint32_t      where,
                    std::string const& what,
                    std::uint32_t      before,
                    std::uint32_t      word) {
        bool const synchronised = (peek(Reg::oaConfig0) & syncBit) != 0;
        // DS 4.1.2, Figure 4-1: the host reads OA_STATUS0, clears RESETC, then configures.
        if((peek(Reg::oaStatus0) & Status0::resetc) != 0 && where != Reg::oaStatus0
           && where != Reg::oaReset)
        {
            violation("write of " + what + " with RESETC not cleared (DS 4.1.2)");
        }
        // DS 6.5.1.1: the MAC is configured with its transmitter and receiver off.
        if((where == Reg::macNcfgr || where == Reg::macTi)
           && (peek(Reg::macNcr) & (transmitEnable | receiveEnable)) != 0)
        {
            violation("write of " + what + " with the MAC enabled (DS 6.5.1.1)");
        }
        if(where == Reg::macNcr && (word & (transmitEnable | receiveEnable)) != 0
           && std::ranges::find(written, Reg::macNcfgr, &Write::where) == written.end())
        {
            violation("write of " + what + " before MAC_NCFGR (DS 6.5.1.1)");
        }
        if(where == Reg::plcaCtrl0 && (word & plcaEnable) != 0) { judgePlca(what); }
        if(where != Reg::oaConfig0) { return; }
        auto const size = word & 0x7U;
        if(size != 5 && size != 6) {
            violation("write of " + what + ": no such block size (DS 11.1.5 BPS)");
        }
        if(((word >> 12U) & 0x3U) == 3) {
            violation("write of " + what + ": RFA 3 is not defined (DS 11.1.5)");
        }
        if(synchronised && size != (before & 0x7U)) {
            violation("write of " + what + " changes BPS with SYNC set (DS 11.1.5)");
        }
        // DS 11.6.1, 11.6.2: BUFSZ (22:20, 1 for 64 octets) "must match" BPS.
        std::uint32_t const buffers = size == 6 ? 1U : 0U;
        if(((peek(Reg::qtxCfg) >> 20U) & 0x7U) != buffers
           || ((peek(Reg::qrxCfg) >> 20U) & 0x7U) != buffers)
        {
            violation("write of " + what + ": BPS does not match QTXCFG/QRXCFG.BUFSZ (DS 11.6.1)");
        }
        if(!synchronised && (word & syncBit) != 0) { judgeConfiguration(); }
    }

    // DS 7.2, AN Table 3: count and identifier first, then EN.
    void judgePlca(std::string const& what) {
        auto const control = peek(Reg::plcaCtrl1);
        auto const id      = control & 0xFFU;
        auto const count   = (control >> 8U) & 0xFFU;
        if(std::ranges::find(written, Reg::plcaCtrl1, &Write::where) == written.end()
           || id == 0xFFU)
        {
            violation("write of " + what + " before PLCA_CTRL1 names this node (AN Table 3)");
        } else if(count == 0 ? id == 0 : id >= count) {
            violation("write of " + what + ": PLCA node " + std::to_string(id) + " of "
                      + std::to_string(count) + " has no transmit opportunity (DS 7.2)");
        }
    }

    // SYNC says "the device has been configured" (DS 11.1.5): what is missing or out of order now stays so.
    void judgeConfiguration() {
        std::size_t last = 0;
        for(auto const& [where, wanted] : constantConfiguration) {
            auto const found = std::ranges::find(written, where, &Write::where);
            if(found == written.end()) {
                violation("SYNC set without " + named(where) + " = " + hex(wanted)
                          + " (AN Tables 1, 2)");
                continue;
            }
            auto const position = static_cast<std::size_t>(found - written.begin());
            if(position < last) {
                violation(named(where) + " out of the order of AN Tables 1 and 2");
            }
            last = std::max(last, position);
            if(peek(where) != wanted) {
                violation("SYNC set with " + named(where) + " = " + hex(peek(where)) + ", not the "
                          + hex(wanted) + " of AN Tables 1, 2");
            }
        }
        last = 0;
        for(auto const where : trimRegisters) {
            auto const found = std::ranges::find(written, where, &Write::where);
            if(found == written.end()) {
                violation("SYNC set without " + named(where) + " (AN)");
                continue;
            }
            auto const position = static_cast<std::size_t>(found - written.begin());
            if(position < last) {
                violation(named(where) + " out of the order of AN Tables 1 and 2");
            }
            last = std::max(last, position);
        }
        // DS 8.5: without PLCA the node detects collisions.
        if((peek(Reg::plcaCtrl0) & plcaEnable) == 0 && (peek(Reg::cdctl0) & collisionDetect) == 0) {
            violation("SYNC set in CSMA/CD with collision detection off (DS 8.5)");
        }
    }

    // AN1760's value for one of its registers; nothing for a computed one whose offsets were not read since the reset.
    [[nodiscard]] std::optional<std::uint32_t> directedValue(std::uint32_t where) const {
        auto const constant = std::ranges::find(constantConfiguration, where, &Write::where);
        if(constant != constantConfiguration.end()) { return constant->value; }
        std::uint32_t const needed = 1U << (where == at(4, 0x008A) ? 8U : 4U);
        return (otpSeen_ & needed) != 0 ? std::optional{trim(where)} : std::nullopt;
    }

public:
    // AN "Calculation of configuration parameters": cfgparam1 to cfgparam5 from this part's two offsets.
    [[nodiscard]] std::uint32_t trim(std::uint32_t where) const {
        auto const offset = [&](std::size_t index) {
            int const field = otp.at(index) & 0x1F;
            return (field & 0x10) != 0 ? field - 0x20 : field;
        };
        auto const field = [](int number, unsigned shift) {
            return (static_cast<std::uint32_t>(number) & 0x3FU) << shift;
        };
        int const one = offset(4);
        int const two = offset(8);
        switch(where & 0xFFFFU) {
        case 0x0084: return field(9 + one, 10) | field(14 + one, 4) | 0x03U;
        case 0x008A: return field(40 + two, 10);
        case 0x00AD: return field(5 + one, 8) | field(9 + one, 0);
        case 0x00AE: return field(9 + one, 8) | field(14 + one, 0);
        default:     return field(17 + one, 8) | field(22 + one, 0);
        }
    }

private:
    // What a write sets going.
    void act(std::uint32_t where,
             std::uint32_t word) {
        if(where == Reg::oaReset && (word & 1U) != 0) { softReset_ = true; }
        if(where >= Reg::macSab1 && where < Reg::macSab1 + 8) {   // DS 6.5.1.2: bottom off, top on
            addressActive_.at((where - Reg::macSab1) / 2) = (where - Reg::macSab1) % 2 == 1;
        }
        if(where == Reg::otpRead && word == 0x2U) {
            auto const index    = peek(Reg::otpIndex) & 0xFU;
            value(Reg::otpData) = otp.at(index);
            otpSeen_ |= 1U << index;
        }
    }

    [[nodiscard]] bool accepted(Bytes const& frame) const {
        if((peek(Reg::macNcfgr) & copyAll) != 0) { return true; }
        if(std::ranges::all_of(frame | std::views::take(6),
                               [](std::byte b) { return b == std::byte{0xFF}; }))
        {
            return true;
        }
        for(std::size_t i = 0; i < 4; ++i) {
            auto const bottom  = peek(Reg::macSab1 + static_cast<std::uint32_t>(2 * i));
            auto const top     = peek(Reg::macSab1 + static_cast<std::uint32_t>(2 * i) + 1);
            bool       matches = addressActive_[i];
            for(std::size_t octet = 0; octet < 6; ++octet) {
                auto const wanted = octet < 4 ? bottom >> (8U * octet) : top >> (8U * (octet - 4));
                matches
                  = matches && std::to_integer<std::uint32_t>(frame[octet]) == (wanted & 0xFFU);
            }
            if(matches) { return true; }
        }
        return false;
    }

    // --- data transactions, DS 5.2, TC6 7.3 ------------------------------------------------------------------------

    void data(std::span<std::byte const> mosi,
              std::span<std::byte>       miso) {
        ++dataTransactions;
        // TC6 7.6: without SYNC the footer comes from the second word on and the chunks are ignored.
        if((peek(Reg::oaConfig0) & syncBit) == 0) {
            ++unsynchronisedData;
            for(std::size_t offset = 4; offset < miso.size(); offset += 4) {
                putWord(miso, offset, footer(0));
            }
            return;
        }
        for(std::size_t offset = 0; offset < mosi.size(); offset += chunkBytes) {
            if(offset + chunkBytes > mosi.size()) {
                lossOfFraming();
                return;
            }
            auto const header = wordAt(mosi, offset);
            if(!oddParity(header)) {
                headerError(miso, offset);
                return;
            }
            if((header >> 31U) == 0) {
                violation("a control header under a data transaction's CS_N (DS 5.1)");
                return;
            }
            judgeHeader(header);
            take(header, mosi.subspan(offset + 4, blockBytes));
            auto const fields = give(header, miso.subspan(offset, blockBytes));
            putWord(miso, offset + blockBytes, footer(fields));
        }
    }

    void judgeHeader(std::uint32_t header) {
        bool const start = (header & (1U << 20U)) != 0;
        bool const end   = (header & (1U << 14U)) != 0;
        if((header & 0x1FC0803EU) != 0) {
            violation("data header " + hex(header) + " sets a reserved bit (DS 5.2.1)");
        }
        if(!start && ((header >> 16U) & 0xFU) != 0) {
            violation("data header " + hex(header) + ": SWO without SV (TC6 7.3.6: zero)");
        }
        if(!end && ((header >> 8U) & 0x3FU) != 0) {
            violation("data header " + hex(header) + ": EBO without EV (TC6 7.3.6: zero)");
        }
    }

    // The footer of a chunk (DS Table 5-3): `fields` says what the chunk carried; the rest is the state after it.
    [[nodiscard]] std::uint32_t footer(std::uint32_t fields) const {
        auto word = fields;
        if(extendedStatus()) { word |= 1U << 31U; }
        if((peek(Reg::oaConfig0) & syncBit) != 0) { word |= 1U << 29U; }
        word |= static_cast<std::uint32_t>(std::min<std::size_t>(waitingBlocks(), 31)) << 24U;
        word |= static_cast<std::uint32_t>(std::min<std::size_t>(transmitFree_, 31)) << 1U;
        return sealed(word);
    }

    [[nodiscard]] std::size_t waitingBlocks() const {
        if(receiveHalted_ && !haltedReceiveCounts) { return 0; }
        std::size_t blocks = 0;
        for(auto const& frame : received_) { blocks += blocksOf(frame.size()); }
        return blocks - (receiveOffset_ / blockBytes);
    }

    // MOSI: the host's half of a chunk.
    void take(std::uint32_t              header,
              std::span<std::byte const> payload) {
        if((header & (1U << 21U)) == 0) { return; }   // DV
        bool const        start = (header & (1U << 20U)) != 0;
        bool const        end   = (header & (1U << 14U)) != 0;
        std::size_t const from  = std::size_t{(header >> 16U) & 0xFU} * 4U;
        std::size_t const upTo  = end ? ((header >> 8U) & 0x3FU) + 1U : blockBytes;
        if(transmitFree_ == 0) {   // TC6 7.3.8.2
            raise(Status0::txboe);
            dropTransmit(Transmit::discarding);
            return;
        }
        // One frame's end, the next one's start.
        if(start && end && transmit_ == Transmit::inFrame && upTo <= from) {
            violation("one frame's end and the next one's start in a transmit block (ER s4)");
            append(payload.first(upTo));
            finishTransmit();
            transmit_ = Transmit::inFrame;
            building_.assign(payload.begin() + static_cast<std::ptrdiff_t>(from), payload.end());
            return;
        }
        if(start) {
            // TC6 7.3.8.1: a repeated frame start, taken from the second one
            if(transmit_ == Transmit::inFrame) {
                raise(Status0::txpe);
                dropTransmit(Transmit::inFrame);
            }
            transmit_ = Transmit::inFrame;
        } else if(transmit_ == Transmit::waiting) {   // TC6 7.3.8.1: data valid without start
            raise(Status0::txpe);
            return;
        } else if(transmit_ == Transmit::discarding) {
            return;
        }
        std::size_t const begin = start ? from : 0;
        if(upTo < begin) {
            raise(Status0::txpe);
            dropTransmit(Transmit::discarding);
            return;
        }
        append(payload.subspan(begin, upTo - begin));
        if(end) { finishTransmit(); }
    }

    void append(std::span<std::byte const> bytes) {
        building_.insert(building_.end(), bytes.begin(), bytes.end());
        --transmitFree_;
        ++buildingBlocks_;
    }

    void finishTransmit() {
        // 0.8 us an octet at 10 Mbit/s; preamble and SFD 8, check sequence 4, gap 12, padded to 60 (IEEE 802.3).
        auto const octets = std::max<std::size_t>(building_.size(), 60) + 24;
        auto const begins
          = onWire_.empty() ? Clock::current : std::max(Clock::current, onWire_.back().end);
        bool const goes = !halted_ && (peek(Reg::macNcr) & transmitEnable) != 0
                       && begins != Clock::time_point::max();
        auto const ends
          = goes ? begins + std::chrono::microseconds{(octets * 8) / 10} : Clock::time_point::max();
        onWire_.push_back({std::move(building_), buildingBlocks_, ends});
        building_       = {};
        buildingBlocks_ = 0;
        transmit_       = Transmit::waiting;
    }

    // MISO: what the chip has for the host, and the footer's fields that say so.
    [[nodiscard]] std::uint32_t give(std::uint32_t        header,
                                     std::span<std::byte> payload) {
        constexpr std::uint32_t dataValid = 1U << 21U;
        constexpr std::uint32_t endValid  = 1U << 14U;
        if((header & (1U << 29U)) != 0) { return 0; }   // NORX
        if(receiveHalted_) { return 0; }
        if(receiveBroken_) {
            receiveBroken_ = false;
            return dataValid | endValid | (1U << 15U);   // TC6 7.5.1: DV, EV and FD, nothing else
        }
        std::uint32_t     fields = 0;
        std::size_t       used   = 0;
        std::size_t const alignment
          = (peek(Reg::oaConfig0) >> 12U) & 0x3U;   // RFA: 0 any word, 1 ZARFE, 2 CSARFE
        while(!received_.empty() && used < blockBytes) {
            bool const begins = receiveOffset_ == 0;
            if(begins && used != 0 && alignment != 0) { break; }
            if(begins && alignment == 2 && startsLeft_-- <= 0) { break; }
            if(begins && (fields & (1U << 20U)) != 0) { break; }   // one start a chunk
            auto const& frame = received_.front();
            auto const  count = std::min(blockBytes - used, frame.size() - receiveOffset_);
            std::ranges::copy(std::span{frame}.subspan(receiveOffset_, count),
                              payload.subspan(used).begin());
            fields |= dataValid;
            if(begins) { fields |= (1U << 20U) | (static_cast<std::uint32_t>(used / 4) << 16U); }
            receiveOffset_ += count;
            if(receiveOffset_ < frame.size()) { break; }
            if((fields & endValid) != 0) { break; }
            fields |= endValid | (static_cast<std::uint32_t>(used + count - 1) << 8U);
            receiveFree_ += blocksOf(frame.size());
            received_.pop_front();
            receiveOffset_ = 0;
            used = (used + count + 3) / 4 * 4;   // the next frame may start at the next word
        }
        return fields;
    }
};

inline Chip chip{};

// ---------------------------------------------------------------------------------------------------------------------
// The pins and the SPI master, as the driver names them (Tc6Harness.hpp apply())

struct SelectLevel {
    bool high{true};

    SelectLevel& operator=(bool level) {
        if(high && !level) { chip.select(); }
        if(!high && level) { chip.deselect(); }
        high = level;
        return *this;
    }

    explicit operator bool() const { return high; }
};

struct ResetLevel {
    bool high{true};

    ResetLevel& operator=(bool level) {
        if(level != high) { chip.resetPin(level); }
        high = level;
        return *this;
    }

    explicit operator bool() const { return high; }
};

struct ChipSelect {
    static inline SelectLevel high{};
};

struct Reset {
    static inline ResetLevel high{};
};

// The queued master's shape is Tc6Harness.hpp's; every request ends inside submit().
struct Spi {
    using Result  = Tc6Test::Spi::Result;
    using Setup   = Tc6Test::Spi::Setup;
    using Lines   = Tc6Test::Spi::Lines;
    using Request = Tc6Test::Spi::Request;
    using Core    = Tc6Test::Spi::Core;

    static constexpr Setup setup(Kvasir::Hal::ClockMode mode,
                                 Kvasir::Units::Hertz   ceiling) {
        return Tc6Test::Spi::setup(mode, ceiling);
    }

    static void reset() {}

    static void turn() {}

    static bool submit(Request const& request) {
        // DS 5.1, Table 9-9: SPI mode 0, at most 25 MHz.
        if(request.setup.mode != static_cast<int>(Kvasir::Hal::ClockMode{})) {
            chip.violation("SPI mode is not 0 (DS 5.1)");
        }
        if(request.setup.hz == 0 || request.setup.hz > 25'000'000) {
            chip.violation("SPI clock above 25 MHz (DS Table 9-9)");
        }
        chip.transaction(request.tx, request.rx);
        Clock::current += std::chrono::microseconds{
          (request.tx.size() * 8 * 1'000'000 / std::max<std::size_t>(request.setup.hz, 1)) + 1};
        request.callback(Result::ok);
        return true;
    }
};

// A host of the test's own: one transaction under one CS_N assertion, the words as given; what came back.
inline std::vector<std::uint32_t> exchange(std::vector<std::uint32_t> const& words) {
    Bytes mosi(words.size() * 4);
    Bytes miso(mosi.size());
    for(std::size_t i = 0; i < words.size(); ++i) { putWord(mosi, i * 4, words[i]); }
    ChipSelect::high = false;
    chip.transaction(mosi, miso);
    ChipSelect::high = true;
    std::vector<std::uint32_t> back(words.size());
    for(std::size_t i = 0; i < back.size(); ++i) { back[i] = wordAt(miso, i * 4); }
    return back;
}

inline void write(std::uint32_t where,
                  std::uint32_t value) {
    (void)exchange({controlHeader(true, where), value, 0});
}

[[nodiscard]] inline std::uint32_t read(std::uint32_t where) {
    return exchange({controlHeader(false, where), 0, 0}).back();
}

// A new part, just powered, and the clock at its start.
inline void powerUp() {
    Clock::reset();
    chip                  = Chip{};
    ChipSelect::high.high = true;
    Reset::high.high      = true;
    chip.reset();
}

}   // namespace Lan8650Model

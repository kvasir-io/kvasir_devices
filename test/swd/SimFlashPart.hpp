#pragma once
// The flash parts behind the simulated RP2350's QMI (SimRp2350.hpp), apart from the chip: a row for each part by its
// JEDEC id (size, whether QE is fixed, read clocks, the typical and maximum times of a page program and of each erase
// command), the commands an erase routine of the boot ROM sends for a range, and what each command erases.
//   - Rows: W25Q16JV, W25Q32JV, W25Q128JV, each -IQ/JQ and -IM/JM. Ids: "Manufacturer and Device Identification"
//     (W25Q16JV 9.1, W25Q32JV 7.1, W25Q128JV 8.1.1): EFh, then 4015h / 4016h / 4018h (IQ/JQ) or 7015h / 7016h / 7018h
//     (IM/JM). Times and clocks: "AC Electrical Characteristics" (W25Q16JV 10.6, W25Q32JV 8.6, W25Q128JV 9.6), the
//     same in all three: tPP 0.4 / 3 ms, tSE 45 / 400 ms, tBE1 (32 KB) 120 / 1600 ms, tBE2 (64 KB) 150 / 2000 ms;
//     fR (03h) 50 MHz, FR 104 MHz at 2.7-3.0 V (133 at 3.0-3.6 V; the lower one is used). QE: "factory fixed default"
//     1 for IQ/JQ, 0 for IM/JM (W25Q32JV 6.1, "Quad Enable (QE)").
//   - XM25QH64C (Rev. 1.0): id 20h 4017h (7.1.1), 8 MiB; 8.6 "AC Electrical Characteristics": tPP 0.5 / 3 ms, tSE 40 /
//     400 ms, tBE1 120 / 900 ms, tBE2 250 / 1800 ms, fR 66 MHz; the other reads 108 MHz with the dummy cycles as
//     delivered (6.1.13, DC 00: BBh, EBh). QE is non-volatile (6.1.10); its two ordering options answer the same id.
//   - The ROM's erase (RP2350 datasheet 5.4.8.10, flash_range_erase(addr, count, block_size, block_cmd): "will use
//     the larger block erase where possible"): read on a chip as "the block command for a block aligned to
//     block_size and wholly inside what is left of the range, 20h else, in address order; nothing outside the range".
//   - A command erases what the part says it erases, whatever block size the ROM was told: 20h 4 KB, 52h 32 KB, D8h
//     64 KB (W25Q32JV 7.2, "Sector Erase (20h)", "32KB Block Erase (52h)", "64KB Block Erase (D8h)"), at the address
//     the command carries aligned down; any other command erases nothing.
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kvasir/Devices/Quantities.hpp>
#include <vector>

namespace SwdSim {

using PartNanoseconds = std::chrono::duration<std::uint64_t, std::nano>;

/// A typical and a maximum time (an "AC Electrical Characteristics" row).
struct PartTime {
    PartNanoseconds typical{};
    PartNanoseconds maximum{};
    bool            operator==(PartTime const&) const = default;
};

struct PartTimes {
    PartTime page{};     // tPP
    PartTime sector{};   // tSE, 20h
    PartTime half{};     // tBE1, 52h
    PartTime block{};    // tBE2, D8h
    bool     operator==(PartTimes const&) const = default;
};

struct FlashPart {
    std::array<std::uint8_t, 3> id{};
    std::size_t                 bytes{};
    bool                        qeFixed{};   // QE reads 1 and cannot be cleared
    PartTimes                   times{};
    Kvasir::Units::Hertz        readMost{};       // fR: 03h
    Kvasir::Units::Hertz        fastReadMost{};   // FR: every other read
};

/// Which of a row's times a simulated part takes.
enum class PartPace : std::uint8_t { typical, maximum };

/// One erase command as the part received it: the instruction and the address it carried (an offset in the part).
struct EraseCommand {
    std::uint8_t  command{};
    std::uint32_t offset{};
    bool          operator==(EraseCommand const&) const = default;
};

namespace FlashParts {
    inline constexpr PartTimes w25qJvTimes{
      .page   = {std::chrono::microseconds{400},    std::chrono::milliseconds{3}},
      .sector = { std::chrono::milliseconds{45},  std::chrono::milliseconds{400}},
      .half   = {std::chrono::milliseconds{120}, std::chrono::milliseconds{1600}},
      .block  = {std::chrono::milliseconds{150}, std::chrono::milliseconds{2000}}
    };

    inline constexpr PartTimes xm25qh64cTimes{
      .page   = {std::chrono::microseconds{500},    std::chrono::milliseconds{3}},
      .sector = { std::chrono::milliseconds{40},  std::chrono::milliseconds{400}},
      .half   = {std::chrono::milliseconds{120},  std::chrono::milliseconds{900}},
      .block  = {std::chrono::milliseconds{250}, std::chrono::milliseconds{1800}}
    };

    constexpr FlashPart w25qJv(std::uint8_t type,
                               std::uint8_t capacity,
                               std::size_t  bytes) {
        return FlashPart{
          .id           = {0xEF, type, capacity},
          .bytes        = bytes,
          .qeFixed      = type == 0x40,
          .times        = w25qJvTimes,
          .readMost     = Kvasir::Units::hertz(50'000'000),
          .fastReadMost = Kvasir::Units::hertz(104'000'000)
        };
    }

    inline constexpr FlashPart w25q16jvIq  = w25qJv(0x40, 0x15, std::size_t{2} << 20U);
    inline constexpr FlashPart w25q16jvIm  = w25qJv(0x70, 0x15, std::size_t{2} << 20U);
    inline constexpr FlashPart w25q32jvIq  = w25qJv(0x40, 0x16, std::size_t{4} << 20U);
    inline constexpr FlashPart w25q32jvIm  = w25qJv(0x70, 0x16, std::size_t{4} << 20U);
    inline constexpr FlashPart w25q128jvIq = w25qJv(0x40, 0x18, std::size_t{16} << 20U);
    inline constexpr FlashPart w25q128jvIm = w25qJv(0x70, 0x18, std::size_t{16} << 20U);
    inline constexpr FlashPart xm25qh64c{
      .id           = {0x20, 0x40, 0x17},
      .bytes        = std::size_t{8}
                  << 20U,
      .qeFixed      = false,
      .times        = xm25qh64cTimes,
      .readMost     = Kvasir::Units::hertz(66'000'000),
      .fastReadMost = Kvasir::Units::hertz(108'000'000)
    };
}   // namespace FlashParts

/// The bytes an erase command erases (0: none, a command the part does not know).
[[nodiscard]] constexpr std::uint32_t erasedBy(std::uint8_t command) {
    switch(command) {
    case 0x20: return 4096U;
    case 0x52: return 32768U;
    case 0xD8: return 65536U;
    default:   return 0U;
    }
}

/// The commands flash_range_erase sends for (addr, count, block_size, block_cmd), in their order. An address or a count
/// off 4096 is the caller's error (the ROM does not check, 5.4.8.10): the range is walked as given. A block_size of
/// 4096 or less sends 20h whatever block_cmd says (a chip was only seen with 4096 + 20h) [assumed: rom-small-block].
[[nodiscard]] inline std::vector<EraseCommand> romEraseCommands(std::uint32_t addr,
                                                                std::uint32_t count,
                                                                std::uint32_t blockSize,
                                                                std::uint8_t  blockCmd) {
    std::vector<EraseCommand> out{};
    std::uint32_t             at   = addr;
    std::uint32_t             left = count;
    while(left >= 4096U) {
        bool const block = blockSize > 4096U && at % blockSize == 0 && left >= blockSize;
        if(block) {
            out.push_back(EraseCommand{.command = blockCmd, .offset = at});
            at += blockSize;
            left -= blockSize;
        } else {
            out.push_back(EraseCommand{.command = 0x20, .offset = at});
            at += 4096U;
            left -= 4096U;
        }
    }
    return out;
}

}   // namespace SwdSim

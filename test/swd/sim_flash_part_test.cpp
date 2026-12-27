// The simulated RP2350's flash side (SimFlashPart.hpp, SimRp2350.hpp) pinned to the datasheets' words and to what a
// chip did, before any writer is tested against it: the part rows by JEDEC id (W25Q16JV / W25Q32JV / W25Q128JV,
// "Manufacturer and Device Identification", "AC Electrical Characteristics"), the id and status registers through QMI
// direct mode from the debugger (RP2350 datasheet 12.14.5, Tables 1403-1405), the boot ROM's flash_range_erase with
// its block size and command (5.4.8.10) and flash_range_program over many sectors (5.4.8.11), a part smaller than
// the address (an alias), program only clearing bits, a cut erase, the read modes the ROM selects (5.4.8.14) and
// what they leave in the QMI (Tables 1403, 1406-1408), the XIP cache (4.4.1) until flash_flush_cache (5.4.8.8), RAM
// written while a routine runs, a boot ROM that looks for an image (5.1.5, 5.9.1, Tables 487, 492), and the injected
// faults the writer's tests need.
#include "SimFlashPart.hpp"
#include "SimRp2350.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kd/Check.hpp>
#include <optional>
#include <vector>

namespace {

using Kvasir::Test::check;
using Kvasir::Test::checkEq;
using Kvasir::Test::testCase;
using Chip    = SwdSim::Rp2350Chip;
using Routine = Chip::Routine;
using Ns      = Chip::Nanoseconds;
using std::chrono::milliseconds;
namespace Parts = SwdSim::FlashParts;

constexpr std::uint32_t directCsr = 0x400D'0000;
constexpr std::uint32_t directTx  = 0x400D'0004;
constexpr std::uint32_t directRx  = 0x400D'0008;
constexpr std::uint32_t m0Timing  = 0x400D'000C;
constexpr std::uint32_t m0Rfmt    = 0x400D'0010;
constexpr std::uint32_t m0Rcmd    = 0x400D'0014;
constexpr std::uint32_t stageAt   = 0x2004'0000;

struct Rig {
    Chip chip;
    Ns   now{};

    explicit Rig(SwdSim::FlashPart const& part = Parts::w25q32jvIq) : chip(part.bytes) {
        chip.usePart(part);
        chip.time = [this] { return now; };
        chip.enterStub();
    }

    std::uint32_t rd(std::uint32_t address) {
        auto const v = chip.read32(address);
        check(v.has_value(), "a read that answers");
        return v.value_or(0);
    }

    void wr(std::uint32_t address,
            std::uint32_t value) {
        check(chip.write32(address, value), "a write that answers");
    }

    void timed() {
        chip.routineTime = [this](Routine r, std::array<std::uint32_t, 4> const& a) {
            return chip.partTime(r, a);
        };
        chip.duringRoutine = [this](Routine, unsigned) { now += std::chrono::microseconds{100}; };
    }

    void pattern(std::uint32_t offset,
                 std::size_t   bytes,
                 std::uint8_t  seed) {
        for(std::size_t i = 0; i < bytes; ++i) {
            chip.flash[offset + i]
              = static_cast<std::uint8_t>((seed + (i * 7U) + (i >> 8U)) & 0xFFU);
        }
    }

    [[nodiscard]] bool blank(std::uint32_t offset,
                             std::size_t   bytes) const {
        for(std::size_t i = 0; i < bytes; ++i) {
            if(chip.flash[offset + i] != 0xFF) { return false; }
        }
        return true;
    }

    // One frame through direct mode as a debugger drives it (as read on a chip): EN, chip select, the command with
    // NOPUSH, a zero byte for each answer byte, DIRECT_RX after each.
    std::vector<std::uint8_t> frame(std::uint8_t command,
                                    unsigned     answers) {
        std::uint32_t const csr = rd(directCsr) & 0xFFC0'0000U;
        wr(directCsr, csr | 1U);
        wr(directCsr, csr | 1U | (1U << 2U));
        wr(directTx, command | (1U << 20U));
        std::vector<std::uint8_t> got{};
        for(unsigned i = 0; i < answers; ++i) {
            wr(directTx, 0);
            std::uint32_t const status = rd(directCsr);
            checkEq((status >> 18U) & 7U, 1U, "RXLEVEL 1 behind a data byte");
            got.push_back(static_cast<std::uint8_t>(rd(directRx)));
        }
        wr(directCsr, csr | 1U);
        wr(directCsr, csr);
        return got;
    }
};

void partRows() {
    testCase("part rows by JEDEC id: sizes, QE fixed or not, the typical and maximum times");
    // W25Q16JV 9.1 / W25Q32JV 7.1 / W25Q128JV 8.1.1 "Manufacturer and Device Identification": 4015h / 4016h / 4018h
    // for -IQ/JQ, 7015h / 7016h / 7018h for -IM/JM; EFh Winbond
    checkEq(Parts::w25q16jvIq.id, std::array<std::uint8_t, 3>{0xEF, 0x40, 0x15}, "W25Q16JV-IQ");
    checkEq(Parts::w25q32jvIq.id, std::array<std::uint8_t, 3>{0xEF, 0x40, 0x16}, "W25Q32JV-IQ");
    checkEq(Parts::w25q128jvIq.id, std::array<std::uint8_t, 3>{0xEF, 0x40, 0x18}, "W25Q128JV-IQ");
    checkEq(Parts::w25q16jvIm.id, std::array<std::uint8_t, 3>{0xEF, 0x70, 0x15}, "W25Q16JV-IM");
    checkEq(Parts::w25q32jvIm.id, std::array<std::uint8_t, 3>{0xEF, 0x70, 0x16}, "W25Q32JV-IM");
    checkEq(Parts::w25q128jvIm.id, std::array<std::uint8_t, 3>{0xEF, 0x70, 0x18}, "W25Q128JV-IM");
    checkEq(Parts::w25q16jvIq.bytes, std::size_t{2} << 20U, "16M-bit");
    checkEq(Parts::w25q32jvIq.bytes, std::size_t{4} << 20U, "32M-bit");
    checkEq(Parts::w25q128jvIq.bytes, std::size_t{16} << 20U, "128M-bit");
    check(Parts::w25q32jvIq.qeFixed && !Parts::w25q32jvIm.qeFixed,
          "QE: factory fixed 1 for IQ/JQ, 0 for IM/JM");
    // 8.6 (W25Q32JV) "AC Electrical Characteristics": tPP 0.4 / 3 ms, tSE 45 / 400, tBE1 120 / 1600, tBE2 150 / 2000
    auto const& t = Parts::w25q32jvIq.times;
    check(t.page.typical == milliseconds{0} + std::chrono::microseconds{400}
            && t.page.maximum == milliseconds{3},
          "tPP");
    check(t.sector.typical == milliseconds{45} && t.sector.maximum == milliseconds{400}, "tSE");
    check(t.half.typical == milliseconds{120} && t.half.maximum == milliseconds{1600}, "tBE1");
    check(t.block.typical == milliseconds{150} && t.block.maximum == milliseconds{2000}, "tBE2");
    check(Parts::w25q16jvIq.times == t && Parts::w25q128jvIq.times == t,
          "the three rows share the times");
    checkEq(Parts::w25q32jvIq.readMost, Kvasir::Units::hertz(50'000'000), "fR 50 MHz");
    checkEq(Parts::w25q32jvIq.fastReadMost,
            Kvasir::Units::hertz(104'000'000),
            "FR 104 MHz at 2.7-3.0 V");
    // XM25QH64C 7.1.1 "Manufacturer and Device Identification" (20h, 4017h), 8.6 "AC Electrical Characteristics"
    auto const& x = Parts::xm25qh64c;
    checkEq(x.id, std::array<std::uint8_t, 3>{0x20, 0x40, 0x17}, "XM25QH64C");
    checkEq(x.bytes, std::size_t{8} << 20U, "64M-bit");
    check(!x.qeFixed, "QE: the id does not tell the ordering option that fixes it");
    check(x.times.page.typical == std::chrono::microseconds{500}
            && x.times.page.maximum == milliseconds{3},
          "tPP 0.5 / 3 ms");
    check(x.times.sector.typical == milliseconds{40} && x.times.sector.maximum == milliseconds{400},
          "tSE");
    check(x.times.half.typical == milliseconds{120} && x.times.half.maximum == milliseconds{900},
          "tBE1");
    check(x.times.block.typical == milliseconds{250} && x.times.block.maximum == milliseconds{1800},
          "tBE2");
    // usePart: the id, the size, status register 2's QE as the row has it
    Chip sized{};
    sized.usePart(Parts::w25q128jvIq);
    checkEq(sized.flash.size(), std::size_t{16} << 20U, "a 2 MiB chip given a 16 MiB part");
    checkEq(sized.partStatus2 & 0x02U, 0x02U, "IQ: QE 1");
    Rig q{Parts::w25q16jvIm};
    checkEq(q.chip.flash.size(), std::size_t{2} << 20U, "the size");
    checkEq(q.chip.jedecId, Parts::w25q16jvIm.id, "the id");
    checkEq(q.chip.partStatus2 & 0x02U, 0U, "IM: QE 0");
}

void idThroughDirectMode() {
    testCase(
      "9Fh, 05h, 35h through QMI direct mode from the debugger, the core in the stub (a chip's "
      "frames)");
    Rig r;
    checkEq(r.frame(0x9F, 3), std::vector<std::uint8_t>{0xEF, 0x40, 0x16}, "JEDEC id EF 40 16");
    checkEq(r.frame(0x05, 1), std::vector<std::uint8_t>{0x00}, "status register 1: BUSY 0");
    checkEq(r.frame(0x35, 1).at(0) & 0x82U, 0x02U, "status register 2: QE 1, SUS 0");
    checkEq(r.rd(directCsr) & 1U, 0U, "EN back to 0");
    checkEq(r.chip.read32(0x1000'0000).has_value(), true, "the window reads behind it");
}

void eraseByBlock() {
    testCase(
      "flash_range_erase(addr, count, block_size, block_cmd): the block command for an aligned "
      "block wholly "
      "inside what is left, 20h else, in address order; nothing outside the range (5.4.8.10; as a "
      "chip did)");
    using Cmd = SwdSim::EraseCommand;

    struct Case {
        std::uint32_t    addr;
        std::uint32_t    count;
        std::uint32_t    size;
        std::uint8_t     cmd;
        std::vector<Cmd> expect;
    };

    auto const sectors = [](std::uint32_t from, unsigned n) {
        std::vector<Cmd> v{};
        v.reserve(n);
        for(unsigned i = 0; i < n; ++i) {
            v.push_back(Cmd{.command = 0x20, .offset = from + (4096U * i)});
        }
        return v;
    };
    std::vector<Cmd> e = {
      Cmd{.command = 0xD8, .offset = 0x35'0000}
    };
    for(Cmd const c : sectors(0x36'0000, 4)) { e.push_back(c); }
    std::vector<Case> const cases{
      {0x30'4000, 0x4000, 4096, 0x20, sectors(0x30'4000, 4)}, // a
      {0x31'0000, 0x1'0000, 65536, 0xD8, {Cmd{.command = 0xD8, .offset = 0x31'0000}}}, // b
      {0x32'0000, 0x8000, 32768, 0x52, {Cmd{.command = 0x52, .offset = 0x32'0000}}}, // c
      {0x33'8000, 0x1'0000, 65536, 0xD8, sectors(0x33'8000, 16)}, // d
      {0x35'0000, 0x1'4000, 65536, 0xD8, e}, // e
      {0x37'4000, 0x8000, 32768, 0x52, sectors(0x37'4000, 8)}, // f
      {0x38'0000,
       0x2'0000, 65536,
       0xD8, {Cmd{.command = 0xD8, .offset = 0x38'0000},
        Cmd{.command = 0xD8, .offset = 0x39'0000}}}, // g
      {0x3A'0000, 0x1'0000, 4096, 0x20, sectors(0x3A'0000, 16)}, // h
    };
    for(Case const& c : cases) {
        Rig r;
        r.pattern(0x2F'0000, 0x11'0000, 9);
        auto const before = r.chip.flash;
        r.chip.eraseLog.clear();
        check(r.chip.callRoutine(Routine::rangeErase, {c.addr, c.count, c.size, c.cmd}),
              "returned");
        checkEq(r.chip.eraseLog, c.expect, "the commands the part received");
        check(r.blank(c.addr, c.count), "the range blank");
        bool outside = true;
        for(std::uint32_t at = 0x2F'0000; at < 0x40'0000; ++at) {
            if((at < c.addr || at >= c.addr + c.count) && r.chip.flash[at] != before[at]) {
                outside = false;
            }
        }
        check(outside, "nothing outside the range changed");
        // the routine's time at the part's typical times: the sum of its commands
        Ns expected{};
        for(Cmd const& cmd : c.expect) {
            expected += cmd.command == 0xD8 ? Ns{milliseconds{150}}
                      : cmd.command == 0x52 ? Ns{milliseconds{120}}
                                            : Ns{milliseconds{45}};
        }
        Ns const took = r.chip.partTime(Routine::rangeErase, {c.addr, c.count, c.size, c.cmd});
        check(took >= expected && took < expected + milliseconds{1}, "the commands' typical times");
    }
    {
        Rig r;
        r.chip.partPace = SwdSim::PartPace::maximum;
        check(r.chip.partTime(Routine::rangeErase, {0x31'0000, 0x1'0000, 65536, 0xD8})
                >= milliseconds{2000},
              "the row's maximum: tBE2 2 s");
        r.chip.partPace         = SwdSim::PartPace::typical;
        r.chip.blankSectorErase = Ns{std::chrono::microseconds{1380}};
        check(r.chip.partTime(Routine::rangeErase, {0x31'0000, 4096, 4096, 0x20}) < milliseconds{2},
              "a blank sector's 20h at the time a chip took (1.38 ms)");
        r.chip.commandTime = [](std::uint8_t command, std::uint32_t) -> std::optional<Ns> {
            if(command == 0xD8) { return Ns{milliseconds{1900}}; }
            return std::nullopt;
        };
        check(r.chip.partTime(Routine::rangeErase, {0x31'0000, 0x1'0000, 65536, 0xD8})
                >= milliseconds{1900},
              "a test's own time for a command");
    }
    {
        testCase(
          "a block command the part does not know erases nothing; a 52h handed as a 64 KiB block "
          "erases 32 KiB");
        Rig r;
        r.pattern(0x10'0000, 0x1'0000, 4);
        check(r.chip.callRoutine(Routine::rangeErase, {0x10'0000, 0x1'0000, 65536, 0x99}),
              "returned");
        checkEq(r.chip.unknownEraseCommands, 1U, "one unknown command");
        check(!r.blank(0x10'0000, 4096), "nothing erased");
        check(r.chip.callRoutine(Routine::rangeErase, {0x10'0000, 0x1'0000, 65536, 0x52}),
              "returned");
        check(r.blank(0x10'0000, 0x8000) && !r.blank(0x10'8000, 4096),
              "the command decides: 32 KiB");
        checkEq(r.chip.halfErases, 1U, "one 52h");
    }
    {
        testCase(
          "D8h handed as a 32 KiB block at an address that is not 64 KiB aligned: the part erases "
          "the 64 KiB "
          "block the address lies in (W25Q32JV '64KB Block Erase (D8h)', p. 38: 'all memory within "
          "a specified block "
          "(64K-bytes)')");
        Rig r;
        r.pattern(0x1'0000, 0x1'0000, 4);
        check(r.chip.callRoutine(Routine::rangeErase, {0x1'8000, 0x8000, 32768, 0xD8}), "returned");
        check(r.blank(0x1'0000, 0x1'0000), "the whole 64 KiB block, the lower half too");
        checkEq(r.chip.sectorErases[0x1'0000], 1U, "sector 0x10000 covered");
    }
    {
        testCase(
          "an address off 4096 (5.4.8.10: 'addr must be aligned to a 4096-byte sector'; the ROM "
          "does not check): "
          "the model refuses it, nothing erased");
        Rig r;
        r.pattern(0x1'0000, 0x2000, 4);
        unsigned const refused = r.chip.refusedCalls;
        check(r.chip.callRoutine(Routine::rangeErase, {0x1'0800, 4096, 4096, 0x20}), "returned");
        checkEq(r.chip.refusedCalls, refused + 1U, "refused");
        check(r.chip.eraseLog.empty() && !r.blank(0x1'0000, 4096), "nothing sent, nothing erased");
        // block_size 4096 with D8h: sectors, 20h [assumed: rom-small-block]
        checkEq(SwdSim::romEraseCommands(0, 0x2000, 4096, 0xD8),
                sectors(0, 2),
                "20h for a 4 KiB block size");
    }
    {
        testCase("flash_range_program's time at the row's maximum: tPP 3 ms a page");
        Rig r;
        r.chip.partPace = SwdSim::PartPace::maximum;
        check(r.chip.partTime(Routine::rangeProgram, {0, stageAt, 1024, 0}) >= milliseconds{12},
              "4 x 3 ms");
        r.chip.partPace = SwdSim::PartPace::typical;
        check(r.chip.partTime(Routine::rangeProgram, {0, stageAt, 1024, 0}) < milliseconds{12},
              "typical: less");
    }
}

void programRules() {
    testCase(
      "flash_range_program over many sectors in one call; a program only clears bits (02h: "
      "'previously erased "
      "(FFh) memory locations'); pages programmed over unerased cells counted");
    Rig r;
    for(std::uint32_t i = 0; i < 0x1'0000; ++i) {
        r.chip.sram[stageAt - Chip::sramBase + i] = static_cast<std::uint8_t>(i * 31U);
    }
    check(r.chip.callRoutine(Routine::rangeErase, {0x1'0000, 0x1'0000, 65536, 0xD8}), "erased");
    check(r.chip.callRoutine(Routine::rangeProgram, {0x1'0000, stageAt, 0x1'0000, 0}),
          "one call, 16 sectors");
    bool same = true;
    for(std::uint32_t i = 0; i < 0x1'0000; ++i) {
        if(r.chip.flash[0x1'0000 + i] != static_cast<std::uint8_t>(i * 31U)) { same = false; }
    }
    check(same, "the unit holds the stage");
    checkEq(r.chip.pagePrograms, 256U, "256 pages");
    checkEq(r.chip.blockErases, 1U, "one D8h");
    checkEq(r.chip.erases, 0U, "no 20h");
    checkEq(r.chip.pagesOverUnerased, 0U, "all onto erased cells");
    for(std::uint32_t i = 0; i < 256; ++i) { r.chip.sram[stageAt - Chip::sramBase + i] = 0x0F; }
    r.chip.flash[0x1'0000] = 0xF0;
    check(r.chip.callRoutine(Routine::rangeProgram, {0x1'0000, stageAt, 256, 0}), "one page again");
    checkEq(r.chip.flash[0x1'0000], std::uint8_t{0x00}, "F0h AND 0Fh");
    checkEq(r.chip.pagesOverUnerased, 1U, "one page onto unerased cells");
    // FFh over programmed bytes and a byte onto an erased one: no cell programmed over an unerased byte
    // [assumed: ff-reprogram]
    for(std::uint32_t i = 0; i < 256; ++i) { r.chip.sram[stageAt - Chip::sramBase + i] = 0xFF; }
    r.chip.sram[stageAt - Chip::sramBase] = 0x5A;
    r.chip.flash[0x1'0100]                = 0xFF;
    check(r.chip.callRoutine(Routine::rangeProgram, {0x1'0100, stageAt, 256, 0}),
          "FFh over a page");
    checkEq(r.chip.flash[0x1'0100], std::uint8_t{0x5A}, "the erased byte programmed");
    checkEq(r.chip.flash[0x1'0101], static_cast<std::uint8_t>(0x101U * 31U), "the others kept");
    checkEq(r.chip.pagesOverUnerased, 1U, "FFh over programmed bytes not counted");
}

void aliasOfSmallPart() {
    testCase(
      "a part smaller than the address: the part takes the low address bits, the write lands below "
      "[assumed: alias-wrap]");
    Rig r{Parts::w25q16jvIq};   // 2 MiB
    r.chip.sram[stageAt - Chip::sramBase] = 0x5A;
    for(std::uint32_t i = 1; i < 256; ++i) { r.chip.sram[stageAt - Chip::sramBase + i] = 0xFF; }
    check(r.chip.callRoutine(Routine::rangeErase, {0x20'1000, 4096, 4096, 0x20}),
          "an erase at 2 MiB + 4 KiB");
    checkEq(r.chip.sectorErases[0x1000], 1U, "erased sector 1");
    check(r.chip.callRoutine(Routine::rangeProgram, {0x20'1000, stageAt, 256, 0}),
          "a program at 2 MiB + 4 KiB");
    checkEq(r.chip.flash[0x1000], std::uint8_t{0x5A}, "landed at 4 KiB");
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    checkEq(r.rd(0x1020'1000U) & 0xFFU, 0x5AU, "the window reads the alias at 2 MiB + 4 KiB");
    checkEq(r.rd(0x1400'1000U) & 0xFFU, 0x5AU, "and the uncached window the original");
    check(!r.chip.read32(0x1100'0000U).has_value(),
          "past the 16 MiB window of chip select 0: no answer");
}

void cutErase() {
    testCase(
      "a cut erase (the chip reset in the middle): commands before done, the one under way half - "
      "a sector that "
      "reads FFh in part; the rest untouched");
    Rig r;
    r.pattern(0x4'0000, 0x1'0000, 1);
    unsigned polls{};
    r.chip.routinePolls[static_cast<std::size_t>(Routine::rangeErase)] = 40;
    r.chip.duringRoutine = [&r, &polls](Routine which, unsigned) {
        if(which == Routine::rangeErase && ++polls == 20) { r.chip.interrupt(); }
    };
    check(!r.chip.callRoutine(Routine::rangeErase, {0x4'0000, 0x4000, 4096, 0x20}),
          "never returned: cut");
    checkEq(r.chip.cutErases, 1U, "one cut erase");
    check(r.blank(0x4'0000, 0x2000), "two sectors erased");
    check(r.blank(0x4'2000, 2048) && !r.blank(0x4'2800, 2048), "the third half FFh");
    check(!r.blank(0x4'3000, 4096), "the fourth untouched");
}

void readModes() {
    testCase(
      "flash_select_xip_read_mode(mode, divisor) for modes 0-3: M0_TIMING 0x60007200 + divisor, "
      "RFMT / RCMD, "
      "DIRECT_CSR divisor << 22 (a chip); flash_exit_xip: DIRECT_CSR CLKDIV 12; a debugger's "
      "RXDELAY "
      "kept by "
      "erase, program, flush and connect");

    struct Mode {
        std::uint32_t rfmt;
        std::uint32_t rcmd;
    };

    std::array const modes{
      Mode{0x0000'1000U, 0x03U},
      Mode{0x0002'1000U, 0x0BU},
      Mode{0x0000'9154U, 0xBBU},
      Mode{0x0004'92A8U, 0xEBU}
    };
    Rig r;
    r.pattern(0, 4096, 6);
    for(std::uint32_t mode = 0; mode < 4; ++mode) {
        for(std::uint32_t divisor : {2U, 3U, 4U}) {
            check(r.chip.callRoutine(Routine::selectXipReadMode, {mode, divisor, 0, 0}),
                  "returned");
            checkEq(r.rd(m0Timing), 0x6000'7200U | divisor, "M0_TIMING");
            checkEq(r.rd(m0Rfmt), modes[mode].rfmt, "M0_RFMT");
            checkEq(r.rd(m0Rcmd), modes[mode].rcmd, "M0_RCMD");
            checkEq(r.rd(directCsr) & 0xFFC0'0001U,
                    divisor << 22U,
                    "DIRECT_CSR: CLKDIV, RXDELAY 0, EN 0");
            check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
            checkEq(r.rd(0x1000'0000U) & 0xFFU, std::uint32_t{r.chip.flash[0]}, "reads right");
        }
    }
    r.wr(directCsr, 0x4101'0800U);
    check(r.chip.callRoutine(Routine::rangeErase, {0x3F'0000, 4096, 4096, 0x20}), "erase");
    check(r.chip.callRoutine(Routine::rangeProgram, {0x3F'0000, stageAt, 4096, 0}), "program");
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    check(r.chip.callRoutine(Routine::connectInternalFlash, {}), "connect");
    checkEq(r.rd(directCsr) & 0xFFC0'0000U, 0x4100'0000U, "RXDELAY 1, CLKDIV 4 kept");
    check(r.chip.callRoutine(Routine::exitXip, {}), "exit_xip");
    checkEq(r.rd(directCsr) & 0xFFC0'0000U, 12U << 22U, "exit_xip: RXDELAY 0, CLKDIV 12");
    check(!r.chip.callRoutine(Routine::selectXipReadMode, {4, 4, 0, 0}) || r.chip.refusedCalls != 0,
          "mode 4: refused");
}

void quadNeedsQe() {
    testCase(
      "EBh on a part whose QE is 0 (IM/JM): IO2 / IO3 are /WP and /HOLD, the read is wrong "
      "[assumed: qe-off-reads]; BBh and 03h read right");
    Rig r{Parts::w25q32jvIm};
    r.pattern(0, 4096, 2);
    check(r.chip.callRoutine(Routine::selectXipReadMode, {3, 4, 0, 0}), "EBh");
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    bool wrong = false;
    for(std::uint32_t i = 0; i < 64; i += 4) {
        std::uint32_t const word = r.rd(0x1000'0000U + i);
        for(std::uint32_t b = 0; b < 4; ++b) {
            if(((word >> (8U * b)) & 0xFFU) != r.chip.flash[i + b]) { wrong = true; }
        }
    }
    check(wrong, "EBh without QE reads wrong");
    check(r.chip.callRoutine(Routine::selectXipReadMode, {2, 4, 0, 0}), "BBh");
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    checkEq(r.rd(0x1000'0000U) & 0xFFU, std::uint32_t{r.chip.flash[0]}, "BBh reads right");
    testCase(
      "SCK above the part's read clock: 03h above fR (50 MHz) reads wrong, EBh up to FR (104 MHz) "
      "right");
    {
        Rig f;
        f.pattern(0, 64, 3);
        f.chip.setBootClock(Kvasir::Units::hertz(150'000'000));   // divisor 2: SCK 75 MHz
        check(f.chip.callRoutine(Routine::selectXipReadMode, {0, 2, 0, 0}), "03h at 2");
        check(f.chip.callRoutine(Routine::flushCache, {}), "flush");
        check((f.rd(0x1000'0000U) & 0xFFU) != f.chip.flash[0], "03h at 75 MHz: wrong");
        check(f.chip.callRoutine(Routine::selectXipReadMode, {3, 2, 0, 0}), "EBh at 2");
        check(f.chip.callRoutine(Routine::flushCache, {}), "flush");
        checkEq(f.rd(0x1000'0000U) & 0xFFU, std::uint32_t{f.chip.flash[0]}, "EBh at 75 MHz: right");
    }
    {
        testCase("M0_RFMT and M0_RCMD written by the bus read back (Tables 1407, 1408: RW)");
        Rig m;
        m.wr(m0Rfmt, 0x0004'92A8U);
        m.wr(m0Rcmd, 0x0000'A0EBU);
        checkEq(m.rd(m0Rfmt), 0x0004'92A8U, "RFMT");
        checkEq(m.rd(m0Rcmd), 0x0000'A0EBU, "RCMD");
    }
    testCase("injected: a read mode that returns a constant");
    r.chip.constantReadCommand = 0xBB;
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    checkEq(r.rd(0x1000'0000U), 0xFFFF'FFFFU, "BBh: FFh");
    check(r.chip.callRoutine(Routine::selectXipReadMode, {0, 4, 0, 0}), "03h");
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    checkEq(r.rd(0x1000'0000U) & 0xFFU, std::uint32_t{r.chip.flash[0]}, "03h reads right");
}

void xipCache() {
    testCase(
      "the XIP cache (4.4.1: 16 kB, two-way, 8-byte lines) keeps what it read until "
      "flash_flush_cache: a stale "
      "read after a program without a flush; the oldest line of a set goes first [assumed: "
      "xip-cache-lru]");
    Rig r;
    check(r.chip.callRoutine(Routine::rangeErase, {0, 4096, 4096, 0x20}), "erase");
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    checkEq(r.rd(0x1000'0000U), 0xFFFF'FFFFU, "blank, now cached");
    check(r.chip.cached(0x1000'0000U), "the line is cached");
    r.chip.sram[stageAt - Chip::sramBase] = 0x12;
    for(std::uint32_t i = 1; i < 256; ++i) { r.chip.sram[stageAt - Chip::sramBase + i] = 0xFF; }
    check(r.chip.callRoutine(Routine::rangeProgram, {0, stageAt, 256, 0}), "program");
    checkEq(r.rd(0x1000'0000U), 0xFFFF'FFFFU, "stale: the cached FFh");
    check(r.chip.cacheStale(), "cacheStale()");
    checkEq(r.rd(0x1400'0000U) & 0xFFU, 0x12U, "the uncached window reads the flash");
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    checkEq(r.rd(0x1000'0000U) & 0xFFU, 0x12U, "after the flush: the flash");
    // 16 KiB: reading 0, 8 KiB and 16 KiB (one set, two ways) evicts the oldest, line 0
    check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
    static_cast<void>(r.rd(0x1000'0000U));
    static_cast<void>(r.rd(0x1000'2000U));
    check(r.chip.cached(0x1000'0000U) && r.chip.cached(0x1000'2000U), "two ways of set 0");
    static_cast<void>(r.rd(0x1000'0000U));   // used again: 8 KiB is now the older one
    static_cast<void>(r.rd(0x1000'4000U));
    check(r.chip.cached(0x1000'0000U) && !r.chip.cached(0x1000'2000U)
            && r.chip.cached(0x1000'4000U),
          "the third evicts the line used longest ago");
    checkEq(r.chip.cachedLines(), std::size_t{2}, "two lines");
    for(std::uint32_t a = 0; a < 0x8000; a += 4) { static_cast<void>(r.rd(0x1000'0000U + a)); }
    checkEq(r.chip.cachedLines(), std::size_t{2048}, "at most 2048 lines (16 kB)");
    r.chip.watchdogReset();
    checkEq(r.chip.cachedLines(), std::size_t{0}, "a chip reset empties the cache");
}

void stagingWhileRoutine() {
    testCase(
      "target RAM written by the debugger while a routine runs: taken and counted [assumed: "
      "x2-rate]; the "
      "injected refusal");
    Rig r;
    r.timed();
    r.chip.startRoutine(Routine::rangeErase, {0x1'0000, 0x1'0000, 65536, 0xD8});
    for(std::uint32_t i = 0; i < 1024; ++i) { r.wr(stageAt + (4U * i), i); }
    checkEq(r.chip.ramWritesInRoutine, 4096U, "4 KiB written while the erase ran");
    checkEq(r.chip.sramWord(stageAt + 4092U), 1023U, "they arrived");
    r.chip.ramWritesFaultInRoutine = true;
    check(!r.chip.write32(stageAt, 7U),
          "injected: a bus fault for a RAM write while a routine runs");
    while(r.chip.routineRunning()) { r.chip.core.onPoll(); }
    check(r.chip.coreHalted(), "the erase returned to the stub");
}

std::vector<std::uint8_t> imageBlock() {
    // Table 487 with the IMAGE_DEF item of Table 492: header, 42h 01h flags (EXE 1, Arm, Secure 2: 0x1021), the last
    // item ffh with the other items' size 1, link 0 (a loop of one), footer
    return {0xD3, 0xDE, 0xFF, 0xFF, 0x42, 0x01, 0x21, 0x10, 0xFF, 0x01,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79, 0x35, 0x12, 0xAB};
}

void bootLooksForImage() {
    testCase(
      "the boot ROM looks for a block loop with an IMAGE_DEF in the first 4 kB (5.1.5.2, 5.9.1): "
      "an erased "
      "first sector boots nothing");
    Rig r;
    check(!r.chip.flashBoots(), "erased: no image");
    auto const block = imageBlock();
    std::ranges::copy(block, r.chip.flash.begin() + 0x100);
    check(r.chip.flashBoots(), "a block at 0x100: an image");
    r.chip.flash[0x100 + 16] = 0xFF;
    check(!r.chip.flashBoots(), "its footer broken: none");
    r.chip.flash[0x100 + 16] = 0x79;
    r.chip.flash[0x100 + 12] = 0x40;   // the link points 0x40 on, where no block is: no loop
    check(!r.chip.flashBoots(), "a loop that does not close: none");
    r.chip.flash[0x100 + 12] = 0x00;
    r.chip.flash[0x100 + 9]  = 0x02;   // the LAST item's size not the other items' (1)
    check(!r.chip.flashBoots(), "a LAST item with the wrong size: none");
    r.chip.flash[0x100 + 9] = 0x01;
    check(r.chip.flashBoots(), "repaired: an image");
    r.chip.flash[0x100 + 6] = 0x22;   // IMAGE_TYPE_DATA: not executable
    check(!r.chip.flashBoots(), "a data image: none");
    std::fill_n(r.chip.flash.begin(), 0x2000, std::uint8_t{0xFF});
    std::ranges::copy(block, r.chip.flash.begin() + 0x1000);
    check(!r.chip.flashBoots(), "a block behind the first 4 kB: none");
    // the chip's boot path with the search on: no image -> it stays in the ROM; an image -> it runs
    Rig b;
    b.chip.bootLooksForImage = true;
    b.chip.watchdogReset();
    check(b.chip.foundNoImage() && !b.chip.runsFirmware(),
          "erased flash: no image found, nothing runs");
    checkEq(b.chip.noImageBoots, 1U, "counted");
    std::ranges::copy(block, b.chip.flash.begin());
    b.chip.watchdogReset();
    check(b.chip.runsFirmware() && !b.chip.foundNoImage(), "an image: it runs");
}

void injected() {
    testCase(
      "injected: a routine ends in a fault, a byte the part programs wrong, a staged byte flipped "
      "on its way");
    {
        Rig r;
        for(std::uint32_t i = 0; i < 512; ++i) { r.chip.sram[stageAt - Chip::sramBase + i] = 0x11; }
        check(r.chip.callRoutine(Routine::rangeErase, {0, 4096, 4096, 0x20}), "erase");
        r.chip.faultingRoutine = Routine::rangeProgram;
        check(!r.chip.callRoutine(Routine::rangeProgram, {0, stageAt, 512, 0}),
              "it does not return");
        checkEq(r.chip.faults, 1U, "a fault: the core stalls in the ROM's handler");
        check(!r.chip.coreHalted(), "not halted at the stub");
        check(r.chip.flash[0] == 0x11 && r.chip.flash[256] == 0xFF,
              "half done: the first page of two");
    }
    {
        Rig r;
        for(std::uint32_t i = 0; i < 256; ++i) { r.chip.sram[stageAt - Chip::sramBase + i] = 0x3C; }
        check(r.chip.callRoutine(Routine::rangeErase, {0, 4096, 4096, 0x20}), "erase");
        r.chip.programmedWrong = 17U;
        check(r.chip.callRoutine(Routine::rangeProgram, {0, stageAt, 256, 0}), "program");
        check(r.chip.flash[17] != 0x3C && r.chip.flash[16] == 0x3C,
              "byte 17 wrong, its neighbour right");
    }
    {
        Rig r;
        r.chip.stagedFlip = stageAt + 5U;
        r.wr(stageAt + 4U, 0x4433'2211U);
        checkEq(r.chip.sramWord(stageAt + 4U),
                0x4433'2311U,
                "the byte at +5 arrived with bit 0 flipped");
        checkEq(r.chip.stagedFlips, 1U, "once");
        r.wr(stageAt + 4U, 0x4433'2211U);
        checkEq(r.chip.sramWord(stageAt + 4U), 0x4433'2211U, "the next write arrives right");
    }
    {
        Rig r;
        r.chip.neverReturns = Routine::rangeErase;
        check(!r.chip.callRoutine(Routine::rangeErase, {0, 4096, 4096, 0x20}, 200),
              "never returns");
        check(r.chip.routineRunning(), "still under way");
    }
}

void hungRoutineHalf() {
    testCase(
      "a routine that never returns, ended by the chip's reset (its watchdog's trigger): the pages "
      "it sent before "
      "stay [assumed: hang-half]");
    Rig r;
    r.chip.neverReturns = Routine::rangeProgram;
    for(std::uint32_t i = 0; i < 0x1000; ++i) { r.chip.sram[stageAt - Chip::sramBase + i] = 0x5A; }
    check(!r.chip.callRoutine(Routine::rangeProgram, {0x3'0000, stageAt, 0x1000, 0}, 50),
          "never returns");
    check(r.blank(0x3'0000, 0x1000), "nothing landed while it hangs");
    r.wr(0x400D'8000U, 1U << 31U);   // WATCHDOG CTRL.TRIGGER, bit 31 (RP2350 datasheet Table 1359)
    check(!r.blank(0x3'0000, 2048) && r.blank(0x3'0800, 2048),
          "behind the reset: its first half programmed");
}

}   // namespace

int main() {
    partRows();
    idThroughDirectMode();
    eraseByBlock();
    programRules();
    aliasOfSmallPart();
    cutErase();
    hungRoutineHalf();
    readModes();
    quadNeedsQe();
    xipCache();
    stagingWhileRoutine();
    bootLooksForImage();
    injected();
    return Kvasir::Test::finish();
}

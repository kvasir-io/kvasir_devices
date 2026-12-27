// The simulated RP2350's hash hardware (SimHash.hpp, SimRp2350.hpp) pinned to the datasheet's words and to what a chip
// read back, before any writer is tested against it: the SHA-256 core against FIPS 180-4's examples, the DMA sniffer's
// CRCs against Kvasir::Crc, the SHA-256 accelerator's registers (RP2350 datasheet 12.13, Tables 1389-1391) fed by DMA
// channel 0 paced by its DREQ (Table 1254: DREQ 54) from the flash and from SRAM, the channel's done state (Tables
// 1256-1259), what each costs in clk_sys cycles, and the faults the writer's tests inject.
#include "SimHash.hpp"
#include "SimRp2350.hpp"

#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kd/Check.hpp>
#include <kvasir/Util/Crc.hpp>
#include <span>
#include <string_view>
#include <vector>

namespace {

using Kvasir::Test::check;
using Kvasir::Test::checkEq;
using Kvasir::Test::checkNear;
using Kvasir::Test::testCase;
using Chip    = SwdSim::Rp2350Chip;
using Routine = Chip::Routine;
using Ns      = Chip::Nanoseconds;
namespace Sha = SwdSim::Sha256;

// DMA channel 0 and the sniffer (DS 12.6.10, Tables 1256-1259, 1287, 1288).
constexpr std::uint32_t chRead   = 0x5000'0000;
constexpr std::uint32_t chWrite  = 0x5000'0004;
constexpr std::uint32_t chCount  = 0x5000'0008;
constexpr std::uint32_t chCtrl   = 0x5000'000C;
constexpr std::uint32_t sniffCtl = 0x5000'0454;
constexpr std::uint32_t sniffDat = 0x5000'0458;
constexpr std::uint32_t busy     = 1U << 26U;
constexpr std::uint32_t readErr  = 1U << 30U;
constexpr std::uint32_t ahbErr   = 1U << 31U;
// The control words a chip took (a sniffed hash into one RAM word: EN, DATA_SIZE 2, INCR_READ, TREQ_SEL 63,
// IRQ_QUIET, SNIFF_EN; into SHA-256 WDATA: the same, TREQ_SEL 54, no SNIFF_EN).
constexpr std::uint32_t sniffWords = 0x02FE'0019;
constexpr std::uint32_t shaWords   = 0x00EC'0019;
// SHA-256 (Table 1389).
constexpr std::uint32_t shaCsr   = 0x400F'8000;
constexpr std::uint32_t shaWdata = 0x400F'8004;
constexpr std::uint32_t shaSum0  = 0x400F'8008;
// RESETS set / clear aliases (2.1.3) and the SHA256 bit (RESETS: RESET Register, bit 17).
constexpr std::uint32_t resetsSet   = 0x4002'2000;
constexpr std::uint32_t resetsClear = 0x4002'3000;
constexpr std::uint32_t resetSha    = 1U << 17U;
constexpr std::uint32_t sink        = 0x2000'2C00;
constexpr std::uint32_t padAt       = 0x2000'2C40;
constexpr std::uint32_t stageAt     = 0x2001'0000;

std::vector<std::uint8_t> bytesOf(std::string_view text) {
    std::vector<std::uint8_t> out{};
    for(char const c : text) { out.push_back(static_cast<std::uint8_t>(c)); }
    return out;
}

// A chip with its own clock: core 0 halted in a stub as a flashing debugger leaves it (Rp2350Chip::enterStub: the
// open() sequence of calls, DMA and SHA-256 out of reset, mode 0 at divisor 4).
struct Rig {
    Chip chip;
    Ns   now{};

    explicit Rig(std::size_t flashBytes = std::size_t{4} * 1024 * 1024) : chip(flashBytes) {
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

    // Routines and DMA sequences last their time by the chip's clock (the part at its typical times).
    void timed() {
        chip.routineTime = [this](Routine r, std::array<std::uint32_t, 4> const& a) {
            return chip.partTime(r, a);
        };
        chip.duringRoutine = [this](Routine, unsigned) { now += std::chrono::microseconds{100}; };
    }

    void trigger(std::uint32_t from,
                 std::uint32_t to,
                 std::uint32_t words,
                 std::uint32_t ctrl) {
        wr(chRead, from);
        wr(chWrite, to);
        wr(chCount, words);
        wr(chCtrl, ctrl);
    }

    // The channel's four registers once the chip's time has passed the sequence.
    std::array<std::uint32_t,
               4>
    settled() {
        now += chip.lastDmaTime + std::chrono::microseconds{1};
        return {rd(chRead), rd(chWrite), rd(chCount), rd(chCtrl)};
    }

    [[nodiscard]] double cyclesOfLastDma() const {
        return static_cast<double>(chip.lastDmaTime.count())
             * static_cast<double>(chip.clkSys().numerical_value_in(mp_units::si::hertz)) / 1e9;
    }

    void fill(std::uint32_t offset,
              std::size_t   bytes,
              std::uint8_t  seed) {
        for(std::size_t i = 0; i < bytes; ++i) {
            chip.flash[offset + i]
              = static_cast<std::uint8_t>((seed + (i * 13U) + (i >> 9U) + (i >> 3U)) & 0xFFU);
        }
    }

    [[nodiscard]] Sha::State sums() {
        Sha::State s{};
        for(std::uint32_t i = 0; i < 8; ++i) { s[i] = rd(shaSum0 + (4U * i)); }
        return s;
    }
};

void fipsExamples() {
    testCase(
      "the SHA-256 core: FIPS 180-4's initial value (5.3.3), constants (4.2.2) and NIST's two "
      "examples");
    static_assert(Sha::initial[0] == 0x6A09'E667U && Sha::initial[7] == 0x5BE0'CD19U, "5.3.3");
    static_assert(Sha::k[0] == 0x428A'2F98U && Sha::k[63] == 0xC671'78F2U, "4.2.2");
    // NIST "SHA256" example document (Cryptographic Standards and Guidelines, examples with intermediate values):
    // "One Block Message Sample" and "Two Block Message Sample", the message digests as printed
    checkEq(Sha::digest(bytesOf("abc")),
            Sha::State{0xBA78'16BF,
                       0x8F01'CFEA,
                       0x4141'40DE,
                       0x5DAE'2223,
                       0xB003'61A3,
                       0x9617'7A9C,
                       0xB410'FF61,
                       0xF200'15AD},
            "\"abc\"");
    checkEq(Sha::digest(bytesOf("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq")),
            Sha::State{0x248D'6A61,
                       0xD206'38B8,
                       0xE5C0'2693,
                       0x0C3E'6039,
                       0xA33C'E459,
                       0x64FF'2167,
                       0xF6EC'EDD4,
                       0x19DB'06C1},
            "the 448-bit message");
    // the one block of "abc" as printed there: W[0] = 61626380, W[15] = 00000018; the state after t = 0
    Sha::State h = Sha::initial;
    Sha::Block b{};
    b[0]  = 0x6162'6380U;
    b[15] = 0x0000'0018U;
    Sha::compress(h, b);
    checkEq(h, Sha::digest(bytesOf("abc")), "one compress of the padded block is the digest");
}

void paddingBlock() {
    testCase(
      "the padding block of a message of whole blocks (12.13.1): 80h, zeros, 8 n big endian - as "
      "RAM words");
    // a chip took these words (x0.py's sha_padding, read back): 64 KiB, 28 KiB and 412 KiB messages
    auto const unit = Sha::paddingWords(65536);
    checkEq(unit[0], 0x0000'0080U, "80h first");
    checkEq(unit[14], 0U, "the length's high word");
    checkEq(unit[15], 0x0000'0800U, "65536 x 8 = 80000h, bytes 00 08 00 00");
    checkEq(Sha::paddingWords(28672)[15], 0x0080'0300U, "28 KiB: 38000h bits");
    checkEq(Sha::paddingWords(421888)[15], 0x0080'3300U, "412 KiB: 338000h bits");
    // and the digest it gives is FIPS's for the message
    std::vector<std::uint8_t> msg(128);
    for(std::size_t i = 0; i < msg.size(); ++i) { msg[i] = static_cast<std::uint8_t>(i * 3U); }
    Sha::State h = Sha::initial;
    for(std::size_t block = 0; block < 2; ++block) {
        Sha::Block w{};
        for(std::size_t i = 0; i < 16; ++i) {
            std::size_t const at = (block * 64U) + (4U * i);
            w[i] = (std::uint32_t{msg[at]} << 24U) | (std::uint32_t{msg[at + 1U]} << 16U)
                 | (std::uint32_t{msg[at + 2U]} << 8U) | msg[at + 3U];
        }
        Sha::compress(h, w);
    }
    Sha::Block pad{};
    auto const words = Sha::paddingWords(128);
    for(std::size_t i = 0; i < 16; ++i) {
        pad[i] = Sha::byteSwap(words[i]);
    }   // BSWAP as the block does it
    Sha::compress(h, pad);
    checkEq(h, Sha::digest(msg), "blocks + padding block = the digest");
}

void snifferCalcs() {
    testCase(
      "the sniffer's calculations (Table 1287) against Kvasir::Crc: CALC 1 + OUT_REV + OUT_INV = "
      "zlib");
    std::vector<std::uint8_t> data(64);
    for(std::size_t i = 0; i < data.size(); ++i) {
        data[i] = static_cast<std::uint8_t>(0xA5U ^ (i * 29U));
    }
    auto const words = [&data](auto&& feedOne) {
        for(std::size_t i = 0; i < data.size(); i += 4U) {
            feedOne(std::uint32_t{data[i]} | (std::uint32_t{data[i + 1U]} << 8U)
                    | (std::uint32_t{data[i + 2U]} << 16U) | (std::uint32_t{data[i + 3U]} << 24U));
        }
    };
    auto const bytes = std::as_bytes(std::span{data});
    // the setting of chip_rp_common's Sniff::crc32(): CALC 1 (crc32r), OUT_REV, OUT_INV, seed all ones
    std::uint32_t const zlibCtrl = 0x0C21U;
    std::uint32_t       state    = 0xFFFF'FFFFU;
    words([&](std::uint32_t w) { state = SwdSim::Sniff::feed(state, zlibCtrl, w, 4); });
    checkEq(SwdSim::Sniff::presented(state, zlibCtrl),
            Kvasir::Crc::Crc32::compute(bytes),
            "words: zlib");
    state = 0xFFFF'FFFFU;
    for(std::uint8_t const b : data) { state = SwdSim::Sniff::feed(state, zlibCtrl, b, 1); }
    checkEq(SwdSim::Sniff::presented(state, zlibCtrl),
            Kvasir::Crc::Crc32::compute(bytes),
            "bytes: zlib too");
    // CALC 0 (MSB first) over words with SNIFF_CTRL.BSWAP: the bytes in address order MSB first = CRC-32/BZIP2 with
    // OUT_INV, CRC-32/MPEG-2 without
    std::uint32_t const bzip2 = 0x0801U | (1U << 9U);
    state                     = 0xFFFF'FFFFU;
    words([&](std::uint32_t w) { state = SwdSim::Sniff::feed(state, bzip2, w, 4); });
    checkEq(SwdSim::Sniff::presented(state, bzip2),
            Kvasir::Crc::Engine<Kvasir::Crc::Presets::crc32Bzip2, 16>::compute(bytes),
            "CALC 0 + BSWAP + OUT_INV: BZIP2");
    checkEq(SwdSim::Sniff::presented(state, 0x0001U | (1U << 9U)),
            Kvasir::Crc::Engine<Kvasir::Crc::Presets::crc32Mpeg2, 16>::compute(bytes),
            "the same register without OUT_INV: MPEG-2");
    // SUM (15): a 32-bit addition
    std::uint32_t const sumCtrl = 0x01E1U;
    std::uint32_t       sum     = 0;
    std::uint32_t       expect  = 0;
    words([&](std::uint32_t w) {
        sum = SwdSim::Sniff::feed(sum, sumCtrl, w, 4);
        expect += w;
    });
    checkEq(sum, expect, "SUM");
    // CALC 2 (CRC-16-CCITT, MSB first) seeded FFFFh over bytes: CRC-16/IBM-3740 in the low half (where the 16-bit
    // result sits in the 32-bit register is not stated: the model keeps the high half as it was)
    std::uint32_t const crc16 = 0x0041U;
    state                     = 0xFFFFU;
    for(std::uint8_t const b : data) { state = SwdSim::Sniff::feed(state, crc16, b, 1); }
    checkEq(
      state & 0xFFFFU,
      std::uint32_t{Kvasir::Crc::Engine<Kvasir::Crc::Presets::crc16Ibm3740, 16>::compute(bytes)},
      "CALC 2: CCITT (IBM-3740)");
    // CALC 3 (the data bit reversed) seeded 0 over bytes, the result reversed: CRC-16/KERMIT (reflected in and out)
    std::uint32_t const crc16r = 0x0061U;
    state                      = 0;
    for(std::uint8_t const b : data) { state = SwdSim::Sniff::feed(state, crc16r, b, 1); }
    checkEq(
      SwdSim::Sniff::reverseBits(state & 0xFFFFU, 16),
      std::uint32_t{Kvasir::Crc::Engine<Kvasir::Crc::Presets::crc16Kermit, 16>::compute(bytes)},
      "CALC 3: KERMIT");
    // CALC 14 (EVEN): "XOR reduction over all data. == 1 if the total 1 population count is odd"
    std::uint32_t const even   = 0x01C1U;
    std::uint32_t       parity = 0;
    unsigned            ones   = 0;
    words([&](std::uint32_t w) {
        parity = SwdSim::Sniff::feed(parity, even, w, 4);
        ones += static_cast<unsigned>(std::popcount(w));
    });
    checkEq(parity, ones & 1U, "EVEN: the population count's parity");
    checkEq(SwdSim::Sniff::feed(0, even, 0x0000'0007U, 4), 1U, "three ones: 1");
}

void snifferOverFlash() {
    testCase(
      "a sniffed DMA read of a flash sector: zlib's CRC-32 in SNIFF_DATA, the channel's done state "
      "(the order a chip was driven in)");
    Rig r;
    r.timed();
    r.fill(0, 4096, 7);
    // SNIFF_DATA through the output stage (Table 1287: OUT_INV / OUT_REV on read): the seed reads as written under
    // the reset SNIFF_CTRL, as 0 once OUT_INV and OUT_REV are set (a chip read both)
    r.wr(sniffDat, 0xFFFF'FFFFU);
    checkEq(r.rd(sniffDat), 0xFFFF'FFFFU, "the seed under the reset SNIFF_CTRL");
    r.wr(sniffCtl, 0x0C21U);
    checkEq(r.rd(sniffCtl), 0x0C21U, "SNIFF_CTRL as written");
    checkEq(r.rd(sniffDat), 0U, "the seed through OUT_REV and OUT_INV");
    r.wr(chRead, 0x1000'0000U);
    r.wr(chWrite, sink);
    r.wr(chCount, 1024);
    checkEq(r.rd(chCount),
            0U,
            "TRANS_COUNT reads the live count: 0 before the trigger (Table 1258)");
    r.wr(chCtrl, sniffWords);
    checkEq(r.rd(chCtrl), sniffWords | busy, "BUSY in the read back while it runs");
    checkEq(r.rd(chCount), 1024U, "the live count");
    auto const done = r.settled();
    checkEq(done,
            std::array<std::uint32_t, 4>{0x1000'1000U, sink, 0U, sniffWords},
            "done: READ_ADDR at the end, WRITE_ADDR fixed, TRANS_COUNT 0, BUSY 0, no error");
    std::span const sector{r.chip.flash.data(), 4096};
    checkEq(r.rd(sniffDat),
            Kvasir::Crc::Crc32::compute(std::as_bytes(sector)),
            "zlib's CRC-32 of the sector");
    // 03h at divisor 4 cost a chip 32.63 clk_sys cycles a byte (133669 a sector)
    checkNear(r.cyclesOfLastDma() / 4096.0, 32.63, 0.33, "cycles a byte, 03h at divisor 4");
    // the same sector again comes from the XIP cache: 1294 cycles on the chip
    r.trigger(0x1000'0000U, sink, 1024, sniffWords);
    static_cast<void>(r.settled());
    checkNear(r.cyclesOfLastDma(), 1294.0, 70.0, "a cached sector");
    // CALC 0 instead (SNIFF_CTRL 1, a measuring stage's setting): not zlib's
    r.wr(sniffDat, 0xFFFF'FFFFU);
    r.wr(sniffCtl, 1U);
    r.trigger(0x1000'0000U, sink, 1024, sniffWords);
    static_cast<void>(r.settled());
    check(r.rd(sniffDat) != Kvasir::Crc::Crc32::compute(std::as_bytes(sector)),
          "CALC 0 is not zlib's");
    // a transfer without SNIFF_EN leaves SNIFF_DATA alone, one on another channel too (DMACH)
    r.wr(sniffDat, 0x1234'5678U);
    r.wr(sniffCtl, 0x0C21U);
    std::uint32_t const before = r.rd(sniffDat);
    r.trigger(0x1000'0000U, sink, 1024, sniffWords & ~(1U << 25U));
    static_cast<void>(r.settled());
    checkEq(r.rd(sniffDat), before, "no SNIFF_EN: unchanged");
    r.wr(sniffCtl, 0x0C21U | (3U << 1U));
    r.trigger(0x1000'0000U, sink, 1024, sniffWords);
    static_cast<void>(r.settled());
    r.wr(sniffCtl, 0x0C21U);
    checkEq(r.rd(sniffDat), before, "DMACH 3: channel 0 not observed");
    // the channel's BSWAP (CTRL bit 24) and the sniffer's: "if CTRL_BSWAP and SNIFF_CTRL_BSWAP are both enabled, their
    // effects cancel from the sniffer's point of view" (Table 1287); the channel's alone is not zlib's
    r.wr(sniffDat, 0xFFFF'FFFFU);
    r.wr(sniffCtl, 0x0C21U | (1U << 9U));
    r.trigger(0x1000'0000U, sink, 1024, sniffWords | (1U << 24U));
    static_cast<void>(r.settled());
    checkEq(r.rd(sniffDat),
            Kvasir::Crc::Crc32::compute(std::as_bytes(sector)),
            "both swaps: zlib's");
    checkEq(r.chip.sramWord(sink),
            Sha::byteSwap(std::uint32_t{sector[4092]} | (std::uint32_t{sector[4093]} << 8U)
                          | (std::uint32_t{sector[4094]} << 16U)
                          | (std::uint32_t{sector[4095]} << 24U)),
            "the word written swapped");
    r.wr(sniffDat, 0xFFFF'FFFFU);
    r.wr(sniffCtl, 0x0C21U);
    r.trigger(0x1000'0000U, sink, 1024, sniffWords | (1U << 24U));
    static_cast<void>(r.settled());
    check(r.rd(sniffDat) != Kvasir::Crc::Crc32::compute(std::as_bytes(sector)),
          "the channel's swap alone: not");
}

void readModeCosts() {
    testCase(
      "what a read of the flash costs under the ROM's read modes: a chip's cycles a byte within 1 "
      "%");

    struct Row {
        std::uint32_t mode;
        std::uint32_t divisor;
        double        crc;   // cycles a byte, CRC-32 of a 64 KiB unit (a chip, cache flushed)
        double        sha;   // and SHA-256 of it
    };

    // as measured on a chip: 03h 4 and 2, 0Bh 2, BBh 2, EBh 4 and 2
    std::array const rows{
      Row{0, 4, 32.63, 35.60},
      Row{0, 2, 16.69, 18.71},
      Row{1, 2, 16.71, 18.96},
      Row{2, 2,  8.68, 10.46},
      Row{3, 4,  8.59, 10.85},
      Row{3, 2,  4.67,  6.34}
    };
    for(Row const& row : rows) {
        Rig r;
        r.timed();
        r.fill(0x2'0000, 65536, 3);
        check(r.chip.callRoutine(Routine::selectXipReadMode, {row.mode, row.divisor, 0, 0}),
              "read mode");
        check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
        r.wr(sniffDat, 0xFFFF'FFFFU);
        r.wr(sniffCtl, 0x0C21U);
        r.trigger(0x1002'0000U, sink, 16384, sniffWords);
        static_cast<void>(r.settled());
        checkEq(r.rd(sniffDat),
                Kvasir::Crc::Crc32::compute(
                  std::as_bytes(std::span{r.chip.flash.data() + 0x2'0000, 65536})),
                "zlib's in every mode");
        checkNear(r.cyclesOfLastDma() / 65536.0, row.crc, row.crc * 0.01, "CRC-32 cycles a byte");
        check(r.chip.callRoutine(Routine::flushCache, {}), "flush");
        r.wr(shaCsr, 0x1201U);
        r.trigger(0x1002'0000U, shaWdata, 16384, shaWords);
        static_cast<void>(r.settled());
        // the model: the read + 121 cycles a block (12.13.2: 64 for the writes, 57 for the digest) - a chip took
        // 1.7 - 3.0 cycles a byte more than the read, this model 1.89: within 4 %
        checkNear(r.cyclesOfLastDma() / 65536.0, row.sha, row.sha * 0.04, "SHA-256 cycles a byte");
    }
}

void shaFromFlash() {
    testCase(
      "SHA-256 of a flash unit by the accelerator, the padding block from RAM (as on a chip): "
      "SUM0..7");
    Rig r;
    r.timed();
    r.fill(0, 65536, 11);
    checkEq(r.rd(shaCsr),
            0x0000'1206U,
            "CSR out of reset: BSWAP, DMA_SIZE 2, SUM_VLD, WDATA_RDY (Table 1390)");
    r.wr(shaCsr, 0x1201U);
    checkEq(r.rd(shaCsr), 0x0000'1206U, "START forces WDATA_RDY and SUM_VLD high, reads as 0");
    r.trigger(0x1000'0000U, shaWdata, 16384, shaWords);
    checkEq(r.rd(chCtrl), shaWords | busy, "BUSY while it runs");
    checkEq(r.settled(),
            std::array<std::uint32_t, 4>{0x1001'0000U, shaWdata, 0U, shaWords},
            "the message's channel done");
    auto const pad = Sha::paddingWords(65536);
    for(std::uint32_t i = 0; i < 16; ++i) { r.wr(padAt + (4U * i), pad[i]); }
    r.trigger(padAt, shaWdata, 16, shaWords);
    checkEq(r.settled(),
            std::array<std::uint32_t, 4>{padAt + 64U, shaWdata, 0U, shaWords},
            "the padding block");
    checkEq(r.rd(shaCsr), 0x0000'1206U, "SUM_VLD, WDATA_RDY, no ERR_WDATA_NOT_RDY");
    checkEq(r.sums(),
            Sha::digest(std::span{r.chip.flash.data(), 65536}),
            "SUM0..7 = SHA-256 of the unit");
    checkEq(r.chip.shaBlocks, 1025U, "1024 blocks of the message and the padding block");
    checkNear(r.cyclesOfLastDma(),
              121.0,
              6.0,
              "the padding block from RAM: one block, 121 cycles (12.13.2)");
    // RAM, 64 KiB: 124 cycles a block on a chip, 121 here
    for(std::uint32_t i = 0; i < 16384; ++i) {
        r.wr(stageAt + (4U * i), (i * 0x9E37'79B9U) ^ 0x5555'AAAAU);
    }
    r.wr(shaCsr, 0x1201U);
    r.trigger(stageAt, shaWdata, 16384, shaWords);
    static_cast<void>(r.settled());
    checkNear(r.cyclesOfLastDma() / 1024.0, 121.0, 5.0, "RAM: cycles a block");
    r.trigger(padAt, shaWdata, 16, shaWords);
    static_cast<void>(r.settled());
    checkEq(r.sums(),
            Sha::digest(std::span{r.chip.sram.data() + (stageAt - Chip::sramBase), 65536}),
            "SUM0..7 of the RAM");
    // a message of one block and its padding block works like any other
    r.wr(shaCsr, 0x1201U);
    r.trigger(stageAt, shaWdata, 16, shaWords);
    static_cast<void>(r.settled());
    auto const pad64 = Sha::paddingWords(64);
    for(std::uint32_t i = 0; i < 16; ++i) { r.wr(padAt + (4U * i), pad64[i]); }
    r.trigger(padAt, shaWdata, 16, shaWords);
    static_cast<void>(r.settled());
    checkEq(r.sums(),
            Sha::digest(std::span{r.chip.sram.data() + (stageAt - Chip::sramBase), 64}),
            "64 bytes");
    // the same 64 bytes by byte transfers with DMA_SIZE 0: "DMAing the same buffer with different transfer sizes
    // always gives the same result" (Table 1390, BSWAP)
    r.wr(shaCsr, 0x1001U);
    r.trigger(stageAt, shaWdata, 64, (shaWords & ~(3U << 2U)));
    static_cast<void>(r.settled());
    r.trigger(padAt, shaWdata, 64, (shaWords & ~(3U << 2U)));
    static_cast<void>(r.settled());
    checkEq(r.sums(),
            Sha::digest(std::span{r.chip.sram.data() + (stageAt - Chip::sramBase), 64}),
            "by bytes");
    // a halfword behind a byte takes the shift register to 24 bits, the next one past 32: dropped (12.13.3)
    r.wr(shaCsr, 0x1101U);
    unsigned const dropped = r.chip.shaDroppedWrites;
    r.trigger(stageAt, shaWdata, 1, (shaWords & ~(3U << 2U)));
    static_cast<void>(r.settled());
    r.trigger(stageAt, shaWdata, 2, (shaWords & ~(3U << 2U)) | (1U << 2U));
    static_cast<void>(r.settled());
    checkEq(r.chip.shaDroppedWrites, dropped + 1U, "the second halfword dropped");
}

void shaByTheDebugger() {
    testCase(
      "WDATA written by the bus: SUM_VLD low from the first write, WDATA_RDY low 57 cycles behind "
      "a block, "
      "ERR_WDATA_NOT_RDY for a write then (Table 1390)");
    Rig r;
    r.timed();
    r.wr(shaCsr, 0x1201U);
    r.wr(shaWdata,
         0x6162'6380U ^ 0U);   // "abc" + 80h as one little-endian word would be 0x80636261: BSWAP
    checkEq(r.rd(shaCsr) & 0x6U, 0x2U, "SUM_VLD low behind the first write, WDATA_RDY high");
    for(unsigned i = 1; i < 16; ++i) { r.wr(shaWdata, i == 15 ? 0x1800'0000U : 0U); }
    checkEq(r.rd(shaCsr) & 0x6U, 0U, "the block is digested: neither flag");
    r.wr(shaWdata, 0x1111'1111U);
    checkEq(r.rd(shaCsr) & 0x10U, 0x10U, "a write while not ready: ERR_WDATA_NOT_RDY");
    r.now += std::chrono::microseconds{57 * 1'000'000 / 10'000'000
                                       + 2};   // 57 cycles at clk_sys < 10.9 MHz
    checkEq(r.rd(shaCsr) & 0x16U, 0x16U, "57 cycles later: SUM_VLD, WDATA_RDY, the error kept");
    r.wr(shaCsr, 0x1010U);
    checkEq(r.rd(shaCsr) & 0x10U, 0U, "written 1: cleared (WC)");
    r.wr(shaCsr, 0x1100U);
    checkEq(r.rd(shaCsr) & 0x300U, 0x100U, "DMA_SIZE as written (Table 1390, RW)");
    r.wr(shaCsr, 0x1200U);
    // the 57 cycles by the chip's clock: not ready one cycle before, ready one after
    {
        Rig t;
        t.timed();
        double const cycle
          = 1e9 / static_cast<double>(t.chip.clkSys().numerical_value_in(mp_units::si::hertz));
        t.wr(shaCsr, 0x1201U);
        for(unsigned i = 0; i < 16; ++i) { t.wr(shaWdata, 0U); }
        Ns const block = t.now;
        t.now          = block + Ns{static_cast<std::int64_t>(56.0 * cycle)};
        checkEq(t.rd(shaCsr) & 0x2U, 0U, "56 cycles behind the block: WDATA_RDY low");
        t.now = block + Ns{static_cast<std::int64_t>(58.0 * cycle) + 1};
        checkEq(t.rd(shaCsr) & 0x2U, 0x2U, "58 cycles behind: high");
    }
    // BSWAP 1 (reset) with the bytes 61 62 63 80 written as the word 0x80636261: "abc" in the SHA's big-endian word
    r.wr(shaCsr, 0x1201U);
    r.wr(shaWdata, 0x8063'6261U);
    for(unsigned i = 1; i < 16; ++i) { r.wr(shaWdata, i == 15 ? 0x1800'0000U : 0U); }
    r.now += std::chrono::microseconds{10};
    checkEq(r.sums(), Sha::digest(bytesOf("abc")), "\"abc\" by sixteen word writes, BSWAP 1");
    // BSWAP 0: the words go in as written
    r.wr(shaCsr, 0x0201U);
    r.wr(shaWdata, 0x6162'6380U);
    for(unsigned i = 1; i < 16; ++i) { r.wr(shaWdata, i == 15 ? 0x18U : 0U); }
    r.now += std::chrono::microseconds{10};
    checkEq(r.sums(), Sha::digest(bytesOf("abc")), "\"abc\" with BSWAP 0, big-endian words");
}

void dmaCopyPaths() {
    testCase(
      "channel 0 as a copy: from the uncached XIP window, from the ROM, and with INCR_READ clear "
      "(Table 1259)");
    Rig r;
    r.fill(0, 64, 9);
    std::uint32_t const copyWords
      = (sniffWords & ~(1U << 25U)) | (1U << 6U);   // no SNIFF_EN, INCR_WRITE
    r.trigger(0x1400'0000U, sink, 4, copyWords);    // XIP_NOCACHE_NOALLOC (4.4)
    auto const done = r.settled();
    checkEq(done[3] & (busy | ahbErr), 0U, "the uncached window: done, no error");
    for(std::uint32_t i = 0; i < 4; ++i) {
        checkEq(r.chip.sramWord(sink + (4U * i)),
                r.rd(0x1400'0000U + (4U * i)),
                "the uncached window's words");
    }
    r.trigger(0x0000'0000U, sink, 4, copyWords);   // the boot ROM (2.2)
    static_cast<void>(r.settled());
    for(std::uint32_t i = 0; i < 4; ++i) {
        checkEq(r.chip.sramWord(sink + (4U * i)), r.rd(4U * i), "the ROM's words");
    }
    r.wr(stageAt, 0x1234'5678U);
    r.wr(stageAt + 4U, 0x9ABC'DEF0U);
    r.trigger(stageAt,
              sink,
              4,
              copyWords & ~(1U << 4U));   // INCR_READ clear: the same word four times
    auto const fixed = r.settled();
    checkEq(fixed[0], stageAt, "READ_ADDR not advanced");
    for(std::uint32_t i = 0; i < 4; ++i) {
        checkEq(r.chip.sramWord(sink + (4U * i)), 0x1234'5678U, "one word");
    }
    checkNear(r.cyclesOfLastDma(), 8.0, 1.0, "SRAM to SRAM: two cycles a word");
    unsigned const copies = r.chip.dmaCopies;
    r.trigger(stageAt, sink, 4, sniffWords);   // into one word (INCR_WRITE clear): not a copy
    static_cast<void>(r.settled());
    checkEq(r.chip.dmaCopies, copies, "a sequence into one word is not counted as a copy");
    checkEq(r.chip.dmaSequences >= 4U, true, "but as a sequence");
}

void shaInReset() {
    testCase(
      "SHA-256 held in reset (RESETS bit 17) takes nothing and shows nothing; out of it, reset "
      "values");
    Rig r;
    r.wr(resetsSet, resetSha);
    checkEq(r.rd(shaCsr), 0U, "CSR in reset");
    r.wr(shaCsr, 0x1201U);
    r.wr(shaWdata, 1U);
    r.wr(resetsClear, resetSha);
    checkEq(r.rd(shaCsr), 0x0000'1206U, "reset values behind the release");
    checkEq(r.chip.shaBlocks, 0U, "nothing digested");
    // a digest, then the block put in reset and out again: SUM0-7 back to 0 (Tables 1392-1399), the sniffer too
    for(unsigned i = 0; i < 16; ++i) { r.wr(shaWdata, i); }
    check(r.rd(shaSum0) != 0U, "a digest in SUM0");
    r.wr(sniffDat, 0x1234'5678U);
    r.wr(resetsSet, resetSha | (1U << 2U));
    r.wr(resetsClear, resetSha | (1U << 2U));
    checkEq(r.rd(shaSum0), 0U, "SUM0 0 behind a reset");
    checkEq(r.rd(sniffDat), 0U, "SNIFF_DATA 0 behind the DMA's reset (Table 1288: reset 0)");
    // the same by a watchdog reset (every block held)
    Rig w;
    for(unsigned i = 0; i < 16; ++i) { w.wr(shaWdata, i); }
    w.chip.watchdogReset();
    w.wr(resetsClear, resetSha);
    checkEq(w.rd(shaSum0), 0U, "SUM0 0 behind a watchdog reset");
}

void dreqNever() {
    testCase("injected: the SHA-256 DREQ never comes - the channel stays BUSY with its count");
    Rig r;
    r.timed();
    r.chip.shaDreqNever = true;
    r.wr(shaCsr, 0x1201U);
    r.trigger(0x1000'0000U, shaWdata, 16384, shaWords);
    r.now += std::chrono::seconds{1};
    checkEq(r.rd(chCtrl) & busy, busy, "BUSY a second later");
    checkEq(r.rd(chCount), 16384U, "nothing transferred");
    checkEq(r.rd(chRead), 0x1000'0000U, "READ_ADDR where it began");
    // the same with the accelerator held in reset: no DREQ either
    Rig h;
    h.timed();
    h.wr(resetsSet, resetSha);
    h.trigger(0x1000'0000U, shaWdata, 16, shaWords);
    h.now += std::chrono::seconds{1};
    checkEq(h.rd(chCtrl) & busy, busy, "a block in reset asks for nothing");
    // a TREQ this model has no source for (0: PIO0_TX0) paces nothing either
    Rig p;
    p.timed();
    p.trigger(stageAt, sink, 16, (sniffWords & ~(0x3FU << 17U)));
    p.now += std::chrono::seconds{1};
    checkEq(p.rd(chCtrl) & busy, busy, "TREQ 0: BUSY");
}

void busFaultWhileRoutine() {
    testCase(
      "a DMA read of the XIP window while a routine has the QMI in direct mode: a bus error "
      "(5.4.8.10), the "
      "channel halted, READ_ERROR and AHB_ERROR (Table 1259); a RAM read meanwhile is right");
    Rig r;
    r.timed();
    r.fill(0, 8192, 5);
    r.wr(sniffDat, 0xFFFF'FFFFU);
    r.wr(sniffCtl, 0x0C21U);
    r.trigger(0x1000'0000U, sink, 1024, sniffWords);
    r.chip.startRoutine(Routine::rangeErase, {0x1000, 4096, 4096, 0x20});
    check(r.chip.routineRunning(), "the erase runs");
    auto const ch = r.settled();
    checkEq(ch[3] & (busy | readErr | ahbErr), readErr | ahbErr, "halted with READ_ERROR");
    check(ch[2] != 0U, "TRANS_COUNT not 0");
    check(ch[0] != 0x1000'1000U, "READ_ADDR not at the end");
    r.wr(chCtrl, sniffWords | readErr);
    checkEq(r.rd(chCtrl) & (readErr | ahbErr),
            0U,
            "READ_ERROR written 1: cleared, AHB_ERROR with it");
    // the RAM path at the same time (staged data hashed while the routine runs)
    for(std::uint32_t i = 0; i < 1024; ++i) { r.wr(stageAt + (4U * i), i * 77U); }
    r.wr(sniffDat, 0xFFFF'FFFFU);
    r.trigger(stageAt, sink, 1024, sniffWords);
    auto const ram = r.settled();
    checkEq(ram[3] & (busy | ahbErr), 0U, "RAM: no error");
    checkEq(r.rd(sniffDat),
            Kvasir::Crc::Crc32::compute(
              std::as_bytes(std::span{r.chip.sram.data() + (stageAt - Chip::sramBase), 4096})),
            "RAM hashed right while the erase runs");
    check(r.chip.ramWritesInRoutine >= 4096U,
          "the staging writes were counted as made during a routine");
    // a write the bus does not take (the ROM): WRITE_ERROR, AHB_ERROR, halted
    r.trigger(stageAt, 0x0000'1000U, 4, sniffWords | (1U << 6U));
    auto const rom = r.settled();
    checkEq(rom[3] & (busy | (1U << 29U) | ahbErr), (1U << 29U) | ahbErr, "WRITE_ERROR");
}

}   // namespace

int main() {
    fipsExamples();
    paddingBlock();
    snifferCalcs();
    snifferOverFlash();
    readModeCosts();
    shaFromFlash();
    shaByTheDebugger();
    dmaCopyPaths();
    shaInReset();
    dreqNever();
    busFaultWhileRoutine();
    return Kvasir::Test::finish();
}

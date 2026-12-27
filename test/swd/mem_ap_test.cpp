// Kvasir::Swd::MemAp (src/kvasir/Swd/MemAp.hpp) against the simulated target (SimTarget.hpp): words in runs across the
// 1 KiB boundaries of the address increment, bytes at odd addresses in their byte lanes, one word sampled in place, and
// runs taken up again where a busy target or a damaged word stopped them - every word once, none twice.
#include "SimTarget.hpp"

#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <kd/Check.hpp>
#include <kvasir/Swd/Dap.hpp>
#include <kvasir/Swd/MemAp.hpp>
#include <optional>
#include <set>
#include <span>
#include <utility>
#include <vector>

namespace {

using Kvasir::Swd::Dap;
using Kvasir::Swd::Error;
using Kvasir::Swd::MemAp;
using Kvasir::Test::check;
using Kvasir::Test::checkEq;
using Kvasir::Test::testCase;

constexpr std::uint32_t apBase  = 0x0000'2000;
constexpr std::uint32_t ramBase = 0x2000'0000;
constexpr std::size_t   ramSize = 0x2000;

std::uint32_t pattern(std::uint32_t index) { return 0x9E37'79B9U * (index + 1U); }

struct Bench {
    SwdSim::Ram                           ram{ramBase, ramSize};
    SwdSim::MemoryAccessPort<SwdSim::Ram> port{ram};
    SwdSim::Target                        target{};
    Dap<SwdSim::Target>                   dap{target};
    MemAp<Dap<SwdSim::Target>>            memory{dap, apBase};

    Bench() {
        target.add(apBase, port);
        for(std::uint32_t i = 0; i < ramSize / 4U; ++i) {
            ram.setWord(ramBase + (4U * i), pattern(i));
        }
        check(dap.attach(true).has_value(), "the attach");
    }

    [[nodiscard]] bool reads(std::uint32_t address,
                             std::size_t   count) {
        std::vector<std::uint32_t> words(count);
        if(!memory.read(address, words)) { return false; }
        for(std::size_t i = 0; i < count; ++i) {
            if(words[i] != pattern(((address - ramBase) / 4U) + static_cast<std::uint32_t>(i))) {
                return false;
            }
        }
        return true;
    }
};

// A word that counts its reads: what a sampled register looks like from outside.
class Counter {
public:
    std::optional<std::uint8_t> readByte(std::uint32_t address) {
        if((address & 3U) == 0) { latched_ = count_++; }
        return static_cast<std::uint8_t>(latched_ >> (8U * (address & 3U)));
    }

    static bool writeByte(std::uint32_t,
                          std::uint8_t) {
        return false;
    }

private:
    std::uint32_t count_{1000};
    std::uint32_t latched_{};
};

void words() {
    testCase("words: a run across 1 KiB boundaries, TAR written at each");
    Bench b;
    check(b.reads(ramBase + 0x3F0, 700), "700 words from 0x3F0, in order");
    // 0x3F0..0x400 (4 words), then 0x400, 0x800, 0xC00 (the last 184 words)
    checkEq(b.port.tarWrites, 4, "TAR once per 1 KiB span");
    checkEq(b.port.cswWrites, 1, "CSW once");
    check(!b.port.cswDamaged, "CSW's other bits written back as found");

    testCase("words: the address is remembered inside a span");
    auto const tars = b.port.tarWrites;
    auto const one  = b.memory.read32(ramBase + 0x100);
    auto const two  = b.memory.read32(ramBase + 0x104);
    check(one.has_value() && two.has_value() && *one == pattern(0x40) && *two == pattern(0x41),
          "two words one behind the other");
    checkEq(b.port.tarWrites - tars, 1, "TAR written for the first only");
    auto const last = b.memory.read32(ramBase + 0x3FC);
    auto const next = b.memory.read32(ramBase + 0x400);
    check(last.has_value() && next.has_value() && *last == pattern(0xFF) && *next == pattern(0x100),
          "the last word of a span and the first of the next");
    checkEq(b.port.tarWrites - tars, 3, "TAR written again behind the boundary");

    testCase("words: written in runs, across the boundaries");
    std::vector<std::uint32_t> out(600);
    for(std::uint32_t i = 0; i < out.size(); ++i) { out[i] = ~pattern(i); }
    check(b.memory.write(ramBase + 0x7E0, out).has_value(), "600 words written from 0x7E0");
    bool right = true;
    for(std::uint32_t i = 0; i < out.size(); ++i) {
        right = right && b.ram.word(ramBase + 0x7E0 + (4U * i)) == ~pattern(i);
    }
    check(right, "all in memory");
    check(b.ram.word(ramBase + 0x7DC) == pattern(0x1F7)
            && b.ram.word(ramBase + 0x7E0 + (4U * 600U)) == pattern(0x1F8 + 600U),
          "the words on both sides untouched");
    check(b.memory.write32(ramBase, 0xCAFE'F00D).has_value() && b.ram.word(ramBase) == 0xCAFE'F00DU,
          "one word written");
    check(!b.port.cswDamaged, "CSW's other bits still as found");
}

void bytes() {
    testCase("bytes: an odd address and an odd length, in their byte lanes");
    Bench                     b;
    std::array<std::byte, 11> out{};
    for(std::size_t i = 0; i < out.size(); ++i) { out[i] = static_cast<std::byte>(0xA0U + i); }
    std::uint32_t const at = ramBase + 0x3FD;   // 3 bytes, then two words across the 1 KiB boundary
    std::vector<std::uint8_t> const before = b.ram.bytes();
    check(b.memory.writeBytes(at, out).has_value(), "11 bytes written");
    bool right = true;
    for(std::size_t i = 0; i < b.ram.bytes().size(); ++i) {
        std::size_t const  first = at - ramBase;
        std::uint8_t const want  = i >= first && i < first + out.size()
                                   ? static_cast<std::uint8_t>(0xA0U + (i - first))
                                   : before[i];
        right                    = right && b.ram.bytes()[i] == want;
    }
    check(right, "exactly those 11 bytes changed");
    std::array<std::byte, 11> in{};
    check(b.memory.readBytes(at, in).has_value() && in == out, "and read back");

    testCase("bytes: fewer than a word, inside one");
    std::array<std::byte, 2> two{};
    check(b.memory.readBytes(ramBase + 0x401, two).has_value()
            && two[0] == static_cast<std::byte>(0xA4U) && two[1] == static_cast<std::byte>(0xA5U),
          "two bytes from the middle of a word");

    testCase("bytes: a large block goes as words");
    std::vector<std::byte> block(5000);
    auto const             reads = b.port.memoryReads;
    check(b.memory.readBytes(ramBase + 0x800, block).has_value(), "5000 bytes read");
    right = true;
    for(std::size_t i = 0; i < block.size(); ++i) {
        right = right && block[i] == static_cast<std::byte>(b.ram.bytes()[0x800 + i]);
    }
    check(right, "all of them right");
    checkEq(b.port.memoryReads - reads, 1250, "1250 word accesses, no byte access");
    check(!b.port.cswDamaged, "CSW's other bits as found, through the size changes");
}

// A clock for a Dap from the simulated link's own time, one period of its fastest clock 20 ns (50 MHz).
struct LinkClock {
    SwdSim::Target const& target;

    [[nodiscard]] std::chrono::nanoseconds now() const {
        return std::chrono::nanoseconds{20 * target.elapsed()};
    }
};

// The RP2350's flash as its boot ROM's serial mode leaves it for a debugger (03h at clk_sys / 12 on the ring
// oscillator, datasheet 5.4.8.6, 8.1.2.2), behind its XIP cache of 8-byte lines (4.4.1.1): a read that misses takes
// `missTime` (250 us at the slowest boot clock), a hit is fast.
class CachedFlash {
public:
    static constexpr std::uint32_t base  = 0x1000'0000;
    static constexpr std::size_t   bytes = 0x1000;
    static constexpr unsigned      missTime{12'500};   // 250 us in 20 ns periods

    CachedFlash() {
        for(std::uint32_t i = 0; i < bytes / 4U; ++i) { ram_.setWord(base + (4U * i), pattern(i)); }
    }

    std::optional<std::uint8_t> readByte(std::uint32_t address) {
        missed_ = lines_.insert(address / 8U).second || missed_;
        return ram_.readByte(address);
    }

    bool writeByte(std::uint32_t address,
                   std::uint8_t  value) {
        return ram_.writeByte(address, value);
    }

    /// The access just made missed the cache (and the next one is asked anew).
    unsigned accessTime() { return std::exchange(missed_, false) ? missTime : 0U; }

    [[nodiscard]] std::size_t misses() const { return lines_.size(); }

private:
    SwdSim::Ram             ram_{base, bytes};
    std::set<std::uint32_t> lines_{};
    bool                    missed_{};
};

// Memory with one word that is slow on its first `slowReads` reads (a line missed, then missed again): 200 periods of the
// fastest clock each, well inside the patience; every other access is fast.
class SlowWord {
public:
    static constexpr std::uint32_t base = 0x2000'0000;
    static constexpr std::uint32_t slow = base + 40;   // the eleventh word

    explicit SlowWord(unsigned slowReads) : slowReads_{slowReads} {
        for(std::uint32_t i = 0; i < 0x400; ++i) { ram_.setWord(base + (4U * i), pattern(i)); }
    }

    std::optional<std::uint8_t> readByte(std::uint32_t address) {
        if(address == slow && ++reads_ <= slowReads_) { missed_ = true; }
        return ram_.readByte(address);
    }

    bool writeByte(std::uint32_t address,
                   std::uint8_t  value) {
        return ram_.writeByte(address, value);
    }

    unsigned accessTime() { return std::exchange(missed_, false) ? 200U : 0U; }

private:
    SwdSim::Ram ram_{base, 0x1000};
    unsigned    slowReads_;
    unsigned    reads_{};
    bool        missed_{};
};

// Memory with one word whose reads fault (a hole in the bus): the rest is RAM.
class HoleWord {
public:
    static constexpr std::uint32_t base = 0x2000'0000;
    static constexpr std::uint32_t hole = base + 0x100;   // the 65th word

    HoleWord() {
        for(std::uint32_t i = 0; i < 0x400; ++i) { ram_.setWord(base + (4U * i), pattern(i)); }
    }

    std::optional<std::uint8_t> readByte(std::uint32_t address) {
        if(address >= hole && address < hole + 4U) {
            ++reads;
            return std::nullopt;
        }
        return ram_.readByte(address);
    }

    bool writeByte(std::uint32_t address,
                   std::uint8_t  value) {
        return ram_.writeByte(address, value);
    }

    unsigned reads{};   // of the hole

private:
    SwdSim::Ram ram_{base, 0x1000};
};

void slowMemory() {
    testCase(
      "a run that got further, then one try that got nowhere, then on: the clock stays (MemAp "
      "run())");
    {
        // the read stops at the slow word (a try that got further), the try taken up there meets it slow again (one
        // that got nowhere - the first in a row), the next gets through: no clock step, which only a second try in a
        // row that got nowhere earns
        SlowWord                           memory{2};
        SwdSim::MemoryAccessPort<SlowWord> port{memory};
        SwdSim::Target                     target{};
        target.add(apBase, port);
        target.accessTimeOf = [&memory] { return memory.accessTime(); };
        LinkClock                             clock{target};
        Dap<SwdSim::Target, LinkClock>        dap{target, clock};
        MemAp<Dap<SwdSim::Target, LinkClock>> mem{dap, apBase};
        check(dap.attach(true).has_value(), "the attach");
        std::array<std::uint32_t, 32> words{};
        check(mem.read(SlowWord::base, words).has_value(), "32 words read");
        bool right = true;
        for(std::uint32_t i = 0; i < words.size(); ++i) { right = right && words[i] == pattern(i); }
        check(right, "every word right");
        check(target.waits >= 2U, "answered WAIT at the slow word, twice");
        checkEq(target.clockSteps, 0, "the clock as it was");
    }
    testCase("after a try that got further: as many tries that get nowhere as from the start");
    {
        // the slow word slow on its first `attempts` reads: the first stops the try that got further, the other
        // attempts - 1 are tries that got nowhere, one fewer than ends a read - the next gets through
        SlowWord                           memory{MemAp<Dap<SwdSim::Target>>::attempts};
        SwdSim::MemoryAccessPort<SlowWord> port{memory};
        SwdSim::Target                     target{};
        target.add(apBase, port);
        target.accessTimeOf = [&memory] { return memory.accessTime(); };
        target.slowerSteps  = 0;   // no slower clock to help
        LinkClock                             clock{target};
        Dap<SwdSim::Target, LinkClock>        dap{target, clock};
        MemAp<Dap<SwdSim::Target, LinkClock>> mem{dap, apBase};
        check(dap.attach(true).has_value(), "the attach");
        std::array<std::uint32_t, 32> words{};
        check(mem.read(SlowWord::base, words).has_value(), "read whole");
    }

    testCase(
      "flash read in the boot ROM's serial mode: every cache miss stops a run, the read is whole");
    {
        CachedFlash                           flash;
        SwdSim::MemoryAccessPort<CachedFlash> port{flash};
        SwdSim::Target                        target{};
        target.add(apBase, port);
        target.accessTimeOf = [&flash] { return flash.accessTime(); };
        LinkClock                             clock{target};
        Dap<SwdSim::Target, LinkClock>        dap{target, clock};
        MemAp<Dap<SwdSim::Target, LinkClock>> memory{dap, apBase};
        check(dap.attach(true).has_value(), "the attach");
        std::vector<std::uint32_t> words(CachedFlash::bytes / 4U);
        auto const                 r = memory.read(CachedFlash::base, words);
        check(r.has_value(), "a whole sector read");
        bool right = true;
        for(std::uint32_t i = 0; i < words.size(); ++i) { right = right && words[i] == pattern(i); }
        check(right, "every word right");
        checkEq(flash.misses(), CachedFlash::bytes / 8U, "every line missed once");
        check(target.waits >= flash.misses() / 2U, "answered WAIT at the misses");
        checkEq(target.clockSteps, 0, "the clock as it was");
        checkEq(dap.counters().gaveUp, 0, "never given up");
    }
    testCase(
      "the same flash without a clock: busy (an access's tries alone are too short for a miss)");
    {
        CachedFlash                           flash;
        SwdSim::MemoryAccessPort<CachedFlash> port{flash};
        SwdSim::Target                        target{};
        target.add(apBase, port);
        target.accessTimeOf = [&flash] { return flash.accessTime(); };
        Dap<SwdSim::Target>        dap{target};
        MemAp<Dap<SwdSim::Target>> memory{dap, apBase};
        check(dap.attach(true).has_value(), "the attach");
        std::vector<std::uint32_t> words(CachedFlash::bytes / 4U);
        auto const                 r = memory.read(CachedFlash::base, words);
        check(!r && r.error() == Error::busy, "busy");
    }
}

void samples() {
    testCase("sample: one word read in place, every access once");
    Counter                           counter;
    SwdSim::MemoryAccessPort<Counter> port{counter};
    SwdSim::Target                    target{};
    target.add(apBase, port);
    Dap<SwdSim::Target>        dap{target};
    MemAp<Dap<SwdSim::Target>> memory{dap, apBase};
    check(dap.attach(true).has_value(), "the attach");
    std::array<std::uint32_t, 300> values{};
    check(memory.sample(0xE000'101C, values).has_value(), "300 samples");
    bool consecutive = values[0] == 1000;
    for(std::size_t i = 1; i < values.size(); ++i) {
        consecutive = consecutive && values[i] == values[i - 1] + 1U;
    }
    check(consecutive, "300 values in a row, none skipped, none twice");
    checkEq(port.tarWrites, 1, "TAR written once");
    checkEq(port.tar, 0xE000'101CU, "and not moved");
    check(memory.sample(0xE000'101C, values).has_value() && values[0] == 1300,
          "the next 300 follow on");
    checkEq(port.tarWrites, 1, "TAR still as it was");
}

void stoppedRuns() {
    testCase("a busy target: the read is taken up where it stopped");
    {
        Bench b;
        b.target.accessTime = 60;   // an access outlasts a transfer at the fastest clock
        check(b.reads(ramBase + 0x200, 400), "400 words, every one once");
        check(b.target.waits >= 1, "it was answered WAIT");
        checkEq(b.target.clockSteps, 1, "one clock step: a run taken up got nowhere twice");
        check(!b.target.stickyOrun && b.target.answering(), "flags clear, in step");
    }
    testCase(
      "one word read of a target that idle cycles in front of the fetch are enough for: the clock "
      "stays");
    {
        // a core's DHCSR polled while its chip runs on its boot clock, behind quick accesses: each as long as two
        // transfers
        Bench b;
        check(b.memory.read32(ramBase).has_value(), "the chip still at its full clock");
        b.target.accessTime = 100;
        for(unsigned poll = 0; poll != 4; ++poll) {
            auto const word = b.memory.read32(ramBase + 0x20);
            check(word.has_value() && *word == pattern(8), "the word");
        }
        checkEq(b.target.clockSteps, 0, "the clock as it was");
        check(b.dap.idleCycles() > 16U && b.dap.idleCycles() <= Dap<SwdSim::Target>::maxIdle,
              "idle cycles made up for it");
    }
    testCase("one word read of a target every idle cycle is too few for: a slower clock then");
    {
        Bench b;
        b.target.accessTime = 300;
        auto const word     = b.memory.read32(ramBase + 0x20);
        check(word.has_value() && *word == pattern(8), "the word, after all");
        checkEq(b.dap.idleCycles(), Dap<SwdSim::Target>::maxIdle, "every idle cycle spent");
        check(b.target.clockSteps >= 1U, "then the clock made slower");
    }
    testCase("a busy target: the write is taken up where it stopped");
    {
        Bench b;
        b.target.accessTime = 12;   // a write's access outlasts the next request
        std::vector<std::uint32_t> out(300);
        for(std::uint32_t i = 0; i < out.size(); ++i) { out[i] = i ^ 0x5555'0000U; }
        check(b.memory.write(ramBase + 0x100, out).has_value(), "300 words written");
        bool right = true;
        for(std::uint32_t i = 0; i < out.size(); ++i) {
            right = right && b.ram.word(ramBase + 0x100 + (4U * i)) == (i ^ 0x5555'0000U);
        }
        check(right, "all in memory, in place");
        check(b.target.waits >= 1, "it was answered WAIT");
    }
    testCase("a target that stays busy: busy");
    {
        Bench b;
        b.target.accessTime  = 1'000'000;
        b.target.slowerSteps = 1;
        std::array<std::uint32_t, 8> words{};
        auto const                   r = b.memory.read(ramBase, words);
        check(!r && r.error() == Error::busy, "busy");
        b.target.accessTime = 0;
        check(b.reads(ramBase, 8), "read when it is ready again");
    }
    testCase("a damaged word in a run: the run goes on behind it");
    {
        Bench b;
        b.target.damageRead = 40;
        check(b.reads(ramBase + 0x10, 200), "200 words, the damaged one read again");
        checkEq(b.dap.counters().parityErrors, 1, "one parity error counted");
        checkEq(b.target.clockSteps, 1, "the clock one step slower");
        b.target.damageWrite = 25;
        std::vector<std::uint32_t> out(100, 0x0F0F'0F0FU);
        check(b.memory.write(ramBase + 0x1000, out).has_value(),
              "100 words written through a damaged one");
        bool right = true;
        for(std::uint32_t i = 0; i < out.size(); ++i) {
            right = right && b.ram.word(ramBase + 0x1000 + (4U * i)) == 0x0F0F'0F0FU;
        }
        check(right, "all in memory");
    }
    testCase("memory that ends: accessFault, and what is there still reads");
    {
        Bench                      b;
        std::vector<std::uint32_t> words(0x300);
        auto const                 r = b.memory.read(ramBase + ramSize - 0x400, words);
        check(!r && r.error() == Error::accessFault, "a read past the end: accessFault");
        std::array<std::uint32_t, 4> const out{1, 2, 3, 4};
        auto const                         w = b.memory.write(ramBase + ramSize, out);
        check(!w && w.error() == Error::accessFault, "a write past the end: accessFault");
        check(b.reads(ramBase + ramSize - 0x40, 16), "the last words of the memory");
        check(!b.target.stickyErr, "STICKYERR cleared");
    }
    testCase("the target is powered again: noAnswer once, then as before");
    {
        Bench b;
        check(b.reads(ramBase, 32), "before");
        b.target.powerOn();
        std::array<std::uint32_t, 4> words{};
        auto const                   r = b.memory.read(ramBase, words);
        check(!r && r.error() == Error::noAnswer, "noAnswer");
        b.port.csw = 0;   // the port's registers are gone with the power
        b.port.tar = 0;
        check(b.reads(ramBase + 0x80, 32), "after: CSW and TAR set up again");
    }
    testCase("the Phy loses its samples: phy, and the next read is whole");
    {
        Bench b;
        check(b.reads(ramBase, 8), "before");
        b.target.loseSamples = true;
        std::array<std::uint32_t, 64> words{};
        auto const                    r = b.memory.read(ramBase + 0x20, words);
        check(!r && r.error() == Error::phy, "phy");
        check(b.reads(ramBase + 0x20, 64), "after");
    }
}

// The port itself as a host other than MemAp drives it (OpenOCD reads DHCSR through BD0-BD3 and finds packed transfers
// by writing CSW.AddrInc 0b10 and reading it back): the banked registers (IHI 0074E C2.6.3) and packed transfers
// (C2.2.8). Without them a host polling DHCSR through BD0 read 0, and its packed byte reads were wrong.
void bankedAndPacked() {
    namespace Reg = Kvasir::Swd::MemApRegister;
    testCase("BD0-BD3: the word at (TAR[31:4] << 4) + n x 4, TAR not moved");
    Bench         b;
    std::uint32_t value{};
    b.port.write(Reg::csw, 0x02);   // word, no increment
    b.port.write(Reg::tar, ramBase + 0x13);
    check(b.port.write(Reg::bd0 + 8, 0x1234'5678), "BD2 written");
    checkEq(b.ram.word(ramBase + 0x18), 0x1234'5678U, "at TAR[31:4] + 8");
    check(b.port.read(Reg::bd0, value) && value == pattern(4), "BD0 reads TAR[31:4]");
    check(b.port.read(Reg::bd0 + 0xC, value) && value == pattern(7), "BD3 reads TAR[31:4] + 12");
    checkEq(b.port.tar, ramBase + 0x13, "TAR as written");
    b.port.write(Reg::csw, 0x00);   // byte
    check(!b.port.read(Reg::bd0, value), "a byte-sized BD access refused (UNPREDICTABLE)");

    testCase("packed bytes: four accesses per DRW, each in its address's lane, TAR behind each");
    b.port.write(Reg::csw, 0x20);   // byte, increment packed
    b.port.write(Reg::tar, ramBase + 0x101);
    check(b.port.write(Reg::drw, 0x4433'2211), "a packed write");
    checkEq(b.port.tar, ramBase + 0x105, "TAR moved by 4");
    checkEq(static_cast<unsigned>(b.ram.bytes()[0x101]), 0x22U, "0x101 from lane 1");
    checkEq(static_cast<unsigned>(b.ram.bytes()[0x103]), 0x44U, "0x103 from lane 3");
    checkEq(static_cast<unsigned>(b.ram.bytes()[0x104]), 0x11U, "0x104 from lane 0");
    b.port.write(Reg::tar, ramBase + 0x101);
    check(b.port.read(Reg::drw, value) && value == 0x4433'2211U, "read back packed");

    testCase("packed halfwords: two accesses per DRW");
    b.port.write(Reg::csw, 0x21);   // halfword, increment packed
    b.port.write(Reg::tar, ramBase + 0x202);
    check(b.port.write(Reg::drw, 0xBBBB'AAAA), "a packed write");
    checkEq(b.ram.word(ramBase + 0x200) >> 16U, 0xBBBBU, "0x202 from lanes 2-3");
    checkEq(b.ram.word(ramBase + 0x204) & 0xFFFFU, 0xAAAAU, "0x204 from lanes 0-1");
    checkEq(b.port.tar, ramBase + 0x206, "TAR moved by 4");
}

// ---- batch(): a list of accesses as few bursts of the line

using Kvasir::Swd::MemAccess;

constexpr std::uint32_t outside
  = 0x3000'0000;   // no memory there: an access fails (CTRL/STAT.STICKYERR)

// An access port takes a dozen clock periods for an access: a read has its own data phase for that, a write only what
// follows it - an RP2350's port answers the read right behind a write of TAR with WAIT every time.
void batchedBehindWrites() {
    testCase(
      "batch: idle cycles behind every write in a burst - a port that needs a dozen periods an "
      "access "
      "takes the lists whole");
    Bench b;
    check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
    b.target.accessTime = 12;
    std::array<std::byte, 4>       word{};
    std::array<std::byte, 168>     block{};
    std::array<std::byte, 4>       epoch{};
    std::array<MemAccess, 2> const look{
      MemAccess{.address = ramBase + 0x1F00,  .out = word, .value = 0},
      MemAccess{ .address = ramBase + 0x104, .out = block, .value = 0}
    };
    std::array<MemAccess, 3> const commit{
      MemAccess{.address = ramBase + 0x1F10,    .out = {}, .value = 11},
      MemAccess{.address = ramBase + 0x1F28,    .out = {}, .value = 22},
      MemAccess{.address = ramBase + 0x1F80, .out = epoch,  .value = 0}
    };
    std::vector<std::byte> kib(1024);
    MemAccess const        one{.address = ramBase + 0x400, .out = kib, .value = 0};
    auto const             waits = b.target.waits;
    auto const             calls = b.target.calls;
    checkEq(b.memory.batch(look), 2U, "the look");
    checkEq(b.memory.batch(std::span{&one, 1}), 1U, "1 KiB");
    checkEq(b.memory.batch(commit), 3U, "the offsets and the epoch");
    checkEq(b.target.waits - waits, 0U, "no transfer met the port at a write");
    checkEq(b.target.calls - calls, 1U + 3U + 1U, "and no burst more for it");
    // TAR twice in the look; TAR in the 1 KiB; TAR, DRW, TAR, DRW, TAR in the commit: one stretch behind each
    checkEq(b.target.idleInLists,
            8U * MemAp<Dap<SwdSim::Target>>::afterWriteIdle,
            "behind the eight writes, nowhere else");
    checkEq(b.ram.word(ramBase + 0x1F10), 11U, "written");
    checkEq(b.ram.word(ramBase + 0x1F28), 22U, "written");
    check(word[0] == static_cast<std::byte>(pattern(0x1F00 / 4) & 0xFFU)
            && kib[1023] == static_cast<std::byte>(pattern((0x400 + 1020) / 4) >> 24U),
          "the right bytes");
}

void batchedPaced() {
    testCase("batch: a target whose accesses outlast a transfer ends every list, a paced list not");
    Bench b;
    check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
    b.target.accessTime = 60;
    std::array<std::byte, 4>       word{};
    std::array<MemAccess, 3> const list{
      MemAccess{.address = ramBase + 0x1F10,   .out = {}, .value = 11},
      MemAccess{.address = ramBase + 0x1F28,   .out = {}, .value = 22},
      MemAccess{ .address = ramBase + 0x100, .out = word,  .value = 0}
    };
    check(b.memory.batch(list) < 3U, "ended early");
    b.target.accessTime = 0;
    check(b.memory.write32(ramBase + 0x1F10, 0).has_value(), "the port asked and waited for");
    b.target.accessTime = 60;
    b.memory.paceLists(60);
    auto const waits = b.target.waits;
    auto const idle  = b.target.idleInLists;
    checkEq(b.memory.batch(list), 3U, "whole");
    checkEq(b.target.waits - waits, 0U, "no WAIT");
    // TAR, DRW, TAR, DRW, TAR, DRW: one stretch behind each, the read's too
    checkEq(b.target.idleInLists - idle, 6U * 60U, "the pace behind every access port transfer");
    check(word[0] == static_cast<std::byte>(pattern(0x100 / 4) & 0xFFU), "the right bytes");
    b.memory.paceLists(0);
    b.target.accessTime = 12;
    auto const before   = b.target.idleInLists;
    checkEq(b.memory.batch(list), 3U, "whole again");
    checkEq(b.target.idleInLists - before,
            5U * MemAp<Dap<SwdSim::Target>>::afterWriteIdle,
            "behind the writes alone again");
}

void batchedRunTakenUp() {
    testCase("batch: a run that a slow access stops in its middle is taken up where it stopped");
    {
        bool     whole = true;
        bool     same  = true;
        bool     once  = true;
        bool     few   = true;
        unsigned stopped{};
        // what the list costs when nothing stops it
        unsigned plain{};
        {
            Bench b;
            check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
            std::vector<std::byte> out(3000);
            MemAccess const        one{.address = ramBase + 0x202, .out = out, .value = 0};
            auto const             calls = b.target.calls;
            checkEq(b.memory.batch(std::span{&one, 1}), 1U, "the access, nothing slow");
            plain = static_cast<unsigned>(b.target.calls - calls);
            // 3000 B from 0x202 lie in four spans of the address increment: a burst and a run each, and the last
            // word's burst with CTRL/STAT
            checkEq(plain, 9U, "a burst and a run a span, and the list's end");
        }
        // the slow access at many places of the runs
        for(unsigned slow = 3; slow < 760; slow += 37) {
            Bench b;
            check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
            std::vector<std::byte> out(3000);
            std::vector<std::byte> wanted(3000);
            check(b.memory.readBytes(ramBase + 0x202, wanted).has_value(),
                  "the bytes, by readBytes");
            MemAccess const one{.address = ramBase + 0x202, .out = out, .value = 0};
            unsigned        access{};
            b.target.accessTimeOf = [&] { return access++ == slow ? 60U : 0U; };
            auto const waits      = b.target.waits;
            auto const calls      = b.target.calls;
            whole                 = whole && b.memory.batch(std::span{&one, 1}) == 1U;
            b.target.accessTimeOf = {};
            same                  = same && out == wanted;
            if(b.target.waits != waits) { ++stopped; }
            once = once && b.target.waits - waits <= 1U;
            // a stop costs the Dap's calls behind a WAIT (the flags read and cleared) and the burst and the run that
            // take the span up again: six calls here, where reading the span again step by step is dozens
            few = few && b.target.calls - calls <= plain + 6U;
            check(!b.target.stickyOrun && b.target.answering(), "the port in step");
        }
        check(stopped >= 15, "(the slow access met a transfer behind it at most places)");
        check(whole, "the access is done");
        check(same, "with readBytes' bytes");
        check(once, "one WAIT a slow access");
        check(few, "and six calls more for it, not a span read again");
    }
    testCase("batch: a port too slow for a run ends the list after two tries that got nowhere");
    {
        Bench b;
        check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
        std::vector<std::byte> out(1024);
        MemAccess const        one{.address = ramBase + 0x400, .out = out, .value = 0};
        b.target.accessTime = 60;   // every access outlasts the transfer behind it
        auto const waits    = b.target.waits;
        checkEq(b.memory.batch(std::span{&one, 1}), 0U, "not done");
        check(b.target.waits - waits <= 3U, "after a WAIT or two, not a try a word");
        b.target.accessTime = 0;
        check(!b.target.stickyOrun && b.target.answering() && b.reads(ramBase + 0x400, 1024),
              "the port in step: readBytes reads it");
    }
    testCase("batch: a run stopped at its first word again and again is given up after two tries");
    {
        Bench b;
        check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
        std::vector<std::byte> out(1024);
        MemAccess const        one{.address = ramBase + 0x400, .out = out, .value = 0};
        // the access port's accesses of a try are the TAR write and the first read: the read outlasts the run's
        // first transfer every time, the TAR write is over in time - the burst is answered, the run never starts
        unsigned access{};
        b.target.accessTimeOf = [&] { return access++ % 2U == 1U ? 60U : 0U; };
        auto const waits      = b.target.waits;
        checkEq(b.memory.batch(std::span{&one, 1}), 0U, "not done");
        b.target.accessTimeOf = {};
        checkEq(b.target.waits - waits, std::uint64_t{2}, "two tries, a WAIT each");
        check(!b.target.stickyOrun && b.target.answering() && b.reads(ramBase + 0x400, 1024),
              "the port in step: readBytes reads it");
    }
    testCase(
      "batch: a run that read nothing of an access that begins inside its first word puts nothing");
    {
        Bench b;
        check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
        std::vector<std::byte> out(1022, std::byte{0x5A});
        MemAccess const        one{.address = ramBase + 0x402, .out = out, .value = 0};
        unsigned               access{};
        b.target.accessTimeOf = [&] { return access++ % 2U == 1U ? 60U : 0U; };
        checkEq(b.memory.batch(std::span{&one, 1}), 0U, "not done");
        b.target.accessTimeOf = {};
        check(std::ranges::all_of(out, [](std::byte v) { return v == std::byte{0x5A}; }),
              "no byte of it written: the runs brought no word");
    }
}

// batchRead(): one read as a list, and how far its bytes arrived where the list ended - so that a reader goes on from
// there and reads no word of the target a second time (a FIFO, a register that clears when read): only the word the
// port had read ahead when the transfer behind it was refused, as every run taken up again (stoppedRuns).
void batchedReadSaysHowFar() {
    testCase("batchRead: nothing slow - all of it, a word access a word");
    {
        Bench b;
        check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
        std::vector<std::byte> out(64);
        auto const             reads = b.port.memoryReads;
        checkEq(b.memory.batchRead(ramBase + 0x200, out), std::size_t{64}, "all of it");
        checkEq(b.port.memoryReads - reads, 16U, "16 word accesses");
        check(b.reads(ramBase + 0x200, 16), "(the memory as it was)");
    }
    testCase(
      "batchRead: a slow access anywhere - the bytes that arrived, read on from there, every word "
      "once");
    {
        bool     exact   = true;
        bool     untouch = true;
        bool     same    = true;
        bool     once    = true;
        unsigned ended{};
        for(std::size_t const length : {std::size_t{64}, std::size_t{3000}}) {
            for(unsigned slow = 0; slow < (length == 64 ? 24U : 800U);
                slow += (length == 64 ? 1U : 13U))
            {
                Bench b;
                check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
                std::uint32_t const    at = ramBase + (length == 64 ? 0x200U : 0x204U);
                std::vector<std::byte> wanted(length);
                check(b.memory.readBytes(at, wanted).has_value(), "the bytes, by readBytes");
                std::vector<std::byte> out(length, std::byte{0xEE});
                unsigned               access{};
                b.target.accessTimeOf = [&] { return access++ == slow ? 200U : 0U; };
                auto const reads      = b.port.memoryReads;
                auto const got        = b.memory.batchRead(at, out);
                b.target.accessTimeOf = {};
                if(got != length) { ++ended; }
                exact           = exact && got <= length && got % 4U == 0
                               && std::equal(out.begin(),
                                             out.begin() + static_cast<std::ptrdiff_t>(got),
                                             wanted.begin());
                untouch         = untouch
                               && std::all_of(out.begin() + static_cast<std::ptrdiff_t>(got),
                                              out.end(),
                                              [](std::byte v) { return v == std::byte{0xEE}; });
                auto const rest = std::span{out}.subspan(got);
                same            = same
                               && b.memory.readBytes(at + static_cast<std::uint32_t>(got), rest).has_value()
                               && out == wanted;
                // every word of it once, and the one read ahead where the list ended
                once = once && b.port.memoryReads - reads <= (length / 4U) + 1U;
            }
        }
        check(ended >= 10, "(the slow access ended the list at many places)");
        check(exact, "what it says arrived is the memory's, whole words from the first on");
        check(untouch, "nothing put behind it");
        check(same, "read on from there, the bytes are readBytes'");
        check(once, "no word read twice but the one read ahead");
    }
    testCase("batchRead: a fault in the middle - the words in front of it arrived");
    {
        HoleWord                           memory{};
        SwdSim::MemoryAccessPort<HoleWord> port{memory};
        SwdSim::Target                     target{};
        target.add(apBase, port);
        Dap<SwdSim::Target>        dap{target};
        MemAp<Dap<SwdSim::Target>> mem{dap, apBase};
        check(dap.attach(true).has_value(), "the attach");
        for(std::size_t const length : {std::size_t{0x120}, std::size_t{0x400}}) {
            std::vector<std::byte> out(length);
            auto const             got = mem.batchRead(HoleWord::base, out);
            // the run that met the fault brought every word in front of it (a run: the reads past 56 words)
            checkEq(got,
                    std::size_t{HoleWord::hole - HoleWord::base},
                    "every word in front of the hole");
            bool right = true;
            for(std::size_t i = 0; i != got; ++i) {
                right
                  = right
                 && out[i]
                      == static_cast<std::byte>(
                        (pattern(static_cast<std::uint32_t>(i / 4U)) >> (8U * (i % 4U))) & 0xFFU);
            }
            check(right, "and they are the memory's");
            check(!target.stickyErr && target.answering(), "cleared; the port works");
        }
    }
}

// The words up to the end of the address space: the address behind them is 0.
void batchedAtTheTop() {
    testCase("batch: reads up to the last byte of the address space, each byte in its place");
    constexpr std::uint32_t               topBase{0xFFFF'F000U};
    constexpr std::uint32_t               topSize{0x1000U};
    SwdSim::Ram                           memory{topBase, topSize};
    SwdSim::MemoryAccessPort<SwdSim::Ram> port{memory};
    SwdSim::Target                        target{};
    for(std::uint32_t i = 0; i != topSize / 4U; ++i) {
        memory.setWord(topBase + (4U * i), pattern(i));
    }
    target.add(apBase, port);
    Dap<SwdSim::Target>        dap{target};
    MemAp<Dap<SwdSim::Target>> mem{dap, apBase};
    check(dap.attach(true).has_value(), "the attach");
    // short lists and runs, beginning and ending at every place of a word
    for(std::uint32_t const length : {1U, 2U, 3U, 4U, 5U, 7U, 16U, 63U, 0x101U, 0x3FEU}) {
        for(std::uint32_t before = 0; before != 4; ++before) {
            std::uint32_t const    offset = topSize - length - before;
            std::vector<std::byte> out(length, std::byte{0x5A});
            // mutation: a word's end compared as an address (word + 4 is 0 for the last one)
            checkEq(mem.batchRead(topBase + offset, out), std::size_t{length}, "all of it");
            bool right = true;
            for(std::uint32_t i = 0; i != length; ++i) {
                right
                  = right
                 && out[i]
                      == static_cast<std::byte>(memory.readByte(topBase + offset + i).value_or(0));
            }
            check(right, "every byte is the memory's");
        }
    }
}

void batchedFault() {
    testCase(
      "batch: a run that met a fault in the middle ends the list - not taken up like a WAIT");
    {
        HoleWord                           memory{};
        SwdSim::MemoryAccessPort<HoleWord> port{memory};
        SwdSim::Target                     target{};
        target.add(apBase, port);
        Dap<SwdSim::Target>        dap{target};
        MemAp<Dap<SwdSim::Target>> mem{dap, apBase};
        check(dap.attach(true).has_value(), "the attach");
        std::vector<std::byte> out(0x400);
        MemAccess const        one{.address = HoleWord::base, .out = out, .value = 0};
        checkEq(mem.batch(std::span{&one, 1}), 0U, "not done");
        checkEq(memory.reads, 1U, "the hole read once: the fault ends it, no try takes it up");
        check(!target.stickyErr && target.answering(), "cleared; the port works");
    }
}

void batchedReads() {
    testCase(
      "batch: a read at every alignment and length, across the 1 KiB spans, is readBytes' read");
    {
        Bench    b;
        bool     same = true;
        unsigned compared{};
        for(std::uint32_t const offset : {0x3F0U, 0x3F1U, 0x3F2U, 0x3F3U, 0x3FDU, 0x7FFU, 0x800U}) {
            for(std::size_t const length :
                {1U,   2U,   3U,   4U,   5U,   7U,    8U,    9U,    15U,   16U,  17U,
                 223U, 224U, 225U, 229U, 255U, 1023U, 1024U, 1025U, 2051U, 4096U})
            {
                std::vector<std::byte> listed(length, std::byte{0xEE});
                std::vector<std::byte> classic(length);
                MemAccess const        one{.address = ramBase + offset, .out = listed, .value = 0};
                same = same && b.memory.batch(std::span{&one, 1}) == 1
                    && b.memory.readBytes(ramBase + offset, classic).has_value()
                    && listed == classic;
                ++compared;
            }
        }
        check(same, "the same bytes");
        checkEq(compared, 7U * 21U, "every case");
        checkEq(b.target.waits + b.target.faults, 0U, "no transfer refused on the way");
        check(b.reads(ramBase + 0x400, 300),
              "and the accesses that wait still read right behind them (TAR, CSW)");
    }
    testCase(
      "batch: a pump's look is one burst, 1 KiB three, 4 KiB with its epoch and offsets thirteen "
      "at most");
    {
        Bench b;
        check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
        std::array<std::byte, 4>       word{};
        std::array<std::byte, 168>     block{};
        std::array<MemAccess, 2> const look{
          MemAccess{.address = ramBase + 0x1F00,  .out = word, .value = 0},
          MemAccess{ .address = ramBase + 0x104, .out = block, .value = 0}
        };
        auto calls     = b.target.calls;
        auto transfers = b.target.transfers;
        checkEq(b.memory.batch(look), 2U, "both done");
        checkEq(b.target.calls - calls, 1U, "one burst of the line");
        // TAR, the read and its fetch; TAR, 42 reads and the fetch; CTRL/STAT
        checkEq(b.target.transfers - transfers, 3U + 44U + 1U, "48 transfers");
        check(word[0] == static_cast<std::byte>(pattern(0x1F00 / 4) & 0xFFU)
                && block[167] == static_cast<std::byte>(pattern((0x104 + 164) / 4) >> 24U),
              "the right bytes");

        std::vector<std::byte> kib(1024);
        MemAccess const        one{.address = ramBase + 0x400, .out = kib, .value = 0};
        calls     = b.target.calls;
        transfers = b.target.transfers;
        checkEq(b.memory.batch(std::span{&one, 1}), 1U, "1 KiB");
        checkEq(b.target.calls - calls,
                3U,
                "TAR and the first read; the run; the fetch and CTRL/STAT");
        checkEq(b.target.transfers - transfers, 2U + 255U + 2U, "259 transfers for 256 words");

        // a pass: 4 KiB round a ring's end in two stretches, the epoch; then two offsets and the epoch
        std::vector<std::byte>         first(2500);
        std::vector<std::byte>         second(1596);
        std::array<std::byte, 4>       epoch{};
        std::array<MemAccess, 3> const data{
          MemAccess{ .address = ramBase + 0xA3C,  .out = first, .value = 0},
          MemAccess{     .address = ramBase + 4, .out = second, .value = 0},
          MemAccess{.address = ramBase + 0x1F80,  .out = epoch, .value = 0}
        };
        std::array<MemAccess, 3> const commit{
          MemAccess{.address = ramBase + 0x1F10,    .out = {}, .value = 11},
          MemAccess{.address = ramBase + 0x1F28,    .out = {}, .value = 22},
          MemAccess{.address = ramBase + 0x1F80, .out = epoch,  .value = 0}
        };
        calls     = b.target.calls;
        transfers = b.target.transfers;
        checkEq(b.memory.batch(data), 3U, "the bytes and the epoch");
        checkEq(b.memory.batch(commit), 3U, "the offsets and the epoch");
        check(b.target.calls - calls <= 13, "thirteen bursts at most");
        check(b.target.transfers - transfers <= 1150, "1150 transfers at most for 1024 words");
        checkEq(b.ram.word(ramBase + 0x1F10), 11U, "the first offset");
        checkEq(b.ram.word(ramBase + 0x1F28), 22U, "the second");
        std::vector<std::byte> classic(2500);
        check(b.memory.readBytes(ramBase + 0xA3C, classic).has_value() && classic == first,
              "the first stretch's bytes");
    }
}

// what a list of writes and reads leaves, whatever stops it
struct Mixed {
    Bench                     b{};
    std::array<std::byte, 39> odd{};
    std::array<std::byte, 4>  epoch{};
    std::array<MemAccess, 4>  list{
      MemAccess{ .address = ramBase + 0x3F1,   .out = odd,           .value = 0},
      MemAccess{.address = ramBase + 0x1F10,    .out = {}, .value = 0x1111'0001},
      MemAccess{.address = ramBase + 0x1F28,    .out = {}, .value = 0x2222'0002},
      MemAccess{.address = ramBase + 0x1F80, .out = epoch,           .value = 0}
    };

    Mixed() { check(b.memory.read32(ramBase).has_value(), "CSW known"); }

    // every access the list did is there, none it did not do happened
    [[nodiscard]] bool consistent(std::size_t done) {
        bool right
          = (b.ram.word(ramBase + 0x1F10) == 0x1111'0001U) == (done >= 2)
         || b.ram.word(ramBase + 0x1F10) == 0x1111'0001U;   // a write under way when the list ended
        right = right
             && (done >= 3 ? b.ram.word(ramBase + 0x1F28) == 0x2222'0002U
                           : b.ram.word(ramBase + 0x1F28) == pattern(0x1F28 / 4)
                               || (done == 2 && b.ram.word(ramBase + 0x1F28) == 0x2222'0002U));
        if(done >= 1) {
            std::array<std::byte, 39> classic{};
            right
              = right && b.memory.readBytes(ramBase + 0x3F1, classic).has_value() && classic == odd;
        }
        return right;
    }

    // what the list left, asked for again by the accesses that wait
    [[nodiscard]] bool finishFrom(std::size_t done) {
        bool right = true;
        for(std::size_t i = done; i != list.size(); ++i) {
            right
              = right
             && (list[i].isRead() ? b.memory.readBytes(list[i].address, list[i].out).has_value()
                                  : b.memory.write32(list[i].address, list[i].value).has_value());
        }
        return right && b.ram.word(ramBase + 0x1F10) == 0x1111'0001U
            && b.ram.word(ramBase + 0x1F28) == 0x2222'0002U
            && epoch[0] == static_cast<std::byte>(pattern(0x1F80 / 4) & 0xFFU);
    }
};

void batchedStops() {
    testCase("batch: writes and reads in one list");
    {
        Mixed      m;
        auto const calls = m.b.target.calls;
        checkEq(m.b.memory.batch(m.list), 4U, "all four");
        checkEq(m.b.target.calls - calls, 1U, "one burst");
        check(m.consistent(4) && m.finishFrom(4), "the bytes read, the words written");
    }
    testCase("batch: a busy target ends the list at every place, nothing behind happens");
    {
        unsigned ended{};
        unsigned whole{};
        bool     consistent = true;
        bool     finished   = true;
        bool     clean      = true;
        for(unsigned slow = 0; slow != 24; ++slow) {
            Mixed    m;
            unsigned access{};
            m.b.target.accessTimeOf = [&] { return access++ == slow ? 60U : 0U; };
            auto const waits        = m.b.target.waits;
            auto const done         = m.b.memory.batch(m.list);
            m.b.target.accessTimeOf = {};
            if(done == m.list.size()) {
                ++whole;
            } else {
                ++ended;
                clean = clean && m.b.target.waits == waits + 1U && m.b.dap.counters().waits >= 1;
            }
            consistent = consistent && m.consistent(done);
            clean
              = clean && !m.b.target.stickyOrun && !m.b.target.stickyErr && m.b.target.answering();
            finished = finished && m.finishFrom(done);
        }
        check(ended >= 14,
              "the list ended early wherever an access outlasted the transfer behind it");
        check(whole >= 2, "(an access nothing follows but CTRL/STAT, or none: whole)");
        check(consistent, "what it counts as done is done, what it does not count did not happen");
        check(clean, "one WAIT, the flags cleared, the port in step");
        check(finished, "and the accesses that wait finish it");
    }
    testCase("batch: a failed access is not counted, nor anything behind it");
    {
        Mixed m;
        m.list[1].address = outside;   // the first write fails
        checkEq(m.b.memory.batch(m.list), 1U, "the read in front of it is done");
        checkEq(m.b.ram.word(ramBase + 0x1F28),
                pattern(0x1F28 / 4),
                "the write behind it did not happen");
        checkEq(m.b.dap.counters().accessFaults, 1U, "an access fault, counted");
        check(!m.b.target.stickyErr && m.b.reads(ramBase, 16), "cleared; the port works");
    }
    {
        Mixed                          m;
        std::array<MemAccess, 2> const list{
          m.list[1],
          MemAccess{.address = outside, .out = {}, .value = 7}
        };
        checkEq(m.b.memory.batch(list), 1U, "a failed write that ends the list shows in its proof");
        checkEq(m.b.ram.word(ramBase + 0x1F10), 0x1111'0001U, "the write before it is done");
        check(!m.b.target.stickyErr, "cleared");
    }
    {
        Mixed m;
        m.list[0].address = outside + 1;   // the read fails
        checkEq(m.b.memory.batch(m.list), 0U, "a failed read: nothing counted");
        checkEq(m.b.ram.word(ramBase + 0x1F10), pattern(0x1F10 / 4), "no write behind it happened");
    }
    testCase("batch: a damaged word ends the list");
    {
        Mixed m;
        m.b.target.damageRead = 3;
        check(m.b.memory.batch(m.list) < 4, "not all counted");
        checkEq(m.b.dap.counters().parityErrors, 1U, "a parity error, counted");
        check(m.finishFrom(0), "the accesses that wait do it all again");
    }
    testCase(
      "batch: a write of an odd address is left to the caller, what stands in front of it is done");
    {
        Mixed m;
        m.list[2].address = ramBase + 0x1F29;
        checkEq(m.b.memory.batch(m.list), 2U, "the read and the first write");
        checkEq(m.b.ram.word(ramBase + 0x1F10), 0x1111'0001U, "written");
    }
    testCase("batch: the samples lost (the Phy)");
    {
        Mixed m;
        m.b.target.loseSamples = true;
        checkEq(m.b.memory.batch(m.list), 0U, "nothing counted");
        check(m.finishFrom(0), "the accesses that wait do it");
    }
}

void bursts() {
    using Kvasir::Swd::Answer;
    using Kvasir::Swd::Port;
    using Kvasir::Swd::request;
    using Kvasir::Swd::Transfer;
    namespace Dp  = Kvasir::Swd::Dp;
    namespace Reg = Kvasir::Swd::MemApRegister;
    testCase("burst: a list that ends with CTRL/STAT is judged by it");
    Bench b;
    check(b.memory.read32(ramBase).has_value(), "CSW known");
    std::array<Transfer, 3> const list{
      Transfer{request(Port::access, false, Reg::tar & 0xCU), outside},
      Transfer{request(Port::access, false, Reg::drw & 0xCU),       5},
      Transfer{ request(Port::debug,  true,    Dp::ctrlStat),       0}
    };
    std::array<Answer, 3> answers{};
    auto const            burst = b.dap.burst(apBase + Reg::drw, list, answers);
    checkEq(burst.good, 2U, "one short: the write failed");
    check(burst.error == Error::accessFault && !b.target.stickyErr, "an access fault, cleared");
    testCase("burst: the first transfer that is not taken ends it");
    {
        unsigned access{};
        b.target.accessTimeOf = [&] { return access++ == 0 ? 60U : 0U; };
        std::array<Transfer, 4> const reads{
          Transfer{request(Port::access, false, Reg::tar & 0xCU), ramBase + 8},
          Transfer{request(Port::access,  true, Reg::drw & 0xCU),           0},
          Transfer{request(Port::access,  true, Reg::drw & 0xCU),           0},
          Transfer{ request(Port::debug,  true,      Dp::rdbuff),           0}
        };
        std::array<Answer, 4> got{};
        auto const            idleBefore = b.target.idleCycles;
        auto const            ended      = b.dap.burst(apBase + Reg::drw, reads, got);
        b.target.accessTimeOf            = {};
        checkEq(ended.good, 1U, "the transfer behind the slow access");
        check(ended.error == Error::wait && !b.target.stickyOrun, "a WAIT, cleared");
        checkEq(b.target.idleCycles, idleBefore, "no idle cycle was spent on it");
        check(b.dap.idleCycles() != 0, "(the accesses that wait spend them from now on)");
        check(b.reads(ramBase + 8, 4), "which read right behind it");
    }
    testCase("burst: an empty list");
    checkEq(b.dap.burst(apBase + Reg::drw, {}, {}).good, 0U, "nothing");
}

// Two access ports on one wire share its run buffer (Dap::runBuffer): a port's long run of a list, its readBytes and
// its writeBytes each hold the buffer within one call, so the other's calls between them find nothing of theirs in it.
// Each port's memory has its own pattern: a word taken from the other's run would show.
void sharedRunBuffer() {
    testCase("two access ports on one wire: one run buffer, each call's words its own");
    static_assert(sizeof(MemAp<Dap<SwdSim::Target>>)
                    < sizeof(std::uint32_t) * Dap<SwdSim::Target>::runWords,
                  "the run's words are the wire's, not each port's");
    constexpr std::uint32_t otherBase = 0x0100'2000;
    SwdSim::Ram             ramA{ramBase, ramSize};
    SwdSim::Ram             ramB{ramBase, ramSize};
    for(std::uint32_t i = 0; i < ramSize / 4U; ++i) {
        ramA.setWord(ramBase + (4U * i), pattern(i));
        ramB.setWord(ramBase + (4U * i), ~pattern(i));
    }
    SwdSim::MemoryAccessPort<SwdSim::Ram> portA{ramA};
    SwdSim::MemoryAccessPort<SwdSim::Ram> portB{ramB};
    SwdSim::Target                        target{};
    target.add(apBase, portA);
    target.add(otherBase, portB);
    Dap<SwdSim::Target>        dap{target};
    MemAp<Dap<SwdSim::Target>> a{dap, apBase};
    MemAp<Dap<SwdSim::Target>> b{dap, otherBase};
    check(dap.attach(true).has_value(), "the attach");

    auto const expected = [](bool inA, std::uint32_t address, std::span<std::byte const> got) {
        for(std::size_t i = 0; i != got.size(); ++i) {
            auto const at   = address + static_cast<std::uint32_t>(i);
            auto const word = inA ? pattern((at - ramBase) / 4U) : ~pattern((at - ramBase) / 4U);
            if(got[i] != static_cast<std::byte>((word >> (8U * (at & 3U))) & 0xFFU)) {
                return false;
            }
        }
        return true;
    };
    bool right = true;
    for(unsigned round = 0; round != 6; ++round) {
        // a list's run longer than a burst takes (batchReads): through the buffer
        std::vector<std::byte> runA(4U * 200U + 3U);
        std::vector<std::byte> bytesB(4U * 150U + 2U);
        std::uint32_t const    atA = ramBase + 0x101U + (round * 0x40U);
        std::uint32_t const    atB = ramBase + 0x203U + (round * 0x24U);
        MemAccess const        listA[]{
          MemAccess{.address = atA, .out = runA, .value = 0}
        };
        right = right && a.batch(listA) == 1;
        right = right && b.readBytes(atB, bytesB).has_value();
        right = right && expected(true, atA, runA) && expected(false, atB, bytesB);
        // and the other way round, a write of each between
        std::vector<std::byte> runB(std::size_t{4} * 120U);
        MemAccess const        listB[]{
          MemAccess{.address = atB, .out = runB, .value = 0}
        };
        std::vector<std::byte> bytesA(4U * 90U + 1U);
        right = right && b.batch(listB) == 1;
        right = right && a.readBytes(atA + 1U, bytesA).has_value();
        right = right && expected(false, atB, runB) && expected(true, atA + 1U, bytesA);
        std::vector<std::byte> same(bytesA);
        right = right && a.writeBytes(atA + 1U, same).has_value();
        right = right && b.writeBytes(atB, bytesB).has_value();
    }
    check(right,
          "six rounds of runs, reads and writes of both ports: every byte its own port's memory");
    // more bytes than the buffer holds: taken in pieces of the buffer, never past its end
    constexpr std::size_t  longBytes = (std::size_t{8} * Dap<SwdSim::Target>::runWords) + 7U;
    std::vector<std::byte> longA(longBytes);
    check(a.readBytes(ramBase + 1U, longA).has_value() && expected(true, ramBase + 1U, longA),
          "a read of more than the run buffer: every byte");
    check(a.writeBytes(ramBase + 1U, longA).has_value(), "a write of more than the run buffer");
    bool untouched = true;
    for(std::uint32_t i = 0; i < ramSize / 4U; ++i) {
        untouched = untouched && ramA.word(ramBase + (4U * i)) == pattern(i)
                 && ramB.word(ramBase + (4U * i)) == ~pattern(i);
    }
    check(untouched, "and what each wrote back is what each had: nothing of the other's");

    testCase("run buffer: readBytes and writeBytes take as many words at a time as it holds");
    {
        using D = Dap<SwdSim::Target>;
        constexpr std::uint32_t span
          = ramBase + 0x400;   // one span of the address increment holds the buffer
        static_assert(D::runWords * 4U <= 0x400U,
                      "the run inside one span of the address increment");
        Bench c;
        check(c.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
        std::vector<std::uint32_t> words(D::runWords);
        auto                       calls = c.target.calls;
        check(c.memory.read(span, words).has_value(), "the words, by read");
        auto const             oneRun = c.target.calls - calls;
        std::vector<std::byte> bytes(4U * D::runWords);
        calls = c.target.calls;
        check(c.memory.readBytes(span, bytes).has_value(), "the bytes, by readBytes");
        checkEq(c.target.calls - calls, oneRun, "readBytes: the buffer's words in one run");
        calls = c.target.calls;
        check(c.memory.write(span, std::span<std::uint32_t const>{words}).has_value(),
              "the words, by write");
        auto const oneWrite = c.target.calls - calls;
        calls               = c.target.calls;
        check(c.memory.writeBytes(span, bytes).has_value(), "the bytes, by writeBytes");
        checkEq(c.target.calls - calls, oneWrite, "writeBytes: the buffer's words in one run");
    }
}

// A word that its read clears (MemAccess::clearsOnRead) in a list of others.
void batchedOnce() {
    auto const clean = [](Bench const& b) {
        return b.target.orunDetect && !b.target.stickyOrun && !b.target.stickyErr
            && b.target.dataPhase() == Kvasir::Swd::DataPhase::always
            && b.target.protocolErrors == 0;
    };
    testCase(
      "a list with a word read once in it: every word its own, the address kept right behind it");
    {
        Bench                                   b;
        std::array<std::array<std::byte, 4>, 4> got{};
        std::array const                        list{
          MemAccess{.address = ramBase, .out = got[0], .value = 0},
          MemAccess{.address = ramBase + 8U, .out = got[1], .value = 0, .clearsOnRead = true},
          MemAccess{.address = ramBase + 8U, .out = got[2], .value = 0},
          MemAccess{.address = ramBase + 12U, .out = got[3], .value = 0, .clearsOnRead = true}
        };
        checkEq(b.memory.batch(list), list.size(), "all of it");
        std::array<std::uint32_t, 4> const wanted{pattern(0), pattern(2), pattern(2), pattern(3)};
        for(std::size_t i = 0; i != wanted.size(); ++i) {
            check(std::bit_cast<std::uint32_t>(got[i]) == wanted[i], "its word");
        }
        check(clean(b), "overrun detection on, the data phase always");
    }

    testCase("a word read once that is none: not read, the list ends in front of it");
    {
        Bench                    b;
        std::array<std::byte, 4> word{};
        auto const               reads = b.port.memoryReads;
        std::array const         odd{
          MemAccess{.address = ramBase + 2U, .out = word, .value = 0, .clearsOnRead = true}
        };
        checkEq(b.memory.batch(odd), std::size_t{0}, "at an odd address");
        std::array const half{
          MemAccess{.address      = ramBase,
                    .out          = std::span{word}.first(2),
                    .value        = 0,
                    .clearsOnRead = true}
        };
        checkEq(b.memory.batch(half), std::size_t{0}, "half a word");
        checkEq(b.port.memoryReads, reads, "nothing read");
    }

    testCase(
      "a list with a word read once, the Phy losing its samples at any call: the port right behind "
      "it");
    unsigned ended = 0;
    for(std::size_t n = 0; n != 8; ++n) {
        Bench                                   b;
        std::array<std::array<std::byte, 4>, 2> got{};
        std::array const                        list{
          MemAccess{.address = ramBase + 4U, .out = {}, .value = 0x1234'5678U},
          MemAccess{.address = ramBase + 8U, .out = got[0], .value = 0, .clearsOnRead = true},
          MemAccess{.address = ramBase, .out = got[1], .value = 0}
        };
        check(b.reads(ramBase, 2), "the access port set up");
        b.target.loseCall = n;
        auto const done   = b.memory.batch(list);
        b.target.loseCall.reset();
        if(done != list.size()) { ++ended; }
        if(done >= 2U) { check(std::bit_cast<std::uint32_t>(got[0]) == pattern(2), "the word"); }
        if(done == 3U) {
            check(std::bit_cast<std::uint32_t>(got[1]) == pattern(0), "and the next");
        }
        check(clean(b), "overrun detection on, the data phase always");
        check(b.reads(ramBase + 8U, 2), "the words from there on, at their addresses");
    }
    checkEq(ended, 3U, "the list ended with each of its three calls");

    testCase("a list with a word read once, any request of it refused, and one that never ends");
    for(std::size_t n = 0; n != 14; ++n) {
        Bench                                   b;
        std::array<std::array<std::byte, 4>, 2> got{};
        std::array const                        list{
          MemAccess{.address = ramBase + 8U, .out = got[0], .value = 0, .clearsOnRead = true},
          MemAccess{.address = ramBase, .out = got[1], .value = 0}
        };
        check(b.reads(ramBase, 2), "the access port set up");
        auto const reads  = b.port.memoryReads;
        unsigned   access = 0;
        if(n == 13U) {   // the word itself outlasts every patience
            b.target.accessTimeOf = [&b, &access, reads] {
                return b.port.memoryReads != reads && access++ == 0 ? 100'000'000U : 0U;
            };
        } else {
            b.target.refuseRequest = n;
        }
        auto const done = b.memory.batch(list);
        b.target.refuseRequest.reset();
        b.target.accessTimeOf = {};
        // (a WAIT to the write that switches it on again, which a port at rest never gives, costs a line reset)
        check(b.target.orunDetect && !b.target.stickyOrun
                && b.target.dataPhase() == Kvasir::Swd::DataPhase::always,
              "overrun detection on right behind the list");
        if(done != 0) { check(std::bit_cast<std::uint32_t>(got[0]) == pattern(2), "the word"); }
        if(n == 13U) { checkEq(done, std::size_t{0}, "given up: not done"); }
        check(b.reads(ramBase + 8U, 2), "the words from there on, at their addresses");
    }
}

// A port that buffers writes (IHI 0074E B4.2.7), an access slow anywhere in a list: what the list counts as done is
// done, whatever the port threw away.
void batchedBufferedWrites() {
    testCase("batch: writes on a port that buffers them - what counts as done is in memory");
    bool     there   = true;
    bool     whole   = true;
    bool     healthy = true;
    unsigned thrown{};
    unsigned ended{};
    for(std::size_t const depth : {std::size_t{0}, std::size_t{1}, std::size_t{2}}) {
        for(bool const late : {false, true}) {
            for(unsigned slow = 0; slow != 12; ++slow) {
                for(unsigned const time : {70U, 150U, 700U}) {
                    Bench b;
                    check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
                    b.target.writeBuffer      = depth;
                    b.target.abandonShowsLate = late;
                    unsigned access{};
                    b.target.accessTimeOf = [&] { return access++ == slow ? time : 0U; };
                    std::array<std::byte, 4>       word{};
                    std::array<MemAccess, 5> const list{
                      MemAccess{.address = ramBase + 0x10,   .out = {}, .value = 0xB0B0'0000},
                      MemAccess{.address = ramBase + 0x14,   .out = {}, .value = 0xB0B0'0001},
                      MemAccess{.address = ramBase + 0x80,   .out = {}, .value = 0xB0B0'0002},
                      MemAccess{.address = ramBase + 0x40, .out = word,           .value = 0},
                      MemAccess{.address = ramBase + 0x90,   .out = {}, .value = 0xB0B0'0003}
                    };
                    auto const done       = b.memory.batch(list);
                    b.target.accessTimeOf = {};
                    if(done != list.size()) { ++ended; }
                    if(b.target.abandoned != 0) { ++thrown; }
                    // asked behind the list, as a caller does: the port's access is over
                    check(b.memory.read32(ramBase).has_value(), "the port in step");
                    for(std::size_t i = 0; i != done; ++i) {
                        there
                          = there
                         && (list[i].isRead() ? std::bit_cast<std::uint32_t>(word) == pattern(0x10)
                                              : b.ram.word(list[i].address) == list[i].value);
                    }
                    for(auto const& access_ : std::span{list}.subspan(done)) {
                        if(!access_.isRead()) {
                            whole = b.memory.write32(access_.address, access_.value).has_value()
                                 && b.ram.word(access_.address) == access_.value && whole;
                        }
                    }
                    healthy
                      = healthy && b.dap.counters().parityErrors == 0 && b.target.clockSteps == 0;
                }
            }
        }
    }
    check(ended >= 10 && thrown >= 10, "(lists ended early, and the port threw writes away)");
    check(there, "what counts as done is done");
    check(whole, "the rest one at a time");
    check(healthy, "no damage counted, the clock as it was");
}

// Lists of writes longer than a burst: each burst proves its own writes, for what a buffering port throws away or an
// access fails is met by the burst behind only, which cannot take back what was counted.
void batchedLongWrites() {
    auto const listOf = [](std::uint32_t count, std::uint32_t step) {
        std::vector<MemAccess> list;
        for(std::uint32_t i = 0; i != count; ++i) {
            list.push_back(MemAccess{.address = ramBase + 0x10U + (step * i),
                                     .out     = {},
                                     .value   = 0xB0B0'0000U + i});
        }
        return list;
    };
    testCase("batch: a list of writes that fills a burst with its proof is one, a longer one two");
    {
        Bench b;
        check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
        // TAR, the writes, RDBUFF
        constexpr std::uint32_t fills{MemAp<Dap<SwdSim::Target>>::batchTransfers - 2U};
        auto                    calls = b.target.calls;
        auto const              one   = listOf(fills, 4);
        checkEq(b.memory.batch(one), std::size_t{fills}, "all of them");
        checkEq(b.target.calls - calls, 1U, "one burst");
        calls             = b.target.calls;
        auto const longer = listOf(fills + 1U, 4);
        checkEq(b.memory.batch(longer), std::size_t{fills} + 1U, "all of them");
        checkEq(b.target.calls - calls, 2U, "two bursts");
        bool written = true;
        for(auto const& access : longer) {
            written = written && b.ram.word(access.address) == access.value;
        }
        check(written, "in memory");
    }
    testCase("batch: a slow write anywhere in more than a burst of them: what counts as done is");
    {
        bool     there   = true;
        bool     whole   = true;
        bool     healthy = true;
        unsigned thrown{};
        unsigned ended{};
        for(std::size_t const depth :
            {std::size_t{0}, std::size_t{1}, std::size_t{2}, std::size_t{3}})
        {
            for(auto const& [count, step] :
                {
                  std::pair{66U, 4U},
                  std::pair{90U, 4U},
                  std::pair{40U, 8U}
            })
            {
                auto const list = listOf(count, step);
                // the longest outlasts half a burst: what the port holds back then is still there at the look behind it
                for(unsigned const time : {150U, 700U, 2000U}) {
                    for(unsigned slow = 0; slow != 82; ++slow) {
                        Bench b;
                        check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
                        b.target.writeBuffer = depth;
                        unsigned access{};
                        b.target.accessTimeOf = [&] { return access++ == slow ? time : 0U; };
                        auto const done       = b.memory.batch(list);
                        b.target.accessTimeOf = {};
                        if(done != list.size()) { ++ended; }
                        if(b.target.abandoned != 0) { ++thrown; }
                        check(b.memory.read32(ramBase).has_value(), "the port in step");
                        for(std::size_t i = 0; i != done; ++i) {
                            there = there && b.ram.word(list[i].address) == list[i].value;
                        }
                        // the caller's way: one at a time from there on
                        for(auto const& access_ : std::span{list}.subspan(done)) {
                            whole = b.memory.write32(access_.address, access_.value).has_value()
                                 && whole;
                        }
                        for(auto const& access_ : list) {
                            whole = whole && b.ram.word(access_.address) == access_.value;
                        }
                        healthy = healthy && b.dap.counters().parityErrors == 0
                               && b.target.clockSteps == 0;
                    }
                }
            }
        }
        check(ended >= 100 && thrown >= 100, "(lists ended early, and the port threw writes away)");
        check(there, "what counts as done is in memory");
        check(whole, "all of it after the rest one at a time");
        check(healthy, "no damage counted, the clock as it was");
    }
    testCase("batch: a write the target fails, anywhere in more than a burst of them: not counted");
    {
        bool     right = true;
        unsigned failed{};
        for(std::size_t const depth :
            {std::size_t{0}, std::size_t{1}, std::size_t{2}, std::size_t{3}})
        {
            for(unsigned bad = 0; bad != 70; ++bad) {
                Bench b;
                check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
                b.target.writeBuffer = depth;
                auto list            = listOf(70, 4);
                // outside the memory; the access in front of it slow, so that a port that buffers holds it back, and with
                // room for three the next write's two transfers as well
                list[bad].address = ramBase + ramSize + 0x100U;
                b.target.accessTimeOf
                  = [&b] { return b.port.tar == ramBase + ramSize + 0x100U ? 400U : 0U; };
                auto const done       = b.memory.batch(list);
                b.target.accessTimeOf = {};
                right                 = right && done <= bad;
                for(std::size_t i = 0; i != done; ++i) {
                    right = right && b.ram.word(list[i].address) == list[i].value;
                }
                if(done != list.size()) { ++failed; }
                check(b.memory.read32(ramBase).has_value(), "the port works again");
            }
        }
        checkEq(failed, 4U * 70U, "(each list ended at it)");
        check(right, "nothing counted that failed or stood behind it");
    }
}

// The write that ends a list, its access longer than the idle cycles its proof has in front.
void batchedLateProof() {
    // lists of one write each to the same word, whose accesses alone are slow: how many were not counted
    struct Lists {
        unsigned uncounted{};
        unsigned made{};   // of those, in memory all the same
    };

    auto const run = [](unsigned time, bool& right) {
        Bench b;
        check(b.memory.read32(ramBase).has_value(), "CSW known, SELECT set");
        std::uint32_t const at = ramBase + 0x20;
        b.target.accessTimeOf  = [&b, time] { return b.port.tar == at + 4U ? time : 0U; };
        Lists lists;
        for(std::uint32_t i = 0; i != 6; ++i) {
            MemAccess const one{.address = at, .out = {}, .value = 0xA5A5'0000U + i};
            if(b.memory.batch(std::span{&one, 1}) == 0) {
                ++lists.uncounted;
                if(b.ram.word(at) == one.value) { ++lists.made; }
                right = right && b.memory.write32(one.address, one.value).has_value();
            }
            right = right && b.ram.word(at) == one.value;
        }
        right = right && b.dap.idleCycles() == 0 && b.target.clockSteps == 0;
        return lists;
    };
    testCase(
      "batch: a last write slower than its proof's idle cycles: one list ends for it, no more");
    for(unsigned const time : {44U, 60U, 70U}) {
        bool       right = true;
        auto const lists = run(time, right);
        checkEq(lists.uncounted, 1U, "the first alone: the next proofs have more idle cycles");
        check(right, "each word written, no other transfer the slower for it");
    }
    testCase("batch: a last write slower than any proof waits for: not counted, though made");
    {
        bool       right = true;
        auto const lists = run(200, right);
        checkEq(lists.uncounted, 6U, "every time");
        checkEq(lists.made, 6U, "each was made");
        check(right, "and made once more by the caller, which does no harm to a word");
    }
}

}   // namespace

int main() {
    batchedOnce();
    words();
    bytes();
    samples();
    stoppedRuns();
    slowMemory();
    bankedAndPacked();
    batchedBehindWrites();
    batchedBufferedWrites();
    batchedLongWrites();
    batchedLateProof();
    batchedReads();
    batchedStops();
    batchedPaced();
    batchedRunTakenUp();
    batchedReadSaysHowFar();
    batchedAtTheTop();
    batchedFault();
    bursts();
    sharedRunBuffer();
    return Kvasir::Test::finish();
}

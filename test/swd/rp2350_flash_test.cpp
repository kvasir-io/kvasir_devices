// Kvasir::Swd's routine calls (src/kvasir/Swd/Call.hpp) and the RP2350's flash written through its boot ROM
// (targets/Rp2350Flash.hpp) against a simulated RP2350 (SimRp2350.hpp) behind the simulated target: the whole path,
// the first and the last sector, a sector that holds its data already (no erase), the SWD transfers a sector costs,
// every refusal and injected failure and the write that repairs it; the reasons the design is what it is (a call from
// the reset vector faults, a read back without a flush sees the cache).
#include "SimCore.hpp"
#include "SimRp2350.hpp"
#include "SimTarget.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <kd/Check.hpp>
#include <kvasir/Swd/Call.hpp>
#include <kvasir/Swd/CortexM.hpp>
#include <kvasir/Swd/Dap.hpp>
#include <kvasir/Swd/MemAp.hpp>
#include <kvasir/Swd/targets/Rp2350.hpp>
#include <kvasir/Swd/targets/Rp2350Flash.hpp>
#include <kvasir/Util/Crc.hpp>
#include <optional>
#include <span>
#include <tuple>
#include <vector>

namespace {

using Kvasir::Swd::CoreRegister;
using Kvasir::Swd::CortexM;
using Kvasir::Swd::Dap;
using Kvasir::Swd::Error;
using Kvasir::Swd::MemAp;
using Kvasir::Test::check;
using Kvasir::Test::checkEq;
using Kvasir::Test::testCase;
using Routine    = SwdSim::Rp2350Chip::Routine;
namespace Rp2350 = Kvasir::Swd::Rp2350;
namespace Thumb  = Kvasir::Swd::Thumb;

static_assert(Rp2350::Rom::code('S',
                                'R')
                  == 0x5253
                && Rp2350::Rom::code('R',
                                     'P')
                     == 0x5052,
              "(c2 << 8) | c1, 5.4.1");
static_assert(Rp2350::FlashRegisters::vectorXor == 0x4FF8'3F2DU,
              "5.2.4: -0xb007c0d3");

// The writer's clock: the link's own time, a period of its fastest clock taken as 1 us (a 1 MHz link: a transfer
// 46 us), so that a bound of a second is some thousands of polls.
struct LinkClock {
    SwdSim::Target const& target;

    [[nodiscard]] std::chrono::microseconds now() const {
        return std::chrono::microseconds{static_cast<std::int64_t>(target.elapsed())};
    }
};

// The writer's two hooks, counted.
struct CountedHooks {
    unsigned* settledCount;
    unsigned* returnedCount;

    void settled() const { ++*settledCount; }

    void returned() const { ++*returnedCount; }
};

// The clocks as found for the whole flashing: for the tests of what a single try does (a failure behind a raised clock
// is tried once more below it).
constexpr Rp2350::FlashTuning clocksLeft{.raiseClock = false};

struct Bench {
    using Memory = MemAp<Dap<SwdSim::Target>>;
    using Cpu    = CortexM<Memory>;
    using Writer = Rp2350::FlashWriter<Cpu, LinkClock, CountedHooks>;

    SwdSim::Rp2350Chip                           chip{};
    SwdSim::MemoryAccessPort<SwdSim::Rp2350Chip> port{chip};
    SwdSim::RpAccessPort                         rp{};
    SwdSim::Target                               target{};
    LinkClock                                    clock{target};
    Dap<SwdSim::Target>                          dap{target};
    Memory                                       memory{dap, Rp2350::Ap::core0};
    Cpu                                          cpu{memory};
    unsigned                                     settled{};
    unsigned                                     returned{};
    bool                                         failed{};   // the last flashUnit()
    Writer                                       flash;

    explicit Bench(Rp2350::FlashTuning tuning = {})
      : flash{cpu,
              clock,
              tuning,
              CountedHooks{&settled, &returned}} {
        chip.bootPolls
          = 8;   // the first halt behind the reset finds the core in the ROM, as on a chip
        target.add(Rp2350::Ap::core0, port);
        target.add(Rp2350::Ap::rp, rp);
        // the chip's time is the link's (LinkClock): a clock period 1 us
        chip.time = [this] {
            return std::chrono::duration_cast<SwdSim::Rp2350Chip::Nanoseconds>(clock.now());
        };
        check(dap.attach(true).has_value(), "the attach");
    }

    [[nodiscard]] bool flashHolds(std::uint32_t             address,
                                  Writer::SectorData const& data) const {
        for(std::size_t i = 0; i < data.size(); ++i) {
            if(chip.flash[address - Writer::base + i] != std::to_integer<std::uint8_t>(data[i])) {
                return false;
            }
        }
        return true;
    }
};

using Sector = std::array<std::byte, Rp2350::FlashMap::sectorBytes>;

// Time for the boot path behind a reset the core was let go from: DHCSR polls.
void letBoot(Bench& b) {
    for(unsigned poll = 0; poll < b.chip.bootPolls + 2U; ++poll) {
        static_cast<void>(b.cpu.status());
    }
}

Sector pattern(std::uint8_t seed) {
    Sector s{};
    for(std::size_t i = 0; i < s.size(); ++i) {
        s[i] = static_cast<std::byte>(static_cast<unsigned>(seed) + (i * 7U) + (i >> 8U));
    }
    return s;
}

std::uint32_t lastSector(Bench const& b) {
    return Bench::Writer::base
         + static_cast<std::uint32_t>(b.chip.flash.size() - Bench::Writer::sectorBytes);
}

namespace Plan = Rp2350::FlashPlan;
using Sum      = Bench::Writer::Sha256Sum;
using Unit     = std::array<Sector, Plan::unitSectors>;

// The host's SHA-256 of `bytes`, as the wire carries it: H0's high byte first.
Sum sumOf(std::vector<std::uint8_t> const& bytes) {
    auto const h = SwdSim::Sha256::digest(bytes);
    Sum        s{};
    for(std::size_t i = 0; i < h.size(); ++i) {
        for(std::size_t b = 0; b < 4; ++b) {
            s[(4U * i) + b] = static_cast<std::uint8_t>(h[i] >> (24U - (8U * b)));
        }
    }
    return s;
}

std::uint32_t zlibOf(Sector const& s) {
    return Kvasir::Crc::Crc32::compute(std::span<std::byte const>{s});
}

// A unit of the image: sector s of unit `u` from `seed`.
Unit unitImage(std::uint8_t seed) {
    Unit u{};
    for(std::size_t s = 0; s < u.size(); ++s) {
        u[s] = pattern(static_cast<std::uint8_t>(seed + (s * 13U)));
    }
    return u;
}

// `s` written into the simulated flash at `offset` (the part's own state, as a firmware left it).
void putFlash(Bench&        b,
              std::uint32_t offset,
              Sector const& s) {
    for(std::size_t i = 0; i < s.size(); ++i) {
        b.chip.flash[(offset + i) % b.chip.flash.size()] = std::to_integer<std::uint8_t>(s[i]);
    }
}

// The flash's bytes of the sectors of `mask` in the unit at `offset`, in order.
std::vector<std::uint8_t> flashBytes(Bench const&  b,
                                     std::uint32_t offset,
                                     Plan::Mask    mask) {
    std::vector<std::uint8_t> out{};
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        if((mask & (1U << s)) == 0) { continue; }
        for(std::uint32_t i = 0; i < Plan::sectorBytes; ++i) {
            out.push_back(
              b.chip.flash[(offset + (s * Plan::sectorBytes) + i) % b.chip.flash.size()]);
        }
    }
    return out;
}

std::vector<std::uint8_t> imageBytes(Unit const& u,
                                     Plan::Mask  mask) {
    std::vector<std::uint8_t> out{};
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        if((mask & (1U << s)) == 0) { continue; }
        for(std::byte const x : u[s]) { out.push_back(std::to_integer<std::uint8_t>(x)); }
    }
    return out;
}

// The host's CRCs of the present sectors, in order (FlashPlan's crcs).
std::vector<std::uint32_t> crcsOf(Unit const& u,
                                  Plan::Mask  present) {
    std::vector<std::uint32_t> out{};
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        if((present & (1U << s)) != 0) { out.push_back(zlibOf(u[s])); }
    }
    return out;
}

// A W25Q32JV-IQ (the bench's part) behind the writer, opened.
void open32(Bench& b) {
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    check(b.flash.open().has_value(), "open");
}

// Polls the call in flight until it returned: false on an error or after `pollsMost`.
bool callReturns(Bench&   b,
                 unsigned pollsMost = 200'000) {
    for(unsigned i = 0; i < pollsMost; ++i) {
        auto const r = b.flash.pollCall();
        if(!r) { return false; }
        if(*r) { return true; }
    }
    return false;
}

// A verify polled to its end, or its error.
struct Checked {
    bool                 done{};
    bool                 equal{};
    Sum                  found{};
    std::optional<Error> failed{};
};

Checked verdictOf(Bench&   b,
                  unsigned pollsMost = 200'000) {
    for(unsigned i = 0; i < pollsMost; ++i) {
        auto const r = b.flash.pollVerify();
        if(!r) { return Checked{.done = true, .failed = r.error()}; }
        if(r->done) { return Checked{.done = true, .equal = r->equal, .found = r->found}; }
    }
    return Checked{.failed = Error::timeout};
}

// What an engine does with one unit: its wanted sectors but `first` staged into `slot`, its erase calls and its
// program calls each started and polled to the end, the flash made readable again.
bool writeUnit(Bench&                b,
               Plan::UnitPlan const& plan,
               Unit const&           image,
               unsigned              first,
               unsigned              slot) {
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        if((plan.wanted & (1U << s)) == 0 || s == first) { continue; }
        if(!b.flash.stage(slot, s, image[s], zlibOf(image[s])).value_or(false)) { return false; }
    }
    auto const erases = Plan::eraseCalls(plan, first, b.flash.eraseRunMost());
    for(std::size_t i = 0; i < erases.size; ++i) {
        if(!b.flash.startErase(plan, erases.calls[i]).has_value() || !callReturns(b)) {
            return false;
        }
    }
    auto const programs = Plan::programCalls(plan, first, b.flash.programRunMost());
    for(std::size_t i = 0; i < programs.size; ++i) {
        if(!b.flash.startProgram(plan, programs.calls[i], slot).has_value() || !callReturns(b)) {
            return false;
        }
    }
    return b.flash.startReadable().has_value() && callReturns(b);
}

Checked verify(Bench&        b,
               std::uint32_t offset,
               Plan::Mask    mask,
               Sum const&    expected) {
    if(auto const r = b.flash.startVerify(Bench::Writer::base + offset, mask, expected); !r) {
        return Checked{.done = true, .failed = r.error()};
    }
    return verdictOf(b);
}

// Every argument list of a call of `which` since the log was cleared.
std::vector<std::array<std::uint32_t,
                       4>>
argsOf(Bench const& b,
       Routine      which) {
    std::vector<std::array<std::uint32_t, 4>> out{};
    for(std::size_t i = 0; i < b.chip.calls.size() && i < b.chip.callArgs.size(); ++i) {
        if(b.chip.calls[i] == which) { out.push_back(b.chip.callArgs[i]); }
    }
    return out;
}

void clearCalls(Bench& b) {
    b.chip.calls.clear();
    b.chip.callArgs.clear();
}

// A sector that is not blank whose CRC-32 is a blank sector's: the byte at `zeroAt` 00h, the bytes at `solved` (four to
// eight) chosen so (CRC-32 is affine in the message bits over GF(2): free bits of rank 32 reach any CRC).
Sector forgedBlank(std::size_t                     zeroAt = 0,
                   std::vector<std::size_t> const& solved = {4092,
                                                             4093,
                                                             4094,
                                                             4095}) {
    Sector blank{};
    blank.fill(std::byte{0xFF});
    std::uint32_t const want = zlibOf(blank);
    Sector              s    = blank;
    s[zeroAt]                = std::byte{0x00};
    auto const crcWith       = [&s, &solved](std::uint64_t bits) {
        Sector t = s;
        for(std::size_t i = 0; i < solved.size(); ++i) {
            t[solved[i]] = static_cast<std::byte>(bits >> (8U * i));
        }
        return zlibOf(t);
    };
    std::uint32_t const c = crcWith(0);
    std::array<std::uint32_t, 32>
      basis{};   // basis[bit]: a combination of columns whose highest bit is `bit`
    std::array<std::uint64_t, 32> using_{};   // the free bits it combines
    for(unsigned i = 0; i < 8U * solved.size(); ++i) {
        std::uint32_t v = crcWith(std::uint64_t{1} << i) ^ c;
        std::uint64_t u = std::uint64_t{1} << i;
        for(int bit = 31; bit >= 0 && v != 0; --bit) {
            auto const b = static_cast<unsigned>(bit);
            if((v & (1U << b)) == 0) { continue; }
            if(basis[b] == 0) {
                basis[b]  = v;
                using_[b] = u;
                break;
            }
            v ^= basis[b];
            u ^= using_[b];
        }
    }
    std::uint32_t target = want ^ c;
    std::uint64_t x      = 0;
    for(int bit = 31; bit >= 0; --bit) {
        auto const b = static_cast<unsigned>(bit);
        if((target & (1U << b)) == 0) { continue; }
        target ^= basis[b];
        x ^= using_[b];
    }
    for(std::size_t i = 0; i < solved.size(); ++i) {
        s[solved[i]] = static_cast<std::byte>(x >> (8U * i));
    }
    return s;
}

// The sectors `present` of the unit at `offset` flashed as an engine does it: planned, and where a sector differs staged,
// erased, programmed and verified. True: written; false: the unit held them already; Error::flashMismatch: a sum that
// differs. The writer is opened first where it is not open or the last flashUnit() failed. A failure on the raised clock
// that is the raise's to answer for is made good once below it: a routine that did not return took the rung down by
// itself (pollCall), anything else the target failed at is laid there here (lowerClock) - as an engine opens again and
// begins the unit anew.
Kvasir::Swd::Result<bool> flashUnit(Bench&        b,
                                    std::uint32_t offset,
                                    Unit const&   image,
                                    Plan::Mask    present) {
    using W               = Bench::Writer;
    bool       programmed = false;   // a program call returned
    bool       ofRoutine  = false;   // the failure is a routine's: the writer has judged it
    auto const once       = [&]() -> Kvasir::Swd::Result<bool> {
        ofRoutine = false;
        // a part without a row, a size no proof gave: the caller states it
        if(b.flash.size().from == W::SizeFrom::unknown) {
            static_cast<void>(b.flash.stateSize(static_cast<std::uint32_t>(b.chip.flash.size())));
        }
        auto const plan = b.flash.planUnit(W::base + offset, present, crcsOf(image, present));
        if(!plan) { return std::unexpected{plan.error()}; }
        if(plan->wanted == 0) { return false; }
        for(unsigned s = 0; s < Plan::unitSectors; ++s) {
            if((plan->wanted & (1U << s)) == 0) { continue; }
            auto const staged = b.flash.stage(0, s, image[s], zlibOf(image[s]));
            if(!staged) { return std::unexpected{staged.error()}; }
            if(!*staged) { return std::unexpected{Error::flashMismatch}; }
        }
        auto const returns = [&](Kvasir::Swd::Result<void> const& started) {
            auto r = started;
            while(r) {
                auto const polled = b.flash.pollCall();
                if(!polled) {
                    ofRoutine = true;
                    r         = std::unexpected{polled.error()};
                } else if(*polled) {
                    break;
                }
            }
            return r;
        };
        auto const erases = Plan::eraseCalls(*plan, Plan::unitSectors, b.flash.eraseRunMost());
        for(std::size_t i = 0; i < erases.size; ++i) {
            if(auto const r = returns(b.flash.startErase(*plan, erases.calls[i])); !r) {
                return std::unexpected{r.error()};
            }
        }
        auto const programs
          = Plan::programCalls(*plan, Plan::unitSectors, b.flash.programRunMost());
        for(std::size_t i = 0; i < programs.size; ++i) {
            if(auto const r = returns(b.flash.startProgram(*plan, programs.calls[i], 0)); !r) {
                return std::unexpected{r.error()};
            }
            programmed = true;
        }
        if(auto const r = returns(b.flash.startReadable()); !r) {
            return std::unexpected{r.error()};
        }
        auto const v = verify(b, offset, present, sumOf(imageBytes(image, present)));
        if(v.failed) { return std::unexpected{*v.failed}; }
        if(!v.equal) { return std::unexpected{Error::flashMismatch}; }
        return true;
    };
    if(!b.flash.isOpen() || b.failed) {
        if(auto const r = b.flash.open(); !r) { return std::unexpected{r.error()}; }
        b.failed = false;
    }
    unsigned const lowered = b.flash.clockInfo().lowered;
    auto           done    = once();
    if(!done) {
        bool const below = ofRoutine ? b.flash.clockInfo().lowered != lowered
                                     : W::targetFailure(done.error()) && b.flash.lowerClock();
        if(below) {
            if(auto const r = b.flash.open(); !r) { return std::unexpected{r.error()}; }
            done = once();
            // held below the raise: it was the first try that programmed it (its sum was read wrong)
            if(done && !*done && programmed) { return true; }
        }
    }
    b.failed = !done && done.error() != Error::flashMismatch;
    return done;
}

// One sector at `address`, alone in its unit, through flashUnit().
Kvasir::Swd::Result<bool> writeSector(Bench&        b,
                                      std::uint32_t address,
                                      Sector const& data) {
    std::uint32_t const offset = address - Bench::Writer::base;
    std::uint32_t const index  = (offset % Plan::unitBytes) / Plan::sectorBytes;
    Unit                image{};
    image[index] = data;
    return flashUnit(b,
                     offset - (offset % Plan::unitBytes),
                     image,
                     static_cast<Plan::Mask>(1U << index));
}

void wholePath() {
    testCase("open, the first and the last sector, close");
    Bench b;
    b.chip.flash.assign(b.chip.flash.size(), 0x00);   // the old image: every bit programmed
    check(b.flash.open().has_value(), "open");
    check(b.flash.isOpen(), "open after open()");
    checkEq(b.chip.chipResets, 1U, "one watchdog reset");
    checkEq(b.chip.wdselAtTrigger, 0x01FF'FFFEU, "every stage but PROC_COLD");
    check(b.chip.auxAtTrigger, "AUXCTRL bit 0 set before the trigger");
    checkEq(b.chip.scratch[4], 0U, "the ROM took the vector");
    checkEq(b.chip.faults, 0U, "no fault");
    checkEq(b.chip.stateResets, 1U, "bootrom_state_reset first");
    checkEq(b.chip.stateResetFlags, 0x0005U, "STATE_RESET_CURRENT_CORE | STATE_RESET_GLOBAL_STATE");
    check(b.chip.connected && b.chip.serial && b.chip.xipReadable,
          "the flash connected, serial, readable");
    checkEq(b.chip.watchdogCtrl & (1U << 30U), 0U, "the watchdog off");
    checkEq(b.chip.bootHalts,
            0U,
            "no halt in the boot path: left alone until the ROM took the vector");
    check(b.chip.calls
            == std::vector{Routine::stateReset,
                           Routine::connectInternalFlash,
                           Routine::exitXip,
                           Routine::resetAddressTrans,
                           Routine::selectXipReadMode,
                           Routine::flushCache},
          "open()'s routines in their order (5.4.8.1, 5.4.8.14, 5.4.8.12): the read mode once, at "
          "divisor 2");
    checkEq(b.chip.xipClkdiv, 2U, "03h at the divisor the windows allow at 86.8 MHz");
    checkEq(b.chip.directCsr >> 30U, 1U, "direct mode's sample half a period later for it");
    checkEq(b.settled, 1U, "the caller told once that the reset is over");
    checkEq(b.returned, 6U, "and of every routine's return");
    checkEq(b.chip.directCsr & 5U,
            0U,
            "direct mode off and the chip select let go behind the status reads");

    auto const first = pattern(1);
    auto const last  = pattern(2);
    b.chip.calls.clear();
    auto const r1 = writeSector(b, Bench::Writer::base, first);
    check(r1.has_value() && *r1, "the first sector programmed");
    // behind the last write the read mode again (flash_enter_cmd_xip's, 5.4.8.6, at the fast divisor: 5.4.8.14), then the
    // cache flushed (5.4.8.9, 5.4.8.10), before anything of the flash is read
    check(b.chip.calls
            == std::vector{Routine::rangeErase,
                           Routine::rangeProgram,
                           Routine::selectXipReadMode,
                           Routine::flushCache},
          "a sector's routines in their order");
    checkEq(b.chip.dmaCopies,
            0U,
            "compared and verified by hashes on the target: no copy of it read");
    auto const r2 = writeSector(b, lastSector(b), last);
    check(r2.has_value() && *r2, "the last sector programmed");
    check(b.flashHolds(Bench::Writer::base, first), "the first sector holds its data");
    check(b.flashHolds(lastSector(b), last), "the last sector holds its data");
    checkEq(b.chip.sectorErases[0], 1U, "the first sector erased once");
    checkEq(b.chip.sectorErases[lastSector(b) - Bench::Writer::base],
            1U,
            "the last sector erased once");
    checkEq(b.chip.erases, 2U, "nothing else erased");
    checkEq(b.chip.flash[Bench::Writer::sectorBytes],
            std::uint8_t{0},
            "the second sector untouched");
    checkEq(b.chip.refusedCalls, 0U, "no routine called before what it needs");
    checkEq(b.chip.unmaskedCalls, 0U, "every routine with PRIMASK set");
    checkEq(b.chip.sramWord(Rp2350::FlashRam::stub), 0xE7FE'BE00U, "the stack left the stub alone");

    check(b.flash.close(true).has_value(), "close");
    check(!b.flash.isOpen(), "closed");
    checkEq(b.chip.wdsel, 0U, "PSM WDSEL as found");
    checkEq(b.chip.chipResets, 2U, "the closing reset of the chip");
    checkEq(b.chip.wdselAtTrigger, 0x01FF'FFFEU, "every stage but PROC_COLD again");
    auto const pc = b.cpu.readRegister(CoreRegister::pc);
    check(b.chip.coreHalted() && pc.has_value() && *pc == (b.chip.core.resetVector & ~1U),
          "the core held at its reset vector");
    check(b.chip.clocks == b.chip.clocksAtReset, "every clock register as a reset leaves it");
    check(b.cpu.go().has_value(), "let go");
    letBoot(b);
    check(b.chip.runsFirmware(), "the image boots: no vector left armed");
}

void equalSector() {
    testCase("a sector that holds its data already: no erase");
    Bench      b;
    auto const data = pattern(3);
    check(b.flash.open().has_value(), "open");
    check(writeSector(b, Bench::Writer::base + 0x1000, data).value_or(false), "programmed");
    unsigned const erases = b.chip.erases;
    auto const     again  = writeSector(b, Bench::Writer::base + 0x1000, data);
    check(again.has_value() && !*again, "false: left alone");
    checkEq(b.chip.erases, erases, "no erase");
    auto changed = data;
    changed[4095] ^= std::byte{1};
    check(writeSector(b, Bench::Writer::base + 0x1000, changed).value_or(false),
          "one bit off: written");
    checkEq(b.chip.erases, erases + 1U, "and erased");
}

void transferCounts() {
    testCase("the SWD transfers of a programmed and of an equal sector");
    Bench b;
    check(b.flash.open().has_value(), "open");
    auto const     data   = pattern(4);
    unsigned const before = b.target.transfers;
    check(writeSector(b, Bench::Writer::base, data).value_or(false), "programmed");
    unsigned const programmed = b.target.transfers - before;
    check(!writeSector(b, Bench::Writer::base, data).value_or(true), "equal");
    unsigned const equal = b.target.transfers - before - programmed;
    std::printf("transfers: programmed sector %u, equal sector %u\n", programmed, equal);
    // an equal sector: its CRC-32 made on the target, the foreign sectors' of its unit too - no word of it on the wire; a
    // programmed one: its 1024 words in, once, the calls with their register transfers, the polls and the SHA-256
    check(equal < 1024U, "an equal sector: less than a read of it");
    check(programmed >= 1024U + equal && programmed < 2048U + equal,
          "a programmed one: in, and never read back");
}

// Accesses of the debugger to the XIP window, cached or not, counted into `count`: on an RP2350 each 8-byte line of it a
// miss that outlasts an SWD transfer behind flash_enter_cmd_xip (the top of Rp2350Flash.hpp: the speed of the reads).
void countXip(Bench&    b,
              unsigned& count) {
    b.chip.faultsAt = [&count](std::uint32_t address, bool) {
        // (the hook sees a word's four bytes)
        bool const window = address >= Rp2350::FlashMap::base && address < 0x2000'0000U;
        if(window && address % 4U == 0) { ++count; }
        return false;
    };
}

// A unit whose block erase waits for the proof that its six foreign sectors (10-15) are blank: `data` in the ten others.
constexpr Plan::Mask tenOf16 = 0x03FF;

void putOldImage(Bench& b) {
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    for(unsigned s = 0; s < 10; ++s) {
        putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s)));
    }
}

// Whether the DMA is asked for a copy of a sector (the proof's), not for a hash: by the control word it is given.
bool isCopy(std::uint32_t ctrl) { return ctrl == Rp2350::FlashRegisters::DmaCtrl::copyWords; }

void dmaCopies() {
    Unit const image  = unitImage(12);
    auto const crcs   = crcsOf(image, tenOf16);
    auto const proven = [](Bench const& b, Kvasir::Swd::Result<Plan::UnitPlan> const& plan) {
        return plan.has_value() && plan->owned == Plan::allSectors
            && plan->erase[0] == Plan::Erase::block && b.flash.counts().proofs == 6U;
    };
    testCase("a sector proven blank through the DMA's copy: no access to the slow window");
    {
        Bench    b;
        unsigned xip = 0;
        putOldImage(b);
        countXip(b, xip);
        check(b.flash.open().has_value(), "open");
        check(!b.flash.copiesByDma(), "not known before the first proof");
        check(proven(b, b.flash.planUnit(Bench::Writer::base, tenOf16, crcs)), "six proofs: D8h");
        check(b.flash.copiesByDma(), "the DMA copies");
        checkEq(xip, 1U, "one word of the window read by the debugger (the control's first)");
        checkEq(b.chip.dmaCopies, 6U, "a copy a proof");
        auto const& stats = b.flash.copyStats();
        checkEq(stats.copies, 6U, "counted");
        checkEq(stats.failed + stats.late, 0U, "none fell back");
        check(stats.longest > decltype(stats.longest){}, "the longest copy took time");
        check(flashUnit(b, 0, image, tenOf16).value_or(false), "written");
        checkEq(b.chip.blockErases, 1U, "by one D8h");
        check(!flashUnit(b, 0, image, tenOf16).value_or(true), "and equal");
    }
    // The poll reads the channel's four registers one after the other, not as one snapshot: a copy that ends between
    // the read of TRANS_COUNT and the read of CTRL_TRIG shows a count left and BUSY 0 in the same poll.
    unsigned torn = 0;
    for(unsigned accesses = 0; accesses < 40; ++accesses) {
        testCase(
          "a copy that ends at any byte of the poll's reads (the four registers are no snapshot): "
          "the DMA's");
        Bench b;
        putOldImage(b);
        b.chip.dmaAccesses = accesses;
        check(b.flash.open().has_value(), "open");
        check(proven(b, b.flash.planUnit(Bench::Writer::base, tenOf16, crcs)), "proven");
        checkEq(b.flash.copyStats().failed, 0U, "no copy taken for failed");
        torn += b.flash.copyStats().torn;
        check(b.flash.copiesByDma(), "the DMA still copies");
    }
    check(torn > 0U, "some of them ended inside a poll's reads, counted as torn");
    testCase(
      "a ROM without flash_select_xip_read_mode: flash_enter_cmd_xip, the proofs by the window");
    {
        Bench    b;
        unsigned xip = 0;
        putOldImage(b);
        countXip(b, xip);
        b.chip.removeEntry(SwdSim::Rp2350Chip::code('X', 'M'));
        check(b.flash.open().has_value(), "open without it");
        checkEq(b.chip.xipClkdiv, 12U, "flash_enter_cmd_xip's divisor");
        check(proven(b, b.flash.planUnit(Bench::Writer::base, tenOf16, crcs)),
              "proven all the same");
        check(xip >= 6U * 1024U, "the window: every word through the debugger");
        checkEq(b.chip.dmaCopies, 0U, "no copy by the DMA");
        check(!b.flash.copiesByDma(), "says so");
        clearCalls(b);
        check(flashUnit(b, 0, image, tenOf16).value_or(false), "written");
        auto const programs = argsOf(b, Routine::rangeProgram);
        check(!programs.empty() && b.chip.calls.size() >= 2U
                && *(b.chip.calls.end() - 2) == Routine::enterCmdXip
                && b.chip.calls.back() == Routine::flushCache,
              "flash_enter_cmd_xip behind the program, then the flush");
        check(flashBytes(b, 0, tenOf16) == imageBytes(image, tenOf16), "holds it");
        check(!flashUnit(b, 0, image, tenOf16).value_or(true), "and equal");
    }

    struct Broken {
        char const* name;
        void (*make)(SwdSim::Rp2350Chip&,
                     bool);
        std::uint32_t Bench::Writer::CopyStats::* counted;
    };

    for(Broken const &broken :
        {
          Broken{"a copy with a DMA read error: the window from then on",
                 [](SwdSim::Rp2350Chip& c, bool copy) { c.dmaReadError = copy; },
                 &Bench::Writer::CopyStats::failed},
          Broken{"a DMA copy that never ends: the window after copyTime",
                 [](SwdSim::Rp2350Chip& c, bool copy) { c.dmaNeverEnds = copy; },
                 &Bench::Writer::CopyStats::late  },
    })
    {
        testCase(broken.name);
        Bench b;
        putOldImage(b);
        check(b.flash.open().has_value(), "open");
        // the copies alone: the hashes around them work
        b.chip.onDmaTrigger
          = [&b, &broken](std::uint32_t, std::uint32_t ctrl) { broken.make(b.chip, isCopy(ctrl)); };
        check(proven(b, b.flash.planUnit(Bench::Writer::base, tenOf16, crcs)),
              "proven all the same");
        check(!b.flash.copiesByDma(), "no copies any more");
        checkEq(b.flash.copyStats().*broken.counted, 1U, "counted under its cause");
        checkEq(b.flash.copyStats().copies, 0U, "no copy");
        if(broken.counted == &Bench::Writer::CopyStats::failed) {
            check((b.flash.copyStats().lastFallBack[3] & 0x8000'0000U) != 0,
                  "the failed poll kept: AHB_ERROR in CTRL_TRIG");
        }
        check(flashUnit(b, 0, image, tenOf16).value_or(false), "written");
        check(flashBytes(b, 0, tenOf16) == imageBytes(image, tenOf16), "holds it");
        check(!flashUnit(b, 0, image, tenOf16).value_or(true), "and compares equal");
        Unit changed = image;
        changed[3][100] ^= std::byte{4};
        check(flashUnit(b, 0, changed, tenOf16).value_or(false), "a change is seen");
        check(flashBytes(b, 0, tenOf16) == imageBytes(changed, tenOf16), "and written");
    }
    for(bool const ignored : {false, true}) {
        testCase(ignored
                   ? "a trigger the DMA does not take, no flag: the old copy in SRAM is not taken"
                   : "a copy the DMA did not finish is never taken for the sector: the SRAM keeps "
                     "an old one");
        Bench b;
        putOldImage(b);
        // sector 11 has a blank sector's CRC-32 and is not blank; sector 10's copy, all FFh, is in the SRAM by then
        putFlash(b, 11 * Plan::sectorBytes, forgedBlank());
        check(b.flash.open().has_value(), "open");
        unsigned copies     = 0;
        b.chip.onDmaTrigger = [&b, &copies, ignored](std::uint32_t, std::uint32_t ctrl) {
            bool const copy = isCopy(ctrl);
            if(copy) { ++copies; }
            // a trigger that is ignored is not told here: from the copy in front of it on
            if(ignored) {
                b.chip.dmaIgnoresTrigger = copy && copies == 1U;
            } else {
                b.chip.dmaNeverEnds = copy && copies == 2U;
            }
        };
        // the copy given up, sector 11 is read through the window: the DMA takes the hashes' triggers again
        b.chip.faultsAt = [&b](std::uint32_t address, bool) {
            if(address >= Rp2350::FlashMap::base && address < 0x2000'0000U) {
                b.chip.dmaIgnoresTrigger = false;
            }
            return false;
        };
        auto const plan = b.flash.planUnit(Bench::Writer::base, tenOf16, crcs);
        checkEq(b.chip.dmaCopies, 1U, "sector 10's copy, and no other");
        check(plan.has_value() && (plan->owned & (1U << 11U)) == 0
                && (plan->owned & (1U << 10U)) != 0,
              "the difference seen through the window: sector 11 not owned");
        check(flashUnit(b, 0, image, tenOf16).value_or(false), "written");
        check(flashBytes(b, 11 * Plan::sectorBytes, 0b1) == imageBytes(Unit{forgedBlank()}, 0b1),
              "and sector 11 holds what it held");
    }
    testCase("a deadline during the copy: a timeout, not the slow window");
    {
        Bench b;
        putOldImage(b);
        check(b.flash.open().has_value(), "open");
        unsigned xip = 0;
        countXip(b, xip);
        b.chip.onDmaTrigger = [&b](std::uint32_t, std::uint32_t ctrl) {
            if(!isCopy(ctrl)) { return; }
            b.chip.dmaNeverEnds = true;
            b.flash.endBy(b.clock.now() + std::chrono::microseconds{5000});
        };
        auto const r = b.flash.planUnit(Bench::Writer::base, tenOf16, crcs);
        check(!r && r.error() == Error::timeout, "timeout");
        checkEq(xip, 1U, "the window not read but for the control's word");
    }
    for(Broken const &broken :
        {
          Broken{"a DMA whose every read is an error: the flashing's error, the flash as it was",
                 [](SwdSim::Rp2350Chip& c,      bool on) { c.dmaReadError = on; },
                 nullptr},
          Broken{             "a DMA that never ends: the flashing's error, the flash as it was",
                 [](SwdSim::Rp2350Chip& c,      bool on) { c.dmaNeverEnds = on; },
                 nullptr},
          Broken{         "a DMA that stays in reset: the flashing's error, the flash as it was",
                 [](SwdSim::Rp2350Chip& c,   bool on) { c.dmaStaysInReset = on; },
                 nullptr},
          Broken{       "a DMA that takes no trigger: the flashing's error, the flash as it was",
                 [](SwdSim::Rp2350Chip& c, bool on) { c.dmaIgnoresTrigger = on; },
                 nullptr},
    })
    {
        testCase(broken.name);
        Bench b{clocksLeft};
        putOldImage(b);
        auto const before = b.chip.flash;
        broken.make(b.chip, true);
        check(!flashUnit(b, 0, image, tenOf16).has_value(), "no plan without the target's hashes");
        checkEq(b.chip.erases + b.chip.halfErases + b.chip.blockErases, 0U, "nothing erased");
        check(b.chip.flash == before, "as it was");
        broken.make(b.chip, false);
        check(flashUnit(b, 0, image, tenOf16).value_or(false), "written once the DMA works");
    }
}

void refusals() {
    testCase("refused before anything changes: addresses, ROMs");
    {
        Bench                              b;
        std::array<std::uint32_t, 1> const crc{};
        auto const                         closed = b.flash.planUnit(Bench::Writer::base, 0b1, crc);
        check(!closed && closed.error() == Error::badArgument, "a unit before any open()");
        checkEq(b.chip.chipResets, 0U, "no reset");
        check(b.flash.open().has_value(), "open");
        clearCalls(b);
        for(std::uint32_t const address : {Bench::Writer::base - 0x1'0000U,
                                           Bench::Writer::base + 0x0100U,
                                           Bench::Writer::base + 0x1000U,
                                           Bench::Writer::base + 0x0100'0000U})
        {
            auto const r = b.flash.planUnit(address, 0b1, crc);
            check(!r && r.error() == Error::badArgument,
                  "an address off a unit or outside the window");
        }
        checkEq(b.chip.calls.size(), std::size_t{0}, "no routine called");
    }
    for(std::uint16_t const missing :
        {SwdSim::Rp2350Chip::code('R', 'E'), SwdSim::Rp2350Chip::code('S', 'R')})
    {
        Bench b;
        b.chip.removeEntry(missing);
        auto const r = b.flash.open();
        check(!r && r.error() == Error::unsupported, "a table without the routine");
        checkEq(b.chip.chipResets, 0U, "no reset");
        check(b.chip.runsFirmware(), "the firmware left running");
    }
    {
        Bench b;
        b.chip.table.front().flags
          = 0x0004;   // an Arm entry whose pointer is no Thumb address in the ROM
        b.chip.table.front().code    = SwdSim::Rp2350Chip::code('R', 'P');
        b.chip.table.front().content = {0x9000};
        b.chip.buildRom();
        auto const r = b.flash.open();
        check(!r && r.error() == Error::unsupported, "a pointer outside the ROM");
    }
    {
        Bench b;
        b.chip.table.front().flags
          = 0x0004;   // an Arm entry whose pointer is in the ROM, Thumb bit clear
        b.chip.table.front().code = SwdSim::Rp2350Chip::code('R', 'P');
        b.chip.table.front().content
          = {static_cast<std::uint16_t>(SwdSim::Rp2350Chip::entryOf(Routine::rangeProgram))};
        b.chip.buildRom();
        auto const r = b.flash.open();
        check(!r && r.error() == Error::unsupported, "an even pointer");
        checkEq(b.chip.chipResets, 0U, "no reset");
    }
    {
        Bench b;
        b.chip.table
          .clear();   // not ended within the entries looked at: a table of 300 entries of no interest
        for(unsigned i = 0; i < 300; ++i) {
            b.chip.table.push_back({SwdSim::Rp2350Chip::code('Z', 'Z'), 0x0040, {0}});
        }
        b.chip.buildRom();
        auto const r = b.flash.open();
        check(!r && r.error() == Error::unsupported, "a table that does not end");
    }
    {
        Bench b;
        check(Rp2350::Rom::find(b.memory).has_value(), "the intact ROM is understood");
        b.chip.setRomByte(0x12, 0x01);   // 'M', 'u', 0x01: the RP2040's magic
        auto const r = Rp2350::Rom::find(b.memory);
        check(!r && r.error() == Error::unsupported, "another ROM");
        checkEq(b.chip.chipResets, 0U, "no reset");
    }
    testCase("refused at the vector: not taken, not Secure");
    {
        Bench b;
        b.chip.vectorTaken = false;
        auto const r       = b.flash.open();
        check(!r && r.error() == Error::timeout, "no vector: a timeout");
        check(b.chip.runsFirmware(), "the old firmware booted");
        b.chip.vectorTaken = true;
        check(b.flash.open().has_value(), "the next open, with the vector taken");
    }
    {
        Bench b;
        b.chip.secureAtVector = false;
        auto const r          = b.flash.open();
        check(!r && r.error() == Error::unsupported, "a Non-secure core");
        checkEq(b.chip.calls.size(), std::size_t{0}, "no routine called");
    }
    testCase("a core that never halts at the vector: a timeout after the vector's time");
    {
        Bench b;
        b.chip.core.haltAfterPolls = 1'000'000;
        auto const before          = b.clock.now();
        auto const r               = b.flash.open();
        check(!r && r.error() == Error::timeout, "a timeout");
        // the vector's time and the rest of open() (its halt's polls, the reset's wait); a halt that waits its
        // CortexM::haltPolls in every try would be some 200 times that
        auto const took = b.clock.now() - before;
        check(took >= Bench::Writer::vectorTime, "not before the vector's time");
        check(took < Bench::Writer::vectorTime + std::chrono::milliseconds{100},
              "as long as the vector's time");
        b.chip.core.haltAfterPolls = 0;
        check(b.flash.open().has_value(), "the next open, with a core that halts");
    }
}

void injectedFailures() {
    testCase("the link lost in an erase: the next write repairs the sector");
    {
        Bench      b;
        auto const data = pattern(5);
        check(writeSector(b, Bench::Writer::base, data).value_or(false),
              "programmed (opened by itself)");
        auto const other     = pattern(6);
        b.chip.duringRoutine = [&b](Routine r, unsigned poll) {
            // (the call behind this poll's read only switches overrun detection on again: the one after it)
            if(r == Routine::rangeErase && poll == 3) { b.target.loseCall = 1; }
        };
        auto const lost = writeSector(b, Bench::Writer::base, other);
        check(!lost && lost.error() == Error::phy, "the poll failed");
        check(!b.flash.isOpen(), "not open after it");
        b.chip.duringRoutine = {};
        auto const again     = writeSector(b, Bench::Writer::base, other);
        check(again.has_value() && *again, "written again");
        check(b.flashHolds(Bench::Writer::base, other), "holds the new data");
        checkEq(b.chip.chipResets, 2U, "opened again: a second reset");
        // the erase the link loss stopped was halted and reset away before it finished
        checkEq(b.chip.sectorErases[0], 2U, "erased in each write that finished");
    }
    testCase("the chip reset in a program: the next write repairs it");
    {
        Bench      b;
        auto const data      = pattern(7);
        b.chip.duringRoutine = [&b](Routine r, unsigned poll) {
            if(r == Routine::rangeProgram && poll == 5) { b.chip.interrupt(); }
        };
        auto const r = writeSector(b, Bench::Writer::base + 0x2000, data);
        check(!r && r.error() == Error::timeout, "no return: a timeout");
        check(b.chip.runsFirmware(), "the firmware booted (the vector is one-shot)");
        check(!b.flashHolds(Bench::Writer::base + 0x2000, data), "half programmed");
        b.chip.duringRoutine = {};
        check(writeSector(b, Bench::Writer::base + 0x2000, data).value_or(false), "written again");
        check(b.flashHolds(Bench::Writer::base + 0x2000, data), "whole");
    }
    testCase("a routine that never returns: a timeout, then the repair");
    {
        Bench b;
        b.chip.neverReturns = Routine::rangeErase;
        auto const data     = pattern(8);
        auto const r        = writeSector(b, Bench::Writer::base, data);
        check(!r && r.error() == Error::timeout, "a timeout");
        check(b.chip.routineRunning(), "still in the routine");
        b.chip.neverReturns.reset();
        check(writeSector(b, Bench::Writer::base, data).value_or(false),
              "written after a new open");
        check(b.flashHolds(Bench::Writer::base, data), "holds it");
    }
    testCase(
      "a routine that never returns on a link that slows down: a timeout after the erase's time");
    {
        Bench b{clocksLeft};
        check(b.flash.open().has_value(), "open");
        b.chip.neverReturns = Routine::rangeErase;
        // from the erase's first poll on an access outlasts a transfer and its most idle cycles, and the link's clock
        // is a quarter: each poll from there on a few times as long
        b.chip.duringRoutine = [&b](Routine r, unsigned poll) {
            if(r == Routine::rangeErase && poll == 1) {
                b.target.accessTime = 300;
                static_cast<void>(b.target.slower() && b.target.slower());
            }
        };
        auto const before = b.clock.now();
        auto const r      = writeSector(b, Bench::Writer::base, pattern(8));
        auto const took   = b.clock.now() - before;
        check(!r && r.error() == Error::timeout, "a timeout");
        check(b.target.clockSteps >= 2U, "the link slowed down in the wait");
        std::printf("a hung erase on a link that slowed down %u times: %lld ms\n",
                    b.target.clockSteps,
                    static_cast<long long>(
                      std::chrono::duration_cast<std::chrono::milliseconds>(took).count()));
        auto const bound = b.flash.callBoundOf(Plan::EraseCall{.offset     = 0,
                                                               .bytes      = Plan::sectorBytes,
                                                               .blockBytes = Plan::sectorBytes,
                                                               .command    = Plan::sectorErase});
        check(took >= bound, "not before the erase's time");
        // the plan and the stage in front of it, one poll after the bound: tens of ms
        check(took < bound + std::chrono::milliseconds{150},
              "as long as the erase's time, not its polls at the clock it began with");
    }
    testCase("a deadline: no wait goes on past it, no step starts after it");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        b.chip.neverReturns = Routine::rangeErase;
        auto const before   = b.clock.now();
        b.flash.endBy(before + std::chrono::milliseconds{300});
        auto const r    = writeSector(b, Bench::Writer::base, pattern(8));
        auto const took = b.clock.now() - before;
        check(!r && r.error() == Error::timeout, "a timeout");
        check(took >= std::chrono::milliseconds{300}, "not before the deadline");
        check(took < std::chrono::milliseconds{400}, "at the deadline, not after the erase's time");
        auto const transfers = b.target.transfers;
        check(!b.flash.open().has_value(), "open() after the deadline: refused");
        checkEq(b.target.transfers, transfers, "without a transfer");
        b.flash.endBy(std::nullopt);
        b.chip.neverReturns.reset();
        check(writeSector(b, Bench::Writer::base, pattern(8)).value_or(false),
              "without one: written after a new open");
    }
    testCase("a flash that does not take the data: flashMismatch, still open");
    {
        Bench b;
        b.chip.deafSector = 0x3000;
        auto const r      = writeSector(b, Bench::Writer::base + 0x3000, pattern(9));
        check(!r && r.error() == Error::flashMismatch, "flashMismatch");
        check(b.flash.isOpen(), "the routines returned: still open");
        check(writeSector(b, Bench::Writer::base + 0x4000, pattern(9)).value_or(false),
              "another sector works");
        b.chip.deafSector.reset();
        check(writeSector(b, Bench::Writer::base + 0x3000, pattern(9)).value_or(false),
              "and that one, once it takes");
    }
    testCase("WAITs on every access, debug state lost in the reset, a stack limit left");
    {
        Bench b;
        b.target.accessTime       = 60;   // an access outlasts a transfer
        b.chip.debugSurvivesReset = false;
        b.chip.mspLimitAtVector   = 0x2007'0000;
        b.chip.watchdogCtrl       = 0x4700'0000;   // the firmware's watchdog on
        b.chip.routinePolls[static_cast<std::size_t>(Routine::rangeErase)] = 200;
        auto const data                                                    = pattern(10);
        check(writeSector(b, Bench::Writer::base, data).value_or(false), "programmed");
        check(b.target.waits > 0U, "with WAITs");
        checkEq(b.chip.faults, 0U, "no fault");
        checkEq(b.chip.bites, 0U, "the watchdog never bit");
        check(b.flashHolds(Bench::Writer::base, data), "holds it");
    }
}

void closeAfterFailure() {
    testCase(
      "close() after a write that failed in a routine: the chip reset, the core at its vector");
    {
        Bench b{clocksLeft};
        b.chip.powmanWdsel  = 0x0100;   // RESET_SWCORE, the firmware's
        b.chip.neverReturns = Routine::rangeErase;
        auto const r        = writeSector(b, Bench::Writer::base, pattern(12));
        check(!r && r.error() == Error::timeout, "the erase never returned");
        check(b.chip.routineRunning(), "the core still in it");
        check(b.flash.close(true).has_value(), "close");
        check(!b.chip.routineRunning(), "out of the routine");
        auto const pc = b.cpu.readRegister(CoreRegister::pc);
        check(b.chip.coreHalted() && pc.has_value() && *pc == (b.chip.core.resetVector & ~1U),
              "the core held at its reset vector");
        checkEq(b.chip.wdsel, 0U, "PSM WDSEL as found");
        checkEq(b.chip.powmanWdsel, 0x0100U, "POWMAN WDSEL as found");
        checkEq(b.chip.powmanWdselAtTrigger,
                0U,
                "and 0 at the trigger: the scratch registers kept");
        checkEq(b.chip.chipResets, 2U, "one reset to open, one to close: no open in between");
        checkEq(b.chip.scratch[4], 0U, "no vector armed");
        check(b.flash.close(true).has_value(), "a second close: nothing left to do");
        checkEq(b.chip.chipResets, 2U, "and no reset for it");
    }
    // The word the stub lies on, where an image may count its boots: each closing leaves another odd value there.
    using Word              = Rp2350::FlashRam::WordUnderStub;
    auto const putUnderStub = [](Bench& b, std::uint32_t v) {
        for(unsigned i = 0; i < 4; ++i) {
            b.chip.sram[i] = static_cast<std::uint8_t>(v >> (8U * i));
        }
    };
    auto const underStub = [](Bench& b) { return b.chip.sramWord(Rp2350::FlashRam::stub); };
    static_assert(Word::changed(0x40U) == 0x41U && Word::changed(0x41U) == 0x43U
                  && Word::changed(0xFFFF'FFFFU) == 1U);
    testCase("close(): the word under the stub goes on from what it was, before the image runs");
    for(bool const haltAtVector : {false, true}) {
        Bench b;
        putUnderStub(b, 0x0000'1234);
        std::uint32_t atBoot = 0;
        b.chip.onBoot        = [&] { atBoot = underStub(b); };
        check(writeSector(b, Bench::Writer::base, pattern(21)).value_or(false), "a sector");
        check(b.flash.close(haltAtVector).has_value(), "close");
        checkEq(underStub(b), 0x0000'1235U, "odd, and another value");
        if(!haltAtVector) { checkEq(atBoot, 0x0000'1235U, "in front of the first instruction"); }
        // the image counts its boot (even again), and the next flashing goes on from there
        putUnderStub(b, 0x0000'1238);
        check(b.flash.open().has_value() && b.flash.close(haltAtVector).has_value(),
              "the next one");
        checkEq(underStub(b), 0x0000'1239U, "no two flashings leave the same");
    }
    testCase("a flashing that was cut left the stub there: the word known from before goes on");
    {
        Bench b;
        putUnderStub(b, 0x0000'0040);
        check(b.flash.open().has_value(), "open");
        b.chip.interrupt();   // a reset of the chip from elsewhere: the stub stays in the SRAM
        b.flash.chipWasReset();
        check(underStub(b) != 0x40U, "the stub is still there");
        check(b.flash.open().has_value() && b.flash.close(true).has_value(), "the next flashing");
        checkEq(underStub(b), 0x0000'0041U, "the word of before the cut, changed - not the stub's");
    }
    testCase("a writer that finds the stub and never saw the word: the word stays as it is");
    {
        Bench b;
        putUnderStub(b, Rp2350::FlashRam::WordUnderStub::stub);
        check(b.flash.open().has_value() && b.flash.close(true).has_value(), "a flashing");
        checkEq(underStub(b), Word::stub, "nothing known to put there");
    }
    testCase("the word under the stub cannot be written: the flashing ends all the same");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        b.chip.onChipReset = [&b] {
            b.chip.faultsAt = [](std::uint32_t address, bool write) {
                return write && (address & ~3U) == Rp2350::FlashRam::stub;
            };
        };
        check(b.flash.close(false).has_value(), "close: the flash is right, the count is an extra");
        b.chip.faultsAt = {};
        letBoot(b);
        check(b.chip.runsFirmware(), "the image runs");
    }
    testCase("the word under the stub cannot be read: open()'s error, the stub not written");
    {
        Bench b;
        putUnderStub(b, 0x0000'0040);
        b.chip.faultsAt = [](std::uint32_t address, bool write) {
            return !write && (address & ~3U) == Rp2350::FlashRam::stub;
        };
        auto const r = b.flash.open();
        check(!r && r.error() == Error::accessFault, "told");
        checkEq(underStub(b), 0x0000'0040U, "the word is the image's");
        b.chip.faultsAt = {};
        check(b.flash.open().has_value() && b.flash.close(true).has_value(), "the next flashing");
    }
    testCase("close(false): the image boots");
    {
        Bench b;
        check(writeSector(b, Bench::Writer::base, pattern(14)).value_or(false), "a sector");
        check(b.flash.close(false).has_value(), "close");
        letBoot(b);
        check(b.chip.runsFirmware() && !b.chip.coreHalted(), "the firmware runs");
        check(b.chip.clocks == b.chip.clocksAtReset, "on the clocks of a reset");
        checkEq(b.chip.wdsel, 0U, "PSM WDSEL as found");
    }
    testCase(
      "close() on a chip whose reset takes the debug state: the image boots and is left alone");
    for(unsigned const way : {0U, 1U, 2U, 3U}) {
        bool const haltAtVector = (way & 1U) != 0;
        Bench      b;
        b.chip.wdsel = 0x0000'0F00;   // the old image's
        check(b.flash.open().has_value(), "open");
        b.chip.debugSurvivesReset = false;
        // C_DEBUGEN 0 is the proof by itself: C_HALT reads UNKNOWN then (DDI0553B.y D1.2.39), here as 1
        b.chip.core.haltReadsUnknown = (way & 2U) != 0;
        unsigned const resets        = b.chip.chipResets;
        // the new image's start-up: its own watchdog selection
        b.chip.onChipReset = [&b] { b.chip.wdsel = 0x0000'0123; };
        check(b.flash.close(haltAtVector).has_value(), "close: the reset is known to be made");
        checkEq(b.chip.chipResets,
                resets + 1U,
                "one reset: no second trigger at an image that runs");
        checkEq(b.chip.wdsel, 0x0000'0123U, "the image's own PSM WDSEL is not written over");
        letBoot(b);
        check(b.chip.runsFirmware(), "no vector catch held the core: the firmware runs");
        check(b.chip.clocks == b.chip.clocksAtReset, "on the clocks of a reset");
        check(!b.flash.owesReset(), "nothing is owed");
        check(underStub(b) == Word::stub, "nor anything written into the SRAM it may use already");
        // the next flashing finds the image's selection, not the old one
        check(b.flash.open().has_value() && b.flash.close(true).has_value(), "the next flashing");
        checkEq(b.chip.wdsel, 0x0000'0123U, "puts back what the image had set");
    }
    testCase("close(false): the selections are put back before the image's first instruction");
    {
        Bench b;
        b.chip.wdsel       = 0x0000'0F00;   // the old image's
        b.chip.powmanWdsel = 0x0100;
        check(writeSector(b, Bench::Writer::base, pattern(16)).value_or(false), "a sector");
        std::uint32_t wdselAtBoot  = 0;
        std::uint32_t powmanAtBoot = 0;
        unsigned      boots        = 0;
        b.chip.onBoot              = [&] {
            ++boots;
            wdselAtBoot  = b.chip.wdsel;
            powmanAtBoot = b.chip.powmanWdsel;
        };
        check(b.flash.close(false).has_value(), "close");
        checkEq(boots, 1U, "the ROM started once");
        checkEq(wdselAtBoot, 0x0000'0F00U, "with PSM WDSEL as found");
        checkEq(powmanAtBoot, 0x0100U, "and POWMAN WDSEL as found");
        letBoot(b);
        check(b.chip.runsFirmware() && !b.chip.coreHalted(), "the firmware runs");
        check(!b.flash.owesReset(), "nothing is owed");
    }
    testCase("the closing reset is prepared like open()'s: selections, AUXCTRL, FRCE_OFF");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        // what a routine or a half-made open() can have left
        b.chip.wdsel        = 0x0000'0001;
        b.chip.auxCtrl      = 0;
        b.chip.frceOff      = 1U << 3U;
        b.chip.auxAtTrigger = false;
        check(b.flash.close(true).has_value(), "close");
        checkEq(b.chip.wdselAtTrigger, 0x01FF'FFFEU, "every stage but PROC_COLD at the trigger");
        check(b.chip.auxAtTrigger, "AUXCTRL bit 0 set before it (Table 1435)");
        checkEq(b.chip.frceOffAtTrigger, 0U, "FRCE_OFF 0 at the trigger (RP2350-E19)");
        checkEq(b.chip.bootHangs, 0U, "no boot hung");
        check(b.chip.coreHalted(), "held at the vector");
    }
    testCase(
      "a core the vector catch holds late: waited for, held, the selections put back, let go");
    {
        Bench b;
        b.chip.wdsel = 0x0000'0F00;   // the old image's
        check(b.flash.open().has_value(), "open");
        b.chip.core.vectorCatchPolls = 200;   // still in its reset meanwhile: not halted, C_HALT 0
        std::uint32_t wdselAtBoot    = 0;
        unsigned      boots          = 0;
        b.chip.onBoot                = [&] {
            ++boots;
            wdselAtBoot = b.chip.wdsel;
        };
        auto const before = b.clock.now();
        check(b.flash.close(false).has_value(), "close");
        check(b.clock.now() - before > std::chrono::milliseconds{5}
                && b.clock.now() - before < Bench::Writer::catchTime,
              "the catch came late, within catchTime");
        checkEq(boots, 1U, "the ROM started once, let go by close()");
        checkEq(wdselAtBoot, 0x0000'0F00U, "with PSM WDSEL as found");
        letBoot(b);
        check(b.chip.runsFirmware() && !b.flash.owesReset(), "the firmware runs, nothing owed");
    }
    testCase("an access that faults in front of the closing trigger: close()'s error as it is");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        unsigned const resets = b.chip.chipResets;
        // DEMCR, read to arm the vector catch
        b.chip.faultsAt = [](std::uint32_t address, bool write) {
            return !write && (address & ~3U) == 0xE000'EDFCU;
        };
        auto const closed = b.flash.close(false);
        check(!closed && closed.error() == Error::accessFault,
              "not taken for a reset that was made and not seen");
        checkEq(b.chip.chipResets, resets, "no reset");
        check(b.chip.coreHalted() && b.flash.owesReset(), "halted, the reset owed");
        b.chip.faultsAt = {};
        check(b.flash.close(false).has_value(), "the next close makes it");
        checkEq(b.chip.chipResets, resets + 1U, "one reset");
    }
    testCase(
      "a selection that cannot be put back behind the reset: close()'s error, the reset made");
    {
        Bench b;
        b.chip.wdsel = 0x0000'0F00;   // the old image's
        check(b.flash.open().has_value(), "open");
        unsigned const resets = b.chip.chipResets;
        b.chip.onChipReset    = [&b] {
            b.chip.faultsAt = [](std::uint32_t address, bool write) {
                return write && (address & ~3U) == 0x4001'8008U;   // PSM WDSEL
            };
        };
        auto const closed = b.flash.close(false);
        check(!closed && closed.error() == Error::accessFault, "told");
        checkEq(b.chip.chipResets, resets + 1U, "the reset was made");
        check(!b.flash.owesReset(), "and is not owed");
        b.chip.faultsAt = {};
        letBoot(b);
        check(b.chip.runsFirmware(), "the image was let go all the same");
        check(b.chip.clocks == b.chip.clocksAtReset, "on the clocks of a reset");
    }
    testCase("a core that does not halt and a reset that does not come: not taken for reset");
    {
        Bench b;
        b.chip.neverReturns = Routine::rangeErase;
        check(!writeSector(b, Bench::Writer::base, pattern(17)).has_value(),
              "the erase never returned");
        check(b.chip.routineRunning(), "the core still in it");
        b.chip.core.haltAfterPolls = 100'000'000;   // the halt request stands, the core runs on
        b.chip.triggerIgnored      = true;
        unsigned const resets      = b.chip.chipResets;
        auto const     closed      = b.flash.close(false);
        check(!closed && closed.error() == Error::timeout,
              "a core that runs with C_HALT still 1 was not reset");
        checkEq(b.chip.chipResets, resets, "no reset");
        check(b.flash.owesReset(), "the reset is owed");
        b.chip.triggerIgnored      = false;
        b.chip.core.haltAfterPolls = 0;
        b.chip.neverReturns.reset();
        check(b.flash.close(false).has_value(), "the next close makes it");
        checkEq(b.chip.chipResets, resets + 1U, "one reset");
        letBoot(b);
        check(b.chip.runsFirmware(), "the firmware runs");
    }
    testCase("close() that cannot reset the chip says so, and the next one does it");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        unsigned const resets = b.chip.chipResets;
        b.target.loseSamples  = true;
        check(!b.flash.close(false).has_value(), "the link lost: an error");
        checkEq(b.chip.chipResets, resets, "no reset");
        check(b.chip.coreHalted(),
              "the core still halted in the stub: nothing ran on a raised clock");
        b.target.loseSamples = false;
        check(b.flash.close(false).has_value(), "the next close makes it");
        checkEq(b.chip.chipResets, resets + 1U, "one reset");
        letBoot(b);
        check(b.chip.runsFirmware(), "the firmware runs");
    }
    testCase(
      "close() whose reset does not come: a timeout, the core never let go on the raised clock");
    {
        Bench b;
        check(writeSector(b, Bench::Writer::base, pattern(15)).value_or(false), "a sector");
        check(!(b.chip.clocks == b.chip.clocksAtReset), "the clock is raised");
        b.chip.triggerIgnored = true;
        for(bool const haltAtVector : {false, true}) {
            auto const r = b.flash.close(haltAtVector);
            check(!r && r.error() == Error::timeout, "close: no reset seen");
            check(b.chip.coreHalted() && !b.chip.runsFirmware(), "the core stays halted");
        }
        b.chip.triggerIgnored = false;
        check(b.flash.close(false).has_value(), "the next close resets the chip");
        letBoot(b);
        check(b.chip.runsFirmware() && b.chip.clocks == b.chip.clocksAtReset,
              "the firmware runs on the clocks of a reset");
    }
    testCase("close() of a writer refused at the ROM's table: the target as it was");
    {
        Bench b;
        b.chip.removeEntry(SwdSim::Rp2350Chip::code('R', 'P'));
        check(!b.flash.open().has_value(), "refused");
        check(b.flash.close(true).has_value(), "close");
        checkEq(b.chip.chipResets, 0U, "no reset");
        check(b.chip.runsFirmware(), "the firmware still runs");
    }
    testCase("FlashTuning::closeByChipReset false: the core left at the stub, and no clock raised");
    {
        Bench b{Rp2350::FlashTuning{.closeByChipReset = false}};
        b.chip.neverReturns = Routine::rangeErase;
        check(!writeSector(b, Bench::Writer::base, pattern(12)).has_value(),
              "the erase never returned");
        b.chip.neverReturns.reset();
        check(!b.flash.owesReset(),
              "no reset of the chip is owed by a writer that closes without one");
        check(b.flash.close(true).has_value(), "close");
        auto const pc = b.cpu.readRegister(CoreRegister::pc);
        check(b.chip.coreHalted() && pc.has_value() && *pc == Rp2350::FlashRam::returnTo,
              "the core halted at the stub");
        check(b.flash.close(true).has_value(), "a second close: nothing left to do");
        check(b.chip.xipReadable && !b.chip.cacheStale(), "readable, no stale line");
        checkEq(b.chip.chipResets, 2U, "made by a second open");
        check(b.chip.clockWrites.empty(), "no clock register written");
        check(b.flash.clockInfo().rung == Rp2350::ClockRung::asFound, "the clocks as found");
        checkEq(b.chip.wdsel, 0U, "PSM WDSEL as found");
    }
}

void bootPath() {
    testCase(
      "the chip's reset whose S_RESET_ST a read took: known by the vector catch, open() all the "
      "same");
    {
        Bench b;
        b.chip.core.resetFlagLost = true;
        auto const opened         = b.flash.open();
        check(opened.has_value(), "open");
        checkEq(b.chip.core.demcr & Kvasir::Swd::Scs::demcrVcCoreReset,
                0U,
                "the vector catch taken back");
        check(writeSector(b, Bench::Writer::base, pattern(15)).value_or(false), "programmed");
    }
    testCase(
      "the firmware's core stays halted until the reset: the vector catch's DHCSR write keeps "
      "C_HALT");
    {
        Bench    b;
        unsigned runs     = 0;
        b.chip.core.onRun = [&b, &runs, run = b.chip.core.onRun] {
            if(b.chip.core.registers[15] == SwdSim::Rp2350Chip::firmwarePc) { ++runs; }
            run();
        };
        check(b.flash.open().has_value(), "open");
        checkEq(runs, 0U, "the old firmware never let run");
    }
    testCase("RP2350-E19: a FRCE_OFF bit other than PROC1 does not reach the reset");
    for(std::uint32_t const forced : {1U << 3U, 1U << 24U, (1U << 24U) | (1U << 12U)}) {
        Bench b;
        b.chip.frceOff = forced;   // the firmware's
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.frceOffAtTrigger, 0U, "FRCE_OFF 0 at the trigger");
        checkEq(b.chip.bootHangs, 0U, "the boot path did not hang");
        checkEq(b.chip.frceOff, 0U, "core 1 on again");
    }
    testCase("POWMAN WDSEL: the trigger does not reset the switched core domain");
    {
        Bench b;
        b.chip.powmanWdsel = 0x1111;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.powmanWdselAtTrigger, 0U, "cleared at the trigger");
        check(b.flash.close(true).has_value(), "close");
        checkEq(b.chip.powmanWdsel, 0x1111U, "put back");
    }
    testCase("the old firmware's core 1 or DMA writing the stub's SRAM");
    for(auto const writer :
        {SwdSim::Rp2350Chip::StubWriter::core1, SwdSim::Rp2350Chip::StubWriter::dma})
    {
        Bench b;
        b.chip.stubWriter = writer;
        check(writeSector(b, Bench::Writer::base, pattern(14)).value_or(false), "programmed");
        check(b.flashHolds(Bench::Writer::base, pattern(14)), "holds it");
    }
    {
        Bench b;
        b.chip.stubWriter = SwdSim::Rp2350Chip::StubWriter::bootPath;
        auto const r      = b.flash.open();
        check(!r && r.error() == Error::unsupported, "a boot path that writes the BKPT");
        checkEq(b.chip.calls.size(), std::size_t{0}, "no routine called");
    }
    testCase("PSM DONE behind FRCE_OFF: core 1 still running, a released SRAM bank not ready yet");
    {
        Bench b;
        b.chip.stubWriter     = SwdSim::Rp2350Chip::StubWriter::core1;
        b.chip.psmOffAccesses = 40;   // ten reads of DONE
        check(writeSector(b, Bench::Writer::base, pattern(16)).value_or(false), "programmed");
        check(b.flashHolds(Bench::Writer::base, pattern(16)), "holds it");
    }
    {
        Bench b;
        b.chip.frceOff       = 1U << 10U;   // the firmware's: SRAM0, the stub's bank, held in reset
        b.chip.psmOnAccesses = 40;
        check(writeSector(b, Bench::Writer::base, pattern(17)).value_or(false), "programmed");
        check(b.flashHolds(Bench::Writer::base, pattern(17)), "holds it");
    }
    testCase("core 1 that does not power down: a timeout, core 1 on again, the repair");
    {
        Bench b;
        b.chip.psmOffAccesses = 1'000'000;
        auto const data       = pattern(18);
        auto const r          = writeSector(b, Bench::Writer::base, data);
        check(!r && r.error() == Error::timeout, "a timeout");
        checkEq(b.chip.chipResets, 0U, "no reset");
        checkEq(b.chip.frceOff, 0U, "FRCE_OFF 0 again: core 1 on");
        b.chip.psmOffAccesses = 0;
        check(writeSector(b, Bench::Writer::base, data).value_or(false),
              "written after a new open");
        check(b.flashHolds(Bench::Writer::base, data), "holds it");
    }
    testCase(
      "the boot path's time: the ROM left alone until it took the vector, then the core halted "
      "there");
    for(unsigned const polls : {0U, 1U, 300U}) {
        Bench b;
        b.chip.bootPolls = polls;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.faults, 0U, "no fault: no routine called before the salt");
        checkEq(b.chip.bootHalts, 0U, "no halt in the boot path, however long it is");
        check(writeSector(b, Bench::Writer::base, pattern(19)).value_or(false), "programmed");
    }
    {
        Bench b;
        b.chip.bootPolls           = 300;
        b.chip.core.haltAfterPolls = 2;   // a halt that takes some polls to show
        check(b.flash.open().has_value(), "open, with a slow halt");
        checkEq(b.chip.faults, 0U, "no fault");
    }
    testCase("a halt in the boot path faults it (seen on a chip): none is made");
    for(unsigned const polls : {1U, 8U, 300U}) {
        Bench b;
        b.chip.bootPolls      = polls;
        b.chip.bootHaltFaults = true;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.faults, 0U, "no fault in the boot path");
        checkEq(b.chip.bootHalts, 0U, "no halt in it");
        check(writeSector(b, Bench::Writer::base, pattern(21)).value_or(false), "programmed");
        check(b.flash.open().has_value(), "open again: a second reset and boot path");
        checkEq(b.chip.chipResets, 2U, "two resets");
        checkEq(b.chip.faults, 0U, "still no fault");
    }
    testCase(
      "SCRATCH4 cleared, the vector not taken (a BOOTDIS flag): a timeout, the old firmware "
      "booted");
    {
        Bench b;
        b.chip.vectorTaken = false;
        auto const r       = b.flash.open();
        check(!r && r.error() == Error::timeout, "a timeout");
        checkEq(b.chip.scratch[4], 0U, "the ROM cleared the magic word");
        check(b.chip.runsFirmware(), "the old firmware booted");
    }
    testCase("DEMCR.VC_CORERESET left set: cleared before the reset");
    {
        Bench b;
        check(
          b.memory.write32(Kvasir::Swd::Scs::demcr, Kvasir::Swd::Scs::demcrVcCoreReset).has_value(),
          "the vector catch set");
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.faults, 0U, "no fault");
    }
    testCase("the vector in an exception handler: refused");
    {
        Bench b;
        b.chip.ipsrAtVector = 3;   // HardFault
        auto const r        = b.flash.open();
        check(!r && r.error() == Error::unsupported, "not Thread mode");
        checkEq(b.chip.calls.size(), std::size_t{0}, "no routine called");
    }
    testCase("an address translation the boot path leaves: undone");
    {
        Bench b;
        b.chip.translationAtVector = 0x1000;
        b.chip.flash.assign(b.chip.flash.size(), 0x00);
        auto const data = pattern(15);
        check(writeSector(b, Bench::Writer::base, data).value_or(false), "programmed");
        check(b.flashHolds(Bench::Writer::base, data), "holds it");
    }
    testCase("a 32-bit table pointer: both halves read");
    {
        Bench b;
        b.chip.table.insert(b.chip.table.begin(),
                            {
                              SwdSim::Rp2350Chip::code('R', 'P'),
                              0x000C,
                              {0x1101, 0x0001}
        });
        b.chip.buildRom();
        auto const r = b.flash.open();
        check(!r && r.error() == Error::unsupported, "0x00011101: outside the ROM");
    }
    testCase("isSector");
    {
        using W = Bench::Writer;
        check(W::isSector(W::base) && W::isSector(W::base + 0x00FF'F000U), "the first, the last");
        check(!W::isSector(W::base - 0x1000U) && !W::isSector(W::base + 0x0100'0000U)
                && !W::isSector(W::base + 0x0800U),
              "below, above, off a sector");
    }
}

void whyThisWay() {
    testCase("a call from a halt at the reset vector faults: no salt yet");
    {
        Bench b;
        check(b.cpu.reset(true).has_value(), "halted at the vector");
        check(b.memory.write32(Rp2350::FlashRam::stub, Thumb::bkpt).has_value(), "the BKPT");
        Kvasir::Swd::CallFrame const frame{Rp2350::FlashRam::returnTo, Rp2350::FlashRam::stackTop};
        auto const r = Kvasir::Swd::call(b.cpu,
                                         frame,
                                         SwdSim::Rp2350Chip::entryOf(Routine::stateReset) | 1U,
                                         {},
                                         100);
        check(!r && r.error() == Error::timeout, "no return");
        checkEq(b.chip.faults, 1U, "an RCP fault");
    }
    testCase(
      "a call: arguments, the return, a running core refused, more than four arguments refused");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        Kvasir::Swd::CallFrame const frame{Rp2350::FlashRam::returnTo, Rp2350::FlashRam::stackTop};
        std::array<std::uint32_t, 5> const five{};
        auto const many = Kvasir::Swd::call(b.cpu, frame, b.flash.routines().flushCache, five, 100);
        check(!many && many.error() == Error::unsupported, "five arguments");
        check(b.cpu.go().has_value(), "let it run (at the BKPT: it halts again)");
        check(b.memory.write32(Rp2350::FlashRam::stub, 0xE7FE'E7FEU).has_value(), "now a spin");
        check(b.cpu.halt().has_value() && b.cpu.go().has_value(), "running in the spin");
        auto const running
          = Kvasir::Swd::call(b.cpu, frame, b.flash.routines().flushCache, {}, 100);
        check(!running && running.error() == Error::timeout, "a running core");
        check(b.cpu.halt().has_value(), "halted");
        auto const spin = Kvasir::Swd::call(b.cpu, frame, b.flash.routines().flushCache, {}, 100);
        check(!spin && spin.error() == Error::timeout, "the return is no BKPT: never halts there");
    }
    testCase("a halt at another BKPT is no return");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        std::uint32_t const other = Rp2350::FlashRam::stub + 0x10U;
        check(b.memory.write32(other, Thumb::bkpt).has_value(), "a second BKPT");
        Kvasir::Swd::CallFrame const real{Rp2350::FlashRam::returnTo, Rp2350::FlashRam::stackTop};
        Kvasir::Swd::CallFrame const wrong{other, Rp2350::FlashRam::stackTop};
        check(Kvasir::Swd::startCall(b.cpu, wrong, b.flash.routines().flushCache, {}).has_value(),
              "started, returning to the other BKPT");
        auto const r = Kvasir::Swd::finishCall(b.cpu, real, 100);
        check(!r && r.error() == Error::timeout, "halted elsewhere: not a return");
        auto const pc = b.cpu.readRegister(CoreRegister::pc);
        check(b.chip.coreHalted() && pc.has_value() && *pc == other, "the core is halted there");
        check(Kvasir::Swd::call(b.cpu, real, b.flash.routines().flushCache, {}, 100).has_value(),
              "the same call returning to the stub's BKPT");
    }
    testCase("a call from a halt with EPSR.T clear or in an IT block: XPSR written as T alone");
    for(std::uint32_t const xpsr : {0U, Thumb::epsrT | 0x0600'0000U, Thumb::epsrT | 0x0000'FC00U}) {
        Bench b;
        check(b.flash.open().has_value(), "open");
        check(b.cpu.writeRegister(CoreRegister::xpsr, xpsr).has_value(), "the halted core's XPSR");
        Kvasir::Swd::CallFrame const frame{Rp2350::FlashRam::returnTo, Rp2350::FlashRam::stackTop};
        auto const r = Kvasir::Swd::call(b.cpu, frame, b.flash.routines().flushCache, {}, 100);
        check(r.has_value(), "the routine ran and returned");
        checkEq(b.chip.faults, 0U, "no INVSTATE, no conditional start");
        auto const after = b.cpu.readRegister(CoreRegister::xpsr);
        check(after.has_value() && (*after & 0x0600'FC00U) == 0, "no IT state left");
    }
    testCase("the read back goes through the cache: an ignored flush is a mismatch");
    {
        Bench b{clocksLeft};
        b.chip.flushIgnored = true;
        check(b.flash.open().has_value(), "open");
        auto const r = writeSector(b, Bench::Writer::base, pattern(11));
        check(!r && r.error() == Error::flashMismatch, "the stale line seen");
        check(b.chip.cacheStale(), "the cache is stale");
        check(b.flashHolds(Bench::Writer::base, pattern(11)), "though the flash holds it");
    }
}

// The read clock against the read's round trip (Rp2350Flash.hpp, "the speed of those reads"): an A3 or later boots on
// clk_sys up to 96.0 MHz (datasheet 8.3.1, Note); a board with its QSPI pads on IOVDD 1.8 V has a round trip of 3.6 ns
// out + 1.2 ns in (Table 1401) + tCLQV 6 ns (W25Q16JV) = 10.8 ns - longer than one clk_sys period (10.4 ns), the
// window CLKDIV 2 would leave.
void readClock() {
    testCase(
      "the fastest boot clock (96 MHz) and a 1.8 V QSPI supply: the window's reads at the fast "
      "divisor right");
    {
        Bench b;
        b.chip.makeA3(Kvasir::Units::hertz(96'000'000));
        b.chip.qspiRoundTrip = SwdSim::Rp2350Chip::Picoseconds{10'800};
        auto const data      = pattern(23);
        auto const r         = writeSector(b, Bench::Writer::base, data);
        check(r.has_value() && *r, "programmed, and read back right");
        check(b.flashHolds(Bench::Writer::base, data), "holds it");
        auto const again = writeSector(b, Bench::Writer::base, data);
        check(again.has_value() && !*again, "the same again: found right, not programmed");
        check(b.chip.sampleWindow() >= SwdSim::Rp2350Chip::Picoseconds{20'000},
              "twice the 3.3 V round trip (10.0 ns) in the window");
    }
}

// ---- the target's clock, the flash part's state and the end of a flashing

namespace Reg = Rp2350::FlashRegisters;
using Rp2350::ClockRung;

std::uint32_t hz(Kvasir::Units::Hertz h) { return h.numerical_value_in(mp_units::si::hertz); }

constexpr Kvasir::Units::Hertz hertz(std::uint32_t count) { return Kvasir::Units::hertz(count); }

constexpr Kvasir::Units::Hertz megahertz = hertz(1'000'000);

constexpr Kvasir::Units::Hertz mhz(std::uint32_t count) { return count * megahertz; }

// The windows with a W25Q16JV's round trip (the pads and its tCLQV 6 ns: 10.8 ns), the raise from a clock.
constexpr bool windowsHold(std::uint32_t        m0Timing,
                           std::uint32_t        directCsr,
                           Kvasir::Units::Hertz bound) {
    return Bench::Writer::windowsHold(
      m0Timing,
      directCsr,
      bound,
      Bench::Writer::roundTripOf(Bench::Writer::partRow({0xEF, 0x40, 0x15})),
      Bench::Writer::readSckMost);
}

constexpr std::optional<std::uint32_t> directCsrFor(std::uint32_t        m0Timing,
                                                    std::uint32_t        directCsr,
                                                    Kvasir::Units::Hertz bound) {
    return Bench::Writer::directCsrFor(
      m0Timing,
      directCsr,
      bound,
      Bench::Writer::roundTripOf(Bench::Writer::partRow({0xEF, 0x40, 0x15})),
      Bench::Writer::readSckMost);
}

using Registers = Bench::Writer::ClockRegisters;
using Raise     = Bench::Writer::Raise;

// An A2 as it is found (clk_sys from clk_ref, DIV 8) and an A3 (clk_sys on the oscillator, DIV 2, clk_ref / 5,
// randomised): what a raise is planned from.
constexpr Registers a2Found{.sysCtrl   = 0x40,
                            .sysDiv    = 0x1'0000,
                            .refDiv    = 0x1'0000,
                            .roscDiv   = 0xAA08,
                            .roscPhase = 8};
constexpr Registers a3Found{.sysCtrl   = 0x41,
                            .sysDiv    = 0x1'0000,
                            .refDiv    = 0x5'0000,
                            .roscDiv   = 0xAA02,
                            .roscPhase = 8,
                            .roscFreqA = 0x88};

constexpr Registers with(Registers     r,
                         std::uint32_t Registers::* member,
                         std::uint32_t              value) {
    r.*member = value;
    return r;
}

// 10.85 MHz found on an A2: the oscillator runs at 86.8 MHz, 95.5 MHz with the drift's margin - DIV 1, clk_ref / 8
static_assert(Bench::Writer::planRaise(a2Found,
                                       hertz(10'850'000))
              == Raise{.toAux   = true,
                       .refInt  = 8,
                       .roscDiv = 1,
                       .times   = 8,
                       .over    = 1});
// 19.6 MHz found (the fastest A2 boot clock, 8.1.2.2): 156.8 MHz would be above 150 MHz - DIV 2
static_assert(Bench::Writer::planRaise(a2Found,
                                       hertz(19'600'000))
              == Raise{.toAux   = true,
                       .refInt  = 4,
                       .roscDiv = 2,
                       .times   = 8,
                       .over    = 2});
// just at the limit with the drift's 10 %: 8 x 17.04 MHz x 1.1 = 149.95 MHz - and just above it
static_assert(Bench::Writer::planRaise(a2Found,
                                       hertz(17'040'000))
                ->roscDiv
              == 1);
static_assert(Bench::Writer::planRaise(a2Found,
                                       hertz(17'050'000))
                ->roscDiv
              == 2);
// PHASE.SHIFT not 0: "must be set to 0 before setting div=1" (Table 644)
static_assert(Bench::Writer::planRaise(with(a2Found,
                                            &Registers::roscPhase,
                                            9),
                                       hertz(10'850'000))
              == Raise{.toAux   = true,
                       .refInt  = 4,
                       .roscDiv = 2,
                       .times   = 8,
                       .over    = 2});
// a divider that does not divide evenly (3 -> 2): clk_ref's is rounded up, 1.5 -> 2 - slower than found, never faster
static_assert(Bench::Writer::planRaise(with(with(a2Found,
                                                 &Registers::roscDiv,
                                                 0xAA03),
                                            &Registers::roscPhase,
                                            9),
                                       hertz(10'000'000))
              == Raise{.toAux   = true,
                       .refInt  = 2,
                       .roscDiv = 2,
                       .times   = 3,
                       .over    = 2});
// an A3 at 48 MHz: 96 MHz x 1.1 x 1.22 = 128.8 MHz - DIV 1, clk_ref / 10 (as slow as found: 9.6 MHz)
static_assert(Bench::Writer::planRaise(a3Found,
                                       hertz(48'000'000))
              == Raise{.toAux   = false,
                       .refInt  = 10,
                       .roscDiv = 1,
                       .times   = 2,
                       .over    = 1});
// an A3 at 60 MHz: 120 MHz x 1.342 is above 150 MHz, and DIV 2 is what it has - nothing to gain
static_assert(!Bench::Writer::planRaise(a3Found,
                                        hertz(60'000'000)));
// the same without randomisation: 120 x 1.1 = 132 MHz - raised
static_assert(Bench::Writer::planRaise(with(a3Found,
                                            &Registers::roscFreqA,
                                            0),
                                       hertz(60'000'000))
                ->roscDiv
              == 1);
// arrangements this does not know: a divided clk_sys, clk_ref from the crystal, clk_sys on a PLL, a divider without
// its password or of 256, a clk_ref divider of 256
static_assert(!Bench::Writer::planRaise(with(a2Found,
                                             &Registers::sysDiv,
                                             0x2'0000),
                                        hertz(10'850'000)));
static_assert(!Bench::Writer::planRaise(with(a2Found,
                                             &Registers::refCtrl,
                                             2),
                                        hertz(10'850'000)));
static_assert(!Bench::Writer::planRaise(with(a3Found,
                                             &Registers::sysCtrl,
                                             0x01),
                                        hertz(48'000'000)));
static_assert(!Bench::Writer::planRaise(with(a2Found,
                                             &Registers::roscDiv,
                                             0x0008),
                                        hertz(10'850'000)));
static_assert(!Bench::Writer::planRaise(with(a2Found,
                                             &Registers::roscDiv,
                                             0xAA00),
                                        hertz(10'850'000)));
static_assert(!Bench::Writer::planRaise(with(a2Found,
                                             &Registers::refDiv,
                                             0),
                                        hertz(10'850'000)));
// a clk_ref divider that would not fit its 8 bits (40 x 8 = 320) takes the next oscillator divider: 40 x 8 / 2
static_assert(Bench::Writer::planRaise(with(a2Found,
                                            &Registers::refDiv,
                                            0x28'0000),
                                       hertz(250'000))
              == Raise{.toAux   = true,
                       .refInt  = 160,
                       .roscDiv = 2,
                       .times   = 320,
                       .over    = 2});

constexpr std::uint32_t m0(std::uint32_t clkdiv,
                           std::uint32_t rxdelay) {
    return 0x4000'0000U | (rxdelay << 8U) | clkdiv;
}

constexpr std::uint32_t direct(std::uint32_t clkdiv,
                               std::uint32_t rxdelay) {
    return (rxdelay << 30U) | (clkdiv << 22U);
}

// The windows (12.14.3.1; Table 1401; tCLQV 6 ns): 10.8 ns of round trip, 11.88 ns asked for.
// at 10 MHz any divisor's window is wide - but RXDELAY 2 at divisor 1 samples behind the next launch
static_assert(windowsHold(m0(1,
                             0),
                          direct(1,
                                 0),
                          mhz(10)));
static_assert(!windowsHold(m0(1,
                              2),
                           direct(1,
                                  0),
                           mhz(10)));
static_assert(!windowsHold(m0(2,
                              0),
                           direct(2,
                                  3),
                           mhz(10)));
// 150 MHz, RXDELAY 2 / 0 as read on a chip: divisor 3's direct window is 10.0 ns - 4 is the least
static_assert(!windowsHold(m0(2,
                              2),
                           direct(2,
                                  0),
                           mhz(150)));   // SCK 75 MHz
static_assert(!windowsHold(m0(3,
                              2),
                           direct(3,
                                  0),
                           mhz(150)));
static_assert(windowsHold(m0(4,
                             2),
                          direct(4,
                                 0),
                          mhz(150)));
// 96.4 MHz (the oscillator of 86.8 MHz with its margin): 2 leaves direct mode 10.4 ns, 3 is the least
static_assert(!windowsHold(m0(2,
                              2),
                           direct(2,
                                  0),
                           hertz(96'400'000)));
static_assert(windowsHold(m0(3,
                             2),
                          direct(3,
                                 0),
                          hertz(96'400'000)));
// the round trip has 10 % on top: 1.5 periods of 134 MHz are 11.19 ns - more than 10.8 ns, less than 11.88 ns
static_assert(!windowsHold(m0(3,
                              2),
                           direct(3,
                                  0),
                           mhz(134)));
static_assert(windowsHold(m0(3,
                             2),
                          direct(3,
                                 0),
                          mhz(126)));
static_assert(!windowsHold(m0(3,
                              0),
                           direct(3,
                                  2),
                           mhz(134)));
// each window alone decides
static_assert(windowsHold(m0(2,
                             2),
                          direct(2,
                                 1),
                          hertz(96'400'000)));
static_assert(!windowsHold(m0(2,
                              0),
                           direct(2,
                                  1),
                           hertz(96'400'000)));
// the 03h read's clock: 50 MHz at most
static_assert(windowsHold(m0(2,
                             2),
                          direct(4,
                                 0),
                          mhz(100)));
static_assert(!windowsHold(m0(2,
                              2),
                           direct(4,
                                  0),
                           mhz(100) + hertz(2)));
// a part's own tCLQV: 1.5 periods of 120 MHz are 12.5 ns - enough for the W25Q's 10.8 ns x 1.1, not for the
// PY25Q128HA's 11.8 ns x 1.1; a part without a row is given the longest of them
static_assert(windowsHold(m0(3,
                             2),
                          direct(3,
                                 0),
                          mhz(120)));
static_assert(
  !Bench::Writer::windowsHold(m0(3,
                                 2),
                              direct(3,
                                     0),
                              mhz(120),
                              Bench::Writer::roundTripOf(Bench::Writer::partRow({0x85,
                                                                                 0x20,
                                                                                 0x18})),
                              Bench::Writer::readSckMost));
static_assert(Bench::Writer::roundTripOf(Bench::Writer::partRow({0xEF,
                                                                 0x40,
                                                                 0x15}))
              == Bench::Writer::Picoseconds{10'800});
static_assert(Bench::Writer::roundTripOf(Bench::Writer::partRow({0x85,
                                                                 0x20,
                                                                 0x18}))
              == Bench::Writer::Picoseconds{11'800});
static_assert(Bench::Writer::roundTripOf(std::nullopt) == Bench::Writer::Picoseconds{11'800});
// a divisor field of 0 is 256
static_assert(windowsHold(m0(0,
                             7),
                          direct(0,
                                 3),
                          mhz(150)));

// DIRECT_CSR for a read mode: as the routine left it where that holds, else the least RXDELAY that does
static_assert(directCsrFor(m0(2,
                              2),
                           direct(2,
                                  0),
                           mhz(80))
              == direct(2,
                        0));
static_assert(directCsrFor(m0(2,
                              2),
                           direct(2,
                                  0),
                           hertz(96'400'000))
              == direct(2,
                        1));
static_assert(directCsrFor(m0(4,
                              2),
                           direct(2,
                                  0),
                           mhz(150))
              == direct(2,
                        2));
// the delay found may be too long as well: not behind the next launch
static_assert(directCsrFor(m0(2,
                              2),
                           direct(2,
                                  3),
                           hertz(96'400'000))
              == direct(2,
                        1));
// none: divisor 1 would need more than its one, the XIP window does not hold whatever direct mode does, SCK above 50
static_assert(!directCsrFor(m0(4,
                               2),
                            direct(1,
                                   0),
                            mhz(150)));
static_assert(!directCsrFor(m0(2,
                               0),
                            direct(2,
                                   0),
                            hertz(96'400'000)));
static_assert(!directCsrFor(m0(2,
                               2),
                            direct(2,
                                   0),
                            mhz(100) + hertz(2)));
// the register's other fields as they were
static_assert(directCsrFor(m0(2,
                              2),
                           direct(2,
                                  0)
                             | 0x40U,
                           hertz(96'400'000))
              == (direct(2,
                         1)
                  | 0x40U));

void clockRaised() {
    for(std::uint32_t const rosc : {36'800'000U, 87'400'000U, 156'800'000U}) {
        testCase(
          "an A2's clock raised: clk_sys onto the oscillator, clk_ref held, the divider last");
        Bench b;
        b.chip.roscHz                = Kvasir::Units::hertz(rosc);
        std::uint32_t const refFound = hz(b.chip.clkRef());
        check(b.flash.open().has_value(), "open");
        auto const& info = b.flash.clockInfo();
        check(info.measured && info.rung == ClockRung::rosc, "measured and raised");
        check(hz(info.found) >= rosc / 8U && hz(info.found) <= (rosc / 8U) + (rosc / 400U),
              "found: the oscillator / 8, the measure's upper end within 2 %");
        std::uint32_t const divider = rosc > 136'000'000U ? 2U : 1U;
        checkEq(hz(b.chip.clkSys()),
                rosc / divider,
                "clk_sys: the oscillator at the least divider");
        check(hz(b.chip.highestClkSys) <= hz(mhz(150)), "never above 150 MHz");
        check(hz(info.bound) >= hz(b.chip.clkSys()) + (hz(b.chip.clkSys()) / 10U),
              "the bound: the measure and the drift's 10 %");
        check(hz(b.chip.highestClkRef) <= refFound && refFound <= hz(mhz(25)),
              "clk_ref never faster than it was found");
        check(b.chip.clockWrites
                == std::vector<std::uint32_t>{Reg::clkSysCtrl, Reg::clkRefDiv, Reg::roscDiv},
              "the mux, clk_ref's divider, the oscillator's divider - in that order");
        checkEq(b.chip.div1WithShift + b.chip.auxGlitches + b.chip.badClockWrites,
                0U,
                "no write the datasheet forbids");
        auto const data = pattern(31);
        check(writeSector(b, Bench::Writer::base, data).value_or(false),
              "a sector programmed on it");
        check(b.flashHolds(Bench::Writer::base, data), "and it holds");
        checkEq(b.chip.xipSampleErrors + b.chip.directSampleErrors, 0U, "no bit sampled wrong");
        check(b.flash.close(false).has_value(), "close");
        check(b.chip.clocks == b.chip.clocksAtReset, "the clocks as a reset leaves them");
    }
    testCase("an auxiliary source that is not the oscillator: chosen while the mux is on clk_ref");
    {
        Bench b;
        b.chip.clocksAtReset.clkSysCtrl = 0x00;   // AUXSRC clksrc_pll_sys, SRC clk_ref
        b.chip.clocks                   = b.chip.clocksAtReset;
        check(b.flash.open().has_value(), "open");
        check(b.chip.clockWrites
                == std::vector<std::uint32_t>{Reg::clkSysCtrl,
                                              Reg::clkSysCtrl,
                                              Reg::clkRefDiv,
                                              Reg::roscDiv},
              "AUXSRC, then SRC, then the dividers");
        checkEq(b.chip.auxGlitches, 0U, "no glitch");
        checkEq(hz(b.chip.clkSys()), 86'800'000U, "raised");
    }
    testCase("PHASE.SHIFT not 0: the divider not below 2");
    {
        Bench b;
        b.chip.clocksAtReset.roscPhase = 0x9;
        b.chip.clocks                  = b.chip.clocksAtReset;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.clocks.roscDiv, 0xAA02U, "DIV 2");
        checkEq(b.chip.div1WithShift, 0U, "no DIV 1 with a shift");
        check(b.flash.clockInfo().rung == ClockRung::rosc, "raised all the same");
    }
    testCase("an A3 at 48 MHz, randomised: the divider 1, clk_ref's doubled");
    {
        Bench b;
        b.chip.makeA3(mhz(48));
        std::uint32_t const refFound = hz(b.chip.clkRef());
        check(b.flash.open().has_value(), "open");
        checkEq(hz(b.chip.clkSys()), hz(mhz(96)), "96 MHz");
        check(hz(b.chip.highestClkRef) <= refFound, "clk_ref never faster than found (9.6 MHz)");
        check(b.chip.clockWrites == std::vector<std::uint32_t>{Reg::clkRefDiv, Reg::roscDiv},
              "clk_sys is on the oscillator already: the two dividers");
        check(hz(b.flash.clockInfo().bound) >= hz(mhz(128)),
              "the bound has the randomisation's 22 % as well");
        check(writeSector(b, Bench::Writer::base, pattern(32)).value_or(false),
              "a sector programmed");
    }
    testCase("an A3 at 96 MHz: nothing to raise");
    {
        Bench b;
        b.chip.makeA3(mhz(96));
        check(b.flash.open().has_value(), "open");
        check(b.chip.clockWrites.empty(), "no clock register written");
        check(b.flash.clockInfo().rung == ClockRung::asFound && b.flash.clockInfo().measured,
              "measured, as found");
    }
    testCase(
      "an oscillator at 148 MHz that drifts 10 % behind the measure: clk_sys stays below 150 MHz");
    {
        Bench b;
        b.chip.roscHz = mhz(148);
        check(b.flash.open().has_value(), "open");
        b.chip.roscHz = Kvasir::Units::hertz(162'800'000);
        check(writeSector(b, Bench::Writer::base, pattern(33)).value_or(false),
              "a sector programmed");
        check(hz(b.chip.highestClkSys) <= hz(mhz(150)), "never above 150 MHz");
    }
    testCase(
      "a clock register that does not take its value, a clock that is not what the raise makes: as "
      "found");
    for(unsigned const fault : {0U, 1U, 2U, 3U}) {
        Bench               b;
        std::uint32_t const refFound = hz(b.chip.clkRef());
        if(fault == 0) {
            b.chip.clockWriteIgnored = Reg::roscDiv;
        } else if(fault == 3) {
            // clk_ref's divider stays 1: the oscillator's must not be lowered behind it
            b.chip.clockWriteIgnored = Reg::clkRefDiv;
        } else {
            // the oscillator runs twice as fast as the divider's change makes it, or half as fast
            b.chip.onClockWrite = [&b, fault](std::uint32_t address) {
                if(address == Reg::roscDiv) {
                    b.chip.roscHz = Kvasir::Units::hertz(fault == 1 ? 173'600'000U : 43'400'000U);
                }
            };
        }
        check(b.flash.open().has_value(), "open");
        b.chip.onClockWrite = {};
        if(fault == 0 || fault == 3) {
            check(hz(b.chip.highestClkRef) <= refFound, "clk_ref never faster than it was found");
        }
        check(b.flash.clockInfo().rung == ClockRung::asFound, "the clocks as found");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 1U, "lowered once");
        checkEq(b.chip.chipResets, 2U, "by a second reset of the chip");
        check(b.chip.clocks == b.chip.clocksAtReset, "every clock register as the reset left it");
        check(writeSector(b, Bench::Writer::base, pattern(34)).value_or(false),
              "a sector programmed");
        check(b.flash.close(false).has_value(), "close");
        b.flash.newFlashing();
        b.chip.clockWriteIgnored.reset();
        b.chip.roscHz = Kvasir::Units::hertz(86'800'000);
        check(b.flash.open().has_value(), "the next flashing");
        check(b.flash.clockInfo().rung == ClockRung::rosc, "raises again");
    }
}

void selectedAwaited() {
    testCase("CLK_SYS_SELECTED follows the mux late: the dividers are written behind it");
    {
        Bench b;
        b.chip.selectedPolls = 5;
        check(b.flash.open().has_value(), "open");
        check(b.flash.clockInfo().rung == ClockRung::rosc, "raised");
        checkEq(b.chip.dividerWritesInSwitch, 0U, "no divider written while the mux was switching");
        checkEq(hz(b.chip.clkSys()), 86'800'000U, "86.8 MHz");
    }
    testCase("CLK_SYS_SELECTED never shows the auxiliary source: no divider written, as found");
    {
        Bench b;
        b.chip.selectedPolls = 100'000;
        check(b.flash.open().has_value(), "open all the same");
        auto const& info = b.flash.clockInfo();
        check(info.rung == ClockRung::asFound && info.lowered == 1, "the clocks as found");
        checkEq(b.chip.dividerWritesInSwitch, 0U, "no divider written");
        check(std::ranges::find(b.chip.clockWrites, Reg::roscDiv) == b.chip.clockWrites.end(),
              "ROSC DIV not written");
    }
}

void openCost() {
    testCase(
      "what open() costs on the line: the calls' registers in lists, the clock by short looks");
    Bench          b;
    auto const     from  = b.target.elapsed();
    unsigned const calls = b.target.calls;
    check(b.flash.open().has_value(), "open");
    auto const     time   = b.target.elapsed() - from;
    unsigned const bursts = b.target.calls - calls;
    // (with an access a burst instead of lists: 1700 and more)
    check(bursts < 1000U, "open() in less than a thousand bursts of the line");

    // what a list of one register's read carries in idle cycles
    auto const pace = [](Bench& bench) {
        auto const idle = bench.target.idleInLists;
        check(bench.cpu.readRegister(CoreRegister::pc).has_value(), "a list");
        return bench.target.idleInLists - idle;
    };
    testCase("an access port slow on the boot clock, as a chip's: the lists paced until the raise");
    {
        Bench slow;
        slow.target.accessTimeOf = [&] { return hz(slow.chip.clkSys()) < 20'000'000U ? 40U : 12U; };
        unsigned const callsBefore = slow.target.calls;
        check(slow.flash.open().has_value(), "open");
        unsigned const slowBursts = slow.target.calls - callsBefore;
        std::printf("open() of a slow port: %u bursts, %u WAITs, %u clock steps\n",
                    slowBursts,
                    slow.target.waits,
                    slow.dap.counters().slowerSteps);
        check(slowBursts < 1000U, "the lists went through");
        check(pace(slow) < Bench::Writer::bootPace * 3U, "paced no more");
    }
    testCase("a flashing on the clocks as found keeps the pace until its close()");
    {
        Bench asFound{clocksLeft};
        check(asFound.flash.open().has_value(), "open");
        check(pace(asFound) >= 3U * Bench::Writer::bootPace, "paced");
        check(asFound.flash.close(true).has_value(), "close");
        check(pace(asFound) < 3U * Bench::Writer::bootPace, "not behind the close");
        check(asFound.flash.open().has_value(), "open again");
        asFound.flash.chipWasReset();
        check(pace(asFound) < 3U * Bench::Writer::bootPace, "not behind somebody else's reset");
    }
    testCase("an open() that fails on the boot clock leaves no pace");
    {
        Bench failed;
        failed.chip.neverReturns = Routine::exitXip;
        check(!failed.flash.open().has_value(), "no open");
        check(failed.cpu.halt().has_value(), "halted");
        check(pace(failed) < 3U * Bench::Writer::bootPace, "unpaced");
    }
    std::printf("open(): %llu us of the link's time, %u bursts\n",
                static_cast<unsigned long long>(time),
                bursts);
}

void measureBracket() {
    constexpr std::uint32_t cyccnt = 0xE000'1004;
    testCase("a read of the cycle counter too long for its window: the window grows");
    {
        Bench                        b;
        std::uint64_t const          from = b.target.elapsed();
        std::optional<std::uint64_t> first{};
        b.target.accessTimeOf = [&] {
            if(b.port.tar - 4U != cyccnt) { return 0U; }
            if(!first) { first = b.target.elapsed(); }
            // 30 ms long every read of it but the first takes 400 us more
            return b.target.elapsed() - *first < 30'000U && b.target.elapsed() != *first ? 400U
                                                                                         : 0U;
        };
        check(b.flash.open().has_value(), "open");
        check(first.has_value() && *first > from, "the counter was read");
        auto const& info = b.flash.clockInfo();
        check(info.measured, "measured");
        check(hz(info.found) >= 10'850'000U && hz(info.found) <= 10'960'000U,
              "within 1 % all the same: the window grew to 100 times the long read");
        check(info.rung == ClockRung::rosc, "and raised");
    }
    testCase(
      "every read too long for a window inside measureTime: no measure, the clocks as found");
    {
        Bench                        b;
        std::optional<std::uint64_t> first{};
        b.target.accessTimeOf = [&] {
            if(b.port.tar - 4U != cyccnt) { return 0U; }
            if(!first) { first = b.target.elapsed(); }
            // every read but the first some milliseconds long: a hundred of them are more than measureTime
            return b.target.elapsed() == *first ? 0U : 800U;
        };
        check(b.flash.open().has_value(), "open all the same");
        auto const& info = b.flash.clockInfo();
        check(!info.measured && info.rung == ClockRung::asFound, "no measure, no raise");
        check(b.chip.clockWrites.empty(), "no clock register written");
        checkEq(hz(info.bound), hz(mhz(96)), "the bound: the boot clock's ceiling (8.3.1)");
        checkEq(unsigned{info.divisor}, 2U, "and the flash divisor from that");
        b.target.accessTimeOf = {};
        check(writeSector(b, Bench::Writer::base, pattern(35)).value_or(false),
              "a sector programmed");
        check(b.chip.coreHalted(), "the core halted again behind the measure");
    }
    testCase("the measure's two ends: clk_sys lies between them, 2 % apart at most");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        auto const& info = b.flash.clockInfo();
        check(hz(info.foundLeast) <= 10'850'000U && hz(info.found) >= 10'850'000U,
              "10.85 MHz between the lower and the upper end");
        check(hz(info.found) - hz(info.foundLeast) <= 10'850'000U / 48U
                && hz(info.foundLeast) < hz(info.found),
              "the two reads' times apart, no more than 2 % and a count");
    }
    testCase("a counter whose every read outlasts a list: read by single accesses, measured");
    {
        Bench b;
        b.target.accessTimeOf = [&] { return b.port.tar - 4U == cyccnt ? 170U : 0U; };
        check(b.flash.open().has_value(), "open");
        auto const& info = b.flash.clockInfo();
        check(info.measured && info.rung == ClockRung::rosc, "measured and raised");
        check(hz(info.foundLeast) <= 10'850'000U && hz(info.found) >= 10'850'000U
                && hz(info.found) - hz(info.foundLeast) <= 10'850'000U / 48U,
              "10.85 MHz between the two ends, 2 % apart");
    }
    testCase("a cycle counter that does not count: no measure");
    {
        Bench b;
        b.chip.time = {};   // time stands still for the chip
        check(b.flash.open().has_value(), "open");
        check(!b.flash.clockInfo().measured && b.chip.clockWrites.empty(), "no measure, no raise");
    }
    testCase("the trace enables put back as found");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.core.dwtCtrl, 0U, "DWT_CTRL as found");
        checkEq(b.chip.core.demcr & Kvasir::Swd::Scs::demcrTrcEna, 0U, "DEMCR.TRCENA as found");
    }
}

void divisorMargin() {
    testCase("the flash divisor from both windows as read back, a 10.8 ns round trip");
    {
        Bench b;
        b.chip.qspiRoundTrip = SwdSim::Rp2350Chip::Picoseconds{10'800};
        check(b.flash.open().has_value(), "open");
        auto const& info = b.flash.clockInfo();
        check(info.windowsChecked && info.divisor == 2, "86.8 MHz: divisor 2");
        checkEq(b.chip.directCsr >> 30U, 1U, "direct mode's RXDELAY: the least that holds");
        for(std::uint32_t sector = 0; sector < 3; ++sector) {
            check(writeSector(b,
                              Bench::Writer::base + (sector * 0x1000U),
                              pattern(static_cast<std::uint8_t>(40U + sector)))
                    .value_or(false),
                  "a sector programmed");
            checkEq(b.chip.directCsr >> 30U, 1U, "the delay behind every read mode routine");
        }
        checkEq(b.chip.xipSampleErrors, 0U, "no XIP bit sampled wrong");
        checkEq(b.chip.directSampleErrors, 0U, "no direct mode bit sampled wrong");
    }
    testCase("DIRECT_CSR.RXDELAY takes no write: the divisor direct mode holds at without one");
    {
        Bench b;
        b.chip.qspiRoundTrip    = SwdSim::Rp2350Chip::Picoseconds{10'800};
        b.chip.directDelayStuck = true;
        check(b.flash.open().has_value(), "open");
        auto const& info = b.flash.clockInfo();
        check(info.windowsChecked && info.divisor == 3, "86.8 MHz: divisor 3");
        check(writeSector(b, Bench::Writer::base, pattern(42)).value_or(false),
              "a sector programmed");
        checkEq(b.chip.xipSampleErrors + b.chip.directSampleErrors, 0U, "no bit sampled wrong");
    }
    testCase("a window wide enough without a delay: none written");
    {
        Bench b{clocksLeft};
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.directCsr >> 30U, 0U, "RXDELAY as the routine left it");
    }
    testCase("a ROM that gives direct mode an RXDELAY of 1: divisor 2 holds");
    {
        Bench b;
        b.chip.qspiRoundTrip    = SwdSim::Rp2350Chip::Picoseconds{10'800};
        b.chip.romDirectRxDelay = 1;
        check(b.flash.open().has_value(), "open");
        checkEq(unsigned{b.flash.clockInfo().divisor}, 2U, "divisor 2");
        check(writeSector(b, Bench::Writer::base, pattern(43)).value_or(false),
              "a sector programmed");
        checkEq(b.chip.xipSampleErrors + b.chip.directSampleErrors, 0U, "no bit sampled wrong");
    }
    testCase("a ROM that gives the XIP window an RXDELAY of 3: not behind the next launch");
    {
        Bench b;
        b.chip.romXipRxDelay    = 3;
        b.chip.romDirectRxDelay = 1;
        check(b.flash.open().has_value(), "open");
        checkEq(unsigned{b.flash.clockInfo().divisor}, 3U, "divisor 3: RXDELAY 3 <= CLKDIV");
        check(writeSector(b, Bench::Writer::base, pattern(44)).value_or(false),
              "a sector programmed");
        checkEq(b.chip.xipSampleErrors, 0U, "no bit sampled wrong");
    }
    testCase("134 MHz: divisor 3, the 03h read's 50 MHz");
    {
        Bench b;
        b.chip.qspiRoundTrip = SwdSim::Rp2350Chip::Picoseconds{10'800};
        b.chip.roscHz        = mhz(134);
        check(b.flash.open().has_value(), "open");
        checkEq(hz(b.chip.clkSys()), hz(mhz(134)), "raised to 134 MHz");
        checkEq(unsigned{b.flash.clockInfo().divisor}, 3U, "divisor 3");
        checkEq(b.chip.directCsr >> 30U, 1U, "direct mode's delay");
        check(writeSector(b, Bench::Writer::base, pattern(45)).value_or(false),
              "a sector programmed");
        checkEq(b.chip.xipSampleErrors + b.chip.directSampleErrors, 0U, "no bit sampled wrong");
    }
    testCase("FlashTuning::divisorFromWindows false: divisor 4, not looked at");
    {
        Bench b{Rp2350::FlashTuning{.divisorFromWindows = false}};
        check(b.flash.open().has_value(), "open");
        check(!b.flash.clockInfo().windowsChecked && b.flash.clockInfo().divisor == 4, "divisor 4");
    }
}

void readDivisor() {
    testCase("the 03h read's clock stays at or below 50 MHz when the oscillator runs 10 % faster");
    {
        Bench b{clocksLeft};
        b.chip.romXipRxDelay = 0;
        b.chip.setBootClock(mhz(46));
        check(b.flash.open().has_value(), "open");
        checkEq(unsigned{b.flash.clockInfo().divisor},
                2U,
                "46 MHz: 50.6 MHz with its margin - divisor 2");
        b.chip.setBootClock(Kvasir::Units::hertz(50'600'000));
        check(writeSector(b, Bench::Writer::base, pattern(46)).value_or(false),
              "a sector programmed");
        checkEq(b.chip.xipSampleErrors, 0U, "no bit sampled wrong");
    }
    testCase("the windows are held against the clock with its margin, raised or not");
    {
        Bench b{clocksLeft};
        b.chip.romXipRxDelay = 0;
        b.chip.qspiRoundTrip = SwdSim::Rp2350Chip::Picoseconds{10'800};
        b.chip.setBootClock(mhz(40));
        check(b.flash.open().has_value(), "open");
        // half a period of 40 MHz is 12.5 ns, of 44 MHz 11.4 ns: less than the 11.88 ns asked for
        checkEq(unsigned{b.flash.clockInfo().divisor},
                2U,
                "40 MHz: 44 MHz with its margin - divisor 2");
        check(hz(b.flash.clockInfo().bound) >= hz(mhz(44)), "the bound has the drift's 10 %");
    }
    testCase(
      "a ROM that leaves the window a faster clock than asked for: 03h above 50 MHz refused");
    {
        Bench b{clocksLeft};
        b.chip.setBootClock(mhz(60));
        b.chip.romXipTiming = [](std::uint32_t divisor) {
            return divisor <= 2U ? (1U << 8U) | 1U : (2U << 8U) | divisor;
        };
        check(b.flash.open().has_value(), "open");
        checkEq(unsigned{b.flash.clockInfo().divisor}, 3U, "divisor 3: 2 was a 66 MHz read");
    }
    testCase("a divisor the doubt read raised lasts until the next open(), no longer");
    {
        Bench b{clocksLeft};
        b.chip.setBootClock(mhz(60));
        b.chip.readsWrongAbove = mhz(50);   // every read of this board is wrong on its boot clock
        check(b.flash.open().has_value(), "open");
        unsigned const first = b.flash.clockInfo().divisor;
        check(first < 4U, "a divisor below the doubt read's 4");
        static_cast<void>(writeSector(b, Bench::Writer::base, pattern(48)));
        checkEq(unsigned{b.flash.clockInfo().divisor},
                4U,
                "the sector looked at again at the doubt read's divisor");
        check(b.flash.close(false).has_value(), "close");
        b.chip.readsWrongAbove.reset();
        check(b.flash.open().has_value(), "open again");
        checkEq(unsigned{b.flash.clockInfo().divisor}, first, "the divisor from the windows again");
    }
    testCase(
      "a ROM whose read mode holds at no divisor: flash_enter_cmd_xip, and told as unchecked");
    {
        Bench b{clocksLeft};
        b.chip.setBootClock(mhz(90));
        check(b.flash.open().has_value(), "open");
        check(b.flash.clockInfo().windowsChecked, "the windows held at open()");
        // from here on the ROM leaves direct mode CLKDIV 1: at 99 MHz (the margin on top) its one period is too short
        // with whatever delay it takes
        b.chip.romDirectTiming = [](std::uint32_t) { return direct(1, 0); };
        check(writeSector(b, Bench::Writer::base, pattern(49)).value_or(false),
              "a sector programmed");
        auto const& info = b.flash.clockInfo();
        check(!info.windowsChecked, "no window held: not told as checked");
        checkEq(unsigned{info.divisor}, 12U, "flash_enter_cmd_xip's divisor");
    }
    testCase(
      "a ROM whose read mode holds only at the slowest divisor: that one is tried, and taken");
    {
        Bench b{clocksLeft};
        b.chip.romXipTiming = [](std::uint32_t divisor) {
            return divisor < 12U ? (7U << 8U) | 1U : (2U << 8U) | 12U;
        };
        check(b.flash.open().has_value(), "open");
        auto const& info = b.flash.clockInfo();
        check(info.windowsChecked, "checked");
        checkEq(unsigned{info.divisor}, 12U, "divisor 12");
    }
    testCase("a part without a row is read slowly: divisor 4 at least, SCK at or below 25 MHz");
    {
        Bench b;
        b.chip.jedecId = {0x01, 0x02, 0x03};
        check(b.flash.open().has_value(), "open");
        checkEq(hz(b.chip.clkSys()), 86'800'000U, "raised all the same");
        checkEq(unsigned{b.flash.clockInfo().divisor}, 4U, "96.4 MHz with its margin / 25 MHz: 4");
        Bench slow{clocksLeft};
        slow.chip.jedecId = {0x01, 0x02, 0x03};
        slow.chip.setBootClock(mhz(20));
        check(slow.flash.open().has_value(), "open");
        checkEq(unsigned{slow.flash.clockInfo().divisor},
                4U,
                "never below 4, however slow the clock");
        Bench fast;
        fast.chip.jedecId = {0x01, 0x02, 0x03};
        fast.chip.roscHz  = mhz(134);
        check(fast.flash.open().has_value(), "open");
        checkEq(unsigned{fast.flash.clockInfo().divisor},
                6U,
                "147.4 MHz with its margin / 25 MHz: 6");
    }
    testCase("a part with a longer clock to output (PY25Q128HA, 7 ns): its own round trip");
    {
        Bench b;
        b.chip.jedecId       = {0x85, 0x20, 0x18};
        b.chip.qspiRoundTrip = SwdSim::Rp2350Chip::Picoseconds{11'800};
        b.chip.roscHz        = mhz(108);
        check(b.flash.open().has_value(), "open");
        // 118.8 MHz with its margin: 1.5 periods are 12.6 ns - enough for 10.8 ns x 1.1, not for 11.8 ns x 1.1
        checkEq(unsigned{b.flash.clockInfo().divisor}, 3U, "divisor 3");
        checkEq(b.chip.directCsr >> 30U, 1U, "with a delay, where a W25Q needs none");
        check(writeSector(b, Bench::Writer::base, pattern(45)).value_or(false),
              "a sector programmed");
        checkEq(b.chip.xipSampleErrors + b.chip.directSampleErrors, 0U, "no bit sampled wrong");
        Bench w;
        w.chip.roscHz = mhz(108);
        check(w.flash.open().has_value(), "open");
        checkEq(unsigned{w.flash.clockInfo().divisor}, 3U, "the W25Q16JV at 3");
        checkEq(w.chip.directCsr >> 30U, 0U, "without one");
    }
    testCase("a randomised oscillator that runs 22 % faster behind the measure");
    {
        Bench b;
        b.chip.qspiRoundTrip = SwdSim::Rp2350Chip::Picoseconds{10'800};
        b.chip.makeA3(mhz(40));
        check(b.flash.open().has_value(), "open");
        checkEq(hz(b.chip.clkSys()), hz(mhz(80)), "raised to 80 MHz");
        b.chip.roscHz = Kvasir::Units::hertz(97'600'000);
        check(writeSector(b, Bench::Writer::base, pattern(47)).value_or(false),
              "a sector programmed");
        checkEq(b.chip.xipSampleErrors + b.chip.directSampleErrors, 0U, "no bit sampled wrong");
        check(hz(b.chip.highestClkSys) <= hz(mhz(150)), "below 150 MHz");
    }
}

void partState() {
    testCase("the flash part still BUSY at open (an erase the firmware started): waited for");
    {
        Bench b;
        b.chip.partBusyReads = 5;
        check(b.flash.open().has_value(), "open");
        check(b.chip.partStatusReads >= 6U, "status register 1 read until BUSY is 0");
        auto const data = pattern(50);
        check(writeSector(b, Bench::Writer::base, data).value_or(false), "a sector programmed");
        checkEq(b.chip.ignoredWhileBusy, 0U, "nothing asked of a BUSY part");
        check(b.flashHolds(Bench::Writer::base, data), "and it holds");
    }
    testCase("a part that stays BUSY: open() gives up after readyTime and says why");
    {
        Bench b;
        b.chip.partBusyForever = true;
        auto const before      = b.clock.now();
        auto const r           = b.flash.open();
        auto const took        = b.clock.now() - before;
        check(!r && r.error() == Error::timeout && b.flash.partBusy(),
              "not open: the part is busy");
        check(took >= Bench::Writer::readyTime
                && took < Bench::Writer::readyTime + std::chrono::milliseconds{400},
              "after readyTime");
        checkEq(b.chip.directCsr & 5U, 0U, "direct mode off again");
        checkEq(b.chip.erases + b.chip.pagePrograms + b.chip.ignoredWhileBusy,
                0U,
                "nothing asked of it");
        check(b.flash.close(false).has_value(), "close");
        letBoot(b);
        check(b.chip.runsFirmware(), "the firmware runs again");
        b.chip.partBusyForever = false;
        check(b.flash.open().has_value() && !b.flash.partBusy(), "open once it is ready");
    }
    testCase("the rung an open() tells is the clocks its reset left, also when it fails");
    {
        Bench b;
        check(b.flash.open().has_value() && b.flash.clockInfo().rung == ClockRung::rosc
                && b.flash.clockInfo().windowsChecked,
              "open, raised");
        // not reached: the chip is on the last open()'s clocks, and the writer says so
        b.target.loseSamples = true;
        check(!b.flash.open().has_value(), "the link lost in front of the reset: not open");
        check(b.flash.clockInfo().rung == ClockRung::rosc, "still told as raised");
        b.target.loseSamples = false;
        check(!(b.chip.clocks == b.chip.clocksAtReset), "as the chip is");
        // reset, then given up before the clock was looked at
        b.chip.partBusyForever = true;
        auto const r           = b.flash.open();
        check(!r && b.flash.partBusy(), "the part busy behind the reset: not open");
        check(b.flash.clockInfo().rung == ClockRung::asFound && !b.flash.clockInfo().windowsChecked,
              "told as found, no windows checked");
        check(b.chip.clocks == b.chip.clocksAtReset, "as the chip is");
        check(b.flash.close(false).has_value(), "close");
    }
    testCase("a part found with an erase suspended: resumed, waited for");
    {
        Bench b;
        b.chip.partStatus2 |= 0x80U;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.partResumes, 1U, "7Ah once");
        checkEq(b.chip.partStatus2 & 0x80U, 0, "SUS 0");
        auto const data = pattern(51);
        check(writeSector(b, Bench::Writer::base, data).value_or(false), "a sector programmed");
        checkEq(b.chip.ignoredWhileBusy, 0U, "no erase asked of a suspended part");
        check(b.flashHolds(Bench::Writer::base, data), "and it holds");
    }
    testCase("direct mode's bytes take their time: each waited for, none read early");
    {
        Bench b;
        b.chip.directBusyPolls = 3;
        b.chip.partBusyReads   = 2;
        b.chip.partStatus2 |= 0x80U;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.directRxUnderflows, 0U, "DIRECT_RX never read empty");
        auto const id = b.flash.partId();
        check(id.has_value() && *id == Bench::Writer::PartId{0xEF, 0x40, 0x15},
              "the id read right");
        checkEq(b.chip.partResumes, 1U, "the suspended erase seen and resumed");
    }
    testCase("a byte that is in DIRECT_RX only behind BUSY 0: RXEMPTY waited for, status and id");
    {
        Bench b;
        b.chip.directBusyPolls   = 2;
        b.chip.directRxLatePolls = 2;
        b.chip.partBusyReads     = 2;
        b.chip.partStatus2 |= 0x80U;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.directRxUnderflows, 0U, "DIRECT_RX never read empty");
        auto const id = b.flash.partId();
        check(id.has_value() && *id == Bench::Writer::PartId{0xEF, 0x40, 0x15},
              "the id read right");
        checkEq(b.chip.partResumes, 1U, "the suspended erase seen and resumed");
    }
    testCase("the part's id is read at every open(), not kept from the last");
    {
        Bench b;
        b.chip.jedecId = {0x01, 0x02, 0x03};
        check(b.flash.open().has_value(), "open");
        auto const first = b.flash.partId();
        check(first.has_value() && !Bench::Writer::partRow(*first).has_value(), "no row");
        check(b.flash.close(true).has_value(), "close");
        b.chip.jedecId = {0xEF, 0x40, 0x15};
        check(b.flash.open().has_value(), "open again");
        auto const second = b.flash.partId();
        check(second.has_value() && *second == Bench::Writer::PartId{0xEF, 0x40, 0x15},
              "the id as the part says now");
        checkEq(b.chip.partIdReads, 2U, "read at each open()");
    }
    testCase("the QMI still busy when direct mode is switched on: nothing sent before it is idle");
    {
        Bench b;
        b.chip.directBusyAtEnable = 4;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.directTxBeforeIdle, 0U, "no byte written into a busy interface");
        check(b.flash.partId().has_value(), "the id read");
    }
    testCase("a part that stays suspended behind its resume: 7Ah once, then busy");
    {
        Bench b;
        b.chip.partStatus2 |= 0x80U;
        b.chip.partResumeIgnored = true;
        auto const r             = b.flash.open();
        check(!r && r.error() == Error::timeout && b.flash.partBusy(),
              "not open: the part is busy");
        checkEq(b.chip.partResumeCommands, 1U, "7Ah sent once");
        check(b.flash.close(false).has_value(), "close");
    }
    testCase("a part the writer has no row for: 05h and 9Fh, nothing else is sent to it");
    {
        Bench b;
        b.chip.jedecId             = {0x01, 0x02, 0x03};
        b.chip.part35hLeavesSerial = true;
        check(b.flash.open().has_value(), "open");
        check(!b.chip.partLeftSerial, "no 35h was sent");
        check(b.chip.partIdReads >= 1U, "the id was read");
        auto const id = b.flash.partId();
        check(id.has_value() && *id == Bench::Writer::PartId{0x01, 0x02, 0x03}, "and is told");
        check(id.has_value() && !Bench::Writer::partRow(*id).has_value(), "no row");
        auto const data = pattern(52);
        check(writeSector(b, Bench::Writer::base, data).value_or(false), "a sector programmed");
        check(b.flashHolds(Bench::Writer::base, data), "and it holds");
    }
    testCase("a part without a row found suspended: not resumed (7Ah is its row's instruction)");
    {
        Bench b;
        b.chip.jedecId = {0x01, 0x02, 0x03};
        b.chip.partStatus2 |= 0x80U;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.partResumes, 0U, "no 7Ah");
    }
    testCase("the id is read once the part is ready, the rows' parts are asked for SUS");
    for(auto const& id :
        {
          std::array<std::uint8_t, 3>{0xEF, 0x40, 0x15},
          std::array<std::uint8_t, 3>{0xEF, 0x40, 0x16},
          std::array<std::uint8_t, 3>{0xEF, 0x40, 0x18},
          std::array<std::uint8_t, 3>{0xEF, 0x70, 0x15},
          std::array<std::uint8_t, 3>{0xEF, 0x70, 0x16},
          std::array<std::uint8_t, 3>{0xEF, 0x70, 0x18},
          std::array<std::uint8_t, 3>{0x85, 0x20, 0x18},
          std::array<std::uint8_t, 3>{0x20, 0x40, 0x17}
    })
    {
        Bench b;
        b.chip.jedecId       = id;
        b.chip.partBusyReads = 5;   // a BUSY part does not answer 9Fh
        b.chip.partStatus2 |= 0x80U;
        check(b.flash.open().has_value(), "open");
        auto const read = b.flash.partId();
        check(read.has_value() && *read == id && Bench::Writer::partRow(*read).has_value(),
              "its row");
        checkEq(b.chip.partIdReads, 1U, "the id read once, behind BUSY 0");
        checkEq(b.chip.partResumes, 1U, "resumed");
    }
    static_assert(!Bench::Writer::partRow({0x00, 0x00, 0x00}).has_value()
                  && !Bench::Writer::partRow({0xFF, 0xFF, 0xFF}).has_value()
                  && !Bench::Writer::partRow({0xEF, 0x40, 0x17}).has_value()
                  && !Bench::Writer::partRow({0xEF, 0x60, 0x16}).has_value()
                  && !Bench::Writer::partRow({0x85, 0x40, 0x18}).has_value()
                  && !Bench::Writer::partRow({0xC2, 0x40, 0x16}).has_value());
    testCase("FlashTuning::waitReady false: the part's status not read");
    {
        Bench b{Rp2350::FlashTuning{.waitReady = false}};
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.partStatusReads, 0U, "no status read");
    }
    testCase("the power domains: SRAM1 down is told, SRAM0 down is refused");
    {
        Bench b;
        check(b.flash.open().has_value() && b.flash.clockInfo().sram1, "both up");
        b.chip.powmanState = 0x1;
        check(b.flash.open().has_value() && !b.flash.clockInfo().sram1,
              "SRAM1 down: open, and told");
        b.chip.powmanState = 0x2;
        auto const r       = b.flash.open();
        check(!r && r.error() == Error::unsupported, "SRAM0 down: unsupported");
        checkEq(b.chip.erases + b.chip.pagePrograms, 0U, "nothing asked of the flash");
        check(b.flash.close(false).has_value(), "close");
    }
    testCase("FlashTuning::powerDomains false: POWMAN STATE not believed");
    {
        Bench b{Rp2350::FlashTuning{.powerDomains = false}};
        b.chip.powmanState = 0xF;
        check(b.flash.open().has_value() && b.flash.clockInfo().sram1, "open");
    }
}

void rungDown() {
    testCase(
      "reads that are wrong on the raised clock: the sector written again with the clocks as "
      "found");
    {
        Bench b;
        b.chip.readsWrongAbove = mhz(50);
        check(b.flash.open().has_value(), "open");
        check(b.flash.clockInfo().rung == ClockRung::rosc, "raised");
        auto const data = pattern(60);
        auto const r    = writeSector(b, Bench::Writer::base, data);
        check(r.has_value() && *r, "the sector is written all the same, and told as programmed");
        check(b.flashHolds(Bench::Writer::base, data), "and it holds");
        check(b.flash.clockInfo().rung == ClockRung::asFound, "on the clocks as found");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 1U, "lowered once");
        checkEq(b.chip.chipResets, 2U, "by a reset of the chip");
        check(b.chip.clocks == b.chip.clocksAtReset, "which put the clocks back");
        auto const more = pattern(61);
        check(writeSector(b, Bench::Writer::base + 0x1000, more).value_or(false),
              "the next sector");
        check(b.flash.clockInfo().rung == ClockRung::asFound, "stays there for this flashing");
        checkEq(b.chip.chipResets, 2U, "without another reset");
    }
    testCase("a failure on the raised clock behind the caller's deadline: no second try is begun");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        b.chip.neverReturns = Routine::rangeErase;
        b.flash.endBy(b.clock.now() + std::chrono::milliseconds{100});
        auto const r = writeSector(b, Bench::Writer::base, pattern(63));
        check(!r && r.error() == Error::timeout, "a timeout");
        checkEq(unsigned{b.flash.clockInfo().lowered},
                0U,
                "nothing lowered: there was no time to try");
        checkEq(b.chip.chipResets, 1U, "and no reset");
        b.flash.endBy(std::nullopt);
    }
    testCase("a sector that held its data already, found so below the raise: told as left alone");
    {
        Bench      b;
        auto const held = pattern(64);
        check(b.flash.open().has_value(), "open");
        check(writeSector(b, Bench::Writer::base, held).value_or(false), "a sector programmed");
        check(writeSector(b, Bench::Writer::base + 0x1000, pattern(65)).value_or(false), "another");
        // the first look at the sector fails on the raised clock: the read of its CRC-32 faults
        unsigned faults = 0;
        b.chip.faultsAt = [&faults](std::uint32_t address, bool write) {
            return !write && (address & ~3U) == Rp2350::FlashRegisters::sniffData && faults++ == 0;
        };
        unsigned const programs = b.chip.pagePrograms;
        auto const     r        = writeSector(b, Bench::Writer::base, held);
        check(r.has_value() && !*r, "false: it held the data, nothing was programmed");
        checkEq(b.chip.pagePrograms, programs, "no page programmed");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 1U, "looked at again below the raise");
    }
    testCase(
      "a routine that never returns on the raised clock: once more as found, then the error");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        b.chip.neverReturns = Routine::rangeErase;
        auto const r        = writeSector(b, Bench::Writer::base, pattern(62));
        check(!r && r.error() == Error::timeout, "a timeout");
        checkEq(b.chip.chipResets, 2U, "tried again behind a reset");
        check(b.flash.clockInfo().rung == ClockRung::asFound, "as found");
        b.chip.neverReturns.reset();
        check(writeSector(b, Bench::Writer::base, pattern(62)).value_or(false),
              "written by the next try");
    }
    testCase(
      "a routine that never returns behind the raise inside open(): made again with the clocks as "
      "found");
    {
        Bench b;
        // the ROM's read mode routine hangs while the oscillator's divider is lowered
        b.chip.onClockWrite = [&b](std::uint32_t address) {
            if(address == Rp2350::FlashRegisters::roscDiv) {
                b.chip.neverReturns = Routine::selectXipReadMode;
            }
        };
        b.chip.onChipReset = [&b] { b.chip.neverReturns.reset(); };
        check(b.flash.open().has_value(), "open all the same");
        check(b.flash.clockInfo().rung == ClockRung::asFound, "with the clocks as found");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 1U, "lowered once");
        checkEq(b.chip.chipResets, 2U, "behind a second reset");
        check(b.chip.clocks == b.chip.clocksAtReset, "which put the clocks back");
        auto const data = pattern(66);
        check(writeSector(b, Bench::Writer::base, data).value_or(false), "a sector");
        check(b.flashHolds(Bench::Writer::base, data), "holds");
        check(b.flash.close(false).has_value(), "close");

        // the next flashing tries the raise once more, and flashes as found again
        b.flash.newFlashing();
        b.chip.clockWrites.clear();
        check(b.flash.open().has_value(), "the next flashing opens");
        check(!b.chip.clockWrites.empty(), "it tried the raise again");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 1U, "and lowered again");
        check(!b.flash.clockInfo().barred, "not barred yet");
        check(b.flash.close(false).has_value(), "close");

        // two flashings in a row: the raise is left alone from here on
        for(unsigned flashing = 0; flashing < 3; ++flashing) {
            b.flash.newFlashing();
            b.chip.clockWrites.clear();
            unsigned const resets = b.chip.chipResets;
            check(b.flash.open().has_value(), "a later flashing opens");
            check(b.chip.clockWrites.empty(), "no clock register written");
            check(b.flash.clockInfo().barred, "the raise is barred");
            checkEq(unsigned{b.flash.clockInfo().lowered}, 0U, "nothing to lower");
            checkEq(b.chip.chipResets, resets + 1U, "one reset: no failed try first");
            check(b.flash.close(false).has_value(), "close");
        }
    }
    testCase("a raise that failed once and held in the next flashing is not counted further");
    {
        Bench    b;
        unsigned flashing   = 0;
        b.chip.onClockWrite = [&](std::uint32_t address) {
            if(address == Rp2350::FlashRegisters::roscDiv && flashing % 2U == 0) {
                b.chip.neverReturns = Routine::selectXipReadMode;
            }
        };
        b.chip.onChipReset = [&b] { b.chip.neverReturns.reset(); };
        for(; flashing < 6; ++flashing) {
            b.flash.newFlashing();
            check(b.flash.open().has_value(), "open");
            check(!b.flash.clockInfo().barred, "never barred: no two failures in a row");
            checkEq(unsigned{b.flash.clockInfo().lowered},
                    flashing % 2U == 0 ? 1U : 0U,
                    "lowered in every other flashing");
            check(b.flash.clockInfo().rung
                    == (flashing % 2U == 0 ? ClockRung::asFound : ClockRung::rosc),
                  "raised in the others");
            check(b.flash.close(false).has_value(), "close");
        }
    }
    testCase(
      "a failure behind the raise that the clocks as found do not cure: the next flashing "
      "does not raise");
    {
        Bench b;
        // behind the raise nothing works any more, not even the reset (a clock that stopped)
        b.chip.onClockWrite = [&b](std::uint32_t address) {
            if(address == Rp2350::FlashRegisters::roscDiv) {
                b.chip.neverReturns   = Routine::selectXipReadMode;
                b.chip.triggerIgnored = true;
            }
        };
        auto const r = b.flash.open();
        check(!r && r.error() == Error::timeout, "open fails");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 1U, "it tried below the raise");
        check(b.flash.owesReset(), "and still owes the chip its reset");
        // freed from outside (the caller's reset of the chip)
        b.chip.onClockWrite   = {};
        b.chip.triggerIgnored = false;
        b.chip.neverReturns.reset();
        b.chip.interrupt();
        b.flash.chipWasReset();
        check(!b.flash.owesReset(), "told: nothing is owed");
        b.flash.newFlashing();
        b.chip.clockWrites.clear();
        check(b.flash.open().has_value(), "the next flashing opens");
        check(b.chip.clockWrites.empty() && b.flash.clockInfo().barred, "without the raise");
    }
    testCase(
      "an access that faults behind the raise: open() and a unit's flashing go on with the clocks "
      "as found");
    for(bool const inOpen : {true, false}) {
        Bench b;
        bool  raised        = false;
        b.chip.onClockWrite = [&raised](std::uint32_t address) {
            raised = raised || address == Rp2350::FlashRegisters::roscDiv;
        };
        b.chip.onChipReset = [&raised] { raised = false; };
        std::uint32_t const faulting
          = inOpen ? Rp2350::FlashRegisters::qmiM0Timing : Rp2350::FlashRam::stage(0);
        b.chip.faultsAt = [&raised, faulting](std::uint32_t address, bool) {
            return raised && (address & ~3U) == faulting;
        };
        auto const data = pattern(67);
        check(writeSector(b, Bench::Writer::base, data).value_or(false), "written");
        check(b.flashHolds(Bench::Writer::base, data), "holds");
        check(b.flash.clockInfo().rung == ClockRung::asFound, "with the clocks as found");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 1U, "lowered once");
    }
    testCase("reads of the window that outlast the port's patience behind the raise: a suspect");
    for(unsigned const hang : {5'000U, 50'000U, 200'000U}) {
        Bench b;
        putOldImage(
          b);   // its plan reads a word of the window (the control's, for the blank proofs)
        check(b.flash.open().has_value() && b.flash.clockInfo().rung == ClockRung::rosc,
              "open, raised");
        // a read of the window takes `hang` clock periods while the clocks are the raise's; the rest of the chip
        // answers at once
        bool     window = false;
        unsigned stuck  = 0;
        b.chip.faultsAt = [&window](std::uint32_t address, bool) {
            window = window || (address >= Rp2350::FlashMap::base && address < 0x2000'0000U);
            return false;
        };
        b.target.accessTimeOf = [&b, &window, &stuck, hang] {
            bool const hangs = window && !(b.chip.clocks == b.chip.clocksAtReset);
            window           = false;
            if(!hangs) { return 0U; }
            ++stuck;
            return hang;
        };
        Unit const image = unitImage(69);
        auto const r     = flashUnit(b, 0, image, tenOf16);
        check(stuck != 0, "(a read of the window hung)");
        check(r.value_or(false), "written");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 1U, "one rung down");
        check(b.flash.clockInfo().rung == ClockRung::asFound, "on the clocks as found");
        check(flashBytes(b, 0, tenOf16) == imageBytes(image, tenOf16), "and it holds");
    }
    testCase("the link lost behind the raise is not the raise's doing: nothing lowered");
    {
        Bench b;
        check(b.flash.open().has_value() && b.flash.clockInfo().rung == ClockRung::rosc,
              "open, raised");
        b.target.loseSamples = true;
        auto const r         = writeSector(b, Bench::Writer::base, pattern(68));
        check(!r && r.error() != Error::timeout && r.error() != Error::flashMismatch,
              "the write fails with the link's error");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 0U, "nothing lowered");
        b.target.loseSamples = false;
        check(writeSector(b, Bench::Writer::base, pattern(68)).value_or(false), "written next");
        check(b.flash.clockInfo().rung == ClockRung::rosc, "on the raised clock");
    }
    testCase(
      "an open() that fails is no failure of the raised clock: not tried twice, nothing lowered");
    {
        Bench b;
        check(b.flash.open().has_value() && b.flash.clockInfo().rung == ClockRung::rosc,
              "open, raised");
        b.chip.vectorTaken = false;
        check(!b.flash.open().has_value(), "the next open() fails: the vector is not taken");
        unsigned const resets = b.chip.chipResets;
        auto const     r      = writeSector(b, Bench::Writer::base, pattern(65));
        check(!r && r.error() == Error::timeout,
              "a sector's flashing: its open() fails the same way");
        checkEq(b.chip.chipResets, resets + 1U, "one open(), not two");
        checkEq(unsigned{b.flash.clockInfo().lowered}, 0U, "nothing lowered");
        b.chip.vectorTaken = true;
        check(writeSector(b, Bench::Writer::base, pattern(65)).value_or(false),
              "written once the vector is taken");
        check(b.flash.clockInfo().rung == ClockRung::rosc, "on the raised clock");
    }
    testCase(
      "a sector that reads back wrong at the fast divisor only: read again at divisor 4, kept "
      "there");
    {
        Bench b{clocksLeft};
        b.chip.romXipRxDelay = 0;
        b.chip.setBootClock(mhz(20));
        check(b.flash.open().has_value(), "open");
        checkEq(unsigned{b.flash.clockInfo().divisor}, 1U, "22.2 MHz with its margin: divisor 1");
        // a part that reads right only up to 10 MHz (not what its datasheet says)
        b.chip.partReadMost = mhz(10);
        auto const data     = pattern(63);
        auto const r        = writeSector(b, Bench::Writer::base, data);
        check(r.has_value() && *r, "programmed, and found right at the slower clock");
        checkEq(unsigned{b.flash.clockInfo().divisor}, 4U, "divisor 4 from here on");
        checkEq(b.chip.sectorErases[0],
                1U,
                "erased once: not written twice for a read that was wrong");
        check(writeSector(b, Bench::Writer::base + 0x1000, pattern(64)).value_or(false),
              "the next sector");
        checkEq(unsigned{b.flash.clockInfo().divisor}, 4U, "still divisor 4");
    }
}

void endings() {
    testCase("every way a flashing ends leaves the clocks and the QMI as a reset does");
    for(unsigned const way : {0U, 1U, 2U, 3U, 4U}) {
        Bench b;
        if(way == 2) { b.chip.vectorTaken = false; }
        if(way == 3) { b.chip.partBusyForever = true; }
        if(way == 4) { b.chip.neverReturns = Routine::rangeProgram; }
        static_cast<void>(writeSector(b, Bench::Writer::base, pattern(70)));
        check(b.flash.close(way == 0).has_value(), "close");
        check(b.chip.clocks == b.chip.clocksAtReset, "the clock registers");
        checkEq(b.chip.m0Timing, 0x4000'0004U, "M0_TIMING");
        checkEq(b.chip.directCsr, 0x0180'0000U, "DIRECT_CSR");
        checkEq(b.chip.scratch[4], 0U, "no vector armed");
        if(way == 0) {
            check(b.chip.coreHalted(), "held at the vector");
        } else {
            letBoot(b);
            check(b.chip.runsFirmware(), "the firmware runs");
        }
    }
    testCase("why not a reset of the core alone: it leaves the clocks raised");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        check(b.cpu.reset(false).has_value(), "SYSRESETREQ");
        check(!(b.chip.clocks == b.chip.clocksAtReset), "the dividers are still the flashing's");
        checkEq(hz(b.chip.clkSys()), 86'800'000U, "the image would boot at 86.8 MHz");
    }
    testCase("a vector armed and the reset not made: close() disarms it, the image boots");
    {
        Bench b;
        // open() fails between arming the vector and the reset: DEMCR cannot be read once
        unsigned reads      = 0;
        b.chip.core.refuses = [&reads](std::uint32_t address, bool write) {
            return !write && address == Kvasir::Swd::Scs::demcr && reads++ == 0;
        };
        check(!b.flash.open().has_value(), "open fails");
        b.chip.core.refuses = {};
        checkEq(b.chip.scratch[4], 0xB007'C0D3U, "the vector is armed");
        checkEq(b.chip.chipResets, 0U, "and no reset was made");
        check(b.flash.close(false).has_value(), "close");
        checkEq(b.chip.scratch[4], 0U, "disarmed");
        letBoot(b);
        check(b.chip.runsFirmware(), "the image boots, not the stub");
    }

    testCase("a vector that cannot be disarmed: no reset is made into it, the core stays halted");
    {
        Bench    b;
        unsigned reads      = 0;
        b.chip.core.refuses = [&reads](std::uint32_t address, bool write) {
            return !write && address == Kvasir::Swd::Scs::demcr && reads++ == 0;
        };
        check(!b.flash.open().has_value(), "open fails");
        b.chip.core.refuses         = {};
        b.chip.scratchWritesIgnored = true;
        auto const closed           = b.flash.close(false);
        check(!closed && closed.error() == Error::protocol, "close: SCRATCH4 does not read back 0");
        checkEq(b.chip.chipResets, 0U, "no reset into the armed vector");
        check(b.chip.core.halted, "the core stays halted");
        b.chip.scratchWritesIgnored = false;
        check(b.flash.close(false).has_value(), "the next close() disarms it");
        letBoot(b);
        check(b.chip.runsFirmware(), "and the image boots");
    }
}

void bounds() {
    testCase(
      "a sector erase of 450 ms is waited for, one that never ends is given up after 500 ms");
    {
        Bench b{clocksLeft};
        check(b.flash.open().has_value(), "open");
        b.chip.routineTime = [](Routine r, std::array<std::uint32_t, 4> const&) {
            using Time = SwdSim::Rp2350Chip::Nanoseconds;
            return r == Routine::rangeErase ? Time{std::chrono::milliseconds{450}}
                                            : Time{std::chrono::microseconds{100}};
        };
        auto const data = pattern(80);
        check(writeSector(b, Bench::Writer::base, data).value_or(false), "programmed");
        b.chip.neverReturns  = Routine::rangeErase;
        auto started         = b.clock.now();
        b.chip.duringRoutine = [&b, &started](Routine r, unsigned poll) {
            if(r == Routine::rangeErase && poll <= 1U) { started = b.clock.now(); }
        };
        auto const r    = writeSector(b, Bench::Writer::base, pattern(81));
        auto const took = b.clock.now() - started;
        std::printf("the erase given up after %u us\n",
                    static_cast<unsigned>(
                      std::chrono::duration_cast<std::chrono::microseconds>(took).count()));
        check(!r && r.error() == Error::timeout, "a timeout");
        check(took >= std::chrono::milliseconds{500} && took < std::chrono::milliseconds{650},
              "tSE's 400 ms and a quarter");
    }
    testCase("a W25Q at its typical times behind the raised clock: what a sector costs");
    {
        Bench b;
        check(b.flash.open().has_value(), "open");
        b.chip.routineTime = [&b](Routine r, std::array<std::uint32_t, 4> const& a) {
            return b.chip.typicalTime(r, a);
        };
        auto const before = b.clock.now();
        check(writeSector(b, Bench::Writer::base, pattern(82)).value_or(false), "programmed");
        auto const took
          = std::chrono::duration_cast<std::chrono::milliseconds>(b.clock.now() - before);
        std::printf("a programmed sector at 86.8 MHz, divisor 2: %lld ms of the link's time\n",
                    static_cast<long long>(took.count()));
        // tSE 45 ms, 16 pages of 0.4 ms and 2080 SCK periods at 28.9 MHz (0.07 ms): 52.6 ms of the chip, the rest
        // the link's (1 MHz here)
        check(took >= std::chrono::milliseconds{52}, "not before the chip is done");
    }
}

// ---- step 2: units, hashes on the target, the erase kind, the part's row, commit order (FLASH_FAST_DESIGN's chip
// path; Rp2350FlashPlan.hpp and the primitives of FlashWriter an engine steps)

void hash() {
    testCase(
      "CRC-32 by the DMA sniffer and SHA-256 by the accelerator, flash and RAM, against the "
      "host's");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const image = unitImage(30);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(b, 0x1'0000 + (s * Plan::sectorBytes), image[s]);
    }
    check(b.flash.open().has_value(), "open");
    auto const crc = b.flash.crc(Bench::Writer::base + 0x1'3000, Plan::sectorBytes);
    check(crc.has_value() && *crc == zlibOf(image[3]), "a flash sector's CRC-32 = zlib's (X5)");
    auto const sum = b.flash.sha(Bench::Writer::base + 0x1'0000, 0b1011);
    check(sum.has_value() && *sum == sumOf(imageBytes(image, 0b1011)),
          "the SHA-256 of sectors 0, 1, 3 of a unit = the host's (X11): runs in address order, one "
          "padding block");
    auto const whole = b.flash.sha(Bench::Writer::base + 0x1'0000, Plan::allSectors);
    check(whole.has_value() && *whole == sumOf(imageBytes(image, Plan::allSectors)),
          "a whole unit");
    for(std::uint32_t i = 0; i < Plan::sectorBytes; ++i) {
        b.chip.sram[0x1'0000 + i] = std::to_integer<std::uint8_t>(image[5][i]);
    }
    auto const ramCrc = b.flash.crc(0x2001'0000, Plan::sectorBytes);
    check(ramCrc.has_value() && *ramCrc == zlibOf(image[5]), "a RAM sector's CRC-32");
    auto const ramSum = b.flash.sha(0x2001'0000, 0b1);
    check(ramSum.has_value() && *ramSum == sumOf(imageBytes(image, 0b10'0000)),
          "a RAM sector's SHA-256");
    checkEq(b.chip.shaDroppedWrites, 0U, "no write the accelerator dropped");
    checkEq(b.flash.counts().hashes, 5U, "five hashes counted");

    testCase(
      "a hash is done only with READ_ADDR at the end: a trigger the channel ignores is no sum");
    b.chip.dmaIgnoresTrigger = true;
    auto const ignored       = b.flash.crc(Bench::Writer::base + 0x1'0000, Plan::sectorBytes);
    check(!ignored && ignored.error() == Error::timeout, "a timeout, not a CRC");
    b.chip.dmaIgnoresTrigger = false;
    auto const again         = b.flash.crc(Bench::Writer::base + 0x1'3000, Plan::sectorBytes);
    check(again.has_value() && *again == zlibOf(image[3]),
          "and the next hash works (the channel reset)");

    testCase("a bus error is an error, never a sum");
    b.chip.dmaReadError = true;
    auto const faulted  = b.flash.crc(Bench::Writer::base + 0x1'0000, Plan::sectorBytes);
    check(!faulted && faulted.error() == Error::accessFault, "accessFault from the CRC");
    auto const shaFault = b.flash.sha(Bench::Writer::base + 0x1'0000, 0b1);
    check(!shaFault && shaFault.error() == Error::accessFault, "and from the SHA-256");
    b.chip.dmaReadError = false;

    testCase("a last transfer still in flight and a SUM_VLD that comes late: not done before them");
    b.chip.dmaBusyTail = 200;
    b.chip.shaSumLate  = 3;
    auto const tailCrc = b.flash.crc(Bench::Writer::base + 0x1'3000, Plan::sectorBytes);
    check(tailCrc.has_value() && *tailCrc == zlibOf(image[3]), "the CRC with its last word");
    auto const tailSum = b.flash.sha(Bench::Writer::base + 0x1'0000, 0b1011);
    check(tailSum.has_value() && *tailSum == sumOf(imageBytes(image, 0b1011)),
          "the SHA-256 whole and valid");
    b.chip.dmaBusyTail = 0;
    b.chip.shaSumLate  = 0;

    testCase("a DREQ that never comes: a timeout, not a sum");
    b.chip.shaDreqNever = true;
    auto const stalled
      = b.flash.sha(Bench::Writer::base + 0x1'0000, 0b11);   // one run of 2048 words
    check(!stalled && stalled.error() == Error::timeout, "a timeout");
    // the DREQ still missing: the stalled channel stays BUSY, and a trigger to a busy channel starts nothing
    // (Table 1286) - only the reset behind the timeout lets the next sequence run
    auto const besideStall = b.flash.crc(Bench::Writer::base + 0x1'3000, Plan::sectorBytes);
    check(besideStall.has_value() && *besideStall == zlibOf(image[3]), "a CRC behind it right");
    b.chip.shaDreqNever   = false;
    auto const afterStall = b.flash.sha(Bench::Writer::base + 0x1'0000, 0b100);
    check(afterStall.has_value() && *afterStall == sumOf(imageBytes(image, 0b100)),
          "the next SHA-256 right: the stalled channel reset, not resumed");

    testCase("the flash is not hashed while a routine runs (a bus fault, 5.4.8.10); RAM is");
    auto const plan
      = b.flash.planUnit(Bench::Writer::base + 0x1'0000, 0b1, crcsOf(unitImage(31), 0b1));
    check(plan.has_value() && plan->wanted == 0b1, "planned: sector 0 differs");
    check(b.flash.stage(0, 0, unitImage(31)[0], zlibOf(unitImage(31)[0])).value_or(false),
          "staged");
    auto const calls = Plan::eraseCalls(*plan, Plan::unitSectors, b.flash.eraseRunMost());
    check(calls.size == 1 && b.flash.startErase(*plan, calls.calls[0]).has_value(),
          "erase started");
    unsigned const sequences = b.chip.dmaSequences;
    auto const     during    = b.flash.startCrc(Bench::Writer::base + 0x1'3000, Plan::sectorBytes);
    check(!during && during.error() == Error::badArgument, "refused");
    checkEq(b.chip.dmaSequences, sequences, "no DMA sequence started");
    auto const ram = b.flash.crc(0x2001'0000, Plan::sectorBytes);
    check(ram.has_value() && *ram == zlibOf(unitImage(31)[0]), "RAM hashed meanwhile");
    check(callReturns(b), "the erase returned");
    auto const unreadable = b.flash.startCrc(Bench::Writer::base + 0x1'3000, Plan::sectorBytes);
    check(!unreadable && unreadable.error() == Error::badArgument,
          "refused until the flash is readable again");
}

void hashGuards() {
    testCase(
      "no hash of the flash while the read mode routine runs, even with the flash readable before "
      "it");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    putFlash(b, 0, pattern(5));
    check(b.flash.open().has_value(), "open");
    check(b.flash.startReadable().has_value() && b.flash.callInFlight(), "the read mode started");
    unsigned const sequences = b.chip.dmaSequences;
    auto const     during    = b.flash.startCrc(Bench::Writer::base, Plan::sectorBytes);
    check(!during && during.error() == Error::badArgument, "refused");
    checkEq(b.chip.dmaSequences, sequences, "no DMA sequence");
    check(callReturns(b), "read mode and flush returned");
    auto const after = b.flash.crc(Bench::Writer::base, Plan::sectorBytes);
    check(after.has_value() && *after == zlibOf(pattern(5)), "then hashed");

    testCase("the accelerator's ERR_WDATA_NOT_RDY is an error, never a sum");
    bool spoilt         = false;
    b.chip.onDmaTrigger = [&b, &spoilt](std::uint32_t read, std::uint32_t) {
        if(read != Rp2350::FlashRam::padding || spoilt) { return; }
        spoilt = true;
        // seventeen words beside the DMA's: a block, then one while it digests
        for(unsigned i = 0; i < 17; ++i) { static_cast<void>(b.chip.write32(0x400F'8004, 0)); }
    };
    auto const err      = b.flash.sha(Bench::Writer::base, 0b1);
    b.chip.onDmaTrigger = {};
    check(spoilt && !err && err.error() == Error::protocol, "Error::protocol");
    auto const next = b.flash.sha(Bench::Writer::base, 0b1);
    check(next.has_value() && *next == sumOf(flashBytes(b, 0, 0b1)), "and the next SHA-256 right");
}

void startPoll() {
    testCase(
      "an erase is started and polled: one DHCSR poll a call, the caller told when it returned");
    Bench b;
    open32(b);
    b.chip.routineTime
      = [&b](Routine r, std::array<std::uint32_t, 4> const& a) { return b.chip.partTime(r, a); };
    Unit const image = unitImage(40);
    auto const plan
      = b.flash.planUnit(Bench::Writer::base, Plan::allSectors, crcsOf(image, Plan::allSectors));
    check(plan.has_value() && plan->erase[0] == Plan::Erase::block
            && plan->erase[1] == Plan::Erase::block,
          "a blank chip under a new unit: D8h");
    auto const calls = Plan::eraseCalls(*plan, 0, b.flash.eraseRunMost());
    checkEq(calls.size, std::size_t{1}, "one call");
    clearCalls(b);
    unsigned const returned = b.returned;
    check(b.flash.startErase(*plan, calls.calls[0]).has_value(), "started");
    check(b.flash.callInFlight(), "in flight");
    check(!b.chip.coreHalted(), "the core runs the routine");
    auto const second = b.flash.startErase(*plan, calls.calls[0]);
    check(!second && second.error() == Error::badArgument,
          "a second call refused while one is in flight");
    unsigned polls = 0;
    bool     done  = false;
    while(!done && polls < 100'000) {
        auto const t0 = b.clock.now();
        auto const r  = b.flash.pollCall();
        check(r.has_value(), "a poll");
        if(!r) { break; }
        done = *r;
        ++polls;
        if(!done) {
            check(b.clock.now() - t0 < std::chrono::microseconds{500},
                  "a poll is one look at DHCSR, no wait");
        }
    }
    check(done && polls > 10U, "returned after many polls (150 ms of the part)");
    check(argsOf(b, Routine::rangeErase) == std::vector<std::array<std::uint32_t, 4>>{{0, 0x1'0000, 0x1'0000, 0xD8}},
          "flash_range_erase(0, 64 KiB, 64 KiB, D8h)");
    checkEq(b.chip.blockErases, 1U, "one D8h");
    checkEq(b.returned, returned + 1U, "the caller told of the return");
    check(b.chip.coreHalted(), "halted at the stub");
    check(!b.flash.callInFlight(), "nothing in flight");
    auto const none = b.flash.pollCall();
    check(none.has_value() && *none, "a poll with nothing in flight: done");

    testCase("a routine halted inside (not at the stub) has not returned: an error, not done");
    check(b.flash.startReadable().has_value() && callReturns(b), "readable");
    check(b.flash.startErase(*plan, calls.calls[0]).has_value(), "the erase again");
    check(b.cpu.halt().has_value(), "halted from outside, inside the routine");
    auto const inside = b.flash.pollCall();
    check(!inside && inside.error() == Error::timeout, "Error::timeout");
    check(!b.flash.isOpen() && b.flash.stuckPc().has_value(), "to be opened again, its PC kept");
}

void unitErase() {
    testCase("the erase kind as planned: every sector owned (16 of 16 present)");

    struct Case {
        Plan::Mask                 differ;
        std::array<Plan::Erase, 2> kinds;
        Plan::Mask                 wanted;
        unsigned                   blocks;
        unsigned                   halves;
        unsigned                   sectors;
        unsigned                   calls;
    };

    using E = Plan::Erase;
    for(Case const c :
        {
          Case{0x0707,     {E::block, E::block}, 0xFFFF, 1, 0, 0, 1},
          Case{0x0307, {E::sectors, E::sectors}, 0x0307, 0, 0, 5, 2},
          Case{0x001F,       {E::half, E::none}, 0x00FF, 0, 1, 0, 1},
          Case{0x000F,    {E::sectors, E::none}, 0x000F, 0, 0, 4, 1},
          Case{0x00F1,       {E::half, E::none}, 0x00FF, 0, 1, 0, 1},
          Case{0x0000,       {E::none, E::none}, 0x0000, 0, 0, 0, 0},
    })
    {
        Bench b{clocksLeft};
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        Unit const image = unitImage(50);
        for(unsigned s = 0; s < Plan::unitSectors; ++s) {
            putFlash(b,
                     0x2'0000 + (s * Plan::sectorBytes),
                     (c.differ & (1U << s)) != 0 ? pattern(static_cast<std::uint8_t>(s))
                                                 : image[s]);
        }
        check(b.flash.open().has_value(), "open");
        unsigned const hashesBefore = b.flash.counts().hashes;
        auto const     plan         = b.flash.planUnit(Bench::Writer::base + 0x2'0000,
                                                       Plan::allSectors,
                                                       crcsOf(image, Plan::allSectors));
        check(plan.has_value() && plan->erase == c.kinds && plan->wanted == c.wanted,
              "the kinds and the wanted");
        if(!plan) { continue; }
        unsigned const hashed = b.flash.counts().hashes - hashesBefore;
        if(c.kinds[0] == E::block) {
            check(hashed < 16U,
                  "the early out: the block erase decided before every sector was hashed");
        }
        auto const erases = Plan::eraseCalls(*plan, Plan::unitSectors, b.flash.eraseRunMost());
        checkEq(erases.size, std::size_t{c.calls}, "the erase calls");
        check(writeUnit(b, *plan, image, Plan::unitSectors, 0), "written");
        checkEq(b.chip.blockErases, c.blocks, "D8h");
        checkEq(b.chip.halfErases, c.halves, "52h");
        checkEq(b.chip.erases, c.sectors, "20h");
        for(unsigned s = 0; s < Plan::unitSectors; ++s) {
            if((plan->wanted & (1U << s)) != 0) {
                check(b.chip.sectorErases[0x2'0000 + (s * Plan::sectorBytes)] >= 1U,
                      "every wanted sector erased");
            }
        }
        check(flashBytes(b, 0x2'0000, Plan::allSectors) == imageBytes(image, Plan::allSectors),
              "the unit holds it");
        checkEq(b.chip.pagesOverUnerased, 0U, "no page programmed over unerased cells");
    }

    testCase("a foreign sector that is not blank: no larger erase over it; 5 of 15 differing");
    for(bool const inLowHalf : {true, false}) {
        Bench b{clocksLeft};
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        Unit const       image   = unitImage(60);
        Plan::Mask const present = 0x7FFF;   // sector 15 is not the image's
        Plan::Mask const differ  = inLowHalf ? 0x001F : 0x0E03;
        for(unsigned s = 0; s < Plan::unitSectors; ++s) {
            putFlash(b,
                     s * Plan::sectorBytes,
                     (differ & (1U << s)) != 0 || s == 15
                       ? pattern(static_cast<std::uint8_t>(s + 1U))
                       : image[s]);
        }
        check(b.flash.open().has_value(), "open");
        unsigned const hashesBefore = b.flash.counts().hashes;
        auto const plan = b.flash.planUnit(Bench::Writer::base, present, crcsOf(image, present));
        check(plan.has_value(), "planned");
        if(!plan) { continue; }
        if(inLowHalf) {
            check(plan->erase[0] == E::half && plan->erase[1] == E::none,
                  "52h for the low half, owned");
            check(plan->wanted == 0x00FF, "its equal sectors wanted");
        } else {
            check(plan->erase[0] == E::sectors && plan->erase[1] == E::sectors,
                  "3 + 3 would be a D8h if sector 15 were owned: sectors");
            check(plan->wanted == differ, "only the differing sectors wanted");
            checkEq(b.flash.counts().hashes - hashesBefore,
                    16U,
                    "no early out: 15 present + the foreign one");
        }
        check(writeUnit(b, *plan, image, Plan::unitSectors, 0), "written");
        check(b.chip.flash[std::size_t{15} * Plan::sectorBytes]
                == std::to_integer<std::uint8_t>(pattern(16)[0]),
              "the foreign sector kept");
        checkEq(b.chip.blockErases, 0U, "no D8h");
    }

    testCase(
      "eraseCalls: runs of 20h four sectors a call at most, the call over the first sector first");
    {
        Plan::UnitPlan p{.offset = 0x3'0000, .present = 0xFFFF, .owned = 0xFFFF};
        p.erase      = {Plan::Erase::sectors, Plan::Erase::half};
        p.wanted     = 0xFF3F;
        auto const c = Plan::eraseCalls(p, 9, 4);
        checkEq(c.size, std::size_t{3}, "6 sectors in two runs and the half");
        check(c.calls[0] == Plan::EraseCall{0x3'8000, 0x8000, 0x8000, 0x52},
              "the half with sector 9 first");
        check(c.calls[1] == Plan::EraseCall{0x3'0000, 0x4000, 0x1000, 0x20}, "then four sectors");
        check(c.calls[2] == Plan::EraseCall{0x3'4000, 0x2000, 0x1000, 0x20}, "then two");
        for(std::size_t i = 0; i < c.size; ++i) {
            check(Plan::eraseAllowed(c.calls[i], p), "each allowed");
        }
        check(!Plan::eraseAllowed(Plan::EraseCall{0x3'6000, 0x1000, 0x1000, 0x20}, p),
              "an unwanted sector refused");
        check(!Plan::eraseAllowed(Plan::EraseCall{0x3'0000, 0x8000, 0x8000, 0x52}, p),
              "a 52h not planned refused");
        // flash_range_erase "will use the larger block erase where possible" at block_size (RP2350 datasheet
        // 5.4.8.10): a 52h or D8h whose block size is not its own would erase that much at every such step
        check(Plan::eraseAllowed(Plan::EraseCall{0x3'8000, 0x8000, 0x8000, 0x52}, p),
              "the planned 52h taken");
        check(!Plan::eraseAllowed(Plan::EraseCall{0x3'8000, 0x8000, 0x1000, 0x52}, p),
              "a 52h whose block size is a sector's refused");
        check(!Plan::eraseAllowed(Plan::EraseCall{0x3'0000, 0, 0x1000, 0x20}, p),
              "a call of no bytes refused");
        Plan::UnitPlan whole{.offset = 0x3'0000, .present = 0xFFFF, .owned = 0xFFFF};
        whole.erase  = {Plan::Erase::block, Plan::Erase::block};
        whole.wanted = 0xFFFF;
        check(Plan::eraseAllowed(Plan::EraseCall{0x3'0000, 0x1'0000, 0x1'0000, 0xD8}, whole),
              "the planned D8h taken");
        check(!Plan::eraseAllowed(Plan::EraseCall{0x3'0000, 0x1'0000, 0x8000, 0xD8}, whole),
              "a D8h whose block size is a half's refused");
        check(!Plan::eraseAllowed(Plan::EraseCall{0x3'F000, 0x2000, 0x1000, 0x20}, p),
              "past its end refused");
        Plan::UnitPlan last{.offset = 0x3'0000, .present = 0x8000, .owned = 0x8000};
        last.erase  = {Plan::Erase::none, Plan::Erase::sectors};
        last.wanted = 0x8000;
        check(Plan::eraseAllowed(Plan::EraseCall{0x3'F000, 0x1000, 0x1000, 0x20}, last),
              "its last sector taken");
        check(!Plan::eraseAllowed(Plan::EraseCall{0x3'F000, 0x2000, 0x1000, 0x20}, last),
              "a run from it into the next unit refused");
        check(!Plan::eraseAllowed(Plan::EraseCall{0x2'F000, 0x2000, 0x1000, 0x20}, p),
              "outside the unit refused");
        auto const progs = Plan::programCalls(p, 9, 16);
        checkEq(progs.size, std::size_t{3}, "program runs: 0-5, 8, 10-15 (sector 9 left out)");
        check(progs.calls[0] == Plan::ProgramCall{0x3'0000, 6}
                && progs.calls[1] == Plan::ProgramCall{0x3'8000, 1}
                && progs.calls[2] == Plan::ProgramCall{0x3'A000, 6},
              "in address order");
    }
}

void eraseRunCapped() {
    testCase("a run of 20h longer than eraseRunMost() refused by the writer, four taken");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const image = unitImage(65);
    putFlash(b,
             7 * Plan::sectorBytes,
             pattern(3));   // a foreign sector that is not blank: no 52h over the half
    check(b.flash.open().has_value(), "open");
    Plan::Mask const present = 0xFF7F;
    auto const       plan = b.flash.planUnit(Bench::Writer::base, present, crcsOf(image, present));
    check(plan.has_value() && plan->erase[0] == Plan::Erase::sectors
            && (plan->wanted & 0x7FU) == 0x7FU,
          "sectors 0 - 6 by 20h");
    if(!plan) { return; }
    std::vector<std::uint32_t> extra = crcsOf(image, present);
    extra.push_back(0);
    auto const tooMany = b.flash.planUnit(Bench::Writer::base, present, extra);
    check(!tooMany && tooMany.error() == Error::badArgument,
          "a CRC more than present sectors refused");
    auto const five = b.flash.startErase(*plan, Plan::EraseCall{0, 0x5000, 0x1000, 0x20});
    check(!five && five.error() == Error::badArgument, "five sectors in one call refused");
    check(b.flash.startErase(*plan, Plan::EraseCall{0, 0x4000, 0x1000, 0x20}).has_value()
            && callReturns(b),
          "four taken");
    auto const foreign = b.flash.startErase(*plan, Plan::EraseCall{0x7000, 0x1000, 0x1000, 0x20});
    check(!foreign && foreign.error() == Error::badArgument, "the foreign sector refused");
    auto const notWanted = b.flash.startProgram(*plan, Plan::ProgramCall{0x6000, 2}, 0);
    check(!notWanted && notWanted.error() == Error::badArgument,
          "a program over a sector not wanted refused");
    Plan::UnitPlan made
      = *plan;   // a plan planUnit never made: another unit, or other present sectors
    made.offset      = 0x3'0000;
    auto const other = b.flash.startErase(made, Plan::EraseCall{0x3'0000, 0x4000, 0x1000, 0x20});
    check(!other && other.error() == Error::badArgument, "a unit planUnit did not plan refused");
    made            = *plan;
    made.present    = 0xFFFF;
    auto const more = b.flash.startErase(made, Plan::EraseCall{0, 0x4000, 0x1000, 0x20});
    check(!more && more.error() == Error::badArgument, "other present sectors refused");
}

void blankProof() {
    testCase(
      "a block erase over foreign sectors proven blank byte for byte; a CRC-blank one that is not: "
      "none");
    Sector blank{};
    blank.fill(std::byte{0xFF});
    // forged: none; byte 0 and the last four bytes; only top bytes of words in the last KiB (five: four such bytes
    // have rank 31)
    for(int const kind : {0, 1, 2}) {
        bool const   forged = kind != 0;
        Sector const fake
          = kind == 2 ? forgedBlank(3075, {3079, 3083, 3087, 3091, 3095}) : forgedBlank();
        Bench b{clocksLeft};
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        Unit const       image   = unitImage(70);
        Plan::Mask const present = 0x03FF;   // 10 sectors; 10-15 foreign
        for(unsigned s = 0; s < 10; ++s) {
            putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s)));
        }
        if(forged) { putFlash(b, 12 * Plan::sectorBytes, fake); }
        check(zlibOf(fake) == zlibOf(blank) && fake != blank,
              "the forged sector's CRC is a blank one's");
        check(b.flash.open().has_value(), "open");
        auto const plan = b.flash.planUnit(Bench::Writer::base, present, crcsOf(image, present));
        check(plan.has_value(), "planned");
        if(!plan) { continue; }
        if(!forged) {
            check(plan->erase[0] == Plan::Erase::block && plan->owned == Plan::allSectors,
                  "proven: D8h");
            checkEq(b.flash.counts().proofs, 6U, "six sectors proven");
        } else {
            check(plan->erase[0] == Plan::Erase::half && plan->erase[1] == Plan::Erase::sectors,
                  "52h below, sectors above");
            check((plan->owned & (1U << 12U)) == 0, "the forged sector not owned");
        }
        check(writeUnit(b, *plan, image, Plan::unitSectors, 0), "written");
        if(forged) {
            std::size_t const zero
              = (std::size_t{12} * Plan::sectorBytes) + (kind == 2 ? 3075U : 0U);
            check(b.chip.flash[zero] == 0x00, "the forged sector kept");
            checkEq(b.chip.blockErases, 0U, "no D8h");
        }
        checkEq(b.chip.pagesOverUnerased, 0U, "nothing programmed over unerased cells");
    }
}

void blankProofNeedsControl() {
    testCase(
      "a read path that returns one constant proves nothing: no control, no proof, no larger "
      "erase");
    {
        Bench b{clocksLeft};
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        Unit const image = unitImage(80);
        check(b.flash.open().has_value(), "open");
        b.chip.constantReadCommand = 0x03;
        Plan::Mask const present   = 0x03FF;
        auto const plan = b.flash.planUnit(Bench::Writer::base, present, crcsOf(image, present));
        check(plan.has_value() && plan->owned == present, "nothing foreign owned");
        check(plan.has_value() && plan->erase[1] == Plan::Erase::sectors,
              "sectors where the block was not proven");
        checkEq(b.flash.counts().proofs, 0U, "no proof");
    }
    // the control before the proofs and the one behind them: each alone refuses the proof (the read path constant
    // around it); the foreign sectors hold data the proofs would lose
    for(bool const behind : {false, true}) {
        testCase(behind ? "a control behind the proofs that reads constant: no proof"
                        : "a control in front of the proofs that reads constant: no proof");
        Bench b{clocksLeft};
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        Unit const image = unitImage(90);
        // sector 0 is the image's and differs (the control: not constant), 10-15 foreign and not blank
        for(unsigned s = 0; s < Plan::unitSectors; ++s) {
            putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s + 3U)));
        }
        check(b.flash.open().has_value(), "open");
        std::uint32_t const control   = Bench::Writer::base;
        unsigned            atControl = 0;
        b.chip.onDmaTrigger           = [&](std::uint32_t at, std::uint32_t ctrl) {
            std::uint32_t const read
              = at & ~0x0400'0000U;   // the uncached window as the cached one
            bool const copy    = (ctrl & (1U << 6U)) != 0;   // INCR_WRITE: a proof's copy
            bool const foreign = read >= Bench::Writer::base + (10 * Plan::sectorBytes)
                              && read < Bench::Writer::base + Plan::unitBytes;
            if(read == control && !copy) { ++atControl; }
            bool constant = false;
            if(behind) {
                // the foreign CRCs of the plan constant (blank to it), the control and the hashes right, the proofs
                // and the control behind them constant
                constant = foreign || atControl >= 3U;
            } else {
                // constant for the foreign sectors and the control in front of the proofs, right behind them
                constant = foreign || (read == control && !copy && atControl == 2U);
            }
            b.chip.constantReadCommand
              = constant ? std::optional<std::uint8_t>{0x03} : std::nullopt;
        };
        Plan::Mask const present = 0x03FF;
        auto const plan = b.flash.planUnit(Bench::Writer::base, present, crcsOf(image, present));
        b.chip.onDmaTrigger = {};
        b.chip.constantReadCommand.reset();
        check(plan.has_value() && (plan->owned & 0xFC00U) == 0, "the foreign sectors not owned");
        check(plan.has_value() && plan->erase[1] != Plan::Erase::block, "no D8h");
        check(atControl >= 2U, "the control was read in front of the proofs");
    }
    // The control's lines are still in the XIP cache when the proofs begin and end: a read of it through the cached window
    // would answer right for a read path that returns a constant by then. Sector 0 holds one byte everywhere and is no
    // control, so sector 1 is; sector 3 is foreign: the plan hashes 0, 8, 1, 9, 2, 4 and has its block erase, which
    // leaves 1 and 9 as the two ways of their sets.
    for(bool const behind : {false, true}) {
        testCase(
          behind
            ? "a control still in the cache behind the proofs: read from the flash all the same"
            : "a control still in the cache in front of the proofs: read from the flash all the "
              "same");
        Bench b{clocksLeft};
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        Unit const image = unitImage(90);
        for(unsigned s = 1; s < Plan::unitSectors; ++s) {
            putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s + 3U)));
        }
        Sector constantSector{};
        constantSector.fill(std::byte{0x55});
        putFlash(b, 0, constantSector);
        check(b.flash.open().has_value(), "open");
        std::uint32_t const control   = Bench::Writer::base + Plan::sectorBytes;
        Plan::Mask const    present   = 0x03F7;   // 3 and 10-15 foreign, none blank
        unsigned            atControl = 0;
        bool                wasCached = false;
        unsigned const      looked    = behind ? 3U : 2U;   // the control's read that is judged
        b.chip.onDmaTrigger           = [&](std::uint32_t at, std::uint32_t ctrl) {
            std::uint32_t const read    = at & ~0x0400'0000U;
            bool const          copy    = (ctrl & (1U << 6U)) != 0;   // INCR_WRITE: a proof's copy
            std::uint32_t const s       = (read - Bench::Writer::base) / Plan::sectorBytes;
            bool const          foreign = s < Plan::unitSectors && ((present >> s) & 1U) == 0;
            bool const          isControl = read == control && !copy;
            if(isControl && ++atControl == looked) { wasCached = b.chip.cached(control); }
            b.chip.constantReadCommand = foreign || (isControl && atControl == looked)
                                         ? std::optional<std::uint8_t>{0x03}
                                         : std::nullopt;
        };
        auto const plan = b.flash.planUnit(Bench::Writer::base, present, crcsOf(image, present));
        b.chip.onDmaTrigger = {};
        b.chip.constantReadCommand.reset();
        check(wasCached, "the control's lines were in the cache at that read");
        check(plan.has_value() && plan->owned == present, "the foreign sectors not owned");
        check(plan.has_value() && plan->erase[0] == Plan::Erase::sectors
                && plan->erase[1] == Plan::Erase::sectors,
              "no D8h, no 52h");
    }
}

void partRow() {
    testCase("the part rows: id, size, QE, times; the -IM ids; an unknown id");
    using W = Bench::Writer;
    static_assert(W::partRow({0xEF, 0x40, 0x16})->bytes == 4U << 20U
                  && W::partRow({0xEF, 0x40, 0x16})->qeFixed);
    static_assert(W::partRow({0xEF, 0x70, 0x16})->bytes == 4U << 20U
                  && !W::partRow({0xEF, 0x70, 0x16})->qeFixed);
    static_assert(W::partRow({0xEF, 0x40, 0x15})->bytes == 2U << 20U);
    static_assert(W::partRow({0xEF, 0x70, 0x18})->bytes == 16U << 20U);
    static_assert(W::partRow({0x85, 0x20, 0x18})->bytes == 16U << 20U);
    static_assert(W::partRow({0xEF, 0x40, 0x16})->times.block.maximum
                  == std::chrono::milliseconds{2000});
    static_assert(W::partRow({0xEF, 0x40, 0x16})->times.sector.typical
                  == std::chrono::milliseconds{45});
    static_assert(W::partRow({0x85, 0x20, 0x18})->times.block.maximum
                  == std::chrono::milliseconds{1200});
    static_assert(!W::partRow({0x00, 0x00, 0x00}) && !W::partRow({0xFF, 0xFF, 0xFF}));
    // XM25QH64C 8.6 "AC Electrical Characteristics" (30 pF), 6.1.10 (QE), 6.1.13 (the dummy cycles as delivered)
    constexpr auto xmc = W::partRow({0x20, 0x40, 0x17});
    static_assert(xmc.has_value());
    static_assert(xmc->bytes == 8U << 20U && !xmc->qeFixed
                  && xmc->clockToOutput == W::Picoseconds{7000}
                  && xmc->fastReadMost == Kvasir::Units::hertz(108'000'000));
    static_assert(xmc->times.page.typical == std::chrono::microseconds{500}
                  && xmc->times.page.maximum == std::chrono::milliseconds{3});
    static_assert(xmc->times.sector.typical == std::chrono::milliseconds{40}
                  && xmc->times.sector.maximum == std::chrono::milliseconds{400});
    static_assert(xmc->times.half.typical == std::chrono::milliseconds{120}
                  && xmc->times.half.maximum == std::chrono::milliseconds{900});
    static_assert(xmc->times.block.typical == std::chrono::milliseconds{250}
                  && xmc->times.block.maximum == std::chrono::milliseconds{1800});
    // the XM25QH64C's neighbours in the id: another maker, another capacity
    static_assert(!W::partRow({0x20, 0x40, 0x16}) && !W::partRow({0x20, 0x40, 0x18})
                  && !W::partRow({0x20, 0x20, 0x17}));
    for(auto const& [row, size, qe, block] :
        {
          std::tuple{ SwdSim::FlashParts::w25q16jvIq,  2U << 20U,  true, W::Bound{2500}},
          std::tuple{ SwdSim::FlashParts::w25q32jvIm,  4U << 20U, false, W::Bound{2500}},
          std::tuple{SwdSim::FlashParts::w25q128jvIq, 16U << 20U,  true, W::Bound{2500}},
          std::tuple{  SwdSim::FlashParts::xm25qh64c,  8U << 20U, false, W::Bound{2250}},
    })
    {
        Bench b{clocksLeft};
        b.chip.usePart(row);
        check(b.flash.open().has_value(), "open");
        check(b.flash.size().bytes == size && b.flash.size().from == W::SizeFrom::row,
              "the size from the row");
        check(b.flash.row().has_value() && b.flash.row()->qeFixed == qe,
              "QE fixed as the row says");
        checkEq(b.flash.eraseRunMost(), 4U, "20h runs of four");
        check(b.flash.callBoundOf(Plan::EraseCall{0, 0x1'0000, 0x1'0000, 0xD8}) == block,
              "a D8h's bound: tBE2 at most (2 s, the XM25QH64C 1.8 s) and a quarter");
        check(b.flash.callBoundOf(Plan::EraseCall{0, 0x4000, 0x1000, 0x20}) == W::Bound{2000},
              "four 20h: 4 x 400 ms and a quarter");
    }
    {
        Bench b{clocksLeft};
        b.chip.jedecId = {0x01, 0x02, 0x03};
        putFlash(
          b,
          0,
          pattern(4));   // a control there: the ladder has one, and must not climb all the same
        check(b.flash.open().has_value(), "open an unknown part");
        check(!b.flash.row().has_value(), "no row");
        check(b.flash.size().from == W::SizeFrom::unknown && b.flash.size().bytes == 0,
              "size unknown");
        check(b.flash.stateSize(1U << 20U).has_value(), "a stated size");
        check(b.flash.size().from == W::SizeFrom::stated && b.flash.size().bytes == 1U << 20U,
              "stated");
        checkEq(b.flash.eraseRunMost(), 1U, "one 20h a call");
        check(b.flash.callBoundOf(Plan::EraseCall{0, 0x1000, 0x1000, 0x20}) == W::Bound{5000},
              "5 s a call");
        check(b.flash.clockInfo().divisor >= 4U, "divisor 4 at least");
        Unit const image = unitImage(100);
        auto const plan
          = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(image, Plan::allSectors));
        check(plan.has_value() && plan->erase[0] == Plan::Erase::sectors
                && plan->erase[1] == Plan::Erase::sectors,
              "sectors only");
        if(plan) {
            auto const half = b.flash.startErase(*plan, Plan::EraseCall{0, 0x8000, 0x8000, 0x52});
            check(!half && half.error() == Error::badArgument,
                  "no 52h over a half of wanted sectors");
        }
        clearCalls(b);
        static_cast<void>(b.flash.climbLadder(std::array<std::uint32_t, 1>{W::base}));
        check(argsOf(b, Routine::selectXipReadMode).empty(), "no read mode but 03h tried");
    }
}

void wrapRefused() {
    using W = Bench::Writer;
    testCase("a flash smaller than the image: sectors past the row's size refused");
    {
        Bench b{clocksLeft};
        b.chip.usePart(SwdSim::FlashParts::w25q16jvIq);
        check(b.flash.open().has_value(), "open");
        Unit const image = unitImage(110);
        auto const past  = b.flash.planUnit(W::base + (2U << 20U), 0b1, crcsOf(image, 0b1));
        check(!past && past.error() == Error::badArgument, "the unit at 2 MiB refused");
        auto const below
          = b.flash.planUnit(W::base + (2U << 20U) - Plan::unitBytes, 0b1, crcsOf(image, 0b1));
        check(below.has_value(), "the last unit taken");
    }
    testCase("an unknown part: the alias pair proves nothing on a part that wraps - refused");
    {
        Bench b{clocksLeft};
        b.chip.jedecId = {0x01, 0x02, 0x03};
        b.chip.flash.assign(1U << 20U, 0xFF);
        Unit const image = unitImage(111);
        for(unsigned s = 0; s < 4; ++s) {
            putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s)));
        }
        check(b.flash.open().has_value(), "open");
        auto const plan = b.flash.planUnit(W::base + 0x10'0000, 0b1, crcsOf(image, 0b1));
        check(!plan && plan.error() == Error::badArgument,
              "a unit at 1 MiB on a 1 MiB part refused");
        check(b.flash.size().from == W::SizeFrom::unknown, "nothing proven");
        checkEq(b.chip.erases + b.chip.pagePrograms, 0U, "nothing written");
    }
    testCase("an unknown part larger than the image: the pair differs, proven");
    {
        Bench b{clocksLeft};
        b.chip.jedecId = {0x01, 0x02, 0x03};
        b.chip.flash.assign(4U << 20U, 0xFF);
        putFlash(b, 0, pattern(1));
        check(b.flash.open().has_value(), "open");
        Unit const image = unitImage(112);
        auto const plan  = b.flash.planUnit(W::base + 0x18'0000, 0b1, crcsOf(image, 0b1));
        check(plan.has_value(), "a unit at 1.5 MiB taken");
        check(b.flash.size().from == W::SizeFrom::proven && b.flash.size().bytes == 2U << 20U,
              "proven larger than 1 MiB: 2 MiB");
    }
    testCase("an unknown part with a stated size: sectors past it refused");
    {
        Bench b{clocksLeft};
        b.chip.jedecId = {0x01, 0x02, 0x03};
        check(b.flash.open().has_value(), "open");
        check(b.flash.stateSize(1U << 20U).has_value(), "stated 1 MiB");
        Unit const image = unitImage(113);
        auto const plan  = b.flash.planUnit(W::base + 0x10'0000, 0b1, crcsOf(image, 0b1));
        check(!plan && plan.error() == Error::badArgument, "refused");
        auto const erase = b.flash.startErase(
          Plan::UnitPlan{
            .offset  = 0x10'0000,
            .present = 1,
            .differ  = 1,
            .owned   = 1,
            .erase   = {Plan::Erase::sectors, Plan::Erase::none},
            .wanted  = 1
        },
          Plan::EraseCall{0x10'0000, 0x1000, 0x1000, 0x20});
        check(!erase && erase.error() == Error::badArgument, "and so is an erase there");
    }
    testCase("a size stated smaller behind the plan: the unit's writes refused");
    {
        Bench b{clocksLeft};
        b.chip.jedecId = {0x01, 0x02, 0x03};
        b.chip.flash.assign(4U << 20U, 0xFF);
        check(b.flash.open().has_value(), "open");
        check(b.flash.stateSize(2U << 20U).has_value(), "stated 2 MiB");
        Unit const image = unitImage(114);
        auto const plan  = b.flash.planUnit(W::base + 0x18'0000, 0b1, crcsOf(image, 0b1));
        check(plan.has_value(), "planned at 1.5 MiB");
        check(b.flash.stateSize(1U << 20U).has_value(), "stated 1 MiB now");
        if(plan) {
            auto const erase = b.flash.startErase(*plan, Plan::eraseCalls(*plan, 16, 1).calls[0]);
            check(!erase && erase.error() == Error::badArgument, "its erase refused");
        }
    }
}

void closingPass() {
    using W = Bench::Writer;
    testCase(
      "an alias write that destroys a verified unit fails it; the first sector waits for it");
    Bench b{clocksLeft};
    b.chip.jedecId = {0x01, 0x02, 0x03};
    b.chip.flash.assign(1U << 20U, 0xFF);   // a 1 MiB part, stated as 2 MiB
    check(b.flash.open().has_value(), "open");
    check(b.flash.stateSize(2U << 20U).has_value(), "stated 2 MiB");
    Unit const low  = unitImage(120);
    Unit const high = unitImage(121);
    auto const pLow = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(low, Plan::allSectors));
    auto const pHigh
      = b.flash.planUnit(W::base + 0x10'0000, Plan::allSectors, crcsOf(high, Plan::allSectors));
    check(pLow.has_value() && pHigh.has_value(), "both planned");
    if(!pLow || !pHigh) { return; }
    check(b.flash.stageFirst(low[0], zlibOf(low[0])).value_or(false), "the first sector staged");
    check(writeUnit(b, *pLow, low, 0, 0), "the low unit written, its first sector left out");
    auto const v1 = verify(b, 0, 0xFFFE, sumOf(imageBytes(low, 0xFFFE)));
    check(v1.done && v1.equal, "verified");
    check(writeUnit(b, *pHigh, high, Plan::unitSectors, 1),
          "the high unit written - onto the low one");
    auto const v2
      = verify(b, 0x10'0000, Plan::allSectors, sumOf(imageBytes(high, Plan::allSectors)));
    check(v2.done && v2.equal, "the high unit verifies");
    auto const early = b.flash.startProgramFirst(W::base);
    check(!early && early.error() == Error::badArgument,
          "the first sector refused: the low unit's sum is older");
    auto const v3 = verify(b, 0, 0xFFFE, sumOf(imageBytes(low, 0xFFFE)));
    check(v3.done && !v3.equal && !v3.failed, "the low unit fails its SHA-256 now");
    check(v3.found == sumOf(flashBytes(b, 0, 0xFFFE)), "the target's sum beside it");
    auto const still = b.flash.startProgramFirst(W::base);
    check(!still && still.error() == Error::badArgument, "and the first sector stays unprogrammed");
}

void readLadder() {
    using W = Bench::Writer;

    struct Case {
        char const*                 what;
        SwdSim::FlashPart           part;
        std::optional<std::uint8_t> broken;
        W::ReadMode                 taken;
        bool                        ebTried;
    };

    for(Case const& c :
        {
          Case{                                                 "a part with QE 1: EBh",
               SwdSim::FlashParts::w25q32jvIq,
               std::nullopt,
               W::ReadMode::quadEBh,
               true },
          Case{                                                  "EBh reads wrong: BBh",
               SwdSim::FlashParts::w25q32jvIq,
               0xEB, W::ReadMode::dualBBh,
               true },
          Case{                                  "a part with QE 0: EBh not tried, BBh",
               SwdSim::FlashParts::w25q32jvIm,
               std::nullopt,
               W::ReadMode::dualBBh,
               false},
          Case{                                        "BBh and EBh wrong on QE 0: 0Bh",
               SwdSim::FlashParts::w25q32jvIm,
               0xBB, W::ReadMode::fast0Bh,
               false},
          Case{                  "an IM part whose QE was set (status register 2): EBh",
               SwdSim::FlashParts::w25q32jvIm,
               std::nullopt,
               W::ReadMode::quadEBh,
               true },
          Case{                                 "an XM25QH64C delivered with QE 0: BBh",
               SwdSim::FlashParts::xm25qh64c,
               std::nullopt,
               W::ReadMode::dualBBh,
               false},
          Case{                                 "an XM25QH64C delivered with QE 1: EBh",
               SwdSim::FlashParts::xm25qh64c,
               std::nullopt,
               W::ReadMode::quadEBh,
               true },
          Case{"an XM25QH64C whose EBh reads wrong (its dummy cycles changed, DC): BBh",
               SwdSim::FlashParts::xm25qh64c,
               0xEB, W::ReadMode::dualBBh,
               true },
    })
    {
        testCase(c.what);
        Bench b;
        b.chip.usePart(c.part);
        if(c.ebTried) { b.chip.partStatus2 |= 0x02U; }   // QE (S9) set
        putFlash(b, 0x5000, pattern(9));
        check(b.flash.open().has_value(), "open");
        b.chip.constantReadCommand = c.broken;
        clearCalls(b);
        check(
          b.flash.climbLadder(std::array<std::uint32_t, 2>{W::base, W::base + 0x5000}).has_value(),
          "climbed");
        check(b.flash.clockInfo().readMode == c.taken, "the mode taken");
        bool eb = false;
        for(auto const& a : argsOf(b, Routine::selectXipReadMode)) { eb = eb || a[0] == 3U; }
        check(eb == c.ebTried, "EBh tried only where QE allows it");
        checkEq(b.chip.xipSampleErrors, 0U, "no sample outside its window");
        auto const crc = b.flash.crc(W::base + 0x5000, Plan::sectorBytes);
        check(crc.has_value() && *crc == zlibOf(pattern(9)), "the flash reads right in it");
        b.chip.constantReadCommand.reset();
    }
    testCase("the control is hashed once in 03h and once in the mode that holds");
    {
        Bench b;
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        b.chip.partStatus2 |= 0x02U;
        putFlash(b, 0x5000, pattern(9));
        check(b.flash.open().has_value(), "open");
        unsigned const before = b.chip.dmaSequences;
        check(b.flash.climbLadder(std::array<std::uint32_t, 1>{W::base + 0x5000}).has_value(),
              "climbed");
        check(b.flash.clockInfo().readMode == W::ReadMode::quadEBh, "EBh");
        checkEq(b.chip.dmaSequences - before, 2U, "two hashes");
    }
    testCase("no control (a blank chip): stays in 03h");
    Bench b;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    check(b.flash.open().has_value(), "open");
    clearCalls(b);
    check(b.flash.climbLadder(std::array<std::uint32_t, 1>{W::base}).has_value(),
          "nothing to climb with");
    check(b.flash.clockInfo().readMode == W::ReadMode::read03h, "03h");
    check(argsOf(b, Routine::selectXipReadMode).empty(), "no mode tried");
}

void mismatchRereadsFirst() {
    using W = Bench::Writer;
    testCase(
      "a sum that differs under a fast mode is hashed again in 03h at divisor 4 or more before it "
      "counts");
    Bench b;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const image = unitImage(130);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(b, s * Plan::sectorBytes, image[s]);
    }
    check(b.flash.open().has_value(), "open");
    check(b.flash.climbLadder(std::array<std::uint32_t, 1>{W::base}).has_value(), "climbed");
    check(b.flash.clockInfo().readMode == W::ReadMode::quadEBh, "EBh");
    auto const plan = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(image, Plan::allSectors));
    check(plan.has_value() && plan->wanted == 0, "unchanged");
    b.chip.constantReadCommand = 0xEB;   // EBh goes wrong behind the plan
    clearCalls(b);
    auto const v = verify(b, 0, Plan::allSectors, sumOf(imageBytes(image, Plan::allSectors)));
    check(v.done && v.equal, "equal in 03h: verified");
    check(b.flash.clockInfo().readFellBack, "fell back");
    check(b.flash.clockInfo().readMode == W::ReadMode::read03h, "and stays in 03h");
    check(b.flash.clockInfo().divisor >= 4U, "at divisor 4 or more");
    auto const modes = argsOf(b, Routine::selectXipReadMode);
    check(!modes.empty() && modes.back()[0] == 0U && modes.back()[1] >= 4U,
          "03h selected at divisor >= 4");
    check(!b.chip.calls.empty() && b.chip.calls.back() == Routine::flushCache,
          "the cache flushed behind it");
    checkEq(b.flash.counts().rereads, 1U, "one re-read");

    testCase("a sum that differs in 03h too: the target's sum, not verified");
    b.chip.constantReadCommand.reset();
    b.chip.flash[0x3456] ^= 0x10;
    auto const wrong = verify(b, 0, Plan::allSectors, sumOf(imageBytes(image, Plan::allSectors)));
    check(wrong.done && !wrong.equal && !wrong.failed, "not equal");
    check(wrong.found == sumOf(flashBytes(b, 0, Plan::allSectors)), "the flash's own sum");

    testCase("a sum that differs in 03h at a divisor below 4: hashed again at 4 first");
    Bench slow;
    slow.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(slow, s * Plan::sectorBytes, image[s]);
    }
    check(slow.flash.open().has_value(), "open on the raised clock");
    check(slow.flash.clockInfo().readMode == W::ReadMode::read03h
            && slow.flash.clockInfo().divisor < 4U,
          "03h below divisor 4");
    slow.chip.flash[0x2345] ^= 0x01;
    auto const differs
      = verify(slow, 0, Plan::allSectors, sumOf(imageBytes(image, Plan::allSectors)));
    check(differs.done && !differs.equal, "not equal");
    checkEq(slow.flash.counts().rereads, 1U, "read again first");
    check(slow.flash.clockInfo().divisor >= 4U, "at divisor 4 or more");
}

// A sector the boot ROM boots: a block of one IMAGE_DEF (RP2350 datasheet 5.9.1, Table 487 with the item of Table 492:
// header ffffded3h, 42h 01h flags EXE, the last item, link 0, footer ab123579h) at `at`, the rest pattern(seed).
Sector bootable(std::uint8_t seed,
                std::size_t  at = 0x110) {
    Sector                                        s = pattern(seed);
    static constexpr std::array<std::uint8_t, 20> block{0xD3, 0xDE, 0xFF, 0xFF, 0x42, 0x01, 0x21,
                                                        0x10, 0xFF, 0x01, 0x00, 0x00, 0x00, 0x00,
                                                        0x00, 0x00, 0x79, 0x35, 0x12, 0xAB};
    for(std::size_t i = 0; i != block.size(); ++i) { s[at + i] = static_cast<std::byte>(block[i]); }
    return s;
}

// The image's unit `a` with a bootable first sector holding the start marker twice (the block at 0x110 and the word
// again at 0x804, data that happens to read so), written and verified, the first sector staged: ready to commit.
Unit commitImage() {
    Unit a = unitImage(160);
    a[0]   = bootable(161);
    for(std::size_t i = 0; i != 4; ++i) {
        a[0][0x804 + i]
          = static_cast<std::byte>(std::array<std::uint8_t, 4>{0xD3, 0xDE, 0xFF, 0xFF}[i]);
    }
    return a;
}

bool readyToCommit(Bench&      b,
                   Unit const& a) {
    using W = Bench::Writer;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    if(!b.flash.open().has_value()) { return false; }
    auto const pa = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(a, Plan::allSectors));
    if(!pa || !writeUnit(b, *pa, a, 0, 0)) { return false; }
    if(!verify(b, 0, 0xFFFE, sumOf(imageBytes(a, 0xFFFE))).equal) { return false; }
    return b.flash.stageFirst(a[0], zlibOf(a[0])).value_or(false);
}

void commitMarkersLast() {
    using W = Bench::Writer;
    testCase(
      "the commit: the first sector with its block start markers left FFh, then the pages that "
      "hold them - no "
      "image to boot until the last call");
    Unit const a = commitImage();
    Bench      b{clocksLeft};
    check(readyToCommit(b, a), "unit a written and verified, its first sector staged");
    check(!b.chip.flashBoots(), "the erased first sector boots nothing");
    clearCalls(b);
    bool bootedEarly     = false;
    b.chip.duringRoutine = [&b, &bootedEarly](Routine r, unsigned) {
        if(r == Routine::rangeProgram && b.chip.callArgs.back()[2] == 4096U && b.chip.flashBoots())
        {
            bootedEarly = true;
        }
    };
    check(b.flash.startProgramFirst(W::base).has_value() && callReturns(b), "committed");
    b.chip.duringRoutine = {};
    check(!bootedEarly, "nothing to boot while the sector's first call runs");
    auto const programs = argsOf(b, Routine::rangeProgram);
    check(programs.size() == 3U && programs[0][0] == 0 && programs[0][1] == Rp2350::FlashRam::buffer
            && programs[0][2] == 4096U,
          "the sector from its stage");
    check(programs.size() == 3U && programs[1][0] == 0x200U
            && programs[1][1] == Rp2350::FlashRam::copy + 0x200U && programs[1][2] == 0x700U,
          "then pages 2 to 8, up to the highest marker, in one call");
    check(programs.size() == 3U && programs[2][0] == 0x100U
            && programs[2][1] == Rp2350::FlashRam::copy + 0x100U && programs[2][2] == 0x100U,
          "and the lowest marker's page last, on its own");
    check(b.chip.flashBoots(), "behind it the boot ROM finds the image");
    check(flashBytes(b, 0, Plan::allSectors) == imageBytes(a, Plan::allSectors), "the unit whole");
    checkEq(b.chip.pagesOverUnerased,
            0U,
            "no cell programmed over an unerased byte [assumed: ff-reprogram]");
    check(b.flash.startReadable().has_value() && callReturns(b)
            && verify(b, 0, 0b1, sumOf(imageBytes(a, 0b1))).equal,
          "verified on its own");

    testCase("a first sector without a marker: one call");
    Unit  plain = unitImage(162);
    Bench c{clocksLeft};
    check(readyToCommit(c, plain), "ready");
    clearCalls(c);
    check(c.flash.startProgramFirst(W::base).has_value() && callReturns(c), "committed");
    checkEq(argsOf(c, Routine::rangeProgram).size(), std::size_t{1}, "one call");
    check(flashBytes(c, 0, 0b1) == imageBytes(plain, 0b1), "the sector");

    testCase(
      "the target cut (its reset, a loss of power) at every poll of the commit: the boot ROM finds "
      "an image only "
      "where the flash holds the whole first sector");
    unsigned cuts{};
    unsigned bootsHalf{};
    for(unsigned k = 1;; ++k) {
        Bench d{clocksLeft};
        if(!readyToCommit(d, a)) {
            check(false, "ready");
            break;
        }
        unsigned seen{};
        bool     cut{};
        bool     boots{};
        bool     whole{};
        d.chip.duringRoutine = [&](Routine r, unsigned) {
            if(cut || r != Routine::rangeProgram || ++seen != k) { return; }
            d.chip.interrupt();
            cut   = true;
            boots = d.chip.flashBoots();
            whole = flashBytes(d, 0, 0b1) == imageBytes(a, 0b1);
        };
        static_cast<void>(d.flash.startProgramFirst(W::base));
        static_cast<void>(callReturns(d));
        if(!cut) { break; }
        ++cuts;
        if(boots && !whole) { ++bootsHalf; }
    }
    check(cuts >= 3U, "cut in each of the three calls");
    checkEq(bootsHalf, 0U, "no cut leaves a first sector that boots and is not whole");
}

void replanRewrites() {
    using W = Bench::Writer;
    testCase(
      "planUnit's rewrite: sectors taken as differing whatever their CRCs say, not hashed (a "
      "CRC-32 collision "
      "seen by the SHA-256)");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const image = unitImage(170);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(b, s * Plan::sectorBytes, image[s]);
    }
    check(b.flash.open().has_value(), "open");
    auto const same = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(image, Plan::allSectors));
    check(same.has_value() && same->wanted == 0, "every CRC equal: nothing wanted");
    unsigned const before = b.flash.counts().hashes;
    auto const     again
      = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(image, Plan::allSectors), 0x0003);
    check(again.has_value() && again->differ == 0x0003 && again->wanted == 0x0003
            && again->erase[0] == Plan::Erase::sectors,
          "the two sectors named differ and are wanted, by 20h");
    checkEq(b.flash.counts().hashes - before, 14U, "the other 14 hashed, not the two");
    unsigned const before2 = b.flash.counts().hashes;
    auto const     whole   = b.flash.planUnit(W::base,
                                              Plan::allSectors,
                                              crcsOf(image, Plan::allSectors),
                                              Plan::allSectors);
    check(whole.has_value() && whole->wanted == Plan::allSectors
            && whole->erase[0] == Plan::Erase::block,
          "every sector named: the whole unit by D8h");
    checkEq(b.flash.counts().hashes - before2, 0U, "nothing hashed");
}

void planHashOrder() {
    using W = Bench::Writer;
    testCase(
      "the plan hashes the two halves in turn: a D8h decided after 3 + 3 differing sectors, 6 "
      "hashes");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const image = unitImage(175);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s + 90U)));
    }
    check(b.flash.open().has_value(), "open");
    unsigned const before = b.flash.counts().hashes;
    auto const plan = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(image, Plan::allSectors));
    check(plan.has_value() && plan->erase[0] == Plan::Erase::block, "D8h");
    checkEq(b.flash.counts().hashes - before,
            6U,
            "sectors 0, 8, 1, 9, 2, 10 (in address order: 8)");

    testCase("a 52h decided by 5 differing sectors of a half: its other 3 not hashed");
    Bench c{clocksLeft};
    c.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(c,
                 s * Plan::sectorBytes,
                 s < 5U ? pattern(static_cast<std::uint8_t>(s + 90U)) : image[s]);
    }
    check(c.flash.open().has_value(), "open");
    unsigned const from = c.flash.counts().hashes;
    auto const half = c.flash.planUnit(W::base, Plan::allSectors, crcsOf(image, Plan::allSectors));
    check(half.has_value() && half->erase[0] == Plan::Erase::half
            && half->erase[1] == Plan::Erase::none,
          "52h below, the upper half kept");
    checkEq(c.flash.counts().hashes - from, 13U, "0-4 and the upper eight");
}

void proofsWhereNeeded() {
    using W = Bench::Writer;

    struct Case {
        char const*                what;
        Plan::Mask                 present;
        std::array<Plan::Erase, 2> kinds;
        unsigned                   proofs;
    };

    using E = Plan::Erase;
    for(Case const& c :
        {
          Case{  "two sectors over an otherwise blank unit: 20h, no neighbour proven",
               0x0003, {E::sectors, E::none},
               0},
          Case{"six sectors over an otherwise blank unit: 52h, its half's two proven",
               0x003F,    {E::half, E::none},
               2},
          Case{       "ten sectors over an otherwise blank unit: D8h, the six proven",
               0x03FF,  {E::block, E::block},
               6},
    })
    {
        testCase(c.what);
        Bench b{clocksLeft};
        b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
        Unit const image = unitImage(180);
        for(unsigned s = 0; s < Plan::unitSectors;
            ++s) {   // an older image there: a control for the proofs
            if((c.present & (1U << s)) != 0) {
                putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s)));
            }
        }
        check(b.flash.open().has_value(), "open");
        std::vector<std::uint32_t> reads;
        b.chip.onDmaTrigger
          = [&reads](std::uint32_t read, std::uint32_t) { reads.push_back(read); };
        auto const plan     = b.flash.planUnit(W::base, c.present, crcsOf(image, c.present));
        b.chip.onDmaTrigger = {};
        check(plan.has_value() && plan->erase == c.kinds, "the kinds");
        checkEq(b.flash.counts().proofs, c.proofs, "proofs");
        auto const uncached
          = static_cast<unsigned>(std::ranges::count_if(reads, [&c](std::uint32_t r) {
                return r >= 0x1400'0000U && r < 0x1401'0000U
                    && (c.present & (1U << ((r - 0x1400'0000U) / Plan::sectorBytes))) == 0;
            }));
        checkEq(uncached,
                c.proofs,
                "each proof's copy read through the uncached window (XIP_NOCACHE_NOALLOC)");
        if(!plan) { continue; }
        check(writeUnit(b, *plan, image, Plan::unitSectors, 0), "written");
        check(flashBytes(b, 0, c.present) == imageBytes(image, c.present), "the image there");
    }

    testCase(
      "a candidate that is not blank behind a hoped D8h: none of its half owned, every sector "
      "hashed");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const image = unitImage(185);
    Sector     blank{};
    blank.fill(std::byte{0xFF});
    Sector const fake = forgedBlank();
    putFlash(b, 12 * Plan::sectorBytes, fake);
    for(unsigned s = 0; s < 10; ++s) {
        putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s)));
    }
    check(b.flash.open().has_value(), "open");
    auto const plan = b.flash.planUnit(W::base, 0x03FF, crcsOf(image, 0x03FF));
    check(plan.has_value() && (plan->owned & (1U << 12U)) == 0
            && plan->erase[1] == Plan::Erase::sectors,
          "sector 12 not owned, the upper half by sectors");
    check(plan.has_value() && plan->erase[0] == Plan::Erase::half, "52h below");
    if(!plan) { return; }
    check(writeUnit(b, *plan, image, Plan::unitSectors, 0), "written");
    check(flashBytes(b, 12 * Plan::sectorBytes, 0b1)
            == std::vector<std::uint8_t>(reinterpret_cast<std::uint8_t const*>(fake.data()),
                                         reinterpret_cast<std::uint8_t const*>(fake.data())
                                           + fake.size()),
          "the forged sector kept");
}

void mismatchModeBack() {
    using W = Bench::Writer;
    testCase(
      "a sum that differs in EBh and the same in 03h: the flash differs, not the read - EBh goes "
      "on, nothing fell "
      "back");
    Unit const image = unitImage(190);
    Bench      b;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(b, s * Plan::sectorBytes, image[s]);
    }
    check(b.flash.open().has_value(), "open");
    check(b.flash.climbLadder(std::array<std::uint32_t, 1>{W::base}).has_value()
            && b.flash.clockInfo().readMode == W::ReadMode::quadEBh,
          "EBh");
    std::uint8_t const divisor = b.flash.clockInfo().divisor;
    b.chip.flash[0x2345] ^= 0x01;   // a program that went wrong
    auto const v = verify(b, 0, Plan::allSectors, sumOf(imageBytes(image, Plan::allSectors)));
    check(v.done && !v.equal, "not equal");
    checkEq(b.flash.counts().rereads, 1U, "read again in 03h");
    check(b.flash.clockInfo().readMode == W::ReadMode::quadEBh && !b.flash.clockInfo().readFellBack,
          "EBh again, no fall back");
    check(b.flash.startReadable().has_value() && callReturns(b), "readable");
    auto const modes = argsOf(b, Routine::selectXipReadMode);
    check(!modes.empty() && modes.back()[0] == 3U && modes.back()[1] == divisor,
          "the next select: EBh at its divisor");

    testCase(
      "a sum that differs in EBh and differs otherwise in 03h: the read path is the suspect - 03h "
      "stays");
    Bench c;
    c.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(c, s * Plan::sectorBytes, image[s]);
    }
    check(c.flash.open().has_value(), "open");
    check(c.flash.climbLadder(std::array<std::uint32_t, 1>{W::base}).has_value(), "climbed");
    c.chip.flash[0x2345] ^= 0x01;
    c.chip.constantReadCommand = 0xEB;   // and EBh reads wrong
    auto const w = verify(c, 0, Plan::allSectors, sumOf(imageBytes(image, Plan::allSectors)));
    check(w.done && !w.equal, "not equal");
    check(c.flash.clockInfo().readMode == W::ReadMode::read03h, "03h stays");
}

void selectFallsBack() {
    using W = Bench::Writer;
    testCase(
      "the select behind a write leaves windows that do not hold (the ROM wrote other ones): read "
      "back, the select "
      "made again where they hold, the flash reads right");
    Bench b;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    putFlash(b, 0x5000, pattern(9));
    check(b.flash.open().has_value(), "open");
    check(b.flash.climbLadder(std::array<std::uint32_t, 1>{W::base + 0x5000}).has_value()
            && b.flash.clockInfo().readMode == W::ReadMode::quadEBh,
          "EBh");
    // from here on the ROM leaves CLKDIV 1 and RXDELAY 7 below divisor 12
    b.chip.romXipTiming
      = [](std::uint32_t divisor) { return divisor < 12U ? (7U << 8U) | 1U : (2U << 8U) | 12U; };
    // the stepped select (startReadable, as the engine makes it behind every write)
    check(b.flash.startReadable().has_value() && callReturns(b), "readable");
    checkEq(unsigned{b.flash.clockInfo().divisor},
            12U,
            "the stepped select: the divisor whose windows hold");
    check(writeSector(b, W::base + 0x1000, pattern(50)).value_or(false), "a sector programmed");
    checkEq(unsigned{b.flash.clockInfo().divisor}, 12U, "the divisor whose windows hold");
    auto const crc = b.flash.crc(W::base + 0x5000, Plan::sectorBytes);
    check(crc.has_value() && *crc == zlibOf(pattern(9)), "the flash reads right");
}

void runsPerHalf() {
    testCase(
      "20h runs end at a half's end: sectors 7 and 8 differing are two calls, each sector erased "
      "once");
    Plan::UnitPlan p{.offset = 0x2'0000, .present = 0xFFFF, .differ = 0x0180, .owned = 0xFFFF};
    p.erase          = {Plan::Erase::sectors, Plan::Erase::sectors};
    p.wanted         = 0x0180;
    auto const calls = Plan::eraseCalls(p, 16, Plan::eraseRunMost);
    checkEq(calls.size, std::size_t{2}, "two calls");
    std::uint32_t bytes{};
    for(std::size_t i = 0; i != calls.size; ++i) { bytes += calls.calls[i].bytes; }
    checkEq(bytes, 2U * Plan::sectorBytes, "two sectors erased");
}

void unknownUnitZero() {
    using W = Bench::Writer;
    testCase(
      "a part without a row, its size not proven past 32 KiB: a unit is judged by its last byte "
      "and refused");
    Bench b;
    b.chip.jedecId = {0x01, 0x02, 0x03};
    b.chip.flash.assign(32U << 10U, 0xFF);   // 32 KiB: the aliases prove 32 KiB, less than a unit
    for(std::uint32_t at = 0; at != (32U << 10U);
        at += Plan::sectorBytes) {   // every sector its own bytes
        putFlash(b, at, pattern(static_cast<std::uint8_t>(at >> 12U)));
    }
    check(b.flash.open().has_value(), "open");
    Unit const image = unitImage(116);
    auto const plan  = b.flash.planUnit(W::base, 0x0002, crcsOf(image, 0x0002));
    check(!plan.has_value(), "refused: the unit ends beyond the proven size");
    check(b.flash.size().bytes < Plan::unitBytes, "proven less than a unit");
}

void sizeProofPairs() {
    using W = Bench::Writer;
    testCase("the alias pairs: a sector apart at least, each pair inside the distance");
    checkEq(Plan::aliasDistance(0x7FF),
            Plan::sectorBytes,
            "an image inside its first sector: a sector");
    checkEq(Plan::aliasDistance(0x18'0000), 0x10'0000U, "1.5 MiB: 1 MiB");
    for(std::uint32_t const distance : {0x1000U, 0x2000U, 0x10'0000U}) {
        for(unsigned i = 0; i < Plan::sizeProofPairs; ++i) {
            check(Plan::pairAt(distance, i) < distance, "a pair's first sector below the distance");
        }
    }
    checkEq(Plan::pairAt(0x2000, 3), 0x1000U, "the pairs wrap inside a short distance");

    testCase("an unknown part whose first pair reads alike: a later pair proves the size");
    Bench b{clocksLeft};
    b.chip.jedecId = {0x01, 0x02, 0x03};
    b.chip.flash.assign(4U << 20U, 0xFF);
    putFlash(b, 0, pattern(1));
    putFlash(b, 0x10'0000, pattern(1));   // pair 0 alike
    putFlash(b, 0x4'0000, pattern(2));    // pair 1 (256 KiB, its partner at 1.25 MiB blank) differs
    check(b.flash.open().has_value(), "open");
    Unit const image = unitImage(115);
    auto const plan  = b.flash.planUnit(W::base + 0x18'0000, 0b1, crcsOf(image, 0b1));
    check(plan.has_value(), "a unit at 1.5 MiB taken");
    check(b.flash.size().from == W::SizeFrom::proven && b.flash.size().bytes == 2U << 20U,
          "proven: 2 MiB");
}

void unknownPartRules() {
    using W = Bench::Writer;
    testCase(
      "a part without a row: a stated size only a power of two; programs of unknownProgramRun "
      "sectors a call");
    Bench b{clocksLeft};
    b.chip.jedecId = {0x01, 0x02, 0x03};
    check(b.flash.open().has_value(), "open");
    auto const odd = b.flash.stateSize(3U << 20U);
    check(!odd && odd.error() == Error::badArgument, "3 MiB refused");
    check(b.flash.size().from == W::SizeFrom::unknown, "the size still unknown");
    check(b.flash.stateSize(2U << 20U).has_value(), "2 MiB taken");
    checkEq(b.flash.programRunMost(), 4U, "four sectors a program call (its bound one call's)");
}

void verifiedAdds() {
    using W = Bench::Writer;
    testCase(
      "a unit verified in two parts counts whole: the first sector's program waits for both, not "
      "the last");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const a = unitImage(196);
    check(b.flash.open().has_value(), "open");
    auto const pa = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(a, Plan::allSectors));
    check(pa.has_value() && writeUnit(b, *pa, a, 0, 0), "written but its first sector");
    check(verify(b, 0, 0xFFF0, sumOf(imageBytes(a, 0xFFF0))).equal, "sectors 4-15 verified");
    check(verify(b, 0, 0x000E, sumOf(imageBytes(a, 0x000E))).equal, "sectors 1-3 verified");
    check(b.flash.stageFirst(a[0], zlibOf(a[0])).value_or(false), "staged");
    check(b.flash.startProgramFirst(W::base).has_value() && callReturns(b),
          "the first sector programmed");
}

void controlForgotten() {
    using W = Bench::Writer;
    testCase(
      "a control sector an erase covers is forgotten: the next unit's proofs take a control of its "
      "own (a stale one "
      "would refuse them)");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const a = unitImage(197);
    Unit const c = unitImage(198);
    for(unsigned s = 0; s < 10; ++s) {
        putFlash(b, s * Plan::sectorBytes, pattern(static_cast<std::uint8_t>(s + 30U)));
        putFlash(b,
                 0x1'0000 + (s * Plan::sectorBytes),
                 pattern(static_cast<std::uint8_t>(s + 60U)));
    }
    check(b.flash.open().has_value(), "open");
    auto const pa = b.flash.planUnit(W::base, 0x03FF, crcsOf(a, 0x03FF));
    check(pa.has_value() && pa->erase[0] == Plan::Erase::block,
          "unit 0: D8h, its six neighbours proven");
    check(pa.has_value() && writeUnit(b, *pa, a, Plan::unitSectors, 0),
          "unit 0 written: its control erased");
    auto const pc = b.flash.planUnit(W::base + 0x1'0000, 0x03FF, crcsOf(c, 0x03FF));
    check(pc.has_value() && pc->erase[0] == Plan::Erase::block
            && pc->erase[1] == Plan::Erase::block,
          "unit 1: D8h too");
    checkEq(b.flash.counts().proofs, 12U, "six proofs each");
}

void ladderWayBack() {
    using W = Bench::Writer;
    testCase(
      "every faster mode reads wrong: 03h selected again, the cache flushed, the flash read right");
    Bench b;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    putFlash(b, 0x5000, pattern(9));
    check(b.flash.open().has_value(), "open");
    b.chip.fastReadsWrong = true;
    clearCalls(b);
    check(b.flash.climbLadder(std::array<std::uint32_t, 2>{W::base, W::base + 0x5000}).has_value(),
          "climbed");
    check(b.flash.clockInfo().readMode == W::ReadMode::read03h, "03h");
    auto const modes = argsOf(b, Routine::selectXipReadMode);
    check(modes.size() >= 2U && modes.back()[0] == 0U, "03h selected last");
    check(!b.chip.calls.empty() && b.chip.calls.back() == Routine::flushCache,
          "and the cache flushed");
    auto const crc = b.flash.crc(W::base + 0x5000, Plan::sectorBytes);
    check(crc.has_value() && *crc == zlibOf(pattern(9)), "the flash reads right");
    b.chip.fastReadsWrong = false;
}

void flushLast() {
    using W = Bench::Writer;
    testCase(
      "behind an erase or a program the flash is hashed only after the read mode and then the "
      "flush");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const image = unitImage(140);
    check(b.flash.open().has_value(), "open");
    auto const plan = b.flash.planUnit(W::base, 0b11, crcsOf(image, 0b11));
    check(plan.has_value() && plan->wanted == 0b11, "planned");
    if(!plan) { return; }
    // the old content in the cache: read once through the window before the write
    static_cast<void>(b.cpu.memory().read32(W::base + 0x1000));
    for(unsigned s = 0; s < 2; ++s) {
        check(b.flash.stage(0, s, image[s], zlibOf(image[s])).value_or(false), "staged");
    }
    auto const erases = Plan::eraseCalls(*plan, Plan::unitSectors, b.flash.eraseRunMost());
    check(b.flash.startErase(*plan, erases.calls[0]).has_value() && callReturns(b), "erased");
    auto const programs = Plan::programCalls(*plan, Plan::unitSectors, b.flash.programRunMost());
    check(b.flash.startProgram(*plan, programs.calls[0], 0).has_value() && callReturns(b),
          "programmed");
    checkEq(argsOf(b, Routine::rangeProgram).size(),
            std::size_t{1},
            "two sectors in one program call");
    auto const early = b.flash.startVerify(W::base, 0b11, sumOf(imageBytes(image, 0b11)));
    check(!early && early.error() == Error::badArgument, "no verify before the flash is readable");
    clearCalls(b);
    check(b.flash.startReadable().has_value() && callReturns(b), "readable");
    check(b.chip.calls == std::vector{Routine::selectXipReadMode, Routine::flushCache},
          "the read mode, the flush last");
    check(!b.chip.cacheStale(), "nothing stale in the cache");
    auto const v = verify(b, 0, 0b11, sumOf(imageBytes(image, 0b11)));
    check(v.done && v.equal, "verified");
}

void firstSectorLast() {
    using W = Bench::Writer;
    testCase(
      "the first sector: programmed only when every unit of the image is verified behind the last "
      "write");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    Unit const a = unitImage(150);
    Unit const c = unitImage(151);
    check(b.flash.open().has_value(), "open");
    auto const pa = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(a, Plan::allSectors));
    auto const pc = b.flash.planUnit(W::base + 0x1'0000, 0b1, crcsOf(c, 0b1));
    check(pa.has_value() && pc.has_value(), "planned");
    if(!pa || !pc) { return; }
    check(b.flash.stageFirst(a[0], zlibOf(a[0])).value_or(false), "first staged");
    auto const noErase = b.flash.startProgramFirst(W::base);
    check(!noErase && noErase.error() == Error::badArgument, "refused before anything is verified");
    check(writeUnit(b, *pa, a, 0, 0), "unit a written");
    check(verify(b, 0, 0xFFFE, sumOf(imageBytes(a, 0xFFFE))).equal, "a verified");
    auto const one = b.flash.startProgramFirst(W::base);
    check(!one && one.error() == Error::badArgument, "refused: unit c not verified");
    check(writeUnit(b, *pc, c, Plan::unitSectors, 1), "unit c written");
    check(verify(b, 0x1'0000, 0b1, sumOf(imageBytes(c, 0b1))).equal, "c verified");
    auto const stale = b.flash.startProgramFirst(W::base);
    check(!stale && stale.error() == Error::badArgument,
          "refused: a's sum is older than c's write");
    check(verify(b, 0, 0xFFFE, sumOf(imageBytes(a, 0xFFFE))).equal, "a verified again");
    check(!b.flash.stageFirst(a[0], zlibOf(a[0]) ^ 1U).value_or(true), "a first stage that fails");
    auto const unstaged = b.flash.startProgramFirst(W::base);
    check(!unstaged && unstaged.error() == Error::badArgument, "refused: no good stage");
    check(b.flash.stageFirst(a[0], zlibOf(a[0])).value_or(false), "staged again");
    check(b.flash.startProgramFirst(W::base).has_value() && callReturns(b),
          "the first sector programmed");
    check(b.flash.startReadable().has_value() && callReturns(b), "readable");
    check(verify(b, 0, 0b1, sumOf(imageBytes(a, 0b1))).equal, "and verified on its own");
    check(flashBytes(b, 0, Plan::allSectors) == imageBytes(a, Plan::allSectors), "unit a whole");
    auto const program = argsOf(b, Routine::rangeProgram);
    check(!program.empty() && program.back()[0] == 0
            && program.back()[1] == Rp2350::FlashRam::buffer && program.back()[2] == 4096U,
          "from the first sector's own stage, one sector");
}

void staging() {
    testCase(
      "a stage checked by its CRC in the target's RAM: a flipped bit written again once, a wrong "
      "one told");
    Bench b{clocksLeft};
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    check(b.flash.open().has_value(), "open");
    checkEq(b.flash.slots(), 4U, "four stages with SRAM1 up");
    Sector const data  = pattern(160);
    b.chip.stagedFlip  = 0x2002'3000U;   // slot 1, sector 3: its first word
    auto const flipped = b.flash.stage(1, 3, data, zlibOf(data));
    check(flipped.has_value() && *flipped, "stored, the second time");
    checkEq(b.chip.stagedFlips, 1U, "the flip happened");
    checkEq(b.flash.counts().stageRetries, 1U, "one retry");
    auto const wrong = b.flash.stage(1, 4, data, zlibOf(data) ^ 1U);
    check(wrong.has_value() && !*wrong, "corrupt: the CRC does not hold after the retry");
    auto const off = b.flash.stage(4, 0, data, zlibOf(data));
    check(!off && off.error() == Error::badArgument, "no fifth stage");
    b.chip.powmanState = 1;   // SRAM1 down
    check(b.flash.open().has_value(), "open again");
    checkEq(b.flash.slots(), 3U, "three stages");
    auto const sram1 = b.flash.stage(3, 0, data, zlibOf(data));
    check(!sram1 && sram1.error() == Error::badArgument, "the stage in SRAM1 refused");
}

void unitBounds() {
    testCase(
      "a 1.9 s block erase is waited for; one that never returns fails after 2.5 s and lowers the "
      "rung");
    Bench b;
    open32(b);
    b.chip.routineTime
      = [&b](Routine r, std::array<std::uint32_t, 4> const& a) { return b.chip.partTime(r, a); };
    b.chip.commandTime
      = [](std::uint8_t cmd, std::uint32_t) -> std::optional<SwdSim::Rp2350Chip::Nanoseconds> {
        if(cmd == 0xD8) { return std::chrono::milliseconds{1900}; }
        return std::nullopt;
    };
    Unit const image = unitImage(170);
    auto const plan
      = b.flash.planUnit(Bench::Writer::base, Plan::allSectors, crcsOf(image, Plan::allSectors));
    check(plan.has_value() && plan->erase[0] == Plan::Erase::block, "D8h");
    if(!plan) { return; }
    auto const call = Plan::eraseCalls(*plan, 0, 4).calls[0];
    check(b.flash.startErase(*plan, call).has_value() && callReturns(b, 1'000'000),
          "the 1.9 s erase returned");
    check(b.flash.clockInfo().rung == Rp2350::ClockRung::rosc, "on the raised clock");
    check(b.flash.startReadable().has_value() && callReturns(b), "readable");
    b.chip.neverReturns = Routine::rangeErase;
    auto const before   = b.clock.now();
    check(b.flash.startErase(*plan, call).has_value(), "started again");
    bool failed = false;
    for(unsigned i = 0; i < 1'000'000 && !failed; ++i) {
        auto const r = b.flash.pollCall();
        failed       = !r;
        if(r) { check(!*r, "never returns"); }
        if(!r) { check(r.error() == Error::timeout, "a timeout"); }
    }
    auto const took = b.clock.now() - before;
    check(took >= std::chrono::milliseconds{2500} && took < std::chrono::milliseconds{2700},
          "after its 2.5 s");
    check(b.flash.stuckPc().has_value(), "the PC where it hung kept");
    checkEq(b.flash.clockInfo().lowered, std::uint8_t{1}, "one rung lower");
    check(!b.flash.isOpen(), "to be opened again");
    check(!b.flash.callInFlight(), "nothing in flight");
}

void unitCosts() {
    using W = Bench::Writer;
    testCase(
      "what each primitive costs in sim time: a W25Q32JV at its typical times on the raised ROSC");
    Bench b;
    b.chip.usePart(SwdSim::FlashParts::w25q32jvIq);
    b.chip.routineTime
      = [&b](Routine r, std::array<std::uint32_t, 4> const& a) { return b.chip.partTime(r, a); };
    Unit const image = unitImage(180);
    for(unsigned s = 0; s < Plan::unitSectors; ++s) {
        putFlash(b, 0x1'0000 + (s * Plan::sectorBytes), image[s]);
    }
    auto       t   = b.clock.now();
    auto const lap = [&b, &t](char const* what) {
        auto const now = b.clock.now();
        std::printf("  %-44s %8.2f ms\n",
                    what,
                    static_cast<double>(
                      std::chrono::duration_cast<std::chrono::microseconds>(now - t).count())
                      / 1000.0);
        t = now;
    };
    check(b.flash.open().has_value(), "open");
    lap("open()");
    check(b.flash.climbLadder(std::array<std::uint32_t, 1>{W::base + 0x1'0000}).has_value(),
          "ladder");
    lap("climbLadder (EBh taken)");
    auto const same
      = b.flash.planUnit(W::base + 0x1'0000, Plan::allSectors, crcsOf(image, Plan::allSectors));
    check(same.has_value() && same->wanted == 0, "unchanged");
    lap("planUnit, 16 sectors equal");
    auto const plan = b.flash.planUnit(W::base, Plan::allSectors, crcsOf(image, Plan::allSectors));
    check(plan.has_value() && plan->erase[0] == Plan::Erase::block, "a new unit");
    lap("planUnit, a blank unit (early out)");
    if(!plan) { return; }
    check(b.flash.stage(0, 1, image[1], zlibOf(image[1])).value_or(false), "staged");
    lap("stage, one sector (SWD write + RAM CRC)");
    for(unsigned s = 2; s < Plan::unitSectors; ++s) {
        static_cast<void>(b.flash.stage(0, s, image[s], zlibOf(image[s])));
    }
    check(b.flash.stageFirst(image[0], zlibOf(image[0])).value_or(false), "first");
    t = b.clock.now();
    check(b.flash.startErase(*plan, Plan::eraseCalls(*plan, 0, 4).calls[0]).has_value()
            && callReturns(b, 1'000'000),
          "D8h");
    lap("D8h, started and polled to its return");
    auto const progs = Plan::programCalls(*plan, 0, b.flash.programRunMost());
    check(b.flash.startProgram(*plan, progs.calls[0], 0).has_value() && callReturns(b, 1'000'000),
          "program");
    lap("program 15 sectors in one call");
    check(b.flash.startReadable().has_value() && callReturns(b), "readable");
    lap("startReadable (read mode, flush)");
    check(verify(b, 0, 0xFFFE, sumOf(imageBytes(image, 0xFFFE))).equal, "verified");
    lap("verify, 15 sectors (SHA-256 on the target)");
    check(verify(b, 0x1'0000, Plan::allSectors, sumOf(imageBytes(image, Plan::allSectors))).equal,
          "unchanged unit");
    lap("verify, 16 sectors, the unit left as it was");
    check(b.flash.startProgramFirst(W::base).has_value() && callReturns(b, 1'000'000), "first");
    lap("program the first sector");
    check(b.flash.startReadable().has_value() && callReturns(b), "readable");
    check(verify(b, 0, 0b1, sumOf(imageBytes(image, 0b1))).equal, "first verified");
    lap("readable + verify the first sector");
    check(b.flash.close(true).has_value(), "close");
    lap("close()");
}

// The watchdog's tick (SimRp2350.hpp tickCtrl): a chip-level reset stops it, the boot ROM's flash boot does not start
// it, and a trigger without it is a reset that never ends - the wedge behind a reset by the line that cut a flashing
// after the image's first sectors (measured on an A2): every later open() and close() of the writer
// triggered into it.
void watchdogTick() {
    testCase(
      "a chip whose image never started the watchdog's tick: open() starts it, as the ROM's "
      "reboot() does");
    {
        Bench b;
        b.chip.imageStartsTick
          = false;   // half an image: it dies before its start-up starts the tick
        b.chip.chipLevelReset();
        letBoot(b);
        check(b.chip.runsFirmware() && !b.chip.tickRuns(), "the image runs, no tick");
        for(unsigned round = 0; round < 3; ++round) {
            check(b.flash.open().has_value(), "open");
            checkEq(b.chip.heldResets, 0U, "no trigger without the tick");
            check(b.chip.tickRuns(), "the tick runs");
            check(
              writeSector(b, Bench::Writer::base, pattern(static_cast<std::uint8_t>(40U + round)))
                .value_or(false),
              "the first sector");
            check(b.flash.close(false).has_value(), "close: the chip reset");
            letBoot(b);
            check(b.chip.runsFirmware(), "the image boots");
            // the next reset by the line: the tick stopped again, the half image booted again
            b.chip.chipLevelReset();
            letBoot(b);
            check(!b.chip.tickRuns(), "the line stopped the tick");
        }
        checkEq(b.chip.tickCyclesWhileRunning,
                0U,
                "the cycle count written only while the tick stood");
    }
    testCase("close() behind a tick stopped after open(): started before its trigger");
    {
        Bench b;
        check(writeSector(b, Bench::Writer::base, pattern(44)).value_or(false), "a sector");
        b.chip.tickCtrl = 0;
        check(b.flash.close(false).has_value(), "close");
        checkEq(b.chip.heldResets, 0U, "no trigger without the tick");
        letBoot(b);
        check(b.chip.runsFirmware(), "the image boots");
    }
    testCase("a tick that runs is left as it is: its cycle count is the image's");
    {
        Bench b;
        b.chip.tickCycles = 24;
        check(writeSector(b, Bench::Writer::base, pattern(45)).value_or(false), "a sector");
        check(b.flash.close(false).has_value(), "close");
        checkEq(b.chip.tickCycles, 24U, "the image's cycle count");
        checkEq(b.chip.tickCyclesWhileRunning, 0U, "nothing written while it ran");
    }
    testCase("a tick with ENABLE 1 and no cycle count does not run: open() gives it its cycles");
    {
        Bench b;
        b.chip.tickCycles = 0;
        check(b.flash.open().has_value(), "open");
        checkEq(b.chip.heldResets, 0U, "no trigger without the tick");
        checkEq(b.chip.tickCyclesWhileRunning, 0U, "stopped before its cycle count was written");
    }
}

}   // namespace

int main() {
    watchdogTick();
    clockRaised();
    selectedAwaited();
    measureBracket();
    openCost();
    divisorMargin();
    readDivisor();
    partState();
    rungDown();
    endings();
    bounds();
    readClock();
    wholePath();
    equalSector();
    transferCounts();
    dmaCopies();
    refusals();
    injectedFailures();
    closeAfterFailure();
    bootPath();
    whyThisWay();
    hash();
    hashGuards();
    startPoll();
    unitErase();
    eraseRunCapped();
    blankProof();
    blankProofNeedsControl();
    partRow();
    wrapRefused();
    closingPass();
    readLadder();
    mismatchRereadsFirst();
    mismatchModeBack();
    flushLast();
    firstSectorLast();
    commitMarkersLast();
    sizeProofPairs();
    runsPerHalf();
    unknownUnitZero();
    selectFallsBack();
    unknownPartRules();
    verifiedAdds();
    controlForgotten();
    ladderWayBack();
    replanRewrites();
    planHashOrder();
    proofsWhereNeeded();
    staging();
    unitBounds();
    unitCosts();
    return Kvasir::Test::finish();
}

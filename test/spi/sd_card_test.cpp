/// The SD card driver (SPI/SdCard.hpp) against a card model (SdModel.hpp): bring-up, blocks, and each
/// fault the spec names.
#include "Harness.hpp"
#include "SdModel.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <kd/Check.hpp>
#include <kvasir/Devices/SPI/SdCard.hpp>
#include <map>
#include <support/FakeClock.hpp>

using namespace std::chrono_literals;
using namespace Kvasir::Test;
using Kvasir::SPI::SdResult;
using Kvasir::Test::Spi::Pins;

namespace {

struct Tag {};

using Bus  = QueuedSpi::Bus<Tag>;
using Cs   = Spi::Cs;
using Card = Kvasir::SPI::SdCard<Bus, FakeClock, Cs>;

using Model = Kvasir::Test::SdModel<Card>;

Model model{};

/// CS rises the model has seen: one mid-sequence ends what the card was saying.
std::uint32_t rises{};

void fresh() {
    Spi::Harness::fresh<Bus>(
      [](std::uint8_t m) {
          if(Pins::rises[Cs::id] != rises) {
              rises = Pins::rises[Cs::id];
              model.deselected();
          }
          return model.exchange(m);
      },
      0s);
    model        = Model{};
    rises        = Pins::rises[Cs::id];
    Bus::onFrame = [](bool selected) {
        if(!selected) { model.deselected(); }
    };
}

/// Turns of the loop: the card driver, the bus, the transfers completing, 100 us each.
/// 100 us turns, the clock last, the card's turn before the master's; a limit in turns.
constexpr Spi::Loop loop{.step = 100us, .order = Spi::ClockOrder::last, .deviceFirst = true};

template<typename Pred>
bool runUntil(Card& c,
              Pred  pred,
              int   turns = 200'000) {
    return Spi::Harness::runUntil<Bus>(c, pred, turns * loop.step, loop);
}

void bringUp() {
    testCase("bring-up: clocks with CS high, CMD0..CMD10 at 400 kHz, then 25 MHz");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    check(runUntil(c, [&] { return c.up(); }), "comes up");
    check(c.highCapacity(), "CCS from the OCR");
    checkEq(c.blocks(), (61'047U + 1U) * 1024U, "capacity from the CSD");
    checkEq(c.cid()[0], 0x03, "CID read");
    check(c.link() == Kvasir::Link::answering, "link answering");
    auto const& first = Bus::frames.front();
    check(!first.selected && first.mosi.size() == 10, "80 clocks with CS high first");
    checkEq(first.setup.hz, 400'000U, "at the identification clock");
    bool allSlow = true;
    for(auto const& f : Bus::frames) { allSlow = allSlow && f.setup.hz == 400'000U; }
    check(allSlow, "the whole bring-up at 400 kHz");
    checkEq(c.bringUps(), 1U, "one bring-up");
}

void writeAndReadBack() {
    testCase("a block written and read back, CRC16 checked, at 25 MHz");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    std::array<std::byte, 512> out{};
    for(std::size_t i = 0; i < out.size(); ++i) {
        out[i] = std::byte{static_cast<std::uint8_t>(i * 7U + 3U)};
    }
    checkEq(static_cast<int>(c.write(1234, out)), static_cast<int>(SdResult::ok), "write started");
    checkEq(static_cast<int>(c.write(1235, out)),
            static_cast<int>(SdResult::busy),
            "one at a time");
    std::optional<SdResult> done{};
    check(runUntil(c, [&] { return (done = c.takeDone()).has_value(); }), "write finishes");
    check(done == SdResult::ok, "write ok");
    check(model.blocks[1234][10] == static_cast<std::uint8_t>(73U),
          "the card has the data at LBA 1234");
    std::array<std::byte, 512> in{};
    checkEq(static_cast<int>(c.read(1234, in)),
            static_cast<int>(SdResult::ok),
            "read starts at once");
    check(runUntil(c, [&] { return (done = c.takeDone()).has_value(); }), "read finishes");
    check(done == SdResult::ok, "read ok");
    check(in == out, "same data back");
    checkEq(Bus::frames.back().setup.hz, 25'000'000U, "data at the data clock");
    check(c.ready(), "ready again");
}

void crcError() {
    testCase("a read whose CRC16 does not match is crcError, and the card stays up");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    std::array<std::byte, 512> in{};
    model.corruptNextRead = true;
    c.read(5, in);
    std::optional<SdResult> done{};
    runUntil(c, [&] { return (done = c.takeDone()).has_value(); });
    check(done == SdResult::crcError, "crcError");
    checkEq(c.crcErrors(), 1U, "counted");
    check(c.up() && c.ready(), "still up");
}

void noCard() {
    testCase(
      "no card: never up, parked, tried again after 1 s, then 2, 4 ... (doubling), CS released");
    fresh();
    Bus::exchange = {};   // MISO floats high
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [] { return false; }, 80'000);   // 8 s: attempts at 0, 1, 3, 7 s
    check(!c.up(), "not up");
    check(c.link() == Kvasir::Link::absent, "absent");
    check(Pins::level[Cs::id], "CS high");
    int starts = 0;
    for(auto const& f : Bus::frames) { starts += (!f.selected && f.mosi.size() == 10) ? 1 : 0; }
    check(starts == 4, "a new attempt after a pause that doubles");
}

void busFault() {
    testCase("a transfer the bus fails ends the operation and brings the card up again");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    std::array<std::byte, 512> in{};
    c.read(9, in);   // its command is on the wire at once
    Bus::overrunNext = true;
    std::optional<SdResult> done{};
    runUntil(c, [&] { return (done = c.takeDone()).has_value(); });
    check(done == SdResult::busFault, "busFault");
    check(Pins::level[Cs::id], "CS released");
    check(runUntil(c, [&] { return c.up(); }), "up again");
    checkEq(c.bringUps(), 2U, "second bring-up");
}

void noToken() {
    testCase("no data token within 100 ms is a timeout");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    model.noTokenNextRead = true;
    std::array<std::byte, 512> in{};
    auto const                 t0 = FakeClock::now();
    c.read(9, in);
    std::optional<SdResult> done{};
    runUntil(c, [&] { return (done = c.takeDone()).has_value(); });
    check(done == SdResult::timeout, "timeout");
    check(FakeClock::now() - t0 >= 100ms && FakeClock::now() - t0 < 110ms,
          "after the spec's 100 ms");
}

void writeRejected() {
    testCase("a write the card does not accept is rejected, the card stays up");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    model.rejectNextWrite = true;
    std::array<std::byte, 512> out{};
    c.write(3, out);
    std::optional<SdResult> done{};
    runUntil(c, [&] { return (done = c.takeDone()).has_value(); });
    check(done == SdResult::rejected, "rejected");
    check(c.up(), "still up");
}

std::array<std::byte,
           512>
filled(std::uint8_t v) {
    std::array<std::byte, 512> b{};
    b.fill(std::byte{v});
    return b;
}

/// The outcome of the operation that was just started.
SdResult outcome(Card&    c,
                 SdResult started) {
    if(started != SdResult::ok) { return started; }
    std::optional<SdResult> done{};
    runUntil(c, [&] { return (done = c.takeDone()).has_value(); });
    return done.value_or(SdResult::notReady);
}

/// Over before it returns, so `out` may be a temporary.
SdResult written(Card&                  c,
                 std::uint32_t          lba,
                 std::array<std::byte,
                            512> const& out) {
    return outcome(c, c.write(lba, out));
}

SdResult readInto(Card&            c,
                  std::uint32_t    lba,
                  std::array<std::byte,
                             512>& in) {
    return outcome(c, c.read(lba, in));
}

void cardChecksCrc() {
    testCase("the bring-up switches the card's CRC check on before the first ACMD41 (7.2.2)");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    check(runUntil(c, [&] { return c.up(); }), "comes up");
    auto const crcOn = std::ranges::find(model.commands, std::uint8_t{59});
    check(crcOn != model.commands.end()
            && crcOn < std::ranges::find(model.commands, std::uint8_t{41}),
          "CMD59 before ACMD41");
    check(model.crcOn && c.crcChecked(), "and on");

    testCase("a bit that turns over in the data of a write is crcError, and nothing is stored");
    model.blocks[3][100] = 0x77;
    auto const out       = filled(0xA5);
    model.flipWrites     = 1;
    check(written(c, 3, out) == SdResult::crcError, "crcError");
    checkEq(model.blocks[3][100], 0x77, "the card kept the block it had");
    checkEq(c.crcErrors(), 1U, "counted");
    check(c.ready(), "still up");
    check(written(c, 3, out) == SdResult::ok, "again: ok");
    checkEq(model.blocks[3][100], 0xA5, "and stored");

    testCase("a bit that turns over in the address of a write is crcError, and no block changes");
    auto const before = model.blocks;
    model.flipArgOf   = 24;
    check(written(c, 8, filled(0x11)) == SdResult::crcError, "crcError");
    check(model.blocks == before, "no block written");
    check(c.ready(), "still up");

    testCase("a bit that turns over in the address of a read is crcError, not another block");
    model.blocks[8].fill(0x88);
    model.blocks[8 ^ 4].fill(0xCC);
    std::array<std::byte, 512> in{};
    model.flipArgOf = 17;
    check(readInto(c, 8, in) == SdResult::crcError, "crcError");
    check(readInto(c, 8, in) == SdResult::ok && in == filled(0x88), "again: the right block");
    checkEq(c.crcErrors(), 3U, "each counted");
    checkEq(c.rejectedInRow(), 0, "none of them a rejection");
    checkEq(c.bringUps(), 1U, "none of them a lost card");
}

void bringUpCrcError() {
    testCase("a bit that turns over in the bring-up is tried again");
    fresh();
    model.flipArgOf = 9;
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    check(!runUntil(c, [&] { return c.up(); }, 5'000), "not up at first");
    check(c.crcErrors() == 1 && Log::warnings == 1, "counted and logged");
    check(runUntil(c, [&] { return c.up(); }), "up at the next try");
    checkEq(c.blocks(), (61'047U + 1U) * 1024U, "with the right capacity");
}

void failsWhileProgramming() {
    testCase("an error the card finds while it programs is asked for with CMD13 (7.2.4)");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    model.failNextProgramming = true;
    check(written(c, 3, filled(1)) == SdResult::rejected, "rejected");
    check(c.up(), "still up");
    checkEq(c.rejectedInRow(), 1, "a bad block so far");
    check(written(c, 3, filled(1)) == SdResult::ok, "the next one: ok");
    checkEq(c.rejectedInRow(), 0, "the streak is over");
    checkEq(model.blocks[3][0], 1, "stored");
}

void refusedWriteLeavesNoTrace() {
    testCase(
      "a write error (110): its cause is read at once, and not blamed on the next block (7.3.4)");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    model.rejectNextWrite = true;
    check(written(c, 3, filled(1)) == SdResult::rejected, "rejected");
    checkEq(model.status, 0, "the cause is read");
    check(Log::warnings == 1, "and logged");
    check(written(c, 4, filled(2)) == SdResult::ok, "the next block: ok");
    checkEq(model.blocks[4][0], 2, "stored");
    checkEq(c.rejectedInRow(), 0, "the streak is over");

    testCase("an address past the end, refused in R1: the same for a write and a read");
    std::array<std::byte, 512> in{};
    check(written(c, c.blocks(), filled(3)) == SdResult::rejected, "a write: rejected");
    check(written(c, 4, filled(4)) == SdResult::ok, "the next one: ok");
    check(readInto(c, c.blocks(), in) == SdResult::rejected, "a read: rejected");
    check(written(c, 4, filled(5)) == SdResult::ok, "the next write: ok");
    check(readInto(c, 4, in) == SdResult::ok && in == filled(5), "stored");
    checkEq(c.bringUps(), 1U, "no lost card");

    testCase("a refusal whose status names no cause is a rejection all the same");
    model.noCause = true;
    check(written(c, c.blocks(), filled(6)) == SdResult::rejected, "a write past the end");
    check(readInto(c, c.blocks(), in) == SdResult::rejected, "a read past the end");
    model.rejectNextWrite = true;
    check(written(c, 4, filled(6)) == SdResult::rejected, "a write error (110)");
    checkEq(c.rejectedInRow(), 3, "each counted once");

    testCase("an error in the R1 of CMD13 is one too");
    model.nextStatusR1 = 0x40;
    check(written(c, 4, filled(6)) == SdResult::rejected, "rejected");
    check(written(c, 4, filled(6)) == SdResult::ok, "the next one: ok");
}

void crcSwitchDisturbed() {
    testCase("the bit in CMD59 that means \"on\" turns over: the check is on all the same");
    fresh();
    model.flipArgOf   = 59;
    model.flipArgMask = 0x01;
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    check(runUntil(c, [&] { return c.up(); }), "comes up");
    check(model.crcOn && c.crcChecked(), "crcChecked() says what the card does");
    model.blocks[3][100] = 0x77;
    model.flipWrites     = 1;
    check(written(c, 3, filled(0xA5)) == SdResult::crcError, "a disturbed block is seen");
    checkEq(model.blocks[3][100], 0x77, "and not stored");
}

void crcErrorsWithoutEnd() {
    testCase("CRC errors without end: logged, and after eight in a row the card counts as lost");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    Log::reset();
    model.flipWrites = 7;
    for(int i = 0; i < 7; ++i) {
        check(written(c, 3, filled(1)) == SdResult::crcError && c.up(), "crcError, still up");
    }
    check(Log::warnings >= 1 && Log::warnings < 7, "logged, and not every time");
    check(written(c, 3, filled(1)) == SdResult::ok, "a good one ends the streak");
    std::array<std::byte, 512> in{};
    int                        tries = 0;
    for(; tries < 100 && c.up(); ++tries) {
        // both directions count: a write the card refuses, a read the driver does
        model.flipWrites      = 1;
        model.corruptNextRead = true;
        check((tries % 2 == 0 ? written(c, 3, filled(1)) : readInto(c, 3, in))
                == SdResult::crcError,
              "crcError");
        model.flipWrites      = 0;
        model.corruptNextRead = false;
    }
    checkEq(tries, 8, "eight in a row");
    check(!c.up() && c.link() == Kvasir::Link::absent, "lost, and link() says so");
    check(runUntil(c, [&] { return c.up(); }), "brought up again by itself");
    check(c.bringUps() == 2 && c.link() == Kvasir::Link::answering, "once");
    model.flipWrites = 1;
    check(written(c, 3, filled(2)) == SdResult::crcError && c.up(), "the streak starts over");
    check(written(c, 3, filled(2)) == SdResult::ok, "and the next one: ok");
}

void version1Card() {
    testCase("a version 1.x card: CMD8 answered 0x0D, byte addresses, the capacity of a CSD 1.0");
    fresh();
    model.version1 = true;
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    check(runUntil(c, [&] { return c.up(); }, 5'000), "comes up at the first try");
    check(!c.highCapacity() && c.crcErrors() == 0, "no CCS, and no CRC error");
    checkEq(c.blocks(), 2U * 1024U * 1024U, "1 GB");
    check(written(c, 3, filled(7)) == SdResult::ok, "written");
    checkEq(model.blocks[3U * 512U][0], 7, "at the byte address");
}

void crcCheckedOfALostCard() {
    testCase("crcChecked() speaks of the card that is there, not of the last one");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    check(c.crcChecked(), "on");
    Bus::exchange = {};   // pulled: MISO floats high
    std::array<std::byte, 512> in{};
    check(readInto(c, 1, in) == SdResult::timeout, "the read times out");
    runUntil(c, [] { return false; }, 20'000);
    check(!c.up() && !c.crcChecked(), "no card, no check");
}

void cardWithoutCrcOption() {
    testCase("a card that does not know CMD59 is used without the check, and the log says so");
    fresh();
    model.noCrcOption = true;
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    check(runUntil(c, [&] { return c.up(); }), "comes up");
    check(!c.crcChecked() && Log::warnings == 1, "crcChecked() and the log say so");
    std::array<std::byte, 512> in{};
    check(written(c, 3, filled(9)) == SdResult::ok && readInto(c, 3, in) == SdResult::ok
            && in == filled(9),
          "written and read back");
}

void writeBusyTooLong() {
    testCase("busy past the spec's 500 ms is a timeout, and the card is brought up again");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    model.busyBytes = 6000;   // 600 ms of busy at a byte a turn
    std::array<std::byte, 512> out{};
    auto const                 t0 = FakeClock::now();
    c.write(4, out);
    std::optional<SdResult> done{};
    runUntil(c, [&] { return (done = c.takeDone()).has_value(); });
    check(done == SdResult::timeout, "timeout");
    check(FakeClock::now() - t0 >= 500ms && FakeClock::now() - t0 < 520ms,
          "after the spec's 500 ms");
    check(!c.up(), "the card counts as lost");
    check(runUntil(c, [&] { return c.up(); }), "brought up again");
    checkEq(c.bringUps(), 2U, "second bring-up");
}

void rejectedInARowIsLost() {
    testCase("RejectedLost rejections in a row (MISO low, no card) end in a bring-up");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    model.rejectAllReads = true;
    std::array<std::byte, 512> in{};
    for(std::uint8_t i = 0; i < Card::rejectedLost; ++i) {
        checkEq(static_cast<int>(c.read(1, in)), static_cast<int>(SdResult::ok), "read starts");
        std::optional<SdResult> done{};
        runUntil(c, [&] { return (done = c.takeDone()).has_value(); });
        check(done == SdResult::rejected, "rejected");
        checkEq(c.rejectedInRow(), static_cast<std::uint8_t>(i + 1U), "counted");
        if(i + 1U < Card::rejectedLost) { check(c.up(), "still up: a bad block"); }
    }
    check(!c.up() && c.link() == Kvasir::Link::absent, "the last one: lost");
    check(Log::warnings >= 1, "logged");
    model.rejectAllReads = false;
    check(runUntil(c, [&] { return c.up(); }), "brought up again after RetryAfter");
    checkEq(c.bringUps(), 2U, "second bring-up");
    checkEq(c.rejectedInRow(), 0, "the streak starts over");
}

void loopStallCutsTheHold() {
    testCase(
      "a main loop that stalls past the master's HoldTimeout mid-sequence: a timeout, "
      "then a bring-up");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    model.tokenDelayBytes = 1000;   // the card takes its time before the token
    std::array<std::byte, 512> in{};
    c.read(2, in);
    runUntil(c, [] { return false; }, 30);   // the command out, R1 in, polling for the token
    check(!Pins::level[Cs::id], "in the sequence, CS low");
    // the loop stalls 60 ms; the master's turn runs first, as in a firmware
    FakeClock::advance(60ms);
    Bus::turn();
    checkEq(Bus::Core::holdTimeouts(), 1U, "the master released the hold");
    check(Pins::level[Cs::id], "CS went high mid-sequence");
    std::optional<SdResult> done{};
    runUntil(c, [&] { return (done = c.takeDone()).has_value(); });
    check(done == SdResult::timeout, "the read times out: the card dropped the command");
    check(runUntil(c, [&] { return c.up(); }), "brought up again");
    checkEq(c.bringUps(), 2U, "second bring-up");
}

void sharedBus() {
    testCase("another device's frames never land inside the card's CS-low sequence");
    fresh();
    Card                     c{};
    Spi::BusScope<Bus> const cScope{};
    runUntil(c, [&] { return c.up(); });
    std::array<std::byte, 512> in{};
    c.read(1, in);
    static std::array<std::byte, 3> other{std::byte{0xA5}, std::byte{0xA5}, std::byte{0xA5}};
    static bool                     otherLow{};
    Kvasir::SPI::Lines const otherLines{[] { otherLow = true; }, [] { otherLow = false; }, nullptr};
    int                      submitted = 0;
    std::optional<SdResult>  done{};
    runUntil(c, [&] {
        if(submitted < 50) {
            if(Bus::submit(Bus::Request{.lines = otherLines, .tx = other})) { ++submitted; }
        }
        return (done = c.takeDone()).has_value();
    });
    check(done == SdResult::ok, "the read still works");
    // every frame of the other device was sent with the card's CS high
    bool clean = true;
    for(auto const& f : Bus::frames) {
        if(f.mosi.size() == 3 && f.mosi[0] == 0xA5) { clean = clean && !f.selected; }
    }
    check(clean, "never with the card selected");
    check(submitted > 0, "and it did get turns");
    for(int i = 0; i < 20; ++i) {
        Bus::turn();
        Bus::tick();
    }
    check(!otherLow, "its CS released too");
}

}   // namespace

int main() {
    bringUp();
    writeAndReadBack();
    crcError();
    noCard();
    busFault();
    noToken();
    writeRejected();
    cardChecksCrc();
    bringUpCrcError();
    failsWhileProgramming();
    refusedWriteLeavesNoTrace();
    crcSwitchDisturbed();
    crcErrorsWithoutEnd();
    version1Card();
    crcCheckedOfALostCard();
    cardWithoutCrcOption();
    writeBusyTooLong();
    rejectedInARowIsLost();
    loopStallCutsTheHold();
    sharedBus();
    return finish();
}

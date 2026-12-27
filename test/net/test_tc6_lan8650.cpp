// The TC6 wire protocol and the LAN8650 bring-up sequence.
//
// This test exists because of what it replaces. There is no LAN8650 on any
// board in this tree, so nothing else here has ever executed a single one of
// these register writes. The two things that can still be checked without
// silicon are checkable exactly:
//
//   * the three 32-bit words on the TC6 bus are pure bit arithmetic, so every
//     field placement can be compared against the data sheet's own tables and
//     against the constants Microchip's reference driver writes;
//   * bring-up is a state machine with no I/O, so the whole ~75-transaction
//     sequence can be driven against a simulated chip and compared operation
//     by operation with what the vendor driver does.
//
// The values on the right-hand side of the trim assertions were computed by
// hand from oa-tc6-lib tc6-regs.c `InitChip`, NOT from this implementation.
// That is the point: if the transcription drifted, these numbers would not.
#include "kvasir/Net/drivers/Tc6/Lan8650BringUp.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"

#include <array>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <map>
#include <span>
#include <vector>

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    if(!ok) {
        std::printf("  %-64s FAILED\n", what);
        ++failures;
    }
}

void checkEqual(std::uint32_t got,
                std::uint32_t want,
                char const*   what) {
    if(got != want) {
        std::printf("  %-64s FAILED (got %#010x, want %#010x)\n", what, got, want);
        ++failures;
    }
}

using namespace Kvasir::Tc6;
namespace Chip = Kvasir::Tc6::Lan8650;

// ---------------------------------------------------------------------------
// A simulated LAN8650, answering control reads
// ---------------------------------------------------------------------------

struct RegisterKey {
    std::uint8_t  map;
    std::uint16_t offset;

    friend bool operator<(RegisterKey left,
                          RegisterKey right) {
        return left.map != right.map ? left.map < right.map : left.offset < right.offset;
    }
};

RegisterKey keyOf(RegisterAddress address) {
    return RegisterKey{static_cast<std::uint8_t>(address.map), address.offset};
}

struct SimulatedChip {
    // PHYID that decodes to the LAN8650's OUI/model: oui = value >> 10,
    // model = (value >> 4) & 0x3ff.
    std::uint32_t physicalLayerIdentification
      = (Chip::expectedOui << 10) | (Chip::expectedModel << 4);
    std::uint32_t deviceIdentification = 0x0000000c;   // revision 12
    // What the three indirect OTP probes return, in probe order.
    std::array<std::uint32_t, 3> indirect{0x40, 0x02, 0x1e};
    // What the five trim registers read back as, before being rewritten.
    std::array<std::uint32_t, 5> trim{0x1234, 0x5678, 0x00ff, 0x0055, 0x00c3};
    bool                         synchronises = true;

    // A bus that turns bits of one answer over: of the operation at this index.
    std::size_t   disturbed = static_cast<std::size_t>(-1);
    std::uint32_t turned    = 0;

    std::map<RegisterKey, std::uint32_t> written;
    std::vector<Chip::ControlOperation>  operations;

    // The index most recently selected through the indirect window.
    std::uint16_t indirectIndex{0};

    std::uint32_t perform(Chip::ControlOperation const& operation) {
        auto const reply = answer(operation);
        return operations.size() - 1 == disturbed ? reply ^ turned : reply;
    }

    std::uint32_t answer(Chip::ControlOperation const& operation) {
        operations.push_back(operation);
        if(operation.write) {
            written[keyOf(operation.address)] = operation.value;
            if(operation.address == Chip::indirectAddress) {
                indirectIndex = static_cast<std::uint16_t>(operation.value);
            }
            return operation.value;   // the chip echoes writes
        }
        if(operation.address == addressOf(StandardRegister::physicalLayerIdentification)) {
            return physicalLayerIdentification;
        }
        if(operation.address == Chip::deviceIdentification) { return deviceIdentification; }
        if(operation.address == Chip::indirectReadData) {
            for(std::size_t at = 0; at < Chip::indirectProbes.size(); ++at) {
                if(Chip::indirectProbes[at].index == indirectIndex) { return indirect[at]; }
            }
            return 0;
        }
        for(std::size_t at = 0; at < Chip::trimRegisters.size(); ++at) {
            if(operation.address == Chip::trimRegisters[at]) { return trim[at]; }
        }
        if(operation.address == addressOf(StandardRegister::configuration0)) {
            auto const value
              = written.contains(keyOf(operation.address)) ? written[keyOf(operation.address)] : 0U;
            return synchronises ? value : (value & ~Configuration0::syncBit);
        }
        return 0;
    }
};

// Run the whole sequence. Bounded so a state machine that fails to terminate
// fails the test instead of hanging it.
Chip::BringUp run(SimulatedChip& chip,
                  Chip::Options  options) {
    Chip::BringUp bringUp{options};
    int           guard = 0;
    while(auto const operation = bringUp.next()) {
        if(++guard > 500) { break; }
        bringUp.complete(chip.perform(*operation));
    }
    return bringUp;
}

std::uint32_t writtenAt(SimulatedChip const& chip,
                        RegisterAddress      address) {
    auto const found = chip.written.find(keyOf(address));
    return found == chip.written.end() ? 0xffffffffU : found->second;
}

// How many times a register was written, which is what proves CONFIG0 is
// written exactly twice and the ordering assertions mean something.
std::uint32_t writeCount(SimulatedChip const& chip,
                         RegisterAddress      address) {
    std::uint32_t count = 0;
    for(auto const& operation : chip.operations) {
        if(operation.write && operation.address == address) { ++count; }
    }
    return count;
}

// The index of the first operation matching a predicate, or a huge number.
template<typename Predicate>
std::size_t positionOf(SimulatedChip const& chip,
                       Predicate            predicate) {
    for(std::size_t at = 0; at < chip.operations.size(); ++at) {
        if(predicate(chip.operations[at])) { return at; }
    }
    return static_cast<std::size_t>(-1);
}

std::size_t positionOfWrite(SimulatedChip const& chip,
                            RegisterAddress      address) {
    return positionOf(chip, [&](Chip::ControlOperation const& operation) {
        return operation.write && operation.address == address;
    });
}

// ---------------------------------------------------------------------------

void testParity() {
    // Odd parity over the whole word: the header builders leave bit 0 clear
    // and this fills it in.
    check(hasOddParity(withOddParity(0U)), "parity of an all-zero word is made odd");
    check(hasOddParity(withOddParity(0x80000000U)), "parity of a one-bit word stays odd");
    checkEqual(withOddParity(0x80000000U), 0x80000000U, "a word that is already odd is left alone");
    checkEqual(withOddParity(0xc0000000U), 0xc0000001U, "an even word gets bit 0 set");

    bool allOdd = true;
    for(std::uint32_t seed = 0; seed < 4096; ++seed) {
        std::uint32_t const word = (seed * 2654435761U) & ~1U;
        if(!hasOddParity(withOddParity(word))) { allOdd = false; }
    }
    check(allOdd, "every word comes back with odd parity");
}

void testTransmitHeader() {
    // Data, not control; nothing else set. DNC alone is one bit, already odd.
    checkEqual(TransmitHeader::idle().word(), 0x80000000U, "an idle chunk header is DNC only");

    // A chunk that both starts and ends a 60-byte frame: DV, SV, SWO=0, EV,
    // EBO=59. Field positions from data sheet table 5-2.
    auto const header = TransmitHeader{.dataValid       = true,
                                       .startValid      = true,
                                       .startWordOffset = 0,
                                       .endValid        = true,
                                       .endByteOffset   = 59}
                          .word();
    check(bitAt(header, 31), "DNC set on a data header");
    check(bitAt(header, 21), "DV set");
    check(bitAt(header, 20), "SV set");
    check(bitAt(header, 14), "EV set");
    checkEqual(fieldAt(header, 8, 0x3fU), 59, "EBO lands in bits 13:8");
    check(hasOddParity(header), "the transmit header carries odd parity");

    // SWO is four bits at 19:16, and EBO must not bleed into EV above it.
    auto const offset = TransmitHeader{.dataValid       = true,
                                       .startValid      = true,
                                       .startWordOffset = 0xf,
                                       .endValid        = false,
                                       .endByteOffset   = 0x3f}
                          .word();
    checkEqual(fieldAt(offset, 16, 0xfU), 0xf, "SWO lands in bits 19:16");
    check(!bitAt(offset, 14), "a full EBO does not set EV");
    check(!bitAt(offset, 15), "a full EBO does not run past bit 13");

    // NORX is bit 29.
    check(bitAt(TransmitHeader{.noReceive = true}.word(), 29), "NORX lands in bit 29");
}

void testControlHeader() {
    // Write to MMS4 0x00ad - one of the trim registers, so this is exactly the
    // header the bring-up sequence emits.
    auto const write = ControlHeader{.write   = true,
                                     .address = RegisterAddress{MemoryMap::phyVendorSpecific,
                                                                0x00ad}}
                         .word();
    check(!bitAt(write, 31), "DNC clear on a control header");
    check(bitAt(write, 29), "the write flag lands in bit 29");
    checkEqual(fieldAt(write, 24, 0xfU), 4, "MMS lands in bits 27:24");
    checkEqual((write >> 8) & 0xffffU, 0x00ad, "the address lands in bits 23:8");
    checkEqual(write, 0x2400ad00U, "the whole word matches the hand-computed header");

    auto const read = ControlHeader{.address = addressOf(StandardRegister::status0)}.word();
    check(!bitAt(read, 29), "the write flag is clear on a read");
    checkEqual((read >> 8) & 0xffffU, 0x0008, "STATUS0 is at 0x0008");
    check(hasOddParity(read), "the control header carries odd parity");
}

void testReceiveFooter() {
    // A footer that reports: extended status, in sync, 3 further chunks
    // waiting, a frame ending at byte 13, 9 transmit credits.
    std::uint32_t const word   = (1U << 31)   // EXST
                               | (1U << 29)   // SYNC
                               | (3U << 24)   // RBA
                               | (1U << 21)   // DV
                               | (1U << 14)   // EV
                               | (13U << 8)   // EBO
                               | (9U << 1);   // TXC
    auto const          footer = ReceiveFooter::parse(word);
    check(footer.extendedStatus, "EXST parsed");
    check(!footer.headerBad, "HDRB clear");
    check(footer.synchronised, "SYNC parsed");
    checkEqual(footer.receiveBlocksAvailable, 3, "RBA parsed from bits 28:24");
    check(footer.dataValid, "DV parsed");
    check(!footer.startValid, "SV clear");
    check(footer.endValid, "EV parsed");
    checkEqual(footer.endByteOffset, 13, "EBO parsed from bits 13:8");
    checkEqual(footer.transmitCredits, 9, "TXC parsed from bits 5:1");

    // The window this chunk contributes: no SV means it starts at 0, EV means
    // it ends one past EBO.
    checkEqual(static_cast<std::uint32_t>(footer.payloadBegin()),
               0,
               "a continuation chunk begins at zero");
    checkEqual(static_cast<std::uint32_t>(footer.payloadEnd(64)),
               14,
               "EBO 13 means fourteen valid bytes");

    // With SV set, SWO scales by four.
    auto const started = ReceiveFooter::parse(word | (1U << 20) | (2U << 16));
    checkEqual(static_cast<std::uint32_t>(started.payloadBegin()),
               8,
               "SWO 2 means the frame starts eight bytes in");

    // A chunk with no EV runs to the end of the payload.
    auto const middle = ReceiveFooter::parse((1U << 29) | (1U << 21));
    checkEqual(static_cast<std::uint32_t>(middle.payloadEnd(64)),
               64,
               "no EV means the whole payload is frame data");
}

void testConfiguration0() {
    // The vendor driver writes 0x0026 before configuring and 0x9026 to finish.
    // Both differ from ours by exactly PROTE (bit 5), which this driver does
    // not use because its control path sends unprotected words.
    auto const before = Configuration0{.blockPayloadSizeShift = 6}.word();
    checkEqual(before, 0x0006U, "the pre-sync CONFIG0 is the vendor's 0x0026 without PROTE");
    checkEqual(before | (1U << 5), 0x0026U, "adding PROTE reproduces the vendor's value");

    auto const after = Configuration0{.synchronised          = true,
                                      .receiveAlignment      = ReceiveFrameAlignment::zeroAligned,
                                      .blockPayloadSizeShift = 6}
                         .word();
    checkEqual(after, 0x9006U, "the final CONFIG0 is the vendor's 0x9026 without PROTE");
    checkEqual(after | (1U << 5), 0x9026U, "adding PROTE reproduces the vendor's value");

    // Cut-through, which the vendor ORs in as 0x200 / 0x100.
    auto const cut = Configuration0{.synchronised          = true,
                                    .receiveAlignment      = ReceiveFrameAlignment::zeroAligned,
                                    .transmitCutThrough    = true,
                                    .receiveCutThrough     = true,
                                    .blockPayloadSizeShift = 6}
                       .word();
    checkEqual(cut, 0x9306U, "cut-through sets bits 9 and 8");

    // 32-byte payloads are the other legal size.
    checkEqual(Configuration0{.blockPayloadSizeShift = 5}.word(),
               0x0005U,
               "BPS 5 selects 32-byte payloads");
}

void testSignExtension() {
    checkEqual(static_cast<std::uint32_t>(Chip::signExtend5bit(0x00)), 0, "0 extends to 0");
    checkEqual(static_cast<std::uint32_t>(Chip::signExtend5bit(0x0f)), 15, "15 is positive");
    check(Chip::signExtend5bit(0x10) == -16, "0x10 is the most negative value");
    check(Chip::signExtend5bit(0x1f) == -1, "0x1f is -1");
    check(Chip::signExtend5bit(0x1e) == -2, "0x1e is -2");
}

void testBringupSequence() {
    SimulatedChip chip{};
    auto const    mac    = std::array<std::byte, 6>{std::byte{0xde},
                                                    std::byte{0xad},
                                                    std::byte{0xbe},
                                                    std::byte{0xef},
                                                    std::byte{0x00},
                                                    std::byte{0x01}};
    auto const    result = run(chip, Chip::Options{.mac = mac});

    check(result.finished(), "bring-up reaches the end");
    check(!result.failed(), "bring-up reports no failure");
    checkEqual(result.revision(), 12, "the device revision is remembered");

    // Identity comes first, before a single byte is written anywhere.
    check(!chip.operations.empty() && !chip.operations[0].write
            && chip.operations[0].address
                 == addressOf(StandardRegister::physicalLayerIdentification),
          "the first transaction reads PHYID");
    check(chip.operations.size() > 1 && !chip.operations[1].write
            && chip.operations[1].address == Chip::deviceIdentification,
          "the second transaction reads the device revision");

    // Every default-configuration write happened, with the right value.
    bool defaultsApplied = true;
    for(auto const& entry : Chip::defaultConfiguration) {
        if(writtenAt(chip, entry.address) != entry.value) { defaultsApplied = false; }
    }
    check(defaultsApplied, "every default configuration register was written");

    // MAC address. Specific Address 2 is the match address; Specific Address 1
    // bottom carries the top four octets for backoff uniqueness.
    checkEqual(writtenAt(chip, Chip::specificAddress2Bottom),
               0xefbeaddeU,
               "SA2 bottom holds octets 3..0");
    checkEqual(writtenAt(chip, Chip::specificAddress2Top),
               0x00000100U,
               "SA2 top holds octets 5..4");
    checkEqual(writtenAt(chip, Chip::specificAddress1Bottom),
               0x0100efbeU,
               "SA1 bottom holds octets 5..2");
    checkEqual(writeCount(chip, Chip::specificAddress1Top),
               0,
               "SA1 top is deliberately left alone");

    // The filter is off and the FCS is stripped.
    checkEqual(writtenAt(chip, Chip::networkConfiguration),
               0x000A0010U,
               "NETWORK_CONFIG sets CopyAllFrames and RemoveFcs");

    // The trim writes, computed by hand from tc6-regs.c with offset1 = +2,
    // offset2 = -2 and the read-back values in SimulatedChip.
    checkEqual(writtenAt(chip, Chip::trimRegisters[0]), 0x2d04U, "trim register 0x84");
    checkEqual(writtenAt(chip, Chip::trimRegisters[1]), 0x9878U, "trim register 0x8a");
    checkEqual(writtenAt(chip, Chip::trimRegisters[2]), 0x07cbU, "trim register 0xad");
    checkEqual(writtenAt(chip, Chip::trimRegisters[3]), 0x0b50U, "trim register 0xae");
    checkEqual(writtenAt(chip, Chip::trimRegisters[4]), 0x13d8U, "trim register 0xaf");

    // CSMA/CD by default: collision detection configured, PLCA untouched.
    checkEqual(writtenAt(chip, Chip::collisionDetectControl0),
               Chip::collisionDetectForCsma,
               "collision detection is configured for CSMA/CD");
    checkEqual(writeCount(chip, Chip::plcaControl0), 0, "PLCA is not enabled by default");
    checkEqual(writeCount(chip, Chip::plcaControl1), 0, "PLCA node settings are not written");

    // CONFIG0 twice - payload size first, SYNC last - and the enable after it.
    checkEqual(writeCount(chip, addressOf(StandardRegister::configuration0)),
               2,
               "CONFIG0 is written exactly twice");
    checkEqual(writtenAt(chip, addressOf(StandardRegister::configuration0)),
               0x9006U,
               "the last CONFIG0 write sets SYNC and zero-aligned receive");
    checkEqual(writtenAt(chip, Chip::networkControl),
               0x0000000cU,
               "NETWORK_CONTROL enables transmit and receive");

    // Ordering that actually matters: the chunk payload size and every
    // vendor-specific register must be settled before SYNC, and the MAC must
    // not start receiving until after it.
    auto const syncAt = positionOf(chip, [](Chip::ControlOperation const& operation) {
        return operation.write && operation.address == addressOf(StandardRegister::configuration0)
            && isSet(operation.value, Configuration0::syncBit);
    });
    check(positionOfWrite(chip, Chip::trimRegisters[4]) < syncAt,
          "the trim is applied before SYNC");
    check(positionOfWrite(chip, Chip::networkConfiguration) < syncAt,
          "the address filter is configured before SYNC");
    check(positionOfWrite(chip, Chip::collisionDetectControl0) < syncAt,
          "collision detection is configured before SYNC");
    check(positionOfWrite(chip, Chip::networkControl) > syncAt, "the MAC is enabled after SYNC");

    // And the whole thing is a bounded amount of bus traffic.
    check(chip.operations.size() > 50 && chip.operations.size() < 80,
          "bring-up is around seventy-five transactions");
}

void testBringupWithPlca() {
    SimulatedChip chip{};
    auto const    result = run(chip,
                               Chip::Options{
                                 .plca = Chip::PlcaConfiguration{.enable            = true,
                                                                 .nodeIdentifier    = 3,
                                                                 .nodeCount         = 8,
                                                                 .maximumBurstCount = 2,
                                                                 .burstTimer        = 0x80}
    });
    check(result.finished() && !result.failed(), "bring-up with PLCA succeeds");
    checkEqual(writtenAt(chip, Chip::collisionDetectControl0),
               Chip::collisionDetectForPlca,
               "collision detection is configured for PLCA");
    checkEqual(writtenAt(chip, Chip::plcaControl1),
               0x0803U,
               "PLCA_CTRL1 holds node count 8 and local id 3");
    checkEqual(writtenAt(chip, Chip::plcaBurstMode),
               0x0280U,
               "PLCA_BURST holds burst count 2 and timer 0x80");
    checkEqual(writtenAt(chip, Chip::plcaControl0), 0x8000U, "PLCA is enabled last");

    // PLCA must be set up before SYNC, like everything else.
    auto const syncAt = positionOf(chip, [](Chip::ControlOperation const& operation) {
        return operation.write && operation.address == addressOf(StandardRegister::configuration0)
            && isSet(operation.value, Configuration0::syncBit);
    });
    check(positionOfWrite(chip, Chip::plcaControl0) < syncAt, "PLCA is enabled before SYNC");
}

void testBringupFailures() {
    {
        SimulatedChip chip{};
        chip.physicalLayerIdentification = 0;
        auto const result                = run(chip, Chip::Options{});
        check(result.failed() && result.failure() == Chip::Failure::unsupportedHardware,
              "a wrong PHYID stops bring-up");
        checkEqual(static_cast<std::uint32_t>(chip.operations.size()),
                   1,
                   "and stops it immediately, before any write");
    }
    {
        SimulatedChip chip{};
        chip.deviceIdentification = 0;
        auto const result         = run(chip, Chip::Options{});
        check(result.failed() && result.failure() == Chip::Failure::unreadableRevision,
              "revision 0 stops bring-up");
        checkEqual(static_cast<std::uint32_t>(chip.operations.size()),
                   2,
                   "after the two identity reads");
    }
    {
        // The factory-check bit clear means the part did not pass its own test.
        SimulatedChip chip{};
        chip.indirect[0]  = 0;
        auto const result = run(chip, Chip::Options{});
        check(result.failed() && result.failure() == Chip::Failure::faultyChip,
              "a clear OTP check bit stops bring-up");
        checkEqual(writeCount(chip, addressOf(StandardRegister::configuration0)),
                   1,
                   "before SYNC is ever set");
    }
    {
        // offset1 below -5 would make the computed fields wrap.
        SimulatedChip chip{};
        chip.indirect[1]  = 0x19;   // -7
        auto const result = run(chip, Chip::Options{});
        check(result.failed() && result.failure() == Chip::Failure::faultyChip,
              "an out-of-range calibration offset stops bring-up");
        bool noTrimWrites = true;
        for(auto const& address : Chip::trimRegisters) {
            if(writeCount(chip, address) != 0) { noTrimWrites = false; }
        }
        check(noTrimWrites, "and no trim register is written with a wrapped value");
    }
    {
        // The chip accepted everything but never reported SYNC.
        SimulatedChip chip{};
        chip.synchronises = false;
        auto const result = run(chip, Chip::Options{});
        check(result.failed() && result.failure() == Chip::Failure::notSynchronised,
              "CONFIG0 reading back without SYNC stops bring-up");
        check(!result.finished(), "and bring-up does not claim to have finished");
    }
}

// Everything the trims are computed from is read in two rounds, and one bit that differs between them stops the bring-up
// before a trim register is written.
void testTrimsAreReadTwice() {
    SimulatedChip undisturbed{};
    run(undisturbed, Chip::Options{});
    std::vector<std::size_t> reads;
    for(std::size_t at = 0; at < undisturbed.operations.size(); ++at) {
        auto const& operation = undisturbed.operations[at];
        if(operation.write) { continue; }
        bool of = operation.address == Chip::indirectReadData;
        for(auto const& address : Chip::trimRegisters) { of = of || operation.address == address; }
        if(of) { reads.push_back(at); }
    }
    checkEqual(static_cast<std::uint32_t>(reads.size()),
               16,
               "three OTP values and five registers, twice");
    // One bit in use of each: the part's own check, an offset, an offset, then the five registers.
    std::array<std::uint32_t, 8> const inUse{0x40, 0x01, 0x01, 0x08, 0x80, 0x40, 0x40, 0x80};
    for(std::size_t i = 0; i < reads.size(); ++i) {
        SimulatedChip chip{};
        chip.disturbed    = reads[i];
        chip.turned       = inUse[i % inUse.size()];
        auto const result = run(chip, Chip::Options{});
        // The part's own check is judged as it is read: the first round's says so.
        check(result.failed()
                && result.failure()
                     == (i == 0 ? Chip::Failure::faultyChip : Chip::Failure::trimReadsDiffer),
              "one bit of a trim read turned over stops bring-up");
        bool noTrimWrites = true;
        for(auto const& address : Chip::trimRegisters) {
            if(writeCount(chip, address) != 0) { noTrimWrites = false; }
        }
        check(noTrimWrites, "and no trim register is written from it");
    }
    check(Chip::describe(Chip::Failure::trimReadsDiffer)
            != Chip::describe(Chip::Failure::faultyChip),
          "and is said as what it is");
}

void testBringupIsDeterministic() {
    // Two runs against identical chips must issue byte-identical traffic. A
    // state machine that depended on anything but its inputs would show here.
    SimulatedChip first{};
    SimulatedChip second{};
    run(first, Chip::Options{});
    run(second, Chip::Options{});
    bool identical = first.operations.size() == second.operations.size();
    for(std::size_t at = 0; identical && at < first.operations.size(); ++at) {
        identical = first.operations[at].write == second.operations[at].write
                 && first.operations[at].address == second.operations[at].address
                 && first.operations[at].value == second.operations[at].value;
    }
    check(identical, "two bring-ups against the same chip issue identical traffic");
}

}   // namespace

int main() {
    std::printf("TC6 protocol\n");
    testParity();
    testTransmitHeader();
    testControlHeader();
    testReceiveFooter();
    testConfiguration0();

    std::printf("LAN8650 bring-up\n");
    testSignExtension();
    testBringupSequence();
    testBringupWithPlca();
    testBringupFailures();
    testTrimsAreReadTwice();
    testBringupIsDeterministic();

    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

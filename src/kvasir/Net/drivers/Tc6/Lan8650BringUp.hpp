#pragma once
// LAN8650/1 bring-up, as a state machine with no I/O.
//
// Getting this part running takes about seventy-five control-register transactions in
// a fixed order, several of which are computed from values read out of the
// chip's own one-time-programmable memory. Written as continuation callbacks
// that would be as many functions; written as a blocking loop - which is what
// the vendor library does - it would not fit a driver that must never block.
//
// So it is neither. This class answers one question, over and over: "given
// everything you have been told so far, what is the next control transaction?"
// The driver performs it and hands back what the chip returned. That makes the
// whole sequence a pure function of the chip's answers, which means it can be
// - and is - tested on the host by feeding it canned register values, with no
// board attached and no SPI anywhere.
//
//     BringUp bringUp{options};
//     while(auto operation = bringUp.next()) {
//         bringUp.complete(perform(*operation));
//     }
//     if(bringUp.failed()) { ... }
//
// PROVENANCE. The order of these operations, the register values in
// `Lan8650::DefaultConfiguration`, and the whole trim computation below come
// from Microchip's reference driver (oa-tc6-lib, tc6-regs.c: DoInitialization,
// InitChip, HandlePlca). None of it is in the data sheet; the values, their
// order and the trim formulas are published in AN1760 (DS60001760), which
// test/net/Lan8650Model.hpp holds this sequence against. The arithmetic in
// `trimValue` reads factory calibration out of OTP and applies it to five
// analogue configuration registers, and a part that skips it is out of
// specification on the wire.
// It is transcribed here as data and arithmetic, deliberately keeping the
// vendor's own expressions so the two can be read side by side.

#include "kvasir/Net/drivers/Tc6/Lan8650Registers.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace Kvasir::Tc6::Lan8650 {

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

// 10BASE-T1S is a shared medium. PLCA (IEEE 802.3 Clause 148) replaces
// collisions with a token-like rotation of transmit opportunities; with it
// disabled the segment falls back to CSMA/CD, which works but degrades badly
// as nodes are added.
//
// Every node on a segment must agree on `nodeCount`, and every node must have
// a different `nodeIdentifier`. Identifier 0 is the coordinator: it sends the
// beacon that synchronises everybody else, and exactly one node may be it.
struct PlcaConfiguration {
    bool         enable{false};
    std::uint8_t nodeIdentifier{0};
    std::uint8_t nodeCount{8};
    // Extra frames this node may send in one transmit opportunity, and how
    // long it may hold the medium to do so. Zero burst count is plain PLCA.
    std::uint8_t maximumBurstCount{0};
    std::uint8_t burstTimer{0x80};
};

struct Options {
    // The address the MAC answers to, and the source of its CSMA/CD backoff
    // timing - see the note in `macOperation`.
    std::array<std::byte, 6> mac{};
    PlcaConfiguration        plca{};
    // Cut-through forwards a frame before it has fully arrived, trading the
    // MAC's ability to drop a corrupt frame for latency. Off by default, which
    // is the chip's own default and means store-and-forward.
    bool transmitCutThrough{false};
    bool receiveCutThrough{false};
    // Chunk payload is 2^this bytes. The driver sizes its buffers from the
    // same number, so this is not independently adjustable here.
    std::uint8_t blockPayloadSizeShift{6};
};

// ---------------------------------------------------------------------------
// What the driver is asked to do
// ---------------------------------------------------------------------------

struct ControlOperation {
    bool            write{};
    RegisterAddress address{};
    std::uint32_t   value{};   // meaningful for writes only
};

enum class Failure : std::uint8_t {
    none,
    unsupportedHardware,   // PHYID is not a LAN8650/1
    unreadableRevision,    // DEVID came back as revision 0
    faultyChip,            // the OTP trim probe says this part is not usable
    trimReadsDiffer,       // OTP or a trim register read differently the second time
    notSynchronised,       // CONFIG0 read back without SYNC set
};

[[nodiscard]] constexpr std::string_view describe(Failure failure) {
    switch(failure) {
    case Failure::none:                return "no failure";
    case Failure::unsupportedHardware: return "not a LAN8650/1 (PHYID mismatch)";
    case Failure::unreadableRevision:  return "device revision reads 0";
    case Failure::faultyChip:          return "OTP trim probe reports a faulty part";
    case Failure::trimReadsDiffer:     return "the trim values read differently twice";
    case Failure::notSynchronised:     return "CONFIG0 did not take SYNC";
    }
    return "unknown failure";
}

// ---------------------------------------------------------------------------
// The trim procedure's own tables
//
// These sit here rather than in the register map because they are only
// meaningful as part of the procedure below - `IndirectProbes` are indices
// into an OTP window, not register addresses at all - and splitting an
// undocumented sequence across two files helps nobody read it.
// ---------------------------------------------------------------------------

struct IndirectProbe {
    std::uint16_t index;
    std::uint32_t mask;
};

inline constexpr std::array indirectProbes{
  // Non-zero means the part passed its own factory check. Zero means it did
  // not, and the vendor driver refuses to bring such a chip up.
  IndirectProbe{0x5, 0x40},
  // Two signed 5-bit calibration offsets.
  IndirectProbe{0x4, 0x1f},
  IndirectProbe{0x8, 0x1f},
};

// The five analogue configuration registers that are read, combined with the
// offsets above, and written back.
inline constexpr std::array trimRegisters{
  RegisterAddress{MemoryMap::phyVendorSpecific, 0x0084},
  RegisterAddress{MemoryMap::phyVendorSpecific, 0x008a},
  RegisterAddress{MemoryMap::phyVendorSpecific, 0x00ad},
  RegisterAddress{MemoryMap::phyVendorSpecific, 0x00ae},
  RegisterAddress{MemoryMap::phyVendorSpecific, 0x00af},
};

// What is kept of each of the five as it was read (`trimPreserved`).
inline constexpr std::array<std::uint32_t, trimRegisters.size()> trimKeep{0x000f,
                                                                          0x03ff,
                                                                          0xc0c0,
                                                                          0xc0c0,
                                                                          0xc0c0};

// The offsets are five-bit two's-complement values.
[[nodiscard]] constexpr int signExtend5bit(std::uint32_t value) {
    int const field = static_cast<int>(value & 0x1fU);
    return (value & 0x10U) != 0 ? field - 0x20 : field;
}

// What of a trim register's read value goes back into it: `keep` is the mask of
// bits preserved.
//
// The vendor truncates every read value to eight bits before masking, which is
// why `keep` masks of 0xC0C0 only ever preserve bits 7:6. That looks like an
// oversight in their code, and it is reproduced exactly: this arithmetic is
// validated on silicon and nothing else is.
[[nodiscard]] constexpr std::uint32_t trimPreserved(std::uint32_t read,
                                                    std::uint32_t keep) {
    return (read & 0xffU) & keep;
}

// One trim register's new value: the preserved bits, and two fields that are
// each a constant plus one of the calibration offsets, placed at `firstShift`
// and `secondShift`.
[[nodiscard]] constexpr std::uint32_t trimValue(std::uint32_t read,
                                                std::uint32_t keep,
                                                int           first,
                                                unsigned      firstShift,
                                                int           second,
                                                unsigned      secondShift) {
    auto const field = [](int value, unsigned shift) {
        return (static_cast<std::uint32_t>(value) & 0xffffU) << shift;
    };
    return (trimPreserved(read, keep) | field(first, firstShift) | field(second, secondShift))
         & 0xffffU;
}

// ---------------------------------------------------------------------------
// The state machine
// ---------------------------------------------------------------------------

class BringUp {
public:
    constexpr explicit BringUp(Options options) : options_{options} {}

    // The next control transaction, or nothing when there is none - either
    // because bring-up finished or because it failed.
    [[nodiscard]] constexpr std::optional<ControlOperation> next() const {
        if(failure_ != Failure::none) { return std::nullopt; }
        switch(stage_) {
        case Stage::identity: return read(addressOf(StandardRegister::physicalLayerIdentification));
        case Stage::revision: return read(deviceIdentification);
        case Stage::blockSize: return write(configuration0Address(), configuration0(false));
        case Stage::defaults:
            return write(defaultConfiguration[index_].address, defaultConfiguration[index_].value);
        case Stage::macAddress: return macOperation();
        case Stage::networkConfig:
            return write(networkConfiguration,
                         NetworkConfigurationBits::reservedDefault
                           | NetworkConfigurationBits::copyAllFrames
                           | NetworkConfigurationBits::removeFcs);
        case Stage::trimProbe:   return trimProbeOperation();
        case Stage::trimRead:    return read(trimRegisters[index_]);
        case Stage::trimWrite:   return trimWriteOperation();
        case Stage::plca:        return plcaOperation();
        case Stage::synchronise: return write(configuration0Address(), configuration0(true));
        case Stage::enable:
            return write(networkControl,
                         NetworkControlBits::enableTransmit | NetworkControlBits::enableReceive);
        case Stage::verify: return read(configuration0Address());
        case Stage::done:   return std::nullopt;
        }
        return std::nullopt;
    }

    // What the chip returned for the operation `next()` just handed out. For a
    // write that is the echoed word, which the driver has compared.
    constexpr void complete(std::uint32_t value) {
        if(failure_ != Failure::none || stage_ == Stage::done) { return; }
        switch(stage_) {
        case Stage::identity:
            if(ouiOf(value) != expectedOui || modelOf(value) != expectedModel) {
                failure_ = Failure::unsupportedHardware;
                return;
            }
            enter(Stage::revision);
            return;

        case Stage::revision:
            revision_ = revisionOf(value);
            if(revision_ == 0) {
                failure_ = Failure::unreadableRevision;
                return;
            }
            enter(Stage::blockSize);
            return;

        case Stage::blockSize: enter(Stage::defaults); return;

        case Stage::defaults: step(defaultConfiguration.size(), Stage::macAddress); return;

        case Stage::macAddress: step(macOperations, Stage::networkConfig); return;

        case Stage::networkConfig: enter(Stage::trimProbe); return;

        case Stage::trimProbe: completeTrimProbe(value); return;

        case Stage::trimRead:
            if(!sameTwice(trimRead_[index_], trimPreserved(value, trimKeep[index_]))) { return; }
            // Behind the last register of the first round everything is read again, from the OTP on.
            step(trimRegisters.size(), confirming_ ? Stage::trimWrite : Stage::trimProbe);
            if(stage_ == Stage::trimProbe) { confirming_ = true; }
            return;

        case Stage::trimWrite: step(trimRegisters.size(), Stage::plca); return;

        case Stage::plca: step(plcaOperationCount(), Stage::synchronise); return;

        case Stage::synchronise: enter(Stage::enable); return;

        case Stage::enable: enter(Stage::verify); return;

        case Stage::verify:
            if(!isSet(value, Configuration0::syncBit)) {
                failure_ = Failure::notSynchronised;
                return;
            }
            enter(Stage::done);
            return;

        case Stage::done: return;
        }
    }

    [[nodiscard]] constexpr bool finished() const { return stage_ == Stage::done; }

    [[nodiscard]] constexpr bool failed() const { return failure_ != Failure::none; }

    [[nodiscard]] constexpr Failure failure() const { return failure_; }

    // Only meaningful once the identity stages have passed.
    [[nodiscard]] constexpr std::uint8_t revision() const { return revision_; }

    // How far along the sequence is, for progress logging. Not a percentage of
    // anything - just a monotonically rising number.
    [[nodiscard]] constexpr std::size_t operationsIssued() const { return issued_; }

private:
    enum class Stage : std::uint8_t {
        identity,
        revision,
        blockSize,
        defaults,
        macAddress,
        networkConfig,
        trimProbe,
        trimRead,
        trimWrite,
        plca,
        synchronise,
        enable,
        verify,
        done,
    };

    static constexpr std::size_t macOperations         = 3;
    static constexpr std::size_t operationsPerIndirect = 3;

    [[nodiscard]] static constexpr RegisterAddress configuration0Address() {
        return addressOf(StandardRegister::configuration0);
    }

    [[nodiscard]] static constexpr ControlOperation read(RegisterAddress address) {
        return ControlOperation{.write = false, .address = address, .value = 0};
    }

    [[nodiscard]] static constexpr ControlOperation write(RegisterAddress address,
                                                          std::uint32_t   value) {
        return ControlOperation{.write = true, .address = address, .value = value};
    }

    constexpr void enter(Stage stage) {
        stage_ = stage;
        index_ = 0;
        ++issued_;
    }

    // Advance within a stage of `count` operations, moving on when it is done.
    constexpr void step(std::size_t count,
                        Stage       nextStage) {
        ++issued_;
        ++index_;
        if(index_ >= count) {
            stage_ = nextStage;
            index_ = 0;
        }
    }

    // CONFIG0. Written twice: once before anything else so the chunk payload
    // size is settled, and once at the end to set SYNC.
    //
    // Zero-aligned receive is requested in the same write as SYNC, which is
    // what the vendor driver does. It is worth having: it makes every received
    // frame start at word 0 of a chunk payload, so the receive path never has
    // to deal with a start-word offset.
    //
    // PROTE is deliberately NOT set. The vendor enables protected control
    // transactions, in which every word is followed by its ones' complement;
    // this driver's control path sends plain words, and the two must agree.
    // Protection buys error detection on the register bus, not on frame data,
    // and it is the register bus that is exercised once at start-up. What it
    // would guard there and the echo of a transaction does not - the value of
    // a read - is read twice where it matters (`sameTwice`).
    [[nodiscard]] constexpr std::uint32_t configuration0(bool synchronised) const {
        return Configuration0{.synchronised     = synchronised,
                              .receiveAlignment = synchronised ? ReceiveFrameAlignment::zeroAligned
                                                               : ReceiveFrameAlignment::anyWord,
                              .creditThreshold  = TransmitCreditThreshold::oneBlock,
                              .transmitCutThrough    = synchronised && options_.transmitCutThrough,
                              .receiveCutThrough     = synchronised && options_.receiveCutThrough,
                              .frameTimestamps       = false,
                              .protection            = false,
                              .blockPayloadSizeShift = options_.blockPayloadSizeShift}
          .word();
    }

    [[nodiscard]] constexpr std::uint32_t octet(std::size_t at) const {
        return static_cast<std::uint32_t>(options_.mac[at]);
    }

    [[nodiscard]] constexpr ControlOperation macOperation() const {
        switch(index_) {
        case 0:
            // Specific Address 2 is the address this MAC answers to.
            return write(specificAddress2Bottom,
                         (octet(3) << 24) | (octet(2) << 16) | (octet(1) << 8) | octet(0));
        case 1: return write(specificAddress2Top, (octet(5) << 8) | octet(4));
        default:
            // Specific Address 1 gets the TOP four octets, and only its bottom
            // half is written. This is not an address match - the data sheet
            // requires this register to differ between nodes because the
            // CSMA/CD backoff timing is derived from it, and two nodes sharing
            // it collide and retry in lockstep. The vendor driver does exactly
            // this and leaves the top half alone.
            return write(specificAddress1Bottom,
                         (octet(5) << 24) | (octet(4) << 16) | (octet(3) << 8) | octet(2));
        }
    }

    // One indirect OTP read is three transactions: select the index, issue the
    // read command, collect the result.
    [[nodiscard]] constexpr ControlOperation trimProbeOperation() const {
        auto const probe = indirectProbes[index_ / operationsPerIndirect];
        switch(index_ % operationsPerIndirect) {
        case 0:  return write(indirectAddress, probe.index & 0x000fU);
        case 1:  return write(indirectControl, indirectReadCommand);
        default: return read(indirectReadData);
        }
    }

    // The value of a read comes back without a second copy: the echo of a transaction covers its header, and of a
    // write its data, but with PROTE off (data sheet 5.3) nothing shows a bit of a read's value turned over on the bus.
    // What a bring-up makes of the factory's trims holds until the chip's next reset, so one such bit left the
    // transceiver trimmed wrong for as long. Everything the five writes are computed from is therefore read in two
    // rounds, each issuing the OTP's index and read command again, and a difference is a bring-up that failed: the
    // chip is reset and all of it starts over. Only the bits that are used are compared - nothing is published about
    // the others, and one that moves by itself would keep a good part from ever coming up.
    [[nodiscard]] constexpr bool sameTwice(std::uint32_t& first,
                                           std::uint32_t  value) {
        if(!confirming_) {
            first = value;
        } else if(first != value) {
            failure_ = Failure::trimReadsDiffer;
        }
        return failure_ == Failure::none;
    }

    constexpr void completeTrimProbe(std::uint32_t value) {
        auto const probeIndex = index_ / operationsPerIndirect;
        if(index_ % operationsPerIndirect == operationsPerIndirect - 1) {
            if(!sameTwice(indirect_[probeIndex], value & indirectProbes[probeIndex].mask)) {
                return;
            }
            if(probeIndex == 0 && indirect_[0] == 0) {
                failure_ = Failure::faultyChip;
                return;
            }
            if(probeIndex == 1 && signExtend5bit(indirect_[1]) < -5) {
                // Out of the range the vendor driver accepts. Below this the
                // computed field values would go negative and wrap.
                failure_ = Failure::faultyChip;
                return;
            }
        }
        step(indirectProbes.size() * operationsPerIndirect, Stage::trimRead);
    }

    [[nodiscard]] constexpr ControlOperation trimWriteOperation() const {
        int const first  = signExtend5bit(indirect_[1]);
        int const second = signExtend5bit(indirect_[2]);
        switch(index_) {
        case 0:
            return write(trimRegisters[0],
                         trimValue(trimRead_[0], trimKeep[0], 9 + first, 10, 14 + first, 4));
        case 1:
            return write(trimRegisters[1],
                         trimValue(trimRead_[1], trimKeep[1], 40 + second, 10, 0, 0));
        case 2:
            return write(trimRegisters[2],
                         trimValue(trimRead_[2], trimKeep[2], 5 + first, 8, 9 + first, 0));
        case 3:
            return write(trimRegisters[3],
                         trimValue(trimRead_[3], trimKeep[3], 9 + first, 8, 14 + first, 0));
        default:
            return write(trimRegisters[4],
                         trimValue(trimRead_[4], trimKeep[4], 17 + first, 8, 22 + first, 0));
        }
    }

    [[nodiscard]] constexpr std::size_t plcaOperationCount() const {
        return options_.plca.enable ? 4U : 1U;
    }

    [[nodiscard]] constexpr ControlOperation plcaOperation() const {
        switch(index_) {
        case 0:
            return write(collisionDetectControl0,
                         options_.plca.enable ? collisionDetectForPlca : collisionDetectForCsma);
        case 1:
            return write(plcaControl1,
                         plcaControl1Value(options_.plca.nodeIdentifier, options_.plca.nodeCount));
        case 2:
            return write(plcaBurstMode,
                         plcaBurst(options_.plca.maximumBurstCount, options_.plca.burstTimer));
        default: return write(plcaControl0, PlcaControl0Bits::enable);
        }
    }

    Options      options_;
    Stage        stage_{Stage::identity};
    std::size_t  index_{0};
    std::size_t  issued_{0};
    Failure      failure_{Failure::none};
    std::uint8_t revision_{0};
    bool         confirming_{false};   // the second round of the trim reads

    std::array<std::uint32_t, indirectProbes.size()> indirect_{};
    std::array<std::uint32_t, trimRegisters.size()>  trimRead_{};
};

}   // namespace Kvasir::Tc6::Lan8650

#pragma once
// OPEN Alliance 10BASE-T1x MAC-PHY Serial Interface (TC6) - the wire protocol.
//
// This file is the SPI protocol and nothing else: the three 32-bit words that
// travel on this bus (transmit data header, control command header, receive
// data footer), the register addressing, and the standard MMS0 register map.
// It touches no hardware, allocates nothing and is entirely constexpr, so the
// whole of it can be - and is - tested on the host with no board attached.
//
// What it deliberately does NOT contain is anything about a particular part.
// TC6 says how to move bytes; it says nothing about how to make a given
// MAC-PHY work, and every one of them needs a vendor bring-up sequence that
// the spec does not describe. That lives beside this file, per chip
// (Lan8650Registers.hpp / Lan8650BringUp.hpp), and the driver in Tc6Raw.hpp
// takes it as a policy.
//
// Two transaction types share the bus, distinguished by the DNC bit of the
// first MOSI word:
//
//   Data (DNC=1)    - a full-duplex chunk. MOSI is [4-byte header][payload],
//                     MISO is [payload][4-byte footer]. Both directions move
//                     in the same exchange, always, even when one of them has
//                     nothing to say.
//   Control (DNC=0) - register read/write. The chip echoes one word late, so
//                     a read is [header][zeros] out and [ignored][value] back.
//
// Naming: DNC, DV, SV, SWO, EV, EBO, NORX, RBA, TXC, EXST, HDRB, SYNC, MMS and
// the register mnemonics are the spec's and the datasheet's own vocabulary and
// keep their spelling in the bit-level types, where a reader has the document
// open beside the code. Everything above this layer spells them out.
//
// Reference: OPEN Alliance 10BASE-T1x MAC-PHY Serial Interface, and the
// LAN8650/1 data sheet DS60001734F sections 5.2 (data blocks) and 5.3
// (control transactions), whose tables gave every bit position below.

#include <bit>
#include <cstddef>
#include <cstdint>

namespace Kvasir::Tc6 {

// ---------------------------------------------------------------------------
// Register addressing
// ---------------------------------------------------------------------------

// TC6 splits the register space into sixteen memory-map selectors. MMS0 is the
// only one the spec defines; everything else is the chip's own, and the names
// here are the LAN8650's. A driver only ever names MMS0 itself - the rest
// arrive from the chip policy.
enum class MemoryMap : std::uint8_t {
    standard          = 0,    // OPEN Alliance standard registers
    mac               = 1,    // MAC registers
    phyPcs            = 2,    // PHY PCS registers
    phyPmaPmd         = 3,    // PHY PMA/PMD registers
    phyVendorSpecific = 4,    // PHY vendor-specific registers
    miscellaneous     = 10,   // miscellaneous registers
};

// One register anywhere in the chip. The vendor library spells these as a
// single 32-bit number with the selector in bits 19:16 (0x000400AD); this
// keeps the two apart, because they are two different things and mixing them
// up silently addresses the wrong map.
struct RegisterAddress {
    MemoryMap     map{MemoryMap::standard};
    std::uint16_t offset{};

    [[nodiscard]] friend constexpr bool operator==(RegisterAddress,
                                                   RegisterAddress) = default;
};

// The standard map (MMS0). Every TC6 part has these at these addresses.
enum class StandardRegister : std::uint16_t {
    identificationVersion       = 0x0000,   // IDVER
    physicalLayerIdentification = 0x0001,   // PHYID - OUI and model
    standardCapabilities        = 0x0002,   // STDCAP
    resetControl                = 0x0003,   // RESET
    configuration0              = 0x0004,   // CONFIG0
    status0                     = 0x0008,   // STATUS0
    status1                     = 0x0009,   // STATUS1
    bufferStatus                = 0x000b,   // BUFSTS
    interruptMask0              = 0x000c,   // IMASK0
    interruptMask1              = 0x000d,   // IMASK1
};

[[nodiscard]] constexpr RegisterAddress addressOf(StandardRegister reg) {
    return RegisterAddress{MemoryMap::standard, static_cast<std::uint16_t>(reg)};
}

// ---------------------------------------------------------------------------
// Bit-field helpers shared by the three 32-bit words on this bus
// ---------------------------------------------------------------------------

[[nodiscard]] constexpr bool bitAt(std::uint32_t word,
                                   unsigned      index) {
    return ((word >> index) & 1U) != 0;
}

[[nodiscard]] constexpr std::uint8_t fieldAt(std::uint32_t word,
                                             unsigned      index,
                                             std::uint32_t mask) {
    return static_cast<std::uint8_t>((word >> index) & mask);
}

[[nodiscard]] constexpr std::uint32_t place(std::uint32_t value,
                                            unsigned      index,
                                            std::uint32_t mask) {
    return (value & mask) << index;
}

[[nodiscard]] constexpr std::uint32_t placeFlag(bool     flag,
                                                unsigned index) {
    return flag ? (1U << index) : 0U;
}

[[nodiscard]] constexpr bool isSet(std::uint32_t word,
                                   std::uint32_t bits) {
    return (word & bits) != 0;
}

// ---------------------------------------------------------------------------
// Parity
//
// Every header and footer on this bus carries odd parity over bits 31:1, with
// the parity bit itself in bit 0. "Odd" means the whole 32-bit word has an odd
// number of set bits once bit 0 is filled in, which makes both directions the
// same one-line test.
// ---------------------------------------------------------------------------

[[nodiscard]] constexpr bool hasOddParity(std::uint32_t word) {
    return (std::popcount(word) % 2) == 1;
}

// Fill in bit 0 so the word carries odd parity. The caller builds bits 31:1
// and leaves bit 0 clear.
[[nodiscard]] constexpr std::uint32_t withOddParity(std::uint32_t word) {
    return hasOddParity(word) ? word : (word | 1U);
}

// ---------------------------------------------------------------------------
// Transmit data header (MOSI, first word of every data chunk)
// ---------------------------------------------------------------------------
struct TransmitHeader {
    bool         dataValid{};         // DV   - the payload carries frame bytes
    bool         startValid{};        // SV   - a frame begins in this chunk
    std::uint8_t startWordOffset{};   // SWO  - which 32-bit word it begins at
    bool         endValid{};          // EV   - a frame ends in this chunk
    std::uint8_t endByteOffset{};     // EBO  - its last valid byte
    bool         noReceive{};         // NORX - we will ignore what comes back

    // An empty chunk: nothing to send, but the exchange still pulls whatever
    // the chip has queued on the receive side. On a full-duplex bus that is
    // how receiving is done - there is no "read" transaction.
    [[nodiscard]] static constexpr TransmitHeader idle() { return TransmitHeader{}; }

    [[nodiscard]] constexpr std::uint32_t word() const {
        std::uint32_t const header = placeFlag(true, 31)   // DNC = 1: data, not control
                                   | placeFlag(noReceive, 29) | placeFlag(dataValid, 21)
                                   | placeFlag(startValid, 20) | place(startWordOffset, 16, 0xfU)
                                   | placeFlag(endValid, 14) | place(endByteOffset, 8, 0x3fU);
        return withOddParity(header);
    }
};

// ---------------------------------------------------------------------------
// Control command header (MOSI, DNC = 0)
// ---------------------------------------------------------------------------
struct ControlHeader {
    bool            write{};
    RegisterAddress address{};
    // The spec transfers LEN+1 consecutive registers. This driver only ever
    // does one at a time, so the field is named for what it holds rather than
    // for the count it encodes.
    std::uint8_t registersMinusOne{};

    static constexpr std::uint32_t writeBit = 1U << 29;   // WNR

    [[nodiscard]] constexpr std::uint32_t word() const {
        std::uint32_t const header = (write ? writeBit : 0U)   // DNC = 0 (bit 31 clear): control
                                   | place(static_cast<std::uint32_t>(address.map), 24, 0xfU)
                                   | place(address.offset, 8, 0xffffU)
                                   | place(registersMinusOne, 1, 0x7fU);
        return withOddParity(header);
    }
};

// ---------------------------------------------------------------------------
// Receive data footer (MISO, last word of every data chunk)
// ---------------------------------------------------------------------------
struct ReceiveFooter {
    bool         extendedStatus{};           // EXST - something is pending in STATUS0/1
    bool         headerBad{};                // HDRB - the chip rejected our header's parity
    bool         synchronised{};             // SYNC - our configuration is still in effect
    std::uint8_t receiveBlocksAvailable{};   // RBA - further chunks waiting to be read
    bool         dataValid{};                // DV
    bool         startValid{};               // SV
    std::uint8_t startWordOffset{};          // SWO
    bool         frameDropped{};             // FD  - the MAC says discard this frame
    bool         endValid{};                 // EV
    std::uint8_t endByteOffset{};            // EBO
    bool         timestampAdded{};           // RTSA - an ingress timestamp precedes the frame
    std::uint8_t transmitCredits{};          // TXC  - chunks we may send without overflowing

    [[nodiscard]] static constexpr ReceiveFooter parse(std::uint32_t word) {
        return ReceiveFooter{.extendedStatus         = bitAt(word, 31),
                             .headerBad              = bitAt(word, 30),
                             .synchronised           = bitAt(word, 29),
                             .receiveBlocksAvailable = fieldAt(word, 24, 0x1fU),
                             .dataValid              = bitAt(word, 21),
                             .startValid             = bitAt(word, 20),
                             .startWordOffset        = fieldAt(word, 16, 0x0fU),
                             .frameDropped           = bitAt(word, 15),
                             .endValid               = bitAt(word, 14),
                             .endByteOffset          = fieldAt(word, 8, 0x3fU),
                             .timestampAdded         = bitAt(word, 7),
                             .transmitCredits        = fieldAt(word, 1, 0x1fU)};
    }

    // Where this chunk's frame bytes sit inside the payload. SWO only means
    // anything on the chunk that starts a frame; on a continuation the bytes
    // begin at zero.
    [[nodiscard]] constexpr std::size_t payloadBegin() const {
        return startValid ? static_cast<std::size_t>(startWordOffset) * 4 : 0;
    }

    [[nodiscard]] constexpr std::size_t payloadEnd(std::size_t payloadBytes) const {
        return endValid ? static_cast<std::size_t>(endByteOffset) + 1 : payloadBytes;
    }
};

// ---------------------------------------------------------------------------
// CONFIG0 (MMS0 0x0004)
//
// Spelled out as a structure rather than written as a magic constant. The
// vendor library writes 0x9026 here and the reader is left to decode it; this
// says what it means, and the fields that must be settled BEFORE SYNC is set
// (payload size, alignment, cut-through) are visibly the same object as SYNC.
// ---------------------------------------------------------------------------

// RFA, bits 13:12. Zero-aligned is worth taking: it makes every received
// frame start at word 0 of a payload, which removes start-word-offset
// handling from the receive path entirely.
enum class ReceiveFrameAlignment : std::uint8_t {
    anyWord           = 0,
    zeroAligned       = 1,   // ZARFE
    chipSelectAligned = 2,   // CSARFE - one frame per CS assertion
};

// TXCTHRESH, bits 11:10: how much free buffer the chip guarantees before it
// raises its interrupt line.
enum class TransmitCreditThreshold : std::uint8_t {
    oneBlock      = 0,
    fourBlocks    = 1,
    eightBlocks   = 2,
    sixteenBlocks = 3,
};

struct Configuration0 {
    bool                    synchronised{};   // SYNC - set last, and only a reset clears it
    ReceiveFrameAlignment   receiveAlignment{ReceiveFrameAlignment::anyWord};
    TransmitCreditThreshold creditThreshold{TransmitCreditThreshold::oneBlock};
    bool                    transmitCutThrough{};   // TXCTE
    bool                    receiveCutThrough{};    // RXCTE
    bool                    frameTimestamps{};      // FTSE
    bool                    protection{};           // PROTE - see the note in Tc6Raw.hpp
    // BPS, bits 2:0: the chunk payload is 2^this bytes. 6 -> 64 B, the default
    // and the only size this driver builds buffers for.
    std::uint8_t blockPayloadSizeShift{6};

    [[nodiscard]] constexpr std::uint32_t word() const {
        return placeFlag(synchronised, 15)
             | place(static_cast<std::uint32_t>(receiveAlignment), 12, 0x3U)
             | place(static_cast<std::uint32_t>(creditThreshold), 10, 0x3U)
             | placeFlag(transmitCutThrough, 9) | placeFlag(receiveCutThrough, 8)
             | placeFlag(frameTimestamps, 7) | placeFlag(protection, 5)
             | place(blockPayloadSizeShift, 0, 0x7U);
    }

    static constexpr std::uint32_t syncBit = 1U << 15;
};

// ---------------------------------------------------------------------------
// RESET (MMS0 0x0003) and STATUS0 (MMS0 0x0008)
// ---------------------------------------------------------------------------

struct ResetControlBits {
    static constexpr std::uint32_t softwareReset = 1U << 0;   // SWRESET
};

// Every one of these is write-1-to-clear. EXST in a data footer means at least
// one of them is set and unmasked.
struct Status0Bits {
    static constexpr std::uint32_t controlDataProtectionError = 1U << 12;   // CPDE
    static constexpr std::uint32_t transmitFcsError           = 1U << 11;   // TXFCSE
    static constexpr std::uint32_t phyInterrupt               = 1U << 7;    // PHYINT
    static constexpr std::uint32_t resetComplete              = 1U << 6;    // RESETC
    static constexpr std::uint32_t headerError                = 1U << 5;    // HDRE
    static constexpr std::uint32_t lossOfFraming              = 1U << 4;    // LOFE
    static constexpr std::uint32_t receiveBufferOverflow      = 1U << 3;    // RXBOE
    static constexpr std::uint32_t transmitBufferUnderflow    = 1U << 2;    // TXBUE
    static constexpr std::uint32_t transmitBufferOverflow     = 1U << 1;    // TXBOE
    static constexpr std::uint32_t transmitProtocolError      = 1U << 0;    // TXPE

    // Everything write-1-to-clear in this register, for the acknowledge after
    // an EXST. Writing back the bits that were read is what clears them.
    static constexpr std::uint32_t allWriteOneToClear
      = controlDataProtectionError | transmitFcsError | resetComplete | headerError | lossOfFraming
      | receiveBufferOverflow | transmitBufferUnderflow | transmitBufferOverflow
      | transmitProtocolError;

    // The subset that says the data path itself broke rather than that
    // something merely happened. These are what a health counter watches.
    static constexpr std::uint32_t dataPathErrors = lossOfFraming | receiveBufferOverflow
                                                  | transmitBufferUnderflow | transmitBufferOverflow
                                                  | transmitProtocolError;
};

}   // namespace Kvasir::Tc6

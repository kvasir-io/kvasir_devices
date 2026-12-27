#pragma once
// WCH CH390H / CH390D (10/100 Ethernet MAC + PHY behind SPI) - the register map, the SPI opcodes and the layout of
// the chip's packet memory.
//
// Sources, and which is which matters:
//
//   * Addresses, bit positions, reset behaviour and the memory layout come from the CH390 datasheet, CH390DS1 V1.8,
//     and are cited per item ("DS 5.2" = its section 5.2). The H and D parts are the SPI ones; where the datasheet
//     gives two addresses for a register (70h-7Fh on H/D, F0h-FFh on the parallel L/F) the H/D one is here.
//   * A few things the datasheet does not say are in the manufacturer's own reference driver and marked "vendor
//     driver" where they appear: which receive status bits make a record unusable, and that a pointer reset is
//     followed by a write of the read address's high byte.
//
// Nothing here is vendored code: these are constants and this is our own C++.

#include <cstddef>
#include <cstdint>
#include <utility>

namespace Kvasir::Ch390 {

// ---------------------------------------------------------------------------
// Registers (DS Table 5-1)
// ---------------------------------------------------------------------------
enum class Register : std::uint8_t {
    networkControl          = 0x00,   // NCR,    DS 5.1
    networkStatus           = 0x01,   // NSR,    DS 5.2
    transmitControl         = 0x02,   // TCR,    DS 5.3
    transmitStatusA         = 0x03,   // TSRA,   DS 5.4
    transmitStatusB         = 0x04,   // TSRB,   DS 5.5
    receiveControl          = 0x05,   // RCR,    DS 5.6
    receiveStatus           = 0x06,   // RSR,    DS 5.7
    receiveOverflowCounter  = 0x07,   // ROCR,   DS 5.8
    backPressureThreshold   = 0x08,   // BPTR,   DS 5.9
    flowControlThreshold    = 0x09,   // FCTR,   DS 5.10
    flowControl             = 0x0A,   // FCR,    DS 5.11
    phyControl              = 0x0B,   // EPCR,   DS 5.12
    phyAddress              = 0x0C,   // EPAR,   DS 5.13
    phyDataLow              = 0x0D,   // EPDRL,  DS 5.14
    phyDataHigh             = 0x0E,   // EPDRH,  DS 5.14
    wakeUpControl           = 0x0F,   // WCR,    DS 5.15
    physicalAddress         = 0x10,   // PAR0..5 at 10h..15h, DS 5.16
    multicastHash           = 0x16,   // MAR0..7 at 16h..1Dh, DS 5.17
    generalPurposeControl   = 0x1E,   // GPCR,   DS 5.18
    generalPurpose          = 0x1F,   // GPR,    DS 5.19
    transmitReadPointerLow  = 0x22,   // TRPAL,  DS 5.20
    transmitReadPointerHigh = 0x23,   // TRPAH
    receiveWritePointerLow  = 0x24,   // RWPAL,  DS 5.21
    receiveWritePointerHigh = 0x25,   // RWPAH
    vendorIdLow             = 0x28,   // VIDL,   DS 5.22
    vendorIdHigh            = 0x29,   // VIDH
    productIdLow            = 0x2A,   // PIDL,   DS 5.23
    productIdHigh           = 0x2B,   // PIDH
    chipRevision            = 0x2C,   // CHIPR,  DS 5.24
    transmitControl2        = 0x2D,   // TCR2,   DS 5.25
    autoTransmitControl     = 0x30,   // ATCR,   DS 5.27
    transmitChecksumControl = 0x31,   // TCSCR,  DS 5.28
    receiveChecksumControl  = 0x32,   // RCSCSR, DS 5.29
    spiBusControl           = 0x38,   // SBCR,   DS 5.32
    interruptPinControl     = 0x39,   // INTCR,  DS 5.33
    spiAlignErrorCounter    = 0x4A,   // ALNCR,  DS 5.34
    receiveLengthControl    = 0x52,   // RLENCR, DS 5.37
    broadcastControl        = 0x53,   // BCASTCR, DS 5.38
    memoryPointerControl    = 0x55,   // MPTRCR, DS 5.40
    memoryPeek              = 0x70,   // MRCMDX: read without moving the read address, DS 5.42
    memoryRead              = 0x72,   // MRCMD:  read, the read address counts up, DS 5.44
    memoryReadAddressLow    = 0x74,   // MRRL,   DS 5.45
    memoryReadAddressHigh   = 0x75,   // MRRH
    memoryWrite             = 0x78,   // MWCMD:  write, the write address counts up, DS 5.47
    memoryWriteAddressLow   = 0x7A,   // MWRL,   DS 5.48
    memoryWriteAddressHigh  = 0x7B,   // MWRH
    transmitLengthLow       = 0x7C,   // TXPLL,  DS 5.49
    transmitLengthHigh      = 0x7D,   // TXPLH
    interruptStatus         = 0x7E,   // ISR,    DS 5.50
    interruptMask           = 0x7F,   // IMR,    DS 5.51
};

// ---------------------------------------------------------------------------
// SPI command byte (DS 8.1): bit 7 is the opcode (1 = write), bits 6:0 the register. The byte goes out first on
// MOSI; a register access has one data byte behind it, a memory access (72h / 78h) as many as the frame clocks.
// ---------------------------------------------------------------------------
[[nodiscard]] constexpr std::byte readCommand(Register r) {
    return static_cast<std::byte>(std::to_underlying(r) & 0x7FU);
}

[[nodiscard]] constexpr std::byte writeCommand(Register r) {
    return static_cast<std::byte>(std::to_underlying(r) | 0x80U);
}

/// PAR0..5 and MAR0..7 are runs of registers: the one `index` places after `first`.
[[nodiscard]] constexpr Register offsetOf(Register     first,
                                          std::uint8_t index) {
    return static_cast<Register>(std::to_underlying(first) + index);
}

// ---------------------------------------------------------------------------
// Register bits
// ---------------------------------------------------------------------------
namespace NetworkControl {                            // DS 5.1
    inline constexpr std::byte softwareReset{0x01};   // RST: clears itself after 10 us
    inline constexpr std::byte fullDuplex{0x08};      // FDX, read-only: the internal PHY's duplex
}   // namespace NetworkControl

namespace NetworkStatus {   // DS 5.2
    // RXRDY: a packet is in the receive memory (H/D)
    inline constexpr std::byte receiveReady{0x01};
    inline constexpr std::byte receiveOverflow{0x02};   // RXOV
    inline constexpr std::byte transmitAEnd{0x04};      // TX1END, cleared by writing 1
    inline constexpr std::byte transmitBEnd{0x08};      // TX2END, cleared by writing 1
    inline constexpr std::byte wakeEvent{0x20};         // WAKEST, cleared by writing 1
    inline constexpr std::byte linkUp{0x40};            // LINKST
    // SPEED: 1 = 10 Mbit/s, only meaningful with the link up
    inline constexpr std::byte speed10{0x80};
}   // namespace NetworkStatus

namespace TransmitControl {   // DS 5.3
    // TXREQ: set to send, clears itself when the packet is out
    inline constexpr std::byte request{0x01};
}   // namespace TransmitControl

namespace ReceiveControl {                              // DS 5.6
    inline constexpr std::byte enable{0x01};            // RXEN
    inline constexpr std::byte promiscuous{0x02};       // PRMSC
    inline constexpr std::byte allMulticast{0x08};      // ALL
    inline constexpr std::byte discardCrcError{0x10};   // DIS_CRC
}   // namespace ReceiveControl

// The status byte of a received record has RSR's layout (DS 5.7, DS 8.5).
namespace ReceiveStatus {
    inline constexpr std::byte overflowError{0x01};        // FOE
    inline constexpr std::byte crcError{0x02};             // CE
    inline constexpr std::byte alignmentError{0x04};       // AE
    inline constexpr std::byte physicalLayerError{0x08};   // PLE
    inline constexpr std::byte watchdogTimeout{0x10};      // RWTO
    inline constexpr std::byte lateCollision{0x20};        // LCS
    inline constexpr std::byte multicast{0x40};            // MF: information, not an error
    inline constexpr std::byte runt{0x80};                 // RF
    // The bits that make a record unusable (vendor driver: 3Fh; MF and RF are not among them).
    inline constexpr std::byte unusable{0x3F};
}   // namespace ReceiveStatus

namespace FlowControlThreshold {   // FCTR, DS 5.10: free receive memory in KiB, HWOT bits 7:4, LWOT bits 3:0
    // A pause frame with pause time FFFFh when the free space falls below HWOT, one with 0000h once it is above
    // LWOT again. HWOT 4 KiB, one more than the reset value (DS Table 5-1: 38h): at 3 KiB the frames already in
    // flight when the pause leaves still overflowed the ring under a flood; LWOT the reset value, 8 KiB. Both below
    // the 13 KiB receive ring (0C00h - 3FFFh, DS 8.3).
    inline constexpr std::byte pauseBelow4KiBResumeAbove8KiB{0x48};
}   // namespace FlowControlThreshold

namespace FlowControl {   // FCR, DS 5.11
    // FLCE: flow control on - the MAC honours a received pause frame (RXPCS reads 1 while its timer counts down)
    inline constexpr std::byte enable{0x01};
    // TXPEN: pause frames at FCTR's thresholds, in full duplex only
    inline constexpr std::byte transmitPauses{0x20};
}   // namespace FlowControl

// The internal PHY's registers are reached through EPCR, EPAR and EPDRL/EPDRH (DS 5.12 - 5.14).
namespace PhyControl {                        // EPCR, DS 5.12
    inline constexpr std::byte busy{0x01};    // ERRE: 1 while the access runs
    inline constexpr std::byte write{0x02};   // ERPRW
    inline constexpr std::byte read{0x04};    // ERPRR
    // EPOS: 1 = the PHY (selecting the EEPROM is not implemented)
    inline constexpr std::byte selectPhy{0x08};
}   // namespace PhyControl

namespace PhyAddress {   // EPAR, DS 5.13
    // PHY_ADR, bits 7:6: "force to 01 in application"
    inline constexpr std::byte internalPhy{0x40};
    inline constexpr std::byte registerNumber{0x3F};   // EROA
}   // namespace PhyAddress

// PHY register numbers (DS Table 7-1; the PHY is a CH182, CH182DS1 Table 5-1). Page 0 is selected after a reset
// (PAGE_SEL 1Fh, default 0, CH182DS1 5.8) and this driver never selects another.
enum class PhyRegister : std::uint8_t {
    control        = 0x00,   // BMCR, CH182DS1 5.1
    status         = 0x01,   // BMSR, CH182DS1 5.2
    advertisement  = 0x04,   // ANAR, CH182DS1 5.5
    partnerAbility = 0x05,   // ANLPAR, CH182DS1 5.6
    // Undocumented (CH182DS2 is not published). The vendor driver resets the PHY when its bit 9 reads 0 on a
    // 100 Mbit/s link that is up (EVT NET_MAC/main.c, phy_check_link_vaild).
    vendorLinkStatus = 0x10,
};

namespace PhyBasicControl {                              // BMCR, CH182DS1 5.1
    inline constexpr std::uint16_t fullDuplex{0x0100};   // bit 8, ignored while bit 12 is set
    inline constexpr std::uint16_t restartNegotiation{0x0200};   // bit 9, clears itself
    inline constexpr std::uint16_t autoNegotiation{0x1000};      // bit 12
    inline constexpr std::uint16_t speed100{0x2000};   // bit 13, ignored while bit 12 is set
    // The CH390's internal PHY after a reset: 3100h (DS Table 7-1).
    inline constexpr std::uint16_t defaults = speed100 | autoNegotiation | fullDuplex;
}   // namespace PhyBasicControl

namespace PhyAdvertisement {                                   // ANAR, CH182DS1 5.5
    inline constexpr std::uint16_t selectorIeee8023{0x0001};   // bits 4:0, read-only
    inline constexpr std::uint16_t tenHalf{0x0020};            // bit 5
    inline constexpr std::uint16_t tenFull{0x0040};            // bit 6
    inline constexpr std::uint16_t hundredHalf{0x0080};        // bit 7
    inline constexpr std::uint16_t hundredFull{0x0100};        // bit 8
    inline constexpr std::uint16_t pause{0x0400};              // bit 10: symmetric pause
    // The CH390's internal PHY after a reset: 01E1h, every mode and no pause (DS Table 7-1).
    inline constexpr std::uint16_t defaults
      = selectorIeee8023 | tenHalf | tenFull | hundredHalf | hundredFull;
}   // namespace PhyAdvertisement

static_assert(PhyBasicControl::defaults == 0x3100 && PhyAdvertisement::defaults == 0x01E1,
              "DS Table 7-1");

namespace GeneralPurpose {   // DS 5.19
    // PHYPD: 1 powers the PHY down. It is 1 after a reset, so the PHY has to be switched on by writing 0.
    inline constexpr std::byte phyPowerDown{0x01};
}   // namespace GeneralPurpose

namespace ReceiveLengthControl {   // DS 5.37
    // RXLEN: packets longer than the limit are discarded by the chip
    inline constexpr std::byte enable{0x80};
    // MAXRXLEN counts in units of 64 bytes.
    inline constexpr std::size_t unitBytes = 64;
}   // namespace ReceiveLengthControl

namespace MemoryPointerControl {                      // DS 5.40, both clear themselves after 1 us
    inline constexpr std::byte resetReceive{0x01};    // RST_RX
    inline constexpr std::byte resetTransmit{0x02};   // RST_TX
}   // namespace MemoryPointerControl

// ISR and IMR share their bit positions (DS 5.50, 5.51); ISR bits clear by writing 1.
namespace Interrupt {
    inline constexpr std::byte packetReceived{0x01};            // PR
    inline constexpr std::byte packetTransmitted{0x02};         // PT
    inline constexpr std::byte receiveOverflow{0x04};           // ROS
    inline constexpr std::byte overflowCounterOverflow{0x08};   // ROO
    inline constexpr std::byte linkChange{0x20};                // LNKCHG
    inline constexpr std::byte allStatus{0x2F};                 // the five above
    // IMR only: PAR, the memory addresses return to the start of their area when they run off its end. Without it
    // a read or write that reaches the end of the receive ring or of the transmit buffer runs into the other one.
    inline constexpr std::byte pointerAutoReturn{0x80};
}   // namespace Interrupt

// ---------------------------------------------------------------------------
// Identity (DS 5.22 - 5.24)
// ---------------------------------------------------------------------------
inline constexpr std::uint16_t vendorId = 0x1C00;
inline constexpr std::uint16_t productId
  = 0x9151;   // CH390H and CH390D; the parallel L/F read 9150h

// ---------------------------------------------------------------------------
// The packet memory (DS 8.3 - 8.5): 16 KiB, the first 3 KiB for transmission, the other 13 KiB the receive ring.
// ---------------------------------------------------------------------------
inline constexpr std::uint16_t transmitBufferBegin = 0x0000;
inline constexpr std::size_t   transmitBufferBytes = 0x0C00;
inline constexpr std::uint16_t receiveRingBegin    = 0x0C00;
inline constexpr std::uint16_t receiveRingEnd      = 0x4000;   // one past the last byte
inline constexpr std::size_t   receiveRingBytes    = receiveRingEnd - receiveRingBegin;

// A received record: four bytes of header - 01h, the status, the length low and high - then the frame, then its
// 4-byte frame check sequence; the length counts the frame and the check sequence (DS 8.5).
inline constexpr std::size_t receiveHeaderBytes = 4;
inline constexpr std::size_t frameCheckBytes    = 4;
inline constexpr std::byte   receiveReadyMarker{0x01};

/// What one full-size frame costs in the receive ring: an application sizes a TCP receive window from this and
/// receiveRingBytes, so that what the peer may have in flight fits the ring.
inline constexpr std::size_t fullFrameInRing = 1514 + receiveHeaderBytes + frameCheckBytes;

}   // namespace Kvasir::Ch390

#pragma once
// Microchip LAN8650/1 10BASE-T1S MAC-PHY - the chip-specific register map.
//
// TC6 (Tc6Protocol.hpp) covers MMS0 and the SPI framing. Everything here is
// this part's own: the MAC registers in MMS1, the PHY vendor-specific block in
// MMS4 (which is where both the PLCA control registers and the undocumented
// analogue trim live), and the device identity in MMS10.
//
// Sources, and which is which matters:
//
//   * Addresses and bit positions below come from the LAN8650/1 data sheet,
//     DS60001734F, and are cited per register.
//   * `DefaultConfiguration` and the trim procedure in Lan8650BringUp.hpp come
//     from Microchip's own reference driver (oa-tc6-lib, tc6-regs.c). They are
//     NOT in the data sheet. There is no published explanation of what most of
//     these writes do, and no way to derive them - a LAN8650 that skips them
//     links but does not work reliably. They are transcribed as data, the way
//     a firmware blob is, and this file is the only place they appear.
//
// Nothing here is vendored code: these are constants and this is our own C++.

#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace Kvasir::Tc6::Lan8650 {

// ---------------------------------------------------------------------------
// Identity
// ---------------------------------------------------------------------------

// PHYID (MMS0 0x0001) decodes to an IEEE OUI and a model number. Reading
// anything else means this is not the part this driver knows how to configure,
// and continuing would apply the trim sequence to unknown silicon.
inline constexpr std::uint32_t expectedOui   = 0x1f0;
inline constexpr std::uint32_t expectedModel = 0x1b;

[[nodiscard]] constexpr std::uint32_t ouiOf(std::uint32_t physicalLayerIdentification) {
    return physicalLayerIdentification >> 10;
}

[[nodiscard]] constexpr std::uint32_t modelOf(std::uint32_t physicalLayerIdentification) {
    return (physicalLayerIdentification >> 4) & 0x3ffU;
}

// ---------------------------------------------------------------------------
// Buffer memory
// ---------------------------------------------------------------------------

// Data sheet DS60001734F 4.6.2.1: the frames the chip holds in either direction and the structures that queue them
// share one 8 kB SRAM, "2 k word x 39 bit", each word 32 bits of data and 7 of parity.
inline constexpr std::size_t sramBytes = 2048 * 4;

// 11.1.8 OA_BUFSTS: TXC resets to 0x30 - with nothing queued the host may write 48 segments, one transmit buffer
// each (11.6.1 QTXCFG.BUFSZ: 64 bytes, the default block payload). The data sheet gives the count for that size
// only; the transmit side is taken at it whatever the payload.
inline constexpr std::size_t transmitBufferBytes = 48 * 64;

// What the receive queue holds: 48 buffers of 64 bytes, as many as the transmit side - read on the part, not in the
// data sheet. The rest of the 8 kB (sramBytes - transmitBufferBytes = 5120 bytes, the bound taken before the
// measurement) goes to the queue structures. Measured with the device's loop held while numbered UDP datagrams
// arrived, then counted what came out: 48 frames of 64 octets, 12 of 246, 5 of 518, 4 of 746, 2 of 1046 and 2 of
// 1518 (each 48 buffers or the next frame would not fit), STATUS0.RXBOE once per burst. A full frame beside
// anything else (one ACK) leaves room for one. With 32-byte buffers the count was not measured; taken at the same
// bytes.
inline constexpr std::size_t receiveBufferBytes = 48 * 64;
static_assert(receiveBufferBytes <= sramBytes - transmitBufferBytes);

// How long the line takes to fill it, an octet in 800 ns (10 Mbit/s).
inline constexpr std::chrono::microseconds receiveBufferFills
  = std::chrono::ceil<std::chrono::microseconds>(receiveBufferBytes
                                                 * std::chrono::nanoseconds{800});

// The frames of `frameBytes` (Ethernet header and payload) the receive side holds: each in whole receive buffers of
// `bufferBytes` (11.6.2 QRXCFG.BUFSZ, the block payload), its 4-octet check sequence counted.
[[nodiscard]] constexpr std::size_t receiveBufferFrames(std::size_t frameBytes,
                                                        std::size_t bufferBytes) {
    std::size_t const buffers = (frameBytes + 4 + bufferBytes - 1) / bufferBytes;
    return receiveBufferBytes / (buffers * bufferBytes);
}

// A full Ethernet frame (1514 octets) takes 24 buffers of 64 (or 48 of 32): two of them fit. The measured counts:
static_assert(receiveBufferFrames(1514,
                                  64)
              == 2);
static_assert(receiveBufferFrames(1514,
                                  32)
              == 2);
static_assert(receiveBufferFrames(60,
                                  64)
                == 48
              && receiveBufferFrames(242,
                                     64)
                   == 12
              && receiveBufferFrames(514,
                                     64)
                   == 5
              && receiveBufferFrames(742,
                                     64)
                   == 4
              && receiveBufferFrames(1042,
                                     64)
                   == 2);

// DEVID (MMS10 0x0094), data sheet 11.x. Revision 0 does not exist; reading it
// means the chip did not answer properly.
inline constexpr RegisterAddress deviceIdentification{MemoryMap::miscellaneous, 0x0094};

[[nodiscard]] constexpr std::uint8_t revisionOf(std::uint32_t value) {
    return static_cast<std::uint8_t>(value & 0xfU);
}

// ---------------------------------------------------------------------------
// The part's own status, STATUS1 and its mask (MMS0 0x0009, 0x000d)
// ---------------------------------------------------------------------------

// Data sheet 11.1.7, each write-1-to-clear; the same bit masks it in IMASK1 (11.1.10). Not here, and left masked: the
// time stamps, the synchronisation events, UV18 and ECC, none of which asks the host for anything.
struct Status1Bits {
    static constexpr std::uint32_t internalBusError       = 1U << 20;   // BUSER
    static constexpr std::uint32_t stateMachineError      = 1U << 17;   // FSMSTER
    static constexpr std::uint32_t transmitNonRecoverable = 1U << 1;    // TXNER
    static constexpr std::uint32_t receiveNonRecoverable  = 1U << 0;    // RXNER

    // "When this error occurs, the host controller must perform a hardware or software reset of the device": said of
    // each of the four, and of no other bit. With TXNER or RXNER "the transfer of Ethernet frames through the device
    // is halted" (4.6.2) while the bus and its footers go on as before.
    static constexpr std::uint32_t resetRequired
      = internalBusError | stateMachineError | transmitNonRecoverable | receiveNonRecoverable;
};

// IMASK1 as a reset leaves it (11.1.10): every source masked, bits 29 and 27 without a name among them.
inline constexpr std::uint32_t interruptMask1Reset = 0x3ffe0003;

// ---------------------------------------------------------------------------
// MAC registers (MMS1), data sheet 6.5 and 11.3
// ---------------------------------------------------------------------------

inline constexpr RegisterAddress networkControl{MemoryMap::mac, 0x0000};         // MAC_NCR
inline constexpr RegisterAddress networkConfiguration{MemoryMap::mac, 0x0001};   // MAC_NCFGR

// Specific Address 1 and 2. Both are a 32-bit "bottom" (address bytes 0-3) and
// a 16-bit "top" (bytes 4-5).
inline constexpr RegisterAddress specificAddress1Bottom{MemoryMap::mac, 0x0022};
inline constexpr RegisterAddress specificAddress1Top{MemoryMap::mac, 0x0023};
inline constexpr RegisterAddress specificAddress2Bottom{MemoryMap::mac, 0x0024};
inline constexpr RegisterAddress specificAddress2Top{MemoryMap::mac, 0x0025};

struct NetworkControlBits {
    static constexpr std::uint32_t enableReceive  = 1U << 2;   // RXEN
    static constexpr std::uint32_t enableTransmit = 1U << 3;   // TXEN
};

struct NetworkConfigurationBits {
    // CAF, bit 4. "Copy all frames" - the hardware address filter off.
    //
    // This driver always sets it, for the same reason the W5500 and CYW43
    // drivers run with their filters off: the stack does its own MAC filtering
    // in software, and it has to, because IPv6 neighbour discovery arrives on
    // 33:33:... multicast addresses that change as the host's addresses change.
    // A hardware filter that has not been told about the current solicited-node
    // address drops NDP silently, and the symptom is IPv6 that half works.
    static constexpr std::uint32_t copyAllFrames = 1U << 4;

    // RFCS, bit 17, data sheet 6.4.2. Strip the frame check sequence before
    // handing the frame to us.
    //
    // This is NOT the reset default and the vendor driver does not set it, so
    // by default every received frame arrives four bytes longer than it is. The
    // stack would parse those four bytes as payload - harmless for IP, which
    // carries its own length, and wrong for anything that trusts the frame
    // length. One bit here is cheaper and less surprising than trimming four
    // bytes off every frame in the receive path.
    static constexpr std::uint32_t removeFcs = 1U << 17;

    // Bit 19 is reserved and set by a reset, and "reserved fields must be written with their default value" (data
    // sheet 11.2.2): the register is written whole, so this goes with every write of it.
    static constexpr std::uint32_t reservedDefault = 1U << 19;
};

// ---------------------------------------------------------------------------
// PHY vendor-specific registers (MMS4)
// ---------------------------------------------------------------------------

// Indirect access window, used to read the factory trim values out of the
// chip's OTP. Not documented anywhere; see Lan8650BringUp.hpp for the sequence.
inline constexpr RegisterAddress indirectAddress{MemoryMap::phyVendorSpecific, 0x00d8};
inline constexpr RegisterAddress indirectReadData{MemoryMap::phyVendorSpecific, 0x00d9};
inline constexpr RegisterAddress indirectControl{MemoryMap::phyVendorSpecific, 0x00da};
inline constexpr std::uint32_t   indirectReadCommand = 0x0002;

// Collision detection control. PLCA replaces collision detection, and the data
// sheet recommends turning it off when PLCA is active: collisions should not
// happen on a properly configured PLCA segment, and not listening for them
// improves the segment's noise tolerance.
//
// The two values differ in CDEN, bit 15; the rest is the reserved fields' reset
// value (data sheet 11.5, CDCTL0: 0x8083). With PLCA enabled but no beacon the
// chip runs CSMA/CD and collision detection "must be enabled" (8.5), so the
// value follows PLCA_STS.PST (Lan8650Device::linkStatusWrite), not only the
// configuration.
inline constexpr RegisterAddress collisionDetectControl0{MemoryMap::phyVendorSpecific, 0x0087};
inline constexpr std::uint32_t   collisionDetectForPlca = 0x0083;
inline constexpr std::uint32_t   collisionDetectForCsma = 0x8083;

// PLCA, data sheet 7.2 and 11.5. IEEE 802.3 Clause 148 registers, which live
// in this part's vendor-specific map rather than in a standard one.
inline constexpr RegisterAddress plcaIdentificationVersion{MemoryMap::phyVendorSpecific, 0xca00};
inline constexpr RegisterAddress plcaControl0{MemoryMap::phyVendorSpecific, 0xca01};
inline constexpr RegisterAddress plcaControl1{MemoryMap::phyVendorSpecific, 0xca02};
inline constexpr RegisterAddress plcaStatus{MemoryMap::phyVendorSpecific, 0xca03};
inline constexpr RegisterAddress plcaTransmitOpportunityTimer{MemoryMap::phyVendorSpecific, 0xca04};
inline constexpr RegisterAddress plcaBurstMode{MemoryMap::phyVendorSpecific, 0xca05};

struct PlcaControl0Bits {
    static constexpr std::uint32_t enable = 1U << 15;   // EN
    static constexpr std::uint32_t reset  = 1U << 14;   // RST
};

struct PlcaStatusBits {
    // PST, bit 15: beacons are being sent or received, i.e. the PLCA
    // reconciliation sublayer is actually running. On a segment with no
    // coordinator this stays clear and the chip falls back to CSMA/CD.
    static constexpr std::uint32_t plcaStatus = 1U << 15;
};

// PLCA_CTRL1: node count in 15:8, local ID in 7:0.
[[nodiscard]] constexpr std::uint32_t plcaControl1Value(std::uint8_t nodeIdentifier,
                                                        std::uint8_t nodeCount) {
    return (static_cast<std::uint32_t>(nodeCount) << 8) | nodeIdentifier;
}

// PLCA_BURST: maximum burst count in 15:8, burst timer in 7:0.
[[nodiscard]] constexpr std::uint32_t plcaBurst(std::uint8_t maximumBurstCount,
                                                std::uint8_t burstTimer) {
    return (static_cast<std::uint32_t>(maximumBurstCount) << 8) | burstTimer;
}

// ---------------------------------------------------------------------------
// The default configuration
//
// Transcribed from oa-tc6-lib tc6-regs.c `TC6_MEMMAP`, which the vendor marks
// "AUTO GENERATED DEFINES". Two of that table's entries are deliberately
// absent here and issued elsewhere instead:
//
//   * CONFIG0 - the vendor writes 0x0026 first and 0x9026 last. Both are
//     written by the bring-up state machine from a Configuration0 structure,
//     so what they mean is visible and the chunk payload size cannot drift
//     away from the buffers this driver sizes for it.
//   * NETWORK_CONTROL - written last, after everything else, to enable the
//     transmit and receive paths only once the chip is fully configured.
//
// One is added behind them: IMASK1.
//
// Do not reorder. The vendor's sequence is the only one anyone has run on this
// silicon, and several of these registers have no published meaning at all.
// ---------------------------------------------------------------------------

struct ConfigurationWrite {
    RegisterAddress address;
    std::uint32_t   value;
};

inline constexpr std::array defaultConfiguration{
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00d0}, 0x00003f31},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00e0}, 0x0000c000},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00e9}, 0x00009e50},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00f5}, 0x00001cf8},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00f4}, 0x0000c020},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00f8}, 0x0000b900},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00f9}, 0x00004e53},
  // DEEP_SLEEP_CTRL_1
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0081}, 0x00000080},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0091}, 0x00009660},
  ConfigurationWrite{                   {MemoryMap::mac, 0x0077}, 0x00000028},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0043}, 0x000000ff},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0044}, 0x0000ffff},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0045}, 0x00000000},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0053}, 0x000000ff},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0054}, 0x0000ffff},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0055}, 0x00000000},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0040}, 0x00000002},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x0050}, 0x00000002},
  // Signal quality indicator configuration
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b0}, 0x00000103},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b1}, 0x00000910},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b2}, 0x00001d26},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b3}, 0x0000002a},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b4}, 0x00000103},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b5}, 0x0000070d},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b6}, 0x00001720},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b7}, 0x00000027},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b8}, 0x00000509},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00b9}, 0x00000e13},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00ba}, 0x00001c25},
  ConfigurationWrite{     {MemoryMap::phyVendorSpecific, 0x00bb}, 0x0000002b},
  // IMASK0: mask the transmit-timestamp-available interrupt, which this driver
  // does not use (frame timestamping stays disabled in CONFIG0).
  ConfigurationWrite{addressOf(StandardRegister::interruptMask0), 0x00000100},
  // IMASK1: the errors only a reset ends raise EXST (Status1Bits). A reset leaves them masked, and masked nothing says
  // that the chip has stopped moving frames.
  ConfigurationWrite{addressOf(StandardRegister::interruptMask1), 0x3fec0000},
};
static_assert(defaultConfiguration.back().value
              == (interruptMask1Reset & ~Status1Bits::resetRequired));

}   // namespace Kvasir::Tc6::Lan8650

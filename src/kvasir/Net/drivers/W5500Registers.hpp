#pragma once
// The W5500's register map, and the byte values its socket command and status
// registers take.
//
// It lives apart from the driver because a register map is a description of
// silicon, not of a driver: it was written out twice while this tree had two
// drivers for the chip, and two descriptions of one piece of hardware is one
// too many - when they disagree, the one you are not reading is the one that
// is right.

#include <cstddef>
#include <cstdint>
#include <utility>

namespace Kvasir::Wiznet {

// Offsets within the common register block (block select 0).
enum class CommonRegister : std::uint16_t {
    mode                     = 0x00,
    gatewayAddress           = 0x01,
    subnetMaskAddress        = 0x05,
    sourceHardwareAddress    = 0x09,
    sourceIpAddress          = 0x0F,
    interruptLowLevelTimer   = 0x13,
    interrupt                = 0x15,
    interruptMask            = 0x16,
    socketMask               = 0x17,
    socketInterrupt          = 0x18,
    retryTime                = 0x19,
    retryCount               = 0x1B,
    pppLcpRequestTimer       = 0x1C,
    pppLcpMagicNumber        = 0x1D,
    pppDestinationMACAddress = 0x1E,
    pppSessionIdentification = 0x24,
    pppMaximumSegmentSize    = 0x26,
    unreachableIpAddress     = 0x28,
    unreachablePort          = 0x2C,
    phyConfiguration         = 0x2E,
    chipVersion              = 0x39
};

// Offsets within a socket's register block. Which socket is chosen by the
// block-select bits of the SPI header, not by the offset.
enum class SocketRegister : std::uint16_t {
    mode                       = 0x00,
    command                    = 0x01,
    interrupt                  = 0x02,
    status                     = 0x03,
    sourcePort                 = 0x04,
    destinationHardwareAddress = 0x06,
    destinationIPAddress       = 0x0C,
    destinationPort            = 0x10,
    maximumSegmentSize         = 0x12,
    ipTos                      = 0x15,
    ipTtl                      = 0x16,
    receiveBufferSize          = 0x1E,
    transmitBufferSize         = 0x1F,
    txFreeSize                 = 0x20,
    txReadPointer              = 0x22,
    txWritePointer             = 0x24,
    rxReceivedSize             = 0x26,
    rxReadPointer              = 0x28,
    rxWritePointer             = 0x2A,
    interruptMask              = 0x2C,
    fragmentOffsetInIpHeader   = 0x2D,
    keepAliveTimer             = 0x30
};

template<typename Register>
[[nodiscard]] constexpr std::uint16_t addressOf(Register r) {
    return std::to_underlying(r);
}

// Values written to Sn_CR. The chip clears the register once it has taken the
// command, which is how a driver knows it was accepted.
namespace SocketCommand {
    inline constexpr std::byte open{0x01};
    inline constexpr std::byte listen{0x02};
    inline constexpr std::byte connect{0x04};
    inline constexpr std::byte disconnect{0x08};
    inline constexpr std::byte close{0x10};
    inline constexpr std::byte send{0x20};
    inline constexpr std::byte sendMac{0x21};
    inline constexpr std::byte sendKeep{0x22};
    inline constexpr std::byte receive{0x40};
}   // namespace SocketCommand

// Values read back from Sn_SR.
namespace SocketStatus {
    inline constexpr std::byte closed{0x00};
    inline constexpr std::byte init{0x13};
    inline constexpr std::byte listen{0x14};
    inline constexpr std::byte established{0x17};
    inline constexpr std::byte closeWait{0x1C};
    inline constexpr std::byte udp{0x22};
    inline constexpr std::byte macRaw{0x42};
}   // namespace SocketStatus

// Sn_MR protocol selection. MACRAW here is deliberately WITHOUT the chip's MAC
// filter (bit 7): IPv6 neighbour discovery arrives on 33:33 multicast, which a
// hardware filter drops, so everything is received and filtered in software.
namespace SocketMode {
    inline constexpr std::byte closed{0x00};
    inline constexpr std::byte tcp{0x01};
    inline constexpr std::byte udp{0x02};
    inline constexpr std::byte macRaw{0x04};
}   // namespace SocketMode

// Sn_IR bits.
namespace SocketInterruptBit {
    inline constexpr std::byte connected{0x01};
    inline constexpr std::byte disconnected{0x02};
    inline constexpr std::byte received{0x04};
    inline constexpr std::byte timeout{0x08};
    inline constexpr std::byte sendOk{0x10};
}   // namespace SocketInterruptBit

// The socket-0 buffer is 16 KiB, and its ring pointers wrap within that.
inline constexpr std::uint16_t socket0BufferMask  = 0x3FFF;
inline constexpr std::size_t   socket0BufferBytes = std::size_t{socket0BufferMask} + 1;

// In MACRAW mode each received frame sits in the RX ring behind a 2-byte big-endian length that counts itself
// (W5500Raw::rxHaveLen reads it so). The datasheet (1.1.0) does not describe this header. A frame therefore takes
// its length + 2 bytes of the ring.
inline constexpr std::size_t macRawLengthBytes = 2;

}   // namespace Kvasir::Wiznet

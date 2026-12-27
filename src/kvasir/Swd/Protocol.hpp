#pragma once
// Serial Wire Debug as a host speaks it: the words of the protocol, and the registers of a debug port and a memory
// access port, by the Arm Debug Interface Architecture Specification ADIv6.0 (IHI 0074E). The C++ standard library
// only: this is as much a host library as a firmware's.
#include <bit>
#include <cstddef>
#include <cstdint>

namespace Kvasir { namespace Swd {

    /// ACK[0:2] as a number, bit 0 the first on the wire (Table B4-1). Anything else is no answer: the line was not
    /// driven (all ones behind a pull-up, all zeroes behind a keeper).
    enum class Ack : std::uint8_t { ok = 0b001, wait = 0b010, fault = 0b100 };

    enum class Port : std::uint8_t { debug, access };

    /// The parity bit of 32 data bits: set for an odd number of ones (even parity, B4.1.6).
    constexpr bool parityBit(std::uint32_t data) { return (std::popcount(data) & 1) != 0; }

    /// A request's 8 bits as they go onto the wire, bit 0 first (B4.2): Start 1, APnDP, RnW, A[2], A[3], Parity over
    /// those four, Stop 0, Park 1. `address` is the register's 0x0, 0x4, 0x8 or 0xC.
    constexpr std::uint8_t request(Port         port,
                                   bool         read,
                                   std::uint8_t address) {
        unsigned const ap     = port == Port::access ? 1U : 0U;
        unsigned const rnw    = read ? 1U : 0U;
        unsigned const a2     = (address >> 2U) & 1U;
        unsigned const a3     = (address >> 3U) & 1U;
        unsigned const parity = (ap + rnw + a2 + a3) & 1U;
        return static_cast<std::uint8_t>(1U | (ap << 1U) | (rnw << 2U) | (a2 << 3U) | (a3 << 4U)
                                         | (parity << 5U) | (1U << 7U));
    }

    /// One transfer: the request, and the data of a write.
    struct Transfer {
        std::uint8_t  request{};
        std::uint32_t data{};
        /// Idle cycles (the line low, IHI 0074E B4.1.4) between the transfer in front of this one in a Phy's call and
        /// this one, as part of the same burst of the line; a Phy may give more (its own unit).
        std::uint8_t idleBefore{};

        [[nodiscard]] constexpr bool isRead() const { return (request & 0b100U) != 0; }

        [[nodiscard]] constexpr bool isAccessPort() const { return (request & 0b010U) != 0; }
    };

    /// What came back for one transfer.
    struct Answer {
        std::uint8_t  ack{};            // an Ack, or no answer
        bool          parityOk{true};   // of a read's data
        std::uint32_t data{};           // a read's

        [[nodiscard]] constexpr bool ok() const {
            return ack == static_cast<std::uint8_t>(Ack::ok);
        }

        [[nodiscard]] constexpr bool is(Ack a) const { return ack == static_cast<std::uint8_t>(a); }

        [[nodiscard]] constexpr bool answered() const {
            return is(Ack::ok) || is(Ack::wait) || is(Ack::fault);
        }
    };

    /// The debug port's registers, DP architecture version 3 (Table B2-3): the address and, where one address holds
    /// several, SELECT.DPBANKSEL.
    namespace Dp {
        inline constexpr std::uint8_t dpidr    = 0x0;   // read
        inline constexpr std::uint8_t abort    = 0x0;   // write
        inline constexpr std::uint8_t ctrlStat = 0x4;   // DPBANKSEL 0
        inline constexpr std::uint8_t select   = 0x8;   // write
        inline constexpr std::uint8_t resend   = 0x8;   // read
        inline constexpr std::uint8_t rdbuff   = 0xC;   // read

        /// DPIDR (B2.2.6)
        constexpr unsigned version(std::uint32_t id) { return (id >> 12U) & 0xFU; }

        /// ABORT (B2.2.1): writing a one clears the flag, or aborts the AP transaction
        namespace Abort {
            inline constexpr std::uint32_t dapAbort   = 1U << 0U;
            inline constexpr std::uint32_t stkCmpClr  = 1U << 1U;
            inline constexpr std::uint32_t stkErrClr  = 1U << 2U;
            inline constexpr std::uint32_t wdErrClr   = 1U << 3U;
            inline constexpr std::uint32_t orunErrClr = 1U << 4U;
            inline constexpr std::uint32_t everyFlag
              = stkCmpClr | stkErrClr | wdErrClr | orunErrClr;
        }   // namespace Abort

        /// CTRL/STAT (B2.2.3)
        namespace CtrlStat {
            inline constexpr std::uint32_t orunDetect = 1U << 0U;
            inline constexpr std::uint32_t stickyOrun = 1U << 1U;
            inline constexpr std::uint32_t stickyCmp  = 1U << 4U;
            inline constexpr std::uint32_t stickyErr  = 1U << 5U;
            inline constexpr std::uint32_t readOk     = 1U << 6U;
            inline constexpr std::uint32_t wdataErr   = 1U << 7U;
            /// The debug reset request and its acknowledge (B2.4)
            inline constexpr std::uint32_t cdbgRstReq   = 1U << 26U;
            inline constexpr std::uint32_t cdbgRstAck   = 1U << 27U;
            inline constexpr std::uint32_t cdbgPwrUpReq = 1U << 28U;
            inline constexpr std::uint32_t cdbgPwrUpAck = 1U << 29U;
            inline constexpr std::uint32_t csysPwrUpReq = 1U << 30U;
            inline constexpr std::uint32_t csysPwrUpAck = 1U << 31U;
            inline constexpr std::uint32_t everySticky
              = stickyOrun | stickyCmp | stickyErr | wdataErr;
        }   // namespace CtrlStat
    }   // namespace Dp

    /// A memory access port's registers, as offsets from its base in the debug address space (MEM-AP APv2, Table C2-9).
    namespace MemApRegister {
        inline constexpr std::uint32_t csw = 0xD00;
        inline constexpr std::uint32_t tar = 0xD04;
        inline constexpr std::uint32_t drw = 0xD0C;
        /// BD0..BD3 at 0xD10..0xD1C: word accesses at (TAR[31:4] << 4) + n x 4, TAR never moved (C2.6.3)
        inline constexpr std::uint32_t bd0 = 0xD10;
        inline constexpr std::uint32_t idr = 0xDFC;

        /// CSW (C2.6.8): the access size (Table C2-3) and what the address does after an access (C2.2.2)
        namespace Csw {
            inline constexpr std::uint32_t sizeMask      = 0b111U;
            inline constexpr std::uint32_t sizeByte      = 0b000U;
            inline constexpr std::uint32_t sizeWord      = 0b010U;
            inline constexpr std::uint32_t addrIncMask   = 0b11U << 4U;
            inline constexpr std::uint32_t addrIncOff    = 0b00U << 4U;
            inline constexpr std::uint32_t addrIncSingle = 0b01U << 4U;
            /// "DeviceEn, bit[6]": 0 - "the MEM-AP is not enabled", and an access through DRW sets STICKYERR without
            /// a transaction (C2.2, "Authentication using a DEVICEEN signal"). Read-only.
            inline constexpr std::uint32_t deviceEn = 1U << 6U;
            /// "CSW.SDeviceEn, bit[23]" (ADIv5: SPIDEN): "whether the MEM-AP can generate secure accesses"; with
            /// DeviceEn 1 and SDeviceEn 0 the port makes Non-secure accesses only (IHI 0074E Table C2-7). Read-only.
            inline constexpr std::uint32_t sDeviceEn = 1U << 23U;
        }   // namespace Csw
    }   // namespace MemApRegister

    /// "Automatic address increment is only guaranteed to operate on the 10 least significant bits of the address"
    /// (C2.2.2): a block access writes TAR again at every such boundary.
    inline constexpr std::uint32_t addressIncrementSpan = 0x400;

    /// The line sequences of a connection. Words go onto the wire bit 0 first, the first word first.
    namespace Sequence {
        /// "holding the data signal HIGH for at least 50 clock cycles, followed by at least two idle cycles" (B4.3.3)
        inline constexpr unsigned lineResetOnes = 51;
        inline constexpr unsigned lineResetIdle = 2;
        /// Leaving the dormant state (B5.3.4): at least 8 cycles high, the 128-bit Selection Alert ("0x19BC0EA2 E3DDAFE9
        /// 86852D95 6209F392 transmitted LSB first"), 4 cycles low, the activation code of an SW-DP (0b0101_1000 "sent
        /// MSB first" = 0x1A bit 0 first, Table B5-2); the port is then in the protocol error state: a line reset next.
        inline constexpr unsigned      wakeUpOnes = 8;
        inline constexpr std::uint32_t selectionAlert[]
          = {0x6209'F392U, 0x8685'2D95U, 0xE3DD'AFE9U, 0x19BC'0EA2U};
        inline constexpr unsigned     wakeUpIdle    = 4;
        inline constexpr std::uint8_t activationSwd = 0x1A;
    }   // namespace Sequence

}}   // namespace Kvasir::Swd

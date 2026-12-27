#pragma once
// The RP2350's debug hardware as its datasheet lays it out (section 3.5, "Debug"): where its access ports are, and the
// two things only its own access port can do - the rescue reset and the debug key.
//
// Attach: its SW-DP "defaults to the Dormant state at power-up or assertion of the external reset (RUN) pin" (3.5.1), so
// Dap::attach(true); the power-up it asks for is sequenced by the 32 kHz oscillator and takes a while (3.5.4).
#include "../Dap.hpp"

#include <array>
#include <cstdint>

namespace Kvasir { namespace Swd { namespace Rp2350 {

    /// The access ports' addresses in the debug address space (3.5.2, 3.5.3, 3.5.10.1; Figure 10).
    namespace Ap {
        inline constexpr std::uint32_t core0 = 0x0000'2000;   // AHB5 Mem-AP of Cortex-M33 core 0
        inline constexpr std::uint32_t core1 = 0x0000'4000;   // ... of core 1
        inline constexpr std::uint32_t riscV
          = 0x0000'A000;   // APB Mem-AP in front of the RISC-V Debug Module
        inline constexpr std::uint32_t rp
          = 0x0008'0000;   // the RP-AP: always powered, no clock needed
    }   // namespace Ap

    /// The RP-AP's registers (Table 99) and the bits used here (Tables 100, 101).
    namespace RpAp {
        inline constexpr std::uint32_t ctrl              = Ap::rp + 0x000;
        inline constexpr std::uint32_t dbgKey            = Ap::rp + 0x004;
        inline constexpr std::uint32_t ctrlRescueRestart = 1U << 31U;
        inline constexpr std::uint32_t dbgKeyData        = 1U << 0U;
        inline constexpr std::uint32_t dbgKeyPush        = 1U << 1U;
        inline constexpr std::uint32_t dbgKeyReset       = 1U << 2U;
    }   // namespace RpAp

    /// A debug key as the OTP holds it: KEYn_0 .. KEYn_7, 16 bits a row (3.5.9.2).
    using DebugKey = std::array<std::uint16_t, 8>;

    /// The rescue reset (3.5.8): "setting and then clearing the CTRL.RESCUE_RESTART bit" - a hard reset of the chip that
    /// leaves the boot ROM halted before any user code, "even when system clocks are stopped". The debug port is to be
    /// attached again afterwards.
    template<typename D>
    Result<void> rescue(D& dap) {
        auto const control = dap.readAp(RpAp::ctrl);
        if(!control) { return std::unexpected{control.error()}; }
        if(auto const r = dap.writeAp(RpAp::ctrl, *control | RpAp::ctrlRescueRestart); !r) {
            return r;
        }
        return dap.writeAp(RpAp::ctrl, *control & ~RpAp::ctrlRescueRestart);
    }

    /// Enters a debug key (3.5.9.2): "first write a 1 to DBGKEY.RESET. Then sequentially write 128 bits to DBGKEY.DATA,
    /// each accompanied by a 1 written to DBGKEY.PUSH. Write the data LSB-first, starting with the lowest-numbered OTP
    /// row." Whether it matched shows in the Mem-APs' CSW (DeviceEn, SDeviceEn), not here.
    template<typename D>
    Result<void> enterDebugKey(D&              dap,
                               DebugKey const& key) {
        if(auto const r = dap.writeAp(RpAp::dbgKey, RpAp::dbgKeyReset); !r) { return r; }
        for(auto const row : key) {
            for(unsigned bit = 0; bit < 16; ++bit) {
                std::uint32_t const data = ((row >> bit) & 1U) != 0 ? RpAp::dbgKeyData : 0U;
                if(auto const r = dap.writeAp(RpAp::dbgKey, data | RpAp::dbgKeyPush); !r) {
                    return r;
                }
            }
        }
        return {};
    }

    /// CSW.HNONSEC of the cores' AHB5 Mem-APs (IHI 0031 E1.6, bit 30): 1 makes Non-secure accesses. "Both AHB-APs'
    /// CSW.HNONSEC bits default to 0, generating Secure bus accesses" (datasheet 3.5.9.1, Note).
    inline constexpr std::uint32_t cswHNonSec = 1U << 30U;

    /// Whether the Mem-AP at `apBase` (one of Ap) may issue the accesses its CSW asks for: CSW.DeviceEn, and for a
    /// Secure access (HNONSEC 0, which MemAp keeps as it finds it) CSW.SDeviceEn too (IHI 0074E C2.6.8, Table C2-7).
    /// On an RP2350 DeviceEn is 0 while a debug key is installed and no matching one was entered, or while OTP
    /// disables debug; SDeviceEn alone is 0 while key 5 is installed and only key 6 was entered, or under
    /// CRIT1.SECURE_DEBUG_DISABLE (datasheet 3.5.9.1, 3.5.9.2: "The SDeviceEn and DeviceEn flags in the Mem-AP CSW
    /// registers indicate success or failure") - then every Secure access ends in STICKYERR. A read of an AP register,
    /// not of memory: it is answered on a locked chip too.
    template<typename D>
    Result<bool> deviceEnabled(D&            dap,
                               std::uint32_t apBase) {
        auto const csw = dap.readAp(apBase + MemApRegister::csw);
        if(!csw) { return std::unexpected{csw.error()}; }
        bool const any           = (*csw & MemApRegister::Csw::deviceEn) != 0;
        bool const secure        = (*csw & MemApRegister::Csw::sDeviceEn) != 0;
        bool const asksNonSecure = (*csw & cswHNonSec) != 0;
        return any && (secure || asksNonSecure);
    }

    /// The Mem-AP at `apBase` made to issue the accesses it may: Secure where CSW.SDeviceEn is 1 (HNONSEC 0, the
    /// default, 3.5.9.1), Non-secure where only DeviceEn is 1 - "If the secure debug disable flag is set, these bits must
    /// be set to 1 to generate Non-Secure bus accesses" (3.5.9.1, Note; the same for key 6 alone entered while key 5 is
    /// installed, 3.5.9.2). True when CSW was written. DeviceEn 0 (locked): left alone. Against the datasheet's default
    /// both cores' ports were read with CSW 0x4380'00xx - HNONSEC 1 with SDeviceEn 1 - behind a reset by the RUN pin,
    /// and every access to SRAM, flash and the peripherals then ended in STICKYERR while the PPB answered; a host that
    /// keeps CSW's bits as it finds them (MemAp) keeps that for good.
    template<typename D>
    Result<bool> matchSecurity(D&            dap,
                               std::uint32_t apBase) {
        auto const csw = dap.readAp(apBase + MemApRegister::csw);
        if(!csw) { return std::unexpected{csw.error()}; }
        if((*csw & MemApRegister::Csw::deviceEn) == 0) { return false; }
        bool const          secure = (*csw & MemApRegister::Csw::sDeviceEn) != 0;
        std::uint32_t const wanted = secure ? *csw & ~cswHNonSec : *csw | cswHNonSec;
        if(wanted == *csw) { return false; }
        if(auto const r = dap.writeAp(apBase + MemApRegister::csw, wanted); !r) {
            return std::unexpected{r.error()};
        }
        return true;
    }

    /// The Power-on State Machine (7.4): PSM_BASE 0x40018000 (2.2), FRCE_OFF (Table 563) and its clear alias (+0x3000,
    /// 2.1.3 "Atomic register access").
    namespace Psm {
        inline constexpr std::uint32_t frceOff      = 0x4001'8004;
        inline constexpr std::uint32_t frceOffClear = 0x4001'B004;
        inline constexpr std::uint32_t proc1        = 1U << 24U;
        inline constexpr std::uint32_t stages       = 0x01FF'FFFFU;   // bits 24:0
    }   // namespace Psm

    /// RP2350-E19 (A2, D.2.6): "RP2350 reboot hangs if certain bits are set in FRCE_OFF when rebooting" - "Don't
    /// perform a WATCHDOG or POWMAN boot, or a core0 reset with bits other than FRCE_OFF.PROC1 set". Those bits, if an
    /// image set any, cleared through the clear alias, PROC1 as it is; nothing written when none is set (a write of
    /// FRCE_OFF runs a partial sequence, 7.4). Ahead of a reset of core 0: on an A2 a core 0 reset with ROM, SRAM0,
    /// SRAM3 and SRAM5 forced off (a half image's random code) held the core in its reset for good, and the clear alias
    /// let it go (a plain write of FRCE_OFF did not take there, once). The sequence it starts is not waited for: the
    /// reset's own wait for the core covers it. True: some were set.
    template<typename M>
    Result<bool> releaseForcedOff(M& memory) {
        auto const forced = memory.read32(Psm::frceOff);
        if(!forced) { return std::unexpected{forced.error()}; }
        if((*forced & Psm::stages & ~Psm::proc1) == 0) { return false; }
        if(auto const r = memory.write32(Psm::frceOffClear, Psm::stages & ~Psm::proc1); !r) {
            return std::unexpected{r.error()};
        }
        return true;
    }

}}}   // namespace Kvasir::Swd::Rp2350

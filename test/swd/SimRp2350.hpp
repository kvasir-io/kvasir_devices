#pragma once
// An RP2350 behind core 0's memory access port, for the tests of targets/Rp2350Flash.hpp and Call.hpp: a Bus
// (SimTarget.hpp) with the core's debug registers (SimCore.hpp), and what a debugger that flashes through the boot ROM
// meets, by the datasheet's rules (RP2350 datasheet 5.2, 5.4) and as strict as the tests need:
//   - a ROM with the header of Table 464 and a routine table in the boot ROM's format (rom_table.S: code, flags, a
//     halfword for every flag bit), entries of every kind around the ones looked for;
//   - its boot path (Table 462) on every reset of core 0, bootPolls DHCSR polls of a running core long: a halt in them
//     finds the core in the ROM with no salt yet; at their end the salt seeded, then the watchdog boot vector taken
//     (5.2.4: both magic words, SCRATCH4 zeroed, the Thumb bit or a hang), else the old firmware booted;
//   - a routine runs when the core is let go with its PC at the routine's entry: EPSR.T set and no IT state, the salt
//     valid (else an RCP fault: the core stalls), a stack in SRAM (the routine's frame is written over below SP), and
//     some DHCSR polls later its effect and the return to LR - a halt only if a BKPT is there and halting debug is on;
//   - the flash's semantics: an erase sets 0xFF a whole sector at a time, a program only clears bits, both only in
//     serial command state (connect_internal_flash, flash_exit_xip) and after bootrom_state_reset; XIP reads only once
//     a read mode is set (flash_enter_cmd_xip, flash_select_xip_read_mode with mode 0) and not while a routine has the
//     QMI in direct mode; a cache in front of XIP_BASE that keeps what it read until flash_flush_cache
//     (XIP_NOCACHE_NOALLOC_BASE reads the flash);
//   - DMA channel 0's word copy (12.6.10) from SRAM or XIP into SRAM, some bus accesses after its CTRL_TRIG write,
//     nothing while the DMA is held in reset (RESETS bit 2);
//   - the watchdog: its trigger resets the chip (the boot path behind it), an enabled one bites after some polls of a
//     running core; PSM WDSEL, SYSCFG AUXCTRL (taken only out of reset) and what they held at the trigger; POWMAN
//     WDSEL (written only with its password, 6.4), whose fields make the trigger a reset of the switched core domain
//     that clears the watchdog's scratch registers (Table 522, 7.3.3); PSM FRCE_OFF and DONE, and the A2 boot path
//     that hangs on a FRCE_OFF bit other than PROC1 (RP2350-E19) - and core 0's own reset held then (as an A2 showed),
//     let go once those bits are cleared (FRCE_OFF or its clear alias); the watchdog's tick (TICKS): a trigger without it
//     a reset that never ends (held(), as measured on an A2), stopped by a chip-level reset (chipLevelReset()), kept by
//     the watchdog's, started by an image that boots (imageStartsTick);
//   - erase and program refuse an address or a size off their alignment (5.4.8.10, 5.4.8.11: the ROM does not check
//     them, what a real chip does then is not documented), bootrom_state_reset without STATE_RESET_CURRENT_CORE does
//     not count as the state reset (5.4.8.1), an address translation is undone only by flash_reset_address_trans.
//   - the clocks (8.1, 8.3): the ring oscillator with its DIV, PHASE and FREQA, clk_ref and clk_sys with their muxes
//     and dividers in the arrangement an A2 or an A3 leaves at the vector (a2Clocks(), a3Clocks()), DWT_CYCCNT counting
//     clk_sys cycles of the chip's time (`time`) while the core runs; every clock register is kept by a reset of
//     the core alone (SYSRESETREQ, "resets only the core", Table 209) and put back only by the chip's reset; counted:
//     the highest clk_ref and clk_sys there ever were, a DIV 1 written with PHASE.SHIFT set (Table 644), an AUXSRC
//     changed while the glitchless mux was on it (8.1.3.2), a write without its password;
//   - the QMI (12.14): M0_TIMING and DIRECT_CSR as the ROM's read mode routines write them (CLKDIV as asked; RXDELAY
//     romXipRxDelay / romDirectRxDelay, read on one chip as 2 and 0 at divisors 2, 3 and 4 in every mode), a bit
//     sampled wrong where
//     the window (CLKDIV + RXDELAY) / 2 clk_sys periods is shorter than qspiRoundTrip, where RXDELAY is above CLKDIV
//     (the sample behind the next launch) or where SCK is above the part's read frequency; direct mode from the
//     debugger: EN, the chip select, DIRECT_TX / DIRECT_RX, XIP reads refused while EN is 1 (Table 1403) - read on a
//     chip from the debugger with the core in the stub: 9Fh, 05h, 35h, one RX entry a data byte, NOPUSH for the
//     command, the window readable behind it;
//   - the flash part behind it: 05h / 35h (status registers 1 and 2: BUSY, QE, SUS), 9Fh (the JEDEC id), 7Ah (resume);
//     while it is BUSY it takes nothing else and a read returns a constant, while it is suspended it erases nothing;
//   - POWMAN STATE.CURRENT (Table 524);
//   - with routineTime set: a routine and a DMA copy last their time by the chip's clock instead of polls.
// What a flashing that hashes on the target meets (each read back on one chip where it says so):
//   - the part behind the QMI by its row (SimFlashPart.hpp: id, size, QE, the AC table's times; usePart()), the
//     part's 24-bit address taken modulo its size - a write above a small part lands below (not in the parts'
//     datasheets; seen on a chip) [assumed: alias-wrap] -, the XIP windows 16 MB each (4.4.1: "two 16 MB windows for
//     the two QMI chip selects"), CS1's empty;
//   - flash_range_erase by block size and command (5.4.8.10; the order read on a chip), each command erasing what the
//     part says, its typical or maximum time (partPace), a blank sector's 20h at a time a test gives (a chip: 1.38
//     ms, not in the datasheet), a cut erase: the commands before it done, the one under way half; a program only
//     clears bits (02h: "previously erased (FFh) memory locations"); flash_range_program over many sectors;
//   - the read modes the ROM selects (5.4.8.14, modes 0-3) and what a chip read back behind them: M0_TIMING
//     0x60007200 + divisor, M0_RFMT / M0_RCMD as Tables 1407 / 1408 hold 03h, 0Bh, BBh, EBh, DIRECT_CSR divisor << 22
//     with RXDELAY 0, flash_exit_xip leaving DIRECT_CSR at CLKDIV 12; EBh on a part whose QE is 0 reads wrong
//     [assumed: qe-off-reads]; a read's cost from the mode and the divisor (a chip: 8 / lanes SCK periods + 0.65
//     clk_sys cycles a byte);
//   - the XIP cache as 4.4.1 has it: 16 kB, two ways, 8-byte lines, the oldest line of a set replaced (the policy is
//     not documented) [assumed: xip-cache-lru]; a cached line costs 0.32 cycles a byte (a chip);
//   - DMA channel 0 (12.6, Tables 1256-1259) of any data size, increments as set, BSWAP, TREQ 63 or 54 (DREQ_SHA256,
//     Table 1254), READ_ERROR / WRITE_ERROR (write one to clear) and AHB_ERROR, BUSY in CTRL_TRIG, TRANS_COUNT live;
//     its sniffer (SNIFF_CTRL, SNIFF_DATA: 12.6.8.2, Tables 1287, 1288; SimHash.hpp);
//   - the SHA-256 accelerator (12.13, Tables 1389-1391): CSR (BSWAP, DMA_SIZE, ERR_WDATA_NOT_RDY, SUM_VLD,
//     WDATA_RDY, START), WDATA in bytes, halfwords or words, WDATA_RDY low 57 clk_sys cycles behind a block and a
//     write then dropped with the error set (what the core does with it is not stated) [assumed: sha-drop], SUM0-7,
//     held in reset by RESETS bit 17; a block costs the read and 121 cycles (12.13.2; a chip took 1.7 - 3.0 cycles a
//     byte more than the read, 124 a block from SRAM);
//   - target RAM written by the debugger while a routine runs: taken and counted (a chip took 4 KiB bursts every
//     150 ms; a flashing's rate is not measured) [assumed: x2-rate];
//   - a boot ROM that looks for an image when the watchdog vector is not taken (bootLooksForImage): a block loop
//     with an executable IMAGE_DEF starting in the first 4 kB of the flash (5.1.5, 5.9.1, Tables 487, 492, 493);
//   - enterStub() / startRoutine() / callRoutine(): the state a flashing debugger leaves and its calls, for the sim's
//     own tests.
// Injected: a boot path of any length (and a halt in it that faults it), a routine that never returns, a hook in the
// middle of a routine (a lost link, a reset), a sector that takes neither erase nor program, a vector the ROM does not
// take, debug state lost in the reset, a non-secure core or an exception handler at the vector, a translation the boot
// path leaves, a table without a routine, a bus manager of the old firmware (core 1, the DMA) or the boot path writing
// the stub's SRAM; a routine that ends in a fault, a byte the part programs wrong, a staged byte that arrives flipped,
// a read mode that returns a constant, a DREQ that never comes, a RAM write refused while a routine runs.
#include "SimCore.hpp"
#include "SimFlashPart.hpp"
#include "SimHash.hpp"
#include "SimTarget.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <kvasir/Devices/Quantities.hpp>
#include <kvasir/Swd/Call.hpp>
#include <kvasir/Swd/targets/Rp2350Flash.hpp>
#include <map>
#include <optional>
#include <vector>

namespace SwdSim {

class Rp2350Chip {
public:
    enum class Routine : std::uint8_t {
        stateReset,
        connectInternalFlash,
        exitXip,
        resetAddressTrans,
        enterCmdXip,
        flushCache,
        rangeErase,
        rangeProgram,
        selectXipReadMode
    };

    static constexpr std::size_t routineCount = 9;

    /// One entry of the ROM's table: its code, its flags, a halfword of content for each flag bit.
    struct Entry {
        std::uint16_t              code{};
        std::uint16_t              flags{};
        std::vector<std::uint16_t> content{};
    };

    static constexpr std::uint32_t romEnd      = 0x0000'8000;
    static constexpr std::uint32_t tableAt     = 0x0000'7000;
    static constexpr std::uint32_t sramBase    = 0x2000'0000;
    static constexpr std::uint32_t sramEnd     = 0x2008'2000;
    static constexpr std::uint32_t xipCached   = 0x1000'0000;
    static constexpr std::uint32_t xipUncached = 0x1400'0000;
    /// "Uncached, untranslated XIP access - bypass QMI address translation" (4.4).
    static constexpr std::uint32_t xipUntranslated = 0x1C00'0000;
    /// One chip select's window (4.4.1): a part smaller than it is seen again and again (alias-wrap).
    static constexpr std::uint32_t xipWindowBytes = 0x0100'0000;
    static constexpr std::uint32_t shaBase        = 0x400F'8000;   // SHA256_BASE (12.13.5)
    static constexpr std::uint32_t otpDataBase    = 0x4013'0000;   // OTP_DATA_BASE (13.1)
    static constexpr std::uint32_t sniffCtrlAt    = 0x5000'0454;   // DMA SNIFF_CTRL (Table 1287)
    static constexpr std::uint32_t sniffDataAt    = 0x5000'0458;   // DMA SNIFF_DATA (Table 1288)
    /// Where the ROM's search for an image ends: "the bootrom searches the first 4 kB of flash" (5.1.5.2).
    static constexpr std::uint32_t imageSearchBytes = 4096;
    static constexpr std::uint32_t firmwarePc
      = 0x1000'0200;   // where a booted old firmware is found running
    static constexpr std::uint32_t faultPc
      = 0x0000'00F0;                                 // the ROM's fault handler: rcp_panic, stalled
    static constexpr std::uint32_t stackUse = 128;   // bytes below SP a routine writes over
    static constexpr std::uint32_t noImagePc
      = 0x0000'0300;   // where a boot that found no image stays (in the ROM)
    static constexpr std::uint32_t scratch0 = 0x400D'800C;   // WATCHDOG SCRATCH0 (Table 1358)
    static constexpr std::uint32_t tickCtrlAddress
      = 0x4010'8030;   // TICKS WATCHDOG_CTRL (Table 662)
    static constexpr std::uint32_t tickCyclesAddress
      = 0x4010'8034;                              // TICKS WATCHDOG_CYCLES (Table 663)
    static constexpr std::size_t msp      = 17;   // the registers' index: DCRSR REGSEL
    static constexpr std::size_t xpsr     = 16;
    static constexpr std::size_t mspLimit = 28;
    /// EPSR's ICI/IT/ECI bits [26:25] and [15:10] (DDI0553B.y B3.5, the XPSR picture; B3.5.2).
    static constexpr std::uint32_t itState = 0x0600'FC00;

    /// The entry point of a routine (Thumb bit clear).
    static constexpr std::uint32_t entryOf(Routine r) {
        return 0x0000'1000U + (0x40U * static_cast<std::uint32_t>(r));
    }

    static constexpr std::uint16_t code(char c1,
                                        char c2) {
        return Kvasir::Swd::Rp2350::Rom::code(c1, c2);
    }

    // ---- what a test sets up
    std::vector<Entry>                 table{};
    std::array<unsigned, routineCount> routinePolls{1, 1, 2, 1, 1, 1, 20, 12, 1};
    std::optional<Routine>             neverReturns{};
    std::function<void(Routine, unsigned)>
                          duringRoutine{};   // each poll while one runs: which, the how-manieth
    std::function<void()> onChipReset{};     // behind every watchdog reset of the chip
    std::function<void()>
      onBoot{};   // the ROM starts from its reset vector (the core was let go there)
    /// A bus access the chip faults (true): `address`, and whether it is a write.
    std::function<bool(std::uint32_t, bool)> faultsAt{};
    bool triggerIgnored{};   // the watchdog's trigger does nothing: no reset comes
    /// The watchdog's tick (TICKS WATCHDOG_CTRL, ENABLE bit 0 - RUNNING, bit 1, reads as it -, and WATCHDOG_CYCLES:
    /// datasheet 8.5, Tables 662, 663): the watchdog counts and resets on it. Measured on an A2 (not in the datasheet):
    /// a trigger while it does not run starts a reset that never ends - every access refused (both cores' ports
    /// DeviceEn 0, CDBGRSTACK 1) until a chip-level reset; a chip-level reset (the reset line, the debug port's reset
    /// request) stops it, the watchdog's own reset keeps it; the boot ROM's flash boot launches an image without
    /// starting it (only its reboot() and its USB boot do: pico-bootrom-rp2350 varm_apis.c, varm_nsboot.c), the image's
    /// start-up does it (imageStartsTick false: an image that dies before, as half an image cut off by a reset does).
    std::uint32_t tickCtrl{1};
    std::uint32_t tickCycles{12};
    bool          imageStartsTick{true};
    /// The chip's own 64 bits, low word first, as OTP_DATA shows the rows CHIPID0 to CHIPID3: "a 32-bit read returns the
    /// ECC-corrected data for two neighbouring rows" (13.1, 13.10).
    std::array<std::uint32_t, 2> chipId{0x5E6F'7081, 0x1A2B'3C4D};
    bool scratchWritesIgnored{};                 // a write to a SCRATCH register does not arrive
    std::optional<std::uint32_t> deafSector{};   // flash offset of a sector that takes nothing
    bool                         vectorTaken{true};   // false: a BOOTDIS flag - no watchdog vector
    bool                         debugSurvivesReset{true};
    /// DHCSR polls of a running core the boot path takes from the reset to the vector or the old firmware (not
    /// documented). A core halted in them is at the reset vector's address with no salt yet; let go there, it goes on
    /// booting. 0: the reset ends with the boot path done (for tests that look at the chip right behind a reset).
    unsigned bootPolls{};
    /// A halt from outside in the boot path ends it in the ROM's NMI/HardFault handler (targets/Rp2350Flash.hpp, step
    /// 6: seen on a chip, at the boot path's TRNG check; which halts do it is not documented, so here every one does).
    bool          bootHaltFaults{};
    bool          secureAtVector{true};
    unsigned      watchdogPolls{50};    // running polls until an enabled watchdog bites
    std::uint32_t mspLimitAtVector{};   // MSPLIM_S the boot path leaves (not documented)
    std::uint32_t ipsrAtVector{};       // the exception the core is found in at the vector
    std::uint32_t
         translationAtVector{};   // an XIP address translation the boot path leaves (bytes)
    bool flushIgnored{};          // flash_flush_cache returns, the cache stays
    /// Bus accesses (bytes) after a FRCE_OFF write until PSM DONE follows it, for the blocks it forces off and for
    /// those it lets go (DONE: "Is the subsystem ready?", Table 565; how long a block takes is not documented).
    /// Core 1 runs until its DONE bit is 0; an SRAM bank whose DONE bit is 0 drops writes (what an access to a bank
    /// held in reset does is not documented either).
    unsigned psmOffAccesses{};
    unsigned psmOnAccesses{};

    /// Who of the old firmware writes the first SRAM word (the stub) while it runs: core 1 unless forced off, the DMA
    /// unless in reset; or the ROM's boot path before it takes the vector.
    enum class StubWriter : std::uint8_t { none, core1, dma, bootPath };
    StubWriter stubWriter{StubWriter::none};

    /// DMA channel 0 (12.6.10): a trigger copies after dmaAccesses bus accesses; injected: a read error (READ_ERROR and
    /// AHB_ERROR, the channel halted), a channel that never ends, a DMA that never comes out of reset, a trigger the
    /// channel does not take (no flag: BUSY 0, the live count and the addresses as they were).
    unsigned dmaAccesses{3};
    bool     dmaReadError{};
    bool     dmaNeverEnds{};
    bool     dmaStaysInReset{};
    bool     dmaIgnoresTrigger{};
    /// [assumed: dma-tail] Looks at the channel that find its last transfer still in flight: READ_ADDR at the end and
    /// TRANS_COUNT 0 while BUSY stays and the last word is neither written nor sniffed yet (BUSY "low when the last
    /// transfer of that sequence completes", Table 1259). This many runs of the channel (one a register access).
    unsigned dmaBusyTail{};
    /// [assumed: sha-sum-late] CSR reads behind a block's digest that still show SUM_VLD 0, with SUM0..7 reading 0
    /// (12.13: SUM "valid when SUM_VLD").
    unsigned shaSumLate{};

    using Nanoseconds = std::chrono::duration<std::uint64_t, std::nano>;
    using Picoseconds = std::chrono::duration<std::uint64_t, std::pico>;

    /// The chip's time: asked whenever a clock matters (DWT_CYCCNT, a routine's or a copy's duration). Not set: time
    /// stands still - the cycle counter too.
    std::function<Nanoseconds()> time{};

    /// The clock registers (CLOCKS Tables 588-593, ROSC Tables 639, 643, 644), each as it reads.
    struct Clocks {
        std::uint32_t roscDiv{0xAA08};          // DIV: 0xaa00 + div
        std::uint32_t roscPhase{0x8};           // PHASE: ENABLE, SHIFT 0
        std::uint32_t roscFreqA{};              // FREQA: the drive strengths and DSx_RANDOM
        std::uint32_t clkRefCtrl{};             // SRC rosc_clksrc_ph
        std::uint32_t clkRefDiv{0x0001'0000};   // INT 1
        std::uint32_t clkSysCtrl{0x40};         // AUXSRC rosc_clksrc, SRC clk_ref
        std::uint32_t clkSysDiv{0x0001'0000};   // INT 1
        bool          operator==(Clocks const&) const = default;
    };

    /// What an A2 is found with at the watchdog vector: clk_sys from clk_ref, the oscillator divided by 8, no
    /// randomisation (read on one chip; 8.1.2.2).
    static constexpr Clocks a2Clocks() { return Clocks{}; }

    /// What an A3 or later is found with: "enable randomisation by default, and the bootrom quadruples the ROSC base
    /// frequency by reducing DIV to 2" (8.3.1, Note), clk_sys on the oscillator itself and clk_ref divided (C.2.2).
    static constexpr Clocks a3Clocks() {
        return Clocks{.roscDiv    = 0xAA02,
                      .roscFreqA  = 0x88,
                      .clkRefDiv  = 0x0005'0000,
                      .clkSysCtrl = 0x41};
    }

    Clocks clocksAtReset{
      a2Clocks()};   // what the chip's reset and the boot path up to the vector leave
    Clocks clocks{a2Clocks()};
    /// The ring oscillator before its divider. A test may change it at any time (drift, randomisation).
    Kvasir::Units::Hertz roscHz{Kvasir::Units::hertz(86'800'000)};
    Kvasir::Units::Hertz highestClkRef{};
    Kvasir::Units::Hertz highestClkSys{};
    unsigned             div1WithShift{};   // DIV 1 written while PHASE.SHIFT was not 0 (Table 644)
    unsigned auxGlitches{};   // AUXSRC changed while clk_sys ran from the auxiliary mux (8.1.3.2)
    unsigned badClockWrites{};   // a ROSC write without its password
    std::vector<std::uint32_t>
      clockWrites{};   // the addresses of the clock registers written, in their order
    std::optional<std::uint32_t> clockWriteIgnored{};   // a clock register that keeps what it holds
    std::function<void(std::uint32_t)>
      onClockWrite{};   // behind each write of a clock register: its address
    /// At each trigger of DMA channel 0, before it reads anything: its READ_ADDR and CTRL_TRIG (a test changes the
    /// read path for one sequence).
    std::function<void(std::uint32_t, std::uint32_t)> onDmaTrigger{};
    std::uint32_t powmanState{};   // STATE.CURRENT (Table 524): bit 1 SRAM0, bit 0 SRAM1, 1 = down
    /// The ROM's RXDELAY behind a read mode routine (read on one chip as 2 / 0 at divisors 2, 3, 4 in every mode).
    std::uint32_t romXipRxDelay{2};
    std::uint32_t romDirectRxDelay{0};
    /// When set: M0_TIMING's CLKDIV and RXDELAY (bits 10:0) as this ROM leaves them behind a read mode routine
    /// called with the divisor given - a ROM that writes something else than was asked for.
    std::function<std::uint32_t(std::uint32_t)> romXipTiming{};
    /// The same for DIRECT_CSR's CLKDIV and RXDELAY (bits 31:22).
    std::function<std::uint32_t(std::uint32_t)> romDirectTiming{};
    /// Reads of CLK_SYS_SELECTED that still show the old source behind a change of CLK_SYS_CTRL.SRC (the glitchless
    /// mux takes cycles of both clocks, 8.1.3.2), and divider writes that came before it showed the new one.
    unsigned selectedPolls{};
    unsigned dividerWritesInSwitch{};
    /// Direct mode's serial interface busy (DIRECT_CSR.BUSY, Table 1403): reads of DIRECT_CSR for which it shows
    /// BUSY behind each byte written to DIRECT_TX - what comes back is in DIRECT_RX only after them -, and behind
    /// direct mode's enable (an XIP transfer under way); a DIRECT_RX read that found it empty, a DIRECT_TX write
    /// before the interface was idle behind the enable.
    unsigned directBusyPolls{};
    unsigned directBusyAtEnable{};
    /// DIRECT_CSR reads for which a clocked byte is not in DIRECT_RX yet although BUSY reads 0 already: whether the
    /// two flags can be apart on the chip is not stated (Table 1403) [assumed: direct-mode]
    unsigned      directRxLatePolls{};
    unsigned      directRxUnderflows{};
    unsigned      directTxBeforeIdle{};
    std::uint32_t m0Timing{0x4000'0004};    // Table 1406's reset value
    std::uint32_t directCsr{0x0180'0000};   // Table 1403's: CLKDIV 6
    unsigned      xipSampleErrors{};        // XIP bytes sampled wrong (window, hold, SCK)
    unsigned      directSampleErrors{};     // direct mode bytes sampled wrong
    /// XIP reads come back wrong while clk_sys is above this (a board the datasheet's windows do not describe).
    std::optional<Kvasir::Units::Hertz> readsWrongAbove{};

    /// The flash part: its JEDEC id (9Fh; W25Q16JV-IQ: EFh 40h 15h), status register 2 (QE bit 1, SUS bit 7), status
    /// reads that still show BUSY (an erase the old firmware started), a part that stays BUSY, resumes taken (7Ah).
    std::array<std::uint8_t, 3> jedecId{0xEF, 0x40, 0x15};
    std::uint8_t                partStatus2{0x02};
    unsigned                    partBusyReads{};
    bool                        partBusyForever{};
    unsigned                    partResumeBusyReads{2};
    unsigned                    partResumes{};
    unsigned                    partResumeCommands{};   // 7Ah frames, taken or not
    bool                        partResumeIgnored{};    // a part that stays suspended
    unsigned                    partStatusReads{};
    unsigned ignoredWhileBusy{};   // erase or program calls a BUSY or suspended part did not take
    unsigned partIdReads{};        // 9Fh frames a part that was not BUSY answered
    /// [assumed] A part on which 35h is not Read Status Register-2 (W25Q16JV / W25Q32JV / W25Q128JV, "Instructions")
    /// but an instruction that takes it out of serial command state: from then on it understands no serial
    /// instruction (partLeftSerial) - no read, no erase, no program -, and no reset of the chip brings it back.
    bool part35hLeavesSerial{};
    bool partLeftSerial{};
    /// fR: 03h (W25Q16JV AC Electrical Characteristics).
    Kvasir::Units::Hertz partReadMost{Kvasir::Units::hertz(50'000'000)};

    /// When set (and `time`): how long a routine lasts by the chip's clock, instead of routinePolls; a DMA copy
    /// then lasts its bytes' time too. typicalTime() is a W25Q's.
    std::function<Nanoseconds(Routine, std::array<std::uint32_t, 4> const&)> routineTime{};

    /// fR / FR of the part: 03h and every other read (usePart).
    Kvasir::Units::Hertz partFastReadMost{Kvasir::Units::hertz(104'000'000)};

    /// The part's row (SimFlashPart.hpp): its erase and program times. usePart() sets the id, the size and QE with it.
    FlashPart part{FlashParts::w25q16jvIq};
    PartPace  partPace{PartPace::typical};
    /// A test's own time for an erase command at an offset (nullopt: the row's).
    std::function<std::optional<Nanoseconds>(std::uint8_t, std::uint32_t)> commandTime{};
    /// A 20h on a sector that reads all FFh lasts this when set (a chip: 1.38 ms; the datasheet has no such row).
    std::optional<Nanoseconds> blankSectorErase{};

    void usePart(FlashPart const& row) {
        part    = row;
        jedecId = row.id;
        flash.assign(row.bytes, 0xFF);
        partStatus2
          = static_cast<std::uint8_t>((partStatus2 & ~0x02U) | (row.qeFixed ? 0x02U : 0U));
        partReadMost     = row.readMost;
        partFastReadMost = row.fastReadMost;
    }

    /// A routine's time behind this chip's clocks at the part's pace: an erase the sum of the commands the ROM sends
    /// (romEraseCommands) and 400 SCK periods, a program tPP and 2080 SCK periods a page (the command, the address
    /// and 256 bytes), any other routine 400 SCK periods.
    [[nodiscard]] Nanoseconds partTime(Routine              which,
                                       std::array<std::uint32_t,
                                                  4> const& args) const {
        return routineTimeAt(which, args, partPace, true);
    }

    /// The same at the row's typical times, the test's command times and blank sectors left out.
    [[nodiscard]] Nanoseconds typicalTime(Routine              which,
                                          std::array<std::uint32_t,
                                                     4> const& args) const {
        return routineTimeAt(which, args, PartPace::typical, false);
    }

    [[nodiscard]] Kvasir::Units::Hertz clkRef() const {
        std::uint64_t const out = (clocks.clkRefCtrl & 3U) == 0 ? roscOut() : 0U;
        return Kvasir::Units::hertz(
          static_cast<std::uint32_t>(out / intOf(clocks.clkRefDiv, 0xFFU)));
    }

    [[nodiscard]] Kvasir::Units::Hertz clkSys() const {
        std::uint64_t source = 0;
        if((clocks.clkSysCtrl & 1U) == 0) {
            source = clkRef().numerical_value_in(mp_units::si::hertz);
        } else if(((clocks.clkSysCtrl >> 5U) & 7U) == 2U) {
            source = roscOut();
        }
        return Kvasir::Units::hertz(
          static_cast<std::uint32_t>(source / intOf(clocks.clkSysDiv, 0xFFFFU)));
    }

    /// The oscillator such that the chip is found with clk_sys at `hertz` (the arrangement of clocksAtReset).
    void setBootClock(Kvasir::Units::Hertz hertz) {
        std::uint64_t const sys = hertz.numerical_value_in(mp_units::si::hertz);
        std::uint64_t const ref
          = (clocksAtReset.clkSysCtrl & 1U) == 0 ? intOf(clocksAtReset.clkRefDiv, 0xFFU) : 1U;
        roscHz = Kvasir::Units::hertz(
          static_cast<std::uint32_t>(sys * ref * roscDivisor(clocksAtReset.roscDiv)));
    }

    /// An A3 or later (a3Clocks()), found with clk_sys at `hertz`.
    void makeA3(Kvasir::Units::Hertz hertz) {
        clocksAtReset = a3Clocks();
        clocks        = clocksAtReset;
        rom_[0x13]    = 0x03;
        setBootClock(hertz);
    }

    // ---- what it counts and holds
    std::vector<std::uint8_t>    flash;
    std::vector<std::uint8_t>    sram;
    std::array<std::uint32_t, 8> scratch{};
    std::uint32_t                watchdogCtrl{0x0700'0000};
    std::uint32_t                wdsel{};
    std::uint32_t                resetMask{0x1FFF'FFFF};   // RESETS.RESET: every block held
    std::uint32_t                auxCtrl{};
    std::uint32_t                frceOff{};       // PSM FRCE_OFF
    std::uint32_t                powmanWdsel{};   // its four fields
    std::uint32_t                frceOffAtTrigger{};
    std::uint32_t                powmanWdselAtTrigger{};
    std::uint32_t                stateResetFlags{};   // the last bootrom_state_reset's argument
    unsigned                     bootHangs{};         // RP2350-E19
    unsigned coreResetHolds{};   // RP2350-E19: core 0's reset held (afterCoreReset)
    unsigned frceOffWrites{};    // of FRCE_OFF and its clear alias
    unsigned chipResets{};
    unsigned bites{};
    unsigned heldResets{};   // triggers without the tick: the reset that never ends
    unsigned
      tickCyclesWhileRunning{};   // WATCHDOG_CYCLES written while the tick ran (8.5: stop it first)
    unsigned             bootHalts{};   // halts that found the core in the boot path
    std::uint32_t        wdselAtTrigger{};
    bool                 auxAtTrigger{};
    std::vector<Routine> calls{};
    /// R0-R3 of each call, beside `calls`.
    std::vector<std::array<std::uint32_t, 4>> callArgs{};
    unsigned                          unmaskedCalls{};   // a routine started with PRIMASK clear
    unsigned                          refusedCalls{};    // called before what they need: no effect
    unsigned                          faults{};          // the core stalled in a fault instead
    unsigned                          erases{};          // sector erases the flash made
    std::map<std::uint32_t, unsigned> sectorErases{};
    unsigned                          pagePrograms{};
    unsigned                          stateResets{};
    bool                              connected{};
    bool                              serial{};
    bool                              xipReadable{};
    std::uint32_t xipClkdiv{};   // the last read mode's divisor: 12 by flash_enter_cmd_xip
    unsigned      dmaCopies{};   // copies the DMA finished
    // ---- step 2's models: what they count and hold
    std::vector<EraseCommand> eraseLog{};      // every erase command the part received, in order
    unsigned                  blockErases{};   // D8h
    unsigned                  halfErases{};    // 52h
    unsigned unknownEraseCommands{};           // a command the part does not know: nothing erased
    unsigned cutErases{};                      // erase calls cut in the middle (interrupt())
    // pages where a byte that programs cells (not FFh) landed on a byte that did not read FFh before; FFh written
    // over a programmed byte programs no cell and is not counted [assumed: ff-reprogram]
    unsigned      pagesOverUnerased{};
    std::uint32_t m0Rfmt{0x0000'1000};    // Table 1407's reset value: an 8-bit serial prefix
    std::uint32_t m0Rcmd{0x0000'A003};    // Table 1408's: PREFIX 03h, SUFFIX A0h
    unsigned      dmaSequences{};         // sequences channel 0 finished (any target)
    Nanoseconds   lastDmaTime{};          // the last triggered sequence's time by the chip's clock
    unsigned      shaBlocks{};            // 512-bit blocks the SHA-256 core digested
    unsigned      shaDroppedWrites{};     // WDATA writes it dropped (not ready, mixed sizes)
    unsigned      ramWritesInRoutine{};   // SRAM bytes the debugger wrote while a routine ran
    unsigned      stagedFlips{};
    unsigned      noImageBoots{};   // boots that found no image (bootLooksForImage)
    // ---- step 2's injections
    std::optional<Routine>
      faultingRoutine{};   // ends half done in a fault (the core stalls in the ROM's handler)
    std::optional<std::uint32_t>
      programmedWrong{};   // a flash offset whose byte a program gets wrong (bit 0)
    std::optional<std::uint32_t>
      stagedFlip{};   // an SRAM address whose next bus write arrives with bit 0 flipped
    std::optional<std::uint8_t>
         constantReadCommand{};       // reads under this M0_RCMD prefix return FFh, all of them
    bool fastReadsWrong{};            // and so do the reads under every prefix but 03h's
    bool shaDreqNever{};              // the SHA-256 block asks the DMA for nothing
    bool ramWritesFaultInRoutine{};   // an SRAM write from the bus faults while a routine runs
    bool
      bootLooksForImage{};   // no vector taken: the ROM boots only an image it finds (else stays in the ROM)
    /// A read bit's round trip, pads and the flash's tCLQV (Table 1401): a sample window shorter than it reads a
    /// wrong bit. A zero round trip: that part of the timing is not modelled (the hold rule and the part's read
    /// frequency always are).
    Picoseconds qspiRoundTrip{};

    /// DIRECT_CSR.RXDELAY takes no write of the debugger: 0 whatever is written.
    bool directDelayStuck{};

    /// The XIP window's sample point behind the launch: (CLKDIV + RXDELAY) / 2 clk_sys periods (12.14.3.1).
    [[nodiscard]] Picoseconds sampleWindow() const {
        return windowOf(m0Timing & 0xFFU, (m0Timing >> 8U) & 7U);
    }

    /// Direct mode's (DIRECT_CSR's CLKDIV and RXDELAY).
    [[nodiscard]] Picoseconds directWindow() const {
        return windowOf((directCsr >> 22U) & 0xFFU, directCsr >> 30U);
    }

    Ram  unused{0, 0};
    Core core{unused};

    explicit Rp2350Chip(std::size_t flashBytes = std::size_t{2} * 1024 * 1024)
      : flash(flashBytes,
              0xFF)
      , sram(sramEnd - sramBase,
             0)
      // the old firmware runs (run_'s default): the chip booted it before the test, took every block out of
      // reset and set the salt
      , resetMask{0}
      , salt_{true} {
        table            = defaultTable();
        core.resetVector = 0x0000'0100;
        core.onRun       = [this] { run(core.registers[15]); };
        core.onPoll      = [this] { tick(); };
        core.onReset     = [this] { afterCoreReset(); };
        core.cycleCount  = [this] {
            countCycles();
            return static_cast<std::uint32_t>(cycles_);
        };
        buildRom();
        core.registers[15] = firmwarePc;
    }

    /// The table as the ROM has it: our routines in the formats the real one uses (RISC-V + Arm Secure for
    /// bootrom_state_reset, "shared" for the flash routines), among entries of other kinds.
    static std::vector<Entry> defaultTable() {
        auto const ptr = [](Routine r) { return static_cast<std::uint16_t>(entryOf(r) | 1U); };
        return {
          {code('X', 'R'),0x0001,                                             {0x0001}                          }, // RISC-V only
          {code('G', 'S'), 0x0014,                                     {0x0E01, 0x0E41}}, // Arm Secure + Non-secure
          {code('S', 'R'), 0x0005,                   {0x2001, ptr(Routine::stateReset)}},
          {code('F', 'D'), 0x0040,                                             {0x0800}}, // data
          {code('I', 'F'), 0x0007, {0x0001, 0x0002, ptr(Routine::connectInternalFlash)}},
          {code('X', 'N'), 0x0010,                                             {0x0E81}}, // Non-secure only
          {code('E', 'X'), 0x0007,              {0x0003, 0x0004, ptr(Routine::exitXip)}},
          {code('R', 'A'), 0x0007,    {0x0005, 0x0006, ptr(Routine::resetAddressTrans)}},
          {code('C', 'X'),
           0x000F,  {0x0007, 0x0008, ptr(Routine::enterCmdXip), 0x0000}                }, // 32-bit pointer
          {code('F', 'C'), 0x0007,           {0x0009, 0x000A, ptr(Routine::flushCache)}},
          {code('R', 'E'), 0x0007,           {0x000B, 0x000C, ptr(Routine::rangeErase)}},
          {code('F', 'O'), 0x0017,                     {0x000D, 0x000E, 0x0F01, 0x0F41}}, // shared + Non-secure
          {code('R', 'P'), 0x0007,         {0x000F, 0x0010, ptr(Routine::rangeProgram)}},
          {code('X', 'M'), 0x0007,    {0x0011, 0x0012, ptr(Routine::selectXipReadMode)}},
        };
    }

    /// The ROM's bytes from `table`: the header of Table 464, the table at tableAt, a zero code behind it.
    void buildRom() {
        rom_.assign(romEnd, 0);
        auto const half = [this](std::uint32_t at, std::uint16_t v) {
            rom_[at]      = static_cast<std::uint8_t>(v);
            rom_[at + 1U] = static_cast<std::uint8_t>(v >> 8U);
        };
        rom_[0x10] = 'M';
        rom_[0x11] = 'u';
        rom_[0x12] = 0x02;
        rom_[0x13] = 0x02;   // version: A2
        half(0x14, static_cast<std::uint16_t>(tableAt));
        half(0x16, 0x0E01);
        half(0x18, 0x0E21);
        std::uint32_t at = tableAt;
        for(auto const& e : table) {
            half(at, e.code);
            half(at + 2U, e.flags);
            at += 4U;
            for(auto const h : e.content) {
                half(at, h);
                at += 2U;
            }
        }
        half(at, 0);
    }

    void removeEntry(std::uint16_t which) {
        std::erase_if(table, [which](Entry const& e) { return e.code == which; });
        buildRom();
    }

    void setRomByte(std::uint32_t at,
                    std::uint8_t  value) {
        rom_[at] = value;
    }

    /// Cached lines that no longer match the flash.
    [[nodiscard]] bool cacheStale() const {
        for(CacheWay const& way : cache_) {
            if(!way.valid) { continue; }
            for(unsigned i = 0; i < 8; ++i) {
                if(flash[translated(way.line - xipCached + i)] != way.bytes[i]) { return true; }
            }
        }
        return false;
    }

    /// Whether the line of `address` (in the cached window) is in the cache.
    [[nodiscard]] bool cached(std::uint32_t address) const {
        return lineIndex(address & ~7U).has_value();
    }

    [[nodiscard]] std::size_t cachedLines() const {
        return static_cast<std::size_t>(
          std::count_if(cache_.begin(), cache_.end(), [](CacheWay const& w) { return w.valid; }));
    }

    /// Would the boot ROM find an image in the flash as it is now: a valid block loop that starts in the first 4 kB
    /// and holds an executable IMAGE_DEF (5.1.5.1: header ffffded3h, items to the LAST item that carries their size,
    /// a link, footer ab123579h; 5.1.5.2: the links close a loop, the first block lowest; 5.9.1: an IMAGE_DEF at
    /// most 384 bytes; Tables 492, 493: first item 42h, image type 1 EXE). Signatures, partition tables and A/B slots
    /// are not modelled.
    [[nodiscard]] bool flashBoots() const {
        for(std::uint32_t at = 0; at + 4U <= imageSearchBytes && at + 4U <= flash.size(); at += 4U)
        {
            if(flashWord(at) == 0xFFFF'DED3U && loopHoldsImage(at)) { return true; }
        }
        return false;
    }

    /// The boot path found no image and stays in the ROM (bootLooksForImage).
    [[nodiscard]] bool foundNoImage() const { return run_ == Run::noImage; }

    /// A word on the bus as the debugger reads it (four byte reads; a register latched at its first).
    std::optional<std::uint32_t> read32(std::uint32_t address) {
        std::uint32_t v = 0;
        for(std::uint32_t b = 0; b < 4; ++b) {
            auto const byte = readByte(address + b);
            if(!byte) { return std::nullopt; }
            v |= std::uint32_t{*byte} << (8U * b);
        }
        return v;
    }

    bool write32(std::uint32_t address,
                 std::uint32_t value) {
        for(std::uint32_t b = 0; b < 4; ++b) {
            if(!writeByte(address + b, static_cast<std::uint8_t>(value >> (8U * b)))) {
                return false;
            }
        }
        return true;
    }

    /// For the sim's own tests: the state a flashing debugger's open() leaves, reached by its calls - core 0 halted
    /// at a BKPT at `stub` (a `b .` behind it), debug on, PRIMASK set, MSP at `stack`, the old firmware's bus managers
    /// gone, DMA and SHA-256 out of reset, then bootrom_state_reset(5), connect_internal_flash, flash_exit_xip,
    /// flash_reset_address_trans, flash_select_xip_read_mode(0, 4), flash_flush_cache.
    void enterStub(std::uint32_t stub  = 0x2000'2000,
                   std::uint32_t stack = 0x2000'2800) {
        stub_  = stub;
        stack_ = stack;
        for(auto const [at, half] :
            std::array{
              std::pair{     stub,         Kvasir::Swd::Thumb::bkpt},
              std::pair{stub + 2U, Kvasir::Swd::Thumb::branchToSelf}
        })
        {
            sram[at - sramBase]      = static_cast<std::uint8_t>(half);
            sram[at - sramBase + 1U] = static_cast<std::uint8_t>(half >> 8U);
        }
        core.debugEnabled  = true;
        core.halted        = true;
        run_               = Run::halted;
        salt_              = true;
        core1Firmware_     = false;
        dmaFirmware_       = false;
        core.registers[20] = 1;   // PRIMASK
        core.registers[15] = stub;
        resetMask &= ~((1U << 2U) | (1U << 17U));
        sha_ = {};
        static_cast<void>(callRoutine(Routine::stateReset, {5, 0, 0, 0}));
        static_cast<void>(callRoutine(Routine::connectInternalFlash, {}));
        static_cast<void>(callRoutine(Routine::exitXip, {}));
        static_cast<void>(callRoutine(Routine::resetAddressTrans, {}));
        static_cast<void>(callRoutine(Routine::selectXipReadMode, {0, 4, 0, 0}));
        static_cast<void>(callRoutine(Routine::flushCache, {}));
    }

    /// A routine called as the debugger calls it from the stub (enterStub): R0-R3, LR at the stub's BKPT, MSP, the
    /// Thumb bit, the core let go at its entry. Not waited for.
    void startRoutine(Routine       which,
                      std::array<std::uint32_t,
                                 4> args) {
        for(std::size_t i = 0; i < 4; ++i) { core.registers[i] = args[i]; }
        core.registers[14]   = stub_ | 1U;
        core.registers[msp]  = stack_;
        core.registers[xpsr] = Kvasir::Swd::Thumb::epsrT;
        core.registers[15]   = entryOf(which);
        core.halted          = false;
        run(entryOf(which));
    }

    /// The same, polled (each poll one DHCSR poll's worth of time: duringRoutine) until the core is halted at the
    /// stub again: true; false when it ended anywhere else or `pollsMost` polls were not enough.
    bool callRoutine(Routine       which,
                     std::array<std::uint32_t,
                                4> args,
                     unsigned      pollsMost = 1'000'000) {
        startRoutine(which, args);
        for(unsigned poll = 0; poll < pollsMost; ++poll) {
            if(core.halted) { return core.registers[15] == stub_; }
            if(run_ != Run::routine) { return false; }
            tick();
        }
        return core.halted && core.registers[15] == stub_;
    }

    [[nodiscard]] bool routineRunning() const { return routine_.has_value(); }

    /// The core runs the old firmware (the vector was not taken).
    [[nodiscard]] bool runsFirmware() const { return run_ == Run::firmware; }

    /// The core halted (by itself or from outside).
    [[nodiscard]] bool coreHalted() const { return core.halted; }

    /// The routine under way stops half done and the chip is reset, as by a watchdog that bit or a reset line.
    void interrupt() {
        if(routine_) {
            apply(*routine_, true);
            routine_.reset();
        }
        watchdogReset();
    }

    /// A chip-level reset (the reset line, the debug port's reset request): interrupt(), the reset that never ended
    /// ended and the watchdog's tick stopped (seen behind both on an A2: TICKS WATCHDOG_CTRL 0).
    void chipLevelReset() {
        frceOff    = 0;   // the PSM's own registers reset with the chip (Table 563: reset 0)
        held_      = false;
        tickCtrl   = 0;
        tickCycles = 0;
        interrupt();
    }

    /// A watchdog trigger without the tick put the chip into a reset that does not end (tickCtrl).
    [[nodiscard]] bool held() const { return held_; }

    [[nodiscard]] bool tickRuns() const { return (tickCtrl & 1U) != 0 && tickCycles != 0; }

    // ---- the Bus -----------------------------------------------------------------------------------------------
    std::optional<std::uint8_t> readByte(std::uint32_t address) {
        countCycles();
        psmRuns();
        oldFirmwareRuns();
        dmaRuns();
        if(held_) { return std::nullopt; }
        if(faultsAt && faultsAt(address, false)) { return std::nullopt; }
        if(address >= 0xE000'0000U) { return core.readByte(address); }
        if(address < romEnd) { return rom_[address]; }
        if(address >= sramBase && address < sramEnd) { return sram[address - sramBase]; }
        if(address >= xipCached && address < xipCached + xipWindowBytes) {
            return xipRead(address, true);
        }
        if(address >= xipUncached && address < xipUncached + xipWindowBytes) {
            return xipRead(address - xipUncached + xipCached, false);
        }
        if(address >= xipUntranslated && address < xipUntranslated + xipWindowBytes) {
            return xipAnswers()
                   ? std::optional{sampled(flash[(address - xipUntranslated) % flash.size()])}
                   : std::nullopt;
        }
        if((address & 3U) == 0) { latched_ = readRegister(address); }
        if(!latched_) { return std::nullopt; }
        return static_cast<std::uint8_t>(*latched_ >> (8U * (address & 3U)));
    }

    bool writeByte(std::uint32_t address,
                   std::uint8_t  value) {
        countCycles();
        psmRuns();
        oldFirmwareRuns();
        dmaRuns();
        if(held_) { return false; }
        if(faultsAt && faultsAt(address, true)) { return false; }
        if(address >= 0xE000'0000U) { return core.writeByte(address, value); }
        if(address >= sramBase && address < sramEnd) {
            if(routine_) {
                if(ramWritesFaultInRoutine) { return false; }
                ++ramWritesInRoutine;
            }
            if(stagedFlip == address) {
                value ^= 0x01U;
                ++stagedFlips;
                stagedFlip.reset();
            }
            if((psmDone_ & (1U << (10U + sramBank(address)))) != 0) {
                sram[address - sramBase] = value;
            }
            return true;
        }
        if(address < 0x4000'0000U) { return false; }   // ROM, XIP: no writes
        if((address & 3U) == 0) { pending_ = 0; }
        pending_ |= std::uint32_t{value} << (8U * (address & 3U));
        return (address & 3U) != 3U || writeRegister(address & ~3U, pending_);
    }

    [[nodiscard]] std::uint32_t sramWord(std::uint32_t address) const {
        std::uint32_t v = 0;
        for(unsigned b = 0; b < 4; ++b) {
            v |= std::uint32_t{sram[address - sramBase + b]} << (8U * b);
        }
        return v;
    }

    /// The watchdog's reset (its trigger, its bite): every stage but the debug state (PSM WDSEL as the flashing sets
    /// it), the boot path behind it.
    void watchdogReset() {
        ++chipResets;
        core1Firmware_ = false;
        dmaFirmware_   = false;
        translation_   = 0;
        psmDone_       = ~frceOff & 0x01FF'FFFFU;   // the reset's sequence ran to its end
        psmOffLeft_    = 0;
        psmOnLeft_     = 0;
        if(!debugSurvivesReset) {
            core.debugEnabled = false;
            core.demcr        = 0;
        }
        // a routine that hung (neverReturns) has done half its work by the reset that ends it: the pages or erase
        // commands it sent before it stopped stay in the part [assumed: hang-half]
        if(routine_ && neverReturns == routine_->which) { apply(*routine_, true); }
        routine_.reset();
        connected   = false;
        serial      = false;
        xipReadable = false;
        resetMask   = 0x1FFF'FFFF;
        auxCtrl     = 0;
        dma_        = {};
        // CLOCKS, ROSC and the QMI are stages of the sequence (Table 564; 7.4.1): as the boot path leaves them
        clocks       = clocksAtReset;
        m0Timing     = 0x4000'0004;
        directCsr    = 0x0180'0000;
        directFrame_ = {};
        directRx_.clear();
        directComing_.clear();
        directBusy_       = 0;
        directLate_       = 0;
        directEnableBusy_ = 0;
        selectedLeft_     = 0;
        m0Rfmt            = 0x0000'1000;
        m0Rcmd            = 0x0000'A003;
        sha_              = {};
        sniffCtrl_        = 0;
        sniffData_        = 0;
        clearCache();
        chipResetting_ = true;
        core.endHold();
        core.reset();   // the boot path: afterCoreReset()
        chipResetting_ = false;
        if(onChipReset) { onChipReset(); }
    }

private:
    enum class Run : std::uint8_t {
        firmware,
        booting,
        spinning,
        faulted,
        routine,
        halted,
        lost,
        noImage
    };

    // One line of the XIP cache (4.4.1): its downstream address, 8 bytes, when it was last used.
    struct CacheWay {
        bool                        valid{};
        std::uint32_t               line{};
        std::array<std::uint8_t, 8> bytes{};
        std::uint64_t               used{};
    };

    static constexpr std::uint32_t cacheSets = 1024;   // 16 kB / 8-byte lines / 2 ways

    // The SHA-256 accelerator's state (12.13).
    struct Sha {
        bool          bswap{true};
        std::uint32_t dmaSize{2};
        bool          error{};
        bool          sumValid{true};
        Sha256::State h{};   // SUM0..7: reset 0 (Tables 1392-1399), H(0) behind START
        Sha256::Block block{};
        unsigned      words{};
        std::uint32_t shift{};   // the bus interface's 32-bit shift register (12.13.3)
        unsigned      shiftBytes{};
        bool          digesting{};
        Nanoseconds   readyAt{};
    };

    std::vector<CacheWay> cache_ = std::vector<CacheWay>(std::size_t{2} * cacheSets);
    std::uint64_t         cacheUse_{};
    Sha                   sha_{};
    std::uint32_t         sniffCtrl_{};
    std::uint32_t         sniffData_{};   // the result register, before OUT_REV / OUT_INV
    std::uint32_t         stub_{0x2000'2000};
    std::uint32_t         stack_{0x2000'2800};

    struct Running {
        Routine                      which{};
        unsigned                     polls{};
        unsigned                     needs{};
        std::array<std::uint32_t, 4> args{};
        std::uint32_t                lr{};
    };

    std::vector<std::uint8_t>      rom_{};
    std::optional<std::uint32_t>   latched_{};
    std::uint32_t                  pending_{};
    std::optional<Running>         routine_{};
    bool                           salt_{};
    bool                           chipResetting_{};
    static constexpr std::uint32_t proc1 = 1U << 24U;       // FRCE_OFF.PROC1, Table 563
    bool                           core1Firmware_{true};    // core 1 runs it
    bool                           dmaFirmware_{true};      // its DMA runs
    std::uint32_t                  psmDone_{0x01FF'FFFF};   // PSM DONE
    unsigned                       psmOffLeft_{};
    unsigned                       psmOnLeft_{};
    std::uint32_t                  translation_{};
    bool                           held_{};   // the reset that never ends

    struct DmaChannel {
        std::uint32_t read{};
        std::uint32_t write{};
        std::uint32_t count{};    // the live counter TRANS_COUNT reads (Table 1258)
        std::uint32_t reload{};   // what a TRANS_COUNT write sets: copied into count by a trigger
        std::uint32_t ctrl{};
        unsigned      left{};   // bus accesses until a triggered copy runs
    };

    DmaChannel dma_{};
    std::optional<std::uint32_t>
                  dmaTailValue_{};   // the last word read, its write still to come (dmaBusyTail)
    unsigned      dmaTailLeft_{};
    unsigned      shaSumLeft_{};
    std::uint64_t cycles_{};
    std::uint64_t
      cyclesRest_{};   // of one, in cycles times nanoseconds                      // clk_sys cycles the core ran with the counter on
    Nanoseconds                cyclesAt_{};       // the time they are counted up to
    std::vector<std::uint8_t>  directFrame_{};    // the bytes sent since the chip select went low
    std::vector<std::uint16_t> directRx_{};       // DIRECT_RX's FIFO
    std::vector<std::uint16_t> directComing_{};   // bytes still being clocked in (directBusyPolls)
    unsigned                   directBusy_{};     // DIRECT_CSR reads that still show BUSY
    unsigned                   directLate_{};   // and those behind them with DIRECT_RX still empty
    unsigned                   directEnableBusy_{};
    unsigned      selectedLeft_{};   // CLK_SYS_SELECTED reads that still show the old source
    std::uint32_t selectedOld_{1};
    Nanoseconds   routineEnds_{};   // routineTime: when the routine under way is over
    Nanoseconds   dmaEnds_{};       // and the copy
    bool          stateResetDone_{};
    Run           run_{Run::firmware};
    unsigned      watchdogCount_{};
    unsigned      bootLeft_{};
    bool          haltSeenInBoot_{};

    // Whether the flash answers a read of its windows: the interface set up, no routine and no direct mode on it.
    [[nodiscard]] bool xipAnswers() const {
        return xipReadable && !(routine_.has_value() && busesQmi(routine_->which))
            && (directCsr & 1U) == 0;
    }

    std::optional<std::uint8_t> xipRead(std::uint32_t address,
                                        bool          cached) {
        if(!xipAnswers()) { return std::nullopt; }
        std::uint32_t const offset = translated(address - xipCached);
        if(!cached) { return sampled(flash[offset]); }
        std::uint32_t const line = address & ~7U;
        auto const          at   = lineIndex(line);
        CacheWay*           way  = at ? &cache_[*at] : nullptr;
        if(way == nullptr) {
            way = &victimFor(line);
            for(unsigned i = 0; i < 8; ++i) {
                way->bytes[i] = sampled(flash[translated(line - xipCached + i)]);
            }
            way->valid = true;
            way->line  = line;
        }
        way->used = ++cacheUse_;
        return way->bytes[address & 7U];
    }

    [[nodiscard]] static std::uint32_t setOf(std::uint32_t line) {
        return (line >> 3U) % cacheSets;
    }

    [[nodiscard]] std::optional<std::size_t> lineIndex(std::uint32_t line) const {
        for(std::size_t w = 0; w < 2; ++w) {
            std::size_t const at = (std::size_t{2} * setOf(line)) + w;
            if(cache_[at].valid && cache_[at].line == line) { return at; }
        }
        return std::nullopt;
    }

    // The way a missing line goes into: an empty one, else the one used longest ago [assumed: xip-cache-lru].
    [[nodiscard]] CacheWay& victimFor(std::uint32_t line) {
        CacheWay& first  = cache_[std::size_t{2} * setOf(line)];
        CacheWay& second = cache_[(std::size_t{2} * setOf(line)) + 1U];
        if(!first.valid) { return first; }
        if(!second.valid) { return second; }
        return first.used <= second.used ? first : second;
    }

    void clearCache() {
        for(CacheWay& way : cache_) { way.valid = false; }
    }

    // The read command the XIP window issues (M0_RCMD's prefix, Table 1408) and its data lanes (M0_RFMT DATA_WIDTH,
    // bits 9:8, Table 1407: 0 single, 1 dual, 2 quad).
    [[nodiscard]] std::uint8_t readCommand() const {
        return static_cast<std::uint8_t>(m0Rcmd & 0xFFU);
    }

    [[nodiscard]] std::uint32_t readLanes() const { return 1U << ((m0Rfmt >> 8U) & 3U); }

    // A byte as the QMI samples it through the XIP window: a part that is BUSY drives nothing (a constant), a
    // sample outside its window, behind the next launch or above the part's read frequency is wrong.
    [[nodiscard]] std::uint8_t sampled(std::uint8_t byte) {
        if(constantReadCommand == readCommand() || (fastReadsWrong && readCommand() != 0x03U)) {
            return 0xFF;
        }
        if(partBusy() || partLeftSerial) { return 0xFF; }
        if(readCommand() == 0xEBU && (partStatus2 & 0x02U) == 0) {
            // QE 0: IO2 and IO3 are /WP and /HOLD (W25Q32JV 6.1, "Quad Enable (QE)"): the bits on those lanes are not
            // the data [assumed: qe-off-reads]
            return static_cast<std::uint8_t>(byte | 0xCCU);
        }
        std::uint32_t const clkdiv  = divisorOf(m0Timing & 0xFFU);
        std::uint32_t const rxdelay = (m0Timing >> 8U) & 7U;
        std::uint64_t const sys     = clkSys().numerical_value_in(mp_units::si::hertz);
        bool const late = qspiRoundTrip != Picoseconds::zero() && sampleWindow() < qspiRoundTrip;
        bool const held = rxdelay > clkdiv;
        bool const fast = sys / clkdiv > (readCommand() == 0x03U ? partReadMost : partFastReadMost)
                                           .numerical_value_in(mp_units::si::hertz);
        bool const board
          = readsWrongAbove && sys > readsWrongAbove->numerical_value_in(mp_units::si::hertz);
        if(!late && !held && !fast && !board) { return byte; }
        ++xipSampleErrors;
        return static_cast<std::uint8_t>(byte ^ 0x01U);
    }

    [[nodiscard]] static std::uint32_t divisorOf(std::uint32_t field) {
        return field == 0 ? 256U : field;
    }

    [[nodiscard]] static std::uint64_t intOf(std::uint32_t div,
                                             std::uint32_t mask) {
        std::uint32_t const field = (div >> 16U) & mask;
        return field == 0 ? std::uint64_t{mask} + 1U : field;
    }

    // ROSC DIV: "0xaa00 + div where div = 0 divides by 256, div = 1-255 divides by div, any other value sets div=256"
    [[nodiscard]] static std::uint64_t roscDivisor(std::uint32_t raw) {
        if((raw & 0xFF00U) != 0xAA00U || (raw & 0xFFU) == 0) { return 256U; }
        return raw & 0xFFU;
    }

    [[nodiscard]] std::uint64_t roscOut() const {
        return roscHz.numerical_value_in(mp_units::si::hertz) / roscDivisor(clocks.roscDiv);
    }

    [[nodiscard]] Picoseconds windowOf(std::uint32_t clkdivField,
                                       std::uint32_t rxdelay) const {
        std::uint64_t const sys
          = std::max<std::uint64_t>(clkSys().numerical_value_in(mp_units::si::hertz), 1U);
        return Picoseconds{(std::uint64_t{divisorOf(clkdivField)} + rxdelay) * 1'000'000'000'000ULL
                           / (2ULL * sys)};
    }

    // One SCK period at `clkdivField` (a CLKDIV field).
    [[nodiscard]] Picoseconds sckPeriod(std::uint32_t clkdivField) const {
        std::uint64_t const sys
          = std::max<std::uint64_t>(clkSys().numerical_value_in(mp_units::si::hertz), 1U);
        return divisorOf(clkdivField) * Picoseconds{std::chrono::seconds{1}} / sys;
    }

    [[nodiscard]] Nanoseconds timeNow() const { return time ? time() : Nanoseconds{}; }

    // DWT_CYCCNT: clk_sys cycles while the core runs with DEMCR.TRCENA and DWT_CTRL.CYCCNTENA (D1.2.59) - what
    // it does in Debug state is not relied on (the writer measures a running core): here it stands still.
    void countCycles() {
        Nanoseconds const now = timeNow();
        namespace Scs         = Kvasir::Swd::Scs;
        bool const counting   = !core.halted && (core.demcr & Scs::demcrTrcEna) != 0
                             && (core.dwtCtrl & Scs::dwtCtrlCycCntEna) != 0;
        if(counting && now > cyclesAt_) {
            // the part of a cycle left over counts on: a host that reads often loses none
            static constexpr auto perSecond
              = static_cast<std::uint64_t>(Nanoseconds{std::chrono::seconds{1}}.count());
            cyclesRest_ += static_cast<std::uint64_t>((now - cyclesAt_).count())
                         * clkSys().numerical_value_in(mp_units::si::hertz);
            cycles_ += cyclesRest_ / perSecond;
            cyclesRest_ %= perSecond;
        }
        cyclesAt_ = now;
        noteClocks();
    }

    void noteClocks() {
        highestClkRef = std::max(highestClkRef, clkRef());
        highestClkSys = std::max(highestClkSys, clkSys());
    }

    [[nodiscard]] bool partBusy() const { return partBusyForever || partBusyReads != 0; }

    // One byte of a direct mode frame: what the part answers to it (05h, 35h, 9Fh), and what a whole command does
    // (7Ah). A BUSY part takes only the status reads.
    [[nodiscard]] std::uint8_t partByte(std::uint8_t sent) {
        directFrame_.push_back(sent);
        std::uint8_t const command = directFrame_.front();
        std::size_t const  at      = directFrame_.size() - 1U;
        if(partLeftSerial) { return 0xFF; }
        if(at == 0) {
            if(command == 0x35U && part35hLeavesSerial) {
                partLeftSerial = true;
                return 0xFF;
            }
            if(command == 0x9FU && !partBusy()) { ++partIdReads; }
            if(command == 0x7AU) { ++partResumeCommands; }
            if(command == 0x7AU && !partBusy() && (partStatus2 & 0x80U) != 0 && !partResumeIgnored)
            {
                partStatus2 &= static_cast<std::uint8_t>(~0x80U);
                partBusyReads = partResumeBusyReads;
                ++partResumes;
            }
            return 0xFF;
        }
        if(command == 0x05U) {
            ++partStatusReads;
            bool const busy = partBusy();
            if(partBusyReads != 0) { --partBusyReads; }
            return busy ? 0x01 : 0x00;
        }
        if(command == 0x35U) { return partStatus2; }
        if(command == 0x9FU && !partBusy()) { return at <= 3U ? jedecId[at - 1U] : 0xFF; }
        return 0xFF;
    }

    // A DIRECT_TX write: the byte goes out, and what comes back is pushed unless NOPUSH (Table 1404).
    void directSend(std::uint32_t value) {
        if((directCsr & 1U) == 0 || (directCsr & (1U << 2U)) == 0) {
            return;
        }   // not enabled, no chip select
        if(directEnableBusy_ != 0) {
            ++directTxBeforeIdle;   // the interface is not the debugger's yet: the byte is lost
            return;
        }
        std::uint8_t        got     = partByte(static_cast<std::uint8_t>(value));
        std::uint32_t const clkdiv  = divisorOf((directCsr >> 22U) & 0xFFU);
        std::uint32_t const rxdelay = directCsr >> 30U;
        bool const late = qspiRoundTrip != Picoseconds::zero() && directWindow() < qspiRoundTrip;
        if(late || rxdelay > clkdiv) {
            ++directSampleErrors;
            got ^= 0x01U;
        }
        directBusy_ += directBusyPolls;
        if((value & (1U << 20U)) == 0 && directRx_.size() + directComing_.size() < 4U) {
            (directBusy_ != 0 ? directComing_ : directRx_).push_back(got);
        }
    }

    // A read of DIRECT_CSR: one poll of what keeps the interface busy; idle, the bytes clocked in are in DIRECT_RX.
    [[nodiscard]] bool directBusyNow() {
        if(directEnableBusy_ != 0) {
            --directEnableBusy_;
            return true;
        }
        if(directBusy_ != 0) {
            --directBusy_;
            if(directBusy_ != 0) { return true; }
            directLate_ = directRxLatePolls;
        }
        if(directLate_ != 0) {
            --directLate_;
            return false;
        }
        directRx_.insert(directRx_.end(), directComing_.begin(), directComing_.end());
        directComing_.clear();
        return false;
    }

    [[nodiscard]] std::uint32_t translated(std::uint32_t offset) const {
        return static_cast<std::uint32_t>((offset + translation_) % flash.size());
    }

    // What the old firmware's other bus managers do while it runs. A core 1 forced off, a DMA put into reset, comes
    // back into the boot ROM / idle: the old firmware's work there is over.
    void oldFirmwareRuns() {
        if((psmDone_ & (1U << 24U)) == 0) { core1Firmware_ = false; }
        if((resetMask & (1U << 2U)) != 0) { dmaFirmware_ = false; }
        bool const core1 = stubWriter == StubWriter::core1 && core1Firmware_;
        bool const dma   = stubWriter == StubWriter::dma && dmaFirmware_;
        if(core1 || dma) { std::fill_n(sram.begin(), 4, std::uint8_t{0}); }
    }

    // One bus access of time for the PSM: DONE follows FRCE_OFF after psmOffAccesses / psmOnAccesses of them.
    void psmRuns() {
        std::uint32_t const ready = ~frceOff & 0x01FF'FFFFU;
        if(psmOffLeft_ == 0) {
            psmDone_ &= ready;
        } else {
            --psmOffLeft_;
        }
        if(psmOnLeft_ == 0) {
            psmDone_ |= ready;
        } else {
            --psmOnLeft_;
        }
    }

    // The bank of an SRAM address, its PSM bit 10 + bank (Table 563): SRAM0-3 and SRAM4-7 word-striped on address bits
    // 3:2 below 0x20080000, SRAM8 and SRAM9 4 KiB each above (2.2.3, Tables 11 and 12).
    static std::uint32_t sramBank(std::uint32_t address) {
        std::uint32_t const offset = address - sramBase;
        if(offset >= 0x8'0000U) { return 8U + ((offset - 0x8'0000U) / 0x1000U); }
        return (offset >= 0x4'0000U ? 4U : 0U) + ((offset >> 2U) & 3U);
    }

    static constexpr std::uint32_t dmaBase = 0x5000'0000;

    [[nodiscard]] bool dmaHeld() const { return (resetMask & (1U << 2U)) != 0; }

    // CTRL_TRIG's bits (Table 1259).
    static constexpr std::uint32_t dmaEn         = 1U << 0U;
    static constexpr std::uint32_t dmaIncrRead   = 1U << 4U;
    static constexpr std::uint32_t dmaIncrWrite  = 1U << 6U;
    static constexpr std::uint32_t dmaBswap      = 1U << 24U;
    static constexpr std::uint32_t dmaSniffEn    = 1U << 25U;
    static constexpr std::uint32_t dmaBusy       = 1U << 26U;
    static constexpr std::uint32_t dmaWriteError = 1U << 29U;
    static constexpr std::uint32_t dmaReadErr    = 1U << 30U;
    static constexpr std::uint32_t dmaAhbError   = 1U << 31U;
    static constexpr std::uint32_t treqSha256    = 54;   // DREQ_SHA256 (Table 1254)
    static constexpr std::uint32_t treqPermanent = 63;

    [[nodiscard]] static std::uint32_t dmaBytes(std::uint32_t ctrl) {
        return 1U << ((ctrl >> 2U) & 3U);
    }

    [[nodiscard]] static std::uint32_t treqOf(std::uint32_t ctrl) { return (ctrl >> 17U) & 0x3FU; }

    [[nodiscard]] bool shaHeld() const { return (resetMask & (1U << 17U)) != 0; }

    // A triggered channel 0 once its accesses (or, with routineTime, its time) are over: every transfer of its
    // sequence - DATA_SIZE bytes read, through BSWAP, seen by the sniffer (SNIFF_EN, the sniffer on and on channel 0),
    // written; READ_ADDR / WRITE_ADDR advanced where INCR_READ / INCR_WRITE say; TREQ 63 unpaced, TREQ 54 a block of
    // the SHA-256 core while it asks (12.13.4), any other TREQ never (no such source here). A
    // bus error halts the channel with its flag (Table 1259); a DREQ that does not come leaves it BUSY.
    void dmaRuns() {
        if((dma_.ctrl & dmaBusy) == 0 || dmaNeverEnds) { return; }
        if(dmaTailValue_ && dmaTailLeft_ != 0) {
            --dmaTailLeft_;
            return;
        }
        if(routineTime) {
            if(timeNow() < dmaEnds_) { return; }
        } else if(dma_.left != 0) {
            --dma_.left;
            return;
        }
        std::uint32_t const size  = dmaBytes(dma_.ctrl);
        std::uint32_t const treq  = treqOf(dma_.ctrl);
        bool const          sniff = (dma_.ctrl & dmaSniffEn) != 0 && (sniffCtrl_ & Sniff::en) != 0
                                 && Sniff::dmachOf(sniffCtrl_) == 0;
        bool const          copy
          = (dma_.ctrl & dmaIncrWrite) != 0 && dma_.write >= sramBase && dma_.write < sramEnd;
        if(treq == treqSha256 ? shaHeld() || shaDreqNever : treq != treqPermanent) {
            return;   // no request: BUSY with its count
        }
        // a transfer's write (and the sniffer's look at it): false on a write error
        auto const land = [this, size, sniff](std::uint32_t value) {
            if(sniff) { sniffData_ = Sniff::feed(sniffData_, sniffCtrl_, value, size); }
            if(!busWrite(dma_.write, value, size)) {
                dma_.ctrl = (dma_.ctrl & ~dmaBusy) | dmaWriteError;
                return false;
            }
            if((dma_.ctrl & dmaIncrWrite) != 0) { dma_.write += size; }
            return true;
        };
        if(dmaTailValue_) {   // the last transfer's write lands now
            std::uint32_t const value = *dmaTailValue_;
            dmaTailValue_.reset();
            if(!land(value)) { return; }
        }
        while(dma_.count != 0) {
            // the DREQ asks for the next block once the core takes data again (12.13.4): the digest before it is over
            // (its 57 cycles are in the sequence's time, dmaTimeOf); how a DMA_SIZE that is not the channel's
            // DATA_SIZE paces it is not modelled
            if(treq == treqSha256) { finishDigest(); }
            auto value = busRead(dma_.read, size);
            if(!value) {
                dma_.ctrl = (dma_.ctrl & ~dmaBusy) | dmaReadErr;
                return;
            }
            if((dma_.ctrl & dmaBswap) != 0 && size > 1U) { *value = byteSwapped(*value, size); }
            bool const tail
              = dma_.count == 1U && dmaBusyTail != 0;   // read, its write still in flight
            if(!tail && !land(*value)) { return; }
            if((dma_.ctrl & dmaIncrRead) != 0) { dma_.read += size; }
            --dma_.count;
            if(tail) {
                dmaTailValue_ = value;
                dmaTailLeft_  = dmaBusyTail;
                return;
            }
        }
        dma_.ctrl &= ~dmaBusy;
        ++dmaSequences;
        if(copy) { ++dmaCopies; }
        if(treq == treqSha256) { finishDigest(); }   // its time is in the sequence's (dmaTimeOf)
    }

    [[nodiscard]] static std::uint32_t byteSwapped(std::uint32_t value,
                                                   std::uint32_t size) {
        std::uint32_t out = 0;
        for(std::uint32_t i = 0; i < size; ++i) {
            out |= ((value >> (8U * i)) & 0xFFU) << (8U * (size - 1U - i));
        }
        return out;
    }

    // A read the DMA makes: SRAM, the ROM, the XIP windows (the cached one through the cache); anything else, or the
    // XIP window while a routine has the QMI (5.4.8.10), a bus error.
    std::optional<std::uint32_t> busRead(std::uint32_t at,
                                         std::uint32_t size) {
        std::uint32_t value = 0;
        for(std::uint32_t b = 0; b < size; ++b) {
            std::uint32_t const         a = at + b;
            std::optional<std::uint8_t> byte{};
            if(a >= sramBase && a < sramEnd) {
                byte = sram[a - sramBase];
            } else if(a < romEnd) {
                byte = rom_[a];
            } else if(a >= xipCached && a < xipCached + xipWindowBytes) {
                byte = dmaReadError ? std::nullopt : xipRead(a, true);
            } else if(a >= xipUncached && a < xipUncached + xipWindowBytes) {
                byte = dmaReadError ? std::nullopt : xipRead(a - xipUncached + xipCached, false);
            }
            if(!byte) { return std::nullopt; }
            value |= std::uint32_t{*byte} << (8U * b);
        }
        return value;
    }

    // A write the DMA makes: SRAM or SHA-256 WDATA; anything else a bus error.
    bool busWrite(std::uint32_t at,
                  std::uint32_t value,
                  std::uint32_t size) {
        if(at >= sramBase && at + size <= sramEnd) {
            for(std::uint32_t b = 0; b < size; ++b) {
                sram[at + b - sramBase] = static_cast<std::uint8_t>(value >> (8U * b));
            }
            return true;
        }
        if(at == shaBase + 4U) {
            shaWrite(value, size);
            return true;
        }
        return false;
    }

    // clk_sys cycles, in thousandths, for one byte read through the XIP window under the read mode set (a chip, X12's
    // table for 03h, 0Bh, BBh, EBh at divisors 2-4: 8 / lanes SCK periods + 0.65 cycles a byte, within 1 %), and for
    // a word the cache answers (0.32 cycles a byte: 1294 cycles a cached sector).
    [[nodiscard]] std::uint64_t missMilliCycles() const {
        return (std::uint64_t{divisorOf(m0Timing & 0xFFU)} * 8000U / readLanes()) + 650U;
    }

    static constexpr std::uint64_t hitWordMilliCycles = 1264;

    // How long a triggered sequence lasts: its reads (SRAM 2 cycles a word; the flash by the mode, the lines cached at
    // the trigger at the cache's rate) and, into SHA-256 WDATA, 121 cycles a block (12.13.2: 64 for the writes, 57 for
    // the digest) on top of a read from the flash, in place of one from SRAM.
    [[nodiscard]] Nanoseconds dmaTimeOf(DmaChannel const& ch) const {
        std::uint32_t const size  = dmaBytes(ch.ctrl);
        std::uint64_t const bytes = std::uint64_t{ch.count} * size;
        bool const          toSha = treqOf(ch.ctrl) == treqSha256;
        bool const    window      = (ch.read >= xipCached && ch.read < xipCached + xipWindowBytes)
                                 || (ch.read >= xipUncached && ch.read < xipUncached + xipWindowBytes);
        std::uint64_t milli       = 0;
        if(window) {
            std::uint32_t const step = (ch.ctrl & dmaIncrRead) != 0 ? size : 0U;
            std::uint32_t       last = 0xFFFF'FFFFU;
            for(std::uint32_t i = 0; i < ch.count; ++i) {
                std::uint32_t const at = ch.read + (i * step);
                if((at & ~7U) == last) { continue; }
                last                = at & ~7U;
                bool const viaCache = at < xipUncached;
                milli += viaCache && cached(at) ? 2U * hitWordMilliCycles : 8U * missMilliCycles();
            }
        } else if(!toSha) {
            milli = std::uint64_t{ch.count} * 2000U;
        }
        if(toSha) { milli += (bytes / 64U) * 121'000U; }
        std::uint64_t const hz
          = std::max<std::uint64_t>(clkSys().numerical_value_in(mp_units::si::hertz), 1U);
        return Nanoseconds{milli * 1'000'000U / hz};
    }

    // ---- the SHA-256 accelerator (12.13) -------------------------------------------------------------------------
    // A pending digest is over once its 57 cycles have passed by the chip's clock (no clock: at once).
    void shaRuns() {
        if(sha_.digesting && (!time || timeNow() >= sha_.readyAt)) { finishDigest(); }
    }

    void finishDigest() {
        if(!sha_.digesting) { return; }
        sha_.digesting = false;
        sha_.sumValid  = true;
        shaSumLeft_    = shaSumLate;
    }

    // A WDATA write of `size` bytes: into the shift register, a word into the block (byte swapped with BSWAP), a
    // block into the core; while it digests the write is dropped with ERR_WDATA_NOT_RDY [assumed: sha-drop], and so is
    // one that takes the shift register past 32 bits (12.13.3: "will silently drop data").
    void shaWrite(std::uint32_t value,
                  std::uint32_t size) {
        if(shaHeld()) { return; }
        shaRuns();
        if(sha_.digesting) {
            sha_.error = true;
            ++shaDroppedWrites;
            return;
        }
        if(sha_.shiftBytes + size > 4U) {
            sha_.shift      = 0;
            sha_.shiftBytes = 0;
            ++shaDroppedWrites;
            return;
        }
        std::uint32_t const mask = size == 4U ? 0xFFFF'FFFFU : ((1U << (8U * size)) - 1U);
        sha_.shift |= (value & mask) << (8U * sha_.shiftBytes);
        sha_.shiftBytes += size;
        sha_.sumValid = false;
        if(sha_.shiftBytes < 4U) { return; }
        sha_.block[sha_.words++] = sha_.bswap ? Sha256::byteSwap(sha_.shift) : sha_.shift;
        sha_.shift               = 0;
        sha_.shiftBytes          = 0;
        if(sha_.words < 16U) { return; }
        Sha256::compress(sha_.h, sha_.block);
        sha_.words = 0;
        ++shaBlocks;
        sha_.digesting = true;
        std::uint64_t const hz
          = std::max<std::uint64_t>(clkSys().numerical_value_in(mp_units::si::hertz), 1U);
        sha_.readyAt = timeNow() + Nanoseconds{std::uint64_t{57} * 1'000'000'000U / hz};
    }

    [[nodiscard]] std::uint32_t shaCsr() {
        shaRuns();
        bool const late = shaSumLeft_ != 0;
        if(late) { --shaSumLeft_; }
        return (sha_.bswap ? 1U << 12U : 0U) | (sha_.dmaSize << 8U) | (sha_.error ? 1U << 4U : 0U)
             | (sha_.sumValid && !late ? 1U << 2U : 0U) | (sha_.digesting ? 0U : 1U << 1U);
    }

    void shaCsrWrite(std::uint32_t value) {
        sha_.bswap   = (value & (1U << 12U)) != 0;
        sha_.dmaSize = (value >> 8U) & 3U;
        if((value & (1U << 4U)) != 0) { sha_.error = false; }
        if((value & 1U) != 0) {   // START
            sha_.h          = Sha256::initial;
            sha_.words      = 0;
            sha_.shift      = 0;
            sha_.shiftBytes = 0;
            sha_.digesting  = false;
            sha_.sumValid   = true;
        }
    }

    // ---- the boot ROM's image search (5.1.5, 5.9.1) --------------------------------------------------------------
    [[nodiscard]] std::uint32_t flashWord(std::uint32_t at) const {
        std::uint32_t v = 0;
        for(std::uint32_t b = 0; b < 4; ++b) {
            v |= std::uint32_t{flash[(at + b) % flash.size()]} << (8U * b);
        }
        return v;
    }

    struct BlockSeen {
        std::int32_t link{};
        bool         executable{};   // its first item an IMAGE_DEF of type EXE
    };

    // A valid block at `at` (Table 487): the header, items each with its size in words (size_flag: two size bytes),
    // the LAST item ffh carrying the other items' size, the link, the footer; an IMAGE_DEF block no larger than 384
    // bytes (5.9.1).
    [[nodiscard]] std::optional<BlockSeen> blockAt(std::uint32_t at) const {
        if(at + 8U > flash.size() || flashWord(at) != 0xFFFF'DED3U) { return std::nullopt; }
        std::uint32_t const first = at + 4U;
        std::uint32_t       p     = first;
        std::uint32_t       words = 0;
        while(true) {
            if(p + 4U > flash.size() || p - at > 640U) { return std::nullopt; }
            std::uint8_t const  head     = flash[p];
            std::uint32_t const twoBytes = std::uint32_t{flash[p + 1U]}
                                         | (std::uint32_t{flash[(p + 2U) % flash.size()]} << 8U);
            if(head == 0xFFU) {
                if(twoBytes != words) { return std::nullopt; }
                p += 4U;
                break;
            }
            std::uint32_t const size = (head & 0x80U) != 0 ? twoBytes : flash[p + 1U];
            if(size == 0) { return std::nullopt; }
            words += size;
            p += 4U * size;
        }
        if(flashWord(p + 4U) != 0xAB12'3579U) { return std::nullopt; }
        bool const imageDef = flash[first] == 0x42U;
        if(imageDef && p + 8U - at > 384U) { return std::nullopt; }
        return BlockSeen{.link       = static_cast<std::int32_t>(flashWord(p)),
                         .executable = imageDef && (flash[first + 2U] & 0xFU) == 1U};
    }

    // The loop from the block at `first`: every link to a valid block, none below the first, back to the first.
    [[nodiscard]] bool loopHoldsImage(std::uint32_t first) const {
        std::uint32_t at         = first;
        bool          executable = false;
        for(unsigned hops = 0; hops < 16; ++hops) {
            auto const block = blockAt(at);
            if(!block) { return false; }
            executable              = executable || block->executable;
            std::int64_t const next = std::int64_t{at} + block->link;
            if(next < std::int64_t{first} || next >= static_cast<std::int64_t>(flash.size())) {
                return false;
            }
            at = static_cast<std::uint32_t>(next);
            if(at == first) { return executable; }
        }
        return false;
    }

    static bool busesQmi(Routine r) {
        return r == Routine::rangeErase || r == Routine::rangeProgram || r == Routine::exitXip;
    }

    std::optional<std::uint32_t> readRegister(std::uint32_t address) {
        if(address == 0x400D'8000U) { return watchdogCtrl; }
        if(address == tickCtrlAddress) { return (tickCtrl & 1U) * 3U; }   // RUNNING as ENABLE
        if(address == tickCyclesAddress) { return tickCycles; }
        if(address >= scratch0 && address < scratch0 + (4U * scratch.size())) {
            return scratch[(address - scratch0) / 4U];
        }
        if(address == 0x4001'8004U) { return frceOff; }
        if(address == 0x4001'8008U) { return wdsel; }
        if(address == 0x4001'800CU) { return psmDone_; }
        if(address == 0x4010'0030U) { return powmanWdsel; }   // no password read back
        if(address == 0x4002'0000U) { return resetMask; }
        if(address == 0x4002'0008U) { return ~resetMask & 0x1FFF'FFFFU; }
        if(address == 0x4000'8014U) { return auxCtrl; }
        if(address == 0x4010'0038U) { return powmanState & 0xFU; }
        if(address == 0x4001'0030U) { return clocks.clkRefCtrl; }
        if(address == 0x4001'0034U) { return clocks.clkRefDiv; }
        if(address == 0x4001'0038U) { return 1U << (clocks.clkRefCtrl & 3U); }
        if(address == 0x4001'003CU) { return clocks.clkSysCtrl; }
        if(address == 0x4001'0040U) { return clocks.clkSysDiv; }
        if(address == 0x4001'0044U) {
            if(selectedLeft_ != 0) {
                --selectedLeft_;
                return selectedOld_;
            }
            return 1U << (clocks.clkSysCtrl & 1U);
        }
        if(address == 0x400E'8004U) { return clocks.roscFreqA; }
        if(address == 0x400E'8014U) { return clocks.roscDiv; }
        if(address == 0x400E'8018U) { return clocks.roscPhase; }
        if(address == 0x400D'0000U) {
            // BUSY while a byte is clocked (directBusyPolls; else a frame is over as soon as it is written here);
            // RXEMPTY, TXEMPTY as the FIFOs are
            bool const busy = directBusyNow();
            return (directCsr & 0xFFC0'00CDU) | (busy ? 1U << 1U : 0U)
                 | (directRx_.empty() ? 1U << 16U : 0U) | (1U << 11U)
                 | (static_cast<std::uint32_t>(directRx_.size()) << 18U);
        }
        if(address == 0x400D'0008U) {
            if(directRx_.empty()) {
                ++directRxUnderflows;
                return 0U;
            }
            std::uint32_t const front = directRx_.front();
            directRx_.erase(directRx_.begin());
            return front;
        }
        if(address == 0x400D'000CU) { return m0Timing; }
        if(address == 0x400D'0010U) { return m0Rfmt; }
        if(address == 0x400D'0014U) { return m0Rcmd; }
        if(address >= dmaBase && address < dmaBase + 0x10U) {
            if(dmaHeld()) { return 0U; }   // a block in reset takes nothing and shows nothing
            std::uint32_t const ctrl
              = dma_.ctrl | ((dma_.ctrl & (dmaReadErr | dmaWriteError)) != 0 ? dmaAhbError : 0U);
            std::array<std::uint32_t, 4> const regs{dma_.read, dma_.write, dma_.count, ctrl};
            return regs[(address - dmaBase) / 4U];
        }
        if(address == sniffCtrlAt) { return dmaHeld() ? 0U : sniffCtrl_; }
        if(address == sniffDataAt) {
            return dmaHeld() ? 0U : Sniff::presented(sniffData_, sniffCtrl_);
        }
        if(address >= otpDataBase && address < otpDataBase + (4U * chipId.size())) {
            return chipId[(address - otpDataBase) / 4U];
        }
        if(address >= shaBase && address < shaBase + 0x28U) {
            if(shaHeld()) { return 0U; }
            if(address == shaBase) { return shaCsr(); }
            if(address == shaBase + 4U) { return 0U; }   // WDATA: write only (WF)
            return shaSumLeft_ != 0 ? 0U : sha_.h[(address - shaBase - 8U) / 4U];
        }
        return std::nullopt;
    }

    bool writeRegister(std::uint32_t address,
                       std::uint32_t value) {
        if(address == 0x400D'8000U) {
            watchdogCtrl   = value & ~(1U << 31U);
            watchdogCount_ = 0;
            if((value >> 31U) != 0) {
                wdselAtTrigger = wdsel;
                if(triggerIgnored) { return true; }
                if(!tickRuns()) {
                    ++heldResets;
                    held_ = true;
                    if(routine_) {
                        apply(*routine_, true);
                        routine_.reset();
                    }
                    return true;
                }
                auxAtTrigger         = (auxCtrl & 1U) != 0;
                frceOffAtTrigger     = frceOff;
                powmanWdselAtTrigger = powmanWdsel;
                // powman acts on a watchdog reset that selects CLOCKS (bit 5) or an earlier stage (Table 522)
                if(powmanWdsel != 0 && (wdsel & 0x3FU) != 0) {
                    scratch.fill(
                      0);   // the switched core domain reset: the watchdog with it (7.3.3)
                }
                watchdogReset();
            }
            return true;
        }
        if(address >= scratch0 && address < scratch0 + (4U * scratch.size())) {
            if(!scratchWritesIgnored) { scratch[(address - scratch0) / 4U] = value; }
            return true;
        }
        if(address == tickCtrlAddress) {
            tickCtrl = value & 1U;
            return true;
        }
        if(address == tickCyclesAddress) {
            if((tickCtrl & 1U) != 0) { ++tickCyclesWhileRunning; }
            tickCycles = value & 0x1FFU;
            return true;
        }
        if(address == 0x4001'8004U
           || address == 0x4001'B004U) {   // FRCE_OFF, and its clear alias (2.1.3)
            ++frceOffWrites;
            frceOff     = (address == 0x4001'8004U ? value : frceOff & ~value) & 0x01FF'FFFFU;
            psmOffLeft_ = psmOffAccesses;
            psmOnLeft_  = psmOnAccesses;
            // the sequence runs to its end: a core 0 held behind it is let go (its reset ends)
            if((frceOff & ~proc1) == 0) { core.releaseReset(); }
            return true;
        }
        if(address == 0x4001'8008U) {
            wdsel = value;
            return true;
        }
        if(address == 0x4010'0030U) {
            if((value >> 16U) == 0x5AFEU) { powmanWdsel = value & 0x1111U; }   // else ignored (6.4)
            return true;
        }
        if(address == 0x4002'2000U) {
            resetMask |= value & 0x1FFF'FFFFU;
            // a block put in reset loses its state (RESETS, 7.5): the SHA-256 core, the DMA's sniffer
            if((value & (1U << 17U)) != 0) { sha_ = {}; }
            if((value & (1U << 2U)) != 0) {
                sniffCtrl_ = 0;
                sniffData_ = 0;
                dma_       = {};   // the channel's registers as they reset (Table 1259: BUSY 0)
                dmaTailValue_.reset();
            }
            return true;
        }
        if(address == 0x4002'3000U) {
            resetMask &= ~value;
            if(dmaStaysInReset) { resetMask |= 1U << 2U; }
            return true;
        }
        if(address >= dmaBase && address < dmaBase + 0x10U) {
            if(dmaHeld()) { return true; }
            switch((address - dmaBase) / 4U) {
            case 0: dma_.read = value; break;
            case 1: dma_.write = value; break;
            case 2: dma_.reload = value; break;
            default:
                {
                    // BUSY and AHB_ERROR read only, READ_ERROR / WRITE_ERROR cleared by a 1 (Table 1259)
                    std::uint32_t const errors = dma_.ctrl & (dmaReadErr | dmaWriteError) & ~value;
                    // a trigger starts a channel "if it is currently enabled and not already busy" (Table 1286)
                    bool const busy = (dma_.ctrl & dmaBusy) != 0;
                    dma_.ctrl       = (value & 0x03FF'FFFFU) | errors | (dma_.ctrl & dmaBusy);
                    if((value & dmaEn) != 0 && !dmaIgnoresTrigger && !busy) {
                        if(onDmaTrigger) { onDmaTrigger(dma_.read, value); }
                        dma_.count = dma_.reload & 0x0FFF'FFFFU;
                        dma_.ctrl |= dmaBusy;
                        dma_.left   = dmaAccesses;
                        lastDmaTime = dmaTimeOf(dma_);
                        dmaEnds_    = timeNow() + lastDmaTime;
                        dmaRuns();
                    }
                }
            }
            return true;
        }
        if(address == sniffCtrlAt) {
            if(!dmaHeld()) { sniffCtrl_ = value & 0xFFFU; }
            return true;
        }
        if(address == sniffDataAt) {
            if(!dmaHeld()) { sniffData_ = value; }
            return true;
        }
        if(address == shaBase) {
            if(!shaHeld()) { shaCsrWrite(value); }
            return true;
        }
        if(address == shaBase + 4U) {
            shaWrite(value, 4);
            return true;
        }
        if(address == 0x400D'0010U) {
            m0Rfmt = value;
            return true;
        }
        if(address == 0x400D'0014U) {
            m0Rcmd = value & 0xFFFFU;
            return true;
        }
        if(address == 0x4000'8014U) {
            if((resetMask & (1U << 20U)) == 0) {
                auxCtrl = value & 0xFFU;
            }   // a block in reset takes nothing
            return true;
        }
        if(address == 0x4001'0030U || address == 0x4001'0034U || address == 0x4001'003CU
           || address == 0x4001'0040U || address == 0x400E'8014U || address == 0x400E'8018U)
        {
            clockWrites.push_back(address);
            if(selectedLeft_ != 0 && (address == 0x4001'0034U || address == 0x400E'8014U)) {
                ++dividerWritesInSwitch;
            }
            if(address == 0x4001'003CU && clockWriteIgnored != address
               && ((value ^ clocks.clkSysCtrl) & 1U) != 0)
            {
                selectedOld_  = 1U << (clocks.clkSysCtrl & 1U);
                selectedLeft_ = selectedPolls;
            }
            if(clockWriteIgnored != address) { writeClock(address, value); }
            noteClocks();
            if(onClockWrite) { onClockWrite(address); }
            return true;
        }
        if(address == 0x400D'0000U) {
            bool const selected = (directCsr & (1U << 2U)) != 0;
            bool const enabled  = (directCsr & 1U) != 0;
            directCsr           = value & 0xFFC0'00CDU;
            if(directDelayStuck) { directCsr &= 0x3FFF'FFFFU; }
            if(!selected && (directCsr & (1U << 2U)) != 0) { directFrame_.clear(); }
            if(!enabled && (directCsr & 1U) != 0) { directEnableBusy_ = directBusyAtEnable; }
            if((directCsr & 1U) == 0) {
                directRx_.clear();
                directComing_.clear();
                directBusy_       = 0;
                directLate_       = 0;
                directEnableBusy_ = 0;
            }
            return true;
        }
        if(address == 0x400D'0004U) {
            directSend(value);
            return true;
        }
        if(address == 0x400D'000CU) {
            m0Timing  = value;
            xipClkdiv = divisorOf(value & 0xFFU);
            return true;
        }
        return false;
    }

    void writeClock(std::uint32_t address,
                    std::uint32_t value) {
        if(address == 0x4001'0034U) {
            clocks.clkRefDiv = value & 0x00FF'0000U;
            return;
        }
        if(address == 0x4001'003CU) {
            // "the aux mux only changes while the glitchless mux is away from it" (8.1.3.2)
            if((clocks.clkSysCtrl & 1U) != 0 && ((value ^ clocks.clkSysCtrl) & 0xE0U) != 0) {
                ++auxGlitches;
            }
            clocks.clkSysCtrl = value & 0xE1U;
            return;
        }
        if(address == 0x4001'0030U || address == 0x4001'0040U) {   // CLK_REF_CTRL, CLK_SYS_DIV
            (address == 0x4001'0030U ? clocks.clkRefCtrl : clocks.clkSysDiv) = value;
            return;
        }
        if(address == 0x400E'8014U) {
            if((value & 0xFF00U) != 0xAA00U) { ++badClockWrites; }
            if((value & 0xFFFFU) == 0xAA01U && (clocks.roscPhase & 3U) != 0) { ++div1WithShift; }
            clocks.roscDiv = value & 0xFFFFU;
            return;
        }
        if(((value >> 4U) & 0xFFU) != 0xAAU) {   // PHASE
            ++badClockWrites;
            clocks.roscPhase = 0x8;   // "any other value enables the output with shift=0"
        } else {
            clocks.roscPhase = value & 0xFU;
        }
    }

    // ---- the core ------------------------------------------------------------------------------------------------
    void afterCoreReset() {
        salt_           = false;
        stateResetDone_ = false;
        routine_.reset();
        watchdogCount_ = 0;
        // RP2350-E19 (A2, D.2.6): "Don't perform ... a core0 reset with bits other than FRCE_OFF.PROC1 set" - as an A2
        // showed it: core 0 held in its reset, no halt taken (DHCSR 0x02100001), until those bits were cleared
        if(!chipResetting_ && (frceOff & ~proc1) != 0 && rom_[0x13] == 0x02) {
            ++coreResetHolds;
            core.holdInReset();
            run_ = Run::lost;
            return;
        }
        if(core.halted || core.catchPending()) {   // at the reset vector: the ROM has not run
            run_ = Run::halted;
            return;
        }
        startBoot();
    }

    // The ROM from its reset vector on.
    void startBoot() {
        if(onBoot) { onBoot(); }
        if(bootPolls == 0) {
            boot();
            return;
        }
        run_      = Run::booting;   // in the ROM, at the reset vector's address
        bootLeft_ = bootPolls;
    }

    // Table 462 up to the watchdog vector (5.2.4).
    void boot() {
        salt_ = true;
        if((frceOff & ~(1U << 24U)) != 0 && rom_[0x13] == 0x02) {   // RP2350-E19, A2
            ++bootHangs;
            run_               = Run::lost;
            core.registers[15] = faultPc + 0x10U;
            return;
        }
        bool const valid = scratch[4] == 0xB007'C0D3U && scratch[5] == (scratch[7] ^ 0x4FF8'3F2DU);
        // "Boot type parity is valid: Clear SCRATCH4" - before the BOOTDIS flags are looked at (Table 462)
        if(valid) { scratch[4] = 0; }
        if(!valid || !vectorTaken) {
            if(bootLooksForImage
               && !flashBoots()) {   // nothing to boot: the ROM stays (USB boot, not modelled)
                ++noImageBoots;
                core1Firmware_     = false;
                dmaFirmware_       = false;
                run_               = Run::noImage;
                core.registers[15] = noImagePc;
                return;
            }
            core1Firmware_ = true;
            dmaFirmware_   = true;
            xipReadable    = true;   // an image that runs from the flash reads it
            if(imageStartsTick && !tickRuns()) {
                tickCycles = 12;
                tickCtrl   = 1;
            }
            run_               = Run::firmware;
            core.registers[15] = firmwarePc;
            return;
        }
        if(stubWriter == StubWriter::bootPath) { std::fill_n(sram.begin(), 2, std::uint8_t{0}); }
        if((scratch[7] & 1U) == 0) {   // "hangs the core"
            fault();
            return;
        }
        core.registers[msp]      = scratch[6];
        core.registers[xpsr]     = Kvasir::Swd::Thumb::epsrT | ipsrAtVector;   // Thread mode: 0
        core.registers[mspLimit] = mspLimitAtVector;
        translation_             = translationAtVector;
        core.dscsr               = secureAtVector ? 0x0001'0000U : 0U;
        execute(scratch[7] & ~1U);
    }

    void fault() {
        ++faults;
        run_               = Run::faulted;
        core.registers[15] = faultPc;
    }

    // The instruction at `pc` in SRAM: a BKPT halts (with halting debug on), a branch to itself spins; anything else
    // is code this model does not know.
    void execute(std::uint32_t pc) {
        core.registers[15]        = pc;
        std::uint16_t instruction = 0;
        if(pc >= sramBase && pc + 2U <= sramEnd) {
            instruction
              = static_cast<std::uint16_t>(sram[pc - sramBase] | (sram[pc - sramBase + 1U] << 8U));
        }
        if(instruction == Kvasir::Swd::Thumb::bkpt) {
            if(!core.debugEnabled) {   // "escalation to HardFault"
                fault();
                return;
            }
            core.halted = true;
            run_        = Run::halted;
            return;
        }
        run_ = instruction == Kvasir::Swd::Thumb::branchToSelf ? Run::spinning : Run::lost;
    }

    // The core let run at `pc`.
    void run(std::uint32_t pc) {
        // where it was
        if(run_ == Run::faulted || run_ == Run::firmware || run_ == Run::noImage) { return; }
        if(run_ == Run::booting && pc == (core.resetVector & ~1U)) { return; }   // goes on booting
        if(run_ == Run::halted
           && pc == (core.resetVector & ~1U)) {   // let go at the vector: the ROM boots
            startBoot();
            return;
        }
        if(routine_ && pc == entryOf(routine_->which) + 0x10U) {   // halted inside it: goes on
            run_ = Run::routine;
            return;
        }
        std::optional<Routine> which{};
        for(std::size_t i = 0; i < routineCount; ++i) {
            if((pc & ~1U) == entryOf(static_cast<Routine>(i))) { which = static_cast<Routine>(i); }
        }
        if(!which) {
            execute(pc);
            return;
        }
        calls.push_back(*which);
        callArgs.push_back(
          {core.registers[0], core.registers[1], core.registers[2], core.registers[3]});
        std::uint32_t const sp = core.registers[msp];
        if((core.registers[xpsr] & Kvasir::Swd::Thumb::epsrT) == 0   // INVSTATE
           || (core.registers[xpsr] & itState) != 0      // its first instructions conditional
           || !salt_                                     // an RCP instruction without a salt
           || sp < sramBase + stackUse || sp > sramEnd   // a stack that is not RAM
           || sp - stackUse
                < core.registers[mspLimit])   // below the stack limit: a STKOF UsageFault
        {
            fault();
            return;
        }
        if((core.registers[20] & 1U) == 0) { ++unmaskedCalls; }
        for(std::uint32_t a = sp - stackUse; a < sp; ++a) {
            sram[a - sramBase] = 0xA5;
        }   // its frame
        routine_ = Running{
          .which = *which,
          .polls = 0,
          .needs = routinePolls[static_cast<std::size_t>(*which)],
          .args  = {core.registers[0], core.registers[1], core.registers[2], core.registers[3]},
          .lr    = core.registers[14]
        };
        if(routineTime) { routineEnds_ = timeNow() + routineTime(*which, routine_->args); }
        run_               = Run::routine;
        core.registers[15] = entryOf(*which) + 0x10U;
    }

    // One DHCSR poll's worth of time.
    void tick() {
        if(run_ == Run::booting) {
            if(core.halted) {
                if(!haltSeenInBoot_) { ++bootHalts; }
                haltSeenInBoot_ = true;
                if(bootHaltFaults) { fault(); }
                return;
            }
            haltSeenInBoot_ = false;
            if(--bootLeft_ == 0) { boot(); }
        }
        if(routine_ && !core.halted) {
            ++routine_->polls;
            if(duringRoutine) { duringRoutine(routine_->which, routine_->polls); }
            if(!routine_) { return; }   // the hook reset the chip
            bool const over
              = routineTime ? timeNow() >= routineEnds_ : routine_->polls >= routine_->needs;
            if(over && neverReturns != routine_->which) {
                Running const done = *routine_;
                routine_.reset();
                if(faultingRoutine
                   == done.which) {   // a bus fault in it: half done, the ROM's fault handler
                    apply(done, true);
                    fault();
                    return;
                }
                apply(done, false);
                core.registers[0] = 0;
                if((done.lr & 1U) == 0) {
                    fault();
                    return;
                }
                execute(done.lr & ~1U);
            }
        }
        bool const enabled = (watchdogCtrl & (1U << 30U)) != 0;
        if(enabled && tickRuns() && !core.halted && ++watchdogCount_ >= watchdogPolls) {
            ++bites;
            watchdogReset();
        }
    }

    // What a routine does to the chip; `half`: interrupted in the middle.
    void apply(Running const& r,
               bool           half) {
        if(r.which == Routine::stateReset) {
            ++stateResets;
            stateResetFlags = r.args[0];
            stateResetDone_ = (r.args[0] & 1U) != 0;   // STATE_RESET_CURRENT_CORE
            return;
        }
        if(!stateResetDone_) {
            ++refusedCalls;
            return;
        }
        switch(r.which) {
        case Routine::connectInternalFlash: connected = true; return;
        case Routine::exitXip:
            if(!connected) {
                ++refusedCalls;
                return;
            }
            serial      = true;
            xipReadable = true;
            // read on a chip: DIRECT_CSR rewritten, RXDELAY 0 and CLKDIV 12, whatever the debugger had there
            directCsr
              = (directCsr & ~0xFFC0'0000U) | ((romDirectRxDelay & 3U) << 30U) | (12U << 22U);
            return;
        case Routine::enterCmdXip:
            if(!connected) {
                ++refusedCalls;
                return;
            }
            xipReadable = true;
            romTiming(12);
            return;
        case Routine::selectXipReadMode:
            {   // (mode, clkdiv): modes 0-3, 03h, 0Bh, BBh, EBh (5.4.8.14)
                if(!connected || r.args[0] > 3U || r.args[1] == 0) {
                    ++refusedCalls;
                    return;
                }
                // M0_RFMT / M0_RCMD as a chip read them back behind each mode (Tables 1407, 1408)
                static constexpr std::array<std::array<std::uint32_t, 2>, 4> formats{
                  {{0x0000'1000U, 0x03U},
                   {0x0002'1000U, 0x0BU},
                   {0x0000'9154U, 0xBBU},
                   {0x0004'92A8U, 0xEBU}}
                };
                xipReadable = true;
                m0Rfmt      = formats[r.args[0]][0];
                m0Rcmd      = formats[r.args[0]][1];
                romTiming(r.args[1]);
                return;
            }
        case Routine::flushCache:
            if(!flushIgnored) { clearCache(); }
            return;
        case Routine::resetAddressTrans: translation_ = 0; return;
        case Routine::stateReset:        return;
        case Routine::rangeErase:        erase(r.args, half); return;
        case Routine::rangeProgram:      program(r.args, half); return;
        }
    }

    // The routines read the part's status through direct mode: with a sample outside its window, or behind the next
    // launch, they read it wrong - here the erase or the program then does nothing (what the ROM does with a status
    // it read wrong is not known).
    [[nodiscard]] bool directHolds() {
        std::uint32_t const clkdiv  = divisorOf((directCsr >> 22U) & 0xFFU);
        std::uint32_t const rxdelay = directCsr >> 30U;
        bool const late = qspiRoundTrip != Picoseconds::zero() && directWindow() < qspiRoundTrip;
        if(!late && rxdelay <= clkdiv) { return true; }
        ++directSampleErrors;
        return false;
    }

    // What a read mode routine leaves in the QMI: the divisor in both modes (5.4.8.14: "the clock divisor is also
    // applied to direct mode"), M0_TIMING's other fields as a chip read them at every divisor and mode (COOLDOWN 1,
    // PAGEBREAK 2, MIN_DESELECT 7: 0x60007000, Table 1406), the RXDELAYs of romXipRxDelay / romDirectRxDelay (a chip:
    // 2 and 0 at divisors 2, 3, 4 in every mode).
    void romTiming(std::uint32_t clkdiv) {
        m0Timing  = 0x6000'7000U
                  | (romXipTiming ? romXipTiming(clkdiv) & 0x7FFU
                                  : ((romXipRxDelay & 7U) << 8U) | (clkdiv & 0xFFU));
        xipClkdiv = divisorOf(m0Timing & 0xFFU);
        directCsr
          = (directCsr & ~0xFFC0'0000U)
          | (romDirectTiming ? romDirectTiming(clkdiv) & 0xFFC0'0000U
                             : ((romDirectRxDelay & 3U) << 30U) | ((clkdiv & 0xFFU) << 22U));
    }

    // flash_range_erase(addr, count, block_size, block_cmd), the ROM's loop (romEraseCommands): the block command for
    // an aligned block wholly inside what is left, else a 4 KiB sector (20h); each command erases what the part says
    // (erasedBy), a command it does not know nothing. An address or count off 4096 is refused (5.4.8.10: "addr must
    // be aligned to a 4096-byte sector, and count must be a multiple of 4096 bytes"; what a chip does then is not
    // documented). Cut (`half`): the first half of the commands done, the one behind them half (its first half FFh),
    // the rest not sent.
    void erase(std::array<std::uint32_t,
                          4> const& a,
               bool                 half) {
        if(!serial) {
            ++refusedCalls;   // a flash in continuous read takes no command
            return;
        }
        if(partBusy() || partLeftSerial
           || (partStatus2 & 0x80U)
                != 0) {   // "will ignore further instructions"; none while suspended
            ++ignoredWhileBusy;
            return;
        }
        if(!directHolds()) { return; }
        if(a[0] % 4096U != 0 || a[1] % 4096U != 0) {
            ++refusedCalls;
            return;
        }
        auto const commands = romEraseCommands(a[0], a[1], a[2], static_cast<std::uint8_t>(a[3]));
        std::size_t const whole = half ? commands.size() / 2U : commands.size();
        for(std::size_t i = 0; i < commands.size() && i <= whole; ++i) {
            if(i == whole && !half) { break; }
            eraseOne(commands[i], i == whole);
        }
        if(half) { ++cutErases; }
    }

    // One command as the part takes it: its address modulo the part's size [assumed: alias-wrap], the block it lies
    // in, every sector of it FFh (the first half only when `cut`), a deaf sector left as it was.
    void eraseOne(EraseCommand const& c,
                  bool                cut) {
        eraseLog.push_back(c);
        std::uint32_t const bytes = erasedBy(c.command);
        if(bytes == 0) {
            ++unknownEraseCommands;
            return;
        }
        if(c.command == 0x20U) { ++erases; }
        if(c.command == 0x52U) { ++halfErases; }
        if(c.command == 0xD8U) { ++blockErases; }
        std::uint32_t const from
          = static_cast<std::uint32_t>(c.offset % flash.size()) & ~(bytes - 1U);
        std::uint32_t const to = from + (cut ? bytes / 2U : bytes);
        for(std::uint32_t sector = from; sector < from + bytes; sector += 4096U) {
            ++sectorErases[sector];
            if(deafSector == sector || sector >= to) { continue; }
            std::fill_n(flash.begin() + sector, std::min(4096U, to - sector), std::uint8_t{0xFF});
        }
    }

    // The time of one command at `pace`: the test's, a blank sector's, the row's.
    [[nodiscard]] Nanoseconds commandTimeAt(EraseCommand const& c,
                                            PartPace            pace,
                                            bool                tests) const {
        if(tests && commandTime) {
            if(auto const t = commandTime(c.command, c.offset)) { return *t; }
        }
        std::uint32_t const from = static_cast<std::uint32_t>(c.offset % flash.size()) & ~4095U;
        if(tests && blankSectorErase && c.command == 0x20U
           && std::all_of(flash.begin() + from,
                          flash.begin() + from + 4096,
                          [](std::uint8_t b) { return b == 0xFF; }))
        {
            return *blankSectorErase;
        }
        PartTime const row = c.command == 0x20U ? part.times.sector
                           : c.command == 0x52U ? part.times.half
                           : c.command == 0xD8U ? part.times.block
                                                : PartTime{};
        return pace == PartPace::typical ? row.typical : row.maximum;
    }

    [[nodiscard]] Nanoseconds routineTimeAt(Routine              which,
                                            std::array<std::uint32_t,
                                                       4> const& args,
                                            PartPace             pace,
                                            bool                 tests) const {
        using std::chrono::duration_cast;
        Picoseconds const sck = sckPeriod((directCsr >> 22U) & 0xFFU);
        if(which == Routine::rangeErase) {
            Nanoseconds sum = duration_cast<Nanoseconds>(400U * sck);
            for(EraseCommand const& c :
                romEraseCommands(args[0], args[1], args[2], static_cast<std::uint8_t>(args[3])))
            {
                sum += commandTimeAt(c, pace, tests);
            }
            return sum;
        }
        if(which == Routine::rangeProgram) {
            Nanoseconds const page
              = pace == PartPace::typical ? part.times.page.typical : part.times.page.maximum;
            return (args[2] / 256U) * (page + duration_cast<Nanoseconds>(2080U * sck));
        }
        return duration_cast<Nanoseconds>(400U * sck);
    }

    // flash_range_program(addr, data, count): pages of 256 from SRAM; a cell only goes from 1 to 0.
    void program(std::array<std::uint32_t,
                            4> const& a,
                 bool                 half) {
        if(!serial) {
            ++refusedCalls;
            return;
        }
        if(partBusy() || partLeftSerial) {
            ++ignoredWhileBusy;
            return;
        }
        if(!directHolds()) { return; }
        if(a[0] % 256U != 0 || a[2] % 256U != 0) {   // 5.4.8.11
            ++refusedCalls;
            return;
        }
        std::uint32_t const data = a[1];
        if(data < sramBase || data + a[2] > sramEnd) {   // a bus fault reading the data
            fault();
            return;
        }
        std::uint32_t const pages = a[2] / 256U;
        for(std::uint32_t p = 0; p < (half ? pages / 2U : pages); ++p) {
            ++pagePrograms;
            // the part takes the low address bits [assumed: alias-wrap]
            std::uint32_t const page
              = static_cast<std::uint32_t>((a[0] + (256U * p)) % flash.size());
            if(deafSector == (page & ~0xFFFU)) { continue; }
            bool over = false;
            for(std::uint32_t i = 0; i < 256U; ++i) {
                over = over
                    || (sram[data + (256U * p) + i - sramBase] != 0xFF && flash[page + i] != 0xFF);
            }
            if(over) { ++pagesOverUnerased; }
            for(std::uint32_t i = 0; i < 256U; ++i) {
                std::uint8_t byte = sram[data + (256U * p) + i - sramBase];
                if(programmedWrong == page + i) { byte ^= 0x01U; }
                flash[page + i] &= byte;
            }
        }
    }
};

}   // namespace SwdSim

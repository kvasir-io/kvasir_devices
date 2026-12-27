#pragma once
// The RP2350's flash written from the debugger through the boot ROM's own flash routines (RP2350 datasheet 5.4,
// "Bootrom APIs"), on core 0's memory access port. The shape another chip can copy: open() (the core stopped, the
// routines found, the flash part ready, the clock raised, the flash connected and readable), a flashing by units of 64
// KiB that a caller steps (planUnit(), stage(), startErase() / startProgram() and pollCall(), startReadable(),
// startVerify() and pollVerify(), startProgramFirst() last; Rp2350FlashPlan.hpp), close() (the chip reset: its clocks
// and its flash interface as a reset leaves them, the core held at its reset vector or the image booted), and the
// flash's base and sector size. Every step can be repeated after a failure: open() starts from a reset of the chip each
// time, and a sector a lost link left half written differs from what the next plan of its unit brings, so that it is
// erased and programmed again.
//
// What proves a programmed byte: the target's SHA-256 of a unit's sectors as they read from the flash behind the last
// write, against the host's; a sector that is not programmed had the host's CRC-32 before, and is in that sum as well. A
// sum that differs is computed again first, in the slowest read mode through a slower flash clock (pollVerify(),
// doubtClkdiv) - a read that was wrong is told from a program that was wrong. What differs then on a raised clock is
// written once more with the clocks as found: the caller's lowerClock() and open(). Nothing is skipped to be faster: the
// clock raise shortens the same erase, program and hash.
//
// Finding the routines. The ROM's table is read through the memory access port and walked here: no code of the target
// runs for it, and a ROM without one of the routines is refused before anything of the target is changed. The
// datasheet documents the way in (Table 464: the magic 'M','u',0x02 at 0x10, a 16-bit pointer to the table at 0x14) and
// the codes (5.4.8), but not the table's format and not the value of the flag RT_FLAG_FUNC_ARM_SEC ("available in
// bootrom.h in the Pico SDK", 5.4.1). Both are taken from the boot ROM's source (pico-bootrom-rp2350
// src/main/riscv/rom_table.S: "a 2-char symbol, an hword of flags, and some content. There is always 1 hword of content
// for every flag bit set, and these hwords appear in the same order as the flag bits (going LSB-first)", a zero code
// ends it; pico-sdk bootrom_constants.h: RT_FLAG_FUNC_ARM_SEC 0x0004, bit 3 the same pointer 32 bits wide), not
// checked in the datasheet; chip_rp_common Rom.hpp passes the same 0x0004 to the ROM's own lookup on boards. Every
// pointer found must be odd (the Thumb bit) and inside the ROM's 32 KiB (datasheet 4.1), or the table counts as not
// understood (Error::unsupported).
//
// The state the routines are called in. A reset halted at the reset vector (DEMCR.VC_CORERESET) is NOT usable on this
// chip: there the boot ROM has not run yet, and its routines are full of redundancy coprocessor instructions (the
// flash routines too: canary_entry / canary_set_step in pico-bootrom-rp2350 varm_generic_flash.c), while "initially the
// salt register is in the invalid state" and "executing any RCP instruction other than those listed above
// unconditionally triggers an RCP fault" (3.6.3.1) - an NMI that "remains asserted until a warm reset", the core stalled
// for good (3.6.3). The ROM seeds the salts itself in its boot path ("Generate Boot Random", Table 462), before it
// looks at the watchdog's boot vector ("Check Watchdog Vector", 5.2.4: SCRATCH4 0xb007c0d3, SCRATCH5 the entry XORed
// with 0x4ff83f2d, SCRATCH6 the stack pointer, SCRATCH7 the entry, Thumb bit set; one-shot, the ROM zeroes SCRATCH4).
// So open():
//   1. walks the ROM's table (above);
//   2. halts core 0, forces core 1 off (PSM FRCE_OFF.PROC1 alone, Table 563) and holds the DMA in reset (RESETS bit
//      2, Table 567, through the set alias, 2.1.3): no bus manager of the old firmware writes SRAM while the stub is set
//      up. That write of FRCE_OFF also releases any other block the firmware forced off ("a partial sequence runs
//      after a write to the FRCE_OFF register", 7.4), waited for in PSM DONE (Table 565);
//   3. writes the stub - a BKPT (the calls' return address, Call.hpp) and a branch to itself (the vector's entry) -
//      into SRAM, arms the vector at the branch with the stack below and clears DEMCR.VC_CORERESET (the core would
//      stop at the reset vector, before the ROM seeds its salt);
//   4. writes FRCE_OFF 0 (core 1 starts into the boot ROM, not the old firmware) - RP2350-E19 (A2, D.2.6: "reboot
//      hangs if certain bits are set in FRCE_OFF"; "Don't perform a WATCHDOG or POWMAN boot ... with bits other than
//      FRCE_OFF.PROC1 set") -, and POWMAN WDSEL 0 (Table 522; password 0x5AFE in the top half, 6.4): its
//      RESET_SWCORE, RESET_PSM or RESET_POWMAN(_ASYNC) would turn the trigger into a reset of the switched core
//      domain, and "a chip-level reset triggered by a watchdog reset will reset the watchdog and the watchdog scratch
//      registers" (7.3.3) - the vector gone, the old firmware booted on every try;
//   5. resets the chip through its watchdog with every PSM stage selected but PROC_COLD (PSM WDSEL 0x01fffffe, Table
//      564; the list the boot ROM's own reboot() and the chip package's stall recovery use, chip_rp2350
//      WatchdogDomains.hpp onReboot): both cores, the clocks, every peripheral (DMA included), the XIP block with the
//      QMI and its address translation, the boot RAM - what the old firmware set up and left running is gone, and a
//      QMI stuck in a transfer is freed (a reset of core 0 alone, SYSRESETREQ, frees none of this and leaves core 1
//      running, whose valid salt then faults the ROM's salt seeding). SYSCFG.AUXCTRL bit 0 first: it "must be set
//      before initiating a watchdog reset of the RSM from a stage that includes CLOCKS" (Table 1435), with SYSCFG out
//      of reset (RESETS bit 20, Table 567) so that the write takes. The watchdog's tick running first (TICKS
//      WATCHDOG_CTRL.ENABLE and a WATCHDOG_CYCLES count, 8.5 Tables 662, 663; stopped before its count is written, as
//      8.5 asks): a chip-level reset stops it, the boot ROM's flash boot launches an image without starting it - only its
//      reboot() ("Make sure watchdog tick is running. If not, we probably got here from a cold boot", cycles 12) and
//      its USB boot do (pico-bootrom-rp2350 varm_apis.c, varm_nsboot.c, A2 and A4) - and an image that dies before its
//      start-up starts it (half an image, a cut flashing's) leaves it stopped. A trigger then put an A2 into a reset
//      that never ended: both cores' ports DeviceEn 0, CTRL/STAT.CDBGRSTACK 1, until a chip-level reset - which booted
//      the half image again (measured on an A2; not in the datasheet). The trigger's write carries CTRL.ENABLE 0 (Table
//      1359: ENABLE RW, TRIGGER self-clearing), so a watchdog the firmware ran cannot bite in a routine, whatever the
//      reset does to the block. The reset is known by DHCSR.S_RESET_ST or by the core held at the ROM's reset vector
//      and let go from there (CortexM resetBy: the flag alone can be cleared unseen by a read that falls into the
//      reset): a reset that leaves PROC_COLD out is a warm reset of the core ("the watchdog timer" among the sources
//      of a warm reset: OTP ARCHSEL, 13.9 List of registers), and DEMCR and DFSR reset on a Cold reset only
//      (DDI0553B.y D1.2.37, D1.2.38) - where the debug state does not survive it, the flag is all there is;
//   6. leaves the boot path alone until the ROM took the vector - SCRATCH4 read until it is no longer the magic word
//      ("Boot type parity is valid: Clear SCRATCH4", the step "Check Watchdog Vector" of Table 462, behind "Generate
//      Boot Random"), DHCSR beside it, neither stops the core -, then waits for the core in the branch to itself:
//      halted from outside and let go again until its PC is there, all until the vector's time is over by the caller's
//      clock (a core that never halts costs that time, no more). A halt inside the boot path can end it in the ROM's
//      NMI/HardFault handler (a BKPT, where both of the ROM's vectors point), taken at an RCP assertion of "Generate
//      Boot Random" (3.6.3: an RCP fault is an NMI) - the one in front of the stacked PC checks that RNG_ISR reads 1
//      (12.12.5: EHR_VALID alone, no error bit), and RNG_ISR read 0 behind such a fault; why a halt there leads to it
//      is not documented. That needs no debug
//      state from before the reset (that the PROC_COLD stage, left out, keeps DHCSR.C_DEBUGEN is not stated in the
//      datasheet), and a vector the ROM does not take (a BOOTDIS flag set, 5.2.2; OTP
//      BOOT_FLAGS0.DISABLE_WATCHDOG_SCRATCH, D.2.7) ends in Error::timeout with the old firmware booted;
//   7. checks what the vector gives: "Set Secure main sp, then call into the entry point" (Table 462) - Secure state
//      (DSCSR.CDS), Thread mode (IPSR 0), Secure debug allowed (DHCSR.S_SDE) - and that the stub is still there (the
//      ROM's boot path is not documented to leave that SRAM alone); else Error::unsupported;
//   8. sets PRIMASK (interrupts cannot run while a routine does; NVIC enables are reset with the core anyway) and
//      MSPLIM_S 0 (no stack limit below the stub's stack);
//   9. tells the caller that the reset is over (Hooks::settled: what the reset made of its debug link can be taken
//      back) and reads POWMAN STATE.CURRENT (Table 524; "bit 1 = SRAM0 bit 0 = SRAM1", "1 = powered down", the
//      register's description): the stub and the sector's buffers lie in SRAM0. The debug port's power-up request
//      "powers all domains" (6.2.3.3), but a firmware can have told POWMAN to ignore it (DBG_PWRCFG.IGNORE, the same
//      section), and the reset leaves POWMAN alone (step 4). SRAM0 down: Error::unsupported; SRAM1 down: told
//      (clockInfo().sram1);
//  10. calls bootrom_state_reset(STATE_RESET_CURRENT_CORE | STATE_RESET_GLOBAL_STATE) - "should be called prior to
//      calling any other bootrom APIs on the current core" (5.4.8.1) -, connect_internal_flash(), flash_exit_xip(),
//      flash_reset_address_trans(): the flash connected (the QSPI pads come out of their reset there), in serial
//      command state, with an identity address map (flash_reset_address_trans, 5.4.8.12: the reset clears the
//      translation too, but what the boot path up to the vector leaves in it is not documented);
//  11. waits for the flash part to be ready ("The flash part" below);
//  12. measures clk_sys and raises it ("The target's clock" below);
//  13. makes the flash readable - flash_select_xip_read_mode(0, divisor), or flash_enter_cmd_xip() ("The speed of
//      those reads" below) - and calls flash_flush_cache(): read as 03h through the XIP window, the cache empty.
// The other core: the reset puts it into the ROM's wait for a launch (Table 462, "Core 1 Wait"); it never touches the
// flash.
//
// The flash part. The reset in open() stops the firmware, not the flash part: an erase or a program the firmware had
// started goes on (tSE up to 400 ms, a 64 KiB block's erase up to 2 s: W25Q32JV AC Electrical Characteristics), and
// one it had suspended stays suspended - and the part ignores a read, an erase or a program while BUSY is 1 ("the
// instruction is ignored", Read Data (03h)), so a compare behind it would read rubbish and a program would do nothing.
// So, with the core halted in the stub, the debugger itself reads the part's status through the QMI's direct mode
// (12.14.5: DIRECT_CSR.EN, the chip select by ASSERT_CS0N, a byte out by DIRECT_TX with NOPUSH for the instruction,
// what comes back in DIRECT_RX; SCK at clk_sys / 12, RXDELAY 0): status register 1 (05h) until BUSY (S0) is 0 - 05h
// is what the ROM's own routines send -, then the part's JEDEC id (9Fh, three bytes; partId()). What comes after is
// not the same instruction on every 25-series part, so it is sent only to a part with a row in partRows, whose
// datasheet says what it does there: status register 2 (35h) - SUS (S15) set: Erase / Program Resume (7Ah) once, and
// BUSY again. A part without a row gets 05h and 9Fh and nothing else, and is read slowly ("The speed of those
// reads"); one the firmware left suspended stays so, and the sums of its units differ. No status register is
// written. Longer than readyTime: Error::timeout with partBusy() true - the caller asks again later -, nothing asked
// of the part. DIRECT_CSR is put back as found on every path. [assumed: direct-mode] That the QMI answers the debugger
// so in the state the ROM's flash_exit_xip() leaves it is not in the datasheet: FlashTuning::waitReady.
//
// The target's clock. The reset's: clk_sys on the ring oscillator - "guaranteed to be in the range 4.6 MHz to 19.6
// MHz" during boot on an A2 (8.1.2.2: clk_sys from clk_ref, the oscillator's divider 8), but "RP2350 A3 and later
// enable randomisation by default, and the bootrom quadruples the ROSC base frequency by reducing DIV to 2. As a
// result, clk_sys is guaranteed to range between 18.4 MHz and 96.0 MHz" (8.3.1, Note), "approximately 48 MHz", for
// "all boot outcomes, including watchdog and POWMAN vector boot" (C.2.2: the vector open() takes). Every routine
// clocks the flash from clk_sys, so the erase's and the program's command and data bytes, and the reads, take that
// much less time on a faster clk_sys; the part's own tSE and tPP do not change. open() therefore
//   - measures clk_sys: the core is let run in the stub's branch to itself and the cycle counter (DWT_CYCCNT, with
//     DEMCR.TRCENA and DWT_CTRL.CYCCNTENA, both put back; DDI0553B.y D1.2.58, D1.2.59) is read twice, the caller's
//     clock looked at before and after each read. The cycles counted lie between those of the shortest and of the
//     longest time the two reads can be apart, which gives a lower and an upper end; the window is at least
//     measureWindow and at least measureBrackets times the longer read, so the two ends are 2 % apart at most. No
//     window inside measureTime, or a counter that does not count: no measure - the clocks stay as found and every
//     limit is computed from the boot clock's ceiling (96.0 MHz);
//   - computes every limit from the measure's upper end with margins: `drift` for what the oscillator moves with
//     temperature and voltage behind the measure (8.1.2.2 names both, without a figure: the margin is this writer's),
//     and `randomisation` on top while ROSC FREQA has a DSx_RANDOM bit set (8.3.6: an LFSR then drives the first two
//     stages' strength; the bits are left as found - 8.3.5 says of the frequency range that the output glitches when
//     it is lowered and nothing of a change of the drive strengths);
//   - raises it where the arrangement is the reset's (clk_sys undivided from clk_ref or from the oscillator, clk_ref
//     from the oscillator): clk_sys onto the oscillator itself - the auxiliary source chosen while the glitchless mux
//     is still on clk_ref, then the mux, CLK_SYS_SELECTED waited for (8.1.3.2: the auxiliary mux' "output will glitch
//     when changing the select control", so "temporarily switch the glitchless mux away from aux") -, then clk_ref's
//     divider multiplied by what the oscillator's divider is about to lose,
//     rounded up, so that clk_ref is never faster than it was found ("the maximum clk_ref frequency is 25 MHz", 8.2.2;
//     "must not exceed 25 MHz when accessing the OTP", 13.3; the tick generators and the watchdog count on it), then
//     the oscillator's divider to the smallest value that keeps clk_sys with its margins at or below 150 MHz (Table
//     573) - "you can change DIV while the ROSC is running, and the output clock will change frequency without
//     glitching" (8.3.7); DIV 1 only while PHASE.SHIFT is 0 ("must be set to 0 before setting div=1", Table 644).
//     Each register is read back, and clk_sys measured again: a register that did not take its value, or a clock that
//     is not the measured one times the dividers' ratio within the margins, is the raise's failure;
//   - takes the raise for the first suspect of whatever the target fails at behind it (targetFailure(): a routine
//     that does not return, a sum that differs, a port that stays busy, an access that faults - not a link that
//     is lost): open() makes itself once more, which resets the chip, and leaves the clocks as found for the rest of
//     the flashing (clockInfo().lowered) - whether it was the raise itself that failed or a routine open() ran behind
//     it. Behind open() a routine that does not return takes the rung down by itself (pollCall()); a sum that differs,
//     a hash or a stage that fails so is the caller's to lay there (lowerClock()). Either way the caller opens again
//     and goes on;
//   - stops raising on a chip where that keeps happening: raiseStrikes flashings in a row that had to lower, or one
//     that failed with the clocks as found as well - clockInfo().barred, until the writer is made anew. A flashing
//     that ran on the raised clock to its end clears the count.
// The clocks are never put back by hand: every way a flashing ends is a reset of the chip ("How a flashing ends").
// A clk_sys that stops for good under the raise takes the core's access port with it: nothing here can reset the
// chip then (the watchdog's trigger is a write through that port), close() fails and owesReset() stays true - the
// caller's reset of the chip from outside (its reset line, the debug port's CDBGRSTREQ) is what is left, told by
// chipWasReset(). FlashTuning::raiseClock false: measured only.
//
// Errata (appendix D) that touch the ROM's flash routines, XIP, the QMI, debug or the reboot path: RP2350-E19 (above,
// worked around in step 4). RP2350-E14 (A2, D.2.3: connect_internal_flash() configures the pads of pin 0 whatever CS1
// pin FLASH_DEVINFO names) concerns chip select 1 only; only chip select 0 is written here. RP2350-E11 (A2-A4, D.10.1:
// the clean-by-set/way maintenance operation retags dirty lines) needs dirty lines, which a flash window that is only
// read does not have, and the flush is the ROM's own. RP2350-E20 (A2, D.2.7): its workaround, OTP
// BOOT_FLAGS0.DISABLE_WATCHDOG_SCRATCH, makes the ROM ignore the vector - open() then ends in Error::timeout (step 6).
// RP2350-E30 (reboot() with delay_ms 0, D.2.13): reboot() is not called. RP2350-E18 and RP2350-E22 (A2/A3, D.2.5,
// D.2.9: a boot that hangs on an OTP row or a malformed block loop) would hang the boot path before the vector only if
// it reads them before "Check Watchdog Vector" - not checked; open() then ends in Error::timeout.
//
// Erase and program: "addr must be aligned to a 4096-byte sector, and count must be a multiple of 4096 bytes"
// (5.4.8.10), with the block size and the erase command the plan chose (20h, 52h, D8h: FlashPlan::EraseCall; a part
// without a row gets 20h with block size 4096 alone, 4 KiB, which any 25-series flash has); program "addr must be
// aligned to a 256-byte boundary, and count must be a multiple of 256" (5.4.8.11) - runs of sectors from a unit's stage
// in SRAM. "After the erase, the flash cache should be flushed via flash_flush_cache()" (5.4.8.10) and after the program
// (5.4.8.9: "a similar sequence is required for program operations"); so behind the last of a run of writes
// startReadable() selects the read mode - "the debugger may call ... to ensure that flash is readable following a
// program/erase operation" (5.4.8.6, of flash_enter_cmd_xip()) - and then flushes, before anything is hashed. The hashes
// read through the cached XIP window (XIP_BASE 0x10000000, 2.2): a missing flush shows as a sum that differs, not as a
// stale image left for the firmware.
//
// The speed of those reads. flash_enter_cmd_xip() is "flash_select_xip_read_mode(0, 12)" (5.4.8.6): 03h at SCK
// clk_sys/12 on the ring oscillator, an 8-byte cache line (4.4.1.1) 96 SCK periods, tens to hundreds of microseconds -
// far longer than an SWD transfer, so a read of the window through the memory access port meets a WAIT at every line,
// each taken up again behind CTRL/STAT and ABORT (Dap.hpp): about 1 ms a line on a probe, 0.6 s a sector. Two things
// make it fast, where the ROM has flash_select_xip_read_mode ('X','M', 5.4.8.14; else the reads stay as above):
//   - that routine with mode 0 (03h, the same read) and the smallest flash clock divisor that is safe, instead of
//     flash_enter_cmd_xip(), in open() and behind a program; "the clock divisor is also applied to direct mode"
//     (5.4.8.14), so erase and program clock faster too. Safe is decided from the QMI's registers as the routine
//     leaves them, read back behind the call - M0_TIMING for the window (Table 1406), DIRECT_CSR for direct mode
//     (Table 1403), since what the routine writes into their RXDELAY is not documented [assumed: rom-rxdelay] -
//     against clk_sys with its margins (above), windowsHold():
//       - setup: the QMI "captures data simultaneously with the launch of the next SCK edge, plus any delay configured
//         by RXDELAY", which "counts delay in half system clock cycles" (12.14.3.1, 12.14.3.3) - the sample is
//         (CLKDIV + RXDELAY) / 2 clk_sys periods behind the edge that made the part put the bit out, and that must be
//         windowShare of the bit's round trip at its worst: system clock to QSPI output 3.6 ns + QSPI input to
//         system clock 1.2 ns at IOVDD 1.8 V (2.5 + 1.5 ns at 3.3 V, Table 1401) + the part's tCLQV, from its row
//         in partRows: 6 ns (W25Q16JV, W25Q32JV, W25Q128JV AC Electrical Characteristics) = 10.8 ns, 7 ns
//         (PY25Q128HA, 5.3 AC Characteristics, 30 pF; XM25QH64C, 8.6) = 11.8 ns;
//       - hold: "the round-trip delay from SCK output back to SDx input provides the SDx input hold time" (12.14.3.3),
//         so a sample later than the next launch (RXDELAY > CLKDIV) may meet the next bit: refused;
//       - the part: SCK at or below fR 50 MHz for the 03h read (the W25Q's; the PY25Q128HA's is 80 MHz). FR for the
//         other instructions (104 MHz at 2.7 - 3.0 V, 133 MHz above; the same tables) needs no rule: a direct mode
//         window that holds has its SCK below 85 MHz (commandSckMost, a static_assert).
//     A part without a row (its id not in partRows, or not read): the longest tCLQV of the rows, the divisor at least
//     unknownClkdiv and SCK at or below unknownSckMost - nothing of its datasheet is known here.
//     The routine leaves the window an RXDELAY of 2 and direct mode none (read back on a chip, every mode), so
//     direct mode alone would ask for the larger divisor: where its window holds with a delay, the least that does is
//     written into DIRECT_CSR behind the routine and read back (directCsrFor(), windowsHeld()).
//     From the divisor the 03h limit allows upwards, the first that holds is taken; none up to 12, or
//     FlashTuning::divisorFromWindows false with Rom::fastClkdiv: flash_enter_cmd_xip()'s 12, or 4 unchecked. A sum
//     that differs is hashed again at doubtClkdiv or slower before it counts, and where it matches there that divisor
//     stays until the next open();
//   - no byte of it crosses the debug port but in the proof that a sector is blank (planUnit()): the target's DMA reads
//     the flash for the CRC-32s and the SHA-256s, and for a proof it copies the sector into SRAM (FlashRam::copy), read
//     from there: channel 0 (DMA_BASE 0x50000000, Table 14; CHx_READ_ADDR, WRITE_ADDR, TRANS_COUNT, CTRL_TRIG at 0x0,
//     0x4, 0x8, 0xc, Tables 1256-1259), words, both addresses incrementing, TREQ_SEL 0x3f (permanent request: unpaced),
//     CHAIN_TO itself (no chain), IRQ_QUIET; written as one run with CTRL_TRIG last, which starts it. Its reads go
//     through the uncached window. Done = BUSY 0, AHB_ERROR 0, TRANS_COUNT 0 ("the number of transfers remaining") and
//     WRITE_ADDR at the copy's end (Tables 1259, 1258, 1257). The channel performs Secure, Privileged accesses at reset
//     (SECCFG_CH0 S and P 1, Table 1292) and ACCESSCTRL "defaults to fully open access" (XIP_MAIN, Table 951; SRAM0 the
//     same), so the reset leaves it nothing to ask for; the DMA itself comes out of reset first (RESETS bit 2, Table
//     567, through the clear alias, 2.1.3; RESET_DONE, Table 566). Slowest copy: 512 lines of 96 SCK at clk_sys / 4 =
//     4.6 MHz / 4 (8.1.2.2, an A2), 43 ms; copyTime is more. A copy the DMA does not make (an error flag, not done in
//     copyTime) is no failure of the proof: the reads fall back to the window for the rest of that open(), the DMA put
//     through its reset for the hashes behind it. The proof is exact either way (every word, no checksum). A DMA that
//     does not come out of reset has made no hash either: the plan's error before any proof.
//
// Time: the caller's clock (the constructor) bounds every wait for the target - the reset, the vector, each routine:
// DHCSR is read until the bound below is over by that clock, so a wait lasts its bound and one poll more whatever the
// link's clock is, how many transfers a poll takes and whether the debug port slows the link down in the middle of it
// (Dap.hpp: on a WAIT or a damaged word). The library itself has no clock (CortexM.hpp); the few register handshakes
// beside the waits (a halt, a core register's transfer, PSM and RESETS settling) stay numbers of polls. A caller that
// bounds all it asks at once by time sets a deadline (endBy()): no wait goes on past it and no step starts after it.
// An erase and a program: the part's own times at most and a quarter more, from its row (callBoundOf(): tSE, tBE1, tBE2;
// a page tPP and 2080 SCK periods of command and data at clk_sys / 12, 5.4 ms at the slowest boot clk_sys, 4.6 MHz), a
// part without a row unknownCallTime. The other routines: no time in the datasheet; a few hundred SCK periods and two 50
// us waits in the ROM's source. The ROM's boot path up to the vector: no time in the datasheet either. Each of those
// bounds is generous by more than twice.
//
// How a flashing ends. close() resets the chip once more through its watchdog, with the same stages as open()'s reset
// (step 5: the clocks, the QMI, the XIP cache, both cores) - so whatever the flashing changed is put back by hardware
// and not by a list of writes that a failure in the middle would cut short: the oscillator's and clk_ref's dividers
// and clk_sys' source at their reset values, the QMI out of direct mode, a routine that never returned gone. A reset
// of the core alone (SYSRESETREQ) would start the image on the flashing's clocks. Before the trigger the watchdog's
// boot vector is disarmed (SCRATCH4 0, read back: a vector open() armed and the ROM did not take would send the
// reset into the stub). The reset is made once, and core 0 is held at its reset vector by the vector catch, before the
// ROM's first instruction: there PSM WDSEL and POWMAN WDSEL are put back as found - nothing is written into a chip
// whose image runs -, and close(false) lets the core go from there, close(true) leaves it held for the caller's
// reset. Where the chip's reset takes the debug state with it the core cannot be held: the halt asked for in front of
// the trigger is then gone from DHCSR (C_HALT "resets to zero on a Warm reset", C_DEBUGEN on a Cold reset,
// DDI0553B.y D1.2.39), which proves the reset; the image boots and is left alone - no second trigger, which would
// cut an image that runs with whatever it had set of the watchdog's stages and of FRCE_OFF (RP2350-E19), and no
// write of the two selections, which stay what the reset needed until the image sets its own. A reset that is not
// seen is close()'s error and the core stays halted where it was: it is never let go on a clock the flashing raised,
// and the writer owes the reset (owesReset()) until a close() or an open() makes it or the caller says the chip was
// reset from outside (chipWasReset()) - a caller must not reset core 0 alone or let it go meanwhile.
// FlashTuning::closeByChipReset false: closeAtStub(), and no clock is raised.
//
// What it costs the target: SRAM from 0x20000000 to 0x20003000 (FlashRam) and core 0's registers - and since the
// chip is reset in open(), everything the firmware had. PSM WDSEL and POWMAN WDSEL are put back as they were found in
// close() - and so that the word under the stub says another boot comes (FlashRam::WordUnderStub) -; FRCE_OFF is left 0 (its reset value, Table 563), DMA in reset as every reset leaves it.
#include "../../Devices/Quantities.hpp"
#include "../Call.hpp"
#include "../CortexM.hpp"
#include "../Dap.hpp"
#include "Rp2350FlashPlan.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <bitset>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>

namespace Kvasir { namespace Swd { namespace Rp2350 {

    /// The flash as the target's memory: the XIP window of chip select 0 (2.2: XIP_BASE; 16 MiB a chip select,
    /// 5.4.8.5 "Chip select 0 size: 16 MB" by default) and its 4096-byte sectors (5.4.8.10).
    namespace FlashMap {
        inline constexpr std::uint32_t base        = 0x1000'0000;   // XIP_BASE
        inline constexpr std::uint32_t windowBytes = 0x0100'0000;
        inline constexpr std::size_t   sectorBytes = 4096;
    }   // namespace FlashMap

    /// The target's SRAM (SRAM_BASE 0x20000000, 2.2) the flashing uses: the stub (a BKPT, the calls' return address,
    /// and a branch to itself, the watchdog vector's entry; WordUnderStub), the routines' stack (the deepest measured: 112 B,
    /// flash_range_erase; chip_rp2350 stack_bound.txt, rom_stack.py over A2 and A4 dumps - the datasheet gives none)
    /// and the sector flash_range_program reads from; behind it the sector as the DMA copied it out of the flash (the
    /// top of this header: the speed of the reads).
    namespace FlashRam {
        inline constexpr std::uint32_t stub        = 0x2000'0000;
        inline constexpr std::uint32_t returnTo    = stub;        // Thumb::bkpt
        inline constexpr std::uint32_t vectorEntry = stub + 2U;   // Thumb::branchToSelf

        /// The word the stub lies on. An image may keep there what tells one of its boots from the next (uc_log's RTT
        /// epoch, uc_log/detail/RttEpoch.hpp: the first word of SRAM, odd from a boot's start until its data are set
        /// up): the stub left behind made every boot behind a flashing look like the same one, and a reader that
        /// waited for the next boot waited for good. So close() leaves there what was found, changed: another value,
        /// and odd - the SRAM behind it is the ended boot's until the image has started, not a finished boot's.
        struct WordUnderStub {
            static constexpr std::uint32_t stub
              = (std::uint32_t{Thumb::branchToSelf} << 16U) | Thumb::bkpt;

            static constexpr std::uint32_t changed(std::uint32_t found) {
                return (found + 1U) | 1U;
            }
        };

        inline constexpr std::uint32_t stackBottom = 0x2000'0400;
        inline constexpr std::uint32_t stackTop    = 0x2000'0800;
        inline constexpr std::uint32_t buffer      = 0x2000'1000;
        inline constexpr std::uint32_t copy        = buffer + FlashMap::sectorBytes;
        inline constexpr std::uint32_t end         = copy + FlashMap::sectorBytes;
        static_assert(stackTop % 8 == 0 && stub + 4U <= stackBottom && stackTop <= buffer);
        /// A SHA-256 message's padding block (16 words, FlashPlan::shaPadding) and the word a CRC's DMA writes its data
        /// to (the sniffer sees it; nothing reads it), above the stack.
        inline constexpr std::uint32_t padding = stackTop;
        inline constexpr std::uint32_t sink    = padding + 64U;
        static_assert(sink + 4U <= buffer);
        /// A unit's stage: the 64 KiB the program call of a unit reads its sectors from, one a unit in flight. The
        /// first three lie in SRAM0 (SRAM_BASE .. 0x2003ffff, 4.2), the fourth in SRAM1 (from 0x20040000, its own
        /// power domain, 6.2.1).
        inline constexpr std::uint32_t stages      = 0x2001'0000;
        inline constexpr unsigned      stagesMost  = 4;
        inline constexpr unsigned      stagesSram0 = 3;
        inline constexpr std::uint32_t sram1       = 0x2004'0000;

        [[nodiscard]] constexpr std::uint32_t stage(unsigned slot) {
            return stages + (slot * FlashPlan::unitBytes);
        }

        static_assert(stage(stagesSram0) == sram1 && stage(stagesMost) <= 0x2008'0000U
                      && end <= stages);
    }   // namespace FlashRam

    /// The boot ROM's way in and its routines (5.4.1, Table 464; 5.4.8).
    namespace Rom {
        inline constexpr std::uint32_t end     = 0x0000'8000;   // 32 KiB (4.1)
        inline constexpr std::uint32_t magicAt = 0x10;   // 'M', 'u', 0x02, then the version byte
        inline constexpr std::uint32_t magic   = 0x0002'754DU;
        inline constexpr std::uint32_t tablePointer = 0x14;   // 16-bit

        /// "(c2 << 8) | c1" (5.4.1).
        constexpr std::uint16_t code(char c1,
                                     char c2) {
            return static_cast<std::uint16_t>((static_cast<unsigned>(c2) << 8U)
                                              | static_cast<unsigned>(c1));
        }

        namespace Code {
            inline constexpr std::uint16_t stateReset           = code('S', 'R');   // 5.4.8.1
            inline constexpr std::uint16_t connectInternalFlash = code('I', 'F');   // 5.4.8.3
            inline constexpr std::uint16_t enterCmdXip          = code('C', 'X');   // 5.4.8.6
            inline constexpr std::uint16_t exitXip              = code('E', 'X');   // 5.4.8.7
            inline constexpr std::uint16_t flushCache           = code('F', 'C');   // 5.4.8.8
            inline constexpr std::uint16_t rangeErase           = code('R', 'E');   // 5.4.8.10
            inline constexpr std::uint16_t rangeProgram         = code('R', 'P');   // 5.4.8.11
            inline constexpr std::uint16_t resetAddressTrans    = code('R', 'A');   // 5.4.8.12
            inline constexpr std::uint16_t selectXipReadMode    = code('X', 'M');   // 5.4.8.14
        }   // namespace Code

        /// flash_select_xip_read_mode()'s arguments (5.4.8.14): mode 0, "03h serial read", and the clock divisor the
        /// writer reads at (the top of this header) - flash_enter_cmd_xip() is the same with 12 (5.4.8.6).
        inline constexpr std::uint32_t xipMode03h = 0;
        inline constexpr std::uint32_t fastClkdiv = 4;
        /// flash_enter_cmd_xip()'s divisor (5.4.8.6): the slowest one a read mode is asked with.
        inline constexpr std::uint32_t slowClkdiv = 12;

        /// The entry flags (not in the datasheet: the boot ROM's rom_table.S, pico-sdk bootrom_constants.h).
        namespace Flag {
            inline constexpr std::uint16_t armSecure     = 0x0004;   // RT_FLAG_FUNC_ARM_SEC
            inline constexpr std::uint16_t armSecureWide = 0x0008;   // its pointer 32 bits wide
        }   // namespace Flag

        /// bootrom_state_reset()'s flags (5.4.8.1).
        inline constexpr std::uint32_t stateResetCurrentCore = 0x0001;
        inline constexpr std::uint32_t stateResetGlobal      = 0x0004;

        /// Entries looked at, at most: the table is far shorter, and a ROM whose table does not end within them is
        /// not understood.
        inline constexpr unsigned maxEntries = 256;

        /// Where the routines start, Thumb bit set.
        struct Routines {
            std::uint32_t stateReset{};
            std::uint32_t connectInternalFlash{};
            std::uint32_t exitXip{};
            std::uint32_t resetAddressTrans{};
            std::uint32_t enterCmdXip{};
            std::uint32_t flushCache{};
            std::uint32_t rangeErase{};
            std::uint32_t rangeProgram{};
            /// 0: not in this ROM's table - the reads stay at flash_enter_cmd_xip()'s speed (the top of this header).
            std::uint32_t selectXipReadMode{};
        };

        /// Halfwords of the ROM through a window of words, read as the walk moves on.
        template<typename M>
        class Reader {
        public:
            static constexpr std::size_t windowWords = 64;

            explicit constexpr Reader(M& memory) : memory_{memory} {}

            Result<std::uint16_t> halfword(std::uint32_t address) {
                if(address % 2U != 0 || address + 2U > end) {
                    return std::unexpected{Error::unsupported};
                }
                std::uint32_t const word = address & ~3U;
                if(!from_ || word < *from_ || word >= *from_ + (4U * windowWords)) {
                    std::uint32_t const start = word;
                    std::size_t const   words
                      = std::min<std::size_t>(windowWords, (end - start) / 4U);
                    from_.reset();
                    if(auto const r = memory_.read(start, std::span{window_}.first(words)); !r)
                    {
                        return std::unexpected{r.error()};
                    }
                    from_ = start;
                }
                return static_cast<std::uint16_t>(window_[(word - *from_) / 4U]
                                                  >> (8U * (address & 2U)));
            }

        private:
            M&                                     memory_;
            std::array<std::uint32_t, windowWords> window_{};
            std::optional<std::uint32_t>           from_{};
        };

        /// The routines, from the table the ROM points to. Error::unsupported: no RP2350 boot ROM (magic), a routine
        /// missing (but selectXipReadMode, which only makes the reads faster), a table not understood. Reads only.
        template<typename M>
        Result<Routines> find(M& memory) {
            auto const head = memory.read32(magicAt);
            if(!head) { return std::unexpected{head.error()}; }
            if((*head & 0x00FF'FFFFU) != magic) { return std::unexpected{Error::unsupported}; }
            Reader<M>  rom{memory};
            auto const table = rom.halfword(tablePointer);
            if(!table) { return std::unexpected{table.error()}; }

            Routines                                      found{};
            std::array<std::uint32_t*, 9> const           slots{&found.stateReset,
                                                                &found.connectInternalFlash,
                                                                &found.exitXip,
                                                                &found.resetAddressTrans,
                                                                &found.enterCmdXip,
                                                                &found.flushCache,
                                                                &found.rangeErase,
                                                                &found.rangeProgram,
                                                                &found.selectXipReadMode};
            static constexpr std::array<std::uint16_t, 9> codes{Code::stateReset,
                                                                Code::connectInternalFlash,
                                                                Code::exitXip,
                                                                Code::resetAddressTrans,
                                                                Code::enterCmdXip,
                                                                Code::flushCache,
                                                                Code::rangeErase,
                                                                Code::rangeProgram,
                                                                Code::selectXipReadMode};
            static constexpr std::size_t                  required = 8;   // the first ones
            std::uint32_t                                 at       = *table;
            for(unsigned entry = 0; entry < maxEntries; ++entry) {
                auto const symbol = rom.halfword(at);
                if(!symbol) { return std::unexpected{symbol.error()}; }
                if(*symbol == 0) { break; }
                auto const flags = rom.halfword(at + 2U);
                if(!flags) { return std::unexpected{flags.error()}; }
                std::uint32_t const content = at + 4U;
                if((*flags & Flag::armSecure) != 0) {
                    // the content halfwords of the flag bits below come first
                    auto const index = static_cast<unsigned>(
                      std::popcount(static_cast<unsigned>(*flags & (Flag::armSecure - 1U))));
                    auto const low = rom.halfword(content + (2U * index));
                    if(!low) { return std::unexpected{low.error()}; }
                    std::uint32_t pointer = *low;
                    if((*flags & Flag::armSecureWide) != 0) {
                        auto const high = rom.halfword(content + (2U * index) + 2U);
                        if(!high) { return std::unexpected{high.error()}; }
                        pointer |= std::uint32_t{*high} << 16U;
                    }
                    for(std::size_t i = 0; i < codes.size(); ++i) {
                        if(codes[i] == *symbol && *slots[i] == 0) { *slots[i] = pointer; }
                    }
                }
                at = content + (2U * static_cast<unsigned>(std::popcount(unsigned{*flags})));
            }
            for(std::size_t i = 0; i < slots.size(); ++i) {
                std::uint32_t const pointer = *slots[i];
                if(pointer == 0 && i >= required) { continue; }
                if(pointer == 0 || (pointer & 1U) == 0 || pointer >= end) {
                    return std::unexpected{Error::unsupported};
                }
            }
            return found;
        }
    }   // namespace Rom

    /// The registers open() writes (2.2 base addresses; the tables named at each).
    namespace FlashRegisters {
        inline constexpr std::uint32_t watchdogCtrl
          = 0x400D'8000;   // WATCHDOG_BASE + 0x000, Table 1359
        inline constexpr std::uint32_t scratch4   = 0x400D'801C;   // + 0x01c .. 0x028, Table 1358
        inline constexpr std::uint32_t scratch5   = 0x400D'8020;
        inline constexpr std::uint32_t scratch6   = 0x400D'8024;
        inline constexpr std::uint32_t scratch7   = 0x400D'8028;
        inline constexpr std::uint32_t psmFrceOff = 0x4001'8004;   // PSM_BASE + 0x004, Table 563
        inline constexpr std::uint32_t psmWdsel   = 0x4001'8008;   // PSM_BASE + 0x008, Table 564
        inline constexpr std::uint32_t psmDone    = 0x4001'800C;   // PSM_BASE + 0x00c, Table 565
        inline constexpr std::uint32_t resetsSet
          = 0x4002'2000;   // RESETS_BASE + RESET, set alias (2.1.3)
        inline constexpr std::uint32_t resetsClear
          = 0x4002'3000;   // RESETS_BASE + RESET, clear alias (2.1.3)
        inline constexpr std::uint32_t resetsDone = 0x4002'0008;   // RESET_DONE, Table 566
        inline constexpr std::uint32_t sysCfgAuxCtrl
          = 0x4000'8014;   // SYSCFG_BASE + 0x014, Table 1435
        inline constexpr std::uint32_t powmanWdsel
          = 0x4010'0030;   // POWMAN_BASE + 0x030, Table 522
        inline constexpr std::uint32_t tickWatchdogCtrl
          = 0x4010'8030;   // TICKS_BASE + 0x030 WATCHDOG_CTRL, Table 662
        inline constexpr std::uint32_t tickWatchdogCycles
          = 0x4010'8034;   // TICKS_BASE + 0x034 WATCHDOG_CYCLES, Table 663
        /// WATCHDOG_CTRL.ENABLE (bit 0), WATCHDOG_CYCLES (bits 8:0; Tables 662, 663).
        inline constexpr std::uint32_t tickEnable     = 1U << 0U;
        inline constexpr std::uint32_t tickCyclesMask = 0x1FFU;
        /// The boot ROM's count for a tick it starts itself: clk_ref "running from the ROSC at approx 12 MHz"
        /// (pico-bootrom-rp2350 varm_apis.c, reboot()). Only the trigger needs the tick here, not its period.
        inline constexpr std::uint32_t tickCycles = 12;

        inline constexpr std::uint32_t ctrlTrigger = 1U << 31U;
        /// CTRL with ENABLE 0 and the three PAUSE bits as they reset (1).
        inline constexpr std::uint32_t ctrlOff = (1U << 26U) | (1U << 25U) | (1U << 24U);
        /// FRCE_OFF / DONE: PROC1 (Tables 563, 565).
        inline constexpr std::uint32_t psmProc1 = 1U << 24U;
        /// RESETS: DMA (Table 567).
        inline constexpr std::uint32_t resetsDma = 1U << 2U;
        /// POWMAN WDSEL's fields: RESET_PSM, RESET_SWCORE, RESET_POWMAN, RESET_POWMAN_ASYNC (Table 522).
        inline constexpr std::uint32_t powmanWdselFields = 0x0000'1111U;
        /// "Password-protected POWMAN registers require a password (0x5AFE) to be written to the top 16 bits" (6.4).
        inline constexpr std::uint32_t powmanPassword = 0x5AFE'0000U;
        inline constexpr std::uint32_t vectorMagic    = 0xB007'C0D3U;
        inline constexpr std::uint32_t vectorXor      = 0x4FF8'3F2DU;   // -0xb007c0d3
        /// Every stage but PROC_COLD (bit 0): bits 24..1.
        inline constexpr std::uint32_t wdselAllButProcCold = 0x01FF'FFFEU;
        inline constexpr std::uint32_t resetsSysCfg        = 1U << 20U;
        inline constexpr std::uint32_t auxCtrlPowmanLposc  = 1U << 0U;
        inline constexpr std::uint32_t ipsrMask            = 0x1FFU;
        /// PRIMASK 1, CONTROL / FAULTMASK / BASEPRI 0: the "current state" register (DCRSR 0b00010100).
        inline constexpr std::uint32_t stateMasked = 0x0000'0001U;
        static_assert(vectorXor == 0U - vectorMagic);

        /// CLOCKS (CLOCKS_BASE 0x40010000, 2.2): clk_ref and clk_sys (Tables 588-593).
        /// CLK_REF_CTRL: SRC 1:0 (0: rosc_clksrc_ph). CLK_REF_DIV: INT 23:16, "can be changed on-the-fly".
        /// CLK_SYS_CTRL: AUXSRC 7:5 (2: rosc_clksrc), SRC 0. CLK_SYS_DIV: INT 31:16, FRAC 15:0. CLK_SYS_SELECTED:
        /// one-hot, bit 1 the auxiliary mux.
        inline constexpr std::uint32_t clkRefCtrl     = 0x4001'0030;
        inline constexpr std::uint32_t clkRefDiv      = 0x4001'0034;
        inline constexpr std::uint32_t clkSysCtrl     = 0x4001'003C;
        inline constexpr std::uint32_t clkSysDiv      = 0x4001'0040;
        inline constexpr std::uint32_t clkSysSelected = 0x4001'0044;
        inline constexpr std::uint32_t clkSrcMask     = 0x3U;
        inline constexpr std::uint32_t clkSysSrcAux   = 1U << 0U;
        inline constexpr std::uint32_t clkSysAuxMask  = 7U << 5U;
        inline constexpr std::uint32_t clkSysAuxRosc  = 2U << 5U;
        inline constexpr std::uint32_t clkDivOne      = 0x0001'0000U;
        /// ROSC (ROSC_BASE 0x400e8000, 2.2): FREQA (Table 639), DIV (Table 643), PHASE (Table 644).
        inline constexpr std::uint32_t roscFreqA   = 0x400E'8004;
        inline constexpr std::uint32_t roscDiv     = 0x400E'8014;
        inline constexpr std::uint32_t roscPhase   = 0x400E'8018;
        inline constexpr std::uint32_t roscDivPass = 0xAA00U;   // "set to 0xaa00 + div"
        /// FREQA's DS1_RANDOM and DS0_RANDOM.
        inline constexpr std::uint32_t roscRandom     = (1U << 7U) | (1U << 3U);
        inline constexpr std::uint32_t roscPhaseShift = 0x3U;
        /// QMI (XIP_QMI_BASE 0x400d0000, 2.2): direct mode (Tables 1403-1405) and window 0's timing (Table 1406).
        inline constexpr std::uint32_t qmiDirectCsr = 0x400D'0000;
        inline constexpr std::uint32_t qmiDirectTx  = 0x400D'0004;
        inline constexpr std::uint32_t qmiDirectRx  = 0x400D'0008;
        inline constexpr std::uint32_t qmiM0Timing  = 0x400D'000C;

        namespace Direct {   // DIRECT_CSR (Table 1403), DIRECT_TX (Table 1404)
            inline constexpr std::uint32_t enable       = 1U << 0U;
            inline constexpr std::uint32_t busy         = 1U << 1U;
            inline constexpr std::uint32_t assertCs0    = 1U << 2U;
            inline constexpr std::uint32_t rxEmpty      = 1U << 16U;
            inline constexpr unsigned      clkdivShift  = 22U;
            inline constexpr std::uint32_t clkdivMask   = 0xFFU;
            inline constexpr unsigned      rxdelayShift = 30U;
            inline constexpr std::uint32_t rxdelayMost  = 3U;   // two bits
            inline constexpr std::uint32_t noPush       = 1U << 20U;
        }   // namespace Direct

        /// POWMAN STATE (POWMAN_BASE + 0x038, Table 524): CURRENT 3:0, bit 1 SRAM0, bit 0 SRAM1, "1 = powered down".
        inline constexpr std::uint32_t powmanState     = 0x4010'0038;
        inline constexpr std::uint32_t powmanSram0Down = 1U << 1U;
        inline constexpr std::uint32_t powmanSram1Down = 1U << 0U;
        /// DWT_CYCCNT (DDI0553B.y D1.2.59): the core's cycle counter.
        inline constexpr std::uint32_t dwtCyccnt = 0xE000'1004;
        /// The flash part's instructions used here (W25Q16JV / W25Q32JV / W25Q128JV, "Instructions": Read Status
        /// Register-1 05h, Read Status Register-2 35h, Erase / Program Resume 7Ah) and status bits (S0 BUSY; S15 SUS,
        /// bit 7 of register 2).
        inline constexpr std::uint8_t partReadStatus1 = 0x05;
        inline constexpr std::uint8_t partReadStatus2 = 0x35;
        /// Read JEDEC ID (9Fh; the same sheets, and PY25Q128HA "Read Identification (RDID) (9FH)").
        inline constexpr std::uint8_t partReadId    = 0x9F;
        inline constexpr std::uint8_t partResume    = 0x7A;
        inline constexpr std::uint8_t partBusy      = 1U << 0U;
        inline constexpr std::uint8_t partSuspended = 1U << 7U;

        /// DMA channel 0 (DMA_BASE, Table 14; Tables 1256-1259): READ_ADDR, WRITE_ADDR, TRANS_COUNT, CTRL_TRIG in a row.
        inline constexpr std::uint32_t dmaChannel0 = 0x5000'0000;

        namespace DmaCtrl {   // CTRL_TRIG (Table 1259)
            inline constexpr std::uint32_t enable        = 1U << 0U;
            inline constexpr std::uint32_t sizeWord      = 2U << 2U;   // DATA_SIZE
            inline constexpr std::uint32_t incrRead      = 1U << 4U;
            inline constexpr std::uint32_t incrWrite     = 1U << 6U;
            inline constexpr std::uint32_t chainToSelf   = 0U
                                                        << 13U;   // CHAIN_TO = channel 0: no chain
            inline constexpr std::uint32_t treqPermanent = 0x3FU << 17U;   // TREQ_SEL 63: unpaced
            inline constexpr std::uint32_t irqQuiet      = 1U << 23U;
            inline constexpr std::uint32_t busy          = 1U << 26U;
            inline constexpr std::uint32_t ahbError      = 1U << 31U;
            inline constexpr std::uint32_t copyWords
              = enable | sizeWord | incrRead | incrWrite | chainToSelf | treqPermanent | irqQuiet;
            /// WRITE_ERROR, READ_ERROR: "Write one to clear" - a trigger with them set starts clean.
            inline constexpr std::uint32_t writeError = 1U << 29U;
            inline constexpr std::uint32_t readError  = 1U << 30U;
            inline constexpr std::uint32_t sniffEn    = 1U << 25U;
            /// TREQ_SEL 54: DREQ_SHA256 (Table 1254), the accelerator asks for one block at a time (12.13.4).
            inline constexpr std::uint32_t treqSha256 = 54U << 17U;
            /// A CRC: words read (from the flash window or RAM) into one sink word, every one seen by the sniffer
            /// (X5's 0x02fe0019 on a chip, errors cleared).
            inline constexpr std::uint32_t crcWords = enable | sizeWord | incrRead | chainToSelf
                                                    | treqPermanent | irqQuiet | sniffEn
                                                    | writeError | readError;
            /// A SHA-256 message: words into WDATA, paced by the accelerator (X11's 0x00ec0019, errors cleared).
            inline constexpr std::uint32_t shaWords = enable | sizeWord | incrRead | chainToSelf
                                                    | treqSha256 | irqQuiet | writeError
                                                    | readError;
        }   // namespace DmaCtrl

        /// The DMA's sniffer (Tables 1287, 1288): SNIFF_CTRL EN, DMACH 0, CALC 1 (CRC-32, bit-reversed data), OUT_REV,
        /// OUT_INV, with SNIFF_DATA seeded all ones - zlib's CRC-32 (12.6.8.2; chip_rp_common DmaCrc.hpp crc32(), X5
        /// over the flash window on a chip).
        inline constexpr std::uint32_t sniffCtrl = 0x5000'0454;
        inline constexpr std::uint32_t sniffData = 0x5000'0458;
        inline constexpr std::uint32_t sniffCrc32
          = (1U << 0U) | (1U << 5U) | (1U << 10U) | (1U << 11U);
        inline constexpr std::uint32_t sniffSeedCrc = 0xFFFF'FFFFU;

        /// The SHA-256 accelerator (SHA256_BASE 0x400f8000, Table 1389): CSR, WDATA, SUM0..7.
        inline constexpr std::uint32_t shaCsr   = 0x400F'8000;
        inline constexpr std::uint32_t shaWdata = 0x400F'8004;
        inline constexpr std::uint32_t shaSum0  = 0x400F'8008;

        namespace Sha {   // CSR (Table 1390)
            inline constexpr std::uint32_t start    = 1U << 0U;
            inline constexpr std::uint32_t sumValid = 1U << 2U;
            inline constexpr std::uint32_t errNotReady
              = 1U << 4U;   // ERR_WDATA_NOT_RDY, write one to clear
            inline constexpr std::uint32_t dmaSizeWord = 2U << 8U;
            inline constexpr std::uint32_t bswap       = 1U << 12U;
            /// A new message: START, 32-bit DREQ transfers, BSWAP as it resets (the memory's little-endian words into
            /// the big-endian message words: X11), an old ERR cleared.
            inline constexpr std::uint32_t begin = start | dmaSizeWord | bswap | errNotReady;
        }   // namespace Sha

        /// RESETS: SHA256 (Table 567).
        inline constexpr std::uint32_t resetsSha256 = 1U << 17U;
        /// Status register 2's QE (S9, bit 1 of the byte 35h reads: W25Q32JV "Quad Enable (QE)", PY25Q128HA 6.1).
        inline constexpr std::uint8_t partQuadEnable = 1U << 1U;
    }   // namespace FlashRegisters

    /// What the flashing made of the target's clock (the top of this header, "The target's clock").
    enum class ClockRung : std::uint8_t {
        asFound,   // the clocks the chip's reset left
        rosc       // clk_sys on the ring oscillator, its divider lowered
    };

    /// What the writer assumes of the chip beyond the datasheet and the measurements it stands on, one switch each:
    /// a board on which one does not hold flashes with it false, as before.
    struct FlashTuning {
        /// The debugger reaches the flash part through the QMI's direct mode while the core sits in the stub: the
        /// part's status is read, and waited for, behind every open().
        bool waitReady{true};
        /// clk_sys is raised on the ring oscillator. Needs closeByChipReset: nothing else puts the clocks back.
        bool raiseClock{true};
        /// The flash clock divisor is the smallest whose sample windows, read back from the QMI, hold; false:
        /// Rom::fastClkdiv, unchecked.
        bool divisorFromWindows{true};
        /// close() ends in the watchdog's reset of the chip; false: the core is left halted at the stub and the
        /// caller's reset of the core follows.
        bool closeByChipReset{true};
        /// POWMAN STATE.CURRENT is believed: an SRAM0 it calls powered down refuses the flashing.
        bool powerDomains{true};
    };

    /// What the caller does at two points of a flashing: its debug port's speed is its own.
    struct NoFlashHooks {
        /// The chip's reset is over and the core is caught at the vector: what the reset made of the debug link
        /// (its WAITs, a clock halved for them) can be taken back.
        static constexpr void settled() {}

        /// A routine of the ROM has returned.
        static constexpr void returned() {}
    };

    /// The flash written through the boot ROM (the top of this header). `C`: a CortexM on core 0's memory access port.
    /// `Clock`: whatever bounds the waits, `clock.now()` a std::chrono::duration that never goes back. `Hooks`:
    /// NoFlashHooks' two functions.
    template<typename C, typename Clock, typename Hooks = NoFlashHooks>
    class FlashWriter {
    public:
        using Bound      = std::chrono::duration<std::uint32_t, std::milli>;
        using SectorData = std::span<std::byte const, FlashMap::sectorBytes>;
        using Hertz      = Units::Hertz;
        /// A frequency in the arithmetic that outgrows 32 bits (a clock times a divider, a margin on top).
        using WideHertz   = mp_units::quantity<mp_units::si::hertz, std::uint64_t>;
        using Percent     = Units::Percent;
        using Picoseconds = std::chrono::duration<std::uint64_t, std::pico>;
        using Nanoseconds = std::chrono::duration<std::uint64_t, std::nano>;

        /// clk_sys at most (Table 573). clk_ref has a limit too ("must not exceed 25 MHz when accessing the OTP",
        /// 13.3): it is held at or below what it was found at, planRaise().
        static constexpr Hertz clkSysMost = Units::hertz(150'000'000);
        /// The margins on a measured clk_sys before a limit is computed from it: the drift of a ring oscillator that
        /// is not trimmed once the chip works (8.1.2.2 gives no figure: this is the writer's), and the randomisation
        /// of its drive strengths while FREQA has a DSx_RANDOM bit set (8.3.6).
        static constexpr Percent drift         = Units::percent(10);
        static constexpr Percent randomisation = Units::percent(22);
        /// A read bit's way through the pads: system clock to QSPI output + QSPI input to system clock, the larger sum
        /// of Table 1401's two supplies (3.6 + 1.2 ns at 1.8 V; 2.5 + 1.5 ns at 3.3 V) - the writer does not know
        /// IOVDD. With the part's tCLQV (its row) it is the bit's round trip; a sample window holds with windowShare
        /// of that.
        static constexpr Picoseconds padsRoundTrip{4800};
        static constexpr Percent     windowShare = Units::percent(110);
        /// fR, the 03h read's clock at most (W25Q16JV, W25Q32JV, W25Q128JV AC Electrical Characteristics: 50 MHz; the
        /// PY25Q128HA's is 80 MHz, 5.3 AC Characteristics; the XM25QH64C's 66 MHz, 8.6).
        static constexpr Hertz readSckMost = Units::hertz(50'000'000);

        /// The flash part's JEDEC id as 9Fh gives it: manufacturer, memory type, capacity.
        using PartId = std::array<std::uint8_t, 3>;

        /// What the writer knows of a flash part beyond the instructions the boot ROM itself sends: that 35h reads
        /// status register 2 with SUS in its bit 7 (S15) and that 7Ah resumes a suspended erase or program, and its
        /// clock low to output valid. Each row is read in the part's datasheet ("Manufacturer and Device
        /// Identification", "Instructions", "AC Electrical Characteristics"): W25Q16JV, W25Q32JV, W25Q128JV -IQ/JQ
        /// (EFh 40h 15h / 16h / 18h) and -IM/JM (EFh 70h ..), tCLQV 6 ns; PY25Q128HA (85h 20h 18h, "Table ID
        /// Definitions"; "SUS bit ... (S15)", "Program/Erase Resume (7AH)"; tCLQV 7 ns at 30 pF, 5.3).
        ///
        /// Beside it what a flashing by units needs (the same chapters): the size, whether QE is fixed to 1 ("factory
        /// fixed default for part numbers with ordering options IQ & JQ", "factory default" 0 for IM / JM: W25Q32JV
        /// "Quad Enable (QE)"; the PY25Q128HA's is non-volatile, 6.1), the clock of the reads other than 03h (FR, the
        /// lower one, 2.7 - 3.0 V), the page program and erase times typical and at most (W25Q16JV 10.6, W25Q32JV 8.6,
        /// W25Q128JV 9.6 "AC Electrical Characteristics": tPP 0.4 / 3 ms, tSE 45 / 400, tBE1 120 / 1600, tBE2 150 /
        /// 2000; PY25Q128HA 5.4 "AC Characteristics for Program and Erase": 0.5 / 2.4, 50 / 240, 160 / 800, 300 /
        /// 1200; its 4READ 104 MHz, 5.3).
        ///
        /// XM25QH64C (20h 40h 17h, 7.1.1 "Manufacturer and Device Identification"; SUS is S15, 6.1.8; "Erase / Program
        /// Resume (7Ah)"): 8.6 "AC Electrical Characteristics", tCLQV 7 ns at 30 pF, fR 66 MHz, tPP 0.5 / 3 ms, tSE 40 /
        /// 400, tBE1 120 / 900, tBE2 250 / 1800. FR is 133 MHz, but BBh and EBh reach 108 MHz with the dummy cycles as
        /// delivered (6.1.13, DC 00: 4 and 6, the M7-0 clocks among them - what the ROM's read modes send); a part whose
        /// DC bits were changed reads wrong in them, and the read ladder's control finds it. QE is fixed to 1 or 0 as
        /// delivered by the ordering option (6.1.10), and both options answer the same id: read, not assumed. The maker
        /// gives the id to the XM25QH64D as well; its datasheet was not read.
        struct PartRow {
            PartId               id{};
            Picoseconds          clockToOutput{};
            std::uint32_t        bytes{};
            bool                 qeFixed{};
            Hertz                fastReadMost{};
            FlashPlan::PartTimes times{};
        };

        static constexpr FlashPlan::PartTimes w25qTimes{
          .page   = {std::chrono::microseconds{400},    std::chrono::milliseconds{3}},
          .sector = { std::chrono::milliseconds{45},  std::chrono::milliseconds{400}},
          .half   = {std::chrono::milliseconds{120}, std::chrono::milliseconds{1600}},
          .block  = {std::chrono::milliseconds{150}, std::chrono::milliseconds{2000}}
        };

        static constexpr FlashPlan::PartTimes py25Times{
          .page   = {std::chrono::microseconds{500}, std::chrono::microseconds{2400}},
          .sector = { std::chrono::milliseconds{50},  std::chrono::milliseconds{240}},
          .half   = {std::chrono::milliseconds{160},  std::chrono::milliseconds{800}},
          .block  = {std::chrono::milliseconds{300}, std::chrono::milliseconds{1200}}
        };

        /// A W25Q..JV row: type 40h (IQ/JQ, QE fixed) or 70h (IM/JM), its capacity byte and size.
        [[nodiscard]] static constexpr PartRow w25qJv(std::uint8_t  type,
                                                      std::uint8_t  capacity,
                                                      std::uint32_t bytes) {
            return PartRow{
              .id            = {0xEF, type, capacity},
              .clockToOutput = Picoseconds{6000},
              .bytes         = bytes,
              .qeFixed       = type == 0x40,
              .fastReadMost  = Units::hertz(104'000'000),
              .times         = w25qTimes
            };
        }

        static constexpr FlashPlan::PartTimes xm25qh64cTimes{
          .page   = {std::chrono::microseconds{500},    std::chrono::milliseconds{3}},
          .sector = { std::chrono::milliseconds{40},  std::chrono::milliseconds{400}},
          .half   = {std::chrono::milliseconds{120},  std::chrono::milliseconds{900}},
          .block  = {std::chrono::milliseconds{250}, std::chrono::milliseconds{1800}}
        };

        static constexpr std::array<PartRow, 8> partRows{
          w25qJv(0x40, 0x15, 2U << 20U),
          w25qJv(0x40, 0x16, 4U << 20U),
          w25qJv(0x40, 0x18, 16U << 20U),
          w25qJv(0x70, 0x15, 2U << 20U),
          w25qJv(0x70, 0x16, 4U << 20U),
          w25qJv(0x70, 0x18, 16U << 20U),
          PartRow{.id            = {0x85, 0x20, 0x18},
                  .clockToOutput = Picoseconds{7000},
                  .bytes         = 16U << 20U,
                  .qeFixed       = false,
                  .fastReadMost  = Units::hertz(104'000'000),
                  .times         = py25Times     },
          PartRow{.id            = {0x20, 0x40, 0x17},
                  .clockToOutput = Picoseconds{7000},
                  .bytes         = 8U << 20U,
                  .qeFixed       = false,
                  .fastReadMost  = Units::hertz(108'000'000),
                  .times         = xm25qh64cTimes},
        };

        /// The row of the part with `id`; nullopt: none - a part the writer sends nothing but what the ROM sends
        /// itself, and reads slowly (unknownClkdiv, unknownSckMost).
        [[nodiscard]] static constexpr std::optional<PartRow> partRow(PartId id) {
            for(auto const& row : partRows) {
                if(row.id == id) { return row; }
            }
            return {};
        }

        /// A part without a row: its tCLQV taken as the slowest row's, the flash clock divisor at least this (the
        /// divisor the writer read with before it looked at the windows), and its SCK at or below unknownSckMost.
        static constexpr Picoseconds   unknownClockToOutput{7000};
        static constexpr std::uint32_t unknownClkdiv  = 4;
        static constexpr Hertz         unknownSckMost = Units::hertz(25'000'000);

        /// flash_select_xip_read_mode()'s modes (5.4.8.14): 03h serial, 0Bh serial with 8 wait cycles, BBh dual-IO,
        /// EBh quad-IO (the MODE bits "driven to 0": the part stays in serial command state).
        enum class ReadMode : std::uint8_t { read03h, fast0Bh, dualBBh, quadEBh };

        /// The clock a flashing runs on.
        struct ClockInfo {
            /// the clocks the target is on by what the writer saw: as found from a reset it saw, raised from a
            /// raise it measured - an open() that fails in front of its reset leaves what the last one told
            ClockRung rung{};
            /// false: the cycle counter gave no measure - the clocks stay as found
            bool measured{};
            /// clk_sys at open(), the measure's upper end, and its lower end: clk_sys was between the two
            Hertz found{};
            Hertz foundLeast{};
            /// what every limit is computed from: clk_sys now, with its margins
            Hertz bound{};
            /// the flash clock divisor of the read mode (flash_enter_cmd_xip's: 12)
            std::uint8_t divisor{};
            /// the divisor stands on the QMI's windows as read back
            bool windowsChecked{};
            /// the SRAM1 power domain is up (Table 524)
            bool sram1{};
            /// failures behind a raise that took the rung down
            std::uint8_t lowered{};
            /// the raise failed in raiseStrikes flashings in a row (or once without the clocks as found curing it):
            /// this writer leaves the clocks as found from then on
            bool barred{};
            /// the read mode the flash is read in (climbLadder(); 03h from every open())
            ReadMode readMode{};
            /// a sum that differed was hashed again in 03h and matched there: the flashing stays in 03h
            bool readFellBack{};
        };

        /// Flashings in a row whose raise had to be lowered before the writer stops raising (ClockInfo::barred): a
        /// chip on which the raise does not work flashes as found, without a failed try in front of every flashing.
        static constexpr std::uint8_t raiseStrikes = 2;

        static constexpr std::uint32_t base        = FlashMap::base;
        static constexpr std::size_t   sectorBytes = FlashMap::sectorBytes;

        /// The ROM's boot path up to the vector (not documented).
        static constexpr Bound vectorTime{1000};
        static constexpr Bound shortCallTime{100};   // the routines other than erase and program
        static constexpr Bound copyTime{50};         // the DMA's copy of a sector, <= 43 ms
        /// The flash part ready (BUSY 0) behind an open(): longer than a sector's erase lasts at most (tSE 400 ms, the
        /// rows' longest).
        static constexpr Bound readyTime{1000};
        /// The closing reset with the core held at its vector: the chip's reset and the catch, given as long as
        /// open()'s reset and boot path (some 3 ms on a chip) - a reset that comes late must not be taken
        /// for one that did not come, there is no second one.
        static constexpr Bound catchTime{vectorTime};
        /// One measure of clk_sys with all its windows.
        static constexpr Bound measureTime{300};
        /// What the lists of accesses are paced with (MemAp::paceLists()) while clk_sys is the boot clock, as slow as
        /// 4.6 MHz (8.1.2.2): the access port makes an access in clk_sys cycles, about ten of them by measurement - at
        /// 10.85 MHz behind a 50 MHz line lists went through with 40 idle cycles and ended at a WAIT without. At 4.6
        /// MHz that is 94 cycles of such a line; a slower line has more time.
        static constexpr std::uint8_t bootPace{120};
        /// A measure's window: this many times the longer of its two reads, and never shorter than measureWindow.
        static constexpr std::uint32_t                                    measureBrackets = 100;
        static constexpr std::chrono::duration<std::uint32_t, std::micro> measureWindow{2000};
        /// Reads of RESET_DONE for SYSCFG to come out of reset, and of PSM DONE for a forced block to change: a
        /// register's own settling, no time.
        static constexpr unsigned resetDonePolls = 100;

        /// Words of the probe's RAM one FlashWriter keeps for its reads (1 KiB): a quarter of a sector at a time.
        static constexpr std::size_t chunkWords = 256;

        /// The caller's clock's time.
        using Time = decltype(std::declval<Clock&>().now());

        constexpr FlashWriter(C&          cpu,
                              Clock&      clock,
                              FlashTuning tuning = {},
                              Hooks       hooks  = {})
          : cpu_{cpu}
          , clock_{clock}
          , tuning_{tuning}
          , hooks_{hooks} {}

        /// A flashing starts: the clock may be raised as far as the tuning allows again (a failure behind a raise
        /// keeps the rest of its flashing below it) - unless the raise is barred: it was lowered in raiseStrikes
        /// flashings in a row, or in the last one without the clocks as found curing the failure (a clock that
        /// stopped: nothing the writer does frees that chip, and the next raise would stop it again). A flashing that
        /// ran raised without being lowered clears the count.
        constexpr void newFlashing() {
            if(info_.lowered != 0) {
                strikes_ = uncured_ ? raiseStrikes : static_cast<std::uint8_t>(strikes_ + 1U);
            } else if(ranRaised_ && strikes_ < raiseStrikes) {
                strikes_ = 0;
            }
            strikes_      = std::min(strikes_, raiseStrikes);
            uncured_      = false;
            ranRaised_    = false;
            info_.barred  = strikes_ >= raiseStrikes;
            ceiling_      = info_.barred ? ClockRung::asFound : ClockRung::rosc;
            info_.lowered = 0;
            // the image's units, their checks and what is known of the part's size are this flashing's
            info_.readFellBack = false;
            inImage_.reset();
            presentOf_.fill(0);
            verifiedOf_.fill(0);
            stated_.reset();
            proven_ = 0;
        }

        [[nodiscard]] constexpr ClockInfo const& clockInfo() const { return info_; }

        /// The flash part's id as the last open() read it (9Fh, once the part was ready); nullopt: not read
        /// (FlashTuning::waitReady false, or open() did not get there).
        [[nodiscard]] constexpr std::optional<PartId> const& partId() const { return partId_; }

        /// The chip still carries what a flashing made of it - the core halted in the writer's stub or in a routine,
        /// maybe a raised clock - because the reset that ends a flashing was not made or not seen (close()'s error,
        /// or no close() yet). Until close() succeeds the core must not be let go or reset alone: the caller's reset
        /// of the core is close() then.
        [[nodiscard]] constexpr bool owesReset() const {
            return tuning_.closeByChipReset && touched_;
        }

        /// Where core 0 is, seen from the writer's stub (whereIsCore()).
        enum class CoreAt : std::uint8_t {
            elsewhere,   // it runs its image, or was halted somewhere else: not a writer's
            routine,   // the stub stands and the core runs: a routine that goes on, to be looked at again
            stub   // it is halted in the stub
        };

        /// Whether core 0 stands where a flashing left it. Told from a halt somebody asked for by two things together:
        /// the two instructions of the stub stand at FlashRam::stub, and the PC is at one of them. Only read.
        Result<CoreAt> whereIsCore() {
            auto const s = cpu_.status();
            if(!s) { return std::unexpected{s.error()}; }
            auto const under = cpu_.memory().read32(FlashRam::stub);
            if(!under) { return std::unexpected{under.error()}; }
            if(*under != stubWords) { return CoreAt::elsewhere; }
            if(!s->halted) { return CoreAt::routine; }
            auto const pc = cpu_.readRegister(CoreRegister::pc);
            if(!pc) { return std::unexpected{pc.error()}; }
            return *pc == FlashRam::returnTo || *pc == FlashRam::vectorEntry ? CoreAt::stub
                                                                             : CoreAt::elsewhere;
        }

        /// Whether a flashing of another writer on this chip stopped in its middle (its debugger restarted: a panic,
        /// its supply): core 0 halted in the writer's stub, on the clocks that flashing raised. It stays there for
        /// good, and a reset of the core alone would start the image on those clocks. CoreAt::stub: the chip's reset
        /// is owed from here on (owesReset()), and close() makes it.
        Result<CoreAt> findLeftBehind() {
            if(touched_) { return CoreAt::elsewhere; }
            auto const at = whereIsCore();
            if(!at || *at != CoreAt::stub) { return at; }
            touched_ = true;
            // what the image had set of them went with the other writer: their reset values, 0 (PSM WDSEL Table 564,
            // POWMAN WDSEL Table 522)
            found_.emplace();
            underStub_
              = stubWords;   // close() leaves another word than the stub's there (WordUnderStub)
            return at;
        }

        /// The caller reset the whole chip itself (its reset line, the debug port's reset request): its clocks, its
        /// flash interface and the watchdog's selections are a reset's, nothing is owed and nothing is put back.
        constexpr void chipWasReset() {
            cpu_.memory().paceLists(0);
            open_    = false;
            touched_ = false;
            raised_  = false;
            found_.reset();
            info_.rung = ClockRung::asFound;
        }

        /// The last open() ended because the flash part stayed BUSY for readyTime (an erase of the firmware's, or of
        /// a flashing that was cut, still under way): to be asked again.
        [[nodiscard]] constexpr bool partBusy() const { return partBusy_; }

        /// From here on, until another call (nullopt: none): no wait goes on past `deadline` by the clock, and no step
        /// starts after it - the steps are open()'s parts (the ROM's table, the halt and the preparation, the reset
        /// and the vector, the core's state), each routine's call, a hash, a stage;
        /// Error::timeout. The step under way when it passes ends whole: a routine's call is the longest, its
        /// registers set and read (CortexM::registerPolls each) and one poll of its wait.
        constexpr void endBy(std::optional<Time> deadline) { deadline_ = deadline; }

        [[nodiscard]] constexpr bool isOpen() const { return open_; }

        [[nodiscard]] constexpr Rom::Routines const& routines() const { return routines_; }

        /// Whether `address` is a sector of the flash: a multiple of sectorBytes from base on, inside the 16 MiB window.
        [[nodiscard]] static constexpr bool isSector(std::uint32_t address) {
            return address >= base && address - base < FlashMap::windowBytes
                && (address - base) % sectorBytes == 0;
        }

        /// The chip reset, the routines found, the flash part ready, the clock raised as far as it may be and the
        /// flash connected and readable (the top of this header). Again after a failure: it starts from the reset
        /// every time. A failure behind a raised clock - the raise itself, or anything open() asks of the chip behind
        /// it (the read mode routine, the flush) - is tried once more, at once, with the clocks as found.
        Result<void> open() {
            auto done = openOnce();
            if(!done && raiseSuspect(done.error())) {
                lower();
                done = openOnce();
            }
            if(!done) { cpu_.memory().paceLists(0); }
            return done;
        }

        /// Whether `e` behind a raised clock is laid at the raise's door: what a target does that does not do what
        /// it should (a routine or a wait past its bound, a sum that differs, an access the target faults or
        /// never ends: Error::busy - the memory access port gives no Error::wait, MemAp.hpp). Not the link's and the
        /// probe's own errors: the debug port is clocked by the link, not by clk_sys.
        [[nodiscard]] static constexpr bool targetFailure(Error e) {
            return e == Error::timeout || e == Error::flashMismatch || e == Error::busy
                || e == Error::accessFault;
        }

        /// Whether a sector is proven blank through the DMA's copy (the top of this header): not known before the first
        /// proof of an open(), false once the DMA did not do it.
        [[nodiscard]] constexpr bool copiesByDma() const { return dma_ == Dma::ready; }

    private:
        // A failure with `e` now is the raise's to answer for: a clock register was written since the last reset, and
        // there is time left to try below it.
        [[nodiscard]] bool raiseSuspect(Error e) { return raised_ && targetFailure(e) && !late(); }

        Result<void> openOnce() {
            open_     = false;
            partBusy_ = false;
            partId_.reset();
            // the reset ends whatever was in flight; the read mode, the control, the stages start again
            status2_.reset();
            control_.reset();
            hash_.reset();
            call_.reset();
            verify_.reset();
            stuckPc_.reset();
            hashUp_        = false;
            readable_      = false;
            firstStaged_   = false;
            mode_          = ReadMode::read03h;
            info_.readMode = mode_;
            auto& memory   = cpu_.memory();
            if(late()) { return std::unexpected{Error::timeout}; }
            auto found = Rom::find(memory);
            if(!found) { return std::unexpected{found.error()}; }
            routines_ = *found;
            touched_  = true;

            // a core that does not halt (locked up) is reset all the same
            if(late()) { return std::unexpected{Error::timeout}; }
            if(auto const r = cpu_.halt(); !r && r.error() != Error::timeout) { return r; }
            if(auto const r = prepare(); !r) {
                // core 1 back on; the next open() writes it again if this write is lost too
                (void)memory.write32(FlashRegisters::psmFrceOff, 0);
                return r;
            }
            if(auto const r = cpu_.resetBy(
                 [&memory]() -> Result<void> {
                     // the write that resets the chip may not be acknowledged: the wait behind it decides
                     (void)memory.write32(FlashRegisters::watchdogCtrl,
                                          FlashRegisters::ctrlOff | FlashRegisters::ctrlTrigger);
                     return {};
                 },
                 false,
                 within(vectorTime));
               !r)
            {
                return r;
            }
            // the reset was seen: the clocks are its, nothing is raised until clockUp() says so again
            raised_              = false;
            info_.rung           = ClockRung::asFound;
            info_.windowsChecked = false;
            memory.paceLists(bootPace);
            if(auto const r = awaitVector(); !r) { return r; }
            if(late()) { return std::unexpected{Error::timeout}; }
            if(auto const r = checkVectorState(); !r) { return r; }
            if(auto const r
               = cpu_.writeRegister(CoreRegister::control, FlashRegisters::stateMasked);
               !r)
            {
                return r;
            }
            if(auto const r = cpu_.writeRegister(CoreRegister::mspLimitSecure, 0); !r) { return r; }
            hooks_.settled();
            info_.sram1 = true;
            if(tuning_.powerDomains) {
                if(auto const r = powerDomains(); !r) { return r; }
            }

            std::array<std::uint32_t, 1> const stateFlags{Rom::stateResetCurrentCore
                                                          | Rom::stateResetGlobal};
            if(auto const r = run(routines_.stateReset, stateFlags, shortCallTime); !r) {
                return std::unexpected{r.error()};
            }
            dma_ = routines_.selectXipReadMode != 0 ? Dma::untried : Dma::off;
            for(std::uint32_t const routine :
                {routines_.connectInternalFlash, routines_.exitXip, routines_.resetAddressTrans})
            {
                if(auto const r = run(routine, {}, shortCallTime); !r) {
                    return std::unexpected{r.error()};
                }
            }
            if(tuning_.waitReady) {
                if(auto const r = awaitPart(); !r) { return r; }
            }
            if(auto const r = clockUp(); !r) { return r; }
            divisorLeast_ = 1;
            if(auto const r = readable(); !r) { return r; }
            if(auto const r = run(routines_.flushCache, {}, shortCallTime); !r) {
                return std::unexpected{r.error()};
            }
            open_     = true;
            readable_ = true;
            // the chip does what it should on the clocks this open() left it: a rung taken down before is cured
            uncured_ = false;
            return {};
        }

    public:
        /// What the DMA's copies came to since this writer was made (the top of this header).
        struct CopyStats {
            std::uint32_t copies{};   // whole
            std::uint32_t failed{};   // ended with an error flag or not whole
            std::uint32_t late{};     // not over within copyTime
            std::uint32_t
                 torn{};      // whole copies whose ending poll showed BUSY 0 beside a count left
            Time longest{};   // of a whole copy, from its trigger to the poll that saw it done
            /// The channel's READ_ADDR, WRITE_ADDR, TRANS_COUNT, CTRL_TRIG as the last poll of the last copy that
            /// failed or was late read them (zeros when it was not polled).
            std::array<std::uint32_t, 4> lastFallBack{};
        };

        [[nodiscard]] constexpr CopyStats const& copyStats() const { return copyStats_; }

        /// The flashing over: the chip reset through its watchdog (the top of this header, "How a flashing ends") - the
        /// clocks, the QMI, the XIP cache and both cores as a reset leaves them, whatever the flashing raised or a
        /// failure left in the middle (a routine that never returned, the QMI in direct mode). The watchdog's boot
        /// vector is disarmed first (SCRATCH4 0, read back): the reset must not end in the writer's stub. The reset is
        /// made once, with the core held at its reset vector (the vector catch), before the boot ROM's first
        /// instruction: there PSM WDSEL and POWMAN WDSEL are put back as found, and with `haltAtVector` false the core
        /// is let go - the image boots with nothing of the flashing left and nothing written into its start-up.
        ///
        /// A chip whose reset takes the debug state with it cannot be held: the halt the writer asked for before the
        /// trigger is gone from DHCSR (C_HALT "resets to zero on a Warm reset", C_DEBUGEN on a Cold reset; DDI0553B.y
        /// D1.2.39), which is the proof that the reset was made. The image boots then, whatever `haltAtVector` says,
        /// and is left alone: no second trigger (it would cut an image that runs, with the stages and FRCE_OFF the
        /// image set meanwhile: RP2350-E19), and the two selections are not written (the image's start-up may have
        /// set its own; they stay what the writer's reset needed until it does).
        ///
        /// A reset that cannot be made or is not seen (the link lost, the trigger without effect: the halt request
        /// still stands in DHCSR) leaves the core halted where it was and is close()'s error: owesReset() stays
        /// true, and the next open() or close() makes it. A writer that never got past the ROM's table (no open(),
        /// or one refused there) has changed nothing and leaves the target as it is. With
        /// FlashTuning::closeByChipReset false: closeAtStub().
        Result<void> close(bool haltAtVector) {
            cpu_.memory().paceLists(0);   // whoever has the core next has its own lists
            if(!tuning_.closeByChipReset) { return closeAtStub(); }
            open_ = false;
            if(!touched_) { return {}; }
            auto& memory = cpu_.memory();
            // a core that does not halt (inside a routine, locked up) is reset all the same; the request stands
            if(auto const r = cpu_.halt(); !r && r.error() != Error::timeout) { return r; }
            if(auto const r = disarmVector(); !r) { return r; }
            if(auto const r = prepareWatchdogReset(); !r) { return r; }
            // RP2350-E19: no FRCE_OFF bit but PROC1 at a watchdog boot; open() left it 0, a failed one maybe not
            if(auto const r = memory.write32(FlashRegisters::psmFrceOff, 0); !r) { return r; }
            auto const held = cpu_.resetBy(
              [&memory]() -> Result<void> {
                  // the write that resets the chip may not be acknowledged: the wait behind it decides
                  (void)memory.write32(FlashRegisters::watchdogCtrl,
                                       FlashRegisters::ctrlOff | FlashRegisters::ctrlTrigger);
                  return {};
              },
              true,
              within(catchTime));
            if(held) {
                // at the reset vector, on the reset's clocks: nothing of the image has run
                raised_             = false;
                touched_            = false;
                auto const restored = restoreSelections();
                // an extra: a word that cannot be written does not make the flashing a failed one
                if(underStub_) {
                    static_cast<void>(
                      memory.write32(FlashRam::stub,
                                     FlashRam::WordUnderStub::changed(*underStub_)));
                }
                auto const let = haltAtVector ? Result<void>{} : cpu_.go();
                return restored ? let : restored;
            }
            if(held.error() != Error::timeout) { return held; }
            auto const gone = haltRequestGone();
            if(!gone) { return std::unexpected{gone.error()}; }
            if(!*gone) { return std::unexpected{Error::timeout}; }
            // reset, and running: the image's from here on
            raised_  = false;
            touched_ = false;
            found_.reset();
            return {};
        }

        /// close() as it was before the chip reset ended a flashing (FlashTuning::closeByChipReset false): the flash
        /// read as an image again (the cache flushed, 03h reads), PSM WDSEL and POWMAN WDSEL as found, the core left
        /// halted at the stub; after a failure the state is made by open() again, and its error is this one's. The
        /// caller's reset of the core comes next - which puts no clock back: the writer raises none then.
        Result<void> closeAtStub() {
            Result<void> done{};
            if(!open_ && touched_) { done = open(); }
            open_ = false;
            if(auto const r = restoreSelections(); done && !r) { done = r; }
            if(done) { touched_ = false; }
            return done;
        }

        // ---- a flashing by units (Rp2350FlashPlan.hpp): primitives a caller steps. None of them waits for the flash
        // part: an erase, a program, a hash is started, and polled one look a call; the plan, the size proof, the read
        // ladder and a stage are bounded runs of hashes and short routines.

        /// A SHA-256 sum as the message's digest is written: H0's most significant byte first (FIPS 180-4 6.2.2).
        using Sha256Sum = std::array<std::uint8_t, 32>;
        using Mask      = FlashPlan::Mask;

        /// Where size() comes from: the part's row, the caller (stateSize), the alias pairs (planUnit), not known.
        enum class SizeFrom : std::uint8_t { row, stated, proven, unknown };

        struct FlashSize {
            std::uint32_t bytes{};
            SizeFrom      from{SizeFrom::unknown};
        };

        /// A hash polled: done, and its CRC-32 (startCrc) or its SHA-256 (startSha).
        struct HashState {
            bool          done{};
            std::uint32_t crc{};
            Sha256Sum     sum{};
        };

        /// A verify polled: done, and whether the sectors' SHA-256 is the expected one; `found` the target's sum.
        struct Verdict {
            bool      done{};
            bool      equal{};
            Sha256Sum found{};
        };

        struct Counts {
            std::uint32_t hashes{};         // CRCs and SHA-256 messages started on the target
            std::uint32_t proofs{};         // foreign sectors proven blank
            std::uint32_t rereads{};        // sums that differed, hashed again in 03h
            std::uint32_t stageRetries{};   // stages written a second time
        };

        [[nodiscard]] constexpr Counts const& counts() const { return counts_; }

        /// The part's row (partRow of the id open() read); nullopt: a part without one.
        [[nodiscard]] constexpr std::optional<PartRow> row() const {
            return partId_ ? partRow(*partId_) : std::optional<PartRow>{};
        }

        /// The part's size: its row's, else the stated one, else the one the alias pairs proved, else 0 (unknown).
        [[nodiscard]] constexpr FlashSize size() const {
            if(auto const r = row()) { return FlashSize{r->bytes, SizeFrom::row}; }
            if(stated_) { return FlashSize{*stated_, SizeFrom::stated}; }
            if(proven_ != 0) { return FlashSize{proven_, SizeFrom::proven}; }
            return FlashSize{};
        }

        /// The size of a part without a row as the caller knows it: a power of two from a unit up to the window.
        /// Error::badArgument: another value, or a part with a row (its row's size holds).
        Result<void> stateSize(std::uint32_t bytes) {
            if(row() || !std::has_single_bit(bytes) || bytes < FlashPlan::unitBytes
               || bytes > FlashMap::windowBytes)
            {
                return std::unexpected{Error::badArgument};
            }
            stated_ = bytes;
            return {};
        }

        /// 20h sectors one erase call takes at most: FlashPlan::eraseRunMost with a row, one without.
        [[nodiscard]] constexpr unsigned eraseRunMost() const {
            return row() ? FlashPlan::eraseRunMost : 1U;
        }

        /// Sectors one program call takes at most: a unit with a row, unknownProgramRun without.
        [[nodiscard]] constexpr unsigned programRunMost() const {
            return row() ? FlashPlan::unitSectors : unknownProgramRun;
        }

        /// How long `call` may take before it counts as one that does not return: its commands' maximum times (the
        /// row's tSE, tBE1, tBE2) and a quarter more; unknownCallTime for a part without a row.
        [[nodiscard]] constexpr Bound callBoundOf(FlashPlan::EraseCall const& call) const {
            auto const r = row();
            if(!r) { return unknownCallTime; }
            FlashPlan::Nanoseconds const each
              = call.command == FlashPlan::blockErase ? r->times.block.maximum
              : call.command == FlashPlan::halfErase  ? r->times.half.maximum
                                                      : r->times.sector.maximum;
            std::uint32_t const commands
              = std::max<std::uint32_t>(call.bytes / std::max<std::uint32_t>(call.blockBytes, 1U),
                                        1U);
            return marginOn(commands * each);
        }

        /// The same for a program call of `sectors` sectors: per page tPP at most and its command and data at the
        /// slowest SCK a routine runs (pageOverhead), and a quarter more.
        [[nodiscard]] constexpr Bound callBoundOf(FlashPlan::ProgramCall const& call) const {
            auto const r = row();
            if(!r) { return unknownCallTime; }
            return marginOn(call.sectors * FlashPlan::pagesPerSector
                            * (r->times.page.maximum + pageOverhead));
        }

        /// Stages: units of 64 KiB in the target's RAM a program call reads from (FlashRam::stage), the fourth only
        /// with SRAM1 powered.
        [[nodiscard]] constexpr unsigned slots() const {
            return info_.sram1 ? FlashRam::stagesMost : FlashRam::stagesSram0;
        }

        // -- hashes (DMA channel 0; the target's own reads of the flash or its RAM)

        /// A CRC-32 (zlib's) of `bytes` (a multiple of 4, a unit at most) at `address`, in the flash window or the
        /// target's SRAM, started on the DMA's sniffer; pollHash() for it. Error::badArgument: off those, a hash in
        /// flight, or the flash while a routine runs or before it was made readable again behind a write
        /// (startReadable: an XIP access during a routine bus-faults, RP2350 datasheet 5.4.8.10).
        Result<void> startCrc(std::uint32_t address,
                              std::uint32_t bytes) {
            if(bytes == 0 || bytes % 4U != 0 || bytes > FlashPlan::unitBytes) {
                return std::unexpected{Error::badArgument};
            }
            if(auto const r = hashable(address, bytes); !r) { return r; }
            auto& memory = cpu_.memory();
            if(auto const r
               = memory.write(FlashRegisters::sniffCtrl,
                              std::array<std::uint32_t, 2>{FlashRegisters::sniffCrc32,
                                                           FlashRegisters::sniffSeedCrc});
               !r)
            {
                return r;
            }
            hash_ = Hash{.sha     = false,
                         .address = address,
                         .end     = address + bytes,
                         .until   = clock_.now() + hashTime};
            ++counts_.hashes;
            return trigger(address, FlashRam::sink, bytes / 4U, FlashRegisters::DmaCtrl::crcWords);
        }

        /// The SHA-256 of the sectors of `mask` of the 64 KiB at `address` (in address order, one message), by the
        /// accelerator fed by the DMA (RP2350 datasheet 12.13): each run of sectors one DMA sequence, then the padding
        /// block from the target's RAM; pollHash() for it. Error::badArgument as startCrc().
        Result<void> startSha(std::uint32_t address,
                              Mask          mask) {
            if(mask == 0 || address % FlashPlan::sectorBytes != 0) {
                return std::unexpected{Error::badArgument};
            }
            std::uint32_t const span
              = (FlashPlan::unitSectors - static_cast<unsigned>(std::countl_zero(mask)))
              * FlashPlan::sectorBytes;
            if(auto const r = hashable(address, span); !r) { return r; }
            auto& memory = cpu_.memory();
            if(auto const r
               = memory.write(FlashRam::padding,
                              FlashPlan::shaPadding(std::uint64_t{FlashPlan::count(mask)}
                                                    * FlashPlan::sectorBytes));
               !r)
            {
                return r;
            }
            if(auto const r = memory.write32(FlashRegisters::shaCsr, FlashRegisters::Sha::begin);
               !r)
            {
                return r;
            }
            hash_ = Hash{.sha     = true,
                         .address = address,
                         .mask    = mask,
                         .until   = clock_.now() + hashTime};
            ++counts_.hashes;
            return nextRun();
        }

        /// One look at the hash in flight. Done only with the DMA's read address at the end of the last sequence, the
        /// channel not busy and nothing left to count (and, for a SHA-256, SUM_VLD). Error::accessFault: a bus error
        /// (AHB_ERROR); Error::protocol: the accelerator's ERR_WDATA_NOT_RDY; Error::timeout: not done in hashTime;
        /// each ends the hash with the DMA and the accelerator reset. Error::badArgument: no hash in flight.
        Result<HashState> pollHash() {
            if(!hash_) { return std::unexpected{Error::badArgument}; }
            auto&                        memory = cpu_.memory();
            std::array<std::uint32_t, 4> now{};
            if(auto const r = memory.read(FlashRegisters::dmaChannel0, now); !r) {
                return abortHash(r.error());
            }
            if((now[3] & FlashRegisters::DmaCtrl::ahbError) != 0) {
                return abortHash(Error::accessFault);
            }
            // READ_ADDR and TRANS_COUNT are read before CTRL_TRIG: a sequence that ended between them shows as not
            // done, and the next look sees it
            bool const ended = (now[3] & FlashRegisters::DmaCtrl::busy) == 0 && now[2] == 0
                            && now[0] == hash_->end;
            if(ended && !hash_->sha) {
                auto const crc = memory.read32(FlashRegisters::sniffData);
                if(!crc) { return abortHash(crc.error()); }
                hash_.reset();
                return HashState{.done = true, .crc = *crc};
            }
            if(ended && !hash_->padded) {
                if(auto const r = nextRun(); !r) { return abortHash(r.error()); }
                return HashState{};
            }
            if(ended) {
                auto const csr = memory.read32(FlashRegisters::shaCsr);
                if(!csr) { return abortHash(csr.error()); }
                if((*csr & FlashRegisters::Sha::errNotReady) != 0) {
                    return abortHash(Error::protocol);
                }
                if((*csr & FlashRegisters::Sha::sumValid) != 0) {
                    std::array<std::uint32_t, 8> words{};
                    if(auto const r = memory.read(FlashRegisters::shaSum0, words); !r) {
                        return abortHash(r.error());
                    }
                    HashState done{.done = true};
                    for(std::size_t i = 0; i < words.size(); ++i) {
                        for(std::size_t b = 0; b < 4; ++b) {
                            done.sum[(4U * i) + b]
                              = static_cast<std::uint8_t>(words[i] >> (24U - (8U * b)));
                        }
                    }
                    hash_.reset();
                    return done;
                }
            }
            if(!(clock_.now() < hash_->until) || late()) { return abortHash(Error::timeout); }
            return HashState{};
        }

        [[nodiscard]] constexpr bool hashInFlight() const { return hash_.has_value(); }

        /// startCrc() polled to its end.
        Result<std::uint32_t> crc(std::uint32_t address,
                                  std::uint32_t bytes) {
            if(auto const r = startCrc(address, bytes); !r) { return std::unexpected{r.error()}; }
            auto const done = awaitHash();
            if(!done) { return std::unexpected{done.error()}; }
            return done->crc;
        }

        /// startSha() polled to its end.
        Result<Sha256Sum> sha(std::uint32_t address,
                              Mask          mask) {
            if(auto const r = startSha(address, mask); !r) { return std::unexpected{r.error()}; }
            auto const done = awaitHash();
            if(!done) { return std::unexpected{done.error()}; }
            return done->sum;
        }

        // -- the read ladder

        /// The flash read in the fastest mode that reads one of `candidates` (sector addresses) as 03h does: EBh where
        /// the part's QE is 1 (fixed by its row, or status register 2 as open() read it), then BBh, then 0Bh, each at
        /// the smallest divisor whose windows hold with the row's FR (selectMode), the cache flushed, the control
        /// sector's CRC compared with its CRC in 03h; none: 03h again. The control is the first candidate whose CRC is
        /// not that of a sector of one byte (a read path that returns a constant proves nothing). Nothing happens
        /// for a part without a row, a ROM without the routine, a flashing that fell back to 03h or climbed already,
        /// or without a control.
        Result<void> climbLadder(std::span<std::uint32_t const> candidates) {
            if(!idle() || !readable_) { return std::unexpected{Error::badArgument}; }
            auto const r = row();
            if(!r || info_.readFellBack || mode_ != ReadMode::read03h
               || routines_.selectXipReadMode == 0 || !tuning_.divisorFromWindows)
            {
                return {};
            }
            bool hashedNow = false;   // the control's CRC is of this moment, in this mode
            for(std::uint32_t const at : candidates) {
                if(control_) { break; }
                if(at % FlashPlan::sectorBytes != 0 || !isSector(at)) { continue; }
                auto const c = crc(at, FlashPlan::sectorBytes);
                if(!c) { return std::unexpected{c.error()}; }
                if(auto const found = asControl(at, *c); !found) {
                    return std::unexpected{found.error()};
                }
                hashedNow = control_.has_value();
            }
            if(!control_) { return {}; }
            Control const control   = *control_;
            auto const    reference = hashedNow ? Result<std::uint32_t>{control.crc}
                                                : crc(control.address, FlashPlan::sectorBytes);
            if(!reference) { return std::unexpected{reference.error()}; }
            bool const quad
              = r->qeFixed || (status2_ && (*status2_ & FlashRegisters::partQuadEnable) != 0);
            for(ReadMode const mode : {ReadMode::quadEBh, ReadMode::dualBBh, ReadMode::fast0Bh})
            {
                if(mode == ReadMode::quadEBh && !quad) { continue; }
                auto const held = selectMode(mode);
                if(!held) { return std::unexpected{held.error()}; }
                if(!*held) { continue; }
                if(auto const f = run(routines_.flushCache, {}, shortCallTime); !f) {
                    return std::unexpected{f.error()};
                }
                auto const c = crc(control.address, FlashPlan::sectorBytes);
                if(!c) { return std::unexpected{c.error()}; }
                if(*c == *reference) {
                    mode_          = mode;
                    info_.readMode = mode;
                    control_       = Control{control.address, *c};
                    return {};
                }
            }
            if(auto const back = selectMode(ReadMode::read03h); !back) {
                return std::unexpected{back.error()};
            }
            if(auto const f = run(routines_.flushCache, {}, shortCallTime); !f) {
                return std::unexpected{f.error()};
            }
            control_ = Control{control.address, *reference};
            return {};
        }

        // -- the plan

        /// The plan of the unit at `address` (a 64 KiB block of the flash) for the image's sectors `present` whose
        /// CRC-32s are `crcs` (one a present sector, in address order): the foreign sectors (not present) whose CRC is
        /// a blank sector's are the candidates; the present sectors hashed, the two halves in turn (0, 8, 1, 9, ...),
        /// those a larger erase covers whatever they hold skipped (FlashPlan::settled, the candidates taken as owned);
        /// then only the candidates under a larger erase that decision takes are proven blank byte for byte between
        /// two reads of a control sector (proveBlank) - one that is not proven puts the decision back on the sectors
        /// proven, every present sector hashed; then FlashPlan::decided. `rewrite`: present sectors taken as differing
        /// whatever their CRCs say, not hashed - a unit whose SHA-256 differed although every CRC matched (a CRC-32
        /// collision; the caller's plan of a unit again). A part without a row: sectors only, no foreign sector read.
        /// The unit becomes the image's (startProgramFirst waits for it). Error::badArgument: off a unit, no present
        /// sector, `crcs` not one a present sector, a unit past the part's size (size(); a part without a size proves
        /// one here by the alias pairs, FlashPlan::aliasDistance), the writer not open, a routine or a hash in flight,
        /// the flash not readable.
        Result<FlashPlan::UnitPlan> planUnit(std::uint32_t                  address,
                                             Mask                           present,
                                             std::span<std::uint32_t const> crcs,
                                             Mask                           rewrite = 0) {
            if(!idle() || !readable_ || address < base
               || (address - base) % FlashPlan::unitBytes != 0 || present == 0
               || crcs.size() != FlashPlan::count(present))
            {
                return std::unexpected{Error::badArgument};
            }
            std::uint32_t const offset = address - base;
            auto const          fits   = fitsPart(offset + FlashPlan::unitBytes - 1U, true);
            if(!fits) { return std::unexpected{fits.error()}; }
            if(!*fits) { return std::unexpected{Error::badArgument}; }
            std::array<std::uint32_t, FlashPlan::unitSectors> host{};
            for(unsigned s = 0, i = 0; s < FlashPlan::unitSectors; ++s) {
                if((present & (1U << s)) != 0) { host[s] = crcs[i++]; }
            }
            std::size_t const unit = offset / FlashPlan::unitBytes;
            inImage_.set(unit);
            presentOf_[unit] = present;

            auto const             r           = row();
            bool const             sectorsOnly = !r;
            FlashPlan::Costs const costs
              = FlashPlan::costsOf(r ? r->times : FlashPlan::PartTimes{}, FlashPlan::stageTime);
            // the sectors to write again whatever they hold count as hashed and differing
            Mask const          again = static_cast<Mask>(rewrite & present);
            FlashPlan::UnitPlan plan{.offset = offset, .present = present, .differ = again};
            Mask                hashed = again;
            std::array<std::uint32_t, FlashPlan::unitSectors> got{};
            auto const                                        sectorAt
              = [address](unsigned s) { return address + (s * FlashPlan::sectorBytes); };
            auto const hashPresent = [&](unsigned s) -> Result<std::uint32_t> {
                auto const c = crc(sectorAt(s), FlashPlan::sectorBytes);
                if(!c) { return c; }
                hashed |= static_cast<Mask>(1U << s);
                got[s] = *c;
                if(*c != host[s]) { plan.differ |= static_cast<Mask>(1U << s); }
                return c;
            };
            // the present sectors not hashed yet, the halves in turn - a block erase needs differing sectors of both
            // (FlashPlan::decided), and the early out takes them where they are not settled already
            auto const hashRest = [&]() -> Result<void> {
                for(unsigned i = 0; i < FlashPlan::unitSectors; ++i) {
                    unsigned const s   = (i / 2U) + ((i % 2U) * FlashPlan::halfSectors);
                    Mask const     bit = static_cast<Mask>(1U << s);
                    if((present & bit) == 0 || (hashed & bit) != 0) { continue; }
                    if((FlashPlan::settled(plan, hashed, costs, sectorsOnly) & bit) != 0) {
                        continue;
                    }
                    if(auto const c = hashPresent(s); !c) { return std::unexpected{c.error()}; }
                }
                return {};
            };

            // foreign sectors that may be blank
            Mask candidates = 0;
            for(unsigned s = 0; !sectorsOnly && s < FlashPlan::unitSectors; ++s) {
                if((present & (1U << s)) != 0) { continue; }
                auto const c = crc(sectorAt(s), FlashPlan::sectorBytes);
                if(!c) { return std::unexpected{c.error()}; }
                if(*c == blankCrc) { candidates |= static_cast<Mask>(1U << s); }
            }
            // the decision with every candidate taken as owned: fewer owned sectors never make a larger erase
            // permitted, so only the candidates under the larger erases it takes need a proof
            plan.owned = static_cast<Mask>(present | candidates);
            if(auto const rest = hashRest(); !rest) { return std::unexpected{rest.error()}; }
            FlashPlan::UnitPlan const hoped = FlashPlan::decided(plan, costs, sectorsOnly);
            Mask const needed = static_cast<Mask>(candidates & FlashPlan::largerErasedBy(hoped));
            plan.owned        = present;
            if(needed != 0) {
                for(unsigned s = 0; !control_ && s < FlashPlan::unitSectors; ++s) {
                    Mask const bit = static_cast<Mask>(1U << s);
                    if((present & bit) == 0 || (again & bit) != 0) { continue; }
                    if((hashed & bit) == 0) {
                        if(auto const c = hashPresent(s); !c) { return std::unexpected{c.error()}; }
                    }
                    if(auto const found = asControl(sectorAt(s), got[s]); !found) {
                        return std::unexpected{found.error()};
                    }
                }
                auto const proven = proveBlank(address, needed);
                if(!proven) { return std::unexpected{proven.error()}; }
                plan.owned |= *proven;
                if(*proven != needed) {
                    // a candidate that is not blank: the sectors the hoped erase let go unhashed are hashed now
                    if(auto const rest = hashRest(); !rest) {
                        return std::unexpected{rest.error()};
                    }
                }
            }
            return FlashPlan::decided(plan, costs, sectorsOnly);
        }

        // -- stages

        /// Sector `sector` of stage `slot` written with `data` and its CRC-32 there compared with `crc` (the host's):
        /// true when equal - at the second write at the latest; false: it differs twice (a corrupt stage, not to be
        /// programmed). Error::badArgument: no such slot or sector, the writer not open, a hash in flight, or the
        /// slot read by the program call in flight.
        Result<bool> stage(unsigned      slot,
                           unsigned      sector,
                           SectorData    data,
                           std::uint32_t crc) {
            if(!open_ || hash_ || slot >= slots() || sector >= FlashPlan::unitSectors
               || (call_ && call_->kind == CallKind::program && call_->slot == slot))
            {
                return std::unexpected{Error::badArgument};
            }
            return staged(FlashRam::stage(slot) + (sector * FlashPlan::sectorBytes), data, crc);
        }

        /// The image's first sector staged on its own (FlashRam::buffer) for startProgramFirst(); as stage(). Its
        /// words that read as a block's start marker are noted (blockMarker): the commit programs them last.
        Result<bool> stageFirst(SectorData    data,
                                std::uint32_t crc) {
            if(!open_ || hash_ || (call_ && call_->kind == CallKind::programFirst)) {
                return std::unexpected{Error::badArgument};
            }
            firstStaged_   = false;
            auto const got = staged(FlashRam::buffer, data, crc);
            if(got) { firstStaged_ = *got; }
            firstMarkers_.reset();
            for(std::size_t w = 0; firstStaged_ && w < firstMarkers_.size(); ++w) {
                std::uint32_t word = 0;
                for(std::size_t b = 0; b < 4U; ++b) {
                    word |= std::to_integer<std::uint32_t>(data[(4U * w) + b]) << (8U * b);
                }
                if(word == blockMarker) { firstMarkers_.set(w); }
            }
            return got;
        }

        // -- routines, started and polled

        /// One erase call of a planned unit started (flash_range_erase). Error::badArgument: the writer not open, a
        /// routine or a hash in flight, `plan` not the image's unit as planUnit() registered it, `call` not allowed
        /// by it (FlashPlan::eraseAllowed), a run of 20h longer than eraseRunMost(), a unit past size().
        Result<void> startErase(FlashPlan::UnitPlan const&  plan,
                                FlashPlan::EraseCall const& call) {
            if(!writable(plan) || !FlashPlan::eraseAllowed(call, plan)
               || (call.command == FlashPlan::sectorErase
                   && call.bytes / FlashPlan::sectorBytes > eraseRunMost()))
            {
                return std::unexpected{Error::badArgument};
            }
            std::array<std::uint32_t, 4> const args{call.offset,
                                                    call.bytes,
                                                    call.blockBytes,
                                                    call.command};
            return startWrite(CallKind::erase,
                              routines_.rangeErase,
                              args,
                              callBoundOf(call),
                              call.offset,
                              call.bytes);
        }

        /// One program call of a run of wanted sectors started (flash_range_program), its data from the same sector
        /// indices of stage `slot`. Error::badArgument as startErase(), a sector not wanted, a run longer than
        /// programRunMost(), no such slot.
        Result<void> startProgram(FlashPlan::UnitPlan const&    plan,
                                  FlashPlan::ProgramCall const& call,
                                  unsigned                      slot) {
            if(!writable(plan) || slot >= slots() || call.sectors == 0
               || call.sectors > programRunMost() || call.offset < plan.offset
               || call.offset % FlashPlan::sectorBytes != 0)
            {
                return std::unexpected{Error::badArgument};
            }
            std::uint32_t const first = (call.offset - plan.offset) / FlashPlan::sectorBytes;
            if(first + call.sectors > FlashPlan::unitSectors) {
                return std::unexpected{Error::badArgument};
            }
            Mask const run = static_cast<Mask>(((1U << call.sectors) - 1U) << first);
            if((run & ~plan.wanted) != 0) { return std::unexpected{Error::badArgument}; }
            std::array<std::uint32_t, 3> const args{call.offset,
                                                    FlashRam::stage(slot)
                                                      + (first * FlashPlan::sectorBytes),
                                                    call.sectors * FlashPlan::sectorBytes};
            auto const r = startWrite(CallKind::program,
                                      routines_.rangeProgram,
                                      args,
                                      callBoundOf(call),
                                      call.offset,
                                      call.sectors * FlashPlan::sectorBytes);
            if(r && call_) { call_->slot = slot; }
            return r;
        }

        /// The image's first sector at `address` programmed from stageFirst()'s data - only when every unit of the
        /// image (planUnit) was verified equal since the last erase or program started, its present sectors all but
        /// this one: the commit. A first sector that is not there boots no image; so that a cut anywhere in its
        /// program (a reset, a loss of power, a halt past the bound) leaves none either, the commit is two calls of
        /// flash_range_program polled as one: the sector with every word that reads as a block's start marker
        /// (blockMarker) left FFh, then the pages that hold those words, FFh everywhere else - those above the lowest
        /// marker's page in one call, that page last on its own. The boot ROM finds an image only by a valid block
        /// that starts with that word in the first 4 kB (RP2350 datasheet 5.1.5.1, 5.1.5.2; blocks start
        /// word-aligned, 5.9.1): until the last call the lowest is missing, and behind it the sector is whole. A
        /// marker above another is data or a later block (a loop's first block has the lowest address, 5.1.5.2):
        /// an image whose block a marker word of data lies below is the one case where a cut in the middle leaves
        /// that block whole and a data word FFh. The second call programs FFh over programmed bytes, which leaves
        /// them (a cell is only programmed from 1 to 0, the marker's bytes are erased ones: W25Q32JV "Page Program
        /// (02h)" programs "previously erased (FFh) memory locations"; that FFh written over a programmed byte
        /// changes nothing is not said in so many words there - [assumed: ff-reprogram]). Error::badArgument:
        /// otherwise, nothing staged, `address` not a present sector of the image.
        Result<void> startProgramFirst(std::uint32_t address) {
            if(!open_ || !idle() || !firstStaged_ || !isSector(address)) {
                return std::unexpected{Error::badArgument};
            }
            std::uint32_t const offset = address - base;
            std::size_t const   unit   = offset / FlashPlan::unitBytes;
            Mask const          bit
              = static_cast<Mask>(1U << ((offset % FlashPlan::unitBytes) / FlashPlan::sectorBytes));
            if(!inImage_.test(unit) || (presentOf_[unit] & bit) == 0 || !withinSize(offset)) {
                return std::unexpected{Error::badArgument};
            }
            for(std::size_t u = 0; u < inImage_.size(); ++u) {
                if(!inImage_.test(u)) { continue; }
                Mask const required
                  = u == unit ? static_cast<Mask>(presentOf_[u] & ~bit) : presentOf_[u];
                if((verifiedOf_[u] & required) != required) {
                    return std::unexpected{Error::badArgument};
                }
            }
            for(std::size_t w = 0; w < firstMarkers_.size(); ++w) {
                if(!firstMarkers_.test(w)) { continue; }
                auto const r
                  = cpu_.memory().write32(FlashRam::buffer + static_cast<std::uint32_t>(4U * w),
                                          0xFFFF'FFFFU);
                if(!r) {
                    firstStaged_ = false;   // the stage is not the image's sector any more
                    return std::unexpected{r.error()};
                }
            }
            markersOwed_ = firstMarkers_;
            firstStaged_ = markersOwed_.none();   // the stage left as it was only without markers
            firstOffset_ = offset;
            std::array<std::uint32_t, 3> const args{offset,
                                                    FlashRam::buffer,
                                                    FlashPlan::sectorBytes};
            return startWrite(CallKind::programFirst,
                              routines_.rangeProgram,
                              args,
                              callBoundOf(FlashPlan::ProgramCall{offset, 1}),
                              offset,
                              FlashPlan::sectorBytes);
        }

        /// The flash readable again behind writes: the read mode (flash_select_xip_read_mode, the divisor that held
        /// last; selectMode() again where its windows do not hold), then the cache flushed - the flush last, nothing
        /// read through the window between them. Polled with pollCall() like a write.
        Result<void> startReadable() {
            if(!open_ || !idle()) { return std::unexpected{Error::badArgument}; }
            if(routines_.selectXipReadMode == 0 || !tuning_.divisorFromWindows
               || !info_.windowsChecked || divisorMode_ != mode_)
            {
                if(auto const r = readable(); !r) { return r; }
                return startRoutine(CallKind::flush, routines_.flushCache, {}, shortCallTime);
            }
            std::array<std::uint32_t, 2> const args{static_cast<std::uint32_t>(mode_),
                                                    info_.divisor};
            return startRoutine(CallKind::select, routines_.selectXipReadMode, args, shortCallTime);
        }

        /// One look at the routine in flight (one read of DHCSR while it runs): true once it returned (and, for
        /// startReadable(), the flush behind it too), false while it runs. Error::timeout: not back within its bound
        /// (callBoundOf), or halted elsewhere (a fault): the core is halted, its PC kept (stuckPc), the rung lowered
        /// where a raised clock is the suspect, and the writer is to be opened again. True with nothing in flight.
        Result<bool> pollCall() {
            if(!call_) { return true; }
            auto const s = cpu_.status();
            if(!s) { return callFailed(s.error()); }
            if(!s->halted) {
                if(clock_.now() < call_->until && !late()) { return false; }
                return callFailed(Error::timeout);
            }
            auto const pc = cpu_.readRegister(CoreRegister::pc);
            if(!pc) { return callFailed(pc.error()); }
            if(*pc != (frame.returnTo & ~1U)) { return callFailed(Error::timeout); }
            hooks_.returned();
            CallKind const kind = call_->kind;
            call_.reset();
            if(kind == CallKind::select) {
                auto const held = windowsHeld(mode_);
                if(!held) { return callFailed(held.error()); }
                if(!*held) {
                    if(auto const r = readable(); !r) { return callFailed(r.error()); }
                }
                if(auto const r
                   = startRoutine(CallKind::flush, routines_.flushCache, {}, shortCallTime);
                   !r)
                {
                    return callFailed(r.error());
                }
                return false;
            }
            if(kind == CallKind::flush) { readable_ = true; }
            if(kind == CallKind::programFirst && markersOwed_.any()) {
                if(auto const r = startMarkers(); !r) { return callFailed(r.error()); }
                return false;
            }
            return true;
        }

        [[nodiscard]] constexpr bool callInFlight() const { return call_.has_value(); }

        /// Where the core was when the last routine that did not return was halted.
        [[nodiscard]] constexpr std::optional<std::uint32_t> const& stuckPc() const {
            return stuckPc_;
        }

        /// The rest of the flashing on the clocks as found, as behind a routine that did not return on the raised
        /// clock: for a caller whose sums differed in every read mode while the clock was raised, or whose plan, stage
        /// or hash failed with a targetFailure() again. The writer is closed and opened again by the caller (open(): its
        /// chip reset puts the clocks back). False: not raised, nothing changed. Not while a routine or a hash runs.
        constexpr bool lowerClock() {
            if(info_.rung == ClockRung::asFound || call_ || hash_) { return false; }
            lower();
            readable_ = false;
            open_     = false;
            return true;
        }

        // -- verify

        /// The SHA-256 of the sectors `mask` of the unit at `address` started, to be compared with `expected` (the
        /// host's); pollVerify() for it. Error::badArgument: the flash not readable (a write behind the last
        /// startReadable()), a routine or a hash in flight.
        Result<void> startVerify(std::uint32_t    address,
                                 Mask             mask,
                                 Sha256Sum const& expected) {
            if(!idle() || !readable_ || address < base
               || (address - base) % FlashPlan::unitBytes != 0)
            {
                return std::unexpected{Error::badArgument};
            }
            if(auto const r = startSha(address, mask); !r) { return r; }
            verify_ = Verify{.address = address, .mask = mask, .expected = expected};
            return {};
        }

        /// One look at the verify in flight. A sum that differs read in a mode other than 03h or at a divisor below
        /// doubtClkdiv is hashed again first, in 03h at doubtClkdiv or more (the cache flushed), and that mode stays
        /// for the flashing (ClockInfo::readFellBack where it matches then) - unless the reread found the same sum as
        /// the read before it: the flash differs, the read path is not the suspect, and the mode and divisor go back
        /// to what they were. Equal: the unit's sectors `mask` count as verified until the next write starts. Errors:
        /// pollHash()'s.
        Result<Verdict> pollVerify() {
            if(!verify_) { return std::unexpected{Error::badArgument}; }
            Verify&    v = *verify_;
            auto const h = pollHash();
            if(!h) {
                verify_.reset();
                return std::unexpected{h.error()};
            }
            if(!h->done) { return Verdict{}; }
            if(h->sum == v.expected) {
                verifiedOf_[(v.address - base) / FlashPlan::unitBytes] |= v.mask;
                if(v.reread) { info_.readFellBack = true; }
                verify_.reset();
                return Verdict{.done = true, .equal = true, .found = h->sum};
            }
            if(!v.reread && (mode_ != ReadMode::read03h || info_.divisor < doubtClkdiv)) {
                v.reread       = true;
                v.first        = h->sum;
                v.mode         = mode_;
                v.divisorLeast = divisorLeast_;
                ++counts_.rereads;
                mode_              = ReadMode::read03h;
                info_.readMode     = mode_;
                divisorLeast_      = std::max(divisorLeast_, doubtClkdiv);
                Result<void> again = readable();
                if(again) {
                    auto const f = run(routines_.flushCache, {}, shortCallTime);
                    if(!f) { again = std::unexpected{f.error()}; }
                }
                if(again) { again = startSha(v.address, v.mask); }
                if(!again) {
                    verify_.reset();
                    return std::unexpected{again.error()};
                }
                return Verdict{};
            }
            if(v.reread && h->sum == v.first) {
                // both reads found the same sum: the read path is not the suspect, the flash differs (a program that
                // went wrong, a CRC-32 collision in the plan) - the mode and divisor it was read in stay the
                // flashing's (the next startReadable() selects them again)
                mode_          = v.mode;
                info_.readMode = mode_;
                divisorLeast_  = v.divisorLeast;
            }
            verify_.reset();
            return Verdict{.done = true, .equal = false, .found = h->sum};
        }

    private:
        // ---- a flashing by units: the parts of the primitives above

        /// One hash's bound: a unit's 64 KiB read in 03h at flash_enter_cmd_xip()'s divisor 12 from the slowest boot
        /// clock (18.4 MHz, 8.3.1) is 64 Ki x 97 clk_sys cycles (8 SCK periods a byte at clk_sys / 12 and the DMA's
        /// own 0.65) = 0.35 s; the SHA-256 adds 121 cycles a block (12.13.2).
        static constexpr Bound hashTime{1000};
        /// A part without a row: one call's bound, whatever its kind - one 20h, or a program of unknownProgramRun
        /// sectors (its times are not known; a W25Q's tSE at most is 400 ms, a sector's program 170 ms).
        static constexpr Bound    unknownCallTime{5000};
        static constexpr unsigned unknownProgramRun = 4;
        /// A page's command, address and 256 bytes: 2080 SCK periods at clk_sys / 12 of the slowest boot clock (4.6
        /// MHz, 8.1.2.2).
        static constexpr FlashPlan::Nanoseconds pageOverhead = std::chrono::microseconds{5426};

        /// XIP_NOCACHE_NOALLOC_BASE (Table 10): the flash read past the cache, nothing allocated in it - the proofs'
        /// reads go through the read path now, not to lines an earlier read left (secure accesses to it are allowed as
        /// XIP CTRL resets, NO_UNCACHED_SEC 0, 4.4.1).
        static constexpr std::uint32_t uncachedBase = 0x1400'0000;

        /// PICOBIN_BLOCK_MARKER_START, the word a block begins with (RP2350 datasheet 5.1.5.1, 5.9.1).
        static constexpr std::uint32_t blockMarker = 0xFFFF'DED3U;
        static constexpr std::size_t   pageWords   = FlashPlan::pageBytes / 4U;

        [[nodiscard]] static constexpr std::uint32_t uncached(std::uint32_t address) {
            return address - base + uncachedBase;
        }

        /// The target's SRAM (2.2: SRAM_BASE 0x20000000, ten banks to 0x20081fff).
        static constexpr std::uint32_t sramBase = 0x2000'0000;
        static constexpr std::uint32_t sramEnd  = 0x2008'2000;

        // A bound from a part's maximum times: a quarter more, whole milliseconds up.
        [[nodiscard]] static constexpr Bound marginOn(FlashPlan::Nanoseconds t) {
            return std::chrono::ceil<Bound>((t * 5U) / 4U);
        }

        // zlib's CRC-32 of a sector that holds `fill` in every byte.
        [[nodiscard]] static constexpr std::uint32_t fillCrc(std::uint8_t fill) {
            std::uint32_t c = 0xFFFF'FFFFU;
            for(std::uint32_t i = 0; i < FlashPlan::sectorBytes; ++i) {
                c ^= fill;
                for(unsigned b = 0; b < 8; ++b) {
                    c = (c >> 1U) ^ (0xEDB8'8320U & (0U - (c & 1U)));
                }
            }
            return ~c;
        }

        static constexpr std::uint32_t blankCrc = fillCrc(0xFF);

        enum class CallKind : std::uint8_t { erase, program, programFirst, select, flush };

        struct Call {
            CallKind kind{};
            Time     until{};
            unsigned slot{};   // a program's stage
        };

        struct Hash {
            bool          sha{};
            std::uint32_t address{};
            Mask          mask{};
            unsigned      next{};     // the sector the next run starts at or behind
            bool          padded{};   // the padding block's sequence started
            std::uint32_t end{};      // the read address the sequence under way ends at
            Time          until{};
        };

        struct Verify {
            std::uint32_t address{};
            Mask          mask{};
            Sha256Sum     expected{};
            bool          reread{};
            // what the read before the reread found, in the mode it was read in, with that mode's least divisor
            Sha256Sum     first{};
            ReadMode      mode{};
            std::uint32_t divisorLeast{};
        };

        // A sector that reads as no constant does: the read path returns what the flash holds there.
        struct Control {
            std::uint32_t address{};
            std::uint32_t crc{};
        };

        static constexpr std::size_t unitsMost = FlashMap::windowBytes / FlashPlan::unitBytes;

        [[nodiscard]] constexpr bool idle() const { return open_ && !call_ && !hash_; }

        // The DMA and the SHA-256 accelerator out of reset (RESETS bits 2 and 17, Table 567), once an open().
        Result<void> hashUp() {
            if(hashUp_) { return {}; }
            std::uint32_t const both = FlashRegisters::resetsDma | FlashRegisters::resetsSha256;
            if(auto const r = cpu_.memory().write32(FlashRegisters::resetsClear, both); !r) {
                return r;
            }
            if(auto const r = awaitBits(FlashRegisters::resetsDone, both, both); !r) { return r; }
            hashUp_ = true;
            return {};
        }

        // A hash over [address, address + bytes) may start now.
        Result<void> hashable(std::uint32_t address,
                              std::uint32_t bytes) {
            if(!open_ || hash_) { return std::unexpected{Error::badArgument}; }
            std::uint32_t const window = address >= uncachedBase ? uncachedBase : base;
            bool const          flash  = address >= base && address - window < FlashMap::windowBytes
                                      && FlashMap::windowBytes - (address - window) >= bytes;
            bool const ram = address >= sramBase && address < sramEnd && sramEnd - address >= bytes;
            if(!flash && !ram) { return std::unexpected{Error::badArgument}; }
            if(flash && (call_ || !readable_)) { return std::unexpected{Error::badArgument}; }
            return hashUp();
        }

        Result<void> trigger(std::uint32_t read,
                             std::uint32_t write,
                             std::uint32_t words,
                             std::uint32_t ctrl) {
            std::array<std::uint32_t, 4> const channel{read, write, words, ctrl};
            return cpu_.memory().write(FlashRegisters::dmaChannel0, channel);
        }

        // The SHA-256's next DMA sequence: the next run of the mask's sectors, else the padding block.
        Result<void> nextRun() {
            if(!hash_) { return std::unexpected{Error::badArgument}; }
            Hash&    h = *hash_;
            unsigned s = h.next;
            while(s < FlashPlan::unitSectors && (h.mask & (1U << s)) == 0) { ++s; }
            if(s >= FlashPlan::unitSectors) {
                h.padded = true;
                h.end    = FlashRam::padding + 64U;
                return trigger(FlashRam::padding,
                               FlashRegisters::shaWdata,
                               16U,
                               FlashRegisters::DmaCtrl::shaWords);
            }
            unsigned n = 0;
            while(s + n < FlashPlan::unitSectors && (h.mask & (1U << (s + n))) != 0) { ++n; }
            h.next = s + n;
            h.end  = h.address + ((s + n) * FlashPlan::sectorBytes);
            return trigger(h.address + (s * FlashPlan::sectorBytes),
                           FlashRegisters::shaWdata,
                           n * (FlashPlan::sectorBytes / 4U),
                           FlashRegisters::DmaCtrl::shaWords);
        }

        // The hash in flight given up: the DMA and the accelerator put through their reset (a channel that is stuck,
        // an error flag, a message half fed), out of it again for the next.
        std::unexpected<Error> abortHash(Error e) {
            hash_.reset();
            hashUp_                  = false;
            std::uint32_t const both = FlashRegisters::resetsDma | FlashRegisters::resetsSha256;
            // a reset or a release that fails leaves hashUp_ false: the next hash makes both again
            auto const reset = cpu_.memory().write32(FlashRegisters::resetsSet, both);
            if(!reset || !hashUp()) { hashUp_ = false; }
            return std::unexpected{e};
        }

        Result<HashState> awaitHash() {
            for(;;) {
                auto const h = pollHash();
                if(!h || h->done) { return h; }
            }
        }

        // `address` with `crc` (in the current read mode) becomes the control when the sector does not read as one
        // byte everywhere: its CRC is not that of its first byte repeated.
        Result<void> asControl(std::uint32_t address,
                               std::uint32_t crc) {
            auto const first = cpu_.memory().read32(uncached(address));
            if(!first) { return std::unexpected{first.error()}; }
            if(crc != fillCrc(static_cast<std::uint8_t>(*first))) {
                control_ = Control{address, crc};
            }
            return {};
        }

        // The `candidates` of the unit at `unitAddress` (foreign sectors whose CRC is a blank one's) proven blank: the
        // control read before them and behind them with its CRC unchanged - the read path returned the flash's bytes
        // around the proofs -, and every byte of each candidate FFh (the DMA's copy, read over the debug port; the
        // window where the DMA does not copy); all of it through the uncached window. No control, or a control that
        // changed: none proven.
        Result<Mask> proveBlank(std::uint32_t unitAddress,
                                Mask          candidates) {
            if(!control_) { return Mask{0}; }
            Control const control = *control_;
            auto const    before  = crc(uncached(control.address), FlashPlan::sectorBytes);
            if(!before) { return std::unexpected{before.error()}; }
            if(*before != control.crc) {
                control_.reset();
                return Mask{0};
            }
            Mask proven = 0;
            for(unsigned s = 0; s < FlashPlan::unitSectors; ++s) {
                if((candidates & (1U << s)) == 0) { continue; }
                std::uint32_t const at    = unitAddress + (s * FlashPlan::sectorBytes);
                auto const          blank = blankHere(uncached(at));
                if(!blank) { return std::unexpected{blank.error()}; }
                if(*blank) { proven |= static_cast<Mask>(1U << s); }
            }
            auto const behind = crc(uncached(control.address), FlashPlan::sectorBytes);
            if(!behind) { return std::unexpected{behind.error()}; }
            if(*behind != control.crc) {
                control_.reset();
                return Mask{0};
            }
            counts_.proofs += FlashPlan::count(proven);
            return proven;
        }

        // Every byte of the sector at `address` FFh.
        Result<bool> blankHere(std::uint32_t address) {
            auto const byDma = copied(address);
            if(!byDma) { return std::unexpected{byDma.error()}; }
            std::uint32_t const from = *byDma ? FlashRam::copy : address;
            for(std::size_t at = 0; at < sectorBytes; at += 4U * chunkWords) {
                if(auto const r = cpu_.memory().read(from + static_cast<std::uint32_t>(at), chunk_);
                   !r)
                {
                    return std::unexpected{r.error()};
                }
                if(!std::ranges::all_of(chunk_, [](std::uint32_t w) { return w == 0xFFFF'FFFFU; }))
                {
                    return false;
                }
            }
            return true;
        }

        // Whether a byte at `lastOffset` lies inside the part: below size(); with no size, below the window unless
        // FlashPlan::boundUnknownPart.
        [[nodiscard]] constexpr bool withinSize(std::uint32_t lastOffset) const {
            if(lastOffset >= FlashMap::windowBytes) { return false; }
            auto const s = size();
            if(s.from == SizeFrom::unknown) { return !FlashPlan::boundUnknownPart; }
            return lastOffset < s.bytes;
        }

        // withinSize(), and where no size says so a proof (`prove`): FlashPlan::sizeProofPairs sector pairs
        // aliasDistance apart, one pair whose CRCs differ proves a part larger than the distance - a part of that size
        // or less reads both of every pair alike, its address wrapping.
        Result<bool> fitsPart(std::uint32_t lastOffset,
                              bool          prove) {
            if(withinSize(lastOffset)) { return true; }
            auto const s = size();
            if(!prove || lastOffset >= FlashMap::windowBytes
               || (s.from != SizeFrom::unknown && s.from != SizeFrom::proven))
            {
                return false;
            }
            std::uint32_t const distance = FlashPlan::aliasDistance(lastOffset);
            for(unsigned i = 0; i < FlashPlan::sizeProofPairs; ++i) {
                std::uint32_t const at = base + FlashPlan::pairAt(distance, i);
                auto const          a  = crc(at, FlashPlan::sectorBytes);
                if(!a) { return std::unexpected{a.error()}; }
                auto const b = crc(at + distance, FlashPlan::sectorBytes);
                if(!b) { return std::unexpected{b.error()}; }
                if(*a != *b) {
                    proven_ = std::max(proven_, 2U * distance);
                    return withinSize(lastOffset);
                }
            }
            return false;
        }

        // `data` into the target's RAM at `address` and its CRC there compared with `expected`, written twice at most.
        Result<bool> staged(std::uint32_t address,
                            SectorData    data,
                            std::uint32_t expected) {
            for(unsigned attempt = 0; attempt < 2; ++attempt) {
                if(attempt != 0) { ++counts_.stageRetries; }
                if(auto const r = cpu_.memory().writeBytes(address, data); !r) {
                    return std::unexpected{r.error()};
                }
                auto const c = crc(address, FlashPlan::sectorBytes);
                if(!c) { return std::unexpected{c.error()}; }
                if(*c == expected) { return true; }
            }
            return false;
        }

        // `plan` is a unit planUnit() registered, inside the part, and nothing is in flight.
        [[nodiscard]] bool writable(FlashPlan::UnitPlan const& plan) const {
            if(!idle() || plan.offset % FlashPlan::unitBytes != 0
               || plan.offset >= FlashMap::windowBytes)
            {
                return false;
            }
            std::size_t const unit = plan.offset / FlashPlan::unitBytes;
            return inImage_.test(unit) && presentOf_[unit] == plan.present
                && withinSize(plan.offset + FlashPlan::unitBytes - 1U);
        }

        // A write starts: nothing is verified any more, the flash not readable until startReadable(), a control it
        // covers forgotten.
        Result<void> startWrite(CallKind                       kind,
                                std::uint32_t                  routine,
                                std::span<std::uint32_t const> args,
                                Bound                          bound,
                                std::uint32_t                  offset,
                                std::uint32_t                  bytes) {
            readable_ = false;
            verifiedOf_.fill(0);
            if(control_ && control_->address - base >= offset
               && control_->address - base - offset < bytes)
            {
                control_.reset();
            }
            return startRoutine(kind, routine, args, bound);
        }

        Result<void> startRoutine(CallKind                       kind,
                                  std::uint32_t                  routine,
                                  std::span<std::uint32_t const> args,
                                  Bound                          bound) {
            if(late()) { return std::unexpected{Error::timeout}; }
            if(auto const r = startCall(cpu_, frame, routine, args); !r) {
                open_ = false;
                return r;
            }
            call_ = Call{.kind = kind, .until = clock_.now() + bound};
            return {};
        }

        // The commit's next call (startProgramFirst): the pages of the first sector that hold block markers still
        // owed, FFh but for those words, from FlashRam::copy - those above the lowest one's page first, that page
        // last on its own.
        Result<void> startMarkers() {
            std::size_t lowest = markersOwed_.size();
            std::size_t hi     = 0;
            for(std::size_t w = 0; w < markersOwed_.size(); ++w) {
                if(!markersOwed_.test(w)) { continue; }
                lowest = std::min(lowest, w / pageWords);
                hi     = std::max(hi, w / pageWords);
            }
            std::size_t const                    lo = hi > lowest ? lowest + 1U : lowest;
            std::array<std::uint32_t, pageWords> page{};
            for(std::size_t p = lo; p <= hi; ++p) {
                for(std::size_t i = 0; i < pageWords; ++i) {
                    page[i] = markersOwed_.test((p * pageWords) + i) ? blockMarker : 0xFFFF'FFFFU;
                    markersOwed_.reset((p * pageWords) + i);
                }
                auto const at
                  = FlashRam::copy + static_cast<std::uint32_t>(p * FlashPlan::pageBytes);
                if(auto const r = cpu_.memory().write(at, std::span<std::uint32_t const>{page}); !r)
                {
                    return std::unexpected{r.error()};
                }
            }
            auto const from = static_cast<std::uint32_t>(lo * FlashPlan::pageBytes);
            std::array<std::uint32_t, 3> const args{
              firstOffset_ + from,
              FlashRam::copy + from,
              static_cast<std::uint32_t>((hi - lo + 1U) * FlashPlan::pageBytes)};
            return startRoutine(CallKind::programFirst,
                                routines_.rangeProgram,
                                args,
                                callBoundOf(FlashPlan::ProgramCall{firstOffset_, 1}));
        }

        // The routine in flight did not return: the core halted where it is, the rung lowered where the raise is the
        // suspect, the writer to be opened again (its reset ends whatever the routine left).
        Result<bool> callFailed(Error e) {
            call_.reset();
            readable_ = false;
            if(cpu_.halt()) {
                if(auto const pc = cpu_.readRegister(CoreRegister::pc)) { stuckPc_ = *pc; }
            }
            if(raiseSuspect(e)) { lower(); }
            open_ = false;
            return std::unexpected{e};
        }

        // Whether the windows hold in `mode` as the last flash_select_xip_read_mode left them, DIRECT_CSR.RXDELAY
        // written where direct mode needs it (directCsrFor) and read back. The delay lasts until the next routine that
        // writes the whole register: flash_select_xip_read_mode and flash_exit_xip, not the erase, the program or the
        // cache's flush.
        Result<bool> windowsHeld(ReadMode mode) {
            auto&      memory = cpu_.memory();
            auto const timing = memory.read32(FlashRegisters::qmiM0Timing);
            if(!timing) { return std::unexpected{timing.error()}; }
            auto const direct = memory.read32(FlashRegisters::qmiDirectCsr);
            if(!direct) { return std::unexpected{direct.error()}; }
            auto const  r        = row();
            Hertz const readMost = mode == ReadMode::read03h || !r ? readSckMost : r->fastReadMost;
            Picoseconds const trip   = roundTripOf(r);
            auto const        wanted = directCsrFor(*timing, *direct, info_.bound, trip, readMost);
            if(!wanted) { return false; }
            if(*wanted == *direct) { return true; }
            if(auto const w = memory.write32(FlashRegisters::qmiDirectCsr, *wanted); !w) {
                return std::unexpected{w.error()};
            }
            auto const back = memory.read32(FlashRegisters::qmiDirectCsr);
            if(!back) { return std::unexpected{back.error()}; }
            return windowsHold(*timing, *back, info_.bound, trip, readMost);
        }

        static constexpr CallFrame     frame{FlashRam::returnTo, FlashRam::stackTop};
        static constexpr std::uint32_t stubWords = FlashRam::WordUnderStub::stub;

        /// The registers open() changes for the reset and close() puts back.
        struct Found {
            std::uint32_t psmWdsel{};
            std::uint32_t powmanWdsel{};
        };

        // The rest of this flashing runs with the clocks as found; whether that cures it shows in the next open().
        void lower() {
            ceiling_ = ClockRung::asFound;
            uncured_ = true;
            if(info_.lowered != 0xFF) { ++info_.lowered; }
        }

        // Whether the halt close() asked for before its trigger is gone from DHCSR: only a reset takes it (C_HALT
        // "resets to zero on a Warm reset"; with C_DEBUGEN 0, which a Cold reset leaves, C_HALT reads UNKNOWN and
        // C_DEBUGEN itself says it: DDI0553B.y D1.2.39). False: the core is as close() left it - no reset was made.
        Result<bool> haltRequestGone() {
            cpu_.memory().forget();
            auto const s = cpu_.status();
            if(!s) { return std::unexpected{s.error()}; }
            if((s->dhcsr & Scs::Dhcsr::cDebugEn) == 0) { return true; }
            // a core that is halted has it set ("the PE sets C_HALT to 1 when a debug event pends an entry to Debug
            // state", D1.2.39): C_HALT 0 is a core that runs behind a reset
            return (s->dhcsr & Scs::Dhcsr::cHalt) == 0;
        }

        // PSM WDSEL and POWMAN WDSEL as open() found them.
        Result<void> restoreSelections() {
            if(!found_) { return {}; }
            auto&      memory = cpu_.memory();
            auto const psm    = memory.write32(FlashRegisters::psmWdsel, found_->psmWdsel);
            auto const powman
              = memory.write32(FlashRegisters::powmanWdsel,
                               FlashRegisters::powmanPassword | found_->powmanWdsel);
            if(psm && powman) { found_.reset(); }
            return psm ? powman : psm;
        }

        // The watchdog's boot vector disarmed: SCRATCH4 0, read back - a reset from here on boots the image.
        Result<void> disarmVector() {
            auto& memory = cpu_.memory();
            if(auto const r = memory.write32(FlashRegisters::scratch4, 0); !r) { return r; }
            auto const back = memory.read32(FlashRegisters::scratch4);
            if(!back) { return std::unexpected{back.error()}; }
            if(*back != 0) { return std::unexpected{Error::protocol}; }
            return {};
        }

        // POWMAN STATE.CURRENT (Table 524): the stub, the stack and the sector's buffers lie in SRAM0. The debug
        // port's CSYSPWRUPREQ "powers all domains" (6.2.3.3), but a firmware can have masked it (DBG_PWRCFG.IGNORE,
        // the same section), and open()'s reset leaves POWMAN alone (its WDSEL 0).
        Result<void> powerDomains() {
            auto const state = cpu_.memory().read32(FlashRegisters::powmanState);
            if(!state) { return std::unexpected{state.error()}; }
            if((*state & FlashRegisters::powmanSram0Down) != 0) {
                return std::unexpected{Error::unsupported};
            }
            info_.sram1 = (*state & FlashRegisters::powmanSram1Down) == 0;
            return {};
        }

        // ---- the flash part through the QMI's direct mode (12.14.5), driven from the debugger with the core halted
        // in the stub: the chip select by ASSERT_CS0N, a byte out by DIRECT_TX and what comes back by DIRECT_RX.

        Result<void> directWrite(std::uint32_t csr) {
            return cpu_.memory().write32(FlashRegisters::qmiDirectCsr, csr);
        }

        // One instruction byte and one byte read behind it, in a chip select of its own.
        Result<std::uint8_t> partRead(std::uint32_t csr,
                                      std::uint8_t  instruction) {
            namespace Direct = FlashRegisters::Direct;
            auto& memory     = cpu_.memory();
            if(auto const r = directWrite(csr | Direct::assertCs0); !r) {
                return std::unexpected{r.error()};
            }
            if(auto const r
               = memory.write32(FlashRegisters::qmiDirectTx, instruction | Direct::noPush);
               !r)
            {
                return std::unexpected{r.error()};
            }
            if(auto const r = memory.write32(FlashRegisters::qmiDirectTx, 0); !r) {
                return std::unexpected{r.error()};
            }
            if(auto const r
               = awaitBits(FlashRegisters::qmiDirectCsr, Direct::busy | Direct::rxEmpty, 0);
               !r)
            {
                return std::unexpected{r.error()};
            }
            auto const got = memory.read32(FlashRegisters::qmiDirectRx);
            if(!got) { return std::unexpected{got.error()}; }
            if(auto const r = directWrite(csr); !r) { return std::unexpected{r.error()}; }
            return static_cast<std::uint8_t>(*got);
        }

        // One instruction without data, in a chip select of its own.
        Result<void> partCommand(std::uint32_t csr,
                                 std::uint8_t  instruction) {
            namespace Direct = FlashRegisters::Direct;
            if(auto const r = directWrite(csr | Direct::assertCs0); !r) { return r; }
            if(auto const r
               = cpu_.memory().write32(FlashRegisters::qmiDirectTx, instruction | Direct::noPush);
               !r)
            {
                return r;
            }
            if(auto const r = awaitBits(FlashRegisters::qmiDirectCsr, Direct::busy, 0); !r) {
                return r;
            }
            return directWrite(csr);
        }

        // The part's JEDEC id (9Fh, "Read JEDEC ID": manufacturer, memory type, capacity), each byte waited for.
        Result<PartId> partIdentity(std::uint32_t csr) {
            namespace Direct = FlashRegisters::Direct;
            auto& memory     = cpu_.memory();
            if(auto const r = directWrite(csr | Direct::assertCs0); !r) {
                return std::unexpected{r.error()};
            }
            if(auto const r = memory.write32(FlashRegisters::qmiDirectTx,
                                             FlashRegisters::partReadId | Direct::noPush);
               !r)
            {
                return std::unexpected{r.error()};
            }
            PartId id{};
            for(auto& byte : id) {
                if(auto const r = memory.write32(FlashRegisters::qmiDirectTx, 0); !r) {
                    return std::unexpected{r.error()};
                }
                if(auto const r
                   = awaitBits(FlashRegisters::qmiDirectCsr, Direct::busy | Direct::rxEmpty, 0);
                   !r)
                {
                    return std::unexpected{r.error()};
                }
                auto const got = memory.read32(FlashRegisters::qmiDirectRx);
                if(!got) { return std::unexpected{got.error()}; }
                byte = static_cast<std::uint8_t>(*got);
            }
            if(auto const r = directWrite(csr); !r) { return std::unexpected{r.error()}; }
            return id;
        }

        // The part ready, readyTime at most: status register 1 (05h, the instruction the ROM's own routines poll
        // with) read until BUSY is 0; then, once, its id (9Fh - a BUSY part does not answer it). Only a part with a
        // row (partRow) is asked more: status register 2 (35h), and an erase or program found suspended there (SUS)
        // is resumed (7Ah) and waited for like one under way. What 35h and 7Ah mean to a part without a row is not
        // known - on some an instruction byte of that value changes the part's interface mode -, so it gets neither.
        // No status register is written.
        Result<bool> partReady(std::uint32_t csr) {
            bool resumed = false;
            auto going   = within(readyTime);
            do {
                auto const status1 = partRead(csr, FlashRegisters::partReadStatus1);
                if(!status1) { return std::unexpected{status1.error()}; }
                if((*status1 & FlashRegisters::partBusy) != 0) { continue; }
                if(!partId_) {
                    auto const id = partIdentity(csr);
                    if(!id) { return std::unexpected{id.error()}; }
                    partId_ = *id;
                }
                if(!partRow(*partId_)) { return true; }
                auto const status2 = partRead(csr, FlashRegisters::partReadStatus2);
                if(!status2) { return std::unexpected{status2.error()}; }
                status2_ = *status2;
                if((*status2 & FlashRegisters::partSuspended) == 0) { return true; }
                if(!resumed) {
                    if(auto const r = partCommand(csr, FlashRegisters::partResume); !r) {
                        return std::unexpected{r.error()};
                    }
                    resumed = true;
                }
            } while(going());
            return false;
        }

        // The flash part ready before anything else is asked of it (the top of this header, "The flash part"):
        // DIRECT_CSR as found again afterwards, on every path.
        Result<void> awaitPart() {
            namespace Direct  = FlashRegisters::Direct;
            auto&      memory = cpu_.memory();
            auto const found  = memory.read32(FlashRegisters::qmiDirectCsr);
            if(!found) { return std::unexpected{found.error()}; }
            // direct mode on, SCK at clk_sys / 12 (the routines' own boot divisor), RXDELAY 0
            std::uint32_t const csr = Direct::enable | (Rom::slowClkdiv << Direct::clkdivShift);
            Result<bool>        ready{false};
            if(auto const r = directWrite(csr); !r) {
                ready = std::unexpected{r.error()};
            } else if(auto const idle = awaitBits(FlashRegisters::qmiDirectCsr, Direct::busy, 0);
                      !idle)
            {
                ready = std::unexpected{idle.error()};
            } else {
                ready = partReady(csr);
            }
            auto const back = directWrite(*found & ~(Direct::enable | Direct::assertCs0));
            if(!ready) { return std::unexpected{ready.error()}; }
            if(!back) { return back; }
            if(!*ready) {
                partBusy_ = true;
                return std::unexpected{Error::timeout};
            }
            return {};
        }

        // ---- the target's clock (the top of this header, "The target's clock")

        struct Measure {
            Hertz low{};    // clk_sys is not below this
            Hertz high{};   // and not above this
        };

        // One read of the cycle counter between two looks at the caller's clock, and what two of them come to. A
        // failure is a member of both, not a Result around them: gcc 16 warns (-Wmaybe-uninitialized, wrongly) at a
        // `std::unexpected{x.error()}` of a Result<std::optional<...>> it has inlined into measure().
        struct Sample {
            Time                 before{};
            std::uint32_t        count{};
            Time                 after{};
            std::optional<Error> failed{};
        };

        struct Samples {
            std::optional<Measure> clock{};
            std::optional<Error>   failed{};
        };

        Sample sample() {
            Sample s{};
            s.before = clock_.now();
            // one burst: the shorter the read, the shorter the window that holds it against the clock
            std::array<std::byte, 4> word{};
            if(cpu_.memory().batchRead(FlashRegisters::dwtCyccnt, word) == word.size()) {
                s.after = clock_.now();
                s.count = std::bit_cast<std::uint32_t>(word);
                return s;
            }
            s.before         = clock_.now();
            auto const count = cpu_.memory().read32(FlashRegisters::dwtCyccnt);
            s.after          = clock_.now();
            if(count) {
                s.count = *count;
            } else {
                s.failed = count.error();
            }
            return s;
        }

        [[nodiscard]] static constexpr Nanoseconds between(Time from,
                                                           Time to) {
            return std::chrono::duration_cast<Nanoseconds>(to - from);
        }

        // The two reads of the cycle counter, a window apart: nullopt when no window could be closed (a read that
        // took too long for its window makes the window grow, until measureTime is over) or the counter did not count.
        Samples twoSamples() {
            auto         going = within(measureTime);
            Sample const first = sample();
            if(first.failed) { return Samples{.failed = first.failed}; }
            Nanoseconds const firstBracket = between(first.before, first.after);
            Nanoseconds window = std::max(measureBrackets * firstBracket,
                                          std::chrono::duration_cast<Nanoseconds>(measureWindow));
            while(going()) {
                Sample const s = sample();
                if(s.failed) { return Samples{.failed = s.failed}; }
                // the least and the most time the two reads can be apart
                Nanoseconds const gap = between(first.after, s.before);
                if(gap < window) { continue; }
                Nanoseconds const bracket = std::max(firstBracket, between(s.before, s.after));
                if(gap < measureBrackets * bracket) {
                    window = measureBrackets * bracket;
                    continue;
                }
                std::uint64_t const cycles = s.count - first.count;   // modulo 2^32, as the counter
                WideHertz const     high   = rateAbove(cycles, gap);
                if(cycles == 0 || high > WideHertz{mostHertz}) { break; }
                return Samples{
                  .clock = Measure{.low = narrow(rateBelow(cycles, between(first.before, s.after))),
                                   .high = narrow(high)}
                };
            }
            return {};
        }

        // clk_sys measured: the core let run in the stub's branch to itself, DWT_CYCCNT (DEMCR.TRCENA,
        // DWT_CTRL.CYCCNTENA; both put back) read twice with the caller's clock looked at before and after each read,
        // the core halted again.
        Result<std::optional<Measure>> measure() {
            auto& memory = cpu_.memory();
            if(late()) { return std::unexpected{Error::timeout}; }
            if(auto const r = cpu_.writeRegister(CoreRegister::pc, FlashRam::vectorEntry); !r) {
                return std::unexpected{r.error()};
            }
            auto const demcr = memory.read32(Scs::demcr);
            if(!demcr) { return std::unexpected{demcr.error()}; }
            auto const dwt = memory.read32(Scs::dwtCtrl);
            if(!dwt) { return std::unexpected{dwt.error()}; }
            if(auto const r = memory.write32(Scs::demcr, *demcr | Scs::demcrTrcEna); !r) {
                return std::unexpected{r.error()};
            }
            if(auto const r = memory.write32(Scs::dwtCtrl, *dwt | Scs::dwtCtrlCycCntEna); !r) {
                return std::unexpected{r.error()};
            }
            if(auto const r = cpu_.go(); !r) { return std::unexpected{r.error()}; }
            Samples const measured = twoSamples();
            auto const    halted   = cpu_.halt();
            auto const    dwtBack  = memory.write32(Scs::dwtCtrl, *dwt);
            auto const    back     = memory.write32(Scs::demcr, *demcr);
            if(measured.failed) { return std::unexpected{*measured.failed}; }
            if(!halted) { return std::unexpected{halted.error()}; }
            if(!dwtBack) { return std::unexpected{dwtBack.error()}; }
            if(!back) { return std::unexpected{back.error()}; }
            return measured.clock;
        }

    public:
        /// The clock registers a raise looks at, as read.
        struct ClockRegisters {
            std::uint32_t sysCtrl{};
            std::uint32_t sysDiv{};
            std::uint32_t refCtrl{};
            std::uint32_t refDiv{};
            std::uint32_t roscDiv{};
            std::uint32_t roscPhase{};
            std::uint32_t roscFreqA{};
        };

        /// What a raise writes: clk_sys moved onto the oscillator itself, clk_ref's divider, the oscillator's.
        struct Raise {
            bool          toAux{};
            std::uint32_t refInt{};
            std::uint32_t roscDiv{};
            /// clk_sys behind it is the measured one times `times` over `over`.
            std::uint32_t times{};
            std::uint32_t over{};
            bool          operator==(Raise const&) const = default;
        };

        // ---- frequencies and times in numbers: the only places a unit is taken off or put on

        /// The count of `f` in hertz.
        [[nodiscard]] static constexpr std::uint64_t inHertz(WideHertz f) {
            return f.numerical_value_in(mp_units::si::hertz);
        }

        [[nodiscard]] static constexpr WideHertz wideHertz(std::uint64_t count) {
            return count * mp_units::si::hertz;
        }

        /// The largest frequency a Hertz holds.
        static constexpr Hertz mostHertz = Units::hertz(0xFFFF'FFFFU);

        /// `f` as a Hertz, mostHertz where it does not fit.
        [[nodiscard]] static constexpr Hertz narrow(WideHertz f) {
            return Units::hertz(static_cast<std::uint32_t>(
              std::min<std::uint64_t>(inHertz(f), inHertz(WideHertz{mostHertz}))));
        }

        /// `f` times `times` over `over`, rounded up / down.
        [[nodiscard]] static constexpr WideHertz scaledUp(WideHertz     f,
                                                          std::uint64_t times,
                                                          std::uint64_t over) {
            return wideHertz(((inHertz(f) * times) + over - 1U) / over);
        }

        [[nodiscard]] static constexpr WideHertz scaledDown(WideHertz     f,
                                                            std::uint64_t times,
                                                            std::uint64_t over) {
            return wideHertz((inHertz(f) * times) / over);
        }

        /// `f` and `more` of it on top, rounded up.
        [[nodiscard]] static constexpr WideHertz moreBy(WideHertz f,
                                                        Percent   more) {
            return scaledUp(f, 100U + more.numerical_value_in(mp_units::percent), 100U);
        }

        /// The frequency of `cycles` cycles in `time`: rounded down, and the next one above.
        [[nodiscard]] static constexpr WideHertz rateBelow(std::uint64_t cycles,
                                                           Nanoseconds   time) {
            return wideHertz((cycles * inSecond<Nanoseconds>()) / time.count());
        }

        [[nodiscard]] static constexpr WideHertz rateAbove(std::uint64_t cycles,
                                                           Nanoseconds   time) {
            return wideHertz(inHertz(rateBelow(cycles, time)) + 1U);
        }

        /// How many of `Duration` a second has.
        template<typename Duration>
        [[nodiscard]] static constexpr std::uint64_t inSecond() {
            return static_cast<std::uint64_t>(
              std::chrono::duration_cast<Duration>(std::chrono::seconds{1}).count());
        }

        /// `clock` with the margins a limit is computed with: the drift, and the randomisation where FREQA has it.
        [[nodiscard]] static constexpr WideHertz withMargins(WideHertz clock,
                                                             bool      random) {
            WideHertz const drifted = moreBy(clock, drift);
            return random ? moreBy(drifted, randomisation) : drifted;
        }

        /// The raise for a chip found with `found` and clk_sys at `high` at most; nullopt: none - an arrangement
        /// this does not know (a divided clk_sys, a clk_ref or an auxiliary source that is not the ring oscillator, a
        /// divider written without its password), or nothing to gain. The oscillator's divider becomes the smallest
        /// with which clk_sys, with its margins, stays at or below clkSysMost - 1 only while PHASE.SHIFT is 0 ("must
        /// be set to 0 before setting div=1", Table 644); clk_ref's divider grows by the same factor, rounded up, so
        /// that clk_ref is never faster than it was found.
        [[nodiscard]] static constexpr std::optional<Raise> planRaise(ClockRegisters const& found,
                                                                      Hertz                 high) {
            namespace R = FlashRegisters;
            if(found.sysDiv != R::clkDivOne || (found.refCtrl & R::clkSrcMask) != 0) { return {}; }
            bool const fromRef = (found.sysCtrl & R::clkSysSrcAux) == 0;
            if(!fromRef && (found.sysCtrl & R::clkSysAuxMask) != R::clkSysAuxRosc) { return {}; }
            std::uint32_t const div = found.roscDiv & 0xFFU;
            std::uint32_t const ref = (found.refDiv >> 16U) & 0xFFU;
            if((found.roscDiv & 0xFF00U) != R::roscDivPass || div == 0 || ref == 0) { return {}; }
            bool const      random = (found.roscFreqA & R::roscRandom) != 0;
            WideHertz const out
              = scaledUp(WideHertz{high}, fromRef ? ref : 1U, 1U);   // the divider's output
            for(std::uint32_t d = (found.roscPhase & R::roscPhaseShift) != 0 ? 2U : 1U; d <= div;
                ++d)
            {
                WideHertz const     raised = scaledUp(out, div, d);
                std::uint32_t const refInt = ((ref * div) + d - 1U) / d;
                if(withMargins(raised, random) > WideHertz{clkSysMost} || refInt > 0xFFU) {
                    continue;
                }
                if(d == div && (!fromRef || ref == 1U)) { return {}; }   // as it is
                return Raise{.toAux   = fromRef,
                             .refInt  = refInt,
                             .roscDiv = d,
                             .times   = (fromRef ? ref : 1U) * div,
                             .over    = d};
            }
            return {};
        }

        /// Whether a read mode's two sample windows hold with clk_sys at `bound` and a bit's round trip of
        /// `roundTrip` (the pads and the part's tCLQV), from M0_TIMING and DIRECT_CSR as read back (Tables 1406,
        /// 1403): for both, the sample (CLKDIV + RXDELAY) / 2 clk_sys periods behind the launch (12.14.3.1) leaves
        /// the round trip windowShare of its time, and it is not behind the next launch (RXDELAY <= CLKDIV: "the
        /// round-trip delay ... provides the SDx input hold time", 12.14.3.3); the read's SCK is at or below
        /// `readMost` (fR for 03h, the row's FR for the others).
        /// Direct mode's SCK needs no rule of its own: the fastest the two rules above leave it (RXDELAY = CLKDIV,
        /// one clk_sys period a window) is below FR's lowest, 104 MHz at 2.7 - 3.0 V (the static_assert below).
        [[nodiscard]] static constexpr bool windowsHold(std::uint32_t m0Timing,
                                                        std::uint32_t directCsr,
                                                        Hertz         bound,
                                                        Picoseconds   roundTrip,
                                                        Hertz         readMost) {
            namespace Direct       = FlashRegisters::Direct;
            constexpr auto divisor = [](std::uint32_t field) { return field == 0 ? 256U : field; };
            std::uint32_t const xipDiv   = divisor(m0Timing & 0xFFU);
            std::uint32_t const xipDelay = (m0Timing >> 8U) & 7U;
            std::uint32_t const dirDiv
              = divisor((directCsr >> Direct::clkdivShift) & Direct::clkdivMask);
            std::uint32_t const dirDelay = directCsr >> Direct::rxdelayShift;
            // (CLKDIV + RXDELAY) half periods of `bound` >= windowShare of the round trip: both sides times the
            // clock's cycles in a second and 2 x 100, so that nothing is rounded
            std::uint64_t const cycles = inHertz(WideHertz{bound});
            constexpr auto      setup  = [](std::uint32_t div,
                                            std::uint32_t delay,
                                            std::uint64_t cyclesInSecond,
                                            Picoseconds   trip) {
                return std::uint64_t{div + delay} * 100U * Picoseconds{std::chrono::seconds{1}}
                    >= cyclesInSecond * 2U * windowShare.numerical_value_in(mp_units::percent)
                         * trip;
            };
            return setup(xipDiv, xipDelay, cycles, roundTrip)
                && setup(dirDiv, dirDelay, cycles, roundTrip) && xipDelay <= xipDiv
                && dirDelay <= dirDiv
                && WideHertz{bound} <= scaledUp(WideHertz{readMost}, xipDiv, 1U);
        }

        /// The DIRECT_CSR a read mode is used with, from the two registers as the boot ROM's routine left them: that
        /// one where the windows hold with it, else the one with the least RXDELAY with which they do (above), its
        /// other fields as they are; nullopt: none. The routine gives the XIP window a delay of 2 and direct mode
        /// none, so without this direct mode alone would ask for a larger divisor.
        [[nodiscard]] static constexpr std::optional<std::uint32_t>
        directCsrFor(std::uint32_t m0Timing,
                     std::uint32_t directCsr,
                     Hertz         bound,
                     Picoseconds   roundTrip,
                     Hertz         readMost) {
            namespace Direct = FlashRegisters::Direct;
            if(windowsHold(m0Timing, directCsr, bound, roundTrip, readMost)) { return directCsr; }
            std::uint32_t const others = directCsr & ((1U << Direct::rxdelayShift) - 1U);
            for(std::uint32_t delay = 0; delay <= Direct::rxdelayMost; ++delay) {
                std::uint32_t const with = others | (delay << Direct::rxdelayShift);
                if(windowsHold(m0Timing, with, bound, roundTrip, readMost)) { return with; }
            }
            return {};
        }

        /// A bit's round trip with a part of `row`, or with one that has none.
        [[nodiscard]] static constexpr Picoseconds roundTripOf(std::optional<PartRow> const& row) {
            return padsRoundTrip + (row ? row->clockToOutput : unknownClockToOutput);
        }

    private:
        Result<ClockRegisters> readClocks() {
            namespace R           = FlashRegisters;
            auto&          memory = cpu_.memory();
            ClockRegisters c{};
            for(auto const& [address, into] :
                {
                  std::pair{R::clkSysCtrl,   &c.sysCtrl},
                  std::pair{ R::clkSysDiv,    &c.sysDiv},
                  std::pair{R::clkRefCtrl,   &c.refCtrl},
                  std::pair{ R::clkRefDiv,    &c.refDiv},
                  std::pair{   R::roscDiv,   &c.roscDiv},
                  std::pair{ R::roscPhase, &c.roscPhase},
                  std::pair{ R::roscFreqA, &c.roscFreqA}
            })
            {
                auto const v = memory.read32(address);
                if(!v) { return std::unexpected{v.error()}; }
                *into = *v;
            }
            return c;
        }

        // `value` written to `address` and read back: false when it reads otherwise under `mask`.
        Result<bool> writeChecked(std::uint32_t address,
                                  std::uint32_t value,
                                  std::uint32_t mask) {
            auto& memory = cpu_.memory();
            if(auto const r = memory.write32(address, value); !r) {
                return std::unexpected{r.error()};
            }
            auto const back = memory.read32(address);
            if(!back) { return std::unexpected{back.error()}; }
            return (*back & mask) == (value & mask);
        }

        // The raise written, each register read back, in the order that keeps every clock inside its limit: clk_sys
        // onto the oscillator itself first (the auxiliary source chosen while the glitchless mux is still on clk_ref,
        // 8.1.3.2; then the mux, CLK_SYS_SELECTED waited for), clk_ref's divider next - clk_ref is slower than found
        // from here until the last write -, the oscillator's divider last ("the output clock will change frequency
        // without glitching", 8.3.7). False: a register did not take its value.
        Result<bool> applyRaise(Raise const&          raise,
                                ClockRegisters const& found) {
            namespace R = FlashRegisters;
            if(raise.toAux) {
                std::uint32_t const onRosc = (found.sysCtrl & ~R::clkSysAuxMask) | R::clkSysAuxRosc;
                if(onRosc != found.sysCtrl) {
                    auto const r
                      = writeChecked(R::clkSysCtrl, onRosc, R::clkSysAuxMask | R::clkSysSrcAux);
                    if(!r || !*r) { return r; }
                }
                auto const r = writeChecked(R::clkSysCtrl,
                                            onRosc | R::clkSysSrcAux,
                                            R::clkSysAuxMask | R::clkSysSrcAux);
                if(!r || !*r) { return r; }
                auto const selected = awaitBits(R::clkSysSelected, 0x3U, 0x2U);
                if(!selected) {
                    if(selected.error() == Error::timeout) { return false; }
                    return std::unexpected{selected.error()};
                }
            }
            if(auto const r = writeChecked(R::clkRefDiv, raise.refInt << 16U, 0x00FF'0000U);
               !r || !*r)
            {
                return r;
            }
            return writeChecked(R::roscDiv, R::roscDivPass + raise.roscDiv, 0xFFFFU);
        }

        // Step "the target's clock" of open(): measured, raised where it may be, measured again. A raise that does
        // not show in the second measure is this step's failure, and open() makes itself again below it (the reset
        // undoes the raise).
        Result<void> clockUp() {
            info_.rung           = ClockRung::asFound;
            info_.measured       = false;
            info_.found          = {};
            info_.foundLeast     = {};
            info_.bound          = unmeasuredClkSys;
            info_.divisor        = 0;
            info_.windowsChecked = false;
            auto const measured  = measure();
            if(!measured) { return std::unexpected{measured.error()}; }
            if(!*measured) { return {}; }
            auto const found = readClocks();
            if(!found) { return std::unexpected{found.error()}; }
            bool const random = (found->roscFreqA & FlashRegisters::roscRandom) != 0;
            info_.measured    = true;
            info_.found       = (*measured)->high;
            info_.foundLeast  = (*measured)->low;
            info_.bound       = narrow(withMargins(WideHertz{(*measured)->high}, random));
            if(!tuning_.raiseClock || !tuning_.closeByChipReset || ceiling_ == ClockRung::asFound)
            {
                return {};
            }
            auto const raise = planRaise(*found, (*measured)->high);
            if(!raise) { return {}; }
            raised_            = true;   // from the first clock write on, until a reset is seen
            auto const applied = applyRaise(*raise, *found);
            if(!applied) { return std::unexpected{applied.error()}; }
            if(*applied) { cpu_.memory().paceLists(0); }
            auto const again = *applied ? measure() : Result<std::optional<Measure>>{std::nullopt};
            if(!again) { return std::unexpected{again.error()}; }
            // behind the raise clk_sys is the measured one times the raise's factor, give or take the margins
            WideHertz const most
              = withMargins(scaledUp(WideHertz{(*measured)->high}, raise->times, raise->over),
                            random);
            WideHertz const least
              = scaledDown(WideHertz{(*measured)->low}, raise->times, raise->over);
            if(!*again || WideHertz{(*again)->high} > most
               || withMargins(WideHertz{(*again)->low}, random) < least)
            {
                return std::unexpected{Error::timeout};
            }
            info_.rung  = ClockRung::rosc;
            info_.bound = narrow(withMargins(WideHertz{(*again)->high}, random));
            ranRaised_  = true;
            return {};
        }

        // The deadline (endBy()) has passed.
        [[nodiscard]] bool late() { return deadline_ && !(clock_.now() < *deadline_); }

        // A wait's go-on predicate: true until `bound` from now is over by the caller's clock, and not past the
        // deadline.
        [[nodiscard]] auto within(Bound bound) {
            auto const until = clock_.now() + bound;
            return [this, until] {
                auto const now = clock_.now();
                return now < until && !(deadline_ && !(now < *deadline_));
            };
        }

        Result<std::uint32_t> run(std::uint32_t                  routine,
                                  std::span<std::uint32_t const> arguments,
                                  Bound                          bound) {
            if(late()) { return std::unexpected{Error::timeout}; }
            auto const result = call(cpu_, frame, routine, arguments, within(bound));
            if(result) { hooks_.returned(); }
            return result;
        }

        // The flash readable through the XIP window (the top of this header, "The speed of those reads") in the mode
        // the flashing reads in (03h until climbLadder() took another); a mode that holds at no divisor any more (a
        // lower rung) falls back to 03h.
        Result<void> readable() {
            auto const held = selectMode(mode_);
            if(!held) { return std::unexpected{held.error()}; }
            if(*held) { return {}; }
            mode_           = ReadMode::read03h;
            info_.readMode  = mode_;
            auto const slow = selectMode(mode_);
            if(!slow) { return std::unexpected{slow.error()}; }
            return {};
        }

        // `mode` where the ROM has flash_select_xip_read_mode, at the smallest divisor whose windows hold - M0_TIMING
        // and DIRECT_CSR read back behind every call, as what the routine writes there is not documented -, from the
        // one that held last in this mode or the least the read's clock allows (fR for 03h, the row's FR for the
        // others); true: it holds. 03h that holds at no divisor up to flash_enter_cmd_xip()'s 12, or a ROM without the
        // routine: flash_enter_cmd_xip() (true: readable, slowly). Another mode that holds nowhere: false, the QMI left
        // in it - the caller selects another.
        Result<bool> selectMode(ReadMode mode) {
            Hertz const bound  = info_.bound;
            bool const  serial = mode == ReadMode::read03h;
            // the part's row, where its id was read (awaitPart): its tCLQV; none - slowly
            auto const row = partId_ ? partRow(*partId_) : std::optional<PartRow>{};
            if(!serial && (!row || routines_.selectXipReadMode == 0 || !tuning_.divisorFromWindows))
            {
                return false;
            }
            if(routines_.selectXipReadMode != 0 && !tuning_.divisorFromWindows) {
                auto const r = run(routines_.selectXipReadMode,
                                   std::array<std::uint32_t, 2>{Rom::xipMode03h, Rom::fastClkdiv},
                                   shortCallTime);
                if(!r) { return std::unexpected{r.error()}; }
                info_.divisor = static_cast<std::uint8_t>(Rom::fastClkdiv);
                return true;
            }
            Hertz const   readMost = serial ? readSckMost : row->fastReadMost;
            std::uint32_t divisor  = std::max(
              {divisorFor(bound, readMost),
               row ? 1U : unknownClkdiv,
               row ? 1U : divisorFor(bound, unknownSckMost),
               divisorLeast_,
               info_.windowsChecked && divisorMode_ == mode ? std::uint32_t{info_.divisor} : 1U});
            for(; routines_.selectXipReadMode != 0 && divisor <= Rom::slowClkdiv; ++divisor) {
                auto const r
                  = run(routines_.selectXipReadMode,
                        std::array<std::uint32_t, 2>{static_cast<std::uint32_t>(mode), divisor},
                        shortCallTime);
                if(!r) { return std::unexpected{r.error()}; }
                auto const held = windowsHeld(mode);
                if(!held) { return std::unexpected{held.error()}; }
                if(*held) {
                    info_.divisor        = static_cast<std::uint8_t>(divisor);
                    info_.windowsChecked = true;
                    divisorMode_         = mode;
                    return true;
                }
            }
            if(!serial) { return false; }
            info_.windowsChecked = false;
            info_.divisor        = static_cast<std::uint8_t>(Rom::slowClkdiv);
            divisorMode_         = mode;
            auto const r         = run(routines_.enterCmdXip, {}, shortCallTime);
            if(!r) { return std::unexpected{r.error()}; }
            return true;
        }

        // The smallest divisor that brings a clock of `clock` to `most` or below (saturating: divisors are small).
        [[nodiscard]] static constexpr std::uint32_t divisorFor(Hertz clock,
                                                                Hertz most) {
            return static_cast<std::uint32_t>(
              std::min<std::uint64_t>((inHertz(WideHertz{clock}) + inHertz(WideHertz{most}) - 1U)
                                        / inHertz(WideHertz{most}),
                                      0xFFFF'FFFFULL));
        }

        // The watchdog boot vector at the stub's branch (5.2.4), SCRATCH4 last: a reset in between finds no vector.
        Result<void> armVector() {
            auto&               memory = cpu_.memory();
            std::uint32_t const entry  = FlashRam::vectorEntry | 1U;
            for(auto const& [address, value] :
                {
                  std::array{FlashRegisters::scratch7,                             entry},
                  std::array{FlashRegisters::scratch6,                FlashRam::stackTop},
                  std::array{FlashRegisters::scratch5, entry ^ FlashRegisters::vectorXor},
                  std::array{FlashRegisters::scratch4,       FlashRegisters::vectorMagic}
            })
            {
                if(auto const r = memory.write32(address, value); !r) { return r; }
            }
            return {};
        }

        Result<void> clearVectorCatch() {
            auto&      memory = cpu_.memory();
            auto const demcr  = memory.read32(Scs::demcr);
            if(!demcr) { return std::unexpected{demcr.error()}; }
            if((*demcr & Scs::demcrVcCoreReset) == 0) { return {}; }
            return memory.write32(Scs::demcr, *demcr & ~Scs::demcrVcCoreReset);
        }

        // Steps 2 to 4 of the top of this header: everything up to the trigger.
        Result<void> prepare() {
            auto&      memory = cpu_.memory();
            auto const forced = memory.read32(FlashRegisters::psmFrceOff);
            if(!forced) { return std::unexpected{forced.error()}; }
            if(auto const r = memory.write32(FlashRegisters::psmFrceOff, FlashRegisters::psmProc1);
               !r)
            {
                return r;
            }
            if(auto const r = memory.write32(FlashRegisters::resetsSet, FlashRegisters::resetsDma);
               !r)
            {
                return r;
            }
            // core 1 off, and every block the firmware had forced off back on
            std::uint32_t const released = *forced & ~FlashRegisters::psmProc1;
            if(auto const r
               = awaitBits(FlashRegisters::psmDone, released | FlashRegisters::psmProc1, released);
               !r)
            {
                return r;
            }
            // the stub itself: a flashing that did not get to its end left it - what is known from before goes on
            auto const under = memory.read32(FlashRam::stub);
            if(!under) { return std::unexpected{under.error()}; }
            if(*under != stubWords) { underStub_ = *under; }
            if(auto const r = memory.write32(FlashRam::stub, stubWords); !r) { return r; }
            if(auto const r = armVector(); !r) { return r; }
            if(auto const r = clearVectorCatch(); !r) { return r; }
            if(auto const r = prepareWatchdogReset(); !r) { return r; }
            return memory.write32(FlashRegisters::psmFrceOff, 0);
        }

        // Reads of `address` until its bits under `mask` are `want`, resetDonePolls at most.
        Result<void> awaitBits(std::uint32_t address,
                               std::uint32_t mask,
                               std::uint32_t want) {
            for(unsigned poll = 0; poll < resetDonePolls; ++poll) {
                auto const v = cpu_.memory().read32(address);
                if(!v) { return std::unexpected{v.error()}; }
                if((*v & mask) == want) { return {}; }
            }
            return std::unexpected{Error::timeout};
        }

        // The watchdog's tick running, PSM WDSEL and POWMAN WDSEL (kept for close()), SYSCFG out of reset and AUXCTRL
        // bit 0 (the top of this header, step 5).
        Result<void> prepareWatchdogReset() {
            auto& memory = cpu_.memory();
            if(auto const r = tickRunning(); !r) { return r; }
            auto const wdsel = memory.read32(FlashRegisters::psmWdsel);
            if(!wdsel) { return std::unexpected{wdsel.error()}; }
            auto const powman = memory.read32(FlashRegisters::powmanWdsel);
            if(!powman) { return std::unexpected{powman.error()}; }
            if(!found_) {
                found_ = Found{.psmWdsel    = *wdsel,
                               .powmanWdsel = *powman & FlashRegisters::powmanWdselFields};
            }
            if(auto const r
               = memory.write32(FlashRegisters::psmWdsel, FlashRegisters::wdselAllButProcCold);
               !r)
            {
                return r;
            }
            if(auto const r
               = memory.write32(FlashRegisters::powmanWdsel, FlashRegisters::powmanPassword);
               !r)
            {
                return r;
            }
            if(auto const r
               = memory.write32(FlashRegisters::resetsClear, FlashRegisters::resetsSysCfg);
               !r)
            {
                return r;
            }
            if(auto const r = awaitBits(FlashRegisters::resetsDone,
                                        FlashRegisters::resetsSysCfg,
                                        FlashRegisters::resetsSysCfg);
               !r)
            {
                return r;
            }
            auto const aux = memory.read32(FlashRegisters::sysCfgAuxCtrl);
            if(!aux) { return std::unexpected{aux.error()}; }
            return memory.write32(FlashRegisters::sysCfgAuxCtrl,
                                  *aux | FlashRegisters::auxCtrlPowmanLposc);
        }

        // The watchdog's tick started where it does not run - ENABLE 0, or no cycle count (that a tick with a count of
        // 0 does not run is not documented: taken as not running) -, stopped first if ENABLE is 1 (8.5: "Before
        // changing the cycle count, always stop the tick generator"); a tick that runs is left as it is (step 5).
        Result<void> tickRunning() {
            auto&      memory = cpu_.memory();
            auto const ctrl   = memory.read32(FlashRegisters::tickWatchdogCtrl);
            if(!ctrl) { return std::unexpected{ctrl.error()}; }
            auto const cycles = memory.read32(FlashRegisters::tickWatchdogCycles);
            if(!cycles) { return std::unexpected{cycles.error()}; }
            bool const enabled = (*ctrl & FlashRegisters::tickEnable) != 0;
            if(enabled && (*cycles & FlashRegisters::tickCyclesMask) != 0) { return {}; }
            if(enabled) {
                if(auto const r = memory.write32(FlashRegisters::tickWatchdogCtrl, 0); !r) {
                    return r;
                }
            }
            if(auto const r
               = memory.write32(FlashRegisters::tickWatchdogCycles, FlashRegisters::tickCycles);
               !r)
            {
                return r;
            }
            return memory.write32(FlashRegisters::tickWatchdogCtrl, FlashRegisters::tickEnable);
        }

        // The core in the stub's branch to itself (the top of this header, step 6): first SCRATCH4 and DHCSR read, no
        // halt, until the ROM cleared the magic word; then a halt asked for, DHCSR read until the core is halted, its PC
        // looked at, and a core halted elsewhere let go and asked again. The clock is asked before every access: a ROM
        // that never clears it, or a core that never halts (halting not allowed, a core that does not come out of its
        // reset), ends this after vectorTime, not after CortexM::haltPolls in each try (what a halt() per try would
        // cost). A halt request the reset lost (DHCSR shows C_HALT or C_DEBUGEN 0) or an access that fails (the reset
        // still under way) asks again.
        Result<void> awaitVector() {
            auto& memory = cpu_.memory();
            auto  going  = within(vectorTime);
            bool  taken  = false;
            while(!taken && going()) {
                // a look at a core that runs, as the poll of the boot path: what it says is kept for takeResetSeen()
                static_cast<void>(cpu_.status());
                auto const scratch = memory.read32(FlashRegisters::scratch4);
                taken              = scratch.has_value() && *scratch != FlashRegisters::vectorMagic;
            }
            std::uint32_t const asking = Scs::Dhcsr::cHalt | Scs::Dhcsr::cDebugEn;
            bool                asked  = false;
            while(going()) {
                if(!asked) {
                    asked = memory.write32(Scs::dhcsr, Scs::Dhcsr::dbgKey | asking).has_value();
                    continue;
                }
                auto const s = cpu_.status();
                if(!s || (s->dhcsr & asking) != asking) {
                    asked = false;
                    continue;
                }
                if(!s->halted) { continue; }
                auto const pc = cpu_.readRegister(CoreRegister::pc);
                if(pc && *pc == FlashRam::vectorEntry) { return {}; }
                (void)cpu_.go();
                asked = false;
            }
            return std::unexpected{Error::timeout};
        }

        Result<void> checkVectorState() {
            auto const s = cpu_.status();
            if(!s) { return std::unexpected{s.error()}; }
            auto const dscsr = cpu_.memory().read32(Scs::dscsr);
            if(!dscsr) { return std::unexpected{dscsr.error()}; }
            auto const xpsr = cpu_.readRegister(CoreRegister::xpsr);
            if(!xpsr) { return std::unexpected{xpsr.error()}; }
            bool const secure = (s->dhcsr & Scs::Dhcsr::sSde) != 0 && (*dscsr & Scs::dscsrCds) != 0;
            bool const thread = (*xpsr & FlashRegisters::ipsrMask) == 0;
            if(!secure || !thread) { return std::unexpected{Error::unsupported}; }
            // the branch ran (the PC is in it); the BKPT every call returns to is looked at here
            auto const stub = cpu_.memory().read32(FlashRam::stub);
            if(!stub) { return std::unexpected{stub.error()}; }
            if(*stub != stubWords) { return std::unexpected{Error::unsupported}; }
            return {};
        }

        // The sector at `address` copied by DMA channel 0 to FlashRam::copy (the top of this header): true when the
        // copy is whole, false when the DMA did not make it - which leaves the reads to the window from then on.
        Result<bool> copied(std::uint32_t address) {
            if(dma_ == Dma::off) { return false; }
            if(auto const r = hashUp(); !r) { return std::unexpected{r.error()}; }
            auto&                              memory = cpu_.memory();
            std::uint32_t const                words  = sectorBytes / 4U;
            std::array<std::uint32_t, 4> const channel{address,
                                                       FlashRam::copy,
                                                       words,
                                                       FlashRegisters::DmaCtrl::copyWords};
            if(auto const r = memory.write(FlashRegisters::dmaChannel0, channel); !r) {
                return std::unexpected{r.error()};
            }
            auto const started = clock_.now();
            bool       ended   = false;   // not busy any more: done, an error, or a copy not whole
            std::array<std::uint32_t, 4> now{};
            for(auto going = within(copyTime); going();) {
                if(auto const r = memory.read(FlashRegisters::dmaChannel0, now); !r) {
                    return std::unexpected{r.error()};
                }
                ended = (now[3] & FlashRegisters::DmaCtrl::busy) == 0
                     || (now[3] & FlashRegisters::DmaCtrl::ahbError) != 0;
                if(!ended) { continue; }
                bool const wholeAtFirst = (now[3] & FlashRegisters::DmaCtrl::ahbError) == 0
                                       && now[2] == 0 && now[1] == FlashRam::copy + sectorBytes;
                // The four reads are one after the other, not one snapshot: a copy that ended between the read of
                // TRANS_COUNT and that of CTRL_TRIG shows a count left beside BUSY 0. A channel that is not busy changes
                // no more, so its registers read again are what it ended with.
                if(auto const r = memory.read(FlashRegisters::dmaChannel0, now); !r) {
                    return std::unexpected{r.error()};
                }
                std::uint32_t const ctrl = now[3];
                if((ctrl & FlashRegisters::DmaCtrl::ahbError) == 0 && now[2] == 0
                   && now[1] == FlashRam::copy + sectorBytes)
                {
                    dma_ = Dma::ready;
                    ++copyStats_.copies;
                    if(!wholeAtFirst) { ++copyStats_.torn; }
                    copyStats_.longest = std::max(copyStats_.longest, clock_.now() - started);
                    return true;
                }
                break;
            }
            if(late()) { return std::unexpected{Error::timeout}; }
            ++(ended ? copyStats_.failed : copyStats_.late);
            copyStats_.lastFallBack = now;
            dma_                    = Dma::off;
            // the hashes go through the same channel, and triggers "are ignored if the targeted channel is already
            // running" (12.6.3.2): the DMA put into its reset, which the next hash ends (hashUp())
            hashUp_ = false;
            if(auto const r = memory.write32(FlashRegisters::resetsSet, FlashRegisters::resetsDma);
               !r)
            {
                return std::unexpected{r.error()};
            }
            return false;
        }

        /// clk_sys assumed where it could not be measured: the boot clock's ceiling ("between 18.4 MHz and 96.0 MHz",
        /// 8.3.1, Note).
        static constexpr Hertz unmeasuredClkSys = Units::hertz(96'000'000);
        /// FR's lowest: the instructions other than 03h, at 2.7 - 3.0 V (W25Q16JV, W25Q32JV, W25Q128JV AC Electrical
        /// Characteristics). No rule of windowsHold() needs it: a direct mode window that holds - RXDELAY at most
        /// CLKDIV, so the window at most one SCK period, and that window windowShare of the shortest round trip a
        /// row has - has its SCK below it.
        static constexpr Hertz commandSckMost = Units::hertz(104'000'000);

        [[nodiscard]] static constexpr Picoseconds shortestRoundTrip() {
            Picoseconds least = unknownClockToOutput;
            for(auto const& row : partRows) { least = std::min(least, row.clockToOutput); }
            return padsRoundTrip + least;
        }

        static_assert(
          100U * Picoseconds{std::chrono::seconds{1}}
            <= windowShare.numerical_value_in(mp_units::percent)
                 * inHertz(WideHertz{commandSckMost}) * shortestRoundTrip(),
          "direct mode's SCK is bounded by its sample window: no FR rule in windowsHold()");
        /// The flash clock divisor a unit whose sum differed is hashed again with, at least.
        static constexpr std::uint32_t doubtClkdiv = 4;

        C&                          cpu_;
        Clock&                      clock_;
        FlashTuning                 tuning_;
        [[no_unique_address]] Hooks hooks_;
        ClockInfo                   info_{};
        ClockRung                   ceiling_{ClockRung::rosc};
        bool         raised_{};   // a clock register was written since the last reset that was seen
        bool         ranRaised_{};   // this flashing ran on a raised clock
        bool         uncured_{};     // lowered, and nothing has worked on the clocks as found since
        std::uint8_t strikes_{};     // flashings in a row whose raise was lowered
        std::optional<PartId> partId_{};
        bool                  partBusy_{};
        std::uint32_t         divisorLeast_{1};
        std::optional<Time>   deadline_{};
        Rom::Routines         routines_{};
        bool                  open_{};
        bool                  touched_{};   // open() got past the ROM's table
        std::optional<Found>  found_{};
        std::optional<std::uint32_t>
          underStub_{};   // the word the stub was written over, last seen
        // The DMA's copy (the top of this header): not used in this open(), not tried yet, or one was made
        enum class Dma : std::uint8_t { off, untried, ready };
        Dma                                   dma_{Dma::off};
        CopyStats                             copyStats_{};
        std::array<std::uint32_t, chunkWords> chunk_{};
        // a flashing by units
        ReadMode                     mode_{};          // the mode the flash is read in
        ReadMode                     divisorMode_{};   // the mode info_.divisor was found for
        std::optional<std::uint8_t>  status2_{};   // the part's status register 2 as open() read it
        std::optional<std::uint32_t> stated_{};
        std::uint32_t                proven_{};
        std::optional<Control>       control_{};
        bool                         hashUp_{};
        bool                         readable_{};   // no write since the read mode and the flush
        bool                         firstStaged_{};
        std::optional<Hash>          hash_{};
        std::optional<Call>          call_{};
        std::optional<Verify>        verify_{};
        std::optional<std::uint32_t> stuckPc_{};
        std::bitset<FlashPlan::sectorBytes / 4U>
          firstMarkers_{};   // the staged first sector's block markers
        std::bitset<FlashPlan::sectorBytes / 4U>
                                    markersOwed_{};   // the commit's markers not yet programmed
        std::uint32_t               firstOffset_{};   // the commit's sector
        std::bitset<unitsMost>      inImage_{};
        std::array<Mask, unitsMost> presentOf_{};
        std::array<Mask, unitsMost> verifiedOf_{};   // verified equal since the last write started
        Counts                      counts_{};
    };

}}}   // namespace Kvasir::Swd::Rp2350

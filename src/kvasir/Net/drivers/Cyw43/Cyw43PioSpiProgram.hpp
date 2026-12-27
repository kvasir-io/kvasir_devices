#pragma once
// The CYW43 gSPI's PIO programs (Cyw43PioSpi.hpp), built by the compiler (the chip package's
// pio/Asm.hpp, standalone). Two programs, one per RX sampling phase, each for a number of PIO
// cycles per clock half (Half >= 2: one bit takes 2 * Half cycles, both halves equal); each runs
// one bus transaction:
//
//   tx:      out pins, 1        side 0 [Half-1]  ; shift a command bit out, clock low
//            jmp x--, tx        side 1 [Half-1]  ; rising edge - the chip samples
//   lp1End:  set pindirs, 0     side 0 [Half-1]  ; turn the DATA line around
//   (fast)   nop                side 1 [Half-1]  ; gap rising edge
//   rx:      in pins, 1         side 0           ; sample at the falling edge
//            push iffull block  side 0 [Half-2]  ; a whole word: into the RX FIFO
//            jmp y--, rx        side 1 [Half-1]  ; next response bit
//   (slow)   in pins, 1         side 1           ; sample while high
//            push iffull block  side 1 [Half-2]
//            jmp y--, rx        side 0 [Half-1]
//            jmp tx             side 0           ; park on the stalled out
//   loader:  out x, 32          side 0           ; the bit counts arrive as the first two TX FIFO words
//            out y, 32          side 0
//            jmp tx             side 0           ; fall into the TX loop
//
// Why the push is an instruction of its own and not an autopush: "An IN instruction when
// autopush is enabled, ISR reaches its shift threshold, and the RX FIFO is full" stalls, and
// then "the state machine will continue executing this instruction on the next cycle" - it
// samples again until the push gets through - while "Side-set ... always takes place on the
// first cycle of the attached instruction" (RP2350 datasheet 11.2.5, md l.44564-44578). The
// fast program's `in` drives the falling edge, on which the chip puts the next bit out, so a
// stalled autopush took that NEXT bit as the last bit of the word: one wrong bit in the frame
// for every time the CPU fell 4 words behind (measured: bus word 104 of a counter pattern came
// back ...01000010 instead of ...01000011, the next word's first bit; ~1 % of 1.5 KiB frames
// under interrupt load, a few of them passing the TCP checksum). `push iffull block` after the
// sample can stall only with the bit already taken, so a late reader stretches the clock and
// costs nothing else.
//
// Shift left (MSB first), autopull at 32 (X/Y are loaded by the loader through autopull), no
// autopush (`push iffull` uses the same threshold, 32). The driver sets the wrap per phase
// (lp1End - 1 for a write, loader - 1 for a write + read), so the program's own .wrap (the last
// instruction) is never run.
//
// The words of the variants the boards use are pinned below, worked out by hand from the
// instruction encodings (RP2350 datasheet 11.4, PUSH 11.4.6), so a builder slip fails the
// compile instead of the bus.
#include <algorithm>
#include <array>
#include <chip/rp_common/pio/Asm.hpp>
#include <cstdint>

namespace Kvasir { namespace CYW43 {
    namespace Detail {
        template<bool Fast, unsigned Half>
        inline constexpr auto cyw43GapProgram = Kvasir::Pio::assemble([](Kvasir::Pio::Asm& a) {
            using namespace Kvasir::Pio;
            static_assert(Half >= 2 && Half <= 16,
                          "the RX loop needs two cycles of a half, and a delay field holds 15");
            a.sideSet(1);                       // CLK
            a.outConfig(1, false, true, 32);    // .out 1 left auto 32
            a.inConfig(32, false, false, 32);   // .in 32 left manual 32 (32: PIO version 0)
            a.label("tx");
            a.out(Out::pins, 1).side(0).delay(Half - 1);
            a.jmp(Cond::xDec, "tx").side(1).delay(Half - 1);
            a.label("lp1End");
            a.set(Set::pindirs, 0).side(0).delay(Half - 1);
            if constexpr(Fast) {
                a.nop().side(1).delay(Half - 1);
                a.label("rx");
                a.in(In::pins, 1).side(0);
                a.push(true, true).side(0).delay(Half - 2);
                a.jmp(Cond::yDec, "rx").side(1).delay(Half - 1);
            } else {
                a.label("rx");
                a.in(In::pins, 1).side(1);
                a.push(true, true).side(1).delay(Half - 2);
                a.jmp(Cond::yDec, "rx").side(0).delay(Half - 1);
            }
            a.jmp("tx").side(0);
            a.label("loader");
            a.out(Out::x, 32).side(0);
            a.out(Out::y, 32).side(0);
            a.jmp("tx").side(0);
        });
    }   // namespace Detail

    /// Sampling at the next falling edge (a full bit period of settling).
    template<unsigned Half>
    struct Cyw43GapProgramFast : Kvasir::Pio::Program<Detail::cyw43GapProgram<true, Half>> {};

    /// Sampling on the high phase (half a bit period of settling).
    template<unsigned Half>
    struct Cyw43GapProgramSlow : Kvasir::Pio::Program<Detail::cyw43GapProgram<false, Half>> {};

    // Half 2: 150 MHz (RP2350) -> 37.5 MHz, 125 MHz (RP2040) -> 31.25 MHz.
    static_assert(std::ranges::equal(Cyw43GapProgramFast<2>::instructions,
                                     std::array<std::uint16_t,
                                                11>{0x6101,
                                                    0x1140,
                                                    0xe180,
                                                    0xb142,
                                                    0x4001,
                                                    0x8060,
                                                    0x1184,
                                                    0x0000,
                                                    0x6020,
                                                    0x6040,
                                                    0x0000}),
                  "the fast-phase program's words changed - re-verify on a radio board");
    // Half 3: 250 MHz -> 41.67 MHz.
    static_assert(std::ranges::equal(Cyw43GapProgramFast<3>::instructions,
                                     std::array<std::uint16_t,
                                                11>{0x6201,
                                                    0x1240,
                                                    0xe280,
                                                    0xb242,
                                                    0x4001,
                                                    0x8160,
                                                    0x1284,
                                                    0x0000,
                                                    0x6020,
                                                    0x6040,
                                                    0x0000}),
                  "the fast-phase program's words changed - re-verify on a radio board");
    static_assert(std::ranges::equal(Cyw43GapProgramSlow<2>::instructions,
                                     std::array<std::uint16_t,
                                                10>{0x6101,
                                                    0x1140,
                                                    0xe180,
                                                    0x5001,
                                                    0x9060,
                                                    0x0183,
                                                    0x0000,
                                                    0x6020,
                                                    0x6040,
                                                    0x0000}),
                  "the slow-phase program's words changed - re-verify on a radio board");
    static_assert(Cyw43GapProgramFast<2>::offset("lp1End") == 2
                    && Cyw43GapProgramFast<2>::offset("loader") == 8
                    && Cyw43GapProgramSlow<2>::offset("lp1End") == 2
                    && Cyw43GapProgramSlow<2>::offset("loader") == 7,
                  "the driver's phase wraps assume these offsets");
    static_assert(!Kvasir::Pio::usesPioV1(Cyw43GapProgramFast<2>::instructions)
                    && !Kvasir::Pio::usesPioV1(Cyw43GapProgramSlow<2>::instructions),
                  "the programs run on the RP2040 too (PIO version 0)");
}}   // namespace Kvasir::CYW43

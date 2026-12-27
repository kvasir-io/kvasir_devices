#pragma once
// Kvasir::Pio::StateMachine for host tests: the interface of the chip package's PioStateMachine.hpp, as far as the
// CYW43's PIO bus uses it, on a simulated PIO block (chip_rp_common tests/PioSim.hpp). The driver above it is the one a
// firmware runs, and so are its programs' words: they run cycle by cycle, and every access the processor makes costs
// cycles in which the machine goes on.
//
// What a register does here, from the RP2350 datasheet:
//   - INSTR (SMx_INSTR): "write instructions for immediate execution" (11.5.7), whether the machine is enabled or not;
//     the program counter stays unless the instruction is a jump. A forced instruction that stalls stops the test;
//   - CTRL.SM_RESTART clears the shift counters, the input shift register and the delay counter; X, Y and the OSR stay
//     (11.7, register CTRL), and the program counter, which the register's text does not name;
//   - SHIFTCTRL.FJOIN_RX changed flushes both FIFOs, FDEBUG.TXSTALL stays set until it is cleared (11.7);
//   - the FIFO registers are real registers of the Kvasir register layer, on its host mock (KVASIR_REGISTER_MOCK): this
//     file provides the mock's two functions.
// Not simulated: a clock divider other than 1, a second machine, the GPIO window.
#ifndef KVASIR_REGISTER_MOCK
    #error \
      "the simulated state machine needs the register layer's host mock: define KVASIR_REGISTER_MOCK"
#endif

#include "kvasir/Mpl/List.hpp"
#include "kvasir/Register/Mmio.hpp"
#include "kvasir/Register/Register.hpp"

#include <chip/rp_common/pio/Asm.hpp>
#include <cstdint>
#include <functional>
#include <tests/PioSim.hpp>
#include <type_traits>

namespace PioShim {

struct Host {
    static constexpr unsigned machine = 0;   // the one state machine

    PioSim::Block block{};
    // The level of every pad in the cycle that runs now, given what the block drives in it; called once a cycle.
    std::function<std::uint32_t(PioSim::Block const&)> pads{};
    // The cycles that pass before the processor's next access takes effect - to a FIFO, or to another register -: what
    // the code between two accesses takes, and an interrupt that keeps it away.
    std::function<unsigned(bool fifo)> accessCycles{};
    bool                               txOverflow{};   // a word written to a full TX FIFO: lost
    bool rxUnderflow{};                                // a word read from an empty RX FIFO: garbage

    PioSim::Machine& sm() { return block.machines[machine]; }

    void step() { block.step(pads(block)); }

    void run(unsigned cycles) {
        for(unsigned i = 0; i < cycles; ++i) { step(); }
    }

    /// The processor on its way to its next access.
    void access(bool fifo = false) { run(accessCycles(fifo)); }

    /// One instruction written to SMx_INSTR.
    void exec(std::uint16_t instruction) {
        access();
        auto&      m       = sm();
        auto const pc      = m.pc;
        auto const word    = block.memory[pc];
        bool const enabled = m.enabled;
        block.memory[pc]   = instruction;
        m.enabled          = true;
        m.delayLeft        = 0;
        step();
        if(m.stalledNow) { PioSim::unsupported("a forced instruction that stalls"); }
        m.enabled        = enabled;
        block.memory[pc] = word;
        if((instruction >> 13U) != 0) { m.pc = pc; }   // not a jump
    }
};

inline Host host{};

}   // namespace PioShim

namespace Kvasir { namespace Pio {
    namespace ShimRegisters {
        // The addresses mean nothing outside this file.
        inline constexpr unsigned txAddress = 0x10;
        inline constexpr unsigned rxAddress = 0x20;

        struct TXF {
            using Addr = Register::Address<txAddress,
                                           0,
                                           0,
                                           std::uint32_t,
                                           Register::Mode<{.writeOnlyRegister = true}, TXF>>;
            static constexpr Register::FieldLocation<Addr,
                                                     Register::maskFromRange(31, 0),
                                                     Register::WriteOnlyAccess,
                                                     std::uint32_t>
              fifo{};
        };

        struct RXF {
            using Addr = Register::Address<rxAddress, 0, 0, std::uint32_t>;
            static constexpr Register::FieldLocation<Addr,
                                                     Register::maskFromRange(31, 0),
                                                     Register::ReadOnlyAccess,
                                                     std::uint32_t>
              fifo{};
        };
    }   // namespace ShimRegisters

    template<typename Program, typename Config>
    struct StateMachine {
        static constexpr unsigned offset = 0;   // the driver's: programOffset is not set

        static_assert(Config::clockDiv == 1.0,
                      "a clock divider is not simulated");

        struct Fifo {
            using TXF = ShimRegisters::TXF;
            using RXF = ShimRegisters::RXF;
        };

        template<typename List>
        struct First;

        template<typename Pin>
        struct First<brigand::list<Pin>> {
            static constexpr unsigned gpio = Pin::gpio;
        };

        template<typename List>
        static constexpr unsigned pinOf = First<std::remove_cvref_t<List>>::gpio;

        /// What the Startup list does: the program loaded, the pins mapped and made outputs, low; not started.
        static void startup() {
            static_assert(!Config::startEnabled);
            auto& h = PioShim::host;
            h.block = {};
            PioSim::load<Program>(h.block, PioShim::Host::machine, offset);
            auto& m       = h.sm();
            m.sidesetBase = pinOf<decltype(Config::sidesetPins)>;
            m.outBase     = pinOf<decltype(Config::outPins)>;
            m.outCount    = 1;
            m.setBase     = pinOf<decltype(Config::setPins)>;
            m.setCount    = 1;
            m.inBase      = pinOf<decltype(Config::inPins)>;
            m.inputSyncBypass
              = pinOf<decltype(Config::inputSyncBypass)> == pinOf<decltype(Config::inPins)>;
            h.block.dirs  = (1U << m.sidesetBase) | (1U << m.outBase) | (1U << m.setBase);
            h.txOverflow  = false;
            h.rxUnderflow = false;
        }

        static void setEnabled(bool on) {
            PioShim::host.access();
            PioShim::host.sm().enabled = on;
        }

        template<unsigned Bottom,
                 unsigned Top>
        static void setWrap() {
            static_assert(Bottom < Program::instructions.size()
                          && Top < Program::instructions.size());
            PioShim::host.access();
            PioShim::host.sm().wrapTarget = Bottom + offset;
            PioShim::host.sm().wrap       = Top + offset;
        }

        static void clearFifos() {
            PioShim::host.access();
            PioShim::host.sm().tx = {};
            PioShim::host.sm().rx = {};
        }

        static void restartState() {
            PioShim::host.access();
            auto& m     = PioShim::host.sm();
            m.isr       = 0;
            m.isrCount  = 0;
            m.osrCount  = 32;
            m.delayLeft = 0;
        }

        static void exec(std::uint16_t instruction) { PioShim::host.exec(instruction); }

        [[nodiscard]] static bool txFull() {
            PioShim::host.access();
            return PioShim::host.sm().tx.full();
        }

        [[nodiscard]] static bool rxEmpty() {
            PioShim::host.access();
            return PioShim::host.sm().rx.empty();
        }

        [[nodiscard]] static bool txStalled() {
            PioShim::host.access();
            return PioShim::host.sm().txStall;
        }

        static void clearTxStall() {
            PioShim::host.access();
            PioShim::host.sm().txStall = false;
        }

        [[nodiscard]] static unsigned txLevel() { return PioShim::host.sm().tx.count; }

        [[nodiscard]] static unsigned rxLevel() { return PioShim::host.sm().rx.count; }

        [[nodiscard]] static unsigned pc() { return PioShim::host.sm().pc; }
    };

    /// The Startup members a firmware's list reads: none here, a test calls StateMachine::startup().
    template<typename Sm>
    struct StartupOf {};
}}   // namespace Kvasir::Pio

namespace Kvasir { namespace Io {
    enum class DriveStrength { mA2, mA4, mA8, mA12 };
}}   // namespace Kvasir::Io

namespace Kvasir { namespace Test {
    template<typename T>
    T readAt(unsigned address) {
        if(address != Pio::ShimRegisters::rxAddress) {
            PioSim::unsupported("a register other than the FIFOs");
        }
        auto& h = PioShim::host;
        h.access(true);
        if(h.sm().rx.empty()) {
            h.rxUnderflow = true;
            return T{};
        }
        return static_cast<T>(h.sm().rx.pop());
    }

    template<typename T>
    void writeAt(unsigned address,
                 T        value) {
        if(address != Pio::ShimRegisters::txAddress) {
            PioSim::unsupported("a register other than the FIFOs");
        }
        auto& h = PioShim::host;
        h.access(true);
        if(h.sm().tx.full()) {
            h.txOverflow = true;
            return;
        }
        h.sm().tx.push(static_cast<std::uint32_t>(value));
    }
}}   // namespace Kvasir::Test

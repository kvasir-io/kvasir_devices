#pragma once
// The faults a bus fuzz target (fuzz_w5500_rx, fuzz_ch390) arms for its scripted phase, from three input bytes.
//
// The bus fakes of the chip harnesses (W5500Harness.hpp, Ch390Harness.hpp) fail requests on their own - an overrun
// (`failed`, half the data moved), a lost completion (the master's 2 ms timeout fails it), a refused submit, a
// completion that comes late but `ok` - and the driver has its fault injector (FaultInjection.hpp), whose kinds the
// driver and the stack consult at their own fault points. A target reads one selector and two bytes:
//
//   selector % 6:  the bus fault - none, overrun, lost, refused, late, or the chip's stuck flag (what that is, the
//                  target says);
//   selector / 6:  not 0: a FaultKind of the injector, armed;
//   first byte:    the bus fault waits this many requests (0..63) - a fault placed inside a chain;
//   second byte:   the FaultKind (its value modulo the kinds) and its count, (byte >> 4) + 1 shots.
//
// Everything is taken back when the scripted phase ends (`clear`): the liveness oracle behind it judges a driver
// that has to recover by itself, as on a board where the fault went away.

#include "kvasir/Net/FaultInjection.hpp"

#include <chrono>
#include <cstdint>

namespace NetFuzz {

struct BusFaults {
    enum class Bus : std::uint8_t { none, overrun, lost, refused, late, stuck };

    Bus                       bus{Bus::none};
    int                       after{0};
    std::chrono::microseconds lateBy{0};
    Kvasir::Net::FaultKind    kind{Kvasir::Net::FaultKind::none};
    std::uint32_t             shots{0};

    static constexpr unsigned busKinds = 6;

    [[nodiscard]] static constexpr BusFaults read(unsigned     selector,
                                                  std::uint8_t first,
                                                  std::uint8_t second) {
        BusFaults faults{};
        faults.bus   = static_cast<Bus>(selector % busKinds);
        faults.after = static_cast<int>(first & 0x3fU);
        // Under the master's own 2 ms timeout: late, not lost.
        faults.lateBy = std::chrono::microseconds{20 + (first >> 6U) * 600};
        if(selector / busKinds != 0) {
            auto const kinds = static_cast<unsigned>(Kvasir::Net::FaultKind::count) - 1U;
            faults.kind      = static_cast<Kvasir::Net::FaultKind>(1U + (second & 0x0fU) % kinds);
            faults.shots     = (second >> 4U) + 1U;
        }
        return faults;
    }

    // The bus fault on the fake master `Spi`, the FaultKind on the injector; `stuck` is the target's.
    template<typename Spi,
             typename Injector>
    void arm(Injector& injector) const {
        Spi::faultAfter = after;
        switch(bus) {
        case Bus::overrun: Spi::overrunNext = 1; break;
        case Bus::lost:    Spi::loseNext = 1; break;
        case Bus::refused: Spi::refuseNext = 1; break;
        case Bus::late:
            Spi::loseNext = 1;
            Spi::lateBy   = lateBy;
            break;
        case Bus::none:
        case Bus::stuck: break;
        }
        if(kind != Kvasir::Net::FaultKind::none) { injector.arm(kind, shots); }
    }

    // What is left of it, gone.
    template<typename Spi,
             typename Injector>
    static void clear(Injector& injector) {
        Spi::faultAfter  = 0;
        Spi::overrunNext = 0;
        Spi::loseNext    = 0;
        Spi::refuseNext  = 0;
        Spi::lateBy      = {};
        injector.disarm();
    }
};

}   // namespace NetFuzz

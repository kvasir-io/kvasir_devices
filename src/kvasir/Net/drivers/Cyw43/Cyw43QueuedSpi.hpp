#pragma once
// The CYW43 bus calls (write, transceive - what Cyw43Ll takes, the PIO driver Cyw43PioSpi.hpp has
// them natively) on a queued full-duplex SPI master (Kvasir::SPI::SPIQueued, Sercom_SPIQueued), for
// a board where the chip sits on a real SPI peripheral. Each call is one request, waited for:
//
//   write(tx)          {.tx = tx}
//   transceive(tx, rx) {.command = tx, .rx = rx}: the command bytes out, then rx.size() bytes in
//                      while the master clocks out 0xFF, under the one chip select Cyw43Ll drives
//
// Chip select stays Cyw43Ll's (Lines{} empty). The master is found by its shape, so net needs
// nothing beyond the SDK on its include path:
//   Master::Request (.setup, .command, .tx, .rx, .callback), Master::Result (::ok),
//   Master::submit(req) -> bool, Master::turn(), Master::reset()
// BusSetup is the master's set-up for the chip: Master::setup(Hal::ClockMode::mode0, ceiling) - the
// CYW43439's gSPI is sampled on the rising edge, data changes on the falling one, up to 50 MHz
// (CYW43439 datasheet 4.2 "Generic SPI Mode", other/CYW43439.md l.718, l.782 and l.786).
//
// The wait runs the master's turn() (its own timeout, 2 x wire time + a margin, makes a lost
// completion a failed callback); 20 ms without a callback resets the master, as the PIO driver
// gives up on a phase. Thread context only: the call spins until the transfer ended.
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

namespace Kvasir { namespace CYW43 {

    template<typename Clock, typename Master, auto BusSetup>
    struct QueuedSpi {
        static bool write(std::span<std::byte const> tx) {
            return run(typename Master::Request{.setup = BusSetup, .tx = tx});
        }

        static bool transceive(std::span<std::byte const> tx,
                               std::span<std::byte>       rx) {
            return run(typename Master::Request{.setup = BusSetup, .command = tx, .rx = rx});
        }

    private:
        enum class State : std::uint8_t { running, ok, failed };

        // written by the callback (the master's completion context), read by the waiting call
        static inline std::atomic<State> state_{State::ok};

        static bool run(typename Master::Request req) {
            state_.store(State::running, std::memory_order_relaxed);
            req.callback = [](typename Master::Result r) {
                state_.store(r == Master::Result::ok ? State::ok : State::failed,
                             std::memory_order_release);
            };
            if(!Master::submit(req)) { return false; }
            // The time may run out once: an interrupt may keep the processor away for longer than any transfer takes, with
            // a turn() of the master's still to come. The second time nothing did.
            static constexpr auto limit    = std::chrono::milliseconds{20};
            auto                  deadline = Clock::now() + limit;
            bool                  ranOut   = false;
            while(true) {
                auto const s = state_.load(std::memory_order_acquire);
                if(s != State::running) { return s == State::ok; }
                if(auto const now = Clock::now(); now > deadline) {
                    if(ranOut) {
                        Master::reset();   // fails the request (its callback, synchronously)
                        return false;
                    }
                    ranOut   = true;
                    deadline = now + limit;
                }
                Master::turn();
            }
        }
    };

}}   // namespace Kvasir::CYW43

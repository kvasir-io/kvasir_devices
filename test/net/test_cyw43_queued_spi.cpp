// Tests for Kvasir::CYW43::QueuedSpi - the CYW43 driver's two bus calls (write, transceive) on a
// queued full-duplex SPI master. No board carries the chip on a real SPI peripheral, so this is
// where the path is shown: what each call submits, and that every way a transfer can end (ok,
// failed, refused, no callback at all) comes back as the call's result.

#include "kvasir/Net/drivers/Cyw43/Cyw43QueuedSpi.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-68s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// A clock the fake master advances in turn(), so the adapter's 20 ms backstop is reached
// without a real wait.
struct FakeClock {
    using duration   = std::chrono::microseconds;
    using rep        = duration::rep;
    using period     = duration::period;
    using time_point = std::chrono::time_point<FakeClock>;

    static inline time_point t{};

    static time_point now() { return t; }
};

// What a queued master looks like to the adapter (kvasir_devices SPI/QueueCore.hpp's Request,
// Bus::Outcome's names), with the answer scripted per test.
enum class FakeResult : std::uint8_t { failed, nack, ok };

struct FakeSetup {
    std::uint32_t hz{};

    constexpr bool operator==(FakeSetup const&) const = default;
};

struct FakeRequest {
    FakeSetup                  setup{};
    int                        lines{};
    std::span<std::byte const> command{};
    std::span<std::byte const> tx{};
    std::span<std::byte>       rx{};
    void (*callback)(FakeResult){};
};

struct FakeMaster {
    using Result  = FakeResult;
    using Setup   = FakeSetup;
    using Request = FakeRequest;

    enum class Answer { okInSubmit, failInSubmit, okInTurn, okAfterAway, refuse, never };

    static inline Answer  answer{Answer::okInSubmit};
    static inline Request last{};
    static inline int     submits{};
    static inline int     turns{};
    static inline int     resets{};
    static inline bool    pending{};

    static bool submit(Request const& r) {
        ++submits;
        last = r;
        switch(answer) {
        case Answer::refuse:       return false;
        case Answer::okInSubmit:   r.callback(Result::ok); return true;
        case Answer::failInSubmit: r.callback(Result::failed); return true;
        case Answer::okAfterAway:
        case Answer::okInTurn:
        case Answer::never:        pending = true; return true;
        }
        return false;
    }

    static void turn() {
        ++turns;
        FakeClock::t += std::chrono::milliseconds{1};
        // an interrupt that keeps the processor away; what is left of the transfer needs two turns after it
        if(answer == Answer::okAfterAway && turns == 2) {
            FakeClock::t += std::chrono::milliseconds{200};
        }
        if(pending
           && ((answer == Answer::okInTurn && turns >= 3)
               || (answer == Answer::okAfterAway && turns >= 4)))
        {
            pending = false;
            last.callback(Result::ok);
        }
    }

    static void reset() {
        ++resets;
        if(pending) {
            pending = false;
            last.callback(Result::failed);
        }
    }

    static void clear(Answer a) {
        answer  = a;
        last    = {};
        submits = turns = resets = 0;
        pending                  = false;
    }
};

inline constexpr FakeMaster::Setup busSetup{.hz = 25'000'000};

using Bus = Kvasir::CYW43::QueuedSpi<FakeClock, FakeMaster, busSetup>;

static_assert(Cyw43SpiLike<Bus>,
              "the adapter is a bus the CYW43 driver takes");

}   // namespace

int main() {
    alignas(4) std::array<std::byte, 8> cmd{};
    alignas(4) std::array<std::byte, 4> rx{};

    std::printf("QueuedSpi: what each call submits\n");
    FakeMaster::clear(FakeMaster::Answer::okInSubmit);
    check(Bus::write(cmd), "write: ok when the transfer completes ok");
    check(FakeMaster::last.tx.data() == cmd.data() && FakeMaster::last.tx.size() == cmd.size()
            && FakeMaster::last.rx.empty() && FakeMaster::last.command.empty(),
          "write: the bytes as tx, no rx, no command");
    check(FakeMaster::last.setup == busSetup, "write: the bus set-up given");

    FakeMaster::clear(FakeMaster::Answer::okInSubmit);
    check(Bus::transceive(std::span{cmd}.first<4>(), rx), "transceive: ok");
    check(FakeMaster::last.command.data() == cmd.data() && FakeMaster::last.command.size() == 4
            && FakeMaster::last.tx.empty() && FakeMaster::last.rx.data() == rx.data()
            && FakeMaster::last.rx.size() == rx.size(),
          "transceive: tx as the command bytes, then rx alone (MOSI 0xFF)");
    check(FakeMaster::submits == 1, "transceive: one request");

    std::printf("QueuedSpi: every end of a transfer\n");
    FakeMaster::clear(FakeMaster::Answer::okInTurn);
    check(Bus::write(cmd), "a completion found by turn() ends the wait ok");
    check(FakeMaster::turns == 3 && FakeMaster::resets == 0, "the wait ran the master's turn()");

    FakeMaster::clear(FakeMaster::Answer::okAfterAway);
    check(Bus::write(cmd) && FakeMaster::resets == 0,
          "a processor away for 200 ms in the wait loses nothing");

    FakeMaster::clear(FakeMaster::Answer::failInSubmit);
    check(!Bus::write(cmd), "a failed transfer is false");

    FakeMaster::clear(FakeMaster::Answer::refuse);
    check(!Bus::transceive(cmd, rx), "a refused request is false");
    check(FakeMaster::turns == 0, "a refused request does not wait");

    FakeMaster::clear(FakeMaster::Answer::never);
    check(!Bus::write(cmd), "no callback is false");
    check(FakeMaster::resets == 1 && !FakeMaster::pending,
          "and the master is reset, which fails the request");
    check(FakeMaster::turns >= 40 && FakeMaster::turns <= 43, "after twice 20 ms of turns");

    FakeMaster::clear(FakeMaster::Answer::okInSubmit);
    check(Bus::write(cmd), "the next call after a reset works");

    std::printf("%s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}

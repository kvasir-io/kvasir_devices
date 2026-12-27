#pragma once
// Enough of a board to run the TC6 driver on the host.
//
// The driver is written against an SPI peripheral, two GPIOs and a clock. None
// of those exist off-target, and that is the only reason its data path - the
// chunk pump, the reassembly of frames out of 64-byte pieces, the transmit
// credit accounting - had never been executed by anything at all. It is about
// to meet real silicon, which is a poor moment for the first execution.
//
// So: a fake SPI that records what was clocked out and replays a scripted
// answer, two GPIOs that remember their level, and a manually advanced clock.
// Nothing here simulates a LAN8650. What it simulates is a bus, which is all
// the driver's own logic needs in order to run.
//
// `apply`, `set` and `clear` live in the global namespace because that is
// where the real ones are found from inside `Kvasir::Tc6` - unqualified lookup
// walks out to the global namespace, so the driver binds to these without
// knowing the difference.

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <kvasir/Devices/Quantities.hpp>
#include <kvasir/Hal/Spi.hpp>
#include <map>
#include <span>
#include <vector>

namespace Tc6Test {

// A manually advanced clock. Same reasoning as everywhere else in these tests:
// a driver whose timeouts depended on wall time would take a different path on
// every run.
struct Clock {
    // Microseconds, not milliseconds. The driver's idle/backpressure poll
    // intervals are microsecond quantities, so a clock whose duration is
    // coarser than that cannot represent `now() + interval` - see the
    // static_assert in Tc6Raw.hpp. The real Systick clock is far finer still.
    using duration   = std::chrono::microseconds;
    using time_point = std::chrono::time_point<Clock, duration>;

    static inline time_point current{};
    // Set while a request's end has not been seen - a lost one (Spi::loseNext), or one over on a master that finds
    // ends only by looking (Spi::foundByLook): every read then costs a microsecond. The driver spins on now() while a
    // transfer is in flight (processCommandQ's budget), and with a clock that stood still such a request would spin
    // for ever here while it is bounded on a board. Only then: the scripted tests keep the clock they were written
    // against.
    static inline bool endPending{false};

    static time_point now() {
        if(endPending) { current += std::chrono::microseconds{1}; }
        return current;
    }

    static void advance(std::chrono::milliseconds by) { current += by; }

    static void reset() { current = time_point{}; }

    // The driver spends a few nanoseconds after deasserting chip select. On a
    // host that is a no-op; it exists so the call compiles.
    template<typename Duration,
             int Count>
    static void delay() {}
};

// One exchange on the bus: what the driver clocked out, and what it was told
// came back.
struct Exchange {
    std::vector<std::byte> mosi;
    std::vector<std::byte> miso;
};

/// A fake queued SPI master of the shape the driver calls (kvasir_devices SPI/QueuedFront.hpp: Request, Result,
/// submit, reset, turn, pollCompletion, setup, Core::callbackSize), completing every request synchronously inside
/// submit() - "the transfer has finished by the time the Call_Self continuation runs" is the ordering the driver
/// depends on - with a chip behind it: a register file for control transactions, a script for data chunks. With
/// `foundByLook` it is a master with no completion interrupt instead.
struct Spi {
    enum class Result { failed, ok };

    struct Setup {
        int           mode{};
        std::uint32_t hz{};   // the Setup::hz the real masters keep: integer Hz
    };

    struct Lines {};

    struct Request {
        Setup                       setup{};
        Lines                       lines{};
        std::span<std::byte const>  command{};
        std::span<std::byte const>  tx{};
        std::span<std::byte>        rx{};
        std::function<void(Result)> callback{};
    };

    struct Core {
        static constexpr std::size_t callbackSize
          = 16;   // a pointer and a generation on a 64-bit host
    };

    // As the real masters take it: the ceiling as a frequency (SPIQueued::setup).
    static constexpr Setup setup(Kvasir::Hal::ClockMode mode,
                                 Kvasir::Units::Hertz   ceiling) {
        return Setup{static_cast<int>(mode), ceiling.numerical_value_in(Kvasir::Units::si::hertz)};
    }

    static inline std::vector<Exchange> exchanges{};
    // Answers for DATA chunks, in order. An exhausted script yields zeros.
    static inline std::deque<std::vector<std::byte>> scripted{};
    // What a data chunk is answered with once the script is used up: zeros (a footer whose parity is wrong) unless a
    // test puts a whole chunk here - a chip that idles, as test_link_contract_tc6.cpp's runs for seconds.
    static inline std::vector<std::byte> idleAnswer{};
    // The next N transfers end `failed` (the bytes went over the wire; the result says they cannot be trusted), the
    // next N submits are refused (no callback).
    static inline int failNext{0};
    static inline int refuseNext{0};
    static inline int refused{0};
    static inline int resets{0};
    // The next N requests go over the wire and never complete on their own: no callback until completeLost() - the
    // completion that came while the application was away from poll() - or until the driver's bus reset fails it.
    static inline int loseNext{0};
    static inline int staleCallbacks{0};   // failed callbacks a reset() fired for a pending request
    // A master with no completion interrupt (the SAM's Sercom_SPIQueued, whose DMAC completion is polled): a request's
    // end is found only by a look - turn() or pollCompletion() - however long ago it came. The driver's exchanges are
    // one part each (tx and rx together), so one look finds a request's end. Off, every end is found when it comes
    // (inside submit(); completeLost() is the DMA interrupt).
    static inline bool foundByLook{false};

    // The control-register side is emulated rather than scripted, because a
    // control transaction has a shape the driver checks: the chip echoes the
    // command header in the second word, and the driver refuses to believe a
    // reply whose echo does not match. Pre-scripting that would mean the test
    // computing the driver's own header for it - which is the same as not
    // checking it. So this behaves like a register file: writes land in the
    // map, reads come back out of it, and the echo is produced from whatever
    // the driver actually sent.
    static inline std::map<std::uint32_t, std::uint32_t> registers{};
    static inline std::vector<std::uint32_t>             written{};
    // Corrupt the echoed command header of the next N control transactions -
    // the shape a bit error on the bus takes, and what the driver's echo
    // check exists to refuse.
    static inline int corruptControlEchoes{0};

    static constexpr std::size_t controlBytes = 12;
    // A data chunk on the wire: 4-byte header / footer and the 64-byte payload (DefaultTraits).
    static constexpr std::size_t dataChunkBytes = 68;

    static std::uint32_t key(std::uint8_t  map,
                             std::uint16_t address) {
        return (static_cast<std::uint32_t>(map) << 16) | address;
    }

    /// The test's own reset: script, registers and counters (not the bus reset the driver calls).
    static void clearScript() {
        exchanges.clear();
        scripted.clear();
        idleAnswer.clear();
        registers.clear();
        written.clear();
        failNext = refuseNext = refused = resets = 0;
        corruptControlEchoes                     = 0;
        loseNext = staleCallbacks = 0;
        foundByLook               = false;
        lost_                     = false;
        onWire_                   = false;
        endsFound_                = 0;
        lostAt_                   = {};
        pending_                  = {};
        Clock::endPending         = false;
    }

    /// The bus reset: every request but a lost one has completed inside submit(); a lost one fails, as the master's
    /// reset fails what it holds.
    static void reset() {
        ++resets;
        if(lost_ || onWire_) {
            ++staleCallbacks;
            finishPending(Result::failed);
        }
    }

    /// The lost request completes after all.
    static void completeLost() {
        if(lost_) { finishPending(Result::ok); }
    }

    [[nodiscard]] static bool lostPending() { return lost_; }

    // A request over on the wire whose end no look has found yet (foundByLook).
    [[nodiscard]] static bool onWire() { return onWire_; }

    // When the last lost request went out: the clock as submit() found it.
    [[nodiscard]] static Clock::time_point lostAt() { return lostAt_; }

    /// The look turn() starts with, alone: the end of the request on the wire, if there is one and it is over. How
    /// many ends the looks found so far, as the queued master counts them.
    [[nodiscard]] static std::uint32_t pollCompletion() {
        if(!onWire_) { return endsFound_; }
        ++endsFound_;
        finishPending(result_);
        return endsFound_;
    }

    static void turn() { (void)pollCompletion(); }

    static void replyWith(std::vector<std::byte> bytes) { scripted.push_back(std::move(bytes)); }

private:
    static std::uint32_t wordAt(std::span<std::byte const> bytes,
                                std::size_t                offset) {
        std::uint32_t value = 0;
        for(std::size_t i = 0; i < 4 && offset + i < bytes.size(); ++i) {
            value = (value << 8) | static_cast<std::uint8_t>(bytes[offset + i]);
        }
        return value;
    }

    static void putWord(std::span<std::byte> into,
                        std::size_t          offset,
                        std::uint32_t        value) {
        for(std::size_t i = 0; i < 4 && offset + i < into.size(); ++i) {
            into[offset + i] = static_cast<std::byte>((value >> (24 - 8 * i)) & 0xff);
        }
    }

    // A control transaction, as the chip would answer it:
    //   MOSI [header][value][padding]
    //   MISO [ignored][echoed header][value]
    static void control(std::span<std::byte const> transmit,
                        std::span<std::byte>       receive) {
        auto const header  = wordAt(transmit, 0);
        bool const isWrite = ((header >> 29) & 1U) != 0;
        auto const map     = static_cast<std::uint8_t>((header >> 24) & 0xfU);
        auto const address = static_cast<std::uint16_t>((header >> 8) & 0xffffU);
        auto const slot    = key(map, address);

        std::uint32_t value = 0;
        if(isWrite) {
            value           = wordAt(transmit, 4);
            registers[slot] = value;
            written.push_back(slot);
        } else {
            auto const found = registers.find(slot);
            value            = found == registers.end() ? 0U : found->second;
        }
        auto echoed = header;
        if(corruptControlEchoes > 0) {
            --corruptControlEchoes;
            echoed ^= 0x00100000U;   // one flipped address bit
        }
        putWord(receive, 0, 0);        // the chip is a word behind
        putWord(receive, 4, echoed);   // echoed command header
        putWord(receive, 8, value);
    }

public:
    static bool submit(Request const& r) {
        if(refuseNext > 0 || r.tx.empty() || r.tx.size() != r.rx.size()) {
            if(refuseNext > 0) { --refuseNext; }
            ++refused;
            return false;
        }
        auto const sentAt = Clock::current;   // exchange() moves the clock by the wire time
        exchange(r.tx, r.rx);
        if(loseNext > 0) {
            --loseNext;
            lost_             = true;
            lostAt_           = sentAt;
            Clock::endPending = true;
            pending_          = r.callback;
            return true;
        }
        Result const res = failNext > 0 ? Result::failed : Result::ok;
        if(failNext > 0) { --failNext; }
        if(foundByLook) {   // over, and nobody knows yet
            onWire_           = true;
            result_           = res;
            Clock::endPending = true;
            pending_          = r.callback;
            return true;
        }
        r.callback(res);
        return true;
    }

private:
    static inline bool                        lost_{false};
    static inline bool                        onWire_{false};
    static inline std::uint32_t               endsFound_{0};
    static inline Result                      result_{Result::ok};
    static inline Clock::time_point           lostAt_{};
    static inline std::function<void(Result)> pending_{};

    // The end of the request whose end was pending: lost, or over on the wire.
    static void finishPending(Result r) {
        lost_             = false;
        onWire_           = false;
        Clock::endPending = false;
        auto const cb     = pending_;
        cb(r);
    }

    static void exchange(std::span<std::byte const> transmit,
                         std::span<std::byte>       receive) {
        Exchange exchange;
        exchange.mosi.assign(transmit.begin(), transmit.end());
        std::ranges::fill(receive, std::byte{0});

        if(receive.size() == controlBytes) {
            control(transmit, receive);
        } else {
            // A data exchange may carry several chunks under one CS_N (the driver's
            // chunksPerExchange): each chunk takes the next scripted answer, in order, as the chip
            // would answer them one after another.
            for(std::size_t at = 0;
                at < receive.size() && (!scripted.empty() || !idleAnswer.empty());
                at += dataChunkBytes)
            {
                auto answer = idleAnswer;
                if(!scripted.empty()) {
                    answer = std::move(scripted.front());
                    scripted.pop_front();
                }
                auto const room = std::min(dataChunkBytes, receive.size() - at);
                answer.resize(room, std::byte{0});
                std::ranges::copy(answer, receive.subspan(at).begin());
            }
        }

        exchange.miso.assign(receive.begin(), receive.end());
        exchanges.push_back(std::move(exchange));

        // Time passes while bytes are on the wire, and the driver depends on
        // that: several of its loops are bounded by a time budget rather than
        // an iteration count. A clock that only moved when the TEST said so
        // would make every one of those loops unbounded here while being
        // perfectly bounded on hardware - which is a property of the harness,
        // not of the driver, and would turn a review of the driver into a
        // debugging session about the test.
        //
        // One byte at ~20.8 MHz is about 0.4 us; a 68-byte chunk is ~26 us.
        Clock::current
          += std::chrono::microseconds{static_cast<long>((transmit.size() * 8 * 1000) / 20800) + 1};
    }
};

// The two GPIOs, as types the driver can name and a level anyone can read.
struct ChipSelect {
    static inline bool high{true};
};

struct Reset {
    static inline bool high{true};
    static inline int  pulls{0};   // high to low: the chip held in reset
};

// What `set()` and `clear()` produce, and `apply()` consumes.
template<typename Pin>
struct Action {
    bool level;
};

}   // namespace Tc6Test

template<typename Pin>
[[nodiscard]] constexpr Tc6Test::Action<Pin> set(Pin) {
    return {true};
}

template<typename Pin>
[[nodiscard]] constexpr Tc6Test::Action<Pin> clear(Pin) {
    return {false};
}

template<typename Pin>
void drive(Tc6Test::Action<Pin> action) {
    if constexpr(requires { Pin::pulls; }) {
        if(Pin::high && !action.level) { ++Pin::pulls; }
    }
    Pin::high = action.level;
}

template<typename... Pins>
void apply(Tc6Test::Action<Pins>... actions) {
    (drive(actions), ...);
}

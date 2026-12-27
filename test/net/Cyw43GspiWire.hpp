#pragma once
// The CYW43439's gSPI as its pins show it: a slave that sees the clock, the shared data line and chip select, cycle by
// cycle, and nothing of the driver (Cyw43Harness.hpp models the chip one level up, behind the bus's two calls). For
// tests that run the PIO bus and its programs on a simulated PIO block (test_cyw43_gspi_wire.cpp).
//
// From the CYW43439 datasheet (002-30348 Rev. *B):
//   - a transaction is one chip-select window: a 32-bit command - bit 31 write, 30 incrementing address, 29:28 the
//     function, 27:11 the address, 10:0 the length in bytes, 0 meaning 2048 (4.2.1, Figure 12) -, then the write data,
//     or the function's response delay and the read data (Figure 13). The device samples on the rising edge (18.3);
//   - register 0x0000 (Table 6): bit 0 the word length, 16 (after power-on) or 32 bits; bit 1 the endianness; bit 4
//     high-speed mode, set after power-on: "Sample and output on rising edge of SPICLK", clear: "output on falling
//     edge". So in high-speed mode a read's first bit goes out on the rising edge that takes the command's last one -
//     "the last clock edge of the fixed delay word can be used to represent the first bit of the following data word"
//     (4.2.1, Write/Read) -, in normal mode on the falling edge after it;
//   - 0x0014 reads 0xFEEDBEAD, 0x0018 is a register to write and read back, 0x001D is the backplane function's
//     response delay in bytes, 4 after power-on (Table 6);
//     Figures 13 and 31 draw the bits changing on the falling edge, without naming a mode;
//   - Table 42: a clock period of at least 20.8 ns, high and low 45..55 % of it, SIMO valid 5 ns before a rising edge
//     and for 5 ns after it, the first rising edge 7.86 ns after chip select falls; the clock rests low (Figure 13).
//     Of the chip's own output it only says SOMI valid 5 ns before a rising edge and for 5 ns after it (T8, T9), so
//     the time from an edge to its bit is the test's to choose (roundTrip).
// From the wiring the bus is made for: the chip's data in, data out and interrupt are one line on one pin of the host.
// The model puts the interrupt on it while chip select is high and the read data while it is low; a pull-down holds it
// when nobody drives. The interrupt starts with the end of the first transaction: before that the host may hold the
// line as the strap that selects gSPI.
// Not in the datasheet: how the word modes order the bytes. A 32-bit quantity goes out as its words, the lower one
// first, each most significant bit first; the endianness bit turns the bytes of a word round. That is what the
// driver's two command forms (Cyw43Ll.hpp, writeSwapped and write) assume of a part that answers them.
// The line is judged where the PIO reads it: a bit shows there a whole round trip after its edge, the pads' share
// included. On the pin the chip takes the line earlier by that share, so "never drive the line together" holds for the
// pin only as far as the chip's own clock-to-output covers the half bit to the turnaround.
// Left out: the status word behind a transaction (register 0x0002 bit 0; the driver switches it off, and until then
// the host stops the clock before it), F3, sleep.
#include "kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace GspiWire {

namespace C = Kvasir::CYW43;

using Picoseconds = std::chrono::duration<std::int64_t, std::pico>;
using Bytes       = std::vector<std::uint8_t>;

struct Limits {                                            // Table 42
    static constexpr Picoseconds inputSetup{5'000};        // T6
    static constexpr Picoseconds inputHold{5'000};         // T7
    static constexpr Picoseconds selectToClock{7'860};     // CSX to clock
    static constexpr Picoseconds shortestPeriod{20'000};   // T1: 20.8 ns, noted as 50 MHz
    static constexpr Picoseconds shortestHalf{9'000};      // T2, T3: 45 % of it
};

/// What the host puts on the three wires in one PIO cycle.
struct HostPins {
    bool clock{};
    bool data{};
    bool drivesData{};
    bool selected{};
};

struct Chip {
    // ----- what a test sets
    /// From a clock edge at the PIO's output register to the bit it makes at the PIO's input: the chip's
    /// clock-to-output and the pads and leads both ways.
    Picoseconds roundTrip{17'000};
    /// The host's own input: a sample this near to a change of the line is taken as unknown.
    Picoseconds       margin{1'000};
    bool              interrupt{};       // the interrupt, active high
    std::deque<Bytes> toHost{};          // what reads of F2 return, one entry a transaction
    bool              mayBeCutShort{};   // the host may give a transaction up before its last clock
    bool
      hostStandsStill{};   // the host's machine is stuck: where it stood on the line it stays, the chip's turn or not

    // ----- what a test reads
    struct Transaction {
        std::uint32_t command{};
        Bytes         written{};
        std::uint64_t risingEdges{};
    };

    std::vector<Transaction> transactions{};
    std::vector<std::string> findings{};   // every rule of the header broken, once each
    std::uint64_t            unknownSamples{};
    Picoseconds              shortestPeriod{Picoseconds::max()};
    Picoseconds              longestHigh{};

    // ----- the chip
    std::array<std::uint8_t, 0x20> f0{};
    std::array<std::uint8_t, 0x20000>
      f1{};   // the backplane function's 17 address bits, without windows

    Chip() { powerOn(); }

    void powerOn() {
        f0 = {};
        // word length 16, little endian, high speed, interrupt active high (Table 6)
        f0[0]                       = C::busHighSpeed | C::busIntPolHigh;
        std::uint32_t const pattern = C::testPattern;
        for(std::size_t i = 0; i < 4; ++i) {
            f0[0x14 + i] = static_cast<std::uint8_t>(pattern >> (8 * i));
        }
        f0[0x1D] = 4;
    }

    void find(std::string_view what) {
        if(std::ranges::find(findings, what) == findings.end()) { findings.emplace_back(what); }
    }

    /// One PIO cycle of length `cycle`, the host's pins in it changed at `now`: the level the PIO's input register
    /// takes at the end of it.
    bool cycle(Picoseconds     now,
               Picoseconds     cycle,
               HostPins const& host) {
        if(host.selected != last_.selected) { select(now, host); }
        if(!host.selected && talked() && interrupt != shownInterrupt_) { showInterrupt(now); }
        if(host.selected) {
            if(host.drivesData != last_.drivesData || (host.drivesData && host.data != last_.data))
            {
                if(lastRise_ && now - *lastRise_ < Limits::inputHold) {
                    find("the host's data held 5 ns after a rising edge (T7)");
                }
                lastHostChange_ = now;
            }
            if(host.clock != last_.clock) { host.clock ? rise(now, host) : fall(now); }
        } else {
            if(host.clock != last_.clock) { find("no clock edge with chip select high"); }
            if(host.drivesData && talked()) {
                find("the host is off the line while chip select is high");
            }
        }
        last_ = host;

        auto const end = now + cycle;
        while(!pending_.empty() && pending_.front().at <= end) {
            if(pending_.front().level != output_) { changedAt_ = pending_.front().at; }
            output_ = pending_.front().level;
            pending_.pop_front();
        }
        unknown_ = end - changedAt_ < margin
                || (!pending_.empty() && pending_.front().level != output_
                    && pending_.front().at - end < margin);
        if(output_ && host.drivesData && !hostStandsStill) {
            find("host and chip never drive the line together");
        }
        return output_ ? *output_ : host.drivesData && host.data;
    }

    /// The PIO took the line in the cycle just run.
    void sampled() {
        if(unknown_) { ++unknownSamples; }
    }

private:
    struct Change {
        Picoseconds         at;
        std::optional<bool> level;   // nothing: the chip lets go of the line
    };

    HostPins                   last_{};
    std::deque<Change>         pending_{};
    std::optional<bool>        output_{};   // what the chip puts on the line, as the PIO sees it
    Picoseconds                changedAt_{-1'000'000};
    bool                       shownInterrupt_{};
    bool                       unknown_{};
    Picoseconds                selectedAt_{};
    std::optional<Picoseconds> lastRise_{};
    std::optional<Picoseconds> lastFall_{};
    Picoseconds                lastHostChange_{};
    std::uint64_t              rises_{};
    std::uint32_t              shift_{};
    std::uint32_t              command_{};
    Bytes                      wireIn_{};
    std::vector<bool>          response_{};
    std::size_t                responseAt_{};
    bool                       reading_{};

    [[nodiscard]] bool talked() const { return !transactions.empty(); }

    [[nodiscard]] bool highSpeed() const { return (f0[0] & C::busHighSpeed) != 0; }

    void show(Picoseconds         now,
              std::optional<bool> level) {
        pending_.push_back({now + roundTrip, level});
    }

    void select(Picoseconds     now,
                HostPins const& host) {
        if(host.clock || last_.clock) { find("the clock low at both edges of chip select"); }
        if(host.selected) {
            show(now, std::nullopt);   // the interrupt leaves the line to the transaction
            selectedAt_     = now;
            lastHostChange_ = now;
            lastRise_.reset();
            lastFall_.reset();
            rises_   = 0;
            shift_   = 0;
            reading_ = false;
            wireIn_.clear();
            response_.clear();
            responseAt_ = 0;
        } else {
            finish();
            showInterrupt(now);
        }
    }

    void showInterrupt(Picoseconds now) {
        shownInterrupt_ = interrupt;
        show(now, interrupt);
    }

    void half(Picoseconds took) {
        if(took < Limits::shortestHalf) {
            find("no clock half under 45 % of the shortest period (T2, T3)");
        }
    }

    void rise(Picoseconds     now,
              HostPins const& host) {
        if(!lastRise_ && now - selectedAt_ < Limits::selectToClock) {
            find("the first rising edge 7.86 ns after chip select falls (Table 42)");
        }
        if(lastRise_) {
            shortestPeriod = std::min(shortestPeriod, now - *lastRise_);
            if(now - *lastRise_ < Limits::shortestPeriod) { find("at most 50 MHz (T1)"); }
        }
        if(lastFall_) { half(now - *lastFall_); }
        lastRise_ = now;
        ++rises_;
        if(!reading_) {
            if(!host.drivesData) { find("the host drives the line while the chip listens"); }
            if(now - lastHostChange_ < Limits::inputSetup) {
                find("the host's data valid 5 ns before a rising edge (T6)");
            }
            shift_ = (shift_ << 1U) | (host.data ? 1U : 0U);
            if(rises_ % 8 == 0) { wireIn_.push_back(static_cast<std::uint8_t>(shift_ & 0xffU)); }
            if(rises_ == 32) {
                command_ = commandWord();
                reading_ = (command_ >> 31U) == 0;
                if(reading_) { prepareResponse(); }
            }
        }
        if(reading_ && highSpeed()) { nextBit(now); }
    }

    void fall(Picoseconds now) {
        if(lastRise_) {
            auto const high = now - *lastRise_;
            half(high);
            longestHigh = std::max(longestHigh, high);
        }
        lastFall_ = now;
        if(reading_ && !highSpeed()) { nextBit(now); }
    }

    void nextBit(Picoseconds now) {
        // past the end: ones, so that a bit read too late shows
        show(now, responseAt_ < response_.size() ? response_[responseAt_] : true);
        ++responseAt_;
    }

    // ----- the wire's byte order: the four bytes of a word as they pass, against the bytes in address order
    [[nodiscard]] std::array<std::size_t,
                             4>
    order() const {
        if((f0[0] & C::busEndianBig) != 0) { return {0, 1, 2, 3}; }
        if((f0[0] & C::busWordLength32) != 0) { return {3, 2, 1, 0}; }
        return {1, 0, 3, 2};
    }

    [[nodiscard]] Bytes reordered(Bytes const& in) const {
        Bytes      out(in.size());
        auto const o = order();
        for(std::size_t i = 0; i < in.size(); ++i) {
            std::size_t const at = (i & ~std::size_t{3}) + o[i % 4];
            if(at < in.size()) { out[i] = in[at]; }
        }
        return out;
    }

    [[nodiscard]] std::uint32_t commandWord() const {
        auto const    b    = reordered(wireIn_);
        std::uint32_t word = 0;
        for(std::size_t i = 0; i < 4; ++i) { word |= std::uint32_t{b[i]} << (8 * i); }
        return word;
    }

    [[nodiscard]] std::uint32_t function() const { return (command_ >> 28U) & 3U; }

    [[nodiscard]] std::uint32_t address() const { return (command_ >> 11U) & 0x1ffffU; }

    [[nodiscard]] std::size_t length() const {
        std::size_t const n = command_ & 0x7ffU;
        return n == 0 ? 2048 : n;
    }

    void prepareResponse() {
        Bytes data(length());
        switch(function()) {
        case 0:
            for(std::size_t i = 0; i < data.size(); ++i) {
                auto const at = address() + i;
                data[i]       = at < f0.size() ? f0[at] : std::uint8_t{0};
            }
            break;
        case 1:
            for(std::size_t i = 0; i < data.size(); ++i) {
                data[i] = f1[(address() + i) % f1.size()];
            }
            break;
        default:
            if(!toHost.empty()) {
                std::copy_n(toHost.front().begin(),
                            std::min(toHost.front().size(), data.size()),
                            data.begin());
                toHost.pop_front();
            }
            break;
        }
        data.resize((data.size() + 3) & ~std::size_t{3});
        std::size_t const delay = f0[0x1C + function()];
        Bytes             wire(delay, 0x5A);   // nothing says what the line shows during the delay
        auto const        ordered = reordered(data);
        wire.insert(wire.end(), ordered.begin(), ordered.end());
        for(auto const b : wire) {
            for(unsigned i = 0; i < 8; ++i) { response_.push_back(((b >> (7U - i)) & 1U) != 0); }
        }
    }

    /// Chip select high: a write takes effect.
    void finish() {
        Transaction t{.command = command_, .written = {}, .risingEdges = rises_};
        if(rises_ < 32) {
            if(!mayBeCutShort) { find("a whole command in a chip-select window"); }
        } else if(!reading_) {
            std::size_t const whole = (length() + 3) & ~std::size_t{3};
            if(rises_ != 32 + 8 * whole && !mayBeCutShort) {
                find("a write's clocks: the command and the data in whole words, no more");
            }
            Bytes const data(wireIn_.begin() + 4, wireIn_.end());
            t.written = reordered(data);
            t.written.resize(std::min(length(), t.written.size()));
            for(std::size_t i = 0; i < t.written.size() && function() < 2; ++i) {
                auto const at = address() + i;
                if(function() == 1) { f1[at % f1.size()] = t.written[i]; }
                if(function() == 0 && at < f0.size() && (at < 0x14 || at >= 0x18)) {
                    f0[at] = t.written[i];
                }
            }
        }
        transactions.push_back(std::move(t));
        reading_ = false;
    }
};

}   // namespace GspiWire

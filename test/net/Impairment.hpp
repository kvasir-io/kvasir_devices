#pragma once
// What a frame goes through on a bad wire, for one direction of it: loss, a flipped bit, duplication, delay, frames
// overtaking each other, a wire of limited speed with a queue before it, a path that carries only short frames.
//
// It is the netem of the simulation (SimNet.hpp) and of host_node (`--impair-in`, `--impair-out`), and it is
// deterministic: every decision is drawn from a Dice - seeded, or the bytes of a fuzzer's input - and time is
// whatever the caller says it is. The same seed, the same frames at the same times: the same wire, on every machine.
//
// std only. Nothing here knows what is in a frame.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <vector>

namespace NetSim {

// A probability, in millionths.
struct Chance {
    std::uint32_t millionths{0};

    [[nodiscard]] static constexpr Chance never() { return {0}; }

    [[nodiscard]] static constexpr Chance always() { return {1'000'000}; }

    // percent(2) is two in a hundred, percent(0, 25) a quarter of one.
    [[nodiscard]] static constexpr Chance percent(std::uint32_t whole,
                                                  std::uint32_t hundredths = 0) {
        return {std::min<std::uint32_t>(1'000'000, whole * 10'000 + hundredths * 100)};
    }

    [[nodiscard]] constexpr bool operator==(Chance const&) const = default;
};

// Where the decisions come from.
//
// Seeded: SplitMix64 (Steele, Lea, Flood: "Fast splittable pseudorandom number generators", 2014) - every value a
// function of the seed and of how many were drawn before it, with integer arithmetic only.
//
// Scripted: the bytes of an input, four a value, and zeros once they are used up. Zero is "nothing happens" for
// every question below, so a script decides the fate of the frames it has bytes for and leaves the rest alone -
// which lets a fuzzer write the schedule of a bad wire.
class Dice {
public:
    explicit Dice(std::uint64_t seed) : state_{seed} {}

    explicit Dice(std::span<std::byte const> script)
      : script_{script}
      , scripted_{true} {}

    [[nodiscard]] std::uint32_t next() {
        if(scripted_) {
            std::uint32_t value = 0;
            for(unsigned i = 0; i < 4 && !script_.empty(); ++i) {
                value |= std::to_integer<std::uint32_t>(script_.front()) << (8 * i);
                script_ = script_.subspan(1);
            }
            return value;
        }
        state_ += 0x9e3779b97f4a7c15ULL;
        std::uint64_t z = state_;
        z               = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z               = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return static_cast<std::uint32_t>((z ^ (z >> 31)) >> 32);
    }

    // True with the given chance. The top of the range is the "yes": a drawn zero says no to everything but
    // `always`.
    [[nodiscard]] bool roll(Chance chance) {
        auto const scaled = (std::uint64_t{next()} * 1'000'000U) >> 32;   // 0 .. 999'999
        return scaled >= 1'000'000U - std::min<std::uint32_t>(chance.millionths, 1'000'000U);
    }

    // A value below `bound`, zero when there is none.
    [[nodiscard]] std::uint32_t below(std::uint32_t bound) {
        return static_cast<std::uint32_t>((std::uint64_t{next()} * bound) >> 32);
    }

    // A script that is used up: every draw from here on is zero, "nothing happens".
    [[nodiscard]] bool exhausted() const { return scripted_ && script_.empty(); }

private:
    std::uint64_t              state_{0};
    std::span<std::byte const> script_{};
    bool                       scripted_{false};
};

// The wire's speed, said as the time one byte takes on it: megabits(10) is 800 ns.
[[nodiscard]] constexpr std::chrono::nanoseconds megabits(std::uint32_t aSecond) {
    return std::chrono::nanoseconds{8000 / std::max<std::uint32_t>(1, aSecond)};
}

// One medium two sides take turns on - a 10BASE-T1S segment is half duplex (LAN8650/1 data sheet DS60001734F 2.1):
// each side hands it its frames as they are ready (submit), and a frame goes on once the medium is free, the one ready
// first first; two that wait for it go in turn, one of each side - PLCA lets no node send a second frame before every
// other one had its transmit opportunity (DS60001734F 7.2, "Physical Layer Collision Avoidance"). A frame takes its
// octets and `overheadBytes` (preamble, check sequence, gap) at `byteTime` each; what is through by a time is handed
// back to its side (through). A wire shares one with its ImpairmentSpec::medium, a device's line with its
// DeviceSpec::medium (DeviceTime.hpp). Times are the caller's clock's, since its epoch.
class Medium {
public:
    Medium(std::chrono::nanoseconds byteTime,
           std::size_t              overheadBytes)
      : byteTime_{byteTime}
      , overheadBytes_{overheadBytes} {}

    Medium(Medium const&)            = delete;
    Medium& operator=(Medium const&) = delete;

    // A frame of `side` (0 or 1), ready to go on at `ready`.
    void submit(std::size_t              side,
                std::chrono::nanoseconds ready,
                std::vector<std::byte>   frame) {
        waiting_[side].push_back({.ready = ready, .end = {}, .frame = std::move(frame)});
    }

    // Each of `side`'s frames that is through by `now`, in order: hand(frame, when it was through).
    template<typename Hand>
    void through(std::size_t              side,
                 std::chrono::nanoseconds now,
                 Hand&&                   hand) {
        run(now);
        auto& done = onAir_[side];
        while(!done.empty() && done.front().end <= now) {
            hand(std::span<std::byte const>{done.front().frame}, done.front().end);
            done.pop_front();
        }
    }

    // `side`'s frames not yet through by `now`: waiting for the medium or on it.
    [[nodiscard]] std::size_t pending(std::size_t              side,
                                      std::chrono::nanoseconds now) {
        run(now);
        return waiting_[side].size()
             + static_cast<std::size_t>(
                 std::ranges::count_if(onAir_[side],
                                       [&](Frame const& frame) { return frame.end > now; }));
    }

    // And the octets they hold of a memory whose buffers have `unit` each, a frame taking whole ones.
    [[nodiscard]] std::size_t pendingOctets(std::size_t              side,
                                            std::chrono::nanoseconds now,
                                            std::size_t              unit) {
        run(now);
        std::size_t octets = 0;
        auto const  add
          = [&](Frame const& frame) { octets += (frame.frame.size() + unit - 1) / unit * unit; };
        std::ranges::for_each(waiting_[side], add);
        for(auto const& frame : onAir_[side]) {
            if(frame.end > now) { add(frame); }
        }
        return octets;
    }

    [[nodiscard]] std::size_t inFlight(std::size_t side) const {
        return waiting_[side].size() + onAir_[side].size();
    }

private:
    struct Frame {
        std::chrono::nanoseconds ready;
        std::chrono::nanoseconds end;
        std::vector<std::byte>   frame;
    };

    // Every frame that starts by `now` goes on.
    void run(std::chrono::nanoseconds now) {
        for(;;) {
            std::optional<std::size_t> next;
            std::chrono::nanoseconds   start{};
            for(std::size_t const side : {std::size_t{0}, std::size_t{1}}) {
                if(waiting_[side].empty()) { continue; }
                auto const at = std::max(waiting_[side].front().ready, freeAt_);
                // Both waiting for the medium: the side that did not send last.
                if(!next || at < start || (at == start && side != lastSide_)) {
                    next  = side;
                    start = at;
                }
            }
            if(!next || start > now) { return; }
            Frame frame = std::move(waiting_[*next].front());
            waiting_[*next].pop_front();
            freeAt_
              = start
              + byteTime_
                  * static_cast<std::chrono::nanoseconds::rep>(frame.frame.size() + overheadBytes_);
            frame.end = freeAt_;
            lastSide_ = *next;
            onAir_[*next].push_back(std::move(frame));
        }
    }

    std::chrono::nanoseconds         byteTime_;
    std::size_t                      overheadBytes_;
    std::chrono::nanoseconds         freeAt_{0};
    std::size_t                      lastSide_{1};
    std::array<std::deque<Frame>, 2> waiting_{};
    std::array<std::deque<Frame>, 2> onAir_{};
};

struct ImpairmentSpec {
    Chance loss{};        // the frame never arrives
    Chance corrupt{};     // one bit of it arrives flipped
    Chance duplicate{};   // it arrives twice
    Chance reorder{};   // it is held back by `reorderHold` more, so that what follows overtakes it

    std::chrono::microseconds delay{0};   // every frame
    std::chrono::microseconds jitter{
      0};   // and up to this much more, drawn for each (frames overtake within it)
    std::chrono::microseconds reorderHold{0};   // see `reorder`
    // A cable between two ports: a frame its jitter delays holds up those behind it, and none overtakes another.
    bool inOrder{false};

    // A wire of limited speed: a frame leaves when those before it have left and its own bytes are through. Zero:
    // no limit.
    std::chrono::nanoseconds byteTime{0};
    // Frames that may wait for that wire; one more is dropped, as a full queue does. Zero: no limit.
    std::size_t queueFrames{0};
    // A longer frame is dropped: a path with a smaller MTU that tells nobody. Zero: no limit.
    std::size_t largestFrame{0};
    // The medium this wire takes turns on with another side (Medium), as its side `mediumSide`; its speed is the
    // medium's, `byteTime` and `queueFrames` are not asked. None: a wire of its own.
    Medium*     medium{nullptr};
    std::size_t mediumSide{0};
};

template<typename Clock>
class Impairment {
public:
    using time_point = typename Clock::time_point;

    struct Tally {
        std::uint32_t offered{};
        std::uint32_t lost{};
        std::uint32_t corrupted{};
        std::uint32_t duplicated{};
        std::uint32_t reordered{};
        std::uint32_t queueDrops{};
        std::uint32_t oversize{};
        std::uint32_t delivered{};

        [[nodiscard]] constexpr bool operator==(Tally const&) const = default;
    };

    Impairment() = default;

    explicit Impairment(ImpairmentSpec const& spec) : spec_{spec} {}

    // From the next frame on. Frames already under way keep the fate they were given.
    void set(ImpairmentSpec const& spec) { spec_ = spec; }

    [[nodiscard]] ImpairmentSpec const& spec() const { return spec_; }

    [[nodiscard]] Tally const& tally() const { return tally_; }

    // Frames under way.
    [[nodiscard]] std::size_t inFlight() const {
        return held_.size()
             + (spec_.medium != nullptr ? spec_.medium->inFlight(spec_.mediumSide) : 0);
    }

    // A frame enters the wire at `now`.
    //
    // Six values are drawn for every frame, whatever becomes of it: changing one chance leaves every other decision
    // of the same seed as it was, so two runs that differ in one setting differ in that setting only.
    void offer(std::span<std::byte const> frame,
               time_point                 now,
               Dice&                      dice) {
        ++tally_.offered;
        bool const          lost    = dice.roll(spec_.loss);
        bool const          corrupt = dice.roll(spec_.corrupt);
        std::uint32_t const bit     = dice.next();
        bool const          twice   = dice.roll(spec_.duplicate);
        bool const          late    = dice.roll(spec_.reorder);
        std::uint32_t const spread  = dice.next();

        if(spec_.largestFrame != 0 && frame.size() > spec_.largestFrame) {
            ++tally_.oversize;
            return;
        }

        // On a medium shared with another side: its turn there decides when it leaves (deliver). Lost or not, it
        // takes its time on the medium.
        if(spec_.medium != nullptr) {
            std::vector<std::byte> bytes{frame.begin(), frame.end()};
            if(lost) {
                ++tally_.lost;
            } else if(corrupt && !bytes.empty()) {
                ++tally_.corrupted;
                flip(bytes, bit);
            }
            if(!lost && late) { ++tally_.reordered; }
            if(!lost && twice) { ++tally_.duplicated; }
            onMedium_.push_back(
              {.extra = extraDelay(spread, !lost && late), .lost = lost, .twice = !lost && twice});
            spec_.medium->submit(spec_.mediumSide, sinceEpoch(now), std::move(bytes));
            return;
        }

        // The wire and the queue before it. A frame that is lost further on has still taken its time on the wire.
        auto leaves = sinceEpoch(now);
        if(spec_.byteTime.count() != 0) {
            while(!departures_.empty() && departures_.front() <= leaves) {
                departures_.pop_front();
            }
            if(spec_.queueFrames != 0 && departures_.size() >= spec_.queueFrames) {
                ++tally_.queueDrops;
                return;
            }
            leaves      = std::max(leaves, wireFreeAt_)
                        + spec_.byteTime * static_cast<std::chrono::nanoseconds::rep>(frame.size());
            wireFreeAt_ = leaves;
            departures_.push_back(leaves);
        }

        if(lost) {
            ++tally_.lost;
            return;
        }

        std::vector<std::byte> bytes{frame.begin(), frame.end()};
        if(corrupt && !bytes.empty()) {
            ++tally_.corrupted;
            flip(bytes, bit);
        }

        if(late) { ++tally_.reordered; }
        auto due = leaves + extraDelay(spread, late);
        if(spec_.inOrder) { due = lastDue_ = std::max(due, lastDue_); }
        if(twice) {
            ++tally_.duplicated;
            hold(std::vector<std::byte>{bytes}, due);   // the second one is a copy
        }
        hold(std::move(bytes), due);
    }

    // Every frame whose time has come, in the order they arrive: by time, and frames of the same instant in the
    // order they entered.
    template<typename Sink>
    void deliver(time_point now,
                 Sink&&     sink) {
        auto const at = sinceEpoch(now);
        if(spec_.medium != nullptr) {
            spec_.medium->through(
              spec_.mediumSide,
              at,
              [&](std::span<std::byte const> frame, std::chrono::nanoseconds end) {
                  Fate const fate = onMedium_.front();
                  onMedium_.pop_front();
                  if(fate.lost) { return; }
                  if(fate.twice) {
                      hold(std::vector<std::byte>{frame.begin(), frame.end()}, end + fate.extra);
                  }
                  hold(std::vector<std::byte>{frame.begin(), frame.end()}, end + fate.extra);
              });
        }
        while(!held_.empty() && held_.front().due <= at) {
            std::ranges::pop_heap(held_, later);
            auto frame = std::move(held_.back());
            held_.pop_back();
            ++tally_.delivered;
            sink(std::span<std::byte const>{frame.bytes});
        }
    }

private:
    // What became of a frame handed to the medium, for when it is through.
    struct Fate {
        std::chrono::nanoseconds extra{};   // delay, jitter, a hold for reordering
        bool                     lost{};
        bool                     twice{};
    };

    // One bit of the frame flipped, each as likely.
    static void flip(std::vector<std::byte>& bytes,
                     std::uint32_t           bit) {
        auto const position = (std::uint64_t{bit} * (bytes.size() * 8U)) >> 32;
        bytes[static_cast<std::size_t>(position / 8U)] ^= std::byte{1} << (position % 8U);
    }

    // What a frame takes after it left: the delay, its part of the jitter, and the hold of one held back.
    [[nodiscard]] std::chrono::nanoseconds extraDelay(std::uint32_t spread,
                                                      bool          late) const {
        auto extra = std::chrono::nanoseconds{spec_.delay};
        extra += std::chrono::nanoseconds{static_cast<std::chrono::nanoseconds::rep>(
          (static_cast<std::uint64_t>(std::chrono::nanoseconds{spec_.jitter}.count()) * spread)
          >> 32)};
        if(late) { extra += spec_.reorderHold; }
        return extra;
    }

    struct Held {
        std::chrono::nanoseconds due{};
        std::uint64_t            entered{};
        std::vector<std::byte>   bytes{};
    };

    // The heap's order: the frame that arrives last is the least.
    [[nodiscard]] static bool later(Held const& a,
                                    Held const& b) {
        return a.due != b.due ? a.due > b.due : a.entered > b.entered;
    }

    [[nodiscard]] static std::chrono::nanoseconds sinceEpoch(time_point at) {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(at.time_since_epoch());
    }

    void hold(std::vector<std::byte>&& bytes,
              std::chrono::nanoseconds due) {
        held_.push_back(Held{.due = due, .entered = entered_++, .bytes = std::move(bytes)});
        std::ranges::push_heap(held_, later);
    }

    ImpairmentSpec                       spec_{};
    Tally                                tally_{};
    std::vector<Held>                    held_{};
    std::deque<std::chrono::nanoseconds> departures_{};
    std::deque<Fate>                     onMedium_{};   // the frames on the medium, in order
    std::chrono::nanoseconds             wireFreeAt_{0};
    std::chrono::nanoseconds             lastDue_{0};   // of a wire that keeps the order (inOrder)
    std::uint64_t                        entered_{0};
};

}   // namespace NetSim

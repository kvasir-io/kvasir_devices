#pragma once
// Instant: a point in time that may not be set.
//
// A timer is an instant, and most timers are not running most of the time. "Not running" used to be written as the
// clock's epoch - `time_point{}` - and asked as `at != time_point{} && now >= at`. That makes the epoch an instant
// no timer can have: one that falls due exactly then reads as "not set". No device meets it (its clock has run for
// a moment before the first frame arrives); every test does, because a test clock starts at its epoch - an
// acknowledgement that was owed at that instant was one the stack never sent, and tests were written around it.
//
// Instant keeps "not set" out of the values a timer can have - it is the far end of the clock, an instant no clock
// reaches - and each use says which question it asks: set(), reached(now), at(). The size is the time point's.

namespace Kvasir::Net {

template<typename Clock>
class Instant {
public:
    using time_point = typename Clock::time_point;

    // Not set.
    constexpr Instant() = default;

    // Set to `at`. Implicit on purpose: `deadline = now + delay` is how a timer is armed.
    constexpr Instant(time_point at) : at_{at} {}

    constexpr void clear() { at_ = never; }

    [[nodiscard]] constexpr bool set() const { return at_ != never; }

    // Set, and `now` is not before it.
    [[nodiscard]] constexpr bool reached(time_point now) const {
        return at_ != never && now >= at_;
    }

    // The time point. Only for one that is set().
    [[nodiscard]] constexpr time_point at() const { return at_; }

    friend constexpr bool operator==(Instant const&,
                                     Instant const&) = default;

private:
    static constexpr time_point never = time_point::max();

    time_point at_{never};
};

}   // namespace Kvasir::Net

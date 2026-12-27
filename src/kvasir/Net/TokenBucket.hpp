#pragma once
#include "kvasir/Net/Durations.hpp"

#include <chrono>
#include <cstdint>
#include <ratio>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// A rate limiter for packets the stack emits *in response to* something a
// remote peer sent.
//
// Every such reply is an amplification lever: one forged packet in, one packet
// out, with the attacker choosing both the rate and - by spoofing the source -
// the victim. ICMP echo replies and TCP challenge ACKs are the two classic
// examples, and both are required by their RFCs to be rate limited (RFC 4443
// section 2.4(f), RFC 5961 section 7).
//
// Refill is computed from elapsed time rather than a periodic tick, so this
// costs nothing when idle and needs no timer of its own.
// ---------------------------------------------------------------------------

template<typename Clock, typename Per = std::chrono::seconds>
class TokenBucket {
    static_assert(std::ratio_greater_equal_v<typename Per::period,
                                             std::milli>,
                  "the bucket counts in milliseconds: a period of at least one");

public:
    using time_point = typename Clock::time_point;

    // Full at the start: `rate.count` tokens, the burst size, earned back
    // over one Per.
    explicit constexpr TokenBucket(Rate<Per> rate)
      : capacity_{rate.count}
      , tokens_{rate.count} {}

    // True if this event may produce a packet, consuming a token. False when
    // the budget is exhausted - the caller must then DROP the reply, not queue
    // it: queueing turns a rate limit into a delay and the amplification is
    // back.
    [[nodiscard]] bool allow(time_point now) {
        refill(now);
        if(tokens_ == 0) { return false; }
        --tokens_;
        return true;
    }

    [[nodiscard]] constexpr std::uint16_t available() const { return tokens_; }

private:
    void refill(time_point now) {
        if(!started_) {
            started_ = true;
            filled_  = now;
        }
        auto const elapsed
          = std::chrono::duration_cast<std::chrono::milliseconds>(now - filled_).count();
        if(elapsed <= 0) { return; }
        // capacity tokens per Per, integer maths only.
        constexpr auto per = static_cast<std::uint64_t>(std::chrono::milliseconds{Per{1}}.count());
        auto const     earned
          = static_cast<std::uint64_t>(elapsed) * static_cast<std::uint64_t>(capacity_) / per;
        if(earned == 0) { return; }
        auto const grown = static_cast<std::uint64_t>(tokens_) + earned;
        tokens_          = static_cast<std::uint16_t>(grown > capacity_ ? capacity_ : grown);
        filled_          = now;
    }

    std::uint16_t capacity_{};
    std::uint16_t tokens_{};
    time_point    filled_{};
    bool          started_{false};
};

}   // namespace Kvasir::Net

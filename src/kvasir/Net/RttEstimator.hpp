#pragma once
// Round-trip time estimator and retransmission timeout, per RFC 6298.
//
// Kept as its own value type rather than as fields on a connection: it is a
// pure function of the samples fed to it, which makes it directly testable
// and reusable by anything else that needs an adaptive timeout.
//
// The arithmetic is the classic scaled-integer form - SRTT is held times 8
// and RTTVAR times 4, as counts of eighths and quarters of a millisecond - so
// the whole estimator runs in integer arithmetic with no division beyond
// shifts, and no floating point anywhere near an interrupt-adjacent code path.
// Every time in and out is a 32-bit millisecond duration (Millis32).
//
// The caller is responsible for Karn's algorithm: never feed a sample that
// was measured across a retransmission, because an ACK for a resent segment
// is ambiguous about which copy it acknowledges.

#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Hot.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <ratio>

namespace Kvasir::Net {

class RttEstimator {
public:
    // Feed one measured round trip.
    [[NET_WARM]]
    constexpr void sample(Millis32 roundTrip) {
        // A sub-millisecond round trip measures as 0. Treat it as 1 so the
        // variance term cannot collapse the timeout onto the floor from a
        // single very fast sample.
        auto const measured = static_cast<std::int32_t>(std::max(roundTrip, Millis32{1}).count());

        if(!valid_) {
            // RFC 6298 2.2: SRTT = R, RTTVAR = R / 2.
            srtt_   = Eighths{static_cast<std::uint32_t>(measured) * 8};
            rttvar_ = Quarters{static_cast<std::uint32_t>(measured) * 2};   // (R / 2) * 4
            valid_  = true;
            return;
        }

        // RFC 6298 2.3, in the order the RFC specifies: RTTVAR is updated
        // from the *old* SRTT, then SRTT moves.
        //   RTTVAR = 3/4 * RTTVAR + 1/4 * |SRTT - R|
        //   SRTT   = 7/8 * SRTT   + 1/8 * R
        // An error of E milliseconds added to the count of eighths moves SRTT
        // by E / 8; added to the count of quarters it moves RTTVAR by E / 4.
        std::int32_t error = measured - static_cast<std::int32_t>(smoothed().count());
        srtt_
          = Eighths{static_cast<std::uint32_t>(static_cast<std::int32_t>(srtt_.count()) + error)};
        bool const fell = error < 0;
        if(fell) { error = -error; }
        error -= static_cast<std::int32_t>(variation().count());
        // Except where the round trip FELL and RTTVAR would grow: then it grows at an eighth of the gain, 1/32
        // of |SRTT - R| - RTTVAR, as Linux v6.12 tcp_rtt_estimator (net/ipv4/tcp_input.c) has it ("if (m < 0) ...
        // if (m > 0) m >>= 3": "Eifel blocks mdev updates when rtt decreases ... we use finer gain for mdev in
        // this case"). By the formula alone a shorter round trip after a long first sample - a handshake that
        // waited, a segment that sat in a queue - raised the RTO it should lower. Only that much of Linux:
        // RTTVAR is RFC 6298's, not its per-window maximum (mdev_max, rttvar_us).
        if(fell && error > 0) { error /= 8; }
        rttvar_ = Quarters{
          static_cast<std::uint32_t>(static_cast<std::int32_t>(rttvar_.count()) + error)};
    }

    [[nodiscard]] constexpr bool valid() const { return valid_; }

    // RFC 6298 (5.7): "If the timer expires awaiting the ACK of a SYN segment and the TCP implementation is using
    // an RTO less than 3 seconds, the RTO MUST be re-initialized to 3 seconds when data transmission begins (i.e.,
    // after the three-way handshake completes)." Said by the handshake that completes after its SYN or SYN-ACK went
    // again on the timer; until the first sample the timeout is then at least that (Linux v6.12: tcp_init_metrics,
    // net/ipv4/tcp_metrics.c, TCP_TIMEOUT_FALLBACK where the handshake gave no sample).
    static constexpr Millis32 afterHandshakeTimeout{3000};

    constexpr void handshakeTimedOut() { handshakeTimedOut_ = true; }

    // SRTT + 4 * RTTVAR, clamped into [minimum, maximum]; `margin` is the least
    // that is added to SRTT, however steady the round trip. Before the first
    // sample there is nothing to derive a timeout from, so `fallback` stands -
    // 3 s at least after a handshake that timed out (5.7), at most `maximum`.
    [[NET_WARM]] [[nodiscard]] constexpr Millis32 timeout(Millis32 minimum,
                                                          Millis32 maximum,
                                                          Millis32 fallback,
                                                          Millis32 margin = Millis32{0}) const {
        if(!valid_) {
            return handshakeTimedOut_ ? std::min(std::max(fallback, afterHandshakeTimeout), maximum)
                                      : fallback;
        }
        // 4 * RTTVAR in milliseconds is RTTVAR's count of quarter
        // milliseconds, so this is SRTT + 4*RTTVAR exactly.
        Millis32 const rto = smoothed() + std::max(margin, Millis32{rttvar_.count()});
        return std::clamp(rto, minimum, maximum);
    }

    // Smoothed round trip, for diagnostics.
    [[nodiscard]] constexpr Millis32 smoothed() const {
        return std::chrono::duration_cast<Millis32>(srtt_);
    }

    [[nodiscard]] constexpr Millis32 variation() const {
        return std::chrono::duration_cast<Millis32>(rttvar_);
    }

    constexpr void reset() {
        srtt_              = Eighths{};
        rttvar_            = Quarters{};
        valid_             = false;
        handshakeTimedOut_ = false;
    }

private:
    // The scaled state, its scale in the unit: SRTT counted in eighths of a
    // millisecond is SRTT * 8, RTTVAR in quarters is RTTVAR * 4.
    using Eighths  = std::chrono::duration<std::uint32_t, std::ratio<1, 8000>>;
    using Quarters = std::chrono::duration<std::uint32_t, std::ratio<1, 4000>>;

    Eighths  srtt_{};
    Quarters rttvar_{};
    bool     valid_{false};
    bool     handshakeTimedOut_{false};   // (5.7), until the first sample
};

}   // namespace Kvasir::Net

#pragma once
// The stack's 32-bit durations, and a rate.
//
// Millis32 / Seconds32: a length of time the stack keeps per connection, per address, per lease or per cache
// entry. std::chrono::milliseconds and std::chrono::seconds hold an int64 - twice the bytes, and 8-byte aligned, so
// they also pad the small fields around them - for values that never need the range: an RTO stops at seconds, and a
// lifetime or lease on the wire is 32 bits of seconds already. Both convert from and compare with the standard ones
// as they are; `now + Millis32{...}` is a Clock::time_point. A deadline stays a time_point - these are lengths.
//
// Millis32 is the same type as Kvasir::Millis32 (kvasir/Devices/Duration.hpp); it is spelled here again because the
// stack's core depends on the standard library only.

#include <chrono>
#include <cstdint>

namespace Kvasir::Net {

using Millis32  = std::chrono::duration<std::uint32_t, std::milli>;
using Seconds32 = std::chrono::duration<std::uint32_t>;

// So many events in so long: `count` every one `Per`. What a TokenBucket (TokenBucket.hpp) is built from - `count`
// is the largest burst it lets through, and it earns that many back over one Per. A count of 0 allows nothing. The
// period is in the type, not a member: the bucket then divides by a constant (a member period cost 72-80 bytes of
// code in each net image measured, Cortex-M0+ and M33 - a runtime 64-bit division in every bucket's refill).
template<typename Per = std::chrono::seconds>
struct Rate {
    using per = Per;
    std::uint16_t count{};
};

}   // namespace Kvasir::Net

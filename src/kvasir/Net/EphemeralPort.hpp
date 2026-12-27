#pragma once
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <chrono>
#include <concepts>
#include <cstdint>
#include <utility>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// Choosing a local port nobody can guess (RFC 6056), for UDP and for TCP.
//
// `udpBind(0)` does not mean "pick one for me" - it binds port zero, which is
// not a usable source port. Clients that need a local port therefore have to
// choose one, and the choice matters beyond mere availability: for any
// request/response protocol over UDP, the source port is half of the entropy an
// off-path attacker has to guess in order to forge a reply. DNS is the famous
// case (a fixed source port leaves only the 16-bit transaction ID, which a
// flood of guesses beats in seconds), but the same is true of SNTP.
//
// So the port comes from the same secret that keys the TCP sequence numbers
// (Isn.hpp): SipHash-2-4 of the clock and a per-protocol salt under the
// stack's 128-bit key - RFC 6056 section 3.3.1's "simple port randomization",
// with the PRF output as the random number.
//
// TCP needs exactly the same thing for the local port of an outbound
// connection, and for exactly the same reason - a port that is a counter puts
// the four-tuple entropy far below what the keyed ISN assumes - so the range,
// the derivation and the bounded walk live here once and both transports call
// in. Two copies of this drifted apart in range and in attempt count while
// each comment claimed to describe the other.
// ---------------------------------------------------------------------------

// The dynamic/private range (RFC 6335 section 6 starts it at 49152), stopping
// where Linux stops its own: above 60999 sit ports that other software claims
// by convention, and a client has no reason to reach for them.
inline constexpr std::uint16_t ephemeralPortLow   = 49152;
inline constexpr std::uint16_t ephemeralPortHigh  = 60999;
inline constexpr std::uint16_t ephemeralPortCount = ephemeralPortHigh - ephemeralPortLow + 1;

// Keyed candidates tried before giving up. Bounded because the caller is in a
// poll loop: the answer has to arrive this pass or not at all.
inline constexpr std::uint16_t ephemeralAttempts = 16;

// RFC 6056: derive a candidate from the secret, the clock and a per-protocol
// salt, then walk forward from it to the first port the caller says is free.
// Returns 0 - not a usable source port - when every candidate collided.
template<std::predicate<std::uint16_t> InUse>
[[nodiscard]] std::uint16_t pickEphemeralPort(SecretKey                 key,
                                              std::chrono::microseconds clock,
                                              std::uint32_t             salt,
                                              InUse const&              inUse) {
    auto const mixed = keyedDraw(key, clock, static_cast<std::uint64_t>(salt) << 32);
    for(std::uint16_t attempt = 0; attempt < ephemeralAttempts; ++attempt) {
        auto const candidate = static_cast<std::uint16_t>(
          ephemeralPortLow
          + ((static_cast<std::uint32_t>(mixed >> 19) + attempt) % ephemeralPortCount));
        if(!inUse(candidate)) { return candidate; }
    }
    return 0;
}

// The same, with a linear fallback for a caller that must produce a port
// rather than report failure. `cursor` carries the walk's position between
// calls; it ends on whatever it stopped at, which is the port returned.
template<std::predicate<std::uint16_t> InUse>
[[nodiscard]] std::uint16_t pickEphemeralPort(SecretKey                 key,
                                              std::chrono::microseconds clock,
                                              std::uint32_t             salt,
                                              std::uint16_t&            cursor,
                                              InUse const&              inUse) {
    auto const keyed = pickEphemeralPort(key, clock, salt, inUse);
    if(keyed != 0) { return keyed; }
    for(std::uint16_t attempt = 0; attempt < ephemeralPortCount; ++attempt) {
        cursor = (cursor >= ephemeralPortHigh) ? ephemeralPortLow
                                               : static_cast<std::uint16_t>(cursor + 1);
        if(!inUse(cursor)) { return cursor; }
    }
    return cursor;
}

// Open a UDP socket on such a port. No linear fallback: for UDP "in use" can
// only be asked by binding, and a socket table that is momentarily full would
// turn the walk into twelve thousand failed binds inside one poll pass. An
// empty handle means "retry next pass", which is what every caller already
// does.
// The clock is the stack's own: the seed wants the same time source the
// stack's other secrets use, and no caller has a better one (the `now` this
// used to take was Clock::now() at every call site; see Tick.hpp).
template<typename Stack>
[[nodiscard]] auto openEphemeralUdp(Stack&        stack,
                                    std::uint16_t salt = 0) {
    auto const clock = std::chrono::duration_cast<std::chrono::microseconds>(
      Stack::Clock::now().time_since_epoch());

    auto socket = decltype(stack.openUdp(std::uint16_t{0}, PortClass::service)){};
    static_cast<void>(
      pickEphemeralPort(stack.host.secret, clock, salt, [&](std::uint16_t candidate) {
          // DNS and SNTP are the callers:
          // one question, one answer.
          socket = stack.openUdp(candidate, PortClass::service);
          return !socket;
      }));
    return socket;
}

}   // namespace Kvasir::Net

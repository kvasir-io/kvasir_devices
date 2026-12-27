# RttEstimator.hpp + TokenBucket.hpp

## Purpose

Two small value types that decide *when* the stack is allowed to send something. They are
unrelated protocols and one page because they are the same shape: a few words of state, no
timer of their own, and a single question answered on demand.

`RttEstimator` answers "how long should I wait before assuming this segment was lost?"
`TokenBucket` answers "am I allowed to send one more reply to this peer?"

## Key types / API

### RttEstimator

RFC 6298, in the classic scaled-integer form — SRTT held times 8, RTTVAR times 4, as counts of
eighths and quarters of a millisecond — so the whole estimator runs in integer arithmetic with
no division beyond shifts and no floating point anywhere near an interrupt-adjacent path. Every
time in and out is a `Millis32` (`Durations.hpp`: 32-bit milliseconds).

| Member | Meaning |
|---|---|
| `void sample(Millis32 roundTrip)` | one round trip: RFC 6298 2.2, 2.3; RTTVAR damped on a fall ([Tcp](Tcp.md)) |
| `bool valid()` | whether any sample has been taken |
| `Millis32 timeout(Millis32 minimum, Millis32 maximum, Millis32 fallback, Millis32 margin = 0) const` | the retransmission timeout, SRTT + max(`margin`, 4 x RTTVAR) clamped into [minimum, maximum], or `fallback` before the first sample (at least `afterHandshakeTimeout`, 3 s, after `handshakeTimedOut()`) |
| `void handshakeTimedOut()` | the SYN or SYN-ACK was sent again on its timer and no sample came: RFC 6298 (5.7) |
| `Millis32 smoothed()` / `variation()` | the two state variables, unscaled, for reporting |
| `void reset()` | forget everything, e.g. after a route change |

### TokenBucket&lt;Clock&gt;

| Member | Meaning |
|---|---|
| `explicit TokenBucket(Rate<Per> rate)` | `TokenBucket<Clock, Per = std::chrono::seconds>`: `rate.count` is the burst size, earned back over one `Per` (`Rate`: Durations.hpp; the period is in the type, so the refill divides by a constant) |
| `bool allow(time_point now)` | spend a token; false when the budget is gone |
| `std::uint16_t available() const` | tokens left |

## How to use it

```cpp
if(!ip.replyBudget.allow(now)) { return; }   // over budget: drop, do not answer
```

The estimator is owned per connection; the bucket is owned per IP layer and shared by every
path that answers a peer.

## Invariants & gotchas

- **Karn's algorithm is the caller's job.** Never feed `sample()` a round trip measured across
  a retransmission — an ACK for a resent segment is ambiguous about which copy it
  acknowledges. `Tcp.hpp` prefers a timestamp echo, which is unambiguous, and falls back to a
  Karn-limited sampler for peers that do not carry the option.
- A sub-millisecond round trip measures as 0. It is treated as 1 so the variance term cannot
  collapse the timeout onto its floor from a single fast sample.
- **Every reply the stack emits in response to a peer is an amplification lever**: one forged
  packet in, one out, with the attacker choosing the rate and — by spoofing the source — the
  victim. RFC 4443 §2.4(f) and RFC 5961 §7 require the limit. Paths that draw on the bucket
  include ICMP and ICMPv6 echo, TCP challenge ACKs, and path-MTU processing.
- Refill is computed from elapsed time rather than a periodic tick, so an idle bucket costs
  nothing and needs no timer.
- The bucket is shared, so a flood on one path spends the budget for the others. That is
  deliberate — the budget bounds what the *device* emits — but it means a test that drains it
  will see an unrelated path go quiet.

## Known limitations

- One global rate per IP layer, not per peer. A per-peer bucket would need per-peer state,
  which is exactly what an attacker with spoofed sources would exhaust.
- `RttEstimator` has no minimum-RTO clamp of its own; that floor lives in `TcpCongestion.hpp`
  (`rtoFromEstimate`) alongside the other timer policy.

## See also

- [Tcp](Tcp.md) — retransmission timing and challenge ACKs
- [Icmp](Icmp.md), [Security](Security.md) — the reply paths that draw on the budget
- `test/net/test_rate_limit.cpp`, `test/net/test_tcp_recovery.cpp`

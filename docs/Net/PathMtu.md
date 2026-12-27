# PathMtuCache.hpp

## Purpose

The path MTU learned per destination, shared by both IP layers: IPv4 (RFC 1191, fed by ICMP
Fragmentation Needed) and IPv6 (RFC 8201, fed by ICMPv6 Packet Too Big). Every datagram leaves
with DF set (IPv4) or is never fragmented by a router (IPv6), so a datagram larger than some hop
is dropped there and the ICMP error is the only word of it. Without a cache, everything but the
one TCP connection the error quotes is black-holed toward that destination for good.

One template serves both families. An IPv6 layer without the cache sends at `Traits::ipMtu`
whatever comes back, its Packet Too Big parser telling only TCP; sharing the template is what
keeps the two families from drifting apart.

## Key types / API

```cpp
template<std::equality_comparable Addr, ClockLike Clock,
         std::uint16_t MinMtu, std::uint16_t MaxMtu, std::size_t Entries = 4>
struct PathMtuCache {
    static constexpr std::chrono::minutes lifetime{10};
    void        learn(Addr const& dst, std::uint16_t mtu, time_point now);
    std::size_t mtuFor(Addr const& dst, time_point now) const;   // always inlined
};
```

| Member | Meaning |
|---|---|
| `learn(dst, mtu, now)` | clamp `mtu` to [`floorMtu`, `MaxMtu`] and store it for `dst` for `lifetime` — unless a live entry for `dst` is already at or below it: a report never raises a live estimate (RFC 1191 section 3, RFC 8201 section 4), and does not refresh its lifetime either. Slot: the entry for `dst`, else a free or expired one, else the first |
| `mtuFor(dst, now)` | the live learned MTU for `dst`, else `MaxMtu` (the link's) |
| `floorMtu` | `min(MinMtu, MaxMtu)`: the family floor, or the link's MTU on a link narrower than that |

The layers instantiate it as `pathMtu`, with `Traits::ipMtu` as `MaxMtu`:

| Layer | Floor | Fed by | Payload limit |
|---|---|---|---|
| `Ipv4Layer` | 576 (RFC 1122 section 3.3.3) | `icmpOnReceive` → `onPathMtuReport` → `learnPathMtu` | `payloadLimit(dst, now)` = `mtu - 20`; fragments of `limit & ~7` |
| `Ipv6Layer` | 1280 (RFC 8200 section 5, RFC 8201 section 4) | `icmpv6OnReceive` → `onPathMtuReport` → `learnPathMtu` | `payloadLimit(dst, now)` = `mtu - 40`; fragments of `(limit - 8) & ~7` |

## Invariants & gotchas

- **`mtuFor` is on every zero-copy send** (each UDP datagram), so it and both layers'
  `payloadLimit` are `[[gnu::always_inline]]`: at -Oz on the RP2350 one out-of-line call on that
  path measured 5 % of UDP throughput (see `Ipv4Layer::writeHeaders`).
- **Every quoted protocol teaches it - a TCP quote only once TCP takes it.** The path MTU belongs to
  the destination; a UDP sender is the one with no other way to adapt. A TCP quote goes to
  `Tcp::onPathMtu` first, and this cache learns from it only if that accepts it: the quote names a
  connection and its sequence number lies in what is in flight, SND.UNA =< SEG.SEQ < SND.NXT (RFC
  5927 section 4.1; Linux v6.12 `tcp_v4_err` / `tcp_v6_err` update the route only after their own
  window check, `between(seq, snd_una, snd_nxt)`, which takes SND.NXT itself too; the RFC's `<` is
  kept here). A report quoting no connection, or a segment at or past SND.NXT or already
  acknowledged, is a guess or stale and teaches nothing: learned all the same, it
  fragmented every datagram to that host and capped every connection to it for ten minutes
  (test_icmp_path_mtu, test_icmpv6). A quote that TCP takes but that asks no smaller segment of the
  connection is still learned here. TCP ends a fast recovery that is under way (its repairs were of
  the old size: counted as in the network they filled the window of one segment until the timer ran
  out), rewinds `sndNxt` to `sndUna` to resend at the new size and
  keeps the old `sndNxt` as `sndMax`: the peer's ACK for
  what had already arrived lands above the rewound `sndNxt`, and ACKs are judged against the
  higher of the two (`Tcp::highestSent`). Judged against the rewound `sndNxt` alone, that ACK
  would draw a challenge ACK and be dropped with its data, and the connection would stall
  (test_icmp_path_mtu).
  In SYN-SENT and SYN-RECEIVED nothing is rewound - only the SYN is in flight, without data:
  taken back, `sndNxt` stood on the SYN's own number and the first data went out there, every
  octet one early (Linux's tcp_simple_retransmit marks lost only what is longer than the new
  segment size, which a SYN without data never is).
- **TCP follows it, for every connection to that host** (RFC 1191 section 6.4): `Tcp::pathMss` caps the
  segment size of a connection being opened, and `revision`, counted up by every `learn` that stored
  something, tells `Tcp::followPathMtu` to cap the open ones on its next service pass. Without that only
  the quoted connection shrinks; each full segment of the others goes out in fragments until the entry
  ages out, and one fragment lost is the segment lost. What a SYN offers stays the link's size: it is
  about what we take (test_tcp_link_mtu).
- **The quote must be ours.** Both ICMP parsers check that the quoted datagram's source is our
  address and that the report came to our unicast address before anything is learned
  ([Icmp](Icmp.md)); a report of 0 (IPv4: a router that predates the field) is not learned.
- **An entry ages out after ten minutes**, the timer RFC 1191 section 3 and RFC 8201 section 4
  recommend before trying a larger path MTU again; there is no probing beyond that.

## Known limitations

- RFC 8201 section 4 says a Packet Too Big below 1280 must be discarded; the cache (like
  `Tcp::onPathMtu`) clamps it to 1280 instead.
- Four entries; when all are live, the first is overwritten, not the oldest.

## See also

- [Ipv4](Ipv4.md), [Ipv6](Ipv6.md) — the two instantiations
- [Icmp](Icmp.md) — `onPathMtuReport`, the one report handler both parsers end in
- `test/net/test_icmp_path_mtu.cpp` (v4), `test/net/test_icmpv6.cpp` (v6), `test/net/test_tcp_link_mtu.cpp` (TCP)

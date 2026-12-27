# NeighborCache.hpp

## Purpose

`NeighborCache` holds the half of ARP (IPv4) and Neighbor Discovery (IPv6) that
has nothing to do with either protocol's wire format: turning a next-hop
address into a link-layer address, and parking the frames that cannot leave
until that mapping exists. Both protocols answer the same question — "which MAC
goes in front of this frame?" — with the same machinery: a small expiring
cache, a parking area, and a retry timer that keeps asking until an answer
arrives or the attempt budget runs out. Only the address family, the
sizing/timing knobs and the message that asks differ, so those become template
parameters and the rest is written once instead of twice.

The "ask" is a CRTP hook rather than a callback: a resolver derives from
`NeighborCache` and supplies `solicitNeighbor(Address)`. Nothing is
type-erased, no function pointer is stored, and the call inlines like a direct
one.

## Key types / API

```cpp
template<typename P>
concept NeighborPolicyLike = requires {
    { P::CacheEntries }  -> std::convertible_to<std::size_t>;
    { P::PendingFrames } -> std::convertible_to<std::size_t>;
    { P::EntryTtl }      -> std::convertible_to<std::chrono::milliseconds>;
    { P::RetryInterval } -> std::convertible_to<std::chrono::milliseconds>;
    { P::MaxRetries }    -> std::convertible_to<std::uint8_t>;
};

template<typename Resolver, std::equality_comparable Address,
         ClockLike Clock, NetTraitsLike Traits, NeighborPolicyLike Policy>
struct NeighborCache {
    struct Entry {
        Address        address{};
        MacAddress     hardwareAddress{};
        Instant<Clock> expiry{};   // not set: the slot never held a neighbour
        bool           valid{false};
    };
    struct Pending {
        Address                               nexthop{};
        std::array<std::byte, Traits::ethMtu> frame{};   // dst MAC is a placeholder
        std::uint16_t                         len{};
        time_point                            nextRetry{};
        std::uint8_t                          retries{};
        bool                                  used{false};
    };

    std::array<Entry, Policy::CacheEntries>    cache{};
    std::array<Pending, Policy::PendingFrames> pending{};

    explicit NeighborCache(HostContext<Traits>& h);

    std::optional<MacAddress> lookup(Address a) const;
    void insert(Address a, MacAddress mac, time_point now);
    void learn(Address a, MacAddress mac, time_point now);   // insert + flushPending
    void flushPending(Address a, MacAddress mac);

    Dispatch sendResolved(Address nexthop, std::span<std::byte> frame, time_point now);
    Dispatch sendResolved(Address nexthop, Packet<Traits> frame, time_point now);

    void service(time_point now);
    HostContext<Traits>& host() const;
};
```

The derived resolver must provide `bool solicitNeighbor(Address)` and `bool
probeNeighbor(Address, MacAddress const&)`; both say whether the link took the
question ("A question the link refuses" below). The name
differs from the private forwarder `solicit()` on purpose: a resolver that
forgets the hook fails to compile instead of recursing into the base through an
inherited name.

The two instantiations, with their policies:

| | Address | Policy | Solicitation |
|---|---|---|---|
| `ArpResolver` ([Arp.md](Arp.md)) | `Ipv4Address` | `ArpNeighborPolicy<Traits>` → `Arp*` traits | ARP request |
| `NdpResolver` ([Ipv6.md](Ipv6.md)) | `Ipv6Address` | `NdpNeighborPolicy<Traits>` → `Ndp*` traits | ICMPv6 Neighbor Solicitation |

## Data flow

### Transmit (the resolution path)

1. `Ipv4Layer::send` / `Ipv6Layer::send` build a complete Ethernet frame whose
   first six bytes are a placeholder destination MAC, and call
   `sendResolved(nextHop(dst), …, now)`.
2. **Cache hit** — the MAC is copied over the placeholder and the frame goes
   straight to `host().sendFrame(...)` (span overload) or
   `host().sendPacket(std::move(frame))` (zero-copy overload): `Dispatch::sent`,
   or `Dispatch::refused` when the driver did not take it (a full TX staging
   ring).
3. **Cache miss** — `park()` copies the frame into a free `Pending` slot (or,
   if none is free, over `pending[0]`), sets `retries = 1` because the
   solicitation about to be sent counts as the first attempt, arms
   `nextRetry = now + Policy::RetryInterval`, then `solicit(nexthop, now)`
   emits the protocol's request - unless the limit below holds it back - and
   `sendResolved` returns `Dispatch::parked`; `Dispatch::refused` when there
   was no packet to copy the frame into or no place outside the pool's receive
   reserve for it to wait in (`mayPark`), the request going out all the same.
4. The caller treats `refused` as "not sent" and retries at its own layer —
   TCP does, UDP does not - and `parked` as sent: the frame leaves with the
   answer, and one dropped later (the questions run out, a full parking area)
   is lost as on the wire, which TCP's retransmission timer covers. Linux
   v6.12 does the same: __neigh_event_send queues the skb on an INCOMPLETE
   neighbour and neigh_resolve_output returns 0 for it
   (net/core/neighbour.c). It used to be one `false` for both, and TCP built
   the same segment again on every pass, each copy parked beside the last and
   all of them let go at once by the answer. `Dispatch` (Host.hpp) is what
   every send of the IP layers returns.

### Learning and release

`learn(address, mac, now)` is called by the protocol layer when a neighbor
announces itself (ARP sender fields, NDP link-layer options). It `insert`s the
mapping and then `flushPending`s: every parked frame whose `nexthop` matches
gets the MAC patched in and is sent, and its slot is freed - in the order the
frames were parked (`Pending::order`), not the order of their slots: a slot
freed by another neighbour's answer takes the next frame, which then sits ahead
of older ones, and two SYN-ACKs of one handshake once left newest first, their
timestamps going back (RFC 7323 section 5.4). Linux sends its `arp_queue` in
order too (v6.12 `net/core/neighbour.c`, `__neigh_event_send` and
`__neigh_update`). `service()` releases a frame whose neighbour it finds
resolved the same way, with every other frame for it.

`insert` prefers an existing entry for the same address, then any invalid slot,
and only then evicts — the entry closest to expiry.

### Periodic service

`service(now)`, driven from `NetStack::serviceSlow`:

1. Ask what the link has refused (`Solicitation::owed`).
2. Probe the neighbours that are due, invalidate every cache entry whose
   `expiry` is reached (`expiry.reached(now)`).
3. For each parked frame: if its next hop resolved in the meantime, patch and
   send it. Otherwise, once `nextRetry` passes, either give up (when `retries
   >= Policy::MaxRetries`, freeing the slot and dropping the frame) or send
   another solicitation (through the same limit) and re-arm the timer.

### Neighbour unreachability detection

With `Policy::reachability` (`Traits::neighborReachability`, on by default) the cache does
what RFC 4861 section 7.3 asks of IPv6 - and for ARP what RFC 1122 section 2.3.2.1 calls the
unicast poll - in the one place both families share:

| state (section 7.3.2) | here | what happens |
|---|---|---|
| REACHABLE | `reach.reachableUntil` ahead | frames go out, nothing is asked |
| STALE | not set, or past | frames go out; the first one arms a probe |
| DELAY | `reach.probeAt` set, `probes == 0` | `Policy::delayFirstProbe` (5 s) for a confirmation from above to arrive |
| PROBE | `probes > 0` | a unicast probe every `retryInterval` (1 s), `Policy::maxProbes` (3) of them |

A **confirmation** is an answer to what we asked - a question or a probe (`learn`, when the
address was asked for within the last `retryInterval`, or a probe of the entry went out within
it: `probing`, PROBE with the next probe still ahead) - that says it is one (`answer`: an ARP
reply to our address, a Neighbor Advertisement with the Solicited flag) - or advice from above:
`confirm(address, now)`, which TCP gives through `L3::confirmReachable(remote, now)` for the
next hop towards its peer whenever an acknowledgement advances, once a second a connection
(section 7.3.1: "receipt of a (new) acknowledgment indicates that previously sent data
reached the peer"). The neighbour's own question to us, or an announcement, confirms
nothing, whatever is being asked at that moment: it "confirms only the one-way path from the
sender to the recipient node" (the same section). A neighbour we hear and do not reach kept its
entry that way for as long as it went on asking for us; now the probe runs on
(`testOnlyAnAnswerConfirms`). A new hardware address starts stale; an advertisement with
another one and without the Override flag is not taken, but takes the confirmation away (section
7.2.5: "set it to STALE"). A confirmation holds for `Policy::reachableTime` (30 s).

**Doubt** is the opposite advice, that nothing answers what is sent to the neighbour:
`doubt(address, now)`, which TCP gives through `L3::doubtReachable(remote, now)`
([Tcp](Tcp.md#what-tcp-tells-the-neighbour-cache)). The entry goes to PROBE on the next
service pass, whatever confirmed it last, and is used meanwhile; an answer confirms it, three
probes unanswered drop it. RFC 1122 section 2.3.2.1 (4) would drop it unasked. RFC 4861 has no
step from REACHABLE to PROBE; it calls such advice a hint (appendix E.1) that does not replace
the detection, and here it only makes it begin earlier. However many connections doubt, one
probe a second goes to one neighbour, and one already being probed is not begun again - an entry
would otherwise live for as long as somebody doubts it. Nor does doubt repeated on a link that
refuses the probes give the entry [more time](#a-question-the-link-refuses). For a second after each probe an
announcement with another hardware address counts as its answer (above), and doubt lets such a
second begin when TCP's timeouts ask for it. On a wire that loses 20 % each way all three probes
or their answers are lost once in 21 times: the entry goes though the neighbour is there, and
the next frame waits for one question to be answered. Without `Policy::reachability` doubt does
nothing.

The **probe** goes to the neighbour itself, at the hardware address the cache has
(`probeNeighbor(address, hardwareAddress)`: an ARP request with that Ethernet destination; a
Neighbor Solicitation to the neighbour's own address), at most once a second to one
neighbour: it is held while its own address was asked within `retryInterval` (`askedRecently`),
and takes a record of the question (below) when one is free - but does not wait for one. The
records are shared by every question, and frames to `pendingFrames` addresses nobody has (a
flood of forged sources, [Readiness](Readiness.md)) take all of them every interval: a probe
that waited for a free record never left and was never counted, while `noteUse` kept moving
the entry's expiry, so a neighbour in use stayed on a dead or wrong hardware address for as
long as that traffic lasted (`testAProbeDoesNotWaitForARecord`). Its answer is recognised by
`probing`, not by a record. An answer while the first probe is still due (DELAY) confirms
nothing: nothing was asked. Frames keep going out meanwhile. Three probes unanswered: the
entry is dropped (`neighbor_unreachable`), and the next frame resolves it again from scratch.
Dropped as an expired entry is - no longer used, but still the neighbour heard from last: the
silent-link watch asks it (`probeLastHeard`, [NetStack](NetStack.md)). Wiped, it left the
watch nobody to ask, and a receive path that died behind a neighbour in use was never
restarted (`testTheWatchOutlivesTheDetection` in test_link_silence).

**A corrupted answer.** ARP has no checksum (RFC 826): a reply to our question whose sender
hardware address a bit flip changed is believed - as by Linux (v6.12 arp_process(): a unicast
reply makes the entry REACHABLE) - and frames go to an address nobody holds, as they do when a
neighbour gets another hardware address without a word. A TCP connection notices by its
timeouts and doubts the entry (above). Without one, with the
detection that lasts while the entry is in use at most `reachableTime` + `delayFirstProbe` +
`maxProbes` x `retryInterval`, 30 + 5 + 3 = 38 s; Linux 23 to 53 s (neigh_rand_reach_time()
draws 15 to 45 s, then DELAY_PROBE_TIME 5 s and 3 unicast probes RETRANS_TIME 1 s apart).
Without it the entry lives its whole `entryTtl`, 60 s, whatever is sent - in a simulation
every renewal of a two-minute lease and every SYN to that host for a minute, and the lease
with them ([Simulation](Simulation.md)). In Linux TCP's timeouts tell the neighbour nothing
(tcp_write_timeout() -> __dst_negative_advice() -> ipv4_negative_advice() resets the
socket's route only). Neighbor Discovery is not exposed this way: a Neighbor Advertisement's
options are covered by the ICMPv6 checksum (RFC 4861 sections 7.1.1 and 7.1.2), and a flipped
one is dropped.

What it replaces: without it an entry ends with its TTL however busy it is, and the next
frame is parked behind a question to everybody - once a minute for every neighbour in use.
With it an entry in use does not age (`noteUse` moves its expiry); one nothing is sent to
still ends with its TTL, unprobed ("If no traffic is sent to a neighbor, no probes are
sent").

### One solicitation per address per interval

RFC 1122 section 2.3.2.1 requires "a mechanism to prevent ARP flooding
(repeatedly sending an ARP Request for the same IP address, at a high rate)" -
"The recommended maximum rate is 1 per second per destination" - and RFC 4861
section 7.2.2 allows "at most one solicitation per neighbor every RetransTimer
milliseconds". `solicit` is the one place a request leaves, and it asks only
when `mayAsk(address, now)` says the address was not asked within
`Policy::RetryInterval` (`arpRequestRetry`, `ndpRetry`: 1 s). Before, every send
to an unresolved address asked again, and each parked frame retried on its own
timer: ten datagrams were ten broadcasts.

The record of when an address was asked is kept apart from the parked frames
(`solicitations`, one `Solicitation` per parking slot), because the frame is
not what was asked about: a send the pool could not park, a frame overwritten
by another address's, one that gave up - none of these may reset the limit. A
record older than the interval is free; when every record is fresh, a new
address is not asked now, and its parked frame asks on its next retry. That
bounds the addresses asked about per interval to `pendingFrames`. A request
held back is counted in `neighbor_solicits_limited`, and still counts as
an attempt of its frame. `clear()` forgets the records with the rest. The
unicast probe of an entry in use (above) honours a fresh record of its own
address but goes without one when none is free.

### A question the link refuses

A driver whose staging ring is full takes no frame, and then nobody was asked.
RFC 4861 section 7.3.3 deletes an entry when "no response is received after
waiting RetransTimer milliseconds after sending the MAX_UNICAST_SOLICIT
solicitations": a probe that did not leave is not one of them. Counted all the
same, three probes that met a full ring gave up a neighbour that was sending
thousands of frames a second, the question to everybody met the same ring, and
what was sent to it was thrown away for a second and more. So

- a refused **probe** is neither counted nor waited for: the entry stays due and
  the next pass of `service()` probes again - for twice the time the probes would
  have taken (`2 * maxProbes * retryInterval` after the first was due, 6 s), however
  often somebody doubts the neighbour meanwhile.
  Refused after that, the entry is given up like one whose probes went
  unanswered: a neighbour that is gone, or has another hardware address, must not
  stay in use for as long as the link has no room;
- a refused **question to everybody** stays noted in its record as `owed`: no
  answer to it is waited for (`askedRecently` is false), every pass of
  `service()` asks until the link takes it, and the frames sent to the address
  meanwhile ask nothing of their own - but one a second does, in case the ring is
  full whenever `service()` looks and has room in between. The frame that waits
  for it lives no longer for that;
- a refused **answer** of ours - an ARP reply, a Neighbor Advertisement - is
  gone, and counted (`neighbor_answers_refused`): whoever asked asks again.

The rate is the drivers' pace of `serviceSlow()`, 4 ms, and nothing is spent
while nothing is refused. The interval of one second runs from the question that
left. Room for them is kept by `Traits::txStagingReserve` and, without a
reserve, while a question waits (`HostContext::questionWaits`,
[TxStagingRing](TxStagingRing.md)).

```mermaid
flowchart TD
    S[sendResolved] --> L{lookup hit?}
    L -->|yes| P[patch dst MAC -> host sink] --> R1[return true/driver result]
    L -->|no| K[park frame] --> Q[solicitNeighbor] --> R2[return false]
    N[learn: neighbor seen] --> I[insert] --> F[flushPending -> send parked]
    SV[service] --> E[expire entries]
    SV --> RT{retries left?}
    RT -->|yes| Q
    RT -->|no| D[drop parked frame]
```

## How to use it

A resolver is a CRTP derivation plus a policy that forwards the relevant
`NetTraits` constants. This is the complete wiring for ARP:

```cpp
template<NetTraitsLike Traits>
struct ArpNeighborPolicy {
    static constexpr std::size_t               CacheEntries  = Traits::arpCacheEntries;
    static constexpr std::size_t               PendingFrames = Traits::arpPending;
    static constexpr std::chrono::milliseconds EntryTtl      = Traits::arpEntryTtl;
    static constexpr std::chrono::milliseconds RetryInterval = Traits::arpRequestRetry;
    static constexpr std::uint8_t              MaxRetries    = Traits::arpRequestRetries;
};

template<ClockLike Clock, NetTraitsLike Traits>
using ArpNeighborCache = NeighborCache<ArpResolver<Clock, Traits>, Ipv4Address,
                                       Clock, Traits, ArpNeighborPolicy<Traits>>;

template<ClockLike Clock, NetTraitsLike Traits>
struct ArpResolver : ArpNeighborCache<Clock, Traits> {
    using Base = ArpNeighborCache<Clock, Traits>;
    using Base::Base;      // inherits the HostContext& constructor
    using Base::host;

    bool solicitNeighbor(Ipv4Address target) { return sendRequest(target); }
    // ... wire format ...
};
```

Callers only ever see `sendResolved` and `service` (from `Ipv4Layer::send`):

```cpp
return arp().sendResolved(nextHop(dst), std::move(pkt), now);
```

## Invariants

- **An unsolicited announcement may refresh, but never create or move.** It
  may extend an entry that already holds the same hardware address; it may not
  take a cache slot for an address we were not interested in (a flood would
  evict the neighbours in use), and it may not point an existing entry at a
  different MAC (that single packet is the whole ARP/NDP spoofing attack).
  `Traits::neighborUnsolicitedMayCreate` restores the old permissive
  behaviour.
- **A peer that legitimately moved is unreachable until its entry is dropped**, at its
  expiry or after three unanswered probes. That is the cost of the rule above, and it is
  deliberate; doubt shortens it.
 & gotchas

- **The frame's first six bytes must be a destination-MAC placeholder.**
  `sendResolved` overwrites them unconditionally. `Ipv4Layer` and `Ipv6Layer`
  write `MacAddress{}` there; a caller that already knows the MAC must bypass
  this class (`host().sendFrame` directly), as the multicast and DHCP paths
  do.
- **A parked frame is a full copy** into `Pending::frame`, sized
  `Traits::ethMtu` (1536 by default). `Policy::PendingFrames` of those per
  resolver is real memory: 4 × 1536 ≈ 6 KB each for ARP and NDP with the
  defaults. The upside is that the caller's buffer — or `Packet` — is free the
  moment `sendResolved` returns.
- **The zero-copy overload loses its zero-copy property on a miss**: the packet
  is copied into the parking area via `park(nexthop, frame.data(), now)` and
  then destroyed. That is the rare first-frame-to-a-new-host case.
- **Parking fails only at the pool's receive reserve.** When every slot is used, the frame that has waited
  longest gives way to the new one (`freeSlot`: the most retries, then the
  earliest next retry) and `neighbor_parked_dropped` counts it; the upper layer
  sends again. A frame whose packet would be one of the two frame slots the pool
  keeps for the next frame read and the answer to it (`PacketPool::receiveReserve`,
  [Buffers](Buffers.md)) is not parked at all (`mayPark`), counted the same way;
  the solicitation still goes out. Sockets the application did not read had held
  the pool down to those two, telemetry for a neighbour gone from the link parked
  in them, and the device answered no ARP request and acknowledged no segment
  while the application went on sending (test_udp_pool). There is no "queue full" signal — `sendResolved` still returns
  `false` for the frame it just parked. More addresses resolved at once than
  `arpPending` / `ndpPending` therefore cost the frames over a retransmission.
- **A frame waits with its source address in it, and the address can go meanwhile**:
  a lease that ran out, a DHCP NAK, another lease in its place, an IPv6 address whose
  valid lifetime ended, a DHCPv6 address withdrawn or replaced, the link lost. Released
  afterwards, it left from an address no longer ours (RFC 2131 section 4.4.5, RFC 4862
  section 5.5.4). It is dropped where it waits instead (`dropFromGoneSource`) - on the
  first `service()` pass after the change, or when the answer comes before that pass
  (`flushPending`) - and counted in `neighbor_parked_source_gone`; `clear()` counts those
  of its frames too, and `NetStack::onLinkLost` therefore clears the caches after the
  addresses. A deprecated IPv6 address is still ours, and its frames go. What waits in the
  driver's staging ring: [TxStagingRing](TxStagingRing.md).
- **A resolution releases everything that waited for it at once**, into a driver that may
  not have room for all of it: a frame it does not take is gone (the entry is cleared
  either way) and `neighbor_flush_dropped` counts it. A frame that cannot be copied into
  a pool packet to wait counts `packet_pool_exhausted`.
- **`retries` starts at 1, not 0**, because `sendResolved` fires a solicitation
  before returning (or the limit holds it back, which counts the same). The
  total number of solicitations for one parked frame is therefore at most
  `Policy::MaxRetries`, not `MaxRetries + 1`, and frames parked for one
  address share them.
- **Giving up drops the frame silently.** The comment is explicit that the
  upper layer is expected to retry; UDP does not, so a datagram to an
  unreachable next hop is simply lost.
- **Without the reachability detection a cache entry has one TTL and is never
  refreshed by use.** `Policy::EntryTtl` (60 s for both families) counts from
  the last `insert`, so a busy peer is re-solicited every minute. With it (above)
  an entry in use lasts until a probe goes unanswered.
- **Eviction picks the entry closest to expiry, not the least recently used.**
  With a uniform TTL those coincide, but a policy with mixed lifetimes would
  behave differently than expected.
- **`service()` must run periodically** or nothing ever expires and no parked
  frame is ever retried or released. `NetStack::serviceSlow` calls it for both
  resolvers; the drivers rate-limit that to a few milliseconds.
- **Who can wait without a frame asks with `resolve`**: it says whether the address is known and asks for it as for
  a parked frame, and parks nothing - TCP's SYN ([Tcp](Tcp.md), `sendOwedControl`).
- **`host()` is a `std::reference_wrapper`** — the `HostContext` must outlive
  the cache, and the resolver must not be moved once a layer holds a reference
  to it.

## Known limitations

- Neighbor Unreachability Detection (`neighborReachability`, on unless the traits
  switch it off) is section 7.3 without the router flag of
  section 7.3.3's last paragraphs (a router that becomes a host is not
  noticed), and UDP gives no advice - only TCP does.
- No static or permanent entries, and no way to flush or inspect the cache from
  the application.
- The parking area is per-resolver and per-frame, not per-destination: four
  frames to the same unresolved host consume all four ARP slots.
- Cache entries are found by linear scan (`Policy::CacheEntries` is 8 by
  default), which is fine at this size and would not be at a larger one.
- `insert` accepts any mapping it is given: it is the application's and the
  tests' seeding call. What arrives from the wire goes through `learn`, where an
  announcement nobody asked for refreshes an entry but neither creates one nor
  moves one to another hardware address (`Traits::neighborUnsolicitedMayCreate`,
  counter `neighbor_unsolicited_ignored`). An answer to a question we did ask is
  believed: there is no SEND and no static binding - and an ARP answer whose
  sender address the wire changed is believed too (above, "A corrupted answer").
- A group hardware address is no neighbour's (`learn`, counter `neighbor_group_mac_refused`):
  an ARP sender field, an NDP link-layer option or, without one, the frame's source that names
  one is neither cached nor answered (`Arp::onArp`, `icmpv6OnReceive`) - the rule RFC 1812
  section 3.3.2 gives routers. Linux learns it (arp.c, arp_process, and ndisc.c, ndisc_recv_ns,
  pass it to neigh_update as given).
- A parked frame holds a packet of the pool until its neighbour answers or the
  resolution is given up: while several resolutions wait, the pool is that much smaller.

## See also

- [Arp](Arp.md) — the IPv4 resolver and wire format
- [Ipv6](Ipv6.md) — `NdpResolver`, the IPv6 resolver and its ICMPv6 messages
- [Ipv4](Ipv4.md) — the caller of `sendResolved` on the v4 side
- [NetStack](NetStack.md) — `serviceSlow`, which drives `service()`
- [LinkAndL3](LinkAndL3.md) — where the destination-MAC placeholder is written

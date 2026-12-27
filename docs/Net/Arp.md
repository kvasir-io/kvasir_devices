# Arp.hpp

## Purpose

`ArpResolver` is ARP (RFC 826) for IPv4 over Ethernet. Since the cache, the
parked frames and the retry logic were factored out into
[`NeighborCache`](NeighborCache.md) — the machinery is identical to IPv6
Neighbor Discovery — what remains in this header is only the protocol-specific
part: parsing an inbound ARP frame, answering requests for our address, and
building the request the cache asks for when a next hop is unknown. The file is
therefore small and consists almost entirely of wire-format code.

## Key types / API

```cpp
// The ARP half of the shared neighbor-resolution knobs.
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

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct ArpResolver : ArpNeighborCache<Clock, Traits> {
    static constexpr std::uint16_t HType = 1, PType = 0x0800;
    static constexpr std::uint8_t  HLen = 6, PLen = 4;
    static constexpr std::uint16_t OpRequest = 1, opReply = 2;
    static constexpr std::size_t   ArpSize   = 28;
    static constexpr std::size_t   FrameSize = EthHeader::Size + ArpSize;   // 42

    using Base::Base;    // explicit ArpResolver(HostContext<Traits>&)
    using Base::host;

    void onArp(std::span<std::byte const> p, time_point now);
    bool sendRequest(Ipv4Address target);       // whether the link took it
    void sendReply(Ipv4Address targetIp, MacAddress targetMac);
    bool solicitNeighbor(Ipv4Address target);   // NeighborCache CRTP hook
};
```

Everything an IP layer actually calls — `sendResolved`, `lookup`, `insert`,
`learn`, `flushPending`, `service` — is inherited from `NeighborCache` and
documented in [NeighborCache.md](NeighborCache.md).

## Data flow

### Receive

1. `NetStack::onFrameImpl` sees `EtherType::Arp` and calls
   `arp.onArp(eth->payload, now)`.
2. `onArp` requires at least 28 bytes and checks the hardware type (1), the
   protocol type (0x0800) and the two address lengths (6 and 4). RFC 826 calls
   the lengths redundant - the types imply them - and their check optional; but
   the addresses are read where six and four put them, so a packet that names
   other lengths has other octets there, and is counted with the frames that
   cannot be read instead of being answered and learned from.
3. It extracts the sender hardware address (offset 8), sender protocol address
   (14) and target protocol address (24), and - unless the sender claims our
   own address or the one being probed (RFC 5227, below) - hands the sender to
   `learn(spa, sha, now, mayCreate)`: only a request for our address may create
   an entry; an announcement nobody asked for refreshes one it already matches,
   but neither creates nor moves one; an answer to our own question or probe
   is believed ([NeighborCache](NeighborCache.md)). `learn` also releases
   every frame parked on that address (`flushPending`).
4. If the operation is a request for `host().ip` and `host().hasIp()`, it
   replies with `sendReply(spa, sha)`.

### Transmit

Frames are never sent from here directly by the IP layer. `Ipv4Layer::send`
calls the inherited `sendResolved(nextHop(dst), frame, now)`; on a cache miss
the base parks the frame and invokes the CRTP hook `solicitNeighbor(target)`,
which is `sendRequest(target)`.

`sendRequest` builds a 42-byte frame: Ethernet header to `broadcastMac`,
EtherType `0x0806`, then the ARP body with our MAC and IP as sender and the
target IP at offset 24. The target hardware address field is explicitly zeroed
after `build()` (which had written the broadcast MAC there), since for a
request it is unknown. Nothing is sent while `host().hasIp()` is false — a
host without an address has no valid sender protocol address to advertise.

`sendReply` uses the same `build()` with `opReply`, the requester's MAC as the
Ethernet destination and as the target hardware address.

```mermaid
flowchart TD
    A[NetStack: EtherType::Arp] --> B[onArp]
    B --> C[learn sender - the cache's trust rule]
    C --> F[flushPending -> parked frames go out]
    B --> D{request for host.ip?}
    D -->|yes| E[sendReply]
    G[Ipv4Layer::send] --> H[sendResolved]
    H -->|miss| I[park + solicitNeighbor]
    I --> J[sendRequest - broadcast]
```

## How to use it

`NetStack` constructs the resolver and hands it to the IPv4 layer; the
inherited constructor takes only the host context:

```cpp
HostContext<Traits>        host{};
ArpResolver<Clock, Traits> arp{host};
Ipv4Layer<Clock, Traits>   ipv4{host, arp};

void serviceSlow(time_point now) {
    arp.service(now);    // inherited from NeighborCache
    ndp.service(now);
    ...
}
```

The IPv4 layer's only use of it, from both the copying and the zero-copy send
paths:

```cpp
return arp().sendResolved(nextHop(dst), std::move(pkt), now);
```

Tuning knobs, all in `NetTraits`:

```cpp
struct MyTraits : Kvasir::Net::DefaultNetTraits {
    static constexpr std::size_t               arpCacheEntries = 8;
    static constexpr std::size_t               arpPending      = 4;
    static constexpr std::chrono::milliseconds arpEntryTtl{60 * 1000};
    static constexpr std::chrono::milliseconds arpRequestRetry{1000};
    static constexpr std::uint8_t              arpRequestRetries = 4;
};
```

## Invariants & gotchas

- **`solicitNeighbor` must exist and must not be renamed.** It is the CRTP
  hook `NeighborCache::solicit()` dispatches to; the base deliberately uses a
  different name so that a missing hook is a compile error rather than infinite
  recursion.
- **`using Base::Base;` is what gives `ArpResolver` its constructor.** Adding a
  member with a non-trivial initialiser, or an explicit constructor, must keep
  the `HostContext&` form working — `NetStack` writes `arp{host}`.
- **Learning is limited, not authenticated.** A request from a host we never
  talk to, or a reply nobody asked for, takes no cache slot and moves no entry
  (`neighbor_unsolicited_ignored`); but an answer to a question we did ask is
  believed whatever it says - forged, or with a sender address the wire
  changed: ARP has no checksum. Unreachability detection
  (`neighborReachability`) is what ends such an entry while it is in use
  ([NeighborCache](NeighborCache.md), "A corrupted answer").
- **A request from a group hardware address is not answered** and teaches nothing
  (`neighbor_group_mac_refused`, [NeighborCache](NeighborCache.md)): the reply would reach
  every station of the group.
- **No replies while `host().hasIp()` is false.** Both `sendRequest` and the
  reply branch are gated on having an address, so a DHCP-configuring host is
  invisible to ARP until the lease lands. This is why DHCP uses
  `Ipv4Layer::sendWithMac`, which bypasses ARP entirely.
- **The target-MAC zeroing in `sendRequest` is load-bearing.** `build()` writes
  `tha` into both the Ethernet destination and the ARP target hardware address;
  for a request the former must be broadcast and the latter must be zero, so
  the six bytes at `EthHeader::Size + 18` are overwritten afterwards. Removing
  that leaves `ff:ff:ff:ff:ff:ff` in the ARP body, which some stacks reject.
- **`onArp` takes a `std::span<std::byte const>`** — it never mutates the
  frame, and the span aliases the driver's buffer, so nothing may be retained.
- **`build()` writes exactly `frameSize` = 42 bytes** into a caller-provided
  buffer with no bounds check. Both callers use a `std::array<std::byte,
  FrameSize>`.
- **Requests are sent through `host().sendFrame`**, i.e. the copying path (one
  copy into a pool packet on drivers that use `packetSink`). A request the link
  refuses is asked again by the base ([NeighborCache](NeighborCache.md), "A
  question the link refuses"); a refused reply is counted
  (`neighbor_answers_refused`), and the asker asks again. A refused probe or
  announcement goes on a later pass (below).
- **Memory:** `arpCacheEntries` entries plus `arpPending` × `Traits::ethMtu`
  parked frames — roughly 6 KB with the defaults, dominated by the parking
  area.
- **Timing:** the first frame to an unresolved host always returns `false`.
  Resolution takes at least one round trip, and retries happen at
  `arpRequestRetry` (1 s) granularity from `serviceSlow`, up to
  `arpRequestRetries` (4) attempts before the parked frame is dropped.
- **One request per address per `arpRequestRetry`** (RFC 1122 section
  2.3.2.1: "The recommended maximum rate is 1 per second per destination"),
  however many frames wait on it or how often the application sends; at most
  `arpPending` new addresses are asked about per interval. Held back requests
  are counted in `neighbor_solicits_limited`
  ([NeighborCache](NeighborCache.md)). The interval was 500 ms, two requests a
  second, and every send to an unresolved address asked again.

## Address conflicts (RFC 5227)

- **Probe before use.** [DhcpClient](DhcpClient.md) probes an address it was
  granted before committing it: `beginProbe`, three probes (`sendProbes`), a random
  one to two sixths of `Traits::arpProbeTime` (1 s) apart, then two sixths. That is RFC 5227
  section 2.1.1's schedule (1 to 2 s apart, 2 s after the last) at a sixth of its length; 6 s is
  the RFC's own, and the address is there 4 to 6 s after the server's answer instead of 0.7 to
  1 s. Section 2.2 leaves a link shorter times, and hosts with different ones on one link do
  "not cause any problems". They used to leave together, within a millisecond, and wait a second: one probe to
  whatever loses frames for a moment. The address a static configuration names is not probed.
  A reply for the candidate, or another host probing for it,
  sets `probeConflicted()`, and the client DECLINEs the lease.
- **A probe the link refuses asked nobody.** The address is counted, once
  (`address_probes_refused`, when its first is refused), the probe goes on a later pass, and
  the wait begins with
  the last one that left: RFC 5227 section 2.1.1 allows the address when "by
  ANNOUNCE_WAIT seconds after the transmission of the last ARP Probe" nobody has
  objected. Three probes offered to a full ring used to count as three asked.
- **Announce on commit.** A freshly committed lease is announced with a
  gratuitous ARP (`announce()`), so every cache on the link learns which MAC
  now has it: twice, `announceInterval` (2 s) apart, the RFC's ANNOUNCE_NUM and
  ANNOUNCE_INTERVAL (sections 1.1 and 2.3). Nobody asks for one: an announcement the
  link refuses stays due, and `sendOwed(now)` (every `serviceSlow`) sends it once there
  is room, the time to the second counted from the one that left, unless the
  address has gone. A link that goes takes the second one with it (`stopAnnouncing()`).
- **Announce at link up.** An address the host holds already when its link comes up - a
  configured one, an access point's own, a lease a wireless station keeps over a lost
  association - is announced the same way (`NetStack::onLinkUp`, which every driver
  calls). A board put in the place of another one with the same address was unreachable
  from every host that still had the old hardware address in its cache.
- **One at a time where somebody else repeats it.** `announceOnce()` is the defence below
  (section 2.4: "one single ARP Announcement") and `NetStack::announcePresence()`, which
  the radio's roam calls twice by itself, two seconds apart. It takes the place of a second one still
  to come.
- **Defend, never relinquish.** A peer claiming our address is counted in
  `ipv4_address_conflicts` and is never learned into the cache (learning its MAC
  for our own address would answer our own traffic to it). We answer with an
  announcement at most once per `defendInterval` (10 s) - answering every
  conflicting ARP is how two hosts saturate a link arguing - and keep the
  address: giving it up on a false positive would take a working device off the
  network for good.

## Known limitations

- No proxy ARP. A static address is announced, not probed: only a DHCP lease is. RFC 5227
  section 2.1 has every address tested before its use, "whether received from manual
  configuration, DHCP, or some other means" (a MUST). A duplicate is noticed when the other
  host speaks (`ipv4_address_conflicts`), and the address is kept.
- What is limited is what this host asks (above). What it answers is not: a
  flood of requests for our address is answered one for one (no
  amplification, at the flooder's rate), and ARP frames are accepted from any
  source. The probes and announcements of the conflict detection below are
  bounded by the DHCP client and `defendInterval`, not by this limit.
- Only Ethernet/IPv4 (`HType == 1`, `PType == 0x0800`, address lengths 6 and
  4); RARP and other hardware types are dropped.
- Everything else — single TTL with no reachability probing, silent frame drop
  when retries are exhausted, parking-slot overwrite when the area is full — is
  inherited behaviour, described in [NeighborCache.md](NeighborCache.md).

## See also

- [NeighborCache](NeighborCache.md) — the cache, parking area and retry logic
- [Ipv4](Ipv4.md) — `nextHop` and the `sendResolved` call sites
- [Ipv6](Ipv6.md) — `NdpResolver`, the same base with ICMPv6 messages instead
- [NetStack](NetStack.md) — construction, `onFrame` dispatch and `serviceSlow`
- [LinkAndL3](LinkAndL3.md) — `EthHeader::write` and `broadcastMac`

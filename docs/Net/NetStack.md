# NetStack.hpp

## Purpose

`NetStack<Clock, Config>` is the composition root of the software TCP/IP stack:
it owns one instance of every protocol layer, wires the references between them
in the right order, and exposes the three entry points a link-layer driver
needs — `onFrame`, `serviceFast` and `serviceSlow`. Keeping the assembly in
one hardware-agnostic type is what lets `W5500Raw` (SPI/MACRAW), `Lan8650Raw`
(OPEN Alliance TC6, 10BASE-T1S) and `Cyw43Raw` (WLAN) share the identical protocol code: a driver
supplies a clock, a config and a TX sink, and gets a full dual-stack IPv4/IPv6
node. There is no dynamic allocation and no hidden thread — everything runs in
the caller's poll loop.

## Key types / API

```cpp
template<typename ClockT, typename Config_>
struct NetStack {
    using Clock  = ClockT;
    using Config = Config_;
    using Traits = net_traits_of_t<Config>;   // Config::Traits, or DefaultNetTraits

    static constexpr bool hasDhcp   = /* Config::ipConfig is DhcpIpConfig */;
    static constexpr bool wantDhcpv6 = /* Config::enableDhcpv6, or false */;
```

`Config` must provide:

| Member | Meaning |
|---|---|
| `static constexpr MacAddress mac` | fallback hardware MAC (drivers may override it from OTP); with `W5500Raw` also a function, `static MacAddress mac()` |
| `static constexpr std::string_view hostname` | DHCP option 12 hostname; also a function, `static std::string_view hostname()` |
| `static constexpr DhcpIpConfig` / `StaticIpConfig ipConfig{}` | selects the DHCPv4 client or a fixed address |
| `static constexpr bool enableDhcpv6` | optional, defaults to `false` |
| `using Traits = ...` | required; `BaseNetTraits` takes the library defaults on purpose (see [NetTraits](#invariants--gotchas)) |

The layers are public members, in construction (and therefore dependency)
order:

```cpp
    PacketPool<Traits>              pool{};
    HostContext<Traits>             host{};
    ArpResolver<Clock, Traits>      arp{host};
    Ipv4Layer<Clock, Traits>        ipv4{host, arp};
    NdpResolver<Clock, Traits>      ndp{host};
    Ipv6Layer<Clock, Traits>        ipv6{host, ndp};
    L3<Clock, Traits>               l3{ipv4, ipv6};
    UdpDemux<Clock, Traits>         udp{&host, &l3};
    Tcp<Clock, Traits>              tcp{host, l3};
    Slaac<Clock, Traits>            slaac{host, ndp};
    RouterAdvertiser<Clock, Traits> advertiser{host};

    std::array<UdpSocketSlot<Clock, Traits>, Traits::udpSockets> udpPool{};

    DhcpClient_t   dhcpClient{*this};   // EmptyDhcpClient when !hasDhcp
    Dhcpv6Client_t dhcpv6{*this};        // EmptyDhcpv6Client when !wantDhcpv6
```

Exported aliases used by drivers and applications: `UdpSlot` (the socket-table
entry, `UdpSocketSlot<Clock, Traits>`), `TcpConn` (= `TcpConnection<Clock,
Traits>`) and `static constexpr std::size_t tcpPoolSize`. The application's
owning handle is `Kvasir::Net::UdpSocket<Stack>` from `Handles.hpp`, which is what
`openUdp` returns.

Application API - owning handles only (Handles.hpp); the pointer-based
`udpBind`/`tcpRelease` underneath are private, reachable by the handles
alone. No `now` parameters: the handle layer reads the clock itself.

```cpp
    UdpSocket<NetStack>   openUdp(std::uint16_t port, PortClass which = PortClass::bulk);
    bool                tcpListen(std::uint16_t port, PortClass which = PortClass::bulk);
    TcpStream<NetStack> accept(std::uint16_t port);
    TcpStream<NetStack> connectTcp(IpAddr ip, std::uint16_t port,
                                    PortClass which = PortClass::bulk,
                                    std::chrono::milliseconds timeout = {});
    bool                joinMulticast(IpAddr group);   // counted; IGMPv2 / MLDv1 Report
    bool                leaveMulticast(IpAddr group);  // undoes one join; the last sends Leave Group / Done

    // Link loss: how many times since boot. A component holding state learned
    // on a link keeps a LinkEpoch and starts over when this moves.
    std::uint32_t link_generation() const;
```

An empty `UdpSocket` from `openUdp` says why (`failure()`: port in use, or out
of sockets). `connectTcp`'s `timeout` bounds the handshake; zero leaves it to
the retransmission budget (243 s with the default traits). Stack components and tests that need the
connection object itself use the `tcp` layer directly (`tcp.connect`,
`tcp.accept`, `tcp.release`).

Driver API:

```cpp
    void onFrame(std::span<std::byte> frame, time_point now);   // copying/borrowed
    void onFrame(Packet<Traits>&& packet,    time_point now);   // zero-copy
    void serviceFast(time_point now);                           // TCP timers
    void serviceSlow(time_point now);                           // ARP/NDP/SLAAC/RA/DHCP, the silent-link watch
    [[nodiscard]] bool silentLinkRestart();   // once per silent-link verdict: restart the chip (below)
    [[nodiscard]] bool linkSilenced() const;  // a verdict stands, no frame since (Node's Tick::live)
    void watchSilence(bool on);               // on by default; off where silence is normal (an access point)
```

### The silent link

`LinkSilence.hpp`, run from `serviceSlow`: "transmitting without receiving for a
window" - the failure no driver bound sees, because the chip, the bus and the
link all answer while nothing comes in (a receive path that died behind a link
that reads up, an association the access point dropped).

- **What counts.** Received: any frame the driver hands up (`onFrame`), whoever
  sent it - each proves the receive path works. Sent: any frame handed to the
  driver, the stack's own periodic ones included. One store per frame each
  (`LinkSilence::noteReceived`, `HostContext::sentSinceLook`).
- **Silence is a question, not a verdict.** Once frames have gone out for
  `Traits::linkSilence` (30 s, RFC 4861's REACHABLE_TIME) from the first one
  nothing answered, the stack asks the neighbour it heard from last - an ARP
  request and an NS for the neighbour-cache entry learned or refreshed last,
  valid, expired or given up by unreachability detection
  (`NeighborCache::probeLastHeard`) - `ndpRetries` (3) times,
  `ndpRetry` (1 s) apart (RFC 4861 section 10: MAX_MULTICAST_SOLICIT,
  RetransTimer). A neighbour that is there answers; its answer is a received
  frame, and one the cache takes as solicited (`NeighborCache::askedRecently`).
  A quiet but healthy link pays one ARP request and one NS per window
  (`link_silence_probes`).
- **The verdict.** Every probe out and nothing in: `link_silent_restarts`, a
  warning, and `silentLinkRestart()` answers true once - each driver asks it
  after `serviceSlow` and restarts its chip through its own path ([Drivers](Drivers.md)).
  `linkSilenced()` is true from then until a frame arrives. Each verdict
  without a frame in between doubles the next window, up to 8 x.
- **When it does not judge.** Before any frame has arrived since the last link
  loss (`onLinkLost` forgets what was heard, and drops a verdict not yet acted
  on); when no neighbour was ever learned (nobody to ask: the window starts
  over); while `watchSilence(false)` - the radio driver's access-point role,
  where no station talking is the normal state. `linkSilence` of 0 compiles
  the watch out.
- **A window runs on across a new association.** A station that joins its
  network again (no `onLinkLost`, its lease kept) keeps the window: if the new
  association is deaf too, its neighbour is asked at once, and one that hears
  answers the first probe. It is not started again there because the DHCP
  client's silence (`dhcpSilence`) makes the association anew after a window
  of its own - 30 s, doubled to 8 x like this one - which ends before this
  one's three probes: started again at each association, the window never
  ended once both were at 8 x, and a link that stayed deaf was not restarted
  again (`test_cyw43_association`).
- **Its one false positive is harmless.** The neighbour we talked to has left
  and nobody else on the link says anything: probes unanswered, a restart -
  of a link on which nothing answers anything, so nothing is lost; after the
  doubling, one in 8 windows.

`test/net/test_link_silence.cpp` (the stack on the host link),
`test_w5500_raw.cpp` and `test_ch390_raw.cpp` (the drivers' restarts on their
chip models), `test_node.cpp` (`Tick::live`).

### A changed point of attachment

A link can stay up while the way to the station changes: a wireless station whose chip moved it to
another access point of the same network (a roam). Its addresses and connections are as they were -
and nothing addressed to it arrives until a frame of its own has gone out, because bridges and
access points forward to where they last *heard* a station. The driver reports the move; the stack
says who it is and asks whether what it holds still stands.

```cpp
void attachmentChanged(time_point now);   // the driver's report: announce, and ask
void announcePresence(time_point now);    // the announcements alone (the driver repeats them once)
```

`announcePresence(now)` sends

- one ARP announcement (RFC 5227 section 2.3: a request for our own address, broadcast, the target
  hardware address zero) - skipped without an IPv4 address. The driver's repeat is the second;
- an unsolicited neighbour advertisement for every *assigned* address - link-local, each address
  of a prefix that is no longer tentative, the one DHCPv6 leased - to `ff02::1`, Solicited clear,
  Override set, our hardware address in the target option (RFC 4861 section 7.2.6);
- an IGMP or MLD report for every multicast group joined (`reannounceMulticast()`): the new access
  point has no snooping state for this station.

`attachmentChanged(now)` counts `attachment_changes`, announces, renews the DHCP lease now
(`DhcpClient::confirm` - RENEWING begun early; a NAK or silence take the paths they take at T1), asks
with a CONFIRM whether the DHCPv6 address is right for the link (`Dhcpv6Client::confirm`,
[Dhcpv6Client](Dhcpv6Client.md)) and
solicits the routers once, so that prefixes and lifetimes are theirs again (RFC 4861 section 6.3.7).
What the link refuses of it is owed and goes on a later pass of `serviceSlow()`, each frame once: the
ARP announcement and the solicitation (`arp.sendOwed`, `ndp.sendOwed`), and the advertisements and group
reports in their order (`sayOwed`). Each has a mark of its own: an advertisement in the stack, a report in
`HostContext::reportsOwed`, whatever it was for - a join, an address under test, the answer to a query. One that
leaves is owed no longer, so a query answered in full leaves nothing to say again, and a refused IGMP report brings
back that report alone. None of them is offered while the staging ring is full (`HostContext::placeToAsk`).
Nothing is torn down: this is not `Tick::linkChanged`.

Every driver reports a link that comes up, at the first start and each time it is back, as soon as it takes
frames:

```cpp
void onLinkUp(time_point now);   // the address held already announced twice, every group reported
```

An address the host holds at that moment - a configured one, an access point's own, a lease a wireless station
kept over a lost association - is announced as a new lease is ([Arp](Arp.md)), and the multicast groups are
reported again. `onLinkLost(now)` is its counterpart and drops an announcement still to come.

Two more are for a driver whose attachment can be made anew (a wireless station that can join its
network again):

```cpp
[[nodiscard]] bool dhcpSilence(time_point now);   // once per verdict of the DHCP client
void attachedAgain(time_point now);               // the attachment stands again, addresses kept
```

`dhcpSilence(now)` is the DHCP client's verdict that it has asked for `Traits::dhcpSilence` and
nobody answered ([DhcpClient](DhcpClient.md#a-network-that-does-not-answer)): the replies come by
broadcast, and an attachment can bring a station its own frames and none of those. The driver that
asks makes the attachment anew and then calls `attachedAgain(now)`, on which a client still on its
way to a lease asks at once, and one that holds its lease asks for that lease - by the one request
whose answer comes by broadcast, with the address kept in use. A stack with a static address
answers `false` and asks nothing.

Two deviations, stated. RFC 5227 section 2.1 has a host *probe* again "when an 802.11 wireless
interface associates with a new base station"; a station that roamed inside its network has
connections on its address and does not stop using it - the announcement and the conflict detection
that runs all the time (Arp.md) stand in. RFC 4861 section 7.2.6 asks for "a small delay" between
the advertisements of several addresses; there is none (a handful of frames).

`test/net/test_attachment_change.cpp` (every frame against the RFCs' layouts), `test_dhcp_client.cpp`
(the renewal). The one driver that calls it today is the radio's: Cyw43.md, "Roaming".

### What a Config must provide

`validateConfig<Config>()` runs as a `static_assert` inside `NetStack` and names the
mistake: `mac` missing, a string, multicast or all-zero; `ipConfig` missing or
not a `DhcpIpConfig` / `StaticIpConfig`; `hostname` missing while DHCP is on, empty, or
longer than a DNS label; `enableDhcpv6` not a `bool`. Each used to surface as a forty-line
template diagnostic somewhere inside `Dhcp.hpp`.

**One image for many devices.** `mac` and `hostname` may each be a function that the running device is
asked for, so that both can be made from the chip's serial number:

```cpp
    static MacAddress       mac() { return Identity::mac(); }
    static std::string_view hostname() { return Identity::name(); }
```

`hostname()` works on every driver, `mac()` on `W5500Raw`; the other drivers take the value and refuse the
function with a message that says so (`validateMacIsAValue`, `test/net/config_fail.cpp`). Both give the
same answer every time (the chip's address register is written at each start of the chip, `host.mac` at the
end of it) and are ready before the driver's first `poll`.
What the compiler checks of a constant is then the application's to keep: the group bit clear, not all
zero, a name of 1 to 63 characters (one that is empty or longer is left out of the DHCP messages).
`test/net/test_device_identity.cpp` runs two devices from one program.

## Data flow

### Receive

1. The driver reads a frame off the bus, either into a scratch buffer or
   (preferred) directly into a `Packet<Traits>` from `stack.pool`, and calls
   `onFrame`.
2. `onFrameImpl` parses the Ethernet header (`parseEth`). A frame shorter
   than 14 bytes is dropped.
3. Software MAC filter: unicast frames whose destination is neither a group MAC
   nor `host.mac` are dropped. The chip-level filter is deliberately disabled by
   the drivers so IPv6 `33:33:…` multicast reaches software.
4. Dispatch by EtherType:
   - `Arp` → `arp.onArp(payload, now)`
   - `Ipv4` → `ipv4.receive(payload, now)`, then by IP protocol:
     `Icmp` → `icmpOnReceive`, `Udp` → `udp.onRx(pkt, now, owner)`,
     `Tcp` → `tcp.onSegment`, `Igmp` → `ipv4.onIgmp`.
   - `Ipv6` → `ipv6.receive(payload, now)`, then: next header `58` →
     `icmpv6OnReceive(ipv6, ndp, slaac, advertiser, tcp, pkt, now, owner)`,
     `Udp` → `udp.onRx`, `Tcp` → `tcp.onSegment`.
5. `owner` (the pool packet, or `nullptr`) is passed only to UDP. A matching
   socket moves the packet into its receive queue so the payload is never
   copied; every other protocol parses in place and the packet is released when
   `onFrame` returns.

```mermaid
flowchart TD
    D[driver] -->|onFrame| E[parseEth + MAC filter]
    E -->|ARP| A[ArpResolver::onArp]
    E -->|IPv4| V4[Ipv4Layer::receive]
    E -->|IPv6| V6[Ipv6Layer::receive]
    V4 --> ICMP[icmpOnReceive]
    V4 --> IGMP[Ipv4Layer::onIgmp]
    V4 --> U[UdpDemux::onRx]
    V4 --> T[Tcp::onSegment]
    V6 --> IC6[icmpv6OnReceive]
    V6 --> U
    V6 --> T
```

### Transmit

1. The application writes into a `UdpSocket`/`TcpConnection` (or a `UdpSocket`/
   `TcpStream` handle).
2. UDP prepends its header and calls `L3::send`; TCP builds a segment in a
   stack buffer and calls `L3::send`.
3. `L3` dispatches on the address family to `Ipv4Layer::send` or
   `Ipv6Layer::send`, which prepend the IP and Ethernet headers and hand the
   frame to `ArpResolver::sendResolved` / `NdpResolver::sendResolved` for
   next-hop MAC resolution.
4. The resolver either patches in the cached destination MAC and calls
   `host.sendPacket` / `host.sendFrame`, or parks the frame and emits a
   request; parked frames are retried from `serviceSlow`.
5. `host.packetSink` is the driver function that stages the frame for the
   bus (`sendFrame` copies a scratch-buffer frame into a pool packet first). A `false` return means "not
   sent" and propagates all the way back up — TCP relies on it to retry rather
   than to burn a sequence number.

## How to use it

A driver owns the stack, binds its TX sink in the constructor and pumps it from
`poll()` (this is `W5500Raw`, condensed):

```cpp
using Stack  = Kvasir::Net::NetStack<Clock, Config>;
using Traits = Kvasir::Net::net_traits_of_t<Config>;

Stack                     stack;
Kvasir::Net::HostContext<Traits>& host{stack.host};   // exposed for the application

explicit W5500Raw(Kvasir::Net::SecretKey key) : stack{key} {
    stack.host.packetSink =
      Kvasir::Net::PacketSink<Traits>::template bind<&W5500Raw::stagePacket>(*this);
}

void rxHaveFrame() { stack.onFrame(std::move(rxPkt), Clock::now()); }

void poll() {
    // ... bus work ...
    stack.serviceFast(now);                 // every poll: TCP latency
    if(now >= slowServiceAt) {               // every few ms: housekeeping
        slowServiceAt = now + std::chrono::milliseconds{4};
        stack.serviceSlow(now);
    }
}
```

Identity is seeded by the driver once the link is up, not by `NetStack`:

```cpp
host.mac = Config::mac;
if constexpr(!hasDhcp) {
    host.ip      = Config::ipConfig.ownIp;
    host.gateway = Config::ipConfig.gateway;
    host.subnet  = Config::ipConfig.subnetMask;
}
host.v6LinkLocal = Kvasir::Net::linkLocalFromMac(host.mac);
```

Application-side, going through the driver's thin forwarders:

```cpp
eth.tcpListen(8080);
Eth::UdpSocket udpEcho = eth.openUdp(9000);
eth.joinMulticast(Kvasir::Net::Ipv4Address{"239.6.7.8"});
eth.stack.advertiser.start({.prefix  = Kvasir::Net::Ipv6Address{"2001:db8:1::"},
                            .managed = true,
                            .other   = true});
```

## Invariants & gotchas

- **`NetStack` is not copyable or movable in practice.** Every layer holds a
  reference or pointer to `host` and to its peer layers, and the constructor
  stores `&pool` in `host.pool`. Drivers delete their copy/move operations for
  this reason; the object is normally a static or `[[clang::no_destroy]]`
  member.
- **Member declaration order is the dependency order.** `arp` must precede
  `ipv4`, `ndp` must precede `ipv6` and `slaac`, `ipv4`/`ipv6` must precede
  `l3`, and `l3` must precede `udp`/`tcp`. Reordering the members compiles but
  binds references to not-yet-initialised objects.
- **One TX sink.** Set `host.packetSink`; `HostContext::sendPacket` hands the
  packet to it, and `sendFrame` copies into a pool packet first. Left unset,
  every send returns `false` (dropped, "not sent").
- **`serviceFast` should run every poll iteration; `serviceSlow` a few
  milliseconds apart.** `serviceFast` is only `tcp.service(now)` and drives the
  data path (retransmission, Nagle-deferred segments, window reopen ACKs), so
  its period is the TCP latency floor. `serviceSlow` walks the ARP and NDP
  caches plus SLAAC, the router advertiser and both DHCP clients; running it
  every poll measurably cost throughput on the W5500 (~0.6 ms/iteration), which
  is why the drivers rate-limit it to 4 ms.
- **The MAC filter lives in software.** If a driver enables the chip's own
  unicast filter, IPv6 NDP and Router Advertisements are lost before the stack
  sees them.
- **Both DHCP clients are compiled out when unwanted.** `DhcpClient` is
  replaced by `EmptyDhcpClient` when `ipConfig` is a `StaticIpConfig`, and
  `Dhcpv6Client` by `EmptyDhcpv6Client` when `wantDhcpv6` is false - the empty
  types keep the members drivers touch unguarded (`enabled`, `restart()`,
  `service()`) as no-ops, so call sites compile unchanged.
- **Buffer sizing comes entirely from `Traits`** (`NetTraits.hpp`). The stack
  costs roughly 40–45 KB with `DefaultNetTraits`; `tcpConnections`,
  `tcpRxBytes`/`tcpTxBytes` and `packetPoolSize` are the dominant terms. A
  `NetTraitsLike` concept check reports a missing knob at the point of use.
- **`udpBind` scans `udpPool` for `!s.used`**, so at most
  `Traits::udpSockets` sockets can be open at once, and `UdpDemux` has the same
  number of dispatch slots. Both DHCPv4 and DHCPv6 consume one each when
  enabled.

## Known limitations

- Single-context only: the whole stack (and the packet pool) assumes it runs in
  one poll loop. It is not interrupt-safe and has no locking.
- No routing table. IPv4 next-hop selection is "same subnet or gateway";
  IPv6 is "on-link prefix or `v6Router`". One interface only.
- No IP forwarding — the stack is a host, never a router for transit traffic,
  even when `RouterAdvertiser` makes it advertise itself as a default router.
- `onFrame` decides zero copy per protocol: only UDP keeps the pool packet.
  A TCP payload is always copied into the connection's receive ring.
- Multicast group membership is capped at 4 groups per family in
  `HostContext`, independent of `Traits`.

## See also

- [LinkAndL3](LinkAndL3.md) — Ethernet framing and the family dispatcher
- [Ipv4](Ipv4.md), [Ipv6](Ipv6.md)
- [Arp](Arp.md), [NeighborCache](NeighborCache.md)
- [Udp](Udp.md), [Tcp](Tcp.md)
- [Icmp](Icmp.md), [Slaac](Slaac.md), [RouterAdvertiser](RouterAdvertiser.md)

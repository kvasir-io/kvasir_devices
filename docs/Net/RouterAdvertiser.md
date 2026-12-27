# RouterAdvertiser.hpp

## Purpose

`RouterAdvertiser` sends ICMPv6 Router Advertisements (RFC 4861 §4.2) — the
messages that make a device a *router* in IPv6 terms. It is the piece needed
when the device runs its own network segment, for example as a WiFi access
point or as the master on a wired segment: the periodic advertisements tell
stations the on-link `/64` prefix (with the Autonomous flag so they configure
themselves via SLAAC), whether to additionally consult a DHCPv6 server via the
Managed/Other flags, and that our link-local address is their default router.
It is a sender only — it builds one fixed-layout frame and has no state beyond
its config and a next-send timestamp.

## Key types / API

```cpp
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct RouterAdvertiser {
    struct Config {
        Ipv6Address prefix{};                       // on-link /64
        bool        autonomous{true};               // stations SLAAC from the prefix
        bool        managed{false};                 // addresses also via DHCPv6
        bool        other{false};                   // other config via DHCPv6
        std::chrono::seconds      routerLifetime{1800};
        std::chrono::seconds      prefixValid{2 * 60 * 60};
        std::chrono::seconds      prefixPreferred{30 * 60};
        std::chrono::milliseconds interval{15'000};
    };

    HostContext<Traits>& host;
    Config               cfg{};
    bool                 running{false};
    time_point           nextAt{};

    explicit RouterAdvertiser(HostContext<Traits>& h);

    void start(Config c);                    // also joins ff02::2
    void stop();
    void service(time_point now);            // from NetStack::serviceSlow
    void onRouterSolicit(time_point now);  // from icmpv6OnReceive
};
```

## Data flow

### Receive

None directly. `icmpv6OnReceive` calls `onRouterSolicit(now)` when a
station sends a Router Solicitation (type 133); that simply sets `nextAt =
now`, so the next `service()` emits an advertisement immediately. If `running`
is false the solicitation is ignored.

### Transmit

1. `NetStack::serviceSlow` calls `service(now)`.
2. `service` returns immediately unless `running` and `host.hasV6()`. Once
   `now >= nextAt` it calls `advertise()` and schedules
   `nextAt = now + cfg.interval`.
3. `advertise()` builds one complete frame on the stack —
   `EthHeader::Size + Ipv6Header::Size + 56` bytes — with no allocation:
   - Ethernet header to `ipv6MulticastMac(ff02::1)` = `33:33:00:00:00:01`,
     source `host.mac`, EtherType IPv6. No neighbor resolution is needed
     because a multicast MAC is derived arithmetically from the group address.
   - RA body (16 bytes): type 134, current hop limit 64, flags byte
     `(managed ? 0x80 : 0) | (other ? 0x40 : 0)`, router lifetime, and zero
     (= unspecified) for reachable time and retrans timer.
   - Source Link-Layer Address option (type 1, length 1): `host.mac`.
   - Prefix Information option (type 3, length 4): prefix length 64, flags
     `0x80 | (autonomous ? 0x40 : 0)` (the on-link bit is always set), valid
     and preferred lifetimes, then the 16-byte prefix.
   - IPv6 header from `host.v6LinkLocal` to `ff02::1`, next header 58, **hop
     limit 255**, then the ICMPv6 checksum over the pseudo-header.
4. The frame goes out through `host.sendFrame(...)`, whose return value is
   deliberately discarded — a dropped advertisement is re-sent on the next
   interval.

```mermaid
sequenceDiagram
    participant Station
    participant ICMPv6 as icmpv6OnReceive
    participant RA as RouterAdvertiser
    participant Sink as host.sendFrame
    Station->>ICMPv6: Router Solicitation (ff02::2)
    ICMPv6->>RA: onRouterSolicit(now)
    RA->>RA: nextAt = now
    Note over RA: NetStack::serviceSlow -> service(now)
    RA->>Sink: Router Advertisement (ff02::1)
    Sink-->>Station: 33:33:00:00:00:01
```

## How to use it

The advertiser is a public member of `NetStack`, so it is reached through the
driver. An access point that also runs a DHCPv4 and a DHCPv6 server starts all
three once the link is up:

```cpp
dhcpd.start({.poolBase = "192.0.2.100"_ip, .poolSize = 8});
dhcpd6.start({.poolBase = Kvasir::Net::Ipv6Address{"2001:db8:1::100"},
              .poolSize = 8});
eth.joinMulticast(Kvasir::Net::Ipv6Address{"ff02::1:2"});   // All-DHCP-Agents

// Announce ourselves as the IPv6 router: stations SLAAC from the prefix and
// (Managed/Other) additionally consult our DHCPv6 server.
eth.stack.advertiser.start({
  .prefix  = Kvasir::Net::Ipv6Address{"2001:db8:1::"},
  .managed = true,
  .other   = true,
});
```

The matching AP setup gives the device the `::1` address of the same prefix:

```cpp
(void)eth.startAp({.ssid       = "example-ap",
                   .passphrase = "example-ap-pass",
                   .ip         = "192.0.2.1"_ip,
                   .subnet     = "255.255.255.0"_subnet_mask,
                   .v6         = Kvasir::Net::Ipv6Address{"2001:db8:1::1"}});
```

`stop()` halts advertising; note it does not send a lifetime-zero
advertisement, so stations keep the default route until it ages out.

## Invariants & gotchas

- **`start()` joins `ff02::2` (all-routers).** That is where stations send
  Router Solicitations, and the IPv6 layer only accepts multicast destinations
  it has joined. Populating `cfg` by hand instead of calling `start()` produces
  an advertiser that broadcasts but never answers a solicitation.
- **`service()` requires `host.hasV6()`.** The advertisement is sourced from
  `host.v6LinkLocal`, so nothing is sent until the link-local address exists.
- **Hop limit 255 is mandatory** for NDP messages (RFC 4861 §6.1.2) — receivers
  use it to prove the message was not forwarded. Do not "normalise" it to
  `Traits::ipv6HopLimit`.
- **The frame layout is hard-coded at 16 + 8 + 32 = 56 bytes** of ICMPv6 body,
  and every option offset in `advertise()` is a literal. Adding an option means
  updating `raLen`, the offsets and the array size together.
- **The on-link (L) flag is always set**, independent of `cfg.autonomous`. Only
  the A flag is configurable.
- **The prefix must genuinely be `/64`** — the length byte is hard-coded to 64,
  and peer SLAAC implementations (including this stack's own) reject anything
  else.
- **`onRouterSolicit` only re-arms the timer.** It does not send immediately,
  so the response latency is bounded by the `serviceSlow` period (a few
  milliseconds in the drivers), and it does not apply the RFC's randomised
  delay — a solicitation storm produces one advertisement per `serviceSlow`
  pass.
- **This makes the device advertise itself as a default router, but the stack
  does not forward IPv6 traffic.** Stations will send off-link traffic to us
  and it will be dropped. That is fine for an isolated segment, and wrong on a
  network with real upstream connectivity.
- **Nothing here depends on `NetTraits`** other than the `Traits` parameter
  threaded through `HostContext`; the timing knob is `cfg.interval`.

## Known limitations

- Exactly one prefix per advertisement, and no Route Information, MTU, RDNSS or
  DNSSL options.
- No randomised advertisement interval (RFC 4861 wants
  `MinRtrAdvInterval`/`MaxRtrAdvInterval` jitter), no initial burst of rapid
  advertisements after `start()`, and no rate limit on solicited replies.
- Solicited advertisements are always multicast to `ff02::1`, never unicast to
  the soliciting station.
- `stop()` does not emit a final advertisement with `routerLifetime = 0`
  to withdraw the default route.
- The transmit path uses `host.sendFrame`, i.e. the copying path — one copy
  into a pool packet on drivers that use `packetSink`. Irrelevant at a 15 s
  interval.
- Failure to send is silently ignored (`(void)host.sendFrame(...)`).

## See also

- [Slaac](Slaac.md) — the client side, which consumes these advertisements
- [Icmp](Icmp.md) — `icmpv6OnReceive`, which dispatches Router Solicitations
  here and Router Advertisements to `Slaac`
- [Ipv6](Ipv6.md) — `Ipv6Header::write`, `icmp6::` constants, multicast handling
- [NetStack](NetStack.md) — `serviceSlow` and access via `stack.advertiser`
- [LinkAndL3](LinkAndL3.md) — `ipv6MulticastMac` and `EthHeader::write`

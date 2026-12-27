# Slaac.hpp

## Purpose

`Slaac` is the IPv6 Stateless Address Autoconfiguration client: it derives a
link-local address from the MAC, runs Duplicate Address Detection on it,
solicits a router, and builds a global address from the advertised prefix —
running DAD again before committing it. It is a flat state machine driven from
`serviceSlow`, with no allocation and no callbacks, because address
configuration on a device like this must be observable (`host.v6HasGlobal`)
rather than event-driven. The design decision worth knowing up front: with a
link-local DAD conflict IPv6 is off, and the address is tested again every 30 to
60 s until it is free; a global DAD conflict falls back to link-local-only.

## Key types / API

```cpp
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct Slaac {
    enum class State { start, dadLl, soliciting, configured, linkLocalOnly };

    State        state{State::start};
    time_point   next{};
    std::uint8_t rsCount{0};
    std::uint8_t linkLocalProbesLeft{0};   // not sent yet
    Ipv6Address  tentative{};    // the address currently undergoing DAD
    time_point   linkLocalDadUntil{};
    bool         conflict{false};

    Slaac(HostContext<Traits>& h, NdpResolver<Clock, Traits>& n);

    bool ready() const;       // configured || linkLocalOnly
    bool hasGlobal() const;  // configured

    // Called by icmpv6OnReceive:
    bool isTentative(Ipv6Address a) const;
    void noteConflict(Ipv6Address target);
    void onRouterAdvert(PrefixAdvertisement const& advertisement, time_point now);

    // Called by NetStack::serviceSlow:
    void service(time_point now);
};
```

The results are published in `HostContext`: `v6LinkLocal`, `v6Global`,
`v6HasGlobal`, `v6Prefix`, `v6Router`, `v6DadConflict`.

## Data flow

`Slaac` has no receive path of its own; `icmpv6OnReceive` pushes events into
it. `service(now)` advances the machine:

1. **`start`** — a random 200 ms to 1 s after the link came up (`firstQuestion`, `LeaseTimers.hpp`;
   RFC 4862 section 5.4.2 delays an interface's first messages by up to a second; none with
   `dadTransmits` 0), `beginLinkLocalDad(linkLocalFromMac(host.mac), now)`:
   stores the candidate in `tentative`, clears `conflict`, sends the DAD
   Neighbor Solicitations (`ndp.sendDadProbes`, source `::`, destination the
   solicited-node multicast address), `Traits::dadWait` apart: each that leaves sets
   `linkLocalDadUntil`, when the next is due or the test over, to `now + Traits::dadWait`.
2. **`dadLl`** — once every solicitation has left and `linkLocalDadUntil` passes: if `conflict` was set, `stayOff`
   (below), else commit the address. Commit means
   `host.v6LinkLocal = tentative`, then an MLD Report for every group listened
   on (`Host::forEachV6ListenedGroup`: the joined ones - mDNS's ff02::fb among
   them - and the solicited-node groups; never `ff02::1`, RFC 2710 section 5),
   now from the link-local address: RFC 3590 section 4, "Once a valid
   link-local address is available, a node SHOULD generate new MLD Report
   messages for all multicast addresses joined on the interface". The
   solicited-node group's report at the start of DAD left from `::`, which a
   snooping switch may ignore, and a group joined before the commit had none.
   Move to `soliciting` with `next = now`, `rsCount = 0`.
3. **`soliciting`** — every `Traits::slaacRsRetry` (4 s), send a Router
   Solicitation via `ndp.sendRs()` until `rsCount` reaches
   `Traits::slaacRsRetries` (3), then fall to `linkLocalOnly`. One the link
   refuses is no attempt: it goes on the next pass.
4. **`onRouterAdvert(advertisement, now)`** — the screened Prefix Information
   option arrives as one `PrefixAdvertisement{prefix, router, validLifetime,
   preferredLifetime, routerLifetime}` (each a `Seconds32`) rather than as three
   adjacent lifetimes, which no signature and no concept could tell apart. The
   deadlines it derives are `HostTime` points (Host.hpp: the clock's time since
   its epoch in milliseconds, since `HostContext` is not templated on a Clock),
   `HostContext::infiniteLifetime` for RFC 4862's all-ones "for ever".
   Accepted in `soliciting`, `linkLocalOnly` **and `configured`**. That last
   one is what makes renumbering work; it used to return early, which is why an
   address once configured never changed again. Records `host.v6Prefix`,
   updates the default router (see below), then either **refreshes** the
   existing entry for the derived address or **adds** a new one and starts DAD
   on it. Several addresses may be tentative at once, so the tentative flag
   lives per entry in `host.v6Addresses` rather than in `Slaac::tentative` —
   that field is now only the boot-time link-local probe.
5. **address ageing** — runs every `service(now)`, independent of the state:
   an entry past its preferred lifetime is marked `deprecated` (still ours,
   still answered on, no longer chosen as a source), and one past its valid
   lifetime is removed, tentative or not. `settleState()` then drops the machine back to
   `linkLocalOnly` if nothing is left.
6. **`configured` / `linkLocalOnly`** — terminal; `service` does nothing.

**A solicitation the link refuses asked nobody.** RFC 4862 section 5.4 calls an address
unique when nobody objects "within RetransTimer milliseconds after having sent
DupAddrDetectTransmits Neighbor Solicitations". So the ones a full ring refused go on a later pass,
the address counted once (`address_probes_refused`), and the wait runs from the last that left -
for the link-local address, one from a prefix (`probesLeft` of its entry) and one of DHCPv6
alike. A link that never takes a frame leaves the host without the address, and the counter says so.

Conflicts arrive from `icmpv6OnReceive`:

- a Neighbor Advertisement whose target `isTentative(...)` → somebody is
  defending the address;
- a Neighbor Solicitation from `::` for a target that `isTentative(...)` →
  somebody else is running DAD for the same address - if it is a valid probe
  (RFC 4861 section 7.1.1): sent to a solicited-node group, without a Source
  Link-Layer Address option. Any other is discarded first
  (`nd_dad_not_solicited_node`, `nd_dad_with_source_address`) and costs no
  address.

Both call `noteConflict(target)`. The address matters: a conflict on the
link-local address costs IPv6 until a later test finds it free, while a
conflict on a global address drops that one entry and leaves the others alone.

A global address that failed is not formed again from the next advertisements, which arrive within
seconds: it is remembered (`host.v6DadFailed`) for `Traits::dadRetry`, and until the link goes. The
first advertisement after that forms and tests it again. No router is asked for one: RFC 4861
section 6.3.7 has a host "desist from sending additional solicitations" once it was answered.

**Another node has the link-local address** (`stayOff`). RFC 4862 section 5.4.5: a duplicate
"MUST NOT be assigned to an interface", and for one made from the hardware address "IP operation
on the interface SHOULD be disabled", by which it means IPv6. So the address stays `::`: nothing
answers on it, no router is asked, no advertisement forms another address from the same
identifier, no DHCPv6 question leaves. Datagrams to a joined group are still handed on. IPv4
goes on, but two nodes with one hardware address disturb each other there too: a switch sends the
frames to whichever spoke last. The way back needs nobody: the whole test runs again
`Traits::dadRetry` to twice that later (30 to 60 s, at random, so that two nodes that found each
other do not meet again), and 0.2 to 1 s after a link that came up. An address that became free
is therefore in use 61 s later at the latest. The RFC leaves the way out to a person who assigns
another identifier; it asks for a test "prior to assigning" and forbids no second one.

**Our own probe, handed back** by a looped wire, a switch or an access point, is no other node's.
Nothing in the frame says so by itself: a node with our link-local address has our hardware address
too, so its probe has the same source, target and group, and neither a driver nor the stack drops a
frame for its source. RFC 7527 has each probe carry a random number (the Nonce option of RFC 3971,
eight octets): `NdpResolver::dadNonce`, from the host's secret and the address. A probe with our
number is dropped and counted (`nd_dad_own_probe`: there is a loop on the link; section 4.2); one
with another number, or with none, is a conflict.

- **The secret has to differ from board to board** (`HostContext::secret`, from a random source at
  every start). With a key that is a constant of the image, two boards of it with one hardware
  address that probe at the same time take each other's probe for their own, and both use the
  address.
- **Two deviations from RFC 7527 section 4.1.** The number is the same for every probe of an address
  between two starts; the RFC has a new one for each and stores it. And the test ends when it would
  have ended without the loop; the RFC sends another MAX_MULTICAST_SOLICIT (3) probes, RetransTimer
  apart, once one came back.
- **What it cannot tell:** an advertisement somebody sends in our place, as an access point does
  that answers for its stations, is a conflict whatever address it names.
The address a DHCPv6 server assigned goes through the same two calls while it
is tested (`host.v6DhcpTentative`): `isTentative` knows it, and `noteConflict`
sets `host.v6DhcpConflict` for its client, which declines it
([Dhcpv6Client](Dhcpv6Client.md)).

```mermaid
stateDiagram-v2
    [*] --> start
    start --> dadLl: send DAD NS for fe80::EUI64
    dadLl --> soliciting: dadWait elapsed, commit + MLD
    dadLl --> start: another node has it, again in dadRetry to 2 x dadRetry
    soliciting --> soliciting: RS every slaacRsRetry
    soliciting --> linkLocalOnly: slaacRsRetries exhausted
    soliciting --> configured: onRouterAdvert adds an address
    linkLocalOnly --> configured: onRouterAdvert adds an address
    configured --> configured: further RAs refresh or add
    configured --> linkLocalOnly: last address expired or lost DAD
```

## How to use it

`NetStack` constructs it and drives it; there is nothing to call:

```cpp
NdpResolver<Clock, Traits> ndp{host};
Slaac<Clock, Traits>       slaac{host, ndp};

void serviceSlow(time_point now) {
    arp.service(now);
    ndp.service(now);
    slaac.service(now);
    ...
}
```

Applications observe the result through `HostContext`, in the main loop:

```cpp
if(!haveV6ll && eth.host.hasV6()) {
    haveV6ll = true;
    UC_LOG_D("IPv6 link-local: {}", eth.host.v6LinkLocal);
    eth.joinMulticast(Kvasir::Net::Ipv6Address{"ff02::6:7708"});
}
if(!haveV6g && eth.host.v6HasGlobal) {
    haveV6g = true;
    UC_LOG_D("IPv6 global (SLAAC): {}", eth.host.v6Global);
}
```

Tuning knobs in `NetTraits`:

```cpp
struct MyTraits : Kvasir::Net::DefaultNetTraits {
    static constexpr std::chrono::milliseconds dadWait{1000};
    static constexpr std::chrono::milliseconds dadRetry{30 * 1000};
    static constexpr std::chrono::milliseconds slaacRsRetry{4000};
    static constexpr std::uint8_t              slaacRsRetries = 3;
};
```

## Invariants & gotchas

- **A prefix or an address there is no room for is counted** (`slaac_no_room`): the
  on-link prefix table and the address table are `Traits::slaacAddresses` long, and an
  advertisement with one prefix more used to lose it with a log line nobody reads on a
  board.

- **`host.v6LinkLocal` is `::` until its test has ended**, at the first
  start as after a link that came back: nothing is answered on it and
  nothing sent from it (RFC 4862 section 5.4: "A tentative address is not
  considered "assigned to an interface" in the traditional sense", and
  packets to it "should be silently discarded"). That is the random wait and
  `dadWait`, 1.2 to 2 s after the link. The drivers used to enter it when
  the link came up, and a device answered a ping to it before it had asked
  whether it is anybody else's. `hasV6()` says that it is there, not that a
  global address is: use `slaac.ready()` or `host.v6HasGlobal()`. A radio
  that opens its own access point enters it at once: the network is new.
- **`host.mac` must be valid before the first `service()` call.** The `start`
  state derives the link-local address from it exactly once and never
  revisits it; a driver that learns its MAC from OTP later (as `Cyw43Raw` does)
  must set `host.mac` before servicing the stack.
- **Lifetimes are honoured, so an address can vanish under you.** Anything
  caching `host.v6Global()` across polls can find it expired or replaced;
  read it when you need it. `isForUs` and `ownsV6` cover every address the
  device holds, deprecated ones included, so inbound traffic keeps working
  through a renumbering. An address whose valid lifetime is over leaves the
  table through `host.dropV6Address`, which counts it in `host.v6AddressesLost`:
  TCP connections on it end with `addressLost` (RFC 4862 section 5.5.4, [Tcp](Tcp.md));
  a deprecated one keeps them.
- **A reduction in valid lifetime is refused or clamped**, per RFC 4862
  section 5.5.3 (e) — see the two-hour rule in the header comment; an infinite
  lifetime is cut to two hours at most. "Advertise lifetime 0 to withdraw a
  prefix" therefore does **not** remove the address, by design: it deprecates it
  at once (the preferred lifetime of 0 is taken) and leaves the valid lifetime to
  the two-hour rule. The prefix leaves the on-link list (RFC 4861 section 6.3.4).
- **`Traits::slaacAddresses` bounds how many prefixes can be held.** When it is
  full, a new prefix is refused with a `NET_LOG_W` line rather than evicting one
  — silently dropping an address a router just told us to use would be worse
  than saying so.
- **`conflict` is cleared only by `beginLinkLocalDad`.** It applies to the
  boot-time link-local probe only; global addresses carry their own tentative
  flag per entry.
- **`isTentative` returns false for the unspecified address**, which is what
  keeps a DAD probe from matching itself.
- **DAD sends `Traits::dadTransmits` probes `Traits::dadWait` apart** (1 and 1 s by default: RFC
  4862's DupAddrDetectTransmits and RFC 4861's RetransTimer), and the address is tested for as
  long again after the last.
- **MLD reports are unsolicited**: at the start of DAD for the address's
  solicited-node group (from `::`), and for every group again once the
  link-local address is committed (RFC 3590 section 4). They matter on
  switches that snoop MLD: without them the solicited-node multicast traffic
  (i.e. all inbound NDP) and a joined group (mDNS's ff02::fb) can be filtered
  before they reach us (RFC 4541 section 3: of the link-scope groups only
  ff02::1 is flooded).
- **`host.v6DadConflict` is sticky.** Nothing ever clears it; it is a
  diagnostic latch: there was a duplicate since the start. Whether there is
  one now, `hasV6()` says.

## The resolver a router names

A Recursive DNS Server option of an advertisement (RFC 8106 section 5.1; type 25) names the
resolver of a network that has no DHCPv6 - or beside it. `onRecursiveDnsServer(server,
lifetime, now)` takes the option's first address into `host.v6DnsServer` with its lifetime
(`host.v6DnsUntil`, on the host timeline like an address's): all ones is "for ever", zero
"MUST no longer be used" - it withdraws that address, and only that address, at once. An
advertisement that names it again renews it; `service` forgets it when the lifetime has run
out, and `restart()` when the link is lost. A resolver a DHCPv6 server named
(`host.v6DnsFromDhcp`) is not replaced: "the DNS information from DHCP takes precedence
over that from RAs" (section 5.3.1). An address the application writes there itself has no
lifetime: the default of `v6DnsUntil` is "never".

One resolver is kept (the RFC recommends room for three); the DNS Search List option
(type 31) is not read - this resolver takes whole names only.

## The MTU a router advertises

The MTU option of an advertisement (RFC 4861 section 4.6.4; type 5) is what a network's
routers know about the link that the link's type does not say - a tunnel behind it, a bridge
that takes less. `onLinkMtu(mtu)` copies it into `host.v6LinkMtu` "so long as the value is
greater than or equal to the minimum link MTU [IPv6] and does not exceed the maximum LinkMTU
value specified in the link-type-specific document" (section 6.3.4): from 1280 to
`Traits::ipMtu`; anything else changes nothing. A later advertisement replaces it,
`restart()` forgets it. Two layers read it, and need each other:

* the IPv6 layer fragments by it (`Ipv6Layer::payloadLimit`), so that a datagram that does
  not fit is fragmented here and not dropped at the router;
* TCP sizes its segments by it (`Tcp::linkMss`): the SYN offers the MTU less sixty octets,
  and a connection sends no more, whatever the peer takes ([Tcp](Tcp.md)). Without that
  every full segment would be two fragments for the life of the connection.

A connection that is already open when the value shrinks keeps its segment size; what no
longer fits is fragmented.

## Known limitations

- Interface identifiers are modified EUI-64 derived from the MAC only. No
  RFC 7217 stable-privacy addresses and no RFC 4941 temporary/privacy
  addresses, so the hardware address is exposed in every packet.
- Up to `Traits::slaacAddresses` (3) prefixes; every Prefix Information
  option of an RA is walked, and a prefix past that bound is refused (see
  above).
- Only `/64` Autonomous prefixes are accepted (enforced in
  `icmpv6OnReceive`).
- One default router, not a Default Router List: `host.v6Router` is whatever
  sent the last accepted RA. Its Router Lifetime is honoured - zero withdraws
  it and it ages out otherwise (`updateDefaultRouter`, `expireDefaultRouter`)
  - and unreachability detection (`neighborReachability`, on by default;
  [NeighborCache](NeighborCache.md)) notices it dying sooner.
- No M/O flag handling here — the DHCPv6 client is enabled statically via
  `Config::enableDhcpv6`, not by the router's Managed/Other bits.
- The RS is sent from `host.v6LinkLocal`, so solicitation only starts after
  link-local DAD has committed.

## See also

- [Ipv6](Ipv6.md) — `NdpResolver::sendDadNs` / `sendRs` / `sendMldReport`
- [Icmp](Icmp.md) — the ICMPv6 receive handler that feeds `onRouterAdvert`,
  `isTentative` and `noteConflict`
- [RouterAdvertiser](RouterAdvertiser.md) — the sending counterpart, for when
  this device is the router
- [NetStack](NetStack.md) — `serviceSlow` and the `HostContext` fields

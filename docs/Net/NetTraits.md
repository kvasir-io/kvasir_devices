# NetTraits.hpp

## Purpose

`NetTraits.hpp` holds every sizing and timing knob of the software TCP/IP stack in one
place, as a traits type. Because the stack performs no dynamic allocation, all buffers,
caches and rings must be statically sized, and those sizes must be chosen by the
application rather than by the library. Every stack component takes the traits as a
template parameter defaulted to `DefaultNetTraits`, so an application configures the
stack by defining its own traits type instead of editing library headers or juggling
preprocessor macros. The header also states the contracts (`NetTraitsLike`, `ClockLike`)
as concepts, so a missing knob or an unsuitable clock is diagnosed at the point of use
instead of as a deep template instantiation error.

## Key types / API

| Entity | Signature | Notes |
|---|---|---|
| `DefaultNetTraits` | `struct` of `static constexpr` constants | The library defaults; derive from it and override. |
| `ClockLike` | `template<typename C> concept` | Requires `C::time_point`, `C::now()`, `t + std::chrono::milliseconds{}` and `t < t`. |
| `NetTraitsLike` | `template<typename T> concept` | Requires **every** constant a stack component reads — sizing, timing, retry and feature knobs alike — to exist and be convertible to its expected type. |
| `net_traits_of_t` | `template<typename Config> using net_traits_of_t = ...` | `typename Config::Traits` if the config names one, otherwise `DefaultNetTraits`. |
| `detail::pickNetTraits` | `template<typename Config> consteval auto pickNetTraits()` | Implementation detail of `net_traits_of_t`; returns a `std::type_identity`. |

`DefaultNetTraits` members, grouped:

| Group | Members (with defaults) |
|---|---|
| Frame sizing | `ethMtu = 1536`, `ipMtu = 1500` |
| IP reassembly | `ipReassemblyBytes = 2560`, `ipReassembly = 2000ms` |
| ARP | `arpCacheEntries = 8`, `arpPending = 4`, `arpEntryTtl = 60000ms`, `arpRequestRetry = 1000ms` (also the per-address gap, RFC 1122 2.3.2.1), `arpRequestRetries = 4`, `arpProbeTime = 1000ms` (the test of a leased address; 6 s is RFC 5227's schedule); `neighborReachability = true` (neighbour unreachability detection for both families, RFC 4861 7.3 / RFC 1122 2.3.2.1: a neighbour in use is probed by unicast instead of aged out), `neighborReachableTime = 30000ms`, `neighborDelayFirstProbe = 5000ms`, `neighborMaxProbes = 3` |
| IPv6 / NDP / SLAAC | `ndpCacheEntries = 8`, `ndpPending = 4`, `ndpEntryTtl = 60000ms`, `ndpRetry = 1000ms`, `ndpRetries = 3`, `ipv6HopLimit = 64`, `slaacRsRetry = 4000ms`, `slaacRsRetries = 3`, `dadWait = 1000ms` (RetransTimer: between two probes of an address, and after the last), `dadRetry = 30000ms` (after a duplicate of the link-local address: tested again once to twice that later) |
| the DHCP client nobody answers | `dhcpSilence = 30000ms`: requests out that long (three at least) and no reply - the client says so, and a link driver whose attachment can be made anew makes it anew (the radio joins again); doubled per verdict in a row, to 8 x; a lease that is held is asked for on each new attachment and watched the same way; 0 switches the watch and the question off ([DhcpClient](DhcpClient.md#a-network-that-does-not-answer)) |
| the silent link | `linkSilence = 30000ms`: frames out and none in that long, then the neighbour heard from last is asked `ndpRetries` times `ndpRetry` apart, and unanswered the driver restarts its chip; 0 switches the watch off ([NetStack](NetStack.md#the-silent-link)) |
| Packet pool | `packetPoolSize = 32`, `packetHeadroom = 96` |
| UDP | `udpSockets = 8`, `udpRxDatagrams = 16` |
| TCP | `tcpConnections = 8`, `tcpListeners = 4`, `tcpBacklog = 8`, `tcpRxBytes = 4096`, `tcpTxBytes = 4096`, `tcpMss = 1460`, `tcpRtoStart = 1000ms`, `tcpRtoMin = 200ms` (the least the timeout adds to the round trip), `tcpRtoMax = 60000ms` (RFC 6298 2.5's floor for a cap), `tcpMaxRetries = 8` (R2: data given up after 102.7 s at a short round trip, an unanswered SYN after 243 s), `tcpTimeWait = 10000ms` (2·MSL, shortened: RFC 9293 asks for 4 min), `tcpTimeWaitGivesWay = true` (with no slot free the longest-lingering released connection gives its slot up; `false`: the linger is always served out) |
| Driver TX | `txStagingFrames = 16`, `txStagingReserve = 0` (frames of that ring TCP's new data and a bulk port's datagrams leave free for what cannot wait - acknowledgements, window updates, retransmissions, other layers' frames; with it a connection has one plain acknowledgement in the ring, the newest; less than `txStagingFrames` - [TxStagingRing](TxStagingRing.md#a-reserve-for-what-cannot-wait)) |
| DNS | `dnsQueries = 2`, `dnsCacheEntries = 4`, `dnsResponseBytes = 1232` (the reply size announced to the server, EDNS(0); 512 or less: none is announced - no buffer of this size exists), `dnsOverTcp = true` (a truncated reply is asked again over TCP, RFC 7766), `mdnsProbe = true` (the mDNS responder asks for its name before it uses it and takes another when somebody has it, RFC 6762 section 8), `dnsRetries = 3`, `dnsTimeout = 2000ms`, `dnsMaxTtl = 3600s`, `dnsMaxNegativeTtl = 300s` (`Seconds32`; the cap on a cached NXDOMAIN / NODATA, at most `dnsMaxTtl` - RFC 2308 section 5) |
| mDNS querier | `mdnsQueries = 0` (`.local` lookups at once, RFC 6762 section 5.1; 0: none built - [Mdns](Mdns.md)) |
| Admin port | `adminServer = false` (a [LineCommandServer](LineCommandServer.md) does not compile until a firmware sets it), `adminSessionRate = 10 / s` |

**Durations are `std::chrono` types.** Width in the type, unit in the type: every
timing knob is a `std::chrono::milliseconds` (or `std::chrono::seconds` where the
protocol denominates in seconds, e.g. `dnsMaxTtl`), and the old `Ms` / `Seconds`
name suffixes are gone. A knob feeds deadline arithmetic directly
(`now + Traits::dadWait`); the only places a raw count is extracted are the
scaled-integer RTO state and the wire codecs, via `.count()` at the boundary.

`ethMtu` is the largest Ethernet frame ever built or received, header included and the
MAC-appended FCS excluded. `ipMtu` is the IPv4 payload MTU, i.e. the frame MTU minus the
14-byte Ethernet header and a 20-byte IPv4 header. `packetHeadroom` is sized for the
worst case the stack prepends in place: UDP (8) + IPv6 (40) + Ethernet (14), plus room
for link-layer framing such as the CYW43 SDPCM headers.

## How to use it

Derive, override the two knobs the application cares about, and name the result in the
driver config:

```cpp
struct WifiNetTraits : Kvasir::Net::DefaultNetTraits {
    static constexpr std::size_t tcpConnections = 20;
    static constexpr std::size_t packetPoolSize = 32;
};

struct NetCfg {
    using Traits = WifiNetTraits;

    static constexpr MacAddress mac = "de:ad:be:ef:00:02"_mac;
    static constexpr std::string_view hostname = "rp2350-cyw43";
    static constexpr DhcpIpConfig     ipConfig{};
    static constexpr bool             enableDhcpv6 = true;
};
```

The driver resolves the traits once and passes them down:

```cpp
using Traits = Kvasir::Net::net_traits_of_t<Config>;   // Cyw43Raw.hpp / W5500_raw.hpp
```

## Invariants & gotchas

- The traits type is a pure compile-time bag of constants. It is never instantiated, has
  no state, and must contain only `static constexpr` members.
- Always derive from `BaseNetTraits` (or a `Profile`) and let `ResolvedTraits` /
  `net_traits_of_t` do the flattening, rather than writing a flat traits type from
  scratch: `ResolvedTraits` defines the derived constants and inherits the loose timing
  knobs, which together are exactly what `NetTraitsLike` requires. Since the concept now
  lists every constant a component reads, a from-scratch type missing one is rejected at
  the point of use instead of compiling until a deeper instantiation fails.
- Changing a knob changes the size of statically allocated objects. `packetPoolSize` and
  `packetHeadroom` together fix `PacketPool::SlotSize`, and `tcpConnections × (tcpRxBytes
  + tcpTxBytes)` dominates the RAM footprint. On an RP2350 (520 KB SRAM) the defaults
  cost roughly 40–45 KB; a single TCP connection with 1 KB rings is about 3 KB.
- The receive queues are not bounded by the pool, and `validateTraits` does not try:
  `udpSockets × udpRxDatagrams` (plus the service sockets') and the TCP segments kept in
  their packets (`tcpConnections × (tcpRxChunks - 1)`) come to 2.2 to 7.4 times the
  frame slots in every shipped profile and in the defaults - a bound would reject them
  all, or shrink the queues below the bursts they are sized for. The pool keeps its last
  two frame slots from those queues at run time instead (`PacketPool::receiveReserve`,
  see Packet.md); `test_udp_pool` prints each profile's demand against its pool.
- `packetHeadroom` must be at least as large as the total header stack any layer prepends
  in place, including link-layer framing. Under-sizing it does not fail to compile — the
  `prepend` call fails at runtime and the layer silently falls back to the copying path
  (or drops the frame).
- Two traits types produce two unrelated sets of stack types. `Packet<TraitsA>` and
  `Packet<TraitsB>` are distinct types and cannot be exchanged.
- `ethMtu` must fit the `std::uint16_t` offsets used by `Packet` (see
  [Packet.md](Packet.md)); `packetHeadroom + ethMtu` is the slot size.

## Known limitations

- `NetTraitsLike` is only as exhaustive as it is kept: it requires every `Traits::X` the
  components read today (the once-missing `arpRequestRetry`, `ndpRetry`,
  `slaacRsRetry`, `dadWait`, `arpProbeTime`, `tcpRtoStart`, `tcpRtoMax`, `tcpMaxRetries`,
  `tcpTimeWait`, `tcpTimeWaitGivesWay`, `tcpFinWait2`, `tcpMssProbeInterval`, `tcpArenaBlocks`, `sntpPoll`, `sntpTimeout`,
  `ptpDelayReqInterval` and their siblings included), but a component that starts
  reading a new constant must also add it to the concept — the invariant is stated in the
  comment above the concept, and nothing enforces it mechanically.
- `ClockLike` is declared here but is not part of `NetTraitsLike`; it constrains the
  separate `Clock` template parameter that most stack components take.
- Several fixed sizes are *not* traits knobs and cannot be configured — most visibly the
  multicast group arrays in `HostContext`, which are hard-coded to four entries per
  family (see [Host.md](Host.md)).

## See also

- [Packet.md](Packet.md) — consumes `packetPoolSize`, `packetHeadroom`, `ethMtu`.
- [Host.md](Host.md) — `HostContext<Traits>` and the traits-parameterised sinks.
- [TxStagingRing.md](TxStagingRing.md) — consumes `txStagingFrames`.
- [Handles.md](Handles.md) — re-exports the traits as `Stack::Traits`.
- [ByteRing.md](ByteRing.md) — sized by `tcpRxBytes` / `tcpTxBytes` at the TCP layer.

## Feature switches

`TcpFeatures` is deliberately separate from the sizing aggregates. A sizing knob
always costs what it says; a feature knob costs **nothing at all** when it is
off, because the per-connection state is `[[no_unique_address]]`-elided and
every use site is behind `if constexpr`. Turning one off is not a smaller
buffer, it is an absent one.

```cpp
struct MyTraits : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpFeatures features{
        .windowScaling = true,
        .timestamps     = true,
        .paws           = true,
        .sack           = true,
        .sackBlocks    = 4,
    };
};
```

| Field | Default | What it buys | What it costs |
|---|---|---|---|
| `windowScaling` | `true` | Windows above 64 KiB (RFC 7323 §2) | 4 bytes on the SYN; nothing until the buffers exceed 64 KiB |
| `timestamps` | `true` | RTT samples that survive retransmission (RFC 7323 §3) | 12 bytes on **every** segment, 12 off the effective send MSS, ~16 B per connection |
| `paws` | `true` | Rejects segments whose timestamp went backwards (RFC 7323 §5) | A drop path; only load-bearing above ~286 Mbit/s. Folds to off without `timestamps` |
| `sack` | `true` | Several holes repaired per round trip (RFC 2018 / RFC 6675). Without it - off here, or a peer that does not offer it - one hole a round trip, and a loss of the very first segment sent behind a timeout's repair waits for the timer again, not for three duplicates (RFC 6582 §3.2 step 2, [Tcp](Tcp.md#after-a-retransmission-timeout)): in the simulation, 1 to 9 % loss, one transfer of 135, 5 % longer | `sackBlocks × 8 + 12` B per connection; 4 + 8·blocks on ACKs that report holes |
| `sackBlocks` | `4` | Scoreboard depth | 8 bytes each |
| `lossProbe` | `false` | Loss recovery after RFC 8985 ([Tcp](Tcp.md)): the tail loss probe (§7: the last segment again after about two round trips when nothing comes back, without collapsing the window) and loss detection by time (§6: a hole below SACKed data is repaired a reordering window later, not after three duplicates; three duplicates on a path that reorders start nothing; a retransmission that is lost in its turn is sent again when later data is reported held) | 64 B per connection. Needs `sack`, and reads as off without it. Timing: `tcpLossProbeMin` (10 ms, the least a probe waits), `tcpLossProbeAckDelay` (200 ms more while less than two full segments are in flight: the peer may be delaying its ACK) |
| `proportionalRate` | `false` | RFC 9937 in a SACK recovery: the window comes down over the round trip ([Tcp](Tcp.md#what-acts-on-the-window-in-a-recovery)). Needs `sack`, as the next two | any of the three: `TcpRecoveryState`, about 64 B per connection |
| `forwardRto` | `false` | RFC 5682 / RFC 4015: a timeout a delay caused is recognised and taken back | see above |
| `duplicateSack` | `false` | RFC 2883 / RFC 3708: duplicates are reported to the peer, and a recovery that the peer's reports show to be needless is taken back | see above; 8 bytes on an ACK that reports one |

Every one is also negotiated in the handshake, so a switch decides only whether
*this* end offers the option. Turning one off cannot break interoperability, and
turning one on cannot force it onto a peer that did not ask. See
[Tcp.md](Tcp.md#tcp-options) for the wire details.

The profiles set them where the trade-off is clear. `Profile::Minimal` turns
everything off — at a 1 KiB window there is under one segment in flight, so SACK
has no hole to repair and scaling no window to scale. `Profile::Sensor` keeps
only timestamps, because short configuration exchanges live or die on the RTO
rather than on clever hole repair.

`validateTraits<T>()` rejects the combinations that would fail silently: SACK
with a zero-entry scoreboard, SACK with no out-of-order blocks (the receiver
would have nothing to report), and an MSS barely above the per-segment option
overhead.

`footprint<T>()` reports the optional state in `tcpState` rather than hiding
it, so a configuration can be checked against a budget before it is built.

**Template parameter or runtime value?** Almost always: leave it runtime. The
whole stack is already a template on `Traits`, so a `static constexpr` value
passed to an inlined function is folded by the compiler and gains nothing from
being spelled as a template parameter. Measured: converting `keepalive()`'s
`if(Traits::tcpKeepaliveIdle.count() == 0)` to `if constexpr` produced a
**byte-identical** image at `-Os` (95320 either way) — the optimiser was already
discarding the dead body. The `if constexpr` form is kept for consistency with
every other feature gate here and because the language, rather than the
optimiser, then guarantees it; not because it saved anything.

What a template parameter *does* cost is an instantiation per distinct value,
which on a flash-constrained part can make the image larger, and it forecloses
making something runtime later — `Config::poolSize` had to stay a runtime field
for `dhcpd start <size>` to be possible at all.

**What is deliberately NOT a knob.** Protocol constants stay constants: DHCP
message types and BOOTP offsets, the magic cookie, RFC 4862's two-hour rule,
RFC 4861's MIN_DELAY_BETWEEN_RAS, the 0xffffffff infinite-lifetime sentinel. A
knob on any of those is a way to build a stack that is not the protocol, and the
only person it helps is the one who should have filed a bug instead.

**Anything that allocates must appear in it.** `neighbors.slaacAddresses` was
added as a loose policy constant and so was invisible to `footprint<T>()` for a
day: 168 bytes per device that no budget check could see. The rule at the top of
`NetTraits.hpp` — allocating knobs go in a sizing aggregate, timing and policy
knobs stay loose — is what keeps the budget honest, and
`theFootprintModelAddsUp()` in `test_text_and_null_variants.cpp` is what
catches a component added to the breakdown but not to the total.

## Security and liveness knobs

These exist because a remote peer can trigger the behaviour they bound. See
[Security](Security.md) for what each one defends against.

| Trait | Default | Meaning |
|---|---|---|
| `tcpOutOfWindowAckInterval` | 500 ms | One answer of the kind RFC 5961 section 7 limits - a challenge ACK, or the acknowledgement of a segment that is not acceptable and carries no octet or FIN (or a SYN) - a connection, and a handshake in the backlog, in this time; one time for both, as Linux's tcp_invalid_ratelimit (last_oow_ack_time). Never a budget the connections share: what one connection is answered must tell nothing of another (CVE-2016-5696; [Security](Security.md)). The stack sends at most (`tcpConnections` + `tcpBacklog`) such answers an interval. `0` answers every one. |
| `icmpReplyRate` | 50 / s | Budget for ICMP echo replies (RFC 4443 section 2.4(f)). |
| `tcpKeepaliveIdle` | 30000 ms | Silence on an established connection before probing. `0` disables keepalive, and with it the only mechanism that reclaims a slot from a peer that vanished. |
| `tcpKeepaliveInterval` | 5000 ms | Gap between probes. |
| `tcpKeepaliveProbes` | 4 | Unanswered probes before the connection is given up on. |
| `neighborUnsolicitedMayCreate` | `false` | Set to `true` to restore the permissive cache behaviour, where any announcement creates and overwrites entries. Only do this if something on your link depends on gratuitous ARP taking effect immediately. |

Keepalive is a trade-off, not a free win: probing costs a packet per idle
connection per interval, and a device on a battery may prefer a long
`tcpKeepaliveIdle` (or none) over reclaiming slots promptly.

## Assertion messages that carry their numbers

`validateTraits` is a wall of `static_assert`s, and until C++26 none of them could say by how
much a configuration was wrong: the build stopped with "the ring arena cannot honour its own
per-connection reservation" and left you to work out, from four constants in three aggregates,
what it had and what it needed.

`AssertMessage.hpp` fixes that. `assertMessage("prose ", value, " more prose")` is a
`consteval` builder whose result satisfies P2741's requirements for a `static_assert` message,
so a failure now reads:

```
error: static assertion failed due to requirement '48 >= 64':
       The ring arena cannot honour its own per-connection reservation: it has 48
       blocks, but 8 reserving connections x 3 reserved x 2 rings needs 48.
```

Nothing of it exists at run time — verified with `nm` and `strings` against the linked image.
A message too long for its buffer is a compile error rather than a truncation, because writing
past the end of a `std::array` is not a constant expression.

## Client vocabulary: `ClientFailure`, `NameOptions`

Beside `BindFailure` live the two one-line types the clients share.
`ClientFailure` (`none`, `notResolved`, `resolverBusy`, `noSlot`, `noAddress`, `noSocket`, `linkLost`,
`connection`; `resolverBusy` is a lookup that could not start because every query the
resolver runs at once is running - worth trying again, where `notResolved` is an answer;
`noAddress` an open the host has no address for, also worth trying again) answers one
question - did the stack ever hold a connection or a ready socket for the client - and
`TcpClient::reason()` answers the other;
no value appears in both enums. `NameOptions{.want_v6}` is the trailing
argument of `connect(name, …)` / `open(name, …)`, a struct rather than a bool
so the call site reads and the two clients cannot drift apart again.

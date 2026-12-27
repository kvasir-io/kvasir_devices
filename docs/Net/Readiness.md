# Production readiness

An honest assessment of where this stack can be deployed, what it does about
loss and congestion, and the one list of what is not there. Written to be
useful when deciding whether to ship something, not to make the stack look
good. A component's own page may repeat an entry below in more detail; this
page is the list.

## Short answer

**Ready** for devices on a LAN or a controlled network: factory equipment,
building automation, lab instruments, anything behind a gateway that speaks to
known peers. It survives hostile traffic, recovers from loss, and reclaims its
own resources.

**Not ready** to be exposed directly to the internet. It has no TLS or DTLS,
and will not: encryption is out of scope by design, so everything it says is
readable and modifiable by anyone on the path, and a device that faces the
internet sits behind a gateway that terminates TLS. Beyond encryption, the
hardening a directly exposed host wants is incomplete - a keyed initial
sequence number, TIME-WAIT assassination protection, SYN cookies (see
[What is not there](#what-is-not-there)).

**Bounded by its buffers**, not by its options, for high-throughput
multi-connection workloads. Window scaling, SACK, timestamps and PAWS are all
implemented and on by default, so the ceiling is whatever `tcpRxBytes` you
configured, and that memory is preallocated: `tcpConnections × (tcpRxBytes +
tcpTxBytes)` comes out of RAM whether or not the connections exist. Sizing that
budget is the real constraint — see [BufferPlan](BufferPlan.md).

## What "stable" required

Common practice for a TCP stack, in the order these matter on a real link:

| Practice | State | Notes |
|---|---|---|
| Retransmission with adaptive timeout | done | RFC 6298 estimator, Karn's algorithm |
| Fast retransmit | done | RFC 5681, 3 duplicate ACKs |
| Congestion control | done | slow start, congestion avoidance, fast recovery (NewReno); RFC 6675 pipe-based recovery with SACK |
| Out-of-order receive | done | pooled blocks; a single loss no longer costs everything behind it |
| Overlapping retransmission | done | the overlap is trimmed, not the segment dropped |
| Zero-window probing | done | driven by the persist timer, never counted as a retransmission failure |
| Keepalive / dead peer detection | done | reclaims slots from peers that vanished |
| Path MTU handling | done | ICMP "fragmentation needed" / "packet too big", plus black-hole detection when that message is filtered |
| Delayed ACK / Nagle | done | RFC 1122 delayed ACK (`tcpDelayedAck`, 40 ms; 0 disables it), never for a FIN, out-of-order data or a second full segment; Nagle, off per connection with `setNodelay` |
| Observability counters | done | see [Counters](../../src/kvasir/Net/Counters.hpp) |
| Window scaling, SACK, timestamps, PAWS | done | RFC 7323 / RFC 2018, each a compile-time switch in `TcpFeatures`, all four on by default. Seen negotiated against a Linux peer: `tcpi_options=0x07`. |
| Name resolution | done | [Dns](Dns.md) - stub resolver with random ID and source port |
| Time synchronisation | done | [TimeSync](TimeSync.md) - SNTP, and PTP slave for local-link accuracy |
| PMTU probing upward | **no** | the size only ever comes down until the connection closes |

Congestion control and out-of-order receive were the two that mattered most.
The rest of the list is real but incremental.

### Measured effect

A six minute mixed-load soak (bulk TCP + paced UDP + a latency probe + repeated
new connections) on a WiFi link:

```
  latency probes      18680        p50/p95/p99  7.7 / 21.1 / 26.4 ms
  connection errors   0            TCP bulk     423.3 MB
  new connections     180/180 established while under load
  latency p50 drift   7.7 -> 7.8 ms
  device counters: rto 165  fastrtx 0  dupack 21
                   ooo 53649 parked / 807 dropped
                   backpressure 138  refused 3  recycled 244  keepalive 2/0
```

Two things worth reading in those counters:

- **53,649 out-of-order segments were parked and delivered.** Without the
  out-of-order pool every one of those would have been dropped and re-sent.
  807 more (1.5%) were dropped because the shared block pool was full, which is
  the pool doing its job: running dry costs throughput, never correctness.
- **165 timeouts but zero fast retransmits.** Recovery is happening the
  expensive way. With only 21 duplicate ACKs, the loss is at the tail of the
  window or is a whole-burst drop — neither of which fast retransmit can help
  with, and both of which are characteristic of WiFi. This is the number to
  watch if throughput ever needs work.

`new connections 180/180` is the headline: a connection-slot leak shows there
first. An eight-minute run moved 557 MB with `240/240` new connections, zero
errors and zero stream faults.

### Measured on a device, not inferred

The mechanisms above are easy to claim and hard to demonstrate. These numbers
come from a device suite that drives connections from raw sockets on the host,
to control acknowledgements exactly:

| Claim | Measurement |
|---|---|
| The initial burst is bounded by cwnd | 2144 B in flight into a 64 KiB advertised window - exactly 4 × MSS |
| Fast retransmit beats the timeout | lost segment recovered in 0.1-6 ms against a 60 ms floor |
| Out-of-order data is reassembled | segments delivered 3-1-2 echoed back as 1-2-3 |
| Keepalive reclaims vanished peers | 12 connections fitted while ghosts held the pool, 20 after reclamation |

## What is not there

Grouped by what it stops you doing. Each entry is a fact about the code as it
stands; the page named with it has the detail.

**Out of scope by design**

- **No TLS, no DTLS.** Everything is plaintext; anyone on the path reads and
  can modify it. Not planned: a device that needs encryption puts a gateway
  that terminates TLS in front of it.
- **No 802.1X, no MAC filtering**, and on the radio no WPA3, 802.1X or WPS
  ([Cyw43](Cyw43.md)).

**Cannot face hostile peers unaided** ([Security](Security.md))

- **The stack's key never changes while it runs.** RFC 6528 section 3
  suggests changing it "on occasion" (with a 2·MSL quiet time); here it is the
  128-bit key `NetStack` takes at construction, for the life of the stack.
  Its quality is the platform's: on the RP2040 only the ring oscillator is
  there, which its datasheet calls unfit for security (2.17.5).
- **TIME-WAIT is 10 s (`tcpTimeWait`), not 2·MSL** (four minutes, RFC 9293
  section 3.6.1) - a deliberate trade for a pool of a handful of slots - and a
  connection nobody holds any more gives its slot up before that when a new
  connection finds none free (`tcp_time_wait_recycled`; its peer's retransmitted
  FIN then draws a reset; `tcpTimeWaitGivesWay = false` keeps the whole linger). A RST cannot end it (RFC 1337) and a SYN reopens it only when provably newer (RFC
  6191), but a reopened connection whose SYN was an old duplicate does not
  return to TIME-WAIT.
- **IPv6 extension-header options are not read.** The walk handles the headers
  themselves ([Ipv6](Ipv6.md)): a Routing header with segments left (RH0 or
  any other type: none is implemented, RFC 5095, RFC 8200 section 4.4), a
  Hop-by-Hop header that is not first, an unknown next header, AH and ESP are
  refused, counted and answered with a Parameter Problem (rate-limited, never
  to a multicast or an ICMPv6 error). The options inside Hop-by-Hop and
  Destination Options are stepped over unread, so an unrecognised option's
  action bits (RFC 8200 section 4.2: discard, Parameter Problem code 2) are
  not honoured; an extension header behind a Fragment header is not walked
  after reassembly (counted in `ip_unknown_protocol`).
- **IPv4 options are screened, not processed.** Source routes (LSRR, SSRR) are
  dropped (`ipv4_source_routed`, RFC 7126's default, the only setting), a
  malformed option length is a malformed datagram, and every other option is
  ignored; no option reaches a transport, and a recorded route is never
  reversed for a reply (RFC 1122 section 3.2.1.8). An unknown IPv4 protocol is
  counted (`ip_unknown_protocol`) but draws no Protocol Unreachable (RFC 1122
  section 3.2.2.1, a SHOULD).
- **No SYN cookies.** Half-opens wait in a listen backlog of their own
  (`tcp.backlog`, 8 by default), so a SYN flood leaves the connection pool
  alone; but a full backlog drops its oldest half-open for the new SYN
  (`tcp_half_open_recycled`) - one younger than `tcpRtoMin` it keeps and drops
  the SYN (`tcp_syns_backlog_full`), so a burst of a client's own connections
  is not reset - and a flood of more than one SYN per backlog entry in
  `tcpRtoMin` keeps a client out (RFC 4987 section 3.4).
- **The command port's protection is an address check and a clear-text
  token.** A [LineCommandServer](LineCommandServer.md) is off unless the traits
  switch it on (`adminServer`); then it admits link-local sources and the
  firmware's configured prefixes, at `adminSessionRate` sessions a second, and,
  if the firmware sets one, only behind a shared token compared in constant
  time - each refusal a reset, counted. There is no per-user identity and no
  encryption: anyone who can watch an admitted link can read and replay the
  token, and every command a session may issue.
- **Reassembly contexts are a small shared pool.** `ipReassemblyContexts` (4)
  datagrams per family, fragments in any order, each timed out after
  `ipReassembly`; when all are busy a new datagram evicts the oldest live one
  (counted in `reassembly_evictions`; one whose time ran out is counted in
  `reassembly_timeouts` when its context is taken again, one given up because a
  fragment contradicted the others in `reassembly_abandoned`). A sender of that many forged first
  fragments can still displace legitimate fragmented traffic until the
  contexts time out. See [Reassembly](Reassembly.md).

**Trusts the local link**

- **Router Advertisements are accepted from any on-link router.** There is no
  RA-Guard and no SEND (RFC 3971): an RA is checked only for what RFC 4861
  section 6.1.2 and RFC 4862 section 5.5.3 require of it - a link-local source,
  hop limit 255 (`testAForwardedAdvertisementIsRefused` in
  `test/net/test_slaac_ra.cpp`), sane prefix lifetimes. So the attacker has to
  be on this link, but any host there can make itself our default router (every
  off-link IPv6 packet then goes to it: read, altered or dropped), have us
  configure addresses in its prefixes until `slaacAddresses` is full, or send a
  Router Lifetime of zero from the real router's link-local address and take the
  default route away. The mitigation is in the network: **RA-Guard (RFC 6105)** on
  the switch, which forwards RAs only from the router's port. It must follow RFC
  7113, because this host also accepts an RA behind extension headers, one of
  the two ways a simple RA-Guard is evaded; the other, an RA in a fragmented
  packet, it ignores (RFC 6980 section 5, `nd_fragmented_ignored`). There is no
  configured-router option. See [Security](Security.md#router-advertisements).
- **ARP and Neighbor Discovery limit what they ask, not what they answer.**
  A request or solicitation for one address goes out at most once per
  `arpRequestRetry` / `ndpRetry` (1 s; RFC 1122 section 2.3.2.1, RFC 4861
  section 7.2.2), however many sends wait on it, counted in
  `neighbor_solicits_limited`; and at most `arpPending` / `ndpPending`
  new addresses are asked about per interval, which also bounds what a flood
  of forged sources can make the stack ask. Not limited: the replies - a flood
  of requests for our address is answered one for one, no amplification but
  at the flooder's rate. A peer claiming our IPv4 address is counted
  (`ipv4_address_conflicts`) and answered with an announcement at most every
  10 s; the address is never given up. A static address is announced
  but not probed - only a DHCP lease is ([Arp](Arp.md)).

**Will disappoint under load** ([Tcp](Tcp.md))

- **Without `features.lossProbe` (off by default) loss is declared from duplicate
  ACKs, not from the scoreboard.** SACK tells the sender *what* to retransmit but
  not *when* to start, so recovery waits for the third duplicate ACK or the RTO.
  When the loss is at the tail of a window there are no duplicate ACKs to count,
  and it is a timeout. With the switch on, the tail loss probe and loss detection
  by time of RFC 8985 begin the recovery ([Tcp](Tcp.md)).
- **D-SACK, F-RTO and PRR are off by default** (`features.duplicateSack`,
  `forwardRto`, `proportionalRate`). Without them a spurious retransmission — the
  usual consequence of a sudden RTT increase, which is normal on WiFi — is never
  detected or undone, so the congestion window is halved for a loss that did
  not happen; and the rate during recovery is whatever `pipe` against a halved
  window allows. With `lossProbe` on, `duplicateSack` is worth having on a link
  that reorders ([Tcp](Tcp.md#what-acts-on-the-window-in-a-recovery)).
- **No path-MTU probing upward.** TCP's segment size only comes down for the
  life of the connection; the path-MTU cache forgets an entry after ten
  minutes, which is the only way a larger size is tried again
  ([PathMtu](PathMtu.md)).

**Protocol coverage**

- **Multicast:** IGMPv2 and MLDv1 only, four groups per family (`v4Groups`,
  `v6Groups`). `leaveMulticast` always sends the Leave Group / Done - reports
  are never suppressed, so this host is always "the last to report" - also
  while an IGMPv1 querier is present (not tracked, RFC 2236 section 6); a
  query is answered at once, not after a random delay.
- **DNS:** at most two servers (`setServer`, `setFallbackServer`): the IPv4 one
  DHCP named and the IPv6 one a router advertisement or DHCPv6 named. A truncated
  reply is asked for again over TCP (RFC 7766) unless `dnsOverTcp` is off, one
  question a connection and one lookup at a time; a reply longer than one packet
  of the pool is read only that far. No DNSSEC, no DNS over TLS. Negative answers are cached (RFC 2308, capped by
  `dnsMaxNegativeTtl`) ([Dns](Dns.md)).
- **IPv6 addressing:** RFC 4862 lifetimes are honoured — addresses deprecate
  and expire, a renumbering is followed while the old address stays usable,
  the section 5.5.3 two-hour rule refuses a forged shortening, a Router
  Lifetime of zero withdraws the router, and `Traits::slaacAddresses` (3)
  bounds how many prefixes are held. Not there: privacy addresses (RFC 8981;
  the interface identifier is the MAC's EUI-64, so the address tracks the
  device across networks), the RA's Route Information option, Redirect, and more
  than one default router. Neighbor Unreachability Detection is there and on by
  default (`neighborReachability`); without it a router that died is noticed when
  its lifetime runs out ([Slaac](Slaac.md), [NeighborCache](NeighborCache.md),
  [Ipv6](Ipv6.md)).
- **One DAD probe an address** (`dadTransmits`, RFC 4862's default; more go RetransTimer, `dadWait`,
  apart). A single probe on a busy link can miss a defender.
- **No routing table, one interface.**
- **DHCPv4:** no RELEASE, no lease persistence across a reset, no client
  identifier, vendor class, FQDN or relay support ([DhcpClient](DhcpClient.md)).
  **DHCPv6:** one IA_NA, no REBIND (T2 solicits afresh), a CONFIRM only after a changed point of
  attachment, and the preferred lifetime is ignored ([Dhcpv6Client](Dhcpv6Client.md)).

**Operational**

- **"Link up, nothing comes in" is detected, by asking** ([LinkSilence](NetStack.md#the-silent-link)):
  frames out and none in for `linkSilence` (30 s), the neighbour heard from last
  asked three times and silent, and the driver restarts its chip
  (`link_silent_restarts`), again after twice the window and so on, up to 8 x.
  What it cannot tell apart: a neighbour that left a link nobody else speaks
  on costs such a restart now and then (harmless: nothing there answers
  anything). Not watched on a link nobody ever spoke on, where nobody can be
  asked, or as a radio access point. **The one case with no lever:** a CH390
  against a partner forced to full duplex without auto-negotiation can come up
  receiving and sending into nothing - its frames IN arrive, so this watch is
  satisfied, and no reset on the device's side (the driver's re-initialisation,
  a PHY power cycle, an MCU reset) has ever cleared it; only the partner's
  setting does. The PHY registers the vendor's "link process" uses are in
  WCH's CH182DS2, which WCH does not publish ([Ch390Raw](Ch390Raw.md#link-modes)).
- **The stack's liveness for a supervisor is per pass** ([Node](Node.md)):
  `Tick::live` is true for every pass of `Node::poll()` except while a
  silent-link verdict stands; a `Kvasir::Health` check that beats on it starves
  on a loop that stops coming round and on a silent link the restarts did not
  bring back, never on a link that is merely down. Wiring it to a watchdog is
  the application's.
- **Not soaked for long.** The longest device runs lasted a day, and the longest
  ones of the present code half an hour a link driver. The timers are `time_point` arithmetic on the application's clock,
  and on a 64-bit clock they do not wrap within any product life (2^64 cycles
  at 150 MHz is about 3,900 years), but nothing has run for a week.

**Driver limitations** (by design or by the hardware; [Drivers](Drivers.md))

- **CH390** ([Ch390Raw](Ch390Raw.md)): the module brings out no reset and no
  interrupt line, so the driver resets through NCR.RST and polls; a wedged SPI
  side needs a power cycle. Bus-bound: one request per access, no
  auto-transmit burst, no multi-record reads.
- **CYW43439** ([Cyw43](Cyw43.md), [Cyw43PioSpi](Cyw43PioSpi.md)): station and
  access point are exclusive; when to roam is the firmware's decision, the
  driver follows; power save is off, so idle current is
  high; the
  PIO bus blocks the core for a whole transfer and has no DMA path. In
  access-point mode, frames from transmitter addresses
  that never associated are answered by the radio's firmware with a
  deauthentication each (reason 7, class 3 frame from a non-associated station).
  A burst of 200 held the firmware's own transmissions for about 30 s: the stack
  kept handing frames over, and they went out together afterwards. It recovers
  by itself; the driver has no lever on it (the queue is inside the firmware).
- **W5500** ([W5500Raw](W5500Raw.md)): polled (the INT pin is unused), socket 0
  only, and the receive ring overflows under a flood.
- **TC6 / LAN8650/1** ([Tc6](Tc6.md)): the PLCA coordinator role, burst mode
  and coordinator-loss recovery have not been exercised; the chip's SQI and
  cable diagnostics are not written.

## Before deploying

1. **Key the stack from real entropy.** `NetStack`, every driver and `Node`
   take the 128-bit `SecretKey` in the constructor (the examples:
   `HW::harvestEntropy()`, from the RP2350 TRNG through `EntropyPool`). A
   constant key makes the initial sequence numbers computable from this source
   code — see [Security](Security.md). Build the stack as a static inside
   `main`: global constructors run before the Startup list sets up the TRNG.
2. **Size the traits for your workload.** `tcpConnections × (tcpRxBytes +
   tcpTxBytes)` dominates memory: 20 connections with 8 KiB rings each way are
   320 KiB, most of an RP2350's RAM.
3. **Log the counters.** They are the only view into the stack from the field,
   and a device that is "sometimes slow" is almost always visible in
   `tcp_retransmit_timeouts` and `tcp_send_backpressure`.
4. **Decide about keepalive.** `tcpKeepaliveIdle = 0` disables it, and with it
   the only mechanism that reclaims a connection from a peer that vanished.
5. **Bound the admin port**, if the firmware serves one: its prefixes and a
   token from the build or provisioning, never from the source
   ([LineCommandServer](LineCommandServer.md#who-may-ask)).
6. **Count your UDP sockets.** `udp.sockets` and `udp.serviceSockets` together have to cover every service
   at once: the DHCPv4 and DHCPv6 clients, DNS, SNTP, PTP (which takes two),
   plus the application's own. Whichever service starts last does not open: its handle
   says why, and `udp_sockets_exhausted` counts every attempt.
7. **Put it behind something** if it faces the internet — a gateway that
   terminates TLS.

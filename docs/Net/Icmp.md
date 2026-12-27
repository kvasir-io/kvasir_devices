# Icmp.hpp + Icmpv6.hpp

## Purpose

These two headers are the control-message handlers for the two address
families. `Icmp.hpp` is deliberately small: it answers IPv4 echo requests,
learns path MTUs from Fragmentation Needed, and holds the two helpers both
families share (`echoReplyPacket`, `onPathMtuReport`). `Icmpv6.hpp` carries far
more weight, because in IPv6 the whole
of Neighbor Discovery — neighbor solicitation and advertisement, router
solicitation and advertisement, and the duplicate-address-detection signalling
— rides on ICMPv6, so this file is the receive-side dispatcher that feeds
`NdpResolver`, `Slaac` and `RouterAdvertiser`. Both are free function templates
rather than objects: they hold no state, and the layers they act on are passed
in as parameters.

## Key types / API

### Icmp.hpp

```cpp
struct IcmpHeader {
    static constexpr std::size_t  Size            = 8;
    static constexpr std::uint8_t typeEchoReply   = 0;
    static constexpr std::uint8_t TypeEchoRequest = 8;
    static constexpr std::uint8_t TypeDestUnreach = 3;
    static constexpr std::uint8_t CodeFragNeeded  = 4;
};

// Rewrite an echo request in place into the reply: type, code, checksum.
void makeEchoReply(std::span<std::byte> message);

// Shared turnaround mechanics for BOTH echo responders: when `message` still
// lives inside `owner`'s frame, take the packet and trim it to the message;
// otherwise return an empty packet.
template<NetTraitsLike Traits>
Packet<Traits> takeReplyInPlace(Packet<Traits>* owner,
                                std::span<std::byte const> message);

// The packet the reply goes out in: takeReplyInPlace, else a pool copy of the
// message (a reassembled request), else empty. Both responders end in this.
template<NetTraitsLike Traits>
Packet<Traits> echoReplyPacket(HostContext<Traits> const& host, Packet<Traits>* owner,
                               std::span<std::byte const> message);

// What an ICMP error quotes of the datagram that caused it.
template<typename Address>
struct QuotedDatagram { Address src, dst; std::uint8_t protocol;
                        std::span<std::byte const> transport; };
std::optional<QuotedDatagram<Ipv4Address>> quotedIpv4(std::span<std::byte const> quote);

// The path-MTU report both families end in, once their quote is checked to be ours.
template<typename IpLayer, typename TcpT, typename Address>
void onPathMtuReport(IpLayer& ip, TcpT& tcp, QuotedDatagram<Address> const& quoted,
                     std::uint16_t mtu, std::size_t tcpHeaderOverhead,
                     typename IpLayer::time_point now);

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
void icmpOnReceive(Ipv4Layer<Clock, Traits>& ip,
                     Tcp<Clock, Traits>&       tcp,
                     L4In const&               pkt,
                     typename Clock::time_point now,
                     Packet<Traits>*            owner = nullptr);
```

`takeReplyInPlace` is the one copy of the pointer-containment test and the
`remove_prefix`/`shrink` pair that used to be spelled byte-for-byte in both
`icmpOnReceive` and `icmpv6OnReceive` — the twin shape with a documented
record of drifting in this stack — and `echoReplyPacket` the one copy of the
pool fallback under it. `makeEchoReply` and `makeIcmp6EchoReply` are kept
structurally identical for the same reason; both zero the code byte, which is
byte-identical for conforming requests (an echo request's code is 0 by RFC).

`onPathMtuReport` is the half of path-MTU discovery both families share, and
the one that had drifted: the v6 parser used to drop every quote but TCP's and
tell only TCP. What stays per family is the parsing (`quotedIpv4` honours the
IHL; `quotedIpv6` takes the fixed 40-byte header), where the MTU sits (16 bits
at bytes 6..7, 32 bits at 4..7) and the "is this ours" test.

### Icmpv6.hpp

```cpp
// A forward range over the {type, len-in-8-octet-units, data...} option chain
// starting at `start`. Malformed input ends iteration.
struct NdpOption { std::uint8_t type{}; std::span<std::byte const> value{}; };
class NdpOptionRange { NdpOptionRange(std::span<std::byte const> msg, std::size_t start); };

// The link-layer address carried by the first option of `optionType`.
std::optional<MacAddress> ndpLinkLayerAddress(std::span<std::byte const> msg,
                                                 std::size_t start, std::uint8_t optionType);

// Where a Neighbor Discovery message's options begin (RS 8, RA 16, NS/NA 24, Redirect 40), and whether one of
// them makes the message one to discard: length zero (RFC 4861 section 4.6) or running past the message's end.
std::optional<std::size_t> ndpOptionsStart(std::uint8_t type);
enum class NdpOptionsFault : std::uint8_t { none, zeroLength, pastTheEnd };
NdpOptionsFault ndpOptionsFault(std::span<std::byte const> msg, std::size_t start);

// The quote in an ICMPv6 error: the invoking packet's IPv6 header and what followed it.
std::optional<QuotedDatagram<Ipv6Address>> quotedIpv6(std::span<std::byte const> quote);

template<typename Clock, typename Traits, typename SlaacT, typename AdvertiserT>
void icmpv6OnReceive(Ipv6Layer<Clock, Traits>&  ipv6,
                       NdpResolver<Clock, Traits>& ndp,
                       SlaacT&                     slaac,
                       AdvertiserT&                advertiser,
                       Tcp<Clock, Traits>&         tcp,
                       L4In const&                 pkt,
                       typename Clock::time_point  now,
                       Packet<Traits>*             owner = nullptr);
```

`SlaacT` and `AdvertiserT` are duck-typed rather than concrete, so the handler
can be reused with stubs: `SlaacT` must expose `isTentative(Ipv6Address)`,
`noteConflict()` and `onRouterAdvert(PrefixAdvertisement, now)`; `AdvertiserT`
must expose `onRouterSolicit(now)`. The message type constants and NDP option
codes (`icmp6::RouterSolicit`, `neighborSolicit`, `optSrcLinkAddr`,
`optPrefixInfo`, …) live in `Ipv6.hpp`.

## Data flow

### IPv4 echo

1. `NetStack::onFrameImpl` sees `IpProto::Icmp` and calls
   `icmpOnReceive(ipv4, tcp, *pkt, now, owner)`, where `owner` is the packet
   the frame arrived in (null for a reassembled datagram).
2. Anything shorter than 8 bytes, or with a bad ICMP checksum, is dropped and
   counted. A Destination Unreachable with code Fragmentation Needed
   (RFC 1191) is parsed by `quotedIpv4`; if the quote's source is our address
   and the report came to our unicast address, `onPathMtuReport` spends a
   reply-budget token and teaches `ip.learnPathMtu` the MTU for the quoted
   destination (any protocol; not an MTU of 0), and for a TCP quote carrying
   the sequence number also calls `tcp.onPathMtu`. Every other non-echo type
   is ignored.
3. Echo to a broadcast/multicast destination is refused (smurf), and unicast
   echo is charged against `ip.replyBudget`.
4. `echoReplyPacket(ip.host(), owner, msg)` turns the received packet itself
   into the reply when the request still sits in the driver's frame
   (`takeReplyInPlace`) — no copy, no stack buffer. Only a reassembled request
   is copied, into a pool packet.
5. `makeEchoReply` sets the type to `typeEchoReply`, zeroes the code and
   recomputes the checksum, and the reply goes out via
   `ip.send(pkt.src.v4(), IpProto::Icmp, …, now)` — which re-fragments if the
   reply exceeds the MTU.

The identifier, sequence number and payload are echoed verbatim because they
are simply part of the turned-around packet.

### ICMPv6

`icmpv6OnReceive` is called from `NetStack` for any IPv6 datagram whose next
header is 58, after `Ipv6Layer::receive` has demultiplexed it. It first
verifies the ICMPv6 checksum over the IPv6 pseudo-header
(`l4ChecksumV6(src, dst, 58, msg) != 0` → drop), then switches on the message
type:

| Type | Handling |
|---|---|
| `packetTooBig` (2) | Not subject to the hop-limit-255 rule (it comes from a router hops away). `quotedIpv6` parses the quote; it is acted on only if its source is one of our addresses and the report came to our unicast address (`host.isOurUnicast` both, RFC 8201 section 4: validate that the report answers traffic we sent). The 32-bit MTU, capped at 65535, then goes to the shared `onPathMtuReport`: `ipv6.learnPathMtu` for a quote of any protocol (never below 1280), and `tcp.onPathMtu` for a TCP quote carrying the sequence number. |
| `EchoRequest` (128) | Budgeted (`ipv6.replyBudget`), then turned around in place via the shared `echoReplyPacket` (Icmp.hpp) when the request still lives in the driver's frame; only a reassembled request is copied, into a pool packet. `makeIcmp6EchoReply` changes the type, zeroes the code and recomputes the pseudo-header checksum. The reply's source is `pkt.dst` for a unicast request, or `host.sourceFor(pkt.src)` when the request was multicast. Sent with `ipv6.sendFrom(rsrc, pkt.src.v6(), 58, …)` so the source address is pinned rather than re-derived. |
| `neighborSolicit` (135) | Extracts the 16-byte target; a multicast target is discarded first (RFC 4861 section 7.1.1, `nd_target_multicast`), as Linux v6.12 does (net/ipv6/ndisc.c, ndisc_recv_ns). A probe from `::` (duplicate address detection) is discarded unless it was sent to a solicited-node group (section 7.1.1, `nd_dad_not_solicited_node`) and carries no Source Link-Layer Address option (same section, `nd_dad_with_source_address`) - both before the target is looked at, as Linux. A valid probe for an address `slaac.isTentative(target)` is a competing DAD and calls `slaac.noteConflict(target)` and returns. A solicitation for a target that is not one of our addresses (below) is discarded before anything is learned from it (section 7.2.3: "MUST be silently discarded"; `nd_ns_other_host`; Linux drops it with reason NS_OTHERHOST). Otherwise the sender's link-layer address is learned via `ndp.onNeighbor` from the `optSrcLinkAddr` option - and only from it (section 7.2.3: the entry is created or updated when "the solicitation includes a Source Link-Layer Address option"; Linux the same): without it nothing is learned (`nd_ns_no_source_address`), the Ethernet source is not the sender's address. If the target is one of our addresses - the link-local one, one formed from a prefix, or the one a DHCPv6 server assigned, once it has passed its duplicate address test (`host.ownsDhcpV6`; RFC 4861 section 7.2.3: "assigned to the receiving interface"; the assigned one was not looked at, and could not be resolved by a neighbour that did not have our hardware address yet) - `ndp.sendNa(target, dst, dmac, solicited)` replies — unicast to the solicitor at the option's address, or to `ff02::1` when the solicitation came from `::`. Without the option the answer (section 7.2.4) goes through the cache, `ndp.sendNaResolved`: at the entry's address, or parked behind a resolution of the source; a solicitation to a group without the option (section 4.3: it "MUST be included in multicast solicitations") is answered only to a neighbour the cache holds - Linux creates no entry for one and answers only through an entry it has. |
| `neighborAdvert` (136) | One for a multicast target (RFC 4861 section 7.1.2, `nd_target_multicast`), then one sent to a group with the Solicited flag set (section 7.1.2, `nd_na_solicited_to_group`), is discarded first, in Linux v6.12's order (net/ipv6/ndisc.c, ndisc_recv_na). An advertisement for an address we are probing means somebody defends it: `slaac.noteConflict(target)`. The target's link-layer address is learned from `optTgtLinkAddr` via `ndp.onNeighbor`; without the option an entry the cache holds keeps its address, and an answer to our question or probe confirms it (section 7.2.5: Linux answers a unicast solicitation without the option); an unresolved one - INCOMPLETE - is not resolved: the advertisement is discarded (`nd_na_no_target_address`; section 7.2.5 "SHOULD silently discard"). The Ethernet source is not used: it resolved a waiting address to whichever station sent the frame. |
| `RouterSolicit` (133) | Learns the soliciting station's link-layer address from the Source Link-Layer Address option (unless the source is `::`; a cache slot only while the advertiser runs) and calls `advertiser.onRouterSolicit(now)`, which schedules an immediate Router Advertisement. Without the option nothing is learned (RFC 4861 section 6.2.6 installs the option's address; `nd_router_no_source_address`), as Linux v6.12's ndisc_recv_rs: the Ethernet source is not the solicitor's address. |
| `RouterAdvert` (134) | Looks for a Prefix Information option, then learns the router's link-layer address from the Source Link-Layer Address option - an entry created only for our router (section 6.3.4: "If the advertisement contains a Source Link-Layer Address option, the link-layer address SHOULD be recorded"). Without the option nothing is learned (`nd_router_no_source_address`; Linux v6.12's ndisc_router_discovery the same): taken from the Ethernet source, one frame from any station moved our router's entry to itself. Every Prefix Information option is walked (section 6.3.4); a `/64` prefix with the on-link or the Autonomous flag that passes RFC 4862 section 5.5.3's screening is handed to `slaac.onRouterAdvert(PrefixAdvertisement{…}, now)` with the two lifetimes and the router lifetime named rather than positional; without one, `slaac.onRouterOnly` still takes the router. |

Everything else falls through the `default` and is ignored.

Before the switch, every Neighbor Discovery message - RS, RA, NS, NA, Redirect - is discarded unless it arrived with
hop limit 255 (`nd_hop_limit_ignored`), without a Fragment header (RFC 6980 section 5, `nd_fragmented_ignored`) and with
ICMP Code 0 (RFC 4861 sections 6.1.1, 6.1.2, 7.1.1, 7.1.2, 8.1: "ICMP Code is 0"; `nd_code_ignored`) - Linux v6.12's
ndisc_rcv checks the same, hop limit first, then the code - and without an option of length zero (section 4.6: "Nodes
MUST silently discard an ND packet that contains an option with length zero"; `nd_option_zero_length`) and without
an option whose length runs past the message's end or a lone octet behind the last option (`nd_malformed`) - both
found by `ndpOptionsFault` from where `ndpOptionsStart` says the type's options begin, as Linux v6.12's
ndisc_parse_options, whose NULL each receiver drops the message on. RFC 4861 says nothing about an option too long
for its message; Linux drops the whole message, and so does the stack (it took the options before the overrun
until then).

```mermaid
flowchart LR
    N[NetStack] -->|next header 58| I[icmpv6OnReceive]
    I -->|Echo| V6[Ipv6Layer::sendFrom]
    I -->|NS / NA / RS / RA| ND[NdpResolver::onNeighbor]
    I -->|NS for our addr| NA[NdpResolver::sendNa]
    I -->|RA prefix| S[Slaac::onRouterAdvert]
    I -->|DAD conflict| SC[Slaac::noteConflict]
    I -->|RS| RA[RouterAdvertiser::onRouterSolicit]
```

## How to use it

Neither function is called by application code; both are invoked from
`NetStack::onFrameImpl`:

```cpp
case IpProto::Icmp:
    UC_LOG_D("rx ICMPv4 from {} ({} B)", pkt->src, pkt->payload.size());
    icmpOnReceive(ipv4, *pkt, now);
    break;
```

```cpp
if(pkt->proto == 58) {   // ICMPv6 incl. Neighbor Discovery
    icmpv6OnReceive(ipv6, ndp, slaac, advertiser, tcp, *pkt, now, owner);
}
```

The only thing an integrator does is make sure the pieces the v6 handler feeds
actually exist and are serviced: `ndp` and `slaac` from `NetStack::serviceSlow`,
and `advertiser.start(...)` if the device is meant to act as a router. Because
`SlaacT`/`AdvertiserT` are template parameters, a reduced build can substitute
stubs with the same four member functions.

## Invariants

- **What neighbour discovery drops is counted**: a message from further away than this link
  (`nd_hop_limit_ignored`), in fragments (`nd_fragmented_ignored`), with an ICMP Code other than 0
  (`nd_code_ignored`), a solicitation or advertisement for a multicast target (`nd_target_multicast`),
  too short for its type, with a prefix option too short for one
  or with an option running past the message's end (`nd_malformed`), a router advertisement that
  is not from a link-local address (`nd_ra_rejected`), a neighbour advertisement to a group
  with the Solicited flag set (`nd_na_solicited_to_group`) or without the target's link-layer
  address for a neighbour the cache does not hold (`nd_na_no_target_address`), a prefix option that cannot be used -
  not /64, the link-local or a multicast prefix, a preferred lifetime beyond the valid one
  (`slaac_prefixes_ignored`).

- **Echo requests to IPv4 broadcast or multicast destinations are never
  answered.** One forged request to a broadcast address makes every host that
  answers pile onto the spoofed source - the smurf amplifier. The v6 handler
  deliberately answers multicast echo, which is why its budget matters doubly.
- **Echo replies are rate limited** (`icmpReplyRate`) in both families,
  because ping is one reply per request with an attacker-chosen destination.
- **An echo from the unspecified address is not answered**, in either family:
  through the gateway or the router its reply left TO 0.0.0.0 or `::`, which
  "MUST NOT be sent, except as a source address" (RFC 1122 section 3.2.1.3
  (a)) and "must not be used as the destination address" (RFC 4291 section
  2.5.2). To our address the IP layer drops it as a martian, as Linux does
  over IPv4 (v6.12 net/ipv4/route.c, ip_route_input_slow: a zeronet source is
  a martian; [Ipv4](Ipv4.md)). An IPv6 request from `::` to a group is taken
  and counted `icmpv6_echo_replies_unsent`, not as a drop: the frame already
  had its outcome, `icmpv6_received`.
- **A reply that cannot leave costs no token.** Before the reply budget is
  asked, the IP layer is (`Ipv4Layer::canSendTo`, `Ipv6Layer::canSendFrom`): no
  address to answer from, no route to the sender - the reply is counted unsent
  and the refusal once, where the layer counts it (`ip_no_source`,
  `ip_no_route`). Before, the token went and the send was refused after it. The
  Port Unreachable and the Parameter Problem ask the same before the error
  budget; neither answers a source of 0.0.0.0 or `::` (RFC 1122 section
  3.2.2, RFC 4443 section 2.4(e.6)): the IP layer takes one only to a
  broadcast or a group, which no error answers.
- **Both ICMP checksums are verified before anything else.** The v4
  verification was missing for a while — a corrupted request was echoed back
  with a freshly correct checksum — which is one of the v4/v6 drift incidents
  the shared helpers now exist to prevent.
- **The echo turnaround mechanics live once, in `echoReplyPacket` /
  `takeReplyInPlace`.** Both responders call it; the in-frame test, the
  `remove_prefix`/`shrink` pair and the pool fallback must not be re-inlined
  into either caller.
- **A path-MTU report acts only on a datagram we sent**, in both families: the
  quote's source is ours and the report came to our unicast address. Then the
  IP layer learns from it whatever the quoted protocol - the path MTU belongs to
  the destination ([PathMtu](PathMtu.md)) - except a TCP quote that TCP refuses:
  one naming no connection, or a sequence number outside what is in flight (RFC
  5927 section 4.1, as Linux's `tcp_v4_err` / `tcp_v6_err`), teaches nothing.

## What is not answered, counted

A request that gets no reply and a report that is not acted on used to leave no trace:

| counter | what |
|---|---|
| `icmp_echo_rate_limited`, `icmpv6_echo_rate_limited` | echo requests not answered because the reply budget was spent |
| `icmp_echo_broadcast_ignored` | IPv4 echo requests to a broadcast or group address (never answered) |
| `icmp_path_mtu_ignored` | path-MTU reports (Fragmentation Needed, Packet Too Big) not acted on: the quote is not of a packet we sent, it is too short to name a connection, it names no MTU, or the budget was spent |
| `nd_hop_limit_ignored` | Neighbor Discovery messages whose hop limit is not 255 - forwarded, so not from this link |
| `nd_code_ignored` | Neighbor Discovery messages with an ICMP Code other than 0 (RFC 4861 sections 6.1.1, 6.1.2, 7.1.1, 7.1.2, 8.1) |
| `nd_target_multicast` | Neighbor Solicitations and Advertisements whose target is a multicast address (sections 7.1.1, 7.1.2) |
| `nd_ns_no_source_address` | Neighbor Solicitations from a unicast address without the Source Link-Layer Address option: nothing learned (section 7.2.3); answered through the cache, or not at all when sent to a group by a neighbour the cache does not hold |
| `nd_ns_other_host` | Neighbor Solicitations for a target that is not one of our addresses: not answered, nothing learned (section 7.2.3) |
| `nd_router_no_source_address` | Router Solicitations from a unicast address and Router Advertisements without the Source Link-Layer Address option: nothing learned (sections 6.2.6, 6.3.4); the advertisement is taken all the same |
| `nd_dad_not_solicited_node`, `nd_dad_with_source_address` | duplicate address probes (solicitations from `::`) not sent to a solicited-node group, or carrying a Source Link-Layer Address option (section 7.1.1): neither answered nor a conflict |
| `nd_dad_own_probe` | our own duplicate address probe, come back over a loop on the link: told by its nonce (RFC 7527 section 4.2) and dropped, no conflict |
| `nd_option_zero_length` | Neighbor Discovery messages with an option of length zero (section 4.6) |
| `nd_malformed` | Neighbor Discovery messages too short for their type, with a prefix option too short for one, or with an option whose length runs past the message's end (or a lone octet behind the last option) - RFC 4861 is silent on the last; Linux v6.12 drops the whole message (net/ipv6/ndisc.c, ndisc_parse_options), and so does the stack |

A report that reaches TCP and changes nothing there (it quotes no connection, nothing in
flight, or says no smaller size) is counted by TCP as `tcp_path_mtu_ignored` ([Tcp](Tcp.md)). An echo request
from the unspecified address, or one whose reply has no address of ours or no route to leave
by (asked before the budget), is counted `icmp_echo_replies_unsent` /
`icmpv6_echo_replies_unsent`, beside a reply the link did not take. A reply that waits for the
neighbour's address (`Dispatch::parked`, [NeighborCache](NeighborCache.md)) is a reply,
`icmp_echo_replies` / `icmpv6_echo_replies`: it leaves with the answer. An error is counted the
same way: `icmp_errors_sent` / `icmpv6_errors_sent` are those the link took or the cache keeps,
not those it refused.

## Gotchas

- **The Ethernet source is no neighbour's address.** A link-layer address is
  learned from a message's option alone - a Router Solicitation's or
  Advertisement's (RFC 4861 sections 6.2.6, 6.3.4), a Neighbor Solicitation's
  (7.2.3), an advertisement's target option (7.2.5) - so the handler is not
  given the frame's source at all. Without the option a solicitation is answered
  through the cache (above), a router is resolved like any neighbour.
- **A reassembled echo request cannot be turned around** — it lives in the
  reassembly buffer, not a frame packet — so it is copied into a pool packet.
  If the pool cannot supply one, the request is dropped, not truncated.
- **The v6 echo source address must match what the peer addressed.** For a
  unicast request the reply is sent `sendFrom(pkt.dst, …)`, not through the
  address-selection logic, otherwise a ping to the link-local address would be
  answered from the global one and dropped by the peer.
- **Received NDP messages must still read hop limit 255** (RFC 4861 sections
  6.1.1/7.1.1): routers decrement, so 255 is the only available proof the
  sender is on our link. The handler drops NDP whose hop limit is anything
  else.
- **`NdpOptionRange` trusts the length field only so far**: it stops on a zero
  length or an option that would run past the message end, so a malformed chain
  terminates instead of looping. Neither reaches it from the wire: the message is
  discarded first (`ndpOptionsFault`).
- **Only a `/64` prefix with the on-link or Autonomous flag is taken from an
  RA**, and only after the RFC 4862 screening (not link-local, not multicast,
  preferred ≤ valid). A zero valid lifetime is passed through: it withdraws an
  on-link prefix (RFC 4861 section 6.3.4), forms no address and deprecates one
  already formed (RFC 4862 section 5.5.3 d, e). A Recursive DNS Server option
  (RFC 8106) goes to `slaac.onRecursiveDnsServer` with its first address and its
  lifetime, the MTU option (type 5) to `slaac.onLinkMtu`. Other prefix lengths are ignored
  (and counted).
- **A Router Advertisement is only accepted from a link-local source**
  (RFC 4861 section 6.1.2); its router lifetime and prefix lifetimes are passed
  through to `Slaac`.

## Known limitations

- IPv4: echo, Destination Unreachable / Fragmentation Needed for path-MTU
  discovery, and Port or Protocol Unreachable for an open of TCP's (`onHardErrorReport`;
  ICMPv6: codes 1 and 4). UDP is told of neither. No timestamp, no address mask, no Time Exceeded, Redirect or
  Parameter Problem processing.
- The stack originates two ICMP error types, and not from here:
  `L3::sendPortUnreachable` (see [LinkAndL3](LinkAndL3.md)) and the ICMPv6
  Parameter Problem of `Ipv6Layer::receive` ([Ipv6](Ipv6.md)).
- ICMPv6: Packet Too Big feeds the IP layer's path MTU and `tcp.onPathMtu`,
  but there is no Redirect handling and no Inverse ND.
- Neighbor Unreachability Detection is on unless the traits switch it off
  (`neighborReachability`, [NeighborCache](NeighborCache.md)): without it entries
  are learned and age out on a fixed TTL, never probed for reachability.

## See also

- [NetStack](NetStack.md) — the dispatch that calls both handlers
- [Ipv6](Ipv6.md) — `Ipv6Layer::sendFrom`, `NdpResolver`, the `icmp6::` constants
- [Slaac](Slaac.md) — the DAD and router-solicitation state machine fed from here
- [RouterAdvertiser](RouterAdvertiser.md) — the RS responder
- [Ipv4](Ipv4.md) — `Ipv4Layer::send`, used by the echo reply
- [PathMtu](PathMtu.md) — the per-destination cache both parsers feed
- [LinkAndL3](LinkAndL3.md) — where ICMP errors are generated

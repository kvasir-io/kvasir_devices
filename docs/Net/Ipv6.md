# Ipv6.hpp

## Purpose

`Ipv6.hpp` holds two things: `Ipv6Layer`, the IPv6 network layer (receive
validation, extension-header walking, fragment reassembly, header construction,
next-hop selection and fragmentation), and `NdpResolver`, the Neighbor
Discovery resolver. They share a file because NDP is not a separate protocol
here — its messages are ICMPv6 and its job is exactly ARP's, so `NdpResolver`
derives from the shared [`NeighborCache`](NeighborCache.md) and contributes
only the ICMPv6 message builders. The layer mirrors `Ipv4Layer` closely on
purpose: same `receive`/`send` shape, the same shared reassembler and
path-MTU cache, same zero-copy prepend strategy, same "return false means not
sent" contract.

## Key types / API

```cpp
struct Ipv6Header {
    static constexpr std::size_t Size = 40;
    static std::uint16_t payloadLen(std::byte const* p);
    static std::uint8_t  nextHeader(std::byte const* p);
    static std::uint8_t  hopLimit(std::byte const* p);
    static Ipv6Address   src(std::byte const* p);
    static Ipv6Address   dst(std::byte const* p);
    static std::byte*    write(std::byte* p, Ipv6Address const& src, Ipv6Address const& dst,
                               std::uint8_t nextHeader, std::uint16_t payloadLen,
                               std::uint8_t hopLimit);
};

inline constexpr Ipv6Address AllNodesMulticast{"ff02::1"};
inline constexpr Ipv6Address AllRoutersMulticast{"ff02::2"};

namespace icmp6 {   // message types and NDP option codes
    RouterSolicit = 133, RouterAdvert = 134, neighborSolicit = 135,
    neighborAdvert = 136, EchoRequest = 128, EchoReply = 129,
    optSrcLinkAddr = 1, optTgtLinkAddr = 2, optPrefixInfo = 3;
}
```

### NdpResolver

```cpp
template<NetTraitsLike Traits>
struct NdpNeighborPolicy {          // forwards the Ndp* NetTraits knobs
    static constexpr std::size_t               CacheEntries  = Traits::ndpCacheEntries;
    static constexpr std::size_t               PendingFrames = Traits::ndpPending;
    static constexpr std::chrono::milliseconds EntryTtl      = Traits::ndpEntryTtl;
    static constexpr std::chrono::milliseconds RetryInterval = Traits::ndpRetry;
    static constexpr std::uint8_t              MaxRetries    = Traits::ndpRetries;
};

template<ClockLike Clock, NetTraitsLike Traits>
using NdpNeighborCache = NeighborCache<NdpResolver<Clock, Traits>, Ipv6Address,
                                       Clock, Traits, NdpNeighborPolicy<Traits>>;

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct NdpResolver : NdpNeighborCache<Clock, Traits> {
    using Base::Base;   // explicit NdpResolver(HostContext<Traits>&)
    using Base::host;

    void onNeighbor(Ipv6Address ip, MacAddress mac, time_point now);  // -> learn()
    bool solicitNeighbor(Ipv6Address target);                          // -> sendNs()

    void sendNs(Ipv6Address target);
    void sendNa(Ipv6Address ourAddr, Ipv6Address dstIp, MacAddress dstMac, bool solicited);
    bool sendRs();                          // false: refused, as sendNs
    void solicitRouters();                  // one outside SLAAC's series: refused, it is owed
    void sendOwed();                        // every serviceSlow
    bool sendDadProbes(Ipv6Address target, std::uint8_t& left, Until& until, Until over);
    bool sendDadNs(Ipv6Address target);
    void sendMldReport(Ipv6Address group);
    void sendMldReports();   // sendMldReport for every group listened on
    void sendMldDone(Ipv6Address group);
};
```

`lookup`, `insert`, `learn`, `flushPending`, `sendResolved` and `service` come
from `NeighborCache`.

### Ipv6Layer

```cpp
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct Ipv6Layer {
    std::uint32_t fragId{0};   // datagrams fragmented so far: the counter of the Identification
    IpReassemblerFor<Ipv6Address, std::uint32_t, Clock, Traits> reasm{};   // Reassembly.md
    PathMtuCache<Ipv6Address, Clock, 1280, Traits::ipMtu>     pathMtu{};   // PathMtu.md

    Ipv6Layer(HostContext<Traits>& h, NdpResolver<Clock, Traits>& n);
    HostContext<Traits>& host() const;

    bool        isForUs(Ipv6Address dst) const;
    bool        onLink(Ipv6Address dst) const;
    Ipv6Address nextHop(Ipv6Address dst) const;

    // linkMulticast: the frame came to a group or broadcast MAC (no ICMPv6 error answers it)
    std::optional<L4In> receive(std::span<std::byte> p, bool linkMulticast, time_point now);

    void        learnPathMtu(Ipv6Address const& dst, std::uint16_t mtu, time_point now);
    std::size_t payloadLimit(Ipv6Address const& dst, time_point now) const;   // always inlined

    bool send(Ipv6Address dst, std::uint8_t nextHeader,
              std::span<std::byte const> l4, time_point now);
    bool send(Ipv6Address dst, std::uint8_t nextHeader,
              Packet<Traits>&& pkt, time_point now);
    bool sendFrom(Ipv6Address src, Ipv6Address dst, std::uint8_t nextHeader,
                   std::span<std::byte const> l4, time_point now);
    bool sendFrom(Ipv6Address src, Ipv6Address dst, std::uint8_t nextHeader,
                   Packet<Traits>&& pkt, time_point now);
};
```

## Data flow

### Receive

1. `NetStack::onFrameImpl` sees `EtherType::Ipv6` and calls
   `ipv6.receive(eth->payload, isGroupMac(eth->dst), now)`.
2. `receive` checks the length, the version nibble and that
   `40 + payloadLen` fits the buffer. There is no header checksum in IPv6.
3. `isForUs(dst)` accepts the link-local, the SLAAC global, the DHCPv6
   address, each of their solicited-node multicast addresses, `ff02::1`, and
   any group in `host.v6Groups`. Never `::` (RFC 4291 section 2.5.2: it "must
   not be used as the destination address of IPv6 packets"): while the
   link-local address is under its test after a link change (`Slaac::restart`)
   `host.v6LinkLocal` is `::`, and the comparison with it used to take such a
   packet as ours. `HostContext::isOurUnicast`, TCP's own check, the same.
4. Extension headers 0 (Hop-by-Hop), 43 (Routing) and 60 (Destination Options)
   are walked by their length field, in order (RFC 8200 section 4), their
   options unread. Two are refused - discarded, counted in
   `ipv6_ext_headers_refused` and answered with a Parameter Problem: a
   Routing header with Segments Left above 0 (code 0, pointing at its Routing
   Type: no type is implemented, and RFC 5095 has RH0 handled as an
   unrecognised one; with none left the header is ignored, RFC 8200 section
   4.4), and a Hop-by-Hop header anywhere but first (code 1, pointing at the
   Next Header field that names it; sections 4.1 and 4). Header 44 (Fragment)
   hands off to `reasm.reassemble`.
5. A walk that ends on anything but `6`, `17` or `58` met a next header this
   host does not recognise (AH and ESP among them: not implemented): counted
   in `ip_unknown_protocol` and answered with a Parameter Problem, code 1,
   pointing at the field that holds it (RFC 8200 section 4). No Next Header
   (59) is counted only. Every Parameter Problem quotes as much of the packet
   as fits 1280 octets, goes from the address the packet was sent to, draws on
   `errorBudget` (counted as `icmpv6_errors_sent` / `icmpv6_errors_rate_limited`)
   and is never sent for a multicast destination, a link-layer multicast or
   broadcast frame, an ICMPv6 error or Redirect, or a source of `::` (RFC 4443
   section 2.4).
6. The returned `L4In` carries the next-header value as `proto`, so `NetStack`
   dispatches `58` → `icmpv6OnReceive`, `17` → UDP, `6` → TCP; a reassembled
   datagram with any other one is counted in `ip_unknown_protocol`.

`reasm.reassemble` is the same call the IPv4 layer makes
(FragmentReassembly.hpp): up to `Traits::ipReassemblyContexts` datagrams in
flight, keyed on source + identification + next header, fragments in any
order, bounded by `Traits::ipReassemblyBytes`, expiring after
`Traits::ipReassembly` ([Reassembly](Reassembly.md)). The result's `hopLimit`
is set from the fragment that completed it. The completed datagram's payload
points into the reassembler's buffer, not into the frame packet.

`NdpResolver` has no receive path of its own: `icmpv6OnReceive`
([Icmp.md](Icmp.md)) parses NS/NA/RS/RA and calls `onNeighbor` and `sendNa`.
It also parses Packet Too Big and, through the shared `onPathMtuReport`,
calls `learnPathMtu` - for a quote of any protocol, once the quote's source
is one of our addresses and the report came to our unicast address.

### Transmit

Both `send` overloads — span and packet alike — are
`sendFrom(host().sourceFor(dst).v6(), …)`; only the two `sendFrom` bodies
build frames. Every finished frame then goes through the private
`dispatchFrame` (the v6 spelling of `Ipv4Layer::dispatchFrame`; the
`FrameBuilder` overload hands its packet to the `Packet&&` one), and every
header is written by the private `writeHeaders` (the twin of
`Ipv4Layer::writeHeaders`), so the decisions every send path shares are made
in exactly one place:

- **Source**: asked first, of the source the frame carries. The unspecified
  address `::` is refused and counted, `ip_no_source` (`unaddressed`, the
  IPv4 layer's counter): RFC 4862 section 5.4.2 and RFC 3590 keep it for a
  duplicate address probe and MLD before the link-local address is ours, and
  those are built and sent by `sendDadNs` and `sendMld`, never through here.
  What came here from `::` was a datagram source selection had no address for
  - while the link-local address is under its test after a link change
  (`Slaac::restart`), to a link-local or group destination. The caller sees
  `false`, as for any send not made. `canSendFrom(src, dst)` asks these
  questions - the source, then a route - without a frame, out of line, for an
  answer that spends a token and counts itself sent before it sends (the Port
  Unreachable, the Parameter Problem, the echo reply, a TCP reset): one that
  cannot leave spends nothing and is counted once (`Ipv4Layer::canSendTo`'s
  twin).
- **Destination MAC**: `ipv6MulticastMac(dst)` for a multicast destination,
  otherwise a zero placeholder patched later by NDP.
- **Delivery**: multicast goes straight to `host().sendPacket` /
  `FrameBuilder::send`; unicast goes through
  `ndp().sendResolved(nextHop(dst), …, now)`, which may park the frame until
  the address resolves - `Dispatch::parked`, as good as sent for the layer
  above ([NeighborCache](NeighborCache.md)); a datagram in fragments is as far
  as its worst fragment (`worse`).

`nextHop` is `dst` when `onLink(dst)` — link-local, multicast, or sharing the
first 8 bytes of a known `host.v6Prefix` or `host.v6AdvertisedPrefix` — and
`host.v6Router` otherwise.

The zero-copy `send(Packet&&)` prepends `EthHeader::Size + Ipv6Header::Size`
into the packet's headroom; if the payload exceeds `payloadLimit(dst, now)` -
the path MTU learned for `dst` (else `Traits::ipMtu`) minus 40 - or the
headroom is insufficient, it falls back to the copying path (and the packet is
still consumed). `sendFrom` fragments oversized payloads itself: 8-byte
aligned chunks of `(payloadLimit - 8) & ~7`, each carrying an 8-byte Fragment
extension header (next header 44) with a shared Identification (`fragmentIdentification`):
`++fragId` split into its place in a cycle of 2^16 (the low 16 bits) and its cycle (the high
16), each through `keyedPermutation16` (Isn.hpp: eight Feistel rounds over two octets, the
stack's SipHash as the round function). The low half is the place under the tweak
`fragmentLowTweak` ("V6FRAG", the IPv4 layer's permutation with a tweak of its own), the high
half the cycle under `fragmentHighTweak(place)`. Only the low 16 bits survive a stateless
translator (RFC 7739 section 4, RFC 7915 section 5.1.1), and they never repeat within 2^16
fragmented datagrams in a row, wherever the row starts; two datagrams 2^16 apart share them
and differ in the high half, so no Identification repeats within 2^32 (RFC 8200 section 4.5).
None can be predicted without the key (RFC 7739 section 3), and two values one destination
receives do not tell how many datagrams went to others in between - which one counter behind a
per-destination offset (RFC 7739 section 5.3 with a single counter) would - until it has seen a
whole cycle of the low half (gotchas below). Sixteen SipHash calls per fragmented datagram.
`writeHeaders`,
`payloadLimit` and the `Packet&&` `dispatchFrame` are `[[gnu::always_inline]]`:
the zero-copy send is every UDP datagram's path.

`NdpResolver` builds its messages in a `FrameBuilder` and ships them via
`finishIcmp6`, which writes the IPv6 header with **hop limit 255**
(mandatory for NDP), checksums the ICMPv6 body over the pseudo-header and
hands the frame to the link:

| Message | Source | Destination | Notes |
|---|---|---|---|
| `sendNs` | `v6LinkLocal` | target's solicited-node multicast | carries the Source Link-Layer option; gated on `hasV6()` |
| `sendNa` | our advertised address | caller-supplied IP and MAC | Override flag always set, Solicited flag from the parameter; Target Link-Layer option |
| `sendRs` | `v6LinkLocal` | `ff02::2` | Source Link-Layer option; gated on `hasV6()` |
| `sendDadNs` | `::` | target's solicited-node multicast | **no** link-layer option (RFC 4862) |
| `sendMldReport` | `v6LinkLocal` (`::` before there is one, RFC 3590) | the group | not via `finishIcmp6`: hop limit 1, Hop-by-Hop Router Alert + PadN, MLDv1 report type 131 |
| `sendMldReports` | as `sendMldReport` | each group of `Host::forEachV6ListenedGroup` | one walk for the three that report everything: a General Query (RFC 2710 section 4), the link back (`NetStack::reannounceMulticast`), the link-local address committed (`Slaac`, RFC 3590 section 4) |
| `sendMldDone` | as `sendMldReport` | `ff02::2` | the same message (`sendMld`) with type 132, naming the group left (RFC 2710 section 4) |

None of these go through `sendResolved`, because every destination MAC is
either derivable from a multicast address or already known.

```mermaid
flowchart TD
    RX[NetStack: EtherType::Ipv6] --> R[Ipv6Layer::receive]
    R -->|ext headers walked| L4[L4In]
    R -->|next header 44| RA[reasm.reassemble]
    L4 -->|58| I6[icmpv6OnReceive]
    I6 --> ON[NdpResolver::onNeighbor / sendNa]
    TX[UDP / TCP via L3] --> S[Ipv6Layer::send]
    S -->|multicast| SINK[host.sendFrame / sendPacket]
    S -->|unicast| SR[NeighborCache::sendResolved]
    SR -->|miss| NS[NdpResolver::sendNs]
```

## How to use it

`NetStack` builds both objects and the ordering matters — the layer holds a
reference to the resolver:

```cpp
HostContext<Traits>        host{};
NdpResolver<Clock, Traits> ndp{host};
Ipv6Layer<Clock, Traits>   ipv6{host, ndp};
L3<Clock, Traits>          l3{ipv4, ipv6};
```

`serviceSlow` drives the inherited cache maintenance, `joinMulticast`
announces a new group and `leaveMulticast` the end of one (joins are counted:
the last leave sends the Done):

```cpp
void serviceSlow(time_point now) { arp.service(now); ndp.service(now); ... }

bool joinMulticast(IpAddr group) {
    // ... v4 branch ...
    bool const ok = host.v6Groups.join(group.v6());
    if(ok && host.hasV6() && host.isReported(group.v6())) { ndp.sendMldReport(group.v6()); }
    return ok;
}

bool leaveMulticast(IpAddr group) {
    // ... v4 branch ...
    auto const left = host.v6Groups.leave(group.v6());
    if(left == GroupLeave::left && host.isReported(group.v6())) { ndp.sendMldDone(group.v6()); }
    return left != GroupLeave::notJoined;
}
```

`Slaac` drives the address-configuration messages:

```cpp
ndp().sendMldReport(address.solicitedNode());   // a tentative address: the group first (RFC 4862 5.4.2)
(void)probed(*fresh, now);                      // then the probes (sendDadProbes)
if(!ndp().sendRs()) { break; }                  // soliciting a router; refused: the next pass
```

and `icmpv6OnReceive` drives the reactive ones:

```cpp
if(!srcaddr.isUnspecified()) { ndp.onNeighbor(srcaddr, smac, now); }
if(ours) { ndp.sendNa(target, dst, dmac, solicited); }
```

Application code only ever sees the results (`main.cpp`):

```cpp
eth.joinMulticast(Kvasir::Net::Ipv6Address{"ff02::6:7708"});
UC_LOG_D("IPv6 global (SLAAC): {}", eth.host.v6Global);
```

## Invariants

- **Neighbor Discovery messages must arrive with hop limit 255** (RFC 4861
  section 7.1.1), and are dropped otherwise. Routers decrement, so this is the
  only proof that the sender is on our link; nothing in NDP is authenticated.
  The other validity checks of sections 6.1.1, 6.1.2, 7.1.1, 7.1.2 and 8.1 follow:
  ICMP Code 0 (`nd_code_ignored`), no multicast target in a solicitation or
  advertisement (`nd_target_multicast`), no option of length zero (section 4.6,
  `nd_option_zero_length`), a duplicate address probe only to a solicited-node
  group and without a link-layer address (`nd_dad_not_solicited_node`,
  `nd_dad_with_source_address`); a solicitation for a target not ours is
  discarded (section 7.2.3, `nd_ns_other_host`); and a solicitation, a router
  solicitation or advertisement teaches the cache only through its Source
  Link-Layer Address option (sections 7.2.3, 6.2.6, 6.3.4,
  `nd_ns_no_source_address`, `nd_router_no_source_address`) - [Icmp](Icmp.md).
- **A multicast source address is illegal** (RFC 4291 section 2.7) and dropped.
  Answering one aims the reply at a whole group. So is the loopback address
  `::1` (RFC 4291 section 2.5.3; Linux's ip6_rcv_core): an answer to it would
  leave the node addressed to itself (`frames_dropped_martian`).

## Gotchas

- **Checksum source-address coupling.** IPv6 has no header checksum, but every
  upper-layer checksum covers the pseudo-header. A caller that computes an L4
  checksum and then calls `send()` must use the same source address the layer
  will pick — `host().sourceFor(dst)` — or use `sendFrom` with an explicit
  source. This is why ICMPv6 echo replies and `L3::sendPortUnreachable` use
  `sendFrom`.
- **NDP messages must use hop limit 255.** `finishIcmp6` hard-codes it;
  `Traits::ipv6HopLimit` (64) applies to ordinary traffic only. Receivers use
  the 255 to prove the message was not forwarded.
- **`sendDadNs` must not carry a Source Link-Layer Address option**, because
  its source is `::` (RFC 4862). It is also the one NDP sender not gated on
  `hasV6()` — it runs before the link-local address is committed.
- **`sendMldReport` and `sendMldDone` bypass `finishIcmp6`** (both are the
  private `sendMld`) because they need a Hop-by-Hop Router Alert extension
  header and hop limit 1. Its byte layout (8-byte HBH + 24-byte MLD, payload
  length 32) is written by hand; changing one number means changing three.
- **Reassembly accepts fragments in any order**, with
  `Traits::ipReassemblyContexts` datagrams in flight, exactly as on the v4
  side (one shared reassembler). A reassembled `L4In` points into `reasm`,
  which is why `UdpSocket::onRx` range-checks the payload against the owning
  packet before taking ownership. It carries `fragmented`: a Neighbor
  Discovery message (RS, RA, NS, NA, Redirect) that came behind a Fragment
  header - an atomic fragment too - is ignored (RFC 6980 section 5, counted
  in `nd_fragmented_ignored`; `icmpv6OnReceive`).
- **The low 16 bits of the fragment Identification have a cycle of 2^16**: a
  host that has received all 65536 of one cycle, in order - natively or behind a
  stateless translator - knows those of the next. From then on two values it
  receives tell it how many fragmented datagrams went elsewhere between (modulo
  2^16), and it can predict the low 16 bits of ours to anyone: all of the
  Identification a translated host sees. Uniqueness in 16 bits for any 2^16
  datagrams in a row forces it (the row one datagram later holds the same
  values), as on the v4 side; the whole 32 bits of a datagram to a host reached
  natively still need the high half guessed. `fragId` is public, so a test can
  start a row at a cycle's edge or the counter's wrap.
- **The extension-header walk trusts the length field** but bounds every step
  against `end`; a Hop-by-Hop header claiming a huge length terminates the walk
  with `nullopt` (`frames_dropped_malformed`) rather than reading past the
  buffer - before any refusal, so a truncated header is malformed, not
  answered.
- **`onLink` is gated on a prefix being known, not on owning an address.**
  `host.v6Prefix` (a role's own prefix, such as an access point's),
  `host.v6AdvertisedPrefix` (the one we route for) and the on-link prefix list
  learned from Router Advertisements (`addOnlinkPrefix`, with each prefix's
  valid lifetime) all count, the two fields ignored while unspecified. Before either is known,
  only link-local and multicast destinations are on-link, and everything else
  is sent to `host.v6Router` — which is the unspecified address until an RA
  arrives, so those sends resolve nothing and fail.
- **`isForUs` is the only address filter** beyond the coarse Ethernet MAC
  check in `NetStack`. A multicast group must be in `host.v6Groups` (max 4)
  or its traffic is dropped here.
- **Frames come from `FrameBuilder`, not the stack**: every `NdpResolver`
  message builder and every span `sendFrom` frame draws one (the fragmenting
  loop draws one per fragment), so an exhausted staging ring makes these sends
  return `false` rather than blow the stack.
- **Memory:** the reassembly buffers (`ipReassemblyContexts` × `ipReassemblyBytes`,
  4 × 2560 B) plus the inherited neighbor cache and `ndpPending` × `ethMtu`
  parking area (~6 KB with the defaults).
- **`using Base::Base;` supplies the constructor.** `NetStack` writes
  `ndp{host}`; keep that form working.
- **`solicitNeighbor` is the CRTP hook** dispatched from
  `NeighborCache::solicit()`. Renaming it turns a compile error into a silent
  infinite recursion risk — the base uses a different name deliberately.

## Known limitations

- Extension headers: Hop-by-Hop, Routing and Destination Options are walked
  and Fragment is reassembled; AH (51), ESP (50), Mobility and every other
  value are unrecognised next headers. No option inside Hop-by-Hop or
  Destination Options is inspected (a Router Alert we receive is ignored), so
  an unrecognised option's action bits (RFC 8200 section 4.2, Parameter
  Problem code 2) are not honoured. After reassembly the next header from the
  Fragment header is taken as the upper layer: an extension header behind the
  Fragment header (Destination Options for the final destination, section 4.1
  note 3) is counted in `ip_unknown_protocol` and dropped, unanswered.
- No Routing type is processed; a Routing header with segments left is
  refused (above), one with none left is ignored.
- Reassembly: `Traits::ipReassemblyContexts` datagrams at a time, each capped
  at `Traits::ipReassemblyBytes`, expiring after `Traits::ipReassembly`.
- Path MTU: learned from Packet Too Big (never below 1280), never probed
  upward; an entry ages out after ten minutes ([PathMtu](PathMtu.md)).
  `Packet Too Big` is never generated - the stack does not forward. Outbound
  datagrams above the path MTU are fragmented by the source, which is legal
  but unfashionable.
- No flow label and no traffic class support — both are written as zero.
- Neighbor Discovery has Neighbor Unreachability Detection (`neighborReachability`, on by
  default; [NeighborCache](NeighborCache.md)), one default
  router (`v6Router`) rather than a router list, and no Redirect handling. The
  on-link prefix list and per-address lifetimes are kept ([Slaac](Slaac.md)).
- MLD is MLDv1 only: reports on join, every listened group again once the
  link-local address is committed (RFC 3590 section 4), a Done on the last
  leave, and a query is answered at once by re-reporting every listened group
  (rate-budgeted) - no delay timer and no report suppression, so the Done is
  always sent.
- `isForUs` accepts the link-local address, every `v6Addresses` entry
  (deprecated ones included), the DHCPv6 address, ff02::1, the joined groups
  (`v6Groups`, four) and the solicited-node groups of all of these, a
  tentative address's included.

## See also

- [NeighborCache](NeighborCache.md) — the cache, parking and retry logic
  `NdpResolver` inherits
- [Icmp](Icmp.md) — `icmpv6OnReceive`, the NS/NA/RS/RA parser that feeds this
- [Slaac](Slaac.md) — the address-configuration client driving the NDP senders
- [RouterAdvertiser](RouterAdvertiser.md) — the RA sender for router mode
- [Ipv4](Ipv4.md) — the parallel v4 layer with the same structure
- [Reassembly](Reassembly.md), [PathMtu](PathMtu.md) — the reassembler and the
  path-MTU cache both layers instantiate
- [Arp](Arp.md) — the v4 resolver, same base class
- [LinkAndL3](LinkAndL3.md), [NetStack](NetStack.md)

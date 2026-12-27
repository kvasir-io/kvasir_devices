# Ipv4.hpp

## Purpose

`Ipv4Layer` is the IPv4 network layer: it validates and demultiplexes inbound
datagrams, decides the next hop, builds outbound headers and drives fragment
reassembly and fragmentation. It is written to prepend headers into a pool
packet's headroom wherever possible so an application payload is never copied
on its way to the wire, with a copying fallback for the cases that need
fragmenting. IGMPv2 membership reporting lives here too, because a snooping
switch otherwise ages our multicast subscriptions out and stops forwarding the
groups.

## Key types / API

```cpp
enum class IpProto : std::uint8_t { Icmp = 1, Igmp = 2, Tcp = 6, Udp = 17 };

std::uint8_t octet(Ipv4Address a, int i);
MacAddress   ipv4MulticastMac(Ipv4Address g);   // 01:00:5e + low 23 bits

struct Ipv4Header {
    static constexpr std::size_t  MinSize    = 20;
    static constexpr std::uint8_t DefaultTtl = 64;
    static std::byte* write(std::byte* p, Ipv4Address src, Ipv4Address dst, IpProto proto,
                            std::uint16_t payloadLen, std::uint16_t ident,
                            std::uint16_t flagsOff = 0x4000,   // DF, offset 0
                            std::uint8_t  ttl = DefaultTtl);
};

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct Ipv4Layer {
    Ipv4Layer(HostContext<Traits>& h, ArpResolver<Clock, Traits>& a);

    HostContext<Traits>& host() const;

    bool      sameSubnet(Ipv4Address a, Ipv4Address b) const;
    Ipv4Address nextHop(Ipv4Address dst) const;
    bool      isForUs(Ipv4Address dst) const;

    std::optional<L4In> receive(std::span<std::byte> p, time_point now);

    void        learnPathMtu(Ipv4Address dst, std::uint16_t mtu, time_point now);
    std::size_t payloadLimit(Ipv4Address dst, time_point now) const;   // always inlined

    bool send(Ipv4Address dst, IpProto proto,
              std::span<std::byte const> l4, time_point now);
    bool send(Ipv4Address dst, IpProto proto, Packet<Traits>&& pkt, time_point now);
    template<typename Fill>   // fill(std::span<std::byte> l4): writes the l4Length bytes
    bool sendWithMac(Ipv4Address src, Ipv4Address dst, IpProto proto,
                     std::size_t l4Length, Fill&& fill,
                     MacAddress dstMac = broadcastMac);

    void sendIgmpReport(Ipv4Address group);
    void sendIgmpLeave(Ipv4Address group);   // Leave Group to 224.0.0.2
    void onIgmp(std::span<std::byte const> p);
};

// Ipv4Header: the options' verdict, RFC 791 section 3.1
static constexpr Options screenOptions(std::span<std::byte const> options);   // accepted, sourceRouted, malformed
```

Public data members that matter to a maintainer: `fragCount` (how many datagrams
were fragmented: the counter behind `fragmentIdentification()`), `reasm` (an `IpReassemblerFor`,
FragmentReassembly.hpp - see [Reassembly](Reassembly.md)) and `pathMtu` (a
`PathMtuCache`, see [PathMtu](PathMtu.md)), both shared with the v6 layer.

## Data flow

### Receive

1. `NetStack::onFrameImpl` sees `EtherType::Ipv4` and calls
   `ipv4.receive(eth->payload, now)`.
2. `receive` checks: at least 20 bytes, version nibble `4`, IHL in range, total
   length consistent with the buffer, and `ipChecksum(header) == 0`.
3. `isForUs(dst)` accepts our unicast address, `255.255.255.255`,
   `224.0.0.1`, any group in `host.v4Groups`, and the directed subnet
   broadcast of our own subnet. Anything else returns `nullopt`. Never
   0.0.0.0, with or without an address of ours (RFC 1122 section 3.2.1.3 (a):
   it "MUST NOT be sent, except as a source address"): while there is none,
   `host.ip` is 0.0.0.0, and the comparison with it used to take such a
   datagram as ours - it reached sockets, took a handshake and was answered.
   The directed subnet broadcast only while there is an address (under the mask
   kept after a lease ran out, 0.0.0.255 was "ours"). Linux takes 0.0.0.0 only
   from 0.0.0.0, as a broadcast, and from any other source as a martian
   destination (v6.12 net/ipv4/route.c, ip_route_input_slow). The 4.2BSD forms
   that put 0 for -1 (RFC 1122 section 3.3.6, a SHOULD) are not recognised -
   a stated deviation. While unaddressed the limited broadcast, `224.0.0.1` and
   the joined groups are still taken: the DHCP client asks for broadcast
   replies.
   `plausibleSource` follows, and a source of 0.0.0.0 (Linux's
   ipv4_is_zeronet) is taken to the limited broadcast, to a group in
   224.0.0.0/24 and as IGMP only (`fromNowhereAllowed`, out of line): Linux's
   rule (v6.12 net/ipv4/route.c, ip_route_input_slow: "Accept zero addresses
   only to limited broadcast"; ip_mc_validate_source for groups). Everything
   else from there - to our address, to our subnet's broadcast address, to a
   joined group beyond 224.0.0.0/24 - is a martian (`frames_dropped_martian`):
   0.0.0.0 is sent only "as part of an initialization procedure by which the
   host learns its own IP address" (RFC 1122 section 3.2.1.3 (a)), DHCP
   to the limited broadcast, and an answer to anything else would leave TO
   0.0.0.0 through the gateway. The rest of 0.0.0.0/8 is a source like any
   other, as in Linux: its ipv4_is_zeronet is `addr == 0` (v6.12
   include/linux/in.h). Then, when the IHL says there are options,
   `Ipv4Header::screenOptions` walks them (RFC 791 section 3.1: End of Option
   List and No Operation one octet, every other option a type, a length that
   counts both, the data): a Loose or Strict Source and Record Route (131,
   137) drops the datagram (`ipv4_source_routed`; RFC 7126 sections 4.3.5,
   4.4.5 make "drop" the default, and it is the only setting), a length below
   2 or past the header, or a type with no room for its length, is malformed
   (`frames_dropped_malformed`; RFC 1122 section 3.2.1.8), and every other
   option is ignored.
4. If the MF flag is set or the fragment offset is non-zero, the payload goes
   to `reasm.reassemble` (offset converted from 8-byte units to bytes);
   otherwise `receive` returns `L4In{src, dst, proto, payload}` where
   `payload` aliases the frame buffer.
5. `NetStack` switches on `L4In::proto`: ICMP → `icmpOnReceive`, UDP →
   `UdpDemux::onRx`, TCP → `Tcp::onSegment`, IGMP → `onIgmp`; any other
   protocol is counted in `ip_unknown_protocol` (no Protocol Unreachable).

`reasm.reassemble` is the step both families share (FragmentReassembly.hpp):
up to `Traits::ipReassemblyContexts` datagrams in flight, keyed on source +
ident + protocol, fragments in any order, the bounds and overlap rules of
[Reassembly](Reassembly.md). The completed datagram's `L4In::payload` points
into the reassembler's buffer, not into the frame packet.

`onIgmp` reacts only to type `0x11` (Membership Query) by re-reporting every
joined group.

### Transmit

1. `L3::send` calls `Ipv4Layer::send` for a v4 destination.
2. `payloadLimit(dst, now)` is `pathMtu.mtuFor(dst, now) - 20` — the
   path MTU learned for `dst` (else `Traits::ipMtu`). What fits is sent whole.
3. Zero-copy path (`Packet&&` overload): if the payload fits and
   `pkt.prepend(14 + 20)` succeeds, `writeHeaders` writes the Ethernet and
   IPv4 headers into the headroom and the packet goes to `dispatchFrame`.
   Otherwise the packet is moved into a local and the copying overload is used.
4. Copying path: the frame is assembled in a `FrameBuilder` pool packet. If it
   exceeds `payloadLimit` the datagram is split into fragments of that limit
   rounded down to a multiple of 8 (the unit of the fragment offset), sharing one
   Identification (`fragmentIdentification()`), each built and sent separately; the return value is the worst of
   the fragments' (`worse`: refused over parked over sent).
5. Either way the frame ends in the private `dispatchFrame` — one `Route`
   switch, with a `FrameBuilder` overload that hands its packet to the
   `Packet&&` one (the twin of `Ipv6Layer::dispatchFrame`): the derived group
   MAC for multicast, `ff:ff:ff:ff:ff:ff` for a broadcast, else
   `arp().sendResolved(nextHop(dst), …, now)`, which fills in the destination
   MAC or parks the frame and emits an ARP request: `Dispatch::sent`,
   `parked` (as good as sent: it leaves with the answer) or `refused`.
   `writeHeaders` and the `Packet&&` `dispatchFrame` are
   `[[gnu::always_inline]]`: the zero-copy send is every UDP datagram's path.
6. Before any of that `routeFor` asks whether the host has an address at all.
   Without one - before the first lease, after a NAK or an expired lease, which
   take the address and leave the gateway, the mask and the resolver - the
   frame is not sent (`Route::none`) and counted, `ip_no_source`
   (`unaddressed`, out of line): RFC 1122 section 3.2.1.3, "When a host sends
   any datagram, the IP source address MUST be one of its own IP addresses",
   and 0.0.0.0 only while the host learns its address - the DHCP client's
   messages, which go through `sendWithMac`. The caller sees `refused` (a UDP
   socket `SendResult::refused` and `udp_send_refused`, TCP
   `tcp_segments_refused`, an echo reply `icmp_echo_replies_unsent`) and sends
   again on its own schedule; the first datagram after an address came back
   leaves from it. Before, a resolver's retransmissions after its lease ran
   out left from 0.0.0.0 to the old resolver, through the gateway that stayed.
7. `canSendTo(dst)` asks `routeFor` the same question without a frame, out
   of line: an answer that spends a token of a budget and counts itself sent -
   the Port Unreachable, the echo reply, a TCP reset ([L3](LinkAndL3.md),
   [Icmp](Icmp.md), [Tcp](Tcp.md)) - asks it first, so one that cannot leave
   spends nothing and is counted once, as the send would have counted it
   (`ip_no_source`, `ip_no_route`). Asked before, because the token is spent
   before the send says what became of the frame.

`sendWithMac` bypasses ARP entirely and sends with an explicit destination MAC.
It exists for DHCP: the client broadcasts before it owns an address (`src` may
be `0.0.0.0`), and the server unicasts an OFFER to a client's hardware address
that no ARP cache can know yet. The frame is a pool packet (`FrameBuilder`): the
headers are written into it and `fill` writes the datagram's `l4Length` bytes
in place, so no datagram or frame stands on the caller's stack. (It used to
take the datagram as a span, built by the caller in an `ipMtu` stack buffer and
copied into an `ethMtu` stack frame: 3 KB at once on the DHCP client's path.)

`sendIgmpReport` builds a complete 46-byte frame by hand: an IPv4 header with
IHL 6 carrying the 4-byte Router Alert option, TTL 1, protocol 2, destination =
the group, and an IGMPv2 Membership Report body. The destination MAC comes from
`ipv4MulticastMac`, so no ARP is involved. One that finds no place or is refused is owed
(`HostContext::reportsOwed`, [NetStack](NetStack.md)). `sendIgmpLeave` is the same frame
(both are the private `sendIgmp`) with type 0x17, Leave Group, to the
all-routers group 224.0.0.2 (`ipv4AllRoutersMulticast`, RFC 2236 section 3),
still naming the group left.

## How to use it

Applications go through `NetStack::joinMulticast` and `leaveMulticast`, which
call into this layer. Joins are counted - a group two services joined is left
by the second leave - and 224.0.0.1 is never reported, on a join, for a query or
again, nor left on the wire (RFC 2236 section 6; `Host::forEachV4ReportedGroup`):

```cpp
bool joinMulticast(IpAddr group) {
    if(group.isV4()) {
        bool const ok = host.v4Groups.join(group.v4());
        if(ok && host.hasIp() && group.v4() != allHostsMulticast) { ipv4.sendIgmpReport(group.v4()); }
        return ok;
    }
    // ... v6 branch
}

bool leaveMulticast(IpAddr group) {
    if(group.isV4()) {
        auto const left = host.v4Groups.leave(group.v4());
        if(left == GroupLeave::left && host.hasIp() && group.v4() != allHostsMulticast) {
            ipv4.sendIgmpLeave(group.v4());
        }
        return left != GroupLeave::notJoined;
    }
    // ... v6 branch
}
```

and, from `main.cpp`:

```cpp
if(!haveIp && eth.host.hasIp()) {
    haveIp = true;
    eth.joinMulticast(Kvasir::Net::Ipv4Address{"239.6.7.8"});
}
```

`sendWithMac` is used through the UDP helper by the DHCP client:

```cpp
udpSendBroadcast<Clock>(drv.ipv4, from, broadcast, clientPort, serverPort, payload);
```

Stack sizing that affects this layer:

```cpp
struct SmallNetTraits : Kvasir::Net::DefaultNetTraits {
    static constexpr std::size_t               ipMtu             = 1500;
    static constexpr std::size_t               ipReassemblyBytes = 2560;
    static constexpr std::chrono::milliseconds ipReassembly{2000};
};
```

## Invariants

- **The Identification field is zero for atomic datagrams** (RFC 6864). It is
  meaningless for datagrams that will not be fragmented, and the obvious global
  counter is an information leak - it counts packets sent to *everyone*, which
  makes the device an idle-scan reflector. Fragmented datagrams still need
  distinct identifiers (RFC 6864 section 4.3: not repeated "within one MDL for a
  given source address/destination address/protocol tuple"): the count of
  datagrams fragmented so far, put through a keyed permutation of the 16-bit
  values (`keyedPermutation16`: eight Feistel rounds over two 8-bit halves,
  SipHash under the host's secret as the round function, the tweak
  `fragmentTweak`) - the permutation `Ipv6Layer::fragmentIdentification` takes,
  under its own tweak, for the low 16 bits of its Identification. No value comes
  twice within 2^16 fragmented datagrams, and two values a destination receives
  say nothing about how many went elsewhere between (RFC 7739 section 3). Eight
  SipHash calls per fragmented datagram, no RAM beyond the counter.
- **Source addresses are filtered on arrival** (`plausibleSource`): our own
  address, loopback, multicast and broadcast sources are dropped. `0.0.0.0`
  only to the limited broadcast, a group in 224.0.0.0/24 or as IGMP
  (`fromNowhereAllowed`): a DHCP client has no address yet.

## Gotchas

- **`L4In::payload` of a reassembled datagram points into `reasm`**, not into
  the pool packet. `UdpSocket::onRx` detects this (the span is not inside the
  owner packet) and falls back to copying instead of taking ownership — do not
  "optimise" that check away.
- **A context of `reasm` is reused by a later fragmented datagram.** Anything
  derived from a reassembled `L4In` must be consumed before `receive` is
  called again.
- **`isForUs` is the only address filter.** The Ethernet MAC filter in
  `NetStack` is coarse (it lets all group MACs through), so a joined multicast
  group must be registered in `host.v4Groups` or its datagrams are dropped
  here.
- **Unfragmented datagrams are emitted with DF set** (`flagsOff` defaults to
  `0x4000`), while our own fragments clear it. A Fragmentation Needed that
  comes back feeds `learnPathMtu` ([Icmp](Icmp.md)), and the next datagram to
  that destination is fragmented to fit ([PathMtu](PathMtu.md)).
- **The fragment Identification has a cycle of 2^16**: a host that has received
  all 65536 values of one cycle, in order, knows the next one - the price of
  uniqueness in 16 bits (a random value repeats within a few hundred datagrams).
- **The copying `send` builds each frame in a `FrameBuilder` pool packet**, one
  per fragment, so an empty pool makes it return `false` rather than blow the
  stack. Only `sendWithMac` still puts a `Traits::ethMtu`-sized array on the
  stack.
- **A partial failure in the fragmenting path is not rolled back.** If fragment
  3 of 5 cannot be built, fragments 1–2 are already on the wire, the rest are
  not sent (a datagram missing one can never reassemble) and the caller only
  sees `false`.

## Known limitations

- Options on receive are screened (above), not processed: none reaches a
  transport and a recorded route is never reversed for a reply (RFC 1122
  section 3.2.1.8 asks a host for both). None except the Router Alert of the
  IGMP messages is ever emitted.
- Path MTU: learned only from Fragmentation Needed, never probed upward; an
  entry simply ages out after ten minutes ([PathMtu](PathMtu.md)).
- Reassembly: `Traits::ipReassemblyContexts` datagrams at a time, each up to
  `Traits::ipReassemblyBytes` (2560 by default), expiring after
  `Traits::ipReassembly` (2 s).
- IGMP support is IGMPv2: queries are answered at once (no delay timer, no
  report suppression - so a leave always sends its Leave Group, also while an
  IGMPv1 querier is present, which is not tracked), no IGMPv3 source
  filtering. Membership is never reported nor left unless `host.hasIp()`.
- No TTL handling on receive beyond ignoring the field; the stack never
  forwards, so it never decrements.
- No DSCP/ECN support — the field is written as zero, and a connection has no
  Diffserv value to set (RFC 9293's MUST-48).

## See also

- [NetStack](NetStack.md) — the receive dispatch that calls `receive`
- [LinkAndL3](LinkAndL3.md) — the family dispatcher above this layer
- [Arp](Arp.md) and [NeighborCache](NeighborCache.md) — `sendResolved`, which
  every non-broadcast send goes through
- [Icmp](Icmp.md) — the ICMP echo responder built on `Ipv4Layer::send`
- [Udp](Udp.md), [Tcp](Tcp.md)
- [Ipv6](Ipv6.md) — the parallel v6 layer with the same shape
- [Reassembly](Reassembly.md) — the shared fragment reassembler this layer instantiates
- [PathMtu](PathMtu.md) — the shared path-MTU cache this layer instantiates

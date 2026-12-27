# Ethernet.hpp + L3.hpp

## Purpose

`Ethernet.hpp` is the link layer: a handful of free functions and static header
accessors that read and write the 14-byte Ethernet II header directly on a byte
span, with no object holding a copy of the frame. `L3.hpp` sits one layer above
IPv4 and IPv6 and dispatches on address family, so UDP, TCP and the socket
handles are written exactly once for both families instead of being duplicated
or templated per family. Neither file owns state: `EthHeader` is a namespace of
static functions, and `L3` is two reference wrappers plus three methods.

## Key types / API

### Ethernet.hpp

```cpp
enum class EtherType : std::uint16_t { Ipv4 = 0x0800, Arp = 0x0806, Ipv6 = 0x86DD };

inline constexpr MacAddress broadcastMac{"ff:ff:ff:ff:ff:ff"};

bool       isGroupMac(MacAddress const& m);          // LSB of octet 0
MacAddress ipv6MulticastMac(Ipv6Address const& a);   // 33:33:<low 4 bytes>

struct EthHeader {
    static constexpr std::size_t Size = 14;
    static MacAddress dst(std::byte const* p);
    static MacAddress src(std::byte const* p);
    static EtherType  ethertype(std::byte const* p);
    static std::byte* write(std::byte* p, MacAddress const& dst,
                            MacAddress const& src, EtherType et);
};

struct EthFrame {
    MacAddress           dst, src;
    EtherType            ethertype;
    std::span<std::byte> payload;   // aliases the caller's buffer
};

std::optional<EthFrame> parseEth(std::span<std::byte> frame);
```

The IPv4 multicast MAC mapping (`01:00:5e` + low 23 bits) is not here; it lives
in `Ipv4.hpp` as `ipv4MulticastMac`.

### L3.hpp

```cpp
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct L3 {
    L3(Ipv4Layer<Clock, Traits>& a, Ipv6Layer<Clock, Traits>& b);

    // Copying: `l4` is the complete transport header + payload.
    bool send(IpAddr dst, std::uint8_t proto,
              std::span<std::byte const> l4, time_point now);

    // Zero-copy: pkt.data() is the transport datagram; IP and Ethernet headers
    // are prepended into its headroom. The packet is always consumed.
    bool send(IpAddr dst, std::uint8_t proto, Packet<Traits>&& pkt, time_point now);

    // ICMP/ICMPv6 Destination Unreachable (Port) for a datagram nobody bound.
    void sendPortUnreachable(L4In const& pkt, time_point now);
};
```

`proto` is a raw `std::uint8_t` rather than `IpProto`, because IPv6 next-header
values such as `58` (ICMPv6) have no `IpProto` enumerator; the v4 branch casts
back to `IpProto` internally.

## Data flow

### Receive

The link layer has no receive path of its own. `NetStack::onFrameImpl` calls
`parseEth` once, applies the software MAC filter (`isGroupMac(eth->dst) ||
eth->dst.octets == host.mac.octets`) and hands `eth->payload` — a subspan of the
driver's buffer, not a copy — to ARP, `Ipv4Layer::receive` or
`Ipv6Layer::receive`. `L3` is likewise not on the receive path: both IP layers
produce a family-agnostic `L4In` that `NetStack` routes to UDP/TCP/ICMP
directly.

The one exception is `L3::sendPortUnreachable`, which is *triggered* by a
receive: `UdpDemux::onRx` calls it when no socket is bound to the destination
port.

### Transmit

1. `UdpSocket::sendTo` or `Tcp::emit` builds the transport datagram and calls
   `l3.send(dst, proto, …, now)`.
2. `L3::send` inspects `dst.isV4()` and forwards to
   `Ipv4Layer::send(dst.v4(), IpProto{proto}, …)` or
   `Ipv6Layer::send(dst.v6(), proto, …)`.
3. That layer writes its IP header, calls `EthHeader::write` with a placeholder
   destination MAC (or the derived multicast MAC), and passes the frame to the
   ARP/NDP resolver, which fills the destination MAC in and calls the driver
   sink.
4. The `bool` result propagates back unchanged: `false` means the frame was not
   handed to the driver (staging full, or address resolution still pending).

`sendPortUnreachable` builds the error message on the stack. The
family-independent mechanics — the 8-byte ICMP error header (type, code,
zeroed unused word) and the `min(pkt.payload.size(), 8)`-byte quote of the
offending datagram — are written once, in the private `fillUnreachable`
helper; only the guard, the reconstructed IP header and the checksum stay per
family. Ahead of both, one guard is common: a datagram that came in a frame to a
group or the broadcast MAC (`L4In::linkMulticast`, set by `NetStack::onFrameImpl`)
is never answered, whatever IP address it carries (RFC 1122 section 3.2.2,
RFC 1812 section 4.3.2.7, RFC 4443 section 2.4(e.4), (e.5)).

1. IPv4 guard: the reply is only sent when `pkt.dst.v4()` equals our own
   unicast address — never for broadcast or multicast destinations, because
   IPv4 has broadcasts to refuse (the smurf amplifier). Type 3 / code 3, a
   reconstructed 20-byte IPv4 header (src = peer, dst = us) and the quote;
   checksummed with `ipChecksum` and sent via `Ipv4Layer::send`.
2. IPv6 guard: skipped when `pkt.dst.v6().isMulticast()` — IPv6 has no
   broadcast, so this one test is the whole family policy. Type 1 / code 4, a
   reconstructed 40-byte IPv6 header and the quote; checksummed with
   `l4ChecksumV6` and sent with `Ipv6Layer::sendFrom(pkt.dst.v6(),
   pkt.src.v6(), 58, …)` so the source address matches the address the peer
   originally addressed.

The two guards are deliberately different — each encodes its family's own
abuse case — and are kept spelled out per family; only the shared message
mechanics were folded into `fillUnreachable`.

## How to use it

Application and driver code does not call `L3` directly — `NetStack` builds it
from the two IP layers and passes it to the transports:

```cpp
Ipv4Layer<Clock, Traits> ipv4{host, arp};
Ipv6Layer<Clock, Traits> ipv6{host, ndp};
L3<Clock, Traits>        l3{ipv4, ipv6};
UdpDemux<Clock, Traits>  udp{&host, &l3};
Tcp<Clock, Traits>       tcp{host, l3};
```

Inside a transport the family never appears (from `UdpSocket::sendTo`):

```cpp
return l3->send(to.ip, std::to_underlying(IpProto::Udp), std::move(pkt), now);
```

`Ethernet.hpp` is used wherever a layer builds a complete frame in a scratch
buffer, for example `RouterAdvertiser::advertise`:

```cpp
std::array<std::byte, EthHeader::Size + Ipv6Header::Size + raLen> f{};
EthHeader::write(f.data(), ipv6MulticastMac(dst), host.mac, EtherType::Ipv6);
```

and in the NDP/multicast paths that need no address resolution because the
destination MAC is derived arithmetically from the group address.

## Invariants & gotchas

- **`EthFrame::payload` aliases the caller's buffer.** It stays valid only as
  long as the frame buffer (or the pool packet) the driver passed to
  `onFrame`. Nothing downstream may store it past the call.
- **`parseEth` validates only the length.** It does not check the EtherType
  against a whitelist and does not handle VLAN tags — an 802.1Q frame is parsed
  as EtherType `0x8100` and silently dropped by the dispatch switch.
- **No FCS.** The MAC appends and strips the 4-byte frame check sequence;
  `Traits::ethMtu` (1536 by default) excludes it. Neither the link layer nor
  the drivers pad short frames to the 60-byte Ethernet minimum — the MAC does.
- **`EthHeader::write` returns the past-the-end pointer**, which is how the IP
  layers chain header writers; it never bounds-checks, so the caller must have
  reserved at least 14 bytes.
- **The `dst` MAC is written as `MacAddress{}` (all zeros) by the IP send
  paths** and patched afterwards by ARP/NDP. A frame that escapes to the wire
  without going through a resolver therefore has a zero destination MAC.
- **`L3` holds `std::reference_wrapper`s**, so both IP layers must outlive it,
  and the object must not be moved after the transports have captured a
  reference to it.
- **`sendPortUnreachable` allocates its message on the stack** as
  `8 + Ipv6Header::Size + 8` = 56 bytes at most, independent of `Traits`. It
  deliberately does not honour any ICMP error rate limit.

## Known limitations

- No VLAN (802.1Q), no jumbo frames, no LLC/SNAP encapsulation.
- `EtherType` covers only IPv4, ARP and IPv6; anything else (LLDP, a VLAN tag,
  an 802.3 length) is dropped and counted as `frames_dropped_ethertype`.
- `L3` keeps no route cache — every send re-runs the next-hop decision in the
  IP layer. The path MTU is not here either: each IP layer keeps its own
  (`pathMtu`, see [PathMtu](PathMtu.md)), fed by the ICMP parsers.
- The ICMP errors the stack originates are Destination Unreachable (Port),
  only for UDP, from here, and the ICMPv6 Parameter Problem for a refused
  extension header or an unknown next header, from `Ipv6Layer::receive`
  ([Ipv6](Ipv6.md)). A TCP segment to a closed port gets an RST from `Tcp`
  instead; other conditions (TTL exceeded, packet too big, an unknown IPv4
  protocol) are never reported.
- ICMP errors are rate-limited per family (`errorBudget`, a token bucket of
  `Traits::icmpErrorRate`, 20 a second by default; RFC 1812 4.3.2.8 / RFC 4443
  2.4(f)), so a UDP port scan gets at most that many replies a second; the
  Parameter Problems draw on the v6 one.

## See also

- [NetStack](NetStack.md) — where `parseEth` and the MAC filter are called
- [Ipv4](Ipv4.md), [Ipv6](Ipv6.md) — the two branches `L3` dispatches to
- [Arp](Arp.md) and [NeighborCache](NeighborCache.md) — next-hop MAC resolution
- [Udp](Udp.md), [Tcp](Tcp.md) — the transports that send through `L3`
- [Icmp](Icmp.md) — the echo responders, distinct from `sendPortUnreachable`

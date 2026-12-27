# Software TCP/IP stack for the W5500 (MACRAW mode)

`W5500_raw.hpp` drives a Wiznet W5500 in **MACRAW** mode — socket 0 carries raw
Ethernet frames — and runs a self-written TCP/IP stack on the MCU. This is an
alternative to letting the chip offload TCP/UDP to its own hardware
sockets. The two cannot be used at the same time (they use socket 0 differently).

## Layers (`Net/*.hpp`)

All protocol headers are hardware-agnostic: they take `std::span<std::byte>` and
emit frames through an injected `PacketSink` callback, so they have no dependency
on SPI and can be unit-tested on a host with a fake transport.

| File | Responsibility |
|------|----------------|
| `Address.hpp`  | `MacAddress` / `Ipv4Address` / `Gateway` / `SubnetMask` (+`_mac`/`_ip`/… literals), `StaticIpConfig` / `DhcpIpConfig` |
| `DhcpMessage.hpp` | DHCP wire-format: option enums/structs, request layout, reply parser (`Dhcp`, `dhcpParse`, `OptionFields::*`) |
| `Endian.hpp`   | unaligned `loadBigEndian<T>` / `storeBigEndian<T>`, the width in the type (never `reinterpret_cast` wire fields) |
| `Durations.hpp` | `Millis32` / `Seconds32`: the 32-bit durations the stack keeps per connection, address or lease (half the bytes of `std::chrono::milliseconds`); a wire field becomes one at its codec. `Rate<Per>`: `count` events every `Per`, what a `TokenBucket` is built from |
| `Instant.hpp` | `Instant<Clock>`: a time point that may not be set - a timer that is not running, a moment that has not come. "Not set" is the far end of the clock, never the epoch: an instant a timer can really have |
| `Checksum.hpp` | one's-complement checksum + L4 pseudo-header checksum |
| `Config.hpp`   | the compiler attributes the stack spells once (`NET_ALWAYS_INLINE`); each can be overridden by defining it before any net header |
| `Hot.hpp`      | `NET_HOT` on the per-frame code (link driver, frame receive, TCP/IP send): the SDK's `KVASIR_HOT_FUNC`, which the image's `HOT_FUNCS` option places (`ram`: copied to SRAM at boot); empty on the host. `NET_WARM` (`KVASIR_WARM_FUNC`): what that code calls out of line, which `WARM_FUNCS ram` puts beside it. What it covers and what each part was measured to buy is in the header |
| `ByteRing.hpp` | fixed-capacity byte FIFO with random-access peek (TCP streams) |
| `Host.hpp`     | shared mutable identity (`mac/ip/gateway/subnet`) + the frame sink |
| `Ethernet.hpp` | frame parse/build, `EtherType` |
| `Arp.hpp`      | expiring cache + request/reply + parked-frame resolution |
| `Ipv4.hpp`     | header parse/build, checksum, next-hop selection, `isForUs`, send |
| `Icmp.hpp`     | echo reply (ping) |
| `Udp.hpp`      | datagram-boundary sockets, demux, broadcast helper |
| `Tcp.hpp`      | full RFC 793 state machine, seq/ack, RTO, congestion control, out-of-order rx, listen/connect |
| `Dhcp.hpp`     | DHCPv4 client state machine (reuses the wire helpers from `DhcpMessage.hpp`) |
| `Dhcpv6.hpp`   | stateful DHCPv6 client (SOLICIT/REQUEST/RENEW → IA_NA address in `host->v6Dhcp`) |
| `Dhcpv6Message.hpp` | DHCPv6 wire-format: `Dhcpv6MessageType` / `Dhcpv6Option`, DUID constants, fixed header offsets (shared with `Dhcpv6Server.hpp`) |
| `LeaseTimers.hpp` | where both DHCP clients put a T2 of their own after T1: `renewalMargin`, `lateRebinding` |
| `IpAddr.hpp`   | `Ipv6Address` (+`_ip6`), unified `IpAddr` (v4 or v6), `L4In` |
| `Ipv6.hpp`     | IPv6 header + `Ipv6Layer` + `NdpResolver` (Neighbor Discovery) |
| `Icmpv6.hpp`   | ICMPv6 echo + NS/NA/RA processing |
| `L3.hpp`       | family dispatcher UDP/TCP send through |
| `LinkSilence.hpp` | the silent-link watch: frames out and none in for `linkSilence`, the neighbour heard from last asked, the driver restarted ([NetStack](NetStack.md#the-silent-link)) |
| `Slaac.hpp`    | IPv6 autoconfig (link-local + RS/RA → global) |

### Dual-stack (IPv4 + IPv6)

UDP and TCP are family-agnostic: addresses are a unified `IpAddr` that holds
either family, and the transport sends through the `L3` facade. `Ipv4Address` and
`Ipv6Address` convert to `IpAddr` implicitly, so v4 call sites are unchanged and
v6 ones just pass an `Ipv6Address`:

```cpp
eth.connectTcp("192.0.2.10"_ip,   1234);   // IPv4
eth.connectTcp("fe80::1"_ip6,     1234);   // IPv6 (link-local)
```

IPv6 addresses come from **SLAAC**: the link-local `fe80::` address is derived
from the MAC immediately; a Router Solicitation is sent and a global address is
built from the Router Advertisement prefix, and [Dhcpv6Client](Dhcpv6Client.md)
can lease one as well (`Config::enableDhcpv6`). Neighbor Discovery
(`NdpResolver`) replaces ARP for v6. The device answers IPv6 ping and NS, and is
reachable at its link-local address even with no router present.

Because IPv6 NDP/RA use multicast MACs (`33:33:…`) that the chip's MAC filter
would drop, the driver runs MACRAW with the filter **off** (`Sn_MR = 0x04`) and
filters in software (`isGroupMac` / our MAC) early in `dispatch`.

Every address runs Duplicate Address Detection before use, and joined groups are
reported by MLDv1. Fragments are reassembled; AH and unknown extension headers
are dropped (Hop-by-Hop, Routing and Destination Options are skipped without
reading their options - see [Readiness](Readiness.md#what-is-not-there)).

Sizing lives in the traits ([NetTraits](NetTraits.md): connection counts, ring
sizes, MSS, timers).

## Design notes / limitations

- MACRAW opens with `Sn_MR = 0x04` (MACRAW, MAC filter off, as above): the chip
  passes every frame and software filters. In MACRAW the chip ignores
  SIPR/GAR/SUBR — the software stack owns the IP configuration.
- RX honours the 2-byte big-endian length prefix (which *includes* itself) and
  splits reads/writes across the 16 KB ring boundary (`& 0x3FFF`).
- Outbound protocol code is synchronous; it stages frames into a small ring that
  the async SPI command engine drains across `poll()` calls. If the ring is full
  `send` returns false ("not sent") and TCP retransmits.
- TCP reassembles out-of-order segments into a pooled block cache
  (`tcpOooBlocks`) and negotiates window scaling, timestamps and SACK (each a
  `TcpFeatures` switch, all on by default); congestion control is RFC 5681
  with NewReno and RFC 6675 recovery. Throughput is bounded by `tcpRxBytes` /
  `tcpTxBytes`, not by the protocol — see [Tcp](Tcp.md).

## Usage

```cpp
#include "kvasir/Net/drivers/W5500_raw.hpp"

struct NetCfg {
    static constexpr MacAddress mac = "de:ad:be:ef:00:01"_mac;
    static constexpr std::string_view hostname = "rp2350";

    // Static IP:
    static constexpr StaticIpConfig ipConfig{
        "192.0.2.50"_ip, "192.0.2.1"_gateway, "255.255.255.0"_subnet_mask};
    // ...or DHCP:  static constexpr DhcpIpConfig ipConfig{};
};

using Eth = W5500Raw<Clock, Spi, CsPin, RstPin, NetCfg>;
Eth eth{HW::harvestEntropy()};   // single, non-movable; the stack's 128-bit key (Isn.hpp)

// Connections live in a pool the application owns; a port listens from here
// on and listens again after a link loss (TcpConnectionPool.md).
Kvasir::Net::TcpConnectionPool<Eth, 4> clients{};
auto echoPort = clients.open(eth, 80);
auto udp      = eth.openUdp(5005);   // a move-only handle; empty says why (failure())

void loop() {
    eth.poll();                 // pump every iteration (non-blocking)
    if(!eth.ready()) { return; }

    // --- TCP server: accept what is pending, then serve each connection ---
    echoPort.service([](auto& stream) {
        std::array<std::byte, 256> buf;
        auto in = stream.receive(buf);              // received bytes (may be empty)
        if(!in.empty()) { (void)stream.send(in); }  // echo
    });                                             // closed ones are released here

    // --- UDP ---
    std::array<std::byte, 256> buf;
    if(auto r = udp.receive(buf)) { (void)udp.sendTo(r->from, r->data); }   // echo back
}
```

`poll()` must be called frequently from the main loop (it time-budgets its SPI
work to ~1 ms). Sockets and connections are move-only owning handles
(Handles.md): dropping one releases it, so nothing is released by hand.

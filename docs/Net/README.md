# Kvasir network stack

A header-only, allocation-free TCP/IP stack for microcontrollers, plus the
device drivers that carry it. Everything is a template parameterised on a
clock and a traits type; there is no dynamic allocation, no RTTI, no
exceptions, and no global state — the whole stack is one object graph you own.

Written for a single-threaded poll loop: the application calls `poll()` on the
driver, which pumps the bus and drives the protocol timers. Nothing here is
interrupt-safe.

## Reading order

If you are new to the codebase, read in this order:

1. [NetStack](NetStack.md) — the composition root. Shows how every layer below
   is wired together and what the `serviceFast` / `serviceSlow` contract is.
2. [Drivers](Drivers.md) — the contract a device driver satisfies to host the
   stack, and how the application API (`openUdp`, `tcpListen`, `accept`, …)
   reaches it.
3. [Packet](Packet.md) and [Handles](Handles.md) — the two ownership models you
   will meet everywhere: pool packets for frames, RAII handles for sockets.
4. [NetTraits](NetTraits.md) — how you resize and retune the stack for your
   application without editing library headers.

## Foundations

| Document | Covers |
|---|---|
| [NetTraits](NetTraits.md) | `DefaultNetTraits`, the `ClockLike` / `NetTraitsLike` concepts, `net_traits_of_t` |
| [Packet](Packet.md) | `Packet<Traits>`, `PacketPool<Traits>` — the zero-copy buffer model |
| [Host](Host.md) | `HostContext<Traits>` — shared identity, addresses and TX sinks |
| [Handles](Handles.md) | `UdpSocket<Stack>`, `TcpStream<Stack>` — move-only socket ownership |
| [FunctionRef](FunctionRef.md) | the non-owning callable reference used for all callbacks |
| [Addressing](Addressing.md) | `MacAddress`, `Ipv4Address`, `Ipv6Address`, `IpAddr` |
| [Primitives](Primitives.md) | endian access and Internet checksums |
| [ByteRing](ByteRing.md) | the byte ring buffer behind TCP's send/receive queues |
| [Buffers](Buffers.md) | `BufferArena`, `ArenaRing`, `HybridRxQueue` — where a connection's bytes actually live |
| [FrameAssembly](FrameAssembly.md) | `FrameWriter`, `FrameBuilder` — building an outgoing frame without pointer arithmetic or 1.5 KiB of stack |
| [Pacing](Pacing.md) | `RttEstimator`, `TokenBucket` — when the stack is allowed to send |
| [TxStagingRing](TxStagingRing.md) | the outbound frame queue every driver shares |
| [Tlv](Tlv.md) | the type-length-value codec shared by the DHCP family |
| [NeighborCache](NeighborCache.md) | address resolution shared by ARP and NDP |
| [Reassembly](Reassembly.md) | IP fragment reassembly, shared by IPv4 and IPv6 |
| [PathMtu](PathMtu.md) | the path MTU learned per destination, shared by IPv4 and IPv6 |
| [CounterFields](CounterFields.md) | named counters a report can walk, without macros |
| `Log.hpp` | the stack's `NET_LOG_D/I/W/E` lines: defined by the application, or uc_log's when it is on the include path, else nothing |

## Protocol layers

| Document | Covers |
|---|---|
| [LinkAndL3](LinkAndL3.md) | Ethernet framing and the IPv4/IPv6 dispatcher |
| [Ipv4](Ipv4.md) | IPv4 layer, fragmentation and reassembly, IGMP |
| [Ipv6](Ipv6.md) | IPv6 layer and Neighbor Discovery |
| [Arp](Arp.md) | ARP wire format and resolution |
| [Icmp](Icmp.md) | ICMPv4 and ICMPv6 receive paths |
| [Udp](Udp.md) | `UdpSocket` (zero-copy datagrams) and `UdpDemux` |
| [Tcp](Tcp.md) | `TcpConnection` and the TCP engine (`TcpTypes.hpp`, `TcpConnection.hpp`, `TcpOptions.hpp`, `TcpSack.hpp`, `TcpCongestion.hpp`, `TcpOutOfOrder.hpp`, `TcpBacklog.hpp`) |
| [TcpConnectionPool](TcpConnectionPool.md) | one pool of connections, port-scoped per service |
| [UdpPort](UdpPort.md) | a UDP port a service owns, that opens itself |

## Application services

| Document | Covers |
|---|---|
| [Dns](Dns.md) | the stub resolver, its anti-spoofing, and the compression-pointer parser |
| [Mdns](Mdns.md) | answering `<hostname>.local` on the link, the rules about staying quiet; `.local` lookups |
| [TimeSync](TimeSync.md) | SNTP and PTP: what accuracy each really delivers here, and their opposite sign conventions |
| [HostServices](HostServices.md) | mDNS + DNS + SNTP + PTP, and the start-up ordering they need |
| [Iperf](Iperf.md) | an iperf2-compatible TCP and UDP throughput server, with the UDP server report |
| [CaptiveDns](CaptiveDns.md) | the captive portal's DNS reply: every name resolves to the device, per RFC 1035 |

## Address configuration

| Document | Covers |
|---|---|
| [Slaac](Slaac.md) | IPv6 stateless autoconfiguration and duplicate address detection |
| [RouterAdvertiser](RouterAdvertiser.md) | acting as an IPv6 router (access-point mode) |
| [DhcpClient](DhcpClient.md) | DHCPv4 client and the BOOTP/option message format |
| [Dhcpv6Client](Dhcpv6Client.md) | DHCPv6 client (IA_NA) |
| [DhcpServer](DhcpServer.md) | DHCPv4 server for self-hosted networks |
| [Dhcpv6Server](Dhcpv6Server.md) | DHCPv6 server (stateful IA_NA) |

## Drivers

| Document | Covers |
|---|---|
| [Drivers](Drivers.md) | the driver contract: what a driver must provide; its application-facing half as a concept, `LinkDriver` (`LinkDriver.hpp`) |
| [W5500Raw](W5500Raw.md) | WIZnet W5500 in MACRAW mode over SPI |
| — | `W5500Registers.hpp`, `W5500SpiCommands.hpp` and `W5500Header.hpp` hold the register map, the SPI steps and the 3-byte transaction header, apart from any one driver |
| [Cyw43](Cyw43.md) | Infineon CYW43439 WLAN: bring-up, station and access-point mode (credentials in `Cyw43Credentials.hpp`, as a flash cell in `Cyw43StoredNetworks.hpp`) |
| [Cyw43PioSpi](Cyw43PioSpi.md) | the PIO half-duplex SPI transport (on `Pio::StateMachine`) and the queued-master adapter |
| [Tc6](Tc6.md) | OPEN Alliance TC6 10BASE-T1S and the Microchip LAN8650/1 (runs on a LAN8651; what is not yet exercised is on the page) |
| [HostNode](HostNode.md) | the stack as a Linux process: `FdLink` over a TAP device, a macvtap device or a packet socket (`drivers/Linux/FdLink.hpp`, `drivers/Linux/Open.hpp`), the `host_node` example and its live checks |
| [Simulation](Simulation.md) | several nodes of the stack on one bad wire, in one process, on a manual clock: `Impairment`, `Wire`, `Station` (`test/net/SimNet.hpp`), the seeded transfer table `test_sim_tcp`, `just net-sim` |
| [Ch390Raw](Ch390Raw.md) | WCH CH390H/CH390D 10/100 MAC + PHY over SPI (`Ch390Raw.hpp`, register map and memory layout in `Ch390Registers.hpp`) |

## Before you deploy

[Readiness](Readiness.md) is the honest assessment: what the stack does about
packet loss, congestion and path MTU, what the counters say under real load,
and the one list of what is not there (TLS and DTLS are out of scope).

[Security](Security.md) is the one document to read before putting this on a
network that strangers can reach. It covers resource exhaustion, blind attacks
on established connections, amplification, and link-local trust - with the
traits that tune each defence.

## Testing

| Document | Covers |
|---|---|
| [Testing](Testing.md) | **start here** — every check, one command to run them all, and what each is not evidence for |
| [Readiness](Readiness.md) | where this stack can be deployed today, what it does about loss and congestion, and what is still missing |
| [BufferPlan](BufferPlan.md) | where the RAM goes, and the staged plan for configuring and sharing it |
| [ZeroCopy](ZeroCopy.md) | every copy of a payload byte on each path, which are structural and which were removed |
| [Security](Security.md) | the threat model, every defence and why it exists, and what is still open |
| [Fuzzing](Fuzzing.md) | host fuzzing of the parsers: targets, corpora, and the bugs it found |
| [FaultInjection](FaultInjection.md) | breaking the device on purpose, so the recovery paths get exercised |

On-device suites (happy path, abuse, malformed packets, reconnect stability)
belong to the firmware that runs the stack on a board; [Testing](Testing.md)
says how they relate to the host checks. The admin command port a device is
interrogated through is in the library:
[LineCommandServer](LineCommandServer.md) and [TextWriter](TextWriter.md).

## Design rules

These hold across every component; breaking one is a bug, not a trade-off.

- **No dynamic allocation.** Every buffer is sized at compile time from
  [NetTraits](NetTraits.md). Exhaustion is reported as backpressure (a failed
  send, a dropped frame), never as an allocation failure.
- **Ownership is explicit and moves.** Frames travel as move-only
  `Packet` handles; sockets and connections as move-only `UdpSocket` /
  `TcpStream` handles that release on destruction. Nothing is reference
  counted and nothing is shared.
- **Zero copy where the hardware allows it.** A received datagram is the pool
  packet the driver's DMA filled, narrowed to the payload; a transmitted one
  has its headers written into reserved headroom. Copies exist only on paths
  that genuinely need them (TCP rings, reassembled fragments).
- **No `void*`, no raw callbacks.** Type erasure goes through
  [FunctionRef](FunctionRef.md).
- **Single-threaded poll loop.** No component is interrupt-safe or
  thread-safe; all of them assume one caller.

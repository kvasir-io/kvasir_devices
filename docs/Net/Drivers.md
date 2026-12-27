# Driver contract

## Purpose

The software TCP/IP stack (`Kvasir::Net::NetStack`) is hardware-agnostic: it parses and
builds Ethernet frames and knows nothing about SPI, PIO or a WLAN chip. A *driver* is the
one component that owns a `NetStack`, feeds received frames into it, drains the frames it
produces onto a bus, and re-exports a small application API. This document derives that
contract from the four implementations that exist today,
[`W5500_raw.hpp`](../../src/kvasir/Net/drivers/W5500_raw.hpp),
[`Cyw43/Cyw43Raw.hpp`](../../src/kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp),
[`Tc6/Tc6Raw.hpp`](../../src/kvasir/Net/drivers/Tc6/Tc6Raw.hpp) and
[`Ch390/Ch390Raw.hpp`](../../src/kvasir/Net/drivers/Ch390/Ch390Raw.hpp), whose application-facing halves
are deliberately identical so that application code compiles unchanged against any of them.

Which of them have run on hardware: see [Known limitations](#known-limitations) and each
driver's own page.

## Key types / API

A driver is a class template parameterised on at least a clock, a bus, its manually driven
GPIOs, and an application `Config`:

```cpp
template<typename Clock_, typename SPI, typename Cs, typename Rst, typename Config_>
struct W5500Raw;                       // Cs = chip select, Rst = reset

template<typename Clock_, typename Spi, typename Cs, typename Pwr, typename Irq,
         typename Config_>
struct Cyw43Raw;                       // Pwr = WL_REG_ON, Irq = host wake

template<typename Clock_, typename SPI, typename Cs, typename Rst, typename Config_,
         typename Device_, typename DriverTraits>
struct Tc6Raw;                         // Device_ = the chip policy, see below

template<typename Clock_, typename SPI, typename Cs, typename Config_, typename DriverTraits>
struct Ch390Raw;                       // no reset pin: the chip is reset through a register
```

`Tc6Raw` carries one parameter the others do not. The OPEN Alliance spec covers the SPI
framing and nothing about how to start a particular MAC-PHY, so the part-specific bring-up
sequence is a policy rather than driver code, and applications name the bound alias:

```cpp
using Eth = Kvasir::Tc6::Lan8650Raw<Clock, Spi, HW::Pin::eth_cs, HW::Pin::eth_rst, NetCfg>;
```

### Nested types every driver exports

```cpp
using Config = Config_;                            // the application's configuration type
using Clock  = Clock_;
using Stack  = Kvasir::Net::NetStack<Clock, Config>;
using Traits = Kvasir::Net::net_traits_of_t<Config>;

using UdpSocket   = Kvasir::Net::UdpSocket<Stack>;     // move-only owning handle
using TcpStream = Kvasir::Net::TcpStream<Stack>;   // move-only owning handle
static constexpr std::size_t tcpPoolSize = Stack::tcpPoolSize;

static constexpr bool hasDhcp    = Stack::hasDhcp;
static constexpr bool wantDhcpv6 = Stack::wantDhcpv6;
```

### Data members that are part of the contract

```cpp
Stack                             stack{};        // the protocol stack
Kvasir::Net::HostContext<Traits>& host{stack.host};   // address identity, exposed directly
Kvasir::Net::TxStagingRing<Traits> txStage{};   // outbound frame queue
```

### Application API

```cpp
void      poll();                                        // pump the bus + stack, non-blocking
bool      ready() const;                                 // link/association up and configured

UdpSocket openUdp(std::uint16_t port, PortClass which = bulk);   // empty when not ready (notReady) / no slot
bool      tcpListen(std::uint16_t port, PortClass which = bulk);
TcpStream accept(std::uint16_t port);                    // empty handle when nothing pending
TcpStream connectTcp(Kvasir::Net::IpAddr ip, std::uint16_t port,
                     PortClass which = bulk, std::chrono::milliseconds connectTimeout = 0ms);
bool      joinMulticast(Kvasir::Net::IpAddr group);     // Ipv4Address and Ipv6Address convert
bool      leaveMulticast(Kvasir::Net::IpAddr group);    // undoes one join (NetStack::leaveMulticast)
```

All four handle-returning calls return the *empty* handle rather than an error code; the
empty state is falsy and every operation on it is a harmless no-op. An empty `UdpSocket` says
why (`failure()`): `BindFailure::notReady` before the driver is ready, the stack's reason after.

These calls are written once, in `Kvasir::Net::LinkDriverBase<Driver, Stack>` (`LinkDriver.hpp`),
and every driver derives from it: five copies kept in step by hand did not stay in step -
`connectTcp`'s timeout was dropped in one wrapper, and the stack's connect bound could not be
reached from an application. The base calls back into the driver's `stack`, `host` and
`ready()`; it holds no state, and it makes the driver neither copyable nor movable.

What every driver must *do* the same way - refuse before ready and say why, reach ready, pass
`connectTcp`'s timeout and each call's `PortClass` through, deliver each frame once, report a
lost link to the stack once and come back, come back from a chip that stopped, count a full
staging ring and an injected loss each in its own counter, count the frames its staging ring
held when it dropped them (`stage_lost`), and count a receive ring that overflowed where the
chip reports it - is one contract (`test/net/LinkContract.hpp`) run against each driver on its
model: `test_link_contract_{fd,w5500,ch390,tc6,cyw43}`. Where a driver differs by design the rig
says so: the TC6 driver stays ready without a PLCA beacon (it still sends on the segment), and
the radio tells the stack of a lost association only when it joins another network (a rejoin of
the same one keeps addresses and connections); both keep what is staged for the medium's
return. The W5500, the CYW43439 and a descriptor have no receive-overflow report to count.

`stage_lost` is the one loss `sendTo` cannot see: the ring had taken the frame (`push()` true,
the stack counted it sent), and a chip restart - or a lost link, which restarts the wired chips
and ends a descriptor - dropped it with the ring (`TxStagingRing::clear()` returns how many).
TCP repairs it at its retransmission timer; a datagram is gone. Ownership is RAII:
destroying a `UdpSocket` unbinds the port, destroying a `TcpStream` releases the connection
slot (hard teardown — call `close()` and wait for `closed()` for a graceful FIN).

### The `Config` type

```cpp
struct NetCfg {
    using Traits = WifiNetTraits;                     // required; BaseNetTraits = the defaults, on purpose
    static constexpr MacAddress       mac = ...;      // fallback/primary hardware address
    static constexpr std::string_view hostname = ...; // DHCPv4 option 12
    static constexpr DhcpIpConfig     ipConfig{};     // or StaticIpConfig{ip, gw, mask}
    static constexpr bool             enableDhcpv6 = true;   // optional, defaults to false
};
```

## How it works

### How Traits reach the driver

`Config::Traits` is required: `NetStack` refuses a config that names none (a silent fallback
once served a board the library defaults while its config said otherwise).
`net_traits_of_t<Config>` (in [`NetTraits.hpp`](../../src/kvasir/Net/NetTraits.hpp)) resolves
it, and both the driver and `NetStack` derive their `Traits` alias that way. Every stack component — `Packet`, `PacketPool`, `HostContext`, ARP/NDP caches, TCP
rings, the UDP socket table, the TX staging ring — is templated on those traits, so one
`using Traits = …` in the application's config propagates all sizing and timing. There is no
dynamic allocation anywhere; changing a traits constant changes static buffer sizes.

The driver additionally reads `Config::mac`, `Config::hostname`, `Config::ipConfig` and
`Config::enableDhcpv6`; `NetStack` derives `hasDhcp` from whether `ipConfig` is a
`DhcpIpConfig`, which compiles the DHCPv4 client out entirely (replaced by `EmptyDhcpClient`)
when a static address is configured.

### Binding the packet sink

The stack emits frames through one type-erased callback stored in the shared `HostContext`.
Both drivers bind it in their constructor:

```cpp
explicit W5500Raw(Kvasir::Net::SecretKey key) : stack{key} {
    stack.host.packetSink =
        Kvasir::Net::PacketSink<Traits>::template bind<&W5500Raw::stagePacket>(*this);
}

bool stagePacket(Kvasir::Net::Packet<Traits>&& frame) { return txStage.push(std::move(frame)); }
```

`PacketSink<Traits>` is `FunctionRef<bool(Packet<Traits>&&)>` — a non-owning two-word
callable reference, no `std::function`, no `void*`. Because it captures `*this` and the
protocol layers hold pointers back into the driver, **the driver must be neither copyable nor
movable**; both delete all four operations. It is the only transmit path `HostContext` has:
a layer that builds a frame in a scratch buffer goes through `sendFrame`, which copies it
into a pool packet first.

Returning `false` from the sink is not an error, it is backpressure: TCP treats it as "not
sent" and retransmits, UDP drops the datagram.

### The TX staging ring

[`TxStagingRing<Traits>`](../../src/kvasir/Net/TxStagingRing.hpp) decouples the
synchronous protocol code (which builds a frame and needs an immediate accepted/rejected
answer) from the asynchronous bus engine (which drains frames at hardware pace). It holds
`Traits::txStagingFrames` owning pool packets:

```cpp
bool     push(Frame&& frame);   // false = full, frame dropped
Frame*   front();               // next frame to transmit, or nullptr
void     pop();                 // release the transmitted frame back to the pool
void     clear();               // link reset / chip restart
```

Queueing is a pointer move — a frame built by the application is never copied on its way to
the wire. The drain step differs by bus:

* **W5500Raw** takes `txStage.front()`, copies it into the chip's socket-0 TX ring over SPI
  (splitting across the 16 KB ring wrap), `pop()`s it, waits until the frame before it is out
  (`Sn_TX_RD`) and issues `SEND`.
* **Cyw43Raw** loops `while(auto* slot = txStage.front())` calling
  `ll.sendEthernet(dataItf_, *slot)`, which prepends the gSPI command word, SDPCM header, pad
  and BDC header *inside the packet's own headroom* and bus-writes straight out of it;
  `pop()` follows a successful write, a failure (no bus credit) breaks the loop and the very
  same buffer is retried next `poll()`.

### The receive path

Frames enter the stack through one of two overloads:

```cpp
void Stack::onFrame(Kvasir::Net::Packet<Traits>&& packet, time_point now);  // zero-copy
void Stack::onFrame(std::span<std::byte> frame,          time_point now);  // copying fallback
```

Both drivers allocate a pool packet first and let the bus read land inside it, falling back to
a scratch buffer only when the pool is dry. With the packet overload a UDP datagram keeps
living in that same slot all the way to the application; the stack merely narrows the window
(`remove_prefix` / `shrink`) past the Ethernet, IP and UDP headers. Anything else is parsed in
place and the slot returns to the pool when `onFrame` returns.

The CYW43 driver allocates with an explicit `RxBusOffset = 32` headroom so the SDPCM/BDC
headers sit in front of the Ethernet frame and a received datagram can be echoed straight back
out; the W5500 driver allocates with the default headroom because the chip strips its own
framing.

`onFrameImpl` applies the software MAC filter (group MACs plus our own unicast) — both chips
run with the hardware filter off so that IPv6 NDP on `33:33:…` and application multicast reach
software.

### Timer servicing

```cpp
stack.serviceFast(now);   // every poll tick: TCP retransmission, window management
stack.serviceSlow(now);   // every few ms: ARP, NDP, SLAAC, RA, DHCPv4, DHCPv6
```

Both drivers rate-limit `serviceSlow` to a 4 ms period; running it every iteration cost
roughly 0.6 ms per loop and dominated the frame rate.

Right after `serviceSlow` every driver asks `stack.silentLinkRestart()` - the stack's verdict
that frames went out and nothing came in, the neighbour heard from last asked and silent
([NetStack](NetStack.md#the-silent-link)) - and restarts its chip through the path its own
watchdogs take: W5500Raw a reset pulse and bring-up, Tc6Raw `restart()`, Ch390Raw bring-up
from the software reset, Cyw43Raw `restart()` (power cycle, download, rejoin). The radio
switches the watch off in its access-point role (`stack.watchSilence(false)`): no station
talking is that role's normal state. Host tests: `test_w5500_raw`, `test_ch390_raw` and
`test_cyw43_association` on their chip models; Tc6Raw's call is compiled, not run.

### Driver-specific extras

| | W5500Raw | Cyw43Raw | Tc6Raw (LAN8650) | Ch390Raw |
|---|---|---|---|---|
| Bring-up | reset pulse, version check, wait for PHY link, MACRAW open | power strap, firmware/NVRAM/CLM download, WLC config, join or AP start | reset pulse, wait for RESETC, then ~60 vendor register transactions incl. an OTP trim read | power-on wait, software reset, identity check, PHY power-up, configuration, wait for the link |
| `ready()` becomes true | MACRAW socket open (before an address exists) | after association (`run`) or AP start (`apRun`) | CONFIG0 reads back with SYNC set (before an address exists, and independent of `linkUp()`) | configured and the link is up (before an address exists) |
| Extra API | — | `connect(ssid, pass)`, `startAp(...)`, `disconnect()`, `led(bool)` | `linkUp()`, `chipRevision()` | — |
| MAC source | `Config::mac` written to `SHAR` | chip OTP via `cur_etheraddr`, `Config::mac` only as fallback | `Config::mac` written to Specific Address 2 | `Config::mac` written over the chip's factory address |
| Bus engine | async SPI command queue drained under a 1 ms budget | blocking but bounded ioctls, sequenced by a state machine | async SPI command queue; up to `chunksPerExchange` full-duplex 68-byte chunks per CS assertion | async SPI command queue; one CS frame per register or memory access |
| Multicast | software groups only (chip filter off) | software groups only (chip in `allmulti`) | software groups only (MAC in `CopyAllFrames`) | software groups only (chip passes all multicast; unicast filtered by the chip) |
| Zero-copy RX | bus DMA lands in the pool packet | bus read lands in the pool packet | payload copied per 64-byte chunk; zero-copy above that | bus read lands in the pool packet |
| Verified on hardware | yes | yes | yes, on a LAN8651 (see below) | see [Ch390Raw](Ch390Raw.md) |

## How to use it

One application can select either driver behind one alias:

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

using Eth = Cyw43Raw<Clock, WifiSpi, HW::Pin::wl_cs, HW::Pin::wl_on, HW::Pin::wl_data, NetCfg>;
// or:  using Eth = W5500Raw<Clock, Spi, HW::Pin::eth_cs, HW::Pin::eth_rst, NetCfg>;
```

and from `src/main.cpp`:

```cpp
[[clang::no_destroy]] static Eth eth{HW::harvestEntropy()};   // large, non-movable, never destroyed; the key

Kvasir::Net::TcpConnectionPool<Eth, Eth::tcpPoolSize> clients{};

auto                             echoPort = clients.open(eth, 8080);   // listens for you
Kvasir::Net::UdpPort<Eth> udpEcho{eth, 9000};                   // binds when it can

while(true) {
    eth.poll();                               // non-blocking; call every iteration
    if(eth.ready()) {
        if(!haveIp && eth.host.hasIp()) {
            UC_LOG_D("DHCP lease: {}", eth.host.ip);
            eth.joinMulticast(Kvasir::Net::Ipv4Address{"239.6.7.8"});
        }

        echoPort.accept();
        echoPort.service([](Eth::TcpStream& c) { /* … */ });

        if(udpEcho.open()) {
            while(auto d = udpEcho->receive()) {    // zero-copy echo
                udpEcho->sendTo(d->from, std::move(d->pkt), Clock::now());
            }
        }
    }
}
```

## Invariants & gotchas

* The driver object must live at a fixed address for its whole lifetime. It is non-copyable
  and non-movable by declaration; `main.cpp` additionally gives it static storage with
  `[[clang::no_destroy]]` so no `atexit` registration is emitted.
* `poll()` must be called frequently. Both drivers time-budget their bus work (W5500: 1 ms
  per command-queue drain, 2 ms per chip-service batch; CYW43: 2 ms per RX drain) but they do
  no work at all between calls.
* `ready()` does *not* mean "has an address". Check `host.hasIp()` / `host.hasV6()` /
  `host.v6HasGlobal` separately; DHCP and SLAAC run inside `serviceSlow` after the link is
  up.
* Handles are move-only and must outlive their use; assigning over a live handle releases the
  old slot first. Never store a raw `UdpSocket*`/`TcpConn*` obtained from the `NetStack`
  layer in application code — those pointer APIs exist for stack components (the DHCP client
  and server) only.
* A driver exposes `stack` publicly because stack-level components need it:
  `Kvasir::Net::DhcpServer<Eth::Stack> dhcpd{eth.stack}` and
  `eth.stack.advertiser.start({...})` in AP mode.
* `Traits::packetHeadroom` must cover the worst case of *stack* headers plus *link* headers.
  For the CYW43 that is Ethernet + IPv6 + TCP (74) plus `Ll::txHeadroom` (22); the default 96
  fits exactly, so shrinking it breaks zero-copy transmit silently (`sendEthernet` returns
  false and the frame is retried forever).

## Known limitations

* The application-facing members are stated as a concept, `LinkDriver` (`LinkDriver.hpp`:
  the nested types, `tcpPoolSize`, `stack`, `host`, `poll`, `ready`, `openUdp`, `tcpListen`,
  `accept`, `connectTcp`, `joinMulticast`, `leaveMulticast`, constructible from a
  `SecretKey`, neither copyable nor movable), and each of the five drivers is checked
  against it where the tests instantiate it. What a driver does underneath - handing
  frames to `onFrame`, binding the packet sink, servicing the stack, the silent-link restart -
  is still a matter of this page and not of the compiler.
* Exactly one link per stack. `NetStack` has one `HostContext`, one MAC and one packet sink,
  so a driver cannot bridge two interfaces (the CYW43 AP mode works around this by switching
  a single `dataItf_` rather than running two).
* The link layer is hardcoded to Ethernet; `onFrameImpl` parses an Ethernet header
  unconditionally.
* Single-threaded by construction: pool, rings and sockets are not interrupt-safe, so
  everything must run from the same poll loop.
* **The TC6 driver runs on a LAN8651.** Bring-up reaches `tc6: ready (revision 2,
  ...)`, so the PHYID check, the DEVID revision read, the
  undocumented OTP trim computation and the vendor register sequence are confirmed on a
  real part — the half of this driver no host test can reach, because the host test feeds
  it canned answers. The data path has run against a peer on the segment, and PLCA with the
  device as a follower (enabled at runtime with `configureLink`). Not exercised: the PLCA
  coordinator role, burst mode and coordinator-loss recovery; of `Tc6::Timing`,
  `idlePoll` is still a derivation rather than a measurement. See [Tc6](Tc6.md).

## See also

* [W5500Raw](W5500Raw.md) — the wired reference implementation.
* [Cyw43](Cyw43.md) — the WLAN implementation and its bring-up state machine.
* [Tc6](Tc6.md) — the OPEN Alliance 10BASE-T1S implementation and the LAN8650 policy.
* [Ch390Raw](Ch390Raw.md) — the CH390 implementation: polled, no reset or interrupt pin.
* [Cyw43PioSpi](Cyw43PioSpi.md) — the transport the CYW43 driver is instantiated with.
* [TcpConnectionPool](TcpConnectionPool.md) — connection pooling on top of `accept()`.
* [DhcpClient](DhcpClient.md), [Dhcpv6Client](Dhcpv6Client.md),
  [DhcpServer](DhcpServer.md), [Dhcpv6Server](Dhcpv6Server.md) — stack components that use
  the driver's `openUdp` and `host`.
* [NetStack](NetStack.md), [NetTraits](NetTraits.md), [Host](Host.md),
  [Packet](Packet.md), [TxStagingRing](TxStagingRing.md), [Handles](Handles.md) — the pieces
  of the contract in detail.

# Udp.hpp

## Purpose

`Udp.hpp` provides the datagram transport: `UdpSocket`, a bound endpoint with a
datagram-boundary receive queue, and `UdpDemux`, a type-erased port dispatch
table. The design goal is zero copy in both directions — a received datagram
*is* the pool packet the driver read the frame into, narrowed down to the UDP
payload, and a transmitted datagram is written once by the application into a
packet whose headroom the UDP, IP and Ethernet headers are later prepended
into. `UdpDemux` deliberately stores no sockets of its own so that sockets with
different queue depths can share one table, and so that socket storage can live
wherever the owner wants it.

## Key types / API

```cpp
struct UdpEndpoint { IpAddr ip{}; std::uint16_t port{}; };
struct UdpHeader   { static constexpr std::size_t Size = 8; };

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits,
         std::size_t MaxDatagrams = Traits::udpRxDatagrams>
struct UdpSocketSlot {
    struct Queued { UdpEndpoint from; IpAddr to; Packet<Traits> pkt; RxTimestamp arrival; };
    struct [[nodiscard]] Datagram {           // the ONE type both receives hand out
        UdpEndpoint          from{};
        IpAddr               to{};
        std::span<std::byte> data{};          // owning: views pkt; copying: views the caller's buffer
        Packet<Traits>       pkt{};           // engaged on the owning path only
        RxTimestamp          arrival{};        // HostTime<std::chrono::nanoseconds>
        bool                 truncated{false};   // copying path: the tail did not fit
        bool toUnicast() const;
    };

    HostContext<Traits>* host{};    // wired by UdpDemux::add
    L3<Clock, Traits>*   l3{};      // wired by UdpDemux::add
    std::uint16_t        localPort{};
    bool                 used{false};

    bool bound() const;
    void reset();                                   // drop all queued datagrams

    std::optional<Datagram> receive();              // zero-copy pop
    Packet<Traits>          acquire(std::size_t size);
    SendResult sendTo(UdpEndpoint to, Packet<Traits>&& pkt, time_point now);
    SendResult sendTo(UdpEndpoint to, std::span<std::byte const> data, time_point now);
    SendResult reply(Datagram const& request, Packet<Traits>&& pkt, time_point now);
    SendResult reply(Datagram const& request, std::span<std::byte const> data, time_point now);
    SendResult sendFrom(IpAddr local, UdpEndpoint to, Packet<Traits>&& pkt, time_point now);
    std::optional<Datagram> receive(std::span<std::byte> buffer); // copying pop
    template<std::size_t BufN, typename F>

    void onRx(IpAddr src, std::span<std::byte const> udp, Packet<Traits>* owner);
};

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits,
         std::size_t MaxSockets = Traits::udpSockets>
struct UdpDemux {
    HostContext<Traits>* host{};
    L3<Clock, Traits>*   l3{};
    UdpDemux(HostContext<Traits>* h, L3<Clock, Traits>* l);

    template<std::size_t DgN> bool add(UdpSocketSlot<Clock, Traits, DgN>& s, std::uint16_t port);
    template<std::size_t DgN> void remove(UdpSocketSlot<Clock, Traits, DgN>& s);

    void onRx(L4In const& pkt, time_point now, Packet<Traits>* owner = nullptr);
};

// Broadcast helper for endpoints that have no address yet (DHCP).
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
bool udpSendBroadcast(Ipv4Layer<Clock, Traits>& ip, Ipv4Address src, Ipv4Address dst,
                        std::uint16_t sport, std::uint16_t dport,
                        std::span<std::byte const> data,
                        MacAddress dstMac = broadcastMac);
```

Applications normally hold a `UdpSocket<Stack>` from `Handles.hpp` rather than a
raw `UdpSocket*`; it forwards `receive`, `receive`, `acquire` and both
`sendTo` overloads and releases the socket on destruction.

## Data flow

### Receive

1. `NetStack::onFrameImpl` produces an `L4In` with `proto == 17` and calls
   `udp.onRx(*pkt, now, owner)`, where `owner` is the pool packet holding the
   frame (or `nullptr` for the copying driver path).
2. `UdpDemux::onRx` reads the destination port from the UDP header and scans
   its dispatch table. On a hit it invokes the stored `FunctionRef`, which
   calls `UdpSocket::onRx(src, payload, owner)`. On a miss it calls
   `l3->sendPortUnreachable(pkt, now)`.
3. `UdpSocket::onRx` validates the UDP length field against the actual span,
   drops the datagram if the queue already holds `MaxDatagrams`, and then
   decides how to store it:
   - **Zero copy** when the payload span lies entirely inside `owner->data()`:
     the socket takes ownership of the frame packet with `std::move(*owner)`,
     calls `remove_prefix(front + 8)` and `shrink(datalen)`, and the packet's
     window is now exactly the payload.
   - **Copy** otherwise — the datagram came out of the IP reassembly buffer, or
     the driver passed no packet. A fresh packet of `datalen` bytes is
     allocated from the pool and filled; if the pool is dry the datagram is
     dropped.
4. The `Datagram` lands in the socket's ring queue. `receive()` moves it out to
   the application, which owns the packet until the `Datagram` is destroyed.

The checksum is verified before the port lookup: a mismatch is dropped and
counted in `frames_dropped_checksum`. A zero checksum field is accepted over
IPv4, where it means the sender computed none (RFC 768), and refused over IPv6,
where the checksum is mandatory (RFC 8200 section 8.1).

### Transmit

1. `acquire(size)` returns a pool packet of `size` payload bytes with
   `Traits::packetHeadroom` (96 by default) reserved in front — enough for UDP
   (8) + IPv6 (40) + Ethernet (14) plus link-layer framing such as SDPCM.
2. The application writes the payload into `pkt.data()`.
3. `sendTo(to, std::move(pkt), now)` calls `pkt.prepend(8)` and writes the
   source port, destination port, length and checksum in place. The checksum
   uses `host->sourceFor(to.ip)` as the source address, and a computed zero is
   stored as `0xffff` because zero means "no checksum" on the wire.
4. `l3->send(to.ip, IpProto::Udp, std::move(pkt), now)` prepends the IP and
   Ethernet headers into the remaining headroom and hands the frame to the
   ARP/NDP resolver and then the driver sink.
5. The packet is consumed unconditionally — even on failure it is destroyed and
   its slot returns to the pool.

The copying `sendTo(span)` overload is `acquire` + `std::ranges::copy` +
the zero-copy overload; it returns `false` when the pool is exhausted.

```mermaid
sequenceDiagram
    participant App
    participant Sock as UdpSocket
    participant L3
    participant Drv as driver sink
    App->>Sock: acquire(n)
    Sock-->>App: Packet (n bytes + headroom)
    App->>Sock: sendTo(to, move(pkt), now)
    Sock->>Sock: prepend(8), write header + checksum
    Sock->>L3: send(to.ip, 17, move(pkt), now)
    L3->>Drv: IP + Ethernet prepended, resolved MAC
```

## How to use it

Echo without ever copying the payload — the datagram is sent back in the very packet it
arrived in, because the headers that were stripped on receive are exactly the headroom the
reply needs:

```cpp
Eth::UdpSocket udpEcho = eth.openUdp(9000);
...
if(udpEcho) {
    while(udpEcho.roomToSend()) {
        auto d = udpEcho.receive();
        if(!d) { break; }
        udpEcho.reply(*d, std::move(d->pkt));
    }
}
```

`roomToSend()` before `receive()`: a datagram taken out whose answer finds the staging ring full is
lost, one left in the queue is answered in the next pass. A service does not write this loop:
[`UdpPort::answer`](UdpPort.md) is it, with an end to the wait.

**An answer is sent with `reply`, not with `sendTo(d->from)`.** `reply` sends to the
request's sender *from the address the request was sent to* (`Datagram::to`) - RFC 1122
section 4.1.3.5: "A request/response application that uses UDP should use a source address
for the response that is the same as the specific destination address of the request."
`sendTo` lets source selection choose, which is right for a datagram nobody asked for and
wrong for an answer whenever the peer reached us at an address selection would not pick
for it: a link-local peer that asks at our assigned address is, by selection, answered from
our link-local one. Its connected socket takes no datagram from there and its host answers
with a port unreachable (against the Linux kernel: none of twenty echoes arrived). A
request sent to a group or to the broadcast address has no address of ours in it and is
answered from the selected one; over IPv4 the host has one address
(`HostContext::sourceFrom`). `sendFrom` is the same choice by hand.

Transmit-only, with correct backpressure handling:

```cpp
for(int i = 0; i < 64; ++i) {          // cap per loop so we don't starve the rest
    auto pkt = udpSrc.allocate(kUdpDatagram);
    if(!pkt) { break; }                 // pool drained - resume next poll
    Kvasir::Net::storeBigEndian<std::uint32_t>(pkt.data().data(), udpSrcSeq);
    if(!ok(udpSrc.sendTo(udpSrcPeer, std::move(pkt), udpNow))) {
        break;                          // its part of the staging ring is used - resume next poll
    }
    ++udpSrcSeq;
}
```

**A source gets a part of the staging ring.** What a bulk port sends of its own accord is refused
while `PacketPool::sourceFrames` frames wait for the link, whoever sent them: as many as leave the
pool a full queue of arriving datagrams, the two frame slots of `receiveReserve` and the six TCP
keeps clear of when it parks a segment, and at least a third of the ring - ten of twenty-four with
the pool of a W5500 or CH390 device. A source that sends until it is refused keeps that many
waiting, all the time, so its rate is the link's; with all of the ring it held most of the pool, and
what arrived beside it was dropped at the reserve. The bound is on frames that wait, which leave by
themselves, not on free slots, which a queue nobody reads or a connection may hold for good.

* `reply()` is not held to it, nor is a `PortClass::service` port.
* The datagram the application took last may be answered with `sendTo` as well, once: for a server
  written with `receive()` and `sendTo()`, whose answers would stop beside a source that keeps the
  ring at the bound. Once means one `sendTo` since the last `receive()`, not one a datagram: who takes
  two datagrams and then answers both has one that goes past the bound. So take one, answer it, take
  the next, or use `reply()`. A second `sendTo` for the same datagram, or one from another port (a
  relay), is the application's own.
* What an application sees of it is a `sendTo` that returns `refused` while the link is busy, counted
  in `udp_send_refused`: it keeps what it wanted to send and tries again in its next pass, as a burst
  of its own longer than the source's part does. An answer goes out with `reply()`, as often as the
  application likes, and a port that sends a datagram now and then and cannot wait is a
  `PortClass::service` one.

Copying receive, used where a parser wants a flat buffer (the DHCPv6 client):

```cpp
sock = drv.openUdp(ClientPort);
...
while(auto pkt = sock.receive(std::span{rb})) { /* parse pkt->data */ }
```

And the pre-address broadcast path used by the DHCPv4 client and server:

```cpp
udpSendBroadcast<Clock>(drv.ipv4, from, broadcast, clientPort, serverPort, payload);
```

## Invariants & gotchas

- **A queued datagram holds a pool slot, but never the last two.** The queues
  are sized for bursts, not by the pool: `Profile::Sensor` has six sockets of
  sixteen against seventeen frame slots, so two sockets the application does
  not read used to hold every packet - and with no packet nothing is answered:
  no ARP reply, no TCP acknowledgement, no DHCP renewal, the lease runs out.
  `UdpDemux::roomInPool` now leaves the pool `PacketPool::receiveReserve` (2)
  frame slots - one to read the next frame into, one to build its answer in. A
  datagram that would take them first makes room (`makeRoom`): the socket that
  holds the most datagrams, if it holds more than the one this datagram is for,
  gives up its oldest (`udp_evicted`, which also counts what the sockets held when
  the link was lost); otherwise this datagram is dropped
  (`udp_dropped_pool_reserve`). So a socket that is read still gets its
  datagrams, the ones nobody reads share what is left, and a full queue drops
  its datagram itself (`udp_dropped_no_room`) without taking anyone else's. A
  datagram kept in its frame's packet is judged as taken already, a copy by
  where it would go - one that fits a tiny slot leaves the frame slots alone.
  Either counter moving means a socket is not read, or not often enough;
  `test_udp_pool` prints what every profile's queues could hold against its
  pool.
- **`Datagram` and `Packet` are move-only and `[[nodiscard]]`.** Dropping a
  `Datagram` on the floor returns its slot to the pool; forgetting to move it
  into `sendTo` and then letting it die is a silent packet loss, not a leak.
- **`sendTo` says why, not just whether.** It returns `SendResult`:
  `queued`, `not_open` (unbound socket / empty handle), `no_packet` (the pool
  had nothing for the copy), or `refused` - deliberately one value for
  everything the IP layer refuses (no route, no address yet, staging ring
  full, no place to wait for the neighbour, too large), because splitting
  those is an L3 change. A datagram parked behind ARP/NDP is `queued`: it
  leaves with the answer (`Dispatch::parked`), as Linux's udp_sendmsg returns
  the length for one neigh_resolve_output queued. `ok(result)` is the yes/no;
  `describe(result)` the log line.
- **What does not leave is counted.** The services that ask and answer - the resolver, the
  address clients and servers - do not look at what a send returns, so the socket counts:
  `udp_send_refused` for a datagram the IP layer did not take (no route, no address of ours
  to send from - `ip_no_source` -, no room in the driver - for a bulk port when only the
  frames of `txStagingReserve` are left -, no place to wait for the neighbour; one that waits
  is sent), `packet_pool_exhausted`
  for a copying send or a received datagram with no packet to go into (the
  application holding them all, not a queue), and
  `udp_rx_truncated` for a datagram longer than the buffer a reader gave (`truncated`
  says the same to a reader that looks).
- **`sendTo` always consumes the packet**, success or failure. Do not touch the
  packet afterwards, and do not retry with the same one.
- **The zero-copy receive test is an address-range check** against
  `owner->data()`. A reassembled fragmented datagram lives in
  `Ipv4Layer::reasm` / `Ipv6Layer::reasm` and therefore takes the copying path;
  removing that check would hand the application a packet whose contents are
  overwritten by the next fragmented datagram.
- **`UdpSocket` instances are externally owned.** `NetStack` keeps them in
  `udpPool` and `UdpDemux` only stores a pointer to it (its identity, and its
  queue when the pool needs room) plus a `FunctionRef`. The socket must outlive its registration, and `remove` must be
  called (via `udpRelease`/`~UdpSocket`) before the storage dies.
- **`host` and `l3` are null until `UdpDemux::add` runs.** `acquire` and
  `sendTo` on an unregistered socket return an empty packet / `false` rather
  than dereferencing null, but nothing else on the socket is meaningful.
- **`add` rejects a port that is already bound** and returns `false` when the
  table is full (`Traits::udpSockets` entries). `NetStack::udpBind` returns
  `nullptr` in both cases, which becomes a falsy `UdpSocket`.
- **A datagram that hits no listener triggers an ICMP Port Unreachable**, which
  is skipped for broadcast/multicast destinations and for a frame to a group or
  the broadcast MAC by `L3`, and rate-limited by its `errorBudget` (see
  LinkAndL3.md).
- **The copying `drain<N>` truncates** anything larger than its N-byte buffer; the
  handler sees `Datagram::truncated` and rejects it.
- **`udpSendBroadcast` writes the datagram into the frame in place** through
  `Ipv4Layer::sendWithMac` (a pool packet, no stack buffer; at most
  `Traits::ipMtu` bytes), so it bypasses ARP and the socket layer completely.
  It is IPv4-only.

## Known limitations

- No support for receiving a datagram larger than one pool slot other than via
  IP reassembly, which caps at `Traits::ipReassemblyBytes` and copies.
- No connected sockets, no per-socket source-address selection, no
  `SO_REUSEADDR` equivalent: one socket per port, first match wins.
- A full receive queue drops the newest datagram rather than the oldest; only
  the pool's reserve takes a queued one (see above).
- No ancillary information is surfaced — the application sees the sender
  endpoint only, not the destination address the datagram was sent to, so a
  socket cannot tell a unicast datagram from a multicast one.
- Outbound datagrams larger than the IP MTU rely on IP fragmentation in
  `Ipv4Layer`/`Ipv6Layer`, which forces the copying path.

## See also

- [NetStack](NetStack.md) — `udpBind` / `openUdp` and the receive dispatch
- [LinkAndL3](LinkAndL3.md) — `L3::send` and `sendPortUnreachable`
- [Ipv4](Ipv4.md), [Ipv6](Ipv6.md) — header prepending and fragmentation
- [Tcp](Tcp.md) — the stream transport alongside this one

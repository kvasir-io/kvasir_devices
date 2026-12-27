# DHCPv4 server

## Purpose

`Kvasir::Net::DhcpServer<Driver, MaxLeases>` is a minimal RFC 2131 server for small
self-hosted networks — a CYW43 in access-point mode serving a handful of stations, or a W5500
board acting as the network master. It hands out one address per client from a pool of
consecutive addresses, keys leases by hardware address, and answers from the host's own
configuration: `host.ip` as router and DNS (overridable), `host.subnet` as mask. Nothing is
persisted; after a reboot clients re-request and get their old address back while the pool has
room.

## Key types / API

From [`DhcpServer.hpp`](../../src/kvasir/Net/DhcpServer.hpp):

```cpp
template<typename Driver, std::size_t MaxLeases = 8>
struct DhcpServer {
    using Clock  = typename Driver::Clock;
    using Traits = typename Driver::Traits;
    using Socket = typename Driver::UdpSocket;

    static constexpr std::uint16_t ServerPort = 67;
    static constexpr std::uint16_t ClientPort = 68;

    struct Config {
        Ipv4Address          poolBase{};            // first leasable address
        std::uint8_t         poolSize{MaxLeases};   // consecutive addresses
        std::chrono::seconds leaseTime{12 * 60 * 60};
        Ipv4Address          dns{};                 // 0.0.0.0 → serve host.ip
    };

    explicit DhcpServer(Driver& d);

    void start(Config c);          // clamps poolSize to MaxLeases, sets running
    void stop();                   // stops answering and releases the socket
    void service(time_point now);  // bind on first call, then drain the socket

    Config cfg{};
    bool   running{false};

    LeasePool<MacAddress, MaxLeases, time_point> leases{};   // lease i owns poolBase + i
};
```

`Driver` here is the *stack*, not the link driver: `main.cpp` instantiates
`DhcpServer<Eth::Stack>` and passes `eth.stack`, because the server needs `openUdp`, `host`
and the `ipv4` layer.

## How it works

`service(now)` binds UDP port 67 on first use (retrying while the driver is not ready) and
then drains every queued datagram through `onMessage`.

### Parsing

`parse` validates the BOOTP fixed fields directly by offset — opcode must be `Request`,
`hlen` must be 6, and the magic cookie at offset 236 must match — then reads xid, flags,
`ciaddr` and `chaddr`. A group address (multicast or broadcast) as `chaddr` is no station and the
message is discarded: the reply would go to the whole group. The option block is walked with the shared TLV cursor
(`Dhcpv4Options`, [`Tlv.hpp`](../../src/kvasir/Net/Tlv.hpp)), picking up Message Type
(53), Requested IP Address (50) and Server Identifier (54). A message without option 53 is
discarded.

### Lease pool

Lease `i` owns `poolBase + i`, spelled once as `leaseAddress(index)` on top of Address.hpp's
`toUint32`/`fromUint32`. `allocate` hands the pool the client's MAC and the `leasable`
predicate below and gets back that client's existing lease or the first free slot; `commit`
stamps it with `now + leaseTime`.

The bookkeeping this and the DHCPv6 server share — fixed slots keyed by client identity,
expiry deadlines, find-by-key-else-first-free allocation with the owner's `leasable(index)`
screening applied on both paths, and the release/decline distinction (a DECLINE poisons the
slot for a while) — is extracted as `Kvasir::Net::LeasePool<Key, MaxLeases, TimePoint>` in
[`LeasePool.hpp`](../../src/kvasir/Net/LeasePool.hpp). Who holds a slot is
`holder(index)`, an optional key: a declined or released slot is held by nobody, rather than
by a key value set aside for it - every MAC, 00:00:00:00:00:00 included, is one a client can
send. Whether a slot is held is one bit per slot beside the table, so a lease stays the key and
its deadline: the 16 bytes per lease and family that `footprint()` charges, the v6 server's
64-bit key included.

### Message handling

| Received | Action |
|---|---|
| `Discover` | `allocate` for the client MAC → OFFER of `poolBase + i`, held for it (below); "pool exhausted" if none |
| `Request` | Ignored when a Server Identifier names someone else. Otherwise the wanted address is `requested` (or `ciaddr`); if it is inside the pool and either free or already this client's, `commit` and ACK, else NAK |
| `Release` | Frees the lease immediately when the MAC is its `holder` |
| `Decline` | From its `holder` only: poisons the address for 300 s — someone else is squatting on it — held by nobody |
| `Inform` | ACK with the configuration options but `yiaddr = 0.0.0.0` |

An offered address is held for its client for `offerHold` (60 s: RFC 2131 §3.1 step 2 and the REQUEST copies of
step 5), unless the client already holds it: clients that DISCOVER together are offered one address each, and a
client's lost REQUEST meets its own address when the copy comes (`test_sim_addresses --drop-each`).

### Reply construction and delivery

`reply` builds a 300-byte BOOTP reply: opcode `Reply`, Ethernet/6, the request's xid and
flags, `yiaddr`, the client's `chaddr` and the magic cookie. Options are appended with
`Dhcpv4OptionWriter`: Message Type, Server Identifier (`host.ip`), and — unless this is a NAK —
lease time, subnet mask (`host.subnet`), router (option 3, `host.ip`) and DNS (`cfg.dns`, or
`host.ip` when it is 0.0.0.0).

Delivery has three cases:

```cpp
bool const wantsBroadcast = (req.flags[0] & 0x80) != 0;
if(!req.ciaddr.isUnspecified() && d.from.ip.isV4() && d.from.ip.v4() == req.ciaddr) {
    sock.sendTo(d.from, payload, now);                     // renewal: answer unicast
} else {
    bool const bcast = wantsBroadcast || type == NAck || yiaddr.isUnspecified();
    udpSendBroadcast<Clock>(drv.ipv4, drv.host.ip,
                              bcast ? Ipv4Address{"255.255.255.255"} : yiaddr,
                              ServerPort, ClientPort, payload,
                              bcast ? broadcastMac : req.mac);   // req.mac = req.chaddr
}
```

1. **Renewal** — the request arrived unicast from a client that already owns `ciaddr`: reply
   through the socket, i.e. normal unicast routing.
2. **Broadcast** — the client set the BOOTP broadcast flag, or the reply is a NAK, or there is
   no address to give (an INFORM that did not come from its `ciaddr`): IP destination
   255.255.255.255 to `broadcastMac`.
3. **L2 unicast to `chaddr`** — the default for OFFER and ACK to an unconfigured client. The
   IP destination is the address being offered, but the *Ethernet* destination is the client's
   hardware address taken straight from `chaddr`, bypassing ARP (the client cannot answer an
   ARP request for an address it does not own yet).

Case 3 is what RFC 2131 §4.1 prescribes when the broadcast flag is clear, and it is not merely
pedantry here: during bring-up of the CYW43 access point, **broadcast OFFERs never reached the
WiFi client at all**. A WLAN AP does not simply flood a broadcast frame the way a switch does
— it queues group-addressed traffic for the DTIM beacon and the joining station, which is not
yet fully associated from the network's point of view, missed them. Addressing the reply to
the station's own MAC turns it into ordinary unicast traffic that the AP delivers immediately,
and the DORA exchange completes. `udpSendBroadcast` grew its `dstMac` parameter for exactly
this.

## How to use it

An access point that serves its stations. The servers are plain stack components — they work
on the W5500 in exactly the same way:

```cpp
Kvasir::Net::DhcpServer<Eth::Stack>   dhcpd{eth.stack};
Kvasir::Net::Dhcpv6Server<Eth::Stack> dhcpd6{eth.stack};

(void)eth.startAp({.ssid       = "example-ap",
                   .passphrase = "example-ap-pass",
                   .ip         = "192.0.2.1"_ip,
                   .subnet     = "255.255.255.0"_subnet_mask,
                   .v6         = Kvasir::Net::Ipv6Address{"2001:db8:1::1"}});

while(true) {
    eth.poll();
    if(eth.ready()) {
        if(!dhcpd.running) {
            dhcpd.start({.poolBase = "192.0.2.100"_ip, .poolSize = 8});
            dhcpd6.start({.poolBase = Kvasir::Net::Ipv6Address{"2001:db8:1::100"},
                          .poolSize = 8});
            eth.joinMulticast(Kvasir::Net::Ipv6Address{"ff02::1:2"});
            eth.stack.advertiser.start({
              .prefix  = Kvasir::Net::Ipv6Address{"2001:db8:1::"},
              .managed = true,
              .other   = true,
            });
        }
        dhcpd.service(Clock::now());
        dhcpd6.service(Clock::now());
    }
}
```

`startAp` sets the static host configuration and disables the DHCP *clients*
(`stack.dhcpClient.enabled = false`), which is what makes the server's use of `host.ip` and
`host.subnet` well-defined.

## Invariants & gotchas

* A DISCOVER when no address is left gets no answer, and is counted
  (`dhcp_server_pool_exhausted`): to the client a full pool and a dead server are the same
  silence.

* `host.ip` and `host.subnet` must be configured before the first reply goes out: the server
  advertises them as router, server identifier and mask. Serving from an address the host
  obtained by DHCP itself makes no sense — disable the client.
* `poolBase + poolSize` must stay inside the subnet described by `host.subnet`; nothing checks
  this.
* `poolSize` is a `std::uint8_t` and is clamped to `MaxLeases` by `start`, so the pool can
  never exceed the statically sized `leases` array.
* Leases live in RAM only. A reboot forgets everything; a client that renews an address the
  server no longer knows about is ACKed anyway as long as the slot is free, which preserves
  addresses across restarts but also means a stale client can reclaim an address that has
  since been handed to someone else if the first lease expired.
* `stop()` clears `running` and releases the socket back to the service pool.
* The server does not check that a REQUEST's address matches the OFFER it made — any in-pool,
  free address is accepted.
* Little-endian host assumed, as everywhere in the DHCP code (`magicCookie` is stored as a
  pre-swapped constant and compared by `memcmp`-style copy).

## Known limitations

* IPv4 only, single subnet, single pool. `giaddr` is ignored entirely, so relayed requests
  from another segment are answered as if they were local.
* No address-conflict detection: the server never probes an address (ICMP echo / ARP) before
  offering it.
* No option 82 (relay agent information), no static/reserved bindings, no per-client options,
  no DNS/NTP/domain-name configuration beyond the single `dns` address.
* The reply buffer is a fixed 300 bytes. A reply whose options do not fit is not sent at all
  (`options.finish()`), so a larger option set means a larger buffer, not a longer reply.
* An INFORM is answered to `ciaddr` only when it also arrived from that address (RFC 2131
  section 4.3.5 names `ciaddr` alone); one sent from 0.0.0.0 is answered by broadcast.
* No lease-time negotiation: option 51 from the client is ignored and `cfg.leaseTime` is
  always used.

## See also

* [Dhcpv6Server](Dhcpv6Server.md) — the IPv6 counterpart, paired with the router advertiser.
* [DhcpClient](DhcpClient.md) — shares the wire format in `DhcpMessage.hpp`.
* [Cyw43](Cyw43.md) — access-point mode, which is the primary consumer.
* [Drivers](Drivers.md) — why the template parameter is the stack type.
* [Tlv](Tlv.md) — the option cursor and writer used for parsing and replying.
* [Ipv4](Ipv4.md) — `sendWithMac` and its `dstMac` parameter.

# DHCPv6 server

## Purpose

`Kvasir::Net::Dhcpv6Server<Driver, MaxLeases>` is the IPv6 counterpart to
[`DhcpServer`](DhcpServer.md): a minimal stateful RFC 8415 server for small self-hosted
networks. It hands out one IA_NA address per client from a pool of consecutive addresses, keys
leases by a hash of the client DUID, and supports both the two-message rapid-commit exchange
and the four-message SOLICIT/ADVERTISE/REQUEST/REPLY flow, plus RENEW, REBIND, CONFIRM and
RELEASE. Replies go unicast to the client's link-local source address, so no relay support is
needed — single-link networks only.

## Key types / API

From [`Dhcpv6Server.hpp`](../../src/kvasir/Net/Dhcpv6Server.hpp); the message types and
option codes come from the shared wire-format header
[`Dhcpv6Message.hpp`](../../src/kvasir/Net/Dhcpv6Message.hpp) (`Dhcpv6MessageType`,
`Dhcpv6Option`, the DUID constants and `maxDuidOctets`), which the client uses too:

```cpp
template<typename Driver, std::size_t MaxLeases = 8>
struct Dhcpv6Server {
    using Clock  = typename Driver::Clock;
    using Traits = typename Driver::Traits;
    using Socket = typename Driver::UdpSocket;

    static constexpr std::uint16_t serverPort = 547;
    static constexpr std::uint16_t clientPort = 546;
    static constexpr std::chrono::minutes declinePoison{5};   // a DECLINEd address sits out

    struct Config {
        Ipv6Address          poolBase{};   // first leasable address
        std::uint8_t         poolSize{MaxLeases};
        std::chrono::seconds validLifetime{12 * 60 * 60};
    };

    explicit Dhcpv6Server(Driver& d);

    void start(Config c);          // clamps poolSize to MaxLeases, sets running
    void stop();
    void service(time_point now);  // bind on first call, then drain the socket

    Config cfg{};
    bool   running{false};

    // lease i owns poolBase + i; the key is a keyed hash of the DUID
    using Leases = LeasePool<std::uint64_t, MaxLeases, time_point>;
    Leases leases{};
};
```

## How it works

`service(now)` binds UDP 547 on first use and then drains the socket. **The caller must join
`ff02::1:2`** (All_DHCP_Relay_Agents_and_Servers) or multicast solicits never arrive — the
server does not do it itself.

### Identity and parsing

The server's own DUID is `makeDuidLl(host.mac)` — type 3, hardware type 1, six MAC bytes —
built on the fly, and the same helper the client identifies itself with
([`Dhcpv6Message.hpp`](../../src/kvasir/Net/Dhcpv6Message.hpp)). `parse` reads the message
type and 3-byte transaction id, then walks the option
block with the shared TLV cursor (`Dhcpv6Options`,
[`Tlv.hpp`](../../src/kvasir/Net/Tlv.hpp)), collecting:

* `Dhcpv6Option::clientId` — kept as a span into the receive buffer, echoed back verbatim.
  A DUID over `maxDuidOctets` (RFC 8415 §11.1) is refused here, before a lease can be
  committed for a reply that could never carry it.
* `Dhcpv6Option::serverId` — compared against our DUID (`serverIdMatches`).
* `Dhcpv6Option::iaNa` — the IAID from its first four bytes, and the address of an IAADDR
  inside it (what a CONFIRM or DECLINE names).
* `Dhcpv6Option::rapidCommit` — presence flag.

A message without a Client Identifier is discarded.

### Lease pool

The bookkeeping is the shared [`LeasePool`](../../src/kvasir/Net/LeasePool.hpp), keyed by
`clientKey(clientId)`: SipHash-2-4 of the DUID under the stack's secret, 64 bits. RFC 8415
section 11 has servers "only compare DUIDs for equality"; the unkeyed 32-bit FNV-1a this replaced
let anyone find two DUIDs with one key, and the second client was then handed the first one's
lease (`testTwoClientsWhoseDuidsHashAlikeAreTwoClients`). Only what an index MEANS as an address
lives here. `leaseAddress(i)` takes `poolBase` and adds `i` to its **last byte only**, and
`leasable(i)` is the screening predicate the pool consults on both allocation paths. `allocate`
returns an existing live lease for that key, otherwise the first free slot — a screened address in
neither case. A declined slot is held by nobody (`holder(index)` is empty), so no client's key -
0 included - finds it as its own.

| Received | Action |
|---|---|
| `SOLICIT` | Allocate. With Rapid Commit, commit the lease and answer `REPLY`; otherwise answer `ADVERTISE` without committing. Pool full: `ADVERTISE` with a top-level NoAddrsAvail status |
| `REQUEST`, `RENEW` | Ignored when a Server Identifier names someone else; otherwise allocate, commit and `REPLY`. Pool full: `REPLY` with NoAddrsAvail (REQUEST) or NoBinding (RENEW) inside IA_NA |
| `REBIND` | Same as above but without the server-id check (a rebinding client has no server). A client without a binding gets one while the pool has room; pool full: the Rebind is discarded (RFC 8415 section 18.3.5) |
| `CONFIRM` | `REPLY` with Success when the named address is in the pool, NotOnLink otherwise; no reply when it names no address |
| `DECLINE` | Only with our Server Identifier: the client's own lease on the named address is taken out of the pool for `declinePoison` (5 min); `REPLY` with Success |
| `INFORMATION-REQUEST` | `REPLY` with no IA_NA |
| `RELEASE` | Only with our Server Identifier: free the address the IA names if this client holds it (any other is ignored), then `REPLY` with Success - or, for a client that holds nothing, with NoBinding inside the IA_NA (RFC 8415 section 18.3.7) |

### Reply construction

`reply` writes the message type and the request's transaction id, then uses
`Dhcpv6OptionWriter` for Client Identifier (echoed), Server Identifier (our DUID), Rapid
Commit (only when the client asked and this is a REPLY), and — when a lease index was passed —
one IA_NA:

```
IA_NA { iaid, T1 = valid/2, T2 = valid*4/5,
        IAADDR { address, preferred = valid, valid } }
```

The reply is sent with `sock.sendTo(d.from, …)` — unicast back to the client's link-local
address and source port, which is why no relay handling is needed.

### Pairing with Router Advertisements

Clients only try DHCPv6 when a Router Advertisement sets the Managed flag. In access-point
mode this server must therefore be paired with
[`RouterAdvertiser`](../../src/kvasir/Net/RouterAdvertiser.hpp), started with
`managed = true` (and `other = true` for stateless options). `RouterAdvertiser::start` also
joins `ff02::2`, which a router must receive on or Router Solicitations never arrive.

## How to use it

An access point starts both address servers and the advertiser once the link is up:

```cpp
Kvasir::Net::Dhcpv6Server<Eth::Stack> dhcpd6{eth.stack};

if(!dhcpd.running) {
    dhcpd.start({.poolBase = "192.0.2.100"_ip, .poolSize = 8});
    dhcpd6.start({.poolBase = Kvasir::Net::Ipv6Address{"2001:db8:1::100"},
                  .poolSize = 8});
    eth.joinMulticast(Kvasir::Net::Ipv6Address{"ff02::1:2"});   // required
    eth.stack.advertiser.start({
      .prefix  = Kvasir::Net::Ipv6Address{"2001:db8:1::"},
      .managed = true,
      .other   = true,
    });
}
dhcpd6.service(Clock::now());
```

The AP's own address comes from `Cyw43Raw::startAp`, which takes `2001:db8:1::1` out of
the same prefix and joins its solicited-node group so stations can resolve it by Neighbor
Solicitation.

## Invariants & gotchas

* **`ff02::1:2` must be joined by the application.** Without it the server binds happily and
  never sees a SOLICIT.
* **The pool lives in the last octet.** `leaseAddress` only increments `bytes[15]`;
  `leasable()` refuses a slot past `::ff` and the all-zero interface identifier (the
  subnet-router anycast address, RFC 4291 section 2.6.1), so a pool based too high is smaller
  than `poolSize` rather than wrapped.
* Leases are keyed by a 32-bit FNV-1a hash of the DUID, not the DUID itself. A collision hands
  two clients the same address; the DUID is never compared.
* The pool address range must lie inside the prefix the RouterAdvertiser announces, or clients
  will have an address the network does not route.
* `host.mac` must be set before the first reply, since the server DUID is derived from it.
  With the CYW43 that is guaranteed — `macSetup` runs long before `apRun`.
* `SOLICIT` without Rapid Commit does *not* reserve the address: it is only committed when the
  matching REQUEST arrives. Two clients soliciting concurrently can be advertised the same
  address, and the second one loses on REQUEST (its `allocate` then picks the next free slot).
* `stop()` clears `running` and releases the socket back to the service pool.
* Reply buffer is a fixed 200 bytes — exactly a full reply with a cap-sized (`maxDuidOctets`)
  client DUID. `Dhcpv6OptionWriter` refuses to overflow it and `ok()` is checked before
  sending, so a reply that would not fit is dropped whole rather than sent partial; the one
  reachable cause (an over-long client DUID) is already refused in `parse`.

## Known limitations

* A Status Code is sent only to refuse or to answer CONFIRM / DECLINE / RELEASE (see the table).
* `INFORMATION-REQUEST` is answered with client id and server id only — no DNS servers, no domain search
  list, no NTP; there is no stateless configuration to hand out.
* One IA_NA per client, one address per IA. No IA_TA and no prefix delegation.
* The IAID is echoed, never stored: a client's one binding answers for whatever IAID it names
  (RELEASE, RENEW and DECLINE alike). A RELEASE answered with NoBinding carries no top-level
  Success beside it; a client reads a missing status as Success (RFC 8415 section 21.13).
* A RENEW or REQUEST from a client without a binding is given a free slot, so its address can
  change; the DUID is hashed, never compared (see above).
* No relay support (no Relay-forward/Relay-reply), no authentication, no Reconfigure.
* Leases are not persisted. They survive `stop()` (a stopped server answers nothing) and are
  forgotten by the next `start()`; expired ones are reclaimed lazily, when `allocate` scans
  past them.
* Seen working against a NetworkManager client on a CYW43 access point; not tested against
  other client implementations.

## See also

* [DhcpServer](DhcpServer.md) — the IPv4 counterpart, started alongside it.
* [Dhcpv6Client](Dhcpv6Client.md) — the client side, which speaks the same subset.
* [Cyw43](Cyw43.md) — access-point mode and the static IPv6 configuration it installs.
* [Drivers](Drivers.md) — `openUdp`, `host` and the poll cadence.
* [RouterAdvertiser](RouterAdvertiser.md) — the Managed flag that makes clients ask at all.
* [Tlv](Tlv.md) — the DHCPv6 option dialect used for parsing and replying.

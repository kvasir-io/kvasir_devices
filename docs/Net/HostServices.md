# HostServices

## Purpose

`HostServices<Eth>` bundles the four services almost every device on this stack wants, with the
start-up ordering that took a while to get right:

| Service | What it gives the device |
|---|---|
| mDNS | answers for `<hostname>.local`, so it is reachable by name with no DNS server anywhere |
| DNS | resolves names, once a resolver is known |
| SNTP | sets the clock from a time server found by name |
| PTP | follows a master on the link, if there is one |

The ordering *is* the content of this component; the protocols themselves live in
[Dns](Dns.md), [Mdns](Mdns.md) and [TimeSync](TimeSync.md).

## Key types / API

From [`HostServices.hpp`](../../src/kvasir/Net/HostServices.hpp), in `net`:

```cpp
template<typename Eth>
class HostServices {
public:
    struct Config {
        std::string_view          hostname{};
        std::string_view          timeServer{"pool.ntp.org"};
        std::chrono::milliseconds lookupRetry{std::chrono::seconds{60}};
        std::chrono::milliseconds ptpReport{std::chrono::seconds{5}};
    };

    HostServices(Eth& eth, Config config);

    void service(time_point now);
    void reset();                    // the link went away

    auto&       dns();
    auto const& sntp() const;
    auto const& ptp() const;
    auto const& mdns() const;
    auto&       mdnsResolver();      // only with ServiceSizing::mdnsQueries > 0
    bool        started() const;
};
```

## How it works

`service()` is a state machine over three conditions.

**An address appears.** mDNS starts. That is all it needs, and all PTP needs. Requiring a DNS
server for them — which is what starting all four together does — leaves the whole set dead in
access-point mode and on any static-IP network. mDNS matters *most* there: a station joining an
access point with no resolver has `.local` as its only way to find the device. For mDNS the
IPv6 link-local address is an address too: RFC 6762 section 20's IPv6 zone on ff02::fb is
served from it ([Mdns](Mdns.md)), on a network that hands out no IPv4 lease as well; the rest
(`started()`) waits for an IPv4 one.

**A resolver appears.** DNS and SNTP start, and the time server's name is looked up. This is
separate because `host.dnsServer` is filled in by DHCP, which commonly completes after the
address is usable. A resolver named over IPv6 counts as well - `host.v6DnsServer`, from a
router advertisement's Recursive DNS Server option (RFC 8106, [Slaac](Slaac.md)) or from a
DHCPv6 server: the IPv4 one is asked first where there is one, the IPv6 one is the only one
or the second (`DnsClient::setFallbackServer`). Which is which is looked at on every pass
(`pointResolver`), since either can appear later, change, or run out with its lifetime: a
lease's resolver is gone with the lease ([DhcpClient](DhcpClient.md)), a DHCPv6 server's with
its address ([Dhcpv6Client](Dhcpv6Client.md)).

**The application names a server** (`useDnsServer(address, port)`). That server is then the one
that is asked, and the only one: the network's are no longer followed - looking at them again
would put the network's back one pass later wherever it names another host - and there is no
second server beside it. `followNetworkDnsServers()` gives the choice up; so does `reset()`.

**The lookup fails.** It is retried on `lookupRetry`. A one-shot attempt left SNTP dead for
the rest of the boot whenever the resolver was not yet answering — a lost packet was enough.
Once an address is in hand the retry stops.

Each pass then services all four, reports an mDNS name conflict once, reports the first SNTP
sample once, and prints the PTP offset on `ptpReport` while a master is visible. PTP's and
mDNS's `start()` are idempotent, so each is simply called every pass until its sockets are
there and the failure is reported once. mDNS used to be tried once per `reset()`: a start that
found the socket table full left the name unanswered until the link was lost.

`reset()` is what a link loss requires. The DNS query slot is the one that **must** come back:
there are only `Traits::dnsQueries` (2) of them, so leaking one per link cycle wedged the
resolver permanently after the second rebuild — and because `DnsClient` holds its ephemeral UDP
socket while any slot is non-idle, it burned a UDP socket each time too, starving PTP. The
responders keep their own sockets and carry on - the mDNS responder after asking for its name
again (`MdnsResponder::linkChanged()`): RFC 6762 section 8 owes the probing and the
announcements to every "Link Change" event, and a name kept unasked across a link loss would be
used on a link where another host may hold it.

## How to use it

```cpp
Kvasir::Net::HostServices<Eth> hostServices{eth, {.hostname = NetCfg::hostname}};

while(true) {
    eth.poll();
    auto const now = Clock::now();

    // A link loss needs no bookkeeping here: service() watches the stack's
    // link generation (LinkEpoch) and calls reset() itself on the next pass.
    if(eth.ready()) { hostServices.service(now); }
}
```

## Invariants & gotchas

* **Socket budget.** mDNS holds one UDP socket permanently, PTP two; DNS and SNTP hold one
  transiently around an exchange. `Traits::udp.sockets` has to cover those plus everything the
  application binds — and, on a device that switches roles at runtime, both sets at once. At
  ten this overflowed by one and the application's UDP ports silently failed to open after a
  switch.
* `service()` does nothing until the host has an address - the link-local one for mDNS, an IPv4
  one for the rest - so calling it every pass from the moment the driver is ready is correct
  and cheap.
* **The IPv4 address can go again** - a DHCP NAK or an expired lease takes it and leaves the
  gateway, the mask and the resolver ([DhcpClient](DhcpClient.md)). The services go on as they
  are: the lookup is repeated at `lookupRetry`, the resolver retransmits, SNTP polls. What they
  send while there is no address is refused in the IP layer and counted (`ip_no_source`,
  `udp_send_refused`; [Ipv4](Ipv4.md)) - it used to leave from 0.0.0.0 to the old resolver -
  and the first lookup after a lease is back leaves from its address.
* `reset()` does not stop mDNS or PTP. Their sockets survive the link cycle; re-running
  `start()` on them is a no-op by design. mDNS probes for the name it had (`linkChanged()`): up
  to a second (a random 0-250 ms, three probes 250 ms apart, 250 ms after the last) in which
  `mdns().established()` is false and the name is not answered for.
* The hostname is a `string_view` held by reference semantics — it must outlive the component
  (a `constexpr` function or a static string, not a temporary).
* Nothing here is optional at compile time: if a device wants only mDNS, it should hold an
  `MdnsResponder` directly rather than this bundle.

## Known limitations

* No IPv6 name lookups (`resolve(..., wantV6)` is not used here). One resolver of each
  family at most. (The IPv6 one, `host.v6DnsServer`, used to be stored and never asked: a
  network that names its resolver over IPv6 only had no name resolution.)
* One time server, resolved once. There is no failover to a second address, and no re-lookup
  after the first success even if that server stops answering.
* PTP is slave-only and reports; it does not discipline the clock.
* The set is fixed: there is no way to add a fifth service without editing this file. A device
  that wants one holds it beside this component and services it in the same place.

## See also

* [Dns](Dns.md) — the resolver, its slots and its anti-spoofing.
* [Mdns](Mdns.md) — the `.local` responder and its conflict rules.
* [TimeSync](TimeSync.md) — SNTP and PTP, and what accuracy each really delivers.
* [Handles](Handles.md) — why giving the DNS slot back matters.

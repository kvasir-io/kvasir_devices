# DHCPv6 client

## Purpose

`Kvasir::Net::Dhcpv6Client<Driver>` is a minimal stateful DHCPv6 client (RFC 8415). It
requests a single IA_NA address and installs it as `host.v6Dhcp`, kept separate from the
SLAAC global address so the two can coexist. It handles both the two-message rapid-commit
exchange and the classic four-message exchange, renews at T1, falls back to soliciting when
renewals go unanswered past T2, and releases the address when the valid lifetime expires. After a changed
point of attachment it asks with a CONFIRM whether the address is still right for the link.
Like the v4 client it is hardware-agnostic: it needs only a bound UDP port and the shared
`HostContext`.

## Key types / API

From [`Dhcpv6.hpp`](../../src/kvasir/Net/Dhcpv6.hpp); the wire-format constants —
`Dhcpv6MessageType`, `Dhcpv6Option`, the DUID constants and the fixed header offsets in
`dhcpv6_header` — live in [`Dhcpv6Message.hpp`](../../src/kvasir/Net/Dhcpv6Message.hpp),
shared with the server the way `DhcpMessage.hpp` is shared on the v4 side.

```cpp
template<typename Driver>
struct Dhcpv6Client {
    using Clock  = typename Driver::Clock;
    using Traits = typename Driver::Traits;
    using Socket = UdpSocketSlot<Clock, Traits>;

    static constexpr std::uint16_t clientPort = 546;
    static constexpr std::uint16_t serverPort = 547;
    static constexpr std::uint32_t iaid = 0x6b766e64;   // "kvnd"

    // Retransmission envelope: RFC 8415 §7.6's SOL_TIMEOUT floor, capped at the
    // v4 client's 64 s rather than SOL_MAX_RT (3600 s) — an hour between
    // attempts is the wrong trade on a LAN-oriented stack.
    static constexpr std::chrono::seconds retryMin{1};
    static constexpr std::chrono::seconds retryMax{64};
    static constexpr std::uint8_t requestMaxRetransmits = 10;   // REQ_MAX_RC, then SOLICIT
    static constexpr std::chrono::seconds confirmMaxInterval{4};     // CNF_MAX_RT
    static constexpr std::chrono::seconds confirmMaxDuration{10};    // CNF_MAX_RD

    enum class State { start, soliciting, requesting, bound, declining, confirming };

    explicit Dhcpv6Client(Driver& d);

    bool ready() const;            // true in bound
    void service(time_point now);  // drive the machine; called from serviceSlow
    void restart();                // RELEASE a held lease (best effort), solicit again
    void confirm(time_point now);  // the link may be another one: CONFIRM the held address
    bool enabled{true};            // runtime off-switch

    State         state{State::start};
    std::uint32_t txid{};          // low 24 bits go on the wire
    time_point    renewAt{};          // T1
    time_point    rebindAt{};         // T2 — unanswered renewals re-solicit past this
    time_point    leaseExpiresAt{};  // valid lifetime — the address is released here
    std::chrono::seconds retry{retryMin};
    std::uint8_t         refusals{0};   // exchanges ended without an address in a row (RFC 8415 §14.1)

    // Server Identifier captured from ADVERTISE/REPLY, echoed in REQUEST/RENEW.
    struct ServerIdentifier {
        std::array<std::byte, maxDuidOctets> duid{};   // 130 (RFC 8415 §11.1)
        std::uint16_t                        length{0};
    };
};
```

`EmptyDhcpv6Client` sits next to it: the no-op stand-in `NetStack` selects when the config
does not set `enableDhcpv6`, mirroring `EmptyDhcpClient` in `Dhcp.hpp`. It keeps `enabled`,
`ready()`, `restart()`, `confirm()` and `service()` so unguarded call sites compile unchanged.

Result, in `HostContext`:

```cpp
Ipv6Address v6Dhcp{};
bool        v6HasDhcp{false};
bool        v6DhcpTentative{false};   // held, being tested for a duplicate: not ours yet
bool        v6DhcpConflict{false};    // somebody else has it: the client declines it

bool ownsDhcpV6(Ipv6Address) const;   // held AND past its test - what every user asks
void clearV6Dhcp();                   // expired, released, declined, replaced, link down
std::uint8_t v6AddressesLost{0};      // moved by clearV6Dhcp (an address held) and by the SLAAC table
```

## How it works

```
SOLICIT (Rapid Commit) --> REPLY                  (rapid-commit servers)
SOLICIT --> ADVERTISE --> REQUEST --> REPLY       (two-message servers)
... a new address is tested for a duplicate (one probe, one second) before it is ours;
    somebody answers: DECLINE --> REPLY, then SOLICIT again
... RENEW at T1; unanswered renewals fall back to SOLICIT at T2;
    the address is released when the valid lifetime expires
... after a changed point of attachment: CONFIRM --> REPLY
```

Messages go to the All_DHCP_Relay_Agents_and_Servers multicast `ff02::1:2` on UDP 547, sourced
from the link-local address on UDP 546. Replies come back unicast to 546 and arrive through
the ordinary UDP demux, so nothing extra has to be joined.

Before the state machine runs, `service` checks `leaseExpiresAt` — in **any** state, because
the lease can run out in any state (the v4 client learned that testing it only in `bound` made
it unreachable exactly when renewal had begun). At expiry the address is taken off the host
(`host.clearV6Dhcp()`) and `restart()` returns the client to soliciting with a fresh
transaction id (RFC 4862 §5.5.4: an expired address must not be used any longer).

* **`start`** — returns immediately unless `drv.host.hasV6()`; a link-local source address
  must exist first. Then `sock = drv.openUdp(546)`, a fresh 24-bit transaction id is drawn
  from the ISN-secret mixer (see below), and the retry interval is reset to `retryMin`.
  The first SOLICIT waits a random 200 ms to 1 s (`firstQuestion`, `LeaseTimers.hpp`; RFC 8415
  section 18.2.1: up to SOL_MAX_DELAY, 1 s): clients that start together do not ask together, and a
  wire's far end, which sees its link up some 50 ms after us, does not miss it.
* **`soliciting`** — drain the socket, then (re)transmit a SOLICIT carrying Client Identifier,
  Elapsed Time, Rapid Commit and IA_NA. `scheduleRetransmit` advances `resendAt` by the
  current `retry` interval plus a ±10 % jitter (RFC 8415 §15's RAND) drawn from the same
  mixer, then doubles `retry` up to `retryMax`.
* **`requesting`** — same shape, but sends REQUEST (after an ADVERTISE) or RENEW (from
  `bound`), echoing the stored Server Identifier. The `renewing` flag selects which. A
  REQUEST unanswered after `requestMaxRetransmits` (10) transmissions falls back to
  soliciting (RFC 8415 §7.6's REQ_MAX_RC). While
  renewing, reaching `rebindAt` (T2) abandons the unanswered renewal: the server identifier
  is cleared and the client falls back to `soliciting` with a fresh transaction id — RFC 8415
  §18.2.4's at-T2-ask-any-server recovery, expressed as a SOLICIT because this stack has no
  REBIND message. The address itself is kept until the valid lifetime runs out.
* **`bound`** — drain the socket and, at `renewAt`, take a fresh xid, reset the retry
  interval, set `renewing = true` and go back to `requesting`.
* **`declining`** — the assigned address turned out to be somebody else's: a DECLINE naming
  it, retransmitted from one second on (DEC_TIMEOUT) and sent `declineMaxTransmits` (4,
  DEC_MAX_RC) times at most. A REPLY - whatever its status: RFC 8415 §18.2.8 says NoBinding is
  no error here - or the last transmission going unanswered returns the client to
  `soliciting`, after the refusal back-off (below).
* **`confirming`** — a CONFIRM asks about the held address (below).

### The CONFIRM

`confirm(now)` is for a point of attachment that changed while the addresses were kept, a roam
(`NetStack::attachmentChanged`, [NetStack](NetStack.md)). RFC 8415 §18.2.12: a client that "may
have moved to a new link" and holds addresses "SHOULD initiate a Confirm/Reply message exchange".
It does so when it is switched on, holds an address and is `bound`, renewing, or already
`confirming` (which starts a new exchange). While it solicits or requests again after T2 with the
address still held, nothing changes: that exchange goes to every server on the link anyway.

* **The message** (§18.2.3): Client Identifier, Elapsed Time and the IA_NA with the held address,
  T1, T2 and both lifetimes 0; no Server Identifier (§16.5) and no Option Request (§21.7).
* **Timing** (§18.2.3): the first after a random 200 ms to 1 s (`firstQuestion`), then after 1, 2
  and 4 s, 4 s at most, each ±10 %; the question ends 10 s after the first (CNF_MAX_RD).
* **The address stays in use** meanwhile and the lease's timers run on. An answer does not extend
  the lease. A renewal that was under way or fell due goes on afterwards, and a valid lifetime that
  ends during the question takes the address away. `ready()` is false while it asks.
* **Success**, explicit or implicit (§18.2.10.3): `bound` again. So it is with **no answer**
  (§18.2.3: go on using the leases).
* **NotOnLink** and no Success before the next CONFIRM would be due: the address leaves the host and
  the client solicits (§18.2.10.3). A Success until then wins.
* Any other status is ignored, and so is a REPLY that comes while `bound`.

### The refusal back-off

RFC 8415 §14.1: "a DHCP client MUST limit the rate of DHCP messages it transmits or
retransmits", and the loop it names is a client that "reverts back to the Solicit procedure,
discovers the same (sole) server" again and again. Two such loops were here: a server that
advertises and then refuses the REQUEST (NoAddrsAvail, NotOnLink, UnspecFail), and an address
that is granted, found held by another node, declined and granted again. Each went back to
soliciting at once with the retransmission back-off at its floor - in twenty seconds 167
SOLICITs and 167 REQUESTs, or 125 SOLICITs and 125 DECLINEs (test_dhcpv6_client).

`solicitAfterRefusal` is now the way back: the next SOLICIT waits `retryMin` doubled
`refusals` times, `retryMax` at most, with the ±10 % of every retransmission, and `refusals`
counts one more. An address that passes its duplicate address test - or is the client's
without one (`dadTransmits = 0`, a renewal) - resets it, as `restart()` does; an address merely
granted does not, or the decline loop would never slow down. One byte. A refusing server now
gets five SOLICITs and five REQUESTs in twenty seconds, and is asked again at most every
`retryMax`; the first SOLICIT after a lease that worked waits `retryMin` again. A Decline's
REPLY is no longer followed by a SOLICIT in the same pass: it comes a second later.

### Duplicate address detection and DECLINE

RFC 8415 §18.2.10.1: "The client MUST perform duplicate address detection as per Section 5.4
of [RFC4862] ... on each of the received addresses in any IAs on which it has not performed
duplicate address detection during processing of any of the previous Reply messages ... before
using the received addresses for any traffic. If any of the addresses are found to be in use
on the link, the client sends a Decline message to the server".

`install` therefore marks an address it did not hold before as tentative
(`host.v6DhcpTentative`), reports its solicited-node group (MLD) and sends
`Traits::dadTransmits` probes - Neighbor Solicitations from the unspecified address, the same
ones [SLAAC](Slaac.md) sends. For `Traits::dadWait` (a second) the address is held but not the
host's (RFC 4862 §5.4: "not considered 'assigned to an interface' in the traditional sense"):

| who asks | while it is tested |
|---|---|
| `host.sourceFor` | not offered as a source |
| `host.isOurUnicast`, the IPv6 receive filter | a packet to it is not for us (`frames_dropped_not_for_us`) |
| a Neighbor Solicitation for it from an address | not answered (RFC 4862 §5.4.3: "silently ignored") |
| a Neighbor Solicitation for it from `::`, a Neighbor Advertisement for it | a conflict |

All of them ask one predicate, `host.ownsDhcpV6(address)`. A conflict is noted by the ICMPv6
handler (`Slaac::noteConflict` sets `host.v6DhcpConflict`); the client's next `service` takes
the address off the host and starts the DECLINE exchange, counted in `dhcpv6_declines_sent`
when its first copy leaves. When nobody objected, the test ends at `dadUntil` - `dadWait` after
the last probe that left ([Slaac](Slaac.md)) - and the address is ours. A **renewal** of the
address already held is not tested again - it would be unusable for a second at every T1 -
and once an address has passed, a later advertisement for it takes nothing away (RFC 4862
§5.4.4 leaves that case open; giving the address up would let any node of the link take it at
any time).

`Traits::dadTransmits = 0` switches the test off, as it does for SLAAC.

A message the link refuses is no transmission of its exchange (RFC 8415 section 15 fails one
"once the client has transmitted the message MRC times"): it stays due, on the next pass, with the
interval it had, the next free place in the staging ring is kept for it (`HostContext::asked`,
[TxStagingRing](TxStagingRing.md)), and Elapsed Time counts from the first the link took.

The detection is as reliable as one probe and its answer: on a link that loses frames a
duplicate can go unfound (RFC 4862 §5.4.4: "Duplicate Address Detection is not completely
reliable").

### Transaction ids and jitter

`newTxid` draws from `keyedDraw` — SipHash-2-4 of the microsecond clock under `host.secret`
([`Isn.hpp`](../../src/kvasir/Net/Isn.hpp)) — and takes the top 24 bits — the same
treatment the v4 xid, DNS and SNTP use, because RFC 8415 §16.1 requires a transaction id with
some degree of randomness and a raw clock is exactly what an off-path attacker can guess. The
retransmission jitter comes from the same mixer, so it costs nothing extra.

### Message construction

`sendMsg` writes into a 128-byte stack buffer: the one-byte type, the three-byte transaction
id, then options appended with `Dhcpv6OptionWriter` — the same TLV writer the server uses
([`Tlv.hpp`](../../src/kvasir/Net/Tlv.hpp)). It takes a `Dhcpv6Option` directly, and it
is what refuses to overflow the buffer: `ok()` is checked once before the datagram goes out.

* **`Dhcpv6Option::clientId`** — `makeDuidLl(host.mac)`, shared with the server: type 3,
  hardware type 1 (Ethernet), then the six MAC octets.
* **`Dhcpv6Option::serverId`** — the raw option value captured from the server, echoed
  verbatim (up to `maxDuidOctets`), only when `withServer` is set.
* **`Dhcpv6Option::elapsedTime`** — hundredths of a second since the first transmission of
  this exchange (RFC 8415 §21.9), 0 on the first.
* **`Dhcpv6Option::rapidCommit`** — empty, only on SOLICIT.
* **`Dhcpv6Option::optionRequest`** — asks for DNS servers (23), on everything but a RELEASE,
  a DECLINE and a CONFIRM.
* **`Dhcpv6Option::iaNa`** — the fixed IAID `"kvnd"` with T1 and T2 left at zero; a RENEW
  and a CONFIRM name the held address inside it, a RELEASE and a DECLINE the one that was given up
  (`givenUp`) - the host no longer has it when either goes out.

### Reply processing

`drain` reads datagrams into a 512-byte buffer and stops as soon as the client reaches
`bound`. `onMessage` rejects anything whose 24-bit transaction id differs from `txid` and any
REPLY that comes while `bound` (nothing is asked then), and
walks the top-level options with the shared TLV cursor (`Dhcpv6Options`,
[`Tlv.hpp`](../../src/kvasir/Net/Tlv.hpp)) — the same one the server parses with, so a
truncated option ends iteration instead of reading past the buffer:

* `Dhcpv6Option::serverId` is copied into `serverIdentifier` for later echoing.
* `Dhcpv6Option::dnsServers` provides the first DNS server, stored in `host.v6DnsServer`. It goes
  with the address (`Host::clearV6Dhcp`) and with a REPLY that names none; from then on a router
  advertisement's is taken again ([Slaac](Slaac.md), `testTheResolverGoesWithItsAddress`).
* `Dhcpv6Option::statusCode` is read at the top level and inside IA_NA.
* `Dhcpv6Option::iaNa` yields T1 and T2 from its header and is descended into with a second
  `Dhcpv6Options` cursor over its sub-options: each `Dhcpv6Option::iaAddr` of at least
  `ia_addr::size` bytes provides an address and its valid lifetime. Both fixed layouts are
  named in `Dhcpv6Message.hpp` (`namespace ia_na`, `namespace ia_addr`) so the client's parser
  and the server's builder cannot drift apart on an offset.
* Of several IA Addresses (RFC 8415 §18.2.10.1: update the leases already recorded, add new
  ones, discard those with a valid lifetime of 0 - whatever their order) the client keeps one:
  the address it holds while the server lists it with a valid lifetime; otherwise the first
  other address listed with one - what a server renumbering sends beside the old address
  withdrawn (§18.3.4). The held address listed with a valid lifetime of 0, and nothing else
  alive, is discarded. The last IA Address used to decide alone: [new][old, valid 0] took the
  address away and solicited again, [old][new] kept the old one past the server's renumbering.
* No address a node may not hold is offered: `::` "must never be assigned to any node" (RFC
  4291 §2.5.2) and a group "must not be used as source addresses" (§2.7). An IA listing only
  such grants nothing, and the exchange retransmits on its back-off. Taken, `::` was an
  address of ours (`Ipv6Layer::isForUs`) and source selection chose either for what left.

An ADVERTISE while soliciting (with a server id present) promotes the client to `requesting`
with a fresh xid, unless it says NoAddrsAvail: then the client keeps soliciting, since another
server may answer. A REPLY with NoBinding to a RENEW starts a fresh SOLICIT; any other status
but Success or UseMulticast (NoAddrsAvail, NotOnLink, UnspecFail) returns the client to
soliciting instead of retransmitting the same REQUEST, after the refusal back-off (above). An
address with a valid lifetime of 0 is discarded (RFC 8415 §18.2.10.1; what a server sends for
an address no longer right for the link, §18.3.4): the held one goes at once and a fresh
SOLICIT follows, unless the same REPLY lists another alive; one not held is not taken, and the
exchange retransmits on its back-off. A REPLY with an address alive calls `install`, which
writes `host.v6Dhcp`, sets `v6HasDhcp`, starts the duplicate address test when the address is
not the one already held (above) - after `host.clearV6Dhcp()` for the one it replaces, so that
the connections on that one end (RFC 4862 §5.5.4, [Tcp](Tcp.md), `Tcp::followAddress`) - and
schedules the three deadlines:
`renewAt` at T1, `rebindAt` at T2 and `leaseExpiresAt` at the valid lifetime - the one the
server names, however short (§6.2). A zero or insane T1/T2 falls back to RFC 8415 §21.4's
recommended 0.5 and 0.8 of the lifetime, in milliseconds (half of a lifetime of 1 s is not 0).

**A T2 the client takes** - the server sent 0, or one at or past the valid lifetime or not after T1 -
lies a margin after T1, the [DHCPv4 client](DhcpClient.md)'s rule
([`LeaseTimers.hpp`](../../src/kvasir/Net/LeaseTimers.hpp)): 1/16 of the valid lifetime, at least
REN_TIMEOUT (§7.6, 10 s; `renewTimeout`). This client sends an unanswered RENEW again after a second,
then 2 and 4, so the 10 s hold four copies. The 0.8 stands where it is that far from T1; else T2 goes
three quarters of the way from T1 to the end, or to T1 + the margin where that is more:

| valid | T1 | T2 | |
|---|---|---|---|
| 120 s | 86 s | 96 s | the 0.8, 10 s after T1 |
| 120 s | 87 s | 111.75 s | 9 s before the 0.8: 3/4 of the way |
| 120 s | 107 s | 117 s | 3/4 of the way is 9.75 s: the 10 s |
| 1600 s | 1180 s | 1280 s | the 0.8, 1/16 after T1 |
| 1600 s | 1480 s | 1580 s | 3/4 of the way is 90 s: the 1/16 |

**A lifetime too short for the margin.** The 1/16 yields to the 10 s where the rebinding would not
keep 10 s of its own (valid 1600 s, T1 1491 s: T2 at 1572.75 s; a T1 of 1490 s leaves it just those
10 s), the 10 s to three quarters of the way where not a second would be left behind them - under 11 s
after T1 (valid 120 s, T1 110 s: 117.5 s) - and never to before the 0.8. With both times the client's
that begins under 33 1/3 s, where 0.5 and 0.8 are not 10 s apart: valid 24 s, T2 at 22 s. T1 < T2 < the
end always (`testALateT1StillRenewsBeforeItRebinds`, `testT2KeepsItsMarginInEveryShortLifetime`). A
server's T2 after its T1 and before the end stays as sent, however close.

T2 used to stay at 0.8 also with a T1 at or past it: the exchange begun at T1 found T2 passed and
solicited at once, and no RENEW ever left, though §18.2.4 has the client begin one "at time T1" - and a
T1 just below it left the renewal as little as 200 ms.

§21.4 has a client discard an IA_NA whose T1 is greater than its T2, both other than 0, and go on "as
though the server had not included the invalid IA_NA option"; this one takes the address and puts its
own T2 after T1. §21.4's 0.5 and 0.8 are of the shortest preferred lifetime and what it recommends to a
server; for T1 and T2 of 0 §14.2 leaves the times to the client, asking only for no transmission at once
and §14.1's rate limits - the valid lifetime here, as systemd's `sd-dhcp6-lease.c`
(`dhcp6_lease_set_lifetime`) does; systemd also drops the server's T1 for its own 0.5 when T2 is 0 or
past the valid lifetime, where this client keeps it.

Lifetimes under a minute used to be taken as an hour, because 0 had put every deadline at now.

## How to use it

`NetStack` selects the real client only when the config asks for it, exactly as it does for
the v4 client:

```cpp
using Dhcpv6Client_t
  = std::conditional_t<wantDhcpv6, Dhcpv6Client<NetStack>, EmptyDhcpv6Client>;
Dhcpv6Client_t dhcpv6{*this};
// in serviceSlow:
if constexpr(wantDhcpv6) { dhcpv6.service(now); }
```

so an application opts in with one line in its net config:

```cpp
struct NetCfg {
    static constexpr MacAddress mac = "de:ad:be:ef:00:02"_mac;
    static constexpr std::string_view hostname = "rp2350-cyw43";
    static constexpr DhcpIpConfig     ipConfig{};
    static constexpr bool             enableDhcpv6 = true;   // ← enables Dhcpv6Client
};
```

and reads the lease from the host context, in its main loop:

```cpp
if(!haveV6dh && eth.host.v6HasDhcp) {
    haveV6dh = true;
    UC_LOG_D("IPv6 (DHCPv6): {}", eth.host.v6Dhcp);
}
```

When the same device acts as the network's DHCPv6 *server*, the client is switched off at
runtime — `Cyw43Raw::startAp` sets `stack.dhcpv6.enabled = false` alongside
`stack.dhcpClient.enabled = false`.

Note the effect on source-address selection: `HostContext::sourceFor` prefers the DHCPv6
lease over the SLAAC global for non-link-local destinations, so enabling this client changes
which address outbound traffic uses - new conversations, that is: a TCP connection keeps the
address it was reached at or started from ([Tcp](Tcp.md)). The leased address answers
Neighbor Solicitations like every other address of the host ([Icmp](Icmp.md)).

## Invariants & gotchas

* `service` does nothing until `host.hasV6()` — the link-local address is formed from the MAC
  by the driver (`linkLocalFromMac`) during its bring-up, so DHCPv6 always starts after the
  link is up.
* The transaction id is only as unpredictable as `host.secret`, the key the stack (and the
  driver holding it) takes at construction - the same key the TCP ISNs use.
* The client starts soliciting unconditionally when enabled. It does **not** wait for a Router
  Advertisement with the Managed flag, which is what a conforming client would do.
* Only the *valid* lifetime is read from IAADDR; the preferred lifetime at offset +16 is
  ignored, so the address is never *deprecated* — it is used as a source right up to the
  moment `leaseExpiresAt` releases it.
* `serverIdentifier` is capped at `maxDuidOctets` (130, the RFC 8415 §11.1 maximum); a
  longer — i.e. nonconforming — DUID is silently truncated and the echoed Server Identifier
  will not match, so such a server can never be used.
* `drain` returns as soon as `bound` is reached, leaving any further queued datagrams for the
  next `service` call.
* The retransmission ceiling is `retryMax` (64 s), deliberately below RFC 8415's SOL_MAX_RT
  (3600 s): recovery from a server outage within a minute matters more here than an idle
  link's last few multicasts per hour. The constant is the single place to change that trade.

## Known limitations

* One IA_NA with one address, fixed IAID. No IA_TA, no prefix delegation (IA_PD), no
  Information-Request for stateless options.
* No REBIND — the T2 fallback re-solicits instead, which
  reaches any server on the link but starts a new lease rather than extending the old one.
  `restart()` takes a held address off the host and then RELEASEs it (RFC 8415 §18.2.7: "the
  address MUST have been removed from the interface" before the exchange begins), best effort
  and whether the lease was bound or being renewed (on a link that just went down it goes
  nowhere); after a link change call it (as the v4 client's callers do) rather than waiting
  for the deadlines.
* DNS servers (23) are the only option requested; domain search list and NTP options are not
  requested or stored, and only the first DNS server is kept.
* One probe per address and no retry of a lost one; an address found in use after it passed
  its test is kept.
* Seen working against a NetworkManager client/server pair with `ipv6.method dhcp`; not
  tested against a wide range of server implementations.

## See also

* [DhcpClient](DhcpClient.md) — the IPv4 counterpart.
* [Dhcpv6Server](Dhcpv6Server.md) — the server side, which speaks the same subset.
* [Drivers](Drivers.md) — `openUdp`, `host` and the `serviceSlow` cadence.
* [Udp](Udp.md) — the socket the client sends and receives through.
* [Host](Host.md) — `v6Dhcp` and how `sourceFor` picks between the addresses.

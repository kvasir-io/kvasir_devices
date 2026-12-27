# DHCPv4 client

## Purpose

`Kvasir::Net::DhcpClient<Driver>` obtains an IPv4 address, gateway and subnet mask for the
software stack and writes them straight into the shared `HostContext`. It is a small state
machine over a normal UDP socket; all wire-format work (the BOOTP/DHCP message layout, the
option block builder and the reply parser) lives in
[`DhcpMessage.hpp`](../../src/kvasir/Net/DhcpMessage.hpp), which operates on byte spans
and is independent of both the client and any hardware. `NetStack` instantiates the client
automatically when `Config::ipConfig` is a `DhcpIpConfig`, and compiles it out in favour of
`EmptyDhcpClient` when the address is static.

## Key types / API

From [`Dhcp.hpp`](../../src/kvasir/Net/Dhcp.hpp):

```cpp
template<typename Driver>
struct DhcpClient {
    using Clock  = typename Driver::Clock;
    using Traits = typename Driver::Traits;

    static constexpr std::uint16_t clientPort = 68;
    static constexpr std::uint16_t serverPort = 67;
    static constexpr std::chrono::seconds retryMin{4}, retryMax{64};   // RFC 2131 4.1 backoff
    static constexpr std::uint8_t requestRetransmissions = 4;          // REQUEST copies, then INIT
    static constexpr std::chrono::milliseconds firstRequestDelay{50};  // on a new attachment, after a NAK
    static constexpr std::chrono::seconds declineWait{10};             // after a DECLINE
    static constexpr std::uint8_t         probes = 3;                  // RFC 5227 ARP probes

    // RFC 2131 section 4.4, with its names; `probing` is RFC 5227's check
    // between the ACK and the commit, `verifying` the lease asked for on a new attachment.
    enum class State { start, waitSocket, initReboot, discover, selecting, requesting,
                       probing, bound, renewing, rebinding, verifying };

    explicit DhcpClient(Driver& d);

    bool ready() const;              // bound, renewing, rebinding or verifying
    void service(time_point now);    // drive the machine; called from serviceSlow
    void restart();                  // the lease and its address go (asked back by INIT-REBOOT)
    void confirm(time_point now);    // the lease asked about now (a changed point of attachment)
    void attached(time_point now);   // attached anew: asks at once - for a lease, or for the one held
    bool silence(time_point now);    // once per verdict: asked for Traits::dhcpSilence, no reply
    bool enabled{true};              // runtime off-switch

    State                      state{State::start};
    time_point                 renewAt, rebindAt, leaseExpiresAt;   // T1, T2, expiry
    std::optional<Ipv4Address> offered;       // last OFFER's yiaddr
    std::optional<Ipv4Address> server;        // last OFFER's server identifier
    std::optional<Ipv4Address> leaseServer;   // the server that granted the lease
    std::optional<Ipv4Address> previousIp;    // asked back first by INIT-REBOOT
};

struct EmptyDhcpClient {                 // used when a static IP is configured
    template<typename Driver> explicit EmptyDhcpClient(Driver&);
    bool ready() const { return true; }
    bool enabled{true};
    void restart() {}
    template<typename TimePoint> void confirm(TimePoint) {}
    template<typename TimePoint> void attached(TimePoint) {}
    template<typename TimePoint> bool silence(TimePoint) { return false; }
    template<typename TimePoint> void service(TimePoint) {}
};
```

Wire format, from `DhcpMessage.hpp`:

```cpp
enum class DHCPMessageType : std::uint8_t { discover=1, offer=2, request=3, decline=4,
                                            ack=5, nak=6, release=7, inform=8 };
enum class DHCPOptions     : std::uint8_t { pad=0, subnetMask=1, router=3, dnsNameServers=6,
                                            hostName=12, /* … */ end=255 };

namespace OptionFields {                 // one struct per modelled option, each with decode()
    struct Router             { static constexpr std::uint8_t id{3};  Gateway   address; };
    struct SubnetMask         { static constexpr std::uint8_t id{1};  Kvasir::Net::SubnetMask address; };
    struct RequestedIPAddress { static constexpr std::uint8_t id{50}; Ipv4Address address; };
    struct ServerIdentifier   { static constexpr std::uint8_t id{54}; Ipv4Address address; };
    struct IPAddressLeaseTime { static constexpr std::uint8_t id{51}; Seconds32 leaseTime{}; };
    struct MessageType        { static constexpr std::uint8_t id{53}; DHCPMessageType messageType; };
    struct ParameterRequestList { static constexpr std::uint8_t id{55}; std::span<std::byte const> codes; };
    // … DomainNameServer(6), RenewalTimerValue(58), RebindTimerValue(59), Pad, End, Unknown
    // The three times are a Seconds32 (Durations.hpp) once decoded; uint32 seconds only on the wire.
}

struct Dhcp {                            // 368-byte BOOTP/DHCP request, sent verbatim
    Dhcp();                                                        // options = [End]
    Dhcp(std::uint32_t xid, std::string_view hostname, MacAddress mac);   // DISCOVER
    void changeToRequest(Ipv4Address server, Ipv4Address myIp);      // REQUEST after an OFFER
    void changeToRebootRequest(Ipv4Address previousIp);              // INIT-REBOOT REQUEST
    void changeToExtendRequest(Ipv4Address ourIp);                   // RENEW / REBIND REQUEST
    void changeToDecline(Ipv4Address server, Ipv4Address declined);  // RFC 5227 conflict
    void setElapsed(Seconds32 elapsed);                              // the `secs` field
    /* opcode, htype, hlen, hops, xid, secs, flags, ciaddr, yiaddr, siaddr, giaddr,
       chaddr[16], sname[64], file[128], magicCookie, options[128] */
};

template<DHCPMessageType Accepted, typename Callback>
std::optional<std::span<std::byte const>> parseOptions(std::span<std::byte const> buffer, Callback cb);

template<DHCPMessageType Accepted, typename Callback>
std::optional<std::span<std::byte const>> dhcpParse(std::span<std::byte const> buffer,
                                                     std::uint32_t xid, Callback cb);
```

## How it works

`service(now)` is the RFC 2131 state machine, driven from `NetStack::serviceSlow`. Before
the switch it checks the lease: past `leaseExpiresAt`, in whatever state, the address is
dropped and the client restarts from scratch (RFC 2131 section 4.4.5: at expiry the client
must stop using it). The address and the deadline go together, in `restart()`: while the client
probes for another address, or asks for one after a conflict, the lease before is still the
host's, and a restart from there takes it too (`testAnAddressIsNeverHeldWithoutItsLease`). An
address no lease brought is the application's and stays. Only `host.ip` goes - the gateway, the
mask and the resolver stay - and from then on the IP layer sends nothing that would leave from
0.0.0.0 but the client's own messages (`ip_no_source`, [Ipv4](Ipv4.md)).

1. **`start`** — `sock = drv.openUdp(68)`. The driver returns an empty handle until it is
   ready, so this state simply retries. On success → `waitSocket`.
2. **`waitSocket`** — pick a transaction id and schedule the first transmit a random 200 ms to
   1 s out (`firstQuestion`, `LeaseTimers.hpp`; RFC 2131 section 4.4.1 wants one to ten seconds). Not sooner: a wire's
   far end sees its link up some 50 ms after us, and a DISCOVER it missed is sent again only after 4 s ± 1 s. The
   xid is kept stable across every retransmit of one cycle so a slow server's answer still
   matches. An address held before is asked back after 200 ms (`farEndUp`), without the random
   part: RFC 2131 section 4.4.2 names none for INIT-REBOOT. A station that joined its radio network again with
   its lease does not come here (`attached()`): it keeps the address and asks after 50 ms. → `initReboot` when an earlier address is remembered, else `discover`.
3. **`initReboot`** — broadcast a REQUEST for `previousIp` (RFC 2131 section 4.4.2): two
   packets instead of four after a link blip, and the address stays stable. → `requesting`,
   with no copies of it to send (below, *Retransmission, state by state*): unanswered in
   `retry` ±1 s, the client goes to `discover`.
4. **`discover`** — build `Dhcp{xid, Config::hostname, host.mac}` and broadcast it
   (0.0.0.0:68 → 255.255.255.255:67) through `udpSendBroadcast`, which bypasses ARP.
   Wait `retry` ±1 s for the answer (`awaitResponse`): 4 s, doubling up to 64 s - that wait is
   the retransmission delay of RFC 2131 section 4.1. → `selecting`.
5. **`selecting`** — on timeout, DISCOVER again at once with the interval doubled (`backOff`,
   same xid). Waiting a second whole interval first would send them 8, 16, 32 s apart;
   `testRetransmissionsFollowRfc2131` holds the RFC's spacing. Otherwise poll the socket and
   run `dhcpParse<offer>`; when both a Server Identifier and an address were seen,
   `msg.changeToRequest(server, offered)` rewrites the very same buffer as a REQUEST and
   broadcasts it, waiting 4 s ±1 → `requesting`.
6. **`requesting`** — with no answer the REQUEST is sent again, `requestRetransmissions` (4)
   times: 4, 8, 16 and 32 s apart, each ±1 s, the copies octet for octet the REQUEST (the same
   xid, and the `secs` of the DISCOVER, RFC 2131 section 3.1 step 3). When the fourth has not
   been answered in 4 s ±1 either - about 64 s after the REQUEST, the RFC's "total delay of 60
   seconds" - the client is back in INIT: `discover` at once, its interval doubled from where
   it was (`backOff`). An ACK to any copy is taken; its lease
   counts from the first (section 4.4.1: "the time at which the original request was sent").
   `dhcpParse<ack>` must yield a subnet mask and a usable
   address (a non-contiguous mask, or an address that is the subnet's network or broadcast
   address, loopback or multicast, is refused); a router it may leave out (*Invariants*).
   After an OFFER an ACK or a NAK from a server other than the one the REQUEST named is
   ignored (`dhcp_replies_rejected`): the servers not named take the REQUEST as the
   client declining their offer (section 3.1, step 3), they refuse nothing
   (`testOnlyTheServerAskedMayRefuseTheRequestAfterAnOffer`; a NAK's server identifier needs a
   parse of its own, `dhcpParse` stops at a message type it was not asked for). The REQUEST of
   INIT-REBOOT names no server, and any server's answer is taken: `restart()` forgets the last
   OFFER's server (`testAnInitRebootIsAnsweredByWhicheverServerHoldsTheBinding`). A **NAK**
   (counted in `dhcp_naks_received`), to the REQUEST or to
   any copy (`testANakToACopyStartsOver`), drops the address at once and restarts. The first
   NAK in a row DISCOVERs again at once; from the second the
   DISCOVER waits `retryMin`, doubled per NAK, `retryMax` at most, ±1 s (`nakWait`), so a server
   that OFFERs and then NAKs every REQUEST is not asked every few hundred milliseconds (it was:
   70 DISCOVERs and 69 REQUESTs in 20 s; RFC 8415 section 14.1 names the loop). A lease committed,
   or `restart()`, ends the row (`testAServerThatOffersAndRefusesIsAskedLessAndLess`). A lease runs from when its REQUEST went out (RFC 2131 section
   4.4.5), so one that is over before the address could be used - 0 seconds, or for a new
   address no longer than its probes (`arpProbeTime`) - is refused (`dhcp_leases_refused`), and
   one extending the held lease drops the address at once and restarts, as a NAK does. An
   ACK that is not taken leaves the copies as they are.

   A DISCOVER or REQUEST the link refuses is no copy of its exchange: it stays due, on the next
   pass, with the interval it had, the lease counts from the one that left, and the next free
   place in the staging ring is kept for it (`HostContext::asked`,
   [TxStagingRing](TxStagingRing.md)). A driver's pass sends before it asks the clients, but
   beside a source of datagrams that keeps the ring full and TCP transfers a message can still be
   refused. As a copy it used up its interval: a renewal left one interval late, and with the
   ring full each time, as in the model of test_lease_full_ring, the address is lost with the
   server in reach. `silence()` counts a refused message all the same. A renewal
   to a server no route leads to is used up instead (`ip_no_route`): no free place helps it. A
   new address is then probed →
   `probing`.
7. **`probing`** — RFC 5227: three ARP probes for the address, spaced over
   `arpProbeTime`, and the rest of it from the last that left; one the link refuses goes on a
   later pass ([Arp](Arp.md)). If anyone
   answers, the client sends a DECLINE - again on the next pass while the link refuses it,
   counted in `dhcp_declines_sent` once it left - and waits
   `declineWait` (10 s) before discovering again. A link that has taken no DECLINE, or no
   further probe, for as long is asked no more: it takes nothing, and what says so is
   `silence()`, which counts the DISCOVERs (`testADeclineLeavesAFullRing`). An address not
   probed for by then, or whose lease is over first, is not taken (`dhcp_leases_refused`).
   Otherwise the lease is committed:
   `host.ip`, `host.gateway`, `host.subnet` and, when option 6 came, `host.dnsServer` - the
   lease's, which goes with it: at its end (`restart()`) and with an ACK that names none
   (`testTheResolverGoesWithItsLease`); one the application wrote there is left alone; T1
   and T2 from options 58/59 when they are sane (T1 < T2 < lease), else 0.5 and 0.875 of
   the lease less a random fuzz (*T1 and T2* below), in milliseconds (half of a 1 s lease
   is not 0), all three counted from the REQUEST, not from the commit a probe later. The
   lease is the one the server names, however short; 3600 s only when option 51 is
   absent, which table 3 of RFC 2131
   forbids. (Leases under a minute used to be an hour: an address kept up to an hour after the
   server could give it away.) The lease's server, which renewals are unicast to, is the ACK's
   server identifier (option 54); without one (table 3 makes it a MUST) the server the REQUEST
   named after an OFFER, else whoever sent the ACK
   (`testAnAcknowledgementWithoutAServerIdentifierIsTheSenders`). A gratuitous ARP announces the
   new address, and once more two seconds later ([Arp](Arp.md)). → `bound`.
8. **`bound`** — at T1 → `renewing`: a REQUEST for the held address, unicast to
   `leaseServer` and sourced from that address; only that server's answer is accepted.
9. **`renewing` / `rebinding`** — retransmits wait 4, 8, 16 and 32 s, then the larger of 64 s and
   half the time left until T2 (renewing) or the lease's end (rebinding), each wait ±1 s
   (`waitHalfTheTimeLeft`, *Retransmission, state by state*); `secs` counts
   from T1, the start of the renewal (RFC 2131 section 2: "seconds elapsed since client began
   address acquisition or renewal process"), not from the acquisition. At T2 the client gives up
   on the granting server → `rebinding`, an exchange of its own with a new xid: the REQUEST is
   broadcast from the held address and any server may answer; that server is the lease's from
   then on. An ACK extends the lease without a new probe, counted from its exchange's first
   copy; a NAK drops the address; expiry restarts the client.
10. **`verifying`** — entered from `bound` by `attached(now)`, never by the machine itself: the
    lease is held and in use, and the REQUEST of INIT-REBOOT asks for it (below). An ACK is the
    lease anew, without a probe or an announcement → `bound`; a NAK drops the address and
    restarts; `silence()`'s verdict, or T1, → `bound` with the lease as it was.

`ready()` reports `bound`, `renewing`, `rebinding` or `verifying`.

### T1 and T2

RFC 2131 section 4.4.5: "T1 defaults to (0.5 * duration_of_lease). T2 defaults to (0.875 *
duration_of_lease). Times T1 and T2 SHOULD be chosen with some random "fuzz" around a fixed value,
to avoid synchronization of client reacquisition." A time the server sends (option 58, 59) is
taken to the millisecond when it is sane - T1 before the lease's end, T2 after T1 and before the
end, a T2 screened against the server's T1 or the fixed 0.5, never against a drawn one. A time it
does not send is drawn uniformly from the 1/16 of the lease below its fixed value
(`DhcpClient::timerFuzz`; `testTheDefaultTimersAreFuzzed`, `testTheServersT1AndT2AreHonoured`,
`testEachClientRenewsAndRebindsAtItsOwnTimes`):

| time | fixed value | drawn from | a lease of 2 min | a lease of a day |
|---|---|---|---|---|
| T1 | 0.5 | 7/16 .. 1/2 of the lease | 52.5 .. 60 s | 10 h 30 min .. 12 h |
| T2 | 0.875 | 13/16 .. 7/8 of the lease | 97.5 .. 105 s | 19 h 30 min .. 21 h |

* **Below the fixed value, never above it.** A renewal is begun no later than RFC 2131's fixed
  time (RFC 8415 section 18.2.4 has a DHCPv6 client begin it "not later than" T1); the rebinding
  keeps at least its 1/8 of the lease, the renewal at least 5/16 where the fixed values give it 3/8.
  (The exception: in a lease under 14 s, T2 may be moved past 7/8 for the margin below - 12 s: up to 11 s.)
* **A share of the lease.** The fuzz exists for a fleet that bound in one instant - a switch,
  a server or the power restarted - and spreads it over 1/16 of the lease: an hour and a half of
  a lease of a day. Section 4.1's ±1 s would leave it renewing within two seconds.
* **Both times.** T2's spread is the same width as T1's: the broadcasts of REBINDING are what a
  fleet whose server has gone sends together.
* **The draw** is the stack's key over the time of the REQUEST (`keyedDraw`, the source of the
  xid and of section 4.1's ±1 s), 16 bits for each time: two clients differ by their keys, two
  leases of one client by their times, and T1 and T2 are drawn apart.
* **T1 < T2 < the lease's end, always, and a T2 the client takes the margin after T1.** One rule for
  this client and the [DHCPv6 one](Dhcpv6Client.md)
  ([`LeaseTimers.hpp`](../../src/kvasir/Net/LeaseTimers.hpp)). The margin is 1/16 of the lease, the
  fuzz's own width - more than the 60 s RFC 2131 section 4.4.5 puts under a RENEWING retransmission in
  any lease over 16 minutes - and never less than the longest wait before the first retransmission:
  section 4.1's 4 s +1 here (`firstWaitMax`), from a lease of 80 s down the longer of the two. A
  shorter renewal is one copy, and one lost frame the end of it
  (`testTheRenewalIsSentTwiceBeforeAShortLeaseRebinds`). A T2 the server sends that is sane stays
  as sent, however close to its T1. Where the client's lies:

  | T1 | the client's T2 | a lease of 1600 s (margin 100 s) |
  |---|---|---|
  | at most 3/4 (always, when it is the client's) | drawn from 13/16 .. 7/8 | T1 1200: 1300 .. 1400 |
  | under 7/8 less the margin | drawn from (T1 + margin, 7/8] | T1 1250: 1350 .. 1400 |
  | later | 3/4 of the way from T1 to the end, as 0.875 is from 0.5 | T1 1300: 1525 |
  | later still, 3/4 of the time left under the margin | T1 + margin | T1 1480: 1580 |

  (`testATimerTheServerSetsLateKeepsT2AfterT1`, `testT2KeepsItsMarginAfterAServersT1NearTheEnd`,
  `testT2KeepsItsMarginInEveryShortLease`.) The shares of the first two rows are those of a lease of
  80 s or more; under it the 5 s narrow the range sooner (a lease of 60 s: from a T1 of 43.75 s on).
  T2 jumps where the third row begins, from just under 7/8 (T1 just under 13/16) to 61/64 (T1 at
  13/16).
* **A lease too short for the margin.** What the margin takes it takes from the rebinding, so it
  yields in two steps (`lateRebinding`):
  * the 1/16 to the first wait, where the rebinding would not keep a first wait of its own - a T1 at
    1496 s of 1600 leaves 104 s, not 100 + 5: T2 at 1574 s, 3/4 of the way. A T1 in the last 1/16 of a
    lease of a day would otherwise cost the whole rebinding. A T1 just before that point leaves it little
    all the same: in a lease of a day a T1 at 80995 s keeps the 1/16, 5400 s, and 5 s for the rebinding; a
    second later 4053 s and 1351 s;
  * the first wait to 3/4 of the way, where not a second would be left behind it for a broadcast and
    its answer: less than 6 s after T1 (1594 s: T2 at 1599 s; 1595 s: 1598.75 s). Never before 7/8:
    3/4 of the way from an early T1 are, in a lease of a few seconds (a lease of 8 s, T1 at 3 s: 7 s).

  So from 6 s left on the renewal has its second copy, and T2 is before the end in any lease.
* T2 used to be drawn from the whole 1/16 and moved only when at or before T1 (before that it stayed
  at 0.875, before T1, and the rebinding began at T1): a T2 drawn a millisecond after a server's T1
  left the renewal a millisecond, its unicast REQUEST overtaken by the REBINDING broadcast. The
  clients below keep no margin - ISC and dhcpcd take a T1 equal to T2, systemd's ±1 s can make them
  equal - and move the server's T1 instead: ISC to 3/4 of T2 when T1 is past T2, systemd
  (`sd-dhcp-lease.c`, `dhcp_lease_new_from_message`) to half the lease when T1 is not before T2,
  dhcpcd (`dhcp_bind`) to half the lease when T1 is past T2. Here the server's T1 stands: no
  renewal before the time it named.

What other clients do (their current sources): ISC dhclient (`client/dhclient.c`, `dhcpack`)
draws T1 from [3/4 T1, T1] - 1/8 of the lease - also when the server sent it, and keeps T2 fixed;
systemd-networkd (`sd-dhcp-client.c`, `client_set_lease_timeouts`) moves both by section 4.1's
±1 s, the server's too; dhcpcd (`src/dhcp.c`, `dhcp_bind`) and BusyBox udhcpc (`dhcpc.c`,
`udhcpc_main`: half the lease, options 58/59 not read) use no fuzz. Half of ISC's spread here
costs 1/15 more renewals on average.

**DHCPv6** (`Dhcpv6Client`) has the same margin with section 7.6's REN_TIMEOUT, 10 s, for the
first wait, and keeps 0.5 and 0.8 of the valid lifetime without a fuzz where the server sends T1 =
T2 = 0: RFC 8415 section 14.2 asks only that the client "MUST choose a time to avoid packet
storms. In particular, it MUST NOT transmit immediately" and keep section 14.1's rate limits, and
section 21.4 names no fuzz. (systemd's `sd-dhcp6-client.c`, `client_enter_bound_state`, takes up
to 10 % off both, the server's values too.)

### Retransmission, state by state

RFC 2131 section 4.1 asks every retransmission of the client to be "a randomized exponential
backoff": 4 s ±1 before the first, doubling up to 64 s. Section 3.1, step 5 (and 3.2, step 3)
has the REQUEST "retransmitted ... according to the retransmission algorithm in section 4.1"
before the client gives up, and leaves how often to the client - "e.g. ... four times, for a
total delay of 60 seconds"; section 4.4.5 has a rule of its own for RENEWING and REBINDING: "wait
one-half of the remaining time until T2 (in RENEWING state) and one-half of the remaining lease time
(in REBINDING state), down to a minimum of 60 seconds, before retransmitting".

| state | what goes again | when | after the last |
|---|---|---|---|
| SELECTING | the DISCOVER (same xid, `secs` anew) | `retry`: 4 s, doubling to 64 s, ±1 s | none: DISCOVERs go on at 64 s |
| REQUESTING | the REQUEST, octet for octet, 4 times | 4, 8, 16, 32 s apart, ±1 s | 4 s ±1 after the fourth, about 64 s after the REQUEST: INIT (`discover`) |
| REBOOTING (INIT-REBOOT's REQUEST) | nothing | - | `retry` ±1 s after it: INIT |
| RENEWING | the REQUEST, unicast, `secs` since T1 | 4, 8, 16, 32 s, then max(64 s, half to T2), ±1 s | T2: REBINDING |
| REBINDING | broadcast, a new xid, `secs` since T1 | as RENEWING, half to the end | the end: INIT, address dropped |
| `verifying` | INIT-REBOOT's REQUEST for the held lease, `secs` since the attachment | 4 s doubling to 64 s, ±1 s | `silence()`'s verdict, or T1: `bound` |

* **REQUESTING** (`testAnUnansweredRequestIsSentFourTimesMoreThenTheClientStartsOver`,
  `testTheRequestsOwnWaitIsRandomized`, `testAnAcknowledgementOfAnEarlierCopyIsTaken`). The
  fourth copy waits the first wait's 4 s ±1 for its answer, not the doubling's next 64 s: the
  doubling spaces retransmissions, none is left to space, and 64 s more put INIT two minutes
  after the REQUEST where section 3.1 counts "a total delay of 60 seconds, before restarting
  the initialization procedure". Before, the first timeout went back to INIT:
  one lost REQUEST or ACK cost a whole DISCOVER round on a doubled interval, and at 20 % loss
  one simulated run in a hundred left a host without a lease after ten minutes
  (`test_sim_addresses`, seeds 79, 89 and 279 of 300 when it was found; seed 580 on the
  current draws, replayed on every full run). The copies
  keep the xid and the DISCOVER's `secs`, which section 3.1 step 3 has the REQUEST carry. The
  lease of an ACK counts from the first copy: an ACK cannot say which copy it answers, and
  counted from a later one the device would hold the address past the server's lease.
* **REBOOTING** is not repeated. Section 3.2 leaves the count to the client, "without causing
  the client ... to wait overly long before giving up", and there silence is an answer: a
  server that has no record of the client "MUST remain silent" (section 4.3.2) - a network
  other than the lease's, on the same subnet - and four copies would be a minute without an
  address. Where the lease's server only missed the REQUEST, the DISCOVER reaches it, and
  it offers "the client's current address as recorded in the client's current binding"
  (section 4.3.1): a lost frame costs seconds, not the address.
* **RENEWING and REBINDING** wait the larger of section 4.1's doubling and section 4.4.5's half
  of the time left (`waitHalfTheTimeLeft`;
  `testTheCopiesOfALeaseHalveTheTimeLeftOnceTheDoublingIsAtItsCeiling`,
  `testEveryRetransmissionOfALeaseIsRandomized`). While the doubling climbs - 4, 8, 16 and 32 s,
  the four retransmissions that repeat a lost frame, as in REQUESTING - it is the wait alone;
  from the copy at which it reaches its 64 s the wait is the larger of 64 s and half the time
  until T2 (RENEWING) or the lease's end (REBINDING), ±1 s. The edges:
  * *A lease of days.* A lost ACK at T1 still costs 4 s, and a server that is gone is asked
    a few times more, each halving the time left: 27 copies between T1 and the end of a lease
    of a day (14 renewing, 13 rebinding), where the doubling alone sent one a minute, about 675.
    Half the time left from the first copy on (section 4.4.5 read alone, as systemd-networkd's
    client does) put the first retransmission of a lease of a day 4.5 hours after T1.
  * *Section 4.4.5's minimum of 60 seconds* is kept by the doubling's ceiling: the half
    competes only with 64 s ±1, never below 63 s. Applied to the doubling's first steps it
    would leave a lease of two minutes (T1 52.5..60 s, T2 97.5..105 s, `test_sim_addresses`'
    router) one renewal and one rebinding - at 20 % loss one lease in eight would lapse
    (0.36²), where these seven copies lose fewer than one in a thousand.
  * *A lease shorter than the doubling's four steps* - T2 - T1 under 60 s, the end - T2 under
    60 s - is asked on the doubling alone: four renewal and three rebinding copies for a lease of
    two minutes, one copy each at T1 and at T2 for one of six seconds.
  * *The last copy before a deadline.* The half is never more than the time left, so a copy
    it times is due before the deadline; one whose wait ends at or past it is not sent - T2's
    broadcast follows in RENEWING, the address is dropped at the lease's end. No copy is moved
    onto a deadline, nor past it.
  * *`verifying`* keeps section 4.1's doubling, whatever the time to T1: it asks whether
    broadcast reaches a new attachment, and `silence()` judges that from requests that go on
    coming.
* **RENEWING, REBINDING and `verifying`** count the lease of an ACK from the exchange's first
  copy, as REQUESTING does (`testARenewalsLeaseCountsFromItsFirstRequest`,
  `testANewAttachmentsLeaseCountsFromItsFirstRequest`): counted from the latest, an ACK to the
  first held the address up to a copy's spacing past the server's lease. REBINDING is a new
  exchange with a new xid (section 4.1 leaves that to the client;
  `testARebindingIsAnExchangeOfItsOwn`): with the renewal's xid the first copy an ACK could
  answer was at T1, and its lease counted from there could be over before it arrived. A late ACK
  of the renewal is discarded after T2 (section 4.4.5); the broadcast reaches that server too.
  Every wait is drawn ±1 s on its own, as the DISCOVER's are
  (`testEveryRetransmissionOfALeaseIsRandomized`): with the bare interval every client of a
  server that went away resent in lockstep.
* **`secs`** counts from the start of the exchange it belongs to (section 2, "seconds elapsed
  since client began address acquisition or renewal process"): the first DISCOVER or
  INIT-REBOOT, T1 for a renewal and the rebinding after it, the attachment for `verifying`
  (`testARenewalCountsItsSecondsFromItsOwnStart`). Renewals counted from the acquisition
  their lease came from, and said 65535 a day on.

### A network that does not answer

Every request of a client without an address asks for its reply by broadcast (the BROADCAST flag,
RFC 2131 section 4.1). So the exchange is also the one proof a station has that frames for
everyone reach it - and a station can be attached, receive every frame addressed to it and next to
none of the broadcast ones: no OFFER arrives, and no ARP request would find it either. Requests
nobody answers are that, or a network without a server; the client cannot tell which, and says
that it is so. A station that holds a lease has the same question after every new attachment and
no exchange under way to answer it - a renewal's ACK comes to the address - so there the client
asks for the purpose:

* `silence(now)` is true once per verdict: requests have gone out for `Traits::dhcpSilence`
  (30 s) and at least three of them (one lost frame is no verdict), and no reply was the client's
  own - an OFFER, an ACK or a NAK with its transaction id. Counted are the DISCOVERs, the REQUEST
  of an INIT-REBOOT, the REQUEST after an OFFER and its copies, and the REQUEST for a lease that
  is held (`verifying`); not the renewals of that lease, which are unicast and say nothing about
  broadcast.
* Each verdict in a row doubles the window, to 8 x: on a network that has no server it is one
  verdict in four minutes. A reply ends the row; so does `restart()`.
* What follows is the link driver's (`NetStack::dhcpSilence`). One whose attachment can be made
  anew asks and makes it anew - the radio driver joins its network again ([Cyw43](Cyw43.md)); the
  wired drivers have nothing to renew and do not ask.
* `attached(now)` is the driver's word that the attachment stands again
  (`NetStack::attachedAgain`): a client on its way to a lease asks now and from the first
  interval - the wait it was in, up to 64 s, belonged to an attachment that did not answer - and
  counts its requests anew. "Now" is `firstRequestDelay` (50 ms) on:
  a frame sent in the instant an attachment completes can be lost on the other side, which is
  still finishing it.
* A client that holds a lease asks for that lease on `attached(now)` and goes on using the
  address (`verifying`): the REQUEST of INIT-REBOOT - the address in option 50, no server
  identifier, `ciaddr` zero (RFC 2131 section 4.3.2) - sent from 0.0.0.0 to everyone, which is
  what RFC 4436 section 2.2 has a host with an operable address send when it attaches. It is
  chosen for where its answer goes: with `ciaddr` zero and the BROADCAST flag the server
  broadcasts the ACK, with `ciaddr` set it would send it to the address (section 4.1). The ACK
  is the proof, and the lease anew; a NAK says this is another network and takes the client back
  to INIT. With no reply the REQUEST is repeated (4 s, 8 s, 16 s ... 64 s apart) and counted
  for `silence()`, whose verdict ends the question: the lease stands, and the driver's new
  attachment asks again, in the doubled window - for as long as nobody acknowledges, as a
  client without a lease keeps asking. A reply that is the client's ends the row, the ACK of
  a renewal too. T1 ends the question as well: the renewal is not put off, and while one is
  out `attached(now)` changes nothing - unless it sits in one of its long waits (half the time
  left, below): then the renewal or rebinding starts over as a new exchange (a new `xid`, its
  lease counted from its own first copy) from the first interval, the first copy 50 ms after the
  word, and a station that rejoined renews within seconds instead of at the end of the wait.
* `Traits::dhcpSilence` of 0 compiles the watch out, and the question with it.

### Message and option codec

`Dhcp` mirrors the BOOTP layout field by field and is transmitted with
`std::as_bytes(std::span{&msg, 1})` — the struct *is* the wire image. Options are written by
`buildOptions`: message type (53), maximum message size 576 (57), an 8-entry parameter
request list (1, 3, 6, 42, 51, 54, 58, 59), the host name (12) when non-empty and ≤ 63 bytes,
then End (255). `changeToRequest` rebuilds that block for `Request`, backs the cursor up
over the End byte, appends Server Identifier (54) and Requested IP Address (50), and
re-terminates.

Option Overload (option 52) is deliberately **not** used: some servers (UniFi gateways were
the observed case) silently drop a DISCOVER whose mandatory message-type option is hidden in
the `file`/`sname` fields.

`dhcpParse` walks the fixed header defensively — opcode must be `Reply`, `hlen` must be 6,
the xid must match, the magic cookie must be present — and hands the `yiaddr` field to the
callback as an `OptionFields::RequestedIPAddress` before delegating the option block to
`parseOptions`. `parseOptions` iterates with the shared TLV cursor
(`Dhcpv4Options`, [`Tlv.hpp`](../../src/kvasir/Net/Tlv.hpp)), which stops at End or at
the first truncated option and never reads past the buffer. It rejects the message unless
option 53 matches the requested `AcceptedMessageType`. Each option field's `decode` reads
fixed-width values explicitly (`loadBigEndian<std::uint32_t>`, a copy into `octets`) rather
than memcpy-ing over the struct, so the wire layout does not depend on host padding rules.

## How to use it

The client is not constructed by application code. `NetStack` owns it:

```cpp
using DhcpClient_t = std::conditional_t<hasDhcp, DhcpClient<NetStack>, EmptyDhcpClient>;
DhcpClient_t dhcpClient{*this};
```

An application enables it by declaring a `DhcpIpConfig` in its net config:

```cpp
struct NetCfg {
    static constexpr MacAddress mac = "de:ad:be:ef:00:01"_mac;
    static constexpr std::string_view hostname = "rp2350-w5500";
    static constexpr DhcpIpConfig     ipConfig{};        // DHCPv4; StaticIpConfig disables it
    static constexpr bool             enableDhcpv6 = true;
};
```

and observes the result through the host context, in its main loop:

```cpp
if(!haveIp && eth.host.hasIp()) {
    haveIp = true;
    UC_LOG_D("DHCP lease: {}", eth.host.ip);
    eth.joinMulticast(Kvasir::Net::Ipv4Address{"239.6.7.8"});
}
```

A host that serves the network itself must not also solicit a lease. `Cyw43Raw::startAp`
does exactly this when the AP comes up:

```cpp
stack.dhcpClient.enabled = false;   // we ARE the server here
stack.dhcpv6.enabled     = false;
```

The codec is reusable on its own — [`DhcpServer`](DhcpServer.md) parses client requests with
the same `Dhcpv4Options` cursor and the same `DHCPOptions`/`Opcode`/`magicCookie` constants.

## Invariants & gotchas

* **What is not taken is counted.** A reply that is not from port 67, an acknowledgement of
  a renewal from another address than the server's, or one that names a server other than the
  one asked: `dhcp_replies_rejected`. An acknowledgement without a usable address and
  mask: `dhcp_leases_refused`. From outside, an address server that is not believed looks
  like a network without one - these two say which it is.

* **The `Dhcp` struct is the wire format.** Its members are laid out so that no padding is
  inserted (368 bytes, 4-byte alignment) and it is written to the socket by value. Reordering
  a member, or changing a type's size, silently corrupts every message.
* **Little-endian host assumed.** `magicCookie` is spelled `0x63538263` — the byte-swapped
  form of 0x63825363 — and `xid` is compared as raw memory, not converted. Both only work on
  a little-endian target.
* The client sends with the BOOTP broadcast flag set (`Flags::Broadcast`), so servers reply
  to 255.255.255.255 and the reply is accepted before an address exists.
* The address in an OFFER/ACK arrives through `OptionFields::RequestedIPAddress`, not through
  an actual option 50 — `dhcpParse` synthesises it from the header's `yiaddr` field. Do not
  read it as "the client asked for this".
* **A lease needs no router.** Option 3 is one a server may send (RFC 2131 section 4.3.1, table
  3), and one on a network that leads nowhere leaves it out, or names 0.0.0.0. The lease is taken
  with `host.gateway` unspecified - the gateway of the lease before goes, with a renewal too -,
  and what is off the link is refused (`ip_no_route`), the resolver's questions to a server
  there included (`testALeaseWithoutARouterIsTaken`).
* **It needs a subnet mask**, although option 1 is as optional. Without one the client cannot tell
  which addresses are on its link: guessed too wide, it asks ARP for hosts behind the router;
  too narrow, it needs a router for its neighbours, and none may be there. Nor can it see that the
  address offered is the network's own or its broadcast address. A server that omits it leaves the
  client looping through DISCOVER.
* Replies are read in place from the pool packet they arrived in; nothing is copied into a
  receive buffer. The client advertises a 576-byte maximum message size.
* `enabled = false` freezes the machine wherever it stands; it does not release the socket or
  the current lease. `restart()` is what a move to a different network needs: it forgets the
  lease, takes its address off the host and remembers it, so the next cycle asks for it back
  first.

## Known limitations

* A changed point of attachment (`NetStack::attachmentChanged`, a wireless station that roamed) is
  answered with `confirm(now)`: the renewal of RFC 2131 section 4.4.5 begun at once instead of at
  T1 - a unicast REQUEST to the granting server, the address kept meanwhile; a NAK sends the client
  back to INIT, silence leads to REBINDING at T2. It is not RFC 4436's test of the router's
  reachability, and it does nothing while no lease is held. A renewal or rebinding in a long
  wait starts over at once, as on a new attachment; in its first copies (seconds apart) it goes
  on as it is.
* No RELEASE, on shutdown or otherwise.
* No lease persistence across reset: INIT-REBOOT remembers the address only across
  `restart()`, in RAM.
* No client identifier (option 61 is defined but never sent), no vendor class, no FQDN
  option, and no support for relayed (giaddr) networks.
* One DNS server is taken from option 6, the first; see [Dns](Dns.md) for the fallback.
* A lease extended by an ACK to a late copy of its exchange counts from the first copy: it is
  given up early by at most the time the exchange had run (up to T2 - T1 for a renewal), never
  late. A server that answers a late copy with a lease shorter than that has the address
  withdrawn by its own ACK, and the client starts over.
* An ACK without a server identifier (option 54) that came through a relay agent outside
  REQUESTING makes the relay the lease's server: the next renewal is unicast to it, the
  server's answer comes from another address and is refused, and the client recovers at T2's
  broadcast.
* RENEWING and REBINDING repeat a lost frame on section 4.1's doubling before section 4.4.5's
  half of the time left takes over (*Retransmission, state by state*): a lease of a day whose
  server is gone costs 27 REQUESTs before it ends, where section 4.4.5 read alone would send
  about twenty.
* No attempt cap: a network without a server gets a DISCOVER at most every 64 s ±1 s,
  indefinitely (the backoff's ceiling) - and, where the link driver renews its attachment on the
  client's verdict (above), a new attachment with a DISCOVER at once every 4 minutes at most.
* A lease that is held is asked for only when the driver says the station is attached anew. An
  attachment that stops bringing broadcast while it stands is not noticed before the lease
  runs out; nor is one of a station with a static address, which has no exchange to ask with.
  And the question ends at T1: a lease whose T1 is nearer than the window (a lease of under a
  minute) is not watched.
* A server that does not acknowledge the INIT-REBOOT REQUEST for a lease it gave - one that is
  down while the network stands, or one that ignores the request - costs a station that was
  attached anew one more attachment per window (every 4 minutes at most, about a second without
  the link each) until a reply is the client's again; the ACK of the renewal at T1 is one. A
  server that answers with a NAK - one that lost its leases - costs the address at once, as
  RFC 2131 has it.
* The replies are asked for by broadcast, always. A client that could take a unicast reply before
  it has an address (RFC 2131 section 4.1 lets it clear the flag) would get its address on an
  attachment that brings it no broadcast, and be unreachable there all the same.

## See also

* [Dhcpv6Client](Dhcpv6Client.md) — the IPv6 counterpart, installed into `host.v6Dhcp`.
* [DhcpServer](DhcpServer.md) — the server side, sharing this header's wire format.
* [Drivers](Drivers.md) — where `openUdp`, `host` and `serviceSlow` come from.
* [Tlv](Tlv.md) — the shared option cursor and writer.
* [Udp](Udp.md) — the socket and the `udpSendBroadcast` helper.

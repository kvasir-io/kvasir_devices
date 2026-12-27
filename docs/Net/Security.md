# Security

What this stack defends against, how, and what it still does not.

A microcontroller on a network is reachable by everyone who can reach the
network, and it has no operating system underneath to absorb hostile traffic
for it. Every defence here exists because the naive implementation of the same
code has a concrete, demonstrated failure - most of them found by pointing an
existing attack tool at the device and watching what happened.

## Threat model

Assumed: an attacker who can send arbitrary packets to the device, can forge
source addresses, and may be on the same link or anywhere on the internet.
Not assumed: an attacker who can read our traffic (that is a different problem,
solved by encryption, which this stack does not provide) or who has physical
access.

The properties worth protecting, in order:

1. **Availability.** The device must keep serving. It has a fixed, small
   connection pool and no ability to allocate its way out of trouble, so
   resource exhaustion is the most dangerous class of attack by far.
2. **Integrity of established sessions.** An off-path attacker must not be
   able to kill or inject into a connection they cannot observe.
3. **Not being useful to an attacker.** The device must not become an
   amplifier, a reflector, or a source of information about other hosts.

## Resource exhaustion

| Attack | Defence | Where |
|---|---|---|
| Half-open connections never completed | A SYN takes a listen-backlog entry, not a connection slot (`tcp.backlog`, RFC 4987 section 3.5); a full backlog drops its oldest half-open for the new SYN (`tcp_half_open_recycled`), or the new SYN while every half-open sent its last SYN-ACK less than `tcpRtoMin` ago (`tcp_syns_backlog_full`); a slot is taken when the handshake completes ([Tcp](Tcp.md#the-listen-backlog)) | `TcpBacklog::take`, `Tcp::promote`, `Tcp::toClosed` |
| Peer completes a handshake, then goes silent | Keepalive probes; the slot is reclaimed after `tcpKeepaliveProbes` unanswered ones | `Tcp::keepalive` |
| Neighbour cache flooded with addresses nobody uses | An unsolicited announcement may not create an entry | `NeighborCache::learn` |
| Packet pool drained by fragments that never complete | Reassembly has a deadline (`ipReassembly`) and at most `ipReassemblyContexts` datagrams in flight per family; a new one evicts the oldest | `IpReassemblerFor::reassemble` |
| Sends to unresolved addresses turned into a broadcast storm | One ARP request / Neighbor Solicitation per address per `arpRequestRetry` / `ndpRetry` (RFC 1122 section 2.3.2.1, RFC 4861 section 7.2.2), at most `arpPending` / `ndpPending` new addresses per interval | `NeighborCache::solicit` |

The connection-slot leak is the one that actually bit: `used` on a connection
slot means "the application holds a handle", and inbound connections set it on
the first SYN - long before the application can possibly hold anything. A
connection that died before being accepted therefore had no owner and no one
who could release it, so roughly twenty unanswered half-opens permanently
stopped the device from answering SYNs. See the `used` invariant in
[Tcp](Tcp.md#invariants--gotchas). Since half-opens wait in the backlog, a SYN
flood does not reach the pool at all.

## Blind attacks on established connections

An off-path attacker cannot see a connection's sequence numbers, so everything
turns on how much guessing the stack makes them do.

- **Initial sequence numbers** are RFC 6528 section 3's `ISN = M + F(4-tuple,
  secretkey)` ([Isn](../../src/kvasir/Net/Isn.hpp)): M the 4 us timer, F
  SipHash-2-4, a keyed PRF, under a 128-bit key ("Key lengths of 128 bits
  should be adequate"), checked against the reference implementation's vectors
  (`test/net/test_isn_ephemeral.cpp`). The naive `now * constant` looks random
  in a capture and is invertible from two samples, which hands the attacker
  every future ISN. The same key and PRF give the timestamp offsets, ephemeral
  ports, the DNS, DHCP and DHCPv6 transaction ids and the fragment
  Identifications (`keyedPermutation16`), each from its own message.
  The key is a constructor argument of `NetStack` (and of every driver and
  `Node`), so no stack runs unkeyed; it must come from real entropy - see
  [EntropyPool](../../src/kvasir/Net/EntropyPool.hpp). A constant key makes the
  whole construction decorative.
- **Resets** follow RFC 5961: only a RST at exactly `rcvNxt` resets the
  connection. One anywhere else in the window earns a challenge ACK, which
  only an on-path attacker can act on - the window as Linux's tcp_sequence has
  it (`Tcp::resetInWindow`): from `rcvWup` to `rcvNxt` + the receive window, both
  ends in, where RFC 5961 section 3.2 drops one at the right edge or behind
  `rcvNxt`. A sender off the path gains nothing to reset by: the challenge goes to
  the peer, under the connection's limit. Accepting any in-window RST - the
  obvious reading of RFC 793 - turns "guess one of four billion" into "guess
  one of sixty-five thousand". One more number resets, as in Linux
  (tcp_validate_incoming): while SACK is agreed and data waits beyond `rcvNxt`, the
  right edge of the right-most SACK block (`Tcp::atRightmostSackEdge`; one past the
  peer's FIN where that is kept with the block, as Linux counts it) - a deviation
  from section 3.2, which names `rcvNxt` alone. A sender that gives up numbers its
  reset at the highest it sent, and a receiver that SACKed all of that but a hole
  has that number there, not at `rcvNxt`; out of room, at the window's right edge,
  where the reset was dropped and the receiver's side stayed open until its own
  retransmission limit. What an attacker off the path gains: a second exact number
  to hit, of the same kind as `rcvNxt` - it moves with the peer's data, lies no
  further than the window's right edge (beyond it a reset is ignored as before) and
  exists only while out-of-order data is held, so a blind guess hits one of two
  numbers in the 2^32 instead of one, and only then. The reset an active open sends for an
  acknowledgement that is not for its SYN (RFC 9293 section 3.10.7.3) is one a
  segment and draws on the budget of the reset for no connection
  (`tcpResetRate`), as FreeBSD's tcp_dropwithreset takes each: whoever sees the
  SYN can make the stack answer.
- **SYNs on a synchronized connection** get a challenge ACK rather than a
  teardown (RFC 5961 section 4) - and so does a SYN alone in SYN-RECEIVED of a
  simultaneous open, which RFC 9293 section 3.10.7.4 (fourth step) handles as in
  a synchronized state; one at another ISS used to be dropped unanswered.
- **Nothing of a segment outside the receive window is used** (RFC 9293 section
  3.10.7.4, first step): it is answered with an ACK and dropped - its acknowledgement,
  its window and its timestamp with it. Taken first, the acknowledgement of a segment
  from anywhere in the sequence space moved SND.UNA over data the peer never had and
  set the send window: a sender knowing the four-tuple had to guess an acknowledgement
  within a window of SND.UNA, nothing of RCV.NXT. The answer to such a segment that
  carries nothing is limited to one a connection every 500 ms (as Linux's
  tcp_invalid_ratelimit), so two confused ends do not answer each other at line rate
  and a forger gets no frame for every one it sends. The third step of a handshake is
  asked the same before it establishes (Linux's tcp_check_req asks tcp_in_window first):
  an exact acknowledgement of the SYN-ACK from outside the window took a pool slot. Its
  answer is limited the same way, one a handshake every 500 ms (tcp_check_req answers
  under tcp_oow_rate_limited with the request's own last_oow_ack_time): unlimited, a
  sender who had seen the SYN-ACK drew a frame for every segment it sent.
- **A segment the connection does not take keeps nothing alive** (RFC 9293 section
  3.8.4: the keepalive counts silence from the peer): one outside the window, or one
  acknowledging what was never sent, no longer counts as the peer heard. A sender who
  knew only the four-tuple kept a dead peer's connection - and its pool slot - from the
  keepalive that reclaims it with one forged segment every few seconds.
- **A timestamp counts only from a segment in the window, with an acceptable
  acknowledgement** (RFC 7323 section 5.3, R2 before R3; RFC 5961 section 5.2):
  TS.Recent, the value PAWS judges every later segment by, is set only by a segment
  that reaches what was last acknowledged, and only once its acknowledgement is found
  acceptable - or by a repeat with an acceptable acknowledgement that starts at most
  one segment behind it (`Tcp::recordRepeat`), the same band. Taken from one 2^30
  behind it, a sender who knew only the four-tuple froze the connection with one
  random guess in four: PAWS dropped the peer's real segments as old; taken before
  the acknowledgement was judged, one that guessed RCV.NXT within a window did the
  same with an acknowledgement nobody sent.
- **Data needs an acceptable acknowledgement** (RFC 5961 section 5.2, RFC 9293 section
  3.10.7.4): a segment that acknowledges data never sent, or from more than a window
  ago, is dropped with everything it carries and answered with a challenge ACK. A
  sender who cannot see the connection has to guess both sequence numbers to put a
  byte into the stream. And a segment without the ACK bit is dropped (RFC 9293
  section 3.10.7.4, fifth step): taken, it put its octets in, closed the stream with
  a FIN or set TS.Recent with no acknowledgement to guess at all. Outside the window such
  a segment is answered like any other there (the first step comes before the fifth), where
  Linux drops it unanswered but in TIME-WAIT. It tells a sender off the path nothing: the acknowledgement
  goes to the peer, it spends the connection's own 500 ms and no budget the connections
  share, and a forger could draw the same one with the ACK bit set
  (`test_tcp_side_channel`: the attacker's connections are answered alike whether the
  segment it forged was answered or not).
- **Challenge ACKs are limited one connection at a time, and never from a
  budget the connections share.** A challenge ACK (RFC 5961 sections 3.2, 4.2
  and 5.2) is a reply a sender off the path triggers at will, so section 7
  asks for a throttle ("An implementation SHOULD include an ACK throttling
  mechanism", kept with "a timestamp and a counter"), and section 10 notes the
  reflector the challenges make of the stack - without amplification, "the
  attacker must generate a segment for each one that the victim will
  generate". The stack had one budget for all of its connections, ten a
  second, and a reply to an old timestamp (PAWS, RFC 7323 section 5.3) came out
  of it too. That is CVE-2016-5696 (Cao et al., "Off-Path TCP Exploits: Global
  Rate Limit Considered Dangerous", USENIX Security 2016): an attacker with a
  connection of its own spends the budget with challenges of its own, sends one
  forged segment into a connection it cannot see, and counts the challenges
  its own connection then draws - one fewer when the forged segment drew one,
  so its guess at the four-tuple, a sequence number in the window, an
  acknowledgement in range or a timestamp below TS.Recent was right. Now, as in
  Linux (tcp_send_challenge_ack: __tcp_oow_rate_limited with the socket's
  last_oow_ack_time; per-request in tcp_reqsk_send_challenge_ack), each
  connection and each handshake in the backlog answers at most one segment of
  the limited kind each `tcpOutOfWindowAckInterval` (500 ms, Linux's
  tcp_invalid_ratelimit): a challenge ACK, or the acknowledgement of a segment
  without octets or FIN (or with a SYN) that is not acceptable - one time for
  both, as Linux shares it, a handshake's too (tcp_check_req and
  tcp_reqsk_send_challenge_ack keep the request's last_oow_ack_time). What
  earns one is counted either way (`tcp_challenge_acks`,
  `tcp_challenge_acks_skipped`, `tcp_out_of_window_limited`). Octets buy a
  challenge nothing; the acknowledgement owed to octets or a FIN outside the
  window always goes, as Linux's tcp_oow_rate_limited answers them - unless
  they ride on a SYN.

  Section 7 is met per connection: the throttle is a timestamp (the
  connection's last answer) and a count (one), and the interval is the trait -
  "The values for both the time and number of ACKs SHOULD be tunable" holds
  for the time only: the number is one, Linux's, and a count to tune would be a
  counter in every connection for an answer the peer needs once. Section 10's
  reflector is bounded by the sizing: a forged segment draws at most one
  frame, an acknowledgement without data, and the whole stack at most
  (`tcpConnections` + `tcpBacklog`) of them an interval - a ceiling no sender
  moves, and one that tells no connection's answers to another. No stack-wide
  limit is added on top: Linux's tcp_challenge_ack_limit is off by default
  (INT_MAX, tcp_sk_init; "can allow some side channel attacks and probably
  should not be enabled", ip-sysctl.rst since commit 79e3602caa6f), and in any
  form an attacker's own connections can spend - as the side-channel test's
  three do - the count it leaves is the channel again
  (`test/net/test_tcp_side_channel.cpp`, one attack for each kind: a reset, a
  SYN, an unacceptable acknowledgement, a timestamp).
- **What PAWS refuses is answered as Linux answers it** (tcp_validate_incoming):
  a SYN with a challenge ACK, an acknowledgement alone from behind RCV.NXT not
  at all ("Old ACK are common ... do not send a dupack" - where RFC 7323
  section 5.3, R1, asks for an acknowledgement in reply to every one),
  anything else with the acknowledgement owed a segment that is not
  acceptable, under the same limit - never from a budget the connections share.

- **A reset is never judged by its timestamp, a handshake's neither** (RFC 7323 section
  5.2): a forged one needs RCV.NXT exactly, as before, and the TSval adds no guess - on a
  handshake Linux asks it too. Nor does a SYN or SYN-ACK with TSval 0 give PAWS anything to
  judge by until the next segment is taken (Linux's tcp_paws_check): that one still needs
  the window and an acceptable acknowledgement.

## Not being useful to an attacker

- **No echo reply to broadcast or multicast destinations.** One forged echo
  request to a broadcast address makes every host that answers pile onto the
  spoofed source. Unicast echo is rate limited for the same reason.
- **Nothing to or for the unspecified address.** Nothing is for 0.0.0.0 or `::`
  (`Ipv4Layer::isForUs`, `Ipv6Layer::isForUs`, `HostContext::isOurUnicast`):
  while the host had no address they compared equal to its own, and such a
  packet reached sockets, took handshakes and was answered. Nor is `::` or a
  group taken from a DHCPv6 server as an address
  ([Dhcpv6Client](Dhcpv6Client.md)): held, `::` was ours too. No echo reply,
  Port Unreachable or Parameter Problem answers a source of 0.0.0.0 or `::`:
  through the gateway or the router it left to the unspecified address, which
  RFC 1122 section 3.2.1.3 (a) and RFC 4291 section 2.5.2 forbid as a
  destination. The IP layers take nothing from it but address configuration:
  0.0.0.0 only to the limited broadcast, a group in 224.0.0.0/24 or as IGMP
  (`Ipv4Layer::fromNowhereAllowed`, Linux's ip_route_input_slow and
  ip_mc_validate_source), `::` only to a group (`Ipv6Layer::receive`: DAD,
  MLD, Router Solicitations) - the rest is a martian. An echo from `::` to a
  group is taken and not answered. An answer the IP layer would refuse - no
  address of ours, no route - spends no token of its budget and is not counted
  sent ([Icmp](Icmp.md), [Tcp](Tcp.md)). Left: a UDP application that answers
  a broadcast or a group's datagram from the unspecified address still can
  send to 0.0.0.0 or `::`; the layers refuse no unspecified destination.
- **Martian source filtering.** Packets sourced from our own address, from
  loopback, or from a multicast/broadcast address are dropped on arrival
  (`Ipv4Layer::plausibleSource`, `Ipv6Layer::plausibleSource`), and so is one
  from the unspecified address that is not address configuration (above). A multicast
  source in particular means our reply fans out to a group.
- **No source routing, no Routing header** - neither followed nor offered to an
  application, so none of RFC 9293's source-route rules for TCP is there
  (MUST-51, MUST-52, MUST-53). An IPv4 datagram with a Loose or
  Strict Source Route option is dropped (RFC 7126 sections 4.3.5, 4.4.5;
  `ipv4_source_routed`), and an IPv6 Routing header with segments left - the
  RH0 amplifier of RFC 5095, or any other type - is refused with a Parameter
  Problem (`ipv6_ext_headers_refused`). Followed, either would bounce a
  packet through hosts of the sender's choosing in our name.
- **ICMPv6 errors are sent only where RFC 4443 section 2.4(e) allows.** The
  Parameter Problem for a refused extension header or an unknown next header
  never answers a multicast destination, a link-layer multicast or broadcast
  frame, an ICMPv6 error or a source of `::`, and draws on the same error
  budget as the Port Unreachable (`icmpErrorRate`). The Port Unreachable of
  either family does not answer a datagram that came in a frame to a group or
  the broadcast MAC either, whatever IP address it carries (RFC 1122 section
  3.2.2, RFC 1812 section 4.3.2.7, RFC 4443 section 2.4(e.4), (e.5);
  `L3::sendPortUnreachable`).
- **The IPv4 Identification field is zero** for datagrams we will not fragment
  (RFC 6864 allows this, since the field is meaningless for them). The obvious
  global counter leaks: it increments once per packet sent *to anyone*, which
  lets an attacker count our traffic to third parties and use the device as an
  idle-scan reflector to port-scan someone else in our name. nmap reports the
  difference as `TI=I` versus `TI=Z`.
- **The IPv6 fragment Identification is no counter** either: the count of fragmented
  datagrams through two keyed permutations, one per half (`Ipv6Layer::fragmentIdentification`,
  `keyedPermutation16`). The low 16 bits - all a stateless translator passes on to an IPv4
  host (RFC 7739 section 4, RFC 7915 section 5.1.1) - are the IPv4 layer's permutation of the
  count's low 16 bits under a tweak of their own, so they never repeat within 2^16 datagrams
  in a row; the high 16 bits are the count's cycle through a permutation its place selects,
  so the whole never repeats within 2^32. Neither half can be predicted without the key. The
  counter from zero it replaced could be guessed by an off-path host, which could then forge
  a fragment into the reassembly of ours (RFC 7739 section 3), and two values seen by one
  destination said how much we had sent to others in between. A keyed offset per destination
  over one shared counter would have kept that second leak; the keyed 32-bit permutation
  after it repeated its low 16 bits within a few hundred datagrams. Left, as with IPv4: a host
  that has received a whole cycle of 65536 in order - natively or through a translator - knows
  the low halves of the next, so it can count what we fragmented for others between two of its
  own (modulo 2^16) and predict the 16 bits a translated host sees; a natively reached host's
  full 32 bits still need the high half.

## Link-local trust

- **Neighbour cache updates.** An announcement nobody asked for may refresh an
  entry that already holds the same hardware address, but may neither create a
  new entry nor move an existing one to a different address. Moving it is the
  whole of ARP/NDP spoofing: one packet redirects everything the device sends
  to that peer. A neighbour that genuinely moved becomes reachable again when
  the entry expires and we ask for ourselves.
- **NDP hop limit.** Every Neighbor Discovery message must arrive with a hop
  limit of 255 (RFC 4861 section 7.1.1). Routers decrement, so 255 is the only
  available proof that the sender is on our link - and nothing in NDP is
  authenticated. Without the check, an attacker anywhere on the internet can
  solicit us, advertise themselves as a neighbour, or send us router
  advertisements.

### Router advertisements

**Accepted from any router on the link.** An RA must come from a link-local
source with hop limit 255 (RFC 4861 section 6.1.2), and its prefixes pass the
checks of RFC 4862 section 5.5.3 (no link-local or multicast prefix, a
preferred lifetime within the valid one, the two-hour rule against a forged
shortening). Nothing checks *who* sent it: there is no SEND (RFC 3971) and no
list of allowed routers. What that lets any host on the link do:

- **become the default router** - every off-link IPv6 packet goes to it, to be
  read, altered or dropped;
- **plant prefixes**, so the device configures addresses of the attacker's
  choosing (until `slaacAddresses` is full, which also keeps a real prefix out
  until those expire);
- **withdraw the real router**: an RA with Router Lifetime zero from the
  router's own link-local address, which the attacker can send as well as the
  router can.

The mitigation belongs to the network: **RA-Guard** (RFC 6105) on the switch,
forwarding RAs only from the port the router is on. It has to be an RA-Guard
that follows RFC 7113: this host accepts an RA behind IPv6 extension headers,
one of the two ways a simple RA-Guard is evaded (RFC 7113 section 2). The other,
an RA (or any other Neighbor Discovery message) in a packet with a Fragment
header, it ignores, as RFC 6980 section 5 requires (`nd_fragmented_ignored`). On a link
with no IPv6 router at all, the same RA-Guard rule (no port may send RAs) is the
whole protection.

## The admin port

[LineCommandServer](LineCommandServer.md) answers questions and, through its
handlers, sets things. It is off unless the traits switch it on
(`adminServer`), and then bounded before a handler sees a line: a source that is
neither link-local (fe80::/10, 169.254/16) nor in the firmware's configured
prefixes is reset unread (`admin_sessions_refused`); admitted sources get
`adminSessionRate` sessions a second (`admin_sessions_rate_limited`), and a refused
source draws nothing from that budget; with a token set, the first line must be
it, compared in constant time (`admin_token_failures`). The token and the
prefixes are the firmware's configuration, never the library's. The token is
clear text on the wire - it keeps passers-by out, not someone who can watch the
link.

## Configuration

Every knob is in [NetTraits](NetTraits.md):

| Trait | Default | Controls |
|---|---|---|
| `tcpOutOfWindowAckInterval` | 500 ms | one RFC 5961 challenge ACK, or acknowledgement of a segment that is not acceptable and carries no octet or FIN (or a SYN), a connection (and a handshake) in this time |
| `icmpReplyRate` | 50 / s | echo reply budget |
| `icmpErrorRate` | 20 / s | ICMP / ICMPv6 error budget: Port Unreachable, Parameter Problem |
| `arpRequestRetry`, `ndpRetry` | 1000 ms | retry interval, and the shortest gap between two requests for one address |
| `tcpKeepaliveIdle` | 30000 ms | silence before probing (0 disables) |
| `tcpKeepaliveInterval` | 5000 ms | gap between probes |
| `tcpKeepaliveProbes` | 4 | unanswered probes before giving up |
| `neighborUnsolicitedMayCreate` | false | restore the permissive cache behaviour |
| `adminServer` | false | whether a `LineCommandServer` may be built at all |
| `adminSessionRate` | 10 / s | admin sessions accepted from admitted sources |

## What is still open

Honest list; none of these are hidden behind a "future work" euphemism.

- **No encryption or authentication of any kind.** Anyone who can read the
  wire reads everything. TLS and DTLS are out of scope for this stack by
  design.
- **The rest is in [Readiness](Readiness.md#what-is-not-there)**, the one list
  of what is not there: a key that never changes, the short TIME-WAIT, the unread
  options inside IPv6 extension headers, no SYN cookies, the command port's
  clear-text token, the shared reassembly pool, rogue router advertisements.
- **Whether a four-tuple has a connection still shows, through two things the
  connections share** - not its sequence numbers, its window or TS.Recent.
  The reset for a segment to no connection comes out of one budget
  (`tcpResetRate`, as FreeBSD's badport_bandlim; Linux's tcp_v4_send_reset
  has none): a forged acknowledgement draws a reset from it when its
  four-tuple has no connection and the connection's own answer when it has,
  and so does a segment without ACK or SYN to a client's ephemeral port, which
  a connection in SYN-SENT drops unanswered - an attacker who spends the
  budget with resets of its own and counts them learns which. FreeBSD charges
  the budget for each challenge too (tcp_challenge_ack_check), which evens that
  out and leaks instead, through the same count, whether a forged reset landed
  in the window. And the listen backlog: a forged SYN to a port that listens
  makes a half-open when its four-tuple has no connection - the oldest
  half-open gives way when the backlog is full - and draws the connection's
  challenge ACK when it has, so an attacker who fills the backlog with
  handshakes of its own and then completes the oldest learns the same with no
  budget in the way: taking `tcpResetRate` out, as Linux has none, would not
  close it on a port that listens (Linux's request queue gives nothing up;
  full, it answers with a SYN cookie or drops the SYN - tcp_conn_request).
  Both left as they are.
- **The counters say what a forged segment hit.** `tcp_challenge_acks`,
  `tcp_challenge_acks_skipped`, `tcp_rst_ignored`, `tcp_paws_dropped`,
  `tcp_out_of_window_limited` and their neighbours count, stack-wide, exactly
  which guesses landed in some connection's window: a firmware that serves the
  counter table to whoever asks over the network gives an off-path sender the
  answer the per-connection limit keeps off the wire. Serve them only to
  sources that may know. Nor is the time an answer takes uniform: a forged
  segment that drew an answer put a frame on the link ahead of whatever the
  attacker's own segment right behind it is answered with.
- **On-path attackers are not addressed at all.** Everything above raises the
  bar for someone who cannot see the traffic. Someone who can, wins.
- **Entropy quality is the application's problem.** The stack cannot check
  whether what it was handed is unpredictable.

## Testing

Attacks are tested at two levels, and both matter:

- `test/net/test_net_security.cpp` - deterministic, one test
  per attack, asserting the exact state-machine outcome.
- on the device, from a host's raw sockets - the same attacks against real
  hardware, plus third-party suites (nmap OS detection, THC-IPv6
  `implementation6` and `fragmentation6`). See [Testing](Testing.md) for how
  the device suites relate to the host checks.

The external suites earned their place: `implementation6` found both the NDP
hop-limit gap and the IPv6 multicast-source gap, and nmap's fingerprint found
the IP ID leak and an RFC 793 deviation - four real issues that the tests
written from the inside had all missed.

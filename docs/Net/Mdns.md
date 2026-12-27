# Mdns.hpp

## Purpose

Answers `<hostname>.local` on the local link with no DNS server anywhere — the
mechanism behind `ping mydevice.local`. RFC 6762.

Mostly reuse: mDNS is DNS on a multicast group, so
[DnsMessage](../../src/kvasir/Net/DnsMessage.hpp) already provides the name
codec and, more importantly, the compression-pointer defences that are the
dangerous part of parsing DNS. That parser is fuzzed (`fuzz_dns`), and a
responder needs those defences more than a client does: it reads bytes from
*everyone* on the link, not from a server it chose.

## Using it

```cpp
Kvasir::Net::MdnsResponder<Eth::Stack, Clock, Eth::Traits> mdns{eth.stack};

if(mdns.start(NetCfg::hostname)) { /* asks for <hostname>.local */ }

// in the poll loop
mdns.service(tick);
if(mdns.established()) { /* mdns.name() is ours: <hostname>.local - or <hostname>-2.local, ... */ }
if(mdns.conflictDetected()) { /* somebody else had, or claimed, a name of ours */ }
```

It needs one UDP socket, held for the life of the device — a responder that
released its socket would stop answering, which is the one thing it exists to
do — and a slot in each of the stack's group tables (four per family) for
224.0.0.251 and ff02::fb, given back by `stop()`.

## What it does

- **Serves both `.local` zones** (section 20: "each physical link may have
  *two* unrelated ".local." zones, one for IPv4 and one for IPv6"). `start()`
  joins 224.0.0.251 and ff02::fb; probes, announcements and the goodbye go to
  each zone the host has an address for - the IPv4 one from our IPv4 address,
  the IPv6 one from the link-local address, the source of anything sent to a
  link-scope group (RFC 6724 rule 2) - as the same message. An answer goes to
  the zone its query came in (or, unicast, to its querier), and the second
  between two multicasts (section 6: "on that particular interface") is kept
  in each zone: an `Instant` per zone. With the link-local address alone - no
  lease, an access point that hands out none - the IPv6 zone serves the name,
  and `HostServices` starts mDNS on it. A join made before the link-local
  address exists is reported once it does (`Slaac`, RFC 3590 section 4: "Once
  a valid link-local address is available, a node SHOULD generate new MLD
  Report messages for all multicast addresses joined on the interface");
  `stop()` leaves both groups (an IGMP Leave Group, an MLD Done).
- **Asks for its name before it uses it** (RFC 6762 section 8.1): after a random
  delay of up to 250 ms, three probes 250 ms apart - a query for the name with
  type ANY and the unicast-answer bit, every address record it would use (the
  A record and the whole AAAA RRSet, section 8.2: "the Authority Section must
  contain *all* the records") in the Authority Section - and 250 ms more. Until
  then the name is not answered for, and `established()` is false. Without an
  address to send from in either zone - no IPv4 one, no link-local one -
  none is sent (not from 0.0.0.0, RFC 1122 section 3.2.1.3 (a); not from ::,
  RFC 4291 section 2.5.2), and the probing waits for an address: a probe that
  did not leave asked nobody, and the name is not taken unasked. The same for one
  the link refuses in a zone (`udp_send_refused`, `packet_pool_exhausted`): it is
  no probe there, and is offered again after a millisecond, in that zone alone;
  meanwhile the next free place is kept for it (TxStagingRing.md). The 250 ms to
  the next probe begin when every zone has taken this one, and an objection to
  the copy that did leave is heard. An announcement goes the same way.
- **Asks for its name in a zone that opens** (sections 8 and 20): a lease after
  the link-local address, the link-local address back after its own test. The
  name is ours in the other zone, which keeps it and is answered and announced
  in meanwhile; the new zone gets three probes of its own, its own tie and
  conflict, and is not answered in until they are over - then the name is
  announced in both. A zone that opens while the name is still being asked for
  starts the probing over, so that each zone hears all three probes.
- **Takes another name when somebody has it**: any answer for the name during
  the probing means `<host>-2.local`, then `-3`, ... (`name()`,
  `mdns_conflicts`, `mdns_renames`), each asked for in turn - and after fifteen
  conflicts within ten seconds only five seconds later, so that a
  misconfigured link is not flooded.
- **Breaks a tie with another prober** (section 8.2): two hosts asking for one
  name at once see each other's probes and no answer. The data in the
  Authority Sections decides - both lists sorted, compared record by record
  (class, type, then the data octet by octet), the later one wins and a list
  that runs out first loses (section 8.2.1); ours is the A record and every
  address of the AAAA RRSet. The loser waits a second and asks again, and by
  then the winner answers. The same data on both sides is no conflict.
- **Announces twice once the name is its own**, a second apart (section 8.3).
  The second covers the first being lost, which on a multicast link is not
  unlikely. An announcement multicasts the records as an answer does, so the
  one-a-second rule below holds for it both ways: no multicast answer within a
  second of an announcement, and an announcement waits for the second after a
  multicast answer.
- **Announces again when an address changes** (section 8.4: "if any of a
  host's IP addresses change, it MUST re-announce those address records"),
  twice a second apart, without probing. Nobody reports a change: the address
  is written in some twenty places, by the drivers, the lease, SLAAC, DHCPv6 and
  the application. So the responder looks, every `mdns::addressLook` (100 ms),
  and compares a 20-octet print of the addresses - the IPv4 one and the IPv6
  ones of the AAAA RRSet XORed into one - with the one of its last
  announcement. An address that goes and comes back between two looks leaves
  the records as they were announced, and nothing is sent. Answers carry the
  addresses of their own moment. While the name is asked for - in every zone,
  or in one that opened (a lease: a new address and a new zone at once) - the
  announcement that ends the probing carries the change, and none comes
  before it.
- **Asks for its name again after a link change** (section 8: the probing and
  the announcing are owed on a "Link Change" event). `linkChanged()` starts the
  probing over for the name in use; `HostServices::reset()` calls it on the
  first pass with the link back.
- **Corrects another host's short copy of our record** (section 6.6): a
  response from another host - a proxy - with a record of ours, the same data,
  and less than half the TTL (a goodbye among them) is answered by one more
  announcement, since queriers "would use the TTL given by B".
- **Answers A and AAAA queries** for its own name, and `ANY` (QTYPE 255)
  queries - in class IN, and in class ANY (255), which section 6 matches
  against every class and section 6.5 answers with all records. The AAAA
  RRSet is every IPv6 address valid on the interface (sections 6.2, 10.2): the
  link-local one beside the global ones, a deprecated SLAAC address (still
  valid, RFC 4862 section 5.5.4) and the DHCPv6 one, never one still under
  duplicate address detection. A querier on the link can use the link-local
  one; one that has a routable address of its own picks the other.
- **Puts the other address family beside an address answer** (section 6.2):
  an A answer carries the AAAA records in the Additional Section, an AAAA
  answer the A record - and where the device has no address of that family,
  the NSEC record that says so.
- **Answers a type it has no record of with an NSEC record** (section 6.1):
  a TXT question for the host name, an AAAA question while there is no IPv6
  address, an A question over IPv6 without an IPv4 address. The restricted
  form: our own name as the Next Domain Name, block 0, a bitmap of the types
  the name has (A, AAAA; never NSEC), TTL 120 like the record it stands for.
  Only with probing: section 6.1 lets a responder deny a type only for a name
  it "previously claimed unique ownership of ... using probe queries for rrtype
  "ANY"".
- **Does not repeat what the querier knows** (section 7.1): a record of ours
  in the query's Answer Section with at least half the TTL (60 s) is not
  answered, and does not come beside an answer either. The AAAA RRSet is held
  back only when every one of its records is known: a response with some of
  them carries all (section 10.2). A known record with other data, or less
  than half the TTL, is answered.
- **Compresses its names** (section 18.14): every owner after the first, and
  the NSEC's Next Domain Name, is a two-octet pointer to the first owner. To a
  legacy querier the NSEC's Next Domain Name goes uncompressed: for a
  conventional resolver it is unicast DNS, and RFC 4034 section 4.1.1 has "A
  sender MUST NOT use DNS name compression on the Next Domain Name field".
- **Honours the unicast-response bit** (section 5.4): a querier that sets the
  top bit of QCLASS gets a unicast reply instead of a multicast one - unless it
  is off our subnet, where section 11 has the answer multicast, since a
  unicast one "will probably be ignored". A legacy querier (section 6.7) is
  answered unicast all the same, to its address and port: it hears nothing
  else. Its answer is "a conventional unicast response": the query's ID, its
  RD bit and its Question Section octet for octet (behind a header of the same
  size, a compression pointer in it still points where it did), a TTL of at
  most ten seconds and no cache-flush bit. Every other answer has no question
  (section 6). The answer is written in the packet that is sent, its size
  computed first, so every Question Section that came fits; a pool without a
  packet that large counts `packet_pool_exhausted` and sends nothing.
- **Answers a query sent to its address by unicast** (section 5.5: "as it
  would for QU questions"), whatever the question's unicast-response bit.
- **Answers a probe within 250 ms** (section 6): the one-a-second rule for
  multicast answers holds "except in the one special case of answering probe
  queries" - a query with records in its Authority Section - where a responder
  "is only required to delay its transmission as necessary to ensure an
  interval of at least 250 ms since the last time the record was multicast".
  A probe from off our subnet is answered by multicast (above), and held back
  for the second it went unanswered. One within the 250 ms is not answered (and
  counted in `mdns_answers_limited`): its prober asks again 250 ms later.
- **Takes messages from the local link only** (sections 11 and 5.5): what is
  sent to 224.0.0.251 or ff02::fb is from the link whatever its source; what
  is sent to an address of ours only when its source is on our subnet - IPv4
  `(I & M) == (P & M)` with our address and mask, IPv6 an on-link prefix
  (`Ipv6Layer::onLink`, link-local included). Anything else, response or
  query, is ignored and counted (`mdns_off_link_ignored`): without it one
  unicast answer from any host that can route to us took our name, and one
  unicast probe a second held the probing back for ever.
- **Takes responses from port 5353 only** (section 6: implementations "MUST
  silently ignore any Multicast DNS responses they receive where the source
  UDP port is not 5353").
- **Takes a unicast response only within two seconds of a probe** (section 6:
  a querier "MUST only accept unicast responses if they answer a recently sent
  query (e.g., sent within the last two seconds) that explicitly requested
  unicast responses"). The probes are the only queries it sends, all asking
  for unicast answers; a response not sent to 224.0.0.251 or ff02::fb at any
  other time is ignored. Taken, one host of our subnet sent the name back to
  probing where no other host heard the claim.
- **Ignores a message with an OPCODE or a response code other than zero**
  (sections 18.3 and 18.11: such messages "MUST be silently ignored").
- **Sets the cache-flush bit** on its answers, so stale entries elsewhere are
  replaced rather than merged.
- **Uses a 120 second TTL** for host records, as section 10 specifies.
- **Goes back to asking on a conflict** (section 9): a record with our name,
  type and class but other data, in any response and any of its record
  sections - answers, authority, additional - sets `conflictDetected()` and
  resets the name to probing, which then decides who keeps it. The same record
  from another host (a proxy, an echo) is no conflict - for AAAA, any address
  of the RRSet; a host without IPv6 has no AAAA record to conflict. Questions
  in a response are stepped over (section 6: they "MUST be silently ignored");
  read as records, they hid the answers behind them.

## Staying quiet is most of the job

Every device on the link sees every query. A responder that answers for names
it does not own turns one lookup into a broadcast storm, so the silence rules
matter more than the answers:

- a query for another name → silence
- a query for a record type we have none of → the NSEC record that says so,
  not silence (section 6.1); without probing (`mdnsProbe = false`) → silence
- a query whose Answer Section already holds our answer with at least half the
  TTL → silence (section 7.1)
- a query in another class → silence
- our own multicast coming back to us (from our address) → dropped by the IP
  layer, which takes no datagram from an address of ours
  (`frames_dropped_martian`); a message from 0.0.0.0 is another host's and is
  judged like any other

Most of the tests in `test/net/test_mdns.cpp` assert that nothing was sent.

## The querier

`MdnsQuerier` looks a `.local` name up: RFC 6762 section 5.1's one-shot query,
the shape of [Dns](Dns.md)'s client - `resolve`/`status`/`address`/`release` on
a `DnsHandle`, and `lookup()` for the owning `DnsLookup`. It exists only when
`ServiceSizing::mdnsQueries` is above zero (lookups at once, default 0); then
`HostServices` runs one and hands it out as `mdnsResolver()`. With 0 nothing of
it is compiled in - `HostServices` holds an empty member in its place.

```cpp
// ServiceSizing services{.mdnsQueries = 2, ...};
auto lookup = node.host().mdnsResolver().lookup("printer.local");   // A; lookup(name, true): AAAA
// ... HostServices::service() runs it ...
if(lookup.resolved()) { use(*lookup.address()); }
```

- **Only names in `.local.`** (section 3): its last label, behind at least one
  other, compared without case. Any other name is refused (an invalid handle):
  a unicast DNS name goes to `DnsClient`, and a firmware that takes both kinds
  picks the resolver by `mdns::inLocal(name)`.
- **One-shot, from an ephemeral port** (section 5.1: a query "MUST NOT" leave
  from 5353 unless the querier implements section 5.2's full querying). A
  responder answers it by unicast to that port, with the query's ID and
  question repeated, TTL at most ten seconds and no cache-flush bit (section
  6.7). So the responder needs no share of port 5353 and nothing is cached.
  The socket is opened by the first lookup and closed once no lookup is left,
  results not yet collected included.
- **The query**: RFC 1035 section 4.1's header with a random ID (keyed with the
  stack's secret), flags zero (section 18: QR, OPCODE, AA, TC, RD, RCODE all
  zero), one question - the name, A or AAAA, class IN, the unicast-response
  bit clear. It goes to 224.0.0.251 with an IPv4 address of ours and to ff02::fb
  with an IPv6 link-local one (section 20: both zones); with neither the lookup
  waits for one, its clock running.
- **Asked again after a second, then two** (section 5.2: "the interval between
  the first two queries MUST be at least one second", then doubling), until
  three seconds have gone - "shortened to two or three seconds" (section 5.1);
  then the lookup ends as `timedOut`. Two queries per zone in all.
- **What answers.** A response from source port 5353 (section 6: any other
  "MUST" be ignored) that came from the link (section 11: sent to the group, or
  from our subnet or an on-link IPv6 prefix; otherwise `mdnsOffLinkIgnored`
  counts it), with QR set and OPCODE and RCODE zero (section 18), and the ID of
  a running lookup (section 18.1: a legacy answer repeats it). Its questions are
  stepped over; in any of its three sections a record of the name (without
  case), class IN with the cache-flush bit masked off (section 10.2), a TTL
  above zero (a goodbye is no answer, section 10.1) and the type asked for, 4
  or 16 octets long, resolves the lookup - an AAAA record beside an A answer
  (section 6.2) answers an AAAA lookup. An NSEC record of the name whose type
  bitmap (RFC 4034 section 4.1.2) lacks the type asked ends it as `noData`
  (section 6.1); a malformed bitmap denies nothing.
- **What an idle querier costs a pass: one test.** Its socket is open only while
  a lookup is; the pass with one open - reading answers, asking again, giving
  up - is out of line (`NET_COLD`, `Hot.hpp`). Inlined, it made
  `HostServices`' pass too large to be inlined into an application's loop, and
  a firmware that copies that loop to RAM ran the pass from flash.

## Known limitations

- **One name for both zones.** A conflict in either renames in both (section
  14: "In the event of a name conflict on *any* interface, a host should
  configure a new host name"), and a lost tie in a zone that opened delays its
  probes alone; there is no name per zone.
- **The join of 224.0.0.251 before an IPv4 address is not reported then.**
  `NetStack::joinMulticast` sends an IGMP Report only with an address of ours;
  a lease that comes after mDNS started on the link-local address is reported
  by the stack's minute re-report (`Traits::multicastRereport`). A snooping
  switch forwards 224.0.0.x to every port anyway (RFC 4541 section 2.1.2);
  ff02::fb is reported at once (above).
- **No DNS-SD** (`_http._tcp.local` PTR/SRV/TXT service enumeration). That is a
  separate layer and belongs with whatever service is being advertised. The
  querier asks for A and AAAA only: browsing collects many answers from many
  responders, which a lookup slot (a name and one address) does not hold.
- **The querier is one-shot only.** Section 5.2's continuous querying - from
  port 5353, with a cache, known-answer suppression (section 7.1) and the
  duplicate-question rule (section 7.3) - is not built; a lookup ends with its
  first answer, and nothing is remembered after it. A name whose records change
  is asked again by a new lookup.
- **A legacy answer is all the querier takes.** A responder that answers a
  one-shot query by multicast only (section 6.7 has it "MUST" answer by unicast)
  is not heard: the multicast goes to port 5353, where the querier does not
  listen.
- **Neither `DnsClient` nor `TcpClient` sends a `.local` name to the querier**:
  the caller picks (`mdns::inLocal`).
- **The querier does not find our own name**: the query our own multicast
  carries is dropped by the IP layer like every datagram from an address of
  ours (above), so the responder never hears it.
- **Probing can be left out** (`ServiceSizing::mdnsProbe = false`): the name is
  then announced at once, as it used to be, and a conflict is only the flag.
  With it, a start takes up to a second longer before the name answers.
- **The new name is the responder's alone.** `name()` says what it is; nothing
  else of the device (its DHCP host name, a service that advertises under the
  host name) follows a rename.
- **A lost tie is not remembered**: a host that loses every tie against a peer
  that never finishes probing would wait a second each time, for ever.
- **IP TTL and hop limit 64, not 255.** Section 11 asks for 255 on every
  response, for queriers of a 2004 draft that checked it; the stack has one TTL
  and one hop limit for all UDP (`Traits::ipv4DefaultTtl`,
  `Traits::ipv6HopLimit`, written in the hot path of every datagram), and
  nothing here checks a received one either - the RFC's own test is by
  address.
- **The truncated query's known answers are not waited for** (section 7.2):
  a query with the TC bit is answered at once from what it holds; the known
  answers in the messages that follow it suppress nothing.
- **An NSEC record of ours among the known answers is not matched**: only A
  and AAAA known answers suppress (section 7.1); a querier that lists our
  NSEC gets it again.
- **An address change is announced as often as it happens.** Section 8.4 has a
  host "SHOULD NOT update records more frequently than ten times per minute";
  the addresses are the network's, not the responder's, and a flapping one is
  bounded only by section 6's second between two multicasts.
- **A link change keeps a renamed name.** After `<host>-2.local` the probing
  of `linkChanged()` asks for `<host>-2.local` again, not for the host name it
  was configured with.
- **A goodbye the link refuses is lost**: `stop()` gives the port back at once, and
  nobody is left to repeat it. Section 10.1 makes it a SHOULD, and the records
  end with their TTL.
- **Goodbye only on `stop()`**, and only for a name that was announced. `stop()` sends the records with TTL 0 (RFC 6762
  section 10.1) so caches forget the name at once; a device that loses power
  or resets without calling it leaves the name cached for the 120 s TTL. The
  goodbye does not wait for section 6's second after the last multicast: the
  port goes with it.

## See also

[Dns](Dns.md), [Udp](Udp.md), [Security](Security.md), [HostServices](HostServices.md)

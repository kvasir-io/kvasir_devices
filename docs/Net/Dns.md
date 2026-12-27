# Dns.hpp / DnsMessage.hpp

## Purpose

A stub DNS resolver: it asks a configured recursive server and believes the
answer. It does not walk the delegation chain, which is what every ordinary
device does and what the DHCP-supplied server exists for.

## Why the security matters more than the parsing

A DNS response is an unauthenticated UDP datagram from an address anyone can
forge. Whoever answers first wins, so a stub resolver's safety rests entirely
on how hard the identifying fields are to guess:

| Field | Bits | Where it comes from |
|---|---|---|
| transaction ID | 16 | `keyedDraw`: SipHash-2-4 under the stack's key (Isn.hpp) |
| source port | 16 | `openEphemeralUdp` (see EphemeralPort.hpp) |

With a fixed source port only the transaction ID is unknown, and a flood of
guesses beats 16 bits in seconds - this is the 2008 Kaminsky result, and the
random source port is the fix the whole internet adopted. Both come from the
stack's 128-bit key, which `NetStack` takes at construction: a constant key
gives neither.

On top of the entropy, a response is refused unless it came from the server
address and port we asked, carries our transaction ID, and echoes our exact
question (name, type and class). Addresses are only taken from answers whose
owner name is the question or a CNAME we followed, so unrelated records in the
same packet cannot inject an address for a name we never asked about.

## The compression pointer problem

DNS names are compressed with backward pointers - effectively a tiny
instruction set that the parser executes on attacker-supplied input. Two ways
to get it wrong, both classic:

- a pointer that points at itself, or forwards, makes a naive decompressor
  loop forever;
- a label length that runs past the end of the message reads memory that is
  not ours.

`DnsReader::name` handles both by construction: pointers must strictly
decrease, jumps are capped at `dns::MaxJumps`, and every read is bounds-checked
against the whole message rather than the current record. There are tests for
each attack in `test/net/test_dns_sntp.cpp`, and `fuzz_dns` runs the reader
from every offset of arbitrary input (8.8M executions clean at the time of
writing).

`DnsReader::question()` and `DnsReader::record()` sit on top of it and return
the whole entry - `DnsQuestion{name, type, klass}` and
`DnsRecord{owner, type, klass, ttl, rdataPos, rdlength}` - so the four sites
that used to assemble one out of a `name()` and four `read<>()`s no longer do.
`record()` is where the `pos + rdlength > msg.size()` bound lives, written once
instead of at three call sites; `rdataPos` stays a position rather than a span
because following a CNAME needs a reader over the whole message.

## What a lookup ends as

| `DnsStatus` | the reply | cached |
|---|---|---|
| `resolved` | an A / AAAA record for the name, or for a CNAME it led to | for its TTL - behind CNAMEs the shortest TTL of the chain - at most `Traits::dnsMaxTtl` (TTL 0, or one with the top bit set: not at all, RFC 2181 section 8) |
| `notFound` | NXDOMAIN (RFC 2308 section 2.1): the name does not exist | for **every type** of the name (section 5), if the authority section has an SOA and the answer section is empty |
| `noData` | NOERROR, no address of this family (section 2.2): the name exists | for **this type**, if there is an SOA and no CNAME was followed |
| `truncated` | TC set (RFC 1035 section 4.1.1) and no answer over TCP either | never, and none of the truncated reply's records is used |
| `failed` | another RCODE, a referral (NS and no SOA in the authority section), a malformed address record | no |
| `timedOut` | nothing usable within `Traits::dnsRetries` | no |

**The negative cache** (RFC 2308 section 5) keeps a negative answer for the smaller of the
SOA record's TTL and its MINIMUM field (section 3; the SOA's fields, RFC 1035 section
3.3.13), capped by `Traits::dnsMaxNegativeTtl` (300 s; RFC 2308 asks for a tunable cap no
greater than the positive one, which `validateTraits` checks). A negative answer without an
SOA is not cached ("SHOULD NOT", section 5), nor one behind a CNAME: it is then about the
CNAME's target, not the name asked (sections 2.1, 2.2). A name error replaces any entry of
its name, of either type, and an address replaces a name error: "does not exist" and an
address for it never stand side by side. Entries share the `Traits::dnsCacheEntries` slots
with the addresses, and `flushCache()` on a link change drops both.

**A truncated reply** is not used. RFC 2181 section 9: a client "should ignore that
response, and query again, using a mechanism, such as a TCP connection, that will permit
larger replies" - the records that fitted may be a partial RRset, and believing them
resolves a name to a subset of its addresses. Two things keep it rare and harmless:

* **EDNS(0)** (RFC 6891). Every question carries an OPT record in its additional section -
  eleven octets: the root name, type 41, the class field holding the reply size this resolver
  takes over UDP (`ServiceSizing::dnsResponseBytes`, 1232: what fits an IPv6 packet of the
  minimum MTU), TTL and length zero. A server may then answer with up to that much instead
  of 512 octets. A reply is read in the packet it came in, so nothing here cuts it. A server
  that answers FORMERR - section 7's answer of one that does not know the record - is asked
  again at once without it, not at the cost of a try; a FORMERR to that is `failed`. With a
  size of 512 or less no record is sent.
* **TCP** (RFC 7766 section 5: a stub resolver "MUST support TCP"). A reply with TC set
  leaves the lookup pending, counted in `dns_truncated_replies`, and the question is asked
  again on a connection to the server that said so (`dns_tcp_queries`): one exchange at a
  time and one question a connection; the two octets of length and the message in one send
  (RFC 1035 section 4.2.2, RFC 7766 section 8); the reply read into a packet of the pool,
  held for the exchange only, and checked exactly as a datagram is - the id, the question,
  the same walk of the answers. Then the connection is given back and the stack closes it.
  A reply longer than that packet (about 1500 octets) is used as far as it was read: an
  answer if the record asked for is in that part.

The lookup ends `truncated` when the connection brings no answer either
(`dns_tcp_failures`): no packet or no connection to be had, the server refuses or closes
early, nothing within twice `dnsTimeout`, TC again, a reply that is not to the question.
While a question is on its connection it is not repeated over UDP - a repetition has a new
id, which the connection's reply would then not answer. `ServiceSizing::dnsOverTcp = false`
leaves the TCP path out (about 1.5 KiB of code): `truncated` is then the truncated reply
itself, at once.

## Using it

```cpp
Kvasir::Net::DnsClient<Eth::Stack, Clock, Eth::Traits> dns{eth.stack};
dns.start(Clock::now());
dns.setServer(Kvasir::Net::IpAddr{eth.stack.host.dnsServer});   // from DHCP

auto lookup = dns.lookup("example.com", Clock::now());   // a DnsLookup: owns its slot
// ... later, from the poll loop ...
dns.service(Clock::now());
if(lookup.done()) {
    if(auto const addr = lookup.address()) { use(*addr); }
    lookup.reset();   // or let it go out of scope - either gives the slot back
}
```

`DnsLookup` is the owning form of the handle API (`resolve`/`status`/`address`/`release`
on a `DnsHandle`), which is still there underneath for tests and for code that wants the
raw token. Prefer the lookup: every user of the raw API re-implemented the same small
state machine, and the one that forgot the `release` wedged the resolver for the rest of
the boot.

The API is poll-based, not callback-based: nothing is stored that could dangle,
and no callback fires from inside the stack. A handle carries a generation
counter, so a stale token cannot read a slot that has since been reused.

## Invariants & gotchas

- **A reply that is not taken is counted.** Not from a server that was asked, a question
  instead of a reply, one question too many or too few, another class, or to no question of
  ours (its id, its name, its type): `dns_replies_rejected`. Too short for its header, a
  question or a record that cannot be read: `dns_replies_malformed`. The lookup goes on
  either way; a resolver whose answers are not believed otherwise looks like a silent one.

- **`release()` the handle.** Slots are a fixed pool (`Traits::dnsQueries`,
  default 2); a leaked handle is a lookup you can never make again.
- **Copy the address out before releasing.** The slot is reused immediately.
- **TTLs are clamped** to `Traits::dnsMaxTtl`, so a broken or hostile
  server cannot pin an answer indefinitely. A TTL with the most significant bit
  set counts as zero (RFC 2181 section 8; `DnsReader::record` reads it so), for an
  answer and for the SOA of a negative one alike.
- **`notFound` is an answer, not a failure.** NXDOMAIN means the name does not
  exist; retrying will not change that - and for up to `dnsMaxNegativeTtl` a retry is
  answered from the cache without a query. `noData` is the same for one family: ask for
  the other.

## Known limitations

- IPv4 A and IPv6 AAAA only; no SRV, TXT or PTR.
- Two servers at most: `setServer` and `setFallbackServer`, alternated on each
  retransmission (the first attempt goes to the first). Who they are is the
  caller's business; [HostServices](HostServices.md) gives it the IPv4 resolver
  DHCP named (`host.dnsServer`) and the IPv6 one a router advertisement or
  DHCPv6 named (`host.v6DnsServer`).
- No DNSSEC, and no DNS-over-TLS. The answer is trusted once it passes the
  matching checks above.
- Over TCP: one question a connection, no reuse and no pipelining (RFC 7766 section 6.2.1
  recommends both for a client with many questions; this one has a few a day); a reply
  longer than one packet of the pool is read only that far; a failure is not retried on the
  other server. No EDNS options are sent, and the OPT record of a reply is not read (its
  extended RCODE is ignored).
- The SOA of a negative answer is not checked to be an ancestor of the name asked:
  the server we asked could give any zone's SOA, and only its lifetime is used,
  capped by `dnsMaxNegativeTtl`.

A name in `.local.` is not for a DNS server (RFC 6762 section 3): `MdnsQuerier`
([Mdns](Mdns.md)) looks it up with the same handle and `DnsLookup` API.

## See also

[EphemeralPort](../../src/kvasir/Net/EphemeralPort.hpp),
[Security](Security.md), [Udp](Udp.md), [Mdns](Mdns.md)

# CaptiveDns

## Purpose

The DNS half of a captive portal: while the device **is** the network - its own access point -
every name resolves to it. A phone that joins the network then has its connectivity probe
answered by the device, gets a redirect instead of the answer it expected, and opens the
provisioning page by itself; without it the phone shows "no internet" and offers no way to the
page short of typing an address.

[`CaptiveDns.hpp`](../../src/kvasir/Net/CaptiveDns.hpp) is the wire half only: one query in,
the reply out, so it is tested and fuzzed on its own. **When** to answer is the caller's: only
while the device is the network. A resolver that answered every query with the device's address
on a network it merely joined would break name resolution for every other host there - the
same guard the address servers of an access point need, and best written in the same place.

## Key types / API

In `Kvasir::Net::dns`:

```cpp
inline constexpr Seconds32   captiveTtl{60};
inline constexpr std::size_t captiveReplyCapacity;   // 287 bytes: the longest reply

std::span<std::byte const> captiveReply(std::span<std::byte const>                 query,
                                        std::optional<Ipv4Address>                 self,
                                        std::span<std::byte, captiveReplyCapacity> out,
                                        Seconds32                                  ttl = captiveTtl);
```

The service around it reads port 53 (512 bytes a message) and sends what `captiveReply`
returns, unless that is empty:

```cpp
port.answer<512>([&](auto& d) {
    std::array<std::byte, Kvasir::Net::dns::captiveReplyCapacity> out{};
    auto const reply = Kvasir::Net::dns::captiveReply(
      d.data, host.hasIp() ? std::optional{host.ip} : std::nullopt, out);
    if(!reply.empty()) { (void)port->sendTo(d.from, reply); }
});
```

## Behaviour

RFC 1035 throughout (sections 4.1.1 to 4.1.4, 4.2.1):

- **One question, one answer.** A query may ask several; none in practice does, and answering
  the first is what every captive portal does. The reply echoes that question verbatim.
- **An A question** is answered with `self`: the name as a compression pointer to the question
  (section 4.1.4), TYPE A, CLASS IN, the TTL, the address. That keeps the longest reply at 287
  bytes, inside the 512 a UDP message may carry (section 4.2.1); written out again the name
  made it 540 for a 255-byte name, with TC never set.
- **Any other type**, and an A question while the device has no address, gets an empty
  NOERROR - "no records of that type". AAAA in particular: a phone that gets an IPv6 answer
  prefers it, and the connectivity probes and the redirect are built around the IPv4
  address; an IPv6 answer for every name on the internet is a much larger lie than this one.
- **The header** is the query's id, QR and AA set, OPCODE and RD copied from the query
  (section 4.1.1: both are "copied into the response").
- **A query that is not a standard one** (OPCODE other than 0: an inverse query, a status
  request, a NOTIFY, an UPDATE) is answered Not Implemented (RCODE 4), with no answer.
- **No reply at all** to a response (QR set), to a message without a question, to a question
  that does not parse, or to a class other than IN.

## Testing

- `test/net/test_captive_dns.cpp`: the reply bytes for each case, written out from RFC 1035
  rather than read back from the code.
- `test/net_fuzz/fuzz_captive_dns.cpp`: any query; every reply must parse with the stack's own
  reader and hold what the RFC says it holds ([Fuzzing](Fuzzing.md)). Its seeds found the
  OPCODE and RD not copied and the 540-byte reply.

## See also

- [Dns](Dns.md) - `DnsReader`, `DnsName` and `dns::writeHeader`, which this is built from
- [Mdns](Mdns.md) - the other answer this stack writes
- [UdpPort](UdpPort.md) - the port a service like this owns

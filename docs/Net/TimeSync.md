# Sntp.hpp / Ptp.hpp

Two ways to answer "what time is it", with very different accuracy and very
different reasons to choose them.

| | SNTP | PTP |
|---|---|---|
| Question it answers | what is the wall clock time? | how far is my clock from the master's? |
| Typical accuracy here | milliseconds | measured: ~2 ms path delay, offset stable to tens of µs |
| Needs | a reachable time server | a master on the local link |
| Transport | unicast UDP 123 | multicast UDP 319/320 |

**Neither one sets a clock.** Both report, and the application decides. That is
deliberate: stepping a clock backwards while something is measuring an interval
or timestamping a log produces data that is silently wrong rather than
obviously missing. A device that has been up for a while usually wants to slew,
not step.

## Sign conventions differ, and it matters

The two standards disagree, and getting it backwards steers a clock to twice
the error instead of to zero. The field names say which is which:

- `SntpSample::offset` — RFC 4330. **Add** it to the local clock. Positive
  means we are slow.
- `PtpSample::offsetFromMaster` — IEEE 1588 offsetFromMaster. **Subtract**
  it. Positive means we are fast.

Both are `std::chrono` durations (`std::chrono::milliseconds` and
`std::chrono::nanoseconds`); `SntpSample::serverTime` is a
`std::chrono::sys_time<std::chrono::milliseconds>` (Unix time) and
`SntpSample::local` our own clock at the reply as a `HostTime` (Host.hpp).

## SNTP

Standard four-timestamp exchange; the offset cancels the network delay provided
the path is roughly symmetric. Anti-spoofing rests on the server echoing our
transmit timestamp verbatim in the Originate field - so the low bits of that
timestamp carry entropy, and a reply that does not match it exactly is refused,
as is one from the wrong address or port, one from stratum 0 (a "kiss of
death" packet) or 16+ (unsynchronised), one implying a negative round trip, and one
whose transmit stamp is before its receive stamp (a server answering before it was asked).

The seconds field of an NTP timestamp wraps on 7 February 2036, 06:28:16 UTC, and the wire
carries no era (RFC 5905 section 6). The server's two stamps are dated by RFC 4330
section 3's rule before any arithmetic (`NtpTimestamp::dated`, giving an `NtpDate`): the
top bit set is 1968-2036, clear is 2036-2104. Every reply is read by that rule alone, so a
server that once answered nonsense does not change how the next answer is read; the price
is that a device still running on 2104-02-26 reads the time as 1968. A reply received
before the wrap and sent after it is measured like any other. Each stamp is dated alone, so
a receive stamp of 0 next to a transmit stamp of today reads as 2036 and the reply as sent
ten years before it was received: refused by the transmit-before-receive check (read bare,
the 0 was 1900 and the round trip came out negative).

`setServer` with another address or port ends the question on the way and asks the new server
with the next pass; the old server's late reply is refused by its address, and by its
Originate field where the old server is named again. A further change within `sntpRetry` waits
for the rest of it, so no server is asked more often than RFC 4330 section 10 allows. The same
server named again changes no time.

A reply that does not become the sample is counted, whatever the reason
(`sntp_replies_rejected`): from outside, a time server whose answers are refused looks like
one that does not answer.

## PTP

Slave-only ordinary clock, end-to-end delay mechanism, IEEE 1588-2008 over
UDP/IPv4. It follows Announce/Sync/Follow_Up from one master and measures the
reverse path with Delay_Req/Delay_Resp.

### What it can and cannot do here

PTP's reputation for sub-microsecond accuracy is earned by *hardware*
timestamping: the MAC captures the moment a frame crossed the wire. There is no
such hardware on this board - the CYW43 is a SPI-attached radio with no
timestamp unit exposed - so timestamps are taken in software at frame ingress.

Measured on a WiFi link against a known master: path delay ~2.3 ms, and a
deliberate 250 ms step in the master's clock was tracked to within 0.8%. The
offset between consecutive reports was stable to a few tens of microseconds.
That is better than SNTP, and nowhere near what a PTP-capable NIC delivers.

**PTP over WiFi is a compromise for a second reason**: every PTP message here
is multicast, and 802.11 does not acknowledge multicast frames, so they are
lost far more often than unicast. Expect exchanges to fail and retry.

### The bug worth knowing about

An early version read the arrival time from the stack's shared "last frame
arrived" field when draining the socket. That is wrong twice over: the datagram
has been sitting in a queue, and every frame that arrived meanwhile - for any
protocol - has overwritten the field. On a quiet link it worked; under load the
measurement became noise and the connection appeared to stop synchronising.
The arrival timestamp now travels with the datagram
(`Datagram::arrival`, a `HostTime<std::chrono::nanoseconds>`). If you add another protocol that needs
arrival times, use that field, never the shared one.

### Master selection

`fromOurMaster` pins to the first clock identity heard and ignores everything
else. This is a stand-in for the full best-master-clock algorithm: adequate for
a domain with one grandmaster, and honest about being no more than that. It
does mean a second clock on the link cannot drag us around, which is the
property that actually matters for safety.

A pinned master that falls silent for `ptpTimeout` is forgotten - the analogue
of the standard's announce receipt timeout - so a replaced grandmaster (new
hardware, new clock identity) is adopted instead of being ignored until reboot.

On a multicast domain every slave hears every Delay_Resp, and slaves count
their sequence numbers the same way, so a reply is accepted only if its
requestingPortIdentity names us - the identity the slave writes into its own
Delay_Req, EUI-64 derived from the MAC per IEEE 1588 clause 7.5.2.2.2.

## Testing

- `test/net/test_dns_sntp.cpp` and `test/net/test_ptp.cpp` — the arithmetic,
  the epoch conversions, and every rejection path.
- on a device, against a minimal PTP master on the host whose clock is shifted
  by a known amount, so the slave's answer can be checked rather than merely
  observed.

The PTP timestamp parser rejects a seconds field too large for nanosecond
arithmetic; without that check the multiplication is signed overflow, which is
undefined behaviour rather than a big number. The sanitizer found that one.

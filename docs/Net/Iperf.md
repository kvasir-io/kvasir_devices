# Iperf

## Purpose

`Kvasir::Net::iperf::TcpServer<Port>` and `Kvasir::Net::iperf::UdpServer<Port>` make a board answer
`iperf -c <host>` and `iperf -c <host> -u` (iperf2), so throughput can be measured with a
tool everyone has rather than a service of one's own on each side. The TCP server is a
sink that counts per connection; the UDP server counts datagrams by the sequence number
iperf puts in their first word, keeps loss, reordering and jitter, and answers the client's
final datagram (a negative sequence number) with iperf's `server_hdr_v1` report, which the
client prints as the server side of the result.

The wire layout is iperf 2.2.1's (`include/payloads.h`): every datagram starts with the
sixteen-byte `UDP_datagram` (id, tv_sec, tv_usec, id2), and the report is the client's last
`UDP_datagram` echoed with `server_hdr_v1` - ten 32-bit words - behind it. An iperf 2.0.x
client, whose `UDP_datagram` has twelve bytes, reads that report four bytes off.

## Key types / API

From [`Iperf.hpp`](../../src/kvasir/Net/Iperf.hpp), in `Kvasir::Net::iperf`:

```cpp
constexpr std::uint16_t defaultPort = 5001;

struct UdpDatagramHeader { std::int32_t id; std::uint32_t tvSec; std::uint32_t tvUsec; };
struct ServerReport      { bytes, stopSec, stopUsec, lost, outOfOrder, datagrams, jitterSec, jitterUsec; };

template<typename Port, std::size_t MaxConnections = 8>
class TcpServer {
    explicit TcpServer(Port port);
    template<typename TickT> void service(TickT const& tick);
    Totals const& totals() const;          // bytes, connections, finished, lastBytes, lastDuration (Millis32)
    std::uint64_t takeInterval();         // bytes since the last call
};

template<typename Port>
class UdpServer {
    explicit UdpServer(Port port);
    template<typename TickT> void service(TickT const& tick);
    Totals const& totals() const;          // bytes, datagrams, lost, outOfOrder, reports, jitter (32-bit microseconds)
    std::uint64_t takeInterval();
    ServerReport const& lastReport() const;
};
```

Both are services in the `ServiceGroup` sense: construct them on a port from `Node::tcp()` /
`Node::udp()` and list them in the group.

## Behaviour

- **TCP**: every pass drains up to eight receive views per open connection and discards
  them. When a connection closes, one line is logged with its bytes, duration and rate.
  There is no server-side report on TCP; the client prints its own.
- **UDP**: the sequence number in each datagram advances a counter; a gap counts as loss,
  a late arrival as out of order (and takes one back from the loss). The highest is
  0x7fffffff (the field is signed and a negative one ends the run), so what follows it is out
  of order; the id due next is kept in 64 bits for that one case. Jitter follows RFC
  1889 A.8 over the client's send timestamps and this side's clock: their offset cancels.
  The last datagram carries the count as `-id`; the report is sent back to its source, and
  again for every repeat of it (the client resends when the report is lost).
- Not covered: `-d` / `-r` (the server would have to connect back), iperf3 (a different
  protocol), the 64-bit sequence numbers of `-e` (the low word is used).

## Testing

`test/net/test_iperf.cpp`: the UDP run over the host stack with delivered datagrams, the
loss and reorder arithmetic, the highest sequence number, and the report's wire format; the
TCP totals over the connection pool. `test/net_fuzz/fuzz_iperf.cpp`: any datagrams from two
hosts, each report checked against the target's own count of the run.

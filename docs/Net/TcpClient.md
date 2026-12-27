# TcpClient

## Purpose

`TcpClient<Eth>` is one outbound TCP connection, from a name or an address, with every phase
named and every failure named.

```cpp
auto client = node.tcpClient({.connect_timeout = std::chrono::seconds{5}});
client.connect("broker.example", 1883, now);
...
client.service(now);                          // every pass
if(client) { client.stream().send("..."); }
if(client.state() == Client::State::failed) { UC_LOG_W("{}", describe(client.failure())); }
```

What a client has to do on this stack, and what every application used to spell out for
itself: resolve the name first and hold the lookup slot until it answers; start the connect
once the address is known, with a timeout on the handshake; give the pool slot back the moment
the connection ends, whichever way it ended; finish the close when the peer has finished and
everything it sent has been read; and notice a link loss in any of those phases rather than
waiting for a timeout to find out. An application service that did all of that in four
members and a deadline still got the CloseWait half wrong the first time.

## Key types / API

From [`TcpClient.hpp`](../../src/kvasir/Net/TcpClient.hpp), in `net`:

```cpp
template<typename Eth>
class TcpClient {
public:
    enum class State   { idle, resolving, connecting, established, closing, closed, failed };
    using Failure = ClientFailure;   // NetTraits.hpp: none, notResolved, resolverBusy, noSlot, noAddress, noSocket,
                                     // linkLost, connection
    // failure() answers "did the stack ever hold a connection for us?"; when it is
    // `connection`, reason() (TcpCloseReason) says how that connection ended -
    // refused, connect_timeout, peer_rst, link_lost ... No value lives in both.

    struct Config {
        std::chrono::milliseconds connect_timeout{std::chrono::seconds{10}};
        PortClass                 which{PortClass::bulk};
        PeerClose                 peerClose{PeerClose::finishWhenDrained};
    };

    TcpClient(Eth& eth, Resolver& dns, Config config = {});

    bool connect(IpAddr ip, std::uint16_t port, time_point now);
    bool connect(std::string_view name, std::uint16_t port, NameOptions options = {});   // {.want_v6 = true} for AAAA
    void service(time_point now);
    void close();
    void reset();

    State          state() const;
    Failure        failure() const;
    TcpCloseReason reason() const;
    explicit operator bool() const;            // established
    Stream&        stream();                   // read and write here
};
```

## How it works

`connect(name)` takes a `DnsLookup` from the resolver and waits in `resolving`;
`connect(ip)` goes straight to `connecting` through `Eth::connectTcp` with the configured
handshake timeout. `service()` moves the state along: `established` when the stream is,
`closing` once our FIN is out (by `close()`, or because the peer finished first and
everything it sent was read — `PeerClose::finishWhenDrained`), and `closed` or `failed`
when the stack says the connection is over. The stream's slot goes back on that same pass.

A failure is named from the stream's `TcpCloseReason`: `refused` for a RST to our SYN,
`connect_timeout` when nobody answered, `link_lost` when the link went down under it,
`aborted` for anything after establishment. A link loss while *resolving* is the client's own
to notice — the stack aborts an open connection itself but knows nothing about a lookup in
flight — so the link epoch is checked on every pass and the lookup slot is released.

## Invariants & gotchas

- `connect()` returning `false` means `failure()` already says why; do not call it again on
  the same pass. `noAddress` is an open the host has no address for (no IPv4 lease, the
  link-local address under its test; `Tcp::connect` refuses it before it takes a
  connection), `noSlot` one with every connection in use - both worth trying again later.
- `operator bool` is `established` only. After our FIN is out the client is `closing` and not
  writable — the first version said `established` until the peer acknowledged the FIN, which
  `test_tcp_client` caught.
- The `DnsLookup` is held for exactly as long as the name is unresolved; `reset()` and a link
  loss both release it.

## See also

[Handles](Handles.md) for `TcpStream`, [Dns](Dns.md) for `DnsLookup`,
[TcpConnectionPool](TcpConnectionPool.md) for `PeerClose`, [Node](Node.md).

# UdpClient

## Purpose

`UdpClient<Eth>` is datagrams out, by name or address - the UDP sibling of
[TcpClient](TcpClient.md), with the resolution and the ephemeral socket handled once, here.

```cpp
auto telemetry = node.udpClient();
telemetry.open("collector.example", 9999, now);
...
telemetry.service(now);                       // every pass
if(telemetry) { telemetry.send(payload); }
if(telemetry.state() == Client::State::failed) { UC_LOG_W("{}", describe(telemetry.failure())); }
```

The TCP half of this existed; the UDP half was assembled privately by every component that
sends datagrams by name - SNTP and slook each carry their own resolve-then-send state
machine, and an application wanting the same would have copied one of them. This is that
state machine with its phases and failures named, in TcpClient's exact shape, so knowing one
is knowing both.

## Key types / API

From [`UdpClient.hpp`](../../src/kvasir/Net/UdpClient.hpp), in `net`:

```cpp
template<typename Eth>
class UdpClient {
public:
    enum class State   { idle, resolving, ready, failed };
    using Failure = ClientFailure;   // NetTraits.hpp; `connection` never occurs for UDP

    bool open(IpAddr ip, std::uint16_t port, time_point now);
    bool open(std::string_view name, std::uint16_t port, NameOptions options = {});   // {.want_v6 = true} for AAAA
    void service(time_point now);             // resolution progress + link epoch
    SendResult send(std::span<std::byte const>);   // one datagram; `not_open` while not ready, else the socket's answer
    SendResult send(std::string_view);
    Socket&       socket();                   // the ephemeral socket, for replies
    IpAddr        destination() const;
    std::uint16_t destinationPort() const;
    void          reset();
};
```

`Node::udpClient()` is the factory, wired to the node's resolver.

## What `ready` does and does not promise

UDP has no handshake, so `ready` means "the name resolved and a socket is held" - never
"the peer exists". Nothing on a connectionless protocol can know that. Replies, if the
protocol has them, arrive on `socket()` and are the application's to read; a datagram
service that *binds* a known port wants [UdpPort](UdpPort.md) instead.

## Link loss

Watched through `LinkEpoch` in `service()`, exactly as TcpClient does: the address, the
lookup slot and the socket were all learned or held on a link that is gone, so the client
fails with `link_lost` and gives all three back. The lookup slot going back matters most -
there are only a few, and a client waiting on a resolver from a vanished network used to
wedge one for ever (the leak `HostServices::reset()` exists for).

## Testing

`test/net/test_udp_client.cpp`: open by address sends a verifiable datagram onto the
(fake) wire; open by name resolves through a scripted DNS server first; NXDOMAIN and link
loss are named; the lookup slot is demonstrably free after a loss. The link-epoch branch is
mutation-verified.

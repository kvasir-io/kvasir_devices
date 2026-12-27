# Handles.hpp

## Purpose

`Handles.hpp` defines the two move-only RAII handles that make up the stack's application
API: `UdpSocket<Stack>` over a UDP socket slot and `TcpStream<Stack>` over a TCP connection
slot. They exist so that applications work with objects rather than with raw pointers into
the stack's pools plus manual release calls. A handle owns its slot; destroying or
`reset()`ing it hands the slot back to the stack. The empty state is a first-class value —
a default-constructed handle is falsy and every operation on it is a harmless no-op — so
"no connection" and "pool exhausted" need no separate error channel.

## Key types / API

Both templates are parameterised on the stack type (`NetStack<Clock, Config>`, or a
driver-provided alias of it) and re-export `Clock` and `Traits` from it.

### `template<typename Stack> class [[nodiscard]] UdpSocket`

Nested aliases: `Clock`, `Traits`, `Socket = typename Stack::UdpSocket`,
`Datagram = typename Socket::Datagram`.

| Operation | Signature |
|---|---|
| construct | `UdpSocket()`, `UdpSocket(Stack& stack, Socket* socket)` |
| move | `UdpSocket(UdpSocket&&) noexcept`, `operator=(UdpSocket&&) noexcept`; copy operations deleted |
| release | `void reset()` — calls `stack_->udpRelease(socket_)` |
| validity | `[[nodiscard]] explicit operator bool() const` |
| zero-copy receive | `[[nodiscard]] std::optional<Datagram> receive()` |
| copying receive | `[[nodiscard]] std::optional<Datagram> receive(std::span<std::byte> buffer)` |
| allocate | `[[nodiscard]] Packet<Traits> acquire(std::size_t size)` |
| send | `SendResult sendTo(UdpEndpoint to, Packet<Traits>&& payload)` |
| send (copying) | `SendResult sendTo(UdpEndpoint to, std::span<std::byte const> payload)`, `SendResult sendTo(UdpEndpoint to, std::string_view text)` - `ok(r)` for yes/no, `describe(r)` for the why (`not_open` on an empty handle) |
| why empty | `BindFailure failure() const` — `portInUse` / `noSocket` on a handle `openUdp` could not fill; `none` otherwise |

Both receives hand out the same `Datagram`: `from`, `to`, a `std::span<std::byte> data`
field, `pkt`, `arrival`, `truncated`. On the owning path `pkt` holds the pool packet and
`data` views it; on the copying path `pkt` is empty, `data` views the filled prefix of the
caller's buffer and `truncated` says the tail did not fit. One type, so a `drain(fn)` handler
runs unchanged under `drain<N>(fn)` — the two-type version made three services carry both
loops. The queue itself stores a slimmer `Queued` record, so the wider API type costs no RAM.

### `template<typename Stack> class [[nodiscard]] TcpStream`

Nested aliases: `Clock`, `Traits`, `Connection = typename Stack::TcpConn`.

| Operation | Signature |
|---|---|
| construct | `TcpStream()`, `TcpStream(Stack& stack, Connection* connection)` |
| move | `TcpStream(TcpStream&&) noexcept`, `operator=(TcpStream&&) noexcept`; copy operations deleted |
| release | `void reset()` — calls `stack_->tcpRelease(connection_)` |
| validity | `[[nodiscard]] explicit operator bool() const` |
| receive | `[[nodiscard]] std::span<std::byte> receive(std::span<std::byte> into)` — returns the filled prefix of `into` |
| send | `std::size_t send(std::span<std::byte const> data)`, `std::size_t send(std::string_view text)` — bytes accepted into the TX ring, may be short |
| half-close | `bool peerClosed() const` — the peer sent its FIN; read what is queued, then `close()` |
| shutdown | `void close()` |
| state | `[[nodiscard]] bool established() const`, `[[nodiscard]] bool closed() const` |
| flow control | `[[nodiscard]] std::size_t available() const`, `[[nodiscard]] std::size_t writable() const` |
| peer | `[[nodiscard]] IpAddr remoteIp() const`, `[[nodiscard]] std::uint16_t remotePort() const`, `[[nodiscard]] std::uint16_t localPort() const` |
| counters | `[[nodiscard]] auto& counters() const` - the stack's `NetCountersT`, for a service that refuses a connection for a reason of its own (the admin port's refusals); only on a stream that holds a connection |

Handles are produced by `NetStack::openUdp(port)`, `NetStack::accept(port)` and
`NetStack::connectTcp(ip, port)`, all of which drivers re-export verbatim. None of them
takes a `now`: the handle layer reads `Clock::now()` itself.

Two free functions live alongside the handles for line-oriented services:
`bytesOf(std::string_view) -> std::span<std::byte const>` and
`asText(std::span<std::byte const>) -> std::string_view` - the only byte/text
reinterpretation an application on this stack should need.

## How to use it

A UDP echo service that never copies a byte, bouncing each datagram back inside the very
packet it arrived in:

```cpp
Eth::UdpSocket udpEcho{};
...
udpEcho = eth.openUdp(kUdpEchoPort);
...
if(udpEcho) {
    while(auto d = udpEcho.receive()) {
        udpEcho.sendTo(d->from, std::move(d->pkt), udpNow);
    }
}
```

TCP through `TcpConnectionPool`, which stores `TcpStream`s in a fixed array and releases the
closed ones for you:

```cpp
Kvasir::Net::TcpConnectionPool<Eth, Eth::TcpPoolSize> clients{};

auto echoPort = clients.open(eth, port);

echoPort.accept([&](Eth::TcpStream& conn) {
    UC_LOG_D("TCP[{}] connected from {}:{}",
             port, conn.remoteIp(), conn.remotePort());
});

echoPort.service([&](Eth::TcpStream& conn) {
    std::array<std::byte, 2048> buf{};
    std::size_t const room = conn.sendSpace();
    auto const in = conn.receive(std::span{buf}.first(std::min(buf.size(), room)));
    if(!in.empty()) {
        [[maybe_unused]] auto const n = conn.send(in);
    } else if(!conn.established() && !conn.closed() && conn.available() == 0) {
        conn.close();
    }
});
```

## Invariants & gotchas

- Both handles are move-only and `[[nodiscard]]`. Discarding the result of `openUdp` or
  `accept` immediately releases the slot you just obtained.
- `reset()` is idempotent and also clears `stack_`, so a moved-from or already-reset handle
  is inert. The destructor calls it.
- A falsy handle is legal input to every operation: `receive()` yields `std::nullopt`,
  `acquire()` an empty `Packet`, `send()` `0`, `sendTo()` `SendResult::not_open`, `established()` `false`.
  Do not add null checks that duplicate this.
- `closed()` returns **`true`** for an empty handle (`connection_ == nullptr || ...`).
  That is what makes `TcpConnectionPool::Port::service`'s "release closed streams" loop terminate, but
  it means `closed()` alone cannot distinguish "never connected" from "finished". Combine
  it with `operator bool` when the difference matters.
- For a graceful TCP shutdown, call `close()` and keep the handle alive until `closed()`
  reports `true`. Dropping the handle mid-connection still requests a close (the stack's
  `release` calls `close()` when the connection is Established or CloseWait) but marks the
  slot unusable by the application at once, so you lose the ability to observe the
  teardown or to read the remaining received bytes.
- `send()` is *not* all-or-nothing: it returns the number of bytes accepted into the TX
  ring, which may be less than `data.size()`. Gate it on `writable()` or handle the short
  count.
- `receive(into)` copies TCP bytes; `UdpSocket::receive()` does not copy — it moves the pool
  packet. A received `Datagram` holds a pool slot for as long as it lives, so drain the
  receive queue promptly (see [Packet.md](Packet.md)).
- Handles hold a raw `Stack*`. The stack (and therefore the driver owning it) must outlive
  every handle.
- Single-context use only, on the poll loop. Nothing here is interrupt-safe.

## Known limitations

- The header comment states that "releasing an open connection tears it down hard". The
  current `Tcp::release` is gentler than that: it calls `close()` on an Established or
  CloseWait connection, resets the state only if already Closed, and clears the `used`
  flag so the engine reclaims the slot once the close completes.
- `UdpSocket::reset()` unconditionally sets `stack_ = nullptr` but only calls
  `udpRelease` when `socket_` is non-null; a handle constructed with a null socket
  pointer therefore silently becomes empty rather than reporting the bind failure.
  `NetStack::openUdp` relies on this to turn "no free socket" into a falsy handle.
- Neither handle exposes the underlying socket or connection, so functionality present on
  `UdpSocket`/`TcpConnection` but not mirrored here (for example
  `UdpSocket::reset()` or `TcpConnection::aborted()`) is unreachable through the handle.
- `UdpSocket`'s `Socket` is `typename Stack::UdpSocketRef`, the `UdpSocketBase<Clock, Traits>`
  every handle points at, whichever slot class (`UdpSlot`, the service slots) it came from.

## See also

- [Packet.md](Packet.md) — the buffers `acquire()` returns and `receive()` hands over.
- [Host.md](Host.md) — the shared identity and sink the sockets transmit through.
- [NetTraits.md](NetTraits.md) — `udpSockets`, `udpRxDatagrams`, `tcpConnections` size the pools behind these handles.
- [Addressing.md](Addressing.md) — `IpAddr`, used by `remoteIp()` and `UdpEndpoint`.
- [ByteRing.md](ByteRing.md) — backs `TcpStream::send` / `receive` / `available` / `writable`.

## pipe()

`pipe(in, out)` moves bytes from `in`'s receive queue into `out`'s send queue where they
already sit - the zero-copy echo/proxy loop, packaged. `pipe(conn, conn)` is an echo; two
connections are a relay. The acquisition ORDER inside is the entire reason it exists as a
function: a ReadView consumes what it offered when it dies, so a hand-written loop that
bailed out with one alive threw those bytes away - received, ACKed, never forwarded, healed
by no retransmission. pipe() takes the write view first, so every exit is safe; the test
that keeps it that way is in `test_tcp_transfer.cpp` and goes red if the order is
"simplified" back.

# TcpConnectionPool

## Purpose

`TcpConnectionPool<Eth, N>` is the one place a device's TCP connections live, shared by
services that do not know about each other. It holds up to `N` owning `Kvasir::Net::TcpStream`
handles and hands each service a **port**: a small value through which that service accepts,
services and releases only the connections on its own port.

That scoping is the point. Without it, one loop has to switch on `conn.localPort()` to decide
what a connection is for, so every service's byte-moving code lives in the same function and
grows the same `if`. With it, an echo service, a sink service and a command server are three
independent components, each holding one `Port`, drawing from one bounded set of slots.

It also removes the two pieces of bookkeeping every server loop would otherwise repeat:
draining `accept()` into free slots, and releasing connections that have reached the `Closed`
state. Slots free themselves — a stream that is closed when `service()` visits it is `reset()`,
returning its pool slot to the stack on the same pass.

## Key types / API

From [`TcpConnectionPool.hpp`](../../src/kvasir/Net/TcpConnectionPool.hpp), in
`net`:

```cpp
template<typename Eth, std::size_t N>
class TcpConnectionPool {
public:
    using Stream = typename Eth::TcpStream;
    static constexpr std::size_t Capacity = N;

    class Port {
    public:
        using Stream = typename Eth::TcpStream;
        using Clock  = typename Eth::Clock;

        std::uint16_t number() const;
        explicit operator bool() const;

        bool listen();                          // idempotent; retryable every pass

        Stream take();                          // sole ownership of ONE connection

        template<typename F> std::size_t accept(F&& on_accept);   // f(Stream&)
        std::size_t accept();
        // One call per pass: accept what is pending, then f(Stream&) for mine.
        template<typename F> void service(F&& f, PeerClose = PeerClose::finishWhenDrained);
        template<typename F, typename G> void service(F&& f, G&& on_accept, PeerClose = ...);
        template<typename F> void serveAll(F&& f, PeerClose = ...);   // no accept
        void closeAll();
        std::size_t active() const;
    };

    Port open(Eth& eth, std::uint16_t port);    // also starts listening

    std::size_t activeCount() const;
    bool        empty() const;
    bool        full() const;
    void        closeAll();
};
```

The `Stream` handle itself (from [`Handles.hpp`](../../src/kvasir/Net/Handles.hpp)) offers
`receive(span) -> span`, `receiveView()`, `send(span) -> std::size_t`, `sendView()`,
`close()`, `established()`, `closed()`, `available()`, `writable()`, `remoteIp()`,
`remotePort()`, `localPort()`, plus `operator bool` and `reset()`.

## How it works

`open` constructs a `Port` (a pointer to the driver, a pointer to the pool, and the port
number) and calls `open()` once. `Port::listen()` is `eth.tcpListen(port)`, which is
idempotent in the TCP engine — a listener that already exists is found and reported as success.
Services call it on every pass rather than latching a "did I listen yet" flag: on a driver that
is not `ready()` yet, `tcpListen` fails, and a flag latched on that first failure is how a
port stays dead for a whole boot.

`Port::accept` loops `eth.accept(port)`, which hands back an owning `TcpStream`, empty when
nothing is pending. A non-empty stream is moved into the first free slot in the pool and
`on_accept` is called with it. The loop ends when `accept()` returns empty, or when no free
slot exists — in that case the just-accepted stream goes out of scope and its destructor
releases the connection back to the stack immediately (a hard teardown, not a graceful close).

`Port::service` walks the pool, skips slots that are empty or belong to another port, calls
`f(stream)`, then - unless asked not to (`PeerClose::leave_to_service`) - closes a connection
whose peer has finished and whose bytes have all been consumed, and then tests
`stream.closed()`; a closed stream is `reset()` on the spot. `accept()` and `take()` register
the listener themselves, so a service never calls `open()`; `failure()` names the
one way that can fail (every listener slot taken).
Because the check happens *after* the callback, application code can call `conn.close()` and
the slot is reclaimed on a later pass, once the TCP machine has actually finished its shutdown.

`Port::take` is the single-socket path: it returns the connection itself rather than parking it
in the pool, so a service that wants exactly one connection at a time (a command server, a
control channel) owns a `Stream` member and decides for itself when to let it go. Nothing about
the pool changes; the stack's connection pool is the resource either way.

## How to use it

Each service holds one `Port` and nothing else:

```cpp
Kvasir::Net::TcpConnectionPool<Eth, Eth::TcpPoolSize> clients{};

TcpEchoService   echo{clients.open(eth, 8080)};
TcpSinkService   sink{clients.open(eth, 8081)};
TcpSourceService source{clients.open(eth, 8082)};

LineCommandServer admin{clients.open(eth, 8083)};   // application side; takes ONE at a time
```

and inside such a service:

```cpp
void service(ApiMode mode) {
    (void)port_.open();
    port_.accept([&](auto& conn) {
        UC_LOG_D("TCP[{}] connected from {}:{}",
                 port_.number(), conn.remoteIp(), conn.remotePort());
    });
    port_.service([&](auto& conn) {
        // receive / send / close logic for this connection only
    });
}

// No reset() for a link loss: the stack aborts every connection
// (NetStack::onLinkLost) and service() reaps the closed ones.
```

The single-socket form, for a service that holds its connection across passes:

```cpp
if(!conn_) { conn_ = port_.take(); }   // empty when nobody is waiting - a value, not an error
```

## Invariants & gotchas

* **Size the pool to the stack.** `Eth::TcpPoolSize` (i.e. `Traits::tcp.connections`) is the
  number of connections the stack can hold at all. A smaller `N` means `accept` drops
  connections the stack already accepted; a larger `N` wastes slots that can never be filled.
* The pool is shared, so one service can starve another: a port that accepts 20 connections
  leaves nothing for the rest. There is no per-port reservation — deliberately, because the
  stack's own pool has the same property and a second limit would only hide it.
* Accepting is not lossless when the pool is full: the surplus connection is torn down, and
  `accept` returns early, leaving further pending connections queued in the stack for the next
  call.
* `service` serves each connection of its port once a pass, and begins behind the one served first in the
  last pass. What they share runs out within a pass - the arena's blocks for their send queues, most of
  all - and the first one served gets it. With slot 0 first in every pass, the last of four downloads on a
  simulated W5500 moved a tenth of an even share, now 0.93, with a client that acknowledges every segment
  (`test_sim_downloads`); with one that acknowledges strictly every second segment the split can still be
  uneven ([Tcp](Tcp.md)). The order is per port: a service that must serve its connections in the order they
  came keeps that order itself. How much one connection takes in its turn is not limited.
* Do not keep a reference or pointer to a `Stream&` past the callback: the slot may be
  `reset()` immediately after `f` returns.
* Move-assigning over a live stream is a hard release that skips the FIN exchange. Prefer
  `close()`, then let `service` reap it.
* A `Port` is a view, not an owner: it must not outlive the pool or the driver.
* The type is templated on `Eth`, the *driver*, not on the stack — it uses `Eth::TcpStream`,
  `Eth::Clock`, `eth.tcpListen(port)` and `eth.accept(port)`.

## Known limitations

* No connection timeouts or idle reaping: a peer that opens a connection and goes silent holds
  its slot until TCP itself gives up. A service that cares implements its own deadline (the
  command server does).
* No indication that `accept` dropped a connection (the return value counts successes only, and
  a full pool is indistinguishable from an empty accept queue).
* Outbound connections created with `eth.connectTcp` are not managed by the pool; it only
  drains `accept()`.
* Linear scans throughout (`find_if`, `count_if`, the `service` walk), which is fine at the
  intended pool sizes (≤ 32) and not intended to scale beyond them.
* No per-slot user data. A service that needs state per connection keeps it beside the port,
  keyed by `remoteIp()`/`remotePort()`.

## See also

* [LineCommandServer](LineCommandServer.md) — a single-socket user of `Port::take`.
* [Drivers](Drivers.md) — `accept`, `tcpListen` and the `TcpStream` handle contract.
* [W5500Raw](W5500Raw.md), [Cyw43](Cyw43.md), [Tc6](Tc6.md), [Ch390Raw](Ch390Raw.md) — the
  drivers it is used with; each offers the same `accept` / `tcpListen`.
* [Handles](Handles.md) — the `TcpStream` ownership semantics the pool relies on.
* [Tcp](Tcp.md) — the connection state machine behind a slot.

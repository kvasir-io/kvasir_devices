# Node

## Purpose

`Node<Eth>` is the application's one object: the link driver, the connection pool every TCP
service draws from, and the host services (mDNS, DNS, SNTP, PTP) almost every device wants,
with the boot sequence done once and in the right order.

```cpp
[[clang::no_destroy]] static Kvasir::Net::Node<Eth> node{{.hostname = "board"}, HW::harvestEntropy()};

TcpEchoService echo{node.tcp(8080)};
UdpEchoService udpEcho{node.udp(9000)};
auto           client = node.tcpClient();

while(true) {
    auto const tick = node.poll();
    if(tick.ready) { echo.service(); udpEcho.service(); }
}
```

What it replaces is sixty lines every application repeated from the previous one and got
subtly wrong at least once each: the driver as a `static` so it is never destroyed, the pool
sized to the stack's connection count, the entropy seeded before the first connection, the
footprint logged on boot, the host services pumped only once the link is ready, and the clock
read once per pass rather than once per service.

It is a convenience, not a layer: everything it holds is reachable and nothing below it
changes. An application that wants a different shape keeps using the pieces directly.

## Key types / API

From [`Tick.hpp`](../../src/kvasir/Net/Tick.hpp) - the one argument every
pumped component takes, `service(Tick const&)`. It has its own header so a
library component can take it without seeing `Node`:

```cpp
template<typename Clock>
struct Tick {
    typename Clock::time_point now;      // read once per pass
    bool ready;                          // link up and addressed: services may run
    bool linkChanged;                   // a loss since the last pass (once per loss)
};
```

From [`Node.hpp`](../../src/kvasir/Net/Node.hpp), in `net`:

```cpp

template<typename Eth, std::size_t Connections = Eth::tcpPoolSize>
class Node {
public:
    using Services = HostServices<Eth>;
    using Pool     = TcpConnectionPool<Eth, Connections>;
    using TcpPort  = typename Pool::Port;
    using UdpPort  = Kvasir::Net::UdpPort<Eth>;
    using Client   = TcpClient<Eth>;
    using Config   = typename Services::Config;   // hostname, time server, ...

    Node(Config config, SecretKey key);            // key: the stack's 128-bit secret

    Tick<Clock> poll();                            // driver + stack + host services

    TcpPort tcp(std::uint16_t port, PortClass which = PortClass::bulk);   // listening
    UdpPort udp(std::uint16_t port, PortClass which = PortClass::bulk);   // self-binding
    Client  tcpClient(typename Client::Config config = {});

    Eth&      eth();
    Services& host();
    Pool&     connections();
    bool      ready() const;
};
```

## How it works

`poll()` pumps the driver, reads the clock once, asks the link epoch whether a loss happened,
and runs `HostServices::service()` if the link is ready. Everything else the application
pumps itself, from the tick — the library components keep their `now` parameter because that
is how the host tests inject time.

`poll()` and `HostServices::service()` are `[[gnu::always_inline]]`, as `ServiceGroup::poll()`
is: the whole pass runs where the application's loop runs. An application that places its
loop in RAM (`KVASIR_HOT_FUNC` with an image's `HOT_FUNCS ram`) gets the pass there with it.
Left to the inliner, the services pass fell out once it had grown - the mDNS querier and an
image's log lines - and ran from flash, about 9 KiB of loop code, with nothing to show it but
RAM code shrinking and flash growing; pinned alone, `poll()` fell out in its place. Its rare
paths stay out of line (`[[NET_COLD]]`, [Hot code](../../src/kvasir/Net/Hot.hpp)).

`tcp()` is `TcpConnectionPool::open()` on the node's pool. `udp()` is a `UdpPort`
with the node's bind reporter attached, so an unbound port says so in the log — once per
outage, with the reason, and once per recovery — without the service carrying that logic.
`tcpClient()` is a `TcpClient` on the node's resolver.

Two `static_assert`s name the configuration mistakes that used to be silent: a pool with
more slots than the stack has connections, and a pool of zero.

## Liveness for a supervisor

`poll()` returns a `Tick` whose `live` is the stack's liveness, per pass: true
for every pass, except while a silent-link verdict stands
(`NetStack::linkSilenced()`, [NetStack](NetStack.md#the-silent-link)) - from the
moment the stack gave up asking the neighbour it heard last until the next
frame arrives. A `Kvasir::Health` check that beats on it measures progress, not
the clock:

```cpp
struct NetCheck {
    static constexpr std::string_view name        = "net.link";
    static constexpr auto             maxInterval = std::chrono::minutes{5};
};
// listed in the Startup list through an entry's Extends (Health::Check<NetCheck>)
auto const tick = node.poll();
if(tick.live) { Kvasir::Health::checkIn<NetCheck>(); }
```

It starves on a loop that stops coming round (no pass, no beat) and on a
silent link the stack's own restarts did not bring back within `maxInterval`;
never on a link that is merely down, which the driver retries by itself. With
the watchdog gated on it, the next rung after the chip restarts is the
microcontroller's. Whether the supervisor's gated feed is the default stays
the application's.

## Invariants & gotchas

- The node must outlive `main()`: it holds the RX/TX rings. `[[clang::no_destroy]] static` is
  the right storage.
- The key is a constructor argument — only the application has the hardware for it, and
  there is no node, driver or `NetStack` without one (`Isn.hpp`, `EntropyPool.hpp`). Build the
  node as a static inside `main`, not at namespace scope: global constructors run before the
  Startup list's phases (Kvasir_SDK `StartUp.hpp`), so a TRNG read there is still in reset.
- The host services run only while the link is ready; `HostServices` would also start on an
  address alone, which is why the gate is here and tested (`test_node`).

## See also

[HostServices](HostServices.md), [TcpConnectionPool](TcpConnectionPool.md),
[UdpPort](UdpPort.md), [TcpClient](TcpClient.md), [NetStack](NetStack.md)
for `link_generation()` and `LinkEpoch`.

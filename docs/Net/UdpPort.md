# UdpPort

## Purpose

`UdpPort<Eth>` is a UDP port a service owns, that opens itself.

It is the UDP analogue of [`TcpConnectionPool::Port`](TcpConnectionPool.md): a service holds
one of these instead of a bare socket handle and never has to decide *when* the port gets
bound. Every pass it calls `service(handler)` — which opens, then hands every waiting
`Datagram&` to the handler — or `open()` and then uses the socket through `operator->`.

Retrying every pass rather than binding once is the whole point. The socket table is a shared,
bounded resource — DNS and SNTP hold ephemeral sockets around an exchange — so a bind can fail
for a few hundred milliseconds at start-up and succeed immediately afterwards. Code that bound
once and latched a "listening" flag left that port dead until the next reboot, which from the
outside is indistinguishable from a firewall.

## Key types / API

From [`UdpPort.hpp`](../../src/kvasir/Net/UdpPort.hpp), in `net`:

```cpp
template<typename Eth>
class UdpPort {
public:
    using Socket = typename Eth::UdpSocket;

    UdpPort(Eth& eth, std::uint16_t port,
                   PortClass which = PortClass::bulk, BindReporter report = nullptr);

    std::uint16_t number() const;

    template<typename H> void service(H&& handle);                  // open(), then drain(handle)
    template<std::size_t N, typename H> void service(H&& handle);   // the copying form, N-byte buffer
    template<typename H> void answer(H&& handle);                   // service(), only while there is room to answer
    template<std::size_t N, typename H> void answer(H&& handle);
    static constexpr std::chrono::seconds answerWithin{1};          // the longest answer() waits for room
    bool open();                    // bind if not bound; true when usable
    BindFailure failure() const;    // why the last open() failed
    bool wasRecovered() const;     // this open() re-bound a port that had been lost
    bool justFailed() const;       // this open() is the first failure of a streak

    explicit operator bool() const;
    Socket*       operator->();

    void reset();                   // give the socket back (link lost, role switch)
};
```

Move-only, like the handle it holds.

`BindReporter` is `void (*)(BindEvent const&)`; a `BindEvent` carries the port, a `Kind`
(`recovered` or `failed`) and, for a failure, the `BindFailure`. It is called once per
transition - the same once-per-streak contract `wasRecovered()` / `justFailed()` have - so
the application's log line is written by whoever supplied the reporter (`Node::udp()` does)
and no service carries the "say it once" logic itself.

## How it works

`open()` binds only when the handle is empty, because re-binding a port that is already bound
returns an *empty* handle — and assigning that over a working one closes the socket that was
serving. That single guard is the difference between a rebuild that works and a service that
silently disappears after a link cycle.

Two one-shot flags come out of it, so the *caller* can log with its own name rather than this
helper logging with none:

* `wasRecovered()` is true for exactly one `open()`: the one that re-bound a port which had
  been bound before and was lost. A start-up bind is not a recovery.
* `justFailed()` is true for the first `open()` of a failing streak, so "out of sockets" is
  reported once instead of once per poll.

`reset()` drops the socket but deliberately keeps the "has been open before" memory: a port
that comes back after a teardown *is* a recovery, and saying so is how a silently unbound
service gets noticed.

## How to use it

A service that answers each datagram, here an echo:

```cpp
void service(Tick const&) {
    port_.answer([&](auto& d) { (void)port_->reply(d, std::move(d.pkt)); });
}
```

One that only reads, or does more with a datagram than answer it, a command port:

```cpp
void service(Tick const&) {
    port_.service([&](auto& d) { take(d.data); });
}
```

### An answer waits for room

`reply()` and `sendTo()` consume the packet whatever becomes of it: a datagram taken out of the
queue whose answer finds no room in the driver's staging ring is lost. A ring that is full now has
room in the next pass, so `answer()` asks first (`UdpSocket::roomToSend`) and leaves in the queue
what cannot be answered yet. Of 25 datagrams at once a board with a ring of 16 frames, 4 of them
kept (`txStagingReserve`), sent 21 back with `service()`: the last four answers found no room.

* **It ends.** A port that found no room for one answer in `answerWithin` (1 s) gives up what waits,
  counted in `udp_send_refused`: who asked may have asked again by then (RFC 8085 section 3.1.1 has
  an application that has not measured the round trip wait 1 s). Each answer that leaves starts the
  second again, so a ring that is only slow loses nothing.
* **It is the link that is waited for, not a destination.** An answer to a neighbour whose hardware
  address is not known yet waits in the [neighbour cache](NeighborCache.md), not in the ring, and one
  there is no route for is refused at once: neither holds up the answers behind it. What drains
  slowly holds up all of them, whoever they are for: there is one ring.
* **The turns stay.** Services run in the order of their [group](ServiceGroup.md), and each takes the
  room it finds. One that is asked for more than the ring takes, in every pass, leaves nothing to a
  bulk port behind it: that one's datagrams wait their second and are given up, where with `service()`
  they were refused at once. A `PortClass::service` port may take the frames of the reserve.
* **The queue is the limit** (`UdpSizing::rxDatagrams`). A driver that reads a whole burst in one
  pass puts it there before the service has its turn, and under a flood there is no time for all of
  them: what the queue does not hold is dropped as it arrives, counted in `udp_dropped_no_room`
  instead of `udp_send_refused`. Those that wait hold a packet of the pool each, within the pool's
  reserve ([Udp](Udp.md)).
* **A link that goes takes them with it** (`NetStack::onLinkLost`, counted in `udp_evicted`), whatever
  the service: one pumped only while the link is ready would answer them on the next one. The
  stack's own clients start over with the link (DHCP, DNS, SNTP, mDNS), and who asked repeats it.
  The radio keeps them when it loses its network and finds the same one again, as it keeps the
  addresses and the connections: they are answered then, or given up if the ring is still full, and a
  late answer harms nobody who has stopped waiting for it. Another network or role drops them.

`service()` stays right where the datagram is worth reading without an answer: a sink, a port whose
datagrams are commands.

`failure()` names why the last `open()` failed (`BindFailure`), so the one-time
log line can say "port already bound" or "out of UDP sockets" instead of
guessing. A UDP socket is port-bound, not address-bound, so it survives a link
loss - without the datagrams it held, see above -; nothing here needs resetting when the link comes back.

## Invariants & gotchas

* **Never assign over a live handle.** `reset()` is the only way to give a port up; that is why
  the socket is private and reached through `operator->`.
* `open()` clears both flags on entry, so they describe *this* call only. Read them
  immediately.
* A binding is tied to one driver and one port number for its lifetime; there is no rebind to a
  different port.
* It does not join multicast groups. A service that needs one calls `eth.joinMulticast` — the
  group survives the socket, but not a link cycle, so it belongs with the address watcher.
* No ephemeral ports: this binds the number it was given. For a random source port around an
  exchange, use `openEphemeralUdp` (see [Dns](Dns.md), [TimeSync](TimeSync.md)).

## Known limitations

* No backoff: a failing bind is retried on every pass. That is cheap (a scan of the socket
  table) but it is a scan.
* `justFailed()` reports the first failure of a streak, not the streak's length; a port that
  never binds says so once and then stays quiet.
* Single socket per binding. A service that wants two ports (PTP's event and general) holds
  two.

## See also

* [Handles](Handles.md) — the `UdpSocket` ownership semantics underneath.
* [Udp](Udp.md) — the socket, its receive queue and the zero-copy send path.
* [TcpConnectionPool](TcpConnectionPool.md) — the same idea for TCP.

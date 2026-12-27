# Host.hpp

## Purpose

`HostContext<Traits>` is the stack's single piece of shared, mutable host identity plus
the single outbound-frame sink. Every protocol layer holds a `HostContext<Traits>*`
rather than its own copy of the address configuration, so a DHCP-driven change to the IP
address, gateway or subnet mask is immediately visible everywhere without a notification
mechanism. The same object carries the transmit callback, which means every layer emits
frames through one type-erased sink: no `std::function`, no dynamic allocation, and no
need to template every protocol layer on the concrete driver type.

## Key types / API

| Entity | Signature |
|---|---|
| `PacketSink` | `template<NetTraitsLike Traits = DefaultNetTraits> using PacketSink = FunctionRef<bool(Packet<Traits>&&)>` |
| `HostContext` | `template<NetTraitsLike Traits = DefaultNetTraits> struct HostContext` |
| `HostTimeline`, `HostTime` | `struct HostTimeline` (`duration` = `std::chrono::duration<std::uint64_t, std::milli>`, a `time_point`, no `now()`); `template<typename Duration = HostTimeline::duration> using HostTime = std::chrono::time_point<HostTimeline, Duration>` |
| `hostTime` | `template<typename Duration = HostTimeline::duration, ...> constexpr HostTime<Duration> hostTime(std::chrono::time_point<Clock, ClockDuration>)` |

`HostContext` is not templated on the stack's Clock, so the times it keeps - address and
prefix lifetimes (`validUntil`, `preferredUntil`, `dadUntil`, `v6RouterUntil`) - are points
on `HostTimeline`: the Clock's own time since its epoch, in unsigned 64-bit milliseconds
(unsigned: the all-ones `infiniteLifetime` needs no literal on a Cortex-M0+, the signed maximum does).
Nothing reads the time from it; whoever holds a `Clock::time_point` converts with
`hostTime(now)`. `infiniteLifetime` (`HostTime<>::max()`) is RFC 4862's "for ever".

The sink returns `false` when the frame could not be queued (TX staging full). Callers
must treat that as "not sent" — TCP relies on it to drive retransmission.

`HostContext` data members:

| Group | Members |
|---|---|
| IPv4 identity | `MacAddress mac`, `Ipv4Address ip`, `Gateway gateway`, `SubnetMask subnet` |
| IPv6 identity (SLAAC) | `Ipv6Address v6LinkLocal`, `v6Global`, `v6Router`, `v6Prefix`, `bool v6HasGlobal`, `bool v6DadConflict` |
| IPv6 identity (DHCPv6) | `Ipv6Address v6Dhcp`, `bool v6HasDhcp` |
| Multicast groups | `JoinedGroups<Ipv4Address, 4> v4Groups`, `JoinedGroups<Ipv6Address, 4> v6Groups` — each a fixed array plus count, a join count per group, with `contains`/`join`/`leave` |
| Buffer pool and sink | `PacketPool<Traits>* pool`, `PacketSink<Traits> packetSink` |

`HostContext` member functions:

| Function | Signature | Meaning |
|---|---|---|
| `v4Groups.contains` / `v6Groups.contains` | `bool contains(Address g) const` | Membership test. |
| `v4Groups.join` / `v6Groups.join` | `bool join(Address g)` | Adds the group or counts one more join of it (up to 255); `false` when the four-entry table is full. |
| `v4Groups.leave` / `v6Groups.leave` | `GroupLeave leave(Address g)` | Undoes one join: `stillJoined`, `left` (the last one: the group is gone, the groups behind it move up) or `notJoined`. |
| `sendPacket` | `bool sendPacket(Packet<Traits>&& frame) const` | Zero-copy send; ownership moves into the driver. Falls back to `sink(frame.data())` when no `packetSink` is set. |
| `sendFrame` | `bool sendFrame(std::span<std::byte const> frame) const` | The path for layers that build frames in scratch buffers: one copy into a pool packet, then the zero-copy path. |
| `hasIp` | `bool hasIp() const` | `ip != Ipv4Address{"0.0.0.0"}`. |
| `hasV6` | `bool hasV6() const` | `!v6LinkLocal.isUnspecified()`. |
| `sourceFor` | `IpAddr sourceFor(IpAddr dst) const` | Source-address selection (see below). |

`sourceFor` returns `ip` for any IPv4 destination. For IPv6 it returns the link-local
address when the destination is link-local or multicast; otherwise it prefers a DHCPv6
lease (`v6Dhcp`), then a SLAAC global (`v6Global`), and falls back to the link-local.

The chip-level MAC filter is deliberately left off so multicast frames reach software;
the `v4Groups` / `v6Groups` tables are what lets the IP layer accept datagrams addressed
to a joined group.

## How to use it

A driver wires itself into the stack by installing `packetSink` in its constructor; the
driver takes ownership of each packet (all three drivers: `W5500_raw.hpp`, `Cyw43Raw.hpp`,
`Tc6/Tc6Raw.hpp`):

```cpp
explicit W5500Raw(Kvasir::Net::SecretKey key)
  : stack{key} {
    stack.host.packetSink
      = Kvasir::Net::PacketSink<Traits>::template bind<&W5500Raw::stagePacket>(*this);
}

bool stagePacket(Kvasir::Net::Packet<Traits>&& frame) { return txStage.push(std::move(frame)); }
```

`NetStack`'s constructor hands the context its 128-bit key - `HostContext` has no other
constructor, so there is no context without one (`secret`, Isn.hpp) - and points it at the
shared pool; the driver seeds the identity once the link is up:

```cpp
explicit NetStack(SecretKey key) : host{key} { host.pool = &pool; }   // NetStack.hpp
...
host.mac           = Config::mac;        // W5500_raw.hpp / Cyw43Raw.hpp
host.v6LinkLocal = Kvasir::Net::linkLocalFromMac(host.mac);
```

Protocol layers then transmit without knowing the driver:

```cpp
return dst.isMulticast() ? host().sendPacket(std::move(pkt))     // Ipv6.hpp
                          : ndp().sendResolved(nextHop(dst), std::move(pkt), now);
```

## Invariants & gotchas

- A driver sets **exactly one** sink. `sendPacket` prefers `packetSink` and only falls
  back to `sink`; `sendFrame` prefers `packetSink` + `pool` and only falls back to
  `sink`. Installing both makes the span sink unreachable.
- With no sink installed at all, both send functions end up invoking an empty
  `FunctionRef`, which returns a value-initialised `bool` — that is, `false`, "not sent".
  This is safe but silent; there is no diagnostic for a driver that forgot to wire itself.
- `host.pool` must be non-null for `sendFrame` (it copies into a pool packet; without a
  pool it returns `false`). `NetStack` sets it in its constructor; a `HostContext` used
  standalone must set it explicitly.
- The object is shared by pointer across every layer and is *not* interrupt-safe. All
  mutation (DHCP updating `ip`, SLAAC updating `v6Global`, group joins) happens on the
  poll loop.
- The bound sink target must outlive the `HostContext`. This holds because the driver
  owns the `NetStack` that owns the `HostContext`, and the driver is neither copyable nor
  movable — `W5500Raw` explicitly deletes all four copy/move operations for exactly this
  reason.
- `sendPacket` and `sendFrame` always consume the frame. `false` means it was dropped,
  not that the caller still holds it.
- `v4Groups.join`/`v6Groups.join` and `leave` only update the software filter. Emitting the
  corresponding IGMP or MLD report, Leave Group or Done is the caller's job —
  `NetStack::joinMulticast` and `leaveMulticast` do both.

## Known limitations

- The multicast group tables are hard-coded to four entries per family rather than being
  traits knobs, and `join_*` fails silently (returns `false`) once full.
- `sourceFor` ignores the destination for IPv4: it always returns `ip`, with no
  consideration of `subnet` or of a source address matching the outgoing interface.
- `hasIp()` constructs an `Ipv4Address` from the string literal `"0.0.0.0"` on every call
  rather than comparing against a `constexpr` constant.

## See also

- [FunctionRef.md](FunctionRef.md) — the type-erasure mechanism behind the sink.
- [Packet.md](Packet.md) — the buffer type moved through `PacketSink`.
- [Addressing.md](Addressing.md) — `MacAddress`, `Ipv4Address`, `Ipv6Address`, `IpAddr`.
- [NetTraits.md](NetTraits.md) — the `Traits` parameter.
- [TxStagingRing.md](TxStagingRing.md) — the usual destination of a bound `PacketSink`.

# ServiceGroup

## Purpose

`ServiceGroup` is the one list a main loop needs: the pump order, the ready-gating, the
link-loss resets and the admin handler set all derive from it, so they cannot disagree with
each other or with the written order.

```cpp
Kvasir::Net::ServiceGroup group{node, addresses, slook, echo, sink, reboot, led};

while(true) {
    auto const tick = group.poll();
    if(tick.ready) { group.serveAdmin(admin, tick.now, metrics, status); }
}
```

It is a tuple of **references**, deliberately: `main.cpp` stays the wiring diagram, and
construction - with its explicit ports, port classes and dependencies - stays exactly where
it was. What was not worth keeping was that every service then appeared in up to three more
places, and all three failed silently when forgotten: the wired DHCP servers "reported
running and never bound" because their pump call was missing, and a `command()` left off the
admin list answers `unknown command` on one build and works on another.

## Key types / API

From [`ServiceGroup.hpp`](../../src/kvasir/Net/ServiceGroup.hpp), in `net`
(the `Pump` enum lives in `NetTraits.hpp` so a service can declare it without pulling the
group machinery in):

```cpp
enum class Pump { when_ready, always };

template<typename NodeT, typename... Services>
class ServiceGroup {
public:
    ServiceGroup(NodeT& node, Services&... services);
    Tick<Clock> poll();                                   // node, then members, in order
    void serveAdmin(Admin& admin, time_point now, Extra&... extra);
};
```

A member has exactly one pass shape (checked at compile time), taking the
`Tick` from [`Tick.hpp`](../../src/kvasir/Net/Tick.hpp):

```cpp
void service(Tick const&);      // usually a template, so the service names no clock
```

No other form is accepted (`service(time_point now)`, `service()`): a host test
injects time through the same shape, since the tests' `FuzzClock` *is* the
stack's `Clock` and a `Tick` built from it (`NetFuzz::tick()`) carries it.

and may declare:

```cpp
static constexpr auto pump = Kvasir::Net::Pump::always;
// run even while the link is down - reboot, provisioning fallback, the PLCA
// apply: the "pumped OUTSIDE the ready() branch" rule as a type property
// instead of a main-loop comment

static constexpr bool reset_on_link_loss = true;   // plus void reset()
// the group calls reset() when the link generation moved - the per-service
// LinkEpoch preamble, without fifteen copies of it

bool command(CommandLine const&, Writer&);
// picked up by serveAdmin() automatically, in group order
```

`serveAdmin`'s `extra` parameters are for command-ONLY components (metrics, status, fault -
things with no per-pass work): they appear exactly once, there, so it is a second parameter
rather than a second bookkeeping list.

## The reset ordering

Resets run BEFORE the ready gate: the pass that notices a loss usually has `ready == false`,
and a reset that waited for ready would run against the *next* network's first pass instead
of closing out the old one.

## What deliberately stays out

Construction and its arguments; pump order (the tuple order is the written order - nothing
reorders); `Node` itself, which the group holds and does not absorb. A non-service in the
list is a `static_assert` naming what is missing, not a silently never-pumped object.

## Testing

`test/net/test_service_group.cpp`, against a fake node: every shape called in declared
order, the ready gate, `Pump::always`, reset-on-loss (including on a not-ready pass, and
only once per loss), and that `serveAdmin` hands over exactly the command-bearing members.
The gate and the reset dispatch are mutation-verified. `examples/echo_node.cpp` runs the
group over the real driver machinery as part of the host checks.

## The dispatch is measured, not assumed free

The claim "a tuple walk inlines to the hand-written loop" was FALSE at `-Os` as first
written: `std::apply`'s apply/invoke plumbing stayed outlined, and on the T1S board that
cost a measured **1 Mbit/s of download** (7.8 -> 6.8, three runs per build, swept against
both .bss and .text padding to rule placement out; the hand-written loop got it back).
poll() therefore folds over `std::get` directly with `[[clang::always_inline]]` on the
chain - the same lesson as the Tcp.hpp refactor, where the always_inline attributes are
load-bearing. `serveAdmin` keeps `std::apply`: it runs once per pass outside the byte
path, and the measured 7.8 band was achieved with it in place.

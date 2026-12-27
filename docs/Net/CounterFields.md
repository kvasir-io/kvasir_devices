# CounterFields

## Purpose

Named counters without macros.

A driver's health block is a plain struct of counters that something else has to walk by name:
a log line that reports what changed, an admin reply that dumps everything, a diff against the
last sample. Writing those walks by hand is what makes them fall behind the struct — the
application's health report has fallen behind a driver twice in this repository. Generating
them from a preprocessor list fixes that but costs the reader a macro expansion to see what the
type even contains, and hides the fields from the debugger's, the IDE's and the human's first
look.

`CounterFields.hpp` is the third option: the struct stays an ordinary struct and states its own
field table.

## Key types / API

From [`CounterFields.hpp`](../../src/kvasir/Net/CounterFields.hpp), in `net`:

```cpp
template<typename Owner>
struct CounterField {
    std::string_view       name;
    std::uint32_t Owner::* value;
    std::string_view       doc{};
};

template<typename T>
concept CounterRecord = requires {
    { T::fields().size() } -> std::convertible_to<std::size_t>;
};

template<CounterRecord T, typename F>
constexpr void forEachCounter(T const& record, F&& f);

template<CounterRecord T, typename F>
constexpr void forEachChangedCounter(T const& record, T const& previous, F&& f);

template<CounterRecord T>
constexpr bool countersDiffer(T const& record, T const& previous);
```

`f` is called as `f(name, value)`, or as `f(name, doc, value)` when it accepts three arguments
— so a terse admin dump and an annotated log line use the same walk.

## How it works

A record declares its counters as ordinary members and returns a table of pointers to them:

```cpp
struct Health {
    std::uint32_t send_timeouts{};
    std::uint32_t spi_errors{};

    static constexpr auto fields() {
        using F = Kvasir::Net::CounterField<Health>;
        return std::array{
          F{"send_timeouts", &Health::send_timeouts, "SEND_OK never arrived; frame dropped"},
          F{"spi_errors",    &Health::spi_errors,    "SPI receive FIFO overruns"}};
    }
};
```

`fields()` is a **member function**, which matters: a function body is a complete-class context,
so it may take pointers to members declared above it. It is `constexpr` and returns by value,
so each walk below unrolls into exactly the code the hand-written version would have been —
the table never reaches flash unless something takes its address.

`forEachCounter` walks the table and dereferences each pointer-to-member against the record.
`forEachChangedCounter` skips fields that match the previous sample, and `countersDiffer`
is the cheap "is there anything to report at all" test that guards a diff.

The three-argument form is selected with `std::invocable`, so a two-parameter lambda gets
`(name, value)` and a three-parameter one gets `(name, doc, value)` with no tag or overload at
the call site.

## How to use it

Both drivers describe their health this way, so application code has one report path rather
than one per driver:

```cpp
// admin reply: every counter, including the zeroes
Kvasir::Net::forEachCounter(eth.health(), [&](std::string_view name, std::uint32_t value) {
    out.putMetric("drv.", name, value);
});

// periodic log: only what moved
auto const health = eth.health();
if(Kvasir::Net::countersDiffer(health, previous_)) {
    Kvasir::Net::forEachChangedCounter(health, previous_,
        [](std::string_view name, std::uint32_t value) {
            UC_LOG_W("driver health: {} = {}", name, value);
        });
    previous_ = health;
}
```

## Invariants & gotchas

* A field with no row in the table simply never appears in a report. That is visible right
  there in the struct, which is the trade this makes against a macro list: two lines next to
  each other instead of one line somewhere else.
* Counters are `std::uint32_t` only. `CounterField` names a `std::uint32_t Owner::*`; a wider
  counter is reported as two fields.
* `fields()` returns by value. Do not hold a reference to it or to a `CounterField` in it
  beyond the expression that produced it.
* The record must be copyable to be diffed — the caller keeps the previous sample by value.
* Nothing here is a counter *implementation*: incrementing is the owner's business. See
  [Counters](NetStack.md) for the stack's own metrics, which are a different mechanism (they
  have an enabled and a disabled specialisation, so their member list is generated).

## See also

* [W5500Raw](W5500Raw.md), [Cyw43](Cyw43.md), [Tc6](Tc6.md), [Ch390Raw](Ch390Raw.md) — the
  drivers' `Health` blocks that use it.
* [TextWriter](TextWriter.md) — where the walked pairs usually end up.
* [Readiness](Readiness.md) — what the counters mean under load.

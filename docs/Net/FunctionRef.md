# FunctionRef.hpp

## Purpose

`FunctionRef<Signature>` is a non-owning, allocation-free callable reference. It replaces
the C-style `void* context + function pointer` pairs that used to plumb callbacks through
the stack, and it replaces `std::function`, which is unacceptable here because it may
allocate. The result is two pointers wide and trivially copyable, so it can be stored in
`HostContext` and passed around freely without any cost beyond an indirect call. It
exists so that protocol layers can emit frames through a driver they know nothing about,
without templating every layer on the driver type.

## Key types / API

`template<typename Signature> class FunctionRef;` — only the
`FunctionRef<R(Args...)>` partial specialisation is defined.

| Operation | Signature | Meaning |
|---|---|---|
| default construct | `constexpr FunctionRef() = default` | Empty; falsy. |
| bind an object | `template<typename F> constexpr FunctionRef(F& callable)` | Non-explicit. Constrained on `!std::is_same_v<std::remove_cvref_t<F>, FunctionRef>` and `std::is_invocable_r_v<R, F&, Args...>`. |
| bind a member function | `template<auto Method, typename T> static constexpr FunctionRef bind(T& instance)` | Constrained on `std::is_invocable_r_v<decltype(Method), T&, Args...>` (via `std::is_invocable_r_v<R, ...>`). |
| invoke | `constexpr R operator()(Args... args) const` | On an empty `FunctionRef`, returns `R()` and calls nothing. |
| validity | `[[nodiscard]] constexpr explicit operator bool() const` | True when a target is bound. |

State is exactly `void* object_` and `R (*invoke_)(void*, Args...)`.

## How to use it

The stack's sink alias is a `FunctionRef` instantiation (see
[Host.md](Host.md)), and drivers bind a member function into it:

```cpp
// W5500_raw.hpp — Kvasir::Net::PacketSink<Traits> is FunctionRef<bool(Packet<Traits>&&)>
W5500Raw() {
    stack.host.packetSink
      = Kvasir::Net::PacketSink<Traits>::template bind<&W5500Raw::stagePacket>(*this);
}
```

Note the `template` disambiguator: inside a class template, `bind` is a dependent
template name.

## Invariants & gotchas

- **`FunctionRef` never owns anything.** The referenced object must outlive the
  `FunctionRef`. In this codebase that is guaranteed by structure: the driver owns the
  `NetStack` that owns the `HostContext` holding the sink, and drivers delete their copy
  and move operations so the bound `this` cannot dangle.
- The converting constructor takes `F&`, an lvalue reference. It will not bind a
  temporary, so `FunctionRef<...> f = [](){ ... };` does not compile — which is exactly
  the intent, because such a lambda would die immediately. Binding a named local lambda
  compiles and *will* dangle once the lambda leaves scope; that is the one hazard the
  signature does not catch.
- The converting constructor is not `explicit`. A callable lvalue converts implicitly at
  any call site taking a `FunctionRef`.
- An empty `FunctionRef` is a first-class value, not an error. Invoking it is a no-op
  returning `R()`. For the stack's `bool` sinks this yields `false`, which the callers
  already interpret as "not sent" — so a missing driver degrades to dropped frames rather
  than to a crash. Test with `operator bool` if you need to distinguish the two.
- Because invocation on an empty instance returns `R()`, `R` must be default-constructible
  (or `void`). This is not stated as a constraint and will surface as a hard error inside
  `operator()`.
- The signature is matched by invocability, not by exact type. A callable whose return type
  merely converts to `R` is accepted (`is_invocable_r_v` semantics).
- `Args...` are taken by value in `operator()` and forwarded with `std::forward`. For a
  reference parameter such as `Packet<Traits>&&`, `Args` *is* the rvalue reference type, so
  ownership transfer works as written.

## Known limitations

- There is no `const`-correctness distinction: `operator()` is `const` but the stored
  pointer is `void*` and the target is always invoked as non-`const`. A `FunctionRef` bound
  to a `const` object does not compile through the converting constructor unless the
  callable's `operator()` is itself `const`.
- Only the function-type specialisation exists; there is no support for
  `noexcept`-qualified signatures, and no deduction guides, so the signature must always be
  written out explicitly.
- No comparison operators and no way to recover the bound target.

## See also

- [Host.md](Host.md) — `PacketSink`, the only `FunctionRef` alias in the stack.
- [Packet.md](Packet.md) — the type moved through `PacketSink`.

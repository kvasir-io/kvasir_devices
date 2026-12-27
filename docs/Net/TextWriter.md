# TextWriter

## Purpose

`TextWriter<N, Reserve>` is a fixed-size buffer that assembles a plain-text reply and never
overruns, never allocates and never formats.

It exists because a device reply is read by a script, so the format is `<name> <value>` per
line: whitespace separated, no quoting, no escaping. That needs decimal, hex and raw text and
nothing else, which is a fraction of what a printf-style formatter drags into an image where
every KiB of flash is visible.

## Key types / API

From [`TextWriter.hpp`](../../src/kvasir/Net/TextWriter.hpp), in `net`. It is an
application component: nothing in it knows about packets, sockets or addresses — it writes text
into an array.

```cpp
template<std::size_t N, std::size_t Reserve = 0>
class TextWriter {
public:
    static constexpr std::size_t Capacity = N - Reserve;   // what put() may use

    void clear();
    std::string_view view() const;
    std::size_t      size() const;
    bool             empty() const;
    bool             truncated() const;

    void put(std::string_view text);
    void putLine(std::string_view text);                     // put + "\n"
    void putUint(std::uint32_t value);
    void putHex2(std::uint32_t value);                       // two lowercase digits
    void putMetric(std::string_view prefix, std::string_view name, std::uint32_t value);
    void putOctetsDec(std::span<std::byte const> octets, char separator = '.');
    void putOctetsHex(std::span<std::byte const> octets, char separator = ':');

    void putTrailer(std::string_view text);                  // into the reserved tail
};
```

## How it works

Every `put*` call ends in `put`, which clamps to `Capacity` and raises the `truncated` flag if
anything did not fit. Nothing throws, nothing is partially formatted, and the buffer is always
a valid `string_view`.

`Reserve` is the trailer's room: bytes at the end that `put` may not touch and `putTrailer`
may. That is how something stays sayable when the body did not fit — typically the sentinel a
reader keys on. A table that outgrew its buffer used to drop that sentinel, and the reader then
sat there until its own timeout and blamed the device.

`putUint` renders decimal without division tables by taking digits least-significant first
into a 10-byte scratch and reversing them. `putOctetsDec` and `putOctetsHex` take raw
octets — an `Ipv4Address`'s or a `MacAddress`'s `octets` array — so no address type has to be
convertible to text for a report to print one.

## How to use it

```cpp
TextWriter<3072, 14> out{};   // 14 = "truncated\nend\n"

out.put("ipv4 ");
out.putOctetsDec(host.ip.octets);
out.put("\nmac ");
out.putOctetsHex(host.mac.octets);
out.put("\n");

stats.forEach([&](std::string_view name, std::string_view, std::uint32_t value) {
    out.putMetric("net.", name, value);
});

out.put("end\n");
if(out.truncated()) { out.putTrailer("truncated\nend\n"); }

send(out.view());
```

In practice the reserve and the trailer are handled by
[LineCommandServer](LineCommandServer.md), and a handler only calls `put*`.

## Invariants & gotchas

* `Reserve < N` is a `static_assert`: a writer with no room for a body is a bug, not a
  configuration.
* `truncated()` is sticky until `clear()`. Check it once, after the whole reply is assembled.
* `putTrailer` is the only call that may write into the reserve, and it clamps at `N` — call
  it once, at the end.
* `view()` aliases the buffer. It is invalidated by any further `put` and by `clear()`.
* There is no float, no signed integer and no width/padding. That is deliberate: a reader that
  has to parse a formatted number is a reader that can disagree with the writer.
* `putUint` takes `std::uint32_t`. A 64-bit counter is reported as two fields (low and high),
  which is what the sink digest does.

## Known limitations

* No `int`/`float` conversions, no field widths, no alignment.
* No overflow *reporting* beyond the single flag: which write was cut is not recorded.
* Not a stream — there is no flush-as-you-go, so the whole reply must fit `Capacity`.

## See also

* [LineCommandServer](LineCommandServer.md) — the server that owns one of these per reply.
* [CounterFields](./CounterFields.md) — where the `<name> <value>` pairs
  usually come from.

## kv()

`kv(name, value)` writes `<name> <value>\n` - the admin protocol's one line shape, for
string_view and uint32 values. It exists because every command handler was assembling the
line from three put() calls, and the value's newline was the part that got forgotten.

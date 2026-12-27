# LineCommandServer

## Purpose

"Ask the device a question over TCP, get a machine readable answer."

`LineCommandServer<Port>` accepts one connection at a time, reads one line, replies, and
closes. It exists because a device that cannot be attached to a debugger still has to be
interrogated: counters, identity, the digest of what it received, the state of a discovery
search. Pulling those out of a log means the test host needs a J-Link attached; over TCP it is
one `nc` away, and the reply is `<name> <value>` per line, which is one `split()` per line at
the far end.

The commands are **not** in this file. `service()` takes any number of handlers and offers the
line to each; a service that wants to be inspectable implements `command()` and is added to the
call. There is no central switch statement to grow, and no handler knows about any other.

Its companion is [TextWriter](TextWriter.md), which assembles the reply.

It is in the library rather than in each application: the only network thing it touches is
a `TcpConnectionPool::Port`, and everything else here is commands and text. Partial input is
held in a [`LineReader`](#linereader) between passes.

It is **off by default**: a firmware that serves one switches it on in its traits
(`static constexpr bool adminServer = true;`, [NetTraits](NetTraits.md)), and without that a
`LineCommandServer` does not compile. Who may then ask is bounded three ways - see
[Who may ask](#who-may-ask).

## Key types / API

From [`LineCommandServer.hpp`](../../src/kvasir/Net/LineCommandServer.hpp), in `Kvasir::Net`:

```cpp
class CommandLine {
public:
    constexpr explicit CommandLine(std::string_view line);
    constexpr std::string_view line() const;
    constexpr bool             empty() const;
    constexpr std::string_view word(std::size_t n) const;   // 0-based; empty if absent
    constexpr std::string_view verb() const;                // word(0)
    constexpr bool             is(std::string_view v) const;
};

template<typename H, typename W>
concept CommandHandler = requires(H& h, CommandLine const& c, W& w) {
    { h.command(c, w) } -> std::same_as<bool>;
};

template<typename H>
concept HasUsage = requires { { H::usage() } -> std::convertible_to<std::string_view>; };

struct LineCommandConfig {
    std::span<IpPrefix const> allowed{};   // admitted besides fe80::/10 and 169.254/16
    std::string_view          token{};     // the first line a client sends; empty: none
    std::chrono::milliseconds idle{std::chrono::seconds{10}};
};

template<typename Port, std::size_t OutSize = 3072, std::size_t InSize = 128>
class LineCommandServer {
public:
    using Traits = typename Stream::Traits;   // static_assert(Traits::adminServer)
    using Writer = TextWriter<OutSize, 14>;

    explicit LineCommandServer(Port port, LineCommandConfig config = {});

    template<typename... Handlers>
        requires(CommandHandler<Handlers, Writer> && ...)
    void service(Tick<Clock> const& tick, Handlers&... handlers);

    void pauseUntil(time_point until);
    bool busy() const;
};
```

A handler is anything with `bool command(CommandLine const&, Writer&)` returning whether it
recognised the line. `static constexpr std::string_view usage()` is optional and contributes
one item to the generated usage reply.

A handler whose reply can get long also says how long: `static constexpr std::size_t
maxReplyBytes`, the most text one command of it writes (its own lines, without the server's
`end`). The server then does not build with a smaller reply buffer - a `static_assert` in
`service` - and `lineReplyBytes<Handlers...>` is the `OutSize` to give it: the longest
declared reply, the `end` line and the reserved tail, and 3072 at least.

```cpp
template<typename... Handlers>
inline constexpr std::size_t lineReplyBytes;        // the OutSize for a server of these handlers

constexpr std::size_t metricLineBytes(std::string_view prefix, std::string_view name);   // CounterFields.hpp
template<CounterRecord Record>
constexpr std::size_t metricTextBytes(std::string_view prefix);   // every counter of a record
```

The counter table is the long reply there is, and its bound follows from the table itself:
`metricTextBytes<NetCountersT<true>>("net.")` is what the stack's counters come to with
every value at ten digits (4019 bytes for 111 counters), and a link driver's `Health` is a
record of the same kind.

## How it works

Each `service()` pass, in order:

1. **Listen.** `port_.open()`, idempotent, so a port that could not be registered while the
   driver was still coming up is registered as soon as it can be.
2. **Accept**, if no connection is held: `port_.take()` hands over sole ownership of one
   connection (see [TcpConnectionPool](./TcpConnectionPool.md)). A connection from outside
   the bound, or over the session rate, is reset there and the next one looked at - every
   pending one in the same pass. The first one admitted arms the idle deadline.
3. **Drain a pending reply**, if there is one. The reply was assembled in full before any of it
   was sent, and it is handed to the send queue across as many passes as that takes. Only when
   the last byte is queued is the connection closed and the handle released.
4. **Otherwise read.** Bytes are accumulated until a newline arrives (or the input buffer
   fills). With a token set, the first non-empty line must be the token: a wrong one resets
   the session. The command line after it is then handed to each handler in turn until one
   returns true.
5. **Reap.** A connection that has closed, or that has sat idle past its deadline, is released.

If no handler claims the line and the line was not empty, the server writes a usage reply
assembled from the handlers' own `usage()` strings. If the reply overran the writer's body
capacity, `truncated\nend\n` is written into the reserved tail, so a reader keyed on the
sentinel gets one instead of timing out.

## Who may ask

The handlers set things - a radio role, a DHCP server, a fault - so the port is bounded
before any of them sees a line. Each refusal is a TCP reset with nothing read and nothing
answered, and is counted in the stack's metrics ([Counters](../../src/kvasir/Net/Counters.hpp)):

| check | admits | refused, counted in |
|---|---|---|
| source | a link-local peer (fe80::/10, RFC 4291 2.5.6; 169.254/16, RFC 3927 - neither is forwarded by a router, so the peer is on this link) or one inside `LineCommandConfig::allowed` | `admin_sessions_refused` |
| rate | `Traits::adminSessionRate` sessions a second (a `TokenBucket`, 10 by default); a refused source draws nothing from it, so a flood from outside the bound cannot lock the operator out | `admin_sessions_rate_limited` |
| token | with `LineCommandConfig::token` set, a client whose first non-empty line is that token, compared in constant time (`Detail::equalInConstantTime`: every position, whatever the first difference) | `admin_token_failures` |

The prefixes and the token are the **firmware's** configuration, never a literal in the
library: a build option or a provisioning record, handed to the constructor. `allowed` is a
view of the firmware's own array, which must outlive the server (a `static constexpr` one). A
client with a token:

```sh
printf '%s\nmetrics\n' "$ADMIN_TOKEN" | nc 198.51.100.20 8083
```

**None of this is encryption.** The token crosses the link in clear: anyone who can watch
the traffic can replay it, and a host on an admitted link can open sessions until the rate
stops it. The bound keeps strangers on other networks out, the token keeps passers-by on this
one out; TLS is out of scope ([Security](Security.md)).

## How to use it

```cpp
// The firmware's traits: struct MyTraits : Kvasir::Net::BaseNetTraits { static constexpr bool adminServer = true; };
static constexpr std::array<Kvasir::Net::IpPrefix, 1> adminNets{
  Kvasir::Net::IpPrefix::fromText(ADMIN_PREFIX).value()};   // from the build, e.g. "198.51.100.0/24"

// The reply buffer from the handler with the long reply: the counter table, at its longest.
auto const adminPort = clients.open(eth, 8083);
Kvasir::Net::LineCommandServer<decltype(adminPort),
                               Kvasir::Net::lineReplyBytes<NetMetrics::MetricsCommand<Eth>>>
  admin{adminPort, {.allowed = adminNets, .token = ADMIN_TOKEN}};

ApiCommand                      api{};
NetMetrics::MetricsCommand<Eth> metrics{eth};
StatusCommand                   status{eth, api, hostname, currentRole};

while(true) {
    // ... poll, service the other components ...
    admin.service(tick, metrics, status, api, sink, slook);
}
```

A handler:

```cpp
template<typename Writer>
bool command(Kvasir::Net::CommandLine const& cmd, Writer& out) {
    if(!cmd.is("sink")) { return false; }
    if(cmd.word(1) == "reset") { restart(); out.putLine("sink reset"); }
    else                       { report(out); }
    out.put("end\n");
    return true;
}

static constexpr std::string_view usage() { return "sink [reset|on|off]"; }
```

`pauseUntil` is for a handler that is about to pull the network out from under the connection
it is answering — a role switch, a reconfiguration. The queued reply still drains; only reading
the *next* command is held off.

## Invariants & gotchas

* **One command per connection.** There is no session beyond "the token was seen". A client
  that wants two answers opens two connections - and draws two from the session rate. This is
  what keeps the parser stateless, and it is why the deadline can be short.
* **CloseWait counts as connected.** Connections are taken in `Established` *or* `CloseWait`,
  and the canonical `echo metrics | nc host 8083` closes its send side immediately — landing in
  `CloseWait` with the command unread. Testing `established()` here answers nothing and holds
  the slot for the full deadline.
* **Assemble, then send.** A counter table is a couple of KiB, more than a send queue is
  guaranteed to take in one go. A short write that nobody notices is a truncated table that
  looks like a parse error at the far end.
* **Accumulate until the newline.** TCP is a byte stream: `met` and `rics\n` in two segments is
  entirely legal (an interactive `nc`, a PSH boundary, a deliberately-segmenting peer), and
  parsing the first fragment on its own answers "usage" and closes.
* Handlers are visited in the order given, and the first to return true wins. A handler that
  claims lines it does not understand hides everything after it.
* `Writer` is a template parameter of the handler's `command()`, not a fixed type — a handler
  written against `auto&`/a template stays usable at any buffer size.
* The input buffer defaults to 128 bytes because the longest command in use is 106
  (`mode sta <32-char ssid> <63-char passphrase>`); a 96-byte buffer silently truncated the
  passphrase and reported success. The token is a line of its own, so it does not eat into
  that; it must fit the buffer (at most `InSize` characters), or no session is ever admitted
  (logged once, at construction).
* An empty line is skipped, before the token as after it, and does not move the idle deadline:
  a client that sends nothing else is dropped at the deadline like a silent one.

## Known limitations

* The token is a shared secret in clear text: no per-user identity, no replay protection, no
  TLS. The source bound is an address check, so it trusts that an admitted prefix is not
  spoofable from outside (link-local addresses are not routed; a configured prefix should be
  one the network filters at its edge).
* One connection at a time: a second client waits until the first is answered or times out.
* No streaming replies — a reply must fit the writer, and anything larger is truncated rather
  than paginated. A handler that declares `maxReplyBytes` cannot be cut (the server does not
  build too small for it); one that declares nothing can, and says so with the `truncated`
  line. The counter table was cut that way once: counters had been added, the fixed 3072
  bytes no longer held them, and the last lines - a link driver's and the pools' - were
  missing at the far end, where a missing counter reads as zero.
* The reply is assembled in one pass, so a handler cannot report progress on something slow.
* `usage()` is a flat list; there is no per-command help.

## LineReader

From [`LineReader.hpp`](../../src/kvasir/Net/LineReader.hpp), in `Kvasir::Net`:

```cpp
template<std::size_t N>
class LineReader {
public:
    template<typename Stream>
    std::optional<std::string_view> readLine(Stream& stream);   // without its terminator
    void        clear();
    std::size_t pending() const;
};
```

The accumulate-until-newline buffer, on its own so a client reading a reply can hold one
too. TCP is a byte stream: `"met"` and `"rics\n"` in two segments is legal, and a reader
that parsed the first fragment on its own answered `usage` and closed. A line ends at LF, CR
or CRLF. A buffer that fills without a newline is returned as a line — the only other way a
peer can be answered rather than waited on. What follows the terminator is **kept** for the
next `readLine()`: the token line and the command behind it arrive in one segment. It is
moved down at the start of that next call, which is what keeps the returned view valid until
then. A CR that ends a read with its LF still in flight leaves the LF as an empty line.

## See also

* [TextWriter](TextWriter.md) — the reply buffer and its formatting primitives.
* [TcpConnectionPool](./TcpConnectionPool.md) — where the single
  connection comes from (`Port::take`).
* [Security](./Security.md) — what exposing a command port means.

## The `end` line is the server's

The server appends the `end\n` terminator after any non-empty reply - the usage line
included, which would otherwise go out unterminated and hold the client until the idle
deadline. Handlers write the body only, and `test_line_server` goes red if the server stops
appending it. The truncation trailer (`truncated\nend\n`) carries its own and overrides.

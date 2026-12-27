# Tcp.hpp

## Purpose

`Tcp.hpp` implements a compact but functionally complete RFC 793 state machine
in software, running over raw Ethernet frames. It is shaped by two constraints:
everything is statically sized from `NetTraits`, and the engine runs
synchronously inside the poll loop with no threads and no timers other than the
`time_point` handed to `service()`. Within that it carries what a TCP on a real
link needs: RFC 5681 congestion control with NewReno and RFC 6675 SACK
recovery, out-of-order receive, delayed ACK, and the MSS, window-scale,
timestamp and SACK options (each a `TcpFeatures` switch). What it leaves out is
listed under [Known limitations](#known-limitations) and in
[Readiness](Readiness.md#what-is-not-there).

## Key types / API

```cpp
enum class TcpState : std::uint8_t {
    Closed, Listen, SynSent, synReceived, Established,
    FinWait1, FinWait2, CloseWait, Closing, LastAck, TimeWait
};

namespace tcp_flag {
    inline constexpr std::uint8_t Fin = 0x01, Syn = 0x02, Rst = 0x04,
                                  Psh = 0x08, Ack = 0x10, Urg = 0x20;
}

// A position in 32-bit sequence space. It wraps, so it has no total order:
// < > <= >= are deleted (a compile error that names seq_lt & co.), == stays.
class Seq {
public:
    constexpr explicit Seq(std::uint32_t raw);
    std::uint32_t value() const;              // the wire value, and only that
    friend std::uint32_t operator-(Seq to, Seq from);   // forward distance, mod 2^32
    friend Seq operator+(Seq, std::integral auto);       // and -, +=, -=, ++
};
std::int32_t signedDistance(Seq to, Seq from);

// Wraparound-safe comparisons: within half the sequence space.
bool seq_lt(Seq a, Seq b);    // also before(a, b)
bool seq_leq(Seq a, Seq b);
bool seq_gt(Seq a, Seq b);    // also after(a, b)
bool seq_geq(Seq a, Seq b);
bool inWindow(Seq x, Seq first, Seq last);   // first <= x <= last, walking forward
```

Every sequence and acknowledgement number in the engine is a `Seq`: the
connection's `iss`, `sndUna`, `sndNxt`, `rcvNxt`, `rcvAdv`, `finSeq`,
`rttSeq`, `recover`, the SACK edges and `retxPtr`, the parsed segment's
`seq`/`ack`, and the timestamps (`tsVal`, `tsEcr`, `TS.Recent`), whose clock
wraps the same way. So does the out-of-order cache's arrival stamp. Raw
integers come in through the explicit constructor where the header and the
options are parsed and leave through `value()` where they are written. A
plain `<` on such a counter is wrong after the wrap. It is net's own copy of
`Kvasir::Rollover`'s idea, since the stack includes nothing but the standard
library - but `a - b` here is the unsigned forward distance, not a signed one.

### TcpConnection

```cpp
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits,
         std::size_t TxN = Traits::tcpTxBytes, std::size_t RxN = Traits::tcpRxBytes>
struct TcpConnection {
    TcpState state{TcpState::Closed};
    bool used, isServer, accepted, abortedFlag;

    IpAddr        remoteIp{};
    std::uint16_t localPort{}, remotePort{};

    Seq iss, sndUna, sndNxt;   std::uint32_t sndWnd;   // send space
    Seq sndMax;                  // highest sent before a path-MTU rewind
    Seq rcvNxt;                 std::uint16_t mss{536};  // receive space
    std::uint16_t lastAdvWnd{0};

    ByteRing<TxN> tx{};   // front byte has seq == sndUna
    ByteRing<RxN> rx{};   // in-order data for the application

    bool closeRequested, finSent, peerClosed;   Seq finSeq;
    bool rtoRunning;  time_point rtoDeadline;  Millis32 rto;
    std::uint8_t retries;  time_point timeWaitDeadline;

    // application API - only touches the rings and flags
    bool established() const;    // state == Established
    bool closed() const;         // state == Closed
    bool aborted() const;
    std::size_t available() const;   // rx.size()
    std::size_t sendSpace() const;   // tx.freeSpace() while open(), else 0; with a shared arena
                                     // no further than a segment past the peer's window
    std::size_t send(std::span<std::byte const> data);        // bytes accepted
    std::span<std::byte> receive(std::span<std::byte> buffer);
    void close();                // request orderly shutdown
    void resetState();          // back to idle without zeroing the rings
};
```

### Tcp (the engine)

```cpp
// Every size from Traits (tcpConnections, tcpListeners, tcpTxBytes, tcpRxBytes).
template<typename Clock, typename Traits = DefaultNetTraits>
struct Tcp : private TcpOptions<Clock, Traits>,      // Seg, parse(), buildOptions() - TcpOptions.hpp
             private TcpSack<Clock, Traits>,         // the sender's scoreboard   - TcpSack.hpp
             private TcpCongestion<Clock, Traits> {  // cwnd, MSS, RTO helpers     - TcpCongestion.hpp
    using Conn = TcpConnection<Clock, Traits>;
    using Seg  = typename TcpOptions<Clock, Traits>::Seg;   // the parsed segment
    struct Listener { std::uint16_t port{}; bool active{false}; };

    static constexpr std::size_t connectionCount = Traits::tcpConnections;

    std::array<Conn, Traits::tcpConnections>   conns{};
    std::array<Listener, Traits::tcpListeners> listeners{};

    Tcp(HostContext<Traits>& h, L3<Clock, Traits>& l);

    Conn* connect(IpAddr ip, std::uint16_t port, time_point now);
    bool  listen(std::uint16_t port);
    Conn* accept(std::uint16_t port);
    void  release(Conn* c);

    void onSegment(L4In const& pkt, time_point now);
    void service(time_point now);
};
```

Applications normally use `TcpStream<Stack>` (`Handles.hpp`), a move-only
handle that forwards `receive`/`send`/`close`/`established`/`closed`/
`available`/`writable`/`remoteIp`/`remotePort`/`localPort` and releases the
slot on destruction, plus `TcpConnectionPool<Eth, N>` which pools those handles.

### Where the engine's pieces live

`Tcp.hpp` is the state machine and the receive and transmit paths. The rest of
the engine is in headers of its own, each readable without the state machine:

| Header | Holds |
|---|---|
| `TcpTypes.hpp` | states, flags, option kinds, `Seq` arithmetic, the optional per-connection state |
| `TcpConnection.hpp` | the connection record and its application API |
| `TcpOptions.hpp` | `TcpOptions`: the parsed segment `Seg`, `parse`, `buildOptions`, what a SYN's options negotiate (`negotiateWscale`, `negotiateOptions`), our TSval |
| `TcpSack.hpp` | `TcpSack`: the sender's SACK scoreboard - `updateScoreboard`, `pipe`, `nextHole` |
| `TcpCongestion.hpp` | `TcpCongestion`: congestion window, MSS (`effectiveMss`, `negotiatedMss`) and RTO arithmetic (`armRtoFresh`, `stopRto`) |
| `TcpOutOfOrder.hpp` | the out-of-order receive cache and the SACK blocks it reports |
| `TcpBacklog.hpp` | the listen backlog: `TcpHalfOpen`, an inbound handshake waiting for its third leg, and the table of them (`tcp.backlog` entries, the oldest evicted when full) |

`TcpOptions`, `TcpSack` and `TcpCongestion` are empty structs of static
functions over a connection. `Tcp` inherits them privately and names every
function it calls with a using-declaration, so the engine calls them as it
called its own members: the object is no bigger, and each is still an inline
function defined in its class. What decides *when* they run - `onAckAdvanced`,
`sackRecovery`, `retransmit` - stays in `Tcp.hpp`, because it also sends.

## Data flow

### Receive

1. `NetStack` produces an `L4In` with `proto == 6` and calls
   `tcp.onSegment(pkt, now)`.
2. `onSegment` verifies the transport checksum over the pseudo-header
   (`l4ChecksumIp(...) != 0` → drop), then `parse()`s the 20-byte fixed
   header, honours the data offset and scans the options for MSS (kind 2, len
   4); NOP and end-of-options are handled, everything else is skipped by
   length.
3. `find(dport, src, sport)` looks for a non-`Closed` connection matching the
   full four-tuple. On a hit, `process()` runs the state machine.
4. On a miss: a bare SYN for a port with an active listener triggers
   `passiveOpen`, which allocates a slot, records `rcvNxt = seq + 1`,
   negotiates `mss = min(Traits::tcpMss, peerMss)` (536 when the peer sent no
   option), and emits SYN|ACK. Anything else that is not itself an RST gets a
   stateless RST from `sendRst`.
5. `processSynchronized` does four things in order: the acceptability test of RFC 9293
   section 3.10.7.4's first step (`acceptability`, table 6: a segment none of whose sequence
   numbers lies in the receive window is answered and dropped, `refuse`), acknowledgement
   processing (a segment without the ACK bit dropped, the fifth step's first sentence;
   the ACK's range first, then advance `sndUna`, consume the transmit ring,
   restart or stop the RTO, detect a FIN being acked), in-order data acceptance (only when
   `s.seq == c.rcvNxt`, clamped to `rx.free_space()`), and FIN handling (only
   when the FIN's sequence number equals `rcvNxt`). Any data segment sets
   `dataArrived` / `finArrived`, so an out-of-order segment produces a duplicate
   ACK that tells the peer to retransmit - one, at once (RFC 5681 section 3.2). A FIN alone
   ahead of a hole is such a segment too, kept or not; it used to draw
   no acknowledgement at all, the data phase answering only data and the FIN phase only the
   FIN it takes. The send window is taken only from a segment at
   least as new as the one that last set it (RFC 9293 section 3.10.7.4: `sndWl1`, `sndWl2`,
   and `SND.UNA =< SEG.ACK`): an acknowledgement the network held back shut an open window,
   and the data behind a window update, arriving late, opened a shut one.
6. An RST in any non-`Closed` state calls `abort()`, which sets `abortedFlag`
   and moves to `Closed` while leaving the receive ring readable; the send ring is
   emptied there (below).

### Transmit

1. The application calls `send()`, which appends to `tx` and returns the number
   of bytes accepted. It refuses outside `Established`/`CloseWait` and after
   `close()`.
2. Nothing goes on the wire until `service(now)` (i.e. `NetStack::serviceFast`)
   runs `sendData`:
   - `inFlight = sndNxt - sndUna`; the usable window is
     `max(sndWnd, 1) - inFlight` (the `1` is the zero-window probe).
   - `seglen = min(unsent, mss, usable)`.
   - **Nagle**: a partial (`< mss`) segment is held back while any data is
     still in flight, so it coalesces into a full segment or waits for the ACK.
     Without this a bulk sender emits a full segment plus a half-empty one, and
     every half-empty frame still pays a full MACRAW `SEND_OK` wait.
   - **Silly window avoidance** (RFC 9293 section 3.8.6.2.1, `windowCutHolds`): a
     segment that the peer's window cuts short, with more queued, goes at once
     from half a segment on, and waits for the override timeout (200 ms) below.
     Where there cannot be half a segment, half of what there can be is enough: of
     what fits behind the full one in a window of less than two, and of the
     largest window of a peer that never offered a whole segment.
     What it does for a Linux reader with a small receive buffer that reads as fast as data comes:

     | `SO_RCVBUF` | segments below 100 octets without it | with it | rate |
     |---|---|---|---|
     | 4096 | 25 of 100 | none | +20 % (95 % interval +12 to +28) |
     | 6000 | 13 of 100 | none | +5 % (-3 to +12): no difference shown |
     | the default | none | none | +3 % (-7 to +12): no difference shown |
   - The segment is copied out of the ring into a `Traits::tcpMss`-sized stack
     buffer and handed to `emit`. If `emit` returns `false` the loop breaks
     **without advancing `sndNxt`**, so the segment is simply retried on the
     next tick instead of being lost until the RTO fires.
3. `emit` builds the header (with an MSS option on SYN), advertises
   `min(rx.free_space(), 0xffff)` as the window, checksums with the
   connection's own address as the source (`localIp()`), and calls
   `l3().sendFrom(localIp(), remoteIp, IpProto::Tcp, …)`. `lastAdvWnd` is only updated when
   the frame was actually accepted, so a dropped window update is retried.
4. `service` also handles TimeWait expiry, RTO expiry (`retransmit`), the
   window-reopen ACK, and `maybeSendFin`.

A pass visits every connection once and begins behind the last one that sent new
data (`nextToSend_`). The driver's staging ring takes a few frames a pass, and what
one connection stages the next finds taken. Begun with the first of the table every
time, a pass gave the first ones what the link let go and the last ones nothing,
their ACKs included: of eight downloads on a simulated radio (16 staging frames, 4 of
them kept back) six moved nothing in 8 s; now each moves 0.98 of an even share or more,
and one alone as much as before (`test_sim_downloads`). That is with a client that
acknowledges every segment. A Linux client that delays its ACKs sends one for two segments
or more, as many as came until its application read: of four downloads from a W5500 to it
the least keeps 0.95 of an even share, 0.03 before. With a client that acknowledges strictly
every second segment, and a single one after 40 ms, as this stack does, one of the four
still starves on a simulated W5500: 0.02, before and now. Moved one place further a pass
instead, the connection behind idle ones would come first more often than the others. The
other half is `TcpConnectionPool`: the order the application is served in decides who gets
the arena's blocks.

The price: eight downloads on a simulated 10BASE-T1S device move 8.2 Mbit/s together
instead of 8.7. An even part of its arena is two or three blocks of 1 KiB a send ring,
and nearly half of the segments are partial ones; before, one ring had most of the
blocks.

`retransmit` doubles `rto` up to `Traits::tcpRtoMax` (60 s by default, RFC 6298
section 2.5's floor for a ceiling), aborts the connection after
`Traits::tcpMaxRetries`, and resends the SYN, the SYN|ACK, the oldest unacked data
segment (from `sndUna`), the FIN, or a bare ACK depending on state.

### The listen backlog

A SYN to a listening port takes no connection slot. `passiveOpen` writes a
`TcpHalfOpen` into `backlog` - what the SYN offered, our ISS, the window our
SYN-ACK promised - and sends the SYN-ACK from it (`sendHalfOpen`, options through
the same `synOptions` writer a connection's SYN uses). `serviceBacklog` resends it
with the RTO backed off and gives up after `tcpMaxRetries` with a RST (243 s with the
default traits, as an unanswered SYN). The third
leg `promote`s the half-open into a slot of `conns` as the SYN-RECEIVED connection
it describes and processes the ACK there - once its sequence number is found in the
window the SYN-ACK offered (RFC 9293 section 3.10.7.4's first step, asked before the
acknowledgement establishes, as Linux's tcp_check_req asks tcp_in_window; outside it
the segment is answered with an ACK and the half-open stays, with or without the ACK bit,
which tcp_check_req asks behind the window too, `test_tcp_discards`). A
simultaneous open's SYN-RECEIVED asks the same of its connection. With timestamps agreed
and `paws` on, every segment to a half-open but a reset is judged by PAWS first against
the SYN's TSval, as tcp_check_req asks tcp_paws_reject of the request's ts_recent: one it
refuses (`tcp_paws_dropped`) - the third step, octets, a FIN, a segment without the ACK
bit - is answered with that ACK and dropped, so a stale third step establishes nothing. A
reset is judged by its sequence number alone, as a connection's is (RFC 7323 section 5.2:
it "MUST NOT be subjected to the PAWS check"; Linux's request socket judges it). A SYN
with TSval 0 judges nothing that follows, and the connection's TS.Recent is the third
step's TSval ([timestamps](#timestamps)). An acknowledgement number
other than ISS+1 is reset before PAWS is asked. The backlog's
answer is limited as a connection's is, one each `tcpOutOfWindowAckInterval` unless
the segment carries octets or a FIN and no SYN, and its time is the one the
handshake's challenge to a reset in its window keeps (`TcpHalfOpen::answeredAt`):
Linux's tcp_check_req answers under tcp_oow_rate_limited with the request's own
last_oow_ack_time, which tcp_reqsk_send_challenge_ack asks too. A reset is in that
window up to its right edge, RCV.NXT plus the window offered, the edge included for one
that occupies no sequence number - no octet, FIN or SYN (tcp_check_req's tcp_in_window;
RFC 5961 section 3.2's bound left it out). The peer's SYN repeated (its ISN again, no
ACK, and with timestamps agreed and `paws` on a TSval PAWS does not refuse against the
first SYN's, as tcp_check_req asks tcp_paws_reject: a client whose SYN-ACK was lost)
draws the SYN-ACK again at once under the same limit (`tcp_syn_acks_repeated`; held
back, `tcp_out_of_window_limited`), as tcp_check_req re-sends it for a "pure
retransmitted SYN" (inet_rtx_syn_ack). That SYN-ACK restarts the handshake's
retransmission timer with the interval it waits now and leaves the count of its firings
alone, as Linux re-arms the request's timer (mod_timer_pending with reqsk_timeout): left
on its deadline, the timer's own copy often followed within milliseconds and drew a
challenge from a client the first had established. The third step is then no longer
timed by the clock (two copies are out: Karn, `test_tcp_handshake_rtt`). Any other SYN -
at another ISN (a peer that started over), or one PAWS refuses (`tcp_paws_dropped`) - is
answered as a segment outside the window is, `<SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK>` under
the same limit, and the handshake waits on: a peer that did start over answers it with a
reset at RCV.NXT, which ends the handshake, and its next SYN opens a new one. Linux
answers so outside the window and resets the request for a SYN inside it
(embryonic_reset), as RFC 9293 section 3.10.7.4 returns it to LISTEN; here a SYN in the
window ends nothing either (RFC 5961 section 4.2's challenge). All are counted
`tcp_duplicate_syns` (`test_tcp_discards`). Left to the timer alone, a lost SYN-ACK cost
the client the next interval of its own SYN timer: in a model with every frame lost on
its own at 20 %, the connects that get no SYN-ACK within a minute fall from one in 7 800
to one in 15 400 - what is left is the client's SYNs all lost. With every slot
taken the ACK is dropped (`tcp_connections_refused`) and the half-open kept, so the
peer's next segment retries; the shared arena is not asked again. A SYN that comes while the shared arena has no block to
spare for either ring waits in the backlog unanswered ([Buffers](Buffers.md)): a
SYN-ACK would tell the peer that it is connected to somebody who cannot answer. After 1 s,
when the peer sends the SYN again (RFC 6298 section 2), it is given up
(`tcp_arena_refused`). When the backlog is full one that waits so gives way to the new
SYN, else the oldest half-open (`tcp_half_open_recycled`) - RFC 4987 section 3.5's SYN cache - unless
its last SYN-ACK went out less than `tcpRtoMin` ago: then the new SYN is dropped
(`tcp_syns_backlog_full`) and its sender sends it again. The oldest is the one whose last
SYN-ACK is oldest, not its SYN: a half-open whose SYN-ACK was lost and sent again - on the
client's repeated SYN or by its own timer - has an ACK on the way as much as a new one,
and judged by its SYN a burst of newer SYNs took it over and its client's ACK drew a reset
(`test_net_security`; `test_sim_tcp`'s burst cells). A client opening more connections at once than the
backlog holds otherwise lost the oldest ones: their ACKs, on the way while newer SYNs
took the entries over, found nothing and drew a reset. The cost: a client gets a place
only during a flood slower than one SYN per entry in `tcpRtoMin` (with 8 entries,
40 a second), not one per entry in its round trip. A SYN flood fills the backlog and
nothing else.

### TIME-WAIT

The active closer waits `tcpTimeWait` (2·MSL; 10 s by default against RFC 9293
section 3.6.1's four minutes - the pool is small and every TIME-WAIT holds a slot).
A RST does not end it (RFC 1337 section 3, `tcp_time_wait_rst_ignored`). The peer's
FIN again is acknowledged again and restarts the timer; any other segment that is not
acceptable - one at another sequence number (a keepalive, a probe), octets after the
FIN - is answered with an ACK as in every state (RFC 9293 section 3.10.7.4, first step;
Linux's tcp_timewait_state_process, TCP_TW_ACK), the answer to an empty one rate limited
as there (`refuse`), and leaves the timer alone; an acknowledgement at `rcvNxt` gets no
answer (`test_tcp_active_open`). A SYN on
the same four-tuple, to a port that still listens, opens the next incarnation only
when `mayReopen` says it is provably newer (RFC 6191 section 2: a higher timestamp
when both incarnations use them, else a sequence number above the old FIN's) and
is otherwise dropped silently (`tcp_time_wait_syn_dropped`). The new incarnation's
ISS is held above every sequence number the old one used (RFC 9293 section 3.6.1).

**Under slot pressure the linger gives way.** When a new connection - `connect()` or
a peer's completed handshake - finds no slot free, the connection that has been in
TIME-WAIT longest *and that no application holds any more* is given up for it
(`tcp_time_wait_recycled`; `Tcp::alloc`). Such a slot does one thing only: it
acknowledges the peer's FIN again should our last ACK be lost; refusing a connection
for that is the worse trade, and without it a client that closes first gets
`tcpConnections / tcpTimeWait` connections a second, sustained (eight slots: 0.8).
lwIP gives up its oldest TIME-WAIT connection the same way, and Linux bounds how
many it keeps. The
cost: that peer's FIN, if it is sent again, meets no connection and draws a reset.
A TIME-WAIT connection whose handle the application still holds is never taken -
release the handle when done. `Traits::tcpTimeWaitGivesWay = false` switches it
off: the linger is then always served out.

With none in TIME-WAIT, the connection in FIN-WAIT-2 *that no application holds any more*
and whose wait ends first gives way (`tcp_fin_wait2_recycled`). The peer has acknowledged
everything we sent, our FIN too, and what it still sends nobody reads; it is told by the
reset it would have had at the end of `tcpFinWait2`. Without it as many clients as there
are slots, sending on behind an answer that refused them, kept every other peer out for
that minute. The cost: a client that has not read its answer yet may lose it to the reset.
A connection in any other state is never taken: one whose answer or FIN the peer has not
acknowledged keeps its slot until the retransmission limit or `tcpUserTimeout`. One exception,
for a client that comes in at a port of the service class: with no slot left it takes that of a
connection *of the same class* that no application holds, that we have closed and whose peer has
let three timeouts in a row pass (`tcp_silent_recycled`; of several the one heard of last the
longest ago). It is what somebody meets who lost the connection to the service port and comes
back. What the application had written and the peer has not acknowledged is lost with it. A peer
that acknowledges, however slowly it reads, keeps its connection. And one the application still
holds is never taken: with every slot in use, or every block, the next client of that port waits
until the application lets go of it or the retransmission limit or the keepalive ends it - a
service that drops a silent session itself is reachable sooner. A
connection that then finds no slot is refused.

With `tcpTimeWaitGivesWay` off a released connection in FIN-WAIT-2 counts as a slot to have until
the peer's FIN comes; from then on it serves out its linger, and the last slot (Buffers.md, the
pair for the service class) is free only when that ends.

**FIN-WAIT-2** waits `tcpFinWait2` (60 s, Linux's tcp_fin_timeout) for the peer's next
segment once it has acknowledged our FIN - whether or not a handle still holds the
connection, because a service that closes keeps its handle until `closed()`. While a handle
holds it, each segment from the peer starts the wait again: a half-close (RFC 9293 section
3.6), the peer still sending and the application reading, is never cut off; only a silent
peer is (`tcp_fin_wait2_timeouts`, `TcpCloseReason::finWait2`). With the handle gone nobody
reads what the peer still sends, and nothing starts the wait again: the connection ends
`tcpFinWait2` after the last segment before the release or after our FIN was acknowledged,
whichever is later, and the peer is told by a reset. Nor do octets that arrive there count as
progress for `tcpUserTimeout` while the peer does not take the answer (`test_tcp_released_unread`).

**Letting go with data unread is a reset, behind the answer.** RFC 9293 section 3.6.1 (SHLD-3; RFC 1122 section
4.2.2.13): a host that closes "while received data is still pending", or gets new data after its close, sends a RST
"to show that data was lost". The close meant here is the handle's end (`Tcp::release`: `TcpStream::reset()`, its
destructor), after which nobody can read; `close()` with the handle held is the half-close, the application reads on
and nothing is reset. When the reset goes depends on two things - whether part of what the application sent is still
unacknowledged, and whether the peer has sent something nobody reads, waiting at that moment or arriving since:

| on the way | unread | the peer gets | the slot is free |
|---|---|---|---|
| nothing | yes | a reset in the next service pass | with it |
| nothing | not yet | a FIN; a reset at its first new octet | with that octet; else behind the peer's FIN or FIN-WAIT-2 |
| an answer | yes | the rest of it and a FIN; a reset when that FIN is acknowledged | with that acknowledgement |
| an answer | no | the rest of it and a FIN | behind the peer's FIN or FIN-WAIT-2 |

So a service may answer and let go without having read everything - 431 to a header that is too long, 413 to a body -
and needs nothing for it. While the answer is on the way what the peer sends is acknowledged and not kept
(`queueReceived`), and its room shrinks by it (`HybridRxQueue::forget`): the window closes on a peer that goes on sending
as it does before a reader that has stopped. A peer that never takes the answer ends with the retransmission limit,
`tcpUserTimeout` or the keepalive, as before. Linux sends the reset at the close and throws away what it has not sent
(net/ipv4/tcp.c, `tcp_close`). What it cannot help with: at a reset the peer's TCP may throw away what its application
has not read yet (section 3.10.7.4: "all segment queues should be flushed"). Linux as the peer hands out what it has
received, then the end the FIN said; another system may lose the last part of an answer its application is slow to read.
A service that must not risk that reads to the peer's FIN before it lets go.

The queue's packets and blocks go back in the call that lets go. New octets are those past RCV.NXT, the one of a
zero-window probe among them; a FIN alone, an acknowledgement or octets that came before are none. Once both sides have
sent their FIN (CLOSING, LAST-ACK, TIME-WAIT) letting go changes nothing on the wire: section 3.10.5 has no reset there.
Each such reset counts in `tcp_unread_resets`, and in `tcp_resets_sent`.

`maybeSendFin` waits until `closeRequested` is set and everything queued has been
*sent* (`sndNxt - sndUna == tx.size()`: RFC 9293 section 3.10.4, "until all preceding
SENDs have been segmentized"), then emits FIN|ACK behind the last data segment and
moves `Established → FinWait1` or `CloseWait → LastAck`. It does not wait for that
data to be acknowledged: a peer with nothing to send back delays the acknowledgement
(Linux up to 200 ms), the retransmission timer - 200 ms at least - then resent the
tail, and every close with data in flight came 200 ms late with one needless
retransmission. Data and the FIN are outstanding together afterwards: the timer
resends the oldest of them (`resendOldest`: data while the ring holds any, then the
FIN), SACK recovery resends the data of a hole that ends in the FIN's number, and a
FIN that `sndNxt` no longer counts (a path-MTU rewind) goes again behind the data - in
FIN-WAIT-1, CLOSING and LAST-ACK alike. In the two states where nothing new is sent the service
pass sends what such a rewind took back (`sndNxt` behind `sndMax`) without waiting for a timer:
an acknowledgement up to the rewound `sndNxt` stops it, and a CLOSING connection rewound that way
sent nothing again and never ended (fuzz_tcp's way out).
Once the application has closed, Nagle holds nothing back either (`shortSegmentHolds`): no
more data will come to fill the segment.

The **window-reopen ACK** in `service` is subtle and load-bearing: if the
application drains the receive ring so the window grows from below one MSS back
to at least one MSS, an unsolicited ACK is sent. A peer parked at a zero window
has nothing else to trigger a segment from us, so a one-way transfer would
deadlock the first time the ring filled.

## How to use it

Server side, using the RAII handles and the connection pool:

```cpp
Kvasir::Net::TcpConnectionPool<Eth, Eth::TcpPoolSize> clients{};

auto echoPort = clients.open(eth, 8080);   // listens; scoped to port 8080

// each poll iteration:
echoPort.accept([](Eth::TcpStream& conn) {
    UC_LOG_D("connected from {}:{}", conn.remoteIp(), conn.remotePort());
});

echoPort.service([](Eth::TcpStream& conn) {
    std::array<std::byte, 2048> buf{};
    // Echo: only read as much as we can immediately send back.
    std::size_t const room = conn.sendSpace();
    auto const in = conn.receive(std::span{buf}.first(std::min(buf.size(), room)));
    if(!in.empty()) {
        conn.send(in);
    } else if(!conn.established() && !conn.closed() && conn.available() == 0) {
        conn.close();
    }
});
```

`Port::service` visits only the connections on that port and resets any handle whose
stream reports `closed()`,
which is what returns the pool slot to the stack.

Client side:

```cpp
auto stream = eth.connectTcp("192.0.2.10"_ip, 1234);   // TcpStream<Stack>
// or, family-agnostic:
auto stream6 = eth.connectTcp(Kvasir::Net::Ipv6Address{"fe80::1"}, 1234);
```

Sizing:

```cpp
struct SmallNetTraits : Kvasir::Net::DefaultNetTraits {
    static constexpr std::size_t tcpConnections = 4;
    static constexpr std::size_t tcpRxBytes     = 2048;
    static constexpr std::size_t tcpTxBytes     = 2048;
};
```

A connection costs `tcpTxBytes + tcpRxBytes` plus ~100 bytes of state; the
defaults (8 KiB + 8 KiB, 20 connections) dominate the stack's memory footprint.

## Invariants & gotchas

- **`used` means "an application handle exists", not "this slot is busy".**
  The distinction is the whole slot-lifetime contract. `alloc()` hands out a
  slot only when `!used && state == Closed`, and `service()` only recycles a
  slot when `used == false`, so a slot marked `used` is waiting for the
  application to call `release()` — which happens when a `TcpStream` is
  destroyed.

  `promote()` sets `used` when the third leg arrives, but the application
  cannot receive a handle until `accept()` succeeds. A connection that dies
  before then (reset or timed out between the handshake and `accept()`) has
  no owner and no one who could ever release it, so `toClosed()` reclaims it
  explicitly:

  ```cpp
  if(c.isServer && !c.accepted) { c.used = false; }
  ```

  Without that line every such connection leaks a slot permanently - when SYNs
  still took slots, roughly `tcpConnections` unanswered half-opens left the
  device silently ignoring every future SYN until it was rebooted, a remote,
  trivially reachable denial of service. Accepted connections deliberately do
  **not** get this treatment: their slot must stay reserved while the
  application still holds a handle to it.
- **Initial sequence numbers are keyed, not clocked.** `genIss` is RFC 6528's
  `M + F`: the 4 us timer plus SipHash-2-4 of the four-tuple under
  `HostContext::secret`, the 128-bit key `NetStack` takes at construction
  (`Isn.hpp`). The timestamp offset is the same PRF with a tag in front, of the
  four-tuple alone (RFC 7323 section 5.4). A constant key makes every ISN the
  device will ever choose computable from this source code. See
  [Security](Security.md).
- **A reset is only obeyed at exactly `rcvNxt`** (RFC 5961) - or, while SACK is
  agreed, at the right edge of the right-most SACK block (`Tcp::atRightmostSackEdge`,
  `TcpOutOfOrder::rightmostSackEdge`: the furthest end of what is parked beyond `rcvNxt`,
  one past the peer's FIN where that is kept with it, as Linux's `end_seq` counts it),
  if the window reaches it, as Linux's tcp_validate_incoming has it. A sender that gives
  up numbers its reset at the highest it sent (`sendRstFor`); behind a hole the receiver
  has SACKed everything else that number is the block's end, and with the ring out of
  room it is the window's right edge, where it used to be dropped
  (`tcp_rst_ignored`) and the receiver's side waited for its own retransmission limit
  (`test_tcp_reset_at_sack_edge`).
  In-window but elsewhere earns a challenge ACK, at most one a connection each
  `tcpOutOfWindowAckInterval`; out of window is ignored. The window is Linux's
  tcp_sequence (`Tcp::resetInWindow`): from `rcvWup` to `rcvNxt` + the receive window,
  both ends in - RFC 5961 section 3.2 drops a reset at the right edge and one behind
  `rcvNxt`. At the right edge a sender that gave up after its last octets filled the
  window resets with no SACK block reaching there; challenged, it answers with a reset
  at `rcvNxt`, which ends the connection. In `test_sim_tcp`'s "scarce, ten clients"
  cells (600 runs) 6 resets were ignored before; 1 is left, behind `rcvWup`, where
  tcp_sequence drops it too. Do not "simplify" this
  back to accepting any in-window RST - that is the blind reset attack. Nor the
  limit back to one budget for the stack: what one connection is answered then
  tells an attacker with a connection of its own whether its forgery hit another
  (CVE-2016-5696; [Security](Security.md)).
- **Keepalive is what reclaims a slot from a peer that vanished.** An
  established connection otherwise has no timeout at all, so a peer that
  completes a handshake and says nothing owns its slot until reboot. Setting
  `tcpKeepaliveIdle` to 0 disables this deliberately; know what you are
  giving up. The silence it counts runs from the last segment the connection
  *took* (`Tcp::heard`, `lastHeard`): one the first step refuses, or one whose
  acknowledgement was never sent, says nothing of the peer - as Linux counts from
  rcv_tstamp, set behind its checks. Counted from every segment, a sender knowing
  only the four-tuple kept a dead peer's slot from the keepalive with one forged
  segment every few seconds (`test_tcp_requirements`). One probe leaves an
  interval at most (`keepaliveNextAt`), the give-up too: after a stall of the
  loop or a jump of the clock longer than the whole schedule every probe was due
  at once, and the connection gave its peer up in one instant without the time
  to answer (Linux's tcp_keepalive_timer re-arms itself after each probe).
- **A zero window is not a failure, and probing it must not look like one.**
  Two rules, and breaking either one deadlocks a transfer to a slow reader:
  a probe is sent by the *persist timer* (`retransmit` → `resendOldest`) and
  never by `sendData`, so it does not advance `sndNxt` - a probe that does
  leaves a byte the peer will never acknowledge while its window is shut, and
  a short segment is then held behind it until the retransmission timer sends
  that byte again.
  But the probe's octet is *sent*: `resendOldest` raises `sndMax` over it, so
  that a peer whose window had in fact opened - the update was lost, the case
  the probe exists for - can acknowledge it. Judged against `sndNxt` alone
  that acknowledgement was "for something not yet sent": challenged and
  dropped with the window it carried, and the connection probed on until the
  user timeout reset it ([Simulation](Simulation.md) found it at 5 % loss).
  And probes must not count against `tcpMaxRetries`: RFC 1122 section 4.2.2.17
  says a connection MUST NOT be closed because the window is zero, and counting
  probes as failures kills a connection whose only problem is a busy peer.
  The timer ends with the shut window: the ACK that opens it turns the timer off unless octets are out
  (`noteWindowReopened`; RFC 6298 section 5.2), and what waited is timed from when it leaves. Left running, it ran
  out where the driver's ring had no room for that long, and counted a loss with nothing in flight.
- **A segment outside the receive window is answered and dropped, its acknowledgement
  with it.** RFC 9293 section 3.10.7.4 asks first whether the segment is acceptable
  (table 6, by SEG.LEN - octets and FIN - and RCV.WND, `receiveWindow`) and only fifth
  what it acknowledges; the engine went straight to the fifth, so a segment from far
  outside the window - beyond it, wholly behind `rcvNxt`, 2^31 away - moved `sndUna` and
  set the send window: a sender knowing the four-tuple needed an acknowledgement within
  RFC 5961's range of a window and nothing of `rcvNxt`. `acceptability` asks it now, as
  Linux's tcp_validate_incoming (tcp_sequence) before tcp_ack; a segment with
  octets is acceptable where any of them falls into the window - table 6 asks of the
  first and the last, the section trims a segment that overlaps on both sides. What is
  not acceptable `refuse` answers `<SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>`, with a D-SACK
  block for octets received twice, and drops: that is how a keepalive and a zero-window
  probe at `SND.UNA - 1` are answered (`test_tcp_discards`).
  - **With the window shut**, "special allowance should be made to accept valid ACKs":
    a segment with octets that reaches `rcvNxt` - the probe, a retransmission across
    `rcvNxt` - is taken for its acknowledgement, its window and its timestamp, and
    refused for what it carries (`tcp_rx_out_of_window`) - unless that acknowledgement
    opened the window: with the rings in one arena, the blocks the send ring gave back for
    it are room for the probe's octet, which is then taken, the window asked after the
    acknowledgement as Linux's tcp_data_queue asks it behind tcp_ack. Refused, nothing
    told the peer the window was open (a window update goes out when the application
    reads), and it waited for its next probe: on the simulated wire of ten clients over one
    arena a connection stalled until the server gave it up (`test_tcp_receiver_holds`,
    `test_sim_tcp`). A pure ACK at `rcvNxt` is acceptable by the table. A FIN alone at `rcvNxt` goes into the shut window, as in
    Linux's tcp_data_queue - it takes no room; behind octets it goes with them.
  - **The answer to a segment that carries nothing is rate limited**: one a connection
    each `tcpOutOfWindowAckInterval`, 500 ms (`Tcp::answerUnacceptable`, `outOfWindowAckAt`;
    the rest `tcp_out_of_window_limited`), as Linux's tcp_oow_rate_limited with its
    default tcp_invalid_ratelimit - and one a handshake in the backlog
    (`Tcp::processHalfOpen`, `answeredAt`; tcp_check_req). Two ends that each find the other's acknowledgement
    unacceptable would answer each other at line rate, and a forger gets one frame sent
    for each it sends. Octets and FINs without a SYN are answered every time ("Data
    packets without SYNs are not likely part of an ACK loop"): the peer resends them until
    it has its answer. The time is the one the connection's challenge ACKs keep too
    (`Tcp::sendChallengeAck`), as Linux shares last_oow_ack_time between them - and
    never a budget of the stack's, which an attacker's own connections could spend to
    learn what another was answered.
  - **The left edge, for what a segment says besides its octets, is where it ends.** A
    segment that ends at `rcvNxt` or after it (SEG.SEQ + SEG.LEN, its FIN counted) is taken
    for its acknowledgement, its window and its FIN; what it repeats of the stream is a
    duplicate, never taken twice, and acknowledged at once (`tcp_rx_duplicate_segments`, a
    FIN again `tcp_rx_empty_out_of_window`; so is a FIN alone on the last octet received
    before the peer's FIN, which ends nothing: BSD drops it with TF_ACKNOW, "the FIN must be
    a duplicate or out of sequence"; and data repeated up to `rcvNxt` after the peer's FIN,
    in CLOSE-WAIT, which Linux's tcp_data_queue acknowledges at once as well). Table 6
    refuses such a segment whole: the acknowledgement on a retransmission that ends at
    `rcvNxt` was lost with it, and the peer's FIN sent again in a simultaneous close - which
    acknowledges ours - left CLOSING to our FIN's retransmission timer. Linux drops only a
    segment that ends before its rcv_wup, the rcv_nxt of its last window update
    (tcp_sequence), and so does this stack (`rcvWup`, set as an acknowledgement goes out);
    BSD trims any duplicate and goes on to the acknowledgement (tcp_do_segment, TF_ACKNOW).
    With `rcvNxt` in its place, what the peer sent before its data that arrived first -
    reordered duplicate acknowledgements - was refused: answered, not counted, and the
    loss a fast retransmit repairs waited for the timer (test_sim_tcp, roomy, everything:
    a tenth more timeouts). A segment without octets that starts behind `rcvWup` is still
    refused: the keepalive and the probe draw their answer that way.
    **The right edge itself is taken for a segment without
    octets** (`rcvNxt + RCV.WND`, one past the table's), as BSD's tcp_input and Linux's
    tcp_sequence take it: it occupies no sequence number, and a sender whose octets filled
    the window sends its acknowledgements from there - refused while an octet before them
    was missing, they were lost to the send side. With the window shut that edge is
    `rcvNxt`, the table's own zero-window row.
- **SND.WND is an offset from SND.UNA** (RFC 9293 section 3.10.7.4). The window is taken
  from a segment at least as new as the one that last set it (`sndWl1`, `sndWl2`), and from
  an acknowledgement that moves `sndUna`, as Linux's tcp_may_update_window takes it: the
  segment that fills a hole late, sent again behind the one that set the window, fails the
  `sndWl1` test, but it acknowledges more than that one did and was sent after it. Not
  taken, `sndWnd` left as it was, the right edge moved on by what was acknowledged - past
  the edge the peer offered - and the stack sent there: octets the peer's first step
  refuses, acknowledgements numbered behind them refused too (on the simulated wire the
  scarce nodes took twice as long). Lowered by what was acknowledged instead, as BSD's
  tcp_do_segment does (`snd_wnd -= acked`), the edge stayed where the older segment had put
  it, behind the one the peer offered with the acknowledgement: the stack waited for a
  window it had been given and probed for it - in `test_sim_tcp`'s twelve loss and reorder
  cells at 100 seeds a quarter more window probes and 45 connections given up against 38,
  and the first duplicate acknowledgement behind such a segment, its window compared with
  that `sndWnd`, counted as a window update (RFC 5681 section 2, (e)): the three
  duplicates of a flight's last segments started no fast retransmit. And the window is
  taken before anything the acknowledgement sets off is sent - NewReno's next repair, the
  repair after a timeout, SACK recovery, RACK, the loss probe all send into `sndUna +
  sndWnd`: taken after them, `sndUna` moved and `sndWnd` still the window of the segment
  before, that edge lay on by what was acknowledged, and a repair went past the edge the
  peer offered with it. Linux's tcp_ack takes the window (tcp_ack_update_window) before
  tcp_fastretrans_alert sends (`test_tcp_requirements`).
- **An acknowledgement sent alone carries the highest number sent** (`highestSent`, BSD's
  snd_max), not `sndNxt`: after a timeout `resendOldest` sends from `sndUna` and raises only
  `sndMax`, so `sndNxt` may lie behind octets that went out and arrived. Numbered there,
  every acknowledgement lay behind the peer's `rcvNxt` and was refused by its first step -
  acknowledgement and window with it; two such ends refused each other until the
  retransmission limit (`test_sim_options_board`, timestamps only, scarce, reorder). While a shut
  window is probed (`persisting`) it carries `sndNxt`: the probe's octet lies one past the
  edge of the zero window, and BSD's tcp_output makes the same exception. The keepalive
  keeps `sndNxt - 1`, which is `sndUna - 1` when it is sent (`test_tcp_requirements`).
  The reset of an abort (`sendRstFor`) is numbered the same way: at `sndNxt` it lay
  behind what the peer had taken after such a timeout, outside its window (RFC 5961
  section 3.2 drops it), and the abort - the application's, the retransmission limit's -
  left the peer's side open. Linux numbers its acknowledgements and its active reset
  alike (tcp_acceptable_seq), BSD both by the snd_max rule of tcp_output
  (`test_tcp_requirements`).
- **A segment whose acknowledgement is unacceptable is dropped whole.** An ACK for data
  never sent (above `sndMax`) or from more than a window behind `sndUna` is answered with
  a challenge ACK, and nothing else of the segment is looked at: RFC 9293 section
  3.10.7.4, "send an ACK, drop the segment, and return"; RFC 5961 section 5.2, "MUST be
  discarded and an ACK sent back". `acknowledgesTheUnacceptable` asks it before the
  segment's SACK blocks are read (Linux's tcp_ack: its range checks before
  tcp_sacktag_write_queue), its timestamp recorded and its data taken. The check is
  what a sender who cannot see the connection does not pass - it has to guess `sndNxt`
  as well as `rcvNxt` - and for as long as the data and the FIN of such a segment were
  still taken afterwards it protected nothing (`tcp_bad_ack_dropped`;
  `test_tcp_discards`).
- **A segment without the ACK bit is dropped** once it is found acceptable (RFC 9293
  section 3.10.7.4, fifth: "if the ACK bit is off, drop the segment and return" - before
  its text and its FIN; Linux drops it before tcp_validate_incoming). The check above is
  asked only of an acknowledgement there is: taken, a segment without one was blind
  injection with nothing but RCV.NXT within a window to guess - its octets went into the
  stream, its FIN closed it, its TSval became TS.Recent and PAWS dropped the peer
  (`tcp_bad_flags_dropped`; `test_tcp_discards`, `test_tcp_options`). Into a shut window
  an octet without the ACK bit is not acceptable and answered: the allowance is for valid
  ACKs. So is one outside an open window, in every synchronized state: the first step asks
  the sequence number before the fifth asks the ACK bit, and "an acknowledgment should be
  sent in reply (unless the RST bit is set)" - under the limit above. Linux answers one only from its
  time-wait socket (tcp_timewait_state_process): tcp_rcv_established and
  tcp_rcv_state_process drop a segment with none of ACK, RST and SYN before
  tcp_validate_incoming (`test_tcp_discards`).
- **A connection has one local address, and every segment leaves from it** (RFC 1122
  section 4.2.3.7): the address the peer's SYN was sent to, or the one `sourceFor` chose
  for our SYN - kept as sixteen octets beside `remoteIp` (`SameFamilyAddress`; the
  listen backlog's entry has the same). Segments used to leave from whatever source
  selection said for the peer at that moment, so a host with several addresses - over
  IPv6 every host - answered a SYN to one of them from another whenever the two
  differed: a peer with a link-local address was answered from our link-local one though
  it had asked the assigned one, and with a DHCPv6 lease no connection to the address
  formed from the prefix could be opened at all. The peer resets such an answer.
  `find` compares the local address too (over IPv6: the same peer and ports to another
  of our addresses are another connection), and a reset for a segment that belongs to
  nothing comes from the address that segment was sent to. Over IPv4 the host has one
  address; it is neither compared nor chosen. UDP replies still follow source selection.
- **The window offered is the buffer's, from the first segment after the handshake.**
  `receiveWindow` floors the offer at the right edge last put on the wire (`rcvAdv`; RFC 9293
  section 3.8.6.2.1: it never moves left). On an active open the SYN leaves before the
  peer's sequence numbers are known, so `processSynSent` places that edge when it learns
  them: RCV.NXT plus the SYN's window. Left where `emit` had put it - as if the peer's ISS
  were zero - it lay up to 2^31 octets ahead for half of all peers, and the window offered
  was 65535 times the scale whatever the buffer ([Simulation](Simulation.md)).
- **A retransmission must fit the receiver's advertised window.** Resending a
  full segment to a peer that has advertised room for less is not a
  retransmission - the peer discards it as out of window, nothing is
  acknowledged, and the same oversized segment goes out forever.
- **Never write `*conn = TcpConnection{}`.** `resetState()` exists precisely
  because value-initialisation would zero both `ByteRing` buffers, and
  `service()` calls it for every `Closed && !used` slot on every poll — that
  would memset `tcpConnections × (TxN + RxN)` bytes per tick. `resetState`
  clears the rings in O(1) and leaves `buf` untouched.
- **`emit` returning `false` must not advance `sndNxt`.** Every caller treats a
  failed send as "not sent"; breaking this turns transient driver backpressure
  into an RTO stall.
- **`service()` must be called frequently** — it is the *only* thing that puts
  application data on the wire. `send()` merely fills the ring. `NetStack`
  routes it through `serviceFast`, which drivers call every poll iteration.
- **The receive ring is left intact when a connection closes; after an abort the
  send ring is not.** `abort()` - every way to `Closed` but the orderly one: a
  reset, the retransmission limit, the user timeout, keep-alive, FIN-WAIT-2's
  deadline, the application's `abort()`, the link or the address gone - calls
  `TcpConnection::abortBuffers()` before `toClosed`: what `tx` holds goes at once,
  sent or not, and neither ring keeps a reservation, so its arena blocks and its
  place among the reserving connections go back to the others while the
  application still holds the handle - in every state it ends from, FIN-WAIT-1,
  CLOSING and LAST-ACK too, where the data before our FIN may still be queued.
  The reset `abort()` sends is numbered before that (`sendRstFor` reads the
  queue). RFC 9293 section 3.10.4 (ABORT) asks for it in that order: "all
  segments queued for transmission (except for the RST formed above) or
  retransmission should be flushed". Linux does the same: tcp_done_with_error
  (tcp_input.c; tcp_reset and tcp_timer.c's tcp_write_err go through it) purges
  the write queue before tcp_done, and the write queue alone.
  An orderly close (TIME-WAIT's end, LAST-ACK's FIN acknowledged) has an empty
  `tx` by then and keeps both reservations until the handle is released. `rx`
  keeps what arrived either way, so an application can drain it after `closed()`
  becomes true - after an abort each block going back as it is read; the slot is
  reclaimed only once `used` is false (i.e. the handle was released), and its
  next connection starts, as one in a slot never used, without a reservation
  (`resetState`). Only a taken reservation counts a connection among the
  reserving ones (`holdsReservation`, `Tcp::mayReserve`): the one
  `reserveBuffers()` gave, at the third leg or on a later service pass. So an
  open in SYN-SENT or SYN-RECEIVED holds no place, nor does the connection
  asking at its third leg, which finds the place the service pass after it would.
  `sendSpace()` is 0 wherever `send()` takes nothing - before the connection is
  established, after `close()`, once it is closed: it reported the room the arena
  could still lend, and an echo bounded by it read data it could not send. After
  an abort `sendDebug()` reports nothing queued, and as in flight what SND.NXT -
  SND.UNA was when it ended. A write view still alive across the pass that
  aborted the connection points into blocks given back - views must not outlive
  the poll that made them, which the arena's other give-backs already ask.
- **`release()` on an open connection is polite, not immediate**: it calls
  `close()` and clears `used`, so the engine finishes the shutdown and reclaims
  the slot later. For a graceful shutdown the application should call `close()`
  and keep the handle alive until `closed()` — which is exactly what
  `TcpConnectionPool::service` does.
- **`accept()` hands out each connection exactly once** (`accepted` latch) and
  matches `Established` or `CloseWait`, so a peer that connects and immediately
  sends FIN is still accepted with its data readable.
- **`alloc()` requires `!used && state == Closed`.** Connections lingering in
  `TimeWait` for `Traits::tcpTimeWait` (10 s by default, a shortened 2·MSL)
  occupy slots; `tcpConnections` must be sized for churn, not just for
  concurrency. Half-opens do not: they wait in the listen backlog.
- **Ephemeral ports cycle 49152…60999** with no check that the port is
  actually free, so a very long-lived connection could in principle collide
  with a new one after ~11 800 connects.
- **`emit` puts a `Traits::ethMtu` array and `sendData`/`retransmit` a
  `Traits::tcpMss` array on the stack.** Together with the IPv4/IPv6 send path
  this is the deepest stack usage in the transmit chain.
- **Every segment is copied twice**: out of the transmit ring into the scratch
  buffer, then into the frame. TCP does not use the zero-copy `Packet` path at
  all.

## What is thrown away, and where it is counted

`tcp_segments_checked` counts every segment that passed its checksum. A segment the engine
then does not use moves one of these as well - without them it moved nothing, and "the peer
retransmits and we drop it" could not be told from "nothing arrives":

| counter | the segment |
|---|---|
| `tcp_rx_duplicate_segments` | data that was all received before (or is parked already) |
| `tcp_rx_out_of_window` | data that begins beyond the window offered, or comes into a shut one (its acknowledgement taken) |
| `tcp_rx_empty_out_of_window` | no data, outside the window: a keepalive or probe behind `rcvWup`, a FIN again, an ACK beyond the window - answered, at most once in 500 ms for one without a FIN |
| `tcp_rx_overlap_trimmed` | data whose beginning was received before: the beginning is cut off, the rest taken |
| `tcp_rx_fin_out_of_order` | a FIN ahead of data still missing - kept with the parked block that ends at it (its own segment's data, or data parked before: a lone FIN, a FIN on a repeat) and taken when that is delivered; with no block ending at it (right behind the hole, behind data parked cut short) it is not kept and the peer sends it again. Either way answered at once with a duplicate ACK |
| `tcp_rx_after_fin` | segments behind the peer's FIN: data, parked data dropped when the FIN came, or a FIN past it |
| `tcp_bad_ack_dropped` | an acknowledgement of data never sent or long gone (above); in SYN-SENT, one that is not for our SYN - answered `<SEQ=SEG.ACK><CTL=RST>` (RFC 9293 section 3.10.7.3; `tcp_resets_sent`, or `tcp_resets_rate_limited` once the budget is spent) |
| `tcp_bad_flags_dropped` | SYN with FIN or RST to a listener, no SYN, RST or ACK at all, no ACK where a handshake waits for one or on a synchronized connection, no SYN in answer to ours |
| `tcp_port_zero_dropped` | from or to port 0, whatever its flags: never answered (below, Known limitations) |
| `tcp_rst_ignored` | a RST outside the window, or one that does not acknowledge the SYN we sent |
| `tcp_dropped_no_connection` | for no connection, no handshake and no listener (answered with a RST, `tcp_resets_sent`, unless it is one or the budget is spent: `tcp_resets_rate_limited`) |
| `tcp_unread_resets` | octets nobody reads, the application has let go of the connection: it is reset ("Letting go with data unread") |
| `tcp_challenge_acks_skipped` | one that earned a challenge ACK (a RST in the window, a SYN, an unacceptable acknowledgement, a SYN PAWS refused), not sent: the connection - or the handshake - answered one less than `tcpOutOfWindowAckInterval` (500 ms) before |
| `tcp_out_of_window_limited` | one of `tcp_rx_empty_out_of_window` - a connection's or a handshake's in the backlog - or a SYN with octets outside a handshake's window, or an empty segment PAWS refused, not answered: likewise |
| `tcp_out_of_order_evicted` | none arriving: a parked segment no SACK block had reported, given up for one nearer to what is missing |
| `tcp_half_open_timeouts` | none arriving: a handshake whose SYN-ACK was never acknowledged, given up |
| `tcp_path_mtu_ignored` | not a segment: a path-MTU report that changed nothing (it quotes no connection, nothing in flight, or says no smaller size); the first two teach the IP layer nothing either |

On the way out, `tcp_segments_refused` counts every segment the layers below did not take -
no packet, no route, no room in the driver, no place to wait for the neighbour. A segment
that waits for the neighbour's address (`Dispatch::parked`, [NeighborCache](NeighborCache.md))
is sent as far as TCP goes: it leaves with the answer, and the retransmission timer covers it
should it be dropped where it waits - as Linux's neigh_resolve_output reports a queued skb
sent. It used to be refused, and the sender built the same segment on every pass, each copy
parked beside the last (16 refusals in 4 ms, then nine copies of one segment at once in the
simulation). One parked ends the sender's pass, and no new data follows it while a frame waits
for that next hop (`Tcp::stillWaitsForNeighbour`, asked only after a park): every segment more
would wait beside it, and a full parking area gives up the one that waited longest - one more a
pass pushed the first of the flight out. Only new data used to say so
(`tcp_send_backpressure`, which stays: the sender stopping its burst); an acknowledgement,
a FIN, a retransmission or a probe that did not leave left no trace. And
`tcp_segments_sent` now counts what its description always said, retransmissions
included.

Our SYN is the one segment that does not wait there (`Tcp::sendOwedControl`). The neighbour cache keeps
a few frames for all destinations and lets the one that has waited longest go for a new one: of
six connections opened at once to a host not yet known two lost their SYN so, any connection
beside a source of datagrams did, and the second try came a second later. While the next hop is
not known the SYN stays owed to the connection (`controlOwed`), the address asked for as for a
parked frame (`NeighborCache::resolve`), and the first pass after the answer builds and sends it -
with the TSval, the timer and the round trip of then, holding no packet meanwhile. The timer
covers the wait: a try that ends with the neighbour still unknown counts as a timeout and
moves `neighbor_resolution_failed`. A SYN-ACK still waits there, one place of the cache each.
All owed SYNs leave in one pass: spread over the passes, ten connections to a server short of
memory had as many timeouts (`test_sim_tcp`) - they compete for its memory, not for the moment.

A pure acknowledgement any layer refused - the pool included - is still owed: the delayed-ACK
timer is set to that instant and the next service pass sends it again (`Tcp::stillOwed`), in
CLOSING, LAST-ACK and TIME-WAIT too, where it answers the peer's FIN (`Tcp::sendDueAck`). One
the pool had no packet for used to be forgotten; with nothing of its own to send, the board then
answered only the peer's retransmission (test_fault_points, every allocation refused in turn).
A refused data segment owes no acknowledgement of its own: it is sent again and carries it.

A repair of the fast recovery that was refused is owed as well (`repairOwed`, `Tcp::resumeRepair`): the next pass with
room goes on where the recovery stood. The acknowledgement that asked for the repair is gone by then, and where it was
the last one under way nothing else sent the repair before the retransmission timer ran out - a driver's ring that was
full for a moment made a timeout of a loss that fast recovery had already seen
(`test_tcp_window_recovery.cpp :: testARepairTheDriverRefusedGoesWithTheNextPass`).

A timeout whose segment still waits there sends no copy beside it (`Tcp::retransmit`,
`retransmitHalfOpen`): a SYN-ACK to a neighbour not yet resolved got one more parked copy at each
timeout, and all of them left at once with the answer - as our SYN did when it waited there, the
second drawing a challenge ACK from the server (a simulated board at 20 % loss). The timeout counts as one (the
timer backs off, the retries go up, so a neighbour that never answers still ends the open by
the retransmission limit) and moves `tcp_retransmits_still_parked`; once nothing waits for that
next hop any more - the answer came, or the cache gave the frame up - the next timeout sends it
again. Any segment the timer covers (SYN, SYN-ACK, data, FIN) parked marks the connection
(`waitsForNeighbour`, set in `emit`). Linux does the same: __tcp_retransmit_skb returns
-EBUSY for a segment whose clone is still in a host queue (skb_still_in_host_queue,
tcp_output.c, v6.12; TCPSpuriousRtxHostQueues). Unlike Linux - whose tcp_retransmit_timer
re-arms such a timeout at TCP_RESOURCE_PROBE_INTERVAL without backing off and gives up by
time (tcp_write_timeout) - the timer here backs off as for any timeout: the limit is a count
of timeouts, and half-second ones would spend it while the neighbour is still being asked.

A reset is asked of the IP layer before anything counts it (`L3::canSendFrom`): with no
address of ours or no route to the peer it is not sent and not counted `tcp_resets_sent`
or `tcp_segments_refused` - the layer counts the refusal once (`ip_no_source`,
`ip_no_route`). One the link refuses is counted `tcp_segments_refused` alone. A reset for no
connection, and the one for an unacceptable ACK in SYN-SENT, ask before the budget too
(`Tcp::resetBudgeted`): one that cannot leave spends no token, where it used to, and a
budget of them left the next reachable peer unanswered. And no segment is for 0.0.0.0 or
`::` (`HostContext::isOurUnicast`; `frames_dropped_not_for_us`): while the host had no
address in the family, a SYN to it was taken as one to us.

## Loss, congestion and path MTU

Three mechanisms decide how this behaves on a real link rather than a bench.
All three are tested in `test/net/test_tcp_transfer.cpp`.

- **Congestion control** (RFC 5681). `sndWnd` is what the peer can accept;
  `cwnd` is what the path has shown it can carry, and sending is bounded by the
  smaller. Slow start doubles the window each round trip until a loss sets
  `ssthresh`; after that it grows by roughly a segment per round trip. Three
  duplicate ACKs halve it (fast recovery, NewReno partial-ACK handling); a
  timeout - which means *nothing* got through - collapses it to one segment: what one
  segment carries, the MSS less the options (RFC 5681's SMSS), never below it.
- **Out-of-order receive.** Segments that arrive ahead of a hole are parked in
  a pool of blocks shared by all connections and delivered the moment the hole
  is filled. The pool is shared rather than per-connection because only
  actively transferring connections need one; running it dry costs throughput,
  never correctness. Overlapping retransmissions have the overlap trimmed
  rather than being dropped whole, and a repeat of a parked segment that is
  longer than it - a peer re-segments what it sends again - has what is new
  parked behind it. A full pool gives up the parked block
  furthest ahead for a nearer segment - but never one a SACK block has
  reported: the peer counts reported data as arrived (RFC 2018 section 8 calls
  taking it back reneging) and finds the loss only at its retransmission timer,
  so a newcomer is refused instead. Nor does the acknowledgement stop at reported
  data or inside it, which is reneging as well (Linux: `TCPSACKReneging`, then
  everything sent again): when the hole is filled, the ring may be shorter than
  the window that let the peer send - the arena's blocks went to other rings in
  between. So rcvNxt moves past reported data only when all of the run behind
  the hole fits, and otherwise stops one octet short of it
  (`TcpOutOfOrder::storable`, `tcp_rx_held_back`). What is held back - the
  octets up to the reported data - waits parked at rcvNxt, reported by no SACK
  block (it counts as not received: RFC 2018 section 3 has the octet below a
  block unreceived, and a resend of it gets no D-SACK). The next service pass
  that finds room for all - the application read, or another ring gave arena
  blocks back - delivers it with the run and acknowledges at once, not when the
  peer's next segment happens to come. Eight connections at a board's size, 9 %
  loss into the node (`live_matrix.py`'s load cell): 9 renegings and 218 SACK
  blocks Linux discarded a run before, none after; dropping what is held back
  instead of parking it cost a fifth more retransmission timeouts. The wait has
  a bound (`Tcp::holdEnds`), asked of the held octet only when the peer sends it
  again after it was told where rcvNxt is - a copy that arrives while the
  holding acknowledgement still waits in the driver's staging ring
  (`TxStagingRing::hasLeft`), or in the instant it was made, was sent before the
  peer knew, and does not count. At once when no ring of the arena can grow, its free blocks down to
  `tcpArenaFloor` and what it owes to reservations (`ArenaRing::lendableTo`): the receiver has run out of buffer
  space, the case RFC 2018 section 8 names. Otherwise a copy ends it only four
  smoothed round trips (`RttEstimator::smoothed`) or more after the holding
  acknowledgement: the repair of an ordinary loss - fast retransmit, the loss
  probe, RACK, a round trip or two each - goes on meanwhile, and the room freed
  by then takes the run whole. Before the first round-trip sample the smoothed
  round trip is zero and any later copy ends it. Asked of a held
  segment only, it costs nothing on any other: a load of the arena's free count
  and a compare, and the smoothed round trip times four against the time since
  the holding acknowledgement. When it ends, what fits goes in and the
  acknowledgement stops inside the reported data, the rest of it still parked
  (`tcp_rx_hold_abandoned`; RFC 6675 section 5.1 allows a receiver to give
  reported data up "in order to avoid memory deadlocks", and nothing is given up
  here). A scarce node against a peer with room (`test_sim_tcp`'s three
  scenarios of it, six clients either way and ten at the scarce server) ended
  98 holds in seeds 1 to 3 where ending it at the first later copy ended 150, and
  314 against 481 in seeds 11 to 20; two scarce nodes on the clean wire, IPv6,
  finish in 1.2 s at the median where they took 2.3 s. The peer sees reneging
  all the same: Linux counts `TCPSACKReneging`,
  waits max(RTT/2, 10 ms) for an acknowledgement past the reported data, and
  then takes everything in flight as lost and sends it again (its
  tcp_input.c: the SACK reneging check and the timeout after it). Without the
  bound two nodes with 16 KiB windows over an arena of 32 blocks of 1 KiB,
  echoing to each other on six connections, deadlocked on a clean wire, and the
  peers resent until they gave up (`test_sim_tcp --scenario scarce`): the
  hold-back's doing - a stack that let the acknowledgement stop wherever the
  ring was full finished the same runs. A held-back ring needs room for whole
  reported blocks at once, and the blocks other rings hand back go to whichever
  ring asks first: blocks kept coming free during the deadlock, and transmit
  rings that took none while a ring was held back did not end it. A FIN ahead
  of a hole waits in the parked block that ends at it - its own segment's data,
  or data parked before it, as for the FIN alone that Linux sends when its
  application closes after the last data went out (RFC 9293 section 3.10.7.4
  holds the whole segment) - and is taken the moment the drain delivers the
  block's last octet, or when data brought again in order reaches it; what is
  parked behind it is no data of the stream and is given up, as Linux's
  `tcp_fin()` purges its out-of-order queue - also behind a FIN that comes in
  order, before the drain could hand it to the application. Dropped, the FIN came again only
  when the peer's timer ran out - Linux's tail loss probe some 200 ms later -
  with the end acknowledged one octet short: a wire holding a fifth of the
  frames back for 3 ms did that to a fifth of the closes.
- **Path MTU.** ICMP "fragmentation needed" and ICMPv6 "packet too big" reduce
  the connection's MSS and resend what was in flight - when they quote a segment
  still in flight (RFC 5927 section 4.1); only then does the IP layer learn the
  path MTU from them too ([PathMtu](PathMtu.md)). Because that message is
  filtered on many networks, timeouts also shrink the segment size (the idea
  behind RFC 4821) - without which a black-holed path gives you a connection that
  opens and then hangs forever. (The third timeout in a row also has the next hop
  asked whether it is still there,
  [below](#what-tcp-tells-the-neighbour-cache): two consequences, independent of
  each other.) But random loss and an outage give three timeouts
  in a row as well, so they only put the size on trial (`suspectBlackHole`,
  `tcp_mss_trials`): what goes again goes at half the size, and once that got
  through a full-size segment is tried (`tryFullSegment`, `tcp_mss_probes`). An
  acknowledgement past a small segment's worth of it, or a SACK block of it, ends
  the trial with the full size (`tcp_mss_restored`); a timeout of a smaller
  segment sent before it is no word on the size, and the try goes again. Only
  three tries in a row that time out, each after the smaller size got through,
  keep the halving
  (`tcp_path_mtu_reductions`; RFC 8899 section 4.3, MAX_PROBES 3; Linux's
  tcp_mtup_probe_failed). At 20 % loss each way that is a halving in one of a
  hundred simulated transfers (18 of 2000), where halving at the third timeout
  gave 67 in 20. A kept halving
  tries the full size again `tcpMssProbeInterval` (600 s, Linux's
  tcp_probe_interval) later: acknowledged, it stays; a timeout takes it back at
  once and waits another interval. A Packet Too Big is the path's own word:
  nothing larger is tried over it, and it ends a trial.

**Delayed acknowledgement** (RFC 1122 section 4.2.3.2) holds an ACK for up to
`tcpDelayedAck` (40 ms; 0 disables it), so it can ride on data about to go out
or cover two segments instead of one. It is never delayed for a FIN, for data
out of order or the segment that fills a hole - all of it, also one that carries the parked
data along, or a part, data still parked behind (RFC 5681 section 4.2; a part not where the
link's ring is shared, below) -, once two full segments of bytes are unacknowledged (SHLD-19
allows that or 2 x RMSS of new data; a full one as it comes, the MSS less its options - RFC
9293 section 3.8.6.2.2's Eff.snd.MSS, the payload Linux v6.12 counts as rcv_mss in
__tcp_ack_snd_check; counted against two MSS, two segments with timestamps were 24 octets
short and the acknowledgement came with every third, for which a sender with a queue under
three segments waited out the delay; a peer whose path carries less than the MSS sends smaller
ones, which Linux measures and this does not: their acknowledgement comes once they add up to
two full ones), when the receive ring is full, or for data into a window the peer knows shut
(a probe that found room);
when the peer used up its part of the link's ring (below) it goes at once, or on a connection
that answers waits only for the application's turn, the second full segment's too, among others
that all answer and once for each answer. The deadline is armed once and not pushed back by later
segments, and any segment we send cancels it. Each ACK the
timer sends counts in `tcp_delayed_acks_sent`; one the driver refused does not. In front of a
staging ring with a reserve (`txStagingReserve`) an acknowledgement takes the place of the
connection's older one, if that still waits there
([TxStagingRing](TxStagingRing.md#acknowledgements-in-the-ring)). A window update the driver refused is sent
again by the window-update rule while the room is there, not as an acknowledgement owed.

The step of a window update is two segments, or half of what the receive queue holds and could
still take where that is less. RFC 9293 section 3.8.6.2.2 suggests one segment, which in a stream
is up to 70 % more acknowledgements: it is the step only once the peer has less than a segment of
its window left and waits (`Tcp::waitsForASegment`). An application that takes whole messages out
of the queue leaves room for between one and two segments again and again; untold until the
delayed acknowledgement's timer, one that read messages of 4 KiB out of 8 KiB got about 30 a second.
A message that leaves the peer less than a segment of the queue even so - longer than the queue
less one segment - is not for this buffer: it comes with the peer's window probes.
Behind the peer's FIN no update goes out: nothing more is coming into that window.

**The link's receive ring, shared** (`tcp.linkRxBytes`, 0: off). A link chip keeps what has
arrived in a ring of a few full frames and drops what does not fit, seen by no counter of the
stack. `rxBytes` fitted to the ring is right for one connection; offered to eight it invites
eight rings at once. With the ring's payload given here, the connections that receive are
offered equal parts of it, in whole segments, one at least (`Tcp::offeredWindow`):

- The W5500 and CH390 drivers refuse at compile time a window their ring cannot hold
  (`tcpWindowFrames` against `ringFrames`, NetTraits.hpp): counted in full frames of the
  smallest full segment (IPv6, timestamps where on), one connection's whole window, or with
  `linkRxBytes` its part rounded up to the window field's unit. `test_window_ring` prints the
  shipped trait sets against both rings, and each one's worst-case pool demand.
- A connection counts for `tcpReceivingFor` (250 ms) after its last octets or its opening, and
  for as long as it has used up what it was offered. Room offered to it again after that (a turn,
  or its even part) counts until its octets come, for a round trip's timeout at most
  (`Tcp::offeredAgain`): SRTT + 4 * RTTVAR (RFC 6298 (2.3)), `tcpDelayedAck` at least - a sender
  with a segment queued sends it on the window update (RFC 9293 section 3.8.6.2.1; Linux v6.12
  tcp_rcv_established: tcp_ack, then tcp_data_snd_check), or, held by its congestion window, on
  the acknowledgement ours may delay; and a connection that only receives knows the round trip
  of its handshake, before the load (with no floor, simulated mixed load overflowed the ring of a
  W5500 or a CH390 ten times as often). Not the floor of (2.4): running out sends nothing again,
  the offer only stops counting (it is not drawn back, SHLD-14). No round trip measured, or a
  longer one: `tcpReceivingFor`. Counted for 250 ms, the room offered to connections with nothing
  to send held the turns: two or four sending a segment every 300 ms beside an upload over a
  10BASE-T1S device took it from 8.3 to 1.4 and 0.04 Mbit/s, now 7.7 and 6.8
  (`test_sim_arena_close`; the bound itself: `test_tcp_ring_offer`).
  No `tcpDelayedAck` at least on a ring of two segments (`smallRing`): room is offered again when
  the peer's next segment, as large as the largest it has sent, does not fit what is left
  (`Tcp::stopped`), so none is in flight, and the smallest congestion window is one full segment
  (the loss window, RFC 5681 section 3.1): it sends that at once and waits for no
  acknowledgement. Where the
  driver has the turns told between two frames, for twice `linkRxFills` at least: the update waits
  for the frame on the line, its segment for the next, and a handshake on an idle line measures
  neither (`test_sim_both_directions`: 1 ms, and every other time a third turn was told).
  With the floor, two or four connections sending a segment every 50 ms took the upload to 1.1
  and 0.2 Mbit/s, now 5.8 and 4.7 (with the rule for the held acknowledgement below, which it
  takes as well). A larger ring keeps the floor: without it, twelve uploads taking turns beside
  four downloads overflowed the ring of a simulated W5500 three times as often.
- A connection that lets its offers stand - it sends small messages, or a segment now and then -
  has no part of the ring and takes no turns (`Tcp::noteOctets`). Judged when a segment's worth of
  octets has come since the last offer, or all it had room for: later than a sender with something
  to send answers one (`Tcp::letsItStand`), twice in a row - once, a sender does too whose segment
  was lost, until its retransmission timer. That time is the sum of
  - one round trip: the offer's way there and the segment's way back;
  - half a round trip more, as the smoothed one is a mean and half of the answers come later;
  - 4 ms, for a peer that does not answer at once and for the fraction of a millisecond the
    smoothed round trip leaves out;
  - twice the longer of our last two passes: the offer leaves at the end of the pass that made it,
    and its answer is read in a later one; a short pass behind a long one says nothing about an
    offer made in the long one;
  - while we send data, what our staging ring holds: the offer waits behind it.

  That our acknowledgement is held back does not keep an offer from being judged: a sender of
  messages every 10 to 30 ms always has one to come, and kept its part (two of 1200 octets every
  30 ms left an upload into a simulated CH390 14.7 instead of 31.4 Mbit/s). Without a round trip
  measured, by the timeout and `tcpDelayedAck`: there is nothing else to go by. Never judged
  sooner than
  `tcpDelayedAck`, twelve that sent a full segment 25 to 75 ms apart were taken for receivers and
  held their turns from one message to the next: an upload beside them moved 0.3 instead of 14.4
  Mbit/s on a simulated W5500. Not cured by it: on a path 10 ms long, of eight that send a full
  segment every 50 ms to a simulated CH390 five stay receivers, and an upload beside them moves
  0.23 Mbit/s, alone 3.4.
  With every acknowledgement it is offered what it would have if it and all others like it
  received as well, a segment at least (`Tcp::partOfTheRing`; as if it were the only one, four
  that sent a segment every 50 ms were offered sixteen frames of a ring of eight together). It
  costs the others what it sends at a time, not what it is offered: for `tcpReceivingFor` after
  each message, the largest it has sent is kept free of the ring (`Tcp::ringForReceivers`; two
  segments stay for the others, as far as the ring holds them). What it starts to send more with
  may come on top; with the next segment it is a receiver like the others. Counted as one after
  every message, two that sent 100 octets every 50 ms took an upload over a 10BASE-T1S segment
  from 7.35 to 1.04 Mbit/s, and two that sent one octet stopped it; on a simulated W5500 or CH390,
  eight of them took four uploads from 34 to 2 Mbit/s. With nothing kept free, eight that sent a
  full segment each at once overflowed the W5500's ring five times as often
  (`test_sim_both_directions`).
- Not counted while its application leaves what came unread and less than a segment's room: it
  is given no turn and holds nothing of the ring (`Tcp::hasPart`). Counted as waiting without a
  time limit, one, two or three such connections beside an upload over a 10BASE-T1S device took
  it from 8.3 to 4.6, 4.6 and 0.01 Mbit/s (`test_sim_arena_close`). An empty queue short of room
  is the arena's, and still counts. That last rest of its queue is not offered either for
  `tcpReceivingFor` after its last offer: told of it by the acknowledgement of what filled the
  queue, the sender sent it when its override timer ran out (RFC 1122 section 4.2.3.4), and it
  took the last block of a shared arena from an upload. Later it is offered, beside others that
  take turns, too: the application may be waiting for it. One that reads a request once it is
  whole (`ReadView::keep`), 3000 octets into 4096, never got it beside three uploads
  (`test_tcp_ring_peers`).
- Only the offer is cut: what arrives is judged and stored by the queue's room as before, and
  an edge once offered is never drawn back (SHLD-14) - a part grows smaller as it is used.
- Less than a segment left of the part is acknowledged without the delay; with a part of one
  segment the second one that an acknowledgement otherwise waits for never comes. It waits for
  the application's turn, though (`ackAfterPasses`, two service passes: the one in the poll that
  brought the segment, then the next; each small segment into the rest of the part begins them
  again, until two full segments of bytes or the delayed one's timer end it): an echo or a reply
  queued in that turn carries it. Sent at once, it was a frame of its own ahead of nearly every
  echo - eight echoes in the simulation
  sent twice the frames of one ring each (65.9k against 33k in 10 s), now as many (32.9k, 12
  of them bare acknowledgements). Only on a connection that has sent octets of its own
  (`answers`): on an upload answered with nothing it finds no data to ride on, and the sender
  waits for it - four uploads beside four downloads moved a third less, and of sixteen uploads
  taking turns (below), one had a turn in two.
- With a part of two segments the second one is due an acknowledgement at once (SHLD-19) and uses
  the part up: beside others that receive and all answer, and where octets of ours have left since
  it last did (`sentSinceAckWaited`), it waits for the application's turn as well, two service
  passes - and no longer: what else comes into the rest draws it at once. No third full segment has
  room behind it, so every second one is acknowledged still. Once for each answer: a request of many
  segments has the others acknowledged as they come. Not on a connection that receives alone: its
  part was all the ring offers, and it stands empty until the peer hears of it. Nor on a ring of two
  frames, whoever receives: a part of two there is the whole ring, offered before another came.
  With room left for a third it goes at once, whoever answers.
- Only while every connection that receives has sent octets within `tcpDelayedAck` (`countReceiver`:
  not whether it ever did, an upload that was greeted only takes). The peer of an echo that waits
  has one pair under way, not a second one while the echo of the first is on its way: among echoes
  each gives up as much, and the ring's place goes to their frames instead of acknowledgements.
  An upload beside them never waits, so none of them does beside one. Were every echo to wait,
  whoever is beside it, the upload would take what they give up: on the simulated W5500 three echoes
  beside a greeted upload would fall from 14.6 to 12.4 Mbit/s, and the upload rise from 9.2 to 12.1.
- What that does on boards, and its price: three and four echoes move 8 to 12 % more on a CH390, on
  a W5500 five 4 % more and four 2 % less, each with next to no acknowledgement of its own. One that
  waits for each answer beside three echoes moves half as much again on a W5500, and the total is
  5 % more; the echoes, each above an even part before and after, move up to about 3 % less.
- What it costs: with one segment each (six receivers and more in a ring of ten), an
  acknowledgement a segment where the stack otherwise sends one every second. Two segments each
  (four or five): one every second, on its own only where no answer takes it along. Per pass,
  `countReceivers` looks at every connection, and the window update reads the part once per
  receiving connection.
- One frame of a ring of more than two is never promised to those that receive (one exception: as many
  receivers as frames where they take no turns, below). A quiet connection stops counting when its
  claim runs out - `tcpReceivingFor` after its last octets, a round trip's timeout after room was
  offered to it again -; what it was offered stands, and those that go on are given its part. What
  bounds the ring then is not the sum of the offers but what those that send may have under way: all
  of the ring but that frame, which takes the first flight of a new client, the first segment of one
  that had paused, and what one sends again. Promised to the last frame, the ring dropped every one
  of these for as long as the others went on: two uploads opened beside five (two frames each) or
  ten (one each) in a ring of ten frames moved nothing until those stopped, whenever their sender's
  timer was longer than `tcpReceivingFor`.
  Where even parts are the whole ring, one connection has a frame less, each in its turn for a few
  of its offers (`Tcp::chooseWhoHasLess`; five on ten frames: 2, 2, 2, 2, 1). A frame less for all of
  them was one each, and with one frame every segment is acknowledged by itself: five uploads into a
  W5500 moved a tenth less. As many receivers as the ring has frames take turns (below), and those
  leave two frames free. No more than whole parts is given out at any other number: what the
  division leaves over stays free, and it takes the repeats of several at once - given out, seven of
  ten uploads that opened together held nine frames, and the other three came in one after the
  other, a timeout of the sender's apart, each twice the last.
  For the moment in which one joins, the ring can still be promised whole: its handshake offered it
  two segments before the others' parts got smaller, about one round trip. And the frame does not
  cover an opening of many at one instant: the first handshake offers the whole ring, as nobody else
  is known yet, and those after it two segments at least, more than any ring holds together. Those
  that lose theirs repeat together: of ten that opened at once into a ring of ten frames the last
  was under way after two timeouts of the sender's, of twelve after three.
  `TcpSizing::linkRxTurnsWhenFull` = false: as many receivers as the ring has frames keep one each
  and take no turns. Taking turns, an echo leaves with a shut window, and the opening follows as a
  segment of its own: eight echo connections on a CH390, a ring of eight, moved 13 % less. There
  nobody stood still without the turns for longer than one timeout; on a W5500 two that opened
  beside ten uploads moved nothing. Fewer receivers leave a frame free on either: without it two and
  four echo connections overflowed the CH390's ring and moved a fifth to a half less.
- A ring of two frames under a slow device (`Tcp::noteLook`). A frame kept free would be half of
  it, so there both are promised as long as the device looks at the ring in time. It does not when
  nobody looks for longer than the line takes to fill the ring (`tcp.linkRxFills`, 2.46 ms on a
  LAN8651), or when the driver stops reading with frames still in the ring because its time is up
  (`ringLeftUnread`): the ring is full before the next look, and what finds both frames taken is
  lost, 2 to 7 % of all frames. A small sender beside three uploads then waited up to 7 s, and of
  two uploads beside a stream of datagrams one stood still for up to ten seconds. One such look
  alone changes nothing. After a second within 40 ms
  (`tcpDelayedAck`) one frame stays free, for 40 ms from the last one, if any connection that may
  send has no part in the ring, and what the last pass offered keeps its turn until the next has
  looked. The same holds for a pass longer than `linkRxFills` in which frames came that nobody had
  been offered room for: datagrams, echo requests, ARP. There too one alone changes nothing: a
  device that keeps up has such passes now and then, the driver finds frame after frame and makes
  room as it reads. A driver that has the turns told between two frames (`tellTurns`) has them all
  the time, as the line then does not pause: that one is behind when it read for longer than
  `linkRxFills` for each segment and a sixteenth of it for each other frame. By the length of the
  pass alone, twelve uploads beside 200 datagrams a second were given one turn at a time and moved
  5.1 instead of 7.3 Mbit/s (`test_sim_both_directions`). Two uploads with nobody beside them keep
  both frames, however late the looks.

  Its price is highest beside a connection that is open and quiet: it holds one frame free for as
  long as the looks are late. Three uploads beside one, computed with the device model (not measured
  on a board), in Mbit/s:

  | from one read to the next | both frames promised | one free | with timestamps: both | one free |
  |---|---|---|---|---|
  | 0.3 to 0.9 ms and 1 ms of work a frame | 4.84 | 4.16 | 4.81 | 4.15 |
  | times measured on a board with sanitizers | 4.67 | 4.07 | 4.63 | 4.03 |
  | 2.5 to 2.8 ms | 4.60 | 2.24 | 4.56 | 2.23 |
  | 3.8 to 4.6 ms | 3.77 | 2.25 | 3.75 | 2.23 |

  A device that keeps up pays nothing there, nor does one that has a pass of 3 to 8 ms every 300 or
  500 ms. With both promised, 100 octets sent every 6 s waited up to 6 s for a place at 4 to 5.5 ms,
  now 7 ms. Single frames nobody was offered room for, one every half second (a SYN, a ping), are still
  lost where the ring is full, 0.3 to 1.7 % and up to 40 % where every look is late: the rule sees
  them only once one has come in. A stream of datagrams of 100 octets at 2 Mbit/s fills such a ring
  by itself, and TCP beside it stands still for seconds, as it did before.
- A SYN or SYN-ACK offers two segments at least (`handshakeOffer`): Linux sends no segment larger
  than half the largest window it was ever offered (tcp_bound_to_half_wnd), and offered one
  segment from the start it sent halves.
- As many receiving connections as the ring has segments, or more, take turns (`Tcp::giveTurns`;
  on a ring of two segments: more than it has): one
  segment each overflowed the ring, and one of twelve uploads waited seconds in its sender's
  retransmission backoff. What the receivers were offered and have not used leaves room for so
  many turns of one segment, less two segments kept free for the SYNs, zero-window probes and
  repeated first flights of those that wait: a connection whose first flight the full ring
  dropped repeats it after its timer as the two segments of `handshakeOffer` at once, and those
  that opened together repeat theirs together - with one segment of room, sixteen uploads opened
  at once left one without a byte for seconds (on a board two of twelve moved 50 kB in 10 s). It
  is counted in frames: a peer that cut its segment size (the largest it sent) fills a turn with
  two or three, and what its whole segments leave of one with a smaller one: Linux sends 1440 and
  8 octets into a turn of 1448 where a PPPoE line takes 8 from its segments (tcp_mss_split_point).
  A sender of messages leaves that rest, and once seen to, its turn counts as the frames it fills:
  as two, a turn for one of 1200 octets was all of a ring of two frames, and an upload beside four
  of them had none in one round of four.
  Such uploads have one turn at a time of a ring of two frames and move about half; counted as one
  frame, two of their turns put four into it. A turn is no more than a receive queue holds
  (`tcpRxBytes` below a segment).
  The rests of offers of more than a turn - from when fewer received, or from the handshake -
  leave room for one turn together, whatever they are. Counted whole, and a frame for every
  message, one connection that sent 100 octets every 50 ms and had opened alone stopped eight
  uploads into a CH390's ring of eight frames for five seconds, and for as long as it sent with
  20 octets (on a board; `test_sim_both_directions`). The turns go to those that have used theirs
  up, the one whose last turn lies furthest back first - round in slot order, one whose turn came
  back just after the round had passed it had one turn in five. Furthest back in the order the turns
  were given, not told: they are told in slot order, and numbered then, the first slot of a pass was
  the one furthest back again in the next and had twice the turns of the others. Those without a
  turn are offered a zero window. A
  turn ends when its window update is on the wire: from then on the segment is an offered edge
  like any other, used up before the next. The update goes out unasked - a sender at a zero
  window probes at growing intervals and would hear of its turn late.
  The ring is counted in frames (`ringSegment`), as `linkRxBytes` is: a full frame is as long
  whatever the peer fills it with, 1448 octets beside its timestamps or 1460 without. Measured by
  each peer's own segment, a ring of two frames, 2896 octets, held one frame of a peer without
  timestamps: such an upload alone had half the ring (4.6 Mbit/s on a 10BASE-T1S segment, 8.6 in
  frames), and beside one with timestamps, which had an even part, it was given a turn that never
  fitted and stood still for as long as the other sent (`test_tcp_ring_offer`, found by
  `fuzz_tcp_ring`).
  A turn whose room another connection's ring takes from the arena in the same pass is withdrawn
  before it is told and keeps its place in the order (`withdrawTurn`): told, it repeated the last
  acknowledgement and was spent.
- Who counts as receiving is counted once a pass (`countReceivers`) and followed in between. A
  connection whose application left its queue full has no part: offered less than a segment again,
  it stops counting (`offeredAgain`) until octets of its peer's come (`noteReceiving`) or its
  application reads. Counted for the round trip as after any other offer, three connections that are
  never read and send a few octets every 20 ms took a W5500 upload beside them from 34 to 24 Mbit/s.
  The price: a lone application that reads slower than its peer sends has its window opened by one
  segment at a time, not by two, twice the window updates. The edge may move by less than a segment
  then, where the algorithm RFC 9293 section 3.8.6.2.2 suggests waits for one; what is told always
  has room for a full segment, so that no small one answers it.
  A quiet one with less than a segment left
  of an even part is told its part once (`quietWithARest`), as one that takes turns is given a turn
  then: the step of a window update may be more than the rest leaves of the part, and untold it
  counted as waiting for as long as it was open, half of a ring of two segments kept from the upload
  beside it.
  It has no lower bound on what the window gains, not even an octet, though section 3.8.6.2.2 suggests
  one: the peer is always told of room for a full segment, so that no small one answers it, and a sender
  whose next segment does not fit sends nothing until its probe timer runs out (Linux v6.12: 200 ms or
  more; `testEveryRestIsToldOfAWholeSegment`).
  A turn's segment, used up, is not acknowledged at once on an upload (`acknowledge`): its sender
  waits for its next turn, not for the acknowledgement, and that turn's window update carries it
  (the delayed acknowledgement's timer, should the turn be later). When the receivers no longer
  take turns - others stopped counting - no turn comes: it goes with the next service pass
  (`Tcp::heldForNoTurn`), as with an even part, tried once a pass while the driver refuses it.
  Acknowledged at once while they do, every segment drew two frames - the acknowledgement and the
  next turn's update - and twelve uploads moved a fifth less than eight on a W5500 (26.4 against
  33.0 Mbit/s), a tenth less on a CH390 (19.1 against 21.5); now one frame a segment, as with
  eight.
- A ring of two segments (a 10BASE-T1S MAC-PHY's, `linkRxBytes` of two full frames): the scope is
  the sum - what all receiving connections are offered together stays within the ring, a lone
  receiver is offered all of it. Two rules make it move there. The two segments kept free beside
  the turns shrink so that two turns fit at once (`turnReserve`: a ring of three segments keeps
  one, of two none) - kept whole, a turn came only while nothing at all was held, one segment at a
  time for every upload together, each its own round trip: four uploads moved 4.6 Mbit/s of the
  10 Mbit/s segment, now 8.4. A connection acknowledges at once the segment that leaves it less than
  two segments of what it was offered (`lastSegmentOfPart`, only on rings of less than three
  segments): the second segment a delayed acknowledgement waits for is beyond the edge, so
  a lone upload went in pairs, one round trip each - 6.2 Mbit/s, now 8.4. This is more often than
  Linux acknowledges: its `__tcp_ack_snd_check` waits for more than one full segment outside its
  quick-ACK mode, as this stack does on larger rings; RFC 5681 section 4.2 asks for at least every
  second full segment and allows more. On a ring of ten frames acknowledging so moved four uploads a
  tenth less, so larger rings keep one acknowledgement for every second segment.
- Beside downloads whose send queues hold a shared arena, a connection that opens finds one or two
  blocks to lend. Where a block is smaller than a segment, two rules keep the uploads moving. The
  handshake offers its two segments all the same (`handshakeRoom`): a full segment waits in the
  packet it came in and takes no block, as long as the arena lends as much as it carries; while it
  lends less, the segment is cut to that and its rest comes again: once, as the connection opens,
  on the sender's timer (0.2 s with Linux), never later (`test_tcp_reserving`). Offered 1024 or
  2048 octets, a Linux sender sent segments of half that for as long as the connection lasted. And
  less than a segment left of an offer is no frame held (`giveTurns`): Linux uses such a rest of a
  turn only on
  its persist timer (tcp_snd_wnd_test refuses the segment, tcp_write_wakeup sends the piece), and a
  download never uses what its handshake offered. Two of them filled a ring of two frames, and
  nobody was given a turn: four uploads beside four downloads on a 10BASE-T1S segment moved 0.3 to
  0.7 Mbit/s together with a Linux sender, a segment for each delayed acknowledgement or persist
  timer, and the next upload alone 0.1 while they ended; now 1.9 to 2.2, and 6.6
  (`test_sim_both_directions`; against the kernel with `host_node_tc6`, [HostNode](HostNode.md)). A
  turn still has to be told: downloads served before it in a pass fill a staging ring without a
  reserve and its window update is refused. Served in the order of the table, with a peer of 724-octet
  segments, the uploads moved 0.03 Mbit/s, with one frame kept 1.0 (`txStagingReserve`,
  [TxStagingRing](TxStagingRing.md)). The price: segments that come while the arena has no room for
  them come again, whole or in part.
- A connection of small messages has room for a dozen of them left in such a rest, and it neither
  holds a frame nor needs a turn while they fit; once it was quiet for `tcpReceivingFor` it is given
  one, for it may send more than messages next. Counted as a frame for each message, a connection
  that had sent 60 of 100 octets held the ring for as long as it stayed open: four uploads beside it
  moved 0.7 Mbit/s instead of 6.8, and one upload beside two that send a message every 50 ms 0.3
  instead of 4.3 (against the kernel, on a 10BASE-T1S segment). Until it has used up all but a
  segment of the two its handshake offered, each of its messages still holds the ring for
  `tcpReceivingFor`: beside one that sends 100 octets every 300 ms, four uploads move 1.5 Mbit/s for
  its first fifteen messages (simulated).
- What it does not do: the handshakes offer two segments each whatever the ring holds, so many
  connections opening at once still overflow it in their first flights. Nor does a window update
  overtake the frames already queued for sending: beside downloads, an upload's turn waits behind
  them. And a turn wants room for a whole segment in the connection's queue (a window of less
  than a segment would be used by a Linux sender only on its persist timer: its
  tcp_snd_wnd_test refuses a full segment into it): beside downloads whose send queues hold the
  arena, an upload of a sizing with blocks smaller than a segment takes the rest of one from the
  arena's floor (`tcpArenaRxFirst`, [Buffers](Buffers.md)); at the floor's last two blocks it
  has one block and no turn until it has more.

`test_sim_shared_ring` (`--table`: one to sixteen uploads, one to eight echoes, eight downloads and
four downloads beside four uploads into a ring of ten frames, shared and not, with the frames the
receiving end sends), `test_sim_ring_segment` (`--device`: the ring of two frames on a half-duplex
segment shared with the peer) and `test_sim_ring_chips` (`--device`: the wired chips' rings behind
their buses), [Simulation](Simulation.md).

### The segment size on a link whose router said how much it carries

`linkMss(remote)` is what a SYN offers and the most a connection sends: the traits' size -
and over IPv6 no more than `host.v6LinkMtu` less sixty octets, where a router advertisement
gave one (RFC 4861 section 6.3.4; [Slaac](Slaac.md)). The peer's own offer is capped by it
when a connection is accepted and when one of ours is answered. The IPv6 layer fragments by
the same value; TCP knowing it is what keeps a full segment from being two fragments. A lower
value advertised while connections are open reaches them on the next service pass
(`followLinkMtu`): their segments are cut down as after a Packet Too Big, never grown back.

`pathMss(remote, now)` is `linkMss` and no more than the path MTU learned for that host leaves
([PathMtu](PathMtu.md)): the cap of every connection being opened, and through `followPathMtu`
of the open ones once a report arrived - whichever connection, or UDP datagram, it quoted
(RFC 1191 section 6.4). A SYN offers `linkMss`, not this: the path towards us is another one.

### When the address goes

A DHCP NAK or an expired lease sets the host's address to 0.0.0.0 (RFC 2131 section 4.4.5:
the client "MUST ... stop using the network address"), and a new lease may bring another.
Every connection opened on the old address ends on the next service pass (`followAddress`),
without a reset - there is no address left to send one from - with `TcpCloseReason::addressLost`
and `tcp_address_lost`. Kept, it sent from 0.0.0.0 until its retransmissions gave up. Its frames that still wait in
the driver's staging ring go with the address ([TxStagingRing](TxStagingRing.md)).

The same for an IPv6 address that became invalid (RFC 4862 section 5.5.4: "An invalid address
MUST NOT be used as a source address in outgoing communications"): a DHCPv6 address withdrawn
(valid lifetime 0), expired, replaced by another at a renewal, declined or released, and a
SLAAC address whose valid lifetime is over. The host counts every such loss in
`host.v6AddressesLost` (one byte, `clearV6Dhcp` and `dropV6Address`), and `followAddress`
looks at its connections when that count or the IPv4 address moved - one more byte compare on
the pass that has nothing to do. A connection stays while its local address is still one of
the host's (`holdsLocal`: the IPv4 address, or `host.isOurUnicast`), and a deprecated address
is (same section: it "SHOULD continue to be used as a source address in existing
communications"). Before, an IPv6 connection on an address that went sent from it until its
retransmissions gave up.

A handshake waiting in the backlog for its third leg on an address that went is dropped too,
counted in `tcp_address_lost` - over IPv4 as well, where its SYN-ACK retransmissions left from
the new lease's address. `followAddress` runs first in `service`, before the backlog's
retransmissions: in the pass the address goes, nothing leaves from it.

And while there is no address, no connection is opened: `connect` asks source selection
(`host().sourceFor`) for the address before it takes a connection, and with none - no IPv4
address before the first lease or after it ended, no IPv6 address for the destination's scope
while the link-local one is under its test - returns `nullptr`, sending nothing (MUST-44 in
[Conformance](Conformance.md)). Before, the connection took 0.0.0.0 or `::` as its address and
kept it (RFC 1122 section 4.2.3.7): its SYNs left from there, and an address that came later
was not the connection's. Every segment that is to leave with no address of ours under it is
refused in the IP layer as well (`ip_no_source`; [Ipv4](Ipv4.md), [Ipv6](Ipv6.md)).

## What TCP tells the neighbour cache

An acknowledgement that advances is proof that what was sent reached the peer, and so that
the next hop towards it carried it. With `Traits::neighborReachability` TCP says so
(`applyAdvancingAck` -> `L3::confirmReachable(remoteIp, now)`, once a second a connection),
and the neighbour cache asks that neighbour nothing while a connection through it makes
progress (RFC 4861 section 7.3.1; [NeighborCache](NeighborCache.md)). Data the peer does not
acknowledge confirms nothing: after thirty seconds the neighbour is probed, and after three
unanswered probes given up - the connection's own retransmissions then wait for a new
resolution.

Thirty seconds are too long for the connection itself. A peer whose hardware address changed -
an announcement moves no entry ([NeighborCache](NeighborCache.md)) - or for which a wrong one
was believed from a corrupted ARP reply, gets nothing that is sent; the retransmissions of the
first thirty seconds find the entry confirmed, and the one after them starts the five seconds
before the first probe. What became of the connection then hung on what else was sent to that
neighbour. A frame of another service - a time query through the same gateway - between 30 and
some 43 s after the change had the old address dropped before the last retransmission, and that
one found the peer: the connection had stood still for 51 s and went on. With nothing sent there
in that time it was given up, the right address one question away. So TCP also says the opposite
(RFC 9293 section 3.8.3 (b), MUST-20: "pass negative advice [...] to the IP layer"): from the
third timeout in a row on (`Tcp::doubtRetries`, the RFC's R1), for an open, a half-open and a
connection, it calls `L3::doubtReachable(remoteIp, now)`, and the neighbour cache probes the
next hop at once. The same with every keepalive probe after one that went unanswered: an idle
connection whose neighbour another connection had confirmed could be given up that way. Nothing
is held back meanwhile, and a peer that is only slow answers the probe and stays known. At a
round trip of a few milliseconds data sent to the old address arrives 6 s after it was first
sent: timeouts at 0.2, 0.6 and 1.4 s, probes at 1.4, 2.4 and 3.4 s, the entry dropped a second
later, and the retransmission at 6.2 s asks everybody. A peer that has shut its window is not
covered: a probe of the window is no retransmission that failed (RFC 1122 section 4.2.2.17), so
nothing is said, and the neighbour is found after the detection's own time by the next probe, up
to `tcpRtoMax` later. What ends a connection whose window stays shut is the user timeout, as
ever.

## Loss recovery after RFC 8985: the tail loss probe, and loss detection by time

`features.lossProbe` (off by default; it needs SACK). Two things a flight of two or three
segments cannot do: draw three duplicate acknowledgements, and say that its *last* segment
was lost. On a small window both ended in the retransmission timer - `tcpRtoMin` at least,
a hundred round trips of a wired link - for every loss.

**The tail loss probe (section 7).**

- `scheduleLossProbe` (7.2) runs when new data leaves and when an acknowledgement advances:
  the probe is due after two smoothed round trips (`tcpLossProbeMin` at least),
  `tcpLossProbeAckDelay` later while less than two full segments are in flight - the peer
  owes an acknowledgement at once only for every second full-sized segment - and never
  later than the retransmission timer. Not in fast or RTO recovery, not while the
  scoreboard holds a block, not into a shut window.
- `sendLossProbe` (7.3): the last segment in flight goes again (or the FIN), if no probe is
  already out and a round trip was measured since the last one. It is no timeout: the
  window stays, nothing backs off, and the retransmission timer starts afresh behind it.
  The RFC has it the other way round - "SHOULD transmit a previously unsent data segment,
  if one exists" -, and the last one again only without. Not here: a lost tail is then
  reported by the probe instead of repaired by it. In the simulation transfers over a small
  window took 2 to 4 % longer that way at 5 to 9 % loss, and as long without loss.
- `lossProbeAcked` (7.4): an acknowledgement that covers the probe either says that both
  the segment and its probe arrived (a DSACK, or a plain duplicate ACK) - nothing was
  lost - or it does not, and then the first acknowledgement of later data halves the
  window: the probe repaired a loss (`tcp_loss_probe_repairs`; "it MUST assume" so, though
  only the report of the second copy may have been lost). When the probe's octets are SACKed while older data
  is not acknowledged, that data is lost and SACK recovery begins at once
  (`tcp_loss_probe_recoveries`).

**Loss detection by time (section 6).** RACK's rule: "a segment is lost if another segment
that was sent later has been delivered and the reordering window has passed". The RFC
keeps a send time for every segment; this engine keeps a byte ring and no segments, and
takes the part that needs none. Of data sent once, what has the lower sequence number was
sent earlier - so everything below a SACK block was sent before what the peer holds, and a
reordering window after that report it has had its time.

- `detectLossByTime` runs on every acknowledgement and when its timer (`reorderAt`) is
  due: a hole below the lowest SACK block is given `reorderingWindow`, then SACK recovery
  begins (`tcp_rack_recoveries`) - after one duplicate acknowledgement, not three.
- `reorderingWindow` (step 4): a quarter of the smoothed round trip (the RFC's minimum
  round trip is not kept; the smoothed one errs on the side of waiting), at most the
  whole of it; nothing at all once three segments' worth is SACKed and no reordering was
  seen.
- Reordering (step 3): a hole that fills without our sending it again was only late.
  `reorderingSeen` is then set, and three duplicates alone no longer start a recovery
  (`reorderingDefers`) - they are what reordering looks like, and each used to halve the
  window. Time decides from there on.
- `adaptReorderingWindow`: a DSACK says something was sent again that had arrived; the
  window grows by a quarter round trip, once a round trip, and goes back after sixteen
  recoveries.
- A recovery that time began has seen one duplicate acknowledgement; its third is not RFC
  5681's three. `applyDuplicateAck` starts no recovery inside a recovery - it did, and sent
  every hole a second time.
- `noteRepairArrived` (steps 2 and 5): a partial acknowledgement says that a repair has
  arrived, and what was in flight when the recovery began left before any repair: what of
  it is not reported is lost, whether a block lies above it or not. A burst took it with
  the hole, or a receiver without memory dropped it for being out of order (this engine
  does, Linux under memory pressure: `tcp_prune_ofo_queue`). RFC 6675 has it in the network until
  enough is reported above it, for a tail never: `pipe` stood at the halved window or
  above, nothing went, and the retransmission timer ran out. Now `pipe` leaves it out
  (`probe.overtaken`), and it goes again from the bottom as the window allows, before new
  data and in place of the rescue. Not where the acknowledgement comes sooner than half a
  round trip after the last repair (a whole one where reordering was seen): a late
  original drew it. Not what was sent for the first time in the recovery. Without
  `lossProbe` RFC 6675 alone holds.
- `detectLostRetransmission` (figure 1 of the RFC, events 5c-7b): a retransmission that is
  lost in its turn. RFC 6675 sends a hole once in a recovery and leaves the rest to the
  retransmission timer. Without a send time per segment this is known of one hole, the one
  at SND.UNA. What proves its retransmission lost is the delivery of something sent AFTER it
  (RFC 8985 6.2, step 2), and two kinds of octets are known to be: data above SND.MAX as it
  stood when this hole was sent again - new data, a report of it is proof whenever it
  comes (after a partial acknowledgement: SND.MAX at the last repair, which the new first
  hole's was not later than) - and the holes sent again after this one (they go in rising order), whose report
  counts from half a smoothed round trip after the last retransmission of the recovery, a
  whole one on a path that has reordered: sooner, it is taken for a late original. Not
  proof: the rest of the original flight above the hole. It left before the
  retransmission and its reports keep coming for up to a round trip after it; counting
  them sent the hole a third time while its retransmission was on its way, at every
  report on a round trip under a millisecond (Linux counted `TCPDSACKOldSent` for nearly
  every one). A partial acknowledgement ends a verdict that waits for the reordering
  window: it was about the old first hole. A reordering
  window later the hole is sent again, the window is halved again ("the loss of a
  retransmission must be taken as two indications of congestion") and the retransmission
  timer starts afresh (`tcp_rack_retransmits_lost`) - once a verdict: a third sending the
  link refuses is tried again on the next pass, not counted or halved again. The pass goes on
  where nothing left for a verdict (`Tcp::service`): an acknowledgement owed leaves in it, and
  the retransmission timer runs while the link refuses every frame. A path-MTU report that
  rewinds SND.NXT to SND.UNA ends the recovery and the verdict with it (kept, it came due on
  every pass or sent the first segment twice; regression
  `fuzz_tcp_board/sack_verdict_after_a_path_mtu_rewind`), and so does an acknowledgement that
  passes the hole (`test_tcp_loss_probe`). Not seen: a
  second loss of a hole further up before it is the first one, the delivery of the rescue
  retransmission (RFC 6675's NextSeg rule 4 - its original tail was never known lost, and
  that original's reports come up to a round trip after the repair), and anything where
  nothing is sent after the retransmission - a window of two or three segments, or a send
  ring the flight fills. Those stay the timer's (RFC 8985 arms no loss probe in a recovery,
  section 7.2): against the kernel at 5 % loss, 56 runs, the board node had 56 retransmission
  timeouts where a detector that took the rest of the original flight for proof had 38 - and
  that one sent 843 holes a third time, 566 of them to a peer that had them (now 135 and 47),
  the kernel's own timeouts 193 (now 136), the median time 1.2 s (now 1.0).

What it is worth, measured. Two nodes of board size (a 4 KiB window), 150 000 octets each
way, sixty runs ([Simulation](Simulation.md)): at 1 % loss 3 retransmission timeouts where
there were 73, and 0.2 s at the median instead of 0.6 - the time of a clean wire; at 5 %
loss 21 instead of 356 and 0.5 s instead of 2.6. On a clean wire neither a probe nor a
recovery ever happens (a run in which one does fails). Against the Linux kernel
([HostNode](HostNode.md), a megabyte echoed): at 1 % loss 0.1 to 0.3 s and no timeout
where it took 0.9 to 1.6 s and up to twelve; at 5 % loss 1.0 to 1.9 s and two timeouts
where it took six to eight seconds and sixty.

## After a retransmission timeout

What was in flight when the timer ran out goes again in slow start, as RFC 5681 section 3.1 has it: one segment at
the timeout, two with its acknowledgement, four then (`repairAfterTimeout`, `rtoRecovery`, counted in
`tcp_timeout_repairs`). The loss window is one segment as it is sent - `effectiveMss`, the timestamp option's 12
octets taken off (RFC 5681 section 2: SMSS "does not include the TCP/IP headers and options"; RFC 9293 section 3.7.1):
a window of the offered MSS let a second segment leave beside the first. The same holds for the floor of the window,
F-RTO's three segments (RFC 5682 step 3a), the two segments under `ssthresh` (RFC 5681 equation 4) and the one
segment a path-MTU report's rewind starts from (`onPathMtu`).

What is taken as lost: the scoreboard is emptied at the timeout (RFC 2018 section 8), and RFC 6675 section 5.1 leaves
the choice open ("filling in the sequence space reported as missing", NextSeg being "inappropriate" there). Without
`lossProbe` the whole flight, as RFC 5681's timeout takes it, less what the peer reports holding since. Holding back
what lies above every block until the acknowledgement passes them (missing read narrowly) was tried and changed
nothing measurable (`test_sim_tcp`'s board cells at 20 % loss, the kernel's loss cells). With `lossProbe` RFC 8985
section 6.3 decides: the first segment, and the others once they left a round trip and a reordering window ago.
Segments carry no send time here, so if anything left that recently (`lastDataSent`; an application that wrote just
before the timer ran out, section 3.5's example) only the first goes until that sending is as old (`markLostOnTimeout`,
`probe.reorderAt` - RACK's own timer of section 6.2 step 5, as Linux's RACK arms it in the Loss state, not section
3.5's "new RTO interval"); otherwise the whole flight, as Linux marks it (tcp_input.c, the timeout's marking of
losses).

`SND.NXT` stays where it is - the data is sent, and an acknowledgement above the repair means that it arrived after
all -, what the peer has reported holding since is left out, a segment fits the peer's window, and a FIN behind the
data goes again with it. New data waits until the repair is through; duplicate acknowledgements
during it start no fast retransmit (RFC 6582 section 3.2). Nor do those behind it that only answer the copies - a delay
ran the timer out, and all of the flight came twice -, `Tcp::answersACopy`: with SACK blocks, those that report nothing
but octets of the last window below the acknowledgement (RFC 2883; a block above it counts also where it was reported
before, though RFC 6675 section 2 asks for "previously unacknowledged and un-SACKed octets"), and without any an
acknowledgement of `recover` itself (RFC 6582 section 3.2 step 2: it must cover "more than recover"). The price of the
second: towards a peer without SACK a loss of the very first segment sent behind the repair waits for the timer - in the
simulation, 1 to 9 % loss, one transfer of 135, 5 % longer; behind a standstill of 300 ms, 5 to 20 % loss, short
transfers 2 % longer over all, 5 % with timestamps. So does one behind any repair towards a peer that agreed to SACK and
has no room for what comes out of order - this stack, short of packets (`TcpOutOfOrder::oooPoolReserve`) -: its
acknowledgements carry no block, and RFC 6675 section 2 counts only those with one as duplicates. The loss probe finds
it earlier, where it is on. Nor is an acknowledgement a sign of loss that the network itself delivered twice; on a path
that doubles every one, two more were enough before. What it buys:
after a standstill of the path with one segment lost or none, long transfers took up to 5 % less. Behind a fast recovery
a peer without SACK is not held to the rule, though the RFC and Linux do (v6.12 tcp_input.c, tcp_try_undo_recovery):
kept there too, it made eight of the same 135 transfers longer, one of them twice as long. Not kept, a path that
overtakes four segments and more draws a second needless fast retransmit with the copies of the first; section 4 leaves
the choice to the sender. A path-MTU report ends the repair: that rewinds `SND.NXT` and all of the flight goes again
anyway.

Only the oldest segment used to go again, the next one after the *next* timeout: ten segments lost in one burst, at a
round trip of 20 ms, cost ten timeouts and 2 s, with SACK or without; now one timeout and 260 ms
(`test_tcp_window_recovery.cpp`). In the simulation, 40 seeds a cell: 20 % loss 44 s to 19 s at the median, 5 % loss
with a roomy window 6.5 s to 5.3 s and at worst 31 s to 8 s, a bottleneck with a queue of eight 11.3 s to 9.7 s.

## What acts on the window in a recovery

Three switches in `TcpFeatures`, all off by default, all needing `sack`:

- **`duplicateSack`** (RFC 2883, RFC 3708). A segment that arrives twice is reported to the peer, as the first block of
  the acknowledgement it draws (`reportDuplicate`, `tcp_duplicates_reported`) - only the octets that arrived twice (RFC
  2883 section 4.2): the peer takes that block, like any above its SND.UNA, for data held, and one that reached past
  what was parked had the next acknowledgement renege on it (`test_tcp_no_renege`, `fuzz_tcp_dsack`). And the other way
  round: where every segment a fast recovery sent again is reported by the peer as a duplicate, nothing had been lost,
  and the threshold and the window go back (`duplicateHeardOf`, `tcp_spurious_recoveries`). A report of a segment that
  was never sent again means that the network doubles segments, and ends that for the connection (RFC 3708, A.4); a
  segment sent more than once ends it for the recovery (A.3). With `lossProbe` such a recovery also counts as reordering
  seen.
- **`proportionalRate`** (RFC 9937). In a SACK recovery the window comes down over the round trip, in step with what
  each acknowledgement says was delivered, instead of falling to `ssthresh` at once - half a window of silence, and
  after a burst of losses a burst of repairs (`reduceInProportion`). Where time began the recovery, every hole below
  what the peer holds counts as lost (section 6.2). The window's last fraction is rounded up to a segment in a
  recovery too (`usableWindow`, `sackRecovery`), so what is sent is the RFC's amount to within one segment. Without
  SACK, NewReno as before.
- **`forwardRto`** (RFC 5682 section 3, response of RFC 4015 section 3.4). After a timeout the first acknowledgement
  that covers all the timeout sent again but only a part of the flight sends two *new* segments (one that covers
  less: the conventional repair, section 2.1 step 2a), Nagle or not (Linux's tcp_xmit_recovery, TCP_NAGLE_OFF);
  the next acknowledgement - a duplicate by RFC 6675 section 2 too, one that reports new data with another window
  (`forwardRtoReported`, as Linux's tcp_process_loss on FLAG_DATA_SACKED) - decides: if it acknowledges data
  sent before the timeout, the timeout was a delay, the flight does not go again, and the window is what is in
  flight and what that acknowledgement released (`tcp_spurious_timeouts`). What the peer had reported before the
  timeout does not count, though the timeout empties the scoreboard (`TcpRecoveryState::reported`; Linux keeps the
  marks): reported again it is "acknowledged earlier" (step 3b), and the repair goes on. Not tried in a recovery,
  without new data or without room in the peer's window - on a window of a few kilobytes mostly not. The
  retransmission timer itself is not adapted (section 3.6).

What they are worth, measured in the simulation (`test_sim_options_recovery` and `test_sim_options_roomy`, two nodes
with a window of 64 KiB, 300 000 octets each way, 150 seeds, the loss probe on):

| | without | with |
|---|---|---|
| `duplicateSack`, 8 ms of jitter | 0.8 s, 6267 fast retransmits | 0.5 s, 1402 |
| `duplicateSack`, 20 % of the frames 3 ms late | 0.4 s, 5272 | 0.2 s, 1208 |
| `proportionalRate`, 1 Mbit/s with a queue of eight | 3.1 s, 150 timeouts | 2.8 s, none |

Elsewhere no difference that stands out: `duplicateSack` and `proportionalRate` without the loss probe, and `forwardRto`
on every one of these wires, whose delays never reach the 200 ms the timer adds to the round trip - what it does is in
`test_tcp_window_recovery.cpp` only. All three together are not better than `duplicateSack` alone but for the
bottleneck, and at 5 % loss slightly slower (0.4 s instead of 0.3).

## Window scaling (RFC 7323)

The 16-bit window field caps a connection at 64 KiB in flight, and throughput
at `window / round-trip time` — 8 KiB over a 100 ms path is 0.65 Mbit/s no
matter how much bandwidth there is. The window scale option multiplies the
field by a negotiated power of two.

Three rules, each of which breaks a connection if got wrong:

- **The option appears only in a SYN**, and scaling is in effect only if *both*
  ends sent one. `negotiateWscale` sets `wscaleOk` accordingly; if the peer
  stayed silent, both shifts stay zero.
- **A SYN's own window is never scaled** — the option it carries has not been
  agreed yet. `emit` applies a shift only when `wscaleOk && !syn`.
- **A shift above 14 is clamped, not rejected** (section 2.3). Dropping the
  connection would be worse than scaling slightly conservatively.

The shift we request is derived from `tcpRxBytes`: just enough for the buffer
to fit the 16-bit field. A configuration of 64 KiB or less asks for zero, which
is why the option changes nothing until the buffers grow — and why it pairs
naturally with the ring arena, where a large `rxBytes` is a *cap* rather than
per-connection memory.

Because the advertised window is `free_space() >> shift`, truncation means we
always advertise slightly less than we have, never more.

## TCP options

Four options are implemented. MSS is unconditional; the other three are
compile-time switches in `TcpFeatures` (see [NetTraits](NetTraits.md)) *and*
negotiated in the handshake, so a switch only decides whether this end offers
the option — a peer that stays silent always gets a connection without it, and
turning a switch off can never break interoperability.

| Option | Kind | Switch | Cost when negotiated |
|---|---|---|---|
| MSS | 2 | always | 4 bytes, SYN only |
| Window scale (RFC 7323 §2) | 3 | `windowScaling` | 4 bytes, SYN only |
| SACK-permitted / SACK (RFC 2018) | 4 / 5 | `sack` | 2 bytes on the SYN; 4 + 8·blocks on pure ACKs with holes to report |
| Timestamps (RFC 7323 §3) | 8 | `timestamps` | 12 bytes on **every** segment |

Options are built into a staging array by `buildOptions` and copied into the
packet, rather than sized by one function and written by another. The length has
to be known before the packet is allocated, and two functions that must agree on
it to the byte is how every segment ends up malformed the day they stop agreeing.

### Timestamps

Two things come out of carrying them:

- **Round-trip samples that survive loss.** Karn's algorithm must discard any
  sample spanning a retransmission, because a bare ACK cannot say which copy it
  acknowledges — so the RTO estimator goes blind for exactly as long as the path
  is losing packets, which is when a good RTO matters most. `TSecr` identifies
  the transmission, so sampling continues through recovery.
  `collectTimestampRtt` is the primary sampler and `collectRttSample` the
  Karn-limited fallback for peers that do not carry the option.
- **The handshake is the first sample** (`Tcp::sampleHandshake`), where Linux
  v6.12 takes it: the SYN-ACK in SYN-SENT (tcp_rcv_synsent_state_process calls
  tcp_ack, whose tcp_clean_rtx_queue sets FLAG_SYN_ACKED), the ACK of our
  SYN-ACK in SYN-RECEIVED (tcp_synack_rtt_meas) - by the echoed timestamp,
  else by the clock: connect() times the SYN, `promote` the backlog's SYN-ACK
  from when it was sent, and neither across a retransmission (Karn, Linux's
  "!req->num_retrans"; a SYN-ACK a repeated SYN drew is a second copy as
  well, `synAckRepeated`, though the timer's count stays; a simultaneous
  open's SYN|ACK is our SYN again). Nor from an echo of a SYN copy before
  the last one sent (`echoBeforeTheLastSyn`): a server keeps the first SYN's
  TSval for its whole handshake (Linux's tcp_check_req, this stack's
  backlog), so after a retransmission the echo does not say which copy was
  answered, and from the first it holds our own timeouts - 3 s measured on a
  path of 2 ms, an RTO of 9 s that stretched the peer's first sample in turn
  (`test_sim_addresses` 'loss 20 %' seed 58, when it was found). Linux takes
  that one. RFC 6298 §2.2 makes it SRTT = R, RTTVAR = R/2, RTO = 3 R. Without it the first
  sample was the first acknowledgement of data, taken whole - and when that
  echo was a stretched one (the peer's segment carrying it lost and sent
  again, still echoing the TSval it held, RFC 7323 §4.3) the connection kept a
  long RTO: 3 s measured, 9 s and then 10 s on a path of milliseconds, and a
  FIN lost three times was acknowledged 71 s after it first left
  (`test_sim_addresses`, 'loss 20 %' seed 249). **Not** when a copy of the
  SYN-ACK waited behind neighbour resolution (`handshakeParked`, from
  `Dispatch::parked`): it left with the TSval and the timer of before the
  wait, and its sample is the stretched one - a first attempt that sampled
  every handshake failed 4 of 300 'loss 20 %' runs of `test_sim_addresses`
  instead of 1. Linux takes that sample (its skb and TSval are stamped in
  tcp_transmit_skb, before the neighbour queue): a deviation in caution.
- **A handshake that timed out** (`RttEstimator::handshakeTimedOut`): RFC 6298
  (5.7) - "If the timer expires awaiting the ACK of a SYN segment and the TCP
  implementation is using an RTO less than 3 seconds, the RTO MUST be
  re-initialized to 3 seconds when data transmission begins". The timer that
  expires in SYN-SENT or SYN-RECEIVED (`retransmit`, also before a simultaneous
  open, whose SYN-ACK starts the retries again) and the backlog's SYN-ACK timer
  (`promote`, from the half-open's retries) mark the estimator; while no sample
  replaces it, the first data's timeout is 3 s, not `tcpRtoStart`. A SYN-ACK
  drawn again by a repeated SYN is no timeout. Linux:
  tcp_init_metrics (net/ipv4/tcp_metrics.c) falls back to TCP_TIMEOUT_FALLBACK
  whenever the handshake gave no sample. Without it the node sent a LAST-ACK's
  FIN again one second after it, where Linux waits three (the reaction grid's
  closing rows, `test/net_live/reaction_grid.py`).
- **RTTVAR when the round trip falls** (`RttEstimator::sample`): RFC 6298 §2.3,
  except that where the new sample lies below SRTT and RTTVAR would grow, it
  grows at an eighth of the gain - 1/32 of |SRTT - R| - RTTVAR - as Linux v6.12
  tcp_rtt_estimator has it ("m < 0 ... m >>= 3", after Eifel). By the formula
  alone a short sample after a long one raised the RTO: 3 s then 10 ms gave
  10.1 s after 9 s; damped, 8.8 s. Not its per-window maximum of the
  deviation (mdev_max).
- **The margin of the timeout** (`Congestion::rtoFromEstimate`): SRTT plus at least
  `tcpRtoMin`, as Linux's rttvar_us is never below its tcp_rto_min. On a steady
  path RTTVAR decays to nothing; as a floor under the sum alone `tcpRtoMin` left
  a path of 200 ms a timeout of 203 ms, and every acknowledgement the peer
  delayed (RFC 9293 §3.8.6.3) set it off, with nothing lost (`test_sim_tcp`,
  slow reader, delay 100 ms).
- **PAWS** (`paws`, folded to off without `timestamps`): a segment whose
  timestamp went backwards cannot belong to this incarnation of the connection,
  whatever its sequence number says. Only load-bearing above ~286 Mbit/s — 4 GiB
  of sequence space inside a 2-minute MSL — which is why it is a separate switch.
  After more than 24 days without a segment from the peer, TS.Recent is invalid
  (RFC 7323 §5.5: a peer's millisecond clock wraps its sign bit in 24.8 days):
  the next segment is accepted whatever its timestamp, and R3 makes its TSval
  TS.Recent - once its window and acknowledgement are found acceptable, as for
  any other. Without that the connection would refuse everything for the next
  24.8 days. A segment PAWS refuses is answered as Linux's tcp_validate_incoming
  answers it: a SYN with a challenge ACK (RFC 5961 §4.2), an acknowledgement
  alone from behind `rcvNxt` not at all (tcp_disordered_ack_check: "Old ACK are
  common" - a departure from R1, "Send an acknowledgment in reply", which asks
  it of every refused segment), anything else as a segment
  outside the window is - at most once a `tcpOutOfWindowAckInterval` when it
  carries nothing - from the connection's own limit, never one the stack shares
  (`test_tcp_side_channel`). A handshake in the backlog judges every segment but a
  reset against its SYN's TSval (Linux's tcp_check_req; [the backlog](#the-listen-backlog)).
- **A TS.Recent of 0 judges nothing** (`Tcp::olderThan`), as in Linux's
  tcp_paws_check: "Some OSes send SYN and SYNACK messages with tsval=0 tsecr=0,
  then following tcp messages have valid values. Ignore 0 value, or else
  'negative' tsval might forbid us to accept their packets". The next segment taken
  that is not ahead of `rcvNxt` - the third step, or the first data behind such a
  SYN-ACK - sets TS.Recent, as
  tcp_check_req writes the third step's TSval to the request its child reads and
  tcp_replace_ts_recent asks tcp_paws_check. Judged by the 0, a peer whose clock was
  past 2^31 had its third step refused once it had taken a slot, and everything behind
  its SYN-ACK (`test_tcp_options`).
- **TS.Recent comes only from a segment in the window, or a repeat just
  behind it, with an acceptable acknowledgement** (RFC 7323 §5.3: R2, the
  window, before R3 records; RFC 5961 §5.2 drops a segment with an
  unacceptable ACK whole, RFC 9293 §3.10.7.4 one
  without the ACK bit): `recordTimestamp` runs after the first step, the ACK
  bit and the ACK's range check, in Linux's order
  (tcp_validate_incoming, tcp_ack, then tcp_replace_ts_recent; RFC 7323's
  appendix D summary records before the acceptability test). Recorded before
  the ACK was judged, a segment at `rcvNxt` with an acknowledgement nobody sent
  set TS.Recent to its own TSval, and PAWS dropped the peer's real segments.
  Of a segment in the window, one that reaches Last.ACK.sent, `SEG.SEQ =<
  Last.ACK.sent =< SEG.SEQ + SEG.LEN` - Linux's form, from its rcv_wup
  (`recordTimestamp`). Last.ACK.sent is `rcvWup`, kept once for both: RCV.NXT
  as the last acknowledgement that left had it (`emit`, on success only), or
  IRS + 1 the moment the handshake gives it (`promote`, `processSynSent` -
  Linux's tcp_rcv_synsent_state_process sets rcv_wup there too, before its
  ACK is sent, so the peer's first segment records its TSval even when the
  link refused the third step). §4.3's `SEG.SEQ =< Last.ACK.sent` alone is a comparison
  modulo 2^32 that a segment 2^30 behind `rcvNxt` passes too: a sender knowing
  only the four-tuple set TS.Recent 2^30 ahead of the peer's clock with one
  guess in four, and PAWS then dropped every real segment of the peer as old -
  its retransmissions keeping the connection heard, so the 24-day rule never
  freed it. A pure ACK at Last.ACK.sent and a retransmission reaching over it
  set TS.Recent; so does a repeat wholly behind what was acknowledged that
  starts at most one segment (the MSS our SYN offered) behind it, with the ACK
  bit, an acceptable acknowledgement and octets (`recordRepeat`, before the
  first step answers it): RFC 7323 §4.3 rule (2), `SEG.SEQ =< Last.ACK.sent`
  with no lower edge (appendix D records so before the acceptability test),
  and appendix H (f)(1), the retransmission a lost acknowledgement drew. Cut
  shorter than the original - black-hole detection halves the segment after
  three timeouts - it ends behind Last.ACK.sent, and answered with the
  original's TSval it gave the peer a round trip spanning all its
  retransmission timeouts (what §4.3 (C) warns of for a filled hole): a first
  sample of 6 s, an RTO of 18 s on a path of milliseconds, and a FIN that
  missed the other end's FIN-WAIT-2. The band is measured from Last.ACK.sent,
  not `rcvNxt`, as for a whole repeat; it is the one in which a segment that
  reaches Last.ACK.sent records already, so a sender off the path gains
  nothing. A duplicate further behind - the first of several segments whose
  acknowledgements were all lost - sets nothing and is answered with the
  older TSval, as in Linux. Tested in `test_tcp_options` (a repeat cut
  short, and one while an acknowledgement is delayed) and in
  `test_tcp_side_channel` (the band's edge over IPv4 and IPv6, and a segment
  without the option).

Two details that are easy to get wrong, and are tested explicitly:

- The value on the wire is offset per connection (RFC 7323 §5.4). A raw uptime
  clock here is what `nmap -O` reads to report how long a device has been
  running, and it makes two connections from the same device linkable.
- **The effective send MSS drops by 12; the advertised MSS does not.** RFC 6691
  is explicit that the MSS *option* advertises MTU minus the fixed 40 bytes, as
  every peer computes it. Options come off the payload budget instead, in
  `effectiveMss`. Getting this wrong is silent: segments go out 12 bytes over
  the path MTU and are fragmented, or dropped by whatever has the smallest one.

An echo from the future, or older than `tcpRtoMax`, is refused — otherwise a
hostile peer could drive the RTO to its ceiling and stall every retransmission.

### SACK

The receiver side is nearly free: out-of-order segments were already being
parked in `ooo_`, and the information was simply being discarded when the ACK
was built. `collectSackBlocks` sorts them, coalesces touching ranges, and
orders the result most-recently-received first (RFC 2018 §4). At most three
blocks fit alongside timestamps, four without. A block begins above the
acknowledgement, never at it (RFC 2018 section 3: "contiguous and isolated";
Linux discards one at the acknowledgement as `TCPSACKDiscard`).

The sender keeps a scoreboard of ranges above `sndUna` that the peer has
reported holding. What lies between them is a hole, and holes are what
`sackRecovery` retransmits — rationed by RFC 6675's `pipe` rather than by
NewReno's habit of inflating cwnd one MSS per duplicate ACK to approximate the
same number. Entry follows RFC 6675 step (4.3): the first hole goes out
unconditionally, because recovery begins with cwnd halved and `pipe` is very
often already above it, so a strict loop would send nothing and fall through to
a timeout — the outcome fast recovery exists to avoid. Every time the hole at
`sndUna` goes out again the retransmission timer starts afresh, as on entry and
in fast retransmit (Linux's `tcp_xmit_retransmit_queue` re-arms it when it sends
the head of its queue): left running from the last partial acknowledgement, it
ran out a millisecond after that repair left, and the connection went to slow
start from one segment for a hole already repaired
(`testTheHoleAtTheFrontSentAgainRestartsTheTimer`).

`pipe` is that RFC's SetPipe: of what the peer does not hold, what is not lost
counts as in the network, and what was sent again counts (again). A hole is
lost (`holeIsLost`, the RFC's IsLost) when more than two segments' worth is
held above it, or three separate blocks. Every hole used to count as still on
its way; with a quarter of a flight missing `pipe` then stood at the
halved window after one retransmission, and a window with several losses was
repaired one round trip a hole. What is sent again follows NextSeg: holes below
the highest block, in order (`nextHole`); what lies ABOVE every block is not
known to be lost and is no hole — it used to be taken for one, and data sent a
moment ago went out twice as soon as there was room. For a tail that is lost
there is rule (4), `rescueRetransmission`: one segment a recovery, the last of
the flight below `recover`, only when no new data waits (rule 2), and only once
the acknowledgement has passed the entry's first retransmission (step 4.3's
RescueRxt, `sack.rescueAfter`) - sent beside the first hole it repeated a tail
that was still on its way. A departure from the rule's text: it asks for the
segment holding "the highest outstanding unSACKed sequence number", which is new
data once rule (2) sent some in the recovery; that left within the last round
trip, and the rescue takes the flight's own tail instead. Without any block (a partial acknowledgement that
covers them all) rules (1) and (3) have nothing: the rescue goes, and the rest
waits for the next acknowledgement or the timer - with `lossProbe` all of it is lost by
then and goes as the holes do (`noteRepairArrived`). A departure from step (C), which
sends only "If cwnd - pipe >= 1 SMSS": a segment goes while `pipe` is below cwnd - holes and new data alike, the
window's last fraction rounded up to a segment as outside a recovery (`usableWindow`), at most one segment more in
the network than the window, the allowance a window counted in packets gives. Held to a whole segment's room, a
simulated megabyte at 5 % loss with a send buffer of 16 KB took 8 to 14 % longer (median and 90th percentile of 30
runs), with 64 timeouts against 55. The price: a roomy window into a 1 Mbit/s bottleneck with a queue of eight frames
(`test_sim_tcp`, 30 runs) takes 2 to 7 % longer, with twice the timeouts (IPv4 240 against 120). The RFC 6675
reference recovers 458 of the 1020 first-loss patterns of `test_tcp_loss_grid` without the timer held to a whole
segment, 498 rounded up
(`testInARecoveryAFractionOfTheWindowSendsASegment`; `Rfc6675Reference::Room::roundedUp`).

`test_tcp_loss_grid.cpp` checks this on every loss pattern of small flights
(1 .. 5 segments, each lost once or twice, each acknowledgement lost or not,
SACK and timestamps on and off, with and without `lossProbe`; with it no cell needs the
timer in which one segment arrived above the first loss and no repair and no
acknowledgement is lost, however long the lost tail) and runs an
independent model of RFC 6675 (`Rfc6675Reference.hpp`: per-octet scoreboard,
IsLost, SetPipe, NextSeg, RescueRxt) beside the stack on every first-loss pattern
of flights up to eight: each hole is repaired in the same round trip as the
model repairs it (`--trace 10100011` prints both runs). Before, the model found
a rescue at the entry, and a partial acknowledgement without blocks that filled
the flight from the bottom - the tail a round late, the rescue's segment sent
twice. Measured in the simulation,
100 seeds, both families, roomy windows, loss probe off: 1 % loss 162 → 147
timeouts and 2968 → 2378 fast retransmits; 5 % loss 7661 → 7367 timeouts.

The measured difference (`test/net/test_tcp_options.cpp`), ten segments in
flight with two lost: **NewReno repairs one hole from the duplicate-ACK burst,
SACK repairs both.** The gain scales with segments in flight, so it is modest at
an 8 KiB window and large once window scaling makes 64 KiB affordable — the two
features are worth enabling together.

Blocks from the peer are validated before they reach the scoreboard. A block
above `sndNxt` is refused outright: believing it would make the hole walk
compute an offset past the end of the send ring. Reversed, empty and
already-acknowledged ranges are refused too. A retransmission timeout clears the
scoreboard entirely (RFC 6675 §5.1) — nothing is getting through, so what the
peer reported before it went quiet is no longer evidence about the network.

## Known limitations

These are real and deliberate; do not assume otherwise when debugging.

- **A peer with a cached long RTT stalls first-flight losses.** A Linux peer keeps an RTT per
  address (Linux: tcp metrics); a new connection to it starts its timer from that. After a slow phase,
  a burst of new connections whose first segments a full link ring drops waits several seconds
  for the retransmission. The stack cannot shorten the peer's timer: holding back the window,
  smaller segments and an earlier window update were tried and none removed the stall, while two
  of them cost throughput or opening time. Flushing the peer's cached metrics for the address (Linux: `ip tcp_metrics flush`) clears it.
- **A SYN that a full link ring drops is seen by nobody here**: no counter of TCP moves, and the peer sends it again
  by its own timer, after 1, 3 and 7 s. On a ring of two frames, senders with one fixed beat can meet every one of
  them: in the simulation, beside four that each send a full segment every 40 ms, all four SYNs of an upload found
  the ring full in half of the runs; with 30, 38, 39, 41, 42 or 50 ms it opened in every run.
- **Loss is declared from duplicate ACKs** (or, with `features.lossProbe`, by
  time), not from the scoreboard. RFC 6675's `IsLost` decides what counts as in
  the network during a recovery; it does not begin one.
- **PRR, D-SACK and F-RTO are off by default** ([above](#what-acts-on-the-window-in-a-recovery)).
  Without them the rate during recovery is whatever `pipe` against a halved cwnd allows, and a
  delay burst on a radio link costs a real congestion response even though nothing was lost.
  There is no Eifel detection by timestamps (RFC 3522), and a spurious timeout does not adapt
  the timer (RFC 4015 section 3.6).
- **No limited transmit** (RFC 3042): the first two duplicate acknowledgements send nothing.
- **RFC 6675 step (C) rounds up**: in a SACK recovery a segment goes while `pipe` is below cwnd, not only "If
  cwnd - pipe >= 1 SMSS" - up to one segment more in the network than the window: faster under random loss in the
  simulation, slower into a short bottleneck queue ([SACK](#sack)).
- **SACK blocks are not piggybacked on data segments**, only on pure ACKs. It
  keeps `effectiveMss` exact; the next pure ACK reports the same holes.
- **The `Listen` state is never entered by a connection.** Listeners are a
  separate table; a SYN makes a half-open in the listen backlog, and its third
  leg a connection in `synReceived` that the same ACK establishes.
- **URG is not honoured** (PSH is set on every data segment we send), and there
  is no out-of-band data support: none of RFC 9293's urgent mechanism (MUST-30,
  MUST-31, MUST-32, MUST-33, MUST-62).
- **TIME-WAIT is `tcpTimeWait`, 10 s, not 2·MSL** (four minutes, RFC 9293
  section 3.6.1, MUST-13), it ends early for a released connection when a new one
  needs the slot (`tcp_time_wait_recycled`), and a reopened connection whose SYN turns out to be an old
  duplicate does not go back to TIME-WAIT (that section's condition (2)): the
  old state is gone once `mayReopen` lets the SYN in.
- **A peer that holds its window at zero is given up on after `tcpUserTimeout`**
  (two minutes by default), although it acknowledges every probe. RFC 9293
  section 3.8.6.1 wants such a connection left open for as long as the probes
  are acknowledged (MUST-37); here it would hold a connection slot and a full
  send queue for ever, and the pool is a handful of slots. With the trait at 0
  the RFC's rule holds: probes never count against `tcpMaxRetries`.
  RFC 6429 (sections 1 and 4) says that the rule was never meant to forbid a system to
  end such a connection for the resources it ties up.
  What the timeout counts is what this end owes, and that decides who gives blocks of the
  shared arena back by itself. An application that answers a peer which takes no answer
  has data queued: the connection ends `tcpUserTimeout` after its last progress, if the
  retransmission limit does not end it before. **An application that does not read what a
  living peer sent it owes nothing, and no timer ends that**: the peer answers every
  keepalive, and the blocks stay with the unread octets until the application reads or
  lets the connection go. That is for the application to bound; the stack cannot tell
  it from one that is busy.
- **The sender's silly window avoidance departs from the rules RFC 9293 section
  3.8.6.2.1 recommends in one point** ([Conformance](Conformance.md), Judgement
  calls): it asks for half a segment, not for half the peer's buffer. A peer whose
  buffer falls below half a segment for good after it offered more is sent one
  segment in every override timeout, 200 ms (`test_tcp_window_sizing`): its window
  looks like that of a slow reader with a large buffer, which the rule is there
  for. One that never offered more is not held.
- **Keep-alive is one switch for the whole stack, on by default, at 30 s**
  (`tcpKeepaliveIdle`; 0 switches it off). RFC 9293 section 3.8.4 wants it per
  connection (MUST-24), off by default (MUST-25) and no shorter than two hours
  by default (MUST-28). It is what gives the slot of a peer that vanished back,
  and a board has few.
- **Giving up is a matter of the traits, not of a connection.** There is no
  threshold the application can set for one connection (MUST-21: `tcpMaxRetries`
  and `tcpUserTimeout` are the stack's; only the timeout of a connect is the
  caller's), and at R1 (`Tcp::doubtRetries`) the neighbour cache is told but the
  application is not (SHLD-9). R2 is a count: a
  connection is given up at the timeout after its eighth retransmission in a
  row (`tcpMaxRetries`). With the default traits an unanswered SYN is sent again
  up to 183 s and given up after 243 s (the three minutes of MUST-23; a SYN|ACK
  in the backlog likewise), and data nobody acknowledges is given up 511 times
  the first timeout after it left: 102.7 s at a round trip of a millisecond and
  less, the timer 201 ms (the 100 s RFC 9293 section 3.8.3 recommends, SHLD-11),
  and by the user timeout (`tcpUserTimeout`, 120 s) where the round trip is
  longer than 34 ms. The user timeout counts only data owed and has no say in SYN-SENT: an
  open that should end sooner has a deadline of its own (`connect(..., timeout)`;
  `TcpClient`'s `connectTimeout`, 10 s by default). Owed is what is in flight or waits behind a window the peer
  keeps shut. Data that waits for room in the driver's ring is not counted, on purpose: the peer has left nothing
  unanswered, and a link that was away for two minutes would end the connection. So no timer here ends a
  connection whose driver takes no frame while the peer goes on sending (a silent one the keep-alive ends): to
  notice that its transmitter has stopped, and to start it again, is the driver's duty.
- **A hard ICMP error ends an open, not a connection** (SHLD-26): Port or Protocol Unreachable for our SYN (ICMPv6: port,
  prohibited) closes it as `refused` at once; for anything else it is ignored and counted (`icmp_errors_ignored`), as
  RFC 5927 section 5.2 has it - an error anybody can forge does not end a connection whose peer has answered.
- **What the application is told is how a connection ended** (`reason()`), not
  that it is in trouble meanwhile: no report of a soft error (MUST-47), and none
  that retransmissions go unanswered before the connection is given up (SHLD-9). An open
  takes no local address (MUST-43): the source is the one the routing picks,
  and a listener answers from the address it was reached at.
- **A segment from or to port 0 is dropped unanswered**, a reset too (`Tcp::noConnection`,
  `tcp_port_zero_dropped`), and `connect()` to port 0 returns no connection. Port 0 is reserved
  (RFC 6335 section 6); a SYN-ACK or reset in answer would go to port 0, which no host's stack takes.
  Linux answers (tcp_ipv4.c: tcp_v4_rcv looks the ports up as they are, tcp_v4_send_reset swaps them):
  a peer that compares the two sees a reset from Linux and silence here.
- **Into a link ring both directions share, a segment that fills part of a gap is not
  acknowledged at once** (`Tcp::processIncomingData`, `sharesLinkRing`): RFC 5681 section 4.2
  says the receiver "SHOULD send an immediate ACK when it receives a data segment that fills in
  all or part of a gap", and Linux does while its out-of-order queue holds data (tcp_input.c,
  __tcp_ack_snd_check). There the acknowledgement keeps the turn's rules
  (`acknowledge`); a segment that closes the gap, or one the drain moves past, is still
  acknowledged at once. Measured in `test_sim_shared_ring` (its checks, and `--table` over ten
  seeds), acknowledging at once there changes no timeout, makes no longest pause longer (shorter
  at three and six uploads: 202 against 241 ms) and sends a few more pure ACKs into the ring
  (32845 against 32821 at eight uploads): the exception buys nothing measured.
- **No SYN cookies** (RFC 4987 section 3.6): a handshake that does not fit the
  backlog evicts the oldest; a flood that cycles the whole backlog within a
  client's round trip still keeps that client out.

## See also

- [NetStack](NetStack.md) — `serviceFast`, `tcpListen`/`accept`, dispatch
- [LinkAndL3](LinkAndL3.md) — `L3::send`, which every segment goes through
- [Udp](Udp.md) — the datagram transport, including the zero-copy path TCP lacks
- [Ipv4](Ipv4.md), [Ipv6](Ipv6.md)

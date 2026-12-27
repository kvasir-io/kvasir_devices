# Simulation: several nodes on one bad wire

## Purpose

Two (or more) nodes of this stack talk to each other in one process, over a wire that loses,
doubles, delays, reorders and corrupts frames, on a clock that moves only when told to. It is
the one place where the stack's two ends are both ours and both run in full - link driver,
neighbour resolution, TCP, the client and the service above it - and where a bad network is
exact: a seed is a wire, and the same seed is the same run, frame for frame, on every machine.

What it proves, and what it does not:

| it proves | it cannot prove |
|---|---|
| a transfer ends - with the right bytes, or with a failure that is reported | that a frame has the form the RFCs ask for: two ends that share a mistake agree on it. Every frame sent is judged by `WireCheck` here; the Linux kernel and Wireshark judge in the live checks ([HostNode](HostNode.md)) |
| it ends within a bound of (simulated) time | throughput on a real link: time here is counted in steps of a millisecond |
| both ends reach CLOSED by themselves, and nothing stays held afterwards | |
| every frame received has exactly one outcome in the counters | |
| IPv4 and IPv6 behave alike - each cell of the table runs both | |

## What it shows

`test/net/test_sim_tcp.cpp`: a client connects to an echo service on the other node, sends a
stream in which every position has its own value, reads it back and compares each byte,
closes. Three scenarios, each over its wires, both families and a set of seeds:

| scenario | the nodes | the transfer |
|---|---|---|
| `board` | a small board's size: a window of 4 KiB, eight segments that may wait out of order | 150 000 bytes each way |
| `slow reader` | the same | 40 000 bytes, the client reading 100 bytes a millisecond: its window is shut most of the time, and every window update and every probe has the bad wire to cross |
| `roomy` | a window of 64 KiB: forty segments under way, so a loss is followed by duplicate and selective acknowledgements | 1 000 000 bytes |

```
simulation: an echo between two nodes; simulated seconds until the last byte is back (least / median / most)
  board, clean, IPv4: 5 seeds, 0.2 / 0.2 / 0.2 s; 0 timeouts, 0 fast retransmits                               ok
  board, loss 1 %, IPv4: 5 seeds, 0.6 / 0.6 / 1.6 s; 20 timeouts, 0 fast retransmits                           ok
  ...
  slow reader, loss 5 %, IPv4: 4 seeds, 0.6 / 1.4 / 2.8 s; 20 timeouts, 0 fast retransmits, 3 window probes    ok
  roomy, loss 1 %, IPv4: 3 seeds, 0.4 / 0.5 / 1.2 s; 4 timeouts, 45 fast retransmits                           ok
```

The wires: clean, 1 % / 5 % / 20 % loss, 10 % duplicates, 20 % of the frames held back by
3 ms, 8 ms of jitter, a flipped bit in 2 % of the frames, 100 ms of delay each way, 1 Mbit/s
with a queue of eight frames, and all of it at once. On a quiet wire - nothing lost,
damaged, doubled or held back, no queue to overflow - nothing has to be repaired, so every
counter that says something was fails the run, on either node: retransmissions of any kind,
duplicate acknowledgements, segments parked out of order, window probes, challenge ACKs,
resets, refused handshakes, drops (`signsOfRepair` in `test/net/SimTransfer.hpp`).

On the board's size a loss costs a retransmission timeout and never a fast retransmit: with
two or three segments under way there are never three duplicate acknowledgements. With room,
fast retransmit does the work at 1 % loss; at 5 % most repairs are timeouts again (a lost
retransmission is only found by the timer), and reordering alone - nothing lost - draws
hundreds of needless fast retransmits. The medians in the table are the baseline a change to
loss recovery is measured against.

```sh
ctest -R test_sim                          # fixed seeds, the same every time (test_sim_tcp: 324 runs)
just net-sim                               # thirty seeds a cell
just net-sim 500 1000                      # five hundred, from seed 1000 on
build/clang/net/test_sim_tcp --scenario board --profile 'loss 5 %' --family 4 --seed 5 --pcap run.pcap
```

A seed a wider run found failing goes into `onceFailed` in test_sim_tcp.cpp: every run of the
whole table runs it again, with the line of what it once found. The first: seed 1010 of
`scarce, late reader` at 5 % loss, IPv4 - the lost-retransmission detector took SACKs of the
original flight for proof (RFC 8985 6.2) and the connection ran into its retransmission
limit, in 3 of 30 seeds; none of the default seeds of that cell showed it. The second: seed
98 of the same cell, both families - not the stack but the clients: one of the five others
failed (the server gave up on it and reset it, as the cell allows), and the late reader,
which read only once every other client had its bytes back, waited for bytes that would
never come. Its own connection had ended too, but a client looks at its connection only when
nothing received is left unread, so it never saw that either, and the run neither finished
nor failed in 900 s with no connection open on either node. The late reader reads once the
others are done - back, or ended without their bytes - since; a clean-wire test makes the
case on purpose (`aFailedClientDoesNotHoldUpTheLateReader`: the server resets one of two
clients that read, and the late reader has to start while the other one still lingers in
TIME-WAIT - "back", not "ended"); `theLateReaderStartsOnceTheOthersHaveTheirBytes` holds the
same on a plain echo. Since round four's merge moved the draws neither seed fails with its fix switched off, nor
does any seed of 1..300 of that cell; the table is empty, the two tests and test_tcp_loss_probe's
RFC 8985 6.2 mutants hold both fixes.

A fourth scenario, `churn`: three clients, forty connections each, one straight after the
other, 3000 bytes a connection - 120 handshakes and closes on the bad wire with four
connections for all of it, so a new one needs the slot of one that is still lingering.

Then nodes short of memory (`ScarceSizing`): six connections' windows of 16 KiB over an
arena of 32 blocks of 1 KiB, so the window promised is more than the arena holds. `scarce`
(two such nodes, six clients), `scarce, ten clients`, `scarce, late reader` (one of the six
reads only once the other five are done), and a scarce node against a peer with room, as a
board talks to a PC (`RoomyPeerSizing`: windows of 64 KiB, 64 segments parked out of order):
`scarce client, roomy server`, `roomy client, scarce server` and the same with ten clients.
`small writes, burst` (sixteen roomy clients) and `small writes, burst, scarce` open every
connection in the same millisecond against the scarce server and write 64 to 300 octets a
millisecond with Nagle off; more SYNs arrive together than the listen backlog holds, so the
server's `tcp_syns_backlog_full` may count up to the clients beyond it on the quiet wire
(Linux without SYN cookies drops them too: tcp_conn_request), and both cells keep the
audit on (`Setup::audit`).
A scarce node drops what it has no room for, so on the quiet wire the counters of that and
of its repair may move (`signsOfScarcity`: retransmissions, the loss probe and the recovery
its answer starts, segments parked, window probes, a smaller segment size after timeouts);
everything else still fails the run. Each cell also says how many held-back acknowledgements
were given up, `N holds ended in M runs` (`tcp_rx_hold_abandoned` of both nodes;
[Tcp](Tcp.md)) - a number to compare, not a failure.

Every station also checks, after every pass, what this stack promises about data it reported
in a SACK block (RFC 2018 section 8): it stays parked until rcvNxt has passed it
(`Station::checkReported`). What counts as reported is every range a SACK option of a
segment the station sent carried - taken as the frame leaves, so a block given up in the
pass that reported it is seen too - and every block the stack marks as reported; what has to
be parked is all of each range rcvNxt has not passed, in blocks of its connection that cover
it, so a block trimmed shorter is a finding and the same data parked under another start is
none. Before, it compared the stack's own marks of one pass with the blocks at the next by
their start alone: a block reported and never marked went unseen (a mutant that leaves the
newest block of each SACK option unmarked passed it in all 36 cells of the six scarce scenarios,
with `OptionCheck`'s findings set aside; now 34 of them fail).

The fuzz target `fuzz_sim` (`test/net_fuzz`) runs the same transfer with the wire's
decisions taken from its input instead of a seed: which frame is lost, doubled, damaged or
held back is the fuzzer's choice, and coverage of both stacks is its feedback. When the
input has run out the wire is clean; a connection that gives up more than a minute after
that fails the run - which is how the fuzz target sees a stall the table sees as "too slow".
`just net-fuzz 300 fuzz_sim`.

A run of it was 100 ms of this machine, nine a second, and neither stack was what cost:
measured, a run simulates fifteen seconds and more - the linger of the side that closed
first is ten - of which the transfer is a fraction of a second, a pass of both stations for
every millisecond of it. So the fuzz target's clock goes in **strides** (`Setup::idleStride`,
64 ms): a pass in which no frame was taken from a station or handed to one, with none under
way, leaves only timers to wait for, and each such pass in a row doubles the step up to the
stride; the first frame makes it a millisecond again. And its wire's ports are **queues in
memory** (`MemoryIo`, `MemoryFrames.hpp`) instead of socket pairs. Together: 146 runs a
second (the memory wire alone: 12 - the system calls were a fifth of a run, not most of it).
The tests keep the millisecond and the socket pairs, and `test_sim_tcp` ends with both
comparisons: the first scenario's 22 runs are the same runs on the wire in memory (time,
timeouts, repairs, end), and in strides each is as good as before, within its wire's limit.
On a wire without a limit the time says nothing either way: at 20 % loss it lies between
ten seconds and ten minutes from seed to seed, in strides and without.

`test_sim_options` and its three siblings `_board`, `_roomy` and `_recovery` (one table of pairs
each, `test/net/SimOptions.hpp`) run the transfer between two ends that do not offer the
same TCP options. Timestamps and selective acknowledgement are each used only when both
SYNs offer them, and every other simulated test has two ends that offer both:

| pair (the client's offer / the server's) | what it runs |
|---|---|
| everything / nothing, nothing / everything | the richer end's code with both options negotiated off - not the same path as the options compiled out |
| nothing / nothing | both compiled out: recovery by the timer and by duplicate acknowledgements alone |
| timestamps only | no selective acknowledgement: recovery without a scoreboard |
| SACK only | no timestamps: round-trip samples from unretransmitted segments only, four SACK blocks an acknowledgement |
| timestamps / SACK | each end has what the other lacks: nothing in common |
| loss probe | both ends with RFC 8985's loss recovery (`features.lossProbe`): clean, 1 % and 5 % loss, everything at once. Sixty runs at board size: 3 retransmission timeouts at 1 % loss where the plain `board` scenario has 73, 21 at 5 % where it has 356 - and on the clean wire no probe and no recovery, which the run checks |
| loss probe / proportional rate / forward RTO / duplicate SACK / all of it, roomy; all of it | what acts on the window in a recovery ([Tcp](Tcp.md#what-acts-on-the-window-in-a-recovery)), each alone and with the loss probe together, on seven wires: the clean one, where nothing may be repaired, two of loss, reordering, jitter, a bottleneck, everything at once |
| without neighbour unreachability detection | both ends with `Traits::neighborReachability` off - it is on by default, in every other pair ([NeighborCache](NeighborCache.md)), where on the clean wire no neighbour is given up (`neighbor_unreachable` is one of the counters that have to stay at zero there) - on every wire of the board size: a transfer is the same transfer without it |

Each on a clean wire, 5 % loss, reordering and everything at once, both families; the two
single-option pairs also with room, at 1 % loss and with reordering. What a run has to end
like is the same - and every station holds each segment it sends against what the
connection's two SYNs agreed on (`OptionCheck`, [Testing](Testing.md)): with both ends ours
an option used without agreement is understood or ignored by the other end, and every byte
still arrives.

Every station also runs `FlowCheck` ([Testing](Testing.md)): windows and acknowledgements
of each connection, both directions, what it sends as its stack makes it (`StationFlow`,
`test/net/StationFlow.hpp`), and that all of that leaves. And the wire keeps a ledger (`Wire::ledger`,
`test/net/SimWire.hpp`): every frame lost, dropped from a full queue or for its size,
damaged, doubled, held back, not taken by the port it was handed to or sent to a hardware
address an ARP packet named and no other port sends from (taken by nobody: a neighbour learned
from an ARP answer with a bit flipped - ARP has no checksum; to an address nothing named, the
station's own wrong one, it explains nothing), with its time, its port and, for a TCP segment, its
numbers. `RtoAudit` (`test/net/RtoAudit.hpp`) holds every
retransmission timeout of a run against it: since the connection's last timeout and the last
sending of SND.UNA, a segment of the station's carrying SND.UNA, or one of the peer's
acknowledging past it or resetting the connection, went so - or
a frame without TCP (address resolution), or a station counted a drop the wire cannot show
(no free connection, the out-of-order table full, PAWS, a frame still waiting for its
neighbour). A loss an earlier timeout found is the repair's to send, not the next timer's. An
acknowledgement in a segment the station had to refuse as old (behind RCV.WUP, unread) explains it
too, where the segment is one a peer that keeps the rules sends so: a repeat with octets or a FIN
the first copy overtook, an acknowledgement alone at RCV.WUP - 1, behind a zero-window probe
octet the station took, or one numbered at the end of all the peer had sent as it left, which data
the peer sent after it overtook (`test_rto_audit`). So does one in a segment that begins past the farthest
right edge the station offered (Linux's `tcp_sequence`), or at it with an octet or a FIN (none of it
inside the window: RFC 9293's table, `Tcp::acceptability`), where the station counted a segment outside
its window in the step that read it: a peer keeps its SND.WND when our acknowledgement comes in a
retransmission numbered before SND.WL1 (RFC 9293 section 3.10.7.4), so the window it keeps counts
from the later SND.UNA and runs past ours - lwIP does. So does a receiver holding its acknowledgement
back (`tcp_rx_held_back`: the octet before a reported block). So does the peer discarding the
octets for their acknowledgement, more than its largest window behind SND.UNA (RFC 5961 section
5.2; Linux's `tcp_ack`), as on a wire that reorders - where it counted one in the step that read
them (`tcp_bad_ack_dropped`). And for a SYN the connection before it on the same ports, which
the peer still held because its last acknowledgement or the reset was lost, or the SYN overtook
the acknowledgement: the peer answered with that connection's numbers (RFC 9293 section 3.5.1,
figure 9) or its limit held the answer back (`tcp_challenge_acks_skipped`), and the ledger shows
the loss, or the order they arrived in the overtaking. That limit has to count from an answer
that left: one with nothing on the wire behind it is a finding of its own, unless the answer
waited for the hardware address of its next hop. A timeout nothing explains fails
the run ("UNEXPLAINED"). Where an end is scarce the audit is not asked unless the cell says so
(`Setup::audit`): such a receiver drops what the wire delivered all the time. `test_rto_audit`
also asks the audit of the stack's own frames, without a seed: that it refuses those shapes and
times out for them, and that a SACK recovery's repair of the hole at SND.UNA restarts its timer
(`Tcp::retransmitNextHole`) - left running, it ran out a millisecond after the repair, a timeout
the audit calls unexplained.

An acknowledgement alone numbered at a zero-window probe octet the receiver has just taken
is refused as old (`tcp_rx_empty_out_of_window`; RFC 9293 section 3.10.7.4, table 5; Linux's
tcp_sequence): the sender sent the probe at SND.UNA and, in persist, numbers a pure ACK from
SND.NXT, the octet itself (FreeBSD's tcp_output: SND.NXT is not moved in persist). On a
quiet wire that happens when the window opens before the probe arrives. `ProbeCrossings`
(`test/net/RtoAudit.hpp`) counts the peer's acknowledgements alone at the octet of its last
one-octet segment and, of them, the ones that lie before the station's RCV.WUP as its stack
reads them (`refusable`, decided per crossing through `Station::onReceived`; the station's
acknowledgement of the octet may leave after a crossing it read, or wait in the driver's ring):
exactly that many refusals are not signs of repair - a count of all crossings would excuse
other refusals beside them. `test_sim_tcp` goes through the speeds of slow
readers on wires that lose nothing until it has seen refusals, an answer held back by the rate
limit and a crossing that was taken (`acknowledgementsCrossTheProbeOctet`).

`test/net/test_sim_addresses.cpp` is the other simulated test: a router running the DHCP
server, the DHCPv6 server and the router advertiser, and three hosts that ask - four nodes on
the hub. On each wire (clean, 5 % and 20 % loss, everything at once): each host has a lease
out of the pool, the address the prefix and its hardware address give (RFC 4291 appendix A,
worked out in the test), and a DHCPv6 address out of the pool, all different; the servers
hold three leases each, also two renewals later, and every address is still the one it was;
the router then opens a connection to every lease and echoes through it. Its stations run
with unreachability detection (`neighborReachability`, on by default), and
`NeighborCheck` judges how long each one sends to a hardware address an ARP packet named
([Testing](Testing.md)). On every run of everything (and with `--profile poisoned` alone)
`aPoisonedArpReplyIsLetGo` makes such a packet on purpose: the wire (`Wire::tamper`)
changes one bit of the sender hardware address of a peer's first ARP reply to the router,
and the router has to stop sending to the false address within ReachableTime +
DELAY_FIRST_PROBE_TIME + MAX_UNICAST_SOLICIT x RetransTimer (+ a second) of it, its visit
and its datagrams to the peer getting through; the same run with the detection off is the
control, which NeighborCheck - held to the detection's bounds there (`watchNeighbors`'
`demandDetection`) - has to find.

Each of those connects has the stack's own SYN budget (243 s; RFC 9293 section 3.8.3, MUST-23),
not a deadline of its own. With a minute, seed 42 of 'loss 20 %' failed: the wire lost all six
SYNs of one visit (seed 2 on the current draws, pinned). With every frame lost on its own at
20 %, a minute runs out for one connect in 7 800 (the budget: one in a million), so about one
300-seed sweep in three (2 700 connects) has such a seed. What the minute caught is asked
instead: a handshake that took more than a minute has to be explained by the wire - at least
four frames about its address (TCP, ARP, Neighbor Solicitations and Advertisements) spoiled
while it waited (`Wire::onSpoiled`, told of every frame the wire loses, drops or damages, as it
was sent - a capture has only what arrived); honest loss spoils six at least. Exempt are a
visit whose host did not hold the address for a while (a lease lost with its renewals), and one
with a damaged ARP message within an ARP entry's life (60 s) before or during it: ARP has no
checksum, and the wire flips bits a real frame check sequence would catch. A damaged Neighbor
Solicitation or Advertisement exempts nothing: its checksum covers its address options, so it
is dropped - a lost frame, counted. The budget alone let a stack that repeats a lost SYN|ACK
only after a minute pass every seed. The check's pieces are asked on every run
(`theWireExplainsASlowHandshake`).

A visit counts when every byte is back within the wire's limit and its connection then closes
in order within `closeLimit`: the longest the stack takes to end a connection by itself - our
user timeout (a FIN in flight is owed), then FIN-WAIT-2 (the peer's FIN has to arrive within
it), then TIME-WAIT; 190 s with the default traits. A fixed minute was too short: at 20 % loss
(seed 249, when it was found) a FIN on a 10 s timer was lost three times and the close ended
78 s after the bytes were back - the connection's first round trip had been an echo of 3 s through
a segment the host sent again, taken whole because the handshake gave no sample then
([Tcp](Tcp.md), "Timestamps": it does now, unless the SYN or SYN-ACK waited for the
neighbour). No seed pins it since round four's merge moved the draws (none of 1..300 of 'loss
20 %', 'loss 5 %' or 'everything' fails with the old minute, nor once DHCPv4 drew the renewal
times the server did not send). A connection still open at the limit is named `STILL OPEN`.
Three deterministic visits in the full run hold each half: a close of 61 s (the router's
frames lost for 32 s once its bytes are back) is waited for, a peer that keeps its half open
ends the wait at `closeLimit`, and bytes back after 31 s on a limit of 30 s do not count
although the visit closes in order.

**A SYN-ACK's echo of the first SYN stretched both ends' first round trip** (round four's merge,
'loss 20 %' seed 58; on the current draws no seed of 1..600 pins it, `test_tcp_handshake_rtt` holds
it). The router's SYN to a host went three times; the host's backlog answered the third with the
TSval of the first, as Linux's tcp_check_req does, and once the
handshake was sampled the router took 3 s for a path of 2 ms. Its RTO of 9 s then stretched the
host's first sample: the third step lost, the data that carried it went again on that RTO and
echoed the SYN-ACK, 9 s. The host's FIN, lost, came again after 31 s and then 52 s, past the
router's FIN-WAIT-2. An echo of a SYN copy before the last one sent gives no sample now
(`Tcp::echoBeforeTheLastSyn`, [Tcp](Tcp.md) "Timestamps").

Its last part, `--profile squatter`, is a link where somebody holds what the server is about
to give: a station with the first three addresses of the DHCPv6 pool set by hand, the router,
and one host. On a clean wire (a lost probe or a lost answer is a duplicate that is not found -
RFC 4862 section 5.4.4) the host declines three addresses and has the fourth; at no pass is a
held address the host's, as a source or as a destination; the server holds four addresses
(three out of the pool, one leased); and the router's connections arrive where they belong -
one at the host, three at the holder. The client's probe, the holder's answer, the Decline,
the server's pool and the next address, all in one run
([Dhcpv6Client](Dhcpv6Client.md)).

A cell that fails prints the last line for its first failing seed: one run again, written
out as a capture (every frame as it arrived, with the simulation's time) for Wireshark or
`tools/net_pcap_judge.py`.

### A peer that is not this stack: lwIP

Every other simulated test has this stack at both ends, and two ends that share a habit never
show it to each other. `test/net/test_sim_lwip.cpp` puts lwIP 2.2.1 on the same seeded wire
and clock (`LwipStation.hpp`: no operating system, the raw API, lwIP's clock, random numbers
and initial sequence numbers from the run's seed; lwIP fetched at its release tag and built as
a library of its own, `test/net/lwip/`). lwIP keeps its state in globals, so each run is a
process of its own. Its habits, read from its source: an acknowledgement held up to 250 ms
(its fast timer) - also for a segment that fills a gap, which RFC 5681 section 4.2 asks to be
acknowledged at once; out-of-order data thrown away past a limit even after SACK blocks
reported it (reneging); keepalives one octet below SND.NXT.

| cell | what runs |
|---|---|
| `lwIP reads, closes` | our server sends 9000 to 13000 octets and closes, lwIP only reads: each close meets the held acknowledgement (B009) |
| `lwIP reads`, `lwIP echoes`, `lwIP serves` | a stream from our server, through our echo, through lwIP's echo - every wire |
| `lwIP reneges` | lwIP keeps three pbufs out of order; 5 % loss and everything at once |
| `lwIP keeps alive` | lwIP's keepalive on a connection idle half a minute, then an echo on it (B032) |

A run is judged as `test_sim_tcp` judges one, and every frame lwIP sends is held against
WireCheck as lwIP's finding. A timeout of ours that ran out while lwIP held an
acknowledgement of the connection (`TF_ACK_DELAY`) is explained by that hold and counted apart
(`RtoAudit`'s `HoldsAck`): our timer adds 200 ms (`tcpRtoMin`) to the round trip, as Linux's
(`TCP_RTO_MIN`, `HZ/5`, `include/net/tcp.h`). So is one lwIP dropped or held (below). A run that missed what
lwIP was to do (its bytes in time, its echo, its close) is lost to lwIP - our end judged by its
own frames, timers and close, and a cell may lose a quarter of its runs so - when lwIP had
believed a damaged ARP answer of ours (the wire's damage passes the frame check sequence, and
lwIP keeps an entry five minutes without asking again), had sent keepalives beside its own
data in flight, or had its persist timer stuck past SND.UNA (both below); a run that missed nothing is judged whole,
whatever lwIP did on the way. `--seed N --pcap F`
runs one again. The runs that found lwIP's faults are kept (`found`, run with every cell
when none is named, or alone with `--found`): each must still show its fault, and pass. So are the
runs a wider run once found failing (`onceFailed`, with them): lwIP's acknowledgements refused past
our right edge (above), and one kept late: our
backoff after lost acknowledgements of lwIP's brings the last byte of `lwIP reads, everything`
(IPv4, seed 78) at 102.3 s. Hardly a run in 10 000 passes the cell's 120 s, so this one is held
to a limit of its own, 90 s. A late entry carries its own bound too (115 s there: the run is the
same every time) and passes only late and nothing else - every timeout of ours explained, every
byte back by the bound, both ends closed. Later than its bound it fails, and so it does in time:
then it no longer shows what it was kept for.

## Key types / API

All of it is test code (`test/net`), std and POSIX only.

| | |
|---|---|
| `Impairment<Clock>` (`Impairment.hpp`) | one direction of a bad wire. `offer(frame, now, dice)` puts a frame on it, `deliver(now, sink)` hands over what has arrived; `tally()` counts what happened |
| `ImpairmentSpec` | `loss`, `corrupt`, `duplicate`, `reorder` (each a `Chance`), `delay`, `jitter`, `inOrder` (a cable: a frame late by its jitter holds up those behind it, none overtakes), `reorderHold`, `byteTime` (the wire's speed, as the time a byte takes: `megabits(10)`), `queueFrames`, `largestFrame` |
| `Dice` | where every decision comes from: a seed (SplitMix64, integer arithmetic only), or the bytes of an input - zeros once they are used up, and zero is "nothing happens" |
| `Wire<Clock, Io>` (`SimWire.hpp`) | a hub. `addPort()` gives a station its end of a socket pair that keeps frame boundaries; `impair(port, spec)` sets what that port's frames go through; `pass(now)` moves frames; `capture(path)` writes them out |
| `SocketIo`, `MemoryIo` (`SimWire.hpp`, `MemoryFrames.hpp`) | what a port is made of: a socket pair of the kernel's (the default), or a pair of frame queues in the process with the same contract - a whole frame a call, `EAGAIN` for "nothing there" and "no room", 0 for "the other end is gone", `EPIPE`. `test_memory_frames` runs one script on both and asks for the same result of every call |
| `Medium` (`Impairment.hpp`) | a half-duplex segment two sides share (10BASE-T1S with PLCA): one frame at a time, each the octet time of its length and overhead; the earliest ready goes first, and of those waiting the sides take turns, one frame each, as PLCA gives every node its opportunity in a cycle. A device's `DeviceSpec::medium` puts its line on it, a port's `ImpairmentSpec::medium` the peer's frames; a device's transmit memory then holds what the medium has not yet carried |
| `Device<Clock>`, `DeviceSpec`, `DeviceIo<Clock, Inner>` (`DeviceTime.hpp`) | a device's own time: one bus in front of its link chip. Reading a frame out of the chip's ring, writing one, a pass of the main loop and the stack's work for a TCP segment with octets each take bus time (`DeviceSpec`; of a segment received, `perSegmentDelivered` is spent in the driver's receive chain, `perSegmentReceived` in the pass outside it, as `perSegmentSent` is); a pass begins only when the bus is free (`begin`, `passed`) and reads at most `readBatch` frames, what is written leaves when its bus time is over and the chip's line is free (`flush`) - the chip's transmit memory holds `txFrames` frames, a write while it is full waits on the bus for room and a status read (`perTxPoll`; `txWaits`) -, and what does not fit the ring is dropped (`ringDrops`). `DeviceIo` is the link's Io in front of the descriptor's own; `allowLag` lets a device on the wall clock (`host_node`) go on from where its bus was free when its loop wakes late |
| `ChipSizing<ring, record, shared>`, `w5500`, `ch390` (`SimChips.hpp`) | the wired link chips: the stack sized as the boards that carry them size it, and each chip's bus - rate, ring, fixed costs: those outside the chip chain (`perPass`, `perSegmentReceived`, `perSegmentSent`) measured on the boards with the processor's cycle counter, the chain's fitted to the boards' chain cuts and Mbit/s. `T1sSizing<linkRxBytes>` and `tc6` are the 10BASE-T1S MAC-PHY over its TC6 bus: a receive buffer of two full frames in 64-octet buffers (`ringUnit`), transmit memory of two frames, and a line that is a `segment` - half duplex, shared with the peer. `test_sim_ring_chips --device` and `test_sim_ring_segment --device` run the boards' loads on them; `host_node_w5500`, `host_node_ch390` put them in front of the kernel ([HostNode](HostNode.md)) |
| `Station<Config, Io, Clock, LinkIo>` | a `Node` on `FdLink` - the real Linux link driver, reading and writing through `Io` - with the manual clock. `wireFinding()`, `accounted()`, `held()` are the three checks every run ends with |
| `run(wire, limit, pass, done, turns, stride)` | the loop: the stations' passes, the wire's, one millisecond - or, with a `stride`, steps that double up to it while no frame moves, and never past the limit |
| `runTransfer(setup, wire, family6, seed)` (`SimTransfer.hpp`) | the transfer itself - two stations, the echo service, the clients - as one function returning an `Outcome`; `Setup` says the nodes' size, the bytes, the reader's pace, how many clients and connections, the wire, the limit |
| `runTransferBetween<ClientSizing, ServerSizing>` | the same between two ends of different traits; `Offering<Size, timestamps, sack>` is a size with a choice of the options it offers |
| `profiles`, `profileNamed` (`SimProfiles.hpp`) | the kinds of wire, by name |
| `PcapFile` (`PcapFile.hpp`) | the capture writer, shared with `host_node` |
| `LwipStation<Io>`, `LwipClient`, `LwipEcho`, `LwipJob` (`LwipStation.hpp`) | lwIP as a station of the wire: `pass()` hands it what arrived and runs its timers; `counts()` what it dropped, resent, reneged, its keepalives; `heldAck()` whether it holds an acknowledgement back; the client and echo are lwIP's raw API, checking every byte |

The loop around the chip (`DeviceSpec`'s last part), as the boards' drivers run it: a frame is
sent only once the one before it is out (`sendWait`: `spin` waits on the bus, as the W5500's
SEND_OK; `nextPass` holds the frame, and the pass, for the next one, as the CH390's TXREQ;
`sendOkWaits`); a pass starts no read or write more once its chip work reached `passBudget`
(`leftToNext`); the frames staged before a pass go out before it reads (`sendFirst`,
`DeviceIo::sendFirst`; `sentFirst`); and the ring's room comes back once a batch
(`freeAtBatchEnd`). With `chainCut` the work comes in chains, as the drivers' command queue
runs it: a receive batch, or a transmit chain of at most `txChain` frames; the pass's budget is
asked only before a chain starts, one call of the queue works on a chain for `chainCut` at most
(`processCommandQ`'s 1 ms), and a chain cut - or held behind TXREQ - ends the pass's chip work
and goes on first in the next pass (`chainsCut`). The queue cuts between steps, not between
frames: the work of the frame that crosses the 1 ms past it is the next call's first - less the
octets under way the master moves while the application has its turn (the pass's work outside
the chain: `perPass` and its segments') -, so that call has only the rest of its own 1 ms for
the chain; a call that crossed it ends the pass's chip work even in a chain's last frame.
`driverChainCuts` counts as the drivers' `chain_cuts` do, the number a board's is compared
with: the calls that ended on the 1 ms with the chain not over - those cuts, a chain whose last
frame ends past the 1 ms, and a call the carried work fills
(`test_sim_ring_chips --device`, column `chain_cuts`; `host_node_w5500` / `host_node_ch390`,
`metrics` line `drv.chain_cuts`). `batchOfItsStart`: a receive batch reads only the frames the
ring held when it began (the W5500's Sn_RX_RSR, read once a batch). Between chains, what is staged goes before
every new receive batch (the drivers' transmit-first ladder), not only at the pass's start.

**The time goes on while the bus is busy** (`Device::meanwhile`; the `run` of `SimSharedRing.hpp` sets it
for every device). A pass is a call of the stack's poll, and on the simulation's clock a call takes no time: read at one
instant, a pass finds the frames that were there when it began and none that come while its chain is on the bus.
The drivers do find them - the CH390's looks for the next record after every frame, the W5500's counts its ring at
every new batch -, and a sender that keeps up with the bus so makes its own frames part of the chain. With a
`meanwhile` the device lets the peer, the wire and the clock run until the bus is done with a frame before it looks
at the ring again; the application's turn (the pass's work outside the chain) comes behind the chain. What it is
worth, a CH390 with one upload: 262 chains cut in 10 s without it, 4500 with it, the board 5000 to 6600; a W5500
with eight: 3493, 6910 and 7155.
Only on a wire that keeps the order (`inOrder`): two acknowledgements 5 us apart that change places in their
jitter leave the peer with the older one's shut window, and it waits for its persist timer.

**The peer of a device sends as a Linux host** (`LinuxSender` in `SimSharedRing.hpp`), the boards' peer. Its
bursts need no rule of their own: they are the steps of the right edge the device offers (three segments, three, two,
none on a CH390), sent within 50 us of the acknowledgement; segmentation offload defers nothing at these windows, and
the network card's interrupt moderation (250 us) changes no cell. What differs from this stack's sender is a window
that ends inside a segment: Linux sends nothing while its next segment does not fit whole, then the window's rest
behind the whole ones (net/ipv4/tcp_output.c, with `TCP_NODELAY`), where this stack sends the rest alone too and is
back in step after it. The bench client's first write of 4096 octets puts a Linux host out of
step: offered three segments on a T1S segment, every third frame is a cut one, and the upload moves less than with
two (the boards -6 %, here -10 %; this stack as the peer: +6 %). The boards' runs are in one of two states, and it is
worth a look before two of them are compared: out of step a received segment carries fewer octets on average (Mbit/s
against `net.tcp_segments_received`), for all of a 10 s run. On a CH390 that was one run in six with one upload (0.89
of a whole segment, here 0.90) and two in nine with four (0.93, here 0.94, and 2 to 3 % less moved). A simulated
connection that got out of step stays so.

For echoes the table also tells how the device answers: `echo acks 0/1/2+` sorts its answers by how far each one's
acknowledgement went past the one before (a pass that took both segments of a 2-frame window answers in pairs: 2+,
then 0), `client pure ACKs` counts the client's segments to the echo without octets - on a board the frames received
beyond the segments with octets (`net.frames_received` against `net.tcp_segments_received`). The `quick` row puts the
2-frame T1S device against a client that acknowledges as a Linux echo client with TCP_QUICKACK after every
read does: an acknowledgement still owed goes out on its own at once. The model's device answers segment by
segment there, so the client sends almost none; only a device that takes both segments in one pass (the
model's at a pass of ~2 ms) answers in pairs, and the client then sends an acknowledgement of its own for each
segment or pair. A device that takes 500 us for a segment it received did either, from one seed to the next, while
its acknowledgement of two segments with timestamps waited for the answers ([Tcp](Tcp.md), delayed acknowledgement):
3.00 to 4.31 Mbit/s over ten seeds. With the acknowledgement sent at the second segment it answers segment by
segment in each of them, 4.46 Mbit/s - the device's rule, not the client's: with the client's alone changed, the ten
runs are what they were.

The table's loads with a download, and the wired chips' echo/1, run against a client that
acknowledges every segment (`AckEachPeerSizing`): the boards' are read by clients that set
TCP_QUICKACK after every read, and in a download their devices count as many frames received as
sent. This stack's own client delays its acknowledgements, and each one is a frame the device
reads: against it a simulated W5500's download/1 is 14 % faster than the board's, against the
other 4 %.

## How it works

**The wire is the real driver's descriptor.** A station is `Node<FdLink<FuzzClock, Config>>`,
attached to one end of an `AF_UNIX` `SOCK_SEQPACKET` pair: one frame a read, one a write,
"try again" when the queue is full - what a TAP device does. Nothing of the stack is replaced
by a model; the staging ring, the receive batch and the slow-service cadence are the ones a
board runs. One thread does everything in an order the program fixes, so the socket pair
adds no nondeterminism.

The driver reads and writes through its traits' `Io` (`Kvasir::Linux::PosixIo`: the kernel's
`read` and `write`), so the same driver runs on `MemoryIo`'s queues without a system call;
what "the same contract" means is checked against the kernel, call by call
(`test_memory_frames`).

**Every decision is drawn, and always the same number of them.** `Impairment::offer` draws
six values a frame whatever becomes of it. Changing one chance therefore leaves every other
decision of the same seed where it was: two runs that differ in one setting differ in that
setting only.

**The wire is the bottleneck where a test says so.** A station is polled four times a step
while a transfer runs (the driver takes sixteen frames a pass), and a frame a station's port
does not take fails the run: the limits are `byteTime` and `queueFrames`, nothing implicit.

**Corruption is after the frame check sequence.** A flipped bit reaches the stack - bad
memory, a bridge, an offloading interface - and the checksums have to catch it. ARP has
none; a flipped bit in an ARP payload is a wrong neighbour entry until it is refreshed or,
with unreachability detection, until its probes go unanswered - which is what it is on a real
network. One frame in a hundred is far more than a real link corrupts; it is a stress wire.

## Design decisions

- **Two of our own stacks, on purpose.** An independent peer is the kernel ([HostNode](HostNode.md));
  it needs the real clock and cannot run in CI. What two of our own give is exactness and
  speed: two hundred transfers with their lingering closes in sixteen seconds, any of them
  again from its seed.
- **Simulated time in steps of a millisecond**, the resolution of the test clock every other
  host test uses. Nothing below a millisecond is modelled; a round trip is two steps.
- **`limit` is several times the slowest of thirty seeds.** A bound that only catches a
  transfer ten times slower is deliberate: what is asserted is "ends in time", and the
  median in the table is what a comparison reads.
- **20 % loss may give up.** A connection that reaches the retransmission limit has to say
  so; that cell asserts everything but completion.

## Found by it

**A zero-window probe the peer accepted was dropped.** The probe leaves `sndNxt` where it
was, so the acknowledgement of its octet was "for something not yet sent" - challenged and
dropped, with the window it carried. A connection whose window update was lost after a full
receive buffer probed, was acknowledged and dropped the acknowledgement until the user
timeout reset it two minutes later. Seed 5 at 5 % loss; the unit test is
`testAZeroWindowProbeThePeerTakesIsDataItAcknowledged`. Before the fix one transfer in ten
gave up at 5 % loss and nineteen in twenty at 20 %; after it, none and one in sixty.

**After an active open the window offered could be 65535, whatever the buffer.** The SYN
leaves before the peer's sequence numbers are known, and the right edge it promised
(`rcvAdv`) was recorded as if the peer's ISS were zero. For every peer whose ISS lay before
that point - half of all - the floor that keeps the edge from moving left stood up to 2^31
octets ahead, and the window offered was the field's maximum (times the scale) until RCV.NXT
had passed zero. A peer that used it had its tail dropped without a counter and
retransmitted at its timeout. It showed as timeouts on a clean wire with a slow reader, and
as the two families giving different numbers (their ISSs differ); the unit test is
`testTheWindowAfterAnActiveOpenIsTheBuffersWhateverThePeersSequenceNumbers`.

**A connection answered from another address than the one it was reached at.** The router
of `test_sim_addresses` has a link-local address only; it could open no connection to the
addresses it had itself handed out - the hosts answered its SYN from their link-local
addresses, and it reset that. A connection now keeps its local address ([Tcp](Tcp.md)).

**The address a DHCPv6 server assigned did not answer Neighbor Solicitations**, so a
neighbour that did not already have the host's hardware address could not reach it there
([Icmp](Icmp.md)). Both showed in the first run that let our own address servers and
clients talk to each other.

**The address a DHCPv6 server assigned was used without asking whether somebody had it.**
Not found by the simulation - three hosts and one server cannot collide - but by reading RFC
8415 section 18.2.10.1 against the client; the squatter part is the scenario that was
missing ([Dhcpv6Client](Dhcpv6Client.md)).

**A corrupted ARP answer held the router on a wrong address for a minute.** In
`test_sim_addresses` ('everything', seed 209) the answer to the router's question for a host
arrived with one bit of its sender hardware address flipped (its Ethernet source right). The
router believed it, as Linux would, and its stations then ran without unreachability
detection: the entry lived its whole 60 s, every renewal's ACK and every SYN to that host went
to an address nobody has, and the host's lease ran out behind it. Now the test runs the
detection, as products do, and `NeighborCheck` bounds the time ([NeighborCache](NeighborCache.md),
"A corrupted answer"). Since the DHCP renewal and the visits' SYN budget changed the draws, no
seed of 'everything' up to 1200 fails with the detection switched off (nor once DHCPv4 drew the
renewal times the server did not send); the bound is
shown by two stack faults instead (a frame sent confirming its neighbour: seed 142; six probes
instead of three: seed 31). Asking why nothing ended it sooner found a probe that could starve: it
waited for a free record of a question, and frames to as many unresolved addresses as there
are records took them all, every second, while the entry in use never aged
(`testAProbeDoesNotWaitForARecord`).

**WireCheck refused lwIP's router solicitation.** lwIP solicits a router from `::` while its
link-local address is still tentative, as RFC 4861 section 4.1 allows ("the unspecified
address if no address is assigned to the sending interface"); WireCheck allowed `::` only on
duplicate address probes and MLD. It allows the router solicitation now, and holds both
solicitations from `::` to the rule that they carry no source link-layer address option.

**A held acknowledgement beats our timer.** lwIP acknowledges a segment that fills a gap with
its delayed acknowledgement (`tcp_in.c`, `tcp_receive`: `tcp_ack`, unless SACK blocks are left
to send), up to 250 ms later - RFC 5681 section 4.2 asks for one at once. Our timer adds
200 ms to the round trip: on a wire that reorders 20 % by 3 ms every repair of a gap costs a timeout (28 in
four runs of `lwIP reads`, all of them such a hold), and on a clean wire a lone segment after
idle does too (`lwIP keeps alive`). F-RTO calls them spurious; the cells count them and
excuse only those.

**lwIP drops a delayed acknowledgement.** Its fast timer sends a held acknowledgement with
`tcp_output` and clears `TF_ACK_DELAY | TF_ACK_NOW` afterwards, sent or not (`tcp.c`,
`tcp_fasttmr`); `tcp_output` sends an empty ACK only when there is no data or no window for
it, and stops at Nagle's test for a small last segment behind unacknowledged data
(`tcp_out.c`, `tcp_output`) - so with such a segment waiting the acknowledgement is never
sent, and our data waits for its timer (seed 130 of `lwIP echoes`, 1 % loss: lwIP's segment
lost, its last 88 octets held back, our echo's next segment unacknowledged). lwIP 2.2.1 and
its master branch alike. An acknowledgement owed at once (`TF_ACK_NOW`: a segment out of
order) is held by the same test, the flag left set. `LwipStation` counts both
(`acksSwallowed`) and a timeout of ours behind one is explained by it - until it has arrived:
one left with lwIP's own retransmission a few milliseconds before our timer ran out, and
`HoldsAck` counts the trip after lwIP sent it at last as held, as it does after `tcp_fasttmr`
sent one. Every run follows each of them on the wire and asks for that; seed 130 has one.

**lwIP probes a connection that is not idle.** Its slow timer sends keepalives once the
connection has received nothing for `keep_idle`, whatever it has in flight, and aborts after
`keep_cnt` probes without an answer (`tcp.c`, `tcp_slowtmr`); RFC 1122 section 4.2.3.6 probes
an otherwise idle connection and takes no probe's silence for a dead one, and Linux does not
probe while it has data out (`tcp_timer.c`, `tcp_keepalive_timer`). With lwIP's last segment
lost, its probe at SND.NXT - 1 lies past our RCV.NXT: a segment without data in the window,
which we do not answer - an ACK for it is a MAY (RFC 9293 section 3.10.7.4, MAY-13), and Linux
sends none (`tcp_input.c`, `tcp_data_queue`) - so lwIP gave up
before its backed-off retransmission came through (seed 429 of `lwIP keeps alive`, 5 % loss).

**lwIP's persist timer stalls behind its own queue.** A segment at SND.UNA bigger than the
window we offer does not leave lwIP: `tcp_output` sends no segment past the window and cuts
none to it, where Linux cuts a retransmission to the window (`tcp_output.c`,
`__tcp_retransmit_skb`). A fast retransmission puts it back on the unsent queue (`tcp_rexmit`);
the retransmission timer then puts the segments still unacknowledged, numbered after it, in
front of it (`tcp_rexmit_rto_prepare` concatenates the unsent queue after the unacknowledged
one), and with nothing in flight starts the persist timer. That cuts the head - past SND.UNA
- to the window and calls `tcp_output`, which sends nothing: the timer stays in its slot,
counts no probe and holds the retransmission timer, so lwIP neither sends nor gives up until
the window opens past that head (`tcp_slowtmr`). Ours does not: lwIP numbers its
acknowledgements SND.NXT, past the right edge it overran when our acknowledgement came in a
retransmission numbered before SND.WL1 (above), and we refuse them as Linux does
(`tcp_sequence`) - Linux numbers such an acknowledgement at the window's end
(`tcp_acceptable_seq`) - so our echo never learns its data arrived. Seed 539 of `lwIP echoes`,
5 % loss, both families: 704 octets offered (IPv6: 864), lwIP's segment at SND.UNA lost,
no data sent for 100 s. lwIP 2.2.1 and its master branch alike. `LwipStation` sees it
(`persistPastUna`: the persist timer running with the head of the queue past SND.UNA) and a
run that missed what lwIP was to do with it seen is lost to lwIP.

**lwIP keeps TS.Recent over a repeated SYN-ACK.** When lwIP's acknowledgement of our SYN-ACK
is lost, our SYN-ACK goes again; lwIP, already in ESTABLISHED, answers it with an
acknowledgement and returns before it reads the segment's options (`tcp_in.c`, `tcp_process`:
the SYN test "Cope with new connection attempt after remote end crashed" comes before
`tcp_parseopt`, the only writer of `ts_recent`), so its TSecr echoes the first SYN-ACK's TSval.
RFC 7323 section 4.3 rule (2) as written makes the repeat's TSval TS.Recent (SEG.TSval >=
TS.Recent and SEG.SEQ <= Last.ACK.sent), and Appendix H (f)(1) names the retransmission after
a lost <ACK> as the case the rule was corrected for; Appendix D, the event processing, saves
SEG.TSval in TS.Recent before the acceptability test and echoes it in the acknowledgement of the
unacceptable segment (only section 5.3 lists the window check, R2, before the timestamp's
record, R3). Linux v6.12 does as lwIP: `tcp_validate_incoming` answers a SYN on a synchronized connection with a
challenge ACK and drops it (step 4, RFC 5961 section 4.2) before `tcp_ack` calls
`tcp_replace_ts_recent` (`net/ipv4/tcp_input.c`). Our first RTT sample then comes from that
TSecr (RFC 7323 section 4.1 allows it; Linux's `tcp_ack_update_rtt` takes the same) and spans
every repeat of the SYN-ACK (seed 18 of `lwIP reads`, 5 % loss). `LwipStation` sees it
(`tsRecentKept`: a SYN taken on a synchronized connection that rule (2) makes TS.Recent, and
TS.Recent not its TSval after it); the cells count it, and seed 18 is kept with the runs that found lwIP's faults.

**With selective acknowledgement, more is sent again than without.** Not a failure - a
number, from the first run with ends that offer one option each (300 000 bytes each way,
1 % loss, forty seeds, both families): with timestamps and no SACK 19 timeouts and 298 fast
retransmits, with SACK and no timestamps 38 and 427. Nothing is reordered on that wire, so
every hole is a loss, and about 330 data segments were lost. The yardstick for a change to
loss recovery.

## Known limitations

- No path with a smaller MTU that says so: there is no router between the stations, so no
  ICMP "fragmentation needed" or "packet too big". `largestFrame` is a path that tells
  nobody.
- No link loss in the middle of a run yet (the wire has no plug to pull).
- mDNS with two nodes of one name is not simulated yet (live against avahi: [HostNode](HostNode.md), `mdns_cell.py`).
- Without a device (`DeviceTime.hpp`) a station is infinitely fast: a change that costs the
  device time - a frame more, an acknowledgement held for a pass - shows nothing on the
  plain wire. With one, the client is still this stack, and the loop around the chip is a
  model of the drivers' (TX staged first, the budget, the transmit waits), not the drivers:
  without `Device::meanwhile` an RX batch's answers go out after all of the pass's batches, and the
  drivers' 1 ms cut is modelled per frame, not per queue step: a chain whose last frame ends past it is counted as
  the drivers count it (`driverChainCuts`) but ends in its pass, where the drivers leave its
  last steps - the W5500's `Sn_RX_RD` and `RECV`, the room of the ring - to the next. Against
  Linux: `host_node_w5500` / `host_node_ch390`.

## See also

[Testing](Testing.md), [HostNode](HostNode.md), [Fuzzing](Fuzzing.md), [Tcp](Tcp.md).

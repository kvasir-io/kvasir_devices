# Host fuzzing

A coverage-guided fuzzing suite for the parsers in the network stack, built
with clang's libFuzzer and run natively on the development machine. It lives in
`test/net_fuzz/` and needs no hardware, no root and no network.

## Purpose

Everything above the driver is header-only and hardware-independent: the stack
is a template parameterised on a clock and a traits type, it allocates nothing,
and it touches no registers. That means it compiles and runs as an ordinary
host program, and once it does, fuzzing is a strictly better way to attack the
parsers than injecting packets at a device.

- **Every branch is reachable.** A malformed frame that a Linux kernel refuses
  to build, or that a WiFi driver drops before it reaches the air, is just
  another byte string here. There is no layer between the fuzzer and
  `NetStack::onFrame`.
- **The sanitizers are the oracle.** Targets are built with
  `-fsanitize=fuzzer,address,undefined` and `-fno-sanitize-recover=all`. A read
  one byte past a buffer is a hard failure on the host even though the same
  read on the device would quietly return whatever sat in the next pool slot
  and the test would "pass". The standard library's own bounds checks are on as well
  (`_GLIBCXX_ASSERTIONS`, libc++'s hardening): a span cut past its end that stays inside
  the buffer behind it is not an out-of-bounds access to AddressSanitizer.
- **A crash is a reproducer.** libFuzzer writes the offending input to
  `crashes/`. Re-running that file gives the same sanitizer report
  deterministically, which is what makes the bug fixable rather than merely
  observed.
- **A run costs microseconds.** One execution is a function call, not a WiFi
  round trip, so the suite reaches tens of millions of inputs in the time an
  on-device test performs a few thousand exchanges.

The trade is coverage of a different kind: fuzzing proves things about parsing,
not about hardware. See [Limitations](#limitations).

## What the suite learned the hard way

Two of its own defects were found in August 2026, both of the same shape — a
check that was never made, so a green result meant nothing:

* **No `-timeout` was passed.** libFuzzer's default is 1200 seconds per input,
  and the suite runs 60 seconds per target, so an input that hangs FOR EVER
  simply looked like a slow run and the target ended normally. The IPv6
  extension-header walk contained exactly such a hang, reachable from one
  62-byte packet, and this suite could generate that packet but never reported
  it. The replay and `just net-fuzz` pass `-timeout=10` and `-rss_limit_mb=2048`;
  re-introducing the bug makes `fuzz_ipv6` fail in seconds with a reproducer.
* **The build's exit code was discarded** (`cmake --build build >/dev/null`).
  `fuzz_dns` had stopped compiling when `DnsReader`'s accessors were renamed;
  the error went to `/dev/null` and every later run fuzzed the stale binary
  left in `build/`, reporting no crashes for code that no longer existed. The
  build is now checked and a failure aborts the run.

## Quick start

Requires `clang++` — libFuzzer is a clang feature and the build refuses any
other compiler: kvasir_devices' test tree adds `test/net_fuzz` in a clang tree only. The
SDK comes from the test tree too (`test/cmake/KvasirDevicesTest.cmake`).

```sh
ctest --test-dir build/clang -R net_fuzz_          # replay the committed seeds - deterministic, ~10 s
ctest --test-dir build/clang -R net_fuzz_icmp

just net-fuzz                 # 60 s per target of actual fuzzing
just net-fuzz 3600            # an hour per target
just net-fuzz 60 fuzz_frame   # one target only
```

`just net-fuzz` is `tools/net_fuzz.sh` (`--seconds`, `--target`, `--without`, `--build`, `--summary
FILE`). It ends with a line a target - how often the target ran its input, how often a
second, the size of its working corpus, and whether it found something:

```
target                     executions   a second   corpus  result
fuzz_frame                      96761      16126       40  nothing found
fuzz_sim                          810        135      239  nothing found
fuzz_w5500_rx                     567         94        0  nothing found
```

The second column is the one to read first: a target that runs a hundred times a second
(the two chip models, the simulation) has searched little in a minute, and a target that
ran nothing fails the run - it would otherwise pass for ever. Every night the workflow
`.github/workflows/fuzz.yml` gives each target five minutes on the corpus of the nights
before (a cache; started by hand it takes the seconds a target as its input). A target that
finds something fails that run, and what it found is the run's artifact.

### The two modes are for different jobs

**Fuzzing is a search.** It takes as long as you give it, finds different things
each run, and cannot be a build gate: a green 60-second run means nothing was
found in 60 seconds, not that nothing is there.

**The replay is a test.** It runs every committed seed and every known crash
reproducer exactly once with `-runs=0` and exits — same inputs, same result,
about ten seconds for all the targets. That is what CI blocks a merge on, and
it is the mode that turns a bug found once into a bug that stays fixed.

### The one target that is not the network

`fuzz_tc6` fuzzes the **bus**, not the wire: a stream of 68-byte TC6 MISO chunks
(64 payload bytes then the footer word), so parity, frame boundaries, credit
counts and the SYNC bit are all under the fuzzer's control. It exists because a
bus is usually trusted, so its parsers get written as if the bytes were well
formed — which is exactly how the CYW43 SDPCM header length came to be used
unvalidated. The TC6 driver is a good candidate for a machine to read
instead: a healthy chip only ever hands it chunks of one shape.

It reuses the unit suite's `Tc6Harness.hpp`, builds a whole driver per input
(state across inputs would make a crash depend on everything before it), and
runs at ~1100 exec/s. First 900-second run: 473 edges, no crashes.

`fuzz_ch390` is the second one, and takes the idea one step further: after the
CH390 driver has come up against the unit suite's chip model (`Ch390Harness.hpp`),
**every byte it reads** — status, the byte at the read address, record headers
and bodies, the transmit request bit — comes from the fuzzer's input, while the
model's memory addresses still move as a real chip's would. Besides ASan/UBSan
it has a liveness oracle: when the input is used up and the chip answers sanely
again, the driver must be ready within its own bounds and the next frame from
the wire must reach the stack. A recovery path that leaves reception switched
off, or a state that waits for something that never comes, traps there. The
same holds for transmission: after the housekeeping turns a staged frame must go
out whole - also when, by bit 2 of the input's last byte, a memory write of the
sane phase was taken short and left the chip's transmit write address behind
where it sends from ([Ch390Raw](Ch390Raw.md#transmit)).

`fuzz_w5500_rx` and `fuzz_cyw43_control` are two more of the same kind. The first answers the
W5500 driver's receive reads from the input - the ring's record lengths and frames, `Sn_RX_RSR`,
`Sn_RX_RD` and the write pointer - while the chip model (`W5500Harness.hpp`, its `script`) keeps the
addresses moving, then demands that a UDP datagram reaches a bound socket within three tries
once the chip is sane again; a flush that does not advance the read pointer traps within one
input. The second needs no chip model: the CYW43's low-level layer reads its frames from a bus
that answers with the input, and every payload it hands up must lie inside the bytes its last
WLAN read received. It found a frame size the SDPCM header claimed past that read.

`fuzz_w5500_rx` and `fuzz_ch390` also arm faults for their scripted phase (`BusFaults.hpp`): bits 3 to 7 of the
selector byte - the first byte of `fuzz_w5500_rx`'s input, the last of `fuzz_ch390`'s - pick a bus fault of the fake
master (an overrun, a lost completion its 2 ms timeout fails, a refused submit, a completion that comes `ok` but late,
or a stuck chip flag: a SEND_OK that takes 1000 reads, a TXREQ that never clears, an NSR.RXRDY stuck set) and, past
the sixth value, a `FaultKind` of the driver's injector; two bytes beside it place them. All of it is taken back when
the scripted phase ends, and the liveness oracle then judges a driver that has to recover by itself. Their
`hand_fault_*` seeds (`test/net_fuzz/fuzz_bus_fault_seeds.py`) arm each bus fault and each kind once.

`fuzz_cyw43_join` drives the CYW43 driver through a whole join against the chip model (`Cyw43Harness.hpp`): power-up,
the firmware download, SET_SSID, and then the chip's events in the order and with the gaps the input picks (one byte
an event: authenticated, timed out, refused, link up and down, keyed, key exchange timed out, the SET_SSID result,
disassociation, deauthentication, an integrity error). Its oracle is a final-state rule: when no event says the join
failed and the chip has reported authentication, keys and an up link with no loss after the link came up, the station
is ready at the end of the schedule with the one SET_SSID it sent and no retry; otherwise, once the chip joins cleanly
again, it is ready within its own bounds. The orderings of the driver's join bugs - an authentication timeout taken
for a wrong passphrase, an integrity error that asked for a rejoin, a loss reported after the join began - are its
hand seeds (`test/net_fuzz/fuzz_cyw43_join_seeds.py`, mutants in `test/net/mutants/fuzz_cyw43_join.py`). A run costs
about 50 ms, the firmware download included.

### Where inputs live

| directory | committed? | what it is |
|---|---|---|
| `corpus/<target>/` | no | libFuzzer's working corpus. ~99 MB, regenerates itself, grows every run. |
| `seeds/<target>/` | **yes** | The working corpus minimised with `-merge=1` — only inputs that add edge coverage. 8947 files, 3.5 MB, for the 18 targets. |
| `regressions/<target>/` | **yes** | Inputs that once crashed, hung or tripped a sanitizer. Kept for ever. See `regressions/README.md`. |
| `crashes/` | no | Fresh reproducers from the last run. Triage them, then move them to `regressions/`. |

The replay (ctest `net_fuzz_<target>`) reads `seeds/` **and** `regressions/`, and the second is not
redundant: `-merge=1` keeps only inputs that add *new* edge coverage, so a
reproducer whose edges another seed already covers gets dropped from `seeds/`.
A crash input has to be replayed because it once crashed, not because it is
still the cheapest route to those edges.

After a long soak, fold what it found into the committed seeds:

```sh
test/net_fuzz/make_seeds.sh             # every target (the binaries of build/clang/net_fuzz)
test/net_fuzz/make_seeds.sh fuzz_icmp   # one
test/net_fuzz/make_seeds.sh --build DIR # the binaries of another clang tree's net_fuzz/
git add test/net_fuzz/seeds
```

A merged corpus keeps what adds coverage, not what an oracle needs: the replay checks a rule only on an input that
reaches it. `fuzz_tcp` and its eight shapes therefore also have hand-made seeds,
`seeds/<target>/hand_*`, one script a shape their rules judge - a keepalive behind RCV.NXT, a reset at and beside
RCV.NXT, an acknowledgement within MAX.SND.WND, data parked past a FIN, the FIN on the segment that fills a hole, a
reported block kept for a nearer segment, a repeat longer than what is parked, a reset with data queued both ways
(what an aborted connection may keep), for `fuzz_tcp_frto` the acknowledgements after a timeout, for `fuzz_tcp_ring`,
`fuzz_tcp_ring_of_four`, `fuzz_tcp_arena` and `fuzz_tcp_service` the other peers' uploads, messages, losses and closes (`crowd_*`), for
`fuzz_tcp_staging` and `fuzz_tcp_queue` what waits for a place in the driver's ring (`staged_*`); for `fuzz_tcp`
also one challenge an
interval and a keepalive after an acknowledgement alone, with and without timestamps - written by
`test/net_fuzz/fuzz_tcp_seeds.py`. A change that breaks one of those rules fails `ctest net_fuzz_tcp` in seconds
(`test/net/mutants/fuzz_tcp.py` holds the mutants that show it). `fuzz_services` has them for its mDNS judge
(`MdnsJudge`, RFC 6762 and RFC 4034: the NSEC record in the restricted form of section 6.1, the AAAA RRSet whole, the
other address family in the Additional Section, a legacy answer's ID, class and TTL, compression pointers that point
at the owner): one message a rule needs - an NSEC answer, an RRSet of two, a legacy question with a compressed name,
known answers - written by `test/net_fuzz/fuzz_services_seeds.py`, its mutants in `test/net/mutants/fuzz_services.py`.
The judge reads the host's IPv6 addresses when it judges a response, not once: SLAAC sets a cleared link-local address
again in a later pass. `fuzz_frame` has them for `ReactionCheck` (below): one frame each that a host must not answer,
or must answer only so - a SYN to a broadcast or a group, from 0.0.0.0 or the subnet broadcast, a reset to a closed
port, a datagram to a closed port at a broadcast address or in a link broadcast, an IPv6 one to a group, a routing
header in a link multicast - written by `test/net_fuzz/fuzz_frame_seeds.py`, its mutants in
`test/net/mutants/fuzz_frame.py`.

### Reproducing a crash

Pass the file as the single argument to the target that produced it:

```sh
build/clang/net_fuzz/fuzz_tlv test/net_fuzz/crashes/crash-2b9f…
```

Then move it into `regressions/<target>/` under a name that says what it is —
`icmp4_frag_needed_mtu1400_2026-08-09`, not the artifact hash — so it is
replayed on every CI run from then on. A reproducer left in a working tree is
not a regression test: `crash-b946337308e02f6e1931117860a643ed2df9b8c7` sat
untracked in the *firmware* repo for three days, and by the time anyone looked
it no longer reproduced and no commit could be tied to the fix.

To build by hand instead:

```sh
cmake -B build -S . -DCMAKE_CXX_COMPILER=clang++
cmake --build build
```

### Seeding from the frame corpus

```sh
../../tools/net_frames_to_fuzz_corpus.py                   # the committed cases
../../tools/net_frames_to_fuzz_corpus.py --with-external   # and frames/external/
```

This writes every case from `test/net/frames/` into `corpus/<target>/` of the
frame-shaped targets, preamble (`setup.before`) included, as length-prefixed
input: `fuzz_frame` gets every case, `fuzz_icmp` those with an ICMP or ICMPv6
message, `fuzz_ipv6` those with an IPv6 frame. Each file is named by the SHA-1
of its content, as libFuzzer names its own, so a rerun adds nothing twice;
`make_seeds.sh` then folds what adds coverage into `seeds/`. It is worth
more than it looks: a coverage-guided fuzzer starting from random bytes spends
most of its budget rediscovering that an Ethernet frame has a 14-byte header,
and starting from ~210 real and hand-crafted frames it begins past all of that.
The hand-written cases matter most — they are the shapes that took thought to
construct, and the fuzzer gets to mutate outwards from each one.

To (re-)seed the corpora with well-formed packets — ARP request, ICMP echo, UDP
datagram, a complete TCP handshake with data and teardown, a two-fragment IPv4
train, an IPv6 Neighbor Solicitation, DHCPv4/DHCPv6 option blocks and a full
BOOTP offer:

```sh
python3 make_corpus.py
```

Seeding is optional — the fuzzer discovers structure on its own — but it means
the engine starts *past* the header checks and spends its budget on reassembly,
option walking and TCP state instead of rediscovering that an Ethernet frame
starts with a MAC address.

## The targets

| Target | Source | Covers | Why |
|---|---|---|---|
| `fuzz_frame` | `fuzz_frame.cpp` | the whole stack through `NetStack::onFrame`: Ethernet parsing, ARP, IPv4 (including fragment reassembly) and IPv6 (including extension headers), ICMP and ICMPv6, Neighbor Discovery, UDP demux and socket delivery, and the TCP engine | `onFrame` is the single door every received byte comes through, so one target reaches every receive path in the stack at once |
| `fuzz_ipv6` | `fuzz_ipv6.cpp` | IPv6 extension-header chains and fragment reassembly; every input is forced to be IPv6 and addressed to us | the extension-header walk held a computed length in a `std::uint8_t` and hung for ever on one 62-byte packet. `fuzz_frame` could reach it; a target that spends its whole budget on the chain walk reaches it far sooner |
| `fuzz_icmp` | `fuzz_icmp.cpp` | ICMP, ICMPv6 and Neighbor Discovery, alternating between the v4 and v6 paths under the fuzzer's control | these are the paths that ANSWER: a fault here does not stay inside the device, it goes back to whoever asked. Two of three missing checksum tests were on them |
| `fuzz_tlv` | `fuzz_tlv.cpp` | `TlvRange` walking (`Dhcpv4Options`, `Dhcpv6Options`) and a `TlvWriter` → `TlvRange` round-trip for both dialects | the TLV codec is shared by every DHCP component, so a bounds bug there is a bug in four protocols at once |
| `fuzz_dhcp` | `fuzz_dhcp.cpp` | the v4 client's state machine driven through a real frame, plus both servers (v4 on port 67, v6 on `ff02::1:2`) | a DHCP message is almost entirely variable-length options; the client decides what this device's address becomes, and the servers parse input from any host on the link before any association exists |
| `fuzz_dns` | `fuzz_dns.cpp` | the resolver, by taking its question off the wire and handing the fuzzer's bytes back as the reply, then asking again in both families so what the reply left in the cache - an address or a negative answer - is read back; plus `DnsName::fromText` for names that arrive from configuration | compression pointers are a tiny instruction set executed on the attacker's input, and the reply-matching, cache and TTL logic above them is what decides which address the device connects to |
| `fuzz_tcp` | `fuzz_tcp.cpp` | the TCP engine as a scripted peer: actions with sequence and acknowledgement numbers relative to the connection's state, windows, options (SACK blocks over what was sent, the timestamp the handshake agreed, or raw option octets), time steps, a link that refuses frames, other peers connecting to the listener, and the application's sends, reads and closes, from several starting states - either side opening, the peer's SYN offering SACK, timestamps and window scale or nothing, its ISS in each of the places of `TcpPeerShift.hpp` | `fuzz_frame` reached the state machine only through the checksum and the "no such connection" RST, so its 2,600 lines were fuzzed to a depth of one branch; the script reaches the holes, overlaps and timers. Oracles: invariants - among them that a closed connection keeps no send queue, and an aborted one, its handle held or not, no reservation and of the arena only the blocks its unread octets lie in (`TcpConnection::abortBuffers`); both streams are a function of the sequence number, so every octet the application reads is the peer's at that place and every octet sent the application's; and what the stack sends in answer follows the rules it holds itself to - RFC 5961's acknowledgement range is a MUST for a stack that implements RFC 5961, the rest are SHOULDs (RFC 5961 sections 3.2 and 4.2, RFC 9293 SHLD-14) or a plain "should" this stack chose, so a stack choosing otherwise breaks them and no RFC (the file's header) - a segment behind RCV.WUP (RCV.NXT as the last acknowledgement sent had it) is acknowledged, and so is a repeat that ends at RCV.WUP or after it, up to RCV.NXT (the left edge is Linux's, `Tcp::acceptability`; RCV.WUP read off the frames, the acknowledgement last sent, and the stack's held to it), a segment outside the window does not hold the keepalive back (`Tcp::heard`; a keepalive or a user timeout that gives up in the step's own service is not the segment's doing - only the rules that close trips are excused then, a reset off RCV.NXT or a SYN finding the connection closed; what the segment drew is judged as in any other step; and the close by the user timeout is judged itself: it comes no sooner than the timeout after a step that ended with nothing owed; the close by the keepalive likewise, judged from the wire: no sooner than `tcpKeepaliveIdle` + `tcpKeepaliveProbes` x `tcpKeepaliveInterval` after an acknowledgement alone the stack had to take - at the RCV.WUP the wire shows, of all the wire shows sent, its timestamp not behind TS.Recent, every frame of the run on the wire), RFC 5961 section 7's limit - a challenge ACK, or the answer to an empty segment that is not acceptable, at most one a connection or a handshake each `tcpOutOfWindowAckInterval`, and one held back only when the wire shows one given in that time, a reset exactly at RCV.NXT resets and one elsewhere does not, a SYN is challenged, an acceptable acknowledgement (within MAX.SND.WND) is taken and one of data never sent is not, a timestamp never goes back, the window's right edge never moves left. And the one thing of the peer's stream that is no octet: once RCV.NXT has come up to a FIN the peer sent in sequence, the FIN is taken - octets handed on in its place read as the peer's, so no other rule sees it lost. No acknowledgement stops at or inside data a SACK block reported (RFC 2018 section 8), the blocks read as the peer reads them: every block above its SND.UNA reports data held, a D-SACK too; the end of a hold (`Tcp::holdEnds`) takes back what was reported before it. It found MAX.SND.WND missing, parked data and a second FIN taken past the peer's FIN, the simultaneous open's SYN-ACK cutting off its first octet, and the user timeout counting a quiet spell |
| `fuzz_tcp_board` | `fuzz_tcp.cpp` (`SHAPE board`) | the same script at a device's sizing (`FuzzBoardSizing`, `HostEnvironment.hpp`): twenty connections over a shared arena, thirty-two packets, a receive queue of ten full segments that keeps large ones in their packet, the tail loss probe | at the fuzzer's sizing a kilobyte queue never needs a window scale, the arena's reservations and floor do not exist and nothing is kept in a packet; these paths only open up at the size a device runs with. Other connections taking their arena reservation make the room the watched connection reports fall with RCV.NXT unchanged, which is what the right edge rule needs to bite |
| `fuzz_tcp_dsack` | `fuzz_tcp.cpp` (`SHAPE dsack`) | the device's sizing with D-SACK on (`FuzzDuplicateSackSizing`, RFC 2883): what the receiver reports of a segment that came twice goes first in its SACK option | the switch is off in every other target, so the D-SACK path was fuzzed by none. It found a repeat longer than what was parked reported whole as the D-SACK block - data never stored, which the peer took as held: reneging when the hole was filled |
| `fuzz_tcp_frto` | `fuzz_tcp.cpp` (`SHAPE frto`) | the device's sizing with F-RTO on (`FuzzForwardRtoSizing`, RFC 5682 section 3 with RFC 4015's response): after a retransmission timeout the acknowledgements that follow decide whether it was spurious - step 2b's new data, the window given back, or the conventional recovery | the switch is off in every other target, so step 2b, its fallback when the new data cannot go, and the spurious verdict were fuzzed by none. Its own oracle, F-RTO's liveness (`ForwardRtoLiveness`): the acknowledgement that takes step 2b sends something in the pass that took it - step 3's new data, which no refused frame excuses (RFC 5682 has a sender that cannot send it stay out of step 3), or, falling back, a retransmission, unless the link refused frames or the pool was empty in it (RFC 5682 section 3.1; Linux v6.12 `tcp_xmit_recovery`) |
| `fuzz_tcp_ring` | `fuzz_tcp.cpp` (`SHAPE ring`) | the same script beside up to eight other peers that keep to the protocol (`Crowd`), on a link whose receive ring holds two full segments (`FuzzLinkRingSizing`, `TcpSizing::linkRxBytes`): they connect with and without timestamps, send bulk, small messages, segments the wire loses and later repeats; their applications answer, read late or not at all, close; their segments arrive in packets of the pool, so the queues keep them | the parts of the ring, the turns, the acknowledgement held for one and room offered again (`Tcp::giveTurns`, `heldForNoTurn`, `offeredAgain`) need connections that receive at once; no other target has two. Its rules, read off the wire: no connection's right edge moves left and none reneges; a segment inside the offered window is taken whole while the queue has room, and it has room while the arena has the blocks above its floor; one ahead of a hole is kept while the table has a place and the pool packets; an acknowledgement goes within `tcpDelayedAck`, in the next pass where the part is used up and no turn can come (every look at this ring is late, so it keeps one frame free, `Tcp::noteLook`: with another connection open and quiet two receivers take turns), two passes later at most where the connection answers, and one that repeats the last answers something; no more turns at once than the ring holds; every arena block is free or a connection's; and at the end every connection - but one held back for reported data its queue has no room for (`Tcp::holdEnds`) - moves two segments more in bounded time beside the others, first beside those whose application left its queue full, then beside those that sent nothing but messages and go on with them, again after each one that closes, and the last is offered all the room, the ring looked at in time for that. It found the turns asked of each connection's own segment (with timestamps an even part of 1448 octets, without a turn of 1460 that never fitted beside it: one stood still while the other sent), connections with a full queue that received uncounted, and a quiet one with a rest of its offer that counted for as long as it was open. What the rules find is `test/net/mutants/fuzz_tcp.py`, `_shared` |
| `fuzz_tcp_ring_of_four` | `fuzz_tcp.cpp` (`SHAPE ring_of_four`) | the same peers on a link whose receive ring holds four full segments (`FuzzRingOfFourSizing`) | what a ring of three frames and more has and one of two does not compile in: the frame that is promised to nobody (`Tcp::chooseWhoHasLess`), as many receivers as frames taking turns, and the acknowledgement of a pair that waits for the application's answer while every receiver answers (`Tcp::acknowledge`). The rules of `fuzz_tcp_ring`, the last connection offered all the ring but that frame. They judge that such an acknowledgement goes in time, not whether it was right to wait: that is `test_tcp_ring_offer` |
| `fuzz_tcp_arena` | `fuzz_tcp.cpp` (`SHAPE arena`) | the same peers over the same arena, 32 blocks smaller than a segment, on a link that keeps no ring (`FuzzContendedArenaSizing`) | a ring's first blocks at the arena's floor (`ArenaRing::lendable`), and connections that each count what is free of the arena as their own. The rules of `fuzz_tcp_ring` but the turns' |
| `fuzz_tcp_service` | `fuzz_tcp.cpp` (`SHAPE service`) | `fuzz_tcp_arena` with the other peers' port of the service class (`PortClass::service`) | one of them at a time holds the pair of blocks the arena keeps for the class (`BufferArena::keepPair`), the rest reserve nothing; every other target listens for the bulk class only, so the pair was fuzzed by none. It found a ring that promised a block more than it got while its own of the pair was not taken yet (`ArenaRing::lendableTo`): an acknowledgement inside reported data |
| `fuzz_tcp_staging` | `fuzz_tcp.cpp` (`SHAPE staging`) | the script of `fuzz_tcp_board` with a driver's staging ring of six frames between the stack and the wire (`Staging`; `TxStagingRing`), two of them kept from new data: the script says when the driver takes frames, when it takes none for a while and when it refuses one though there is room, and opens connections of ours beside | every other target's link takes a frame at once or refuses it, so nothing ever waited: neither the newer acknowledgement that takes an older one's place (`Tcp::takeOlderAcksPlace`) nor what is owed to a full ring - an acknowledgement, a SYN-ACK (`Tcp::sendOwedSynAcks`), our SYN or FIN (`Tcp::sendOwedControl`) - was fuzzed. Its rules, judged from copies of the frames: they leave in the order they were staged, unchanged, but for a plain acknowledgement in the place of older plain ones of its connection that say no more; one that tells of a loss always leaves; the first frame, which the driver may have begun, stays; no acknowledgement and no SYN-ACK is built for a full ring; and after a pass that leaves room every SYN is answered, in the order they came, and our SYN and FIN have gone; none of the three goes again but by its timer or for a reason the stack counts. Whose frame it is goes by a number the harness gives each connection, not by its ports |
| `fuzz_tcp_queue` | `fuzz_tcp.cpp` (`SHAPE queue`) | the same ring without a reserve | no acknowledgement takes another's place there; what is owed to a full ring is the same |
| `fuzz_services` | `fuzz_services.cpp` | SNTP, PTP, mDNS, the DHCPv6 client, the HTTP text helpers and a bound UDP socket's receive path, dispatched on the first byte, each through a real frame with its key field (originate timestamp, txid, PTP identity) spliced in | each parses unauthenticated UDP from the whole link, and none had a target |
| `fuzz_line_server` | `fuzz_line_server.cpp` | the admin port: `LineCommandServer` over the real TCP engine, driven by a script of segments, time steps, ACKs, FINs, RSTs and new connections from inside the configured prefix, v4 and v6 link-local and outside the bound, with and without a token; and `LineReader` alone (odd first byte) over fuzzed chunking | it parses text from anyone who can open a connection, and its handlers set things. Oracles: an outside source never gets payload back; with a token no handler runs unless a stream began with it; the server always lets go of its slot within its idle deadline; every line `LineReader` returns is the next run of the input |
| `fuzz_w5500_rx` | `fuzz_w5500_rx.cpp` | the W5500 driver's receive turn over its chip model (`W5500Harness.hpp`): the RX ring's bytes, the RX pointer registers and, by the first byte's choice, every other register come from the input; a liveness oracle after it | the record lengths, `Sn_RX_RSR` and `Sn_RX_RD` decide where the next read starts, and a wrong one leaves the read pointer where no record begins |
| `fuzz_cyw43_join` | `fuzz_cyw43_join.cpp` | the CYW43 driver's join over its chip model, the chip's events in the order and with the gaps the input picks; a final-state rule where the events decide the outcome, liveness elsewhere | four join bugs lived in event orderings and none lost the join - they made it late, which only a rule on the final state sees |
| `fuzz_cyw43_control` | `fuzz_cyw43_control.cpp` | the CYW43 low-level layer (`Ll`): the gSPI interrupt and status words, the SDPCM frame and its control, event and data channels, ioctl replies, escan results - every byte read off a scripted bus; an oracle that nothing handed up lies outside the bytes the F2 read received | every length here comes off the bus, and the SDPCM header length was once used unchecked on two of the three channels |
| `fuzz_address_text` | `fuzz_address_text.cpp` | `MacAddress`, `Ipv4Address`, `Ipv6Address` and `IpAddr` `fromText`, and `toText`: parse(format(x)) == x for any address, parse(format(parse(t))) == parse(t), `IpAddr` agreeing with the family parsers, a short buffer getting a prefix | the parsers take run-time text (a command line, a form field), the formatters print every address in every log line |
| `fuzz_iperf` | `fuzz_iperf.cpp` | `iperf::UdpServer` through the real stack: sequence numbers, timestamps, the report; the report's echoed header, version, datagram and byte counts checked against the target's own count | port 5001 takes signed arithmetic on a number any host on the link sends |
| `fuzz_sim` | `fuzz_sim.cpp` | two whole nodes on a wire whose every decision is the input ([Simulation](Simulation.md)): for each frame either node sends, lost / one bit flipped / doubled / held back. Two clients, two connections each, an echo with a slow reader. Oracle: each client's bytes exact or a reported failure, one outcome a frame, `WireCheck` on every frame sent, nothing held afterwards. And one of its own: once the input has run out the wire is clean, so a connection that gives up more than a retransmission timeout later was not made to by the wire. 146 runs a second: the wire's ports are queues in memory and the clock goes in strides of up to 64 ms while no frame moves (it was 9 a second - a run is mostly the ten seconds of a linger, a millisecond a pass). Its seeds are eight schedules written by hand and two it found (a window update lost: the dropped zero-window probe): a merged corpus replays for a minute, a run being a whole transfer |
| `fuzz_captive_dns` | `fuzz_captive_dns.cpp` | `dns::captiveReply` ([CaptiveDns](CaptiveDns.md)): any query; every reply parsed with the stack's reader and held to RFC 1035 - 512 bytes at most, the id, OPCODE and RD copied, the question echoed, the answer only for an A question with an address, NOTIMP for other opcodes | while the device is its own network, port 53 answers anyone on it, and the reply is built from the query |
| `fuzz_tc6`, `fuzz_ch390` | `fuzz_tc6.cpp`, `fuzz_ch390.cpp` | the LAN8650 and CH390 drivers, with the fuzzer's bytes as the bus | see [The one target that is not the network](#the-one-target-that-is-not-the-network) |

### `fuzz_frame`

The input is not one frame. It is a sequence of frames, each preceded by a
2-byte big-endian length prefix, so a single testcase can build state across
several packets: a fragment train, a TCP handshake followed by a hostile
segment, an ARP entry and then traffic that depends on it. A length larger than
the remaining input is clamped rather than rejected, so mutation does not
truncate a testcase into nothing.

The target binds the ports an application would (UDP 9000 and 9001, TCP
listeners on 8080 and 8081) so the delivery paths are live, drains both UDP
sockets after each frame so queues do not silently fill and mask later frames,
and advances the clock 7 ms between frames. After the last frame it ticks
twelve further seconds, which pushes past every timer in the stack: ARP and NDP
expiry, fragment reassembly timeout, TCP retransmission and TIME_WAIT.

Because `onFrame` takes a writable `std::span<std::byte>` — the stack narrows
and rewrites headers in place — the target copies each frame into its own
vector rather than handing the fuzzer's buffer to the stack.

A byte changed inside a checksummed region makes a frame the stack drops at the checksum: the field behind it is
never parsed. `fuzz_frame`, `fuzz_icmp` and `fuzz_ipv6` therefore have a custom mutator (`FrameMutatorHook.hpp`,
`test/net/FrameMutator.hpp`): it mutates one frame of the input - libFuzzer's bytes, or a field moved into another
class (a group, a broadcast, 0.0.0.0, loopback, an option or extension header, TCP flags, a piece of a datagram,
pieces overlapping or reversed), or whole frames repeated, swapped or dropped - and then makes its lengths and
checksums right again (`test/net/FrameRepair.hpp`, written from RFC 1071, 791, 768, 792, 9293, 8200 and 4443). One
input in eight goes to libFuzzer's plain mutation of the whole input, one repaired frame in sixteen stays broken.

What the stack then answers is judged by `ReactionCheck` (`test/net/ReactionCheck.hpp`), which every host link of
the suite (`HostEnvironment.hpp`: the null, arena and corpus links) runs around each received frame: no TCP segment
or reset to or from an address that names no single host (RFC 9293 section 3.9.2.3, MUST-57 and MUST-63; RFC 1122
section 3.2.1.3), no reset for a reset (RFC 9293 sections 3.10.7.1, 3.10.7.2 and 3.10.7.4), no ICMP error about an
ICMP error, a datagram to a broadcast or a group, in a link-layer broadcast, from an address that names no single
host or a later piece of a datagram (RFC 1122 section 3.2.2), and no ICMPv6 error against RFC 4443 section 2.4 (e)
with its two exceptions, Packet Too Big and the Parameter Problem about an unknown option. It judges from the frames
and the stack's counters, sharing no code with the stack; a breach aborts with the rule and the frame. An ICMPv6 error
counts as an answer only as far as the stack decided one while it took the packet (`icmpv6_errors_sent`): an error
queued for a neighbour still being resolved goes out when a Neighbor Solicitation brings the neighbour's address
(RFC 4861 section 7.2.2), during a packet it does not answer (the seed pair
`hand_udp6_error_released_by_a_solicitation`). WireCheck lets a reset carry port 0: it answers a segment to port 0
with the ports swapped, as RFC 9293 section 3.5.2 and Linux do (`hand_tcp_syn_to_port_zero`). The judge reads a
datagram up to its IP length, not to the end of the frame: the octets behind are the link's padding (RFC 894), and a
first piece cut inside the TCP header has no flags of its own
(`hand_tcp_ack_completed_by_a_first_piece_cut_in_its_header`).

### `fuzz_tlv`

This target checks two properties, not just "does not crash".

1. **Bounds.** The cursor must never walk outside its buffer whatever the
   length fields claim. Each option is fully consumed —
   `as_big_endian<std::uint32_t>`, `as_big_endian<std::uint16_t>`, `asByte`,
   `copyTo` into a 4-byte span — so an over-long length is dereferenced, not
   merely computed, and AddressSanitizer sees it.
2. **Round-trip.** Options derived from the input are written with
   `TlvWriter<Dialect>`, then read back with the matching `TlvRange` and
   compared code-for-code and byte-for-byte. Reading more options than were
   written, fewer, or any mismatch traps via `__builtin_trap()`. A codec that
   can emit something it cannot parse is broken even if it never crashes.

The round-trip skips the `Pad` and `End` codes for padded dialects
(`PaddedTlvDialect`), because those are structural in DHCPv4 and writing them
as ordinary options would legitimately change how the block reads back.

### `fuzz_dhcp` and `fuzz_dns`

Both of these used to call a codec directly and nothing else, and both had
finished: a long soak ran `fuzz_dhcp` **165 million** times for 203
edges and `fuzz_dns` 35 million for **52**, whose corpus - 127 inputs totalling
four kilobytes - did not grow once. A codec with no state above it is quickly
exhausted, and three quarters of the fuzzing budget was being spent
re-exploring one.

They now drive the real components, which strictly subsumes the codecs because
the client and the servers parse with them:

| | before | after (same corpus, before fuzzing) |
|---|---|---|
| `fuzz_dns` | 52 edges | **474** |
| `fuzz_dhcp` | 203 edges | **748** |

The trick in both is that a couple of fields decide whether anything below the
first branch runs at all, and leaving them to chance means every input dies at
one comparison. `fuzz_dns` splices the client's own transaction id into the
reply; `fuzz_dhcp` splices the xid and the magic cookie. Whether a *wrong* xid
or a missing cookie is refused is a question about two comparisons, and
`test_dhcp_client.cpp` and `test_dns_sntp.cpp` answer it - what is worth
millions of runs is everything after.

`fuzz_dhcp` delivers the same reply twice with the client serviced in between,
because the first is taken for the OFFER and the ACK path - where the address is
actually committed to `host` - is only reachable once the client has moved on.

## How the host environment works

Every link below hands each frame the stack emits to `WireCheck`
([Testing](Testing.md#every-frame-sent-is-judged)): a fuzz input that makes the stack send
a frame no host may send - a wrong checksum, a length that does not add up, a byte behind
the datagram - is a crash like any other, with the rule in the report. That is every
stack target's oracle beyond "no crash", whatever else the target checks. The frame-fed
targets have a second one: each frame in moves exactly one outcome counter
([Testing](Testing.md#one-frame-in-one-outcome)).

`HostEnvironment.hpp` supplies the smallest possible implementations of the two
things the stack is written against — a clock and a link driver — in namespace
`NetFuzz`.

**`FuzzClock`** is a manually advanced `ClockLike`: a `static inline time_point
current` in milliseconds, moved only by `advance()` and zeroed by `reset()`.
This is not an optimisation, it is a correctness requirement. A fuzzer works by
attributing a code path to an input; if wall-clock time influenced which
timeouts fired, the same input would take a different path on each execution.
Coverage feedback would become noise, crashes would not reproduce, and the
saved artifact in `crashes/` would be worthless. `fuzz_frame` calls
`FuzzClock::reset()` at the top of every execution and advances the clock only
at defined points, so timeouts and retransmissions are both reachable *and*
deterministic.

**`FuzzTraits`** derives from `BaseNetTraits` (through `FuzzSizing`) and shrinks the pools:
8 packets, 4 TCP connections, 2 listeners, 1 KiB of TCP RX and TX, 4 UDP
sockets, 4 queued datagrams. Small sizes make exhaustion paths — a failed pool
acquire, a full receive queue, no free connection slot — reachable within a
short input, while staying large enough that the ordinary logic still runs. See
[NetTraits](NetTraits.md).

**`FuzzConfig`** pins a fixed identity so corpus seeds can be addressed to the
device: MAC `02:00:00:00:00:01`, hostname `fuzz`, and a static IPv4
configuration (`ipConfig`: host `.50` in a /24, gateway `.1`).

**`NullLink`** is the driver. It owns the `NetStack<FuzzClock, FuzzConfig>`,
installs itself as the host's `PacketSink`, fills in the host identity
(IP, gateway, subnet, MAC and the link-local address derived from the MAC), and
disables the DHCPv4 and DHCPv6 clients because there is no server to answer
them. Its `sink` accepts every outbound frame, counts it in `transmitted` and
its length in `bytesTransmitted`, and drops it — so a target can assert that a
hostile input did not provoke an unbounded send loop. `receive()` feeds one raw
Ethernet frame to `stack.onFrame`; `tick()` advances the clock and calls
`serviceFast` and `serviceSlow`.

**The shim** in `shims/` exists so the stack compiles off-target, and that
directory is placed *before* the real headers on the include path.
`uc_log/uc_log.hpp` defines `UC_LOG_D`, `UC_LOG_T`, `UC_LOG_W`, `UC_LOG_E`,
`UC_LOG_C` and `UC_LOG_I` as an unevaluated string of their arguments; the real
implementation serialises through remote_fmt into an RTT buffer, which is
meaningless on the host and would dominate the fuzzing loop's run time. The
address formatters in `NetFormatters.hpp` are compiled only where remote_fmt
is on the include path, so the host needs no stand-in for it.

The shim **deliberately does not evaluate its arguments**. A fuzz target must
not depend on a logging side effect; if an argument to a log macro had one, that
is a bug worth finding rather than preserving.

## Writing a new target

1. **Add the source.** Create `test/net_fuzz/fuzz_<name>.cpp` with an
   `LLVMFuzzerTestOneInput` entry point. Include `"HostEnvironment.hpp"` if the
   target needs a live stack, or just the header under test if it does not
   (`fuzz_tlv` includes only its header and is correspondingly faster - though
   see `fuzz_dhcp` and `fuzz_dns` above for why that speed is worth little once
   a codec is exhausted).

   ```cpp
   extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                         std::size_t         size) {
       std::span<std::byte const> const input{
         reinterpret_cast<std::byte const*>(data), size};
       // ... drive the parser; return 0 always
       return 0;
   }
   ```

   Return 0 unconditionally. Signal a failure by crashing — trip a sanitizer,
   or call `__builtin_trap()` for a property violation the sanitizers cannot
   see, as `fuzz_tlv` does for its round-trip check. If the target uses a
   stack, reset `FuzzClock` at the top of every execution: libFuzzer runs many
   inputs in one process, and state that survives across executions makes
   results depend on execution order.

2. **Register it.** Add one line to `test/net_fuzz/CMakeLists.txt`:

   ```cmake
   net_fuzz_target(fuzz_<name>)          # DRIVER: links kvasir::devices (the SDK) instead of kvasir::net
   ```

   `net_fuzz_target` sets the include path (the uc_log shim first, then the fuzz and unit
   directories), applies the sanitizer flags to both compile and link, and registers the
   replay over `seeds/<name>` and `regressions/<name>` as ctest `net_fuzz_<name>`.

3. **Seed a corpus.** Create `corpus/fuzz_<name>/` and put a few well-formed
   inputs in it — either by hand or by extending `make_corpus.py`, whose
   `write(target, name, data)` helper takes care of the directory. Seeds are
   not required, but without them the fuzzer spends its early budget guessing
   at header magic.

## Bugs this suite has already found

The first two were memory-safety bugs in production parsers, reachable from a
single unsolicited packet. The rest were found by the driver, text and service
targets, each fixed with a unit test that failed before the fix and its input
kept in `regressions/<target>/`. All are fixed.

| Where | Bug | Fix |
|---|---|---|
| `Tlv.hpp` | Heap-buffer-overflow reading a 2-byte DHCPv6 option code when only one byte remained in the buffer: the `HeaderSize` availability check ran *after* the code and length had already been read. Found within seconds of the target first running. | The `HeaderSize` check now runs before anything is read, except the single-byte `Pad`/`End` markers of a `PaddedTlvDialect` — those are legitimately one byte wide and are the only legal way for a block to end on a one-byte remnant. |
| `DhcpMessage.hpp` | Heap-buffer-overflow in `dhcpParse`, which walked the BOOTP header with a "subspan staircase": it advanced the span by literal amounts (`subspan(2)`, and so on) and checked the remaining size only afterwards, so a truncated message was read one field past its end. | Rewritten with named BOOTP offset constants in `namespace bootp` (`opcode_`, `hardwareLen`, `TransactionId`, `yourAddress`, `magicCookie`, `Options`, `minimumSize`) and a single up-front `buffer.size() < bootp::minimumSize` check that covers every fixed field. |
| `Cyw43Ll.hpp` (`fuzz_cyw43_control`) | The SDPCM frame size was checked against its complement only, never against the bytes the F2 read delivered (the status word's packet length): a frame claiming more was parsed to that size, and its payload ran over the receive buffer's old contents - in `pumpRx` the last frame's tail in the pool slot, or the slot behind it. | `parseSdpcm` takes the bytes received as a span and refuses a size past them, counted in `sdpcmBadHeader_` (the low-level layer's own tally, not in the driver's `Health`); `test_cyw43_ll_control` "a frame longer than its read". |
| `Iperf.hpp` (`fuzz_iperf`) | Signed overflow computing the sequence number after 0x7fffffff, the highest a datagram can carry - one datagram from any host on the link. | the next expected id is 64 bits; `test_iperf` "the highest sequence number". |
| `AddressText.hpp` (`fuzz_address_text`) | A buffer smaller than `*TextSize` got a view that reached over bytes `std::to_chars` never wrote (it leaves them "in an unspecified state" when a number does not fit). | the view stops at the last number written; `test_text_and_null_variants` "a truncated ... address ends at the last number that fits". |
| `CaptiveDns.hpp` (`fuzz_captive_dns`, its seeds) | The reply copied neither OPCODE nor RD (RFC 1035 section 4.1.1), answered an UPDATE or NOTIFY like a query, and for a 255-byte name was 540 bytes, over the 512 of a UDP message (section 4.2.1). | the answer names the question by a compression pointer, OPCODE and RD are copied, other opcodes get NOTIMP; `test_captive_dns`. |

Current status, all clean:

| Target | Executions survived |
|---|---|
| `fuzz_tlv` | > 4 million |
| `fuzz_dhcp` | > 30 million |
| `fuzz_frame` | ~ 89 thousand |
| `fuzz_dns` (with the negative cache read back) | > 10 million |
| `fuzz_line_server` | > 4.6 million (1117 edges; its oracles mutation-checked: an outside source answered, the token gate off, an empty line skipping the deadline, no deadline, a LineReader shift or CRLF slip - each trapped on the seeds) |

The whole-stack target is orders of magnitude slower per execution because each
input constructs a stack, binds four sockets, replays a sequence of frames and
then runs twelve seconds of simulated timers.

## Limitations

Fuzzing here answers one question — *can a received byte string make the
parsers misbehave?* — and nothing else. It does not cover:

- **The driver and bus layer, beyond what arrives on the bus.** `NullLink` is
  not a driver; the four bus targets (`fuzz_tc6`, `fuzz_ch390`, `fuzz_w5500_rx`,
  `fuzz_cyw43_control`) fuzz what a driver reads, against models of the chips, and
  `fuzz_cyw43_join` the order of the radio's events. Their bus faults are the fake
  master's, not a real one's. Nothing here touches SPI or PIO timing, interrupt handling,
  DMA, or the CYW43439 or W5500 themselves. See
  [Drivers](Drivers.md), [Cyw43](Cyw43.md), [Cyw43PioSpi](Cyw43PioSpi.md) and
  [W5500Raw](W5500Raw.md).
- **Timing and concurrency.** `FuzzClock` moves in the fixed steps a target
  chooses, so real-world interleavings — a retransmission that arrives while
  the poll loop is mid-frame, a timer that fires between two bus transactions —
  are not explored. Real durations, jitter and throughput are invisible here by
  construction.
- **Anything below `NetStack::onFrame`.** Frames are handed to the stack
  already whole and already correct at the physical and MAC layer. Reception
  errors, truncation by hardware, association state and the radio are all out
  of scope.
- **Transmit-side correctness on the wire.** `NullLink` counts and drops
  outbound frames; it does not check that a peer would accept them.

The on-device suites of a firmware that runs the stack (see [Testing](Testing.md))
cover what fuzzing cannot:

| Suite | Answers |
|---|---|
| `net_test.py` | Does the happy path work end to end against a real peer, and how fast? |
| `net_robustness.py` | Does the device survive sustained abuse and keep serving? |
| `net_rawtest.py` | Does it survive packets a normal kernel would never build? (needs root) |
| `ap_cycle_test.sh` | Does it rejoin every time the access point disappears? |

The two halves are complements, not alternatives. Fuzzing explores an enormous
input space against a stack that is not really running — no radio, no
scheduler, no peer — while the device suites run a genuinely running system
against a comparatively tiny number of inputs. `net_rawtest.py` is the nearest
overlap, and the right division of labour is to find a malformed-input class on
the host, where it reproduces in microseconds, and then confirm on the device
that the fix holds when the same packet arrives over the air.

## See also

- [NetStack](NetStack.md) — `onFrame`, `serviceFast` / `serviceSlow`, and
  how the layers `fuzz_frame` reaches are wired together
- [Tlv](Tlv.md) — the codec `fuzz_tlv` exercises: dialects, `TlvRange`,
  `TlvWriter`
- [DhcpClient](DhcpClient.md) — `dhcpParse`, `parseOptions` and the
  BOOTP/option message format
- [Packet](Packet.md) — the pool `NullLink` owns and the buffer model
  `onFrame` narrows in place
- [NetTraits](NetTraits.md) — what `FuzzTraits` is shrinking and why the sizes
  matter
- [Host](Host.md) — `HostContext`, the identity and `PacketSink` that
  `NullLink` fills in

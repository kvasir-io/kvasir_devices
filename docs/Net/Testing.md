# Testing

Every check that can run, how to run it, and what each one is and is not
evidence for.

## One command

```sh
just net                 # everything that needs no hardware, clang tree (ctest label net)
just net gcc             # the same with gcc (no fuzz targets: libFuzzer is clang's)
just net-coverage        # region coverage against the floors (92 stack, 69 drivers), its own instrumented tree
```

The stack's checks are part of kvasir_devices' test tree (`test/CMakeLists.txt`): a plain
`cmake -S test -B build && ctest` runs them with everything else, and CI does exactly that
with gcc and clang. From a firmware repo, its `./scripts/run_host_checks.sh` calls the same
recipes - the work happens there, and "the tests are in the other checkout" is how a suite
stops being run.

| check | ctest | what it proves |
|---|---|---|
| docs | `net_docs` (`tools/net_check_docs.py`) | Every header is named by some page; every identifier in backticks still exists in `src/kvasir/Net`. |
| conformance | `net_conformance` (`tools/net_check_conformance.py`) | [Conformance](Conformance.md) has a row for every requirement of RFC 9293 appendix B; every test function and check message a row names exists, every quoted sentence is on the page it is quoted from, and a MUST the stack leaves out is named on its component's page. Its second table, the RFC body by section (`9293-<section>-<name>`): each id is unique and names a section of RFC 9293, each `tested` row a mutant in `test/net/mutants` named after it that still applies, each such mutant a row. |
| counters | `net_counters` (`tools/net_check_counters.py`) | Every row of a counter table (`NetCountersT`, the drivers' `Health`) is incremented somewhere, and every counter has a row. A row nothing counts reads 0 for ever, which is what a healthy device shows too. |
| unit | `test_*`, `echo_node` (`test/net`) | Deterministic tests under ASan + UBSan (clang), compiled with the firmware's own language settings and warning set. A warning, error or critical log line no test expected fails the test when it ends, with the places listed (`test/net/shims/uc_log/uc_log.hpp`); a test that provokes one names it with `UcLogShim::allow` or `UcLogShim::taken`, or `LogCapture`'s `last()` (`test_log_gate` checks the gate). The simulations and the TCP tests name them per case: a case checks that nothing unexpected was said before its fault (`UcLogShim::unexpected() == 0`) and takes its lines at its end, counted (`taken`), so the same line said in another case fails - the driver contract (`LinkContract.hpp`) does the same; the other tests allow theirs for the whole program. The TCP suites run once for each of five places the peer's sequence numbers may lie in, two of them also over IPv6 (below). |
| simulation | `test_sim_tcp`, `test_sim_options` and its `_board`, `_roomy`, `_recovery`, `test_sim_shared_ring`, `test_sim_ring_chips`, `test_sim_ring_segment`, `test_sim_ring_radio`, `test_sim_arena_close`, `test_sim_addresses`, `test_sim_lwip` (lwIP 2.2.1 as the peer), `test_memory_frames`, `test_wire_bridge` (`test/net/SimNet.hpp`; more seeds: `just net-sim`) | Two nodes on a bad wire, every kind of it, both families, fixed seeds: a transfer ends exact or reported, in bounded simulated time, closed, nothing held, every frame accounted and well-formed, only agreed options used, and on a quiet wire nothing repaired. The same between ends that do not offer the same TCP options. [Simulation](Simulation.md). A station that holds the addresses a DHCPv6 server is about to give (`--profile squatter`). The wire in memory (what `fuzz_sim` runs on) gives every call what a socket pair of the kernel gives, and the same runs; a clock in strides while nothing moves ends each run as well. |
| two readings | `net_replay_compare_*` (`tools/net_replay_compare.py`) | Every frame of the committed captures - the kernel's, and two simulated transfers with flipped bits - has an outcome in the stack that an independent dissector, written from the RFCs, allows for that frame. A disagreement names the frame. |
| mutants apply | `net_mutants_apply` (`tools/net_mutate.py --check`) | Every fault kept in `test/net/mutants` still names text that is in the code exactly once. Nothing is built or changed; a refactoring that moves such text fails here, not an hour into the next mutation run. Text that went into another function still applies: `--moved` below. |
| mutation runner | `net_mutate_self_test` (`tools/net_mutate.py --self-test`) | The runner's verdicts and what `--moved` lists, on small projects it makes in a temporary directory: a mutant killed, one survived, one not applied, one not compiled, one cut off with too little room to call it a hang (time) or endless (memory), and the mutants of a command that fails on the code as it is - or of a target that does not build there - not judged, with that command run once and never with a fault in. Commands that hang, allocate or print without end are ended with all that they started, and nothing else is. |
| seeds of mutants | `net_find_seeds_self_test` (`tools/net_find_seeds.py --self-test`) | The search below, on made-up answers: good seeds kept, others looked for in order, a seed red without the fault refused, and the seeds written into their entry of a spec. |
| hunks without a mutant | `net_mutant_hunks_self_test` (`tools/net_mutant_hunks.py --self-test`) | The count by hand runs give - per file, the hunks of a change (`git diff HEAD` under `src/kvasir/Net`) with no mutant's `old` inside their changed lines - made in a repository of its own: a mutant in a hunk's context alone, or one that applies nowhere, covers nothing; an overlay is counted against the repository it was copied from (`--git`). |
| never compiled | `net_trait_census_self_test` (`tools/net_trait_census.py --self-test`) | The reading behind the never-compiled table - every trait value an application's trait structs set, against the values the test trait sets compile (their own, inherited, or the library's default; template structs once per argument list the tests name) - on sources it writes itself. The table: `tools/net_trait_census.py --board <header>`. |
| fuzz | `net_fuzz_*` (`test/net_fuzz`, clang) | Every committed seed and every known crash reproducer still runs clean. |
| coverage | - (`tools/net_coverage.sh`, CI job `net-coverage`) | Region coverage of the stack's headers against a floor that only ever rises; `--lines` for the lines no test, fuzz seed or live run reaches, file by file. |

**Mutation runs** (`just net-mutate`, `tools/net_mutate.py`; not a ctest test): a test that has
never been seen failing is no evidence, so the faults each test was written against are kept -
`test/net/mutants/<test>.py`, one entry a fault: the file, the text that is there, what the
mutant has instead, the target to build and the command that has to fail. A run puts each
fault in, builds, runs, and puts the file back; "killed" is the only good verdict.
"Survived" is a gap in the test, "not applied" a spec the code has moved away from (fix the
spec with the change that moved it), "not compiled" a mutant to rewrite, "timeout" a
run cut off before ten times what the command takes without the fault: run it again with more
`--patience`, "memory" the same for a run ended at `--memory` MB (4096) with less than four
times what the command holds without the fault. A mutant can also apply
to the wrong code: a change rewrote the statement and put the same text into another function.
`tools/net_mutate.py --moved [WHERE]` lists those, against a git revision (default HEAD: what
the working tree changed) or a directory with an earlier state - run it after a change to code
that has mutants, and look at each one: code moved on purpose is listed as well, which is why
no ctest test does it. Before the first
mutant of a target and command, the run builds that target and runs the command on the code
as it is: a command that fails there - a network namespace that cannot be made, a test
broken already - judges none of its mutants ("not judged", and the run fails), where its
failure with a fault in would otherwise read as a kill. It changes the
source tree while it runs - nothing else may build from it meanwhile - and restores every
file at the end, also after an interruption (a killed run is repaired by the next one from
the copies in the build directory). An hour for all of them; `--only Tcp.hpp` for what a
change touched. A new test's mutants go into its spec with the test. That the specs still
apply to the code is part of every test run (`--check`, the row above).

**Seeds of mutants** (`tools/net_find_seeds.py`): some faults show only on a wire that loses the
right frame, and their mutant's command names the seeds of such wires. A change that makes a
station send other frames can take the case away from a seed: the mutant survives and nothing is
wrong with the code. The tool asks each of these mutants whether its seeds still fail with the
fault in and pass without it, looks for new ones where they do not, and writes them into the spec
(`--write`). Three a mutant, so that one lost case leaves two. A mutant it finds no seed for is a
gap in the test, or a fault another test has to hold.

The fatal-path rules (the SDK's `tools/check_fatal_sites.py`) run over the stack in
kvasir_devices' layers job. **A check that only exists as CI YAML cannot be run before
pushing, and a check nobody can run locally is one people stop trusting**: CI runs the test
tree and the coverage script, and adds nothing of its own.

## Why this exists

CI once built the firmware and published a release, and ran none of the tests.
The unit tests, the fuzz targets and the documentation checker were run by
hand, by whoever remembered.

The cost showed up as a 68-byte file. A libFuzzer reproducer sat untracked in
a repository's root for three days. By the time anyone replayed it, it no longer crashed — some later commit had fixed it,
and there is no record of which. A crash was found, a fix happened, and nothing
connected the two or would have noticed it coming back. It is now a regression
input in `test/net_fuzz/regressions/fuzz_icmp/`, replayed on every run.

## Host checks in detail

### Unit tests

`test/net/`, one binary per file, driven by CTest. They compile the stack at
**C++26 with `-fno-exceptions -fno-rtti`** — the firmware's own settings, so a
construct the device build would reject fails here first — under ASan and UBSan
with `-fno-sanitize-recover=all`, which makes a sanitizer finding a failed test
rather than a line in a log.

They also switch on **the standard library's own bounds checks** (`-D_GLIBCXX_ASSERTIONS`
for libstdc++, `-D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG` for libc++; the fuzz
targets do the same). AddressSanitizer checks an access against the *allocation* it lands in,
and most spans in this stack are windows into something larger: a packet is a window into a
pool slot, a frame a prefix of a scratch buffer. A `span::first(n)` or an index that runs past
the window and stays inside the storage behind it is invisible to ASan and is exactly what a
firmware image without hardening does silently. With the library checks it ends the test.

`test_frame_corpus` reads its cases from `test/net/frames/*.json` at run time,
so adding a case is dropping a file in a directory.

The suite is where behaviour that a device test can only observe indirectly
gets pinned down: retransmission timing, sequence arithmetic, lease expiry,
window scaling, reassembly.

**The long run** (`just net-long`, `tools/net_long_run.py`; not a ctest test): everything
that is too slow or needs the real clock, one step after the other - the suite itself, the
simulation over 500 seeds a cell, the live checks and the whole kernel matrix with its
kernel-to-kernel reference ([HostNode](HostNode.md)), the matrix once more through
`net_bridge`, every fuzz target for two minutes,
every mutant. A step that fails does not stop the next; `build/long_run/status.txt` gets a
line a step (name, verdict, seconds, the last line it said) and a verdict line, each step
its log beside it. Hours - for a night. The mutants change the source tree: `--lock FILE`
holds a lock for that step where something else builds from the tree.

### Every frame sent is judged

A test asks whether the stack answered; `WireCheck` (`test/net/WireCheck.hpp`) asks whether
the answer is a frame a host may send - for every frame, whatever the test was about. The
test links (`NullLink`, `ArenaLink`, `CorpusLink`) hand each frame they are given to
`requireWellFormed`, so the whole unit suite, every fuzz target built on those links and
`host_node` in a live run check the transmit side with no line per test: lengths that agree
with each other and with the frame, no byte behind the datagram, the IPv4, ICMP, UDP, TCP
and ICMPv6 checksums, sources a host may use (an IPv6 fragment's too), no destination of
0.0.0.0 or `::`, group addresses on their group hardware addresses, hop limit 255 on
neighbour discovery and 1 with a router alert on MLD, TCP options where they may appear. A
broken rule ends the process with the rule and the frame.

It is written from the RFCs and includes no header of the stack: a checker that asks the
code under test what a frame looks like cannot disagree with it. `test_wire_check` tests
the checker itself, on frames the Linux kernel sent (it must pass all of them) and on
those frames with one thing wrong each (it must name the rule). A link's `checkFrames`
switch is for a test that makes the stack send what no host may, and says why.

### Only the options the handshake agreed on

Whether a segment may carry a timestamp or a selective acknowledgement is not in the
segment: the two SYNs settled it. `OptionCheck` (`test/net/OptionCheck.hpp`) remembers. It
is shown every frame of one station, in both directions, keeps for each connection what the
two SYNs offered, and refuses a segment the station sends that

- lacks the timestamp option on a connection where both SYNs carried it (RFC 7323 section
  3.2: "MUST be sent in every non-<RST> segment"),
- carries one where they did not, or in a SYN-ACK that answers a SYN without it,
- carries SACK blocks to a peer whose SYN did not permit them (RFC 2018 section 4).

Every station of the simulation and `host_node` run it, so the kernel's settings - no SACK,
no timestamps - are judged by it as well. Two ends of our own that share a mistake here
would still transfer every byte: a wrongly used option is understood or ignored by the
other end. Like `WireCheck` it includes no header of the stack; a frame the station was
given is believed only when `WireCheck` finds nothing wrong with it, and a connection is
judged only once both of its SYNs were seen. `test_option_check` tests the check on frames
it builds octet by octet.

### Windows and acknowledgements, both directions

`FlowCheck` (`test/net/FlowCheck.hpp`) follows each TCP connection of one station from the
frames alone, both directions, and refuses what the station does against the RFCs:

- new data past the right edge of the window the peer offered (RFC 7323 section 2.4; a
  one-octet probe into a shut window allowed, RFC 9293 section 3.8.6.1), the peer's window
  followed by RFC 9293's rule (SND.WL1/SND.WL2) and by Linux's (`tcp_may_update_window`),
  the later edge of the two;
- its own window drawn back, the right edge to the left by a unit of its scale or more
  (RFC 9293 section 3.8.6, SHLD-14; RFC 7323 section 2.4);
- data sent again below what the peer acknowledged (RFC 6298 section 5; a keep-alive's
  octet excepted). An acknowledgement the station ignores is no finding by itself: when
  the next one covers it before anything is sent again, no frame shows it;
- an acknowledgement or SACK block over data it was never given in a segment it could take;
- a pure acknowledgement sent again with nothing new - acknowledgement, window, SACK blocks
  the same - and no segment of the peer's in between that may be answered so, a copy of its
  SYN one of them (RFC 5681 sections 2 and 3.2; RFC 9293 section 3.10.7.4 answers a segment
  the station cannot take, and no acknowledgement alone that it took);
- data it was given and did not acknowledge within 500 ms (RFC 9293 section 3.8.6.3,
  MUST-40), or data out of order, filling a gap, old, or into a shut window not
  acknowledged at once (RFC 5681 sections 3.2 and 4.2) - on the simulated wire within half
  the station's delayed-ACK time (`tcpDelayedAck`), or the delay and 10 ms where the
  connections share the link's ring and take turns. Data whose acknowledgement lies more
  than the largest window behind SND.UNA may be dropped (RFC 5961 section 5.2), its answer
  one of those section 7 limits: owed, unless one of them went out less than
  `tcpOutOfWindowAckInterval` before.

An answer waits with the packet while the station resolves its peer's hardware address
(RFC 1122 section 2.3.2.2, RFC 4861 section 7.2.2; Linux queues it while the entry is
incomplete): from a question asked of every station (an ARP request to the broadcast
address, a Neighbor Solicitation to a multicast address) until the answer - an ARP reply
from the peer to the address that asked, an Advertisement with its link-layer address to
that address or to all nodes, Solicited or not (RFC 4861 section 7.2.5) - or a segment the
station sends there; then it is owed at once. A question to the peer alone is the probe of
an address the station holds and sends with: it excuses nothing.

A station of the simulation, and `host_node`, shows what it sends as its stack makes it
(`StationFlow`, `test/net/StationFlow.hpp`, in front of the driver's staging ring): it is judged
by all the station was given before. That a frame made leaves too is `MadeFrames`' part, by the
ring's order and size and without a clock: one a later frame passes, one the empty ring no
longer has, and one that stays while the link refuses nothing for more passes than a full ring
takes to empty, are findings - not an older pure acknowledgement a newer one of its connection
took the place of (`TxStagingRing::supersede`), nor what the driver counts as dropped
(`stage_lost`, fault injection) or the stack (`staged_source_gone`). A segment parked while the station asks for its peer's hardware
address is handed on when the answer comes: the station's next segments to that peer, until it
is given one more, are judged by what it knew before it was parked. The stack takes an
acknowledgement from the right edge of its window, as Linux and BSD do
(`Tcp::acceptability`), and is held to it (`Bounds::takesAtEdge`): a peer that filled the
window acknowledges from there. RFC 9293's table 6 refuses it, so in a capture it counts for
nothing while the station has not acknowledged what filled the window. Nor does one count,
here or there, that comes with data sent again which ends before the last octet the station
was given: it may have acknowledged more than that data. And a run whose bytes
arrived and in which `FlowCheck` judged nothing (`FlowCheck::judged`) is a finding: it was not
shown what the station was given.

In a capture (`net_flow_judge`) a frame is seen as it leaves, and a link driver reads several
before it writes what the stack made of the first: there, what the station sends after a run of
frames it was given is judged by what it knew before that run. Each frame given may be answered once, one that only acknowledges and that the station took not
at all. An answer owed for data out of order stays owed into the next run until the
acknowledgement passes that data. One owed a segment the station refuses (older than TS.Recent,
not acceptable, a SYN again: RFC 7323 section 5.3, R1; RFC 9293 section 3.10.7.4) is counted by
itself and stays owed for as long as an answer may take: the acknowledgement of the data is no
answer to it. Linux too answers a pure ACK PAWS refuses with an acknowledgement of its own
(v6.12: tcp_validate_incoming, tcp_send_dupack) - behind a window update still in the driver's
ring, the same acknowledgement and window twice. So only an acknowledgement that says nothing
new is taken for that answer. A segment given is evidence when its checksums are right and it
is addressed to the station's hardware address; whether the station took it (RFC 9293's
acceptability at every RCV.NXT it can have, Linux's from its last acknowledgement, PAWS against
TS.Recent kept by RFC 7323's R3) decides what it may have learnt from it; one older than
TS.Recent tells it nothing, nor does a copy of a SYN the handshake had. A repeat the station
refused as old may set TS.Recent too (RFC 7323 section 4.3 (2) as written, appendix H (f)(1);
this stack's `Tcp::recordRepeat`): an acknowledgement behind such a repeat - older, overtaken
by it - counts against data sent again only where neither reading drops it, and its window only
where it moves the right edge on (R1 drops the segment whole); Last.ACK.sent there is the
station's own, which within a run may be ahead of the last acknowledgement on the wire. What a
station may have dropped for want of room or of a connection it is not held to: a gap is one in
front of data its last acknowledgement reported (SACK blocks), and nothing is owed before it
sent a segment that is no SYN; where the caller knows more - the simulation reads the station's
drop counters after every pass - `checkpoint()` and `excuse()` take back what was owed for the
frames it dropped since. Every station of the simulation runs it, and `host_node` (an
acknowledgement owed at once is given 200 ms there); `net_flow_judge` (`test/net_live`) judges
a capture with it, each end that sent TCP or the ends `--mac` names. `test_flow_check` tests it
on conversations it builds octet by octet, and judges captures given on its command line.

### How long a hardware address an ARP packet named is used

ARP has no checksum (RFC 826), and a reply to our question whose sender address the wire
changed is believed by every host - no check can refuse it. What a check can ask is when the
host stops using it. `NeighborCheck` (`test/net/NeighborCheck.hpp`) notes the sender hardware
address of every ARP packet a station receives that is no station's, and judges every frame
the station sends to such an address by the station's own traits, under RFC 4861 section 10's
names: with unreachability detection within ReachableTime of the packet, or within
DELAY_FIRST_PROBE_TIME + MAX_UNICAST_SOLICIT x RetransTimer of the first frame after that
(section 7.3.3) - 30 s, then 5 + 3 x 1 s; without it within the entry's lifetime (RFC 1122
section 2.3.2.1); each with a second's slack for the stack's upkeep. A name repeated starts
both clocks again. `Station::watchNeighbors(stations)` switches it on, with the stations' own
addresses exempt; `test_sim_addresses` watches every station. A flip that lands on another
station's address (`:10` to `:11`) is not judged: that would need the IP addresses. Neighbor
Discovery needs no such check: its options are under the ICMPv6 checksum (RFC 4861 sections
7.1.1, 7.1.2). Like `WireCheck` it includes no header of the stack; `test_neighbor_check`
tests it on frames it builds octet by octet. On a correct stack it never fires; its wiring
into the simulation is shown by a stack fault the run survives otherwise: a cache that probes
six times instead of three keeps 'everything' seed 31's router on a poisoned address past
the bound, with every visit exact (`test/net/mutants/test_sim_addresses.py`).

### Where the peer's sequence numbers lie, and which family it speaks

A test writes the peer's sequence numbers as small literals, so the stack was only ever
shown a peer in the lowest corner of the 32-bit space - and a window edge placed as if the
peer started at zero was wrong for every peer in the upper half without one test noticing.
`test/net/TcpPeerShift.hpp` moves the peer under the tests: `peerShift` is added to the
sequence number of every segment a suite builds and taken off every acknowledgement number
and SACK block it reads back, so the literals stay what they are. `forEachPeerShift` runs a
whole suite five times - at the start of the space, just below its middle, at the middle,
at three quarters, and so close to the end that a few kilobytes cross it; the stack's own
initial sequence numbers move with each round. Fifteen suites run this way.

`forEachPeerShiftAndFamily` adds three rounds over IPv6 for the suites written against
`test/net/TcpTestHelpers.hpp` (`test_tcp_active_open`, `test_tcp_transfer`): `inFamily`
names an address in the round's family, `meet` makes the peer a known neighbour in it. The
same segments then pass through the other pseudo-header, the other source selection and
the other segment size.

### A peer that answers

With neighbour unreachability detection on (the default) a neighbour that `meet` made known
is asked again once nothing has confirmed it for 30 s, and given up when three probes go
unanswered (RFC 4861 section 7.3.3). The test links answer nothing by default, so a test of
the give-up has a peer that is not there (`testTheWatchOutlivesTheDetection` in
`test_link_silence`). A longer test whose peer is there names the peer's address to the
link's responder instead of making the neighbour known again on every step:
`meetAnswering(link)` (TcpTestHelpers.hpp), or `link.neighbors.answerFor(address, mac)` -
`NeighborResponder` in `test/net/HostEnvironment.hpp`, which a test's own link can hold as
well (`LossBoard` in TcpLossBoard.hpp, the boards of `test_tcp_parked_lifetime`,
`test_host_services`, `test_dhcp_client`, `test_dhcpv6_client`). A link feeds it every frame
it takes (`look`) and hands its answers to the stack before the clock moves (`answer`). It
answers the stack's ARP requests and Neighbor Solicitations for that address - to everybody
or to the peer's own hardware address, the unicast probe - and nothing else: another
address, the other family, a frame to another hardware address, a reply, an advertisement,
an IPv6 duplicate address detection probe. `test_neighbor_responder` tests it, and the form
of its answers before the stack takes them (`waiting`): the stack would take a looser one.

Taken out again, the window-edge fix fails nine checks of other tests in the upper rounds -
none of them written for it.

### One frame in, one outcome

Every frame the stack counts in `frames_received` moves exactly one of its outcome counters
(`NetCountersT::outcomes()`): a drop with its reason - `frames_dropped_malformed`,
`_checksum`, `_not_for_us`, `_martian`, `_ethertype`, `ip_unknown_protocol`,
`ipv6_ext_headers_refused`, `ipv4_source_routed`, `fragments_dropped` - or the protocol
that took it: `arp_received`, `icmp_received`, `icmpv6_received`, `igmp_received`,
`udp_datagrams_received`, `udp_dropped_no_socket`, `tcp_segments_checked`,
`fragments_held`. Everything else counts what happened afterwards or what was sent.

The test links feed every frame through `receiveAccounted`, which ends the process when a
frame moved none of them (it was dropped somewhere that says nothing - on a device that is
the failure that looks like a peer sending nothing at all) or two (it was counted twice).
So the unit suite, the frame corpus and the frame-fed fuzz targets check it on each frame,
and `host_node` checks the totals at the end of a live run and reports
`net.frame_outcomes` beside `net.frames_received` on its admin port.

### Each log line once per event

A test that records a driver's lines (`test/net/LogCapture.hpp`) marks where an event begins
(`LogCapture::event()`: a reset, a link coming up) and asks `LogCapture::saidTwice()` for every
line said more than once since - same format, same arguments. One event handled twice says its
line twice, and on the host nothing else shows it: the shim drops every line a TU does not
record. `test_tc6_datapath` asks it of a bring-up (`testResetCompleteIsReadOnce`); a read of
STATUS0 sent again after the one that saw RESETC said "reset complete" twice for one reset.

### Fuzzing

See [Fuzzing.md](Fuzzing.md). The short version: the replay (ctest `net_fuzz_*`) is the build
gate, `just net-fuzz` is the search, and anything the search finds becomes a committed
regression input.

### Coverage

```sh
tools/net_coverage.sh                    # report
tools/net_coverage.sh --threshold 92 --driver-threshold 69   # fail below the floors (just net-coverage)
tools/net_coverage.sh --html             # and build/coverage/html/index.html
tools/net_coverage.sh --lines            # and, file by file, the lines NO run reaches
tools/net_coverage.sh --lines --fuzz --live   # ... with the fuzz seeds and a live run against the kernel counted in
tools/net_coverage.sh --unreached Tcp.hpp     # those lines of one file, as ranges
tools/net_coverage.sh --run-jobs 4            # four test programs at a time (default: one a core, as memory allows)
```

Measured over the `Net` headers only. The drivers are excluded because they
talk to hardware that does not exist on the host — a percentage over files that
are mostly register writes measures nothing.

**The floor is a ratchet.** Raise it when coverage rises; never lower it to turn
a red build green. That is a one-character diff, it is invisible in review, and
it is the single change that makes the check worthless.

Region coverage at the last measurement: **92.30 %** for the stack, floor 92; **69.29 %** for the link drivers
through their host models, floor 69 (the radio's `Cyw43Raw` reaches 30 % of its lines: its joined state has no
host model).

**The region report under-reports, and `--lines` is the one to read for "what is not reached".** The stack is
templates over its traits, and two tests with their own traits instantiate functions of one name with different
bodies; the region report merges all profiles first, and `llvm-cov` then drops the functions whose body does not
match the profile it finds under their name - some twenty thousand "functions have mismatched data". `--lines`
(`tools/net_coverage_lines.py`) reads every program with its own profile, where nothing can mismatch, and merges
the result: a line is reached when any program reached it. Two things it corrects for: a program that never
instantiates a function lists that function's comments and blank lines as unreached code (lines count only when
their text is code), and an existing tree is configured again first, so that tests added since are measured.

Over all tests, the fuzz seeds and a live run together, 89.5 % of the lines of stack and drivers are reached -
and what is not is short to read: the radio driver's joined state, the Linux openers (a TAP device needs
privilege), `NetTraits.hpp`'s compile-time sums, and in the engine itself (`Tcp.hpp`, 97 % of 1505 lines) the
branches of switches no test configuration turns off (no keepalive, no user timeout, no delayed ACK), a refused
SACK retransmission, and the pure ACK `resendOldest` sends when there is nothing to send again. One path it
showed had never run at all - the challenge ACK of a handshake that agreed on timestamps - has its test since.

Coverage is not correctness. Several of the bugs the device suites found were in
lines that were already covered — the tests executed them and asserted the
wrong thing, or asserted only that nothing crashed. See
[what a test should observe](#what-a-check-cannot-tell-you).

## What a frame costs: `just net-bench`

`test/net/net_bench.cpp` runs one stack against a scripted peer - a UDP datagram echoed (64
and 1472 octets), a TCP stream received, one sent, 1460 octets a segment - and counts the
instructions the processor executes in the stack for one frame of it (`perf_event_open`,
user mode only; the peer's frames are built before the count starts). A frame's cost is
its way in, what the application does with it, one fast service pass and its share of the
slow one: what a driver's poll does around a frame.

Counted, not timed: one binary gives the same number to an instruction or two on every
run, whatever the length of the run and whatever else the machine does. Between two BUILDS
it is less exact than that. The optimizer decides anew what to inline, and a change far from
a frame's path moves the numbers too: thirty lines of address checks moved the four runs by
30 to 73 instructions, and the "cost" of the loss recovery - whose code had not changed -
from +30 / +10 to +67 / +76. So a difference under about 2 % (some 70 instructions) between
two builds is no finding; one of 10 % is. It is a number of the host's instruction set and
of this compiler, not what a board executes.

```
$ just net-bench            (gcc -O3, x86-64, no library checks)
the stack as it is by default
udp echo, 64 octets          20000 frames     1988 instructions a frame
udp echo, 1472 octets        20000 frames     4240 instructions a frame
tcp in, 1460 octets          20000 frames     3477 instructions a frame
tcp out, 1460 octets         20000 frames     3084 instructions a frame
with RFC 8985's loss recovery (features.lossProbe)            ... 1992  4244  3544  3160
with neighbour unreachability detection (neighborReachability) ... 2015  4267  3499  3122
```

Those lines were taken while the detection was optional; it is on by default now, and the
third variant is `net_bench_no_reachability`, "without neighbour unreachability detection
(neighborReachability off)".

What that says about the two mechanisms: on a wire that loses nothing each costs a
frame less than the 2 % the instrument resolves. `net_bench` itself is a ctest test in
every tree - there only "every run completed" counts: each datagram echoed, each octet
received, each segment sent - and where the kernel lets no process count its instructions
it says so and still makes the runs.

## Live checks against the kernel

The stack also runs as a Linux process ([HostNode](HostNode.md)), and then the kernel's
own stack is its peer:

```sh
just net-live            # host_node in a private network namespace, live_smoke.py against it
```

No hardware and no privilege, but the real clock and a network namespace: a bench check,
not a ctest test. It is the one place on the host where what the stack *sends* is judged
by an implementation that is not itself - its first run found the UDP server report of
[Iperf](Iperf.md) unreadable by the current `iperf` client, which the unit test and the
fuzz oracle had both passed for as long as they read the layout out of the code.

## Device checks

Nothing above touches hardware, and nothing above can replace what does.

```sh
./scripts/devcheck.sh release_log      # flash, verify, and prove the image under test is the flashed one
./scripts/run_all.sh 192.0.2.65        # every device suite against one board
./scripts/run_all.sh 192.0.2.65 --only services,faults
```

Both live in the firmware repo. They need the board, the isolated test network,
and in the radio case a second board — so they cannot run in CI, and a green CI
run is not a substitute for `devcheck.sh`.

The failures they catch are the ones the host cannot see at all: SPI wedging
under RX-FIFO overrun, DMA starvation, throughput regressions from binary
layout, PHY bring-up, and anything whose symptom is *timing*.

## The clock is injectable on the HOST, and must not be on the device

`FuzzClock::advance()` is what makes sixteen of the unit tests possible: DNS TTLs, DHCP renewal
and expiry, fragment reassembly deadlines, ICMP path-MTU ageing, SLAAC lifetimes, PTP intervals,
rate-limit windows, TCP retransmission, and `FIN_WAIT2` and `TIME_WAIT` reclaim. Time is free there and nothing else is watching it.

**Do not reach for the same trick on the device.** It looks attractive for the same reasons and
it does not work, for a specific and checkable reason: the bus and the protocols share one clock,
and their timescales differ by five orders of magnitude. the CYW43 `PioSpi` transport waits on a **20 ms**
deadline; `txStallTimeout` is **2 s** and answers with a full chip restart and rejoin. Any
injected jump big enough to age a protocol timer trips the first and probably the second,
restarting the chip and destroying the very state the test was ageing.

Nor is it needed. The reasons it seemed necessary do not survive checking:

- **Counter wraparound is not a risk.** The systick clock is a signed 64-bit count at the core
  clock rate, and its overrun counter is sized from the minimum overrun time the application
  asks for - which this project sets to **15 years**.
- **Every device-side timer is short enough to test in real time:** `arpEntryTtl` 60 s,
  `tcpTimeWait` 10 s, `tcpFinWait2` 60 s, `tcpKeepaliveIdle` 30 s.
- **The long timers belong to the peer,** and a test controls them by being the peer: the DHCP
  lease (`net_dhcp_client.py` grants 60 s), DNS TTLs, SLAAC lifetimes in a Router Advertisement,
  PTP intervals.
- **The one device-side timer a peer cannot shorten** - a lease already granted - is reachable
  through fault injection instead, which is what `fault dhcp_expire` is for.

So the rule is: advance the clock on the host; shorten the peer's timers on the device; and where
neither reaches, add a `FaultKind` rather than a clock.

## What a check cannot tell you

- **A green fuzz run** means nothing was found in the time given. It is not
  evidence that nothing is there. Only `--replay` failing is a hard fact.
- **Coverage** counts executed regions, not checked behaviour. A test that runs
  a function and asserts it did not crash covers it fully and proves almost
  nothing. Twenty-one tests in this suite once passed while measuring nothing,
  because they reported numbers without judging them.
- **A passing host suite** says nothing about the driver, the bus, or timing.
  The stack above the driver is what runs on the host.
- **`check_docs.py`** cannot tell that a document is *correct*, only that the
  names in it exist. It catches renames that landed everywhere except the prose,
  which is what actually happens.

The discipline that has found the most bugs here is none of the above: it is
**mutation testing** — revert a guard, and confirm that exactly the intended
check fails. A test that still passes with the code it covers deleted is not a
test. See [Fuzzing.md](Fuzzing.md) and the notes in individual test files.

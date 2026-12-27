# HostNode: the stack as a Linux process

## Purpose

`Kvasir::Linux::FdLink` (`drivers/Linux/FdLink.hpp`) is a link driver over a file
descriptor that carries whole Ethernet frames, and `drivers/Linux/Open.hpp` opens such a
descriptor on Linux. With them the stack runs as an ordinary process: the kernel's own
stack, or a whole real network, is its peer, and every tool that speaks to a host speaks to
it - `ping`, `iperf`, `curl`, a browser, a capture.

It is the fifth link driver beside `W5500Raw`, `Tc6Raw`, `Ch390Raw` and `Cyw43Raw`, with the
same application API, and it needs no chip: only the C++ standard library and POSIX
(target `kvasir::net`).

`test/net_live/host_node.cpp` is the example: a `Node` on `FdLink` with a few services,
built with the test suite so that it cannot rot.

## What it shows

- A firmware's `main` works unchanged on a process: `Node`, services, one `ServiceGroup`,
  a loop. The loop waits in `FdLink::wait` between passes; it never spins.
- The stack against an implementation that is not itself: address resolution, neighbour
  discovery, SLAAC, the DHCP client, fragmentation both ways, TCP and UDP in both
  families, mDNS, the admin port.
- Sanitizers on real traffic: `host_node` is built with the test suite's checks
  (AddressSanitizer, UndefinedBehaviorSanitizer and the standard library's bounds checks
  with clang), so a run against a real peer is a sanitizer run too.
- Every frame sent is judged: the node runs `WireCheck` (see [Testing](Testing.md)) on its
  own frames through the link's `observer`. A frame no host may send is reported on the
  standard error and makes the exit status 4. So is a segment that uses a TCP option the
  connection's two SYNs did not agree on: `OptionCheck` is shown both directions. And
  `FlowCheck`: data past the peer's window, a window drawn back, a repeated pure
  acknowledgement, data sent again below the peer's acknowledgement, an acknowledgement owed
  and not made (at once: within 200 ms here, a process on a busy machine is not always
  scheduled sooner). That one is shown each frame as the stack makes it, before it waits in
  the driver's staging ring, and `MadeFrames` that every one of them reaches the descriptor.

## Key types / API

```cpp
#include "kvasir/Net/drivers/Linux/FdLink.hpp"
#include "kvasir/Net/drivers/Linux/Open.hpp"

using Eth = Kvasir::Linux::FdLink<std::chrono::steady_clock, Config>;

auto tap = Kvasir::Linux::openTap("tap0");          // or openMacvtap, openPacket, adopt
auto key = Kvasir::Linux::randomKey();
static Kvasir::Net::Node<Eth> node{{.hostname = Config::hostname}, *key};
node.eth().attach(tap->get());                      // the link is up

while(true) {
    auto const tick = group.poll();
    (void)node.eth().wait(std::chrono::milliseconds{1});
}
```

| | |
|---|---|
| `FdLink<Clock, Config, DriverTraits>` | the driver. `attach(descriptor, mac)` brings the link up, `detach()` takes it down and gives the descriptor back, `poll()` is one pass (never blocks), `wait(timeout)` sleeps until the descriptor can be read or a staged frame written |
| `DefaultTraits`, `PosixIo` | the driver's traits: frames a pass each way (16), the slow service's period (4 ms), and `Io` - what a read and a write of the descriptor are. `PosixIo` is the kernel's `read()` and `write()`; a simulation gives its traits another one with the same contract and no system call ([Simulation](Simulation.md)) |
| `FdLink::observer` | a `FunctionRef` shown every frame read and written, as the wire carried it (`Direction::in`, `Direction::out`): a capture file or a checker |
| `FdLink::Health` | `frames_read`, `frames_written`, `stage_drops`, `injected_drops`, `rx_injected_drops`, `rx_oversize`, `rx_runts`, `rx_copied`, `tx_refused`, `descriptor_failures`, `stage_lost` |
| `openTap(name)` | a TAP device: the kernel's stack is the peer |
| `openMacvtap(interface)` | a macvtap interface: the process is a host of its own on a real network (`hardwareAddressOf` gives the address its frames must carry) |
| `openPacket(interface)` | a packet socket: every frame of an interface (needs `CAP_NET_RAW`) |
| `adopt(descriptor)` | a descriptor a parent opened and handed over |
| `Descriptor`, `OpenError`, `Opened` | a descriptor that closes itself; the step that failed and the system's reason |
| `randomKey()` | a `SecretKey` from the kernel's random numbers |

The clock is `std::chrono::steady_clock` as it is; it models `ClockLike`.

## How it works

One frame per `read`, one per `write`, no frame check sequence, nothing in front of the
Ethernet header: a TAP device, a macvtap device with its virtio header switched off, a
packet socket and a datagram socket pair all behave like that.

- **Receive.** A pass reads up to `receiveBatchFrames` frames, each into a pool packet
  (the zero-copy path: a datagram stays in that packet up to the application). When the
  pool has no packet the frame is still read, into a scratch buffer, and parsed in place:
  the frame that frees pool packets may be the next one. A read asks for one byte more
  than the link carries, so a longer frame is counted (`rx_oversize`) and not handed up
  cut to size.
- **Transmit.** Frames go through a `TxStagingRing`. A descriptor whose queue is full says
  "try again"; the frame stays staged and leaves, in order, on a later pass
  (`tx_refused`). A full ring refuses the frame to the stack, as every driver does
  (`stage_drops`).
- **Failure.** A read or write the descriptor refuses for good, or a read of length zero,
  takes the link down (`descriptor_failures`, `NetStack::onLinkLost`). The application
  attaches a descriptor again when it has one; `host_node` asks once a second.
- **No privilege.** The driver never opens, configures or closes a descriptor. Whoever
  created the device gives it to the user (`ip tuntap add dev tap0 mode tap user <name>`)
  or hands the descriptor over (`--fd`).

## Running it

`test/net_live/net_ns.py` gives `host_node` a network of its own - a private user and
network namespace with a TAP device, optionally dnsmasq for a lease, router advertisements,
a DHCPv6 range of four addresses and DNS - and runs a command against it. Nothing on the
host changes and no privilege is needed:

```sh
just net-live            # both programs against live_smoke.py
python3 -B test/net_live/net_ns.py --node build/clang/net_live/host_node --dhcp -- \
    ping -c 3 {ip4}
```

`live_smoke.py` is the first suite: echo requests small and fragmented in both families,
20 MiB hashed through the TCP echo in each family, one-byte writes, connections in sequence
and in parallel, UDP echo up to 8000 bytes, `iperf` over TCP and UDP (the server's report
as the client prints it), mDNS, the admin port, the interface going down and coming back.
A failing node (a sanitizer report, a frame `WireCheck` refuses, outcome counters that do
not add up, an exit, a non-zero status) fails the run whatever the suite said.

The run with dnsmasq has one case more, `dhcpv6-address-after-declines`: with `--held6` the
namespace's own end holds three of the four addresses dnsmasq has to give. The node is
assigned one of them, probes for it, hears the kernel answer, declines, and ends up with
the one that is free (`ipv6_dhcp` in its `status`, `net.dhcpv6_declines_sent` in its
`metrics`) - RFC 8415 section 18.2.10.1 against a server and a holder that share no code
with the stack ([Dhcpv6Client](Dhcpv6Client.md)). dnsmasq answers a Decline late when it
is busy probing an IPv4 address of its own (three seconds): the Decline is then seen two or
three times on the wire, at the intervals RFC 8415 section 18.2.8 gives.

The run without dnsmasq has `neighbour-probed-not-lost`: forty-five seconds of echo requests,
one a second, and nothing else - nothing that confirms the kernel to the node from above.
After thirty seconds the neighbour is stale, five seconds after the next reply the node asks
it by a unicast ARP request, the kernel answers: 45 of 45 echo requests answered, one probe,
no neighbour given up ([NeighborCache](NeighborCache.md); `neighborReachability` is on by
default).

And `resolve-over-tcp`: dnsmasq has two names with more addresses than a datagram of the
1232 octets the node announces holds - `big.kernel.test` with eighty, `huge.kernel.test`
with a hundred and twenty. It answers each "truncated", the node asks again on a connection
(RFC 7766), and both resolve; the second answer does not fit the packet the node reads a
reply into and is used as far as it was read ([Dns](Dns.md)).

`just net-live` then runs the suite once more, small and captured (`--pcap`), and hands the
capture to `tools/net_pcap_judge.py`: tshark, with checksum validation and TCP analysis on,
must accept every frame the node sent - none malformed, none with a bad checksum, none with
an expert item of severity "error". Wireshark's dissectors share nothing with the stack. The
judge also prints, per direction, what the TCP analysis saw (retransmissions, duplicate
ACKs, zero windows, resets): numbers to compare a change by, not a verdict. A second verdict
is on the node's answers: a zero-window probe or keep-alive of the peer (as Wireshark's TCP
analysis marks them) with no segment of the node on the same TCP stream within 200 ms is
refused - RFC 9293 3.8.6.1 and 3.10.7.4: a segment the receiver may not accept is
answered by an ACK, with the window closed too. A probe of no octet less than 500 ms after the
node answered the last such probe on the stream is exempt (only that answer is rate limited,
`tcpOutOfWindowAckInterval`; the answer to an octet never is), and so is a probe in the
capture's last 200 ms. `--self-test` (ctest `net_pcap_judge_self_test`)
judges captures it writes itself, probes left unanswered among them.

These runs need the real clock and a network namespace, so they are bench checks and not
ctest tests. What ctest runs is `test/net/test_fd_link.cpp`: the driver over a socket pair
with the manual clock - frames in and out, a full descriptor, a lost one, injected drops,
the observer.

## Programs of this machine through the stack

`host_node --socks5 <port>` opens a SOCKS5 front (`test/net_live/SocksFront.hpp`; RFC 1928,
CONNECT, no authentication) on the loopback address. Each session a program opens there
becomes one connection the stack opens, by address or by a name the stack's own resolver
looks up, and the bytes are carried across in both directions, half-closes included:

```sh
curl --proxy socks5h://127.0.0.1:1080 https://example.org/      # the name goes to the stack too
```

So an ordinary program - curl, a browser, a package manager - fetches through this stack's
TCP from whatever servers it names. What goes through is not looked at; with TLS, one byte
wrong, lost or doubled fails the check at the program that asked. `live_smoke.py --socks`
has the cases (downloads in both families and by name, an upload closed from the client's
side, a refused port, six at once, curl), run by `just net-live` on the namespace's own
loopback. The admin command `socks` reports what went through.

A request the stack has no room for right now - every lookup its resolver runs at once is
running, or every connection is in use - is not refused: it waits and is made again, for as
long as a handshake may take. The front switches Nagle off on both of its sides (the
program's kernel socket and the stack's stream): what it relays is already somebody's
finished write.

`test/net_live/workloads/fetch.py --socks 127.0.0.1:1080 --urls <list>` fetches a list of
URLs both ways - directly and through the front - and compares status and bytes
(`--parallel 1,8`: a pass one at a time, a pass eight at once; `--only stack` or
`--only direct`: one way and no comparison, for a capture of that side alone - the kernel's
own TCP on the same list is the baseline `tools/net_pcap_judge.py`'s table is read against).

## A bad wire, and the kernel set differently

`host_node --impair-in SPEC --impair-out SPEC [--impair-seed N]` puts the simulation's wire
([Simulation](Simulation.md)) between the stack and the device: what the node receives and
what it sends each go through an impairment - `loss=1%`, `corrupt=0.5%`, `dup=2%`,
`reorder=10%,hold=3ms`, `delay=20ms,jitter=5ms`, `rate=10mbit,queue=32`, `largest=1294`, any
of them, comma-separated. The seed decides which frames; the same seed is the same
decisions. At its end the node says what the wire did. (The device is not asked for again
when it goes away while a bad wire is in place.)

`net_ns.py --sysctl net.ipv4.tcp_sack=0` sets the namespace's kernel before the node starts.
The two together are `test/net_live/live_matrix.py` (`just net-matrix`, `--full` for the
whole cross product): the kernel's TCP with CUBIC, without SACK, without timestamps, without
window scaling, without both, with ECN asked for, without DSACK, with reno, with an MTU of
1280 - each against a clean wire, 1 % and 5 % loss, reordering, duplicates, damaged frames,
delay with jitter and a slow queue. Every cell is a run of its own: a megabyte echoed over
IPv4 and over IPv6 has to come back identical, the node must report nothing (sanitizers,
`WireCheck`, `OptionCheck`, its accounting), and the table gives the seconds and what the
node counted. On the clean wire none of the node's repair counters may move - no
retransmission of any kind (on a node with RFC 8985's loss recovery, no tail loss probe and
no hole sent a second time either), no duplicate acknowledgement, no segment it has already:
nothing was lost, so nothing was there to send again. (A FIN that waited for the acknowledgement of the last data showed in
exactly this way, as one or two retransmission timeouts a cell on a wire without loss.)
An independent implementation on the other side, under conditions the namespace alone never
produces.

Every row but BBR's pins CUBIC (`net.ipv4.tcp_congestion_control=cubic`): a namespace starts
with the host's congestion control (Linux's `tcp_sk_init`, `net/ipv4/tcp_ipv4.c`), so a host
whose default is BBR would otherwise move every row against the numbers kept before. The
BBR row runs where `tcp_bbr` is loaded, on the clean wire, at 1 % loss and on the loads.

The loads, last, with CUBIC and with BBR: eight echoes at once with 9 % loss on the way in
(the node's out-of-order table under pressure); a slow kernel reader - the node's checked
stream (port 8082) read 1 KiB every 10 ms through a 4 KiB receive buffer while 5 % of what
the kernel sends is lost, its window updates among it, checked octet by octet and failed
when nothing arrives for `--patience` seconds; and admin port churn - eight admin sessions
a second for six seconds, each closed by the node first, with echoes beside it and one after
it: every session answered, every echo whole and no connection refused, or the pool kept
what it had released.

A verdict that cannot fail proves nothing, so every matrix begins with its own check
(`SELF_TESTS`, with CUBIC): a wire that doubles every frame both ways
(`dup=100%`), judged as the clean one. Nothing is lost on it, yet the node gets every
segment and acknowledgement twice, and so does the kernel. The cell must fail, and by the
node's repair counters - the kernel's rules (below) alone do not count: they would hide a
blind verdict - with both echoes identical, every frame accounted for and the node
silent. Its line then ends `failed as it must:` and what caught it. If it passes, the
line says the clean verdict is blind and the matrix fails, whatever the other cells say;
if it fails for another reason, it has proven nothing and fails the matrix too.
Behind it one cell for each broken node (`BROKEN_NODES`): the honest node with one fault made
on its wire (`net_bridge --b-fault`, below), which has to move the kernel's counters it stands
for - each of them a rule of the clean wire - or the line says which rule is blind. Whether
its echo comes back is not asked: a connection reset in its middle does not.
`--only self-test` runs them alone, in about a minute (`--only doubled` the first); any other
`--only` that keeps a clean cell keeps them as well (`--only clean`), one that keeps none
leaves them out (`--only "at once"`). `live_matrix.py --self-test` (the ctest
`live_matrix_self_test`) judges the verdict and the order of the cells against made-up
results, without a network. `test/net/mutants/live_matrix.py` holds the blind verdicts
they have to catch, for the live cell and for the self-test without a network.

Beside its echoes every cell sends the node four datagrams (to its UDP echo) and two pings in
each family: what the kernel's UDP and ICMP counters judge. On a clean wire each must be
answered.

`host_node_static_probe` is the static node with RFC 8985's loss recovery switched on
(`features.lossProbe`, [Tcp](Tcp.md)); the matrix with `--node` naming it shows what the
switch is worth against the kernel.

`--reference` runs every cell a second time with the kernel on both ends - a second
namespace with the node's services in its place (echo, checked source, admin port; its
congestion control CUBIC in every row, not the host's), a veth pair between the two, netem
on both of its ends for the wire - and prints its seconds and the kernel's own retransmission
counters beside the node's. That is the yardstick for loss recovery: at 5 % loss the
megabyte takes the node six to eight seconds and sixty retransmission timeouts where two
kernels need a tenth of a second and none, and with 50 ms of delay and 10 ms of jitter -
nothing lost, frames out of order - seven seconds against 0.8. netem is not the
simulation's wire to the frame, so the column is no part of a cell's verdict. Both ends of
the reference are kept on one processor (a sender that moves between two has its packets
queued on both, and they arrive out of order on a wire that lost nothing), and the
neighbours are resolved before the clock starts, as they are for the node.

## What the kernel counted, and the node at a board's size

The node's own counters cannot see what its peer had to do: a retransmission timeout of
the kernel, a selective acknowledgement it saw taken back. The kernel counts those itself,
per network namespace, and `net_ns.py` reads them around the command - only the command:
the node's start and the pings before it are not what a run is judged by. The last line
on its standard error is then

```
net_ns: kernel counted {"TcpExt.TCPSACKReneging": 3, ...}
```

every counter of the namespace's `/proc/net/snmp`, `/proc/net/netstat` and
`/proc/net/snmp6` that moved, as `Group.Name` and the difference (a gauge such as
`Tcp.CurrEstab` too), JSON, `{}` when nothing moved. The line is missing when the command
never ran - the node did not come up. `live_matrix.py` takes it into each cell's result;
the kernel against itself (`--reference`) is read the same way, on its client's end.

`host_node_static_small` is the static node at a board's size (`HOST_NODE_SMALL`): 16 KiB
windows, five receive chunks, eight out-of-order blocks for every connection together, an
arena of 32 blocks of 1024 octets (one reserved for each of eight connections, a floor of
four), 32 packets with two large slots, a staging ring of twelve frames - and RFC 8985's
loss recovery (`features.lossProbe`), as the boards it stands for have it. Against it the
kernel runs into what a board runs out of. What the size alone does shows against
`host_node_static_probe`, which has the loss recovery and the roomy sizes; against
`host_node_static` the two differences are mixed. `just net-matrix-small` builds it and
`net_bridge` and runs the matrix with it (arguments as for `just net-matrix`).

`host_node_w5500` and `host_node_ch390` are the static node as a wired board's device: the
stack sized as the board's (`ChipSizing` in `test/net/SimChips.hpp`) and, in front of its
link, the chip's bus and ring (`DeviceTime.hpp`, [Simulation](Simulation.md)) on the wall
clock - a pass runs only when the bus is free, the next as soon as it is again, what it
staged before the pass goes out first and the pass stops at the chip's budget, what it
writes leaves after its bus time, and a loop that wakes late goes on from where the bus
was free (up to a millisecond). Port 8081 takes and drops what arrives, 8082 sends the
checked stream (2039 octets of xorshift32, as the boards' source), 8080 echoes: the boards'
own load scripts run against it unchanged, with Linux as the sender. `host_node_tc6` is the same
for a 10BASE-T1S board (`T1sSizing`): its bus, its receive buffer of two frames, and one
half-duplex segment that the node's frames and the kernel's share. At its end it says
the frames its ring dropped, how long its bus was busy, and what its loop did: frames sent
before a pass read (not in the link's written count), frames that waited for the one
before, frames left to the next pass, chains cut at 1 ms as the drivers count them - also
`drv.chain_cuts` of its `metrics`, under the name a board's driver reports it.

`LOADS` are the cells beyond one echo over a wire that is the same both ways, in every
matrix, with the kernel as it is: `8 at once, 9 % loss in` runs eight echoes (each of
`--megabytes`) at once in each family over a wire that loses 9 % of what goes into the node
and nothing that comes out of it - eight connections sharing the out-of-order table, the
node's receiver under pressure and not its sender. The seconds are until the last of the
eight ended. `--only TEXT` runs the cells whose kernel setting or wire contains TEXT, so
`--only "at once"` runs this one alone.

`--record FILE` appends one line of JSON a cell: `kernel` and `wire` (their names),
`node` (the cell's result: `identical`, `seconds`, `accounted`, the node's `counters`,
`kernel` - what its peer counted - and `trouble` when there was any),
`must_fail_as_clean` (a self-test's cell), and `reference` (the kernel-to-kernel run's
result with `--reference`; `null` without it, and for a self-test's cell). The kernel's
rules are drawn from these.

The node holds itself to one promise the kernel would otherwise be the only one to see.
`OptionCheck`, which `host_node` runs on every frame of the link, keeps each range the
node reported in a SACK block, per connection (at most 64, the oldest forgotten); an
acknowledgement the node sends that stops at or inside such a range is reneging (RFC 2018
section 8 allows it; this stack promises never to: [Tcp](Tcp.md)) - but for the one
bound on that promise: once the node has acknowledged a point inside data it was sent
(it holds the octet there back while the reported data behind does not fit) and the
peer sends that octet again, the acknowledgement may stop inside reported data until it
has passed every range reported by then (RFC 6675 section 5.1, `tcp_rx_hold_abandoned`).
It is reported like
every `WireCheck` finding - a `WireCheck:` line with the rule and the frame (not again
while the same rule repeats), each one counted, the exit status 4 - so the run fails in
the node itself, where the kernel would count `TcpExt.TCPSACKReneging`. A range is
forgotten once an acknowledgement covers it.

`KERNEL_RULES` in `live_matrix.py` is the matrix's table of those kernel counters: a
counter, what it means, and the wires it is judged on. One that moves in a node's cell on
such a wire fails the cell; a self-test cell is judged by the clean wire's rules. It holds
the counters that the kernel against itself kept at zero on a wire in `--full --reference
--record` runs of both nodes - a counter that moves in both is the wire's, one that moves
only against the node is the node's - and that a broken node (`BROKEN_NODES`) makes move:
28 of them, from bad checksums and headers in IP, ICMP, UDP and TCP over resets, stray
segments, old timestamps and data beyond the window to false selective acknowledgements.
All are judged on the clean wire, and a rule whose broken node needs a load (data beyond the
window: only a slow reader's window shuts) on the wire of that load too. A wire that moves a
counter by itself is left out of its rule (damage, for checksums; loss, for what a repair
moves), and so is one where a node still moves it: reneging is judged everywhere but on
the load cell of eight echoes, where the hold-back gives in. (On that cell the kernel
against itself discards SACK blocks and D-SACKs too: those two are no rule there either.)
What a node does with good reason is taken off
first (`HONEST`): the probe of a shut window is an octet beyond it, and the kernel counts it
as that. The table says which counters are no rule and why. `KERNEL_RULES_FROM` names the
records.

A new rule needs its broken node: an entry of `BROKEN_NODES` with the fault of `net_bridge`
that moves it (`live_matrix.py --self-test` fails without one). A counter this kernel does
not have leaves its broken node out, and the matrix says so.

## The stack's resolver, asked from outside

The admin command `resolve NAME [6]` looks one name up with the stack's own `DnsClient` (an
AAAA record with `6`) - a name in `.local.` with its mDNS querier (`mdnsResolver()`, four at
once; RFC 6762 section 3). The first call starts the lookup and says `state pending`; the same
command again says how it stands; the call that reports the end - `resolved` with the
`address`, `notFound`, `noData`, `truncated`, `failed`, `timedOut` - lets the lookup go.
`busy`: all six lookups the command runs at once are running. `badName`: no domain name.

`test/net_live/workloads/resolve.py --admin <node>:8083 --names <list>` asks every name of a
list of the stack and of this machine (`getaddrinfo`), for both families, and compares what
there is to find: `resolved` against "this machine has an address of that family",
`notFound` / `noData` against "none". Truncated answers - names the stack cannot reach
without DNS over TCP - are counted and listed apart. It keeps under the admin port's ten
sessions a second by itself (`--rate`). `live_smoke.py --name` has the same command as a
case against the namespace's dnsmasq: an address, a NODATA, a name error, a non-name.

## The bad wire as a process of its own: `net_bridge`

`host_node --impair-in/--impair-out` needs the node. `test/net_live/net_bridge.cpp` is the
same wire without it, between two descriptors that carry whole Ethernet frames:

```sh
net_bridge --a tap:tap0 --b fd:5 --a-to-b loss=1% --b-to-a loss=1%,delay=5ms --seed 7
```

An end is `tap:NAME`, `macvtap:NAME`, `packet:INTERFACE` or `fd:N`; `--a-to-b` is the wire
for what a sends, `--b-to-a` for what b sends, in the words above (`ImpairmentText.hpp`: a
text that says anything else is refused - a wire that is not the one asked for would be
worse than none). `--pcap FILE` keeps every frame as it arrives at the far end. Stopped, it
says per direction how many frames there were and what became of them, the last number
being frames the far end's queue did not take.

`--pcap-offered FILE` keeps every frame as it was OFFERED to the wire, before the wire
decided, in a pcapng file with one interface a direction (`a` for what a sent, `b` for what
b sent) and the frame's fate as its comment: `passed`, `dropped`, `queue-dropped`,
`too-long`, `corrupted`, `duplicated`, `delayed` (two together: `corrupted,duplicated`), and
`, unselected` behind a frame the selector below left alone. A frame the wire lost is in
this file and in no other: the arrivals of `--pcap` cannot show what never arrived. Read it
with `tshark -r FILE -Y 'frame.comment contains "dropped"'`.

`--a-to-b-only KINDS` and `--b-to-a-only KINDS` let that direction's wire spoil only frames
of these kinds and pass every other frame untouched: `syn`, `fin`, `rst`, `data`, `ack` (a
pure acknowledgement), `dup-ack` (one that repeats the last acknowledgement and window of
its connection, RFC 5681 section 2), `window-update` (the same acknowledgement with another
window), `tcp`, `other`, comma-separated. A frame of another kind still takes the wire's
draws, so the frames of the chosen kind meet the same fates on the same seed as without the
selector. `--a-to-b loss=100% --a-to-b-only window-update` loses every window update the
kernel sends and nothing else: the shape of a lost update, on every seed.

`--b-fault NAME` makes b a broken station (`test/net/NodeFault.hpp`): an honest one with one
fault made in what it sends, before the wire, its lengths and checksums right again - the fault
is what its name says and nothing else. Once a connection, when b has sent 64 KiB on it:

| fault | what b sends |
|---|---|
| `ip4-header`, `ip6-header` | a wrong IPv4 header checksum; an IPv6 header of version 5 |
| `tcp-checksum` | a wrong TCP checksum |
| `syn-again` | a SYN on the open connection, twice |
| `stray-ack` | an acknowledgement whose sequence number is a megabyte old, twice |
| `old-stamp` | an acknowledgement whose timestamp is 2^20 ticks old, twice |
| `reset` | a RST where data was due |
| `data-twice`, `data-twice-ahead` | a segment twice; a segment twice, ahead of the one before it |
| `sack-beyond` | a SACK block for data nobody has sent |
| `false-dsack` | a D-SACK for data that came once |
| `old-dsack` | a hole in what it was sent, SACK blocks behind it, then a D-SACK from before the hole |
| `late-dsack` | the same hole, and at 128 KiB, when it is long filled, a D-SACK for data that came once |
| `renege` | the same hole; then it is filled, and for 100 ms nothing is said of what was behind it |
| `window-shut` | a window of zero for a second |

`wrong-echo` (a SYN-ACK that echoes another timestamp), `refuse` (a RST for the first SYN of each
family), `old-stamp-at-end` (the FIN again, its timestamp old) and `one-more` (an octet too many,
on the FIN, 200 ms late) are done at a connection's ends; `udp-checksum` and `icmp-checksum` spoil
every second datagram and echo reply; `window-ignored` tells b that its peer's window is open,
whatever it is. Stopped, the bridge says how often the fault was done.

**What it shows:** the station at either end is whatever is there. `net_ns.py --bridge
PATH` puts it between the kernel's device and the node (the node then has one end of a pair
of sockets), and `just net-matrix --through-bridge` runs every cell that way: the clean
cells prove the bridge changes nothing (no repair counter of the node may move), the others
are the same wires as before, from outside. `net_ns.py --bridge PATH --device tap:NAME` or
`--device macvtap:NAME` has no node at all: the far end is a device of this machine, opened
before the namespace is entered, and the peer is what is behind it - with `tools/
net_host_link.sh up wire` a board on a cable, tested on the wires and from the seeds the
node is tested on. `--address4` is this end's address on the peer's network, `--peer4` and
`--peer6` where the peer is.

**Expected output** (the end of `net_ns.py --node host_node_static --bridge net_bridge --
ping -c 5 {ip4}`):

```
net_ns: node:
  host_node: stopped; 15 frames read, 28 written, at most 4 of 64 staged at once, 0 descriptor failures, 0 segments judged, 0 frames WireCheck refused
net_ns: bridge:
  net_bridge: a to b: 15 frames, 0 lost, 0 doubled, 0 damaged, 0 held back, 0 dropped by the queue, 0 too long, 0 the far end did not take
  net_bridge: b to a: 28 frames, 0 lost, 0 doubled, 0 damaged, 0 held back, 0 dropped by the queue, 0 too long, 0 the far end did not take
```

Its pieces - the text, the kinds and the selector, the capture of what was offered, the faults
of a broken station, and a wire between two descriptors that are somebody else's - are tested without a network and
without the real clock (`test_wire_bridge`).

## A place on a real network

In the namespace the far end is always this machine's kernel. `tools/net_host_link.sh` -
the one step that needs root - gives the node a place on a real network; the node itself
stays an ordinary user's process.

```sh
sudo tools/net_host_link.sh up nat kvnet0 "$USER" 192.0.2.1/24 eth0    # behind this machine
build/clang/net_live/host_node_static --tap kvnet0 --dns <a resolver> --socks5 1080
sudo tools/net_host_link.sh down kvnet0

sudo tools/net_host_link.sh up lan kvmac0 "$USER" eth0                 # a host of its own on eth0's network
build/clang/net_live/host_node --macvtap kvmac0 --socks5 1080
sudo tools/net_host_link.sh down kvmac0

sudo tools/net_host_link.sh up wire kvwire0 "$USER" eth1               # the cable at eth1, for net_bridge
python3 -B test/net_live/net_ns.py --bridge build/clang/net_live/net_bridge --device macvtap:kvwire0 \
    --address4 <this end>/24 --peer4 <the board> --bridge-arg=--a-to-b --bridge-arg=loss=1% -- <a test> {ip4}
sudo tools/net_host_link.sh down kvwire0

sudo tools/net_host_link.sh up avahi kvmdns0 "$USER" <pid> tap0       # avahi in a cell's namespace
DBUS_SYSTEM_BUS_ADDRESS=unix:path=/run/net_host_link_avahi/kvmdns0/dbus/system_bus_socket avahi-browse -art
sudo tools/net_host_link.sh down kvmdns0

sudo tools/net_host_link.sh metrics-flush 192.0.2.65                  # forget the RTT cached for a peer
```

| mode | what the script does | what the node is |
|---|---|---|
| `nat` | a TAP device for the user, an address on this machine's end, one nftables table that masquerades the subnet out of the named interface (and the same two accept rules where another firewall's forward chain drops by default) | behind this machine: it reaches what the machine reaches, nothing reaches it |
| `lan` | a macvtap interface on the named one, its device node for the user | a host of that network, with its own hardware address and a lease from that network's DHCP server |
| `avahi` | names a cell's network namespace, starts D-Bus and avahi-daemon of their own in it | none (below) |
| `wire` | a macvtap interface in passthru mode on the named one, its device node for the user | none: every frame of that cable, both ways, for `net_bridge`. What the cable's peer sends to this machine arrives there and no longer at this machine's own stack on the interface; broadcasts and multicasts arrive at both, so the namespace's end takes the interface's hardware address. A TCP connection this machine holds through the interface would hear nothing any more: with one open the link is refused and the connections are listed, `--cut-connections` takes it up all the same |

`avahi` gives a `net_ns.py` cell a foreign mDNS responder beside the node. It names the
network namespace of a process of the user's (`ip netns attach`; never this machine's own)
and starts in it a D-Bus system bus and avahi-daemon of their own. Both see their own
`/run/dbus` and `/run/avahi-daemon` (bind mounts of `/run/net_host_link_avahi/<name>/`, in a
mount namespace of their own), so this machine's bus and avahi are not touched; avahi
answers as `<name>`, on the named interface only when one is given, and its clients reach it
through the bus socket the command names. It needs root because avahi-daemon hands its
runtime directory to the avahi user, whom a namespace without privilege cannot map.

`metrics-flush <address>` makes this machine's TCP forget what it cached for one address
(`ip tcp_metrics delete`; nothing cached is no error). When the RTT cached for the address
is larger than the handshake's, Linux sets a new connection's first retransmission timeout
to it plus the larger of twice it and the minimum (tcp_init_metrics), so one slow
connection to a device makes the first lost segment of the next run's opening burst wait
seconds for its repeat. A bench run flushes the device's
address before each cell.

Every command is printed before it runs, `--dry-run` only prints, and `down` undoes exactly
what `up` did. On someone else's network the node must not hand out addresses: leave the
address servers of an application off there.

Where the links come and go with the tests, `sudo tools/net_host_link.sh install "$USER"`
once copies the script to `/usr/local/sbin/net_host_link` (root's, so the user cannot change
what root runs) and lets that user run the copy with sudo and no password; then
`sudo -n net_host_link up ...`, `down` and `metrics-flush` need nobody at the keyboard. Install again after
the script changed - sudo runs the copy. Its uninstall takes both away.

## Replaying a capture, or this machine's own traffic

`test/net_live/net_replay.cpp` hands the frames of a capture to a stack that only listens:
the stack takes the hardware and IPv4 address of a host in the capture (`--mac`, `--ip4`),
frames from that host are left out, and what the stack would answer ends in a sink that
judges it and sends nothing. Its clock is the capture's, so a replay is the same on every
run. Each frame must have exactly one outcome, everything the stack would have sent must
pass `WireCheck`, and at the end nothing may be held.

```sh
build/clang/net_live/net_replay --mac 02:00:00:00:00:02 --ip4 192.0.2.146 \
    test/net_live/captures/kernel_mix.pcap           # what ctest runs as `net_replay`
just net-mirror eth0 60                               # 60 s of what this machine receives on eth0
```

`just net-mirror` pipes a live capture into it with the interface's own addresses: the
stack sees what the machine sees - its neighbours' ARP and discovery traffic, the segments
of its real connections, whatever else a real network carries - without being on that
network. No frame is sent and none is stored; where the capture tool may capture without
root, nothing needs root.

A replay cannot hold a conversation: the stack's answers reach nobody, so a TCP handshake
in the capture does not continue with this stack's sequence numbers. It tests what
arrives, frame by frame, and the first answer to each.

`tools/net_replay_compare.py --replay <net_replay> CAPTURE...` lays the stack's reading of a
capture beside an independent one, frame by frame: `net_replay --outcomes` gives the one
counter each frame moved, the dissector of `tools/net_capture_to_frames.py` says which
outcomes that frame allows, and a frame outside them is printed. On a capture of a real
network it is the quickest way to the frame the two disagree about.

## Other peers: Linux's reactions, packetdrill, other systems, a PTP master

`test/net_live/reaction_grid.py --node <build>/net_live/host_node_static` takes Linux as the
reference for single reactions. A row is one fresh connection, one segment the peer sends in
ESTABLISHED, in SYN-RECEIVED (the SYN-ACK not yet acknowledged) or in a closing state -
CLOSE-WAIT (port 8085, which never closes), LAST-ACK (the sink, its FIN unacknowledged),
FIN-WAIT-2 and TIME-WAIT (port 8084, which closes its sending side as it accepts and reads
on; the kernel's shuts for writing, as like for like: a closed Linux socket is an orphan
whose FIN-WAIT-2 resets new data, RFC 9293's SHLD-3, as the stack does for a connection let go of, not for
this one, whose handle the node holds) - an ACK, data, a FIN, a RST, a RST+ACK, a SYN, data without the ACK bit, at RCV.NXT - 1000,
RCV.NXT - 1, RCV.NXT,
RCV.NXT + 1 and either side of the window's edge; acknowledgements of data never sent or
from long ago; window updates older than SND.WL1 or SND.WL2 - and what comes back within 0.7
s, reduced to a class (each segment's flags, its SEQ against SND.NXT, its ACK against
RCV.NXT, whether it carries data, whether it left at once). Whether it left at once is read
from the PC's clock, because the kernel's timers run on no other: an echo request follows each
stimulus, and a row that reads "delayed" beside a late echo reply - a PC short of time - is
played again, up to ten times, and said to be not judged if it was late in each. The same row
runs against the
kernel (a TAP device the script owns, the kernel with `tcp_rfc1337=1`,
`tcp_invalid_ratelimit=0`, `icmp_ratelimit=0`, no options in the SYN) and against the node
(`--fd` on a socket pair), in one private namespace. A row whose classes differ needs an
entry in its `TRIAGE` table - the two classes it was triaged with and why: an RFC choice
both make differently, a documented deviation, a Linux quirk, a Linux hardening the stack
does not have - or it is a finding and the script fails; so is a triaged row whose node or
kernel class changed. `--show` prints the frames, `--record` the classes.
`test/net/mutants/reaction_grid.py` holds the mutants of the stack it must notice. In the
closing states the differences left are Linux's: data without the ACK bit dropped before the
sequence check, data overlapping the peer's FIN reset in CLOSE-WAIT and LAST-ACK (its step
7 falls through to FIN-WAIT's RCV_SHUTDOWN), and TIME-WAIT answering an old SYN with an ACK
and reopening only above RCV.NXT where RFC 6191 silently drops it and reopens from RCV.NXT.

`test/net_live/packetdrill/run.py --so <build>/net_live/libkvasir_packetdrill.so` (ctest
`net_packetdrill`, configured with `-DKVASIR_NET_PACKETDRILL=<packetdrill binary>`: the
distributions do not package it, `just net-packetdrill` builds it from source and the trees
take it from there, CI always has it) runs packetdrill scripts against the stack.
packetdrill cannot drive a stack in another process - its wire modes run the system calls
on the machine that runs the script - but it can load one: `--so_filename` takes a shared
object that answers the socket calls and passes the frames (`packetdrill_stack.cpp`: the
stack on a simulated clock packetdrill sets, an Ethernet frame around each packet). The
scripts are this repository's own, each written from the RFC rule it drives the stack into
(the handshake with blocking calls, the window update after a read, both closes through
TIME-WAIT and LAST-ACK, FIN-WAIT-2 past its 60 s, close in SYN-SENT, the shutdown variants,
timestamps, a segment without ACK, a SACK recovery's pipe and timer, what proves a repair
lost, a black hole's trial); where Linux answers otherwise the script names the kernel
function. One that shows a documented deviation carries `// expect-fail: TEXT` and must fail
with it (none does now). One with a line
`// stack: small` runs against `libkvasir_packetdrill_small.so` (`--small-so`): the same stack
with its rings in a small shared arena and with the tail loss probe and D-SACK on, which are
off by default. `test/net/mutants/net_packetdrill.py` holds the mutants the scripts must
notice.

`test/net_live/guest_peer.py --node ... --image IMAGE` puts another operating system's TCP on
the node's link: a FreeBSD guest under qemu (a BASIC-CI image, its checksum checked against
the release's CHECKSUM files by whoever fetched it; a copy-on-write layer over it, so the
image stays as it is), joined to the node's TAP device by a bridge in a private namespace,
its serial console driven by the script. The guest's `nc` sends random data to the node's
echo and reads the node's checked stream, and the node connects to the guest's `inetd` echo
through its SOCKS5 front - the node as the active opener. `live_matrix.py --guest IMAGE`
adds it as a row.

`test/net_live/ptp_cell.py --node ...` runs linuxptp's `ptp4l` as the master (UDP over
IPv4, end-to-end delay, two-step, software timestamps) beside the node in a namespace and
asks the node's PTP client (`Ptp.hpp`) for its last measurement every second (the admin
command `ptp`: `offset_ns`, `path_delay_ns`, `sequence` - the Sync it came from). The offset
must be the distance between the node's steady clock and the master's CLOCK_REALTIME within
1 ms, the path delay in [0, 1 ms], every Delay_Req of the node one sequenceId above the
last and answered, every measurement naming a recent Sync. `--sync-interval -7 --seconds
560` lets the master's Sync sequenceId wrap while the node follows.
`test/net/mutants/ptp_cell.py` holds its mutants.

`test/net_live/mdns_cell.py --node ...` puts avahi-daemon beside the node's mDNS responder
(`Mdns.hpp`): `net_host_link.sh up avahi`, through `sudo -n`, starts it with a D-Bus system bus
of its own in the cell's namespace, and the cell asks it over that bus (`dbus-send`) and the
node over the admin command `mdns` (`name`, `state`, `conflict`). First avahi under another
name resolves `host-node.local` to the node's IPv4 address and to one of its IPv6 addresses,
and the node keeps its name through avahi's goodbye; then avahi under the node's own name
probes for it, the node answers, avahi takes `host-node-2.local`, and the name still resolves
to the node, which saw no conflict (a probe is a question). The other way round, the node is
the resolver (`resolve`, its mDNS querier): it resolves `mdns-cell.local` to avahi's IPv4
address and to one of its IPv6 ones, and later `host-node-2.local`; a name nobody holds ends
as `timedOut`. Skipped (exit 2) without avahi or the helper.
`test/net/mutants/mdns_cell.py` holds its mutants.

## Expected output

```
$ just net-live
host_node_static: 29 cases, 0 failed
host_node --dhcp: 34 cases, 0 failed
captured: 21 cases, 0 failed; Wireshark accepts all 15708 frames of the node, and the node answered every probe
```

and from the node itself, on its standard error:

```
host_node: up as 02:00:00:00:00:02
host_node: address 192.0.2.146
host_node: stopped; 107348 frames read, 85941 written, at most 64 of 64 staged at once, 0 descriptor failures, 85385 segments judged, 0 frames WireCheck refused
```

A replay of a machine's own traffic:

```
$ just net-mirror eth0 45
1313 frames in the capture, 713 handed to the stack, 64 it would have sent
          57  arp_received
          44  frames_dropped_ethertype
           4  frames_dropped_not_for_us
         581  tcp_segments_checked
          27  udp_dropped_no_socket
every frame has one outcome; WireCheck accepts everything the stack would have sent
```

## Known limitations

- The link has no carrier signal: an interface that goes down on the kernel's side is
  silence, which the stack's silent-link watch judges like any other silence.
- `host_node` logs nothing of the stack's own lines (`NET_LOG_D` and friends compile to
  nothing without a logger on the include path).
- One descriptor, one link, as every driver here.
- Linux only (`Open.hpp`); `FdLink` itself is POSIX.

## See also

[Drivers](Drivers.md) for the driver contract, [Node](Node.md) and
[ServiceGroup](ServiceGroup.md) for the application shape, [Testing](Testing.md) for where
this run sits among the checks, [Iperf](Iperf.md) and [LineCommandServer](LineCommandServer.md)
for two of the services.

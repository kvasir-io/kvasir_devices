# The frame corpus

Real Ethernet frames, and what the stack must make of each one. Run by
`test/net/test_frame_corpus.cpp`; the schema is the structures at the top of
`test/net/FrameCases.hpp`, read with glaze.

```
frames/
  device.json        the DEFAULT device identity - not a case
  captured/          generated from a capture of the isolated test network
  handwritten/       the pathological frames a capture never contains
  external/          generated from downloaded public captures; not tracked
```

## Adding a case

Drop a `.json` file anywhere under `frames/`. There is no C++ to edit, nothing
to regenerate and nothing to register. A file holds an array of cases (or one
case object); everything except `name` and `frame` is optional, and **an
absent expectation is not checked**, so a case asserts exactly what its author
meant and nothing more.

```json
[
  {
    "name": "arp-request-for-us",
    "description": "RFC 826: a request for our protocol address must be answered.",
    "origin": "hand-written",
    "frame": "ffffffffffff 020000000002 0806 0001 0800 0604 0001 ...",
    "expect": {
      "malformed": false,
      "replies": 1,
      "reply": { "etherType": "0x0806", "arpOpcode": "2" }
    }
  }
]
```

Whitespace, colons and dashes in `frame` are ignored, so hex can be pasted
straight out of `tshark -x` or typed in byte groups. Comments are allowed.

### What a case may assert

| key | meaning |
|---|---|
| `expect.malformed` | exact delta on `frames_dropped_malformed` |
| `expect.checksumError` | ... on `frames_dropped_checksum` |
| `expect.notForUs` | ... on `frames_dropped_not_for_us` |
| `expect.replies` | exact number of frames the stack emits |
| `expect.repliesAtMost` | an upper bound instead of an exact count |
| `expect.counters` | exact deltas on any counter, by name |
| `expect.reply` | assertions on the first emitted frame |
| `setup.udp`, `setup.tcpListen` | ports bound before the frame arrives |
| `setup.before` | frames played first, to set up state |
| `mutate` | run the corruption battery (default: on for well-formed cases) |
| `reachesNetwork` | whether IPv4/IPv6 ever sees this frame |
| `reachesTransport` | whether TCP/UDP ever sees this frame |
| `device` | who the stack should *be* for this case |

Counts are JSON numbers. The fields inside `reply` are values out of a protocol
header and are written as **strings**, so they can be spelled the way the
document you would check them against spells them: `"0x0806"`, not `2054`.

### Two things that will bite you

**`setup.before`.** The stack answers an IP request only once it knows the
peer's MAC, so a bare ICMP echo request produces an *ARP request* first and the
echo reply later. A case asserting "a ping is answered with a ping" then fails
against a stack that is behaving perfectly. Play an ARP **request** from the
peer first — a request, not a reply: the stack deliberately refuses to create a
cache entry from an unsolicited reply, because that is the ARP-poisoning
vector.

**Multicast.** A datagram for a group this host has not joined is discarded at
the IP layer, so nothing downstream runs and asserting about its checksum is
asserting about code that never executed. Those cases carry
`"reachesTransport": false`.

**`device`.** A case may say who the stack should be while it runs:

```json
"device": { "mac": "02:00:00:00:00:07", "ipv4": "192.0.2.7" }
```

Anything absent falls back to `device.json`. An `ipv6` that is link-local
replaces the MAC-derived link-local address; a global one is installed as the
global address. This is what lets a frame captured on somebody else's network
be replayed **byte for byte** — instead of rewriting the frame to point at our
device, the device is configured to be the one the frame was already addressed
to. It also means the stack gets exercised against hundreds of different
addresses, netmasks and link-local/global combinations rather than one.

## What the runner does beyond the stated expectations

Every case that is `mutate`-able is also corrupted, systematically, and the
stack has to survive it under ASan and UBSan:

* **every prefix** of the frame, with and without its checksums repaired;
* **single-bit flips** at three positions in every byte, again both ways;
* **targeted lies** about IP version, IHL, total length, payload length, UDP
  length, TCP data offset and the header checksum — each of which must be
  *noticed*, not merely survived.

Repairing checksums after a mutation matters more than it sounds. Change a TCP
data offset and the segment's checksum no longer matches, so the stack rejects
it at the checksum test and the parser the mutation was aimed at never runs.
About 170,000 checks come out of the 224 committed cases, in about three seconds.

## Regenerating the captured cases

```sh
# capture on the test network's interface while a test driver exercises the device
dumpcap -i <interface> -w live.pcap &
# ... drive the device ...
pkill dumpcap

tools/net_capture_to_frames.py live.pcap --per-kind 2 --origin "isolated test network"           # rewrite captured/
tools/net_capture_to_frames.py live.pcap --per-kind 2 --origin "isolated test network" --check   # or just check
tools/net_frames_to_fuzz_corpus.py    # seed the fuzzers' working corpora, test/net_fuzz/corpus/<target>/
```

The generator keeps the frames the device would receive (unicast to its MAC,
broadcast, multicast), each byte-identical frame once, and the first
`--per-kind` of each kind (3 by default; `captured/` keeps 2). It writes one
file per kind and numbers the cases across the set, kinds in sorted order.

Each frame is classified, and its expectations derived, by the generator's own
dissector: written from the RFCs, in Python, sharing no code with this stack.
That is what makes the generated expectations an independent reading rather
than an echo of the parser under test. It states only what it is sure of (the
rules are at the top of `tools/net_capture_to_frames.py`): no frame may make the
stack send more than two; an IPv4 or IPv6 header that contradicts itself is
malformed and a consistent frame is not; a frame for the device from a
plausible source is a checksum drop exactly when a checksum the stack verifies
is wrong; an ARP request for the device is answered. A capture taken on the
host's own interface sees transmit checksum offload, so frames the host sent
carry a placeholder (the pseudo-header sum) that the NIC fills in after the
capture point. The generator recognises it, and those cases expect a checksum
drop, which is a real test in its own right.

`--check` fails on a difference in anything derived from the capture - which
cases exist, in which file, their frames, devices and expectations. The
description and the origin are text a person may edit; a difference there is
shown, not failed.

### Addresses

A published corpus carries no real network's addresses. Frames captured on a
network that is not numbered from the documentation ranges are re-addressed
before they are committed: IPv4 into RFC 5737 (192.0.2.0/24, 198.51.100.0/24,
203.0.113.0/24), IPv6 prefixes into RFC 3849 (2001:db8::/32), and every MAC of
a real device into a locally administered one (`02:...`), together with the
EUI-64 interface identifiers, solicited-node groups and text that derive from
it. The substitution keeps every length, so no header or DNS label moves. Each
checksum that was valid is then recomputed; a transmit-offload placeholder is
recomputed as the placeholder of the new pseudo-header; one that was 0 (never
filled in) stays 0; and a deliberately wrong one stays wrong by the same
amount.

`captured/` (the device is 198.51.100.65, as in `device.json`; its host name in
the mDNS and slook frames is `kvasir-device`, the length of the one it
replaces) and `captured-lan/` (203.0.113.0/24, the same text length as the
private /24 it replaces, which keeps a name like `203-0-113-225.local` the
length it was) were rewritten this way. They no longer match their original
captures byte for byte, so `--check` against those captures does not apply to
them; a set regenerated from a new capture gets the same treatment before it is
committed.

## Public captures

```sh
tools/net_fetch_external_captures.sh              # both collections
tools/net_fetch_external_captures.sh tcpdump      # just one
```

This downloads two public collections and turns them into cases under
`frames/external/`, which is **not tracked** — the script is how anyone
reproduces it, which sidesteps redistributing someone else's captures
entirely.

* **tcpdump's test suite** — the 724 captures in `tests/` of tcpdump 4.99.7,
  BSD-3, with the richest collection of deliberately malformed packets
  anywhere: heap-overflow, out-of-bounds-read and named CVE reproducers
  accumulated from years of fuzzing their own parsers. 386 of them hold an
  Ethernet frame the generator keeps; the rest use link layers this stack has
  never heard of, or only frames longer than any Ethernet frame, and are
  skipped.
* **The Wireshark SampleCaptures collection** — real protocol exchanges from
  real networks: the 815 captures attached to the wiki page, out of the wiki's
  git repository at a pinned commit (about 350 MB; the web interface stops a
  script that fetches the attachments one by one). 653 hold Ethernet frames,
  37 are in formats other than pcap and pcapng. The wiki states **no licence
  at all**, which is the other reason nothing is checked in.

Each capture gives at most four cases, its kinds taken in turn: uncapped the
two collections give over 11,000, and every case is mutated byte by byte in
every run. As it is they add 3,122 cases (797 and 2,325) and take the run from
170 thousand checks to **3.8 million, in about a minute**. Every
frame is used verbatim; the case records the addresses it was sent to and the
stack adopts them.

One consequence worth understanding: a frame out of an arbitrary capture may
already be dropped for a reason of its own — a martian source, an IP header
that was malformed before the test touched it, a checksum that never verified.
Everything below that never runs, so demanding that a *mutation* of such a
frame be counted would assert about code that did not execute. The runner plays
the unmutated frame first and only requires the mutations to be noticed if the
baseline reached the parsers cleanly. They still run either way: memory safety
is required of every input regardless of what the frame was to begin with.

**Netresec's index** links to most other public collections if you want more;
point the generator at any capture, with a prefix and a directory of its own:

```sh
tools/net_capture_to_frames.py some.pcap --adopt-destination --max-cases 4 \
    --prefix some- --output test/net/frames/external/other/some
```

## Where each set of frames came from

Provenance is the whole value of a captured case: it is what makes the
expectation an observation rather than a restatement of the parser.

| directory | taken on | what is in it |
|---|---|---|
| `captured/` | an isolated test network | frames the device really received while a test driver exercised it - the only set addressed to the device itself, so the only one that asserts it must *answer* |
| `captured-lan/` | an ordinary LAN | broadcast and multicast only, from equipment nobody wrote for this project: a real router's Router Advertisements, ARP from a dozen hosts, mDNS, LLMNR, SSDP, DHCP and DHCPv6, IGMPv3 - plus spanning tree, LLDP, HomePlug AV and two vendor ethertypes |
| `captured-loopback/` | `lo` on the build host | Linux talking to itself: SYN-ACKs, RSTs, FIN teardowns and DNS with option sets the isolated network never produces (window scale 10, SACK-permitted, a 65495 MSS) |
| `handwritten/` | nobody's wire | cases that assert something a generator cannot know, and deliberately malformed frames |
| `external/` | public corpora, gitignored | see `tools/net_fetch_external_captures.sh` |

Two things follow from where a set was taken, and both are recorded in the
files rather than assumed by the test:

* **Who the frames were addressed to.** Each generated case carries a `device`
  block when its capture used an identity other than `device.json`'s. Loopback
  frames have an all-zero destination MAC and a `127.0.0.1` source; without the
  block the test configured a device those frames were never addressed to, and
  108 expectations failed for reasons that had nothing to do with the frames.
* **Whether the stack ever reaches the transport.** A frame is only expected to
  report a checksum error if it would get that far. That needs a plausible
  SOURCE as well as a matching destination - RFC 1122 section 3.2.1.3 makes
  loopback, multicast and broadcast illegal as sources, and a stack discards
  them before any transport code runs. A lone fragment never gets there
  either: it waits for the rest of its datagram.

Non-IP frames are kept under their ethertype (`eth-88cc`, `eth-802.3-llc`, ...)
and are never dissected. The single behaviour they test is the one they share:
the stack must ignore them quietly, without counting them as damaged. In the
LAN capture they were 155 of 518 frames, and the corpus had none of them.

Regenerate, or check that the generated files still match their capture (then
re-address them, see "Addresses" above):

```
tools/net_capture_to_frames.py CAPTURE.pcap --prefix lan- --output test/net/frames/captured-lan \
    --origin "an ordinary LAN, broadcast and multicast only" [--check]
tools/net_capture_to_frames.py CAPTURE.pcap --prefix lo- --output test/net/frames/captured-loopback \
    --origin "the loopback interface of the build host" \
    --device-mac 00:00:00:00:00:00 --device-ipv4 127.0.0.1 --device-ipv6 ::1 [--check]
```

`--prefix` is not optional for a new set: case names are numbered per capture,
so a second capture without one produces `arp-request-1` again and the loader
rejects the corpus for holding two cases by that name.

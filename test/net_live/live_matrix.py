#!/usr/bin/env python3
"""The stack against the kernel across the kernel's settings and across bad wires.

    live_matrix.py --node build/clang/net_live/host_node_static [--full] [--reference] [--megabytes 1] [--seed 1]
                   [--only TEXT] [--record FILE] [--pcap DIR]

Every cell is a run of its own: a private namespace (net_ns.py), the kernel's TCP set one way, host_node with a bad
wire between its stack and the device (--impair-in, --impair-out: the simulation's Impairment, the same class the
deterministic tests use), and one megabyte echoed over IPv4 and over IPv6. The kernel is the peer, so what is
checked is what an independent implementation makes of the stack under loss, reordering, duplication, damage and
delay - with selective acknowledgements or without, timestamps or none, another congestion control, a small MTU.

A cell passes when both echoes come back identical, the node reports nothing (sanitizers, WireCheck on every frame
it sent, its accounting), every frame it received has one outcome - and, on the clean wire, none of the node's
repair counters moved: nothing was lost, so nothing was there to send again. The table gives the seconds each echo
took and what the node counted.

A verdict that cannot fail proves nothing, so the matrix checks its own first: a self-test cell, a wire that doubles
every frame both ways judged as the clean one. It must fail, and by the node's repair counters alone (the echoes
identical, every frame accounted for, the node silent); if it passes, the clean verdict is blind and the matrix
fails, whatever the other cells say. Then a cell for each broken node (BROKEN_NODES): net_bridge makes one fault in
what the honest node sends (--b-fault), and the kernel's counters it stands for must move - every rule on them
(KERNEL_RULES) is seen firing in every matrix.

Without --full: every kernel setting on a clean wire and with 1 % loss, and every wire with CUBIC.
With it: every setting on every wire. Either way the self-tests first (SELF_TESTS, with CUBIC) and the loads last
(LOADS, with CUBIC and with BBR); `--only self-test` runs the self-tests alone.

--guest IMAGE adds a row with another operating system's TCP as the peer: a qemu guest on the node's link
(guest_peer.py; a FreeBSD BASIC-CI image, checksum-verified by whoever fetched it), --megabytes each of three
transfers - to the node's echo and from its source by the guest's nc, and the node as the active opener to the
guest's echo. Its columns are the seconds of the three; a missing image or qemu leaves it out (skipped).

--reference adds, for every cell, the same workload with the kernel on BOTH ends: a second namespace with the
node's services in its place (CUBIC: a namespace starts with the host's congestion control), a veth pair between
them, tc's netem on both of its ends for the wire. The seconds
and the kernel's own retransmission counters stand next to the node's - "we need this long where Linux needs that
long" is what a change to loss recovery is measured by. netem is not the simulation's wire to the frame (its
jitter reorders, its queue counts packets of any size), so the column is a yardstick and no part of the verdict.

The kernel's congestion control is pinned to CUBIC in every row but BBR's: a namespace starts with the host's
(tcp_sk_init, tcp_ipv4.c, takes init_net's), and a host whose default is BBR would otherwise change every row's
numbers against the ones recorded before. A kernel row that needs a congestion control the host has not loaded
(BBR: the module tcp_bbr, which only root loads) is left out, and the matrix says so.

Three workloads beside the echo (WORKLOADS, last, with CUBIC and with BBR): eight echoes at once with loss on the way
in; a slow kernel reader - a download from the node's checked source (port 8082) read 1 KiB every 10 ms through a
4 KiB receive buffer, the node's window probes and the kernel's window updates crossing a wire that loses 5 % of
what the kernel sends -, checked octet by octet and failed when nothing arrives for --patience seconds; and admin
port churn - eight admin sessions a second for six seconds, each closed by the node first, echoes beside them and
one after them: every session answered, none refused, every echo whole.

--pcap keeps one capture of the node's frames a cell, for reading what moved a counter (`tools/net_pcap_judge.py`,
tshark).

Needs the real clock (a bench check, not a test), no privilege. Options only; no environment variable is read.
"""
import argparse
import hashlib
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import net_ns  # noqa: E402  (beside this file: its reading of the kernel's counters)

ECHO_PORT = 8080
UDP_ECHO_PORT = 9000
# Octets of the datagrams each cell sends to the UDP echo in each family (the odd ones: a padded checksum); its pings.
DATAGRAMS = (1, 512, 1023, 1200)
PINGS = 2
ADMIN_PORT = 8083


class Kernel(NamedTuple):
    """The kernel's TCP in a cell: its name in the table, the namespace's sysctl settings, the interface's MTU, and a
    congestion control it needs that may not be there (a module only root loads: the cell is left out without it)."""
    name: str
    settings: tuple = ()
    mtu: int = 1500
    needs: str = ''


# The kernel's TCP, one thing changed at a time. Every setting here is per network namespace and can be set inside
# `unshare -Urn` without privilege (checked for the Linux-only rows on 7.3, and in v6.12's tcp_sk_init, tcp_ipv4.c,
# where each is a member of struct netns_ipv4).
# The congestion control too, and every row but BBR's pins CUBIC: v6.12's tcp_sk_init gives a new namespace the
# congestion control of init_net, so the host's default would choose it - a host that moved to BBR moved every row.
CUBIC = 'net.ipv4.tcp_congestion_control=cubic'
KERNELS = (
    Kernel('cubic', (CUBIC,)),
    Kernel('no SACK', ('net.ipv4.tcp_sack=0', CUBIC)),
    Kernel('no timestamps', ('net.ipv4.tcp_timestamps=0', CUBIC)),
    Kernel('no window scaling', ('net.ipv4.tcp_window_scaling=0', CUBIC)),
    Kernel('no SACK, no timestamps',
           ('net.ipv4.tcp_sack=0', 'net.ipv4.tcp_timestamps=0', CUBIC)),
    Kernel('ECN asked for', ('net.ipv4.tcp_ecn=1', CUBIC)),
    Kernel('no DSACK', ('net.ipv4.tcp_dsack=0', CUBIC)),
    Kernel('reno', ('net.ipv4.tcp_congestion_control=reno',)),
    Kernel('MTU 1280', (CUBIC,), mtu=1280),
    # Linux-only behaviours, each off where it is on by default (P07). F-RTO (RFC 5682) after a timeout: v6.12's
    # tcp_enter_loss tests the setting for non-zero only, so 1 and the default 2 are one kernel - 0 is the other.
    Kernel('F-RTO off', ('net.ipv4.tcp_frto=0', CUBIC)),
    # The tail loss probe: tcp_schedule_loss_probe (tcp_output.c) sends one only for 3 or 4; 0 is the kernel without.
    Kernel('TLP off', ('net.ipv4.tcp_early_retrans=0', CUBIC)),
    # RACK (RFC 8985) off: loss by duplicate ACKs alone, RFC 6675's recovery (ip-sysctl.rst, tcp_recovery).
    Kernel('RACK off', ('net.ipv4.tcp_recovery=0', CUBIC)),
    # SACK compression off: a SACK block for every out-of-order segment the node sends, none held back
    # (ip-sysctl.rst, tcp_comp_sack_nr; __tcp_ack_snd_check, tcp_input.c).
    Kernel('SACK compression off', ('net.ipv4.tcp_comp_sack_nr=0', CUBIC)),
    # RFC 1337: a reset that reaches a connection in TIME-WAIT is dropped, not obeyed (tcp_timewait_state_process,
    # tcp_minisocks.c) - the kernel's side of a close the node may answer late.
    Kernel('RFC 1337', ('net.ipv4.tcp_rfc1337=1', CUBIC)),
    # BBR needs the module tcp_bbr, which only root loads (a namespace without privilege may not autoload it): left
    # out, said so, where tcp_available_congestion_control does not have it.
    Kernel('BBR', ('net.ipv4.tcp_congestion_control=bbr',), needs='bbr'),
)
BBR = KERNELS[-1]
AVAILABLE_CONTROLS = Path(
    '/proc/sys/net/ipv4/tcp_available_congestion_control')


def available_controls():
    """The congestion controls this kernel has loaded (the namespace sees the host's)."""
    try:
        return set(AVAILABLE_CONTROLS.read_text().split())
    except OSError:
        return set()


class Wire(NamedTuple):
    """What lies between the kernel and the node in a cell: host_node's SPEC for each direction, and the echoes."""
    name: str
    into: str = ''      # what the node receives goes through this
    out: str = ''       # what it sends
    parallel: int = 1   # echoes at once
    workload: str = 'echo'  # or 'slow reader', 'admin churn' (WORKLOADS)
    # Judged as the clean wire though it is not one: a known-bad input of the verdict itself. Its cell MUST fail.
    must_fail_as_clean: bool = False
    # The node broken in one way (net_bridge --b-fault), and the kernel's counters that have to move for it.
    fault: str = ''
    proves: tuple = ()


def both_ways(name, spec, **more):
    """A wire that is the same both ways."""
    return Wire(name, spec, spec, **more)


WIRES = (
    both_ways('clean', ''),
    both_ways('loss 1 %', 'loss=1%'),
    both_ways('loss 5 %', 'loss=5%'),
    both_ways('reorder 20 % by 3 ms', 'reorder=20%,hold=3ms'),
    both_ways('duplicates 5 %', 'dup=5%'),
    both_ways('corrupt 1 %', 'corrupt=1%'),
    both_ways('delay 50 ms, jitter 10 ms', 'delay=50ms,jitter=10ms'),
    both_ways('10 Mbit/s, queue of 32', 'rate=10mbit,queue=32'),
)
CLEAN = WIRES[0]

# Cells beyond one echo over a wire that is the same both ways, with CUBIC and with BBR, in every matrix.
LOADS = (
    # Loss on the way in only - the node's out-of-order table is what is under pressure, not its sender - and eight
    # connections sharing that table: at a board's size eight blocks for all of them. The shape that showed the
    # node at a board's size taking back what it had acknowledged selectively (Linux: TCPSACKReneging).
    Wire('8 at once, 9 % loss in', 'loss=9%', '', 8),
    # A slow kernel reader: the node's download into a 4 KiB receive buffer read 1 KiB every 10 ms, so the node
    # sends into a window that shuts and opens all the time - window probes, window updates - while 5 % of what the
    # kernel sends is lost, its window updates and the acknowledgement of a probe's octet among it. The shape of a
    # probe's acknowledged octet taken for "an ACK of data not sent" and dropped until the user timeout.
    Wire('slow reader, 5 % loss in', 'loss=5%', '', workload='slow reader'),
    # Admin port churn: eight sessions a second, each closed by the node first (one command a session), beside the
    # echo - every one leaves a connection in TIME-WAIT on the node; a pool that kept them for the linger refused
    # the next session or the echo at a board's size.
    Wire('admin churn, 8 a second', workload='admin churn'),
)
WORKLOADS = ('echo', 'slow reader', 'admin churn')
# What a slow reader takes: a receive buffer (SO_RCVBUF; the kernel doubles it), so much at a time, a pause.
SLOW_READER_BUFFER = 4096
SLOW_READER_CHUNK = 1024
SLOW_READER_PAUSE = 0.01
# Admin sessions a second beside the echo: under the node's adminSessionRate (ten a second), or they are reset. For
# so long that what TIME-WAIT holds is more than the pool has (sixteen connections, twenty at a board's size).
ADMIN_CHURN_RATE = 8
ADMIN_CHURN_SECONDS = 6

# The verdict's own known-bad inputs, with CUBIC, first in every matrix: wires judged as the clean
# one that are not. Every frame arrives twice: the node gets each segment and acknowledgement again, the kernel
# too, and nothing was lost - a clean verdict that lets that pass would let a node that sends everything twice pass.
DOUBLED = both_ways('self-test: every frame doubled',
                    'dup=100%', must_fail_as_clean=True)


def broken(fault, *proves, workload='echo'):
    """A node broken in one way on a wire that is clean: its cell must fail by the kernel's rules on `proves`."""
    return Wire(f'self-test: {fault}', workload=workload, must_fail_as_clean=True, fault=fault, proves=proves)


# ... and a node broken in one way each: what makes every rule of KERNEL_RULES fire.
BROKEN_NODES = (
    broken('ip4-header', 'Ip.InHdrErrors'),
    broken('ip6-header', 'Ip6.InHdrErrors'),
    broken('tcp-checksum', 'Tcp.InErrs', 'Tcp.InCsumErrors'),
    broken('udp-checksum', 'Udp.InCsumErrors', 'Udp6.InCsumErrors'),
    broken('icmp-checksum', 'Icmp.InErrors', 'Icmp6.InErrors'),
    broken('syn-again', 'TcpExt.TCPSYNChallenge',
           'TcpExt.TCPChallengeACK', 'TcpExt.TCPACKSkippedChallenge'),
    broken('stray-ack', 'TcpExt.TCPACKSkippedSeq'),
    broken('old-stamp', 'TcpExt.PAWSEstab', 'TcpExt.TCPACKSkippedPAWS'),
    broken('old-stamp-at-end', 'TcpExt.PAWSTimewait'),
    broken('wrong-echo', 'TcpExt.PAWSActive'),
    broken('reset', 'Tcp.EstabResets'),
    broken('refuse', 'Tcp.AttemptFails'),
    broken('one-more', 'Tcp.OutRsts'),
    broken('data-twice', 'TcpExt.TCPDSACKOldSent'),
    broken('data-twice-ahead', 'TcpExt.TCPDSACKOfoSent'),
    broken('sack-beyond', 'TcpExt.TCPSACKDiscard'),
    broken('false-dsack', 'TcpExt.TCPDSACKIgnoredDubious'),
    broken('late-dsack', 'TcpExt.TCPDSACKIgnoredNoUndo'),
    broken('old-dsack', 'TcpExt.TCPDSACKIgnoredOld'),
    broken('renege', 'TcpExt.TCPSACKReneging'),
    broken('window-shut', 'TcpExt.TCPWinProbe'),
    broken('window-ignored', 'TcpExt.BeyondWindow', workload='slow reader'),
)
SELF_TESTS = (DOUBLED,) + BROKEN_NODES


# What the kernel - the node's peer - counts only when the node did something wrong (net_ns.py reads it around the
# cell: this run and nothing else), and the wires on which that holds: there the kernel against itself (--reference)
# keeps it at 0 (KERNEL_RULES_FROM, below). A counter of this table that moves in a node's cell fails it.
# (counter, what it means, the wires it is judged on)
# Drawn so: a counter is a rule on a wire where the kernel against itself kept it at 0 in every reference cell of
# --full matrices of both nodes, and a node known to be broken (BROKEN_NODES) made it move on one of those wires.
# Left out of a rule:
#   a wire that moves the counter by itself, for the kernel or for an honest node: damaged frames, for checksums and
#   headers; lost ones, for what a repair moves (data sent again because its acknowledgement was lost, a lost window
#   update probed for, a segment sent again that meets a connection already over); doubled ones, for the D-SACKs due;
#   a wire where one of the two nodes moves it and the kernel does not: reneging on the load, where the hold-back
#   gives in; a reset or doubled data behind a late frame;
#   the slow reader's, where the last acknowledgement of a handshake is lost with nothing behind it: an honest node
#   sends its SYN-ACK again, for the kernel a SYN on a synchronized connection. And this end closes there with data
#   unread: a reset of its own.
#
# No rule, and why:
#   TCPAbortOnData, TCPAbortOnClose   each comes with a reset, which Tcp.OutRsts counts whichever of them moves - that
#                                     depends on when the application closes;
#   TCPZeroWindowDrop                 data into a shut window: BeyondWindow counts it before the kernel gets there;
#   TCPRcvQDrop, TCPOFODrop           the kernel's memory ran out inside the window it had offered: its own doing.
JUDGED_WIRES = tuple(wire.name for wire in WIRES + LOADS)


def all_but(*names):
    """The wires a rule is judged on: every one but these."""
    assert set(names) <= set(JUDGED_WIRES), names
    return tuple(name for name in JUDGED_WIRES if name not in names)


KERNEL_RULES = (
    ('Icmp.InErrors',
     'an ICMP message of the node was bad (RFC 792)',
     all_but('corrupt 1 %')),
    ('Icmp6.InErrors',
     'an ICMPv6 message of the node was bad (RFC 4443)',
     all_but('corrupt 1 %')),
    ('Ip.InHdrErrors',
     'an IPv4 header of the node was bad (RFC 791 section 3.1)',
     all_but('corrupt 1 %')),
    ('Ip6.InHdrErrors',
     'an IPv6 header of the node was bad (RFC 8200 section 3)',
     all_but('corrupt 1 %')),
    ('Tcp.AttemptFails',
     'the node refused a connection to a port it listens on',
     all_but()),
    ('Tcp.EstabResets',
     'a connection was reset in the middle',
     all_but('slow reader, 5 % loss in')),
    ('Tcp.InCsumErrors',
     'a TCP segment of the node had a bad checksum',
     all_but('corrupt 1 %')),
    ('Tcp.InErrs',
     'the kernel dropped a TCP segment of the node as bad (checksum, header)',
     all_but('corrupt 1 %', 'duplicates 5 %', 'slow reader, 5 % loss in')),
    ('Tcp.OutRsts',
     'the node sent a segment to a connection that was over (RFC 9293 section 3.10.7.1)',
     ('admin churn, 8 a second', 'clean')),
    ('TcpExt.BeyondWindow',
     "the node sent data beyond the kernel's window (RFC 9293 section 3.8.6)",
     all_but()),
    ('TcpExt.PAWSActive',
     "the node's SYN-ACK echoed a timestamp no SYN had (RFC 7323 section 3.2)",
     all_but()),
    ('TcpExt.PAWSEstab',
     "the node's timestamp went backwards on a connection (RFC 7323 section 5)",
     all_but('delay 50 ms, jitter 10 ms', 'reorder 20 % by 3 ms')),
    ('TcpExt.PAWSTimewait',
     "a segment of the node's failed PAWS in TIME-WAIT (RFC 7323 section 5)",
     all_but('delay 50 ms, jitter 10 ms', 'reorder 20 % by 3 ms')),
    ('TcpExt.TCPACKSkippedChallenge',
     'the node sent out-of-range segments in a row (RFC 5961 section 7)',
     all_but('duplicates 5 %', 'reorder 20 % by 3 ms', 'slow reader, 5 % loss in')),
    ('TcpExt.TCPACKSkippedPAWS',
     "the node's old timestamps came in a row (RFC 7323 section 5)",
     all_but('delay 50 ms, jitter 10 ms', 'reorder 20 % by 3 ms')),
    ('TcpExt.TCPACKSkippedSeq',
     'the node sent segments out of the window in a row (RFC 9293 section 3.10.7.4)',
     all_but('delay 50 ms, jitter 10 ms', 'loss 5 %', 'reorder 20 % by 3 ms', 'slow reader, 5 % loss in')),
    ('TcpExt.TCPChallengeACK',
     'the node sent an out-of-range SYN, RST or ACK (RFC 5961)',
     all_but('duplicates 5 %', 'reorder 20 % by 3 ms', 'slow reader, 5 % loss in')),
    ('TcpExt.TCPDSACKIgnoredDubious',
     "the node's D-SACKs named more than the kernel sent again (RFC 2883 section 4)",
     all_but('8 at once, 9 % loss in', 'corrupt 1 %', 'duplicates 5 %')),
    ('TcpExt.TCPDSACKIgnoredNoUndo',
     "the node's D-SACK named data of no recovery (RFC 2883 section 4)",
     ('admin churn, 8 a second', 'clean')),
    ('TcpExt.TCPDSACKIgnoredOld',
     "the node's D-SACK named data from before the recovery (RFC 2883 section 4)",
     ('admin churn, 8 a second', 'clean', 'delay 50 ms, jitter 10 ms')),
    ('TcpExt.TCPDSACKOfoSent',
     'the node sent data twice that the kernel holds out of order (RFC 2883)',
     ('admin churn, 8 a second', 'clean', 'delay 50 ms, jitter 10 ms', 'duplicates 5 %')),
    ('TcpExt.TCPDSACKOldSent',
     'the kernel got data again it already had: the node sent it twice (RFC 2883)',
     ('admin churn, 8 a second', 'clean')),
    ('TcpExt.TCPSACKDiscard',
     'the node sent a SACK block the kernel found invalid (RFC 2018 section 4)',
     all_but('8 at once, 9 % loss in', 'duplicates 5 %')),
    ('TcpExt.TCPSACKReneging',
     'the node took back data it had acknowledged selectively (RFC 2018 section 8)',
     all_but('8 at once, 9 % loss in')),
    ('TcpExt.TCPSYNChallenge',
     'the node sent a SYN on a synchronized connection (RFC 5961 section 4)',
     all_but('duplicates 5 %', 'slow reader, 5 % loss in')),
    ('TcpExt.TCPWinProbe',
     'the node left its window shut past a retransmission timeout (RFC 9293 section 3.8.6.1)',
     ('admin churn, 8 a second', 'clean', 'delay 50 ms, jitter 10 ms', 'duplicates 5 %', 'reorder 20 % by 3 ms')),
    ('Udp.InCsumErrors',
     'a UDP datagram of the node had a bad checksum (RFC 768)',
     all_but('corrupt 1 %')),
    ('Udp6.InCsumErrors',
     'a UDP datagram of the node had a bad checksum over IPv6 (RFC 8200 section 8.1)',
     all_but('corrupt 1 %')),
)
KERNEL_RULES_FROM = ('ref_host_node_static.jsonl ref_host_node_static_small.jsonl load_host_node_static.jsonl '
                     'load_host_node_static_small.jsonl atonce_host_node_static.jsonl '
                     'atonce_host_node_static_small.jsonl atonce2_host_node_static_small.jsonl full_static.jsonl '
                     'full_static_small.jsonl runs_static.jsonl runs_small.jsonl sweep_static_loss5.jsonl '
                     'sweep_small_loss5.jsonl sweep_static_rest.jsonl sweep_small_rest.jsonl')


# What an honest node does and a rule counts, by the node's own counter: the probe of a shut window is an octet beyond
# it (RFC 9293 section 3.8.6.1).
HONEST = {'TcpExt.BeyondWindow': 'tcp_zero_window_probes'}


def unexplained(result):
    """What the kernel counted in a cell, less what the node did there with good reason (HONEST)."""
    own = result.get('counters') or {}
    return {name: value - own.get(HONEST.get(name), 0) for name, value in (result.get('kernel') or {}).items()}


def kernel_findings(wire_name, counted):
    """The rules of KERNEL_RULES that what the kernel counted in a cell on `wire_name` breaks, in words."""
    return [f'the kernel counted {name} {counted[name]}: {meaning}' for name, meaning, wires in KERNEL_RULES
            if counted.get(name, 0) > 0 and wire_name in wires]


def unknown_to(kept, wire):
    """The counters a broken node stands for that this kernel (`kept`: what it counts) does not have: names come with
    versions, and a rule on one that is not there can neither fire nor be proven."""
    return [name for name in wire.proves if name not in kept]


def judged(wire):
    """The wire a cell is judged as: a self-test's is the clean one."""
    return CLEAN if wire.must_fail_as_clean else wire


def verdict(wire, result, status, findings):
    """(the cell is as it must be, what to say). A cell must pass; the doubled wire's must fail by the node's repair
    counters, with the echoes identical, every frame accounted for and the node silent (status 1 is the cell's own
    verdict, 3 the node's), whatever the kernel's rules say of it: they would hide a blind verdict. A broken node's
    must fail by those rules, on every counter it stands for."""
    if wire.fault:
        moved = unexplained(result)
        fired = {name for name, _, wires in KERNEL_RULES
                 if moved.get(name, 0) > 0 and CLEAN.name in wires}
        blind = [name for name in wire.proves if name not in fired]
        if status not in (0, 1) or 'kernel' not in result:
            return False, ('FAILED: the self-test proves nothing, its cell failed otherwise: '
                           f"{result.get('trouble', status)}")
        if blind:
            return False, f"FAILED: the kernel's rules are blind to {wire.fault}: {', '.join(blind)} did not fire"
        return True, 'failed as it must: ' + ', '.join(f'{name} {moved.get(name, 0)}' for name in wire.proves)
    identical = result.get('identical')
    accounted = result.get('accounted', False)
    passed = status == 0 and identical and accounted and not findings
    if not wire.must_fail_as_clean:
        return passed, '' if passed else f"FAILED: {result.get('trouble', 'see above')}"
    trouble = result.get('trouble', '')
    on_clean = trouble.startswith('on a clean wire: ')
    sound = status in (0, 1) and identical and accounted
    if on_clean and sound:
        return True, 'failed as it must: ' + '; '.join([trouble] + findings).removeprefix('on a clean wire: ')
    if sound:
        return False, 'FAILED: the clean verdict is blind - a wire that doubles every frame passed as clean'
    return False, f"FAILED: the self-test proves nothing, its cell failed otherwise: {result.get('trouble', status)}"


def cells_of(full, only, available=None):
    """The (kernel, wire) cells of a matrix: the self-tests first - a blind verdict is said before the cells it would
    have judged -, every setting on the clean wire and with 1 % loss and every wire with CUBIC (`full`: every setting
    on every wire), the loads last, with CUBIC and with BBR; with `only`, the cells whose kernel setting or wire
    contains it - and the self-tests whenever a cell judged as the clean wire is among them: a clean cell that passes
    is worth nothing without them, `--only clean` too. A kernel whose congestion control is not among `available` is
    left out (None: every kernel)."""
    self_tests = [(KERNELS[0], wire) for wire in SELF_TESTS]
    cells = [(kernel, wire) for kernel in KERNELS for wire in WIRES
             if (full or kernel is KERNELS[0] or wire in WIRES[:2])
             and (available is None or not kernel.needs or kernel.needs in available)]
    cells += [(kernel, load) for kernel in (KERNELS[0], BBR) for load in LOADS
              if available is None or not kernel.needs or kernel.needs in available]
    if only:
        chosen = [(kernel, wire) for kernel, wire in self_tests +
                  cells if only in kernel.name or only in wire.name]
        if any(wire is CLEAN for _, wire in chosen):
            chosen = self_tests + \
                [cell for cell in chosen if cell not in self_tests]
        return chosen
    return self_tests + cells


def self_test():
    """verdict() and the cells against made-up results - no network, no node: exit 0, or 1 with a line a failure."""
    failures = []

    def expect(what, got, wanted):
        if got != wanted:
            failures.append(f'{what}: {got!r}, expected {wanted!r}')

    doubled = DOUBLED
    clean = {'identical': True, 'accounted': True, 'seconds': [0.1, 0.1]}
    repaired = dict(
        clean, trouble='on a clean wire: rx_duplicate_segments 9, dup_acks 7')
    rule = ['the kernel counted TcpExt.X 1: what it means']
    expect('a clean cell', verdict(CLEAN, clean, 0, []), (True, ''))
    expect('a cell the kernel faults', verdict(CLEAN, dict(clean, trouble=rule[0]), 0, rule),
           (False, f'FAILED: {rule[0]}'))
    expect('a cell that ended with status 1',
           verdict(WIRES[1], clean, 1, [])[0], False)
    expect('a cell with a frame without an outcome', verdict(
        WIRES[1], dict(clean, accounted=False), 0, [])[0], False)
    # the self-test: failed by the clean verdict alone, the cell sound otherwise
    expect('the self-test, failed by the repair counters', verdict(doubled, repaired, 1, []),
           (True, 'failed as it must: rx_duplicate_segments 9, dup_acks 7'))
    expect('the self-test, failed by a kernel rule alone: the clean verdict is blind',
           verdict(doubled, dict(clean, trouble=rule[0]), 0, rule)[0], False)
    expect('the self-test passed: the clean verdict is blind', verdict(doubled, clean, 0, []),
           (False, 'FAILED: the clean verdict is blind - a wire that doubles every frame passed as clean'))
    expect('the self-test, its echo wrong: proves nothing', verdict(doubled, dict(repaired, identical=False), 1, [])[0],
           False)
    expect('the self-test, a frame without an outcome: proves nothing',
           verdict(doubled, dict(repaired, accounted=False), 1, [])[0], False)
    expect('the self-test, the node failed it (status 3): proves nothing',
           verdict(doubled, repaired, 3, [])[0], False)
    expect('the self-test, failed for another reason: proves nothing',
           verdict(doubled, dict(clean, trouble='the run ended with status 1'), 1, [])[0], False)
    # a broken node: failed by the kernel's rules on every counter it stands for, the cell's own words aside
    twice = broken('made up', 'TcpExt.TCPDSACKOldSent', 'Tcp.InErrs')
    both = {'TcpExt.TCPDSACKOldSent': 1, 'Tcp.InErrs': 2}
    expect('a broken node the rules see', verdict(twice, dict(clean, kernel=both, identical=False), 1, []),
           (True, 'failed as it must: TcpExt.TCPDSACKOldSent 1, Tcp.InErrs 2'))
    expect('one of its two counters did not move', verdict(twice, dict(clean, kernel={'Tcp.InErrs': 2}), 1, []),
           (False, "FAILED: the kernel's rules are blind to made up: TcpExt.TCPDSACKOldSent did not fire"))
    expect('a counter that moved and is no rule',
           verdict(broken('made up', 'Tcp.InSegs'), dict(clean, kernel={'Tcp.InSegs': 2}), 1, [])[0], False)
    expect('a broken node that broke the run (status 3): proves nothing',
           verdict(twice, dict(clean, kernel=both), 3, [])[0], False)
    expect('a broken node, nothing counted: proves nothing',
           verdict(twice, clean, 1, [])[0], False)
    expect('every rule has a broken node that makes it fire on the clean wire, and no node is for less',
           sorted(name for name, _, wires in KERNEL_RULES if CLEAN.name in wires),
           sorted({name for wire in BROKEN_NODES for name in wire.proves}))
    expect('every rule is judged on the clean wire',
           [name for name, _, wires in KERNEL_RULES if CLEAN.name not in wires], [])
    expect('a rule proven on a load is judged where the matrix has that load',
           [(name, wire.workload) for wire in BROKEN_NODES if wire.workload != 'echo' for name in wire.proves
            if not any(load.name in wires for load in LOADS if load.workload == wire.workload
                       for rule_name, _, wires in KERNEL_RULES if rule_name == name)], [])
    probed = dict(clean, counters={'tcp_zero_window_probes': 3})
    beyond = broken('made up', 'TcpExt.BeyondWindow')
    expect('three probes of a shut window are no data beyond it',
           verdict(beyond, dict(probed, kernel={'TcpExt.BeyondWindow': 3}), 1, [])[0], False)
    expect('a segment more is', verdict(
        beyond, dict(probed, kernel={'TcpExt.BeyondWindow': 4}), 1, [])[0], True)
    expect('a counter this kernel does not have', unknown_to(
        {'Tcp.InErrs': 0}, twice), ['TcpExt.TCPDSACKOldSent'])
    expect('and one it has and never moved',
           unknown_to(dict.fromkeys(both, 0), twice), [])
    # what the self-test is judged as, and where it runs
    # RFC 8985's repairs on a node that has them: a tail loss probe or a hole sent again on a wire that loses
    # nothing is a repair nobody needed (the small node has features.lossProbe)
    expect('a loss probe and a lost retransmission are repairs of the clean verdict',
           [name for name in ('net.tcp_loss_probes', 'net.tcp_rack_retransmits_lost') if name not in COUNTERS], [])
    # the kernel's rules: on the wires they name, from a count of one
    names = {wire.name for wire in WIRES + LOADS}
    expect('every wire a kernel rule names is one of the matrix',
           sorted({name for _, _, wires in KERNEL_RULES for name in wires if name not in names}), [])
    expect('a kernel rule fails a cell of its wire from a count of one',
           len(kernel_findings(CLEAN.name, {'TcpExt.TCPDSACKOldSent': 1})), 1)
    expect('and nothing on a wire it is not judged on',
           kernel_findings(next(wire.name for wire in WIRES if wire.name.startswith('loss 5')),
                           {'TcpExt.TCPDSACKOldSent': 1}), [])
    expect('a self-test is judged as the clean wire', judged(doubled), CLEAN)
    expect('every other wire as itself', [judged(wire)
           for wire in WIRES + LOADS], list(WIRES + LOADS))
    expect('no self-test wire is one of the others',
           [wire for wire in SELF_TESTS if wire in WIRES + LOADS], [])
    for full in (False, True):
        cells = cells_of(full, None)
        expect(f'the self-tests first (full {full})', cells[:len(
            SELF_TESTS)], [(KERNELS[0], w) for w in SELF_TESTS])
        expect(f'... and once (full {full})', sum(
            1 for _, wire in cells if wire.must_fail_as_clean), len(SELF_TESTS))
    expect('the cells without --full', len(cells_of(False, None)),
           len(SELF_TESTS) + len(KERNELS) * 2 + len(WIRES) - 2 + 2 * len(LOADS))
    expect('--only self-test', cells_of(False, 'self-test'),
           [(KERNELS[0], wire) for wire in SELF_TESTS])
    # a filter that keeps a clean cell keeps what proves the clean verdict can fail; one without, not
    only_clean = cells_of(True, 'clean')
    expect('--only clean: the self-tests first',
           only_clean[:len(SELF_TESTS)], [(KERNELS[0], w) for w in SELF_TESTS])
    expect('--only clean: then every setting on the clean wire', only_clean[len(SELF_TESTS):],
           [(kernel, CLEAN) for kernel in KERNELS])
    expect('--only "at once": the load alone, with CUBIC and with BBR', cells_of(False, 'at once'),
           [(kernel, LOADS[0]) for kernel in (KERNELS[0], BBR)])
    expect('--only reader: the slow reader alone', [wire.workload for _, wire in cells_of(False, 'reader')],
           ['slow reader', 'slow reader'])
    expect('every workload has a load', sorted(
        {wire.workload for wire in LOADS}), sorted(WORKLOADS))
    # The congestion control is the row's, not the host's: CUBIC wherever BBR is not the row (tcp_sk_init gives a
    # namespace init_net's, and the host's default is BBR).
    expect('every row but BBR pins CUBIC', [kernel.name for kernel in KERNELS if kernel is not BBR and
                                            not any(setting.startswith('net.ipv4.tcp_congestion_control=')
                                                    for setting in kernel.settings)], [])
    expect('reno is the only other', sorted({setting for kernel in KERNELS for setting in kernel.settings
                                             if setting.startswith('net.ipv4.tcp_congestion_control=')}),
           ['net.ipv4.tcp_congestion_control=bbr', CUBIC, 'net.ipv4.tcp_congestion_control=reno'])
    # the slow reader's check: host_node's stream, and an octet out of place found where it is
    table = source_table()
    expect("the checked stream's first octets (host_node's TcpSource)",
           table[:4].hex(), '51e07b01')
    expect('the stream read across the end of the table', first_wrong(table[-3:] + table[:5], len(table) - 3, table),
           None)
    spoilt = bytearray(table[10:20])
    spoilt[4] ^= 0xFF
    expect('an octet out of place', first_wrong(spoilt, 10, table), 4)
    # a kernel that needs a congestion control this one has not loaded: its cells left out, the others kept
    without = cells_of(False, None, {'reno', 'cubic'})
    needing = [kernel for kernel in KERNELS if kernel.needs]
    expect('a kernel that needs a module is in the matrix', len(needing) > 0, True)
    expect('without its module its cells are left out', [
           cell for cell in without if cell[0] in needing], [])
    expect('and only those', len(without), len(
        cells_of(False, None)) - (2 + len(LOADS)) * len(needing))
    expect('with its module they run', [cell[0] for cell in cells_of(False, None, {'reno', 'cubic', 'bbr'})
                                        if cell[0] in needing],
           [kernel for kernel in needing for _ in range(2 + len(LOADS))])
    expect('--full without the module: none of its cells', [cell for cell in cells_of(True, 'BBR', {'cubic'})
                                                            if cell[0] in needing], [])
    expect('every setting is a sysctl of the namespace', [kernel.name for kernel in KERNELS for setting in
                                                          kernel.settings if not setting.startswith('net.ipv4.tcp_')
                                                          or '=' not in setting], [])
    expect('a capture a cell, named by its kernel, wire and seed',
           capture_name(KERNELS[0], WIRES[-1], 3), 'cubic_10_Mbit_s_queue_of_32_seed3.pcap')
    expect('every cell its own capture', len({capture_name(kernel, wire, 1) for kernel, wire in cells_of(True, None)}),
           len(cells_of(True, None)))
    expect('--only cubic: the self-tests once', sum(1 for _, wire in cells_of(False, 'cubic')
                                                    if wire.must_fail_as_clean), len(SELF_TESTS))
    for line in failures:
        print(f'live_matrix: {line}')
    print(f"live_matrix: {'FAILED' if failures else 'ok'}")
    return 1 if failures else 0


COUNTERS = ('net.tcp_retransmit_timeouts', 'net.tcp_fast_retransmits', 'net.tcp_out_of_order_parked',
            'net.tcp_out_of_order_dropped', 'net.frames_dropped_checksum', 'net.tcp_zero_window_probes',
            # what arrives twice: a segment the node has already, an acknowledgement that says nothing new
            'net.tcp_rx_duplicate_segments', 'net.tcp_dup_acks',
            # what runs out at a board's size: a block of the out-of-order table given up for another, a receive
            # ring with no chunk for a segment, a segment cut to what the ring had room for, a connection refused
            'net.tcp_out_of_order_evicted', 'net.tcp_rx_no_chunk', 'net.tcp_rx_short_accept',
            'net.tcp_connections_refused',
            # RFC 8985's repairs, on a node that has them (features.lossProbe with SACK: the small node and the
            # loss-probe variant): a tail loss probe, and a hole sent a second time in a recovery - on a wire that
            # loses nothing, a repair nobody needed
            'net.tcp_loss_probes', 'net.tcp_rack_retransmits_lost')


# ---- one cell, run inside the namespace by net_ns.py ---------------------------------------------------------------

def echo(node, payload, patience):
    """Send `payload` to the echo port while reading it back; (what came back, seconds)."""
    info = socket.getaddrinfo(node, ECHO_PORT, type=socket.SOCK_STREAM)[0]
    connection = socket.socket(info[0], socket.SOCK_STREAM)
    connection.settimeout(patience)
    received = bytearray()
    began = time.monotonic()

    def reader():
        try:
            while len(received) < len(payload):
                chunk = connection.recv(65536)
                if not chunk:
                    break
                received.extend(chunk)
        except OSError:
            pass

    try:
        connection.connect(info[4])
        thread = threading.Thread(target=reader)
        thread.start()
        try:
            # Not sendall(): its timeout is one for all of it, and a transfer that crawls would be given up half sent.
            left = memoryview(payload)
            while left:
                left = left[connection.send(left):]
            connection.shutdown(socket.SHUT_WR)
        except OSError:
            pass
        thread.join(timeout=patience * 4)
    except OSError:
        pass
    finally:
        connection.close()
    return bytes(received), time.monotonic() - began


def metrics(node):
    values = {}
    try:
        with socket.create_connection((node, ADMIN_PORT), timeout=10) as connection:
            connection.sendall(b'metrics\n')
            data = bytearray()
            while not data.endswith(b'end\n'):
                chunk = connection.recv(65536)
                if not chunk:
                    break
                data.extend(chunk)
        for line in data.decode(errors='replace').splitlines():
            name, _, value = line.partition(' ')
            if value.isdigit():
                values[name] = int(value)
    except OSError:
        pass
    return values


def echoes(node, payload, patience, count):
    """`count` echoes of `payload` at once; (what came back of each, seconds until the last one ended)."""
    if count == 1:
        back, seconds = echo(node, payload, patience)
        return [back], seconds
    backs = [b''] * count
    began = time.monotonic()

    def one(index):
        backs[index] = echo(node, payload, patience)[0]

    threads = [threading.Thread(target=one, args=(index,))
               for index in range(count)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    return backs, time.monotonic() - began


SOURCE_PORT = 8082


def source_table():
    """host_node's checked stream (TcpSource): 2039 octets, each the top octet of xorshift32 (13, 17, 5) from
    0x9E3779B9, over and over from a connection's first octet."""
    state, table = 0x9E3779B9, bytearray()
    for _ in range(2039):
        state ^= (state << 13) & 0xFFFFFFFF
        state ^= state >> 17
        state ^= (state << 5) & 0xFFFFFFFF
        table.append(state >> 24)
    return bytes(table)


def first_wrong(data, at, table):
    """The offset in `data` (the stream from octet `at`) of the first octet not the checked stream's, or None."""
    for index, octet in enumerate(data):
        if octet != table[(at + index) % len(table)]:
            return index
    return None


def slow_download(node, length, patience, table):
    """`length` octets of the node's checked stream through a small receive buffer, a little at a time, checked as
    they come; (octets that were right, seconds, what went wrong or '')."""
    info = socket.getaddrinfo(node, SOURCE_PORT, type=socket.SOCK_STREAM)[0]
    connection = socket.socket(info[0], socket.SOCK_STREAM)
    # before the connection: the window the handshake offers is the small one already
    connection.setsockopt(
        socket.SOL_SOCKET, socket.SO_RCVBUF, SLOW_READER_BUFFER)
    connection.settimeout(patience)
    got, began, trouble = 0, time.monotonic(), ''
    try:
        connection.connect(info[4])
        while got < length:
            chunk = connection.recv(min(SLOW_READER_CHUNK, length - got))
            if not chunk:
                trouble = f'the node closed after {got} of {length} octets'
                break
            wrong = first_wrong(chunk, got, table)
            if wrong is not None:
                trouble = f'octet {got + wrong} is not the checked stream\'s'
                break
            got += len(chunk)
            time.sleep(SLOW_READER_PAUSE)
    except socket.timeout:
        trouble = f'nothing for {patience} s after {got} of {length} octets: stalled'
    except OSError as error:
        trouble = f'{error} after {got} of {length} octets'
    finally:
        connection.close()
    return got, time.monotonic() - began, trouble


def admin_churn(node, rate, stop):
    """Admin sessions at `rate` a second until `stop` is set, one `status` each, read to its `end` - the node closes
    each first; (sessions, sessions answered in full)."""
    asked = answered = 0
    while not stop.is_set():
        began = time.monotonic()
        asked += 1
        try:
            with socket.create_connection((node, ADMIN_PORT), timeout=10) as connection:
                connection.sendall(b'status\n')
                data = bytearray()
                while not data.endswith(b'end\n'):
                    chunk = connection.recv(4096)
                    if not chunk:
                        break
                    data.extend(chunk)
                answered += data.endswith(b'end\n')
        except OSError:
            pass
        stop.wait(max(0.0, 1.0 / rate - (time.monotonic() - began)))
    return asked, answered


def datagrams(node):
    """A few datagrams to the node's UDP echo and two pings: what the kernel's UDP and ICMP counters judge. How many
    were not answered."""
    info = socket.getaddrinfo(
        node, UDP_ECHO_PORT, type=socket.SOCK_DGRAM)[0]
    unanswered = 0
    with socket.socket(info[0], socket.SOCK_DGRAM) as connection:
        connection.settimeout(0.3)
        for size in DATAGRAMS:
            payload = os.urandom(size)
            try:
                connection.sendto(payload, info[4])
                while connection.recv(65536) != payload:
                    pass   # an earlier answer again, on a wire that doubles
            except OSError:
                unanswered += 1
    for _ in range(PINGS):
        unanswered += subprocess.run(['ping', '-c', '1', '-W', '1', node],
                                     capture_output=True).returncode != 0
    return unanswered


def work(options, nodes, result):
    """The cell's workload against `nodes` (an address of each family), into `result`: the seconds of each, whether
    every octet came back as it should, what went wrong, and an admin churn's sessions."""
    if options.workload == 'slow reader':
        table = source_table()
        length = options.megabytes * 512 * 1024 // (8 if options.brief else 1)
        for node in nodes:
            got, seconds, trouble = slow_download(
                node, length, options.patience, table)
            result['seconds'].append(round(seconds, 1))
            if trouble and 'trouble' not in result:
                result['identical'] = False
                result['trouble'] = f'slow reader from {node}: {trouble}'
    else:
        payload = os.urandom(options.megabytes * 1024 * 1024)
        wanted = hashlib.sha256(payload).digest()
        stop, churned = threading.Event(), []
        churn = threading.Thread(target=lambda: churned.append(
            admin_churn(nodes[0], ADMIN_CHURN_RATE, stop)))
        if options.workload == 'admin churn':
            churn.start()
            threading.Timer(ADMIN_CHURN_SECONDS, stop.set).start()
        # Beside a churn the echoes go on until it ends, and once more after it: each needs a connection of the pool.

        def echo_both():
            for index, node in enumerate(nodes):
                backs, seconds = echoes(
                    node, payload, options.patience, options.parallel)
                if index < len(result['seconds']):
                    result['seconds'][index] = max(
                        result['seconds'][index], round(seconds, 1))
                else:
                    result['seconds'].append(round(seconds, 1))
                for back in backs:
                    if hashlib.sha256(back).digest() != wanted:
                        result['identical'] = False
                        result['trouble'] = f'{len(back)} of {len(payload)} bytes back from {node}'

        echo_both()
        if options.workload == 'admin churn':
            while not stop.wait(0.5):
                echo_both()
            churn.join()
            echo_both()
            asked, answered = churned[0]
            result['admin'] = {'asked': asked, 'answered': answered}
            if answered != asked and 'trouble' not in result:
                result['trouble'] = f'admin churn: {asked - answered} of {asked} sessions not answered'
            # the session limit (ten a second) is the node's; a pause lets this cell's last ones out of it
            time.sleep(1.0)


def cell(options):
    result = {'identical': True, 'seconds': []}
    unanswered = sum(datagrams(node) for node in (options.ip4, options.ip6))
    work(options, (options.ip4, options.ip6), result)
    # the admin port admits ten sessions a second; and the last frames get their outcome
    time.sleep(0.3)
    values = metrics(options.ip4)
    result['accounted'] = bool(values) and values.get(
        'net.frame_outcomes') == values.get('net.frames_received')
    result['counters'] = {name.removeprefix(
        'net.'): values.get(name, 0) for name in COUNTERS}
    # On a clean wire nothing has to be repaired: a counter that says something was is a finding. (Our FIN waiting
    # for the acknowledgement of the last data showed here, as one or two retransmission timeouts a cell.)
    repaired = {name: value for name,
                value in result['counters'].items() if value}
    if options.clean and repaired and 'trouble' not in result:
        result['trouble'] = 'on a clean wire: ' + \
            ', '.join(f'{name} {value}' for name, value in repaired.items())
    if options.clean and unanswered and 'trouble' not in result:
        result['trouble'] = f'on a clean wire: {unanswered} datagrams or pings not answered'
    # A refused connection on a churn is the pool full of what was released: on any wire, a finding.
    if options.workload == 'admin churn' and result['counters'].get('tcp_connections_refused') \
            and 'trouble' not in result:
        result['trouble'] = f"admin churn: {result['counters']['tcp_connections_refused']} connections refused"
    print('CELL ' + json.dumps(result), flush=True)
    return 0 if result['identical'] and result['accounted'] and 'trouble' not in result else 1


# ---- the reference: the kernel against the kernel ------------------------------------------------------------------

REFERENCE_V4 = ('192.0.2.1', '192.0.2.2')
REFERENCE_V6 = ('2001:db8:0:1::1', '2001:db8:0:1::2')
# What the kernel counts of its own repairs (/proc/net/netstat, per namespace).
KERNEL_COUNTERS = {'TCPTimeouts': 'timeouts', 'TCPFastRetrans': 'fast retransmits', 'TCPLossProbes': 'loss probes',
                   'TCPSlowStartRetrans': 'slow-start retransmits'}


def netem_of(spec, seed):
    """host_node's SPEC as the arguments of tc's netem: the same wire, as near as netem has it."""
    fields = dict(part.split('=', 1)
                  for part in spec.split(',')) if spec else {}
    words = []
    if 'reorder' in fields:
        # netem sends the given share at once and delays the rest: "20 % held back by 3 ms" is 80 % at once.
        words += ['delay', fields.get('hold', '1ms'), 'reorder',
                  f"{100 - float(fields['reorder'].rstrip('%')):g}%"]
    elif 'delay' in fields:
        words += ['delay', fields['delay']] + \
            ([fields['jitter']] if 'jitter' in fields else [])
    for ours, theirs in (('loss', 'loss'), ('dup', 'duplicate'), ('corrupt', 'corrupt'), ('rate', 'rate'),
                         ('queue', 'limit')):
        if ours in fields:
            words += [theirs, fields[ours]]
    return words + (['seed', str(seed)] if words else [])


def reference_interface(name, index, mtu, netem):
    """One end of the veth pair: its addresses, no segmentation offload (netem is to see packets), the wire."""
    commands = [['ip', 'addr', 'add', f'{REFERENCE_V4[index]}/24', 'dev', name],
                ['ip', '-6', 'addr', 'add',
                    f'{REFERENCE_V6[index]}/64', 'dev', name, 'nodad'],
                ['ip', 'link', 'set', 'dev', name, 'mtu', str(mtu), 'up'],
                ['ip', 'link', 'set', 'dev', 'lo', 'up'],
                ['ethtool', '-K', name, 'tso', 'off', 'gso', 'off', 'gro', 'off']]
    if netem:
        commands.append(['tc', 'qdisc', 'add', 'dev',
                        name, 'root', 'netem'] + netem)
    for command in commands:
        done = subprocess.run(command, capture_output=True, text=True)
        if done.returncode != 0:
            sys.exit(
                f"live_matrix: {' '.join(command)}: {done.stderr.strip()}")


def kernel_counters():
    values = {}
    with open('/proc/net/netstat') as netstat:
        lines = netstat.read().splitlines()
    for names, numbers in zip(lines[0::2], lines[1::2]):
        for name, number in zip(names.split()[1:], numbers.split()[1:]):
            if name in KERNEL_COUNTERS:
                values[KERNEL_COUNTERS[name]] = int(number)
    return values


def on_one_processor():
    """Both ends of a veth pair on one processor: a sender that moves between two has its packets queued on both,
    and they arrive out of order - retransmissions on a wire that lost nothing, and nothing to do with TCP."""
    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})


def reference_server(options):
    """The node's stand-in: its echo, source and admin services on the kernel's TCP, in a namespace of its own."""
    on_one_processor()
    print('namespace', flush=True)
    sys.stdin.readline()   # the other end has moved our interface here
    reference_interface('ref1', 1, options.mtu, options.netem)
    # Not the host's, which this namespace started with: half of the data is sent from here.
    subprocess.run(['sysctl', '-qw', CUBIC], check=True)

    def echo_back(connection):
        with connection:
            try:
                while chunk := connection.recv(65536):
                    connection.sendall(chunk)
            except OSError:
                pass

    def source(connection):
        stream = source_table() * 32
        with connection:
            try:
                while True:
                    connection.sendall(stream)
            except OSError:
                pass

    def admin(connection):
        with connection:   # closed from this end first, as the node does
            try:
                connection.recv(4096)
                connection.sendall(b'end\n')
            except OSError:
                pass

    def accept(listener, serve):
        while True:
            connection, _ = listener.accept()
            threading.Thread(target=serve, args=(
                connection,), daemon=True).start()

    def answer(datagram):
        while True:
            payload, sender = datagram.recvfrom(65536)
            datagram.sendto(payload, sender)

    for family, address in ((socket.AF_INET, REFERENCE_V4[1]), (socket.AF_INET6, REFERENCE_V6[1])):
        for port, serve in ((ECHO_PORT, echo_back), (SOURCE_PORT, source), (ADMIN_PORT, admin)):
            listener = socket.socket(family, socket.SOCK_STREAM)
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((address, port))
            listener.listen(8)
            threading.Thread(target=accept, args=(
                listener, serve), daemon=True).start()
        datagram = socket.socket(family, socket.SOCK_DGRAM)
        datagram.bind((address, UDP_ECHO_PORT))
        threading.Thread(target=answer, args=(datagram,), daemon=True).start()
    print('ready', flush=True)
    sys.stdin.readline()   # closed: the workload is over
    print('COUNTED ' + json.dumps(kernel_counters()), flush=True)
    return 0


def reference_cell(options):
    """Inside a fresh namespace: this end with the kernel's settings, the node's services behind a veth pair."""
    on_one_processor()
    # The server's end has the wire out of the node's place (--netem-back); this end the wire into it.
    server = subprocess.Popen(['unshare', '-n', sys.executable, '-B', str(Path(__file__).resolve()),
                               '--reference-server', '--mtu', str(options.mtu)]
                              + [f'--netem={word}' for word in options.netem_back],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    result = {'seconds': [], 'identical': True, 'counters': {}}
    try:
        if server.stdout.readline().strip() != 'namespace':
            sys.exit('live_matrix: the reference server did not start')
        for command in (['ip', 'link', 'add', 'ref0', 'type', 'veth', 'peer', 'name', 'ref1'],
                        ['ip', 'link', 'set', 'ref1', 'netns', str(server.pid)]):
            subprocess.run(command, check=True)
        reference_interface('ref0', 0, options.mtu, options.netem)
        for setting in options.sysctl:
            subprocess.run(['sysctl', '-qw', setting], check=True)
        server.stdin.write('go\n')
        server.stdin.flush()
        if server.stdout.readline().strip() != 'ready':
            sys.exit('live_matrix: the reference server did not come up')
        # This end's kernel is in the place of the node cell's: the client. What it counts is what the node cell's
        # kernel is held against (net_ns.py prints the same for the node).
        before = net_ns.kernel_counters()
        for node in (REFERENCE_V4[1], REFERENCE_V6[1]):
            # The neighbours first, as the node's cell has them (net_ns.py waits for a ping): a lost ARP request
            # is a second of address resolution, not of TCP.
            for _ in range(20):
                if subprocess.run(['ping', '-c', '1', '-W', '1', node], capture_output=True).returncode == 0:
                    break
            datagrams(node)
        work(options, (REFERENCE_V4[1], REFERENCE_V6[1]), result)
        result['kernel'] = net_ns.counted_since(before)
        server.stdin.close()
        for line in server.stdout:
            if line.startswith('COUNTED '):
                result['counters'] = json.loads(line[8:])
    finally:
        server.kill()
    print('CELL ' + json.dumps(result), flush=True)
    return 0


def run_reference(options, kernel, wire):
    settings, mtu = kernel.settings, kernel.mtu
    command = ['unshare', '-Urn', sys.executable, '-B', str(Path(__file__).resolve()), '--reference-cell',
               '--mtu', str(mtu), '--megabytes', str(
                   options.megabytes), '--patience', str(options.patience),
               '--parallel', str(wire.parallel), '--workload', wire.workload]
    command += [f'--sysctl={setting}' for setting in settings]
    command += [f'--netem={word}' for word in netem_of(
        wire.into, options.seed)]
    command += [f'--netem-back={word}' for word in netem_of(
        wire.out, options.seed)]
    try:
        done = subprocess.run(command, capture_output=True,
                              text=True, timeout=options.patience * 12)
    except subprocess.TimeoutExpired:
        return {'seconds': [], 'counters': {}, 'trouble': 'did not end'}
    for line in done.stdout.splitlines():
        if line.startswith('CELL '):
            return json.loads(line[5:])
    return {'seconds': [], 'counters': {}, 'trouble': (done.stderr.strip().splitlines() or ['no result'])[-1]}


# ---- the matrix ----------------------------------------------------------------------------------------------------

def capture_name(kernel, wire, seed):
    """The file a cell's capture goes to (--pcap): its kernel, wire and seed, in letters a shell takes as they are."""
    words = ''.join(letter if letter.isalnum()
                    else '_' for letter in f'{kernel.name}__{wire.name}')
    return f"{'_'.join(part for part in words.split('_') if part)}_seed{seed}.pcap"


def run_cell(options, kernel, wire):
    settings, mtu = kernel.settings, kernel.mtu
    spec_in, spec_out = wire.into, wire.out
    here = Path(__file__).resolve().parent
    command = [sys.executable, '-B',
               str(here / 'net_ns.py'), '--node', options.node, '--mtu', str(mtu)]
    for setting in settings:
        command += ['--sysctl', setting]
    if options.through_bridge or wire.fault:
        # The same wire outside the node: net_bridge between the kernel's device and the node's descriptor (on a
        # clean wire too - a bridge that changed anything would show in the node's repair counters).
        command += ['--bridge', str(Path(options.node).resolve().parent / 'net_bridge'),
                    '--bridge-arg=--seed', f'--bridge-arg={options.seed}']
        # a is the kernel's end: a to b is into the node.
        if spec_in:
            command += ['--bridge-arg=--a-to-b', f'--bridge-arg={spec_in}']
        if spec_out:
            command += ['--bridge-arg=--b-to-a', f'--bridge-arg={spec_out}']
        if wire.fault:
            command += ['--bridge-arg=--b-fault', f'--bridge-arg={wire.fault}']
    elif spec_in or spec_out:
        if spec_in:
            command += ['--node-arg=--impair-in', f'--node-arg={spec_in}']
        if spec_out:
            command += ['--node-arg=--impair-out', f'--node-arg={spec_out}']
        command += ['--node-arg=--impair-seed', f'--node-arg={options.seed}']
    if options.pcap:
        # one capture a cell, of what the node read and wrote: what a counter of the kernel's was moved by
        Path(options.pcap).mkdir(parents=True, exist_ok=True)
        command += ['--pcap', str(Path(options.pcap) /
                                  capture_name(kernel, wire, options.seed))]
    command += ['--', sys.executable, '-B', str(Path(__file__).resolve()), '--cell', '--ip4', '{ip4}', '--ip6', '{ip6}',
                '--megabytes', str(options.megabytes), '--patience', str(options.patience),
                '--parallel', str(wire.parallel), '--workload', wire.workload]
    if wire.fault:
        command += ['--brief']
    if judged(wire) is CLEAN:
        command += ['--clean']
    try:
        done = subprocess.run(command, capture_output=True,
                              text=True, timeout=options.patience * 12)
    except subprocess.TimeoutExpired:
        return {'identical': False, 'trouble': 'the cell did not end', 'seconds': [], 'counters': {}}, 1
    result = {'identical': False, 'trouble': 'no result',
              'seconds': [], 'counters': {}}
    for line in done.stdout.splitlines():
        if line.startswith('CELL '):
            result = json.loads(line[5:])
    for line in done.stderr.splitlines():
        if line.startswith('net_ns: kernel counted '):
            result['kernel'] = json.loads(
                line.removeprefix('net_ns: kernel counted '))
    if done.returncode != 0 and 'trouble' not in result:
        reported = [line.strip() for line in done.stderr.splitlines() if 'reported' in line or 'WireCheck' in line
                    or 'Sanitizer' in line or 'sysctl' in line or 'accounting' in line]
        unaccounted = not result.get('accounted', True)
        result['trouble'] = '; '.join(reported[:3]) or ('a frame without an outcome' if unaccounted
                                                        else f'the run ended with status {done.returncode}')
    return result, done.returncode


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--node', help='the host_node_static binary')
    parser.add_argument('--full', action='store_true',
                        help='every kernel setting on every wire')
    parser.add_argument('--megabytes', type=int, default=1,
                        help='echoed each way, per family (default 1)')
    parser.add_argument('--seed', type=int, default=1,
                        help="the bad wire's seed (default 1)")
    parser.add_argument('--patience', type=int, default=60,
                        help='seconds a connection may stay silent (default 60)')
    parser.add_argument('--through-bridge', action='store_true',
                        help="the bad wire as a process of its own (net_bridge, beside the node's binary) between "
                             "the kernel's device and the node, not inside the node")
    parser.add_argument('--reference', action='store_true',
                        help='also run every cell with the kernel on both ends, and print its seconds and counters')
    parser.add_argument('--only', metavar='TEXT',
                        help='run only the cells whose kernel setting or wire contains TEXT')
    parser.add_argument('--pcap', metavar='DIR',
                        help="keep a capture of every cell's node in DIR, one file a cell (kernel, wire, seed in its "
                             "name): short runs only, a megabyte echo is some 30 MB")
    parser.add_argument('--record', metavar='FILE',
                        help='write every cell as a line of JSON to FILE: its kernel and wire, what the node and the '
                             "kernel counted, and the reference's - the data the kernel's rules are drawn from")
    parser.add_argument('--reference-cell',
                        action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--reference-server',
                        action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--netem', action='append',
                        default=[], help=argparse.SUPPRESS)
    parser.add_argument('--netem-back', action='append',
                        default=[], help=argparse.SUPPRESS)
    parser.add_argument('--parallel', type=int, default=1,
                        help=argparse.SUPPRESS)
    parser.add_argument('--sysctl', action='append',
                        default=[], help=argparse.SUPPRESS)
    parser.add_argument('--mtu', type=int, default=1500,
                        help=argparse.SUPPRESS)
    parser.add_argument('--cell', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--workload', choices=WORKLOADS,
                        default='echo', help=argparse.SUPPRESS)
    parser.add_argument('--brief', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--clean', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--ip4', help=argparse.SUPPRESS)
    parser.add_argument('--ip6', help=argparse.SUPPRESS)
    parser.add_argument('--self-test', action='store_true',
                        help="the verdict and the cells against made-up results: no network, no node")
    parser.add_argument('--guest', metavar='IMAGE', action='append', default=[],
                        help="one more row: another operating system's TCP as the peer, a guest booted from IMAGE "
                             'under qemu on the node\'s link (guest_peer.py: echo both ways, the node as the active '
                             'opener too); repeat it for more guests')
    options = parser.parse_args()
    if options.self_test:
        return self_test()
    if options.cell:
        return cell(options)
    if options.reference_server:
        return reference_server(options)
    if options.reference_cell:
        return reference_cell(options)
    if not options.node:
        parser.error('--node is needed')

    available = available_controls()
    for kernel in KERNELS:
        if kernel.needs and kernel.needs not in available and (not options.only or options.only in kernel.name):
            print(f"{kernel.name}: left out - the congestion control {kernel.needs} is not loaded (as root: modprobe "
                  f"tcp_{kernel.needs})")
    cells = cells_of(options.full, options.only, available)
    kept = net_ns.kernel_counters()
    for wire in BROKEN_NODES:
        if missing := unknown_to(kept, wire):
            print(
                f"{wire.name}: left out - this kernel does not count {', '.join(missing)}")
            cells = [cell for cell in cells if cell[1] is not wire]
    failed = 0
    print('kernel'.ljust(24) + 'wire'.ljust(28) + 'IPv4 s'.rjust(8) + 'IPv6 s'.rjust(8) + '  what the node counted'
          + ('   | Linux to Linux: IPv4 s, IPv6 s, what the echoing end counted' if options.reference else ''))
    for kernel, wire in cells:
        result, status = run_cell(options, kernel, wire)
        seconds = result.get('seconds', []) + ['-', '-']
        counted = ', '.join(f'{name.removeprefix("tcp_")} {value}' for name, value in result.get('counters', {}).items()
                            if value)
        findings = kernel_findings(judged(wire).name, unexplained(result))
        if findings and 'trouble' not in result:
            result['trouble'] = '; '.join(findings)
        good, note = verdict(wire, result, status, findings)
        failed += 0 if good else 1
        beside = ''
        # (a self-test's wire is the node's yardstick only: the kernel against itself is not judged by it)
        if options.reference and not wire.must_fail_as_clean:
            reference = run_reference(options, kernel, wire)
            theirs = reference.get('seconds', []) + ['-', '-']
            said = ', '.join(f'{name} {value}' for name, value in reference.get(
                'counters', {}).items() if value)
            beside = (f"   | {theirs[0]!s:>5}{theirs[1]!s:>6}  {said or '-'}"
                      + (f" ({reference['trouble']})" if 'trouble' in reference else '')
                      + ('' if reference.get('identical', True) else ' (NOT IDENTICAL)'))
        print(f"{kernel.name:24}{wire.name:28}{seconds[0]!s:>8}{seconds[1]!s:>8}  {counted or '-'}{beside}"
              + (f'   {note}' if note else ''), flush=True)
        if options.record:
            with open(options.record, 'a') as record:
                record.write(json.dumps({'kernel': kernel.name, 'wire': wire.name, 'node': result,
                                         'must_fail_as_clean': wire.must_fail_as_clean,
                                         'reference': reference if beside else None}) + '\n')
    for image in options.guest:
        failed += 0 if guest_row(options, image) else 1
    print(f'\n{len(cells) + len(options.guest)} cells, {failed} failed')
    return 1 if failed else 0


def guest_row(options, image):
    """A row with a guest as the peer (guest_peer.py), clean wire: the seconds of its three transfers."""
    with tempfile.NamedTemporaryFile(suffix='.json') as record:
        status = subprocess.run([sys.executable, '-B', str(Path(__file__).resolve().parent / 'guest_peer.py'),
                                 '--node', options.node, '--image', image, '--megabytes', str(
                                     options.megabytes),
                                 '--record', record.name], capture_output=True, text=True)
        said = Path(record.name).read_text()
    result = json.loads(said) if said else {}
    seconds = '  '.join(f"{t['seconds']}" for t in result.get('transfers', []))
    good = status.returncode == 0
    note = '' if good else ('skipped: ' if status.returncode ==
                            2 else 'FAILED: ') + status.stdout.strip()[-400:]
    print(f"{'guest ' + Path(image).stem:24}{'clean':28}{seconds or '-':>16}  {note}", flush=True)
    if options.record:
        with open(options.record, 'a') as out:
            out.write(json.dumps(
                {'guest': image, 'status': status.returncode, 'node': result}) + '\n')
    return good or status.returncode == 2


if __name__ == '__main__':
    sys.exit(main())

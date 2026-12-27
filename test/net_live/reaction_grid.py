#!/usr/bin/env python3
"""Linux as the reference for single reactions: one stimulus at a time, played to the kernel and to the node, and what
each sends back put side by side.

    reaction_grid.py --node build/clang/net_live/host_node_static [--only TEXT] [--observe 0.7] [--record FILE]

A row is one fresh connection brought into a state (ESTABLISHED; SYN-RECEIVED: the SYN-ACK not acknowledged; or one of
the closing states, CLOSE-WAIT, LAST-ACK, FIN-WAIT-2 and TIME-WAIT), one segment the peer sends there, and
whatever comes back within the observation time (0.7 s: past either side's delayed acknowledgement). The same row
runs twice, in one private namespace (`unshare -Urn`, no privilege):

    the kernel  this script owns tap device `tapk` and plays 192.0.2.2 to the kernel at 192.0.2.1 - its TCP on ports
                8081 (taken and dropped; closed when the peer has), 8082 (as much as can be sent), 8084 (shut for
                writing as accepted, then taken and dropped) and 8085 (taken and dropped, never closed), as the node
                serves them
    the node    host_node_static --fd on a SOCK_SEQPACKET pair: the script plays 192.0.2.1 to the node at 192.0.2.2

The kernel's settings for the comparison: tcp_rfc1337=1 (a RST in TIME-WAIT is not taken), tcp_invalid_ratelimit=0
and icmp_ratelimit=0 (otherwise Linux answers one unacceptable segment in 500 ms and the next reads as "nothing"),
tcp_challenge_ack_limit at its largest, and the IPv6 of the device off (its discovery is no reaction). The peer's
SYN offers the MSS alone - no window scaling, SACK or timestamps - so the reactions are about sequence space, not
options; the ack and window rows say the rest.

Each reaction is reduced to a class: the segments sent, in order, each as its flags, its SEQ against the target's
SND.NXT, its ACK against its RCV.NXT, the octets it carries, and whether it left at once (within 25 ms) or later
("delayed"); "nothing" when nothing came. A row where the two classes differ is listed with its triage (TRIAGE): an RFC
choice both make differently (each allowed), a documented deviation of the stack, or a Linux quirk - recorded with the
two classes it was triaged with, so that a row whose reaction changes again is not hidden by it. A difference other than
the triaged one is a FINDING, and the exit status is 1. Rows come from RFC 9293 section 3.10.7.4 (the acceptability of a
segment against RCV.NXT and RCV.WND, the RST, SYN and ACK checks, the FIN) and RFC 5961 (challenge ACKs), plus two
window-update rows (SND.WL1/SND.WL2: an update older than the last one is not taken).

Whether a segment left at once is read from the PC's clock, for the kernel's timers run on no other, and a PC short of
time makes "now" read "delayed" (never the reverse). So an echo request follows each stimulus: both targets answer it at
once and after the stimulus. "delayed" beside a late echo reply says nothing about the target, and the row is played
again (play()); one that was late in every play is said to be not judged, and is no finding.

--record FILE writes both classes of every row as JSON lines (the table the comparison will be checked against in
ctest one day). Options only; no environment variable is read. Needs scapy.
"""
import argparse
import fcntl
import json
import os
import select
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

KERNEL_IP, NODE_IP = '192.0.2.1', '192.0.2.2'
KERNEL_MAC, NODE_MAC = '02:00:00:00:00:01', '02:00:00:00:00:02'
SINK_PORT, SOURCE_PORT, CLOSE_FIRST_PORT, HOLD_PORT = 8081, 8082, 8084, 8085
PEER_ISS = 100000
PEER_WINDOW = 8000
MSS = 1000
AT_ONCE = 0.025
# An echo reply later than this, or the kernel's sink closing later: the play was late. Under AT_ONCE, so that what was
# sent just before is still read as "now".
LATE = 0.02
PLAYS = 10
# When the kernel's sink closed its connections: a thread of this script, for which no echo reply speaks.
SINK_CLOSED = []

TUNSETIFF = 0x400454ca
IFF_TAP, IFF_NO_PI = 0x0002, 0x1000


def sh(*command):
    subprocess.run(command, check=True, capture_output=True, text=True)


# -------------------------------------------------------------------------------------------------------------------
# The two ends a row talks to: frames in, frames out, ARP answered on the way.
# -------------------------------------------------------------------------------------------------------------------

class Wire:
    """The script's side of a link to a target: it is `ours` (IP and hardware address), the target `theirs`."""

    def __init__(self, name, send, receive, fileno, ours, theirs):
        self.name, self._send, self._receive, self._fileno = name, send, receive, fileno
        self.our_ip, self.our_mac = ours
        self.their_ip, self.their_mac = theirs

    def send(self, packet):
        from scapy.layers.l2 import Ether
        self._send(bytes(Ether(src=self.our_mac, dst=self.their_mac) / packet))

    def frames(self, seconds, until=None):
        """Every frame the target sends within `seconds`, with the time it came; ARP for us answered, not kept. With
        `until`, a function of a frame: up to the first it holds for."""
        from scapy.layers.l2 import ARP, Ether
        end = time.monotonic() + seconds
        seen = []
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return seen
            ready, _, _ = select.select([self._fileno], [], [], left)
            if not ready:
                continue
            at = time.monotonic()
            frame = Ether(self._receive())
            if frame.haslayer(ARP) and frame[ARP].op == 1 and frame[ARP].pdst == self.our_ip:
                self._send(bytes(Ether(src=self.our_mac, dst=frame.src) /
                                 ARP(op=2, hwsrc=self.our_mac, psrc=self.our_ip, hwdst=frame.src,
                                     pdst=frame[ARP].psrc)))
                continue
            seen.append((at, frame))
            if until and until(frame):
                return seen

    def drain(self, seconds=0.05):
        self.frames(seconds)


def kernel_wire():
    """tapk, the kernel at 192.0.2.1 behind it; its two services."""
    sh('ip', 'link', 'set', 'lo', 'up')
    sh('ip', 'tuntap', 'add', 'dev', 'tapk', 'mode', 'tap')
    sh('ip', 'link', 'set', 'tapk', 'address', KERNEL_MAC)
    for setting in ('net.ipv6.conf.tapk.disable_ipv6=1', 'net.ipv4.tcp_rfc1337=1', 'net.ipv4.tcp_invalid_ratelimit=0',
                    'net.ipv4.icmp_ratelimit=0', 'net.ipv4.tcp_challenge_ack_limit=2147483647',
                    'net.ipv4.tcp_timestamps=0', 'net.ipv4.tcp_sack=0', 'net.ipv4.tcp_window_scaling=0'):
        key, value = setting.split('=')
        Path('/proc/sys/' + key.replace('.', '/')).write_text(value)
    sh('ip', 'addr', 'add', KERNEL_IP + '/24', 'dev', 'tapk')
    sh('ip', 'link', 'set', 'tapk', 'up')
    fd = os.open('/dev/net/tun', os.O_RDWR)
    fcntl.ioctl(fd, TUNSETIFF, struct.pack(
        '16sH', b'tapk', IFF_TAP | IFF_NO_PI))
    serve(KERNEL_IP)
    return Wire('kernel', lambda frame: os.write(fd, frame), lambda: os.read(fd, 65536), fd,
                (NODE_IP, NODE_MAC), (KERNEL_IP, KERNEL_MAC))


def serve(address):
    """The kernel's 8081 (what arrives is read and dropped), 8082 (as much as the peer takes), 8084 (shut for
    writing as accepted, then read and dropped) and 8085 (read and dropped, never closed: CLOSE-WAIT after the peer's
    FIN), as the node's."""
    def listener(port, work):
        server = socket.socket()
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((address, port))
        server.listen(64)

        def accept():
            while True:
                connection, _ = server.accept()
                threading.Thread(target=work, args=(
                    connection,), daemon=True).start()
        threading.Thread(target=accept, daemon=True).start()

    def sink(connection):
        # Closed when the peer has closed, as the node's sink does (TcpSink).
        try:
            while connection.recv(65536):
                pass
        except OSError:
            pass
        SINK_CLOSED.append(time.monotonic())
        connection.close()

    def source(connection):
        block = bytes(range(256)) * 64
        try:
            while True:
                connection.sendall(block)
        except OSError:
            pass

    held = []

    def hold(connection):
        # Kept, so that the socket is not closed when the thread ends: CLOSE-WAIT until the peer resets it.
        held.append(connection)
        try:
            while connection.recv(65536):
                pass
        except OSError:
            pass
    listener(SINK_PORT, sink)
    listener(SOURCE_PORT, source)

    def close_first(connection):
        # RFC 9293's CLOSE, as the node's: the sending ends, the receiving goes on (shutdown(SHUT_WR)). A close() here
        # would orphan the socket, and Linux's orphan in FIN-WAIT-2 is a time-wait socket that resets new data
        # (tcp_timewait_state_process, net/ipv4/tcp_minisocks.c) - RFC 1122's SHLD-3, as the stack resets one its
        # application has let go of (docs/Net/Tcp.md); the node holds this one.
        connection.shutdown(socket.SHUT_WR)
        sink(connection)
    listener(CLOSE_FIRST_PORT, close_first)
    listener(HOLD_PORT, hold)


def node_wire(node, log):
    """host_node_static on one end of a SOCK_SEQPACKET pair; the script on the other."""
    ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    process = subprocess.Popen([node, '--fd', str(theirs.fileno()), '--mac', NODE_MAC], pass_fds=[theirs.fileno()],
                               stdout=log, stderr=subprocess.STDOUT)
    theirs.close()
    wire = Wire('node', ours.send, lambda: ours.recv(65536), ours.fileno(), (KERNEL_IP, KERNEL_MAC),
                (NODE_IP, NODE_MAC))
    wire.process = process
    # its first passes: discovery and reports, none of them a reaction
    wire.drain(1.0)
    return wire


# -------------------------------------------------------------------------------------------------------------------
# A connection in a state, a stimulus, a class.
# -------------------------------------------------------------------------------------------------------------------

def echo_reply(frame):
    from scapy.layers.inet import ICMP
    return frame.haslayer(ICMP) and frame[ICMP].type == 0


class Connection:
    """The peer's side of one connection to the target: the sequence space both ways, as the peer knows it."""

    def __init__(self, wire, port, sport):
        self.wire, self.port, self.sport = wire, port, sport
        self.rcv_nxt = PEER_ISS + 1   # the target's RCV.NXT: our next sequence number
        self.snd_nxt = None           # the target's SND.NXT, from what it sent
        self.snd_una = None           # what we have acknowledged of it
        self.their_window = None

    def segment(self, flags, seq=None, ack=None, data=b'', window=PEER_WINDOW, options=()):
        from scapy.layers.inet import IP, TCP
        return (IP(src=self.wire.our_ip, dst=self.wire.their_ip) /
                TCP(sport=self.sport, dport=self.port, flags=flags, seq=self.rcv_nxt if seq is None else seq % 2**32,
                    ack=(self.snd_una if ack is None else ack) % 2**32, window=window, options=list(options)) / data)

    def mine(self, frame):
        from scapy.layers.inet import ICMP, TCP
        if frame.haslayer(TCP):
            return frame[TCP].sport == self.port and frame[TCP].dport == self.sport
        return frame.haslayer(ICMP) and not echo_reply(frame)

    def echo_request(self):
        from scapy.layers.inet import ICMP, IP
        return IP(src=self.wire.our_ip, dst=self.wire.their_ip) / ICMP(type='echo-request', id=self.sport)

    def open(self, window=PEER_WINDOW, complete=True):
        """The handshake. Completed, its third step comes a second after the SYN-ACK: the kernel takes that second
        as its first round-trip time; the node sends its SYN-ACK again on the timer just before (an initial RTO of
        1 s, RFC 6298 section 2.1), takes no sample (Karn) and starts at 3 s (RFC 6298 (5.7)). Either way the
        retransmission timeouts stay past a row's watch - an unacknowledged FIN (LAST-ACK) is not sent again
        within it. `complete` False
        leaves the target in SYN-RECEIVED at once: its SYN-ACK not acknowledged, RCV.WND the SYN-ACK's (both send it
        again after an initial RTO of 1 s - RFC 6298 section 2.1 - past the watch)."""
        from scapy.layers.inet import TCP
        self.wire.send(self.segment('S', seq=PEER_ISS, ack=0,
                       window=window, options=[('MSS', MSS)]))

        def syn_ack(frame):
            return self.mine(frame) and frame.haslayer(TCP) and frame[TCP].flags.S and frame[TCP].flags.A
        for _, frame in self.wire.frames(1.0, until=None if complete else syn_ack):
            if syn_ack(frame):
                self.snd_nxt = self.snd_una = (frame[TCP].seq + 1) % 2**32
                self.their_window = frame[TCP].window
                if complete:
                    self.wire.send(self.segment('A', window=window))
                    self.probe_window()
                return True
        return False

    def probe_window(self):
        """RCV.WND as the target has it now (its SYN-ACK's may be smaller): an old duplicate - the octet below
        RCV.NXT, the SYN's - is answered with an acknowledgement that carries it (RFC 9293 section 3.10.7.4). One
        with an octet: both limit the answers to empty unacceptable segments per connection (Linux's
        tcp_oow_rate_limited, "Data packets without SYNs are not likely part of an ACK loop"), and this one must
        leave the row's own stimulus its answer."""
        from scapy.layers.inet import TCP
        self.wire.send(self.segment('PA', seq=self.rcv_nxt - 1, data=b'x'))
        frames = self.wire.frames(0.1)
        self.take(frames)
        for _, frame in frames:
            if self.mine(frame) and frame.haslayer(TCP) and not frame[TCP].flags.S:
                self.their_window = frame[TCP].window

    def take(self, frames):
        """Follow what the target sent: SND.NXT moves with its data and FIN, RCV.WND with what its acknowledgements
        of RCV.NXT offer (the acknowledgement of our FIN may offer the octet the FIN took again)."""
        from scapy.layers.inet import TCP
        for _, frame in frames:
            if self.mine(frame) and frame.haslayer(TCP):
                tcp = frame[TCP]
                if tcp.flags.A and not tcp.flags.S and tcp.ack == self.rcv_nxt % 2**32:
                    self.their_window = tcp.window
                end = (tcp.seq + len(bytes(tcp.payload)) +
                       (1 if tcp.flags.F else 0)) % 2**32
                if (end - self.snd_nxt) % 2**32 < 2**31:
                    self.snd_nxt = end

    def close(self):
        self.wire.send(self.segment('R', ack=0))


def describe(connection, sent_at, frames, stimulus=None):
    """The reaction's class: what came back for this connection, each segment against SND.NXT and RCV.NXT. A SYN-ACK
    opens a new incarnation (a SYN that reopened TIME-WAIT): its ISS is the target's own choice, and its
    acknowledgement is said against the SYN's sequence number."""
    from scapy.layers.inet import ICMP, TCP
    parts = []
    for at, frame in frames:
        if not connection.mine(frame):
            continue
        when = 'now' if at - sent_at <= AT_ONCE else 'delayed'
        if frame.haslayer(TCP):
            tcp = frame[TCP]
            flags = ''.join(f for f in 'SFRPA' if f in str(
                tcp.flags)).replace('P', '')
            length = len(bytes(tcp.payload))
            seq = (tcp.seq - connection.snd_nxt + 2**31) % 2**32 - 2**31
            text = f'{flags} seq=SND.NXT{seq:+d}' if seq else f'{flags} seq=SND.NXT'
            if tcp.flags.S and tcp.flags.A and stimulus is not None and stimulus.haslayer(TCP):
                given = (tcp.ack - stimulus[TCP].seq + 2**31) % 2**32 - 2**31
                parts.append(f'SA seq=ISS ack=SEG.SEQ{given:+d} {when}')
                continue
            if tcp.seq == 0 and tcp.flags.R:
                # a reset to a segment without ACK: <SEQ=0><ACK=SEG.SEQ+SEG.LEN> (RFC 9293 section 3.10.7.1)
                text = f'{flags} seq=0'
            if tcp.flags.A:
                ack = (tcp.ack - connection.rcv_nxt + 2**31) % 2**32 - 2**31
                text += f' ack=RCV.NXT{ack:+d}' if ack else ' ack=RCV.NXT'
            if length:
                text += f' len>0'
            parts.append(f'{text} {when}')
        elif frame.haslayer(ICMP):
            parts.append(f'ICMP {frame[ICMP].type}/{frame[ICMP].code} {when}')
    return '; '.join(dict.fromkeys(parts)) or 'nothing'


def fin_from_peer(c):
    """Our FIN at RCV.NXT, with all of the target's data acknowledged; the target acknowledges it (at once or
    delayed) and, on the sink, closes its side too - its FIN is followed (SND.NXT) and left unacknowledged."""
    c.wire.drain(0.1)
    c.wire.send(c.segment('FA'))
    c.rcv_nxt += 1
    c.take(c.wire.frames(0.3))


def close_wait(c):
    """CLOSE-WAIT (the hold port): the target took our FIN and has not closed."""
    fin_from_peer(c)


def last_ack(c):
    """LAST-ACK (the sink): the target took our FIN and sent its own, which we do not acknowledge."""
    fin_from_peer(c)


def fin_from_target(c):
    """The close-first port's FIN, followed: SND.NXT past it."""
    c.take(c.wire.frames(0.2))


def fin_wait_2(c):
    """FIN-WAIT-2 (the close-first port): the target's FIN acknowledged, no FIN of ours."""
    fin_from_target(c)
    c.snd_una = c.snd_nxt
    c.wire.send(c.segment('A'))
    c.wire.drain(0.1)


def time_wait(c):
    """TIME-WAIT (the close-first port): the target's FIN acknowledged with our own FIN, and that acknowledged."""
    fin_from_target(c)
    c.snd_una = c.snd_nxt
    c.wire.send(c.segment('FA'))
    c.rcv_nxt += 1
    c.wire.drain(0.1)


# The closing states: where the target's connection is brought, through which port.
CLOSING = (('CLOSE-WAIT', HOLD_PORT, close_wait), ('LAST-ACK', SINK_PORT, last_ack),
           ('FIN-WAIT-2', CLOSE_FIRST_PORT, fin_wait_2), ('TIME-WAIT', CLOSE_FIRST_PORT, time_wait))


class Row:
    """A row: its name, the target's port, the stimulus (a function of the Connection), what brings the connection
    into its state first, and how long the reaction is waited for (None: --observe)."""

    def __init__(self, name, port, stimulus, setup=None, observe=None, complete=True):
        self.name, self.port, self.stimulus, self.setup, self.observe = name, port, stimulus, setup, observe
        # False: the row's state is SYN-RECEIVED (Connection.open)
        self.complete = complete


def at(offset, flags, length=0, ack=None):
    """A stimulus at RCV.NXT + `offset` (a function of the connection: RCV.WND is the target's)."""
    def make(c):
        seq = c.rcv_nxt + (offset(c) if callable(offset) else offset)
        return c.segment(flags, seq=seq, data=b'x' * length, ack=None if ack is None else ack(c))
    return make


# RCV.NXT + RCV.WND: the first octet beyond the window
EDGE = (lambda c: c.their_window)
EDGE_1 = (lambda c: c.their_window - 1)      # the last octet in it
POSITIONS = (('RCV.NXT-1000', -1000), ('RCV.NXT-1', -1), ('RCV.NXT', 0), ('RCV.NXT+1', 1),
             ('RCV.NXT+RCV.WND-1', EDGE_1), ('RCV.NXT+RCV.WND', EDGE))
KINDS = (('ACK', 'A', 0), ('data', 'PA', 10), ('FIN', 'FA', 0), ('RST', 'R', 0), ('RST+ACK', 'RA', 0),
         ('SYN', 'S', 0), ('data, no ACK bit', 'P', 10))


def ack_rows():
    """SEG.ACK against SND.UNA and SND.NXT (RFC 9293 section 3.10.7.4, fifth; RFC 5961 section 5.2)."""
    return [
        Row('ESTABLISHED: ACK of data never sent (SND.NXT+1)', SINK_PORT,
            at(0, 'A', ack=lambda c: c.snd_nxt + 1)),
        Row('ESTABLISHED: data with an ACK of data never sent', SINK_PORT,
            at(0, 'PA', 10, ack=lambda c: c.snd_nxt + 1)),
        Row('ESTABLISHED: ACK one below SND.UNA (a duplicate)', SINK_PORT,
            at(0, 'A', ack=lambda c: c.snd_una - 1)),
        Row('ESTABLISHED: data with an ACK 2^30 below SND.UNA (older than any window)', SINK_PORT,
            at(0, 'PA', 10, ack=lambda c: c.snd_una - 2**30)),
    ]


def window_rows():
    """SND.WL1 and SND.WL2 (RFC 9293 section 3.10.7.4, the window update): the target has data to send and a closed
    window; an update it must not take opens the window - and whether data follows at once is the reaction. Watched
    for 0.1 s: a zero-window probe comes later (a retransmission timeout, at least 200 ms on both) and is not what
    the row asks."""
    def shut(c):
        # The target sends until our window of 2000 is full; we acknowledge all of it with a window of 0.
        c.take(c.wire.frames(0.3))
        c.snd_una = c.snd_nxt
        c.wire.send(c.segment('A', window=0))
        c.wire.drain(0.1)

    def shut_after_data_ahead(c):
        # Data of ours parked ahead of RCV.NXT carries the ACK and the shut window: SND.WL1 moves to its SEQ.
        shut(c)
        c.wire.send(c.segment('PA', seq=c.rcv_nxt +
                    100, data=b'y' * 10, window=0))
        c.wire.drain(0.1)

    def shut_then_data(c):
        # In-order data of ours after the shut window: SND.WL1 is its SEQ, and RCV.NXT moves past it.
        shut(c)
        c.wire.send(c.segment('PA', data=b'y' * 10, window=0))
        c.rcv_nxt += 10
        c.wire.drain(0.1)
    return [
        Row('window update with an older ACK (SEG.ACK < SND.WL2), window opened', SOURCE_PORT,
            lambda c: c.segment('A', ack=c.snd_una - 1, window=4000), setup=shut, observe=0.1),
        # a newer SEQ passes the SND.WL1 test: only SND.UNA =< SEG.ACK keeps the update out (B103)
        Row('window update with a newer SEQ and an ACK behind SND.UNA, window opened', SOURCE_PORT,
            lambda c: c.segment('A', ack=c.snd_una - 1, window=4000), setup=shut_then_data, observe=0.1),
        Row('window update with an older SEQ (SEG.SEQ < SND.WL1), window opened', SOURCE_PORT,
            lambda c: c.segment('A', window=4000), setup=shut_after_data_ahead, observe=0.1),
        Row('window update, current (the control: it must be taken)', SOURCE_PORT,
            lambda c: c.segment('A', window=4000), setup=shut, observe=0.1),
    ]


def rows():
    grid = []
    for kind, flags, length in KINDS:
        for place, offset in POSITIONS:
            grid.append(
                Row(f'ESTABLISHED: {kind} at {place}', SINK_PORT, at(offset, flags, length)))
    for kind, flags, length in KINDS:
        for place, offset in POSITIONS:
            grid.append(Row(f'SYN-RECEIVED: {kind} at {place}', SINK_PORT, at(offset, flags, length),
                            complete=False))
    for state, port, setup in CLOSING:
        for kind, flags, length in KINDS:
            for place, offset in POSITIONS:
                grid.append(Row(f'{state}: {kind} at {place}', port, at(
                    offset, flags, length), setup=setup))
    return grid + ack_rows() + window_rows()


# What differs and why: for each row, the two classes the difference was triaged with - the kernel's, the node's - and
# the reason. A difference is triaged only when both classes are those: a row whose node (or kernel) reaction changed
# is a FINDING again, as is a row without an entry. Linux's reasons are from v6.12 (net/ipv4/tcp_input.c,
# tcp_minisocks.c).
FIN_AT_ONCE = ('an RFC choice: the node acknowledges a FIN at once and sends its own FIN when the service closes, a '
               'segment later; Linux delays the acknowledgement and the close of the service puts its FIN on it (one '
               'FIN+ACK)')
SYN_IN_HANDSHAKE = ('a documented deviation (docs/Net/Conformance.md, "RFC 5961 sections 3.2 and 4.2 in '
                    'SYN-RECEIVED"): a SYN in the window of a handshake in the backlog is challenged (RFC 5961 '
                    'section 4.2); RFC 9293 section 3.10.7.4, fourth, returns it to LISTEN, and Linux resets the '
                    'request (tcp_check_req, net/ipv4/tcp_minisocks.c: embryonic_reset, send_reset)')
QUICKACK = ('an RFC choice: the node delays the acknowledgement of in-order data (tcpDelayedAck, 40 ms; RFC 9293 '
            'section 3.8.6.3 allows up to 0.5 s), Linux acknowledges at once at the start of a connection '
            '(tcp_in_quickack_mode)')
NO_ACK_BIT = ("a Linux quirk: RFC 9293 section 3.10.7.4 asks the sequence number first - an unacceptable segment is "
              "answered with an ACK - and the ACK bit fifth, as the node does; Linux drops a segment without ACK, RST "
              "and SYN before it asks anything (tcp_rcv_established: '!th->ack && !th->rst && !th->syn'; "
              "tcp_rcv_state_process: 'if (!th->ack && !th->rst && !th->syn)')")
TEXT_AFTER_FIN = ("a Linux quirk: RFC 9293 section 3.10.7.4, seventh, ignores the segment text after the peer's FIN "
                  "(CLOSE-WAIT, CLOSING, LAST-ACK), as the node does and as Linux does for a segment at or above "
                  "RCV.NXT; one that starts below RCV.NXT falls through to the FIN-WAIT case of "
                  "tcp_rcv_state_process (step 7), whose RCV_SHUTDOWN - set by that very FIN - resets the connection "
                  "for data past RCV.NXT (LINUX_MIB_TCPABORTONDATA)")
TIME_WAIT_SYN = ("an RFC choice: RFC 6191 section 2 (RFC 9293 section 3.6.1, MAY-2) reopens TIME-WAIT for a SYN above "
                 "the last sequence number of the old incarnation - its FIN, RCV.NXT - 1, so from RCV.NXT on - and "
                 "\"silently drop[s]\" any other, as the node does; Linux reopens only above RCV.NXT "
                 "(tcp_timewait_state_process, net/ipv4/tcp_minisocks.c: 'after(TCP_SKB_CB(skb)->seq, rcv_nxt)') "
                 "and acknowledges every other segment (tcp_timewait_check_oow_rate_limit)")
TRIAGE = {
    'ESTABLISHED: data at RCV.NXT-1': (
        'A seq=SND.NXT ack=RCV.NXT+9 now', 'A seq=SND.NXT ack=RCV.NXT+9 delayed', QUICKACK),
    'ESTABLISHED: data at RCV.NXT': (
        'A seq=SND.NXT ack=RCV.NXT+10 now', 'A seq=SND.NXT ack=RCV.NXT+10 delayed', QUICKACK),
    'ESTABLISHED: FIN at RCV.NXT': (
        'FA seq=SND.NXT ack=RCV.NXT+1 now', 'A seq=SND.NXT ack=RCV.NXT+1 now; FA seq=SND.NXT ack=RCV.NXT+1 now',
        FIN_AT_ONCE),
    # In SYN-RECEIVED the FIN+ACK is sent again within the watch on both (an RTO of the round trip and 200 ms).
    'SYN-RECEIVED: data at RCV.NXT-1': (
        'A seq=SND.NXT ack=RCV.NXT+9 now', 'A seq=SND.NXT ack=RCV.NXT+9 delayed', QUICKACK),
    'SYN-RECEIVED: data at RCV.NXT': (
        'A seq=SND.NXT ack=RCV.NXT+10 now', 'A seq=SND.NXT ack=RCV.NXT+10 delayed', QUICKACK),
    'SYN-RECEIVED: FIN at RCV.NXT': (
        'FA seq=SND.NXT ack=RCV.NXT+1 now; FA seq=SND.NXT ack=RCV.NXT+1 delayed',
        'A seq=SND.NXT ack=RCV.NXT+1 now; FA seq=SND.NXT ack=RCV.NXT+1 now; FA seq=SND.NXT ack=RCV.NXT+1 delayed',
        FIN_AT_ONCE),
    'SYN-RECEIVED: SYN at RCV.NXT': ('RA seq=0 ack=RCV.NXT+1 now', 'A seq=SND.NXT ack=RCV.NXT now', SYN_IN_HANDSHAKE),
    'SYN-RECEIVED: SYN at RCV.NXT+1': ('RA seq=0 ack=RCV.NXT+2 now', 'A seq=SND.NXT ack=RCV.NXT now', SYN_IN_HANDSHAKE),
    'SYN-RECEIVED: SYN at RCV.NXT+RCV.WND-1': (
        'RA seq=0 ack=RCV.NXT+64240 now', 'A seq=SND.NXT ack=RCV.NXT now', SYN_IN_HANDSHAKE),
    'ESTABLISHED: data, no ACK bit at RCV.NXT-1000': ('nothing', 'A seq=SND.NXT ack=RCV.NXT now', NO_ACK_BIT),
    'CLOSE-WAIT: data, no ACK bit at RCV.NXT-1000': ('nothing', 'A seq=SND.NXT ack=RCV.NXT now', NO_ACK_BIT),
    'LAST-ACK: data, no ACK bit at RCV.NXT-1000': ('nothing', 'A seq=SND.NXT ack=RCV.NXT now', NO_ACK_BIT),
    'FIN-WAIT-2: data, no ACK bit at RCV.NXT-1000': ('nothing', 'A seq=SND.NXT ack=RCV.NXT now', NO_ACK_BIT),
    'FIN-WAIT-2: data at RCV.NXT-1': (
        'A seq=SND.NXT ack=RCV.NXT+9 now', 'A seq=SND.NXT ack=RCV.NXT+9 delayed', QUICKACK),
    'FIN-WAIT-2: data at RCV.NXT': (
        'A seq=SND.NXT ack=RCV.NXT+10 now', 'A seq=SND.NXT ack=RCV.NXT+10 delayed', QUICKACK),
    'CLOSE-WAIT: data at RCV.NXT-1': ('R seq=SND.NXT now', 'nothing', TEXT_AFTER_FIN),
    'LAST-ACK: data at RCV.NXT-1': ('R seq=SND.NXT-1 now', 'nothing', TEXT_AFTER_FIN),
    'TIME-WAIT: SYN at RCV.NXT-1000': ('A seq=SND.NXT ack=RCV.NXT now', 'nothing', TIME_WAIT_SYN),
    'TIME-WAIT: SYN at RCV.NXT-1': ('A seq=SND.NXT ack=RCV.NXT now', 'nothing', TIME_WAIT_SYN),
    'TIME-WAIT: SYN at RCV.NXT': ('A seq=SND.NXT ack=RCV.NXT now', 'SA seq=ISS ack=SEG.SEQ+1 now', TIME_WAIT_SYN),
    'ESTABLISHED: ACK one below SND.UNA (a duplicate)': (
        'A seq=SND.NXT ack=RCV.NXT now', 'nothing',
        'a Linux hardening beyond RFC 5961 section 5.2: the node takes an acknowledgement in SND.UNA - MAX.SND.WND '
        '=< SEG.ACK =< SND.NXT as RFC 5961 says; Linux narrows the lower bound to what was acknowledged so far '
        '(tcp_ack: max_window = min(tp->max_window, tp->bytes_acked)), so on a connection that sent nothing any '
        'acknowledgement below SND.UNA draws a challenge ACK'),
}


def verdict(name, on_kernel, on_node):
    """The row's mark and whether it is a finding: a difference is triaged only as the very pair TRIAGE names."""
    triage = TRIAGE.get(name)
    if on_kernel == on_node:
        # A kernel whose reaction races its own service (a FIN while the accepting thread starts) may agree in a run.
        return ('same (its triaged difference did not show in this run)' if triage else 'same'), False
    if not triage:
        return 'FINDING', True
    kernel, node, reason = triage
    if (on_kernel, on_node) != (kernel, node):
        return f'FINDING: triaged as kernel "{kernel}", node "{node}" ({reason})', True
    return f'differs: {reason}', False


def play(run, sport):
    """One target's class of a row, how often the row was played to it and whether that was late every time.
    `run(sport)` plays it once: the class, and whether that was late. Each play has a port of its own: the last
    connection may be in TIME-WAIT."""
    for plays in range(1, PLAYS + 1):
        reaction, late = run(sport + 1000 * plays)
        if not late:
            break
    return reaction, plays, late


def run_row(wire, row, sport, observe, show=False):
    connection = Connection(wire, row.port, sport)
    window = 2000 if row.port == SOURCE_PORT else PEER_WINDOW
    if not connection.open(window=window, complete=row.complete):
        return 'no handshake', False
    if row.setup:
        row.setup(connection)
    elif row.complete:
        connection.wire.drain(0.1)
    stimulus = row.stimulus(connection)
    sent = time.monotonic()
    wire.send(stimulus)
    wire.send(connection.echo_request())
    frames = wire.frames(row.observe or observe)
    reaction = describe(connection, sent, frames, stimulus)
    if show:
        for at, frame in frames:
            window = getattr(frame.payload.payload, 'window', '')
            print(
                f'    {wire.name} +{(at - sent) * 1e3:.1f} ms {frame.summary()} win {window}')
    echoed = [at for at, frame in frames if echo_reply(frame)]
    late = 'delayed' in reaction and any(
        at - sent > LATE for at in SINK_CLOSED + echoed)
    connection.close()   # the kernel's sink closes on it
    return reaction, late


def inside(options):
    log = open(options.workdir / 'node.log', 'w')
    kernel = kernel_wire()
    node = node_wire(options.node, log)
    results = []
    differ = findings = again = unjudged = 0
    for index, row in enumerate(r for r in rows() if options.only in r.name):
        (on_kernel, on_node), played, lates = zip(*(
            play(lambda sport: run_row(wire, row, sport,
                 options.observe, options.show), 40000 + index)
            for wire in (kernel, node)))
        plays, late = max(played), any(lates)
        same = on_kernel == on_node
        mark, finding = verdict(row.name, on_kernel, on_node)
        if late:
            mark, finding = 'not judged: this PC was late', False
        elif plays > 1:
            mark += f' (played {plays} times: this PC was late)'
        again += plays > 1
        unjudged += late
        differ += not same and not late
        findings += finding
        print(
            f'{row.name}\n    kernel: {on_kernel}\n    node:   {on_node}\n    -> {mark}', flush=True)
        results.append({'row': row.name, 'kernel': on_kernel, 'node': on_node})
    node.process.terminate()
    status = node.process.wait(10)
    if options.record:
        Path(options.record).write_text(
            ''.join(json.dumps(r) + '\n' for r in results))
    print(f'{len(results)} rows, {differ} differ, {findings} findings (not triaged as such); {again} played again, '
          f'{unjudged} not judged (this PC was late); the node stopped with {status}')
    if status not in (0, -15):
        log.flush()
        print('the node said:\n' + (options.workdir /
              'node.log').read_text()[-4000:])
    return 1 if findings or status not in (0, -15) else 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--node', required=True, help='host_node_static')
    parser.add_argument('--only', default='',
                        help='the rows whose name contains TEXT')
    parser.add_argument('--observe', type=float, default=0.7,
                        help='seconds a reaction is waited for (under 1: then a SYN-ACK is sent again)')
    parser.add_argument(
        '--record', help='write every row\'s two classes here (JSON lines)')
    parser.add_argument('--show', action='store_true',
                        help='print every frame a reaction is made of')
    parser.add_argument('--inside', action='store_true',
                        help=argparse.SUPPRESS)
    parser.add_argument('--workdir', type=Path, help=argparse.SUPPRESS)
    options = parser.parse_args()
    if options.inside:
        return inside(options)
    import tempfile
    with tempfile.TemporaryDirectory(prefix='reaction_grid_') as workdir:
        command = ['unshare', '-Urn', sys.executable, '-B', str(Path(__file__).resolve()), '--inside', '--workdir',
                   workdir, '--node', str(Path(options.node).resolve()
                                          ), '--only', options.only, '--observe',
                   str(options.observe)] + (['--show'] if options.show else [])
        if options.record:
            command += ['--record', str(Path(options.record).resolve())]
        status = subprocess.run(command).returncode
        node_log = Path(workdir, 'node.log').read_text() if Path(
            workdir, 'node.log').exists() else ''
        if any(mark in node_log for mark in ('WireCheck:', 'runtime error:', 'AddressSanitizer', 'accounting:')):
            print('the node reported:\n' + node_log)
            status = status or 1
        return status


if __name__ == '__main__':
    sys.exit(main())

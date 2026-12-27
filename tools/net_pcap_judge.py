#!/usr/bin/env python3
"""Let Wireshark judge what a node put on the wire.

    net_pcap_judge.py CAPTURE --node-mac 02:00:00:00:00:02
    net_pcap_judge.py --self-test

The capture (pcap or pcapng, as `host_node --pcap` or dumpcap writes it) is read by tshark with its checksum
validation and TCP sequence analysis on. Two things come out:

  * A verdict. Every frame whose source is the node's hardware address must be one Wireshark's dissectors accept:
    none it calls malformed, none with a checksum it calls bad, none with an expert item of severity "error". One such
    frame makes the exit status 1 and is listed. The dissectors are an implementation that shares nothing with the
    stack, which is the point. Judged is what the stack speaks (SPOKEN below). Wireshark also reads the payload,
    and takes random octets for a protocol now and then - an echoed test datagram that begins ed 01 is "Pathport"
    to it, and malformed: what it objects to beyond the stack's own protocols is counted and said, not refused.

  * A table, per direction, of what the TCP analysis saw: retransmissions (plain, fast, spurious), duplicate
    acknowledgements, segments lost before the capture or out of order, zero windows, full windows, resets. Not a
    verdict - on a lossy path retransmissions are right - but the numbers a change is compared by, and the node's
    column beside the peer's says which side did what.

  * A second verdict, on the node's answers: a peer's zero-window probe or keep-alive - a segment the node may not
    accept, sent to draw an acknowledgement - that the node leaves unanswered. RFC 9293 3.10.7.4 (an unacceptable
    segment is answered by an ACK; Table 6: with the window closed only SEG.SEQ = RCV.NXT is acceptable, and a probe
    sits at RCV.NXT-1), 3.8.6.1 ("When the receiving TCP peer has a zero window and a segment arrives, it must still
    send an acknowledgment"; the sender keeps the connection open only "as long as the receiving TCP peer continues
    to send acknowledgments in response to the probe segments", MUST-37), 3.8.4 (a keep-alive is "designed to elicit
    a response"). A probe with no segment of the node on the same stream (tcp.stream) within --answer-within
    (default 200 ms: the answer is sent at once, no delayed ACK) is refused - the shape of a stall where the peer
    probes a closed window for minutes and the node never says it opened. Exempt is a probe of no octet less
    than --answer-interval (default 500 ms) after the node answered the last such probe on the stream: only those
    answers are rate limited (RFC 5961 section 7; the stack's tcpOutOfWindowAckInterval, as Linux's
    tcp_oow_rate_limited - tcp_invalid_ratelimit, HZ/2 - which lets the answer to octets through), and a probe in the
    last --answer-within of the capture, whose answer the capture may have cut off. Wireshark marks a probe
    of no data at SND.UNA-1 (Linux's tcp_xmit_probe_skb) as a keep-alive, one of a single new octet as a zero-window
    probe: both are judged.

Exit status: 0 nothing to object to, 1 a frame of the node's refused or a probe left unanswered, 2 the capture
could not be read or tshark is missing. Options only; no environment variable is read.
"""
import argparse
import math
import shutil
import struct
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

# tshark prints an expert item's severity as its number (epan/proto.h: PI_ERROR).
SEVERITY_ERROR = 0x00800000

CHECKSUM_FIELDS = ('ip.checksum.status', 'tcp.checksum.status', 'udp.checksum.status', 'icmp.checksum.status',
                   'icmpv6.checksum.status')
# What the TCP analysis flags, and the column it gets.
ANALYSIS = (('tcp.analysis.retransmission', 'retransmissions'),
            ('tcp.analysis.fast_retransmission', 'fast retransmissions'),
            ('tcp.analysis.spurious_retransmission', 'spurious retransmissions'),
            ('tcp.analysis.duplicate_ack', 'duplicate ACKs'),
            ('tcp.analysis.lost_segment', 'segments lost before the capture'),
            ('tcp.analysis.out_of_order', 'out of order'),
            ('tcp.analysis.zero_window', 'zero windows'),
            ('tcp.analysis.window_full', 'window full'),
            ('tcp.analysis.keep_alive', 'keep-alives'),
            ('tcp.analysis.zero_window_probe', 'zero-window probes'))
# What the peer sends to draw an acknowledgement (RFC 9293 3.8.4, 3.8.6.1): the node owes each an answer.
PROBES = ('tcp.analysis.keep_alive', 'tcp.analysis.zero_window_probe')
FIELDS = ('frame.number', 'frame.time_relative', 'tcp.stream', 'eth.src', 'frame.protocols', '_ws.expert.severity',
          '_ws.expert.message', '_ws.malformed',
          'tcp.flags.reset', 'tcp.len', *CHECKSUM_FIELDS, *(name for name, _ in ANALYSIS))
# The protocols of a frame (tshark's names, frame.protocols) that are the stack's own; `ipv6.` begins the names of
# IPv6's extension headers. `data` is payload Wireshark took for nothing.
SPOKEN = frozenset(('eth', 'ethertype', 'arp', 'ip', 'ipv6', 'icmp', 'icmpv6', 'igmp', 'udp', 'tcp', 'dns', 'mdns',
                    'dhcp', 'dhcpv6', 'ntp', 'ptp', 'data'))


def tshark_rows(capture):
    """One dict per frame, the fields above; a field absent from a frame is ''."""
    command = ['tshark', '-r', str(capture), '-n',
               # Validate what a capture on a real interface would leave to the hardware; here every frame is as sent.
               # (ICMP and ICMPv6 checksums are always validated; they have no preference.)
               '-o', 'ip.check_checksum:TRUE', '-o', 'tcp.check_checksum:TRUE', '-o', 'udp.check_checksum:TRUE',
               '-o', 'tcp.analyze_sequence_numbers:TRUE', '-o', 'tcp.relative_sequence_numbers:TRUE',
               '-T', 'fields', '-E', 'separator=\t', '-E', 'occurrence=a', '-E', 'aggregator=;']
    for field in FIELDS:
        command += ['-e', field]
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f'tshark: {result.stderr.strip()}')
    for line in result.stdout.splitlines():
        values = line.split('\t')
        values += [''] * (len(FIELDS) - len(values))
        yield dict(zip(FIELDS, values))


def unanswered_probes(segments, end, within, interval):
    """The peer's probes the node left unanswered, as (index into `segments`, stream, seconds into the capture):
    from `segments`, (seconds, side, stream, is a probe, carries octets) in capture order, and the capture's last
    second `end`. The node's rate limit holds back only the answer to a probe of no octet, and only `interval` after
    its last answer of that kind on the stream (the stack's answerUnacceptable: outOfWindowAckAt, which a segment
    carrying octets neither consults nor sets - tcp_oow_rate_limited's "Data packets without SYNs are not likely part
    of an ACK loop")."""
    unanswered = []
    limited_answer = {}   # stream: when the node last answered a probe of no octet
    for index, (seconds, side, stream, probe, carries) in enumerate(segments):
        if side == 'node' or not probe:
            continue
        answer = next((later[0] for later in segments[index + 1:]
                       if later[1] == 'node' and later[2] == stream and later[0] - seconds <= within), None)
        recent = seconds - limited_answer.get(stream, -math.inf) < interval
        held_back = not carries and recent
        if answer is not None:
            if not carries and not held_back:
                limited_answer[stream] = answer
            continue
        if held_back or seconds + within > end:
            continue   # an answer the rate limit holds back, or one the capture may have cut off
        unanswered.append((index, stream, seconds))
    return unanswered


def judge(capture, node_mac, within=0.2, interval=0.5):
    """(refused frames of the node as (number, reason), per-direction counters, frames per direction, per protocol
    the frames of the node Wireshark objected to beyond what the stack speaks, and the peer's probes the node left
    unanswered as (frame number, stream, seconds))."""
    node_mac = node_mac.lower()
    refused = []
    beyond = Counter()
    counts = {'node': Counter(), 'peer': Counter()}
    frames = Counter()
    # (seconds, side, stream, is a probe) of every TCP segment
    segments = []
    numbers = []       # their frame numbers
    end = 0.0
    for row in tshark_rows(capture):
        side = 'node' if row['eth.src'].lower() == node_mac else 'peer'
        frames[side] += 1
        seconds = float(row['frame.time_relative'] or 0)
        end = max(end, seconds)
        if row['tcp.stream']:
            segments.append((seconds, side, row['tcp.stream'].split(';')[0], any(row[field] for field in PROBES),
                             int((row['tcp.len'] or '0').split(';')[0]) > 0))
            numbers.append(int(row['frame.number']))
        for field, column in ANALYSIS:
            if row[field]:
                counts[side][column] += 1
        # One frame can carry several TCP segments' worth of flags only as repeats of the same value.
        if '1' in row['tcp.flags.reset'].replace('True', '1').split(';'):
            counts[side]['resets'] += 1
        if side != 'node':
            continue
        reasons = []
        # What Wireshark took the payload for, if for anything: its objections there are about the test's octets.
        guessed = [name for name in row['frame.protocols'].split(':')
                   if name and name not in SPOKEN and not name.startswith('ipv6.')]
        objections = []
        if row['_ws.malformed']:
            objections.append('malformed')
        for field in CHECKSUM_FIELDS:
            # 0 bad, 1 good, 2 not verified (epan/proto.h: PROTO_CHECKSUM_E_*)
            if '0' in row[field].split(';'):
                reasons.append(f'{field.split(".")[0]} checksum bad')
        severities = [int(value) for value in row['_ws.expert.severity'].split(
            ';') if value.isdigit()]
        messages = row['_ws.expert.message'].split(';')
        for severity, message in zip(severities, messages):
            if severity >= SEVERITY_ERROR and message not in objections:
                objections.append(message)
        if objections and guessed:
            beyond[guessed[-1]] += 1
        else:
            reasons += objections
        if reasons:
            refused.append((int(row['frame.number']),
                           '; '.join(dict.fromkeys(reasons))))
    unanswered = [(numbers[index], stream, seconds)
                  for index, stream, seconds in unanswered_probes(segments, end, within, interval)]
    return refused, counts, frames, beyond, unanswered


def report(capture, node_mac, quiet=False, within=0.2, interval=0.5):
    refused, counts, frames, beyond, unanswered = judge(
        capture, node_mac, within, interval)
    if not quiet:
        columns = [column for _, column in ANALYSIS] + ['resets']
        print(f"{'':36}{'node':>10}{'peer':>10}")
        print(f"{'frames':36}{frames['node']:>10}{frames['peer']:>10}")
        for column in columns:
            if counts['node'][column] or counts['peer'][column]:
                print(
                    f"{column:36}{counts['node'][column]:>10}{counts['peer'][column]:>10}")
    for protocol, count in sorted(beyond.items()):
        print(f"{count} frame(s) of the node whose payload Wireshark took for '{protocol}' and objected to: the "
              "test's octets, not judged")
    if unanswered:
        print(f'{len(unanswered)} probe(s) of the peer the node left unanswered for {within * 1000:g} ms '
              '(RFC 9293 3.8.6.1, 3.10.7.4):')
        for number, stream, seconds in unanswered[:20]:
            print(
                f'  frame {number}: tcp.stream {stream}, {seconds:.3f} s into the capture')
    if refused:
        print(f'{len(refused)} frame(s) of the node refused by Wireshark:')
        for number, reason in refused[:20]:
            print(f'  frame {number}: {reason}')
    if refused or unanswered:
        return 1
    if not quiet:
        print(
            f"Wireshark accepts all {frames['node']} frames of the node, and the node answered every probe")
    return 0


# ---- the self-test: a capture made here, with one good frame of the node and three bad ones ------------------------

def checksum(data):
    if len(data) % 2:
        data += b'\0'
    total = sum(struct.unpack(f'>{len(data) // 2}H', data))
    while total >> 16:
        total = (total & 0xffff) + (total >> 16)
    return ~total & 0xffff


def udp_frame(source_mac, payload, break_udp=False, break_ip=False, cut=0):
    """An Ethernet + IPv4 + UDP frame from 192.0.2.2 to 192.0.2.1, right unless told otherwise."""
    source, destination = bytes([192, 0, 2, 2]), bytes([192, 0, 2, 1])
    udp = struct.pack('>HHHH', 9000, 9001, 8 + len(payload), 0) + payload
    pseudo = source + destination + struct.pack('>HH', 17, len(udp))
    udp = udp[:6] + struct.pack('>H', checksum(pseudo + udp)
                                ^ (1 if break_udp else 0)) + udp[8:]
    ip = struct.pack('>BBHHHBBH', 0x45, 0, 20 + len(udp),
                     1, 0, 64, 17, 0) + source + destination
    ip = ip[:10] + struct.pack('>H', checksum(ip) ^
                               (1 if break_ip else 0)) + ip[12:]
    frame = bytes.fromhex(
        '020000000001') + bytes.fromhex(source_mac.replace(':', '')) + b'\x08\x00' + ip + udp
    return frame[:len(frame) - cut]


def tcp_frame(source_mac, seq, ack, flags='A', window=8192, payload=b'', peer_port=9001):
    """An Ethernet + IPv4 + TCP segment between 192.0.2.1:`peer_port` (the peer) and 192.0.2.2:9000 (the node), its
    direction by `source_mac`: the node's frames come from .2."""
    node = source_mac == SELF_TEST_NODE
    source, destination = (bytes([192, 0, 2, 2]), bytes([192, 0, 2, 1]))[
        ::1 if node else -1]
    ports = (9000, peer_port)[::1 if node else -1]
    bits = sum(value for letter, value in (('F', 1), ('S', 2),
               ('R', 4), ('P', 8), ('A', 16)) if letter in flags)
    tcp = struct.pack('>HHIIBBHHH', *ports, seq, ack, 5 <<
                      4, bits, window, 0, 0) + payload
    pseudo = source + destination + struct.pack('>HH', 6, len(tcp))
    tcp = tcp[:16] + struct.pack('>H', checksum(pseudo + tcp)) + tcp[18:]
    ip = struct.pack('>BBHHHBBH', 0x45, 0, 20 + len(tcp),
                     1, 0, 64, 6, 0) + source + destination
    ip = ip[:10] + struct.pack('>H', checksum(ip)) + ip[12:]
    destination_mac = '02:00:00:00:00:01' if node else SELF_TEST_NODE
    return (bytes.fromhex(destination_mac.replace(':', '')) + bytes.fromhex(source_mac.replace(':', '')) + b'\x08\x00'
            + ip + tcp)


def write_pcap(path, frames, times=None):
    """A classic pcap of `frames`, the i-th at times[i] seconds (default: a microsecond apart)."""
    with open(path, 'wb') as out:
        out.write(struct.pack('<IHHiIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 1))
        for index, frame in enumerate(frames):
            at = 1 + (times[index] if times else index / 1e6)
            out.write(struct.pack('<IIII', int(at), round(at % 1 * 1e6) % 1000000,
                      len(frame), len(frame)) + frame)


SELF_TEST_NODE = '02:00:00:00:00:02'


def probe_conversation(answers, probes=(0.6, 1.4, 3.0), tail=3.5, one_octet=False, beside=None, octet_at=()):
    """A connection whose node closes its window, then the peer's probes at `probes` seconds; the node answers
    those whose index is in `answers` 1 ms later; a probe of one octet if `one_octet`, or if its index is in
    `octet_at`. `beside`: 'other stream' - the node sends on a second connection 1 ms after every probe it leaves
    unanswered -, 'peer' - the peer sends a segment then itself. (frames, times)"""
    node, peer = SELF_TEST_NODE, '02:00:00:00:00:01'
    frames = [tcp_frame(peer, 1000, 0, 'S'), tcp_frame(node, 5000, 1001, 'SA'), tcp_frame(peer, 1001, 5001),
              tcp_frame(peer, 1001, 5001, 'PA', payload=b'x' * 100), tcp_frame(node, 5001, 1101, window=0)]
    times = [0.0, 0.001, 0.002, 0.003, 0.004]
    if beside == 'other stream':
        frames += [tcp_frame(peer, 7000, 0, 'S', peer_port=9002), tcp_frame(node, 8000, 7001, 'SA', peer_port=9002),
                   tcp_frame(peer, 7001, 8001, peer_port=9002)]
        times += [0.005, 0.006, 0.007]
    for index, at in enumerate(probes):
        # Linux's probe: no data at SND.UNA-1 (tcp_xmit_probe_skb); BSD's: the next octet
        frames.append(tcp_frame(peer, 1101, 5001, payload=b'y')
                      if one_octet or index in octet_at else tcp_frame(peer, 1100, 5001))
        times.append(at)
        if index in answers:
            frames.append(tcp_frame(node, 5001, 1101, window=0))
            times.append(at + 0.001)
        elif beside == 'other stream':
            frames.append(tcp_frame(node, 8001, 7001, peer_port=9002))
            times.append(at + 0.001)
        elif beside == 'peer':
            frames.append(tcp_frame(peer, 1101, 5001, 'PA'))
            times.append(at + 0.001)
    frames.append(tcp_frame(peer, 1101, 5001, 'FA'))
    times.append(tail)
    return frames, times


def self_test():
    node, peer = SELF_TEST_NODE, '02:00:00:00:00:01'
    failures = []

    def expect(name, frames, refused_numbers, taken_for=None):
        with tempfile.TemporaryDirectory(prefix='net_pcap_judge_') as directory:
            capture = Path(directory) / 'capture.pcap'
            write_pcap(capture, frames)
            refused, _, counted, beyond, _ = judge(capture, node)
        got = [number for number, _ in refused]
        ok = got == refused_numbers and counted['node'] + \
            counted['peer'] == len(frames)
        if taken_for is not None and not beyond:
            # A Wireshark that does not take these octets for a protocol has nothing to be wrong about: said, so
            # that the check is not read as made.
            name += ' (this Wireshark takes the payload for nothing: not shown)'
        elif taken_for is not None:
            ok = ok and dict(beyond) == taken_for
        print(f"  {name:66} {'ok' if ok else 'FAILED'}" +
              ('' if ok else f'  refused {refused}, beyond {dict(beyond)}'))
        if not ok:
            failures.append(name)

    expect('a right frame of the node is accepted',
           [udp_frame(node, b'hello')], [])
    expect('a wrong UDP checksum of the node is refused', [
           udp_frame(node, b'hello', break_udp=True)], [1])
    expect('a wrong IPv4 header checksum of the node is refused',
           [udp_frame(node, b'hello', break_ip=True)], [1])
    expect('a frame of the node cut inside its UDP header is refused',
           [udp_frame(node, b'hello', cut=9)], [1])
    expect("the peer's wrong checksum is not the node's fault",
           [udp_frame(peer, b'hello', break_udp=True)], [])
    expect('only the bad one of three is named',
           [udp_frame(node, b'one'), udp_frame(node, b'two', break_udp=True), udp_frame(node, b'three')], [2])
    # Forty-seven random octets of an echo test, as a run of the live checks sent them: Wireshark's heuristics take
    # the first two for the Pathport protocol's and find the rest malformed.
    random = bytes.fromhex('ed01cd68cb4dbc55972e9544538a0e14525958a963cb9f38268136c0df93bc270538995efbd548fd13acf6e7'
                           '3e5315')
    expect("what Wireshark objects to in the payload is not the node's fault", [udp_frame(node, random)], [],
           taken_for={'pathport': 1})
    expect('a wrong UDP checksum under such a payload is still refused', [udp_frame(node, random, break_udp=True)],
           [1])

    def expect_unanswered(name, frames_and_times, wanted_seconds, wanted_probes=None):
        frames, times = frames_and_times
        with tempfile.TemporaryDirectory(prefix='net_pcap_judge_') as directory:
            capture = Path(directory) / 'capture.pcap'
            write_pcap(capture, frames, times)
            _, counts, _, _, unanswered = judge(capture, node)
            status = report(capture, node, quiet=True)
        got = [round(seconds, 3) for _, _, seconds in unanswered]
        seen = counts['peer']['keep-alives'] + \
            counts['peer']['zero-window probes']
        ok = (got == wanted_seconds and status == (1 if wanted_seconds else 0)
              and (wanted_probes is None or seen == wanted_probes))
        print(f"  {name:66} {'ok' if ok else 'FAILED'}" +
              ('' if ok else f'  unanswered at {got}, {seen} probes seen, exit status {status}'))
        if not ok:
            failures.append(name)

    # Is what this Wireshark calls a probe the shape of the probes below? Else every check of the rule is empty.
    expect_unanswered('every probe answered: nothing to object to',
                      probe_conversation({0, 1, 2}), [], 3)
    expect_unanswered('a closed window probed three times, never answered: all three',
                      probe_conversation(set()), [0.6, 1.4, 3.0], 3)
    expect_unanswered('one probe of three unanswered: that one',
                      probe_conversation({0, 2}), [1.4])
    expect_unanswered("a one-octet probe (BSD's) unanswered too", probe_conversation({1}, one_octet=True),
                      [0.6, 3.0], 3)
    expect_unanswered('the node sending on another connection answers no probe',
                      probe_conversation({0}, beside='other stream'), [1.4, 3.0])
    expect_unanswered("the peer's own next segment answers no probe", probe_conversation({0}, beside='peer'),
                      [1.4, 3.0])
    expect_unanswered("a probe soon after the node's last answer to one: its rate limit may hold the answer",
                      probe_conversation({0}, probes=(0.6, 0.9)), [])
    expect_unanswered("a probe soon after the node's last segment, no answer of the limited kind before: refused",
                      probe_conversation(set(), probes=(0.3,)), [0.3])
    expect_unanswered('a one-octet probe soon after an answer: octets are never held back, refused',
                      probe_conversation({0}, probes=(0.6, 0.9), one_octet=True), [0.9])
    expect_unanswered('a one-octet probe soon after the answer to one of no octet: refused all the same',
                      probe_conversation({0}, probes=(0.6, 0.9), octet_at={1}), [0.9])
    expect_unanswered('a probe at the end of the capture: its answer may be cut off',
                      probe_conversation(set(), probes=(2.9,), tail=2.95), [])
    print('self-test: ' +
          ('all checks passed' if not failures else f'{len(failures)} FAILED'))
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('capture', nargs='?', help='the capture file')
    parser.add_argument(
        '--node-mac', help="the node's hardware address: its frames are the ones judged")
    parser.add_argument('--quiet', action='store_true',
                        help='only the refused frames, if any')
    parser.add_argument('--answer-within', type=float, default=200, metavar='MS',
                        help="how soon the node answers a peer's probe (default 200 ms)")
    parser.add_argument('--answer-interval', type=float, default=500, metavar='MS',
                        help="how long after the node's last answer to a probe of no octet the next may go "
                             "unanswered: its rate limit (default 500 ms)")
    parser.add_argument('--self-test', action='store_true',
                        help='judge captures made here, good and bad')
    options = parser.parse_args()
    if shutil.which('tshark') is None:
        print('net_pcap_judge: tshark is not installed', file=sys.stderr)
        return 2
    try:
        if options.self_test:
            return self_test()
        if not options.capture or not options.node_mac:
            parser.error('a capture and --node-mac are needed')
        return report(options.capture, options.node_mac, options.quiet, options.answer_within / 1000,
                      options.answer_interval / 1000)
    except (RuntimeError, OSError) as error:
        print(f'net_pcap_judge: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())

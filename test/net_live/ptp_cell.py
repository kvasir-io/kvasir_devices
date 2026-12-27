#!/usr/bin/env python3
"""The node's PTP client (src/kvasir/Net/Ptp.hpp) against linuxptp's ptp4l as the master, on one link.

    ptp_cell.py --node build/clang/net_live/host_node_static [--seconds 20] [--sync-interval -3] [--ptp4l ptp4l]

In a private namespace (net_ns.py: tap0, the kernel's end 192.0.2.1, the node at 192.0.2.2; no privilege) ptp4l
serves domain 0 on tap0 - IEEE 1588-2008 over UDP/IPv4, end-to-end delay, two-step, software timestamps (on
CLOCK_REALTIME) - and the node, which runs a slave in every build, follows it. Every frame of the link is read
beside them (a packet socket on tap0), and the node is asked for its last measurement (`ptp` on the admin port) once
a second. The cell passes when:

  offset     the node's offsetFromMaster - its steady clock (CLOCK_MONOTONIC) against the master's CLOCK_REALTIME -
             is CLOCK_MONOTONIC - CLOCK_REALTIME as this script reads them, within --tolerance (1 ms: two software
             timestamps on a TAP, one taken when the node's loop ran), and the mean path delay is in [0, tolerance];
  sequence   every Delay_Req of the node carries the sequenceId one above its last (IEEE 1588-2008 7.3.7: a counter
             per message type, wrapping at 2^16), its own port identity, and is answered by a Delay_Resp naming it;
             every measurement the node reports names the sequenceId of a Sync the master sent, later ones later
             ones; and measurements keep coming.

--sync-interval is ptp4l's logSyncInterval: -7 is 128 Syncs a second, and with --seconds 560 the master's Sync
sequenceId wraps (2^16 / 128 = 512 s) while the node follows - the wrap after three days that a default interval
of one second takes.

Exit 0 pass, 1 a check failed, 2 no ptp4l, 3 the node did not come up or reported a fault (net_ns.py).
Options only; no environment variable is read.
"""
import argparse
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ADMIN_PORT = 8083
EVENT_PORT, GENERAL_PORT = 319, 320
SYNC, DELAY_REQ, FOLLOW_UP, DELAY_RESP, ANNOUNCE = 0x0, 0x1, 0x8, 0x9, 0xb
# How old the Sync a measurement names may be when it is read: two Delay_Req intervals (4 s each: a round whose
# Delay_Resp comes while a two-step Sync waits for its Follow_Up is skipped - Ptp.hpp, "skipping a round"), the second
# between two readings, one to spare.
RECENT = 10


def ptp4l_config(sync_interval, work):
    """ptp4l (linuxptp 4) as a master only: the best clock on the link, software timestamps, UDP over IPv4; its
    management sockets in the cell's directory (/var/run is not this user's)."""
    return '\n'.join(['[global]', f'uds_address {work}/ptp4l', f'uds_ro_address {work}/ptp4lro',
                      'serverOnly 1', 'priority1 1', 'domainNumber 0', 'twoStepFlag 1',
                      'time_stamping software', 'network_transport UDPv4', 'delay_mechanism E2E',
                      f'logSyncInterval {sync_interval}', 'logAnnounceInterval -1',
                      'logMinDelayReqInterval -3', '']) + '\n'


class Wire:
    """Every PTP message on the interface, with the time this script saw it."""

    def __init__(self, interface):
        self.messages = []
        self._socket = socket.socket(
            socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0003))
        self._socket.bind((interface, 0))
        self._socket.settimeout(0.2)
        self._stop = False
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self):
        while not self._stop:
            try:
                frame, address = self._socket.recvfrom(65536)
            except socket.timeout:
                continue
            message = ptp_of(frame)
            if message:
                message['at'] = time.monotonic()
                self.messages.append(message)

    def stop(self):
        self._stop = True
        self._thread.join()


def ptp_of(frame):
    """A PTP message of a frame (Ethernet, IPv4, UDP 319/320), as the fields this cell judges; None otherwise."""
    if len(frame) < 14 + 20 + 8 + 34 or frame[12:14] != b'\x08\x00' or frame[14 + 9] != 17:
        return None
    ip = 14 + (frame[14] & 0xf) * 4
    destination_port = struct.unpack('!H', frame[ip + 2:ip + 4])[0]
    if destination_port not in (EVENT_PORT, GENERAL_PORT):
        return None
    body = frame[ip + 8:]
    message = {'type': body[0] & 0xf, 'sequence': struct.unpack('!H', body[30:32])[0],
               'source': body[20:30].hex(), 'source_ip': socket.inet_ntoa(frame[14 + 12:14 + 16])}
    if message['type'] == DELAY_RESP and len(body) >= 54:
        message['requesting'] = body[44:54].hex()
    return message


def ask(address, command):
    with socket.create_connection((address, ADMIN_PORT), timeout=2) as connection:
        connection.sendall(command.encode() + b'\n')
        reply = b''
        while chunk := connection.recv(4096):
            reply += chunk
    return dict(line.split(' ', 1) for line in reply.decode().splitlines() if ' ' in line)


def offset_expected():
    """CLOCK_MONOTONIC - CLOCK_REALTIME in nanoseconds: how far the node's clock is ahead of the master's."""
    before = time.clock_gettime_ns(time.CLOCK_REALTIME)
    monotonic = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    after = time.clock_gettime_ns(time.CLOCK_REALTIME)
    return monotonic - (before + after) // 2


def inside(options):
    """In net_ns.py's namespace, with the node at options.address on options.interface."""
    failures = []
    work = Path(tempfile.mkdtemp(prefix='ptp_cell_'))
    (work / 'ptp4l.conf').write_text(ptp4l_config(options.sync_interval, work))
    wire = Wire(options.interface)
    master_log = open(work / 'ptp4l.log', 'w')
    master = subprocess.Popen([options.ptp4l, '-f', str(work / 'ptp4l.conf'), '-i', options.interface, '-m'],
                              stdout=master_log, stderr=subprocess.STDOUT)
    samples = []
    tolerance = int(options.tolerance * 1e9)
    try:
        end = time.monotonic() + options.seconds
        while time.monotonic() < end:
            time.sleep(1)
            if master.poll() is not None:
                failures.append(f'ptp4l stopped ({master.returncode})')
                break
            reply = ask(options.address, 'ptp')
            if reply.get('state') in ('synchronized', 'stale'):
                samples.append((offset_expected(), int(reply['offset_ns']), int(reply['path_delay_ns']),
                                int(reply['sequence']), reply['state'], time.monotonic()))
    finally:
        master.terminate()
        master.wait(10)
        wire.stop()
    node_ip = options.address
    ours = [m for m in wire.messages if m['source_ip'] == node_ip]
    theirs = [m for m in wire.messages if m['source_ip'] != node_ip]
    requests = [m for m in ours if m['type'] == DELAY_REQ]
    answers = [m for m in theirs if m['type'] == DELAY_RESP]
    sync_messages = [m for m in theirs if m['type'] == SYNC]
    syncs = [m['sequence'] for m in sync_messages]
    print(f'ptp_cell: {len(syncs)} Syncs, {len(requests)} Delay_Req of the node, {len(answers)} Delay_Resp, '
          f'{len(samples)} measurements read')
    if not syncs:
        failures.append('the master sent no Sync')
    if not requests:
        failures.append('the node sent no Delay_Req')
    # The node's Delay_Req: one above the last, every time (IEEE 1588-2008 7.3.7), from one port identity.
    for earlier, later in zip(requests, requests[1:]):
        if later['sequence'] != (earlier['sequence'] + 1) % 2**16:
            failures.append(
                f"Delay_Req sequenceId {earlier['sequence']} then {later['sequence']}")
            break
    identities = {m['source'] for m in requests}
    if len(identities) > 1:
        failures.append(
            f'the node sent Delay_Req under {len(identities)} port identities')
    answered = {m['sequence']
                for m in answers if m.get('requesting') in identities}
    unanswered = [m['sequence']
                  for m in requests[:-1] if m['sequence'] not in answered]
    if unanswered:
        failures.append(
            f'Delay_Req not answered by the master: {unanswered[:5]}')
    # Measurements: each names a Sync the master sent shortly before (a measurement completes with the Delay_Resp
    # of the Delay_Req that followed that Sync: one every ptpDelayReqInterval, 4 s, or a round later); they move on;
    # offset and delay within the tolerance.
    if len(samples) < options.seconds // 3:
        failures.append(f'{len(samples)} measurements in {options.seconds} s')
    worst = 0
    for expected, offset, delay, sequence, state, read_at in samples:
        error = offset - expected
        worst = max(worst, abs(error))
        recent = {m['sequence']
                  for m in sync_messages if read_at - RECENT <= m['at'] <= read_at}
        if sequence not in recent:
            failures.append(f'a measurement names Sync {sequence}, which the master did not send in the {RECENT} s '
                            'before it was read')
            break
        if abs(error) > tolerance:
            failures.append(
                f'offset {offset} ns where {expected} ns is expected: {error / 1e3:.0f} us off')
            break
        if not 0 <= delay <= tolerance:
            failures.append(f'mean path delay {delay} ns')
            break
        if state != 'synchronized':
            failures.append('the node calls its master stale while it speaks')
            break
    named = list(dict.fromkeys(s[3] for s in samples))
    if len(named) < options.seconds // 4 - 2:
        failures.append(f'the measurements stopped moving: Syncs {named}')
    wrapped = any(b < a for a, b in zip(syncs, syncs[1:]))
    delays = [s[2] for s in samples]
    if samples:
        print(f'ptp_cell: offset error at most {worst / 1e3:.1f} us, path delay {min(delays) / 1e3:.1f} .. '
              f'{max(delays) / 1e3:.1f} us; the master\'s Sync sequenceId {"wrapped" if wrapped else "did not wrap"}')
    for failure in failures:
        print(f'ptp_cell: FAILED: {failure}')
    if failures:
        print((work / 'ptp4l.log').read_text()[-2000:])
    shutil.rmtree(work, ignore_errors=True)
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--node', help='host_node_static')
    parser.add_argument('--seconds', type=int, default=20)
    parser.add_argument('--sync-interval', type=int,
                        default=-3, help="ptp4l's logSyncInterval")
    parser.add_argument('--tolerance', type=float,
                        default=0.001, help='seconds')
    parser.add_argument('--ptp4l', default=shutil.which('ptp4l'))
    parser.add_argument(
        '--inside', nargs=2, metavar=('ADDRESS', 'INTERFACE'), help=argparse.SUPPRESS)
    options = parser.parse_args()
    if not options.ptp4l:
        print('ptp_cell: no ptp4l (linuxptp): skipped')
        return 2
    if options.inside:
        options.address, options.interface = options.inside
        return inside(options)
    if not options.node:
        parser.error('--node is needed')
    command = [sys.executable, '-B', str(HERE / 'net_ns.py'), '--node', str(Path(options.node).resolve()), '--',
               sys.executable, '-B', str(Path(__file__).resolve()
                                         ), '--inside', '{ip4}', '{iface}', '--seconds',
               str(options.seconds), '--sync-interval', str(options.sync_interval), '--tolerance',
               str(options.tolerance), '--ptp4l', options.ptp4l]
    return subprocess.run(command).returncode


if __name__ == '__main__':
    sys.exit(main())

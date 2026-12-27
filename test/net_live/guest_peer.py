#!/usr/bin/env python3
"""Another operating system's TCP as the node's peer: a FreeBSD guest under qemu on the node's link.

    guest_peer.py --node build/clang/net_live/host_node_static --image freebsd-15.2-ci.qcow2 [--megabytes 4]
                  [--record FILE]

In a private user and network namespace (`unshare -Urn`: no privilege) a bridge joins two TAP devices: the node's
(host_node --tap) and the guest's (qemu -netdev tap). The guest boots from a copy-on-write layer over the image (the
image is left as it is), its serial console driven by this script (pexpect): `root` without a password, as
FreeBSD's BASIC-CI images come, vtnet0 at 192.0.2.3/24. Then, each a transfer of --megabytes:

  guest -> node echo   the guest's nc sends random data to the node's echo (8080), half-closes, reads it back;
                       sha256 of both on the guest
  node source -> guest the guest's nc reads the node's checked stream (8082); sha256 on the guest against the
                       table host_node's TcpSource sends (computed here)
  node -> guest echo   the node connects (its SOCKS5 front, --socks5) to the guest's inetd echo (port 7): the node
                       as the active opener against FreeBSD; this script sends and compares what comes back

A transfer passes when the data is the data; the run, when every one passed and the node stopped with nothing to
report (WireCheck, OptionCheck, FlowCheck on every frame: exit status 0 after SIGTERM). The image (FreeBSD's
BASIC-CI, amd64, from download.freebsd.org's CI-IMAGES, checked against the release's CHECKSUM.SHA256 and
CHECKSUM.SHA512) is the caller's to fetch: guest_peer.py downloads nothing. Needs qemu-system-x86_64, qemu-img,
pexpect; /dev/kvm when there is one (an emulated CPU takes minutes longer). Exit 0 pass, 1 a transfer or the node
failed, 2 no image or no qemu (skipped), 3 the guest did not come up. Options only; no environment variable is read.
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

NODE_IP, GUEST_IP, HOST_IP = '192.0.2.2', '192.0.2.3', '192.0.2.1'
NODE_MAC = '02:00:00:00:00:02'
ECHO_PORT, SOURCE_PORT, SOCKS_PORT, GUEST_ECHO_PORT = 8080, 8082, 1080, 7
BOOT_PATIENCE = 600
PROMPT = 'GUEST_PEER_DONE'
DIGEST = re.compile(r'\b[0-9a-f]{64}\b')


def source_table():
    """host_node's TcpSource: 2039 octets, the top octet of xorshift32 (13, 17, 5) from 0x9E3779B9."""
    state, table = 0x9E3779B9, bytearray()
    for _ in range(2039):
        state ^= (state << 13) & 0xffffffff
        state ^= state >> 17
        state ^= (state << 5) & 0xffffffff
        table.append(state >> 24)
    return bytes(table)


def source_digest(length):
    table = source_table()
    digest = hashlib.sha256()
    whole, rest = divmod(length, len(table))
    for _ in range(whole):
        digest.update(table)
    digest.update(table[:rest])
    return digest.hexdigest()


class Guest:
    """The guest's serial console: commands run as root, their output and exit status read back."""

    def __init__(self, console):
        self.console = console

    def run(self, command, timeout=120):
        import pexpect
        self.console.sendline(f'{command}; echo {PROMPT}$?')
        self.console.expect(rf'{PROMPT}(\d+)', timeout=timeout)
        output = self.console.before.decode(errors='replace')
        return int(self.console.match.group(1)), output.strip()


def sh(*command):
    subprocess.run(command, check=True, capture_output=True, text=True)


def link():
    """br0 with tapn (the node) and tapq (the guest); this end on br0 as 192.0.2.1."""
    sh('ip', 'link', 'set', 'lo', 'up')
    sh('ip', 'link', 'add', 'br0', 'type', 'bridge')
    for tap in ('tapn', 'tapq'):
        sh('ip', 'tuntap', 'add', 'dev', tap, 'mode', 'tap')
        sh('ip', 'link', 'set', tap, 'master', 'br0')
        sh('ip', 'link', 'set', tap, 'up')
    Path('/proc/sys/net/ipv6/conf/br0/disable_ipv6').write_text('1')
    sh('ip', 'addr', 'add', HOST_IP + '/24', 'dev', 'br0')
    sh('ip', 'link', 'set', 'br0', 'up')


def socks_connect(address, port):
    """A connection through the node's SOCKS5 front (RFC 1928: no authentication, CONNECT to an IPv4 address)."""
    connection = socket.create_connection(
        ('127.0.0.1', SOCKS_PORT), timeout=30)
    connection.sendall(b'\x05\x01\x00')
    if connection.recv(2) != b'\x05\x00':
        raise OSError('the SOCKS5 front refused the greeting')
    connection.sendall(b'\x05\x01\x00\x01' +
                       socket.inet_aton(address) + struct.pack('!H', port))
    reply = b''
    while len(reply) < 10:
        chunk = connection.recv(10 - len(reply))
        if not chunk:
            raise OSError('the SOCKS5 front closed')
        reply += chunk
    if reply[1] != 0:
        raise OSError(f'the SOCKS5 front answered {reply[1]}')
    return connection


def echo_through_node(length):
    """Send `length` random octets to the guest's echo through the node and read them back; True when equal."""
    data = os.urandom(length)
    connection = socks_connect(GUEST_IP, GUEST_ECHO_PORT)
    connection.settimeout(120)
    received = bytearray()

    def read():
        while len(received) < length:
            chunk = connection.recv(65536)
            if not chunk:
                return
            received.extend(chunk)
    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    connection.sendall(data)
    reader.join(180)
    connection.close()
    return bytes(received) == data, len(received)


def transfers(guest, megabytes):
    length = megabytes * 1024 * 1024
    results = []

    def note(name, ok, seconds, detail=''):
        results.append({'transfer': name, 'ok': ok,
                       'seconds': round(seconds, 2), 'detail': detail})
        print(
            f"guest_peer: {name}: {'pass' if ok else 'FAILED'} in {seconds:.1f} s {detail}", flush=True)

    started = time.monotonic()
    status, out = guest.run(f'dd if=/dev/random of=/tmp/a bs=1m count={megabytes} 2>/dev/null && '
                            f'nc -N -w 30 {NODE_IP} {ECHO_PORT} < /tmp/a > /tmp/b; sha256 -q /tmp/a /tmp/b', 300)
    digests = DIGEST.findall(out)
    same = status == 0 and len(digests) == 2 and digests[0] == digests[1]
    note('guest -> node echo', same, time.monotonic() -
         started, '' if same else out[-300:])

    started = time.monotonic()
    status, out = guest.run(
        f'nc -d -w 30 {NODE_IP} {SOURCE_PORT} | head -c {length} | sha256 -q', 300)
    same = DIGEST.findall(out) == [source_digest(length)]
    note('node source -> guest', same, time.monotonic() -
         started, '' if same else out[-300:])

    started = time.monotonic()
    guest.run(f"printf 'echo stream tcp nowait root internal\\n' > /tmp/inetd.conf && "
              f'inetd -R 0 -p /tmp/inetd.pid /tmp/inetd.conf')
    try:
        same, count = echo_through_node(length)
        note('node -> guest echo', same, time.monotonic() -
             started, '' if same else f'{count} octets back')
    except OSError as error:
        note('node -> guest echo', False, time.monotonic() - started, str(error))
    return results


def inside(options):
    import pexpect
    link()
    work = Path(options.workdir)
    node_log = open(work / 'node.log', 'w')
    node = subprocess.Popen([options.node, '--tap', 'tapn', '--mac', NODE_MAC, '--socks5', str(SOCKS_PORT)],
                            stdout=node_log, stderr=subprocess.STDOUT)
    accelerator = ['-enable-kvm', '-cpu',
                   'host'] if os.access('/dev/kvm', os.R_OK | os.W_OK) else []
    qemu = [options.qemu, *accelerator, '-m', '1024', '-smp', '2', '-nographic', '-serial', 'mon:stdio',
            '-drive', f'file={work / "guest.qcow2"},if=virtio,format=qcow2',
            '-netdev', 'tap,id=n0,ifname=tapq,script=no,downscript=no', '-device', 'virtio-net-pci,netdev=n0']
    console = pexpect.spawn(qemu[0], qemu[1:], timeout=BOOT_PATIENCE)
    console.logfile_read = open(work / 'console.log', 'wb')
    status = 0
    try:
        started = time.monotonic()
        try:
            console.expect('login:', timeout=BOOT_PATIENCE)
            console.sendline('root')
            console.expect(r'# ', timeout=60)
        except pexpect.TIMEOUT:
            print('guest_peer: the guest did not come to its login prompt')
            print((work / 'console.log').read_bytes()
                  [-2000:].decode(errors='replace'))
            return 3
        print(
            f'guest_peer: the guest is up after {time.monotonic() - started:.0f} s', flush=True)
        guest = Guest(console)
        guest.run('stty -echo')   # what a command prints, without the command
        guest.run(f'ifconfig vtnet0 inet {GUEST_IP}/24 up')
        reachable, out = guest.run(f'ping -c 3 -t 10 {NODE_IP}', 30)
        if reachable != 0:
            print(f'guest_peer: the guest does not reach the node:\n{out}')
            return 3
        _, version = guest.run('uname -r')
        print(
            f'guest_peer: FreeBSD {version.splitlines()[-1] if version else "?"}', flush=True)
        results = transfers(guest, options.megabytes)
        status = 0 if all(r['ok'] for r in results) else 1
        if options.record:
            Path(options.record).write_text(json.dumps(
                {'guest': version, 'transfers': results}) + '\n')
        guest.console.sendline('poweroff')
        try:
            console.expect(pexpect.EOF, timeout=60)
        except pexpect.TIMEOUT:
            pass
    finally:
        console.terminate(force=True)
        node.terminate()
        stopped = node.wait(10)
        node_log.close()
    said = (work / 'node.log').read_text()
    if stopped not in (0, -15):
        print(f'guest_peer: the node stopped with {stopped}:\n{said[-3000:]}')
        status = 1
    return status


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--node', required=True, help='host_node_static')
    parser.add_argument('--image', required=True,
                        help="the guest's disk image (qcow2; left unchanged)")
    parser.add_argument('--megabytes', type=int, default=4)
    parser.add_argument('--record', help='the transfers as JSON')
    parser.add_argument('--qemu', default=shutil.which('qemu-system-x86_64'))
    parser.add_argument('--inside', action='store_true',
                        help=argparse.SUPPRESS)
    parser.add_argument('--workdir', help=argparse.SUPPRESS)
    options = parser.parse_args()
    if options.inside:
        return inside(options)
    image = Path(options.image)
    qemu_img = shutil.which('qemu-img')
    if not image.exists() or not options.qemu or not qemu_img:
        print(f'guest_peer: no image ({image}) or no qemu: skipped')
        return 2
    with tempfile.TemporaryDirectory(prefix='guest_peer_') as workdir:
        sh(qemu_img, 'create', '-q', '-f', 'qcow2', '-F', 'qcow2', '-b', str(image.resolve()),
           str(Path(workdir, 'guest.qcow2')))
        command = ['unshare', '-Urn', sys.executable, '-B', str(Path(__file__).resolve()), '--inside', '--workdir',
                   workdir, '--node', str(Path(options.node).resolve()
                                          ), '--image', str(image.resolve()),
                   '--megabytes', str(options.megabytes), '--qemu', options.qemu]
        if options.record:
            command += ['--record', str(Path(options.record).resolve())]
        return subprocess.run(command).returncode


if __name__ == '__main__':
    sys.exit(main())

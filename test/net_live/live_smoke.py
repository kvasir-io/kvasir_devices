#!/usr/bin/env python3
"""The first test of a running host_node: the Linux kernel's own stack is the peer.

    net_ns.py --node <host_node> [--dhcp] -- python3 -B live_smoke.py --ip4 {ip4} --ip6 {ip6} --iface {iface}

Each case prints one line, `[PASS] name: what was seen` or `[FAIL] ...`; the exit status is 1 when any failed.
What is judged is counted or compared (bytes, hashes, answers), never timed: the time bounds below are hang guards.
"""
import argparse
import hashlib
import ipaddress
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time

ECHO_PORT = 8080
UDP_ECHO_PORT = 9000
ADMIN_PORT = 8083
IPERF_PORT = 5001
HOSTNAME = 'host-node'

results = []


def report(name, passed, detail):
    results.append(passed)
    print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}", flush=True)


def case(function):
    """Run one case; an exception is a failure with its text, not the end of the run."""
    name = function.__name__.removeprefix('case_').replace('_', '-')

    def run(*arguments):
        try:
            passed, detail = function(*arguments)
        except (OSError, subprocess.SubprocessError, ValueError) as error:
            passed, detail = False, f'{type(error).__name__}: {error}'
        report(name, passed, detail)
    return run


def run(*command, timeout=30):
    return subprocess.run(command, capture_output=True, text=True, timeout=timeout)


def ping(address, size, count=5):
    family = ['-6'] if ':' in address else []
    out = run('ping', *family, '-c', str(count), '-i',
              '0.2', '-W', '2', '-s', str(size), address)
    match = re.search(r'(\d+) packets transmitted, (\d+) received', out.stdout)
    received = int(match.group(2)) if match else 0
    return received == count, f'{received}/{count} answers to {size}-byte echo requests'


def connect(node, port, timeout=10):
    """A TCP connection to the node; `node` is an address, IPv6 with its %interface."""
    info = socket.getaddrinfo(node, port, type=socket.SOCK_STREAM)[0]
    connection = socket.socket(info[0], socket.SOCK_STREAM)
    connection.settimeout(timeout)
    connection.connect(info[4])
    return connection


def echo_exchange(node, payload):
    """Send `payload` to the echo port while reading it back; returns what came back."""
    connection = connect(node, ECHO_PORT)
    received = bytearray()

    def reader():
        try:
            while len(received) < len(payload):
                chunk = connection.recv(65536)
                if not chunk:
                    break
                received.extend(chunk)
        except OSError:
            pass

    thread = threading.Thread(target=reader)
    thread.start()
    try:
        connection.sendall(payload)
        connection.shutdown(socket.SHUT_WR)
    finally:
        thread.join(timeout=120)
        connection.close()
    return bytes(received)


@case
def case_ping4(node):
    return ping(node, 56)


@case
def case_ping4_fragmented(node):
    return ping(node, 4000)


@case
def case_ping6(node):
    return ping(node, 56)


@case
def case_ping6_fragmented(node):
    return ping(node, 4000)


@case
def case_namespace_sys(iface):
    """The namespace shows its OWN devices under /sys: the harness's promise, not the node's.

    sysfs lists the devices of the network namespace it was mounted in. With the machine's mount inherited a
    command that reads /sys/class/net/<iface>/address found no such device, and three suites of a firmware
    skipped cases for it without a word. net_ns.py mounts it anew.
    """
    try:
        address = open(f'/sys/class/net/{iface}/address').read().strip()
    except OSError as error:
        return False, f'/sys/class/net/{iface}/address: {error}'
    link = run('ip', '-o', 'link', 'show', 'dev', iface).stdout
    listed = sorted(os.listdir('/sys/class/net'))
    return address in link and listed == sorted(['lo', iface]), f'{iface} is {address}; /sys/class/net has {listed}'


@case
def case_neighbour(node, iface):
    out = run('ip', 'neigh', 'show', 'dev', iface).stdout
    known = [line for line in out.splitlines() if line.split()[0] ==
             node and 'lladdr' in line]
    return bool(known), known[0] if known else f'{node} is not in the neighbour table:\n{out}'


def echo_case(node, megabytes):
    payload = os.urandom(megabytes * 1024 * 1024)
    back = echo_exchange(node, payload)
    same = hashlib.sha256(back).digest() == hashlib.sha256(payload).digest()
    return same, f'{len(payload)} bytes sent, {len(back)} back, ' + ('identical' if same else 'DIFFERENT')


@case
def case_tcp_echo4(node, megabytes):
    return echo_case(node, megabytes)


@case
def case_tcp_echo6(node, megabytes):
    return echo_case(node, megabytes)


@case
def case_tcp_echo_one_byte_writes(node):
    """Many tiny segments: one byte a write, 2000 of them, each acknowledged by reading its echo."""
    connection = connect(node, ECHO_PORT)
    connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    wrong = 0
    for index in range(2000):
        octet = bytes([index & 0xff])
        connection.sendall(octet)
        if connection.recv(1) != octet:
            wrong += 1
    connection.close()
    return wrong == 0, f'2000 one-byte exchanges, {wrong} wrong'


@case
def case_tcp_connections_in_sequence(node):
    done = 0
    for index in range(40):
        payload = f'connection {index}\n'.encode()
        if echo_exchange(node, payload) == payload:
            done += 1
    return done == 40, f'{done}/40 connections opened, echoed and closed one after another'


@case
def case_tcp_connections_at_once(node):
    """Eight connections open together, each with its own megabyte."""
    payloads = [os.urandom(1024 * 1024) for _ in range(8)]
    back = [b''] * len(payloads)

    def worker(index):
        back[index] = echo_exchange(node, payloads[index])

    threads = [threading.Thread(target=worker, args=(index,))
               for index in range(len(payloads))]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=120)
    same = sum(1 for sent, got in zip(payloads, back) if sent == got)
    return same == len(payloads), f'{same}/{len(payloads)} parallel 1 MiB echoes identical'


def udp_echo(node, sizes):
    info = socket.getaddrinfo(node, UDP_ECHO_PORT, type=socket.SOCK_DGRAM)[0]
    with socket.socket(info[0], socket.SOCK_DGRAM) as udp:
        udp.settimeout(2)
        udp.connect(info[4])
        same = 0
        for size in sizes:
            payload = os.urandom(size)
            udp.send(payload)
            try:
                if udp.recv(65536) == payload:
                    same += 1
            except socket.timeout:
                pass
    return same == len(sizes), f'{same}/{len(sizes)} datagrams echoed identical (sizes {min(sizes)}..{max(sizes)})'


@case
def case_udp_echo4(node):
    return udp_echo(node, [1, 2, 17, 18, 46, 47, 512, 1024, 1471, 1472] * 20)


@case
def case_udp_echo4_fragmented(node):
    return udp_echo(node, [1473, 2000, 4000, 8000])


@case
def case_udp_echo6(node):
    return udp_echo(node, [1, 2, 512, 1024, 1451, 1452] * 20)


@case
def case_udp_echo6_fragmented(node):
    return udp_echo(node, [1453, 2000, 4000, 8000])


def global_address(node):
    """The node's global IPv6 address as its `status` command gives it; '' when it has none."""
    address = admin_values(admin(node, 'status')).get('ipv6_global', '')
    try:
        return address if not ipaddress.IPv6Address(address).is_unspecified else ''
    except ValueError:
        return ''


@case
def case_udp_reply_from_the_address_asked(target, host6, iface):
    """A request to the node's global address from this end's link-local one, on a connected socket.

    RFC 1122 section 4.1.3.5: a response has "a source address ... that is the same as the specific destination
    address of the request". Source selection for a link-local peer says "our link-local address"; a connected
    socket takes a datagram from no other address than the one it asked, and the kernel answers the stray one with
    a port unreachable."""
    sizes = [1, 64, 512, 1024] * 5
    same = 0
    with socket.socket(socket.AF_INET6, socket.SOCK_DGRAM) as udp:
        udp.settimeout(2)
        udp.bind((host6, 0, 0, socket.if_nametoindex(iface)))
        udp.connect((target, UDP_ECHO_PORT))
        for size in sizes:
            payload = os.urandom(size)
            try:
                udp.send(payload)
                if udp.recv(65536) == payload:
                    same += 1
            except (socket.timeout, ConnectionRefusedError):
                pass
    return same == len(sizes), f'{same}/{len(sizes)} datagrams to {target} from {host6} echoed from the address asked'


@case
def case_dhcpv6_address_after_declines(node, free):
    """The DHCPv6 server's range is four addresses, and this end holds three of them itself (net_ns.py --held6).

    RFC 8415 section 18.2.10.1: "The client MUST perform duplicate address detection ... on each of the received
    addresses ... before using the received addresses for any traffic. If any of the addresses are found to be in
    use on the link, the client sends a Decline message to the server". The node's probe, the kernel's answer for
    an address it holds, the Decline, and the server's next try - until the node has the one that is free."""
    wanted = ipaddress.IPv6Address(free)
    assigned = None
    for _ in range(60):
        # The node writes an address in full, the kernel with `::`: compared as addresses, not as text.
        assigned = ipaddress.IPv6Address(admin_values(
            admin(node, 'status')).get('ipv6_dhcp', '::'))
        if assigned == wanted:
            break
        time.sleep(1)
    declines = int(admin_values(admin(node, 'metrics')).get(
        'net.dhcpv6_declines_sent', '0'))
    if assigned != wanted:
        return False, f'the node has {assigned}, not {free}; it declined {declines}'
    answers = run('ping', '-6', '-c', '2', '-W', '2', free).returncode == 0
    payload = os.urandom(100000)
    same = answers and echo_exchange(free, payload) == payload
    return same and declines >= 1, (f'{declines} held addresses declined, then {free}: '
                                    f'{"answers ping, a 100 kB echo is identical" if same else "does not answer"}')


@case
def case_neighbour_probed_not_lost(node):
    """Forty-five seconds of echo requests, one a second, and nothing else - nothing that confirms the kernel to the
    node from above, as a TCP acknowledgement does.

    RFC 4861 section 7.3.3 (for ARP: RFC 1122 section 2.3.2.1, the unicast poll): thirty seconds after the last
    confirmation the neighbour is stale, the next frame to it is followed five seconds later by a probe to its own
    hardware address, and the kernel answers. No echo request goes unanswered meanwhile, and the neighbour is
    not given up."""
    def counted():
        values = admin_values(admin(node, 'metrics'))
        return [int(values.get(f'net.{counter}', '0')) for counter in ('neighbor_probes_sent', 'neighbor_unreachable')]
    before = counted()
    out = run('ping', '-c', '45', '-i', '1', '-W', '1', node, timeout=90)
    match = re.search(r'(\d+) packets transmitted, (\d+) received', out.stdout)
    received = int(match.group(2)) if match else 0
    probes, lost = (now - then for now, then in zip(counted(), before))
    return received == 45 and probes >= 1 and lost == 0, (f'{received}/45 echo requests answered, {probes} probes '
                                                          f'to the neighbour, {lost} neighbours given up')


def admin(node, line):
    connection = connect(node, ADMIN_PORT)
    connection.sendall(line.encode() + b'\n')
    data = bytearray()
    while not data.endswith(b'end\n'):
        chunk = connection.recv(65536)
        if not chunk:
            break
        data.extend(chunk)
    connection.close()
    return data.decode(errors='replace')


def admin_values(text):
    values = {}
    for line in text.splitlines():
        name, _, value = line.partition(' ')
        values[name] = value
    return values


@case
def case_admin_status(node):
    reply = admin(node, 'status')
    values = admin_values(reply)
    good = reply.endswith('end\n') and values.get(
        'ipv4') == node and values.get('mac', '').count(':') == 5
    # With a router that advertises - dnsmasq (net_ns.py --dhcp) - the node has a global address, and then the
    # router has named a resolver over IPv6 too: in its advertisement (RFC 8106) and in its DHCPv6 reply.
    has_router = ipaddress.IPv6Address(values.get(
        'ipv6_global', '::')) != ipaddress.IPv6Address('::')
    resolver = ipaddress.IPv6Address(values.get('ipv6_dns', '::'))
    if has_router:
        good = good and resolver != ipaddress.IPv6Address('::')
    return good, (f"ipv4 {values.get('ipv4')}, mac {values.get('mac')}, ipv6 {values.get('ipv6_global')}, "
                  f"resolver over IPv6 {resolver}")


@case
def case_admin_metrics(node):
    values = admin_values(admin(node, 'metrics'))
    received = int(values.get('net.frames_received', '0'))
    outcomes = int(values.get('net.frame_outcomes', '-1'))
    read = int(values.get('drv.frames_read', '0'))
    # One frame in, one outcome: the stack's outcome counters add up to the frames it received. And the whole
    # table: a reply that did not fit the server's buffer ends in a line `truncated` (it did, once counters had
    # been added - the last ones were missing, and this case said so only because it reads one of them).
    whole = 'truncated' not in values
    good = whole and received > 0 and received <= read and outcomes == received
    return good, (f'{len(values)} counters{"" if whole else ", CUT"}; {read} frames read, {received} to the stack, '
                  f'{outcomes} outcomes counted')


@case
def case_admin_unknown_command(node):
    reply = admin(node, 'no-such-command')
    return 'status' in reply and 'metrics' in reply, 'an unknown command is answered with the commands there are'


@case
def case_iperf_tcp(node):
    out = run('iperf', '-c', node, '-p', str(IPERF_PORT),
              '-t', '3', '-f', 'm', timeout=30).stdout
    match = re.search(r'([\d.]+)\s+MBytes\s+([\d.]+)\s+Mbits/sec', out)
    megabytes = float(match.group(1)) if match else 0.0
    return megabytes > 0, f'iperf moved {megabytes} MBytes' if match else f'no result line:\n{out}'


@case
def case_iperf_udp(node):
    """The server's report, as the iperf client prints it.

    The reference is iperf's own pair (iperf 2.2.1 client against iperf 2.2.1 server, no loss): the client prints
    `Sent N datagrams` and the server report `0/N-1` - the report's total is the highest sequence number, and the
    client's own count is one above it - with the same transfer as the client's own line.
    """
    out = run('iperf', '-u', '-c', node, '-p', str(IPERF_PORT),
              '-b', '10M', '-t', '2', '-f', 'm', timeout=30).stdout
    sent = re.search(r'Sent (\d+) datagrams', out)
    client = re.search(r'([\d.]+)\s+MBytes\s+[\d.]+\s+Mbits/sec\s*\n', out)
    server = re.search(r'Server Report:.*?([\d.]+)\s+MBytes\s+([\d.]+)\s+Mbits/sec\s+([\d.]+) ms\s+(\d+)/\s*(\d+)',
                       out, re.S)
    if not sent or not client or not server:
        return False, f'no server report in:\n{out}'
    lost, total = int(server.group(4)), int(server.group(5))
    good = (total == int(sent.group(1)) - 1 and lost == 0 and server.group(1) == client.group(1)
            and 'out-of-order' not in out)
    return good, (f'client: sent {sent.group(1)}, {client.group(1)} MBytes; '
                  f'server report: {lost}/{total} lost, {server.group(1)} MBytes')


# ---- through the SOCKS front: this end's programs use the stack's TCP as a client -----------------------------------

class SocksRefused(Exception):
    """The front answered a CONNECT with a failure (RFC 1928 section 6); `code` is its reply field."""

    def __init__(self, code):
        super().__init__(f'SOCKS reply {code}')
        self.code = code


def receive_exactly(connection, count):
    data = bytearray()
    while len(data) < count:
        chunk = connection.recv(count - len(data))
        if not chunk:
            raise ConnectionError(
                f'the front closed after {len(data)} of {count} bytes')
        data.extend(chunk)
    return bytes(data)


def socks_connect(front, address_type, address, port, timeout=40):
    """CONNECT through the front (RFC 1928): address type 1 = IPv4, 3 = a name, 4 = IPv6."""
    connection = socket.create_connection(
        ('127.0.0.1', front), timeout=timeout)
    connection.sendall(b'\x05\x01\x00')
    if receive_exactly(connection, 2) != b'\x05\x00':
        raise ConnectionError('the front did not take "no authentication"')
    connection.sendall(
        b'\x05\x01\x00' + bytes([address_type]) + address + struct.pack('>H', port))
    reply = receive_exactly(connection, 10)
    if reply[1] != 0:
        connection.close()
        raise SocksRefused(reply[1])
    return connection


class Servers:
    """What the far end is in these cases: this machine's own stack, serving on both families."""

    def __init__(self, blob):
        self.blob = blob
        self.threads = []
        self.source_port = self._listen(self._source)
        self.digest_port = self._listen(self._digest)
        self.http_port = self._listen(self._http)

    def _listen(self, handler):
        listener = socket.socket(socket.AF_INET6, socket.SOCK_STREAM)
        listener.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(('::', 0))
        listener.listen(32)

        def accept_loop():
            while True:
                try:
                    connection, _ = listener.accept()
                except OSError:
                    return
                threading.Thread(target=self._guarded, args=(
                    handler, connection), daemon=True).start()

        threading.Thread(target=accept_loop, daemon=True).start()
        return listener.getsockname()[1]

    @staticmethod
    def _guarded(handler, connection):
        try:
            handler(connection)
        except OSError:
            pass
        finally:
            connection.close()

    def _source(self, connection):
        """Sends the blob and closes: a download."""
        connection.sendall(self.blob)

    @staticmethod
    def _digest(connection):
        """Reads to the end, then answers with the SHA-256 of what came: an upload, closed from the client's side."""
        digest = hashlib.sha256()
        while chunk := connection.recv(65536):
            digest.update(chunk)
        connection.sendall(digest.hexdigest().encode())

    def _http(self, connection):
        """One HTTP/1.0 answer with the blob as its body, for a program that speaks HTTP."""
        request = b''
        while b'\r\n\r\n' not in request:
            chunk = connection.recv(4096)
            if not chunk:
                return
            request += chunk
        connection.sendall(
            b'HTTP/1.0 200 OK\r\nContent-Length: %d\r\n\r\n' % len(self.blob) + self.blob)


def read_to_end(connection):
    data = bytearray()
    while chunk := connection.recv(65536):
        data.extend(chunk)
    return bytes(data)


def socks_download(front, servers, address_type, address):
    connection = socks_connect(
        front, address_type, address, servers.source_port)
    data = read_to_end(connection)
    connection.close()
    same = hashlib.sha256(data).digest(
    ) == hashlib.sha256(servers.blob).digest()
    verdict = 'identical' if same else 'DIFFERENT'
    return same, f'{len(data)} of {len(servers.blob)} bytes through the stack, {verdict}'


@case
def case_socks_download4(front, servers, host4):
    return socks_download(front, servers, 1, socket.inet_aton(host4))


@case
def case_socks_download6(front, servers, host6):
    return socks_download(front, servers, 4, socket.inet_pton(socket.AF_INET6, host6))


@case
def case_socks_download_by_name(front, servers, name):
    """The stack's own resolver looks the name up."""
    return socks_download(front, servers, 3, bytes([len(name)]) + name.encode())


@case
def case_socks_upload(front, servers, host4):
    """The program sends, closes its sending side, and reads the far end's verdict: both directions and a half-close."""
    connection = socks_connect(
        front, 1, socket.inet_aton(host4), servers.digest_port)
    connection.sendall(servers.blob)
    connection.shutdown(socket.SHUT_WR)
    verdict = read_to_end(connection).decode(errors='replace')
    connection.close()
    same = verdict == hashlib.sha256(servers.blob).hexdigest()
    return same, f'{len(servers.blob)} bytes up; the far end ' + ('hashed the same' if same else f'said {verdict!r}')


@case
def case_socks_refused_port(front, host4):
    """Nothing listens there: the stack's SYN is answered with a reset, and the front says "connection refused" (5)."""
    with socket.socket() as probe:
        probe.bind((host4, 0))
        closed_port = probe.getsockname()[1]
    try:
        socks_connect(front, 1, socket.inet_aton(host4), closed_port).close()
    except SocksRefused as refused:
        return refused.code == 5, f'reply {refused.code} for a port nobody listens on'
    return False, 'the front reported a connection to a port nobody listens on'


@case
def case_socks_unknown_name(front):
    """A name nobody knows: "host unreachable" (4), in bounded time."""
    name = 'nowhere.invalid'
    try:
        socks_connect(front, 3, bytes(
            [len(name)]) + name.encode(), 80, timeout=90).close()
    except SocksRefused as refused:
        return refused.code == 4, f'reply {refused.code} for {name}'
    return False, f'the front reported a connection to {name}'


def resolve_through_node(node, name, family6=False, patience=20.0):
    """The admin command `resolve`, asked until the lookup has ended; returns its reply's values."""
    line = f'resolve {name} 6' if family6 else f'resolve {name}'
    deadline = time.monotonic() + patience
    while True:
        values = admin_values(admin(node, line))
        if values.get('state') not in ('pending', 'busy') or time.monotonic() >= deadline:
            return values
        time.sleep(0.25)   # the admin port admits ten sessions a second


@case
def case_resolve_command(node, name, host4):
    """The stack's resolver, asked from outside: an address, a NODATA, a name error, and what is no name."""
    found = resolve_through_node(node, name)
    other_family = resolve_through_node(node, name, family6=True)
    nobody = resolve_through_node(node, 'nowhere.invalid')
    no_name = resolve_through_node(node, 'two..dots')
    good = (found.get('state') == 'resolved' and found.get('address') == host4
            and other_family.get('state') == 'noData' and nobody.get('state') == 'notFound'
            and no_name.get('state') == 'badName')
    return good, (f"{name}: {found.get('state')} {found.get('address', '')}, its AAAA: {other_family.get('state')}, "
                  f"nowhere.invalid: {nobody.get('state')}, two..dots: {no_name.get('state')}")


@case
def case_resolve_over_tcp(node, name):
    """Two names with more addresses than a datagram holds (net_ns.py --dhcp: big. and huge. of the name's domain).

    RFC 7766 section 5: a stub resolver "MUST support TCP". The node announces 1232 octets (EDNS(0)); eighty and
    a hundred and twenty addresses are more, dnsmasq answers "truncated", and the node asks again on a
    connection. The second answer does not fit the packet the node reads a reply into either: it is used as far
    as it was read."""
    def counted():
        values = admin_values(admin(node, 'metrics'))
        return [int(values.get(f'net.{counter}', '0'))
                for counter in ('dns_truncated_replies', 'dns_tcp_queries', 'dns_tcp_failures')]
    before = counted()
    big = resolve_through_node(node, 'big.' + name)
    huge = resolve_through_node(node, 'huge.' + name)
    truncated, asked, failed = (
        now - then for now, then in zip(counted(), before))

    def inside(found, network):
        try:
            return found.get('state') == 'resolved' and ipaddress.ip_address(found.get('address', '')) in network
        except ValueError:
            return False
    good = (inside(big, ipaddress.ip_network('198.51.100.0/24'))
            and inside(huge, ipaddress.ip_network('203.0.113.0/24'))
            and truncated == 2 and asked == 2 and failed == 0)
    return good, (f"big: {big.get('state')} {big.get('address', '')}, huge: {huge.get('state')} "
                  f"{huge.get('address', '')}; {truncated} truncated replies, {asked} asked over TCP, {failed} failed")


@case
def case_socks_downloads_at_once(front, servers, host4):
    results = [None] * 6

    def worker(index):
        try:
            results[index] = socks_download(
                front, servers, 1, socket.inet_aton(host4))[0]
        except (OSError, SocksRefused) as error:
            results[index] = repr(error)

    threads = [threading.Thread(target=worker, args=(index,))
               for index in range(len(results))]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=120)
    good = sum(1 for result in results if result is True)
    return good == len(results), f'{good}/{len(results)} downloads at once identical' + (
        '' if good == len(results) else f': {results}')


@case
def case_socks_curl(front, servers, host4):
    """A program that knows nothing of any of this: curl, told to use the front."""
    out = subprocess.run(['curl', '--silent', '--show-error', '--max-time', '60', '--socks5', f'127.0.0.1:{front}',
                          f'http://{host4}:{servers.http_port}/blob'], capture_output=True, timeout=90)
    same = hashlib.sha256(out.stdout).digest(
    ) == hashlib.sha256(servers.blob).digest()
    return same, (f'curl fetched {len(out.stdout)} bytes through the stack, identical' if same else
                  f'curl: exit {out.returncode}, {len(out.stdout)} bytes, {out.stderr.decode(errors="replace")[:200]}')


def mdns_query(name, record_type, iface_address):
    """One multicast DNS question (RFC 6762); returns the answer records as (type, data)."""
    labels = b''.join(bytes([len(label)]) + label.encode()
                      for label in name.split('.')) + b'\0'
    question = struct.pack('>HHHHHH', 0, 0, 1, 0, 0, 0) + \
        labels + struct.pack('>HH', record_type, 1)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        udp.bind(('', 5353))
        udp.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF,
                       socket.inet_aton(iface_address))
        udp.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                       socket.inet_aton('224.0.0.251') + socket.inet_aton(iface_address))
        udp.settimeout(3)
        udp.sendto(question, ('224.0.0.251', 5353))
        while True:
            data, _ = udp.recvfrom(9000)
            flags, _, answers = struct.unpack('>HHH', data[2:8])
            if flags & 0x8000 and answers:
                return data


@case
def case_mdns(node, iface_address):
    try:
        answer = mdns_query(f'{HOSTNAME}.local', 1, iface_address)
    except socket.timeout:
        return False, f'no answer to an A question for {HOSTNAME}.local'
    return socket.inet_aton(node) in answer, f'{HOSTNAME}.local answered with {node}'


@case
def case_interface_down_and_up(node, iface):
    """The kernel's end goes down and comes back: its neighbour entries are gone, the node answers again."""
    run('ip', 'link', 'set', iface, 'down')
    run('ip', 'link', 'set', iface, 'up')
    for _ in range(20):
        if run('ping', '-c', '1', '-W', '1', node).returncode == 0:
            payload = os.urandom(100000)
            same = echo_exchange(node, payload) == payload
            return same, 'ping answers again and a 100 kB echo is identical'
    return False, 'no ping answer within 20 tries after the interface came back'


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--ip4', required=True, help="the node's IPv4 address")
    parser.add_argument('--ip6', required=True,
                        help="the node's link-local IPv6 address, with %%interface")
    parser.add_argument('--iface', required=True,
                        help='the interface the node is behind')
    parser.add_argument('--host4', default='192.0.2.1',
                        help="this end's IPv4 address on that interface")
    parser.add_argument('--megabytes', type=int, default=20,
                        help='how much goes through each TCP echo (default 20)')
    parser.add_argument('--socks', type=int, default=0,
                        help="the port of the node's SOCKS front on 127.0.0.1 (the node's --socks5); 0: no such cases")
    parser.add_argument('--host6', default='fe80::ff:fe00:1',
                        help="this end's IPv6 address the node can reach")
    parser.add_argument('--name', default='',
                        help="a name the node's resolver resolves to --host4 (kernel.test with net_ns.py --dhcp)")
    parser.add_argument('--dhcp6', default='',
                        help="the one address of the DHCPv6 server's range this end does not hold itself: the node "
                        'has to end up with it (net_ns.py --held6, {dhcp6_free})')
    parser.add_argument('--reachability', action='store_true',
                        help='the case that takes 45 s: a neighbour nothing confirms is probed, and not lost')
    parser.add_argument('--no-iperf', action='store_true',
                        help='leave the two iperf cases out: a run that is captured stays small without them')
    options = parser.parse_args()
    for tool in ('ping', 'ip') + (() if options.no_iperf else ('iperf',)):
        if shutil.which(tool) is None:
            sys.exit(f'live_smoke: `{tool}` is not installed')

    case_ping4(options.ip4)
    case_ping4_fragmented(options.ip4)
    case_ping6(options.ip6)
    case_ping6_fragmented(options.ip6)
    case_neighbour(options.ip4, options.iface)
    case_namespace_sys(options.iface)
    case_tcp_echo4(options.ip4, options.megabytes)
    case_tcp_echo6(options.ip6, options.megabytes)
    case_tcp_echo_one_byte_writes(options.ip4)
    case_tcp_connections_in_sequence(options.ip4)
    case_tcp_connections_at_once(options.ip4)
    case_udp_echo4(options.ip4)
    case_udp_echo4_fragmented(options.ip4)
    case_udp_echo6(options.ip6)
    case_udp_echo6_fragmented(options.ip6)
    # Only a node with a second address can answer from the wrong one (the --dhcp run: router advertisements).
    if target := global_address(options.ip4):
        case_udp_reply_from_the_address_asked(
            target, options.host6, options.iface)
    if options.dhcp6:
        case_dhcpv6_address_after_declines(options.ip4, options.dhcp6)
    case_admin_status(options.ip4)
    case_admin_metrics(options.ip4)
    case_admin_unknown_command(options.ip4)
    if not options.no_iperf:
        case_iperf_tcp(options.ip4)
        case_iperf_udp(options.ip4)
    case_mdns(options.ip4, options.host4)
    if options.name:
        case_resolve_command(options.ip4, options.name, options.host4)
        case_resolve_over_tcp(options.ip4, options.name)
    if options.socks:
        servers = Servers(os.urandom(options.megabytes * 1024 * 1024 // 4))
        case_socks_download4(options.socks, servers, options.host4)
        case_socks_download6(options.socks, servers, options.host6)
        case_socks_upload(options.socks, servers, options.host4)
        case_socks_refused_port(options.socks, options.host4)
        case_socks_downloads_at_once(options.socks, servers, options.host4)
        if shutil.which('curl'):
            case_socks_curl(options.socks, servers, options.host4)
        if options.name:
            case_socks_download_by_name(options.socks, servers, options.name)
            case_socks_unknown_name(options.socks)
    if options.reachability:
        case_neighbour_probed_not_lost(options.ip4)
    case_interface_down_and_up(options.ip4, options.iface)

    failed = results.count(False)
    print(f'\n{len(results)} cases, {failed} failed')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())

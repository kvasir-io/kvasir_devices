#!/usr/bin/env python3
"""The node's mDNS responder (src/kvasir/Net/Mdns.hpp) against avahi-daemon, a responder that is not ours, on one link.

    mdns_cell.py --node build/clang/net_live/host_node_static [--helper /usr/local/sbin/net_host_link]

In a private namespace (net_ns.py: tap0, the kernel's end 192.0.2.1, the node at 192.0.2.2 as "host-node.local")
avahi-daemon runs on the kernel's end of tap0, with a D-Bus system bus of its own - which takes root once:
tools/net_host_link.sh `up avahi`, run through `sudo -n` (its install puts it in sudoers), `down` afterwards. avahi
is asked over that bus (dbus-send, org.freedesktop.Avahi.Server; no environment variable), the node over its admin
port (`mdns`: the name it holds, whether it is established, whether another host claimed a name of ours; `resolve`:
a name looked up by the node). Both ways round: avahi resolves the node's name (the node the responder), and the node
resolves avahi's (Mdns.hpp's MdnsQuerier: RFC 6762 section 5.1's one-shot query from an ephemeral port, answered by
avahi as section 6.7's legacy unicast response).

Two avahis one after the other, in the namespace of the same node:

  beside     avahi as "mdns-cell": avahi resolves host-node.local to the node's IPv4 address and to one of its IPv6
             addresses (RFC 6762 section 6: the A and AAAA records the responder answers for), and the node keeps
             its name with no conflict seen - avahi's own probes and announcements are for another name, and its
             goodbye (section 10.1) when it stops is no claim on ours; the node resolves mdns-cell.local to avahi's
             IPv4 address and to one of its IPv6 ones, and a name nobody holds ends as timedOut (section 5.1:
             "shortened to two or three seconds");
  newcomer   avahi as "host-node", the node's name: avahi probes for it, the node answers (section 8.2: an
             established host defends its records - a probe is answered like a query), avahi takes another name
             (section 9), and host-node.local still resolves to the node, which saw no conflict (a probe is a
             question, not a claim); the node resolves avahi's new name to avahi's address.

Exit 0 pass, 1 a check failed, 2 skipped (no avahi, no dbus-send, or the helper not allowed through sudo -n), 3 the
node did not come up or reported a fault (net_ns.py), 4 avahi did not come up.
Options only; no environment variable is read or set.
"""
import argparse
import ipaddress
import json
import os
import pwd
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ADMIN_PORT = 8083
NODE_NAME = 'host-node.local'
NODE_V4 = '192.0.2.2'
# The kernel's end of tap0 (net_ns.py), where avahi runs.
AVAHI_V4 = '192.0.2.1'
# avahi's name in the first part; the namespace is named so (net_host_link.sh: `_` becomes `-`).
BESIDE = 'mdns_cell'
# The node's name as a namespace's: avahi then asks for host-node.local.
NEWCOMER = 'host_node'
# avahi probes three times, 250 ms apart, after up to 250 ms, and announces (RFC 6762 sections 8.1, 8.3): a name is
# settled within seconds; a rename after a lost probe starts that again.
SETTLE = 20


def ask(address, command):
    with socket.create_connection((address, ADMIN_PORT), timeout=2) as connection:
        connection.sendall(command.encode() + b'\n')
        reply = b''
        while chunk := connection.recv(4096):
            reply += chunk
    return dict(line.split(' ', 1) for line in reply.decode().splitlines() if ' ' in line)


def kernel_addresses():
    """The addresses of the kernel's end of tap0 - avahi's, in this namespace (`ip -j address`)."""
    result = subprocess.run(
        ['ip', '-j', 'address', 'show', 'dev', 'tap0'], capture_output=True, text=True)
    try:
        return [entry['local'] for link in json.loads(result.stdout) for entry in link.get('addr_info', [])]
    except (ValueError, KeyError):
        return []


def resolve_on_node(address, line):
    """The admin command `resolve`, asked again while the lookup runs (the first call starts it): the last reply."""
    deadline = time.monotonic() + 10
    reply = {}
    while time.monotonic() < deadline:
        reply = ask(address, line)
        if reply.get('state') != 'pending':
            break
        time.sleep(0.2)
    return reply


def inside(options):
    """In net_ns.py's namespace: say this process's number (the namespace avahi joins), then report what the node
    says of its name and addresses, and run the `resolve` requests the outer half leaves in the work directory
    (request-N: the command line; answer-N: the node's last reply), until the outer half is done."""
    work = Path(options.work)
    (work / 'pid.tmp').write_text(str(os.getpid()))
    os.replace(work / 'pid.tmp', work / 'pid')
    deadline = time.monotonic() + options.patience
    while not (work / 'done').exists() and time.monotonic() < deadline:
        try:
            report = {'mdns': ask(options.address, 'mdns'),
                      'status': ask(options.address, 'status'),
                      'kernel': kernel_addresses()}
            for request in sorted(work.glob('request-*')):
                number = request.name.removeprefix('request-')
                answer = resolve_on_node(
                    options.address, request.read_text().strip())
                request.unlink()
                (work / f'answer-{number}.tmp').write_text(json.dumps(answer))
                os.replace(work / f'answer-{number}.tmp',
                           work / f'answer-{number}')
        except OSError as error:
            report = {'error': str(error)}
        (work / 'node.tmp').write_text(json.dumps(report))
        os.replace(work / 'node.tmp', work / 'node.json')
        time.sleep(0.3)
    return 0


class Avahi:
    """One avahi-daemon in the cell's namespace (net_host_link.sh up avahi), asked over its own bus."""

    def __init__(self, helper, name, pid, interface):
        self.helper, self.name = helper, name
        self.bus = f'unix:path=/run/net_host_link_avahi/{name}/dbus/system_bus_socket'
        self.up = subprocess.run(['sudo', '-n', helper, 'up', 'avahi', name, pwd.getpwuid(os.getuid()).pw_name,
                                  str(pid), interface], capture_output=True, text=True)

    def call(self, method, *arguments):
        """org.freedesktop.Avahi.Server.<method>: the reply's strings, None when it failed."""
        result = subprocess.run(['dbus-send', f'--bus={self.bus}', '--print-reply', '--reply-timeout=5000',
                                 '--dest=org.freedesktop.Avahi', '/', f'org.freedesktop.Avahi.Server.{method}',
                                 *arguments], capture_output=True, text=True)
        if result.returncode != 0:
            return None
        return re.findall(r'string "([^"]*)"', result.stdout)

    def hostname(self):
        reply = self.call('GetHostNameFqdn')
        return reply[0] if reply else None

    def state(self):
        """AVAHI_SERVER_RUNNING is 2 (avahi-common/defs.h): the host name probed and announced."""
        result = subprocess.run(['dbus-send', f'--bus={self.bus}', '--print-reply', '--dest=org.freedesktop.Avahi',
                                 '/', 'org.freedesktop.Avahi.Server.GetState'], capture_output=True, text=True)
        found = re.search(r'int32 (-?\d+)', result.stdout)
        return int(found.group(1)) if result.returncode == 0 and found else None

    def resolve(self, name, family):
        """ResolveHostName(interface, protocol, name, aprotocol, flags): the address, None when nobody answered.
        AVAHI_IF_UNSPEC and AVAHI_PROTO_UNSPEC are -1, AVAHI_PROTO_INET 0, AVAHI_PROTO_INET6 1."""
        reply = self.call('ResolveHostName', 'int32:-1', 'int32:-1', f'string:{name}',
                          f'int32:{0 if family == 4 else 1}', 'uint32:0')
        return reply[1] if reply and len(reply) >= 2 else None

    def down(self):
        return subprocess.run(['sudo', '-n', self.helper, 'down', self.name], capture_output=True, text=True)


def keeper(helper):
    """A process that takes down every name written to it once its input ends: only this script holds the other end
    of that pipe, so it does so however the script ends, by a runner's time limit (SIGKILL) as well. In a session of
    its own: a signal to the script's process group is not for it."""
    script = 'names=$(cat); for name in $names; do sudo -n "$0" down "$name"; done'
    return subprocess.Popen(['sh', '-c', script, helper], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, text=True, start_new_session=True)


def wait_until(what, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        value = what()
        if value:
            return value
        time.sleep(0.25)
    return None


def node_report(work):
    try:
        return json.loads((work / 'node.json').read_text())
    except (OSError, ValueError):
        return {}


def node_resolves(work, name, family):
    """The node's own lookup of `name` (`resolve NAME [6]`, run by the inner half): its reply, {} when none came."""
    number = len(list(work.glob('answer-*'))) + \
        len(list(work.glob('request-*')))
    line = f'resolve {name} 6' if family == 6 else f'resolve {name}'
    (work / f'request-{number}.tmp').write_text(line)
    os.replace(work / f'request-{number}.tmp', work / f'request-{number}')
    answer = wait_until(lambda: (work / f'answer-{number}').exists(), 30)
    return json.loads((work / f'answer-{number}').read_text()) if answer else {}


def same_address(text, choices):
    try:
        return any(ipaddress.ip_address(text) == ipaddress.ip_address(choice) for choice in choices)
    except ValueError:
        return False


def outside(options):
    failures = []

    def check(ok, text):
        print(f'  {text:100} {"ok" if ok else "FAILED"}', flush=True)
        if not ok:
            failures.append(text)

    work = Path(tempfile.mkdtemp(prefix='mdns_cell_'))
    command = [sys.executable, '-B', str(HERE / 'net_ns.py'), '--node', str(Path(options.node).resolve()), '--',
               sys.executable, '-B', str(Path(__file__).resolve()
                                         ), '--inside', '{ip4}', '--work', str(work),
               '--patience', str(options.patience)]
    cell = subprocess.Popen(command)
    kept = keeper(options.helper)

    def up(name):
        print(name, file=kept.stdin, flush=True)
        return Avahi(options.helper, name, pid.strip(), 'tap0')

    try:
        pid = wait_until(lambda: (work / 'pid').exists()
                         and (work / 'pid').read_text(), 30)
        if not pid or cell.poll() is not None:
            print('mdns_cell: the namespace did not come up')
            return 3
        established = wait_until(lambda: node_report(work).get(
            'mdns', {}).get('state') == 'established', SETTLE)
        check(bool(established),
              f'the node holds {NODE_NAME}: ' + json.dumps(node_report(work).get('mdns')))

        print(f'beside: avahi as {BESIDE.replace("_", "-")}.local')
        avahi = up(BESIDE)
        if avahi.up.returncode != 0:
            print(
                f'mdns_cell: avahi did not come up: {avahi.up.stderr.strip()}')
            return 4
        running = wait_until(lambda: avahi.state() == 2, SETTLE)
        check(bool(running), f'avahi is running as {avahi.hostname()}')
        status = node_report(work).get('status', {})
        # The node writes its addresses uncompressed (fe80:0:0:0:0:ff:fe00:2), avahi compressed: compared as addresses.
        node6 = {str(ipaddress.ip_address(text)) for text in (status.get('ipv6_link_local'), status.get('ipv6_global'))
                 if text and ipaddress.ip_address(text) != ipaddress.ip_address('::')}
        address4 = wait_until(lambda: avahi.resolve(NODE_NAME, 4), SETTLE)
        check(address4 == NODE_V4,
              f'avahi resolves {NODE_NAME} to {address4} (the node: {NODE_V4})')
        address6 = wait_until(lambda: avahi.resolve(NODE_NAME, 6), SETTLE)
        check(address6 is not None and str(ipaddress.ip_address(address6.split('%')[0])) in node6,
              f'avahi resolves {NODE_NAME} over IPv6 to {address6} (the node: {", ".join(sorted(node6))})')
        # The node as the querier: avahi's name, both families, and a name nobody holds.
        avahi_name = avahi.hostname() or f'{BESIDE.replace("_", "-")}.local'
        kernel = node_report(work).get('kernel', [])
        reply = node_resolves(work, avahi_name, 4)
        check(reply.get('state') == 'resolved' and reply.get('address') == AVAHI_V4,
              f'the node resolves {avahi_name} to {reply.get("address")} (avahi: {AVAHI_V4}): ' + json.dumps(reply))
        reply = node_resolves(work, avahi_name, 6)
        check(reply.get('state') == 'resolved' and same_address(reply.get('address', ''), kernel),
              f'the node resolves {avahi_name} over IPv6 to {reply.get("address")} (avahi: {", ".join(kernel)}): '
              + json.dumps(reply))
        reply = node_resolves(work, 'nobody-here.local', 4)
        check(reply.get('state') == 'timedOut' and 'address' not in reply,
              'nobody-here.local ends as timedOut: ' + json.dumps(reply))
        avahi.down()
        # avahi's goodbye (RFC 6762 section 10.1) has reached the node
        time.sleep(2)
        mdns = node_report(work).get('mdns', {})
        check(mdns.get('name') == NODE_NAME and mdns.get('conflict') == 'no',
              f'the node kept {NODE_NAME}, no conflict: ' + json.dumps(mdns))

        print(
            f'newcomer: avahi as {NEWCOMER.replace("_", "-")}.local, the node\'s name')
        avahi = up(NEWCOMER)
        if avahi.up.returncode != 0:
            print(
                f'mdns_cell: avahi did not come up: {avahi.up.stderr.strip()}')
            return 4
        running = wait_until(lambda: avahi.state() == 2, SETTLE)
        renamed = avahi.hostname()
        check(bool(running) and renamed not in (None, NODE_NAME),
              f'avahi lost the probe for {NODE_NAME} and took {renamed} (RFC 6762 sections 8.2, 9)')
        address4 = wait_until(lambda: avahi.resolve(NODE_NAME, 4), SETTLE)
        check(address4 == NODE_V4,
              f'{NODE_NAME} still resolves to the node: {address4}')
        if renamed and renamed != NODE_NAME:
            own = wait_until(lambda: avahi.resolve(renamed, 4), SETTLE)
            check(own == AVAHI_V4,
                  f"{renamed} resolves to avahi's end: {own}")
            reply = node_resolves(work, renamed, 4)
            check(reply.get('state') == 'resolved' and reply.get('address') == AVAHI_V4,
                  f'the node resolves {renamed} to {reply.get("address")}: ' + json.dumps(reply))
        mdns = node_report(work).get('mdns', {})
        check(mdns.get('name') == NODE_NAME and mdns.get('conflict') == 'no' and mdns.get('state') == 'established',
              f'the node kept {NODE_NAME}, no conflict - a probe is a question: ' + json.dumps(mdns))
    finally:
        kept.stdin.close()
        kept.wait()
        (work / 'done').write_text('')
        try:
            code = cell.wait(timeout=60)
        except subprocess.TimeoutExpired:
            cell.kill()
            code = cell.wait()
        shutil.rmtree(work, ignore_errors=True)
    if code == 3:
        return 3
    print(f'\n{len(failures)} failed')
    return 1 if failures or code != 0 else 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--node', help='host_node_static')
    parser.add_argument('--helper', default='/usr/local/sbin/net_host_link',
                        help='the installed copy of tools/net_host_link.sh, allowed through sudo -n')
    parser.add_argument('--patience', type=int, default=180,
                        help='seconds the namespace waits for the cell at most')
    parser.add_argument('--inside', metavar='ADDRESS', help=argparse.SUPPRESS)
    parser.add_argument('--work', help=argparse.SUPPRESS)
    options = parser.parse_args()
    if options.inside:
        options.address = options.inside
        return inside(options)
    if not options.node:
        parser.error('--node is needed')
    for tool in ('avahi-daemon', 'dbus-daemon', 'dbus-send'):
        if not shutil.which(tool):
            print(f'mdns_cell: no {tool}: skipped')
            return 2
    if subprocess.run(['sudo', '-n', options.helper, 'status'], capture_output=True).returncode != 0:
        print(f'mdns_cell: sudo -n {options.helper} is not allowed: skipped')
        return 2
    return outside(options)


if __name__ == '__main__':
    sys.exit(main())

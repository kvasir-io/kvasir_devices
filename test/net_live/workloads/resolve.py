#!/usr/bin/env python3
"""Resolve real names with the stack's own resolver and with this machine's, and compare.

    resolve.py --admin 192.0.2.2:8083 --names names.txt [--at-once 4] [--rate 8] [--token TOKEN]

Every name of the list is asked twice of each side - for an IPv4 and for an IPv6 address: of host_node through its
admin command `resolve NAME [6]` (the stack's DnsClient, over the stack's UDP, at the resolver the node was given),
and of this machine through getaddrinfo. The two must agree on what there is to find:

    the stack says        this machine has
    resolved              at least one address of that family
    notFound / noData     none

An address the stack found that is not among those this machine got is counted, not failed: a name served by many
hosts answers every question differently. `failed` and `timedOut` are failures. `truncated` - the answer did not fit a
datagram and the stack has no way to ask over TCP - is counted and listed on its own: a name the stack cannot reach.

The list: one name a line, `#` starts a comment. `--at-once` lookups run in the stack at a time (it has a handful of
query slots; the command says `busy` beyond them and the name is asked again).

One summary; the exit status is 1 when the two sides disagreed on a name, or a lookup failed. Options only; no
environment variable is read.
"""
import argparse
import socket
import sys
import time
from pathlib import Path


class Admin:
    """host_node's admin port: one command a connection, and no more connections a second than it admits."""

    def __init__(self, address, token, rate):
        host, _, port = address.rpartition(':')
        self.address = (host, int(port))
        self.token = token
        self.interval = 1.0 / rate
        self.next_at = 0.0

    def ask(self, line):
        for _ in range(5):
            wait = self.next_at - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            self.next_at = time.monotonic() + self.interval
            try:
                return self.once(line)
            except (ConnectionError, socket.timeout):
                # over its rate, or busy with another session: again in a moment
                time.sleep(0.5)
        return {'state': 'noReply'}

    def once(self, line):
        with socket.create_connection(self.address, timeout=10) as connection:
            if self.token:
                # the token is the first line
                connection.sendall(f'{self.token}\n'.encode())
            connection.sendall(line.encode() + b'\n')
            data = bytearray()
            while not data.endswith(b'end\n'):
                chunk = connection.recv(65536)
                if not chunk:
                    break
                data.extend(chunk)
        return values_of(data)


def values_of(data):
    values = {}
    for reply_line in data.decode(errors='replace').splitlines():
        name, _, value = reply_line.partition(' ')
        values[name] = value
    return values


def here(name, want_v6):
    """The addresses of that family this machine's resolver finds; empty when there are none."""
    family = socket.AF_INET6 if want_v6 else socket.AF_INET
    try:
        return {entry[4][0] for entry in socket.getaddrinfo(name, None, family, socket.SOCK_STREAM)}
    except socket.gaierror:
        return set()


def same_address(text, addresses, want_v6):
    family = socket.AF_INET6 if want_v6 else socket.AF_INET
    try:
        packed = socket.inet_pton(family, text)
    except OSError:
        return False
    return any(socket.inet_pton(family, address.split('%')[0]) == packed for address in addresses)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--admin', required=True,
                        metavar='HOST:PORT', help="host_node's admin port")
    parser.add_argument('--names', required=True,
                        help='the list of names (see above)')
    parser.add_argument('--at-once', type=int, default=4,
                        help='lookups running in the stack at a time (default 4)')
    parser.add_argument(
        '--token', help="the admin port's token, if it has one")
    parser.add_argument('--patience', type=float, default=40.0,
                        help='seconds a lookup may take (default 40)')
    parser.add_argument('--rate', type=float, default=8.0,
                        help='commands a second at most: the admin port admits ten sessions a second (default 8)')
    options = parser.parse_args()

    names = [fields[0] for line in Path(options.names).read_text().splitlines()
             if (fields := line.split('#', 1)[0].split())]
    if not names:
        sys.exit(f'resolve: {options.names} names no name')
    todo = [(name, want_v6) for name in names for want_v6 in (False, True)]
    admin = Admin(options.admin, options.token, options.rate)
    before = admin.ask('metrics')

    results = {}   # (name, want_v6) -> (state, address)
    running = {}   # (name, want_v6) -> the time it was started
    position = 0
    while position < len(todo) or running:
        while position < len(todo) and len(running) < options.at_once:
            running[todo[position]] = time.monotonic()
            position += 1
        for key in list(running):
            name, want_v6 = key
            reply = admin.ask(
                f'resolve {name} 6' if want_v6 else f'resolve {name}')
            state = reply.get('state', 'noReply')
            if state in ('pending', 'busy') and time.monotonic() - running[key] < options.patience:
                continue
            results[key] = (state, reply.get('address', ''))
            del running[key]

    counts = {}
    disagreed = []
    truncated = []
    other_address = 0
    for key in todo:
        name, want_v6 = key
        state, address = results[key]
        counts[state] = counts.get(state, 0) + 1
        addresses = here(name, want_v6)
        what = f"{name} ({'AAAA' if want_v6 else 'A'})"
        if state == 'resolved':
            if not addresses:
                disagreed.append(
                    f'{what}: the stack found {address}, this machine nothing')
            elif not same_address(address, addresses, want_v6):
                other_address += 1
        elif state in ('notFound', 'noData'):
            if addresses:
                disagreed.append(
                    f'{what}: the stack says {state}, this machine has {len(addresses)} address(es)')
        elif state == 'truncated':
            truncated.append(
                f'{what}: this machine has {len(addresses)} address(es)')
        else:
            disagreed.append(f'{what}: the lookup ended as {state}')

    after = admin.ask('metrics')
    print(f'{len(todo)} lookups of {len(names)} names: ' +
          ', '.join(f'{count} {state}' for state, count in sorted(counts.items())))
    print(f'{other_address} resolved to an address this machine was not given (names with many hosts)')
    for counter in ('net.dns_truncated_replies', 'net.dns_retransmits', 'net.dns_timeouts', 'net.dns_cache_hits'):
        if counter in after:
            print(
                f"{counter} +{int(after[counter]) - int(before.get(counter, '0'))}")
    if truncated:
        print(
            f'{len(truncated)} truncated (the stack cannot reach these names: no DNS over TCP):')
        for line in truncated:
            print(f'  {line}')
    if disagreed:
        print(f'{len(disagreed)} DISAGREED or failed:')
        for line in disagreed:
            print(f'  {line}')
        return 1
    print('the two resolvers agree on every name')
    return 0


if __name__ == '__main__':
    sys.exit(main())

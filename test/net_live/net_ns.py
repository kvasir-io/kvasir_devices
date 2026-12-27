#!/usr/bin/env python3
"""Give host_node a network of its own and run a command against it.

    net_ns.py [options] -- COMMAND [ARG]...

A private user, network and mount namespace is entered (`unshare -Urnm`: no privilege needed, nothing on the host
changes, and everything in it is gone when this script exits). `/sys` is mounted anew there, so that
`/sys/class/net` lists the namespace's devices and not the machine's. In it:

    tap0            192.0.2.1/24 and 2001:db8:0:1::1/64, 02:00:00:00:00:01 - the kernel's end; host_node, at
                    02:00:00:00:00:02, is the other end
    dnsmasq         (--dhcp) leases 192.0.2.100-150, router advertisements for 2001:db8:0:1::/64, DNS
                    (--no-router: no advertisements; --name NAME=ADDRESS: one more name it answers)
    host_node       on tap0, the admin port open to both prefixes

COMMAND then runs inside the namespace. In its arguments `{ip4}` becomes the node's IPv4 address, `{ip6}` its
link-local IPv6 address with the interface (`fe80::...%tap0`), `{iface}` the interface, `{node_log}` the file with the
node's own output. The exit status is the command's - or 3 when the node did not come up, died, or left a sanitizer
report, whatever the command said.

What the kernel counted while COMMAND ran - every counter of /proc/net/snmp, netstat and snmp6 that moved, which in a
namespace of its own is this run and nothing else - is the last line on standard error:
`net_ns: kernel counted {"TcpExt.TCPSACKReneging": 3, ...}` (JSON; empty when nothing moved). The kernel is the
peer: what it saw the node do wrong - timestamps going backwards (PAWSEstab), selective acknowledgements taken back
(TCPSACKReneging), data sent twice (TCPDSACKOldSent) - shows there and nowhere else.

With `--bridge PATH` (the net_bridge binary) the kernel's end and the node are not on one device: net_bridge has tap0,
the node a descriptor of its own, and the simulation's wire runs between them (`--bridge-arg=--a-to-b`,
`--bridge-arg=loss=1%` ...: a is the kernel's end, b the node's). What it counted is printed at the end.

With `--device tap:NAME` or `--device macvtap:NAME` there is no node: the far end of the bridge is that device of
this machine - opened before the namespace is entered, where its name means something - and the peer is whatever is
behind it: a board on a cable. `--peer4` (and `--peer6`, a link-local address) say where it is, `--address4` what
this end is called on its network. The device is this user's already (tools/net_host_link.sh makes one).
Behind a macvtap this end takes the hardware address of that interface (`--mac` says otherwise): the machine's own
stack on the interface under it still hears - and answers - what is broadcast on the cable, and the peer must not
be told two hardware addresses for one IP address.

Options are command-line options only; the script reads no environment variable.
"""
import argparse
import fcntl
import json
import os
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HOST_V4 = '192.0.2.1'
NODE_V4_STATIC = '192.0.2.2'
PREFIX_V4 = '192.0.2.0/24'
HOST_V6 = '2001:db8:0:1::1'
PREFIX_V6 = '2001:db8:0:1::/64'
ADMIN_V6 = '2001:db8::/32'
IFACE = 'tap0'
HOST_MAC = '02:00:00:00:00:01'
NODE_MAC = '02:00:00:00:00:02'
# The link-local address RFC 4291 appendix A makes from that hardware address.
NODE_V6_LL = 'fe80::ff:fe00:2'
# What the DHCPv6 server (--dhcp) has to give. With --held6 this end holds all of them but the last one itself.
DHCP6_RANGE = [f'2001:db8:0:1::10{n}' for n in range(4)]

# What a sanitizer or the standard library's own checks print when they stop the node.
REPORT_MARKS = ('ERROR: AddressSanitizer', 'runtime error:', 'ERROR: LeakSanitizer', 'Assertion', 'libc++abi',
                'hardening assertion', 'WireCheck:', 'accounting:')


def sh(*command, check=True):
    return subprocess.run(command, check=check, capture_output=True, text=True)


def parse():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        '--node', help='the host_node binary (host_node or host_node_static)')
    parser.add_argument('--bridge', metavar='PATH',
                        help="the net_bridge binary: the simulation's wire between the kernel's end and the node")
    parser.add_argument('--bridge-arg', action='append', default=[], metavar='ARG',
                        help='one more argument for net_bridge (repeat; --bridge-arg=--a-to-b --bridge-arg=loss=1%%)')
    parser.add_argument('--device', metavar='KIND:NAME',
                        help='no node: the far end of the bridge is this device (tap:NAME, macvtap:NAME)')
    parser.add_argument('--address4', metavar='ADDRESS/LENGTH',
                        help=f"this end's IPv4 address (default {HOST_V4}/24)")
    parser.add_argument(
        '--peer4', help='with --device: the IPv4 address of what is behind it')
    parser.add_argument(
        '--peer6', help='with --device: its link-local IPv6 address')
    parser.add_argument('--mac', help=f"this end's hardware address (default {HOST_MAC}; with --device macvtap:NAME "
                        "that interface's own - see the text above)")
    parser.add_argument('--device-fd', type=int, help=argparse.SUPPRESS)
    parser.add_argument('--dhcp', action='store_true',
                        help='run dnsmasq: a lease for the node, router advertisements, DNS (needed by host_node; '
                        'host_node_static has 192.0.2.2 without it)')
    parser.add_argument('--name', action='append', default=[], metavar='NAME=ADDRESS',
                        help='with --dhcp: one more name the DNS of this namespace answers, with this IPv4 address '
                        '(repeat it) - a name the node looks up by itself, a time server say')
    parser.add_argument('--no-router', action='store_true',
                        help='with --dhcp: the lease and the DNS only - no router advertisements and no DHCPv6 '
                        'range. For a command that plays the router itself: a prefix of dnsmasq would hold one of '
                        "the node's address slots")
    parser.add_argument('--held6', action='store_true',
                        help="this end holds every address of the DHCPv6 server's range but the last one itself: "
                        'the node, which is given them, has to find that out and decline them (RFC 8415 section '
                        '18.2.10.1); {dhcp6_free} is the one that is left')
    parser.add_argument(
        '--pcap', help='keep a capture of every frame the node read and wrote')
    parser.add_argument('--mtu', type=int, default=1500,
                        help="the interface's MTU (default 1500)")
    parser.add_argument('--sysctl', action='append', default=[], metavar='NAME=VALUE',
                        help="a setting of this namespace's kernel, before the node starts (repeat it): "
                        'net.ipv4.tcp_sack=0')
    parser.add_argument('--node-arg', action='append', default=[], metavar='ARG',
                        help='one more argument for the node (repeat it: --node-arg=--socks5 --node-arg=1080)')
    parser.add_argument(
        '--workdir', help='where the logs go (default: a temporary directory, removed afterwards)')
    parser.add_argument('--inside', action='store_true',
                        help=argparse.SUPPRESS)
    parser.add_argument('command', nargs=argparse.REMAINDER,
                        help='-- COMMAND [ARG]...')
    options = parser.parse_args()
    if options.command[:1] == ['--']:
        options.command = options.command[1:]
    if not options.command:
        parser.error('no command given (after --)')
    if options.device:
        if options.node or not options.bridge or not options.peer4:
            parser.error('--device takes --bridge and --peer4, and no --node')
    elif not options.node:
        parser.error('--node is needed (or --device)')
    return options


# <linux/if_tun.h>: attach a descriptor to a TAP device; Ethernet frames, no packet information header (and, on a
# macvtap device, no virtio header either).
TUNSETIFF = 0x400454ca
IFF_TAP = 0x0002
IFF_NO_PI = 0x1000


def open_device(text):
    """A descriptor that carries the frames of `tap:NAME` or `macvtap:NAME`, to be inherited into the namespace."""
    kind, _, name = text.partition(':')
    try:
        if kind == 'tap' and name:
            path, attach = '/dev/net/tun', name
        elif kind == 'macvtap' and name:
            # A macvtap interface's frames are behind the character device of its index; there is no name to give.
            path, attach = '/dev/tap' + \
                Path('/sys/class/net', name, 'ifindex').read_text().strip(), ''
        else:
            sys.exit(f'net_ns: --device {text}: tap:NAME or macvtap:NAME')
        descriptor = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        # struct ifreq: sixteen octets of name, the flags, the rest of the union.
        fcntl.ioctl(descriptor, TUNSETIFF, struct.pack(
            '16sH22x', attach.encode(), IFF_TAP | IFF_NO_PI))
    except OSError as error:
        sys.exit(f'net_ns: --device {text}: {error}')
    os.set_inheritable(descriptor, True)
    return descriptor


def enter_namespace(options):
    """Run this script again inside a new user + network namespace, as root of that namespace."""
    unshare = shutil.which('unshare')
    if unshare is None:
        sys.exit('net_ns: `unshare` (util-linux) is not installed')
    # A device of this machine is opened here, where its name means something; the descriptor goes along - and,
    # of a macvtap, its hardware address.
    device = ['--device-fd',
              str(open_device(options.device))] if options.device else []
    if options.device and options.device.startswith('macvtap:') and not options.mac:
        name = options.device.partition(':')[2]
        device += ['--mac', Path('/sys/class/net', name,
                                 'address').read_text().strip()]
    os.execv(unshare, [unshare, '--user', '--map-root-user', '--net', '--mount', sys.executable, '-B',
                       os.path.abspath(__file__), '--inside', *device, *sys.argv[1:]])


def wait_for(what, ready, seconds):
    """Poll `ready` until it is true; a bounded wait, the bound is a hang guard and not a measurement."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if ready():
            return True
        time.sleep(0.05)
    print(f'net_ns: {what}: not within {seconds} s', file=sys.stderr)
    return False


def answers_ping(address):
    return sh('ping', '-c', '1', '-W', '1', address, check=False).returncode == 0


def leased_address(lease_file):
    """The address dnsmasq leased to the node's hardware address, if it has."""
    try:
        for line in Path(lease_file).read_text().splitlines():
            fields = line.split()
            if len(fields) >= 3 and fields[1].lower() == NODE_MAC:
                return fields[2]
    except OSError:
        pass
    return None


def reports_in(log):
    try:
        text = Path(log).read_text(errors='replace')
    except OSError:
        return []
    return [line for line in text.splitlines() if any(mark in line for mark in REPORT_MARKS)]


def stop(process, name):
    """SIGTERM, then SIGKILL after a bounded wait; returns the exit status."""
    if process.poll() is None:
        process.send_signal(signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            print(
                f'net_ns: {name} ignored SIGTERM for 10 s - killed', file=sys.stderr)
            process.kill()
            process.wait()
    return process.returncode


def kernel_counters():
    """Every counter of this namespace's IP, ICMP, TCP and UDP, as `Group.Name`: /proc/net/snmp and netstat are
    pairs of lines (`Tcp: RtoAlgorithm ...` over `Tcp: 1 ...`), snmp6 one name and number a line (`Ip6InReceives
    12`, group `Ip6`). Whatever this kernel has: names come and go between versions."""
    values = {}
    for name in ('snmp', 'netstat'):
        try:
            lines = Path('/proc/net', name).read_text().splitlines()
        except OSError:
            continue
        for names, numbers in zip(lines[0::2], lines[1::2]):
            group, _, fields = names.partition(':')
            for field, number in zip(fields.split(), numbers.partition(':')[2].split()):
                if number.lstrip('-').isdigit():
                    values[f'{group}.{field}'] = int(number)
    try:
        for line in Path('/proc/net/snmp6').read_text().splitlines():
            parts = line.split()
            if len(parts) == 2 and parts[1].isdigit():
                group = next((prefix for prefix in ('Ip6', 'Icmp6', 'Udp6', 'UdpLite6') if parts[0].startswith(prefix)),
                             'Ip6')
                values[f'{group}.{parts[0].removeprefix(group)}'] = int(
                    parts[1])
    except OSError:
        pass
    return values


def counted_since(before):
    """What moved since `before` (kernel_counters()), the gauges among them too (Tcp.CurrEstab)."""
    return {name: value - before.get(name, 0) for name, value in sorted(kernel_counters().items())
            if value != before.get(name, 0)}


def inside(options, workdir):
    # sysfs shows the network devices of the namespace it was mounted in: the one inherited is the machine's, and a
    # command that reads /sys/class/net/tap0/address finds no such device. A mount of this namespace's own.
    sh('mount', '-t', 'sysfs', 'sysfs', '/sys')
    sh('ip', 'link', 'set', 'lo', 'up')
    sh('ip', 'tuntap', 'add', 'dev', IFACE, 'mode', 'tap')
    # A fixed hardware address for the kernel's end too: a capture then reads the same on every run.
    sh('ip', 'link', 'set', IFACE, 'address', options.mac or HOST_MAC)
    sh('ip', 'link', 'set', IFACE, 'mtu', str(options.mtu))
    # No duplicate address detection for the kernel's own link-local address: for the second it takes, that address
    # is not usable and the kernel talks to the node's link-local address FROM its global one - an address the
    # node, without a router or a prefix, has no way to answer. A connection opened in the first second then waits
    # out the kernel's whole SYN backoff.
    Path('/proc/sys/net/ipv6/conf', IFACE, 'accept_dad').write_text('0\n')
    sh('ip', 'addr', 'add', options.address4 or f'{HOST_V4}/24', 'dev', IFACE)
    sh('ip', '-6', 'addr', 'add', f'{HOST_V6}/64', 'dev', IFACE, 'nodad')
    if options.held6:
        # /128: addresses of this end and nothing else - no second route to the prefix, and nothing dnsmasq takes
        # for its own address in the range (it leaves that one out; these it knows nothing about and gives away).
        for address in DHCP6_RANGE[:-1]:
            sh('ip', '-6', 'addr', 'add',
               f'{address}/128', 'dev', IFACE, 'nodad')
    sh('ip', 'link', 'set', IFACE, 'up')
    # The kernel's own settings for this namespace: what the peer of the node does (selective acknowledgements,
    # timestamps, window scaling, congestion control ...). Written to /proc/sys; one this namespace cannot set
    # ends the run.
    for setting in options.sysctl:
        name, _, value = setting.partition('=')
        try:
            Path('/proc/sys', *name.split('.')).write_text(value + '\n')
        except OSError as error:
            sys.exit(f'net_ns: --sysctl {setting}: {error}')

    node_log = workdir / 'node.log'
    bridge_log = workdir / 'bridge.log'
    lease_file = workdir / 'dnsmasq.leases'
    processes = []
    node = None
    status = 3
    kernel = None
    try:
        # The bridge first: it is what has the kernel's device. Its far end is the device of this machine that came
        # along, or one end of a pair whose other end is the node's.
        node_link = ['--tap', IFACE]
        node_fds = ()
        if options.bridge:
            if options.device_fd is not None:
                far = options.device_fd
            else:
                # As roomy as it can be made: a TAP device queues a thousand frames, a pair of sockets 512 and
                # some 200 KiB, and what does not fit is lost on a wire that was to lose nothing (the bridge counts
                # it: "the far end did not take"). The queue's length is this namespace's to set; the octets are
                # capped by the machine's net.core.wmem_max, which is not - a flood still loses its tail here.
                Path('/proc/sys/net/unix/max_dgram_qlen').write_text('1000\n')
                far_socket, node_socket = socket.socketpair(
                    socket.AF_UNIX, socket.SOCK_SEQPACKET)
                for end in (far_socket, node_socket):
                    end.setsockopt(socket.SOL_SOCKET,
                                   socket.SO_SNDBUF, 4 * 1024 * 1024)
                far, node_end = far_socket.detach(), node_socket.detach()
                node_link = ['--fd', str(node_end)]
                node_fds = (node_end,)
            with open(bridge_log, 'w') as log:
                processes.append(('net_bridge', subprocess.Popen(
                    [options.bridge, '--a',
                        f'tap:{IFACE}', '--b', f'fd:{far}', *options.bridge_arg],
                    stdout=log, stderr=subprocess.STDOUT, pass_fds=(far,))))
            os.close(far)
        if options.dhcp:
            dnsmasq = shutil.which('dnsmasq')
            if dnsmasq is None:
                sys.exit('net_ns: --dhcp needs dnsmasq')
            # --no-daemon: stay in the foreground and keep the user and group. Inside a user namespace with one
            # mapped user there is nobody to change to, and dnsmasq gives up when it cannot.
            with open(workdir / 'dnsmasq.log', 'w') as log:
                processes.append(('dnsmasq', subprocess.Popen(
                    [dnsmasq, '--no-daemon', '--conf-file=/dev/null', '--no-resolv', '--no-hosts',
                     f'--interface={IFACE}', '--bind-interfaces', f'--dhcp-leasefile={lease_file}',
                     '--dhcp-authoritative', '--dhcp-range=192.0.2.100,192.0.2.150,255.255.255.0,10m',
                     # Router advertisements with the prefix to form an address from (`slaac`), and a DHCPv6
                     # range beside it: the node then has one address of each kind.
                     *([] if options.no_router else
                       ['--enable-ra', f'--dhcp-range={DHCP6_RANGE[0]},{DHCP6_RANGE[-1]},slaac,64,10m']),
                     *[f'--address=/{name}/{address}' for name, _, address in
                       (entry.partition('=') for entry in options.name)],
                     # One name that resolves (to this end of the link, IPv4 only), and a domain in which no name
                     # exists - so the node's resolver can be shown an answer, a NODATA and a name error.
                     # (`--local`: answered here and never forwarded. Without it dnsmasq, which has nobody to
                     # forward to, refuses the AAAA question for kernel.test instead of saying there is none.)
                     f'--address=/kernel.test/{HOST_V4}', '--local=/kernel.test/', '--local=/invalid/', '--log-dhcp',
                     # Two names whose answers do not fit a datagram of the 1232 octets the node announces: eighty
                     # addresses (16 octets a record: it fits the packet the node reads a reply over TCP into),
                     # and a hundred and twenty (it does not).
                     *[f'--host-record=big.kernel.test,198.51.100.{n}' for n in range(1, 81)],
                     *[f'--host-record=huge.kernel.test,203.0.113.{n}' for n in range(1, 121)]],
                    stdout=log, stderr=subprocess.STDOUT)))

        if options.device:
            node_v4 = options.peer4
            node_v6 = f'{options.peer6}%{IFACE}' if options.peer6 else None
        else:
            node_command = [options.node, *node_link, '--mac', NODE_MAC,
                            '--admin-allow', PREFIX_V4, '--admin-allow', ADMIN_V6]
            if options.pcap:
                node_command += ['--pcap', options.pcap]
            node_command += options.node_arg
            with open(node_log, 'w') as log:
                node = subprocess.Popen(
                    node_command, stdout=log, stderr=subprocess.STDOUT, pass_fds=node_fds)
            for descriptor in node_fds:
                os.close(descriptor)
            processes.append(('host_node', node))

            if options.dhcp:
                if not wait_for('the node took a lease', lambda: leased_address(lease_file) is not None, 30):
                    return 3
                node_v4 = leased_address(lease_file)
            else:
                node_v4 = NODE_V4_STATIC
            # Over IPv6: its link-local address is usable once its own probe for it has gone unanswered.
            node_v6 = f'{NODE_V6_LL}%{IFACE}'
        # (A bad wire may lose the first of these: a bound, not a count.)
        if not wait_for(f'the peer answers ping at {node_v4}', lambda: answers_ping(node_v4), 20):
            return 3
        if node_v6 and not wait_for(f'the peer answers ping at {node_v6}', lambda: answers_ping(node_v6), 20):
            return 3

        names = {'ip4': node_v4, 'ip6': node_v6 or '', 'iface': IFACE, 'node_log': str(node_log),
                 'dhcp6_free': DHCP6_RANGE[-1]}
        command = [argument.format(**names) for argument in options.command]
        # Around the command only: the pings above, and the node's own start, are not what it is judged by.
        before = kernel_counters()
        status = subprocess.run(command).returncode
        kernel = counted_since(before)

        if node is not None and node.poll() is not None:
            print(
                f'net_ns: the node exited by itself with status {node.returncode}', file=sys.stderr)
            status = 3
    finally:
        for name, process in reversed(processes):
            code = stop(process, name)
            if name == 'host_node' and code not in (0, None):
                print(
                    f'net_ns: the node ended with status {code}', file=sys.stderr)
                status = 3
            if name == 'net_bridge' and code != 0:
                print(
                    f'net_ns: the bridge ended with status {code}', file=sys.stderr)
                status = 3
        reports = reports_in(node_log) + \
            (reports_in(bridge_log) if options.bridge else [])
        if reports:
            print('net_ns: reported:', *
                  reports[:20], sep='\n  ', file=sys.stderr)
            status = 3
        for name, log in (('node', node_log), ('bridge', bridge_log)):
            try:
                tail = Path(log).read_text(errors='replace').splitlines()[-4:]
                print(f'net_ns: {name}:', *tail, sep='\n  ', file=sys.stderr)
            except OSError:
                pass
        if kernel is not None:
            print('net_ns: kernel counted ' +
                  json.dumps(kernel), file=sys.stderr)
    return status


def main():
    options = parse()
    if not options.inside:
        enter_namespace(options)
    if options.workdir:
        workdir = Path(options.workdir)
        workdir.mkdir(parents=True, exist_ok=True)
        return inside(options, workdir)
    with tempfile.TemporaryDirectory(prefix='net_ns_') as temporary:
        return inside(options, Path(temporary))


if __name__ == '__main__':
    sys.exit(main())

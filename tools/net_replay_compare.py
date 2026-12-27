#!/usr/bin/env python3
"""Two readings of a capture, frame by frame: the stack's and an independent one.

    net_replay_compare.py --replay build/clang/net_live/net_replay CAPTURE... [--mac M] [--ip4 A]

`net_replay --outcomes` puts every frame of a capture through the stack and writes the one outcome counter each
frame moved. The dissector of net_capture_to_frames.py reads the same frames from the RFCs' layouts and shares no
code with the stack. For every frame it is sure about, the dissector says which outcomes are possible:

    not for our hardware address (and no group)            frames_dropped_not_for_us
    shorter than its Ethernet header                       frames_dropped_malformed
    an EtherType that is neither ARP nor IP                frames_dropped_ethertype
    an ARP body that contradicts itself                    frames_dropped_malformed
    an ARP message for our address                         arp_received
    an IP header that contradicts itself                   frames_dropped_malformed
    an IPv4 unicast destination that is not ours           frames_dropped_not_for_us
    for us, IPv4 header checksum wrong                     frames_dropped_checksum
    for us, a fragment                                     fragments_held, fragments_dropped, or what the datagram
                                                           it completes is
    for us, a transport checksum the stack verifies wrong  frames_dropped_checksum
    for us, a TCP segment / UDP datagram / ICMP / ICMPv6   tcp_segments_checked / udp_datagrams_received or
        / IGMP message, whole                              udp_dropped_no_socket / icmp_received / icmpv6_received /
                                                           igmp_received
    for us, any other protocol                             ip_unknown_protocol

(IPv4 options add ipv4_source_routed to what is possible, IPv6 extension headers ipv6_ext_headers_refused; a
transport header that contradicts itself may be found by its checksum first.) About every other frame - a group or
broadcast destination the stack may or may not listen on, a source no host may send from - the dissector says
nothing, and the frame is only counted.

A frame whose outcome is not among the possible ones is a disagreement: one of the two readings is wrong, and the
frame says which bytes to look at. Exit status 1 then; 2 when a capture cannot be read.
"""
import argparse
import collections
import pathlib
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import net_capture_to_frames as frames   # noqa: E402  (the independent dissector)

TRANSPORT = {'tcp_segments_checked', 'udp_datagrams_received', 'udp_dropped_no_socket', 'icmp_received',
             'icmpv6_received', 'igmp_received', 'ip_unknown_protocol'}
EXTENSION_HEADERS = {0, 43, 60, 135, 139, 140, 253, 254}


def possible(frame, me):
    """The outcomes the dissector allows for `frame`, or None when it is not sure."""
    if len(frame) < 14:
        return {'frames_dropped_malformed'}
    to_group = bool(frame[0] & 1)
    if not to_group and frame[:6] != me.mac:
        return {'frames_dropped_not_for_us'}
    d = frames.dissect(frame, me)
    ethertype = int.from_bytes(frame[12:14], 'big')
    if ethertype not in (0x0806, 0x0800, 0x86DD):
        return {'frames_dropped_ethertype'}
    if ethertype == 0x0806:
        if d.failure == 'arp':
            return {'frames_dropped_malformed'}
        return {'arp_received'} if d.for_us else None
    if d.failure == 'ip':
        return {'frames_dropped_malformed'}
    allowed = set()
    if ethertype == 0x0800:
        packet = frame[14:]
        destination = packet[16:20]
        if not d.for_us:
            # Another host's unicast address is not ours; a group, a broadcast or an odd source is not judged.
            unicast = destination[0] < 224 and destination != bytes(
                [255] * 4) and destination[3] != 255
            return {'frames_dropped_not_for_us'} if unicast and destination != me.ipv4 and not to_group else None
        if (packet[0] & 0x0F) > 5:
            allowed.add('ipv4_source_routed')
        if d.header_bad:
            return allowed | {'frames_dropped_checksum'}
    else:
        if not d.for_us:
            return None
        if frame[14 + 6] in EXTENSION_HEADERS:
            allowed.add('ipv6_ext_headers_refused')
        if d.failure == 'ipext':
            return allowed | {'frames_dropped_malformed'}
    if d.fragment:
        return allowed | {'fragments_held', 'fragments_dropped'} | TRANSPORT | {'frames_dropped_checksum',
                                                                                'frames_dropped_malformed'}
    if d.failure == 'transport':
        return allowed | {'frames_dropped_malformed', 'frames_dropped_checksum'}
    if d.l4_bad:
        return allowed | {'frames_dropped_checksum'}
    kind = d.kind
    if kind.startswith('tcp'):
        return allowed | {'tcp_segments_checked'}
    if kind.startswith('udp'):
        return allowed | {'udp_datagrams_received', 'udp_dropped_no_socket'}
    if kind.startswith('icmpv6'):
        return allowed | {'icmpv6_received'}
    if kind.startswith('icmp'):
        return allowed | {'icmp_received'}
    if kind == 'igmp':
        return allowed | ({'igmp_received', 'frames_dropped_checksum', 'frames_dropped_malformed'} if d.other_bad
                          else {'igmp_received'})
    if '-proto-' in kind:
        return allowed | {'ip_unknown_protocol'}
    return None


def compare(replay, capture, mac, ip4, show):
    """(frames judged, frames the dissector said nothing about, the disagreements)"""
    notes = collections.Counter()
    packets = frames.read_capture(pathlib.Path(capture), 0, notes)
    me = frames.Identity(frames.parse_mac(mac), bytes(int(part)
                         for part in ip4.split('.')))
    with tempfile.TemporaryDirectory(prefix='net_replay_compare_') as directory:
        outcomes_file = pathlib.Path(directory) / 'outcomes'
        done = subprocess.run([replay, '--mac', mac, '--ip4', ip4, '--outcomes', str(outcomes_file), str(capture)],
                              capture_output=True, text=True)
        if done.returncode not in (0, 4, 5) or not outcomes_file.exists():
            raise RuntimeError(
                f'net_replay: {done.stderr.strip() or done.stdout.strip()}')
        outcomes = {}
        for line in outcomes_file.read_text().splitlines():
            number, _, outcome = line.partition(' ')
            outcomes[int(number)] = outcome
    by_number = {packet.number: packet.data for packet in packets}
    judged = unsure = 0
    disagreements = []
    for number, outcome in sorted(outcomes.items()):
        frame = by_number.get(number)
        if frame is None:
            continue
        allowed = possible(frame, me)
        if allowed is None:
            unsure += 1
            continue
        judged += 1
        if outcome not in allowed:
            kind = frames.dissect(frame, me).kind or 'frame'
            disagreements.append(
                (number, kind, outcome, sorted(allowed), frame))
    for number, kind, outcome, allowed, frame in disagreements[:show]:
        print(
            f'  frame {number} ({kind}): the stack says {outcome}, the dissector {" or ".join(allowed)}')
        print('    ' + frame[:96].hex() + ('...' if len(frame) > 96 else ''))
    return judged, unsure, disagreements


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('captures', nargs='+', help='pcap or pcapng files')
    parser.add_argument('--replay', required=True,
                        help='the net_replay binary')
    parser.add_argument('--mac', default='02:00:00:00:00:02',
                        help='the hardware address the stack takes')
    parser.add_argument('--ip4', default='192.0.2.2', help='its IPv4 address')
    parser.add_argument('--show', type=int, default=10,
                        help='disagreements printed per capture (default 10)')
    options = parser.parse_args()
    failed = 0
    for capture in options.captures:
        try:
            judged, unsure, disagreements = compare(
                options.replay, capture, options.mac, options.ip4, options.show)
        except (RuntimeError, OSError, frames.CaptureError, ValueError) as error:
            print(f'{capture}: {error}', file=sys.stderr)
            return 2
        print(f'{capture}: {judged} frames judged by both, {len(disagreements)} disagreed; '
              f'{unsure} the dissector says nothing about')
        failed += len(disagreements)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())

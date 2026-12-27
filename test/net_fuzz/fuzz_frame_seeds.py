#!/usr/bin/env python3
"""The hand-made seeds of fuzz_frame: frames the RFCs forbid a host to answer, with right checksums.

ReactionCheck (test/net/ReactionCheck.hpp) judges what the stack does while it takes a frame - no TCP answer to a
segment to a group, no ICMP error about a broadcast, no reset for a reset, nothing to a source that names no single
host. The replay in the test suite (ctest net_fuzz_fuzz_frame, -runs=0) checks a rule only on an input that reaches
it, and a merged corpus keeps what adds coverage, not what a rule needs: these do, so that a change which drops one of
the stack's guards fails the replay in a second (test/net/mutants/fuzz_frame.py).

    test/net_fuzz/fuzz_frame_seeds.py       # writes seeds/fuzz_frame/hand_*

The frames go to the host fuzz_frame plays (CorpusLink, test/net/HostEnvironment.hpp: de:ad:be:ef:00:01,
198.51.100.65/24 and its link-local address); the input format is fuzz_frame.cpp's (a 2-byte length, the frame).
Checksums are this file's own (RFC 1071). make_seeds.sh merges into the seeds directory and keeps these files as they
are. Python 3 standard library only.
"""
import pathlib
import struct

HERE = pathlib.Path(__file__).parent

US_MAC = bytes.fromhex('deadbeef0001')
PEER_MAC = bytes.fromhex('020000000099')
BROADCAST_MAC = bytes(6 * [0xFF])
US = bytes([198, 51, 100, 65])
PEER = bytes([198, 51, 100, 7])
SUBNET_BROADCAST = bytes([198, 51, 100, 255])
# fe80:: and the modified EUI-64 of US_MAC (RFC 4291 appendix A)
US6 = bytes.fromhex('fe80000000000000dcadbefffeef0001')
PEER6 = bytes.fromhex('fe800000000000000000000000000099')
ALL_NODES = bytes.fromhex('ff020000000000000000000000000001')
ALL_NODES_MAC = bytes.fromhex('333300000001')
OPEN_PORT = 8080   # fuzz_frame listens there
CLOSED_PORT = 7
SYN, RST, ACK = 0x02, 0x04, 0x10


def checksum(data):
    """RFC 1071: the complement of the one's complement sum of 16-bit words."""
    if len(data) % 2:
        data += b'\0'
    total = sum(struct.unpack(f'!{len(data) // 2}H', data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def tcp(src, dst, flags, dport=OPEN_PORT, seq=1000, ack=0):
    """A TCP header without options (RFC 9293 section 3.1); its checksum over the pseudo header of src and dst."""
    header = struct.pack('!HHIIBBHHH', 40000, dport, seq,
                         ack, 5 << 4, flags, 8192, 0, 0)
    pseudo = (src + dst + struct.pack('!BBH', 0, 6, len(header)) if len(src) == 4
              else src + dst + struct.pack('!IxxxB', len(header), 6))
    return header[:16] + struct.pack('!H', checksum(pseudo + header)) + header[18:], 6


def udp(src, dst, dport=CLOSED_PORT, payload=b'seed'):
    """A UDP datagram (RFC 768) with its checksum."""
    header = struct.pack('!HHHH', 40000, dport, 8 + len(payload), 0)
    pseudo = (src + dst + struct.pack('!BBH', 0, 17, 8 + len(payload)) if len(src) == 4
              else src + dst + struct.pack('!IxxxB', 8 + len(payload), 17))
    value = checksum(pseudo + header + payload) or 0xFFFF
    return header[:6] + struct.pack('!H', value) + payload, 17


def ipv4(src, dst, upper, dmac=US_MAC, fragment=0):
    """An Ethernet frame with an IPv4 header (RFC 791 section 3.1), no options, its header checksum; `fragment` the
    flags and offset field."""
    payload, protocol = upper
    header = struct.pack('!BBHHHBBH4s4s', 0x45, 0, 20 +
                         len(payload), 1, fragment, 64, protocol, 0, src, dst)
    header = header[:10] + struct.pack('!H', checksum(header)) + header[12:]
    return dmac + PEER_MAC + b'\x08\x00' + header + payload


def ipv6(src, dst, upper, dmac=US_MAC, extension=b'', hops=64):
    """An Ethernet frame with an IPv6 header (RFC 8200 section 3); `extension` goes in front of the upper layer, its
    first octet the upper layer's next header."""
    payload, protocol = upper
    next_header = protocol
    if extension:
        next_header, extension = extension[0], bytes(
            [protocol]) + extension[1:]
    header = struct.pack('!IHBB16s16s', 6 << 28, len(
        extension) + len(payload), next_header, hops, src, dst)
    return dmac + PEER_MAC + b'\x86\xdd' + header + extension + payload


def icmpv6(src, dst, message):
    """An ICMPv6 message (RFC 4443 section 2.1) with its checksum over the pseudo header (RFC 8200 section 8.1)."""
    pseudo = src + dst + struct.pack('!IxxxB', len(message), 58)
    return message[:2] + struct.pack('!H', checksum(pseudo + message[:2] + b'\0\0' + message[4:])) + message[4:], 58


def routing_header_type0(segments_left):
    """A Routing header, type 0 (RFC 5095), no addresses: next header (set by ipv6()), length 0, type, segments."""
    return bytes([43, 0, 0, segments_left, 0, 0, 0, 0])


# An ARP request from the peer for our address (RFC 826, "Packet format").
ARP_REQUEST_FROM_PEER = BROADCAST_MAC + PEER_MAC + struct.pack('!HHHBBH6s4s6s4s', 0x0806, 1, 0x0800, 6, 4, 1, PEER_MAC,
                                                               PEER, bytes(6), US)
# An ACK to a closed port, whole.
CLOSED_ACK = tcp(PEER, US, ACK, CLOSED_PORT, ack=5)
# An ICMPv6 Destination Unreachable (an error, type 1) quoting nothing much.
UNREACHABLE6 = bytes([1, 4, 0, 0, 0, 0, 0, 0]) + bytes(8)
# Our solicited-node address and its group MAC (RFC 4291 section 2.7.1, RFC 2464 section 7).
US6_SOLICITED = bytes.fromhex('ff0200000000000000000001ff') + US6[13:]
US6_SOLICITED_MAC = bytes.fromhex('3333') + US6_SOLICITED[12:]
# A Neighbor Solicitation for us with the sender's link-layer address (RFC 4861 sections 4.3, 4.6.1); hop limit 255
# (section 7.1.1).
SOLICITATION = bytes([135, 0, 0, 0, 0, 0, 0, 0]) + \
    US6 + bytes([1, 1]) + PEER_MAC

SEEDS = {
    # RFC 9293 section 3.9.2.3, MUST-57: a segment to a group is discarded silently - a SYN, and one to a closed port
    # (no reset).
    'hand_tcp_syn_to_the_subnet_broadcast': ipv4(PEER, SUBNET_BROADCAST, tcp(PEER, SUBNET_BROADCAST, SYN),
                                                 BROADCAST_MAC),
    'hand_tcp_to_a_closed_port_at_the_limited_broadcast': ipv4(PEER, bytes(4 * [255]),
                                                               tcp(PEER, bytes(
                                                                   4 * [255]), ACK, CLOSED_PORT, ack=5),
                                                               BROADCAST_MAC),
    'hand_tcp_syn_to_all_hosts': ipv4(PEER, bytes([224, 0, 0, 1]), tcp(PEER, bytes([224, 0, 0, 1]), SYN),
                                      bytes.fromhex('01005e000001')),
    'hand_tcp6_syn_to_all_nodes': ipv6(PEER6, ALL_NODES, tcp(PEER6, ALL_NODES, SYN), ALL_NODES_MAC),
    # MUST-63: a SYN from a source that names no single host.
    'hand_tcp_syn_from_the_subnet_broadcast': ipv4(SUBNET_BROADCAST, US, tcp(SUBNET_BROADCAST, US, SYN)),
    'hand_tcp_syn_from_nowhere': ipv4(bytes(4), US, tcp(bytes(4), US, SYN)),
    'hand_tcp6_syn_from_the_unspecified_address': ipv6(bytes(16), US6, tcp(bytes(16), US6, SYN)),
    # RFC 9293 section 3.10.7.1: a reset to a closed port is discarded, not answered with one.
    'hand_tcp_reset_to_a_closed_port': ipv4(PEER, US, tcp(PEER, US, RST, CLOSED_PORT)),
    'hand_tcp_reset_ack_to_a_closed_port': ipv4(PEER, US, tcp(PEER, US, RST | ACK, CLOSED_PORT, ack=77)),
    # RFC 1122 section 3.2.2: no ICMP error about a datagram to a broadcast address or in a link-layer broadcast.
    'hand_udp_to_a_closed_port_at_the_subnet_broadcast': ipv4(PEER, SUBNET_BROADCAST, udp(PEER, SUBNET_BROADCAST),
                                                              BROADCAST_MAC),
    'hand_udp_to_a_closed_port_in_a_link_broadcast': ipv4(PEER, US, udp(PEER, US), BROADCAST_MAC),
    # The same address classes in a frame to our own MAC: the IP address alone forbids the answer.
    'hand_udp_to_a_closed_port_at_the_subnet_broadcast_in_a_unicast_frame': ipv4(PEER, SUBNET_BROADCAST,
                                                                                 udp(PEER, SUBNET_BROADCAST)),
    'hand_udp_to_a_closed_port_at_the_limited_broadcast_in_a_unicast_frame': ipv4(PEER, bytes(4 * [255]),
                                                                                  udp(PEER, bytes(4 * [255]))),
    # ... and none from a source that names no single host.
    'hand_udp_to_a_closed_port_from_loopback': ipv4(bytes([127, 0, 0, 1]), US, udp(bytes([127, 0, 0, 1]), US)),
    # RFC 4443 section 2.4 (e.3), (e.4): none about a packet to a multicast address (here in a frame to our own
    # hardware address, so that only the IP destination says it) or in a link multicast frame.
    'hand_udp6_to_a_closed_port_at_all_nodes': ipv6(PEER6, ALL_NODES, udp(PEER6, ALL_NODES)),
    'hand_udp6_to_a_closed_port_in_a_link_multicast': ipv6(PEER6, US6, udp(PEER6, US6), ALL_NODES_MAC),
    # A Routing header with segments left is answered with a Parameter Problem (RFC 8200 section 4.4) - but not when
    # it came in a link-layer multicast (e.4), and not when it carries an ICMPv6 error (e.1).
    'hand_rh0_in_a_link_multicast': ipv6(PEER6, US6, udp(PEER6, US6), ALL_NODES_MAC, routing_header_type0(1)),
    'hand_rh0_carrying_an_icmpv6_error': ipv6(PEER6, US6, icmpv6(PEER6, US6, UNREACHABLE6), US_MAC,
                                              routing_header_type0(1)),
    # ... also with an atomic fragment (RFC 6946) between the Routing header and the error: a Fragment header of
    # offset 0 hides no upper layer.
    'hand_rh0_and_an_atomic_fragment_carrying_an_icmpv6_error': ipv6(
        PEER6, US6, (bytes([58, 0, 0, 0, 0, 0, 0, 1]) +
                     icmpv6(PEER6, US6, UNREACHABLE6)[0], 44), US_MAC,
        routing_header_type0(1)),
    # The same three answered, as they must be: the rules judge an answer that exists.
    'hand_udp_to_a_closed_port': ipv4(PEER, US, udp(PEER, US)),
    'hand_tcp_syn_to_a_closed_port': ipv4(PEER, US, tcp(PEER, US, SYN, CLOSED_PORT)),
    'hand_rh0_unicast': ipv6(PEER6, US6, udp(PEER6, US6), US_MAC, routing_header_type0(1)),
    # A segment to port 0 is reset like any other to a closed port (RFC 9293 section 3.5.2): the reset comes from
    # port 0. The peer asks for our address first, so that the reset goes out (RFC 826, "Packet Reception": the
    # target of a request adds its sender to its table).
    'hand_tcp_syn_to_port_zero': [ARP_REQUEST_FROM_PEER, ipv4(PEER, US, tcp(PEER, US, SYN, 0))],
    # An ACK to a closed port in two pieces, the later one first: the first piece completes the datagram, and the
    # stack resets the ACK. That piece holds eight TCP octets - its flags came with the other one - and its frame goes
    # on past the IP total length with octets that would read as a reset's flags (RFC 894: the padding is no part of
    # the packet).
    'hand_tcp_ack_completed_by_a_first_piece_cut_in_its_header': [
        ARP_REQUEST_FROM_PEER,
        ipv4(PEER, US, (CLOSED_ACK[0][8:], 6), fragment=1),
        ipv4(PEER, US, (CLOSED_ACK[0][:8], 6), fragment=0x2000) + bytes(20 * [0x04])],
    # Two frames: the Port Unreachable for the first waits for the peer's address (RFC 4861 section 7.2.2), and the
    # solicitation - to a group, never answered with an error - brings it, so the error goes out while the stack takes
    # the solicitation: decided for the first frame, not the second's answer.
    'hand_udp6_error_released_by_a_solicitation': [ipv6(PEER6, US6, udp(PEER6, US6)),
                                                   ipv6(PEER6, US6_SOLICITED, icmpv6(PEER6, US6_SOLICITED,
                                                                                     SOLICITATION),
                                                        US6_SOLICITED_MAC, hops=255)],
}


def main():
    target = HERE / 'seeds' / 'fuzz_frame'
    target.mkdir(parents=True, exist_ok=True)
    for name, frames in SEEDS.items():
        frames = frames if isinstance(frames, list) else [frames]
        (target / name).write_bytes(b''.join(struct.pack('!H',
                                                         len(frame)) + frame for frame in frames))
    print(f'{len(SEEDS)} seeds in {target}')


if __name__ == '__main__':
    main()

"""Mutants the replay of fuzz_frame has to notice (tools/net_mutate.py).

The replay is what the test suite runs (ctest net_fuzz_fuzz_frame): the committed seeds once, -runs=0. Each mutant
here takes away a guard that keeps the stack from answering a frame no host may answer; ReactionCheck
(test/net/ReactionCheck.hpp) judges the answer, and a hand-made seed (fuzz_frame_seeds.py) reaches the guard with
right checksums.
"""

REPLAY = ['{repo}/test/net_fuzz/seeds/fuzz_frame', '{repo}/test/net_fuzz/regressions/fuzz_frame',
          '-runs=0', '-timeout=10', '-rss_limit_mb=2048']


def _mutant(name, file, old, new):
    return {'name': name, 'file': f'src/kvasir/Net/{file}', 'old': old, 'new': new, 'target': 'fuzz_frame',
            'command': ['{build}/net_fuzz/fuzz_frame', *REPLAY]}


MUTANTS = [
    # RFC 9293 section 3.9.2.3, MUST-57: hand_tcp_syn_to_the_subnet_broadcast and its neighbours.
    _mutant('TCP takes a segment to a group', 'Tcp.hpp',
            '        if(!host().isOurUnicast(pkt.dst)) {\n            ++host().stats.framesDroppedNotForUs;',
            '        if(!host().isOurUnicast(pkt.dst) && pkt.dst.isV6()) {\n'
            '            ++host().stats.framesDroppedNotForUs;'),
    _mutant('TCP takes a segment to an IPv6 group', 'Tcp.hpp',
            '        if(!host().isOurUnicast(pkt.dst)) {\n            ++host().stats.framesDroppedNotForUs;',
            '        if(!host().isOurUnicast(pkt.dst) && pkt.dst.isV4()) {\n'
            '            ++host().stats.framesDroppedNotForUs;'),
    # RFC 1122 section 3.2.1.3 (e), MUST-63: hand_tcp_syn_from_the_subnet_broadcast.
    _mutant('the subnet broadcast address is taken as a source', 'Ipv4.hpp',
            '        return !(host().hasIp() && hostBits > 1 && (value & hostBits) == hostBits',
            '        return !(host().hasIp() && hostBits > 1 && (value & hostBits) == hostBits + 1'),
    # RFC 1122 section 3.2.1.3 (a): hand_tcp_syn_from_nowhere.
    _mutant('0.0.0.0 is taken as a source to our address', 'Ipv4.hpp',
            '        if(!plausibleSource(src) || (src.isUnspecified() && !fromNowhereAllowed(dst, proto))) {',
            '        if(!plausibleSource(src) || (src.isUnspecified() && !fromNowhereAllowed(dst, proto) && false)) {'),
    # RFC 9293 section 3.10.7.1: hand_tcp_reset_to_a_closed_port.
    _mutant('a reset to a closed port is answered with one', 'Tcp.hpp',
            '        ++host().stats.tcpDroppedNoConnection;\n        if(!(segment.flags & tcp_flag::rst)) {',
            '        ++host().stats.tcpDroppedNoConnection;\n'
            '        if(!(segment.flags & tcp_flag::rst) || segment.dport != 0) {'),
    # RFC 1122 section 3.2.2: hand_udp_to_a_closed_port_in_a_link_broadcast.
    _mutant('a datagram in a link broadcast is answered with an error', 'L3.hpp',
            '        if(offending.linkMulticast) { return; }',
            '        if(offending.linkMulticast && offending.dst.isV6()) { return; }'),
    # RFC 1122 section 3.2.2: hand_udp_to_a_closed_port_at_the_subnet_broadcast.
    _mutant('a datagram to a broadcast address is answered with an error', 'L3.hpp',
            '            if(!(offending.dst.v4() == v4().host().ip)) { return; }',
            '            if(!(offending.dst.v4() == v4().host().ip) && false) { return; }'),
    # RFC 4443 section 2.4 (e.3): hand_udp6_to_a_closed_port_at_all_nodes.
    _mutant('a packet to a multicast address is answered with an error', 'L3.hpp',
            '        if(offending.dst.v6().isMulticast()) { return; }',
            '        if(offending.dst.v6().isMulticast() && offending.linkMulticast) { return; }'),
    # RFC 4443 section 2.4 (e.4): hand_udp6_to_a_closed_port_in_a_link_multicast.
    _mutant('a packet in a link multicast is answered with an error', 'L3.hpp',
            '        if(offending.linkMulticast) { return; }',
            '        if(offending.linkMulticast && offending.dst.isV4()) { return; }'),
    # RFC 4443 section 2.4 (e.4): hand_rh0_in_a_link_multicast.
    _mutant('a Parameter Problem answers a link multicast', 'Ipv6.hpp',
            '        if(us.isMulticast() || linkMulticast || carriesIcmpv6Error(invoking)) { return; }',
            '        if(us.isMulticast() || (linkMulticast && us.isUnspecified()) || carriesIcmpv6Error(invoking)) {\n'
            '            return;\n'
            '        }'),
    # RFC 4443 section 2.4 (e.1): hand_rh0_carrying_an_icmpv6_error.
    _mutant('a Parameter Problem answers an ICMPv6 error', 'Ipv6.hpp',
            '        if(us.isMulticast() || linkMulticast || carriesIcmpv6Error(invoking)) { return; }',
            '        if(us.isMulticast() || linkMulticast || (carriesIcmpv6Error(invoking) && us.isUnspecified())) {\n'
            '            return;\n'
            '        }'),
    # Port 0 (RFC 6335 section 6): regressions/fuzz_frame/syn_from_port_0, a SYN to a listener from port 0 whose
    # SYN-ACK WireCheck refuses.
    _mutant('a SYN from port 0 is answered', 'Tcp.hpp',
            '        if(segment.sport == 0 || segment.dport == 0) {',
            '        if(segment.dport == 0) {'),
]

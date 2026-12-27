"""Mutants the test `test_ip_refusals` has to notice (tools/net_mutate.py): nothing is for 0.0.0.0 or ::, an answer
that cannot leave asks the layer before it spends a token or counts itself sent, and nothing comes from 0.0.0.0 or
:: but address configuration (the IP layers drop the rest as martians; the one answer still reachable from ::, an
echo to a group, keeps its own guard). Each call site on its own, and each half of each guard."""


def _mutant(name, file, old, new):
    return {
        'name': name,
        'file': f'src/kvasir/Net/{file}',
        'old': old,
        'new': new,
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    }


_FROM_NOWHERE_GROUP = ("        return (toUint32(dst) & 0xffff'ff00U) == 0xe000'0000U\n"
                       "            || proto == std::to_underlying(IpProto::igmp);")
_V4_PU_GUARD = '''            if(!v4().canSendTo(offending.src.v4())) { return; }
'''
_V4_PU_BUDGET = '''            if(!v4().errorBudget.allow(now)) {
                ++v4().host().stats.icmpErrorsRateLimited;
                return;
            }
'''
_V6_PU_GUARD = '''        if(!v6().canSendFrom(offending.dst.v6(), offending.src.v6())) { return; }
'''
_V6_PU_BUDGET = '''        if(!v6().errorBudget.allow(now)) {
            ++v6().host().stats.icmpv6ErrorsRateLimited;
            return;
        }
'''
_V4_ECHO_GUARD = '''    if(!ip.canSendTo(pkt.src.v4())) {
        ++ip.host().stats.icmpEchoRepliesUnsent;
        return;
    }
'''
_V4_ECHO_BUDGET = '''    if(!ip.replyBudget.allow(now)) {
        ++ip.host().stats.icmpEchoRateLimited;
        return;
    }
'''
_V6_ECHO_GUARD = '''            if(pkt.src.v6().isUnspecified() || !ipv6.canSendFrom(rsrc, pkt.src.v6())) {
                ++ipv6.host().stats.icmpv6EchoRepliesUnsent;
                return;
            }
'''
_V6_ECHO_BUDGET = '''            if(!ipv6.replyBudget.allow(now)) {
                ++ipv6.host().stats.icmpv6EchoRateLimited;
                return;
            }
'''

MUTANTS = [
    # Nothing is for the unspecified address (RFC 1122 section 3.2.1.3 (a), RFC 4291 section 2.5.2).
    _mutant('a datagram to 0.0.0.0 is ours while the host has no address (the old code)', 'Ipv4.hpp',
            '''        if(dst == host().ip) { return host().hasIp(); }''',
            '''        if(dst == host().ip) { return true; }'''),
    _mutant('0.0.0.255 is the directed broadcast of 0.0.0.0 under the mask that is kept', 'Ipv4.hpp',
            '''        return subnetBcast && host().hasIp() && sameSubnet(host().ip, dst);''',
            '''        return subnetBcast && sameSubnet(host().ip, dst);'''),
    _mutant('a packet to :: is ours while the link-local address is under test (the old code)', 'Ipv6.hpp',
            '''        if(dst == host().v6LinkLocal) { return !dst.isUnspecified(); }''',
            '''        if(dst == host().v6LinkLocal) { return true; }'''),
    _mutant(':: is a unicast address of ours while the link-local address is under test', 'Host.hpp',
            '''        return (dst.v6() == v6LinkLocal && hasV6()) || ownsV6(dst.v6()) || ownsDhcpV6(dst.v6());''',
            '''        return dst.v6() == v6LinkLocal || ownsV6(dst.v6()) || ownsDhcpV6(dst.v6());'''),

    # The layers' questions themselves.
    _mutant('the IPv6 question lets a packet from :: through', 'Ipv6.hpp',
            '''        if(src.isUnspecified()) { return handedOn(unaddressed()); }
        return routable(dst);''',
            '''        (void)src;
        return routable(dst);'''),

    # The IPv4 Port Unreachable.
    _mutant('an IPv4 port unreachable does not ask the layer (the old code)', 'L3.hpp',
            '''            if(!v4().canSendTo(offending.src.v4())) { return; }''',
            ''''''),
    _mutant('an IPv4 port unreachable asks the layer after the budget', 'L3.hpp',
            _V4_PU_GUARD + '''            // RFC 1812 section 4.3.2.8 / RFC 4443 section 2.4(f): errors are
            // rate limited. Checked after the guard, so a refused datagram
            // costs no token.
''' + _V4_PU_BUDGET,
            _V4_PU_BUDGET + _V4_PU_GUARD),

    # The IPv6 Port Unreachable.
    _mutant('an IPv6 port unreachable does not ask the layer (the old code)', 'L3.hpp',
            '''        if(!v6().canSendFrom(offending.dst.v6(), offending.src.v6())) { return; }''',
            ''''''),
    _mutant('an IPv6 port unreachable asks the layer about the way back in', 'L3.hpp',
            '''        if(!v6().canSendFrom(offending.dst.v6(), offending.src.v6())) { return; }''',
            '''        if(!v6().canSendFrom(offending.src.v6(), offending.dst.v6())) { return; }'''),
    _mutant('an IPv6 port unreachable asks the layer after the budget', 'L3.hpp',
            _V6_PU_GUARD + _V6_PU_BUDGET,
            _V6_PU_BUDGET + _V6_PU_GUARD),

    # The Parameter Problem.
    _mutant('a Parameter Problem does not ask the layer (the old code)', 'Ipv6.hpp',
            '''        if(!canSendFrom(us, peer)) { return; }
''',
            ''''''),
    _mutant('a Parameter Problem asks the layer after the budget', 'Ipv6.hpp',
            '''        if(!canSendFrom(us, peer)) { return; }
        if(!errorBudget.allow(now)) {
            ++host().stats.icmpv6ErrorsRateLimited;
            return;
        }
''',
            '''        if(!errorBudget.allow(now)) {
            ++host().stats.icmpv6ErrorsRateLimited;
            return;
        }
        if(!canSendFrom(us, peer)) { return; }
'''),

    # The IPv4 echo reply.
    _mutant('an IPv4 echo reply does not ask the layer (the old code)', 'Icmp.hpp',
            '''    if(!ip.canSendTo(pkt.src.v4())) {''',
            '''    if(false) {'''),
    _mutant('an IPv4 echo left unanswered by the guard is not counted', 'Icmp.hpp',
            _V4_ECHO_GUARD,
            '''    if(!ip.canSendTo(pkt.src.v4())) { return; }
'''),
    _mutant('an IPv4 echo reply asks the layer after the budget', 'Icmp.hpp',
            _V4_ECHO_GUARD + '''
    // Even unicast echo is one reply per request with an attacker-chosen
    // destination, so it gets a budget (RFC 4443 section 2.4(f)).
''' + _V4_ECHO_BUDGET,
            _V4_ECHO_BUDGET + _V4_ECHO_GUARD),

    # The IPv6 echo reply.
    _mutant('an IPv6 echo from :: is answered', 'Icmpv6.hpp',
            '''            if(pkt.src.v6().isUnspecified() || !ipv6.canSendFrom(rsrc, pkt.src.v6())) {''',
            '''            if(!ipv6.canSendFrom(rsrc, pkt.src.v6())) {'''),
    _mutant('an IPv6 echo reply does not ask the layer (the old code)', 'Icmpv6.hpp',
            '''            if(pkt.src.v6().isUnspecified() || !ipv6.canSendFrom(rsrc, pkt.src.v6())) {''',
            '''            if(pkt.src.v6().isUnspecified()) {'''),
    _mutant('an IPv6 echo reply asks the layer about the address the request was sent to', 'Icmpv6.hpp',
            '''            if(pkt.src.v6().isUnspecified() || !ipv6.canSendFrom(rsrc, pkt.src.v6())) {''',
            '''            if(pkt.src.v6().isUnspecified() || !ipv6.canSendFrom(pkt.dst.v6(), pkt.src.v6())) {'''),
    _mutant('an IPv6 echo left unanswered by the guard is not counted', 'Icmpv6.hpp',
            _V6_ECHO_GUARD,
            '''            if(pkt.src.v6().isUnspecified() || !ipv6.canSendFrom(rsrc, pkt.src.v6())) { return; }
'''),
    _mutant('an IPv6 echo reply asks the layer after the budget', 'Icmpv6.hpp',
            _V6_ECHO_GUARD + _V6_ECHO_BUDGET,
            _V6_ECHO_BUDGET + _V6_ECHO_GUARD),
    # An answer that waits for the neighbour's address is sent (Dispatch::parked).
    {
        'name': 'a parked IPv4 echo reply is counted unsent',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''if(handedOn(ip.send(pkt.src.v4(), IpProto::icmp, std::move(reply), now))) {''',
        'new': '''if(Dispatch::sent == (ip.send(pkt.src.v4(), IpProto::icmp, std::move(reply), now))) {''',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },
    {
        'name': 'a parked IPv6 echo reply is counted unsent',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''if(handedOn(ipv6.sendFrom(rsrc, pkt.src.v6(), icmpv6Protocol, std::move(reply), now))) {''',
        'new': '''if(Dispatch::sent == (ipv6.sendFrom(rsrc, pkt.src.v6(), icmpv6Protocol, std::move(reply), now))) {''',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },
    {
        'name': 'a parked UDP datagram is refused',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        if(!handedOn(
             l3->sendFrom(''',
        'new': '''        if(Dispatch::sent != (
             l3->sendFrom(''',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },
    {
        'name': 'a refused frame counts as handed on',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''[[nodiscard]] constexpr bool handedOn(Dispatch d) { return d != Dispatch::refused; }''',
        'new': '''[[nodiscard]] constexpr bool handedOn(Dispatch d) { (void)d; return true; }''',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },
    {
        'name': 'a parked frame does not count as handed on',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''[[nodiscard]] constexpr bool handedOn(Dispatch d) { return d != Dispatch::refused; }''',
        'new': '''[[nodiscard]] constexpr bool handedOn(Dispatch d) { return d == Dispatch::sent; }''',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },

    # Nothing comes from 0.0.0.0 but address configuration (Linux's ip_route_input_slow, ip_mc_validate_source).
    _mutant('a datagram from 0.0.0.0 is judged like any other (the old code)', 'Ipv4.hpp',
            '''        if(!plausibleSource(src) || (src.isUnspecified() && !fromNowhereAllowed(dst, proto))) {''',
            '''        if(!plausibleSource(src)) {'''),
    _mutant('the whole of 0.0.0.0/8 is judged like 0.0.0.0 (Linux takes the rest)', 'Ipv4.hpp',
            '''        if(!plausibleSource(src) || (src.isUnspecified() && !fromNowhereAllowed(dst, proto))) {''',
            '''        if(!plausibleSource(src)
           || ((toUint32(src) & 0xff00'0000U) == 0 && !fromNowhereAllowed(dst, proto))) {'''),
    _mutant('from 0.0.0.0 not even to the limited broadcast', 'Ipv4.hpp',
            '''        if(dst == limitedBroadcast) { return true; }
        if(!isMulticast(dst)) { return false; }''',
            '''        if(!isMulticast(dst)) { return false; }'''),
    _mutant('from 0.0.0.0 to every broadcast and unicast address', 'Ipv4.hpp',
            '''        if(!isMulticast(dst)) { return false; }
        return (toUint32(dst)''',
            '''        if(!isMulticast(dst)) { return true; }
        return (toUint32(dst)'''),
    _mutant('from 0.0.0.0 to every group', 'Ipv4.hpp',
            _FROM_NOWHERE_GROUP,
            '''        (void)proto;
        return true;'''),
    _mutant('from 0.0.0.0 to no group in 224.0.0.0/24', 'Ipv4.hpp',
            _FROM_NOWHERE_GROUP,
            '''        return proto == std::to_underlying(IpProto::igmp);'''),
    _mutant('from 0.0.0.0 no IGMP beyond 224.0.0.0/24', 'Ipv4.hpp',
            _FROM_NOWHERE_GROUP,
            '''        (void)proto;
        return (toUint32(dst) & 0xffff'ff00U) == 0xe000'0000U;'''),

    # Nothing comes from :: but to a group.
    _mutant('a unicast packet from :: is taken (the old code)', 'Ipv6.hpp',
            '''        if(!plausibleSource(src) || (src.isUnspecified() && !dst.isMulticast())) {''',
            '''        if(!plausibleSource(src)) {'''),
    _mutant('nothing is taken from ::, not even to a group', 'Ipv6.hpp',
            '''        if(!plausibleSource(src) || (src.isUnspecified() && !dst.isMulticast())) {''',
            '''        if(!plausibleSource(src) || src.isUnspecified()) {'''),
    # Send-side accounting (HostEnvironment.hpp SendAccount): Port Unreachables on the wire against icmp_errors_sent.
    {
        'name': 'a Port Unreachable counted twice (L3.hpp)',
        'file': 'src/kvasir/Net/L3.hpp',
        'old': '''                ++v4().host().stats.icmpErrorsSent;''',
        'new': '''                v4().host().stats.icmpErrorsSent += 2;''',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },
    {
        'name': 'an ICMPv6 error counted twice (L3.hpp)',
        'file': 'src/kvasir/Net/L3.hpp',
        'old': '''            ++v6().host().stats.icmpv6ErrorsSent;''',
        'new': '''            v6().host().stats.icmpv6ErrorsSent += 2;''',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },
    {
        'name': 'an IPv6 loopback source is taken',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '        if(src.isMulticast() || (src.bytes[0] == std::byte{0} && fromLoopback(src))) {',
        'new': '        if(src.isMulticast()) {',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },
    {
        'name': 'the IPv6 loopback test looks at the wrong first octet',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '        if(src.isMulticast() || (src.bytes[0] == std::byte{0} && fromLoopback(src))) {',
        'new': '        if(src.isMulticast() || (src.bytes[0] == std::byte{1} && fromLoopback(src))) {',
        'target': 'test_ip_refusals',
        'command': ['{build}/net/test_ip_refusals'],
    },
]

"""Mutants the test `test_icmp_echo` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'an echo request that finds no packet for its reply is dropped unsaid',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''        ++host.stats.packetPoolExhausted;
        return {};''',
        'new': '''        return {};''',
        'target': 'test_icmp_echo',
        'command': ['{build}/net/test_icmp_echo'],
    },
    {
        'name': 'an echo reply handed to the link is not counted',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''        ++ip.host().stats.icmpEchoReplies;''',
        'new': '''        ''',
        'target': 'test_icmp_echo',
        'command': ['{build}/net/test_icmp_echo'],
    },
    {
        'name': 'an echo reply the link did not take is not counted',
        'file': 'src/kvasir/Net/Icmp.hpp',
        # The guard ahead of the budget counts the same counter (test_ip_refusals): the link's refusal is the `else`.
        'old': '''    } else {
        ++ip.host().stats.icmpEchoRepliesUnsent;''',
        'new': '''    } else {
        ''',
        'target': 'test_icmp_echo',
        'command': ['{build}/net/test_icmp_echo'],
    },
    {
        'name': 'an echo reply the link did not take counts as a reply',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''    if(handedOn(ip.send(pkt.src.v4(), IpProto::icmp, std::move(reply), now))) {''',
        'new': '''    if(handedOn(ip.send(pkt.src.v4(), IpProto::icmp, std::move(reply), now)) || true) {''',
        'target': 'test_icmp_echo',
        'command': ['{build}/net/test_icmp_echo'],
    },
]

"""Mutants the test `test_udp_client` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'UDP: a lookup that cannot start is always notResolved',
        'file': 'src/kvasir/Net/UdpClient.hpp',
        'old': '''fail(DnsName::fromText(name) ? Failure::resolverBusy : Failure::notResolved);''',
        'new': '''fail(Failure::notResolved);''',
        'target': 'test_udp_client',
        'command': ['{build}/net/test_udp_client'],
    },
    {
        'name': 'UDP: a lookup that cannot start is always resolverBusy',
        'file': 'src/kvasir/Net/UdpClient.hpp',
        'old': '''fail(DnsName::fromText(name) ? Failure::resolverBusy : Failure::notResolved);''',
        'new': '''fail(Failure::resolverBusy);''',
        'target': 'test_udp_client',
        'command': ['{build}/net/test_udp_client'],
    },
]

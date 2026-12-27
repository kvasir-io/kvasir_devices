"""Mutants the test `test_rate_limit` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'icmpEchoRateLimited is not counted (Icmp.hpp:250)',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''        ++ip.host().stats.icmpEchoRateLimited;''',
        'new': '''        ''',
        'target': 'test_rate_limit',
        'command': ['{build}/net/test_rate_limit'],
    },
]

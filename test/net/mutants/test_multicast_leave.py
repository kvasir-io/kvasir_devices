"""Mutants the test `test_multicast_leave` has to notice (tools/net_mutate.py)."""

_SLAAC = 'src/kvasir/Net/Slaac.hpp'


def _mutant(name, old, new):
    return {
        'name': name,
        'file': _SLAAC,
        'old': old,
        'new': new,
        'target': 'test_multicast_leave',
        'command': ['{build}/net/test_multicast_leave'],
    }


MUTANTS = [
    # RFC 3590 section 4: the groups reported again once the link-local address is valid.
    _mutant('a group joined before the link-local address is never reported',
            '''                ndp().sendMldReports();''',
            ''''''),
    _mutant('the solicited-node group is not reported from the link-local address',
            '''                ndp().sendMldReports();''',
            '''                for(auto const& group : host().v6Groups) { ndp().sendMldReport(group); }'''),
]

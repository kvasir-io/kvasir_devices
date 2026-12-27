"""Mutants the test `test_lease_pool` has to notice (tools/net_mutate.py)."""

_POOL = 'src/kvasir/Net/LeasePool.hpp'


def _mutant(name, old, new):
    return {
        'name': name,
        'file': _POOL,
        'old': old,
        'new': new,
        'target': 'test_lease_pool',
        'command': ['{build}/net/test_lease_pool'],
    }


MUTANTS = [
    _mutant('a declined slot is held by the key of all zeroes',
            '''        leases_[index] = {Key{}, until};
        held_[index]   = false;''',
            '''        leases_[index] = {Key{}, until};
        held_[index]   = true;'''),
    _mutant('a released slot is held by the key of all zeroes',
            '''        leases_[index] = {};
        held_[index]   = false;''',
            '''        leases_[index] = {};
        held_[index]   = true;'''),
    _mutant('a reset leaves the slots held',
            '''        held_.reset();''',
            ''''''),
    _mutant('the held bit is kept in the slot, which pads a lease past 16 bytes',
            '''        TimePoint until{};
    };''',
            '''        TimePoint until{};
        bool      held{};
    };'''),
]

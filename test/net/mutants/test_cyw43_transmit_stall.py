"""Mutants the test `test_cyw43_transmit_stall` has to notice (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_cyw43_transmit_stall',
            'command': ['{build}/net/test_cyw43_transmit_stall']}


MUTANTS = [
    _mutant('progress at the epoch reads as none',
            '    if(!progressAt.set()) {',
            '    if(!progressAt.set() || progressAt.at() == typename Clock::time_point{}) {'),
]

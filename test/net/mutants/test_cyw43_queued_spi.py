"""Mutants the test `test_cyw43_queued_spi` has to notice (tools/net_mutate.py)."""

_BUS = 'src/kvasir/Net/drivers/Cyw43/Cyw43QueuedSpi.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _BUS, 'old': old, 'new': new, 'target': 'test_cyw43_queued_spi',
            'command': ['{build}/net/test_cyw43_queued_spi']}


MUTANTS = [
    _mutant('an absence of the processor resets the master',
            'if(ranOut) {', 'if(ranOut || now > deadline) {'),
    _mutant('a transfer that never ends is waited for without end, or for longer than twice the time',
            'deadline = now + limit;', 'deadline = now + 10 * limit;'),
    _mutant('the master is not reset', '                        Master::reset();   // fails',
            '                        if(!ranOut) { Master::reset(); }   // fails'),
]

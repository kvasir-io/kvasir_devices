"""Mutants the test `test_sim_standstill` has to notice (tools/net_mutate.py)."""

_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _TCP, 'old': old, 'new': new, 'target': 'test_sim_standstill',
            'command': ['{build}/net/test_sim_standstill']}


MUTANTS = [
    _mutant('of one segment in 499 the last octet is acknowledged and not stored',
            'accepted = connection.queueReceived(fresh);',
            """bool const lost = fresh.size() > 1 && host().stats.tcpSegmentsReceived % 499U == 498U;
            accepted = connection.queueReceived(fresh.first(fresh.size() - (lost ? 1U : 0U)))
                     + (lost ? 1U : 0U);"""),
]

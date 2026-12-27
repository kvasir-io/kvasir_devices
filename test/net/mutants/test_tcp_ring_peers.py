"""Mutants the test `test_tcp_ring_peers` has to notice (tools/net_mutate.py).

The turns of a shared link receive ring against peers that send a segment whole or not at all: room for a full segment
asked of a queue that never has it (Tcp::fullSegment), and what an unread request has left offered to nobody while
others take turns (Tcp::partOfTheRing).
"""

_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, new, old):
    return {'name': name, 'file': _TCP, 'old': old, 'new': new, 'target': 'test_tcp_ring_peers',
            'command': ['{build}/net/test_tcp_ring_peers']}


MUTANTS = [
    _mutant('a turn wants room for a segment no receive queue holds',
            'if constexpr(false && Traits::tcpRxBytes < Traits::tcpMss) {',
            'if constexpr(Traits::tcpRxBytes < Traits::tcpMss) {'),
    _mutant('what an unread request has left is offered to nobody while others take turns',
            'std::size_t part = !takesTurns(connection) ?',
            'std::size_t part = unreadRest || !takesTurns(connection) ?'),
]

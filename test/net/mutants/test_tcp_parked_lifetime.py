"""Mutants the test `test_tcp_parked_lifetime` has to notice (tools/net_mutate.py).

The first takes the release out of Tcp::toClosed; the others close a connection by hand on one path each, past
toClosed - what a new path that ends a connection, or takes its slot, would do if it forgot the out-of-order table.

Left out: the same bypass on the paths that begin after the peer's FIN was taken (TIME-WAIT served out, given up
or reopened; LAST-ACK acknowledged). Taking the FIN releases what is parked (Tcp::takeFin), and data past it is
dropped, so those states hold no out-of-order segment for toClosed to release: the four mutants are equivalent.
"""

_TCP = 'src/kvasir/Net/Tcp.hpp'
_OOO = 'src/kvasir/Net/TcpOutOfOrder.hpp'


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_parked_lifetime',
            'command': ['{build}/net/test_tcp_parked_lifetime']}


MUTANTS = [
    _mutant('a closed connection keeps its out-of-order segments',
            '        connection.rtoRunning = false;\n        ooo_.release(connection);',
            '        connection.rtoRunning = false;'),
    _mutant('an aborted connection keeps its out-of-order segments',
            '        connection.abortedFlag = true;\n        toClosed(connection);',
            '        connection.abortedFlag = true;\n        connection.state = TcpState::closed;'),
    _mutant('a connection that ends gives up the out-of-order segments of every connection',
            '            if(block.owner == &connection) {\n                if(seqGt(',
            '            if(block.owner == &connection || block.owner != nullptr) {\n                if(seqGt(',
            file=_OOO),
    _mutant('a block given up keeps its pool packet',
            '            data  = Packet<Traits>{};\n            owner = nullptr;',
            '            owner = nullptr;', file=_OOO),
    {
        'name': "the board's responder sees no frame (the long cases lose their peer)",
        'file': 'test/net/test_tcp_parked_lifetime.cpp',
        'old': '''        neighbors.look(std::span<std::byte const>{copy});''',
        'new': '''''',
        'target': 'test_tcp_parked_lifetime',
        'command': ['{build}/net/test_tcp_parked_lifetime'],
    },
    {
        'name': 'the board hands no answer to the stack (the long cases lose their peer)',
        'file': 'test/net/test_tcp_parked_lifetime.cpp',
        'old': '''            neighbors.answer(stack);''',
        'new': '''''',
        'target': 'test_tcp_parked_lifetime',
        'command': ['{build}/net/test_tcp_parked_lifetime'],
    },
    {
        'name': "the board's peer answers for no address (the long cases lose their peer)",
        'file': 'test/net/test_tcp_parked_lifetime.cpp',
        'old': '''        meetAnswering(*this);''',
        'new': '''        meet(stack);''',
        'target': 'test_tcp_parked_lifetime',
        'command': ['{build}/net/test_tcp_parked_lifetime'],
    },
]

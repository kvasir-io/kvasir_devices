"""Mutants the example `echo_node` has to notice (tools/net_mutate.py): its peer compares the echoed bytes."""

MUTANTS = [
    {
        'name': 'pipe() commits one byte fewer than it copied (Handles.hpp pipe)',
        'file': 'src/kvasir/Net/Handles.hpp',
        'old': '''        incoming.commit(n);
        outgoing.commit(n);''',
        'new': '''        incoming.commit(n);
        outgoing.commit(n > 1 ? n - 1 : n);''',
        'target': 'echo_node',
        'command': ['{build}/net/echo_node'],
    },
    {
        'name': 'pipe() copies from one byte on (Handles.hpp pipe)',
        'file': 'src/kvasir/Net/Handles.hpp',
        'old': '''        std::copy_n(incoming.bytes().begin(), n, outgoing.bytes().begin());''',
        'new': ('''        std::copy_n(incoming.bytes().begin() + (n > 1 ? 1 : 0), '''
                '''n > 1 ? n - 1 : n, outgoing.bytes().begin());'''),
        'target': 'echo_node',
        'command': ['{build}/net/echo_node'],
    },
]

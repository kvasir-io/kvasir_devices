"""Mutants the test `test_window_ring` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'the window counted in segments without the timestamp option (NetTraits.hpp tcpWindowFrames)',
        'file': 'src/kvasir/Net/NetTraits.hpp',
        'old': '''    std::size_t const segment = T::ipMtu - 40 - 20 - (T::tcpTimestamps ? 12U : 0U);''',
        'new': '''    std::size_t const segment = T::ipMtu - 40 - 20;''',
        'target': 'test_window_ring',
        'command': ['{build}/net/test_window_ring'],
    },
    {
        'name': 'a shared part not rounded up to the window field unit (NetTraits.hpp tcpWindowFrames)',
        'file': 'src/kvasir/Net/NetTraits.hpp',
        'old': '''        std::size_t const offered = (part + unit - 1) / unit * unit;''',
        'new': '''        std::size_t const offered = part;''',
        'target': 'test_window_ring',
        'command': ['{build}/net/test_window_ring'],
    },
]

"""Mutants the test `test_line_server` has to notice (tools/net_mutate.py)."""


def _mutant(name, file, old, new):
    return {
        'name': name,
        'file': file,
        'old': old,
        'new': new,
        'target': 'test_line_server',
        'command': ['{build}/net/test_line_server'],
    }


MUTANTS = [
    _mutant('a counter line is bounded as if a value had nine digits', 'src/kvasir/Net/CounterFields.hpp',
            '''    return prefix.size() + name.size() + 1 + 10 + 1;''',
            '''    return prefix.size() + name.size() + 1 + 9 + 1;'''),
    _mutant('a counter line is bounded with room nothing fills', 'src/kvasir/Net/CounterFields.hpp',
            '''    return prefix.size() + name.size() + 1 + 10 + 1;''',
            '''    return prefix.size() + name.size() + 1 + 12 + 1;'''),
    _mutant('the reply buffer is sized without room for the `end` line', 'src/kvasir/Net/LineCommandServer.hpp',
            '''               + Detail::lineReplyEndBytes + Detail::lineReplyTrailerBytes)...});''',
            '''               + Detail::lineReplyTrailerBytes)...});'''),
    _mutant('the reply buffer is sized with room nothing fills', 'src/kvasir/Net/LineCommandServer.hpp',
            '''               + Detail::lineReplyEndBytes + Detail::lineReplyTrailerBytes)...});''',
            '''               + Detail::lineReplyEndBytes + Detail::lineReplyTrailerBytes + 1)...});'''),
    _mutant('the default reply buffer is a third of what it was', 'src/kvasir/Net/LineCommandServer.hpp',
            '''  = std::max({std::size_t{3072},''',
            '''  = std::max({std::size_t{1024},'''),
]

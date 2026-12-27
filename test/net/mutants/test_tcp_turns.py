"""Mutants the test `test_tcp_turns` has to notice (tools/net_mutate.py).

A pass of Tcp::service begins behind the last connection that sent new data: each mutant begins somewhere else, or
leaves a connection out.
"""

_TCP = 'src/kvasir/Net/Tcp.hpp'
_COMMAND = ['{build}/net/test_tcp_turns']

_BEGIN = '''        std::size_t next = nextToSend_;
        for(std::size_t unvisited = conns.size(); unvisited != 0; --unvisited) {'''
_SENT = '''                    if(connection.sndNxt != before) { nextToSend_ = next; }'''


def _mutant(name, new, old=_SENT):
    return {'name': name, 'file': _TCP, 'old': old, 'new': new, 'target': 'test_tcp_turns',
            'command': _COMMAND}


MUTANTS = [
    _mutant('every pass begins with the first of the table',
            _BEGIN.replace('nextToSend_', '0'), _BEGIN),
    _mutant('a pass begins with the one that sent last, not behind it', _SENT.replace(
        'nextToSend_ = next;', 'nextToSend_ = (next + conns.size() - 1) % conns.size();')),
    # The first one visited moves it, sent or not: with idle ones in the table the one behind them is first more often.
    _mutant('a pass begins one place further, whoever sent',
            _SENT.replace(
                'connection.sndNxt', 'unvisited == conns.size() || (false && connection.sndNxt')
            .replace('before)', 'before))')),
    _mutant('one that had its turn and sent nothing moves the start too',
            _SENT.replace('connection.sndNxt != before', 'connection.sndNxt != before || true')),
    _mutant('the last one of a pass is left out',
            _BEGIN.replace('unvisited = conns.size()', 'unvisited = conns.size() - 1'), _BEGIN),
]

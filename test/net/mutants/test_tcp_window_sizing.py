"""Mutants the test `test_tcp_window_sizing` has to notice (tools/net_mutate.py): silly window avoidance, RFC 9293
section 3.8.6.2.1 (MUST-38)."""


def _mutant(name, old, new):
    return {'name': name, 'file': 'src/kvasir/Net/Tcp.hpp', 'old': old, 'new': new,
            'target': 'test_tcp_window_sizing', 'command': ['{build}/net/test_tcp_window_sizing']}


_BELOW_HALF = 'if(2U * seglen < std::min<std::uint32_t>(mss, most)) {'
_MOST = 'connection.sndWnd > mss ? connection.sndWnd - mss : connection.sndWndMax;'

MUTANTS = [
    _mutant('MUST-38: a segment the window cuts is sent, however small',
            _BELOW_HALF, 'if(seglen + most == 0) {'),
    _mutant('MUST-38: only a whole one goes', _BELOW_HALF,
            'if(seglen < std::min<std::uint32_t>(mss, most)) {'),
    _mutant('MUST-38: half a segment waits', _BELOW_HALF,
            'if(2U * seglen <= std::min<std::uint32_t>(mss, most)) {'),
    _mutant('MUST-38: half a segment is asked whatever there can be',
            _BELOW_HALF, 'if(2U * seglen < mss && most != 0) {'),
    _mutant('MUST-38: half the largest window ever is asked for, as the section has it', _BELOW_HALF,
            'if(2U * seglen < connection.sndWndMax && most != 0) {'),
    _mutant('MUST-38: the rest behind one full segment waits in a window of less than two', _MOST,
            'connection.sndWndMax;'),
    _mutant('MUST-38: whatever fits behind one full segment goes', _MOST,
            'connection.sndWnd > mss && connection.sndWnd < 2U * mss ? 0U : connection.sndWndMax;'),
    _mutant('MUST-38: half a segment is asked of a peer that never offered one', _MOST,
            'connection.sndWnd > mss ? connection.sndWnd - mss : std::uint32_t{mss};'),
    _mutant('MUST-38: half the window of now is asked for', _MOST,
            'connection.sndWnd > mss ? connection.sndWnd - mss : connection.sndWnd;'),
    _mutant('MUST-38: no override timeout', 'if(!connection.cutSegmentDueAt.reached(now)) {',
            'if(connection.cutSegmentDueAt.set()) {'),
    _mutant('MUST-38: the override timeout begins again in every pass',
            'if(!connection.cutSegmentDueAt.set()) {\n', 'if(seglen != 0) {\n'),
    _mutant('MUST-38: a timeout of a second',
            'cutSegmentOverride{200}', 'cutSegmentOverride{1000}'),
    _mutant('MUST-38: the timeout of one hold serves the next',
            '            if(usable == 0) {\n                connection.cutSegmentDueAt.clear();\n',
            '            if(usable == 0) {\n'),
    _mutant('MUST-38: a hold goes on while the window is shut',
            '        if(holdForShutWindow(connection, now)) {\n            connection.cutSegmentDueAt.clear();\n',
            '        if(holdForShutWindow(connection, now)) {\n'),
    _mutant('MUST-38: a hold goes on after a full segment',
            '        connection.cutSegmentDueAt.clear();\n        if(full || inFlight == 0',
            '        if(full || inFlight == 0'),
    _mutant('SHLD-7: Nagle holds nothing', '++host().stats.tcpNagleHeld;\n        return true;',
            '++host().stats.tcpNagleHeld;\n        return false;'),
]

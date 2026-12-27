"""Mutants the test `test_tcp_recovery` has to notice (tools/net_mutate.py)."""


def _mutant(name, old, new, file='src/kvasir/Net/Tcp.hpp'):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_recovery',
            'command': ['{build}/net/test_tcp_recovery']}


MUTANTS = [
    _mutant('FIN-WAIT-2: a peer still sending is cut off sixty seconds after our FIN',
            '        if(connection.state == TcpState::finWait2 && connection.used) {\n'
            '            connection.timeWaitDeadline = now + Traits::tcpFinWait2;\n'
            '        }\n', ''),
    _mutant('FIN-WAIT-2: a silent peer holds the slot an hour',
            '                if(connection.timeWaitDeadline.reached(now)) {\n'
            '                    ++host().stats.tcpFinWait2Timeouts;',
            '                if(connection.timeWaitDeadline.reached(now - std::chrono::hours{1})) {\n'
            '                    ++host().stats.tcpFinWait2Timeouts;'),
]

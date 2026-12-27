"""Mutants the test `test_tcp_receiver_holds` has to notice (tools/net_mutate.py)."""


def _mutant(name, file, old, new, test='test_tcp_receiver_holds'):
    return {'name': name, 'file': f'src/kvasir/Net/{file}', 'old': old, 'new': new,
            'target': test, 'command': [f'{{build}}/net/{test}']}


MUTANTS = [
    _mutant('a reported block may be given up', 'TcpOutOfOrder.hpp',
            '                if(block.told) { continue; }\n', ''),
    _mutant('nothing is marked as reported', 'TcpOutOfOrder.hpp',
            '                        block.told = true;\n', ''),
    _mutant('a block counts as reported when only partly inside one', 'TcpOutOfOrder.hpp',
            'if(seqLeq(into[index].left, block.seq) && seqLeq(end, into[index].right)) {',
            'if(seqLeq(into[index].left, block.seq) || seqLeq(end, into[index].right)) {',
            test='test_tcp_out_of_order'),
    _mutant('a freed slot keeps its mark', 'TcpOutOfOrder.hpp',
            '            owner = nullptr;\n            told  = false;\n', '            owner = nullptr;\n',
            test='test_tcp_out_of_order'),
    _mutant('no drain when room comes back', 'Tcp.hpp',
            '                    auto const drained = ooo_.drain(host(), connection);\n',
            '                    auto const drained = decltype(ooo_.drain(host(), connection)){};\n'),
    _mutant('the drain is not acknowledged', 'Tcp.hpp',
            '                        connection.rxHeldBackTold.clear();\n                        sendAck(connection, now);\n',
            '                        connection.rxHeldBackTold.clear();\n'),
    _mutant('a probe behind RCV.NXT is not answered', 'Tcp.hpp',
            '            ++host().stats.tcpRxEmptyOutOfWindow;\n'
            '        }\n        answerUnacceptable(connection, segment, now);\n',
            '            ++host().stats.tcpRxEmptyOutOfWindow;\n            return;\n'
            '        }\n        answerUnacceptable(connection, segment, now);\n'),
    _mutant('a pure ACK at RCV.NXT is answered too', 'Tcp.hpp',
            '        if(seqLt(end, leftEdge)) { return Acceptance::refused; }\n',
            '        if(seqLt(end, leftEdge) || (end == next && segment.seq == next)) {'
            ' return Acceptance::refused; }\n'),
    # RFC 9293 section 3.10.7.4: the shut window asked before the probe's
    # acknowledgement gave the arena's blocks back (the first form of the first
    # step).
    _mutant('a probe\'s octet is refused though its acknowledgement made room', 'Tcp.hpp',
            'if(acceptance == Acceptance::acknowledgementOnly && receiveWindow(connection) == 0) {',
            'if(acceptance == Acceptance::acknowledgementOnly) {'),
]

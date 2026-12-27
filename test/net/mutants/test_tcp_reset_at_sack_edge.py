"""Mutants the test `test_tcp_reset_at_sack_edge` has to notice (tools/net_mutate.py)."""

_OOO = 'src/kvasir/Net/TcpOutOfOrder.hpp'
_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_reset_at_sack_edge',
            'command': ['{build}/net/test_tcp_reset_at_sack_edge']}


MUTANTS = [
    _mutant('a reset at the right edge of the right-most SACK block is not taken',
            '            return connection.sack.ok && seq == ooo_.rightmostSackEdge(connection)',
            '            return connection.sack.ok && seq == connection.rcvNxt'),
    _mutant('the edge resets without SACK agreed',
            '            return connection.sack.ok && seq == ooo_.rightmostSackEdge(connection)',
            '            return seq == ooo_.rightmostSackEdge(connection)'),
    # The window a reset is judged in (Tcp::resetInWindow, Linux's tcp_sequence).
    _mutant('9293-3.10.7.4-rst-1: a reset beyond the window is challenged, or the edge resets beyond it',
            '''            && seqLeq(seq,
                      connection.rcvNxt''',
            '''            && seqLeq(seq - 0x40000000U,
                      connection.rcvNxt'''),
    _mutant('a reset at the right edge of the window is ignored (RFC 5961 section 3.2)',
            '''            && seqLeq(seq,
                      connection.rcvNxt''',
            '''            && seqLt(seq,
                     connection.rcvNxt'''),
    _mutant('a reset one past the right edge is challenged',
            '''            && seqLeq(seq,
                      connection.rcvNxt''',
            '''            && seqLeq(seq - 1U,
                      connection.rcvNxt'''),
    _mutant('the right edge is the edge last offered, not the room the first step takes',
            '''                      connection.rcvNxt + static_cast<std::uint32_t>(receiveWindow(connection)));''',
            '''                      connection.rcvAdv);'''),
    _mutant('the right edge is counted from RCV.WUP, not RCV.NXT (Linux: rcv_nxt + tcp_receive_window)',
            '''                      connection.rcvNxt + static_cast<std::uint32_t>(receiveWindow(connection)));''',
            '''                      connection.rcvWup + static_cast<std::uint32_t>(receiveWindow(connection)));'''),
    _mutant('a shut window still takes a reset one past RCV.NXT (the old floor of one)',
            '''                      connection.rcvNxt + static_cast<std::uint32_t>(receiveWindow(connection)));''',
            '''                      connection.rcvNxt
                        + std::max<std::uint32_t>(static_cast<std::uint32_t>(receiveWindow(connection)), 1U));'''),
    _mutant('a reset behind RCV.NXT is ignored (the left edge RCV.NXT, RFC 5961 section 3.2)',
            '        return seqGeq(seq, connection.rcvWup)',
            '        return seqGeq(seq, connection.rcvNxt)'),
    _mutant('a reset one behind RCV.WUP is challenged',
            '        return seqGeq(seq, connection.rcvWup)',
            '        return seqGeq(seq, connection.rcvWup - 1U)'),
    _mutant('a reset at RCV.WUP is ignored',
            '        return seqGeq(seq, connection.rcvWup)',
            '        return seqGt(seq, connection.rcvWup)'),
    _mutant('the challenge of a reset is not limited',
            '''                // plausible but unproven: make the sender prove it is on path
                sendChallengeAck(connection, now);''',
            '''                // plausible but unproven: make the sender prove it is on path
                ++host().stats.tcpChallengeAcks;
                sendAck(connection, now);'''),
    _mutant('9293-3.10.7.4-rst-3: a reset in the window is dropped without a challenge',
            '''                // plausible but unproven: make the sender prove it is on path
                sendChallengeAck(connection, now);''',
            '''                // plausible but unproven: make the sender prove it is on path
                ++host().stats.tcpRstIgnored;'''),
    _mutant('the edge is asked before the window: a block past it resets',
            '''            if(!resetInWindow(connection, segment.seq)) {''',
            '''            if(!resetInWindow(connection, segment.seq)
               && !(Traits::tcpSack && atRightmostSackEdge(connection, segment.seq))) {'''),
    _mutant('the nearest block is the right-most',
            '            if(seqGt(end, edge)) { edge = end; }',
            '            if(edge == connection.rcvNxt || seqLt(end, edge)) { edge = end; }',
            file=_OOO),
    _mutant('the block last in the table is the right-most',
            '            if(seqGt(end, edge)) { edge = end; }',
            '            if(end != edge) { edge = end; }',
            file=_OOO),
    _mutant('the FIN kept with the right-most block is not counted',
            '            Seq const end = block.seq + block.len + (block.fin ? 1U : 0U);',
            '            Seq const end = block.seq + block.len;',
            file=_OOO),
    _mutant("another connection's block counts",
            '            if(block.owner != &connection || seqLeq(block.seq, connection.rcvNxt)) { continue; }',
            '            if(block.owner == nullptr || seqLeq(block.seq, connection.rcvNxt)) { continue; }',
            file=_OOO),
    # RFC 9293 section 3.10.7.4, second, RFC 5961 check 2) (testTheRightEdgeOfTheWindow; fuzz_tcp has the same).
    _mutant('9293-3.10.7.4-rst-2: a reset exactly at RCV.NXT is challenged instead of obeyed',
            '''            } else if(segment.seq == connection.rcvNxt
                      || (Traits::tcpSack''',
            '''            } else if((segment.seq == connection.rcvNxt && false)
                      || (Traits::tcpSack'''),
]

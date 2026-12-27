"""Mutants Linux's reactions have to notice (tools/net_mutate.py): test/net_live/reaction_grid.py plays the same
stimulus to the kernel and to the node, in a private namespace, and a difference nobody triaged fails it. A live run
each (no privilege; scapy)."""


def _mutant(name, old, new, only):
    return {'name': name, 'file': 'src/kvasir/Net/Tcp.hpp', 'old': old, 'new': new,
            'target': 'host_node_static',
            'command': ['python3', '-B', '{repo}/test/net_live/reaction_grid.py', '--node',
                        '{build}/net_live/host_node_static', '--only', only]}


MUTANTS = [
    _mutant('a window update from a segment older than SND.WL1 is taken',
            '           && (advances || seqLt(connection.sndWl1, segment.seq)',
            '           && (advances || true',
            'older SEQ'),
    _mutant('an unacceptable segment is not answered',
            '        answerUnacceptable(connection, segment, now);\n    }',
            '        (void)now;\n    }',
            'ACK at RCV.NXT'),
    # A difference of the times alone: the echo reply is in time.
    _mutant('an unacceptable segment is answered with a delay',
            '        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }\n'
            '        sendAck(connection, now);\n',
            '        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }\n'
            '        connection.ackDueAt = now + Traits::tcpDelayedAck;\n',
            'ESTABLISHED: ACK at RCV.NXT-1000'),
    _mutant('a challenge ACK is counted and not sent',
            '        ++host().stats.tcpChallengeAcks;\n        sendAck(connection, now);\n    }',
            '        ++host().stats.tcpChallengeAcks;\n    }',
            'RST at RCV.NXT+1'),
    # a row triaged as a difference: the triage names the node's reaction, not the row alone
    _mutant('an unacceptable segment without the ACK bit is answered with a RST',
            '        answerUnacceptable(connection, segment, now);\n    }',
            '        if((segment.flags & tcp_flag::ack) == 0) {\n            sendRstFor(connection, now);\n'
            '            return;\n        }\n        answerUnacceptable(connection, segment, now);\n    }',
            'no ACK bit at RCV.NXT-1000'),
    # SYN-RECEIVED (a handshake in the backlog)
    _mutant('a reset anywhere in a handshake\'s window ends it, unchallenged',
            '            if(segment.seq == rcvNxt) {\n                half.active = false;\n'
            '            } else if(seqGeq(segment.seq, rcvNxt)',
            '            if(seqGeq(segment.seq, rcvNxt) && seqLt(segment.seq, rightEdge)) {\n'
            '                half.active = false;\n            } else if(seqGeq(segment.seq, rcvNxt)',
            'SYN-RECEIVED: RST at RCV.NXT+1'),
    _mutant('an ACK behind SND.UNA sets the window (B103)',
            '        if(seqLeq(connection.sndUna, segment.ack)\n           && (advances',
            '        if(true\n           && (advances',
            'ACK behind SND.UNA'),
    # the closing states
    _mutant('data after the peer\'s FIN is acknowledged, not ignored',
            '            if(seqGt(segEnd, connection.rcvNxt)) {\n                ++host().stats.tcpRxAfterFin;\n',
            '            if(seqGt(segEnd, connection.rcvNxt)) {\n                ++host().stats.tcpRxAfterFin;\n'
            '                connection.ackImmediately = true;\n                return true;\n',
            'CLOSE-WAIT: data at RCV.NXT'),
    _mutant('TIME-WAIT reopens only above RCV.NXT (RFC 6191: above the FIN)',
            '        bool const sequenceAbove = seqGeq(segment.seq, connection.rcvNxt);',
            '        bool const sequenceAbove = seqGt(segment.seq, connection.rcvNxt);',
            'TIME-WAIT: SYN at RCV.NXT'),
    _mutant('RFC 6298 (5.7): a backlog SYN-ACK that timed out leaves the start value (a FIN again after 1 s)',
            '        if(half.retries != 0) { connection->rtt.handshakeTimedOut(); }\n',
            '',
            'LAST-ACK: ACK at RCV.NXT-1000'),
]

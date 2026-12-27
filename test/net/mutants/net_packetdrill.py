"""Mutants the packetdrill scripts have to notice (tools/net_mutate.py): each takes out a rule of an RFC one of the
scripts in test/net_live/packetdrill/ drives the stack into, and that script must fail. Needs a packetdrill binary on
PATH (run.py ends with exit 2 without one - every mutant then NOT JUDGED); the ctest net_packetdrill, configured with
-DKVASIR_NET_PACKETDRILL=<binary>, names it itself."""

_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, old, new, script, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'kvasir_packetdrill',
            'command': ['python3', '-B', '{repo}/test/net_live/packetdrill/run.py', '--so',
                        '{build}/net_live/libkvasir_packetdrill.so', '--only', script]}


def _small(name, old, new, script, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'kvasir_packetdrill_small',
            'command': ['python3', '-B', '{repo}/test/net_live/packetdrill/run.py', '--small-so',
                        '{build}/net_live/libkvasir_packetdrill_small.so', '--only', script]}


MUTANTS = [
    _mutant('a segment without the ACK bit is taken in ESTABLISHED',
            '        if((segment.flags & tcp_flag::ack) == 0) {\n            ++host().stats.tcpBadFlagsDropped;\n'
            '            return;\n        }\n        // An acknowledgement of data never sent',
            '        if(false) {\n            ++host().stats.tcpBadFlagsDropped;\n'
            '            return;\n        }\n        // An acknowledgement of data never sent',
            'established-drops-segment-without-ack'),
    _mutant('TS.Recent is taken from a segment before its acknowledgement is judged',
            '        if(acknowledgesTheUnacceptable(connection, segment)) {\n'
            '            ++host().stats.tcpBadAckDropped;',
            '        recordTimestamp(connection, segment);\n'
            '        if(acknowledgesTheUnacceptable(connection, segment)) {\n'
            '            ++host().stats.tcpBadAckDropped;',
            'timestamp-recent-ignores-bad-ack'),
    _mutant('an acknowledgement of data never sent is dropped without an answer (as Linux does)',
            '            ++host().stats.tcpBadAckDropped;\n            sendChallengeAck(connection, now);\n',
            '            ++host().stats.tcpBadAckDropped;\n',
            'timestamp-recent-ignores-bad-ack'),
    _mutant('a handle released in SYN-SENT leaves the handshake running',
            '            // running to its retry budget.\n            connection->abortRequested = true;\n',
            '            // running to its retry budget.\n',
            'close-during-syn-sent'),
    _mutant('a segment for no connection is not answered with a reset',
            '            if(!resetBudgeted(pkt.dst, pkt.src, now)) { return; }\n'
            '            sendRst(pkt.dst, pkt.src, segment, now);',
            '            if(!resetBudgeted(pkt.dst, pkt.src, now)) { return; }',
            'passive-close-through-last-ack'),
    _mutant('the FIN goes before the data queued ahead of it',
            '        if(static_cast<std::size_t>(connection.sndNxt - connection.sndUna) != connection.tx.size())\n'
            '        {\n            return;\n        }',
            '        if(false) { return; }',
            'shut-both-fin-after-queue'),
    _mutant('data is not taken in FIN-WAIT-2 (no half close)',
            '        return state == TcpState::established || state == TcpState::finWait1\n'
            '            || state == TcpState::finWait2;',
            '        return state == TcpState::established || state == TcpState::finWait1;',
            'shut-write-half-close'),
    _mutant('no window update when a read opens the window by the step',
            '                   && ((room > advertised && (room - advertised) >= step) || turnToTell(connection)',
            '                   && ((false && room > advertised && (room - advertised) >= step)'
            ' || turnToTell(connection)',
            'read-blocks-then-window-update'),
    _mutant('a FIN repeated in TIME-WAIT is not acknowledged',
            '            if(segment.flags & tcp_flag::fin) {\n                sendAck(connection, now);\n'
            '                connection.timeWaitDeadline = now + Traits::tcpTimeWait;',
            '            if(segment.flags & tcp_flag::fin) {\n'
            '                connection.timeWaitDeadline = now + Traits::tcpTimeWait;',
            'active-close-through-time-wait'),
    _mutant('the FIN-WAIT-2 wait runs from our FIN, whatever the peer still sends',
            '        if(connection.state == TcpState::finWait2 && connection.used) {\n'
            '            connection.timeWaitDeadline = now + Traits::tcpFinWait2;\n        }\n',
            '',
            'fin-wait-2-follows-a-peer-still-sending'),
    _mutant('a segment in FIN-WAIT-2 ends the wait instead of starting it again',
            '        if(connection.state == TcpState::finWait2 && connection.used) {\n'
            '            connection.timeWaitDeadline = now + Traits::tcpFinWait2;\n        }\n',
            '        if(connection.state == TcpState::finWait2) { connection.timeWaitDeadline.clear(); }\n',
            'fin-wait-2-follows-a-peer-still-sending'),
    _mutant('lost segments not sent again still count as in the network',
            'std::uint32_t octets = lost ? 0U : length;   // (a)',
            'std::uint32_t octets = lost ? length : length;   // (a)',
            'sack-lost-holes-leave-the-pipe', 'src/kvasir/Net/TcpSack.hpp'),
    _mutant('a repair of the front segment leaves the retransmission timer running',
            '            if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto; }\n',
            '',
            'sack-repair-of-the-front-restarts-the-timer'),
    _mutant('a black hole trial never tries the full size again',
            '            if(connection.mssProbeAt.reached(now)) { tryFullSegment(connection); }\n',
            '',
            'black-hole-trial-tries-the-full-size-again'),
    _small('data parked for want of room waits for the next segment once there is room',
           '                    auto const drained = ooo_.drain(host(), connection);\n',
           '                    auto const drained = decltype(ooo_.drain(host(), connection)){};\n',
           'sack-parked-data-goes-in-once-there-is-room'),
    _small('a repeat of parked data is reported from its own start, not from what came twice',
           '= TcpSackBlock{twiceFrom, seq + static_cast<std::uint32_t>(twice)};',
           '= TcpSackBlock{seq, seq + static_cast<std::uint32_t>(twice)};',
           'sack-says-all-of-a-longer-repeat', 'src/kvasir/Net/TcpOutOfOrder.hpp'),
    _small('the rest of the original flight is taken as proof that a repair was lost',
           'rack.lastSentAfter = highestSent(connection);',
           'rack.lastSentAfter = connection.sndUna;',
           'sack-late-reports-say-nothing-of-a-repair'),
    {'name': 'an initial window of three segments', 'file': 'src/kvasir/Net/NetTraits.hpp',
     'old': '    static constexpr std::uint32_t tcpInitialCwndSegments = 4;',
     'new': '    static constexpr std::uint32_t tcpInitialCwndSegments = 3;', 'target': 'kvasir_packetdrill',
     'command': ['python3', '-B', '{repo}/test/net_live/packetdrill/run.py', '--so',
                 '{build}/net_live/libkvasir_packetdrill.so', '--only', 'shut-both-fin-after-queue']},
]

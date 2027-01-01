"""Mutants the test `test_tcp_discards` has to notice (tools/net_mutate.py).

The first is the old code of the acknowledgement check; the others each take one counter away from one place.
The line number in a name is the place when the mutant was written - a name, not an address.
"""

# A SYN to a handshake (Tcp::processHalfOpen): the handshake's limit, and which SYN is a repeat.
_HELD = '            bool const heldBack = outOfWindowAnswerHeldBack(half.answeredAt, segment, now);'
_OTHER = '            if(refused || segment.seq != half.irs) {'

MUTANTS = [
    {
        'name': '9293-3.10.7.4-ack-ahead: the data and the FIN behind an unacceptable ACK are taken (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            sendChallengeAck(connection, now);
            return;
        }
        heard(connection, now);
''',
        'new': '''            sendChallengeAck(connection, now);
        }
        heard(connection, now);
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpBadFlagsDropped is not counted (Tcp.hpp:376)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpBadFlagsDropped;''',
        'new': '''                ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpBadFlagsDropped is not counted (Tcp.hpp:397)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(noControlBits && hasListener(segment.dport)) {
            ++host().stats.tcpBadFlagsDropped;''',
        'new': '''        if(noControlBits && hasListener(segment.dport)) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpDroppedNoConnection is not counted (Tcp.hpp:402)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        ++host().stats.tcpDroppedNoConnection;''',
        'new': '''        ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpResetsRateLimited is not counted (Tcp::resetBudgeted)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpResetsRateLimited;
            return false;''',
        'new': '''            return false;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpPathMtuIgnored is not counted (Tcp.hpp:605)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {
            ++host().stats.tcpPathMtuIgnored;''',
        'new': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpPathMtuIgnored is not counted (Tcp.hpp:627)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(mtu <= headerOverhead) {
            ++host().stats.tcpPathMtuIgnored;''',
        'new': '''        if(mtu <= headerOverhead) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpPathMtuIgnored is not counted (Tcp.hpp:636)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(candidate >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;''',
        'new': '''        if(candidate >= connection->mss) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpPathMtuIgnored is not counted (Tcp.hpp:644)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(newMss >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;''',
        'new': '''        if(newMss >= connection->mss) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpChallengeAcksSkipped is not counted (a connection)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(answeredLately(connection.outOfWindowAckAt, now)) {
            ++host().stats.tcpChallengeAcksSkipped;''',
        'new': '''        if(answeredLately(connection.outOfWindowAckAt, now)) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpSegmentsSent is not counted (Tcp.hpp:1160)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpSackRetransmits;
            ++host().stats.tcpSegmentsSent;''',
        'new': '''            ++host().stats.tcpSackRetransmits;
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpChallengeAcksSkipped is not counted (a handshake)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(answeredLately(half.answeredAt, now)) {
                    ++host().stats.tcpChallengeAcksSkipped;''',
        'new': '''                if(answeredLately(half.answeredAt, now)) {
                    ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRstIgnored is not counted (Tcp.hpp:1455)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                }
            } else {
                ++host().stats.tcpRstIgnored;''',
        'new': '''                }
            } else {
                ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpBadFlagsDropped is not counted (Tcp.hpp:1467)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!(segment.flags & tcp_flag::ack)) {
            ++host().stats.tcpBadFlagsDropped;''',
        'new': '''        if(!(segment.flags & tcp_flag::ack)) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpHalfOpenTimeouts is not counted (Tcp.hpp:1566)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpHalfOpenTimeouts;''',
        'new': '''            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRstIgnored is not counted (Tcp.hpp:1636)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    ++host().stats.tcpRstIgnored;''',
        'new': '''                    ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRstIgnored is not counted (Tcp.hpp:1649)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpRstIgnored;   // out of window: not our problem''',
        'new': '''                   // out of window: not our problem''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpBadAckDropped is not counted (Tcp.hpp:1760)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpBadAckDropped;''',
        'new': '''                ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpBadFlagsDropped is not counted (Tcp.hpp:1765)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!(segment.flags & tcp_flag::syn)) {
            ++host().stats.tcpBadFlagsDropped;''',
        'new': '''        if(!(segment.flags & tcp_flag::syn)) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpBadAckDropped is not counted (Tcp.hpp:2203)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(acknowledgesTheUnacceptable(connection, segment)) {
            ++host().stats.tcpBadAckDropped;''',
        'new': '''        if(acknowledgesTheUnacceptable(connection, segment)) {
            ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRxAfterFin is not counted (Tcp.hpp:2135)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpRxAfterFin;''',
        'new': '''                ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRxDuplicateSegments is not counted (Tcp.hpp:2137)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            } else {
                ++host().stats.tcpRxDuplicateSegments;''',
        'new': '''            } else {
                ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRxOverlapTrimmed is not counted (Tcp.hpp:2150)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(skip != 0) { ++host().stats.tcpRxOverlapTrimmed; }''',
        'new': '''            if(skip != 0) {  }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRxDuplicateSegments is not counted (Tcp.hpp:2306)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(seqLeq(segment.seq + length, connection.rcvNxt)) {
                ++host().stats.tcpRxDuplicateSegments;''',
        'new': '''            if(seqLeq(segment.seq + length, connection.rcvNxt)) {
                ''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRxOutOfWindow is not counted (Tcp.hpp:2308)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpRxOutOfWindow;
            }
        } else {
''',
        'new': '''            }
        } else {
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRxFinOutOfOrder is not counted (Tcp.hpp:2238)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpRxFinOutOfOrder;\n''',
        'new': '''''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpSegmentsSent is not counted (Tcp.hpp:2594)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    ++host().stats.tcpSegmentsSent;   // "retransmits included"''',
        'new': '''                       // "retransmits included"''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpSegmentsRefused is not counted (Tcp::noPacket)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        ++host().stats.packetPoolExhausted;
        ++host().stats.tcpSegmentsRefused;
        stillOwed(connection, flags, payload, now);''',
        'new': '''        ++host().stats.packetPoolExhausted;
        stillOwed(connection, flags, payload, now);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpSegmentsRefused is not counted (Tcp.hpp:2809)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        // neighbour's address is not among them since it counts as sent: Dispatch::parked.)
        if(!ok) { ++host().stats.tcpSegmentsRefused; }''',
        'new': '''        // neighbour's address is not among them since it counts as sent: Dispatch::parked.)
        if(!ok) {  }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpSegmentsRefused is not counted (Tcp.hpp:2928)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''          = l3().sendFrom(local, dst, std::to_underlying(IpProto::tcp), segment, now);
        if(!handedOn(fate)) { ++host().stats.tcpSegmentsRefused; }''',
        'new': '''          = l3().sendFrom(local, dst, std::to_underlying(IpProto::tcp), segment, now);
        if(!handedOn(fate)) {  }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a challenge ACK for a handshake that agreed on timestamps carries none',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                storeBigEndian<std::uint32_t>(options, 8, half.tsRecent.value());
                length = 12;''',
        'new': '''                storeBigEndian<std::uint32_t>(options, 8, half.tsRecent.value());
                length = 0;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'that challenge ACK echoes our own timestamp instead of the peer\'s',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                storeBigEndian<std::uint32_t>(options, 8, half.tsRecent.value());
                length = 12;''',
        'new': '''                storeBigEndian<std::uint32_t>(options, 8, tsVal.value());
                length = 12;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a segment to a broadcast or group address is taken (MUST-57)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(!host().isOurUnicast(pkt.dst)) {''',
        'new': '''if(false && !host().isOurUnicast(pkt.dst)) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # MUST-63 by the IP layer: a SYN from the unspecified address to ours never reaches TCP, which no longer asks.
    {
        'name': 'a SYN from 0.0.0.0 to our address reaches TCP (MUST-63)',
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''        if(!plausibleSource(src) || (src.isUnspecified() && !fromNowhereAllowed(dst, proto))) {''',
        'new': '''        if(!plausibleSource(src)) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a SYN from :: to our address reaches TCP (MUST-63)',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''        if(!plausibleSource(src) || (src.isUnspecified() && !dst.isMulticast())) {''',
        'new': '''        if(!plausibleSource(src)) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': ('9293-3.10.7.4-ack-range: '
                 'an older acknowledgement is bounded by the window offered now, not MAX.SND.WND (the old code)'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''connection.sndUna - std::max<std::uint32_t>(connection.sndWndMax, 1U)''',
        'new': '''connection.sndUna - std::max<std::uint32_t>(connection.sndWnd, 1U)''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-ack-range: MAX.SND.WND follows the window offered now instead of the largest',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection.sndWndMax = std::max(connection.sndWndMax, window);''',
        'new': '''        connection.sndWndMax = window;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'data parked out of order past the peer\'s FIN is kept and delivered (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));''',
        'new': '''''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'data parked past the peer\'s FIN is dropped without being counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));''',
        'new': '''        (void)ooo_.release(connection);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-fin-remain: a second FIN past the first is taken and moves RCV.NXT (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(segment.data.empty()) { ++host().stats.tcpRxAfterFin; }
            return false;
''',
        'new': '''            if(segment.data.empty()) { ++host().stats.tcpRxAfterFin; }
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        # The peer's FIN repeated ends at RCV.NXT: taken for its
        # acknowledgement (Tcp::acceptability, as Linux's tcp_sequence), a
        # duplicate, and answered at once (processFin).
        'name': ('the peer\'s FIN repeated is counted as a FIN past the end'
                 ' of the stream, and not answered at once'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(seqLt(finSeq, connection.rcvNxt)) {
                if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }''',
        'new': '''            if(false) {
                if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'data and a FIN past the end of the stream are counted twice',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(segment.data.empty()) { ++host().stats.tcpRxAfterFin; }''',
        'new': '''            ++host().stats.tcpRxAfterFin;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'what is parked is drained before the FIN of the segment that fills the hole',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''= (segment.flags & tcp_flag::fin) != 0 && connection.rcvNxt == segEnd;''',
        'new': '''= (segment.flags & tcp_flag::syn) != 0 && connection.rcvNxt == segEnd;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a parked block wholly behind the FIN is counted as past it',
        'file': 'src/kvasir/Net/TcpOutOfOrder.hpp',
        'old': '''                if(seqGt(block.seq + block.len, connection.rcvNxt)) { ++released; }''',
        'new': '''                ++released;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'what is parked is counted from past the FIN, not from its number',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));
        connection.rcvNxt += 1;''',
        'new': '''        connection.rcvNxt += 1;
        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'old data before a FIN in sequence is not counted as a duplicate',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpRxDuplicateSegments;
            connection.ackImmediately = true;
        }
        return true;''',
        'new': '''            connection.ackImmediately = true;
        }
        return true;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # RFC 9293 section 3.10.7.4, first step: the acceptability test (table 6)
    # and what refuse() does.
    {
        'name': ('9293-3.10.7.4-acc: '
                 'the first step is not asked: a segment outside the window is processed (the old code)'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }''',
        'new': '''''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': ('9293-3.10.7.4-refuse-drop: '
                 'a segment outside the window has its acknowledgement taken before it is refused'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }''',
        'new': '''        if(acceptance == Acceptance::refused) {
            if((segment.flags & tcp_flag::ack) && !acknowledgesTheUnacceptable(connection, segment)) {
                processAcknowledgement(connection, segment, now);
            }
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-refuse-ack: a segment outside the window is dropped unanswered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }
        sendAck(connection, now);
    }''',
        'new': '''        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }
    }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpRxEmptyOutOfWindow is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        } else {
            ++host().stats.tcpRxEmptyOutOfWindow;
        }
        answerUnacceptable(connection, segment, now);''',
        'new': '''        } else {
        }
        answerUnacceptable(connection, segment, now);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        # RCV.WUP is never past RCV.NXT: the test of leftEdge adds nothing
        # and keeps the parameter used (-Wunused-parameter).
        'name': '9293-3.10.7.4-straddle: table 6 asks only the first octet: an overlap from behind RCV.NXT is refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(seqLt(end, leftEdge)) { return Acceptance::refused; }
''',
        'new': '''        if(seqLt(end, leftEdge) || seqLt(segment.seq, next)) {
            return Acceptance::refused;
        }
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-acc-3: data that begins at the right edge of the window is acceptable',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const inWindow = end == segment.seq ? seqLeq(segment.seq, next + window)
                                                 : seqLt(segment.seq, next + window);
''',
        'new': '''        bool const inWindow = end == segment.seq ? seqLeq(segment.seq, next + window)
                                                 : seqLeq(segment.seq, next + window);
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'data at the window\'s last octet is refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const inWindow = end == segment.seq ? seqLeq(segment.seq, next + window)
                                                 : seqLt(segment.seq, next + window);
''',
        'new': '''        bool const inWindow = end == segment.seq ? seqLeq(segment.seq, next + window)
                                                 : seqLt(segment.seq + 1U, next + window);
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        # Table 6 to the letter: RCV.NXT =< SEG.SEQ < RCV.NXT + RCV.WND. BSD
        # and Linux take the right edge itself.
        'name': 'an acknowledgement at the right edge of the window is refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const inWindow = end == segment.seq ? seqLeq(segment.seq, next + window)
                                                 : seqLt(segment.seq, next + window);
''',
        'new': '''        bool const inWindow = end == segment.seq ? seqLt(segment.seq, next + window)
                                                 : seqLt(segment.seq, next + window);
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-acc-1: an acknowledgement one past the right edge of the window is acceptable',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const inWindow = end == segment.seq ? seqLeq(segment.seq, next + window)
                                                 : seqLt(segment.seq, next + window);
''',
        'new': '''        bool const inWindow = end == segment.seq ? seqLeq(segment.seq, next + window + 1U)
                                                 : seqLt(segment.seq, next + window);
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # RFC 9293 section 3.10.7.4, fifth: "if the ACK bit is off, drop the
    # segment and return".
    {
        'name': '9293-3.10.7.4-ack-off: a segment without the ACK bit is processed (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if((segment.flags & tcp_flag::ack) == 0) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }
''',
        'new': '''''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpBadFlagsDropped is not counted for a segment without the ACK bit',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if((segment.flags & tcp_flag::ack) == 0) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }
''',
        'new': '''        if((segment.flags & tcp_flag::ack) == 0) {
            return;
        }
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'with the window shut, an octet without the ACK bit is dropped unanswered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            return seqLeq(segment.seq, next) && (segment.flags & tcp_flag::ack) != 0
                   ? Acceptance::acknowledgementOnly''',
        'new': '''            return seqLeq(segment.seq, next)
                   ? Acceptance::acknowledgementOnly''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': ('9293-3.10.7.4-zero-allowance: '
                 'with the window shut, a probe\'s acknowledgement is refused with its octet'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                   ? Acceptance::acknowledgementOnly
                   : Acceptance::refused;''',
        'new': '''                   ? Acceptance::refused
                   : Acceptance::refused;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-acc-2: with the window shut, a probe\'s octet is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                   ? Acceptance::acknowledgementOnly
                   : Acceptance::refused;''',
        'new': '''                   ? Acceptance::taken
                   : Acceptance::refused;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'with the window shut, a probe is not answered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            noteWindowReopened(connection, shutBefore, now);
            refuse(connection, segment, now);
            return;''',
        'new': '''            noteWindowReopened(connection, shutBefore, now);
            return;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'with the window shut, a FIN alone at RCV.NXT is refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!seqGt(segment.seq + octets, next)) { return Acceptance::taken; }
''',
        'new': '''            if(!seqGt(segment.seq + octets, next)) {
                return (segment.flags & tcp_flag::fin) != 0 ? Acceptance::refused : Acceptance::taken;
            }
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-acc-0: with the window shut, an acknowledgement at RCV.NXT is refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!seqGt(segment.seq + octets, next)) { return Acceptance::taken; }
''',
        'new': '''            if(!seqGt(segment.seq + octets, next)) {
                return (segment.flags & tcp_flag::fin) != 0 ? Acceptance::taken : Acceptance::refused;
            }
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # The answer to an empty segment outside the window: one a connection every
    # 500 ms (tcp_oow_rate_limited).
    {
        'name': 'the answer to an empty segment outside the window is not limited',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }''',
        'new': '''        if(false && outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the limit holds for exactly 500 ms as well',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(answeredAt.set() && now - answeredAt.at() < Traits::tcpOutOfWindowAckInterval) {''',
        'new': '''if(answeredAt.set() && now - answeredAt.at() <= Traits::tcpOutOfWindowAckInterval) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'an answer held back starts the interval again',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            return true;
        }
        answeredAt = now;
        return false;''',
        'new': '''            answeredAt = now;
            return true;
        }
        answeredAt = now;
        return false;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the answer to a FIN outside the window is limited too',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const carries = (!segment.data.empty() || (segment.flags & tcp_flag::fin) != 0)
                          && (segment.flags & tcp_flag::syn) == 0;''',
        'new': '''        bool const carries = !segment.data.empty() && (segment.flags & tcp_flag::syn) == 0;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the answer to data outside the window is limited too',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const carries = (!segment.data.empty() || (segment.flags & tcp_flag::fin) != 0)
                          && (segment.flags & tcp_flag::syn) == 0;''',
        'new': '''        bool const carries = (segment.flags & tcp_flag::fin) != 0 && (segment.flags & tcp_flag::syn) == 0;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpOutOfWindowLimited is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        ++host().stats.tcpOutOfWindowLimited;
        return true;''',
        'new': '''        return true;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the half-opens share one time for their challenges (a stack-wide limit)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(answeredLately(half.answeredAt, now)) {''',
        'new': '''                static Instant<Clock> stackWide{};
                if(answeredLately(stackWide, now)) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-acc-0: with the window shut, a keepalive behind RCV.NXT is taken and goes unanswered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(seqLt(end, leftEdge)) { return Acceptance::refused; }
''',
        'new': '''        if(seqLt(end, leftEdge) && (window != 0 || octets != 0)) { return Acceptance::refused; }
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # The first step before the acknowledgement's range: a segment outside the
    # window that acknowledges what was never sent is refused, not challenged
    # (RFC 5961 section 7's budget is for the senders inside the window).
    {
        'name': 'the range of the acknowledgement is asked before the first step',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        Acceptance const acceptance = acceptability(connection, segment);
        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }''',
        'new': '''        if((segment.flags & tcp_flag::ack) && acknowledgesTheUnacceptable(connection, segment)) {
            ++host().stats.tcpBadAckDropped;
            sendChallengeAck(connection, now);
            return;
        }
        Acceptance const acceptance = acceptability(connection, segment);
        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        # The left edge for what a segment says besides its octets is where it
        # ends (testARepeatThatEndsAtRcvNxtIsTakenForItsAcknowledgement); this
        # is table 6's, which the first form kept.
        # RCV.WUP is never past RCV.NXT: the test of leftEdge adds nothing
        # and keeps the parameter used (-Wunused-parameter).
        'name': ('table 6\'s left edge: a repeat that ends at RCV.NXT is'
                 ' refused whole, its acknowledgement with it'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(seqLt(end, leftEdge)) { return Acceptance::refused; }
''',
        'new': '''        if(seqLt(end, leftEdge)
           || (end == segment.seq ? seqLt(end, next) : !seqGt(end, next))) {
            return Acceptance::refused;
        }
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': ('a repeat that ends at RCV.NXT is acknowledged only when'
                 ' the delayed ACK runs out'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpRxDuplicateSegments;
            connection.ackImmediately = true;
        }
        return true;''',
        'new': '''            ++host().stats.tcpRxDuplicateSegments;
        }
        return true;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        # testAThirdStepOutsideTheWindowEstablishesNothing, the passive open.
        'name': 'the backlog establishes a third step from outside the window',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(acceptability(segment, rcvNxt, half.window, rcvNxt) == Acceptance::refused) {''',
        'new': '''        if(false) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        # testAThirdStepOutsideTheWindowEstablishesNothing, the simultaneous
        # open.
        'name': ('SYN-RECEIVED establishes on a third step from outside the'
                 ' window'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(acceptability(connection, segment) == Acceptance::refused) {
                refuse(connection, segment, now);
                return;
            }
''',
        'new': '',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a FIN on the last octet received goes unanswered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }
            return true;
        }
        takeFin(connection, now);''',
        'new': '''            if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }
            return false;
        }
        takeFin(connection, now);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a FIN on the last octet received is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }
            return true;
        }
        takeFin(connection, now);''',
        'new': '''            return true;
        }
        takeFin(connection, now);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'data repeated up to RCV.NXT after the FIN goes unanswered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                connection.ackImmediately = true;
                return true;
            }
            return false;''',
        'new': '''                return false;
            }
            return false;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a shut window takes the acknowledgement at RCV.NXT only, not of a repeat reaching into it',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            return seqLeq(segment.seq, next) && (segment.flags & tcp_flag::ack) != 0''',
        'new': '''            return segment.seq == next && (segment.flags & tcp_flag::ack) != 0''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the backlog judges the third step against one octet more window',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(acceptability(segment, rcvNxt, half.window, rcvNxt) == Acceptance::refused) {''',
        'new': '''        if(acceptability(segment, rcvNxt, half.window + 1U, rcvNxt) == Acceptance::refused) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the backlog takes a third step from behind RCV.NXT',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(acceptability(segment, rcvNxt, half.window, rcvNxt) == Acceptance::refused) {''',
        'new': '''        if(acceptability(segment, rcvNxt, half.window, rcvNxt - 1000U) == Acceptance::refused) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'RCV.WUP is not moved when an acknowledgement goes out',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if((flags & tcp_flag::ack) != 0) { connection.rcvWup = connection.rcvNxt; }\n''',
        'new': '''''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'RCV.WUP moves though the link refused the acknowledgement',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(fate == Dispatch::parked) { noteParked(connection, flags, payload); }
        // Only record the advertised window''',
        'new': '''        if(fate == Dispatch::parked) { noteParked(connection, flags, payload); }
        if((flags & tcp_flag::ack) != 0) { connection.rcvWup = connection.rcvNxt; }
        // Only record the advertised window''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the first FIN once more, alone, is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(seqLt(finSeq, connection.rcvNxt)) {
                if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }''',
        'new': '''            if(seqLt(finSeq, connection.rcvNxt)) {
                if(segment.data.empty()) { }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a probe into a shut window that reopens ours is no progress',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            noteWindowReopened(connection, shutBefore, now);
            refuse(connection, segment, now);''',
        'new': '''            refuse(connection, segment, now);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a handshake's challenge ACK is not limited",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(answeredLately(half.answeredAt, now)) {''',
        'new': '''                if(false && answeredLately(half.answeredAt, now)) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a reset in a handshake's window is counted challenged but not answered",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    ++host().stats.tcpChallengeAcks;
                    (void)sendHalfOpen(half, tcp_flag::ack, now);''',
        'new': '''                    ++host().stats.tcpChallengeAcks;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # A handshake's answer to a segment outside its window: one each 500 ms,
    # its time the one its challenge keeps (Linux's tcp_check_req:
    # tcp_oow_rate_limited with the request's last_oow_ack_time).
    {
        'name': "a handshake's answer to a segment outside its window is not limited",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }''',
        'new': '''            if(false && outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a handshake's answer outside its window keeps a time of its own, apart from its challenge",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }''',
        'new': '''            static std::array<Instant<Clock>, Traits::tcpBacklog> outside{};
            if(outOfWindowAnswerHeldBack(
                 outside[static_cast<std::size_t>(&half - backlog.entries.data())], segment, now))
            {
                return;
            }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the handshakes share one time for their answers outside the window (a stack-wide limit)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }''',
        'new': '''            if(outOfWindowAnswerHeldBack(conns.front().outOfWindowAckAt, segment, now)) { return; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a handshake's answer outside its window is held back with none given before it",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }''',
        'new': '''            if(true || outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                ++host().stats.tcpOutOfWindowLimited;
                return;
            }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'octets on a SYN outside the window buy its answer past the limit',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                          && (segment.flags & tcp_flag::syn) == 0;''',
        'new': '''                          && (segment.flags & tcp_flag::rst) == 0;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a FIN on a SYN outside the window buys its answer past the limit',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const carries = (!segment.data.empty() || (segment.flags & tcp_flag::fin) != 0)
                          && (segment.flags & tcp_flag::syn) == 0;''',
        'new': '''        bool const carries = (!segment.data.empty() && (segment.flags & tcp_flag::syn) == 0)
                          || (segment.flags & tcp_flag::fin) != 0;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a handshake's answer outside its window held back goes out all the same",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }''',
        'new': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                (void)sendHalfOpen(half, tcp_flag::ack, now);
                return;
            }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a handshake's answer to octets or a FIN outside its window is limited too",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }''',
        'new': '''            if(answeredLately(half.answeredAt, now)) {
                ++host().stats.tcpOutOfWindowLimited;
                return;
            }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # Linux counts it apart from the challenge (TCPACKSKIPPEDSYNRECV, not
    # TCPACKSKIPPEDCHALLENGE); this table by kind of answer.
    {
        'name': "a handshake's answer outside its window held back is counted as a challenge skipped",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }''',
        'new': '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                --host().stats.tcpOutOfWindowLimited;
                ++host().stats.tcpChallengeAcksSkipped;
                return;
            }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # An answer that cannot leave asks the layer before it spends a token or counts itself sent
    # (testAResetThatCannotLeaveCostsNothing), and no segment is for the unspecified address
    # (testASynToTheUnspecifiedAddressIsDiscarded). Each reset site on its own.
    {
        'name': 'the reset for no connection spends a token before the layer is asked (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!resetBudgeted(pkt.dst, pkt.src, now)) { return; }''',
        'new': '''            if(Traits::tcpResetRate.count != 0 && !resetBudget_.allow(now)) {
                ++host().stats.tcpResetsRateLimited;
                return;
            }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the reset for no connection asks the layer the way back in',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!resetBudgeted(pkt.dst, pkt.src, now)) { return; }''',
        'new': '''            if(!resetBudgeted(pkt.src, pkt.dst, now)) { return; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the SYN-SENT reset spends a token before the layer is asked (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }''',
        'new': '''                if(Traits::tcpResetRate.count != 0 && !resetBudget_.allow(now)) {
                    ++host().stats.tcpResetsRateLimited;
                    return;
                }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the SYN-SENT reset asks the layer the way back in',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }''',
        'new': '''                if(!resetBudgeted(connection.remoteIp, connection.localIp(), now)) { return; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a budgeted reset does not ask the layer',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!l3().canSendFrom(local, remote)) { return false; }
''',
        'new': '''        (void)local;
        (void)remote;
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a budgeted reset the layer refuses goes on to the budget, its refusal counted twice',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!l3().canSendFrom(local, remote)) { return false; }''',
        'new': '''        (void)l3().canSendFrom(local, remote);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a budgeted reset asks the layer after the budget',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!l3().canSendFrom(local, remote)) { return false; }
        if(Traits::tcpResetRate.count != 0 && !resetBudget_.allow(now)) {
            ++host().stats.tcpResetsRateLimited;
            return false;
        }
''',
        'new': '''        if(Traits::tcpResetRate.count != 0 && !resetBudget_.allow(now)) {
            ++host().stats.tcpResetsRateLimited;
            return false;
        }
        if(!l3().canSendFrom(local, remote)) { return false; }
''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a budgeted reset skips the budget',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(Traits::tcpResetRate.count != 0 && !resetBudget_.allow(now)) {
            ++host().stats.tcpResetsRateLimited;
            return false;
        }
        return true;''',
        'new': '''        (void)now;
        return true;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a reset is counted sent whether the layer takes it or not (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!l3().canSendFrom(local, dst)) { return; }
        // Best effort: a RST''',
        'new': '''        if(!l3().canSendFrom(local, dst)) { return countResetSent(); }
        // Best effort: a RST''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the layer is not asked whether a reset can leave',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!l3().canSendFrom(local, dst)) { return; }
        // Best effort: a RST''',
        'new': '''        // Best effort: a RST''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'L3 asks the IPv6 layer about a reset from ::',
        'file': 'src/kvasir/Net/L3.hpp',
        'old': '''        return v6().canSendFrom(src.isV6() ? src.v6() : Ipv6Address{}, dst.v6());''',
        'new': '''        return v6().canSendFrom(src.isV6() ? Ipv6Address{} : src.v6(), dst.v6());''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'TCP takes :: as ours while the link-local address is under test',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        return (dst.v6() == v6LinkLocal && hasV6()) || ownsV6(dst.v6()) || ownsDhcpV6(dst.v6());''',
        'new': '''        return dst.v6() == v6LinkLocal || ownsV6(dst.v6()) || ownsDhcpV6(dst.v6());''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # A segment parked behind neighbour resolution is sent (Dispatch::parked), at each sender on its own.
    {
        'name': 'a parked segment is counted refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const     ok   = handedOn(fate);''',
        'new': '''        bool const     ok   = fate == Dispatch::sent;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the sender takes a parked segment for backpressure',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!handedOn(fate)) {
                ++host().stats.tcpSendBackpressure;''',
        'new': '''            if(fate != Dispatch::sent) {
                ++host().stats.tcpSendBackpressure;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the sender goes on past a parked segment',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(fate == Dispatch::parked) { break; }''',
        'new': '''''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'new data does not wait while a parked segment does (one more a pass)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.waitsForNeighbour && stillWaitsForNeighbour(connection)) { return; }
''',
        'new': '''''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a parked segment does not hold the new data behind it',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(syn || payload != 0 || (flags & tcp_flag::fin) != 0) {
            connection.waitsForNeighbour = true;
        }''',
        'new': '''        (void)payload;
        if(syn || (flags & tcp_flag::fin) != 0) { connection.waitsForNeighbour = true; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'new data waits on after the neighbour answered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection.waitsForNeighbour = l3().waitsForNeighbour(connection.remoteIp);''',
        'new': '''        connection.waitsForNeighbour = true;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'IPv4: nothing ever waits for the neighbour (new data piles into the parking area)',
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''return arp().pendingFor(nextHop(dst));''',
        'new': '''return arp().pendingFor(nextHop(dst)) && false;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'IPv6: nothing ever waits for the neighbour (new data piles into the parking area)',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''return ndp().pendingFor(nextHop(dst));''',
        'new': '''return ndp().pendingFor(nextHop(dst)) && false;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'L3 asks the IPv4 cache about an IPv6 peer',
        'file': 'src/kvasir/Net/L3.hpp',
        'old': '''        if(remote.isV6()) { return v6().waitsForNeighbour(remote.v6()); }''',
        'new': '''        if(remote.isV6()) { return false; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'a parked bare segment is counted refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!handedOn(fate)) { ++host().stats.tcpSegmentsRefused; }
        return fate;''',
        'new': '''        if(fate != Dispatch::sent) { ++host().stats.tcpSegmentsRefused; }
        return fate;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a parked retransmission after a timeout is not counted sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(handedOn(emit(connection,
                                 tcp_flag::ack | tcp_flag::psh,
                                 connection.sndUna,''',
        'new': '''                if(Dispatch::sent == (emit(connection,
                                 tcp_flag::ack | tcp_flag::psh,
                                 connection.sndUna,''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a SYN repeated to a handshake is not answered (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '            if(heldBack) { return; }',
        'new': '            if(heldBack || segment.seq == half.irs) { return; }',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "the SYN-ACK for a repeated SYN echoes the repeat's TSval (Linux keeps the first)",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;''',
        'new': '''            half.tsRecent = segment.tsVal;
            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a SYN at another ISN to a handshake draws its SYN-ACK',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': _OTHER,
        'new': '            if(refused) {',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the SYN-ACK for a repeated SYN is not limited',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': _HELD,
        'new': '            bool const heldBack = false;',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "the SYN-ACK for a repeated SYN is limited by the stack's time, not the handshake's",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': _HELD,
        'new': _HELD.replace('half.answeredAt', 'backlog.entries[0].answeredAt'),
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "the SYN-ACK for a repeated SYN does not spend the handshake's time",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': _HELD,
        'new': '            Instant<Clock> spare = half.answeredAt;\n' + _HELD.replace('half.answeredAt', 'spare'),
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'the SYN-ACK for a repeated SYN goes as an ACK',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;''',
        'new': '''            if(handedOn(sendHalfOpen(half, tcp_flag::ack, now))) {
                ++host().stats.tcpSynAcksRepeated;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'tcpSynAcksRepeated is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpSynAcksRepeated;''',
        'new': '',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a SYN-ACK the link refused for a repeated SYN is counted as sent again',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;''',
        'new': '''            if(sendSynAck(half, now) || true) {
                ++host().stats.tcpSynAcksRepeated;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a repeated SYN restarts the handshake's timer whether or not its SYN-ACK left",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;''',
        'new': '''            half.rtoDeadline = now + half.rto;
            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a repeated SYN counts as a retransmission of the handshake',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;''',
        'new': '''            ++half.retries;
            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a repeated SYN is not counted when it is answered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpDuplicateSyns;
            bool const refused''',
        'new': '''            bool const refused''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): the peer answers the stack's
    # questions for its address, so a handshake left to time out still has its reset reach it.
    {
        'name': "the board's peer answers for no address (the timed-out handshake's reset is parked)",
        'file': 'test/net/test_tcp_discards.cpp',
        'old': '''        meetAnswering(link);''',
        'new': '''        meet(link.stack);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
]

# The handshake's timer after a SYN-ACK a repeated SYN drew (testARepeatedSynRestartsTheHandshakesTimer): restarted
# from the answer with the interval it waits now (Linux mod_timer_pending ... reqsk_timeout), only when it left.
_RESTART = '                half.rtoDeadline    = now + half.rto;'
# PAWS for a segment to a handshake (Tcp::olderThanTheSyn; testARepeatedSynWithAnOlderTimestampIsAcknowledged,
# testEverySegmentToAHandshakeIsJudgedByPaws).
_PAWS = '            return half.tsOk && segment.tsPresent && olderThan(segment.tsVal, half.tsRecent);'
# A reset's branch, where no PAWS stands (testAResetToAHandshakeIsNotJudgedByPaws).
_RST_WINDOW = '            Seq const  rightEdge = rcvNxt + std::uint32_t{half.window};\n'
# The check of every segment but a SYN or a reset, behind the acknowledgement number.
_PAWS_AT_REST = '''        if(olderThanTheSyn(half, segment)) {
            ++host().stats.tcpPawsDropped;
            if(!outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                (void)sendHalfOpen(half, tcp_flag::ack, now);
            }
            return;
        }'''
_NO_ACK = '''        if(!(segment.flags & tcp_flag::ack)) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }   // "if the ACK bit is off drop the segment"'''
_HALF_WINDOW = '        if(acceptability(segment, rcvNxt, half.window, rcvNxt) == Acceptance::refused) {'
_HALF_LIMIT = '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }
            (void)sendHalfOpen(half, tcp_flag::ack, now);'''
_ACK_NUMBER = '        if((segment.flags & tcp_flag::ack) != 0 && segment.ack != half.iss + 1U) {'
# The first step of a synchronized connection's segment, its answer's limit, and TIME-WAIT's.
_FIRST_STEP = '        Acceptance const acceptance = acceptability(connection, segment);\n'
_LIMIT = '        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }'
_SYN_RECEIVED = '            if(acceptability(connection, segment) == Acceptance::refused) {'
_TIME_WAIT = '            } else if(segment.seq != connection.rcvNxt || !segment.data.empty()) {'
# A handshake's reset window with its right edge (testAResetAtTheRightEdgeOfAHandshakesWindowIsChallenged).
_EDGE = '''                      && (seqLt(segment.seq, rightEdge)
                          || (segment.seq == rightEdge && occupiesNone)))'''
_NONE = '''              = segment.data.empty() && (segment.flags & (tcp_flag::fin | tcp_flag::syn)) == 0;'''
_RIGHT = '            Seq const  rightEdge = rcvNxt + std::uint32_t{half.window};'


def _discards(name, old, new):
    return {'name': name, 'file': 'src/kvasir/Net/Tcp.hpp', 'old': old, 'new': new,
            'target': 'test_tcp_discards', 'command': ['{build}/net/test_tcp_discards']}


MUTANTS += [
    _discards("a SYN-ACK a repeated SYN drew leaves the handshake's timer where it was (the old code)",
              _RESTART + '\n', ''),
    _discards('the timer restarts with its interval doubled', _RESTART,
              '                half.rtoDeadline    = now + half.rto * 2U;'),
    _discards('the timer restarts with the first interval', _RESTART,
              '                half.rtoDeadline    = now + Millis32{Traits::tcpRtoStart};'),
    _discards('a SYN-ACK a repeated SYN drew counts as a firing of the timer', _RESTART,
              _RESTART + '\n                ++half.retries;'),
    _discards('a repeated SYN held back restarts the timer', '            if(heldBack) { return; }',
              '''            if(heldBack) {
                if(segment.seq == half.irs) { half.rtoDeadline = now + half.rto; }
                return;
            }'''),
    _discards('the ACK to another SYN restarts the timer',
              _OTHER + '''
                (void)sendHalfOpen(half, tcp_flag::ack, now);''',
              _OTHER + '''
                half.rtoDeadline = now + half.rto;
                (void)sendHalfOpen(half, tcp_flag::ack, now);'''),

    # Another SYN: an ACK under the handshake's limit, never the SYN-ACK, never dropped.
    _discards('a SYN at another ISN to a handshake is dropped (the old code)', _OTHER,
              '''            if(segment.seq != half.irs) { return; }
            if(refused) {'''),
    _discards('a SYN PAWS refuses is dropped', _OTHER,
              '''            if(refused) { return; }
            if(segment.seq != half.irs) {'''),
    _discards('a SYN PAWS refuses draws the SYN-ACK', _OTHER,
              '            if(segment.seq != half.irs) {'),
    _discards('the ACK to another SYN is not limited',
              '''            if(heldBack) { return; }
            if(refused || segment.seq != half.irs) {
                (void)sendHalfOpen(half, tcp_flag::ack, now);
                return;
            }
''',
              '''            if(refused || segment.seq != half.irs) {
                (void)sendHalfOpen(half, tcp_flag::ack, now);
                return;
            }
            if(heldBack) { return; }
'''),
    _discards('the ACK to another SYN goes as the SYN-ACK', _OTHER + '''
                (void)sendHalfOpen(half, tcp_flag::ack, now);''',
              _OTHER + '''
                (void)sendSynAck(half, now);'''),

    # PAWS, part by part.
    _discards('a segment to a handshake is never judged by PAWS',
              _PAWS, _PAWS.replace(';', ' && false;')),
    _discards('PAWS of a handshake compares TSvals without the wrap', _PAWS,
              _PAWS.replace('olderThan(segment.tsVal, half.tsRecent)',
                            'segment.tsVal.value() < half.tsRecent.value()')),
    _discards("PAWS refuses a segment with the first SYN's TSval", _PAWS,
              _PAWS.replace('olderThan(', 'seqLeq(')),
    _discards('a first SYN with TSval 0 judges what follows', _PAWS,
              _PAWS.replace('olderThan(', 'seqLt(')),
    _discards('a segment without the timestamp option is judged by PAWS', _PAWS,
              _PAWS.replace(' && segment.tsPresent', '')),
    _discards("a SYN PAWS refuses is not counted",
              '            if(refused) { ++host().stats.tcpPawsDropped; }\n', ''),
    _discards("a SYN PAWS refuses is counted only when answered",
              '''            if(refused) { ++host().stats.tcpPawsDropped; }
            bool const heldBack = outOfWindowAnswerHeldBack(half.answeredAt, segment, now);
            if(heldBack) { return; }''',
              '''            bool const heldBack = outOfWindowAnswerHeldBack(half.answeredAt, segment, now);
            if(heldBack) { return; }
            if(refused) { ++host().stats.tcpPawsDropped; }'''),

    # The right edge of a handshake's window for a reset: only a reset that occupies no sequence number.
    _discards("a reset at a handshake's right edge is ignored (the old code)", _EDGE,
              _EDGE.replace('&& occupiesNone)', '&& occupiesNone && false)')),
    _discards("a reset with octets at a handshake's right edge is challenged", _NONE,
              '              = (segment.flags & (tcp_flag::fin | tcp_flag::syn)) == 0;'),
    _discards("a reset with a FIN at a handshake's right edge is challenged", _NONE,
              _NONE.replace('(tcp_flag::fin | tcp_flag::syn)', 'tcp_flag::syn')),
    _discards("a reset with a SYN at a handshake's right edge is challenged", _NONE,
              _NONE.replace('(tcp_flag::fin | tcp_flag::syn)', 'tcp_flag::fin')),
    _discards("a reset with an ACK at a handshake's right edge is ignored", _NONE,
              _NONE.replace('(tcp_flag::fin | tcp_flag::syn)', '(tcp_flag::fin | tcp_flag::syn | tcp_flag::ack)')),
    _discards("a handshake's reset window reaches one past the edge", _RIGHT,
              _RIGHT.replace('};', '} + 1U;')),
    _discards("a handshake's reset window ends one short of the edge", _RIGHT,
              _RIGHT.replace('};', '} - 1U;')),
    # The handshake's first wait, RFC 6298's 1 s (rule 2.1): a lost SYN-ACK repeated after a minute. test_sim_addresses
    # asked it once; no seed shows it there any more, a repeated SYN drawing the SYN-ACK at once.
    _discards('a lost SYN-ACK is repeated after a minute', '        half->rto          = Millis32{Traits::tcpRtoStart};',
              '        half->rto          = Millis32{Traits::tcpRtoMax};'),

    # PAWS on every segment to a handshake (testEverySegmentToAHandshakeIsJudgedByPaws), part by part.
    _discards('only a SYN to a handshake is judged by PAWS (the old code)', _PAWS_AT_REST,
              _PAWS_AT_REST.replace('if(olderThanTheSyn(half, segment)) {',
                                    'if(olderThanTheSyn(half, segment) && false) {')),
    _discards('a segment to a handshake PAWS refuses is not counted', _PAWS_AT_REST,
              _PAWS_AT_REST.replace('            ++host().stats.tcpPawsDropped;\n', '')),
    _discards('a segment to a handshake PAWS refuses is counted only when answered', _PAWS_AT_REST,
              _PAWS_AT_REST.replace('''            ++host().stats.tcpPawsDropped;
            if(!outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                (void)sendHalfOpen(half, tcp_flag::ack, now);
            }''', '''            if(!outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                ++host().stats.tcpPawsDropped;
                (void)sendHalfOpen(half, tcp_flag::ack, now);
            }''')),
    _discards('the ACK to a segment PAWS refuses is not limited', _PAWS_AT_REST,
              _PAWS_AT_REST.replace('if(!outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {',
                                    'if(!outOfWindowAnswerHeldBack(half.answeredAt, segment, now) || true) {')),
    _discards('a segment to a handshake PAWS refuses goes unanswered', _PAWS_AT_REST,
              _PAWS_AT_REST.replace('                (void)sendHalfOpen(half, tcp_flag::ack, now);\n',
                                    '                (void)now;\n')),
    _discards('a segment to a handshake PAWS refuses draws the SYN-ACK', _PAWS_AT_REST,
              _PAWS_AT_REST.replace('(void)sendHalfOpen(half, tcp_flag::ack, now);', '(void)sendSynAck(half, now);')),
    _discards('a segment to a handshake PAWS refuses goes on to the window', _PAWS_AT_REST,
              _PAWS_AT_REST.replace('''            }
            return;
        }''', '''            }
        }''')),
    _discards('PAWS is asked only of a segment with the ACK bit',
              _PAWS_AT_REST, _NO_ACK + '\n' + _PAWS_AT_REST),
    _discards('the ACK bit is asked before the window of a handshake (the old code)', _HALF_WINDOW,
              _NO_ACK + '\n' + _HALF_WINDOW),
    _discards(
        'a handshake takes a segment without the ACK bit in its window', _NO_ACK, ''),
    _discards('a handshake answers a segment without the ACK bit without limit', _HALF_LIMIT,
              _HALF_LIMIT.replace('if(outOf', 'if((segment.flags & tcp_flag::ack) != 0\n               && outOf')),
    _discards('PAWS is asked before the acknowledgement number', _ACK_NUMBER,
              '        if(olderThanTheSyn(half, segment)) {\n'
              '            ++host().stats.tcpPawsDropped;\n'
              '            (void)sendHalfOpen(half, tcp_flag::ack, now);\n'
              '            return;\n'
              '        }\n' + _ACK_NUMBER),
    _discards('the acknowledgement number is asked of a segment without the ACK bit', _ACK_NUMBER,
              '        if(segment.ack != half.iss + 1U) {'),

    # A reset is judged by its sequence number alone (RFC 7323 section 5.2; testAResetToAHandshakeIsNotJudgedByPaws).
    _discards('a reset to a handshake is judged by PAWS (Linux; the old code)', _RST_WINDOW,
              '            if(olderThanTheSyn(half, segment)) {\n'
              '                ++host().stats.tcpPawsDropped;\n'
              '                return;\n'
              '            }\n' + _RST_WINDOW),
    _discards('a reset at RCV.NXT with an older TSval ends nothing', _RST_WINDOW,
              '            if(segment.seq == rcvNxt && olderThanTheSyn(half, segment)) { return; }\n' + _RST_WINDOW),
    _discards('a reset in the window with an older TSval is not challenged', _RST_WINDOW,
              '            if(segment.seq != rcvNxt && olderThanTheSyn(half, segment)) { return; }\n' + _RST_WINDOW),
    _discards('a reset PAWS would refuse is counted as refused', _RST_WINDOW,
              '            if(olderThanTheSyn(half, segment)) { ++host().stats.tcpPawsDropped; }\n' + _RST_WINDOW),
    _discards('a stale segment outside the window is counted as one outside the window', _PAWS_AT_REST,
              _PAWS_AT_REST.replace('if(olderThanTheSyn(half, segment)) {',
                                    'if(olderThanTheSyn(half, segment)\n'
                                    '           && acceptability(segment, rcvNxt, half.window, rcvNxt) '
                                    '!= Acceptance::refused) {')),

    # A segment that is not acceptable is answered without the ACK bit too, under the connection's limit
    # (testASegmentOutsideTheWindowWithoutTheAckBitIsAnswered).
    _discards('a segment without the ACK bit is dropped before the first step (Linux)', _FIRST_STEP,
              '        if((segment.flags & tcp_flag::ack) == 0) { return; }\n' + _FIRST_STEP),
    _discards('an empty segment without the ACK bit is dropped before the first step', _FIRST_STEP,
              '        if((segment.flags & (tcp_flag::ack | tcp_flag::fin)) == 0 && segment.data.empty()) { return; }\n'
              + _FIRST_STEP),
    _discards('the answer to a segment without the ACK bit is not limited', _LIMIT,
              '        if((segment.flags & tcp_flag::ack) != 0\n'
              '           && outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now))\n'
              '        {\n'
              '            return;\n'
              '        }'),
    _discards('in TIME-WAIT a segment without the ACK bit is not answered', _TIME_WAIT,
              '            } else if((segment.flags & tcp_flag::ack) != 0\n'
              '                      && (segment.seq != connection.rcvNxt || !segment.data.empty())) {'),
    _discards("in a simultaneous open's SYN-RECEIVED a segment without the ACK bit is not answered",
              _SYN_RECEIVED, '            if((segment.flags & tcp_flag::ack) == 0) { return; }\n' + _SYN_RECEIVED),
    _discards('the connections closing first drop a segment without the ACK bit before the first step',
              _FIRST_STEP,
              '        if((segment.flags & tcp_flag::ack) == 0\n'
              '           && (connection.state == TcpState::finWait1 || connection.state == TcpState::closing\n'
              '               || connection.state == TcpState::lastAck))\n'
              '        {\n'
              '            return;\n'
              '        }\n' + _FIRST_STEP),
    # Send-side accounting (HostEnvironment.hpp SendAccount): RSTs on the wire against tcp_resets_sent.
    {
        'name': 'a reset counted twice (Tcp.hpp countResetSent)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''    void countResetSent() { ++host().stats.tcpResetsSent; }''',
        'new': '''    void countResetSent() { host().stats.tcpResetsSent += 2; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # A timeout beside a copy still parked for the neighbour sends no other (testATimeoutLeavesAParkedCopyAlone).
    {
        'name': 'a timeout parks another copy beside the one that waits (twin SYN-ACKs)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.waitsForNeighbour && stillWaitsForNeighbour(connection)) {
            ++host().stats.tcpRetransmitsStillParked;
            return;
        }
        resendOldest(connection, now);''',
        'new': '''        resendOldest(connection, now);''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a simultaneous open's SYN-ACK that waits for the neighbour does not mark the connection",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(syn || payload != 0 || (flags & tcp_flag::fin) != 0) {
            connection.waitsForNeighbour = true;
        }''',
        'new': '''        if(payload != 0 || (flags & tcp_flag::fin) != 0) { connection.waitsForNeighbour = true; }''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a timeout sends nothing while the connection was ever marked (the answer not asked)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.waitsForNeighbour && stillWaitsForNeighbour(connection)) {
            ++host().stats.tcpRetransmitsStillParked;''',
        'new': '''        if(connection.waitsForNeighbour) {
            ++host().stats.tcpRetransmitsStillParked;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a half-open's timeout parks another SYN-ACK beside the one that waits",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(half.synAckParked && l3().waitsForNeighbour(half.remoteIp)) {''',
        'new': '''        if(false) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a skipped retransmission is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.waitsForNeighbour && stillWaitsForNeighbour(connection)) {
            ++host().stats.tcpRetransmitsStillParked;''',
        'new': '''        if(connection.waitsForNeighbour && stillWaitsForNeighbour(connection)) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': "a half-open's timeout sends nothing once its SYN-ACK ever waited (the answer not asked)",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(half.synAckParked && l3().waitsForNeighbour(half.remoteIp)) {''',
        'new': '''        if(half.synAckParked) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a FIN that waits for the neighbour does not mark the connection',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(syn || payload != 0 || (flags & tcp_flag::fin) != 0) {''',
        'new': '''        if(syn || payload != 0) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    # Port 0 (RFC 6335 section 6): dropped unanswered, counted (testASegmentFromOrToPortZeroIsDropped).
    {
        'name': 'a segment from port 0 is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '        if(segment.sport == 0 || segment.dport == 0) {',
        'new': '        if(segment.dport == 0) {',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a segment to port 0 is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '        if(segment.sport == 0 || segment.dport == 0) {',
        'new': '        if(segment.sport == 0) {',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a segment from or to port 0 is dropped uncounted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '            ++host().stats.tcpPortZeroDropped;\n',
        'new': '',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a connect to port 0 sends its SYN',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '        if(port == 0) { return nullptr; }\n',
        'new': '',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
]

# The log gate per case (test/net/shims/uc_log/uc_log.hpp): the refusal said once, in its step.
MUTANTS += [
    _discards('a refused SYN-ACK is said twice', '''        ++host().stats.tcpSynAckDropped;
        NET_LOG_W("tcp: SYN-ACK could not be sent (link backpressure)");''', '''        ++host().stats.tcpSynAckDropped;
        NET_LOG_W("tcp: SYN-ACK could not be sent (link backpressure)");
        NET_LOG_W("tcp: SYN-ACK could not be sent (again)");'''),
    # Tcp::onPathMtu's verdict, which Icmp.hpp's onPathMtuReport lets the IP layer learn by
    # (testAPathMtuReportThatChangesNothingIsCounted).
    {
        'name': 'a path-MTU quote of SND.NXT itself is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {''',
        'new': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLeq(quotedSeq, connection->sndNxt)) {''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a path-MTU quote whose MTU holds no headers is refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(mtu <= headerOverhead) {
            ++host().stats.tcpPathMtuIgnored;
            return true;''',
        'new': '''        if(mtu <= headerOverhead) {
            ++host().stats.tcpPathMtuIgnored;
            return false;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': 'a path-MTU quote at the floor again is refused',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(newMss >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;
            return true;''',
        'new': '''        if(newMss >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;
            return false;''',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
    {
        'name': '9293-3.10.7.4-last-ack: the segment that ends LAST-ACK is read on, and answered (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '        if(connection.state == TcpState::closed) { return; }\n        // "or if new data is received',
        'new': '        // "or if new data is received',
        'target': 'test_tcp_discards',
        'command': ['{build}/net/test_tcp_discards'],
    },
]

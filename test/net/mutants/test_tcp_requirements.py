"""Mutants the test `test_tcp_requirements` has to notice (tools/net_mutate.py)."""

_TCP = 'src/kvasir/Net/Tcp.hpp'
_SHLD19 = 'connection.unackedBytes + 2U * dataOptionBytes(connection) >= 2U * connection.mss'


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_requirements',
            'command': ['{build}/net/test_tcp_requirements']}


MUTANTS = [
    _mutant('MUST-49: every datagram has 64', '                                 Traits::ipv4DefaultTtl);',
            '                                 std::uint8_t{64});', 'src/kvasir/Net/Ipv4.hpp'),
    _mutant('MUST-49: every packet has 64', '                                 Traits::ipv6HopLimit);',
            '                                 std::uint8_t{64});', 'src/kvasir/Net/Ipv6.hpp'),
    _mutant('MUST-26: idle since it was opened', 'auto const silentFor = now - connection.lastHeard;',
            'auto const silentFor = now - connection.openedAt;'),
    _mutant('MUST-27: the interval is fixed', 'connection.keepalives * Traits::tcpKeepaliveInterval;',
            'connection.keepalives * std::chrono::seconds{5};'),
    _mutant('MUST-27: the idle time is fixed',
            '= Traits::tcpKeepaliveIdle + connection.keepalives', '= std::chrono::seconds{30} + connection.keepalives'),
    _mutant('MUST-26: after a stall every due probe leaves at once (the old code)',
            'if(connection.keepalives != 0 && !connection.keepaliveNextAt.reached(now)) {',
            'if(connection.keepalives == 255U) {'),
    _mutant('MUST-26: the next probe is not timed',
            'connection.keepaliveNextAt = Instant<Clock>{now + Traits::tcpKeepaliveInterval};',
            'connection.keepaliveNextAt = Instant<Clock>{now};'),
    _mutant('MUST-19: slow start for ever', 'if(connection.cwnd < connection.ssthresh) {\n            // Slow start',
            'if(connection.cwnd != 0) {\n            // Slow start'),
    _mutant('MUST-19: no growth', 'connection.cwnd += std::max<std::uint32_t>(',
            'connection.ssthresh += 0U * std::max<std::uint32_t>('),
    _mutant('MUST-42: a port that is open is not listened on',
            'if(findListener(port) != nullptr) { return true; }   // already listening',
            'if(findListener(port) != nullptr) { return true; }   // already listening\n        if(portInUse(port)) { return false; }'),
    _mutant('MUST-39: any increase is announced', '&& ((room > advertised && (room - advertised) >= step)',
            '&& ((room > advertised && step != 0)'),
    # testTheStepOfAWindowUpdate.
    _mutant('MUST-39: a peer that waits is told of two segments only',
            '                    || waitsForASegment(connection, room, advertised, step))', '                    )'),
    _mutant('MUST-39: every segment more is announced',
            '            && offeredLessThanASegment(connection);', ';'),
    _mutant('MUST-39: a peer that waits is told of any increase',
            'room - advertised >= std::min<std::size_t>(step, connection.mss)',
            'room - advertised >= std::min<std::size_t>(step, 1U)'),
    # testTheRestOfAMessageGetsItsRoom: the rule of section 3.8.6.2.2 for every segment.
    _mutant('MUST-39: every segment keeps the right edge until it can move by a step',
            '        return std::max(offerableRoom(connection), promised);',
            """        std::size_t const room = offerableRoom(connection);
        std::size_t const step
          = std::min<std::size_t>((connection.rx.size() + connection.rx.freeSpace()) / 2U, connection.mss);
        return room >= promised + step ? room : promised;"""),
    # testNoWindowUpdateBehindThePeersFin.
    _mutant('a window update in CLOSE-WAIT',
            'if(!connection.peerClosed\n                   && ((room', 'if(((room'),
    _mutant('SHLD-19: every fourth segment', _SHLD19,
            'connection.unackedBytes + 4U * dataOptionBytes(connection) >= 4U * connection.mss'),
    _mutant('SHLD-19: every segment', _SHLD19,
            'connection.unackedBytes + 1U * dataOptionBytes(connection) >= 1U * connection.mss'),
    # testEverySecondTimestampedSegmentIsAcknowledged: two MSS against segments that carry the timestamp option,
    # 24 octets more than two of them hold - the acknowledgement came with every third.
    _mutant('SHLD-19: two MSS, the options counted as payload', _SHLD19,
            'connection.unackedBytes >= 2U * connection.mss'),
    _mutant('9293-3.10.7.4-ack-wnd: an ACK behind SND.UNA sets the window',
            '        if(seqLeq(connection.sndUna, segment.ack)\n           && (advances',
            '        if(true\n           && (advances'),
    _mutant('9293-3.10.7.4-ack-wnd: SND.WL1 is never recorded',
            '''            connection.sndWl1 = segment.seq;
            connection.sndWl2 = segment.ack;
        }
        if(advances) {''',
            '''            connection.sndWl2 = segment.ack;
        }
        if(advances) {'''),
    # RFC 9293 section 3.10.7.4: "SND.WND is an offset from SND.UNA"; an
    # acknowledgement that moves SND.UNA is taken for its window, as Linux's
    # tcp_may_update_window (testTheRightEdgeStaysWhereThePeerPutIt).
    _mutant('9293-3.10.7.4-ack-wnd: an acknowledgement that moves SND.UNA is not taken for'
            ' its window, and the right edge moves on',
            '           && (advances || seqLt(connection.sndWl1, segment.seq)',
            '           && (seqLt(connection.sndWl1, segment.seq)'),
    # RFC 9293 section 3.10.7.4: the window is taken before what the
    # acknowledgement sets off is sent
    # (testARepairGoesIntoTheWindowOfItsAcknowledgement).
    _mutant('3.10.7.4: a repair is sent before the window of its'
            ' acknowledgement is taken',
            '''        if(seqLeq(connection.sndUna, segment.ack)
           && (advances || seqLt(connection.sndWl1, segment.seq)
               || (connection.sndWl1 == segment.seq && seqLeq(connection.sndWl2, segment.ack))))
        {
            takeWindow(connection, scaledWindow(connection, segment));
            connection.sndWl1 = segment.seq;
            connection.sndWl2 = segment.ack;
        }
        if(advances) {
            applyAdvancingAck(connection, segment, now);
        } else if(duplicate) {
            applyDuplicateAck(connection, segment, now);
        } else if(Traits::tcpForwardRto && connection.rtoRecovery) {
            forwardRtoReported(connection, now);
        }
''',
            '''        if(advances) {
            applyAdvancingAck(connection, segment, now);
        } else if(duplicate) {
            applyDuplicateAck(connection, segment, now);
        } else if(Traits::tcpForwardRto && connection.rtoRecovery) {
            forwardRtoReported(connection, now);
        }
        if(seqLeq(connection.sndUna, segment.ack)
           && (advances || seqLt(connection.sndWl1, segment.seq)
               || (connection.sndWl1 == segment.seq && seqLeq(connection.sndWl2, segment.ack))))
        {
            takeWindow(connection, scaledWindow(connection, segment));
            connection.sndWl1 = segment.seq;
            connection.sndWl2 = segment.ack;
        }
'''),
    # RFC 5681 section 2 (e), asked of the window as it was: with the window taken first, a duplicate judged after
    # it counts every window update (testAWindowUpdateIsNoDuplicate).
    _mutant('5681 (e): a duplicate is judged against the window just taken',
            '        } else if(duplicate) {',
            '        } else if(duplicate || (!advances && isDuplicateAck(connection, segment))) {'),
    # BSD's snd_wnd -= acked: the older segment's edge kept
    # (testTheRightEdgeStaysWhereThePeerPutIt,
    # testDuplicatesBehindALateSegmentAreCounted).
    _mutant('9293-3.10.7.4-ack-wnd: a late acknowledgement keeps the older edge',
            '            takeWindow(connection, scaledWindow(connection, segment));\n            connection.sndWl1 = segment.seq;',
            '            takeWindow(connection,\n'
            '                       seqLt(segment.seq, connection.sndWl1)\n'
            '                         ? connection.sndWnd - std::min(connection.sndWnd, segment.ack - connection.sndUna)\n'
            '                         : scaledWindow(connection, segment));\n'
            '            connection.sndWl1 = segment.seq;'),
    # RFC 9293 section 3.10.7.4, first
    # (testAnAcknowledgementAloneIsNumberedWhereThePeerTakesIt).
    _mutant('9293-3.10.7.4-ack-form: an acknowledgement alone is numbered at SND.NXT, behind'
            ' what the timeout sent',
            '             persisting(connection) ? connection.sndNxt : highestSent(connection),',
            '             connection.sndNxt,'),
    _mutant('3.10.7.4: an acknowledgement alone is numbered past a probe\'s'
            ' octet',
            '             persisting(connection) ? connection.sndNxt : highestSent(connection),',
            '             highestSent(connection),'),
    _mutant('3.10.7.4: an acknowledgement alone is numbered at a probe\'s octet after the window opened',
            '             persisting(connection) ? connection.sndNxt : highestSent(connection),',
            '             persisting(connection) || highestSent(connection) - connection.sndNxt == 1U'
            ' ? connection.sndNxt : highestSent(connection),'),
    # RFC 9293 section 3.10.4, ABORT: a reset is numbered where the peer takes
    # it, as an acknowledgement alone is
    # (testAResetIsNumberedWhereThePeerTakesIt).
    _mutant('3.10.4: a reset is numbered at SND.NXT, behind what the timeout'
            ' sent',
            '        Seq const resetSeq = persisting(connection) ? connection.sndNxt : highestSent(connection);',
            '        Seq const resetSeq = connection.sndNxt;'),
    _mutant('3.10.4: a reset is numbered past a probe\'s octet',
            '        Seq const resetSeq = persisting(connection) ? connection.sndNxt : highestSent(connection);',
            '        Seq const resetSeq = highestSent(connection);'),
    # MUST-26: silence is counted from a segment taken
    # (testOnlyASegmentTakenKeepsTheKeepaliveQuiet).
    _mutant('MUST-26: a segment the first step refuses keeps the keepalive'
            ' quiet',
            '        time_point const heardBefore = connection.lastHeard;\n',
            '        time_point const heardBefore = connection.lastHeard;\n        heard(connection, now);\n'),
    _mutant('MUST-26: an acknowledgement of what was never sent keeps the'
            ' keepalive quiet',
            '        if(acknowledgesTheUnacceptable(connection, segment)) {\n',
            '        heard(connection, now);\n        if(acknowledgesTheUnacceptable(connection, segment)) {\n'),
    _mutant('MUST-26: a segment without the ACK bit keeps the keepalive'
            ' quiet',
            '            ++host().stats.tcpBadFlagsDropped;\n'
            '            return;\n'
            '        }\n'
            '        // An acknowledgement of data never sent',
            '            heard(connection, now);\n'
            '            ++host().stats.tcpBadFlagsDropped;\n'
            '            return;\n'
            '        }\n'
            '        // An acknowledgement of data never sent'),
    # RFC 9293 section 3.10.7.4, first, the left edge at RCV.WUP
    # (testDuplicatesOvertakenByThePeersDataStillCount).
    _mutant('3.10.7.4: the left edge at RCV.NXT, not RCV.WUP',
            '                             connection.rcvWup);',
            '                             connection.rcvNxt);'),
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the loss board's responder sees no frame (keepalives and the retransmission limit lose their peer)",
        'file': 'test/net/TcpLossBoard.hpp',
        'old': '''        if(neighbourKnown) { neighbors.look(std::span<std::byte const>{copy}); }''',
        'new': '''''',
        'target': 'test_tcp_requirements',
        'command': ['{build}/net/test_tcp_requirements'],
    },
    {
        'name': 'the loss board hands no answer to the stack',
        'file': 'test/net/TcpLossBoard.hpp',
        'old': '''            neighbors.answer(stack);
            FuzzClock::advance(1ms);''',
        'new': '''            FuzzClock::advance(1ms);''',
        'target': 'test_tcp_requirements',
        'command': ['{build}/net/test_tcp_requirements'],
    },
    {
        'name': "the loss board's peer answers for no address",
        'file': 'test/net/TcpLossBoard.hpp',
        'old': '''        meetAnswering(*this);''',
        'new': '''        meet(stack);''',
        'target': 'test_tcp_requirements',
        'command': ['{build}/net/test_tcp_requirements'],
    },
]

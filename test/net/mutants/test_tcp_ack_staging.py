"""Mutants the test `test_tcp_ack_staging` has to notice (tools/net_mutate.py).

An acknowledgement takes the older one's place in the staging ring (Tcp::takeOlderAcksPlace, TxStagingRing::supersede):
each of the conditions taken away, and the frames' numbers. Nothing built for a full ring (Tcp::sendAck), and the
SYN-ACK it owes (Tcp::serviceBacklog).
"""

_TCP = 'src/kvasir/Net/Tcp.hpp'
_RING = 'src/kvasir/Net/TxStagingRing.hpp'
_COMMAND = ['{build}/net/test_tcp_ack_staging']


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_ack_staging',
            'command': _COMMAND}


MUTANTS = [
    _mutant('an acknowledgement goes behind the older one of its connection (the old code)',
            '''        } else if(!ring.supersede(connection.stagedAck)) {''',
            '''        } else {'''),
    _mutant('one that tells of a loss takes a place, and gives its own',
            '''flags == tcp_flag::ack && !connection.ackImmediately''',
            '''flags == tcp_flag::ack'''),
    _mutant('one with SACK blocks takes a place, and gives its own',
            '''fate == Dispatch::sent && payload == 0 && nblocks == 0''',
            '''fate == Dispatch::sent && payload == 0'''),
    # Not here: `payload == 0` taken out. Every data segment carries PSH, so its flags are never an acknowledgement's.
    _mutant('a keepalive probe takes the place of an acknowledgement',
            '''                                         && !seqLt(seq, connection.sndNxt),''',
            '''                                         ,'''),
    _mutant('one goes in front of the segment the connection sent since',
            '''            connection.stagedAck = ring.left();''',
            ''''''),
    _mutant('a new connection takes the place of the frame with the number its slot starts with (the old code)',
            '''            if(host().staging != nullptr) { connection->stagedAck = host().staging->left(); }''',
            ''''''),
    _mutant('a new connection takes the place of the newest frame, whose ever it is',
            '''connection->stagedAck = host().staging->left(); }''',
            '''connection->stagedAck = host().staging->newest(); }'''),
    _mutant('the frame of a connection is not remembered',
            '''            connection.stagedAck = ring.newest();''',
            ''''''),
    _mutant('one that waits for the peer\'s address counts as staged: the question for it',
            '''fate == Dispatch::sent && payload == 0 && nblocks == 0''',
            '''payload == 0 && nblocks == 0'''),
    _mutant('one lost on the way counts as staged: whoever is the newest',
            '''        if(!plain || ring.newest() != newestBefore + 1U) {''',
            '''        (void)newestBefore;
        if(!plain) {'''),
    _mutant('for a full ring it is built all the same',
            '''        if(host().stagingFull()) {
            stillOwed(connection, tcp_flag::ack, 0, now);
            return false;
        }''',
            ''''''),
    _mutant('one not built for a full ring is not owed',
            '''            stillOwed(connection, tcp_flag::ack, 0, now);
            return false;''',
            '''            return false;'''),
    _mutant('a window update into a full ring counts on every pass',
            '''                   && !host().stagingFull())''',
            '''                   )'''),
    _mutant('a refused delayed acknowledgement is counted as sent (the old code)',
            '''connection.ackDueAt.reached(now) && sendAck(connection, now)) {''',
            '''connection.ackDueAt.reached(now) && (sendAck(connection, now) || true)) {'''),
    _mutant('a SYN-ACK a full ring has no room for is left to the timer (the old code)',
            '''        if(half.synAckOwed) { return false; }''',
            '''        if(half.synAckOwed) {
            half.synAckOwed = false;
            return false;
        }'''),
    _mutant('one refused for another reason is tried on every pass',
            '''        if(fate == Dispatch::refused) { reportSynAckDropped(); }''',
            '''        if(fate == Dispatch::refused) {
            reportSynAckDropped();
            half.rtoDeadline = now;
        }'''),
    _mutant('one is offered to the full ring',
            '''        if(half.synAckOwed) { return false; }''',
            ''),
    _mutant('the owed go in the order of the places of the backlog',
            '''                   && (first == nullptr || half.openedAt < first->openedAt)
''',
            '''                   && first == nullptr
'''),
    _mutant('a reset does not end one that is not answered yet',
            '(!half->synAckUnsent || (segment.flags & tcp_flag::rst) != 0))', '!half->synAckUnsent)'),
    _mutant('a SYN that just came is answered in front of the owed',
            '''        half->synAckUnsent = true;
        sendOwedSynAcks(now);''',
            '''        half->synAckUnsent = false;
        half->window       = synAckWindow(*half);
        sendSynAck(*half, now);'''),
    _mutant('one frame leaves, and one owed is sent a pass however many have',
            '''            sendSynAck(*first, now);
        }''',
            '''            sendSynAck(*first, now);
            return;
        }'''),
    _mutant('the timer counts its tries while the ring is full (the old code)',
            '''            if(half.synAckOwed) {
                owed = true;
            } else if(now >= half.rtoDeadline && !host().stagingFull()) {
                retransmitHalfOpen(half, now);
            }''',
            '''            owed = owed || half.synAckOwed;
            if(now >= half.rtoDeadline) { retransmitHalfOpen(half, now); }'''),
    _mutant('one sent before is sent again on the timer into the full ring',
            '''            } else if(now >= half.rtoDeadline && !host().stagingFull()) {''',
            '''            } else if(now >= half.rtoDeadline) {'''),
    _mutant('the time to send it again runs from the SYN',
            '''            first->rtoDeadline = now + first->rto;
''',
            ''),
    _mutant('the round trip is timed from the SYN, the wait in it',
            '''            connection->rttSentAt = half.lastSynAckAt();''',
            '''            connection->rttSentAt = half.openedAt;'''),
    _mutant('one owed for a repeated SYN is timed as if it were the first (Karn)',
            '''            if(half.synAckOwed) { half.synAckRepeated = true; }
''',
            ''),
    _mutant('the front is replaced under the driver',
            '''        if(behind == 0 || behind >= count_) { return false; }''',
            '''        if(behind >= count_) { return false; }''', file=_RING),
    _mutant('a frame that left is replaced: whoever stands there now',
            '''        if(behind == 0 || behind >= count_) { return false; }''',
            '''        if(behind == 0) { return false; }''', file=_RING),
    _mutant('the older frame is freed, the newer one stays where it is as well',
            '''        --count_;
        return true;''',
            '''        return true;''', file=_RING),
    _mutant('frames that leave are not counted',
            '''        ++left_;
''',
            '''''', file=_RING),
    _mutant('frames the driver drops with the whole ring are not counted',
            '''        left_ += static_cast<std::uint32_t>(count_);
''',
            '''''', file=_RING),
    # Owed in the states nothing is received in any more (sendDueAck).
    _mutant("the peer's FIN is not acknowledged later in TIME-WAIT",
            '''                } else {
                    sendDueAck(connection, now);
                }
                continue;''',
            '''                }
                continue;'''),
    _mutant('one owed goes only where something can still be received',
            '''            sendDueAck(connection, now);
            // The receive-side''',
            '''            if(sending || canReceive(connection.state)) { sendDueAck(connection, now); }
            // The receive-side'''),
    _mutant('one owed goes twice',
            '''                ++host().stats.tcpDelayedAcksSent;
''',
            '''                ++host().stats.tcpDelayedAcksSent;
                (void)sendAck(connection, now);
'''),
    _mutant('one goes for a connection that has closed owing it',
            '''                if(!connection.used && !connection.pristine) { connection.resetState(); }
''',
            '''                if(!connection.used && !connection.pristine) { connection.resetState(); }
                sendDueAck(connection, now);
'''),
    _mutant("the linger does not start anew with the FIN that comes again",
            '''                sendAck(connection, now);
                connection.timeWaitDeadline = now + Traits::tcpTimeWait;
''',
            '''                sendAck(connection, now);
'''),
    _mutant('TIME-WAIT lasts until the acknowledgement it owes has gone',
            '''                if(connection.timeWaitDeadline.reached(now)) {
                    connection.closeReason = TcpCloseReason::peerFin;''',
            '''                if(connection.timeWaitDeadline.reached(now) && !connection.ackDueAt.set()) {
                    connection.closeReason = TcpCloseReason::peerFin;'''),
    # A window opens and the ring has no room (noteWindowReopened), and a link that was away (withinUserTimeout).
    _mutant("the window probes' timer runs on over an open window, nothing in flight (the old code)",
            '''                connection.rtoRunning = connection.sndNxt != connection.sndUna
                                     || seqGt(connection.sndMax, connection.sndUna + 1U);
''',
            ''''''),
    _mutant('it is off though octets are in flight',
            '''                connection.rtoRunning = connection.sndNxt != connection.sndUna
                                     || seqGt(connection.sndMax, connection.sndUna + 1U);
''',
            '''                connection.rtoRunning = false;
'''),
    _mutant('it is off though octets are out that a path-MTU report took back',
            '''                connection.rtoRunning = connection.sndNxt != connection.sndUna
                                     || seqGt(connection.sndMax, connection.sndUna + 1U);
''',
            '''                connection.rtoRunning = connection.sndNxt != connection.sndUna;
'''),
    _mutant("the octet of a window probe counts as in flight",
            '''|| seqGt(connection.sndMax, connection.sndUna + 1U);''',
            '''|| seqGt(connection.sndMax, connection.sndUna);'''),
    _mutant('the user timeout counts for data that waits for the ring',
            '''            bool const blocked  = connection.sndWnd == 0 && connection.tx.size() != 0;''',
            '''            bool const blocked  = connection.tx.size() != 0;'''),
    # The FIN of a repair, sent by the timer (resendOldest).
    _mutant('the FIN the timer sends goes once more with the repair (the old code)',
            '''                    connection.repairNext = connection.finSeq + 1U;
''',
            ''''''),
    _mutant('the FIN of a repair counts as sent though the ring had no room for it',
            '''                if(handedOn(
                     emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now))
                   && connection.rtoRecovery)''',
            '''                emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now);
                if(connection.rtoRecovery)'''),
    # A FIN the ring refused behind one that left (sendOwedControl, emit).
    _mutant('the FIN of a repair refused later waits for the next timeout (the old code)',
            '''         && !(connection.rtoRecovery && seqGt(connection.recover, connection.finSeq)
              && seqLeq(connection.repairNext, connection.finSeq));''',
            '''         && !(connection.rtoRecovery && seqGt(connection.recover, connection.finSeq));'''),
    _mutant('a FIN that has left is owed still, and goes again (the old code)',
            '''            if((flags & (tcp_flag::syn | tcp_flag::fin)) != 0) { connection.controlOwed = false; }
''',
            ''''''),
]

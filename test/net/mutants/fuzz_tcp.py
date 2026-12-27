"""Mutants the replay of fuzz_tcp and its shapes has to notice (tools/net_mutate.py).

The replay is what the test suite runs (ctest net_fuzz_tcp): the committed seeds and regressions once, -runs=0. Each
mutant here breaks a rule fuzz_tcp.cpp judges, and a hand-made seed (fuzz_tcp_seeds.py) reaches that rule, so the
replay fails in seconds rather than whenever a fuzz run comes upon it.
"""

REPLAY = ['{repo}/test/net_fuzz/seeds/fuzz_tcp', '{repo}/test/net_fuzz/regressions/fuzz_tcp', '-runs=0',
          '-timeout=10', '-rss_limit_mb=2048']
BOARD = ['{repo}/test/net_fuzz/seeds/fuzz_tcp_board', '{repo}/test/net_fuzz/regressions/fuzz_tcp_board', '-runs=0',
         '-timeout=10', '-rss_limit_mb=2048']
DSACK = ['{repo}/test/net_fuzz/seeds/fuzz_tcp_dsack', '{repo}/test/net_fuzz/regressions/fuzz_tcp_dsack', '-runs=0',
         '-timeout=10', '-rss_limit_mb=2048']
# fuzz_tcp_frto has no regressions directory (yet): its seeds alone.
FRTO = ['{repo}/test/net_fuzz/seeds/fuzz_tcp_frto',
        '-runs=0', '-timeout=10', '-rss_limit_mb=2048']
_OOO = 'src/kvasir/Net/TcpOutOfOrder.hpp'
_ARENA_RING = 'src/kvasir/Net/ArenaRing.hpp'
_RX_QUEUE = 'src/kvasir/Net/HybridRxQueue.hpp'
_STAGING_RING = 'src/kvasir/Net/TxStagingRing.hpp'
_OPTIONS = 'src/kvasir/Net/TcpOptions.hpp'


def _mutant(name, old, new, board=False, file='src/kvasir/Net/Tcp.hpp', dsack=False, frto=False):
    target = 'fuzz_tcp_frto' if frto else 'fuzz_tcp_dsack' if dsack else 'fuzz_tcp_board' if board else 'fuzz_tcp'
    replay = FRTO if frto else DSACK if dsack else BOARD if board else REPLAY
    return {
        'name': name,
        'file': file,
        'old': old,
        'new': new,
        'target': target,
        'command': [f'{{build}}/net_fuzz/{target}', *replay],
    }


def _shared(shape, name, old, new, file='src/kvasir/Net/Tcp.hpp', regressions=False):
    """One for a shape whose seeds are its own: with other peers (fuzz_tcp_ring, fuzz_tcp_ring_of_four, fuzz_tcp_arena,
    fuzz_tcp_service: Crowd), behind a driver's staging ring (fuzz_tcp_staging, fuzz_tcp_queue: Staging).
    `regressions`: an input there reaches the rule, no seed."""
    target = f'fuzz_tcp_{shape}'
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': target,
            'command': [f'{{build}}/net_fuzz/{target}', f'{{repo}}/test/net_fuzz/seeds/{target}',
                        *([f'{{repo}}/test/net_fuzz/regressions/{target}']
                          if regressions else []), '-runs=0',
                        '-timeout=10', '-rss_limit_mb=2048']}


MUTANTS = [
    # The one test_tcp_receiver_holds.py has too: RFC 9293 section 3.10.7.4's acknowledgement of a keepalive.
    _mutant('a probe behind RCV.NXT is not answered',
            '''            ++host().stats.tcpRxEmptyOutOfWindow;
        }
        answerUnacceptable(connection, segment, now);''',
            '''            ++host().stats.tcpRxEmptyOutOfWindow;
            return;
        }
        answerUnacceptable(connection, segment, now);'''),
    _mutant('data wholly behind RCV.NXT is acknowledged only when the delayed ACK runs out',
            '''        sendAck(connection, now);
    }

    // RFC 2883 section 4 (1)''',
            '''        if(segment.data.empty()) {
            sendAck(connection, now);
        } else if(!connection.ackDueAt.set()) {
            connection.ackDueAt = now + Traits::tcpDelayedAck;
        }
    }

    // RFC 2883 section 4 (1)'''),
    _mutant('the data behind an unacceptable ACK is taken',
            '''            sendChallengeAck(connection, now);
            return;
        }
        heard(connection, now);
''',
            '''            sendChallengeAck(connection, now);
        }
        heard(connection, now);
'''),
    # RFC 9293 section 3.10.7.4, first step: nothing of a segment outside the
    # receive window is used.
    _mutant('the first step is not asked: a segment outside the window is processed (the old code)',
            '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }''',
            ''),
    _mutant('a segment outside the window has its acknowledgement taken before it is refused',
            '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }''',
            '''        if(acceptance == Acceptance::refused) {
            if((segment.flags & tcp_flag::ack) && !acknowledgesTheUnacceptable(connection, segment)) {
                processAcknowledgement(connection, segment, now);
            }
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }'''),
    # The fifth step: a segment without the ACK bit is dropped
    # (hand_data_without_ack, hand_fin_without_ack), and with the window shut
    # its octet is answered (hand_zero_window_probe_without_ack).
    _mutant('a segment without the ACK bit is processed (the old code)',
            '''        if((segment.flags & tcp_flag::ack) == 0) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }
''',
            ''),
    _mutant('a segment without the ACK bit is processed, at a device\'s sizing',
            '''        if((segment.flags & tcp_flag::ack) == 0) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }
''',
            '', board=True),
    _mutant('with the window shut, an octet without the ACK bit is dropped unanswered',
            '''            return seqLeq(segment.seq, next) && (segment.flags & tcp_flag::ack) != 0
                   ? Acceptance::acknowledgementOnly''',
            '''            return seqLeq(segment.seq, next)
                   ? Acceptance::acknowledgementOnly'''),
    # Last.ACK.sent and RCV.WUP, the first step's left edge, are both RCV.NXT
    # as the last acknowledgement sent had it: a segment refused behind that
    # edge never reaches Last.ACK.sent, nor one beyond the window. One refused
    # for want of an ACK bit while the window is shut does
    # (hand_zero_window_probe_without_ack_timestamps).
    _mutant('a segment outside the window sets TS.Recent',
            '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);''',
            '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            recordTimestamp(connection, segment);
            refuse(connection, segment, now);'''),
    _mutant('an empty segment outside the window draws no answer',
            '''        sendAck(connection, now);
    }

    // RFC 2883 section 4 (1)''',
            '''        if(!segment.data.empty()) { sendAck(connection, now); }
    }

    // RFC 2883 section 4 (1)'''),
    _mutant('an older acknowledgement is bounded by the window offered now, not MAX.SND.WND',
            'connection.sndUna - std::max<std::uint32_t>(connection.sndWndMax, 1U)',
            'connection.sndUna - std::max<std::uint32_t>(connection.sndWnd, 1U)'),
    _mutant('RCV.NXT moves by what the segment carried, not by what the queue took',
            'connection.rcvNxt += static_cast<std::uint32_t>(accepted);',
            'connection.rcvNxt += static_cast<std::uint32_t>(fresh.size());'),
    _mutant('data parked past the peer\'s FIN is kept and delivered',
            '        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));\n',
            ''),
    _mutant('a second FIN past the first is taken',
            '''            if(segment.data.empty()) { ++host().stats.tcpRxAfterFin; }
            return false;
''',
            '''            if(segment.data.empty()) { ++host().stats.tcpRxAfterFin; }
'''),
    _mutant('the user timeout runs through a quiet spell',
            '''                connection.lastProgress = now;
                return true;''',
            '''                return true;'''),
    _mutant('the SYN-ACK of a simultaneous open goes on with its SYN',
            '''                segment.seq += 1U;
            }''',
            '''            }'''),
    _mutant('9293-3.10.7.4-rst-2: a reset exactly at RCV.NXT is challenged instead of obeyed',
            '''            } else if(segment.seq == connection.rcvNxt
                      || (Traits::tcpSack''',
            '''            } else if((segment.seq == connection.rcvNxt && false)
                      || (Traits::tcpSack'''),
    # Linux's reset at the right edge of the right-most SACK block (Tcp::atRightmostSackEdge; the hand_reset_at_*
    # seeds).
    _mutant('a reset at the right edge of the right-most SACK block is challenged',
            '            return connection.sack.ok && seq == ooo_.rightmostSackEdge(connection)',
            '            return connection.sack.ok && seq == connection.rcvNxt'),
    _mutant('a reset at the right edge of the right-most SACK block is challenged (board)',
            '            return connection.sack.ok && seq == ooo_.rightmostSackEdge(connection)',
            '            return connection.sack.ok && seq == connection.rcvNxt', board=True),
    _mutant('a reset at the end of parked data resets without SACK agreed',
            '            return connection.sack.ok && seq == ooo_.rightmostSackEdge(connection)',
            '            return seq == ooo_.rightmostSackEdge(connection)'),
    _mutant('a reset at the end of parked data resets without SACK agreed (dsack)',
            '            return connection.sack.ok && seq == ooo_.rightmostSackEdge(connection)',
            '            return seq == ooo_.rightmostSackEdge(connection)', dsack=True),
    _mutant('a reset at the end of a block past the window resets',
            '''            && seqLeq(seq,
                      connection.rcvNxt''',
            '''            && seqLeq(seq - 0x40000000U,
                      connection.rcvNxt'''),
    _mutant('a reset at the right edge of the window is no SACK edge',
            '''            && seqLeq(seq,
                      connection.rcvNxt''',
            '''            && seqLt(seq,
                     connection.rcvNxt'''),
    _mutant('the FIN kept with the right-most block is not counted (hand_reset_one_past_a_parked_fin)',
            '            Seq const end = block.seq + block.len + (block.fin ? 1U : 0U);',
            '            Seq const end = block.seq + block.len;', file=_OOO),
    _mutant('the FIN kept with the right-most block is not counted (board)',
            '            Seq const end = block.seq + block.len + (block.fin ? 1U : 0U);',
            '            Seq const end = block.seq + block.len;', file=_OOO, board=True),
    _mutant('the nearest block is the right-most',
            '            if(seqGt(end, edge)) { edge = end; }',
            '            if(edge == connection.rcvNxt || seqLt(end, edge)) { edge = end; }', file=_OOO),
    _mutant('a reset in the window is dropped without a challenge',
            '''                // plausible but unproven: make the sender prove it is on path
                sendChallengeAck(connection, now);''',
            '''                // plausible but unproven: make the sender prove it is on path'''),
    _mutant('a SYN on a synchronized connection is dropped without a challenge',
            '''           && connection.state != TcpState::synReceived)
        {
            sendChallengeAck(connection, now);
            return;''',
            '''           && connection.state != TcpState::synReceived)
        {
            return;'''),
    # A FIN in sequence is taken once everything before it is (the rule no octet's value can show): the one on the
    # segment that fills a hole, with octets parked at its place, and the FIN alone at RCV.NXT.
    _mutant('the FIN of the segment that fills the hole loses to the octets parked at its place',
            '= (segment.flags & tcp_flag::fin) != 0 && connection.rcvNxt == segEnd;',
            '= false && connection.rcvNxt == segEnd;'),
    _mutant('a FIN alone at RCV.NXT is not taken',
            '        if(finSeq != connection.rcvNxt) {\n',
            '        if(finSeq != connection.rcvNxt || segment.data.empty()) {\n'),
    # The harness: the acceptable range's top is SND.NXT, not what the wire
    # alone showed. hand_ack_past_snd_nxt_after_a_fin_the_link_refused (the
    # peer acknowledging a FIN the link refused) trips the old form; the
    # regression rule_ack_of_a_fin_the_link_refused did while the
    # acknowledgement of a segment outside the receive window was taken.
    _mutant('the harness bounds the acceptable acknowledgements by the wire\'s top alone',
            '    if(ack - lowest <= sentTop.value() - lowest) {\n',
            '    if(ack - lowest <= wire.highestSent - lowest) {\n', file='test/net_fuzz/fuzz_tcp.cpp'),
    # At a device's sizing: the room the receive queue reports can fall faster than data comes in.
    _mutant('the window offered is the room the queue reports, whatever the last one promised',
            '        return std::max(offerableRoom(connection), promised);\n',
            '        return offerableRoom(connection);\n', board=True),
    _mutant('a probe behind RCV.NXT is not answered, at a device\'s sizing',
            '''            ++host().stats.tcpRxEmptyOutOfWindow;
        }
        answerUnacceptable(connection, segment, now);''',
            '''            ++host().stats.tcpRxEmptyOutOfWindow;
            return;
        }
        answerUnacceptable(connection, segment, now);''', board=True),
    _mutant('the first step is not asked, at a device\'s sizing',
            '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }''',
            '', board=True),
    # Reneging (RFC 2018 section 8), as the peer reads the SACK blocks: a reported block given up for a nearer one
    # (hand_a_reported_block_is_kept_for_a_nearer_one), and with D-SACK a repeat longer than what is parked reported
    # whole while the rest is dropped (hand_a_repeat_longer_than_what_is_parked, the regression
    # rule_a_repeat_longer_than_what_is_parked). The whole repeat as the D-SACK block alone reneges only when the rest
    # finds no room - test_tcp_no_renege holds the block's edges.
    _mutant('a reported block is given up for a nearer one',
            '                if(block.told) { continue; }\n', '', board=True, file=_OOO),
    _mutant('a longer repeat is reported whole as the D-SACK block, and the rest dropped',
            '''                      = TcpSackBlock{twiceFrom, seq + static_cast<std::uint32_t>(twice)};
                }
            }
            if(twice == len) { return; }''',
            '''                      = TcpSackBlock{twiceFrom, twiceFrom + static_cast<std::uint32_t>(len)};
                }
            }
            return;''',
            dsack=True, file=_OOO),
    # The first step's refusal is no word from the peer: the keepalive is not
    # held back by it (Tcp::heard; the rule in conduct()).
    _mutant('a segment outside the receive window holds the keepalive back',
            '        time_point const heardBefore = connection.lastHeard;\n',
            '        time_point const heardBefore = connection.lastHeard;\n'
            '        heard(connection, now);\n'),
    # Linux's left edge: a repeat that ends at RCV.NXT is acceptable, trimmed
    # to nothing and answered at once (the rule in conduct()).
    _mutant('a repeat that ends at RCV.NXT is acknowledged only when the'
            ' delayed ACK runs out',
            '''            ++host().stats.tcpRxDuplicateSegments;
            connection.ackImmediately = true;
        }
        return true;''',
            '''            ++host().stats.tcpRxDuplicateSegments;
        }
        return true;'''),
    # A FIN alone on the last octet received ends at RCV.NXT: a repeat,
    # answered at once (hand_fin_on_the_last_octet_received; the rule in
    # conduct()).
    _mutant('a FIN on the last octet received goes unanswered',
            '''            if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }
            return true;
        }
        takeFin(connection, now);''',
            '''            if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }
            return false;
        }
        takeFin(connection, now);'''),
    # After the FIN, data repeated up to RCV.NXT is acceptable and answered
    # at once (hand_repeat_up_to_rcv_nxt_after_the_fin; the rule in
    # conduct()).
    _mutant('data repeated up to RCV.NXT after the FIN goes unanswered',
            '''                connection.ackImmediately = true;
                return true;
            }
            return false;''',
            '''                return false;
            }
            return false;'''),
    # RCV.WUP, the first step's left edge, is the acknowledgement last put on
    # the wire: observe() holds the stack's to the one it read off the frames,
    # and conduct() judges by the wire's, so a stack that moves it where no
    # acknowledgement went is not judged by itself (every seed that draws an
    # acknowledgement; one the link refused: the seeds that switch it to
    # refusing).
    _mutant('RCV.WUP moves only with an acknowledgement that carries data',
            '''            if((flags & tcp_flag::ack) != 0) { connection.rcvWup = connection.rcvNxt; }''',
            '''            if((flags & tcp_flag::ack) != 0 && payload != 0) { connection.rcvWup = connection.rcvNxt; }'''),
    _mutant('RCV.WUP moves though the link refused the acknowledgement',
            '''        if(fate == Dispatch::parked) { noteParked(connection, flags, payload); }
        // Only record the advertised window''',
            '''        if(fate == Dispatch::parked) { noteParked(connection, flags, payload); }
        if((flags & tcp_flag::ack) != 0) { connection.rcvWup = connection.rcvNxt; }
        // Only record the advertised window'''),
    # RFC 9293 section 3.8.4 (KeptAlive): the keepalive gives up no sooner
    # than idle + probes x interval after a segment the peer certainly had
    # taken, by the wire's clock (hand_keepalive_after_an_acknowledgement,
    # and with timestamps).
    _mutant('the keepalive gives up one probe early',
            '            if(connection.keepalives >= Traits::tcpKeepaliveProbes) {',
            '            if(connection.keepalives + 1U >= Traits::tcpKeepaliveProbes) {'),
    _mutant('an acknowledgement alone does not hold the keepalive back',
            '''            return;
        }
        heard(connection, now);
        // RFC 7323 section 4.3''',
            '''            return;
        }
        if(!segment.data.empty()) { heard(connection, now); }
        // RFC 7323 section 4.3'''),
    # RFC 5961 section 7 (Limit): an answer held back only within the
    # interval after one given, never two given within it
    # (hand_challenge_once_an_interval; hand_reset_in_the_window and
    # hand_syn_on_an_open_connection).
    _mutant('a challenge ACK is held back with none given before it',
            '''        if(answeredLately(connection.outOfWindowAckAt, now)) {
            ++host().stats.tcpChallengeAcksSkipped;''',
            '''        if(true || answeredLately(connection.outOfWindowAckAt, now)) {
            ++host().stats.tcpChallengeAcksSkipped;'''),
    _mutant('a challenge ACK is not limited',
            '''        if(answeredLately(connection.outOfWindowAckAt, now)) {
            ++host().stats.tcpChallengeAcksSkipped;''',
            '''        if(false && answeredLately(connection.outOfWindowAckAt, now)) {
            ++host().stats.tcpChallengeAcksSkipped;'''),
    _mutant('the limit holds for exactly the interval as well',
            'if(answeredAt.set() && now - answeredAt.at() < Traits::tcpOutOfWindowAckInterval) {',
            'if(answeredAt.set() && now - answeredAt.at() <= Traits::tcpOutOfWindowAckInterval) {'),
    _mutant('an answer held back starts the interval again',
            '''            return true;
        }
        answeredAt = now;
        return false;''',
            '''            answeredAt = now;
            return true;
        }
        answeredAt = now;
        return false;'''),
    # A connection's answer to a segment that is not acceptable, under the same limit (Tcp::answerUnacceptable); the
    # oracle takes a keepalive probe beside an unanswered one for no answer (rule_keepalive_probe_beside_a_paws_drop).
    _mutant("a connection's answer to a segment that is not acceptable is not limited",
            '        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }',
            '        if(false && outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }'),
    # An acknowledgement alone from behind RCV.NXT that PAWS drops draws none
    # (hand_old_acknowledgements_draw_none_timestamps); one that is due leaves beside it, once.
    _mutant('an old acknowledgement PAWS drops is answered, and under no limit',
            '''               && seqLt(segment.seq, connection.rcvNxt))
            {
                return true;''',
            '''               && seqLt(segment.seq, connection.rcvNxt))
            {
                sendAck(connection, now);
                return true;'''),
    _shared('queue', 'an old acknowledgement PAWS drops is answered beside one that is due',
            '''               && seqLt(segment.seq, connection.rcvNxt))
            {
                return true;''',
            '''               && seqLt(segment.seq, connection.rcvNxt))
            {
                if(connection.ackDueAt.reached(now)) {
                    sendAck(connection, now);
                    connection.ackDueAt = now;
                }
                return true;''', regressions=True),
    _shared('queue', 'a limited answer spends nothing while an acknowledgement is due',
            '        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }',
            '''        if(!connection.ackDueAt.reached(now)
           && outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now))
        {
            return;
        }'''),
    # The harness's own judgement: the one that was due is another segment's answer.
    _shared('queue', 'a due acknowledgement beside an old one is taken for its answer',
            ' && !heldBack && !theDueOne', ' && !heldBack', file='test/net_fuzz/fuzz_tcp.cpp', regressions=True),
    # A handshake's answer to a segment outside its window under the same
    # limit (Linux's tcp_check_req; hand_handshake_answers_once_an_interval).
    _mutant("a handshake's answer to a segment outside its window is not limited",
            '            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }',
            '            if(false && outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }'),
    _mutant("a handshake's answer outside its window is held back with none given before it",
            '            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }',
            '''            if(true || outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                ++host().stats.tcpOutOfWindowLimited;
                return;
            }'''),
    # Held back is not sent: the oracle a handshake's step has, which a
    # connection's lacks (a keepalive may leave beside it).
    _mutant("a handshake's answer outside its window held back goes out all the same",
            '            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }',
            '''            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                (void)sendHalfOpen(half, tcp_flag::ack, now);
                return;
            }'''),
    _mutant("a handshake's challenge held back goes out all the same",
            '''                if(answeredLately(half.answeredAt, now)) {
                    ++host().stats.tcpChallengeAcksSkipped;
                } else {''',
            '''                if(answeredLately(half.answeredAt, now)) {
                    ++host().stats.tcpChallengeAcksSkipped;
                    (void)sendHalfOpen(half, tcp_flag::ack, now);
                } else {'''),
    # A closed connection keeps nothing of its send queue, an aborted one no reservation (invariants();
    # hand_aborted_with_data_both_ways reaches it in each shape).
    _mutant('an aborted connection keeps its send queue',
            '''        }
        tx.clear();
    }''', '''        }
    }''', file='src/kvasir/Net/TcpConnection.hpp'),
    _mutant('an aborted connection keeps its place among the reserving ones',
            '''            tx.setReserved(0);
            rx.setReserved(0);''', '''            tx.setReserved(0);''', file='src/kvasir/Net/TcpConnection.hpp',
            board=True),
    _mutant("an aborted connection keeps its send ring's reserved block",
            '''            tx.setReserved(0);
            rx.setReserved(0);''', '''            rx.setReserved(0);''', file='src/kvasir/Net/TcpConnection.hpp',
            dsack=True),
    # RFC 1191: a report the connection took (op 14). The acknowledgement of data sent before the rewind is acceptable
    # (B001; hand_ack_of_data_sent_before_a_path_mtu_report), and what goes from there fits the path
    # (hand_segments_after_a_path_mtu_report_fit_it).
    _mutant('a path-MTU rewind forgets how far it had sent (B001)',
            '''        if(seqGt(connection->sndNxt, connection->sndMax)) {
            connection->sndMax = connection->sndNxt;
        }''', '''        (void)connection->sndMax;'''),
    _mutant('a path-MTU report leaves the segment size as it was',
            '        connection->mss = newMss;', '        (void)newMss;'),
    # The endings. FIN-WAIT-2 with the peer silent ends by its own limit, the link still up (the way out;
    # hand_fin_wait_2_with_the_peer_silent): B035 again, by the deadline and by the check. (The arm in onFinAcked
    # alone taken out is no mutant: the acknowledgement that brings FIN-WAIT-2 restarts the deadline right after it.)
    _mutant('FIN-WAIT-2 loses its deadline with every segment (B035)',
            '''        if(connection.state == TcpState::finWait2 && connection.used) {
            connection.timeWaitDeadline = now + Traits::tcpFinWait2;
        }''', '''        if(connection.state == TcpState::finWait2) { connection.timeWaitDeadline.clear(); }'''),
    _mutant("FIN-WAIT-2's deadline never ends a connection",
            '''                if(connection.timeWaitDeadline.reached(now)) {
                    ++host().stats.tcpFinWait2Timeouts;''',
            '''                if(connection.timeWaitDeadline.reached(now) && connection.state == TcpState::closed) {
                    ++host().stats.tcpFinWait2Timeouts;'''),
    # Nobody holds it and our side is done: gone after FIN-WAIT-2's limit whatever the peer sends
    # (hand_released_beside_a_peer_that_sends_on), and before that for a connection that finds no slot
    # (hand_a_full_table_beside_a_released_one).
    _mutant('FIN-WAIT-2: a peer that sends holds the slot behind a released handle',
            'if(connection.state == TcpState::finWait2 && connection.used) {',
            'if(connection.state == TcpState::finWait2) {'),
    _mutant('FIN-WAIT-2: the same at a device sizing',
            'if(connection.state == TcpState::finWait2 && connection.used) {',
            'if(connection.state == TcpState::finWait2) {', board=True),
    _mutant('a connection is refused beside one in FIN-WAIT-2 nobody holds',
            '                deserted = &connection;\n', ''),
    # A cooperative ending ends as both sides closed (hand_a_cooperative_ending_the_peer_closes_first).
    _mutant('LAST-ACK: the acknowledgement of our FIN closes nothing',
            '''        case TcpState::lastAck:
            connection.closeReason = TcpCloseReason::peerFin;
            toClosed(connection);''', '''        case TcpState::lastAck:
            connection.closeReason = TcpCloseReason::peerFin;'''),
    # The way out found two CLOSING connections that never ended (regressions closing_behind_a_shut_window,
    # closing_after_a_path_mtu_rewind): data probed for ever behind a shut window, and what a path-MTU report took back
    # sent by nothing. The second had two faults, each of which the repair of the other covers in a replay: nothing
    # sent it but the timer, and the timer had been stopped at SND.NXT. Both mutants live in test_icmp_path_mtu.py,
    # with CLOSING's FIN sent again after the rewind, which the timer covers too.
    _mutant('CLOSING is left out of the user timeout',
            '''            } else if(connection.state == TcpState::finWait1
                      || connection.state == TcpState::closing
                      || connection.state == TcpState::lastAck)''',
            '''            } else if(connection.state == TcpState::finWait1
                      || connection.state == TcpState::lastAck)'''),
    # TIME-WAIT's deadline (the way out; P14): a TIME-WAIT reached from FIN-WAIT-2 without one never ends.
    _mutant('TIME-WAIT is entered from FIN-WAIT-2 without its deadline',
            '''            connection.state            = TcpState::timeWait;
            connection.timeWaitDeadline = now + Traits::tcpTimeWait;
            stopRto(connection);''',
            '''            connection.state = TcpState::timeWait;
            connection.timeWaitDeadline.clear();
            stopRto(connection);'''),
    _mutant('TIME-WAIT is entered from CLOSING without its deadline',
            '''        case TcpState::closing:
            connection.state            = TcpState::timeWait;
            connection.timeWaitDeadline = now + Traits::tcpTimeWait;''',
            '''        case TcpState::closing:
            connection.state = TcpState::timeWait;
            connection.timeWaitDeadline.clear();'''),
]

MUTANTS += [
    # F-RTO's liveness (fuzz_tcp.cpp, ForwardRtoLiveness): step 2b's decision sends new data or falls back to the
    # repair, in the pass that took the acknowledgement (RFC 5682 section 3.1; Linux v6.12 tcp_xmit_recovery). Not
    # here: the fallback whose repair waits for the next pass - the fuzz link refuses frames for whole steps, so the
    # repair could never go where the new data could not (test_tcp_window_recovery kills it).
    _mutant('F-RTO 2b: new data that did not go leaves step 3 waiting',
            'if(forwardRtoProbes(connection)) { forwardRtoUnlessSent(connection, now); }', '', frto=True),
]

# The rules of the shapes with other peers (fuzz_tcp.cpp, Crowd), each reached by a seed of theirs (crowd_*).
MUTANTS += [
    # An edge offered is not drawn back.
    _shared('ring', 'an offered edge is drawn back',
            '        return std::max(offerableRoom(connection), promised);\n',
            '        return std::max(offerableRoom(connection), promised * 0);\n'),
    # Octets inside it are taken: room_the_arena_refuses is an input a run found for the first.
    _shared('ring', 'the ring promises a block grow() refuses',
            '            return std::max({grown, one, std::min(firstBlocks - held, left)});',
            '            return std::max(one, grown + std::min(firstBlocks - held, left));', file=_ARENA_RING),
    _shared('ring', 'kept packets take the last place of the queue',
            'length <= freeSpace() && count_ + 1 < Chunks;',
            'length <= freeSpace() && count_ < Chunks;', file=_RX_QUEUE),
    _shared('arena', 'a segment ahead of a hole is given up with packets free',
            'host.pool->availableFor(len) <= oooPoolReserve)',
            'host.pool->availableFor(len) <= 4 * oooPoolReserve)', file=_OOO),
    # An acknowledgement that is held goes within its bound, and one that says nothing new is not sent.
    _shared('ring', 'an acknowledgement held for a turn that does not come waits for its timer',
            '            return connection.ackDueAt.set() && !connection.ackDueAt.reached(now)\n',
            '            return false && connection.ackDueAt.set() && !connection.ackDueAt.reached(now)\n'),
    _shared('ring', 'a frame is kept free for good once two looks were late',
            'return at.set() && now <= at.at() + Traits::tcpDelayedAck;', 'return at.set();'),
    _shared('ring', 'an acknowledgement held for no turn waits on beside two that receive and one that is quiet',
            '&& partUsedUp(connection) && !takesTurns(connection) && !answers(connection);',
            '&& partUsedUp(connection) && !takesTurns(connection) && !answers(connection)\n'
            '                && !(receivers_ == 2 && std::ranges::any_of(conns, [this](Conn const& other) {\n'
            '                         return canReceive(other.state) && !other.ringTurn.counted\n'
            '                             && !partUsedUp(other);\n'
            '                     }));'),
    _shared('ring', 'the one held for the answer does not go when none comes',
            '                        if(connection.ackAfterPasses == 0) { sendAck(connection, now); }\n',
            ''),
    _shared('ring', 'an acknowledgement held for a turn has no timer',
            '''                        sendAck(connection, now);
                        return;
                    }
                } else {
                    connection.ackAfterPasses = 2;''',
            '''                        sendAck(connection, now);
                    }
                    return;
                } else {
                    connection.ackAfterPasses = 2;'''),
    _shared('ring', 'a turn whose room is gone is told all the same',
            '            if(connection.ringTurn.due && connection.rx.freeSpace() < fullSegment(connection)) {\n',
            '            if(false) {\n'),
    # No more is offered than the ring holds.
    _shared('ring', 'what the others were offered is not counted when a turn is given',
            '                return (promised + sent - 1) / sent * ringSegment;\n',
            '                return (promised + sent - 1) / sent * 0;\n'),
    # Every connection gets on beside the others, and the last has all.
    _shared('ring', 'one that used up its part has none once it was quiet',
            '                || (stopped(connection)\n',
            '                || (false && stopped(connection)\n'),
    _shared('ring', 'one whose application does not read keeps a part',
            '''                    && (connection.rx.empty()
                        || connection.rx.freeSpace() >= fullSegment(connection))));''',
            '                    ));'),
    _shared('ring', 'no turn is ever given',
            '            if(receivers_ == 0) { return; }\n            // In frames',
            '            if(true) { return; }\n            // In frames'),
    # The harness's own judgement: as long as the arena has no room for one more segment nobody is owed one.
    _shared('ring', 'the time without room in the arena counts like that with it',
            '(arenaShort() ? lasted.none : lasted.room) += by;',
            'lasted.room += by;', file='test/net_fuzz/fuzz_tcp.cpp', regressions=True),
    _shared('ring', 'the turns go to the one that had the last',
            'turnsSince(connection) > turnsSince(*next)',
            'turnsSince(connection) < turnsSince(*next)'),
    _shared('ring', "a part is counted in segments of the peer's own",
            'std::max<std::size_t>(1, even / ringSegment) * segment;',
            'std::max<std::size_t>(1, even / segment) * segment;'),
    _shared('ring', 'a turn told is a turn still',
            'std::exchange(connection.ringTurn.due, false)',
            'connection.ringTurn.due'),
    _shared('ring', 'a quiet one with a rest of its offer is not told',
            'partUsedUp(connection) && !receiving(connection, now)',
            'partUsedUp(connection) && !receiving(connection, now) && false'),
    # The block a connection of the service class has not taken yet (test_arena has it too).
    _shared('service', 'one of the pair is counted as one fewer owed',
            '            std::size_t const gone = owed + (ofPair ? own : 0);',
            '            std::size_t const gone = owed + (ofPair ? 0 : 0);', file='src/kvasir/Net/ArenaRing.hpp',
            regressions=True),
    # The acknowledgement of a pair that used the part up waits for the application's turn, not longer.
    _shared('ring_of_four', "an acknowledgement that waits for the answer waits for the delayed one's timer",
            '''silent_ == 0 && std::exchange(connection.sentSinceAckWaited, false));
''',
            '''silent_ == 0 && std::exchange(connection.sentSinceAckWaited, false));
                if(!atOnce) { return; }
'''),
    # Refused by the link, an acknowledgement is due with the next pass, and late once tcpDelayedAck went by.
    _shared('ring', 'an acknowledgement the link refused is owed no more',
            '''        } else if(!ok) {
            stillOwed(connection, flags, payload, now);''',
            '''        } else if(!ok && false) {
            stillOwed(connection, flags, payload, now);'''),
    _shared('arena', 'data is held back though all that is reported behind it fits',
            'ooo_.storable(connection, fresh.size(), connection.rx.freeSpace())',
            'ooo_.storable(connection, fresh.size(), std::min(connection.rx.freeSpace(), 2 * fresh.size()))'),
    # Every block of the arena is free or a connection's.
    _shared('arena', 'a ring that empties loses a block',
            '            arena_->release(blocks_[last]);\n',
            '            if(last != 0) { arena_->release(blocks_[last]); }\n', file=_ARENA_RING),
]

# The rules of the shapes behind a driver's staging ring (fuzz_tcp.cpp, Staging), each reached by a seed of theirs
# (hand_staged_*): what the full ring had no room for goes as a frame leaves, and what is in it stays as it is.
MUTANTS += [
    _shared('staging', 'a FIN the full ring had no room for is left to the timer',
            '''            connection.controlOwed = true;
        }
    }''',
            '''        }
    }'''),
    _shared('staging', 'an acknowledgement that tells of a loss gives its place to a newer one',
            'flags == tcp_flag::ack && !connection.ackImmediately',
            'flags == tcp_flag::ack'),
    _shared('staging', 'a keepalive probe takes the place of an acknowledgement',
            '''                                         && !seqLt(seq, connection.sndNxt),''',
            '                                         ,'),
    _shared('staging', 'the frame the driver has begun is replaced',
            'if(behind == 0 || behind >= count_) { return false; }',
            'if(behind >= count_) { return false; }', file=_STAGING_RING),
    _shared('staging', 'the older frame is freed, the newer one stays where it is as well',
            '''        --count_;
        return true;''',
            '        return true;', file=_STAGING_RING),
    _shared('staging', "the peer's FIN is not acknowledged later in TIME-WAIT",
            '''                } else {
                    sendDueAck(connection, now);
                }
                continue;''',
            '''                }
                continue;'''),
    _shared('queue', 'an acknowledgement owed goes only where something can still be received',
            '''            sendDueAck(connection, now);
            // The receive-side''',
            '''            if(sending || canReceive(connection.state)) { sendDueAck(connection, now); }
            // The receive-side'''),
    # The time to take data for lost comes and nothing is sent for it: an acknowledgement owed goes in that pass.
    _shared('queue', 'the time to take data for lost ends the pass, sent or not',
            'if(connection.probe.reorderAt.reached(now) && detectLossByTime(connection, now)) {',
            'if(connection.probe.reorderAt.reached(now) && (detectLossByTime(connection, now) || true)) {'),
    _shared('queue', 'the time to take a retransmission for lost ends the pass, sent or not',
            '                   && detectLostRetransmission(connection, now))\n',
            '                   && (detectLostRetransmission(connection, now) || true))\n'),
    _shared('queue', 'an acknowledgement is built for the full ring',
            '''        if(host().stagingFull()) {
            stillOwed(connection, tcp_flag::ack, 0, now);
            return false;
        }''',
            ''),
    _shared('queue', 'one not built for the full ring is not owed',
            '''            stillOwed(connection, tcp_flag::ack, 0, now);
            return false;''',
            '            return false;'),
    _shared('queue', "one frame leaves, and one SYN is answered a pass however many have",
            '''            sendSynAck(*first, now);
        }''',
            '''            sendSynAck(*first, now);
            return;
        }'''),
    _shared('queue', "the time to send a SYN-ACK again runs from the SYN",
            '''            first->rtoDeadline = now + first->rto;
''',
            ''),
    _shared('staging', "a new connection's first acknowledgement takes a frame its slot never staged",
            '''            if(host().staging != nullptr) { connection->stagedAck = host().staging->left(); }
''',
            '', regressions=True),
    _shared('staging', 'a FIN the driver refused though its ring has room goes again as the owed one does',
            '        if((flags & (tcp_flag::syn | tcp_flag::fin)) != 0 && host().stagingFull()) {',
            '''        if((flags & tcp_flag::fin) != 0
           || ((flags & (tcp_flag::syn | tcp_flag::fin)) != 0 && host().stagingFull())) {''', regressions=True),
    _shared('staging', 'the driver starts its chip again, and what waited stays in the ring',
            '''        std::size_t held = 0;
''',
            '''        std::size_t held = 0;
        if(count_ != 0) { return count_; }
''', file=_STAGING_RING),
    _shared('staging', 'an acknowledgement echoes an older time stamp than the one before it',
            'put32(connection.ts.haveRecent ? connection.ts.recent.value() : 0U);',
            '''put32(connection.ts.haveRecent ? connection.ts.recent.value()
                                                   - 2U * static_cast<std::uint32_t>(now.time_since_epoch().count())
                                               : 0U);''', file=_OPTIONS),
    _shared('queue', 'a SYN-ACK the driver refused goes again on the next pass',
            '''        if(fate == Dispatch::refused) { reportSynAckDropped(); }
''',
            '''        if(fate == Dispatch::refused) {
            reportSynAckDropped();
            half.rtoDeadline = now;
        }
'''),
    _shared('queue', 'our SYN is built on every pass while the ring is full',
            'if(connection.controlOwed && !host().stagingFull() && sendOwedControl(connection, now))',
            'if(connection.controlOwed && sendOwedControl(connection, now))'),
    _shared('queue', 'our SYN the full ring had no room for is left to the timer',
            '        if((flags & (tcp_flag::syn | tcp_flag::fin)) != 0 && host().stagingFull()) {',
            '        if((flags & tcp_flag::fin) != 0 && host().stagingFull()) {'),
    _shared('queue', 'the time to send our SYN again runs from when it found no room',
            '''        // With data in flight before the FIN the timer is the data's.
        if(connection.tx.size() == 0) {''',
            '        if(connection.tx.size() == 0 && !opening) {'),
    _shared('queue', 'the SYN-ACKs that wait go in the order of their places in the backlog',
            '(first == nullptr || half.openedAt < first->openedAt)',
            'first == nullptr'),
    _shared('staging', 'a SYN-ACK is built for the full ring',
            '''        if(half.synAckOwed) { return false; }
        Dispatch const fate''',
            '        Dispatch const fate', regressions=True),
]

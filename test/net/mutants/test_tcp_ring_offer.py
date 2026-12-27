"""Mutants the test `test_tcp_ring_offer` has to notice (tools/net_mutate.py).

Room offered again on a shared link receive ring counts for the round trip's timeout of RFC 6298 (2.3), at least
tcpDelayedAck, at most tcpReceivingFor, and tcpReceivingFor with no round trip measured (Tcp::offeredAgain): each
mutant moves one of those - no ceiling but the retransmission timer's, no floor, a short bound with no measurement. No
floor on a ring of two segments once all that was offered has come. And an acknowledgement held for a turn goes when
no more turns are taken (Tcp::heldForNoTurn): each mutant drops a condition of it, or the rule. The ring is
counted in frames (Tcp::ringSegment), and one offered less than a segment holds no part (Tcp::offeredAgain). A part
of less than two segments is a step of the window update. A turn holds the frames the peer's segments fill with it
(Tcp::largestSegment). A ring of two frames keeps one free after a late look and in a long pass with frames nobody was
offered room for (Tcp::noteLook), and what the last pass offered keeps its turn then.
"""

_TCP = 'src/kvasir/Net/Tcp.hpp'
_COMMAND = ['{build}/net/test_tcp_ring_offer']

_FOR = '''        return connection.rtt.timeout(smallRing ? Millis32{0} : Millis32{Traits::tcpDelayedAck},
                                      Traits::tcpReceivingFor,
                                      Traits::tcpReceivingFor);'''
_STANDS = 'return stood >= uses && stood >= uses + stagedBefore(now);'
_NO_TURN = '''            return connection.ackDueAt.set() && !connection.ackDueAt.reached(now)
                && partUsedUp(connection) && !takesTurns(connection) && !answers(connection);'''

_MESSAGE = '''if(turn.idle() && canReceive(connection.state) && receiving(connection, now))
                {
                    messages_'''
_WAITS = '''                atOnce = !(secondSegmentCame(connection) && partUsedUp(connection) && receivers_ > 1
                           && silent_ == 0 && std::exchange(connection.sentSinceAckWaited, false));'''
_SILENT = '''            if(!lately(connection.lastDataSent, now)) { ++silent_; }'''
_JOINS = '''            if(!std::exchange(connection.ringTurn.counted, true)) {
                countReceiver(connection, now);
            }'''

_STEP = 'std::min({std::size_t{2U} * connection.mss, buffer / 2, part});'

_BEHIND = '''= look_.betweenFrames
            ? ended - now > timeToRead(look_.segments, look_.frames - look_.segments)
            : now - lastPass > Traits::tcpLinkRxFills;'''
_TIME = 'std::max(fills, fills * segments + fills / 16 * others)'


def _mutant(name, new, old=_FOR, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_ring_offer',
            'command': _COMMAND}


MUTANTS = [
    _mutant('the bound has no ceiling but tcpRtoMax',
            _FOR.replace('Traits::tcpReceivingFor,', 'Traits::tcpRtoMax,')),
    _mutant('the bound has no floor', _FOR.replace(
        'smallRing ?', 'smallRing || true ?')),
    _mutant('no round trip measured: tcpDelayedAck',
            _FOR.replace('Traits::tcpReceivingFor);', 'Traits::tcpDelayedAck);')),
    _mutant('an offer has the floor of tcpDelayedAck on a ring of two',
            _FOR.replace('smallRing ?', 'smallRing && false ?')),
    _mutant('room offered again counts for tcpReceivingFor',
            'connection.receivingUntil = now + Traits::tcpReceivingFor;',
            'connection.receivingUntil = now + std::max(offerCountsFor(connection), offerFloor());'),
    _mutant('room offered again counts for tcpReceivingFor where it is told',
            'if(stopped(connection)) { connection.receivingUntil = now + Traits::tcpReceivingFor; }',
            'if(stopped(connection)) { offeredAgain(connection, now); }'),
    # testAnOfferWhoseRoomIsGoneRunsOut
    _mutant('an offer that nothing answers counts for good',
            '(true || turn.offeredAt.at() >= lastPass);', 'turn.offeredAt.at() >= lastPass;'),
    _mutant('a rest the peer has no segment for is an offer that stands',
            'if(partUsedUp(connection)) { offeredAgain(connection, now); }',
            'if(stopped(connection)) { offeredAgain(connection, now); }'),
    # Not in test_sim_shared_ring: its uploads in segments of 1228 octets do not tell the two apart.
    _mutant('a turn is one frame whatever the peer fills it with',
            'return connection.ringTurn.largest != 0xffffU', 'return connection.ringTurn.largest == 0'),
    _mutant('messages that follow each other use their offers',
            'judged = true;', 'judged = all || late || turn.used >= fullSegment(connection);'),
    _mutant('an offer that stands is one used', _STANDS.replace(
        'return', 'return false &&'), _STANDS),
    _mutant('one whose claim ran out within a pass is counted twice',
            'if(!turn.idle()) {\n                countReceiver(',
            'if(!turn.idle() && !std::exchange(turn.counted, true)) {\n                countReceiver('),
    _mutant('a rest that stood is not told beside turns',
            'turn.due = false && partUsedUp(connection)', 'turn.due = partUsedUp(connection)'),
    _mutant('a connection whose messages still fit is given a turn',
            '&& !connection.ringTurn.due && partUsedUp(connection)',
            '&& !connection.ringTurn.due && stopped(connection)'),
    _mutant('each of the quiet ones is offered the ring as if it were the only one',
            '(connection.ringTurn.idle() ? 1U : 0U);', '(connection.ringTurn.idle() ? idle_ : 0U);'),
    _mutant('only those that sent lately share the ring',
            'if(turn.idle() && receiving(connection, now)) { ++idle_; }',
            'if(turn.idle() && canReceive(connection.state)) { ++idle_; }'),
    _mutant('a message is kept free for as long as its connection is open',
            'if(turn.idle()) {\n                    messages_',
            _MESSAGE),
    _mutant('a message of one that has finished is kept free',
            'if(turn.idle() && receiving(connection, now)) {\n                    messages_',
            _MESSAGE),
    # testATurnHoldsTheFramesItsPeerFills: beside the turns of a ring of six frames two stay free (Tcp::turnReserve).
    # The uploads of test_sim_shared_ring do not tell one from two: it shows in one seed of many there.
    _mutant('one frame is kept free beside the turns, not two',
            '        return std::min(ringSegment,', '        return std::min(2 * ringSegment,'),
    _mutant('the messages leave a larger ring one turn',
            '1U * ringSegment', '(smallRing ? 1U : 2U) * ringSegment'),
    _mutant('a full segment without timestamps costs more than its frame',
            'messages_ += turn.largest;', 'messages_ += std::min<std::size_t>(turn.largest, ringSegment);'),
    _mutant('the rest of an unread queue is offered right after its octets',
            'turn.withheld = false && !turn.counted', 'turn.withheld = !turn.counted'),
    _mutant('the rest of an unread queue is never offered',
            '!turn.counted && turn.offeredAt.set();', '''!turn.counted && turn.offeredAt.set()
                             && now < turn.offeredAt.at() + Traits::tcpReceivingFor;'''),
    _mutant('one that is quiet keeps its part',
            '                    turn.stood += 0;',
            '                    ++turn.stood;'),
    _mutant('one that was quiet once has no part', 'return stood > 0;', 'return stood > 1;',
            'src/kvasir/Net/TcpConnection.hpp'),
    _mutant('one that lets its offers stand never has a part again',
            'if(!late && turn.stood == 0) { turn.stood = 0; }', 'if(!late) { turn.stood = 0; }'),
    _mutant('the message after a quiet time wipes that out',
            ': false;', ': turn.stood != 0;'),
    # Tcp::hasPart (testAnEmptyQueueShortOfRoomCounts). Not in test_sim_ring_segment: its four uploads beside
    # four downloads on a 10BASE-T1S segment do not find an empty queue short of a segment's room now.
    _mutant('an empty queue short of room has no part either',
            '''                    && (connection.rx.freeSpace() >= fullSegment(connection))));''',
            '''                    && (connection.rx.empty()
                        || connection.rx.freeSpace() >= fullSegment(connection))));'''),
    _mutant('the rests of offers hold nothing', 'others = used;',
            'others = used + std::min(rests, ring - std::min(ring, taken));'),
    _mutant('the rests of offers leave room for no turn', 'others = used + rests;',
            'others = used + std::min(rests, ring - std::min(ring, taken));'),
    _mutant('an acknowledgement held for a turn that does not come waits for its timer',
            _NO_TURN.replace('connection.ackDueAt.set()', 'false && connection.ackDueAt.set()'), _NO_TURN),
    _mutant('an acknowledgement held for a turn goes though the turn comes',
            _NO_TURN.replace('!takesTurns(connection)', '(true || takesTurns(connection))'), _NO_TURN),
    _mutant('nothing owed: the used-up part draws an acknowledgement every pass',
            _NO_TURN.replace('connection.ackDueAt.set()', '(true || connection.ackDueAt.set())'), _NO_TURN),
    _mutant('an acknowledgement with room left for a segment goes with the next pass',
            _NO_TURN.replace('partUsedUp(connection)', '(true || partUsedUp(connection))'), _NO_TURN),
    _mutant("an acknowledgement held for the application's answer goes ahead of it",
            _NO_TURN.replace('!answers(connection)', '(true || !answers(connection))'), _NO_TURN),
    # testThePartsSecondSegmentWaitsForTheAnswer
    _mutant('the second segment of a part of two is acknowledged ahead of the answer',
            '|| (secondSegmentCame(connection) && (true || atOnce))\n',
            '|| (secondSegmentCame(connection) && atOnce)\n'),
    _mutant('the second segment waits for an answer with room left for a third',
            _WAITS.replace(' && partUsedUp(connection)', ''), _WAITS),
    _mutant('every pair of a request waits for its answer',
            _WAITS.replace('std::exchange(connection.sentSinceAckWaited, false)',
                           'connection.sentSinceAckWaited'),
            _WAITS),
    _mutant('the second segment of the only one that receives waits, the ring empty meanwhile',
            _WAITS.replace(' && receivers_ > 1', ''), _WAITS),
    _mutant('the second segment waits beside one that only takes',
            _WAITS.replace('silent_ == 0 && ', ''), _WAITS),
    _mutant('one that answered once counts as one that answers for good',
            _SILENT.replace('!lately(connection.lastDataSent, now)', '!connection.lastDataSent.set()'), _SILENT),
    _mutant('one that joins since the pass counted is taken for one that answers',
            _JOINS.replace('countReceiver(connection, now)', '++receivers_'), _JOINS),
    _mutant("a part is counted in segments of the peer's own",
            'std::max<std::size_t>(1, even / segment) * segment;',
            'std::max<std::size_t>(1, even / ringSegment) * segment;'),
    _mutant("a frame of the ring is the traits' whole MSS",
            '= Traits::tcpMss - 0 * (Traits::tcpTimestamps ? timestampSpace : std::size_t{0});',
            '= Traits::tcpMss - (Traits::tcpTimestamps ? timestampSpace : std::size_t{0});'),
    _mutant("one whose part ran out since the pass counted it is counted again with its next octets",
            'if(!receiving(connection, now)) {', 'if(!std::exchange(connection.ringTurn.counted, true)) {'),
    _mutant('one offered less than a segment holds a part for a round trip',
            'if(false && !connection.rx.empty() && connection.rx.freeSpace() < fullSegment(connection)) {',
            'if(!connection.rx.empty() && connection.rx.freeSpace() < fullSegment(connection)) {'),
    _mutant('one offered less than a segment counts on for what came before',
            '''            return;
        }
        connection.receivingUntil = now + std::max(offer''', '''            connection.receivingUntil.clear();
            return;
        }
        connection.receivingUntil = now + std::max(offer'''),
    # testAnOfferIsNotJudgedBeforeTheRingWasRead: the simpler form. An offer looks a pass older than it is.
    _mutant('an offer is judged by its age before the ring was read after it',
            'turn.offeredAt.at() > std::max(lastPass, now);', 'turn.offeredAt.at() >= lastPass;'),
    # testOneThatReceivesNoMoreIsNoReceiver
    _mutant('one that receives no more counts for a pass more, its last offer being young',
            'bool const unanswered = !turn.idle()',
            'bool const unanswered = canReceive(connection.state) && !turn.idle()'),
    _mutant('a quiet one with a rest of its offer is not told',
            'partUsedUp(connection) && !receiving(connection, now) && false',
            'partUsedUp(connection) && !receiving(connection, now)'),
    _mutant('a part of one segment is announced only in steps of two',
            'std::min({std::size_t{2U} * connection.mss, buffer / 2});',
            _STEP),
    _mutant('a turn whose room is gone is told all the same',
            'if(false && connection.rx.freeSpace() < fullSegment(connection)) {',
            'if(connection.ringTurn.due && connection.rx.freeSpace() < fullSegment(connection)) {'),
    _mutant('a slot that was used is skipped before it is reset',
            'if(connection.state == TcpState::closed) {\n                    NET_DCHECK(',
            'if(connection.state == TcpState::closed && connection.pristine) {\n                    NET_DCHECK('),
    _mutant('turns are numbered in the order they are told',
            'connection.ringTurn.number = ++turnsGiven_;',
            'connection.ringTurn.number = connection.ringTurn.place;'),
    _mutant('the offer of one that lets them stand has no place',
            'if(false) { turn.place = ++turnsGiven_; }', 'if(turn.due) { turn.place = ++turnsGiven_; }'),
    _mutant('the parts promise the ring to its last frame',
            'if(false && part > segment', 'if(oneHasLess_ && part > segment'),
    _mutant('the same one has a frame less all the time',
            'nextHasLess_ = hasLess_ != nullptr ? hasLess_ : last;',
            'nextHasLess_ = before != nullptr ? before : last;'),
    _mutant('its whole part comes back before another has less',
            '&& &connection == nextHasLess_)', '&& (&connection == hasLess_ || &connection == nextHasLess_))'),
    _mutant('the next one has less after one offer',
            'toldLess_ < 1) { return; }', 'toldLess_ < 4) { return; }'),
    _mutant('one takes over while it holds its whole part',
            'if(false && (connection.rcvAdv - connection.rcvNxt) + segment > partAmong(receivers_, segment)) {',
            'if((connection.rcvAdv - connection.rcvNxt) + segment > partAmong(receivers_, segment)) {'),
    _mutant('one that no longer receives is the next to have less',
            'if(!oneHasLess_ || nextHasLess_ != nullptr) {',
            'if(!oneHasLess_ || (nextHasLess_ != nullptr && nextHasLess_->ringTurn.counted)) {'),
    _mutant('as many receivers as frames take turns though told not to',
            'turnsWhenFull = !smallRing;', 'turnsWhenFull = Traits::tcpLinkRxTurnsWhenFull && !smallRing;'),
    _mutant('where each has one frame, one has none',
            'if(oneHasLess_', 'if(oneHasLess_ && part > segment'),
    _mutant('as many receivers as frames take no turns',
            'std::max<std::size_t>(1, receivers_)', 'std::max<std::size_t>(1, receivers_ + (turnsWhenFull ? 1U : 0U))'),
    _mutant('a turn that was withdrawn has lost its place',
            """                used += more;
                next->ringTurn.number = next->ringTurn.place;
""", """                used += more;
"""),
    _mutant('a turn whose window update the driver refused is spent',
            '''        } else if(!ok) {
            if constexpr(sharesLinkRing) {
                if(std::exchange(connection.ringTurn.due, false)) {
                    connection.ringTurn.number = connection.ringTurn.place;
                }
            }
''', '''        } else if(!ok) {
'''),
    _mutant('a turn no window update was built for is spent, the staging ring full',
            '''            stillOwed(connection, tcp_flag::ack, 0, now);
            if constexpr(sharesLinkRing) {
                if(std::exchange(connection.ringTurn.due, false)) {
                    connection.ringTurn.number = connection.ringTurn.place;
                }
            }
''', '''            stillOwed(connection, tcp_flag::ack, 0, now);
'''),
    _mutant('an acknowledgement the driver refused is tried twice a pass',
            _NO_TURN.replace('!connection.ackDueAt.reached(now)',
                             '(true || !connection.ackDueAt.reached(now))'),
            _NO_TURN),
    _mutant('a late look is not noticed',
            'look_.leftUnread;', 'now - look_.ended > Traits::tcpLinkRxFills || look_.leftUnread;'),
    _mutant('every look is late', 'true',
            'now - look_.ended > Traits::tcpLinkRxFills || look_.leftUnread'),
    _mutant('the time between two looks is the whole pass',
            'now - lastPass > Traits::tcpLinkRxFills ||', 'now - look_.ended > Traits::tcpLinkRxFills ||'),
    _mutant('frames left unread are nothing to TCP', '> Traits::tcpLinkRxFills;',
            '> Traits::tcpLinkRxFills || look_.leftUnread;'),
    _mutant('one late look is enough',
            'if(true) {', 'if(lately(look_.behindAt, lastPass)) {'),
    _mutant('the second late look may come at any time', 'if(look_.behindAt.set()) {',
            'if(lately(look_.behindAt, lastPass)) {'),
    _mutant('the second late look is counted to this pass, not the one before',
            'if(lately(look_.behindAt, now)) {', 'if(lately(look_.behindAt, lastPass)) {'),
    _mutant('late once is late for good', '', 'look_.behindAt = now;'),
    _mutant('frames left unread once are left unread for good',
            '', 'look_.leftUnread = false;'),
    _mutant('segments crowd the ring as well', 'look_.frames > 0 && behind;',
            'look_.frames > look_.segments && behind;'),
    _mutant('a segment is not counted as one',
            '{ look_.segments += 0; }', '{ ++look_.segments; }'),
    _mutant('frames nobody was offered room for crowd a short pass',
            '= true;', _BEHIND),
    # testReadInTimeBetweenTheFramesOfAPass
    _mutant('a long pass is crowded, however often the driver looked',
            '= now - lastPass > Traits::tcpLinkRxFills;', _BEHIND),
    _mutant('no pass is crowded when the driver looks between two frames',
            '= now - lastPass > Traits::tcpLinkRxFills && !look_.betweenFrames;', _BEHIND),
    _mutant('a driver that does not look between two frames has the time for each segment',
            _BEHIND.replace('look_.betweenFrames', 'true', 1), _BEHIND),
    _mutant('the time to read is one ring, however many segments',
            'std::max(fills, fills * 0 * (segments + others))', _TIME),
    _mutant('a pass without a segment has no time',
            _TIME.replace('std::max(fills, ', '(std::chrono::microseconds{0} + '), _TIME),
    _mutant('the other frames have no time of their own',
            _TIME.replace('fills / 16 *', 'fills * 0 *'), _TIME),
    _mutant('another frame has the time of a segment',
            _TIME.replace('fills / 16', 'fills'), _TIME),
    _mutant('another frame has twice its time',
            _TIME.replace('fills / 16', 'fills / 8'), _TIME),
    _mutant('a segment has its own time alone', _TIME.replace(
        'fills * segments', 'fills / 2 * segments'), _TIME),
    _mutant('a segment has twice its time', _TIME.replace(
        'fills * segments', 'fills * 2 * segments'), _TIME),
    _mutant('frames nobody was offered room for are lost',
            'if(false) { messages_', 'if(lately(look_.crowdedAt, now)) { messages_'),
    _mutant('one late look is late for good',
            'return at.set() && now >= at.at();', 'return at.set() && now <= at.at() + Traits::tcpDelayedAck;'),
    _mutant('a frame is kept free for one that receives no more',
            'if(!turn.counted && !partUsedUp(connection)',
            'if(canReceive(connection.state) && !turn.counted && !partUsedUp(connection)'),
    _mutant('a frame is kept free for one that has its turn',
            '&& !partUsedUp(connection)', '&& !turn.counted && !partUsedUp(connection)'),
    _mutant('a frame is kept free for one that quite used up its part',
            '&& !turn.counted', '&& !turn.counted && !partUsedUp(connection)'),
    _mutant('an offer of the last pass does not hold its turn',
            'false', 'messages_ != 0 || lately(look_.lateAt, now)'),
    _mutant('an offer holds its turn only beside a frame kept free',
            'messages_ != 0', 'messages_ != 0 || lately(look_.lateAt, now)'),
    _mutant('an offer always holds its turn', 'true',
            'messages_ != 0 || lately(look_.lateAt, now)'),
    # testAShutWindowOpensToAnEmptyQueue, testTheStepIsHalfTheBuffer, testAProbeHeldBackHoldsNoWindowBack
    _mutant('the step is half the configured ring', _STEP.replace(
        'buffer / 2', 'std::max(buffer, Traits::tcpRxBytes) / 2'), _STEP),
    _mutant('the step is the whole buffer',
            _STEP.replace('buffer / 2', 'buffer'), _STEP),
    _mutant('the step is a quarter of the buffer',
            _STEP.replace('buffer / 2', 'buffer / 4'), _STEP),
    # testEveryRestIsToldOfAWholeSegment
    _mutant('a quiet one is told only of half a segment more',
            '&& ((room >> shift) << shift) >= fullSegment(connection)\n'
            '                && 2 * (room - (connection.rcvAdv - connection.rcvNxt)) >= fullSegment(connection);',
            '&& ((room >> shift) << shift) >= fullSegment(connection);'),
    _mutant('a quiet one is told only of an eighth of a segment more',
            '&& ((room >> shift) << shift) >= fullSegment(connection)\n'
            '                && 8 * (room - (connection.rcvAdv - connection.rcvNxt)) >= fullSegment(connection);',
            '&& ((room >> shift) << shift) >= fullSegment(connection);'),
    _mutant('a quiet one is told of room for less than a segment',
            '&& ((room >> shift) << shift) > connection.rcvAdv - connection.rcvNxt;',
            '&& ((room >> shift) << shift) >= fullSegment(connection);'),
]

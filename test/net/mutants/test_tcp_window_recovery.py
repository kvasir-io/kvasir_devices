"""Mutants the test `test_tcp_window_recovery` has to notice (tools/net_mutate.py)."""

_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_window_recovery',
            'command': ['{build}/net/test_tcp_window_recovery']}


MUTANTS = [
    # The answers to what went twice (RFC 6582 section 3.2, RFC 6675 section 2).
    _mutant('reports of what came twice are duplicates',
            'return std::ranges::all_of(std::span{segment.sack}',
            'return false && std::ranges::all_of(std::span{segment.sack}'),
    _mutant('after a repair any three duplicates are a loss',
            '        return connection.sndUna == connection.recover;', '        return false;'),
    _mutant('behind a loss after a repair the duplicates are answers to copies',
            '[&](auto const& block) {\n                    return segment.ack - block.right <= connection.sndWndMax;',
            '[&](auto const&) {\n                    return true;'),
    _mutant('blocks of nothing this end sent are reports of copies',
            'return segment.ack - block.right <= connection.sndWndMax;', 'return !seqGt(block.right, segment.ack);'),
    _mutant('without SACK no duplicate behind a repair counts any more',
            '        return connection.sndUna == connection.recover;', '        return true;'),
    _mutant('a fast recovery keeps the next one off',
            'if(!sackActive(connection)) { connection.recover = connection.sndUna - 1U; }', ''),
    _mutant('with SACK, too, any three duplicates behind a fast recovery are a loss',
            'if(!sackActive(connection)) { connection.recover = connection.sndUna - 1U; }',
            'connection.recover = connection.sndUna - 1U;'),
    _mutant('a timeout taken back keeps fast retransmit off',
            'connection.recover = connection.sndUna - 1U;   // fast', 'connection.recover = connection.sndUna;   // fast'),
    # A retransmission timeout.
    _mutant('a timeout repairs nothing but its first segment', 'connection.rtoRecovery = true;',
            'connection.rtoRecovery = false;'),
    _mutant('the repair knows no window', 'if(outSinceTimeout(connection) >= cwnd) { return false; }',
            'if(outSinceTimeout(connection) >= cwnd && false) { return false; }'),
    _mutant('the repair ignores what the peer holds', '''                        connection.repairNext = block.right;
                        continue;''', '''                        continue;'''),
    _mutant('the repair sends what the peer holds above it',
            'if(seqLt(block.left, end)) { end = block.left; }', ''),
    _mutant('the repair ignores the peer\'s window', '''            if(!seqGt(window, connection.repairNext)) { return false; }
''', ''),
    _mutant('the FIN is not repaired', 'connection.finSent && connection.repairNext == connection.finSeq',
            'false && connection.repairNext == connection.finSeq'),
    _mutant('our FIN alone is nobody\'s', '(connection.tx.size() != 0 || connection.rtoRecovery)',
            '(connection.tx.size() != 0)'),
    _mutant('duplicates during the repair start a fast retransmit', '''           && !connection.rtoRecovery && !reorderingDefers(connection))''',
            '''           && !reorderingDefers(connection))'''),
    _mutant('the repair never ends',
            'if(seqGeq(connection.sndUna, connection.recover)) { endTimeoutRepair(connection); }', ''),
    _mutant('new data does not wait for the repair',
            'if(!forwardRtoProbes(connection) && !repairAfterTimeout(connection, now)) { return; }',
            '(void)repairAfterTimeout(connection, now);'),
    # Proportional rate reduction.
    _mutant('PRR: the window falls at once',
            'if(flight > target) {', 'if(false) {'),
    _mutant('PRR: no bound on a burst of losses',
            'sendable = std::min(target - flight, sendable);', 'sendable = target - flight;'),
    _mutant('PRR: what is sent does not count',
            'sendable = due - state.out;', 'sendable = due;'),
    _mutant('PRR: new data does not count',
            'connection.recovery.out += static_cast<std::uint32_t>(seglen);', ''),
    _mutant('PRR: RecoverFS is the window at the end',
            'Congestion::flightSize(connection) - Sack::sackedBytes(connection) + newly + acked);',
            'connection.ssthresh + 0U * (newly + acked));'),
    # F-RTO.
    _mutant('F-RTO: the threshold is not given back',
            'connection.ssthresh = std::max(connection.ssthresh, connection.recovery.pipePrev);', ''),
    _mutant('F-RTO: the window is not given back',
            'connection.cwnd     = Congestion::flightSize(connection) + std::min(acked, initial);',
            'connection.cwnd     = connection.cwnd + 0U * std::min(acked, initial);'),
    _mutant('F-RTO: the repair goes on after the verdict', '''            endTimeoutRepair(connection);
            connection.recover = connection.sndUna - 1U;''', '''            connection.recover = connection.sndUna - 1U;'''),
    _mutant('F-RTO: a report beyond the flight is no loss',
            '            if(beyond || acked', '            if((beyond && false) || acked'),
    _mutant('F-RTO: a duplicate that reports nothing is no loss',
            '            if(beyond || acked + Sack::sackedBytes(connection) <= state.reported) {',
            '            if(beyond) {'),
    # What the peer had reported before the timeout (testWhatWasReportedBeforeTheTimeoutIsNoNews).
    _mutant('F-RTO 3b: what was reported before the timeout is news when it is reported again',
            '            if(beyond || acked + Sack::sackedBytes(connection) <= state.reported) {',
            '            if(beyond || (acked == 0 && state.sackedStep <= 0)) {'),
    _mutant('F-RTO 3b: a report from before the first of two timeouts is forgotten at the second',
            '                    if(!again) {\n                        state.pipePrev   = ',
            '                    state.reported = 0;\n                    if(!again) {\n'
            '                        state.pipePrev   = '),
    _mutant('F-RTO 3b: a report from before an earlier timeout, long repaired, still counts',
            '                        state.reported   = 0;\n', ''),
    _mutant('F-RTO 3b: how far the peer had reported is what it reported last before the second timeout',
            'if(seqGt(to, state.reportedTo)) { state.reportedTo = to; }', 'state.reportedTo = to;'),
    _mutant('F-RTO 3b: reported before the timeout and passed by the first acknowledgement still counts',
            '= std::max(std::min(state.reported, ahead), Sack::sackedBytes(connection));',
            '= std::max(std::max(state.reported, 0U * ahead), Sack::sackedBytes(connection));'),
    _mutant('F-RTO 3b: all the first acknowledgement passed is taken for reported',
            '= std::max(std::min(state.reported, ahead), Sack::sackedBytes(connection));',
            '= std::max(state.reported - std::min(state.reported, acked - effectiveMss(connection) + 0U * ahead),\n'
            '                             Sack::sackedBytes(connection));'),
    _mutant('F-RTO 3b: what the first acknowledgement reported is news when it is repeated',
            '= std::max(std::min(state.reported, ahead), Sack::sackedBytes(connection));',
            '= std::min(state.reported, ahead);'),
    _mutant('F-RTO: tried without new data',
            'if(connection.tx.size() <= flight || connection.sndWnd <= flight) { return false; }',
            'if(flight == 0) { return false; }'),
    # Each half: what sendData does not try, it does not take back either (testWithoutNewDataThereIsNoStepThree).
    _mutant('F-RTO: tried over a shut window',
            'if(connection.tx.size() <= flight || connection.sndWnd <= flight) { return false; }',
            'if(connection.tx.size() <= flight) { return false; }'),
    _mutant('F-RTO: tried with nothing more queued',
            'if(connection.tx.size() <= flight || connection.sndWnd <= flight) { return false; }',
            'if(connection.sndWnd <= flight) { return false; }'),
    _mutant('F-RTO: tried in a recovery', 'if(sackActive(connection) && !connection.fastRecovery\n                   && (again',
            'if(sackActive(connection)\n                   && (again'),
    _mutant('F-RTO: not tried again for the same segment',
            'bool const again = connection.rtoRecovery && state.forwardStep == 2;', 'bool const again = false;'),
    # Step 2b's new data refused by the driver (testNewDataThatCannotGoFallsBackToTheRepair).
    _mutant('F-RTO 2b: new data that did not go leaves step 3 waiting',
            'if(forwardRtoProbes(connection)) { forwardRtoUnlessSent(connection, now); }', ''),
    _mutant('F-RTO 2b: new data that did not go falls back, but the repair waits for the next pass',
            '        (void)repairAfterTimeout(connection, now);\n', '        (void)now;\n'),
    _mutant('F-RTO 2b: the fallback also where the new data went',
            'if(connection.sndNxt != connection.recover) { return; }', ''),
    _mutant('F-RTO: the second timeout\'s threshold',
            '                    if(!again) {\n                        state.pipePrev   = safeThreshold(connection);\n',
            '                    state.pipePrev = safeThreshold(connection) / 2U;\n                    if(!again) {\n'),
    # The margin over SRTT (testASteadyLongRoundTripLeavesRoomForADelayedAcknowledgement).
    {
        'name': 'on a steady long path the retransmission timeout is the round trip and nothing more',
        'file': 'src/kvasir/Net/TcpCongestion.hpp',
        'old': '''                                      Traits::tcpRtoStart,
                                      Traits::tcpRtoMin);''',
        'new': '''                                      Traits::tcpRtoStart);''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    # Duplicates.
    _mutant('a duplicate is not reported', '''              = seqGt(end, segment.seq) ? SackBlock{segment.seq, end} : SackBlock{};''',
            '''              = SackBlock{};'''),
    _mutant('a duplicate refused as wholly behind RCV.NXT is not reported',
            '        noteDuplicate(connection, segment);\n        if(!segment.data.empty()) {\n',
            '        if(!segment.data.empty()) {\n'),
    _mutant('a duplicate of parked data is not reported', '''                    connection.recovery.duplicate
                      = TcpSackBlock{twiceFrom, seq + static_cast<std::uint32_t>(twice)};''', '''''',
            'src/kvasir/Net/TcpOutOfOrder.hpp'),
    _mutant('a duplicate is reported for ever', '            connection.recovery.duplicate = SackBlock{};\n            if(',
            '            if('),
    _mutant('the block it lies in is not second',
            'if(whole != held.end()) { std::rotate(held.begin(), whole, whole + 1); }',
            'if(whole != held.end() && false) { std::rotate(held.begin(), whole, whole + 1); }'),
    _mutant('nothing is taken back', '            ++host().stats.tcpSpuriousRecoveries;',
            '            ++host().stats.tcpSpuriousRecoveries;\n            return;'),
    _mutant('one report of two takes it back', '''            if(length < state.undoOctets) {''',
            '''            if(false) {'''),
    _mutant('the network\'s duplicates count as ours',
            'state.undoOff = true;', ''),
    _mutant('what was sent again is not remembered',
            'if(ofRecovery && state.undo) { state.undoOctets += static_cast<std::uint32_t>(length); }', ''),
    # What waits for the neighbour (Dispatch::parked) is sent, at each sender on its own.
    {
        'name': 'a parked repair of the FIN is not sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                   && handedOn(
                     emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now)))''',
        'new': '''                   && Dispatch::sent == (
                     emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now)))''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    {
        'name': 'a parked repair of data is not sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!handedOn(emit(connection,
                              tcp_flag::ack | tcp_flag::psh,
                              connection.repairNext,''',
        'new': '''            if(Dispatch::sent != (emit(connection,
                              tcp_flag::ack | tcp_flag::psh,
                              connection.repairNext,''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    # SendAccount (HostEnvironment.hpp) in the board's sink: tcp_segments_sent against the data segments it took.
    {
        'name': 'the oldest segment resent and not counted as sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    ++host().stats.tcpSegmentsSent;   // "retransmits included"''',
        'new': '''''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    # SendAccount (HostEnvironment.hpp) in the board's sink: tcp_segments_sent against the data segments it took.
    {
        'name': 'a timeout repair not counted as sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpSegmentsSent;
            ++host().stats.tcpTimeoutRepairs;''',
        'new': '''            ++host().stats.tcpTimeoutRepairs;''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    # SendAccount (HostEnvironment.hpp) in the board's sink: tcp_segments_sent against the data segments it took.
    {
        'name': 'a timeout repair counted twice as sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpSegmentsSent;
            ++host().stats.tcpTimeoutRepairs;''',
        'new': '''            host().stats.tcpSegmentsSent += 2;
            ++host().stats.tcpTimeoutRepairs;''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    {
        'name': 'F-RTO: an acknowledgement of part of the repair is taken for step 2b',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(seqLt(connection.sndUna, connection.repairNext)) { return false; }''',
        'new': '''''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    {
        'name': 'F-RTO: a report beyond the flight with another window is ignored',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        } else if(Traits::tcpForwardRto && connection.rtoRecovery) {
            forwardRtoReported(connection, now);
        }''',
        'new': '''        }''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    {
        'name': 'F-RTO: any acknowledgement that is no duplicate counts as step 3',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.recovery.sackedStep > 0) { (void)forwardRtoAcked(connection, 0, now); }''',
        'new': '''            (void)forwardRtoAcked(connection, 0, now);''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    {
        'name': 'F-RTO: Nagle holds the new data of step 2b',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(full || inFlight == 0 || forwardRtoProbes(connection)) { return false; }''',
        'new': '''if(full || inFlight == 0) { return false; }''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    {
        'name': 'F-RTO: silly window avoidance holds the new data of step 2b',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(!full && !forwardRtoProbes(connection) && unsent > seglen) {''',
        'new': '''if(!full && unsent > seglen) {''',
        'target': 'test_tcp_window_recovery',
        'command': ['{build}/net/test_tcp_window_recovery'],
    },
    # The window's last fraction rounded up in a SACK recovery too, new data as well (RFC 6675 step (C) asks for a
    # whole segment's room: the engine's departure).
    _mutant('in a SACK recovery the window\'s last fraction buys nothing (step (C) as written)',
            'if(pathRoom > 0 && pathRoom < mss) { pathRoom = mss; }',
            'if(pathRoom > 0 && pathRoom < mss) { pathRoom = connection.fastRecovery ? 0U : mss; }'),
    # The loss window: one segment as it is sent (RFC 5681 sections 2 and 3.1).
    _mutant('the loss window is the offered segment size, options and all',
            '            connection.cwnd = effectiveMss(connection);\n            endRecovery(connection);',
            '            connection.cwnd = connection.mss;\n            endRecovery(connection);'),
    _mutant('F-RTO 3a: three segments of the offered size',
            'connection.cwnd = 3U * effectiveMss(connection);', 'connection.cwnd = 3U * connection.mss;'),
    _mutant('the window\'s floor is the offered segment size',
            'return std::max<std::uint32_t>(connection.cwnd, effectiveMss(connection));',
            'return std::max<std::uint32_t>(connection.cwnd, connection.mss);',
            file='src/kvasir/Net/TcpCongestion.hpp'),
    # What a repair overtook is further loss (RFC 9937 section 6.2), and a path-MTU report ends a recovery.
    _mutant('PRR: the acknowledgement that shows the flight lost is a SafeACK, the next one is none',
            '            if(Sack::overtaken(connection) && seqGt(connection.recover, end)) {\n'
            '                end = connection.recover;\n            }\n', ''),
    _mutant('a path-MTU report leaves a recovery standing',
            '        if(connection->fastRecovery) { endRecovery(*connection); }\n', ''),
    # What a timeout takes as lost with RACK (RFC 8985 section 6.3).
    _mutant('6.3: a timeout takes the whole flight as lost, however recently it left',
            'if constexpr(Traits::tcpLossProbe) { markLostOnTimeout(connection, now); }', ''),
    _mutant('6.3: the repair does not wait for what left recently',
            '            if(connection.probe.reorderAt.set()) { return false; }', ''),
    _mutant('6.3: what left recently is never taken as lost',
            '                if(rack.reorderAt.reached(now)) { rack.reorderAt.clear(); }', ''),
    _mutant('6.3: the wait outlives the repair',
            '        if constexpr(Traits::tcpLossProbe) { connection.probe.reorderAt.clear(); }', ''),
    _mutant('6.3: the reordering window is left out of the age',
            'auto const young = connection.rtt.smoothed() + reorderingWindow(connection);',
            'auto const young = connection.rtt.smoothed();'),
    # RFC 5681 equation (4) and the path-MTU rewind: segments as they are sent.
    _mutant('the threshold\'s floor is two segments of the offered size',
            '= std::max<std::uint32_t>(flightSize(connection) / 2, 2U * effectiveMss(connection));',
            '= std::max<std::uint32_t>(flightSize(connection) / 2, 2U * connection.mss);',
            file='src/kvasir/Net/TcpCongestion.hpp'),
    _mutant('a path-MTU rewind starts from a window of the new offered size',
            'connection->cwnd = effectiveMss(*connection);', 'connection->cwnd = connection->mss;'),
    # The hole at SND.UNA sent again in a SACK recovery restarts the retransmission timer (Linux v6.12
    # tcp_xmit_retransmit_queue, rtx_head).
    _mutant('the hole at SND.UNA sent again leaves the timer running',
            '            if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto; }\n', ''),
    _mutant('every hole sent again restarts the timer but the one at SND.UNA',
            'if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto; }',
            'if(start != connection.sndUna) { connection.rtoDeadline = now + connection.rto; }'),
    _mutant('a repair of the hole at SND.UNA the driver refused restarts the timer too', '''            {
                connection.repairOwed = true;
                return false;
            }
            ++host().stats.tcpSackRetransmits;''', '''            {
                if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto; }
                connection.repairOwed = true;
                return false;
            }
            ++host().stats.tcpSackRetransmits;'''),
    # testARepairTheDriverRefusedGoesWithTheNextPass.
    _mutant('a refused repair waits for the next acknowledgement or the timer',
            '            if(connection.repairOwed && !host().stagingFull()) { resumeRepair(connection, now); }\n', ''),
    _mutant('a refused repair of the hole at the front waits for room in the window',
            '            if((connection.sack.count != 0 || Sack::overtaken(connection))\n'
            '               && !seqGt(connection.sack.retxPtr, connection.sndUna)\n'
            '               && !retransmitNextHole(connection, now) && connection.repairOwed)\n            {\n                return;\n            }\n', ''),
    _mutant('without SACK a refused repair waits for the next acknowledgement or the timer',
            '                    connection.repairOwed = connection.fastRecovery;\n', ''),
    _mutant('a refused repair of the tail (rescue) waits for the timer',
            '                connection.repairOwed = true;\n                return 0;', '                return 0;'),
    _mutant('a refused repair of the tail (rescue) goes twice',
            '(connection.sack.count != 0 || Sack::overtaken(connection))\n               && !seqGt(', '(true)\n               && !seqGt('),
    _mutant('a repair refused once goes with every pass',
            'connection.repairOwed = false;   // refused once more: owed once more', ''),
]

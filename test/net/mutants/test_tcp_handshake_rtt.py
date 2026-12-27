"""Mutants the test `test_tcp_handshake_rtt` has to notice (tools/net_mutate.py): the handshake is the connection's
first RTT sample - from the SYN-ACK in SYN-SENT, from the third step in SYN-RECEIVED, by the echo or the clock, never
by the clock across a retransmission - unless a copy of the SYN or SYN-ACK waited behind neighbour resolution; and
RTTVAR grows at an eighth of the gain when the round trip fell. Each call site, state and branch on its own."""


def _mutant(name, file, old, new):
    return {
        'name': name,
        'file': f'src/kvasir/Net/{file}',
        'old': old,
        'new': new,
        'target': 'test_tcp_handshake_rtt',
        'command': ['{build}/net/test_tcp_handshake_rtt'],
    }


MUTANTS = [
    # Where the sample is taken.
    _mutant('connect() does not time the SYN', 'Tcp.hpp',
            '''        startRttTiming(*connection, connection->iss + 1U, now);
        ++connection->sndNxt;   // SYN consumes one sequence number''',
            '''        ++connection->sndNxt;   // SYN consumes one sequence number'''),
    _mutant('the SYN-ACK gives no sample in SYN-SENT', 'Tcp.hpp',
            '''            sampleHandshake(connection, segment, now);
            takeWindow(connection, segment.window);''',
            '''            takeWindow(connection, segment.window);'''),
    _mutant('the third step gives no sample in SYN-RECEIVED', 'Tcp.hpp',
            '''                sampleHandshake(connection, segment, now);
                takeWindow(connection, scaledWindow(connection, segment));''',
            '''                takeWindow(connection, scaledWindow(connection, segment));'''),
    _mutant('promote() does not time the SYN-ACK', 'Tcp.hpp',
            '''            connection->rttTiming = true;
            connection->rttSeq    = half.iss + 1U;''',
            '''            connection->rttTiming = false;
            connection->rttSeq    = half.iss + 1U;'''),
    _mutant('promote() times the SYN-ACK from the third step', 'Tcp.hpp',
            '''            connection->rttSentAt = half.lastSynAckAt();''',
            '''            connection->rttSentAt = now;'''),
    _mutant('promote() times a SYN-ACK sent again (Karn)', 'Tcp.hpp',
            '''        if(half.retries == 0 && !half.synAckRepeated) {
            connection->rttTiming = true;''',
            '''        if(!half.synAckRepeated) {
            connection->rttTiming = true;'''),
    _mutant('a simultaneous open times its SYN across the SYN|ACK (Karn)', 'Tcp.hpp',
            '''            connection.rttTiming = false;
            emit(connection, tcp_flag::syn | tcp_flag::ack, connection.iss, {}, now);''',
            '''            emit(connection, tcp_flag::syn | tcp_flag::ack, connection.iss, {}, now);'''),
    _mutant('the handshake is sampled by the clock only', 'Tcp.hpp',
            '''        if(!collectTimestampRtt(connection, segment, now)) { collectRttSample(connection, now); }
    }''',
            '''        (void)segment;
        collectRttSample(connection, now);
    }'''),
    _mutant('the handshake is sampled by the echo only', 'Tcp.hpp',
            '''        if(!collectTimestampRtt(connection, segment, now)) { collectRttSample(connection, now); }
    }''',
            '''        (void)collectTimestampRtt(connection, segment, now);
    }'''),

    # The guard: a SYN-ACK that waited for the neighbour.
    _mutant('the guard is not looked at', 'Tcp.hpp',
            '''        if(connection.handshakeParked || echoBeforeTheLastSyn(connection, segment)) {
            connection.rttTiming = false;''',
            '''        if(echoBeforeTheLastSyn(connection, segment)) {
            connection.rttTiming = false;'''),
    _mutant('the guard leaves the SYN timed for the first data echo', 'Tcp.hpp',
            '''        if(connection.handshakeParked || echoBeforeTheLastSyn(connection, segment)) {
            connection.rttTiming = false;
            return;''',
            '''        if(connection.handshakeParked || echoBeforeTheLastSyn(connection, segment)) {
            return;'''),
    _mutant('a simultaneous open\'s parked SYN-ACK does not set the guard', 'Tcp.hpp',
            '''        if(syn) { connection.handshakeParked = true; }''',
            ''''''),
    # Not 'a parked segment of any kind sets the guard' (`syn &&` dropped): the guard is read only in
    # sampleHandshake, and nothing but a SYN or SYN|ACK leaves before the handshake ends - the mutant is equivalent.
    _mutant('a parked SYN-ACK does not set the backlog\'s guard', 'Tcp.hpp',
            '''        if(fate == Dispatch::parked) { half.synAckParked = true; }''',
            ''''''),
    _mutant('promote() does not carry the backlog\'s guard', 'Tcp.hpp',
            '''        connection->handshakeParked = half.synAckParked;
''',
            ''''''),
    _mutant('a parked SYN-ACK is counted dropped', 'Tcp.hpp',
            '''        if(fate == Dispatch::refused) { reportSynAckDropped(); }''',
            '''        if(fate != Dispatch::sent) { reportSynAckDropped(); }'''),

    # A repeated SYN drew the SYN-ACK again (test_tcp_discards' repeat, merged with the handshake's sample): Karn.
    _mutant('a SYN-ACK a repeated SYN drew leaves the handshake timed by the clock', 'Tcp.hpp',
            '''                half.synAckRepeated = true;
''',
            ''''''),
    _mutant('promote() times the handshake whatever a repeated SYN drew', 'Tcp.hpp',
            '''        if(half.retries == 0 && !half.synAckRepeated) {''',
            '''        if(half.retries == 0) {'''),

    # A SYN sent again, the SYN-ACK echoing a copy before the last (a server that keeps the first SYN's TSval): no
    # sample (echoBeforeTheLastSyn; test_sim_addresses 'loss 20 %' seed 58 the class).
    _mutant('an echo of a SYN before the last is sampled', 'Tcp.hpp',
            '''        if(connection.handshakeParked || echoBeforeTheLastSyn(connection, segment)) {''',
            '''        if(connection.handshakeParked) {'''),
    _mutant('an echo of the last SYN is not sampled either', 'Tcp.hpp',
            '''            return seqLt(segment.tsEcr, lastCopy);''',
            '''            return seqLeq(segment.tsEcr, lastCopy);'''),
    _mutant('the last copy is taken for the first', 'Tcp.hpp',
            '''              = connection.rtoDeadline - std::chrono::milliseconds{connection.rto};''',
            '''              = connection.openedAt;'''),

    # RTTVAR when the round trip falls (Linux tcp_rtt_estimator).
    _mutant('RTTVAR is not damped when the round trip falls', 'RttEstimator.hpp',
            '''        if(fell && error > 0) { error /= 8; }
''',
            ''''''),
    _mutant('RTTVAR is damped when the round trip rises too', 'RttEstimator.hpp',
            '''        if(fell && error > 0) { error /= 8; }''',
            '''        if(error > 0) { error /= 8; }'''),
    _mutant('RTTVAR is damped as it shrinks too', 'RttEstimator.hpp',
            '''        if(fell && error > 0) { error /= 8; }''',
            '''        if(fell) { error /= 8; }'''),
    _mutant('RTTVAR is damped by a quarter', 'RttEstimator.hpp',
            '''        if(fell && error > 0) { error /= 8; }''',
            '''        if(fell && error > 0) { error /= 4; }'''),
    # RFC 6298 (5.7): a handshake that timed out starts its timeout at 3 s.
    _mutant('5.7: a SYN or SYN-ACK that timed out leaves the start value', 'Tcp.hpp',
            '''            if(connection.state == TcpState::synSent || connection.state == TcpState::synReceived) {
                connection.rtt.handshakeTimedOut();''',
            '''            if(false) {
                connection.rtt.handshakeTimedOut();'''),
    _mutant('5.7: a SYN that timed out leaves the start value', 'Tcp.hpp',
            '''            if(connection.state == TcpState::synSent || connection.state == TcpState::synReceived) {
                connection.rtt.handshakeTimedOut();''',
            '''            if(connection.state == TcpState::synReceived) {
                connection.rtt.handshakeTimedOut();'''),
    _mutant("5.7: a SYN-RECEIVED's own SYN-ACK that timed out leaves the start value", 'Tcp.hpp',
            '''            if(connection.state == TcpState::synSent || connection.state == TcpState::synReceived) {
                connection.rtt.handshakeTimedOut();''',
            '''            if(connection.state == TcpState::synSent) {
                connection.rtt.handshakeTimedOut();'''),
    _mutant("5.7: a backlog SYN-ACK that timed out leaves the start value", 'Tcp.hpp',
            '''        if(half.retries != 0) { connection->rtt.handshakeTimedOut(); }''',
            ''''''),
    _mutant('5.7: a SYN-ACK a repeated SYN drew counts as a timeout', 'Tcp.hpp',
            '''        if(half.retries != 0) { connection->rtt.handshakeTimedOut(); }''',
            '''        if(half.retries != 0 || half.synAckRepeated) { connection->rtt.handshakeTimedOut(); }'''),
    _mutant('5.7: the 3 s hold over a sample', 'RttEstimator.hpp',
            '''        if(!valid_) {
            return handshakeTimedOut_''',
            '''        if(!valid_ || handshakeTimedOut_) {
            return handshakeTimedOut_'''),
    _mutant('5.7: the timeout after a handshake that timed out is the start value', 'RttEstimator.hpp',
            '''    static constexpr Millis32 afterHandshakeTimeout{3000};''',
            '''    static constexpr Millis32 afterHandshakeTimeout{1000};'''),
]

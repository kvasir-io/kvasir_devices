"""Mutants the test `test_tcp_released_unread` has to notice (tools/net_mutate.py).

A connection the application lets go of (Tcp::release) with octets unread is reset, and one that gets new octets after
it - RFC 9293 section 3.6.1, SHLD-3 -, behind the answer when one is on the way (Tcp::processSynchronized). What is kept
of the receive queue meanwhile (TcpConnection::stopReading, queueReceived), and how long such a connection lives.
"""

_CONN = 'src/kvasir/Net/TcpConnection.hpp'
_QUEUE = 'src/kvasir/Net/HybridRxQueue.hpp'
_TCP = 'src/kvasir/Net/Tcp.hpp'

_LOST = """(canReceive(connection->state) || connection->state == TcpState::closeWait);"""
_NEW = """!segment.data.empty()
                             && seqGt(segment.seq + static_cast<std::uint32_t>(segment.data.size()),
                                      connection.rcvNxt);"""


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_released_unread',
            'command': ['{build}/net/test_tcp_released_unread']}


MUTANTS = [
    # Letting go.
    _mutant('let go with octets unread, it closes in order (the old code)',
            'connection->available() != 0 && !connection->abortRequested',
            'connection->available() > std::size_t{0xffffffffU} && !connection->abortRequested'),
    _mutant('the reset takes the answer with it',
            'if(lost && connection->tx.empty()) {', 'if(lost) {'),
    _mutant('with nothing on the way it waits for the FIN too',
            'if(lost && connection->tx.empty()) {', 'if(false) {'),
    _mutant('all read, it is reset too', 'connection->available() != 0 && !connection->abortRequested',
            '!connection->abortRequested'),
    _mutant('an abort the application asked for counts as this',
            'connection->available() != 0 && !connection->abortRequested', 'connection->available() != 0'),
    _mutant('not in CLOSE-WAIT', _LOST, 'canReceive(connection->state);'),
    _mutant('only while established', _LOST,
            _LOST.replace('canReceive(connection->state)', 'connection->state == TcpState::established')),
    _mutant('once both sides have sent their FIN as well',
            _LOST, 'connection->state != TcpState::closed;'),
    _mutant('the reset at once is not counted', """            ++host().stats.tcpUnreadResets;
            connection->abortRequested = true;""", """            connection->abortRequested = true;"""),
    _mutant('what was unread at that moment is forgotten',
            'connection->resetOwed = lost;', ''),
    # What comes after it.
    _mutant('octets after it draw no reset (the old code)',
            'if(unread) { connection.resetOwed = true; }', ''),
    _mutant('the reset does not wait for the FIN', 'if(connection.resetOwed && connection.state == TcpState::finWait2',
            'if(connection.resetOwed'),
    _mutant('a FIN with the acknowledgement of ours is reset',
            "\n               && (unread || (segment.flags & tcp_flag::fin) == 0))", ')'),
    _mutant('octets with a FIN are in order', '(unread || (segment.flags & tcp_flag::fin) == 0)',
            '(segment.flags & tcp_flag::fin) == 0'),
    _mutant('with the handle held after close() too', """        if(!connection.used) {
            bool const unread""", """        if(!connection.used || connection.closeRequested) {
            bool const unread"""),
    _mutant('octets that came before too', _NEW, '!segment.data.empty();'),
    _mutant('only octets at RCV.NXT', _NEW,
            '!segment.data.empty() && segment.seq == connection.rcvNxt;'),
    _mutant('not the octet of a zero-window probe', _NEW,
            'acceptance != Acceptance::acknowledgementOnly && ' + _NEW),
    _mutant('the peer is not told',
            'abort(connection, now, /*tellPeer=*/true, TcpCloseReason::userAbort);\n                return;',
            'abort(connection, now, /*tellPeer=*/false, TcpCloseReason::userAbort);\n                return;'),
    _mutant('the reset behind the answer is not counted', """                ++host().stats.tcpUnreadResets;
                abort(""", """                abort("""),
    # The queue meanwhile.
    _mutant('the queue stays until the slot is recycled (the old code)',
            '        if(connection->state != TcpState::closed) { connection->stopReading(); }\n', ''),
    _mutant('a segment that comes after it is kept in its packet',
            '|| fresh.empty() || !connection.used)', '|| fresh.empty())'),
    _mutant('one that comes after it is copied into the ring',
            'return used ? rx.push_back(octets) : rx.pass(octets.size());', 'return rx.push_back(octets);', _CONN),
    _mutant('one parked behind a hole is copied into the ring',
            '= connection.queueReceived(\n', '= connection.rx.push_back(\n', 'src/kvasir/Net/TcpOutOfOrder.hpp'),
    _mutant('what is passed over counts as copied',
            'if(connection.used) { ++host().stats.tcpRxSegmentsCopied; }', '++host().stats.tcpRxSegmentsCopied;'),
    # The window is an invitation again: for what was unread, for what comes after.
    _mutant('the room opens again as the queue goes', 'total_ = MaxBytes - room;',
            'total_ = std::min(total_, MaxBytes - room);', _QUEUE),
    _mutant('the octets stay counted, but the arena blocks given back open the room again',
            '''        std::size_t const room = freeSpace();
        clear();
        total_ = MaxBytes - room;''', '''        std::size_t const unread = total_;
        clear();
        total_ = unread;''', _QUEUE),
    _mutant('a closed slot keeps the room its last connection had',
            'if(connection->state != TcpState::closed) { connection->stopReading(); }', 'connection->stopReading();'),
    _mutant('what is passed over is not counted', '        total_ += std::min(octets, MaxBytes - total_);\n', '',
            _QUEUE),
    _mutant('what is passed over is bounded by the room for keeping it',
            '''        total_ += std::min(octets, MaxBytes - total_);
        return octets;''', '''        std::size_t const passed = std::min(octets, freeSpace());
        total_ += passed;
        return passed;''', _QUEUE),
    _mutant('close() gives the queue up, the handle still held',
            '''        closeRequested = true;
        finishReservations();''', '''        closeRequested = true;
        stopReading();
        finishReservations();''', _CONN),
    # How long it lives beside a peer that does not close.
    _mutant('FIN-WAIT-2: a peer that sends holds the slot behind a released handle (the old code)',
            'if(connection.state == TcpState::finWait2 && connection.used) {',
            'if(connection.state == TcpState::finWait2) {'),
    _mutant('FIN-WAIT-2: the wait runs from our FIN with the handle held too',
            'if(connection.state == TcpState::finWait2 && connection.used) {', 'if(false) {'),
    _mutant('octets nobody reads put the user timeout off (the old code)',
            'if(connection.used) { connection.lastProgress = now; }', 'connection.lastProgress = now;'),
    _mutant('octets are no progress with the handle held either',
            '            if(connection.used) { connection.lastProgress = now; }\n', ''),
    # A peer that answers no window probe is the keepalive's: the probe's octet, past SND.NXT, is not data in flight.
    {
        'name': 'the octet of a window probe holds the keepalive back',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''(!persisting(connection) && highestSent(connection) != connection.sndUna))''',
        'new': '''highestSent(connection) != connection.sndUna)''',
        'target': 'test_tcp_released_unread',
        'command': ['{build}/net/test_tcp_released_unread'],
    },
]

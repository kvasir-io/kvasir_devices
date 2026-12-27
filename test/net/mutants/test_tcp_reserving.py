"""Mutants the test `test_tcp_reserving` has to notice (tools/net_mutate.py).

Each gives a connection a reservation it has not taken - the rings of a slot never used start with one - or lets one of
the three places that ask (the third leg of our open, of the peer's, the service pass) ignore the cap or refuse a place;
or counts a connection that has taken none - an open in SYN-SENT or SYN-RECEIVED, or the one asking - or a handshake in
the listen backlog its peer keeps alive. Or keeps the reservation of a direction that has ended - the send ring's after
the application's close, the receive ring's after the peer's FIN, both after the handle is released - or gives a ring
of an ended direction one, or counts only the receive ring's reservation as a place, or lets an open released in its
handshake reserve for its send ring. Or lets the send ring grow past the peer's window, in send() or in what
sendSpace() says. Or lets a connection with both directions ended take a place, or refuses it to one with a direction
that goes on. Or gives one ring the other's number of blocks.
"""

_CONN = 'src/kvasir/Net/TcpConnection.hpp'
_TCP = 'src/kvasir/Net/Tcp.hpp'
_COMMAND = ['{build}/net/test_tcp_reserving']

_TX_RING = '''ArenaRing<Arena, Traits::tcpTxBytes, 0, Traits::tcpArenaFloor>'''
_RX_RING = '''ArenaRing<Arena, Traits::tcpRxBytes, 0, Traits::tcpArenaFloor, Traits::tcpArenaRxFirst>'''
_PASSIVE = '''                connection.portClass = classOfListener(connection.localPort);
                reserveAtOpening(connection);'''
_ACTIVE = '''            connection.state  = TcpState::established;
            reserveAtOpening(connection);'''
_RESTORE = '''                if(mayReserve() || yieldPlace(connection, now)) { connection.reserveBuffers(true); }'''
_ENDED = '''            if(!connection.sendsMore() && !connection.receivesMore()) { return; }'''
_IN_HAND = '''            return used && rx.reserved() + tx.reserved() != 0 && rx.blocksHeld() >= rx.reserved()
                && tx.blocksHeld() >= tx.reserved();'''
_HOLDS = '''                && (rx.reserved() != 0 || tx.reserved() != 0);'''
_FINISH = '''            if(!sendsMore()) { tx.setReserved(0); }
            if(!receivesMore()) { rx.setReserved(0); }'''
_CLOSE = '''        closeRequested = true;
        finishReservations();'''
_TAKE_FIN = '''        connection.peerClosed = true;
        connection.finishReservations();'''
_RELEASE = '''        connection->used = false;   // engine reclaims once fully closed
        // Nothing is read or written through it again: no reservation either, and nothing kept to be read. (A slot
        // that is closed was emptied by its reset above, and its next connection starts with all of the room.)
        connection->finishReservations();'''
_RECEIVES = '''    [[nodiscard]] bool receivesMore() const { return used && !peerClosed; }'''
_SENDS = '''    [[nodiscard]] bool sendsMore() const { return used && !closeRequested; }'''
_RESERVE = '''            tx.setReserved(place && sendsMore() ? Traits::tcpArenaReserved : 0);
            rx.setReserved(place && receivesMore() ? Traits::tcpArenaReservedRx : 0);'''
_GROWTH = '''    [[nodiscard]] std::size_t sendGrowth() const { return std::size_t{sndWnd} + Traits::tcpMss; }'''
_CAP = '''            return reserving < Traits::tcpArenaReservingConnections;'''
_COUNT = '''            std::size_t reserving = 0;
            for(auto const& connection : conns) {'''
# The handshake's timer after a SYN-ACK a repeated SYN drew (testAHandshakeKeptAliveTakesNoPlace).
_RESTART = '''                half.rtoDeadline    = now + half.rto;'''


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_reserving',
            'command': _COMMAND}


MUTANTS = [
    _mutant('the receive ring of a slot never used starts with a reservation',
            _RX_RING, _RX_RING.replace(', 0,', ', Traits::tcpArenaReserved,'), file=_CONN),
    _mutant('the send ring of a slot never used starts with a reservation',
            _TX_RING, _TX_RING.replace(', 0,', ', Traits::tcpArenaReserved,'), file=_CONN),
    _mutant('the third leg of the peer\'s open ignores the cap', _PASSIVE,
            _PASSIVE.replace('reserveAtOpening(connection)', 'connection.reserveBuffers(true)')),
    _mutant('the third leg of the peer\'s open refuses a place', _PASSIVE,
            _PASSIVE.replace('reserveAtOpening(connection)', 'connection.reserveBuffers(false)')),
    _mutant('the third leg of our open ignores the cap', _ACTIVE,
            _ACTIVE.replace('reserveAtOpening(connection)', 'connection.reserveBuffers(true)')),
    _mutant('the third leg of our open refuses a place', _ACTIVE,
            _ACTIVE.replace('reserveAtOpening(connection)', 'connection.reserveBuffers(false)')),
    _mutant('a connection without a reservation has nothing to claim', _IN_HAND,
            _IN_HAND.replace('rx.reserved() + tx.reserved() != 0', 'true'), file=_CONN),
    _mutant('a missing block of the receive ring is not claimed', _IN_HAND,
            _IN_HAND.replace('rx.blocksHeld() >= rx.reserved()', 'true'), file=_CONN),
    _mutant('a missing block of the send ring is not claimed', _IN_HAND,
            _IN_HAND.replace('tx.blocksHeld() >= tx.reserved()', 'true'), file=_CONN),
    _mutant('the service pass ignores the cap', _RESTORE,
            _RESTORE.replace('mayReserve()', 'true')),
    _mutant('the service pass refuses a place', _RESTORE,
            _RESTORE.replace('mayReserve()', 'false')),
    _mutant('an open in SYN-SENT counts among the reserving', _HOLDS,
            _HOLDS.replace('tx.reserved() != 0', 'tx.reserved() != 0 || state == TcpState::synSent'), file=_CONN),
    _mutant('a connection in SYN-RECEIVED counts among the reserving', _HOLDS,
            _HOLDS.replace('tx.reserved() != 0', 'tx.reserved() != 0 || state == TcpState::synReceived'), file=_CONN),
    _mutant('the connection asking counts itself (one place fewer)', _CAP,
            _CAP.replace('reserving <', 'reserving + 1 <')),
    # A handshake in the listen backlog, kept alive by its peer's repeated SYN: no connection, no place.
    _mutant('a handshake in the listen backlog counts among the reserving', _COUNT,
            _COUNT.replace('reserving = 0;', 'reserving = backlog.pending();')),
    _mutant("a SYN-ACK a repeated SYN drew leaves the handshake's timer where it was",
            _RESTART + '\n', ''),
    # A direction that has ended keeps no reservation (TcpConnection::finishReservations).
    _mutant('the send ring keeps its reservation after the close', _FINISH,
            _FINISH.replace('            if(!sendsMore()) { tx.setReserved(0); }\n', ''), file=_CONN),
    _mutant("the receive ring keeps its reservation after the peer's FIN", _FINISH,
            _FINISH.replace('\n            if(!receivesMore()) { rx.setReserved(0); }', ''), file=_CONN),
    _mutant('the close gives no reservation back', _CLOSE, _CLOSE.replace('\n        finishReservations();', ''),
            file=_CONN),
    _mutant("the peer's FIN gives no reservation back", _TAKE_FIN,
            _TAKE_FIN.replace('\n        connection.finishReservations();', '')),
    _mutant('a released connection keeps its reservations', _RELEASE,
            _RELEASE.replace('\n        connection->finishReservations();', '')),
    _mutant('a ring of an ended direction is given a reservation', _RESERVE,
            _RESERVE.replace('place && sendsMore()', 'place').replace(
                'place && receivesMore()', 'place'),
            file=_CONN),
    # Each ring its own number (TcpSizing::arenaReservedRxBlocksPerConn).
    _mutant("the receive ring is given the send ring's reservation", _RESERVE,
            _RESERVE.replace('tcpArenaReservedRx', 'tcpArenaReserved'), file=_CONN),
    _mutant("the send ring is given the receive ring's reservation", _RESERVE,
            _RESERVE.replace('tcpArenaReserved :', 'tcpArenaReservedRx :'), file=_CONN),
    # The peer's window bounds the send ring's growth (TcpConnection::sendGrowth).
    _mutant("the send ring grows past the peer's window", _GROWTH,
            _GROWTH.replace('Traits::tcpMss', 'Traits::tcpMss + Traits::tcpTxBytes'), file=_CONN),
    _mutant('no segment past the right edge', _GROWTH,
            _GROWTH.replace(' + Traits::tcpMss', ''), file=_CONN),
    _mutant("send() ignores the peer's window", '            return tx.push_back(data, sendGrowth());',
            '            return tx.push_back(data);', file=_CONN),
    _mutant("sendSpace() ignores the peer's window", '            return tx.freeSpace(sendGrowth());',
            '            return tx.freeSpace();', file=_CONN),
    # One that can hold no reservation asks for none (testWithBothDirectionsEndedNoPlaceIsTaken).
    _mutant('a connection with both directions ended takes a place',
            _ENDED + '\n', ''),
    _mutant('only one let go asks for no place', _ENDED,
            _ENDED.replace('!connection.sendsMore() && !connection.receivesMore()', '!connection.used')),
    _mutant('a closed connection that still receives takes no place', _ENDED,
            _ENDED.replace(' && !connection.receivesMore()', '')),
    _mutant("a connection that sends behind the peer's FIN takes no place", _ENDED,
            _ENDED.replace('!connection.sendsMore() && ', '')),
    _mutant("only the receive ring's reservation is a place", _HOLDS,
            _HOLDS.replace(' || tx.reserved() != 0', ''), file=_CONN),
    _mutant('a released connection still receives more', _RECEIVES,
            _RECEIVES.replace('used && ', ''), file=_CONN),
    # An open let go in its handshake and answered before the next service pass (testAnOpenLetGoInItsHandshake...).
    _mutant('a released connection still sends more', _SENDS,
            _SENDS.replace('used && ', ''), file=_CONN),
    # testOnlyTheFirstFlightIsCut
    _mutant('the handshake offers what the arena lends',
            'return kept && room != 0 ? offer : std::min(room, offer);',
            'return kept && room >= offer ? offer : std::min(room, offer);'),
    _mutant('every window offers the two segments of the handshake',
            '''                : offeredWindow(connection);''',
            '''                : std::max(offeredWindow(connection),
                           handshakeRoom(connection.rx.freeSpace(), fullSegment(connection)));'''),
]

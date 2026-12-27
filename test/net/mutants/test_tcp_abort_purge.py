"""Mutants the test `test_tcp_abort_purge` has to notice (tools/net_mutate.py).

Each takes away one part of what an aborted connection gives back (TcpConnection::abortBuffers, called from
Tcp::abort), or changes what a connection that cannot send reports. (An orderly close gives its reservations back as
its directions end, TcpConnection::finishReservations: test_tcp_reserving's mutants.)
"""

_CONN = 'src/kvasir/Net/TcpConnection.hpp'
_TCP = 'src/kvasir/Net/Tcp.hpp'
_COMMAND = ['{build}/net/test_tcp_abort_purge']
_SPACE = '''        if(!open()) { return 0; }
        if constexpr(Traits::tcpSharedArena) {
            return tx.freeSpace(sendGrowth());'''


def _mutant(name, old, new, file=_CONN):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_abort_purge',
            'command': _COMMAND}


MUTANTS = [
    _mutant('an aborted connection keeps its rings as they are (the old code)',
            '''        connection.abortBuffers();
        connection.abortedFlag = true;''', '''        connection.abortedFlag = true;''', file=_TCP),
    # The blocks of a closed connection go back twice over when its slot is recycled: releaseBuffers() and the rings'
    # clear() - their reservations are gone by then - each enough alone (either one taken out is an equivalent mutant);
    # with both gone for the receive ring the slot keeps the blocks of octets nobody read.
    _mutant('a recycled slot keeps its receive blocks',
            '''        releaseBuffers();
        static_cast<State&>(*this) = State{};
        tx.clear();
        rx.clear();''', '''        if constexpr(Traits::tcpSharedArena) { tx.releaseAll(); }
        static_cast<State&>(*this) = State{};
        tx.clear();'''),
    _mutant('the send queue is kept',
            '''        }
        tx.clear();
    }''', '''        }
    }'''),
    _mutant('the send ring keeps its reserved block',
            '''            tx.setReserved(0);
            rx.setReserved(0);''', '''            rx.setReserved(0);'''),
    _mutant('the receive ring keeps its reservation, and the connection its place among the reserving ones',
            '''            tx.setReserved(0);
            rx.setReserved(0);''', '''            tx.setReserved(0);'''),
    _mutant('sendSpace() reports the room the arena could lend a connection that cannot send', _SPACE,
            _SPACE.replace('        if(!open()) { return 0; }\n', '')),
    _mutant('sendSpace() reports room from close() on until the FIN is out', _SPACE,
            _SPACE.replace('if(!open())', 'if(state != TcpState::established && state != TcpState::closeWait)')),
    # FIN-WAIT-1, CLOSING and LAST-ACK hold the data before our FIN (Tcp::maybeSendFin sends it behind the last data).
    _mutant('no purge from the states after a close',
            '''        connection.abortBuffers();
        connection.abortedFlag = true;''', '''        if(connection.state != TcpState::finWait1 && connection.state != TcpState::closing
           && connection.state != TcpState::lastAck)
        {
            connection.abortBuffers();
        }
        connection.abortedFlag = true;''', file=_TCP),
    # testFinWait1. Not a mutant of test_link_cycle: its peers' round trip leaves the retransmission timer at its
    # minimum, and the retransmission limit gives the slots back before the user timeout does.
    _mutant('no user timeout while the FIN is out',
            '''                if(!withinUserTimeout(connection, now)) { continue; }
            }
''', '''            }
''', file=_TCP),
]

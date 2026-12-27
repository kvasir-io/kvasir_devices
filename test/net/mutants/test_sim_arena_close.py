"""Mutants the test `test_sim_arena_close` has to notice (tools/net_mutate.py).

Room offered again to a connection that had used up its part of the link's receive ring counts, until its octets
come, for a round trip's timeout (Tcp::offeredAgain): with the retransmission timer's floor, or that of tcpDelayedAck
once all that was offered has come, an upload beside connections that send a segment now and then is slowed again. (For
how long exactly, and an acknowledgement held for a turn that does not come: test_tcp_ring_offer. Those connections let
their offers stand and hold no turn, Tcp::noteOctets, so the upload here does not tell.) Or a connection whose
application reads nothing keeps its part while it waits for a turn it is never given. Or a receive ring may take one
block of 1 KiB from the floor, less than a segment, and an upload beside three connections whose application reads
nothing is slowed again - or it may take the rest of a segment, but rings that filled up before the upload came left no
block for it; or the echo service's send ring grows past the peer's closed window, and holds the arena an upload beside
it needs.
"""

_TCP = 'src/kvasir/Net/Tcp.hpp'
_CONN = 'src/kvasir/Net/TcpConnection.hpp'
_RING = 'src/kvasir/Net/ArenaRing.hpp'
_COMMAND = ['{build}/net/test_sim_arena_close']

_FLOOR = 'smallRing ? Millis32{0} : Millis32{Traits::tcpDelayedAck}'
_UNREAD = '''                    && (connection.rx.empty()
                        || connection.rx.freeSpace() >= fullSegment(connection))));'''


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_sim_arena_close',
            'command': _COMMAND}


MUTANTS = [
    _mutant("the bound has the retransmission timer's floor",
            _FLOOR, 'Traits::tcpRtoMin'),
    # theUnreadHaveNoPart: one whose application reads nothing waits for a turn it is never given.
    _mutant('a connection whose application reads nothing still has a part', _UNREAD,
            '''                    && true));'''),
    # theUnreadLeaveTheUploadASegment: a receive ring that backs no segment.
    _mutant('a receive ring takes one block from the floor',
            '''    using RxStorage = std::conditional_t<
      Traits::tcpSharedArena,
      ArenaRing<Arena, Traits::tcpRxBytes, 0, Traits::tcpArenaFloor, Traits::tcpArenaRxFirst>,''',
            '''    using RxStorage = std::conditional_t<
      Traits::tcpSharedArena,
      ArenaRing<Arena, Traits::tcpRxBytes, 0, Traits::tcpArenaFloor, 1>,''', file=_CONN),
    # The same with the unread ones there first: what their rings leave is the upload's reservation. (Where a
    # grown ring and a small one stop above the floor is test_arena's: here the reservation is owed, and that alone
    # carries the upload.)
    _mutant('a ring grows into what is owed to the next connection',
            'own + lendable(spare > gone ? spare - gone : 0, held + own);',
            'own + lendable(spare > gone * 0 ? spare : 0, held + own);', file=_RING),
    # theEchoWhosePeerStopsReadingIsBounded: the echo service queues through sendView (pipe).
    _mutant("sendView() ignores the peer's window",
            '''            return WriteView{*this, tx.writable(sendGrowth())};''',
            '''            return WriteView{*this, tx.writable()};''', file=_CONN),
]

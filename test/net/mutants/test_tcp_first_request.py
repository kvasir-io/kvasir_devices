"""Mutants the test `test_tcp_first_request` has to notice (tools/net_mutate.py).

The third step of a handshake asks the arena for no block (Tcp::promote), and the first segment of an empty receive
queue the ring has no room for stays in the frame it came in (HybridRxQueue::canKeepFirst, Tcp::tryKeepSegment).
"""

_QUEUE = 'src/kvasir/Net/HybridRxQueue.hpp'
_TCP = 'src/kvasir/Net/Tcp.hpp'

_FIRST = 'return count_ == 0 && length > ring_.freeSpace() && length <= MaxBytes;'


def _mutant(name, old, new, file=_TCP, target='test_tcp_first_request'):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': target,
            'command': [f'{{build}}/net/{target}']}


MUTANTS = [
    _mutant('the third step asks for a pair again (the old code)',
            'Conn*           connection = alloc(now, which == PortClass::service);',
            'Conn* connection = arenaTakesOneMore(which, now) ? alloc(now, true) : nullptr;'),
    _mutant('the first request is dropped for want of a block (the old code)', _FIRST,
            'return count_ > Chunks && length > ring_.freeSpace() && length <= MaxBytes;', _QUEUE),
    _mutant('any segment is held, as long as there are chunks', _FIRST,
            'return count_ + 1 < Chunks && length > ring_.freeSpace() && length <= MaxBytes;', _QUEUE),
    _mutant('a first segment is held though there is room to copy it', _FIRST,
            'return count_ == 0 && length <= MaxBytes;', _QUEUE),
    _mutant('one that fills a hole is held in front of reported data', """
                        && ooo_.rightmostSackEdge(connection) == connection.rcvNxt;""", ';'),
    _mutant('a held one takes the frames of the others', """        if(host().pool != nullptr
           &&""", """        if(host().pool != nullptr && !first
           &&"""),
    _mutant('the lease goes with the frames of the others', """        if(host().pool != nullptr
           &&""", """        if(host().pool != nullptr && !first
           &&""", target='test_udp_pool'),
    _mutant('a held one is offered room for as much again', 'if(!canNoteRing()) { return 0; }\n        std::size_t const budget',
            'if(!canNoteRing()) { return 0; }\n        if(count_ == 1 && ring_.freeSpace() == 0) { return MaxBytes - total_; }\n'
            '        std::size_t const budget', _QUEUE),
]

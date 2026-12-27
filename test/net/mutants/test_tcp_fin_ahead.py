"""Mutants the test `test_tcp_fin_ahead` has to notice (tools/net_mutate.py)."""

_OOO = 'src/kvasir/Net/TcpOutOfOrder.hpp'
_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, old, new, file=_OOO):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_fin_ahead',
            'command': ['{build}/net/test_tcp_fin_ahead']}


MUTANTS = [
    _mutant('a FIN ahead of a hole is kept with no block',
            '                ooo_.keepFin(connection, finSeq);\n', '', file=_TCP),
    _mutant('a FIN is kept with a block that ends short of it',
            'if(block.owner == &connection && block.seq + block.len == at) { block.fin = true; }',
            'if(block.owner == &connection && seqLeq(block.seq + block.len, at)) { block.fin = true; }'),
    _mutant('a reused slot keeps the FIN of the block before',
            '        slot->fin  = false;\n', ''),
    _mutant('the drain does not report the FIN it delivered',
            '                    drained.fin = block.fin;\n', ''),
    _mutant('the drain goes on behind the FIN',
            '                    if(drained.fin) { return drained; }\n', ''),
    _mutant('a FIN whose data came again without it is dropped with the stale block',
            '                    bool const finDue = block.fin && block.seq + block.len == connection.rcvNxt;',
            '                    bool const finDue = false;'),
    _mutant('the FIN the data phase drained is not taken',
            '            heldBack        = drained.heldBack || heldBack;\n            if(drained.fin) { takeFin(connection, now); }\n',
            '            heldBack        = drained.heldBack || heldBack;\n', file=_TCP),
    _mutant('the FIN the service drain delivered is not taken',
            '                    if(drained.fin) { takeFin(connection, now); }\n                    if(connection.rcvNxt != beforeDrain) {\n',
            '                    if(connection.rcvNxt != beforeDrain) {\n', file=_TCP),
    _mutant('what is parked right behind an in-order FIN is drained first',
            '= (segment.flags & tcp_flag::fin) != 0 && connection.rcvNxt == segEnd;',
            '= false && connection.rcvNxt == segEnd;', file=_TCP),
    _mutant('what is parked behind the FIN is kept',
            '        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));\n',
            '', file=_TCP),
    _mutant('a block delivered already counts as behind the FIN',
            '                if(seqGt(block.seq + block.len, connection.rcvNxt)) { ++released; }',
            '                ++released;'),
    _mutant('what is parked behind the FIN is counted with RCV.NXT past it',
            '        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));\n'
            '        connection.rcvNxt += 1;\n',
            '        connection.rcvNxt += 1;\n'
            '        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));\n',
            file=_TCP),
    # RFC 5681 section 3.2: a FIN alone ahead of a hole is a segment out of order, owed one immediate duplicate ACK.
    _mutant('a FIN alone ahead of a hole draws no acknowledgement',
            '                ooo_.keepFin(connection, finSeq);\n                return true;\n',
            '                ooo_.keepFin(connection, finSeq);\n                return false;\n', file=_TCP),
    _mutant('a FIN ahead of a hole draws two acknowledgements',
            '                ooo_.keepFin(connection, finSeq);\n                return true;\n',
            '                ooo_.keepFin(connection, finSeq);\n                sendAck(connection, now);\n'
            '                return true;\n', file=_TCP),
]

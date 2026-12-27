"""Mutants the test `test_tcp_gap_ack` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'data that fills a gap in part waits for the delay',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.rcvNxt != beforeDrain || drained.covered
               || (drained.parked && !sharesLinkRing))
            {''',
        'new': '''            if(connection.rcvNxt != beforeDrain || drained.covered)
            {''',
        'target': 'test_tcp_gap_ack',
        'command': ['{build}/net/test_tcp_gap_ack'],
    },
    {
        'name': 'the drain does not say that data is still parked',
        'file': 'src/kvasir/Net/TcpOutOfOrder.hpp',
        'old': '''                if(seqGt(block.seq, connection.rcvNxt)) {   // still a hole before it
                    drained.parked = true;
                    continue;''',
        'new': '''                if(seqGt(block.seq, connection.rcvNxt)) {   // still a hole before it
                    continue;''',
        'target': 'test_tcp_gap_ack',
        'command': ['{build}/net/test_tcp_gap_ack'],
    },
    {
        'name': 'a segment that carries the parked data closes the hole without an acknowledgement at once',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.rcvNxt != beforeDrain || drained.covered
               || (drained.parked && !sharesLinkRing))
            {''',
        'new': '''            if(connection.rcvNxt != beforeDrain
               || (drained.parked && !sharesLinkRing))
            {''',
        'target': 'test_tcp_gap_ack',
        'command': ['{build}/net/test_tcp_gap_ack'],
    },
]

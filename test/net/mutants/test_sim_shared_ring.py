"""Mutants of the link's receive ring shared among the connections (TcpSizing::linkRxBytes)."""

MUTANTS = [
    {
        'name': 'every connection is offered the whole ring',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''ringForReceivers() / std::max<std::size_t>(1, receivers);''',
        'new': '''ringForReceivers() + 0 * receivers;''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'connections that send nothing keep their part',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        return connection.receivingUntil.set() && !connection.receivingUntil.reached(now);''',
        'new': '''        static_cast<void>(now);
        return connection.receivingUntil.set();''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'the acknowledgement waits though the part is used up',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                connection.ackAfterPasses = 2;''',
        'new': '',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a window update offers what the queue holds',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''std::size_t const  room       = std::min(space, part);''',
        'new': '''std::size_t const  room       = connection.rx.freeSpace();''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': "segments carry the queue's window",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': ''': offeredWindow(connection);''',
        'new': ''': receiveWindow(connection);''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'handshakes under way do not count',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''partAmong(receivers_ + opening, segment)''',
        'new': '''partAmong(receivers_ + 0 * opening, segment)''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a connection that receives has no part',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!segment.data.empty()) { noteOctets(connection, now, segment.data.size()); }
''',
        'new': '''''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a part smaller than a segment',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        return std::max<std::size_t>(1, even / ringSegment) * segment;''',
        'new': '''        return even + 0 * segment;''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a connection whose window is shut is forgotten',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                || (stopped(connection)''',
        'new': '''                || (false''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a window that opens again does not count',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(stopped(connection)) { offeredAgain(connection, now); }''',
        'new': '',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a SYN-ACK offers one segment where eight receive',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            return 2 * segment;''',
        'new': '''            return segment;''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'more receivers than segments are offered one each all the same',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''(turnsWhenFull ? 1U : 0U))
                 < ringSegment;''',
        'new': '''(turnsWhenFull ? 1U : 0U))
                 < 0 * ringSegment;''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'what is still offered leaves the turns as many',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''(leftOf(connection) > segment ? rests : used) += held(connection, segment);''',
        'new': '''(leftOf(connection) > segment ? rests : used) += 0 * held(connection, segment);''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a turn told is a turn still',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': 'std::exchange(connection.ringTurn.due, false)',
        'new': 'connection.ringTurn.due',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'the turns go to the first slot that waits',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''|| turnsSince(connection) > turnsSince(*next))''',
        'new': '''|| (turnsSince(connection) > turnsSince(*next) && next == &connection))''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'no room is kept free for the probes and first flights of those that wait',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        return std::min(2 * ringSegment,''',
        'new': '''        return std::min(0 * ringSegment,''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'an acknowledgement for a used-up part goes at once, ahead of the answer',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                connection.ackAfterPasses = 2;''',
        'new': '''                sendAck(connection, now);
                return;''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'an acknowledgement held goes in the pass that brought the segment',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                connection.ackAfterPasses = 2;''',
        'new': '''                connection.ackAfterPasses = 1;''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'an acknowledgement held waits for the delayed one',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    if(connection.ackAfterPasses != 0) {
                        --connection.ackAfterPasses;
                        if(connection.ackAfterPasses == 0) { sendAck(connection, now); }
                    }''',
        'new': '''                    if(connection.ackAfterPasses != 0) {
                        --connection.ackAfterPasses;
                    }''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'an acknowledgement that went along is sent again',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection.ackAfterPasses = 0;
''',
        'new': '',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a burst of SYNs takes over the handshakes under way',
        'file': 'src/kvasir/Net/TcpBacklog.hpp',
        'old': '''now - oldest->lastSynAckAt() < kept)''',
        'new': '''now - oldest->lastSynAckAt() < kept - kept)''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'a turn is given past the ring',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(others != 0 && others + taken > ring) {''',
        'new': '''if(others != 0 && others + taken > ring + 2 * more) {''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        # onASegment: the T1S echo's pairs, both segments of its window acknowledged with the answers only.
        'name': 'two segments with timestamps are not two full ones',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''connection.unackedBytes + 2U * dataOptionBytes(connection) >= 2U * connection.mss''',
        'new': '''connection.unackedBytes >= 2U * connection.mss''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'every part of two segments is acknowledged one by one',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if constexpr(smallRing) {
            std::size_t const segment = fullSegment(connection);
''',
        'new': '''        if constexpr(sharesLinkRing) {
            std::size_t const segment = fullSegment(connection);
''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'on a larger ring a rest of the offer counts no longer than an offer',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '(smallRing && !all && !turn.idle()',
        'new': '(!all && !turn.idle()',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    {
        'name': 'one echo of four is acknowledged ahead of its answers',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''&& silent_ == 0 && std::exchange(''',
        'new': '''&& silent_ == 0 && &connection != conns.data() && std::exchange(''',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
    # onlyWholeFirstFlightsWaitForATimer: what is lost while eight uploads open is repaired without a timer.
    {
        'name': 'no loss probe goes: the end of a flight waits for the timer',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(connection.probe.at.reached(now) && sendLossProbe(connection, now)) { continue; }''',
        'new': '',
        'target': 'test_sim_shared_ring',
        'command': ['{build}/net/test_sim_shared_ring'],
    },
]

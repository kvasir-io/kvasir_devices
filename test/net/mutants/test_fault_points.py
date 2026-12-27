"""Mutants the test `test_fault_points` has to notice (tools/net_mutate.py)."""

_OOO = 'src/kvasir/Net/TcpOutOfOrder.hpp'
_FAULTS = 'src/kvasir/Net/FaultInjection.hpp'


def _mutant(name, file, old, new):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_fault_points',
            'command': ['{build}/net/test_fault_points']}


MUTANTS = [
    # B034: the eviction gave its victim's packet back before the replacement was allocated; when the allocation
    # failed the slot kept its owner, sequence and length with no packet, and was reported in the SACK option.
    _mutant('the eviction frees its victim before the replacement is in hand', _OOO,
            '''        auto packet = host.pool->allocate(len);
        if(!packet) {
            ++host.stats.tcpOutOfOrderDropped;''',
            '''        if(slot->owner != nullptr) { slot->data = Packet<Traits>{}; }
        auto packet = host.pool->allocate(len);
        if(!packet) {
            ++host.stats.tcpOutOfOrderDropped;'''),
    # The injector's count of places and its k-th firing.
    _mutant('a consultation that lets the fault pass still fires', _FAULTS,
            '''            --after;
            return false;''',
            '''            --after;'''),
    _mutant('only a consultation with shots left is counted', _FAULTS,
            '''        ++consulted;
        if(remaining == 0) { return false; }''',
            '''        if(remaining == 0) { return false; }
        ++consulted;'''),
    _mutant('a fault letting consultations pass reads as armed', _FAULTS,
            'return Enabled && kind == wanted && remaining > 0 && after == 0;',
            'return Enabled && kind == wanted && remaining > 0;'),
    _mutant('arming again keeps the old count of places', _FAULTS,
            '''        after     = skip;
        consulted = 0;''',
            '''        after     = skip;'''),
    # What a refusal leaves behind.
    _mutant('a refused arena block still lengthens the ring', 'src/kvasir/Net/ArenaRing.hpp',
            '''        if(block == Arena::invalid) { return false; }''',
            ''''''),
    _mutant('a refused data segment is still sent as far as the connection knows', 'src/kvasir/Net/Tcp.hpp',
            '''            if(!handedOn(fate)) {
                ++host().stats.tcpSendBackpressure;
                break;
            }''',
            '''            if(!handedOn(fate)) { ++host().stats.tcpSendBackpressure; }'''),
    # Found by this test: a pure acknowledgement the pool had no packet for returned before it was marked owed, and
    # nothing sent it again until the peer did (Tcp::stillOwed).
    _mutant('a pure acknowledgement the pool refused is not owed again', 'src/kvasir/Net/Tcp.hpp',
            '''        ++host().stats.tcpSegmentsRefused;
        stillOwed(connection, flags, payload, now);
        return Dispatch::refused;''',
            '''        ++host().stats.tcpSegmentsRefused;
        (void)connection;
        (void)flags;
        (void)payload;
        (void)now;
        return Dispatch::refused;'''),
    # A refusal the table counts as full takes nothing from it.
    _mutant('a refused arena block is taken from the slab all the same', 'src/kvasir/Net/BufferArena.hpp',
            '''        if(freeCount_ == 0 || FaultInjectorT<Faults>::instance().fire(FaultKind::tableFull)) {
            return invalid;
        }
        auto const block = free_[--freeCount_];''',
            '''        if(freeCount_ == 0) { return invalid; }
        auto const block = free_[--freeCount_];
        if(FaultInjectorT<Faults>::instance().fire(FaultKind::tableFull)) { return invalid; }'''),
    # A refused pure acknowledgement is owed now, not when a delay that was running runs out.
    _mutant('a refused pure acknowledgement waits for a delay that was running', 'src/kvasir/Net/Tcp.hpp',
            '''            if constexpr(Traits::tcpDelayedAck.count() != 0) { connection.ackDueAt = now; }
        }''',
            '''            if constexpr(Traits::tcpDelayedAck.count() != 0) {
                if(connection.ackDueAt == time_point{}) { connection.ackDueAt = now; }
            }
        }'''),
    # stage_overflow: the frame a staging ring refused (TcpLossBoard's ring of one slot).
    _mutant('a pure acknowledgement the staging ring refused is not owed again', 'src/kvasir/Net/Tcp.hpp',
            '''        } else if(!ok) {
            stillOwed(connection, flags, payload, now);
        }
        return fate;''',
            '''        }
        return fate;'''),
    _mutant('a frame the staging ring refused counts as sent', 'test/net/TcpLossBoard.hpp',
            '''            if(!staging.push(std::move(frame))) { return false; }''',
            '''            if(!staging.push(std::move(frame))) { return true; }'''),
    # The oracle's allowance for RFC 5681 section 4.2: a refused segment of the peer's is a loss, and every part of its
    # gap filled is acknowledged at once. Without it the immediate acknowledgement of a part filled reads as a cost of
    # the refusal (8 against 6, the connection with SACK).
    _mutant('oracle: a part of a gap filled counts as a refusal\'s cost', 'test/net/test_fault_points.cpp',
            'if(advances && !segment.blocks.empty() && holeReported) { ++out.gapAcks; }',
            'if(advances && !segment.blocks.empty() && holeReported && peerFin) { ++out.gapAcks; }'),
    # The oracle's account of window updates (RFC 9293 section 3.8.6.2.2): a peer that has less than a segment left is
    # told of the next one, and whether that travels alone or on a data segment depends on what was refused. Counted
    # as a refusal's cost it is one too many; one that is not due fails by itself.
    _mutant('oracle: a window update counts as a refusal\'s cost', 'test/net/test_fault_points.cpp',
            'return run.pureAcks - run.gapAcks - run.windowUpdates;',
            'return run.pureAcks - run.gapAcks;'),
    _mutant('a window update goes out for any increase', 'src/kvasir/Net/Tcp.hpp',
            '&& ((room > advertised && (room - advertised) >= step) || turnToTell(connection)',
            '&& (room > advertised || turnToTell(connection)'),
    # Not here: a refused segment recording the window it would have offered. With Tcp::stillOwed a refused pure
    # acknowledgement - a window update among them - is sent again at the next pass whatever was recorded, and a
    # refused data segment is sent again with the window it then has: this scenario cannot tell them apart.
]

# The log gate per case (test/net/shims/uc_log/uc_log.hpp): a refusal of one kind says only its own line. Allowed for
# the whole program, both lines passed whichever refusal said them.
MUTANTS += [
    _mutant('a refused SYN-ACK says the pool is full too', 'src/kvasir/Net/Tcp.hpp',
            '''        ++host().stats.tcpSynAckDropped;
        NET_LOG_W("tcp: SYN-ACK could not be sent (link backpressure)");''',
            '''        ++host().stats.tcpSynAckDropped;
        reportPoolFull();
        NET_LOG_W("tcp: SYN-ACK could not be sent (link backpressure)");'''),
]

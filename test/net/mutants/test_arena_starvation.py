"""Mutants test_arena_starvation.cpp has to notice (tools/net_mutate.py --target test_arena_starvation).

A connection established while the arena is held is counted (tcp_opened_short), and one that opened with room is not.
And what is reserved for connections to come, no ring grows into (ResolvedTraits::tcpArenaPromised). A connection there
is no block for waits in the backlog or is refused (Tcp::arenaTakesOneMore, sendOwedSynAcks), and a pair is the service
class's (BufferArena::keepPair).
"""

_TCP = 'src/kvasir/Net/Tcp.hpp'
_TRAITS = 'src/kvasir/Net/NetTraits.hpp'
_PROMISED = '= tcpArenaFloor == 0 ? 0 : tcpArenaReservations;'
_LAST = '            return spare >= arena_.owed() + arena_.kept() + 2;'
_ANSWERS = '(!half.synAckUnsent || letsIn(half)))'
_SLOT = 'if(!wayIn && arena_.keepsPair() && slotsToHave() < 2) {'
_SILENT = 'if(wayIn && connection.portClass == PortClass::service'
_DOUBT = '&& connection.retries >= doubtRetries\n               && (silent'
_RING = 'src/kvasir/Net/ArenaRing.hpp'
_TIME = 'if(half.active && half.synAckUnsent && now >= half.rtoDeadline) {'
_COMMAND = ['{build}/net/test_arena_starvation']
_SHORT = 'if(connection.rx.freeSpace() < std::min(fullSegment(connection), Traits::tcpRxBytes)) {'


def _mutant(name, new, old=_SHORT, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_arena_starvation',
            'command': _COMMAND}


MUTANTS = [
    _mutant('a connection that opened short is not counted', 'if(false) {'),
    _mutant('every connection counts as opened short', 'if(true) {'),
    _mutant('nothing is promised', '= 0;', old=_PROMISED, file=_TRAITS),
    _mutant('one ring of each reserving connection is promised its blocks',
            _PROMISED.replace(';', ' / 2;'), old=_PROMISED, file=_TRAITS),
    _mutant('one reserving connection less is promised its blocks',
            _PROMISED.replace(
                ';', ' - tcpArenaReserved - tcpArenaReservedRx;'),
            old=_PROMISED, file=_TRAITS),
    _mutant('a connection past the places is let in whatever is there',
            '            return true;', old=_LAST),
    _mutant('one past the places is let in for the pair of the service class',
            '            return spare >= arena_.owed() + 2;', old=_LAST),
    _mutant('one past the places is let in for a single block',
            '            return spare >= arena_.owed() + arena_.kept() + 1;', old=_LAST),
    _mutant('a connection a place is free for is refused', '                if(mayReserve() && spare > 99) {',
            old='                if(mayReserve()) {'),
    _mutant('the service class is refused its own pair',
            '            if(which == PortClass::service && arena_.kept() == 3) {',
            old='            if(which == PortClass::service && arena_.kept() == 2) {'),
    _mutant('nothing is kept for the service class', '                    if(false) { arena_.keepPair(); }',
            old='                    if(which == PortClass::service) { arena_.keepPair(); }'),
    _mutant('a pair is kept where no service port listens', '                    arena_.keepPair();',
            old='                    if(which == PortClass::service) { arena_.keepPair(); }'),
    _mutant('a pass does not ask for the pair', '                } else if(false) {   // none: one of them holds the pair',
            old='                } else if(arena_.kept() != 0) {   // none: one of them holds the pair'),
    _mutant('no service connection takes the pair', '                connection.topUpBuffers();',
            old='                connection.reservePair();'),
    _mutant('no slot is kept', _SLOT.replace('< 2', '< 1'), old=_SLOT),
    _mutant('two slots are kept', _SLOT.replace('< 2', '< 3'), old=_SLOT),
    _mutant('the slot is kept from the service class too',
            _SLOT.replace('!wayIn && ', ''), old=_SLOT),
    _mutant('the slot is kept with no port of the class',
            _SLOT.replace('arena_.keepsPair() && ', ''), old=_SLOT),
    _mutant('the slot is kept while the pair is free only', _SLOT.replace('arena_.keepsPair()', 'arena_.kept() != 0'),
            old=_SLOT),
    _mutant('an open of our own of the class takes the slot', 'alloc(now, which == PortClass::service);\n        if(connection == nullptr) { return nullptr; }',
            old='alloc(now, false);\n        if(connection == nullptr) { return nullptr; }'),
    _mutant('a silent service connection gives way to nobody', 'if(false && connection.portClass == PortClass::service',
            old=_SILENT),
    _mutant('it gives way to any client',
            'if(connection.portClass == PortClass::service', old=_SILENT),
    _mutant('one of the others gives way as well', 'if(wayIn', old=_SILENT),
    _mutant('it gives way before its peer is in doubt',
            '&& (silent', old=_DOUBT),
    _mutant('of two it is the one heard of last', '|| connection.lastHeard > silent->lastHeard',
            old='|| connection.lastHeard < silent->lastHeard'),
    _mutant('that it gave way is not counted', '',
            old='            ++host().stats.tcpSilentRecycled;\n'),
    _mutant('a slot in TIME-WAIT is none to have', '(!Traits::tcpTimeWaitGivesWay && connection.state == TcpState::timeWait)',
            old='(Traits::tcpTimeWaitGivesWay && connection.state == TcpState::timeWait)'),
    _mutant('a service client is told what any other is',
            'Rx::PairGoes::nowhere', old='Rx::PairGoes::toIt'),
    _mutant('one behind a service handshake is told what it alone would be', 'ofService(other) && other.remotePort == 0;',
            old='ofService(other);'),
    _mutant('one not answered yet counts as before it', 'other.active\n                                && ofService(other)',
            old='other.active && !other.synAckUnsent\n                                && ofService(other)'),
    _mutant('it counts as before itself', 'other.active && !other.synAckUnsent',
            old='&other != &half && other.active && !other.synAckUnsent'),
    _mutant('a second one is told what the first is', 'if(true) {',
            old='if(std::ranges::none_of(conns, &Conn::holdsPair)) {'),
    _mutant('its window leaves the block to send with out',
            'arena.owed() + 1;', old='arena.owed() + 2;', file=_RING),
    _mutant('its window counts a block too many',
            'arena.owed() + 3;', old='arena.owed() + 2;', file=_RING),
    _mutant('its SYN is answered',
            '(!half.synAckUnsent || letsIn(half) || true))', old=_ANSWERS),
    _mutant('the bulk class answers for the service class',
            '? (service = bulk) : bulk;', old='? service : bulk;'),
    _mutant('the last that waits is answered first', '(first == nullptr || half.openedAt > first->openedAt)',
            old='(first == nullptr || half.openedAt < first->openedAt)'),
    _mutant('a SYN waits for ever', _TIME.replace(
        'now >= half.rtoDeadline', 'false'), old=_TIME),
    _mutant('a SYN waits for one pass', _TIME.replace(
        'now >= half.rtoDeadline', 'true'), old=_TIME),
    _mutant('a SYN that waited in vain is not counted', _TIME + '\n                ++host().stats.tcpSynsBacklogFull;',
            old=_TIME + '\n                ++host().stats.tcpArenaRefused;'),
    _mutant('a SYN again waits beside the first', '            waiting->active = true;',
            old='            waiting->active = false;'),
    _mutant('a SYN again changes nothing', 'half != nullptr)',
            old='half != nullptr && (!half->synAckUnsent || (segment.flags & tcp_flag::rst) != 0))'),
    _mutant('SYNs that wait keep out who has a pair', '(now - oldest->lastSynAckAt() < kept)) {',
            old='(!oldest->synAckUnsent && now - oldest->lastSynAckAt() < kept)) {',
            file='src/kvasir/Net/TcpBacklog.hpp'),
    _mutant('a ring that holds some grows before one that waits', '        if(held + own == 0 && spare <= 4 + owed + arena.kept()) { return 0; }',
            old='        if(held + own == 0 && spare <= owed + arena.kept()) { return 0; }',
            file='src/kvasir/Net/ArenaRing.hpp'),
]

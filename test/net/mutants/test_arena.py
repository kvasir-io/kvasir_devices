"""Mutants the test `test_arena` has to notice (tools/net_mutate.py)."""


def _mutant(name, old, new, file='src/kvasir/Net/ArenaRing.hpp'):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_arena',
            'command': ['{build}/net/test_arena']}


_RULE = '            return std::max({grown, one, std::min(firstBlocks - held, left)});'
_GROWN = '    static constexpr std::size_t grownFloor  = Floor == 0 ? 0 : Floor + FirstBlocks - 1;'
_SMALL = '            std::size_t const small = held < grownBlocks ? std::min(above, grownBlocks - held) : 0;'
_LEFT = '            std::size_t const left = spare > newcomerBlocks ? spare - newcomerBlocks : 0;'
_ABOVE = '            std::size_t const above = spare > starvationFloor ? spare - starvationFloor : 0;'
_UNTIL = ('        return std::min(maxBlocks,\n'
          '                        std::max(nblocks_, (head_ + reach + blockBytes - 1) / blockBytes));')

_ONE = ('            if(spare > starvationFloor) { return spare - starvationFloor; }\n'
        '            return held == 0 && spare != 0 ? 1 : 0;')

_LENT = '            return own + lendable(spare > gone ? spare - gone : 0, held + own);'
_GONE = '            std::size_t const gone = owed + (ofPair ? own : 0);'
_WAITS = '            if(held + own == 0 && spare <= owed + arena.kept()) { return 0; }'
_TOLD = '        tellArena(before, reservedHeld());\n'
_TAKEN = '        ++nblocks_;\n' + _TOLD
_GIVEN = '        --nblocks_;\n' + _TOLD

MUTANTS = [
    # A first take of one block (the send ring's, and the receive ring's where a block holds a segment).
    _mutant('a ring holding nothing is promised its first block on top', _ONE,
            '            if(held == 0) { return spare == 0 ? 0 : 1 + (spare > starvationFloor ? spare - starvationFloor'
            ' : 0); }\n'
            '            return spare > starvationFloor ? spare - starvationFloor : 0;'),
    # Here spare <= floor, so the condition never holds.
    _mutant('a ring holding nothing may not take a block under the floor',
            '            return held == 0 && spare != 0 ? 1 : 0;',
            '            return held == 0 && spare > starvationFloor ? 1 : 0;'),
    _mutant('the floor is not kept',
            '{ return spare - starvationFloor; }', '{ return spare; }'),
    # A first take of a segment (ResolvedTraits::tcpArenaRxFirst).
    _mutant('a ring holding less than its first take is promised it on top', _RULE,
            '            return std::max(one, grown + std::min(firstBlocks - held, left));'),
    _mutant('a ring holding less than its first take may not take it under the floor', _RULE,
            '            return std::max({grown, one, left > spare ? left : 0});'),
    _mutant('an empty ring may not take the last blocks', _RULE,
            '            return std::max({grown, one > spare ? one : 0, std::min(firstBlocks - held, left)});'),
    _mutant('the floor is not kept beside a first take', _ABOVE,
            '            std::size_t const above = spare > starvationFloor ? spare : 0;'),
    _mutant('a ring holding part of its first take takes the floor to the last block', _LEFT,
            '            std::size_t const left = spare > newcomerBlocks * 0 ? spare : 0;'),
    _mutant('the last two blocks are three', _LEFT,
            '            std::size_t const left = spare > newcomerBlocks + 1 ? spare - newcomerBlocks - 1 : 0;'),
    _mutant('a ring holding part of its first take may not complete it',
            '            if(held >= firstBlocks) { return grown; }',
            '            if(held >= firstBlocks || held != 0) { return grown; }'),
    # A ring holding two first takes leaves the rest of one above the floor.
    _mutant('a grown ring takes the floor down to the newcomer blocks and the reservation', _GROWN,
            '    static constexpr std::size_t grownFloor  = Floor;'),
    _mutant('a ring stops above the floor where there is none', _GROWN,
            '    static constexpr std::size_t grownFloor  = Floor + FirstBlocks - 1;'),
    _mutant('every ring stops above the floor', _SMALL,
            '            std::size_t const small = held < grownBlocks * 0 ? std::min(above, grownBlocks - held) : 0;'),
    _mutant('a small ring is promised all that is above the floor', _SMALL,
            '            std::size_t const small = held < grownBlocks ? above : 0;'),
    # Growth bounded to the queue's first octets (TcpConnection::sendGrowth).
    _mutant('the bound does not count from the queue head', _UNTIL,
            _UNTIL.replace('(head_ + reach + blockBytes - 1)', '(reach + blockBytes - 1)')),
    _mutant('free space ignores the bound',
            '        return freeSpaceWithin(blocksUntil(growUntil));',
            '        return freeSpaceWithin(std::max(maxBlocks, blocksUntil(growUntil)));'),
    _mutant('push_back ignores the bound',
            '        return pushWithin(data, blocksUntil(growUntil));',
            '        return pushWithin(data, std::max(maxBlocks, blocksUntil(growUntil)));'),
    _mutant('writable ignores the bound',
            '        return writableWithin(blocksUntil(growUntil));',
            '        return writableWithin(std::max(maxBlocks, blocksUntil(growUntil)));'),
    # What the arena owes to reservations (ArenaRing::lendableTo, BufferArena::owed).
    _mutant('a ring grows into what is owed to others', _LENT,
            _LENT.replace('spare - gone : 0', 'spare : 0').replace('spare > gone ?', 'spare > gone * 0 ?')),
    _mutant('a ring short of its reservation is lent to as any other',
            '            std::size_t const own  = held < reserved ? std::min(reserved - held, spare) : 0;',
            '            std::size_t const own  = held < reserved * 0 ? std::min(reserved - held, spare) : 0;'),
    _mutant('a ring is promised its whole reservation, however few blocks are spare',
            '            std::size_t const own  = held < reserved ? std::min(reserved - held, spare) : 0;',
            '            std::size_t const own  = held < reserved ? reserved - held : 0;'),
    _mutant('what is lent beside the reservation is counted as if it were not held yet', _LENT,
            _LENT.replace('held + own)', 'held)')),
    _mutant('a ring without a reservation gets a block of the pair kept', _WAITS,
            _WAITS.replace('owed + arena.kept()', 'owed')),
    _mutant('a ring without a reservation waits though the floor has a block', _WAITS,
            _WAITS.replace('spare <= owed', 'spare <= 1 + owed')),
    _mutant('a connection that is let in is offered nothing of what it was let in for',
            'one  = spare != 0 ? 1 : 0;', 'one  = 0;'),
    _mutant('a block taken of the reservation stays owed',
            _TAKEN, _TAKEN.replace('reservedHeld()', 'before')),
    _mutant('a block of the reservation given back is not owed again',
            _GIVEN, _GIVEN.replace('reservedHeld()', 'before')),
    _mutant('a reservation given or ended is not told to the arena',
            '            tellArena(before, reservedHeld());\n        }\n        shrink',
            '            tellArena(before, before);\n        }\n        shrink'),
    _mutant('a reservation that becomes one of the pair is not told',
            '            tellArena(before, 0);\n', ''),
    _mutant('one of the pair is not told as such',
            '            tellArena(0, reservedHeld());\n', ''),
    _mutant('the arena counts the pair among the promised blocks', '        if(ofPair_) {\n            arena_->pairHeld',
            '        if(ofPair_ && before > after + 99) {\n            arena_->pairHeld'),
    _mutant('the pair stays kept beside the connection that holds it',
            'return pair_ > pairHeld_ ? pair_ - pairHeld_ : 0;', 'return pair_;',
            file='src/kvasir/Net/BufferArena.hpp'),
    # A reservation that goes while octets are unread (TcpConnection::finishReservations, abortBuffers).
    _mutant('a ring with octets unread keeps the empty blocks of a reservation that went',
            'if(arena_ == nullptr) { return; }\n        std::size_t const used', 'if(arena_ == nullptr || count_ != 0) { return; }\n        std::size_t const used'),
    _mutant('the octets read of the first block are not counted', '(head_ + count_ + blockBytes - 1) / blockBytes',
            '(count_ + blockBytes - 1) / blockBytes'),
    _mutant('one of the pair is counted as one fewer owed', _GONE,
            '            std::size_t const gone = owed + (ofPair ? 0 : 0);'),
    _mutant('a promised one is counted as none', _GONE,
            '            std::size_t const gone = owed + (ofPair ? own : own);'),
    _mutant('a ring does not say that its block is of the pair',
            'reserved_, ofPair_);', 'reserved_);'),
    _mutant('a fresh ring is offered what is owed',
            'std::max(lendableTo(arena, 0, 0), one)', 'std::max(lendable(spare, 0), one)'),
    _mutant('the arena owes all it promised, whatever is held',
            '        return Promised > promisedHeld_ ? Promised - promisedHeld_ : 0;', '        return Promised;',
            file='src/kvasir/Net/BufferArena.hpp'),
]

"""Mutants the test `test_packet_pool` has to notice (tools/net_mutate.py).

The poisoning is compiled under AddressSanitizer only: these judge the clang tree's build (the gcc tree has none).
"""

_PACKET = 'src/kvasir/Net/Packet.hpp'

# Packet::data() (the writable one) through the bound in tailroom(), as the file has it.
_WINDOW_TO_ROOM = ('inline std::span<std::byte> Packet<Traits>::data() {\n'
                   '    if(!*this) { return {}; }\n'
                   '    return pool_->slotBytes(slot_).subspan(offset_, len_);\n'
                   '}\n'
                   '\n'
                   'template<NetTraitsLike Traits>\n'
                   'inline std::span<std::byte const> Packet<Traits>::data() const {\n'
                   '    if(!*this) { return {}; }\n'
                   '    return pool_->slotBytes(slot_).subspan(offset_, len_);\n'
                   '}\n'
                   '\n'
                   '// All four bounds below come from THIS slot\'s own span, never from the\n'
                   '// pool-wide maximum - see PacketPool::slotBytes().\n'
                   'template<NetTraitsLike Traits>\n'
                   'inline std::size_t Packet<Traits>::tailroom() const {\n'
                   '    if(!*this) { return 0; }\n'
                   '    std::size_t const cap  = pool_->slotBytes(slot_).size();')


def _mutant(name, old, new):
    return {'name': name, 'file': _PACKET, 'old': old, 'new': new, 'target': 'test_packet_pool',
            'command': ['{build}/net/test_packet_pool']}


MUTANTS = [
    # The small-slot tailroom bug as it was: a small slot's room bounded by the pool's largest slot, and the window
    # read without the slot's own bound (a bounded subspan alone stops it under _GLIBCXX_ASSERTIONS). The overflow
    # test then writes past a small slot into the memory behind it, inside the pool object: plain ASan passes it,
    # the poisoned guard tail and free slots stop it. One edit from data() to tailroom()'s bound, both changed.
    _mutant('the small-slot tailroom bug: room and window from the largest slot',
            _WINDOW_TO_ROOM,
            _WINDOW_TO_ROOM.replace('    return pool_->slotBytes(slot_).subspan(offset_, len_);\n}\n\ntemplate',
                                    '    return {pool_->slotBytes(slot_).data() + offset_, len_};\n}\n\ntemplate', 1)
            .replace('    std::size_t const cap  = pool_->slotBytes(slot_).size();',
                     '    std::size_t const cap  = PacketPool<Traits>::slotSize;')),
    _mutant('a released slot is not poisoned',
            '            ASAN_POISON_MEMORY_REGION(bytes.data(), bytes.size());\n'
            '#endif\n'
            '            freeList_[freeCount_++] = slot;',
            '            (void)bytes;\n'
            '#endif\n'
            '            freeList_[freeCount_++] = slot;'),
    _mutant('a slot taken is not made addressable',
            '            ASAN_UNPOISON_MEMORY_REGION(bytes.data(), bytes.size());',
            '            (void)bytes;'),
    _mutant('nothing is poisoned at the start: no guard tail, no free slot',
            '            ASAN_POISON_MEMORY_REGION(slots_.data(), sizeof(slots_));',
            '            (void)slots_;'),
    _mutant('the pool leaves its memory poisoned behind',
            '        ~SlotClass() { ASAN_UNPOISON_MEMORY_REGION(slots_.data(), sizeof(slots_)); }',
            '        ~SlotClass() { (void)slots_; }'),
]

"""Mutants the test `test_memory_frames` has to notice (tools/net_mutate.py)."""

_FRAMES = 'test/net/MemoryFrames.hpp'


def _mutant(name, old, new):
    return {
        'name': name,
        'file': _FRAMES,
        'old': old,
        'new': new,
        'target': 'test_memory_frames',
        'command': ['{build}/net/test_memory_frames'],
    }


MUTANTS = [
    _mutant('a frame that was read stays in the queue',
            '''        end->inbox.pop_front();''',
            '''        '''),
    _mutant('a read from an end whose other end is closed is an error, not the end',
            '''            if(!table()[end->peer].open) { return 0; }''',
            '''            if(!table()[end->peer].open) { errno = ECONNRESET; return -1; }'''),
    _mutant('a write to a closed end says "no room now"',
            '''            errno = EPIPE;''',
            '''            errno = EAGAIN;'''),
    _mutant('a queue holds eight frames',
            '''    static constexpr std::size_t queueFrames = 256;''',
            '''    static constexpr std::size_t queueFrames = 8;'''),
    _mutant('a queue is never full',
            '''        if(peer.inbox.size() >= queueFrames) {''',
            '''        if(peer.inbox.size() >= queueFrames * 400) {'''),
]

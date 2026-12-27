"""Mutants the test `test_link_silence` has to notice (tools/net_mutate.py)."""

MUTANTS = []

# Neighbour cache: unreachability detection by default, frames from an address that went dropped, a poisoned
# ARP reply let go (NeighborCache.hpp).
MUTANTS += [
    {
        'name': 'a neighbour given up is wiped, the watch has nobody to ask',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            ++self.host_.get().stats.neighborUnreachable;
            entry.valid = false;''',
        'new': '''            ++self.host_.get().stats.neighborUnreachable;
            entry       = Entry{};''',
        'target': 'test_link_silence',
        'command': ['{build}/net/test_link_silence'],
    },
]

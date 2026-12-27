"""Mutants the test `net_replay` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'a segment with a wrong checksum is counted as malformed',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            // every drop counter at zero, and TCP simply not working.
            ++host().stats.framesDroppedChecksum;''',
        'new': '''            // every drop counter at zero, and TCP simply not working.
            ++host().stats.framesDroppedMalformed;''',
        'target': 'net_replay',
        'command': ['python3', '-B', '{repo}/tools/net_replay_compare.py', '--replay', '{build}/net_live/net_replay', '--mac', '02:00:00:00:00:0b', '--ip4', '192.0.2.20', '{repo}/test/net_live/captures/sim_corrupt4.pcap', '{repo}/test/net_live/captures/sim_corrupt6.pcap'],
    },
    {
        'name': 'a segment with a wrong checksum is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            // every drop counter at zero, and TCP simply not working.
            ++host().stats.framesDroppedChecksum;
            return;''',
        'new': '''            // every drop counter at zero, and TCP simply not working.''',
        'target': 'net_replay',
        'command': ['python3', '-B', '{repo}/tools/net_replay_compare.py', '--replay', '{build}/net_live/net_replay', '--mac', '02:00:00:00:00:0b', '--ip4', '192.0.2.20', '{repo}/test/net_live/captures/sim_corrupt4.pcap', '{repo}/test/net_live/captures/sim_corrupt6.pcap'],
    },
]

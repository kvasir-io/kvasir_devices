"""Mutants the replay of fuzz_w5500_rx has to notice (tools/net_mutate.py).

The replay is what the test suite runs (ctest net_fuzz_fuzz_w5500_rx): the committed seeds once, -runs=0. Each
mutant breaks a recovery the target's liveness oracle judges, reached by a fault seed (fuzz_bus_fault_seeds.py).
"""

REPLAY = ['{repo}/test/net_fuzz/seeds/fuzz_w5500_rx',
          '-runs=0', '-timeout=10', '-rss_limit_mb=2048']
_RAW = 'src/kvasir/Net/drivers/W5500_raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'fuzz_w5500_rx',
            'command': ['{build}/net_fuzz/fuzz_w5500_rx', *REPLAY]}


MUTANTS = [
    # A failed request while running (hand_fault_overrun_*, hand_fault_refused_*): the resync is the recovery.
    _mutant('a failed request is counted and never recovered',
            '''                UC_LOG_W("w5500 raw: SPI request failed - resync");
                resync();''',
            '''                UC_LOG_W("w5500 raw: SPI request failed - resync");'''),
]

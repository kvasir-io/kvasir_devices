"""Mutants the replay of fuzz_ch390 has to notice (tools/net_mutate.py).

The replay is what the test suite runs (ctest net_fuzz_ch390): the committed seeds once, -runs=0. Each mutant here
breaks a recovery the target's liveness oracle judges.
"""

REPLAY = ['{repo}/test/net_fuzz/seeds/fuzz_ch390',
          '-runs=0', '-timeout=10', '-rss_limit_mb=2048']
_RAW = 'src/kvasir/Net/drivers/Ch390/Ch390Raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'fuzz_ch390',
            'command': ['{build}/net_fuzz/fuzz_ch390', *REPLAY]}


MUTANTS = [
    # Transmission after the input: a memory write the chip took short (an input whose last byte has bit 2 set)
    # leaves its write address behind where it sends from, until the housekeeping turn's comparison resets both.
    _mutant('the transmit write address read back is never compared',
            '''        if(housekeepingRead_ && txAddressChecked_) { checkTransmitAddress(); }''',
            ''''''),
    # A failed request while running (hand_fault_overrun_*, hand_fault_refused_*): the resync is the recovery.
    _mutant('a failed request is counted and never recovered',
            '''                UC_LOG_W("ch390: SPI request failed - resync");
                resync();''',
            '''                UC_LOG_W("ch390: SPI request failed - resync");'''),
]

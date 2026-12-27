#!/usr/bin/env python3
"""The hand-made fault seeds of fuzz_w5500_rx and fuzz_ch390: each bus fault and each FaultKind, once.

A merged corpus keeps what adds coverage; these make sure the replay (ctest, the seeds with -runs=0) arms every fault
of BusFaults.hpp at least once, inside a chain, so that a recovery that breaks fails the liveness oracle in seconds.
Each is an existing seed of the target (the first ones by name, not hand_*) with the fault bytes added: for
fuzz_w5500_rx the selector in bits 3 to 7 of the first byte and the two bytes behind it, for fuzz_ch390 the selector
in bits 3 to 7 of the last byte and the two bytes before it (the targets' head comments).

    test/net_fuzz/fuzz_bus_fault_seeds.py       # writes seeds/<target>/hand_fault_* of the two

make_seeds.sh merges into the seeds directory and keeps these files as they are. Python 3 standard library only.
"""
import pathlib

HERE = pathlib.Path(__file__).parent

BUS = {'overrun': 1, 'lost': 2, 'refused': 3, 'late': 4, 'stuck': 5}
KINDS = ['spi_wedge', 'cmd_q_stall', 'send_ok_lost', 'rx_stall', 'rx_corrupt_len', 'pool_exhaust',
         # FaultKind 1..10, FaultInjection.hpp
         'stage_overflow', 'dhcp_expire', 'tx_drop', 'rx_drop']
# selector / 6 != 0: a FaultKind is armed
ARMS_KIND = 6


def faults():
    """(name, selector, first, second): the bus faults alone at a few places, the kinds alone, and two together."""
    for name, bus in BUS.items():
        for after in (0, 3, 9):
            yield f'{name}_after_{after}', bus, after | (after % 4) << 6, 0
    for index, kind in enumerate(KINDS):
        yield f'{kind}', ARMS_KIND, 0, index | 1 << 4
    yield 'overrun_and_spi_wedge', ARMS_KIND + BUS['overrun'], 2, 0
    yield 'late_and_rx_drop', ARMS_KIND + BUS['late'], 5 | 3 << 6, KINDS.index('rx_drop') | 2 << 4
    yield 'stuck_and_tx_drop', ARMS_KIND + BUS['stuck'], 1, KINDS.index('tx_drop')


def bases(target):
    """The target's merged seeds, by name."""
    return sorted(p for p in (HERE / 'seeds' / target).iterdir() if not p.name.startswith('hand_'))


def w5500(base, selector, first, second):
    data = base.read_bytes() or b'\x00'
    return bytes([selector << 3 | data[0] & 0x07, first, second]) + data[1:]


def ch390(base, selector, first, second):
    data = base.read_bytes() or b'\x00'
    return data[:-1] + bytes([first, second, selector << 3 | data[-1] & 0x07])


if __name__ == '__main__':
    for target, make in (('fuzz_w5500_rx', w5500), ('fuzz_ch390', ch390)):
        seeds = bases(target)
        written = 0
        for i, (name, selector, first, second) in enumerate(faults()):
            (HERE / 'seeds' / target / f'hand_fault_{name}').write_bytes(make(seeds[i % len(seeds)], selector, first,
                                                                              second))
            written += 1
        print(f'{written} seeds in seeds/{target}')

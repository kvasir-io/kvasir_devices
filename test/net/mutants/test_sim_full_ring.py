"""Mutants test_sim_full_ring has to notice (tools/net_mutate.py): a chip that reads or sends beside a source that is
never done, in the device model (DeviceTime.hpp, SimChips.hpp).

That a turn which is due goes before what is staged shows on the CH390 alone: ten staged frames of a source outlast its
pass, and leave the W5500 time for a batch. The model's status turn and its frames that stay staged until they are sent
are judged in test_sim_ring_chips."""


def _mutant(name, file, old, new):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_sim_full_ring',
            'command': ['{build}/net/test_sim_full_ring']}


MUTANTS = [
    # Without its driver's receive turn the chip drops what comes, the neighbour is given up and the chip restarted.
    _mutant('the W5500 has no receive turn', 'test/net/SimChips.hpp',
            """    .receiveEvery        = 20ms,
    .perEmptyTurn        = 17us}""",
            """    .receiveEvery        = 0ms,
    .perEmptyTurn        = 17us}"""),
    _mutant('the CH390 has no receive turn', 'test/net/SimChips.hpp',
            """    .receiveEvery        = 20ms,
    .perEmptyTurn        = 7us,""",
            """    .receiveEvery        = 0ms,
    .perEmptyTurn        = 7us,"""),
    _mutant('a receive turn that is due reads one batch', 'test/net/DeviceTime.hpp',
            'if(due) { readsLeft_ = std::max(readsLeft_, ring_.size()); }',
            'if(due && ring_.empty()) { readsLeft_ = std::max(readsLeft_, ring_.size()); }'),
    _mutant('a receive turn that is due waits for the frames staged before the pass', 'test/net/DeviceTime.hpp',
            'if(!device->turnDue(Clock::now())) {', 'if(device != nullptr) {'),
    _mutant('a receive turn that is due waits for the frames staged since', 'test/net/DeviceTime.hpp',
            'staged_ && !turnDue(now)) { staged_(); }', 'staged_) { staged_(); }'),
]

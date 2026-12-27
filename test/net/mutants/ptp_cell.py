"""Mutants the PTP cell has to notice (tools/net_mutate.py): test/net_live/ptp_cell.py runs ptp4l as the master and
the node's PTP client (Ptp.hpp) as its slave in a private namespace, and judges the offset, the path delay and the
sequenceIds on the wire. A live run of 20 s each (no privilege; linuxptp)."""

_COMMAND = ['python3', '-B', '{repo}/test/net_live/ptp_cell.py',
            '--node', '{build}/net_live/host_node_static']


def _mutant(name, old, new):
    return {'name': name, 'file': 'src/kvasir/Net/Ptp.hpp', 'old': old, 'new': new,
            'target': 'host_node_static', 'command': _COMMAND}


MUTANTS = [
    _mutant('every Delay_Req carries the same sequenceId',
            '        ++delayReqSequence_;\n', ''),
    _mutant("a measurement names the Delay_Req's sequenceId, not the Sync's",
            '        s.sequence         = syncSequence_;',
            '        s.sequence         = delayReqSequence_;'),
    _mutant('the offset with its sign turned',
            '        s.offsetFromMaster = (masterToSlave - slaveToMaster) / 2;',
            '        s.offsetFromMaster = (slaveToMaster - masterToSlave) / 2;'),
]

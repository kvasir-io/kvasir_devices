"""Mutants the kernel matrix's self-test cell has to notice (tools/net_mutate.py): a clean verdict made blind, or a
self-test cell not judged as clean, must fail the matrix. A live run each - a network namespace (net_ns.py, no
privilege) and the node at a board's size, one cell of a few seconds - but for the verdict on a cell's result and the
order of the cells, which live_matrix.py --self-test judges without a network."""

_COMMAND = ['python3', '-B', '{repo}/test/net_live/live_matrix.py', '--node',
            '{build}/net_live/host_node_static_small', '--only', 'every frame doubled']
_OFFLINE = ['python3', '-B',
            '{repo}/test/net_live/live_matrix.py', '--self-test']


def _mutant(name, old, new, command=None):
    return {'name': name, 'file': 'test/net_live/live_matrix.py', 'old': old, 'new': new,
            'target': 'host_node_static_small', 'command': command or _COMMAND}


MUTANTS = [
    _mutant("the clean wire's verdict is gone",
            "    if options.clean and repaired and 'trouble' not in result:",
            "    if options.clean and repaired and 'trouble' not in result and False:"),
    # The shape it had when it found the FIN that waited for an acknowledgement: retransmission timeouts only.
    _mutant("the clean wire's verdict reads the retransmission timeouts only",
            "    repaired = {name: value for name,\n                value in result['counters'].items() if value}",
            "    repaired = {name: value for name,\n                value in result['counters'].items()"
            " if value and name == 'tcp_retransmit_timeouts'}"),
    _mutant('a self-test cell is judged as the wire it is',
            '    if judged(wire) is CLEAN:',
            '    if wire is CLEAN:'),
    _mutant('a self-test cell the node itself failed counts as failed as it must',
            '    sound = status in (0, 1) and',
            '    sound = status in (0, 1, 3) and', _OFFLINE),
    _mutant('a self-test cell that failed for any reason counts as failed as it must',
            '    if on_clean and sound:',
            '    if trouble and sound:', _OFFLINE),
    _mutant("the kernel's rules hide a clean verdict that is blind",
            '    if on_clean and sound:',
            '    if (on_clean or findings) and sound:', _OFFLINE),
    _mutant('a self-test cell that passed fails nothing',
            "        return False, 'FAILED: the clean verdict is blind",
            "        return True, 'FAILED: the clean verdict is blind", _OFFLINE),
    _mutant('a broken node passes if one of its rules fires',
            '        if blind:\n',
            '        if len(blind) == len(wire.proves):\n', _OFFLINE),
    _mutant('a broken node is believed whatever ended its cell',
            "        if status not in (0, 1) or 'kernel' not in result:",
            "        if 'kernel' not in result:", _OFFLINE),
    _mutant('a counter that moved is taken for a rule that fired',
            '        blind = [name for name in wire.proves if name not in fired]',
            '        blind = [name for name in wire.proves if not moved.get(name)]', _OFFLINE),
    _mutant('a rule no broken node makes fire',
            "    broken('sack-beyond', 'TcpExt.TCPSACKDiscard'),\n", '', _OFFLINE),
    _mutant('data beyond the window is not judged where the window shuts',
            "     \"the node sent data beyond the kernel's window (RFC 9293 section 3.8.6)\",\n     all_but()),",
            "     \"the node sent data beyond the kernel's window (RFC 9293 section 3.8.6)\",\n"
            "     all_but('slow reader, 5 % loss in')),", _OFFLINE),
    _mutant('the probe of a shut window is data beyond it',
            '    return {name: value - own.get(HONEST.get(name), 0) for name, value in',
            '    return {name: value for name, value in', _OFFLINE),
    _mutant('a kernel rule is judged on every wire',
            '            if counted.get(name, 0) > 0 and wire_name in wires]',
            '            if counted.get(name, 0) > 0]', _OFFLINE),
    _mutant('a kernel rule lets one count pass',
            '            if counted.get(name, 0) > 0 and wire_name in wires]',
            '            if counted.get(name, 0) > 1 and wire_name in wires]', _OFFLINE),
    _mutant("the clean wire's verdict does not see a tail loss probe",
            "            'net.tcp_loss_probes', 'net.tcp_rack_retransmits_lost')",
            "            'net.tcp_rack_retransmits_lost')", _OFFLINE),
    _mutant('the self-tests run last',
            '    return self_tests + cells\n',
            '    return cells + self_tests\n', _OFFLINE),
    _mutant('a filter leaves the self-tests out though it keeps a clean cell',
            '        if any(wire is CLEAN for _, wire in chosen):',
            '        if False:', _OFFLINE),
    _mutant('a filter keeps the self-tests though it keeps no clean cell',
            '        if any(wire is CLEAN for _, wire in chosen):',
            '        if True:', _OFFLINE),
    _mutant('a kernel that needs a congestion control this one has not loaded runs anyway',
            '             and (available is None or not kernel.needs or kernel.needs in available)]',
            '             and True]', _OFFLINE),
    _mutant('a kernel that needs a congestion control never runs',
            '             and (available is None or not kernel.needs or kernel.needs in available)]',
            '             and (available is None or not kernel.needs)]', _OFFLINE),
    _mutant("a row leaves the congestion control to the host's default",
            "    Kernel('no SACK', ('net.ipv4.tcp_sack=0', CUBIC)),",
            "    Kernel('no SACK', ('net.ipv4.tcp_sack=0',)),", _OFFLINE),
    _mutant('the loads run with CUBIC alone',
            '    cells += [(kernel, load) for kernel in (KERNELS[0], BBR) for load in LOADS',
            '    cells += [(kernel, load) for kernel in (KERNELS[0],) for load in LOADS', _OFFLINE),
    _mutant("the slow reader takes any octet for the checked stream's",
            '        if octet != table[(at + index) % len(table)]:',
            '        if octet != table[index % len(table)]:', _OFFLINE),
]

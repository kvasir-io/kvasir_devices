"""Mutants the capture judge's self-test has to notice (tools/net_pcap_judge.py --self-test, needs tshark): a peer's
zero-window probe the node leaves unanswered must be refused, a BSD probe of one octet as much as Linux's of none, and
the exemptions (the node's rate limit, the end of the capture) must stay as narrow as they are. Nothing of the stack is
built for them; the target is only there because every mutant names one."""

_COMMAND = ['python3', '-B', '{repo}/tools/net_pcap_judge.py', '--self-test']


def _mutant(name, old, new):
    return {'name': name, 'file': 'tools/net_pcap_judge.py', 'old': old, 'new': new, 'target': 'test_rate_limit',
            'command': _COMMAND}


MUTANTS = [
    _mutant('an answer on another stream counts',
            "later[1] == 'node' and later[2] == stream and later[0]",
            "later[1] == 'node' and later[0]"),
    _mutant('a peer segment counts as the answer',
            "later[1] == 'node' and later[2] == stream and later[0]",
            "later[2] == stream and later[0]"),
    _mutant("only Linux's probe of no data is judged",
            "PROBES = ('tcp.analysis.keep_alive', 'tcp.analysis.zero_window_probe')",
            "PROBES = ('tcp.analysis.keep_alive',)"),
    _mutant('the rate limit holds back the answer to octets too',
            "        held_back = not carries and recent",
            "        held_back = recent"),
    _mutant('a probe is exempt for as long after any segment of the node',
            "        if side == 'node' or not probe:\n            continue",
            "        if side == 'node' or not probe:\n"
            "            limited_answer[stream] = seconds\n            continue"),
    _mutant('no exemption for the rate limit',
            "        if held_back or seconds + within > end:",
            "        if seconds + within > end:"),
    _mutant('no exemption at the end of the capture',
            "        if held_back or seconds + within > end:",
            "        if held_back:"),
    _mutant('unanswered probes do not fail the capture',
            "    if refused or unanswered:\n        return 1",
            "    if refused:\n        return 1"),
]

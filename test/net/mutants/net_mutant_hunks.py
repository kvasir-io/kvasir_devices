"""Mutants the hunk count's self-test has to notice (tools/net_mutant_hunks.py --self-test): a hunk counted covered by
a mutant that only touches its context, a replaced line read as a gap, a mutant that applies nowhere counted. Nothing
of the stack is built for them; the target is only there because every mutant names one."""

_COMMAND = ['python3', '-B', '{repo}/tools/net_mutant_hunks.py', '--self-test']


def _mutant(name, old, new):
    return {'name': name, 'file': 'tools/net_mutant_hunks.py', 'old': old, 'new': new, 'target': 'test_rate_limit',
            'command': _COMMAND}


MUTANTS = [
    _mutant("a mutant in a hunk's context covers it",
            "    return {name: ([hunk for hunk in found if not hunk.changed & covered.get(name, set())], found)",
            "    return {name: ([hunk for hunk in found if not set(range(hunk.start, hunk.start + hunk.length))"
            " & covered.get(name, set())], found)"),
    _mutant('a replaced line also changes the line before it',
            "            gap = None\n            changed.add(line)",
            "            changed.add(line)"),
    _mutant('a line only taken out changes nothing',
            "        if gap is not None:\n            changed.update((gap - 1, gap))",
            "        if False:\n            changed.update((gap - 1, gap))"),
    _mutant('a mutant that occurs more than once covers its first place',
            "        if text is None or text.count(mutant['old']) != 1:",
            "        if text is None or mutant['old'] not in text:"),
    _mutant("a mutant's lines are its first line only",
            "range(first, first + mutant['old'].count('\\n') + 1)",
            "range(first, first + 1)"),
    _mutant('a file REF does not have is not counted',
            "    for path in paths:\n        names.update(",
            "    for path in ():\n        names.update("),
]

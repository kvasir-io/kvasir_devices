"""Mutants the never-compiled table's self-test has to notice (tools/net_trait_census.py --self-test): a value taken
from the wrong place (the base before the struct itself, the base's aggregate instead of the aggregate's own
defaults), a template counted without its arguments, a duration read in the wrong unit, an application constant
counted as a trait. Nothing of the stack is built for them; the target is only there because every mutant names one."""

_COMMAND = ['python3', '-B', '{repo}/tools/net_trait_census.py', '--self-test']


def _mutant(name, old, new):
    return {'name': name, 'file': 'tools/net_trait_census.py', 'old': old, 'new': new, 'target': 'test_rate_limit',
            'command': _COMMAND}


MUTANTS = [
    _mutant("a base's value wins over the struct's own",
            "        values.update(own)\n",
            "        values = {**own, **values}\n"),
    _mutant("an aggregate set keeps the base's members it does not name",
            "            for field, default in self.defaults(aggregate).items():\n"
            "                values[f'{name}.{field}'] = default",
            "            for field, default in ():\n                values[f'{name}.{field}'] = default"),
    _mutant('a template struct counts once, without its arguments',
            "        if not struct.params:\n            return [(struct.name, {})]",
            "        if True:\n            return [(struct.name, {})]"),
    _mutant('a duration is its count, whatever its unit',
            "            return Duration(int(inner * DURATIONS[unit]))",
            "            return Duration(int(inner))"),
    _mutant("an application's own constant counts as a trait",
            "        own = {name: value for name, value in own.items() if name in defaults or name in census.optional",
            "        own = {name: value for name, value in own.items() if True or name in census.optional"),
    _mutant('a value counts as compiled by a test set of another kind',
            "                _, test_values, _ in tests if test_kind == kind]",
            "                _, test_values, _ in tests]"),
]
MUTANTS.append(_mutant("an aggregate is the first of its name, whatever its namespace",
                       "found if aggregate.namespace.endswith(namespace)\n"
                       "                     or namespace.endswith(aggregate.namespace)),",
                       "found),"))

"""Mutants the link driver contract (LinkContract.hpp) has to notice on Cyw43Raw (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_link_contract_cyw43',
            'command': ['{build}/net/test_link_contract_cyw43']}


MUTANTS = [
    _mutant('a link that comes up is not told to the stack',
            '''                // loss, is announced with them.
                stack.onLinkUp(now);''',
            '''                // loss, is announced with them.'''),
    _mutant('a lost association keeps the driver ready',
            '''                    pendRejoin = false;
                    ready_     = false;''',
            '''                    pendRejoin = false;'''),
    _mutant('a restart drops the staged frames uncounted',
            '''        health_.stageLost += static_cast<std::uint32_t>(txStage.clear());''',
            '''        (void)txStage.clear();'''),
]

MUTANTS += [
    _mutant('the stack sees no staging ring of the driver',
            '''        stack.host.stagesInto(txStage);''',
            ''),
]

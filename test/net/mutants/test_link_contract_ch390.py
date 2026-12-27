"""Mutants the link driver contract (LinkContract.hpp) has to notice on Ch390Raw (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/Ch390/Ch390Raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_link_contract_ch390',
            'command': ['{build}/net/test_link_contract_ch390']}


MUTANTS = [
    _mutant('a link that comes up is not told to the stack',
            '''            stack.onLinkUp(Clock::now());
''', ''''''),
    _mutant('a lost link is not told to the stack',
            '''            restart(now);
            stack.onLinkLost(now);
            return;''',
            '''            restart(now);
            return;'''),
    _mutant('a stalled command queue is counted, the chip never re-initialised',
            '''            UC_LOG_W("ch390: SPI command queue stalled - re-initialising");
            if constexpr(requires { SPI::logLastTimeout(); }) { SPI::logLastTimeout(); }
            restart(now);''',
            '''            UC_LOG_W("ch390: SPI command queue stalled - re-initialising");
            if constexpr(requires { SPI::logLastTimeout(); }) { SPI::logLastTimeout(); }'''),
    _mutant('a restart drops the staged frames uncounted',
            '''void dropStaged() { txStageLost += static_cast<std::uint32_t>(txStage.clear()); }''',
            '''void dropStaged() { (void)txStage.clear(); }'''),
    _mutant('an overflow the chip reported is not counted',
            '''        if(overflow && !rxOverflowSeen_) {
            ++rxOverflows;''',
            '''        if(overflow && !rxOverflowSeen_) {'''),
]

MUTANTS += [
    _mutant('the stack sees no staging ring of the driver',
            '''        stack.host.stagesInto(txStage);''',
            ''),
    {'name': 'an acknowledgement takes the place of the front frame, which the driver has begun with',
     'file': 'src/kvasir/Net/TxStagingRing.hpp',
     'old': '''        if(behind == 0 || behind >= count_) { return false; }''',
     'new': '''        if(behind >= count_) { return false; }''',
     'target': 'test_link_contract_ch390', 'command': ['{build}/net/test_link_contract_ch390']},
    _mutant('the ring is not told that the driver has begun with a frame',
            '''        txStage.begin();
        txLength_ = data.size();''',
            '''        txLength_ = data.size();'''),
]

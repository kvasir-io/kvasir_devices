"""Mutants the link driver contract (LinkContract.hpp) has to notice on Tc6Raw (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/Tc6/Tc6Raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_link_contract_tc6',
            'command': ['{build}/net/test_link_contract_tc6']}


MUTANTS = [
    _mutant('a link that comes up is not told to the stack',
            '''            if(linkUp_) { stack.onLinkUp(Clock::now()); }''', ''''''),
    _mutant('a lost PLCA beacon is not told to the stack',
            '''            if(!linkUp_) { stack.onLinkLost(Clock::now()); }''',
            ''''''),
    _mutant('an injected transmit loss counted as a staging drop',
            '''        if(faults().fire(Kvasir::Net::FaultKind::txDrop)) {
            ++injectedDrops_;''',
            '''        if(faults().fire(Kvasir::Net::FaultKind::txDrop)) {
            ++stageDrops_;'''),
    _mutant('a stalled command queue is counted, the chip never re-initialised',
            '''            UC_LOG_W("tc6: command queue stalled - re-initialising");
            restart();''',
            '''            UC_LOG_W("tc6: command queue stalled - re-initialising");'''),
    _mutant('a re-initialisation drops the staged frames uncounted',
            '''        stageLost_ += static_cast<std::uint32_t>(txStage.clear());''',
            '''        (void)txStage.clear();'''),
    {'name': 'RXBOE is not among the data-path errors', 'file': 'src/kvasir/Net/drivers/Tc6/Tc6Protocol.hpp',
     'old': '''    static constexpr std::uint32_t dataPathErrors = lossOfFraming | receiveBufferOverflow
''',
     'new': '''    static constexpr std::uint32_t dataPathErrors = lossOfFraming
''',
     'target': 'test_link_contract_tc6', 'command': ['{build}/net/test_link_contract_tc6']},
    _mutant('a receive buffer overflow (RXBOE) is not counted',
            '''        if(isSet(status, Status0Bits::dataPathErrors)) {
            ++dataPathErrors_;''',
            '''        if(isSet(status, Status0Bits::dataPathErrors)) {'''),
]

MUTANTS += [
    _mutant('the stack sees no staging ring of the driver',
            '''        stack.host.stagesInto(txStage);''',
            ''),
    {'name': 'an acknowledgement takes the place of the front frame, which the driver has begun with',
     'file': 'src/kvasir/Net/TxStagingRing.hpp',
     'old': '''        if(behind == 0 || behind >= count_) { return false; }''',
     'new': '''        if(behind >= count_) { return false; }''',
     'target': 'test_link_contract_tc6', 'command': ['{build}/net/test_link_contract_tc6']},
    _mutant('the ring is not told that the driver has begun with a frame',
            '''        txStage.begin();
        txOffset_ += sending.size();''',
            '''        txOffset_ += sending.size();'''),
]

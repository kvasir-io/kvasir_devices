"""Mutants the link driver contract (LinkContract.hpp) has to notice on W5500Raw (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/W5500_raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_link_contract_w5500',
            'command': ['{build}/net/test_link_contract_w5500']}


MUTANTS = [
    _mutant('a link that comes up is not told to the stack',
            '''        stack.onLinkUp(Clock::now());
''', ''''''),
    _mutant('a lost link is not told to the stack',
            '''            hw     = HwState::reset;   // initCheckLink then waits for link
            onLinkLost();''',
            '''            hw     = HwState::reset;   // initCheckLink then waits for link'''),
    _mutant('a lost link keeps the driver ready',
            '''            UC_LOG_D("w5500 raw: link down, re-init");
            ready_ = false;''',
            '''            UC_LOG_D("w5500 raw: link down, re-init");'''),
    _mutant('a stalled command queue is counted, the chip never reset',
            '''            if constexpr(requires { SPI::logLastTimeout(); }) { SPI::logLastTimeout(); }
            ready_ = false;
            hw     = HwState::reset;
            hwResetPulse();
            return;''',
            '''            if constexpr(requires { SPI::logLastTimeout(); }) { SPI::logLastTimeout(); }
            return;'''),
    # A line said before a case's fault is not that case's: the loss case would take it (nothingUnexpectedSaidYet).
    _mutant('the first link-up says "no link after" once',
            '''            initLinkDeadline.clear();
            initWriteMac();''',
            '''            static bool saidOnce = false;
            if(!saidOnce) {
                saidOnce = true;
                UC_LOG_W("w5500 raw: no link after {} (PHYCFGR {:#04x}) - full reset", initLinkPatience, cmdBuf[0]);
            }
            initLinkDeadline.clear();
            initWriteMac();'''),
    _mutant('a reset drops the staged frames uncounted',
            '''        txStageLost += static_cast<std::uint32_t>(txStage.clear()) + writtenUnsent;''',
            '''        (void)writtenUnsent;
        (void)txStage.clear();'''),
    _mutant('a reset drops the frame written behind an unconfirmed SEND uncounted',
            '''        std::uint32_t const writtenUnsent = stagedLen_ != 0 ? 1U : 0U;''',
            '''        std::uint32_t const writtenUnsent = 0U;'''),
    # A receive ring past full (LinkContract.hpp case 11): the driver counts the ring it found without room for a
    # full-size frame (ring_full_seen), and the chip model keeps what fits.
    _mutant('a full ring is not counted',
            '''        if(rxRsr > (bufMask + 1) - rxFullRecordBytes) { rxRingFull(); }''', ''''''),
    {'name': 'the chip model takes a frame past its ring', 'file': 'test/net/W5500Harness.hpp',
     'old': '''        if(receivedSize() + std::size_t{length} > bufferBytes) {''',
     'new': '''        if(receivedSize() + std::size_t{length} > bufferBytes && false) {''',
     'target': 'test_link_contract_w5500', 'command': ['{build}/net/test_link_contract_w5500']},
]

MUTANTS += [
    _mutant('the stack sees no staging ring of the driver',
            '''        stack.host.stagesInto(txStage);''',
            ''),
    {'name': 'an acknowledgement takes the place of the front frame, which the driver has begun with',
     'file': 'src/kvasir/Net/TxStagingRing.hpp',
     'old': '''        if(behind == 0 || behind >= count_) { return false; }''',
     'new': '''        if(behind >= count_) { return false; }''',
     'target': 'test_link_contract_w5500', 'command': ['{build}/net/test_link_contract_w5500']},
    _mutant('the ring is not told that the driver has begun with a frame',
            '''        txStage.begin();
        auto const          frame = slot->data();''',
            '''        auto const          frame = slot->data();'''),
]

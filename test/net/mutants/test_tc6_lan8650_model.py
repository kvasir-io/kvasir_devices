"""Mutants the test `test_tc6_lan8650_model` has to notice (tools/net_mutate.py).

The driver's register numbers, its bring-up's order, what it clears and how it takes the chip's answers, each wrong in
one place. That every single bit of every word of the bring-up is noticed is a case of the test itself
(everyWrongWordIsNoticed); here are a few of them in the source, and what lies outside the bring-up."""

_DIR = 'src/kvasir/Net/drivers/Tc6/'


def _mutant(name, file, old, new):
    return {'name': name, 'file': _DIR + file, 'old': old, 'new': new, 'target': 'test_tc6_lan8650_model',
            'command': ['{build}/net/test_tc6_lan8650_model']}


MUTANTS = [
    # Addresses and values
    _mutant('CONFIG0 at the address of STATUS0', 'Tc6Protocol.hpp',
            'configuration0              = 0x0004,', 'configuration0              = 0x0008,'),
    _mutant('MAC_NCFGR without its reserved bit', 'Lan8650Registers.hpp',
            'reservedDefault = 1U << 19;', 'reservedDefault = 0;'),
    _mutant('RFCS one bit off', 'Lan8650Registers.hpp',
            'removeFcs = 1U << 17;', 'removeFcs = 1U << 16;'),
    _mutant('TXEN and RXEN: receive only', 'Lan8650Registers.hpp',
            'enableTransmit = 1U << 3;', 'enableTransmit = 1U << 2;'),
    _mutant('an AN1760 value one bit off',
            'Lan8650Registers.hpp', '0x00003f31}', '0x00003f30}'),
    _mutant('STATS10 read at the overview\'s address', 'Tc6Raw.hpp',
            'macStatistics10{0x0212}', 'macStatistics10{0x0292}'),
    _mutant('STATS8 read one register on', 'Tc6Raw.hpp',
            'macStatistics8{0x0210}', 'macStatistics8{0x0211}'),
    _mutant('PLCA_STS read as PLCA_CTRL0', 'Lan8650Registers.hpp',
            'plcaStatus{MemoryMap::phyVendorSpecific, 0xca03}', 'plcaStatus{MemoryMap::phyVendorSpecific, 0xca01}'),
    _mutant('count and identifier exchanged in PLCA_CTRL1', 'Lan8650Registers.hpp',
            'return (static_cast<std::uint32_t>(nodeCount) << 8) | nodeIdentifier;',
            'return (static_cast<std::uint32_t>(nodeIdentifier) << 8) | nodeCount;'),
    # Orders
    _mutant('SYNC with the first CONFIG0', 'Lan8650BringUp.hpp',
            'case Stage::blockSize: return write(configuration0Address(), configuration0(false));',
            'case Stage::blockSize: return write(configuration0Address(), configuration0(true));'),
    _mutant('the MAC enabled before it is configured', 'Lan8650BringUp.hpp',
            '''            return write(networkConfiguration,
                         NetworkConfigurationBits::reservedDefault
                           | NetworkConfigurationBits::copyAllFrames
                           | NetworkConfigurationBits::removeFcs);
''', '''            return write(networkControl,
                         NetworkControlBits::enableTransmit | NetworkControlBits::enableReceive);
'''),
    _mutant('configured without clearing RESETC', 'Tc6Raw.hpp',
            '        hardware_ = HardwareState::clearResetComplete;\n',
            '''        hardware_ = HardwareState::configure;
        deadline_ = Clock::now() + timings.bringUpDeadline;
'''),
    # Clearing and unmasking
    _mutant('RXBOE is not written back', 'Tc6Protocol.hpp', '      | receiveBufferOverflow | transmitBufferUnderflow',
            '      | transmitBufferUnderflow'),
    _mutant('STATUS0 written back as zeros', 'Tc6Raw.hpp', '''                      clearing,
                      &Tc6Raw::extendedStatusCleared);''', '''                      0,
                      &Tc6Raw::extendedStatusCleared);'''),
    _mutant('CPDE stays masked', 'Lan8650Registers.hpp', 'interruptMask0), 0x00000100}',
            'interruptMask0), 0x00001100}'),
    # Protection: the driver sends plain words
    _mutant('PROTE set over an unprotected control path', 'Lan8650BringUp.hpp',
            '.protection            = false,', '.protection            = true,'),
    # A word of a control write that arrived wrong (TC6 7.4.2)
    _mutant("the echo of a write's data is not compared", 'Tc6Raw.hpp',
            'return !isSet(header, ControlHeader::writeBit)', 'return isSet(header, ControlHeader::writeBit)'),
    _mutant('the write of what the link is counts whatever its echo', 'Tc6Raw.hpp',
            'linkWritten_ = controlEchoMatches();', 'linkWritten_ = true;'),
    _mutant('CS_N stays low after a transaction', 'Tc6Raw.hpp',
            '        apply(set(Cs{}));\n        // CS_N high time', '        // CS_N high time'),
    # The chip's constant answer to a corrupt header (TC6 7.5.1)
    _mutant('the constant is taken for a footer', 'Tc6Raw.hpp', '        if(footer.headerBad) {\n',
            '        if(footer.headerBad && footer.synchronised) {\n'),
    _mutant('the frame begun goes on where it was', 'Tc6Raw.hpp', '''            txOffset_               = 0;
            abandonReceive();
            return false;''', '''            abandonReceive();
            return false;'''),
    _mutant('the rest of the exchange is counted too', 'Tc6Raw.hpp', '''            txOffset_               = 0;
            abandonReceive();
            return false;''', '''            txOffset_               = 0;
            abandonReceive();
            return true;'''),
    # Data headers
    _mutant('EBO without EV', 'Tc6Raw.hpp',
            'isLast ? sending.size() - 1 : 0', 'sending.size() - 1'),
    _mutant('one chunk more than the credits', 'Tc6Raw.hpp',
            'while(transmitting < batchChunks && transmitCredits_ != 0',
            'while(transmitting < batchChunks && (transmitCredits_ != 0 || transmitting == 1)'),
    # Collision detection follows the beacon (DS 8.5)
    _mutant('collision detection stays as configured', 'Tc6Raw.hpp',
            '        if constexpr(requires { Device::linkStatusWrite(true); }) {\n            if(!linkWritten_) {',
            '        if constexpr(requires { Device::linkStatusWrite(true); }) {\n'
            '            if(!linkWritten_ && linkUp_) {'),
    _mutant('written only when the link changes, not first', 'Tc6Raw.hpp',
            '        linkWritten_            = false;\n', '        linkWritten_            = true;\n'),
    _mutant('written at every link poll', 'Tc6Raw.hpp',
            '        linkWritten_ = controlEchoMatches();\n        if(!linkWritten_) { noteEchoMismatch(); }\n',
            '        if(!controlEchoMatches()) { noteEchoMismatch(); }\n'),
    _mutant('a chip that reset is still given the staged frame', 'Tc6Raw.hpp',
            'while(ready_ && busIdle() && Clock::now() < budget) {', 'while(busIdle() && Clock::now() < budget) {'),
    # credit_polls
    _mutant('an idle poll is counted as one for credit', 'Tc6Raw.hpp',
            'if(waitsForCredit) { ++creditPolls_; }', '++creditPolls_;'),
    _mutant('a poll for credit is counted before its time has come', 'Tc6Raw.hpp',
            'if(Clock::now() < nextPollAt_) { break; }',
            'if(waitsForCredit) { ++creditPolls_; }\n            if(Clock::now() < nextPollAt_) { break; }'),
    _mutant('no poll for credit is counted', 'Tc6Raw.hpp',
            '            if(waitsForCredit) { ++creditPolls_; }\n', ''),
    # The errors of STATUS1 that ask for a reset (DS 11.1.7)
    *[_mutant(name + ' is no reason', 'Lan8650.hpp', 'chipErrors       = Lan8650::Status1Bits::resetRequired;',
              'chipErrors       = Lan8650::Status1Bits::resetRequired & ~Lan8650::Status1Bits::' + bit + ';')
      for name, bit in (('BUSER', 'internalBusError'), ('FSMSTER', 'stateMachineError'),
                        ('TXNER', 'transmitNonRecoverable'), ('RXNER', 'receiveNonRecoverable'))],
    *[_mutant(name, 'Lan8650Registers.hpp', '''0x3fec0000},
};
static_assert(defaultConfiguration.back().value
              == (interruptMask1Reset & ~Status1Bits::resetRequired));
''', value + '''},
};
''') for name, value in (('IMASK1 stays as a reset leaves it', '0x3ffe0003'),
                         ('BUSER stays masked',
                          '0x3ffc0000'), ('FSMSTER stays masked', '0x3fee0000'),
                         ('TXNER stays masked',
                          '0x3fec0002'), ('RXNER stays masked', '0x3fec0001'),
                         ('all of STATUS1 unmasked', '0x28000000'), ('ECC unmasked too', '0x3fe80000'))],
    _mutant('any bit of STATUS1 is a reason', 'Lan8650.hpp',
            'chipErrors       = Lan8650::Status1Bits::resetRequired;', 'chipErrors       = 0xffffffff;'),
    _mutant('STATUS1 is read only when STATUS0 has nothing to say', 'Tc6Raw.hpp', '''    void extendedStatusCleared() {
        controlBusy_ = false;
        readChipStatus();
''', '''    void extendedStatusCleared() {
        controlBusy_           = false;
        extendedStatusPending_ = false;
'''),
    _mutant('one look at STATUS1 is believed', 'Tc6Raw.hpp',
            'readRegister(addressOf(StandardRegister::status1), &Tc6Raw::chipErrorConfirmed);', 'chipErrorConfirmed();'),
    _mutant('the second look at STATUS1 is not looked at', 'Tc6Raw.hpp',
            'if(!isSet(status, Device::chipErrors)) { return; }', 'if(status == 0xffffffffU) { return; }'),
    _mutant('a first look whose echo is wrong is believed', 'Tc6Raw.hpp', '''        // As for STATUS0: refused, and extendedStatusPending_ has the next run() ask again.
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
''', ''),
    _mutant('a second look whose echo is wrong is believed', 'Tc6Raw.hpp', '''    void chipErrorConfirmed() {
        controlBusy_ = false;
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
''', '''    void chipErrorConfirmed() {
        controlBusy_ = false;
'''),
    _mutant('the mask is not repeated when its echo is wrong', 'Tc6Raw.hpp', '''    void chipErrorsMasked() {
        controlBusy_ = false;
        if(!controlEchoMatches()) {
            noteEchoMismatch();
            return;
        }
''', '''    void chipErrorsMasked() {
        controlBusy_ = false;
'''),
    _mutant('an error is cleared and not reset for', 'Tc6Raw.hpp',
            '''        chipErrorRestartAt_ = now;
        restart();
''', '''        chipErrorRestartAt_    = now;
        extendedStatusPending_ = false;
        writeRegister(addressOf(StandardRegister::status1), Device::chipErrors, &Tc6Raw::extendedStatusCleared);
'''),
    _mutant('an error is not counted', 'Tc6Raw.hpp',
            '        ++chipErrors_;\n', ''),
    _mutant('a driver that met one is healthy()',
            'Tc6Raw.hpp', ' && chipErrors_ == 0;', ';'),
    _mutant('a reset for every error, however soon', 'Tc6Raw.hpp', 'if(chipErrorRestartAt_.set()\n',
            'if(chipErrorRestartAt_.set() && chipErrors_ == 0\n'),
    _mutant('the error that waits is not masked', 'Tc6Raw.hpp',
            'Device::chipErrorsMasked,\n', 'Device::chipErrorsMasked & ~Device::chipErrors,\n'),
    _mutant('the error that waits is masked with all of IMASK1', 'Lan8650.hpp',
            'chipErrorsMasked = Lan8650::interruptMask1Reset;', 'chipErrorsMasked = 0xffffffff;'),
    _mutant('the restart that waits does not', 'Tc6Raw.hpp',
            '        if(now - chipErrorRestartAt_.at() < timings.chipErrorRestartInterval) { return; }\n', ''),
    _mutant('the restart that waits never comes', 'Tc6Raw.hpp',
            '        chipRestartDue_        = true;\n', ''),
    _mutant('the restart that waits stays due after another', 'Tc6Raw.hpp',
            '        chipRestartDue_         = false;\n', ''),
    # The trims, read twice (AN1760, DS 5.3 with PROTE off)
    _mutant('the trims are read once', 'Lan8650BringUp.hpp',
            'confirming_ ? Stage::trimWrite : Stage::trimProbe', 'Stage::trimWrite'),
    _mutant('a trim register that differs is taken', 'Lan8650BringUp.hpp',
            '''            if(!sameTwice(trimRead_[index_], trimPreserved(value, trimKeep[index_]))) { return; }
''', '''            trimRead_[index_] = trimPreserved(value, trimKeep[index_]);
'''),
    _mutant('an OTP value that differs is taken', 'Lan8650BringUp.hpp',
            '''            if(!sameTwice(indirect_[probeIndex], value & indirectProbes[probeIndex].mask)) {
                return;
            }
''', '''            indirect_[probeIndex] = value & indirectProbes[probeIndex].mask;
'''),
    # Wrong trims written: the model's five registers do not start at zero behind a reset
    _mutant('more of the first trim register is kept than AN1760 has', 'Lan8650BringUp.hpp',
            'trimKeep{0x000f,', 'trimKeep{0x00ff,'),
    _mutant('all of the last trim register is kept',
            'Lan8650BringUp.hpp', '0xc0c0};', '0xffff};'),
    _mutant('a bit no trim uses is compared too: a trim register', 'Lan8650BringUp.hpp',
            'sameTwice(trimRead_[index_], trimPreserved(value, trimKeep[index_]))', 'sameTwice(trimRead_[index_], value)'),
    _mutant('a bit no trim uses is compared too: OTP', 'Lan8650BringUp.hpp',
            'sameTwice(indirect_[probeIndex], value & indirectProbes[probeIndex].mask)',
            'sameTwice(indirect_[probeIndex], value)'),
]

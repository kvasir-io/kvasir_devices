"""Mutants the test `test_cyw43_gspi_wire` has to notice (tools/net_mutate.py).

The programs' words are pinned by static_asserts (Cyw43PioSpiProgram.hpp): a fault in the program itself does not
compile, so these are the transport's. The program's own old fault, sample and push in one instruction, is in the
test itself."""

_BUS = 'src/kvasir/Net/drivers/Cyw43/Cyw43PioSpi.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _BUS, 'old': old, 'new': new, 'target': 'test_cyw43_gspi_wire',
            'command': ['{build}/net/test_cyw43_gspi_wire']}


MUTANTS = [
    _mutant('a write does not wait for its last bits',
            '            while(!Sm::txStalled()) {',
            '            while(false) {'),
    _mutant('an earlier stall ends a write',
            '''            Sm::clearTxStall();
''', ''),
    _mutant('a write keeps the data line',
            '            Sm::exec(instrSetPindir0);   // release DATA (device may drive it next)\n', ''),
    _mutant('a read does not take the data line for its command',
            '            Sm::exec(instrSetPindir1);   // we drive DATA during the command part\n', ''),
    _mutant('a write does not take the data line',
            '            Sm::exec(instrSetPindir1);   // we drive DATA\n', ''),
    _mutant('a write runs on into the turnaround',
            '            startPhase<offsetLp1End>();', '            startPhase<offsetEnd>();'),
    _mutant('words are left in the FIFOs of the phase before',
            '            Sm::clearFifos();\n', ''),
    _mutant('the machine starts a phase with the bits of the one before',
            '            Sm::restartState();\n', ''),
    _mutant('a phase given up leaves the machine running',
            '''static bool giveUp() {
            Sm::setEnabled(false);
''',
            '''static bool giveUp() {
'''),
    _mutant('a phase given up keeps the data line',
            '''            Sm::exec(instrSetPindir0);
            Sm::exec(instrJmpLoader);
''',
            '''            Sm::exec(instrJmpLoader);
'''),
    _mutant('a phase given up leaves the machine inside its loop',
            '''            Sm::exec(instrJmpLoader);
            endPhase();
            return false;
''',
            '''            endPhase();
            return false;
'''),
    # The time a phase may stand still.
    _mutant('an absence of the processor gives a phase up',
            'if(moved == moved_) { return true; }', 'return true;'),
    _mutant('a machine that stands still is waited for without end',
            'if(moved == moved_) { return true; }',
            'if(moved == moved_ && now > until_ + 10 * limit) { return true; }'),
    _mutant('the words moved before the time ran out count for ever',
            '                moved_ = moved;\n', ''),
    _mutant('the time runs once only',
            '                until_ = now + limit;\n', ''),
    _mutant('a read counts the command only',
            'standStill.over(put + got)', 'standStill.over(put)'),
    _mutant('a word goes out in memory order',
            '            pushRaw(std::byteswap(Kvasir::Net::loadLittleEndian<std::uint32_t>(word)));',
            '            pushRaw(Kvasir::Net::loadLittleEndian<std::uint32_t>(word));'),
    _mutant('the slow phase at every rate',
            '            static constexpr bool highSpeedSampling = !slowPhaseOk;',
            '            static constexpr bool highSpeedSampling = false;'),
    _mutant('the fast phase at every rate',
            '            static constexpr bool highSpeedSampling = !slowPhaseOk;',
            '            static constexpr bool highSpeedSampling = true;'),
    _mutant('one response bit too few',
            '                        static_cast<std::uint32_t>(outData.size() * 8 - 1));',
            '                        static_cast<std::uint32_t>(outData.size() * 8 - 2));'),
]

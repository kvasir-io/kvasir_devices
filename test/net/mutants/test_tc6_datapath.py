"""Mutants the test `test_tc6_datapath` has to notice (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/Tc6/Tc6Raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_tc6_datapath',
            'command': ['{build}/net/test_tc6_datapath']}


MUTANTS = [
    # B081: the read that saw RESETC sent again from the case it had just left - a second STATUS0 read and a second
    # "tc6: reset complete" line for one reset. testResetCompleteIsReadOnce counts the reads and, by the log-once
    # oracle (LogCapture::saidTwice), the lines; the second mutant says the line twice without a second read, so that
    # only the log oracle can see it.
    _mutant('B081: the read that saw RESETC is sent again',
            '''            if(hardware_ != HardwareState::awaitResetComplete) { break; }
''', ''),
    _mutant('B081: one reset says "reset complete" twice',
            '''        UC_LOG_D("tc6: reset complete (STATUS0 {:#010x})", status);
''', '''        UC_LOG_D("tc6: reset complete (STATUS0 {:#010x})", status);
        UC_LOG_D("tc6: reset complete (STATUS0 {:#010x})", status);
'''),
    # The credit discrepancy line: said once an episode, not again within dataPathReportRearm.
    _mutant('never said reads as said at the epoch',
            '''           && (!creditDiscrepancyAt_.set()
               || Clock::now() - creditDiscrepancyAt_.at() > timings.dataPathReportRearm))''',
            '''           && Clock::now() - (creditDiscrepancyAt_.set() ? creditDiscrepancyAt_.at() : time_point{})
                > timings.dataPathReportRearm)'''),
    _mutant('the rearm is not waited for',
            '               || Clock::now() - creditDiscrepancyAt_.at() > timings.dataPathReportRearm))',
            '               || Clock::now() - creditDiscrepancyAt_.at() >= std::chrono::milliseconds{0}))'),
    # A bring-up starts the transmit episode: deadline, probe schedule and what the probes counted.
    _mutant('a bring-up keeps the stall watch of the chip before',
            '''        // asked the stall questions before a chunk had been exchanged.
        startTransmitEpisode(now);''',
            '''        // asked the stall questions before a chunk had been exchanged.
        transmitProgressAt_ = now;'''),
    # The data-path line: said at an episode's first error, an episode ending dataPathReportRearm after its last.
    _mutant('a data-path error is said once, never again',
            '            if(!dataPathErrorAt_.set() || now - dataPathErrorAt_.at() > timings.dataPathReportRearm)',
            '            if(!dataPathErrorAt_.set())'),
    _mutant('every data-path error is said',
            '            if(!dataPathErrorAt_.set() || now - dataPathErrorAt_.at() > timings.dataPathReportRearm)',
            '            if(!dataPathErrorAt_.set() || now - dataPathErrorAt_.at() >= std::chrono::milliseconds{0})'),
    _mutant('an episode is timed from its first error, not its last',
            '''            }
            dataPathErrorAt_ = now;''',
            '''                dataPathErrorAt_ = now;
            }'''),
    # The command watchdog counts in-flight time only: a queue that holds work with nothing on the bus waits for the
    # driver, however long the application stays away from poll().
    _mutant('the command watchdog counts a queue with nothing in flight',
            '''        if(commandInProgress && !commandQ.empty()
           && now - inFlightSince_ > timings.commandQueueDeadline)''',
            '''        if(!commandQ.empty()
           && now - inFlightSince_ > timings.commandQueueDeadline)'''),
    _mutant('the in-flight clock is not started where a request goes out',
            '''        inFlightSince_    = Clock::now();
        commandInProgress = true;   // before submit(): a short transfer ends inside it''',
            '''        commandInProgress = true;   // before submit(): a short transfer ends inside it'''),
    _mutant('the injected stall puts nothing in flight',
            '''        if(faults().armed(Kvasir::Net::FaultKind::cmdQStall)) {
            if(!commandInProgress && !commandQ.empty()) {
                inFlightSince_    = Clock::now();
                commandInProgress = true;
            }
            return;
        }''',
            '''        if(faults().armed(Kvasir::Net::FaultKind::cmdQStall)) { return; }'''),
    _mutant('the injected stall starts no in-flight clock',
            '''            if(!commandInProgress && !commandQ.empty()) {
                inFlightSince_    = Clock::now();
                commandInProgress = true;''',
            '''            if(!commandInProgress && !commandQ.empty()) {
                commandInProgress = true;'''),
    # A transaction whose steps are still queued is the queue's, not the transaction watchdog's.
    _mutant('a chunk exchange with its steps queued is a transaction stall',
            '''        if(dataBusy_ && commandQ.empty() && now - dataStarted_ > timings.transactionDeadline) {''',
            '''        if(dataBusy_ && now - dataStarted_ > timings.transactionDeadline) {'''),
    _mutant('a control transaction with its steps queued is a transaction stall',
            '''        if(controlBusy_ && commandQ.empty() && now - controlStarted_ > timings.transactionDeadline)''',
            '''        if(controlBusy_ && now - controlStarted_ > timings.transactionDeadline)'''),
    # The bound is past 250 ms of in-flight time, not at it; the stall it counts is answered; and a request in flight
    # through a gap was in flight all the time - the first pass back counts it.
    _mutant('the command watchdog fires at the deadline, not past it',
            '''           && now - inFlightSince_ > timings.commandQueueDeadline)''',
            '''           && now - inFlightSince_ >= timings.commandQueueDeadline)'''),
    _mutant('a command-queue stall is counted, not answered',
            '''            UC_LOG_W("tc6: command queue stalled - re-initialising");
            restart();''',
            '''            UC_LOG_W("tc6: command queue stalled - re-initialising");'''),
    _mutant('a gap with a request in flight restarts its in-flight clock',
            '''        auto const now = Clock::now();

        // Look before judging. The watchdogs below count the time the request in flight has been on the bus, and a''',
            '''        auto const now = Clock::now();
        if(commandInProgress && now - inFlightSince_ > std::chrono::seconds{1}) { inFlightSince_ = now; }

        // Look before judging. The watchdogs below count the time the request in flight has been on the bus, and a'''),
    # A master with no completion interrupt (the SAM's): poll() looks for an end that came in the gap before the
    # watchdogs judge.
    _mutant('poll() judges without looking for an end that came in the gap',
            '''        if constexpr(requires { SPI::pollCompletion(); }) { (void)SPI::pollCompletion(); }\n''',
            ''''''),
    # The transmit watch's verdict is the footers': it waits for an exchange begun past the deadline, and it comes.
    _mutant('the transmit verdict is judged on the footers from before a loop gap',
            '''                  && dataStarted_ - transmitProgressAt_ > timings.transmitStallDeadline)''',
            '''                  && now - transmitProgressAt_ > timings.transmitStallDeadline)'''),
    _mutant('the transmit verdict is never given',
            '''                  && dataStarted_ - transmitProgressAt_ > timings.transmitStallDeadline)''',
            '''                  && dataStarted_ - transmitProgressAt_ > timings.transmitStallDeadline && false)'''),
    # OA_BUFSTS (DS60001734F 11.1.8: MMS 0 address 0x000B, TXC bits 15:8, RBA bits 7:0), judged by a test that names
    # the data sheet's numbers, not the driver's: the address and the field, each moved.
    {'name': 'OA_BUFSTS read at 0x000C, the driver constant moved (Tc6Protocol.hpp StandardRegister)',
     'file': 'src/kvasir/Net/drivers/Tc6/Tc6Protocol.hpp',
     'old': '''    bufferStatus                = 0x000b,''',
     'new': '''    bufferStatus                = 0x000c,''',
     'target': 'test_tc6_datapath',
     'command': ['{build}/net/test_tc6_datapath']},
    _mutant('the transmit credit read from RBA, bits 7:0 (the B079 shape)',
            '''        auto const txc = static_cast<std::uint8_t>((bufsts >> 8U) & 0xffU);''',
            '''        auto const txc = static_cast<std::uint8_t>(bufsts & 0xffU);'''),
    # A driver that is ready again says nothing of the chip: this bus answers RESETC to any driver that asks.
    _mutant('a re-initialisation leaves the reset pin alone',
            '''        apply(clear(Rst{}), set(Cs{}));''',
            '''        apply(set(Cs{}));'''),
]

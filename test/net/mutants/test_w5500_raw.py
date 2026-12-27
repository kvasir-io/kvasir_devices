"""Mutants the test `test_w5500_raw` has to notice (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/W5500_raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_w5500_raw',
            'command': ['{build}/net/test_w5500_raw']}


MUTANTS = [
    # Each bring-up waits the whole link patience: one started over in the middle of a wait does not inherit it.
    _mutant('a bring-up started over keeps what was left of the link wait',
            '''        initLinkDeadline.clear();
        timeout = Clock::now() + resetPulseTime;''',
            '''        timeout = Clock::now() + resetPulseTime;'''),
    # The patience itself, after a warm start that found no link and after a link lost: 4 s, not less, not more.
    _mutant('the link patience is half a second short',
            '''initLinkPatience = std::chrono::milliseconds{4000};''',
            '''initLinkPatience = std::chrono::milliseconds{3500};'''),
    _mutant('the link patience is half a second long',
            '''initLinkPatience = std::chrono::milliseconds{4000};''',
            '''initLinkPatience = std::chrono::milliseconds{4500};'''),
    # The command-queue watchdog counts in-flight time only: a queue that holds work with nothing on the bus waits for
    # the driver, however long the application stays away from poll().
    _mutant('the queue watchdog counts a queue with nothing in flight',
            '''        if(commandInProgress && !commandQ.empty() && now - inFlightSince > commandQTimeout) {''',
            '''        if(!commandQ.empty() && now - inFlightSince > commandQTimeout) {'''),
    _mutant('the in-flight clock is not started where a request goes out',
            '''        r.callback    = BusDone{this, busGeneration.load(std::memory_order_relaxed)};
        inFlightSince = Clock::now();''',
            '''        r.callback    = BusDone{this, busGeneration.load(std::memory_order_relaxed)};'''),
    _mutant('the injected stall puts nothing in flight',
            '''        if(faults().armed(Kvasir::Net::FaultKind::cmdQStall)) {
            if(!commandInProgress && !commandQ.empty()) {
                inFlightSince = Clock::now();
                commandInProgress.store(true, std::memory_order_relaxed);
            }
            return;
        }''',
            '''        if(faults().armed(Kvasir::Net::FaultKind::cmdQStall)) { return; }'''),
    _mutant('the injected stall starts no in-flight clock',
            '''            if(!commandInProgress && !commandQ.empty()) {
                inFlightSince = Clock::now();
                commandInProgress.store(true, std::memory_order_relaxed);''',
            '''            if(!commandInProgress && !commandQ.empty()) {
                commandInProgress.store(true, std::memory_order_relaxed);'''),
    _mutant('the soft resync clears an injected queue stall',
            '''        if(ready_ && commandInProgress && now - inFlightSince > cmdSoftTimeout
           && !faults().armed(Kvasir::Net::FaultKind::cmdQStall))''',
            '''        if(ready_ && commandInProgress && now - inFlightSince > cmdSoftTimeout)'''),
    _mutant('the injected wedge starts no in-flight clock',
            '''                inFlightSince     = Clock::now();
                commandInProgress = true;
                UC_LOG_W("w5500 raw: FAULT spi_wedge - abandoning the bus");''',
            '''                commandInProgress = true;
                UC_LOG_W("w5500 raw: FAULT spi_wedge - abandoning the bus");'''),
    # A chain whose next steps are still queued is the queue's, not its own watchdog's. (The link chain's gate has no
    # mutant: the link check starts only with no chain busy and is drained in the pass that starts it.)
    _mutant('a transmit chain with its steps queued is a chain stall',
            '''                if(txBusy && commandQ.empty() && now - txStarted > chainTimeout) {''',
            '''                if(txBusy && now - txStarted > chainTimeout) {'''),
    _mutant('a receive batch with its steps queued is a receive stall',
            '''                if(rxBusy && commandQ.empty() && now - rxStarted > rxBatchTimeout) {''',
            '''                if(rxBusy && now - rxStarted > rxBatchTimeout) {'''),
    # The bound is past 250 ms of in-flight time, not at it; the stall it counts is answered; and a request in flight
    # through a gap was in flight all the time - the first pass back counts it.
    _mutant('the queue watchdog fires at the deadline, not past it',
            '''        if(commandInProgress && !commandQ.empty() && now - inFlightSince > commandQTimeout) {''',
            '''        if(commandInProgress && !commandQ.empty() && now - inFlightSince >= commandQTimeout) {'''),
    _mutant('a command-queue stall is counted, not answered',
            '''            ready_ = false;
            hw     = HwState::reset;
            hwResetPulse();
            return;
        }
        switch(hw) {''',
            '''            ready_ = false;
            return;
        }
        switch(hw) {'''),
    _mutant('a gap with a request in flight restarts its in-flight clock',
            '''        auto const now = Clock::now();
        // Look before judging. The bounds below count the time the request in flight has been on the bus, and a''',
            '''        auto const now = Clock::now();
        if(commandInProgress && now - inFlightSince > std::chrono::seconds{1}) { inFlightSince = now; }
        // Look before judging. The bounds below count the time the request in flight has been on the bus, and a'''),
    # A master with no completion interrupt (the SAM's): poll() looks for an end that came in the gap before any bound
    # judges, and a data part a look put on the bus - its own, or the application's turn() at the end of a gap - is in
    # flight from the first pass that sees the master's count of found ends moved; only a moved count restarts the
    # clock, or a request that never ends is never a stall.
    _mutant('poll() judges without looking for an end that came in the gap',
            '''        if constexpr(requires { SPI::pollCompletion(); }) {
            auto const ends = SPI::pollCompletion();''',
            '''        if constexpr(requires { SPI::pollCompletion(); } && false) {
            auto const ends = SPI::pollCompletion();'''),
    _mutant('a data part a look put on the bus is in flight since the request went out',
            '''            if(ends != endsSeen && commandInProgress) { inFlightSince = now; }''',
            '''            if(ends != endsSeen && commandInProgress && false) { inFlightSince = now; }'''),
    _mutant('every pass restarts the in-flight clock of the request on the bus',
            '''            if(ends != endsSeen && commandInProgress) { inFlightSince = now; }''',
            '''            if(ends != endsSeen || commandInProgress) { inFlightSince = now; }'''),
    _mutant('the count of found ends is never taken as seen: every pass after the first end restarts the clock',
            '''            endsSeen = ends;
''',
            ''''''),
    # A continuation judges the read in front of it on when that read went to the bus, not on now: a frame that got
    # out in a loop gap is no lost one, and one that never does is still one.
    _mutant('a send is judged on now, not on when its Sn_TX_RD read went to the bus',
            '''        } else if(requestSentAt - txStart > txSendTimeout) {''',
            '''        } else if(Clock::now() - txStart > txSendTimeout) {'''),
    # Sn_TX_RD against the SEND's end, both octets of it (testATornReadPointerOnItsWayIsNotTheEnd).
    _mutant('only the low octet of the read pointer is looked at',
            '''loadBigEndian<std::uint16_t>(ptrBuf, 0) == end;''',
            '''loadBigEndian<std::uint16_t>(ptrBuf, 0) % 256 == end % 256;'''),
    _mutant('only the high octet of the read pointer is looked at',
            '''loadBigEndian<std::uint16_t>(ptrBuf, 0) == end;''',
            '''loadBigEndian<std::uint16_t>(ptrBuf, 0) / 256 == end / 256;'''),
    _mutant('a read pointer that moved at all counts as the end',
            '''loadBigEndian<std::uint16_t>(ptrBuf, 0) == end;''',
            '''loadBigEndian<std::uint16_t>(ptrBuf, 0) != static_cast<std::uint16_t>(end - txLen);'''),
    _mutant('the end of the SEND is taken to be behind the frame staged after it',
            '''        auto const end  = static_cast<std::uint16_t>(txWr - stagedLen_);''',
            '''        auto const end  = txWr;'''),
    _mutant('a frame costs the bus one request more',
            '''        writeRegisterByte(snCr, cmdSend, std::span{cmdBuf}.subspan(32, 8));
        sendInflight_ = true;
        txLen ''',
            '''        writeRegisterByte(0x0002, std::byte{0x1f}, std::span{cmdBuf}.subspan(40, 8));
        writeRegisterByte(snCr, cmdSend, std::span{cmdBuf}.subspan(32, 8));
        sendInflight_ = true;
        txLen '''),
    # The wait begins when SEND went to the bus; what a resync forgot is waited for (txSendGiven, txHaveFsr).
    _mutant('the wait of a SEND begins with the chain, not when its SEND went to the bus',
            '''        txStart = requestSentAt;
        if(''',
            '''        txStart = txStarted;
        if('''),
    # What a deadline leaves in the transmit memory (testWhatADeadlineLeftBehindDoesNotGoOutWithTheNextFrame).
    _mutant('what a deadline left behind goes out in one frame with the next',
            '''        if(readPointer != txWr) {''',
            '''        if(false) {'''),
    _mutant('a frame that got out at its deadline is sent again',
            '''        if(readPointer != txWr) {''',
            '''        if(fsr <= bufMask) {'''),
    _mutant('what a deadline left behind is waited for from its first SEND',
            '''        txStart = requestSentAt;
        txPollSent();''',
            '''        txPollSent();'''),
    _mutant('bus faults hide a transmitter that stopped',
            '''        txJudgeStandstill(readPointer);
''',
            '''        (void)readPointer;
'''),
    _mutant('a bus fault in the wait for a forgotten SEND begins that wait anew',
            '''        if(txWrValid) { txStart = Clock::now(); }''',
            '''        txStart = Clock::now();'''),
    # ... over the 16 bits of the pointer (testATornReadPointerOnItsWayIsNotTheEnd).
    _mutant('the end of the SEND is not taken in the 16 bits of the pointer',
            '''        auto const end  = static_cast<std::uint16_t>(txWr - stagedLen_);''',
            '''        auto const end  = txWr - stagedLen_;'''),
    _mutant('a read pointer past the end counts as the end',
            '''loadBigEndian<std::uint16_t>(ptrBuf, 0) == end;''',
            '''loadBigEndian<std::uint16_t>(ptrBuf, 0) >= end;'''),
    # A transmitter that stopped on a device that sends little (testAStoppedTransmitterIsFoundWithLittleToSend).
    _mutant('a standstill is kept in mind and never judged',
            '''        if(txStart - txStandstill_->since <= txStoppedTimeout) { return; }''',
            '''        if(txStart >= txStandstill_->since) { return; }'''),
    _mutant('two timeouts close together are a stopped transmitter',
            '''        if(txStart - txStandstill_->since <= txStoppedTimeout) { return; }
''',
            ''''''),
    _mutant('two timeouts are a standstill wherever the pointer is',
            '''        if(!txStandstill_ || txStandstill_->readPointer != readPointer) {''',
            '''        if(!txStandstill_) {'''),
    _mutant('a frame that got out does not end a standstill',
            '''            sendInflight_ = false;
            txStandstill_.reset();
''',
            '''            sendInflight_ = false;
'''),
    _mutant('a chip reset does not end a standstill',
            '''        sendInflight_ = false;
        txStandstill_.reset();
        dropStaged();
''',
            '''        sendInflight_ = false;
        dropStaged();
'''),
    # A send turn that waited lets the receive side in, and the send side in again after that.
    _mutant('nothing is received while the transmit memory is waited for',
            '''            txBusy    = false;
            txWaited_ = true;''',
            '''            txBusy = false;'''),
    _mutant('nothing is received between one send deadline and the next',
            '''            txBusy        = false;
            txWaited_     = true;''',
            '''            txBusy        = false;'''),
    _mutant('after one wait only the receive side gets a turn',
            '''!std::exchange(txWaited_, false) && ''',
            '''!txWaited_ && '''),
    _mutant('the reset for a transmit memory that stays full is not counted',
            '''            ++chainStalls;
            UC_LOG_W("w5500 raw: the transmit memory stays full''',
            '''            UC_LOG_W("w5500 raw: the transmit memory stays full'''),
    _mutant('a SEND goes out behind a resync, into the frame still going out',
            '''        if(fsr <= bufMask
''',
            '''        if(!hasRoom
'''),
    _mutant('behind a resync a frame that never gets out is waited for without end',
            '''        if(fsr <= bufMask
           && requestSentAt - txStart <= (hasRoom ? txSendTimeout : txStoppedTimeout))
''',
            '''        if(fsr <= bufMask)
'''),
    _mutant('the SEND whose own request failed is waited for from the one before it',
            '''        if(txWrValid) { txStart = Clock::now(); }
''',
            ''''''),
    # A transmitter that stopped (testATransmitterThatStoppedResetsTheChip).
    _mutant('a chip that sends nothing any more is kept',
            '''            UC_LOG_W("w5500 raw: the transmit memory stays full - re-initialising");
            ready_ = false;
            hw     = HwState::reset;
''',
            '''            txBusy = false;
'''),
    _mutant('a transmit memory that reads full once resets the chip',
            '''(hasRoom ? txSendTimeout : txStoppedTimeout)''',
            '''txSendTimeout'''),
    _mutant('the time the last request went to the bus is not kept',
            '''        requestSentAt = inFlightSince;
''',
            ''''''),
    # Late completions (P32): a request that ends `ok` late is waited for, inside the soft-resync bound.
    _mutant('a request goes out while the previous one is in flight',
            '''            if(commandInProgress) {
                // Spin only through SHORT transfers; yield through long ones.''',
            '''            if(commandInProgress && false) {
                // Spin only through SHORT transfers; yield through long ones.'''),
    _mutant('a late completion is taken for a wedged transfer',
            'if(ready_ && commandInProgress && now - inFlightSince > cmdSoftTimeout',
            'if(ready_ && commandInProgress && now - inFlightSince > cmdSoftTimeout / 5'),
    # The command queue's 1 ms (processCommandQ): a call that ends on it with the chain's steps queued is counted
    # (chain_cuts, testAChainCutAtTheQueuesMillisecondIsCounted), one that empties the queue is not.
    _mutant('a chain cut at the 1 ms is not counted',
            '''            if(end <= Clock::now()) {
                ++chainCuts;
                return;
            }''',
            '''            if(end <= Clock::now()) { return; }'''),
    _mutant('a call that empties the queue counts a cut',
            '''            std::visit([&](auto const& v) { handle(v); }, cmd);
        }
    }

    [[NET_HOT]] void handle(typename Commands::Yield) {}''',
            '''            std::visit([&](auto const& v) { handle(v); }, cmd);
        }
        ++chainCuts;
    }

    [[NET_HOT]] void handle(typename Commands::Yield) {}'''),
    # The ring without room for a full-size frame (ring_full_seen, testARingWithoutRoomForAFullFrameIsCounted).
    _mutant('a full ring is not counted',
            '''        if(rxRsr > (bufMask + 1) - rxFullRecordBytes) { rxRingFull(); }''', ''''''),
    _mutant('room for exactly one full frame counts as full',
            '''        if(rxRsr > (bufMask + 1) - rxFullRecordBytes) { rxRingFull(); }''',
            '''        if(rxRsr >= (bufMask + 1) - rxFullRecordBytes) { rxRingFull(); }'''),
    _mutant('a full frame takes no length in the ring',
            '''= 14 + 1500 + Kvasir::Wiznet::macRawLengthBytes;''',
            '''= 14 + 1500;'''),
    _mutant('a full ring is counted once a second, with its warning',
            '''        if(Clock::now() >= rxFullLogAt) {
            rxFullLogAt = Clock::now() + rxFullLogInterval;''',
            '''        --rxRingFullSeen;
        if(Clock::now() >= rxFullLogAt) {
            ++rxRingFullSeen;
            rxFullLogAt = Clock::now() + rxFullLogInterval;'''),
    # A size that never settled (Sn_RX_RSR read while frames come in, testASizeThatNeverSettledLosesNothing): the
    # smaller of the last two looks (testATornSizeReadsNoRecordOfTheLapBefore), a batch that ends in front of the
    # record the size ends in, a flush only to a size that settled.
    _mutant('the last look at a size that never settled is taken',
            '''        rxRsr = std::min(rxRsr, again);''',
            '''        rxRsr = again;'''),
    _mutant('the last look but one at a size that never settled is taken',
            '''        rxRsr = std::min(rxRsr, again);''', ''''''),
    _mutant('a size that never settled ends where a record does',
            '''            if(!rxRsrSettled()) {
                rxCommit();
                return;
            }''', ''''''),
    _mutant('a size that never settled is flushed to where the length makes no sense',
            '''            if(!rxRsrSettled()) {''',
            '''            if(!rxRsrSettled() && rxFrameLen >= 2 && rxFrameLen <= rxFrameBuf.size() + 2) {'''),
    _mutant('the looks of the batch before count for this one',
            '''        rxRsrTries = 0;
        rxRsr ''', '''        rxRsr '''),
    _mutant('a size that settled is taken for one that did not',
            '''return rxRsrTries < rxRsrMaxTries;''', '''return false;'''),
    _mutant('the last try counts as settled',
            '''return rxRsrTries < rxRsrMaxTries;''', '''return rxRsrTries <= rxRsrMaxTries;'''),
    _mutant('the records past the write pointer are read again',
            '''
           || remaining > bufMask + 1)''', ''')'''),
    _mutant('a flush stays in front of what it throws away',
            '''        rxRd                          = static_cast<std::uint16_t>(rxRd + remaining);''',
            '''        (void)remaining;'''),
    _mutant('what a flush throws away is not counted',
            '''        if(remaining <= bufMask + 1) { rxFlushedOctets += remaining; }
''', ''''''),
    _mutant('a read pointer taken back counts as octets lost',
            '''        if(remaining <= bufMask + 1) { rxFlushedOctets += remaining; }''',
            '''        rxFlushedOctets += remaining;'''),
    # A failed request and a yield end a call too, and neither is the 1 ms's cut (chain_cuts stays 0 through the
    # link wait and its failed request, testABringUpStartedOverWaitsTheWholePatienceForTheLink).
    _mutant('a failed request counts a chain cut',
            '''            if(busFailed.load(std::memory_order_relaxed)) { return; }''',
            '''            if(busFailed.load(std::memory_order_relaxed)) {
                ++chainCuts;
                return;
            }'''),
    _mutant('a yield counts a chain cut',
            '''            if(std::holds_alternative<typename Commands::Yield>(cmd)) { return; }''',
            '''            if(std::holds_alternative<typename Commands::Yield>(cmd)) {
                ++chainCuts;
                return;
            }'''),
    # Sending goes first while a frame is staged; a receive turn is due rxTurnInterval after the last one began, reads
    # what the ring held then, and the pass goes on with what is staged.
    _mutant('the receive turn is due after a second',
            '''rxTurnInterval = std::chrono::milliseconds{20};''',
            '''rxTurnInterval = std::chrono::milliseconds{1000};'''),
    _mutant('no receive turn is due while a frame is staged',
            '''                    bool const rxDue   = staged && Clock::now() >= rxTurnAt;''',
            '''                    bool const rxDue   = false;'''),
    _mutant('the receive turn is counted from the last frame sent',
            '''                        drainTx();
                    } else {''',
            '''                        drainTx();
                        rxTurnAt = Clock::now() + rxTurnInterval;
                    } else {'''),
    _mutant('a receive turn with nothing staged does not count',
            '''        if(host.countsAsTurn(rxTakesRing)) { rxTurnAt = rxStarted + rxTurnInterval; }''',
            '''        if(host.countsAsTurn(rxTakesRing) && txStage.front() != nullptr) {
            rxTurnAt = rxStarted + rxTurnInterval;
        }'''),
    _mutant('the receive turn stays due until the ring is empty',
            '''        if(host.countsAsTurn(rxTakesRing)) { rxTurnAt = rxStarted + rxTurnInterval; }''',
            '''        if(host.countsAsTurn(rxTakesRing) && rxRsr < 2) { rxTurnAt = rxStarted + rxTurnInterval; }'''),
    _mutant('a receive turn that was due reads one batch',
            '''           && (++rxBatchFrames < rxBatchMaxFrames || rxTakesRing))''',
            '''           && ++rxBatchFrames < rxBatchMaxFrames)'''),
    _mutant('a receive turn that was due reads what arrives meanwhile',
            '''    [[NET_HOT]] void rxFinished() { rxDone(); }''',
            '''    [[NET_HOT]] void rxFinished() {
        rxDone();
        if(rxTakesRing && rxRsr >= 2) {
            pumpRx();
            rxTakesRing = true;
        }
    }'''),
    _mutant('a due receive turn that finds nothing ends the pass',
            '''                    if(!linkDue && !txDue && !rxDue && !rxGotFrame) { break; }''',
            '''                    if(!linkDue && !txDue && !rxGotFrame) { break; }'''),
    # The model's reset pulse ends what a fault left in the chip: a case that ends the fault itself says nothing of it.
    {'name': 'a reset pulse leaves the chip deaf', 'file': 'test/net/W5500Harness.hpp',
     'old': '            resetRegisters();\n            deaf = false;\n',
     'new': '            resetRegisters();\n',
     'target': 'test_w5500_raw', 'command': ['{build}/net/test_w5500_raw']},
    {'name': 'a reset pulse leaves the chip ignoring OPEN', 'file': 'test/net/W5500Harness.hpp',
     'old': '            if(hardResets < openAfterPulses) { return; }\n',
     'new': '            if(openAfterPulses != 0) { return; }\n',
     'target': 'test_w5500_raw', 'command': ['{build}/net/test_w5500_raw']},
    _mutant('a batch beside a source puts the next turn off',
            '''        if(host.countsAsTurn(rxTakesRing)) { rxTurnAt = rxStarted + rxTurnInterval; }''',
            '''        if(host.countsAsTurn(rxTakesRing) || !rxTakesRing) {
            rxTurnAt = rxStarted + rxTurnInterval;
        }'''),
    _mutant('a batch that is not due never puts the next turn off',
            '''        if(host.countsAsTurn(rxTakesRing)) { rxTurnAt = rxStarted + rxTurnInterval; }''',
            '''        if(host.countsAsTurn(rxTakesRing) && rxTakesRing) { rxTurnAt = rxStarted + rxTurnInterval; }'''),
    _mutant('a resync gives nothing back of the batch it cuts',
            '''        bool const owed = rxBusy && rxConsumed != 0;''',
            '''        bool const owed = false;'''),
    _mutant('a resync gives back what an earlier batch read',
            '''        bool const owed = rxBusy && rxConsumed != 0;''',
            '''        bool const owed = rxConsumed != 0;'''),
    _mutant('a batch begins while a resync gives back the last one',
            '''        rxBusy          = owed;''',
            '''        rxBusy          = false;'''),
    _mutant('a resync gives a batch back once, through or not',
            '''        rxBusy          = owed;''',
            '''        rxBusy          = owed;
        struct Once { std::uint16_t& octets; ~Once() { octets = 0; } } const once{rxConsumed};'''),
    _mutant('a resync owes the chip a read pointer and does not write it',
            '''        if(owed) { rxCommit(); }''',
            ''''''),
    _mutant('a batch counts what the one before it read until it knows the size',
            '''        rxBatchFrames = 0;
        rxConsumed    = 0;''',
            '''        rxBatchFrames = 0;'''),
]

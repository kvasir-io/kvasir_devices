"""Mutants the test `test_ch390_raw` has to notice (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/Ch390/Ch390Raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_ch390_raw',
            'command': ['{build}/net/test_ch390_raw']}


MUTANTS = [
    # The reset of the receive addresses, checked against the chip's write address.
    _mutant('reception goes on whatever the write address says',
            '''        if(writeAddress == receiveRingBegin) {
            queueWrite(0, Register::receiveControl, receiveConfiguration);''',
            '''        if(writeAddress == receiveRingBegin || true) {
            queueWrite(0, Register::receiveControl, receiveConfiguration);'''),
    _mutant('a reset that did not take is waited out, not issued again',
            '''                     writeAddress);
            resetReceiveAddresses();''',
            '''                     writeAddress);
            rxRecoveryPause();'''),
    _mutant('a repeated reset is not counted',
            '''            ++rxResetTries_;
            ++rxResetRepeats;''',
            '''            ++rxResetTries_;'''),
    _mutant('one try more than the bound',
            '''        if(rxResetTries_ < receiveResetTries) {''',
            '''        if(rxResetTries_ <= receiveResetTries) {'''),
    _mutant('one try fewer than the bound',
            '''        if(rxResetTries_ < receiveResetTries) {''',
            '''        if(rxResetTries_ + 1 < receiveResetTries) {'''),
    _mutant('the tries are never used up',
            '''            ++rxResetTries_;
            ++rxResetRepeats;''',
            '''            ++rxResetRepeats;'''),
    _mutant('a recovery starts with the tries of the one before',
            '''        rxRecoveryPending_ = true;
        rxResetTries_      = 0;''',
            '''        rxRecoveryPending_ = true;'''),
    _mutant('a write address no reset moves is not counted',
            '''        // resets all of it. Counted with the rings that had to be thrown away - it is one.
        ++rxPointerResets;''',
            '''        // resets all of it. Counted with the rings that had to be thrown away - it is one.'''),
    _mutant('a write address no reset moves switches reception on',
            '''        auto const now = Clock::now();
        restart(now);
    }

    void rxRecovered() {''',
            '''        queueWrite(0, Register::receiveControl, receiveConfiguration);
        then(&Ch390Raw::rxRecovered);
    }

    void rxRecovered() {'''),
    # An overflow costs the frames there was no room for: no reset, and it is over once the ring was read empty.
    _mutant('a ring read empty behind an overflow has its addresses reset',
            '''            rxOverflowUnread_ = false;
            if(rxBatchCount == 0''',
            '''            if(rxOverflowUnread_) {
                startPointerRecovery();
                return;
            }
            if(rxBatchCount == 0'''),
    _mutant('an overflow stays open once the ring was read empty',
            '''            rxOverflowUnread_ = false;
            if(rxBatchCount == 0''',
            '''            if(rxBatchCount == 0'''),
    _mutant('a ring that does not parse behind an overflow is not reset',
            '''        if(rxOverflowUnread_) {
            startPointerRecovery();
            return;''',
            '''        if(rxOverflowUnread_) {
            rxRecoveryPending_ = false;
            rxDone();
            return;'''),
    _mutant('a ring that does not parse behind an overflow counts as a lost one',
            '''        if(rxOverflowUnread_) {
            startPointerRecovery();
            return;''',
            '''        if(false) {
            startPointerRecovery();
            return;'''),
    # A status bit that stays set: an empty ring is told from a lost read address by the chip's two addresses.
    _mutant('a status bit set over an empty ring is a lost ring',
            '''        if(rxLostUncounted_ && readAddress == writeAddress && readAddress == rxRecordStart_) {''',
            '''        if(rxLostUncounted_ && readAddress != writeAddress && readAddress == rxRecordStart_) {'''),
    _mutant('the write address is not asked: a record that is stored and not seen is a stale bit',
            '''        if(rxLostUncounted_ && readAddress == writeAddress && readAddress == rxRecordStart_) {''',
            '''        if(rxLostUncounted_ && (readAddress == writeAddress || true)
           && readAddress == rxRecordStart_) {'''),
    _mutant("the driver's own account of the read address is not asked",
            '''        if(rxLostUncounted_ && readAddress == writeAddress && readAddress == rxRecordStart_) {''',
            '''        if(rxLostUncounted_ && readAddress == writeAddress) {'''),
    _mutant('a stale status bit is not counted',
            '''            rxLostUncounted_ = false;
            ++rxReadyStale;''',
            '''            rxLostUncounted_ = false;'''),
    _mutant('a stale status bit resets nothing',
            '''                     readAddress);
            startPointerRecovery();
            return;''',
            '''                     readAddress);
            rxRecoveryPending_    = false;
            rxReadyWithoutRecord_ = 0;
            rxDone();
            return;'''),
    _mutant('what the status alone said is counted before the addresses are read, too',
            '''        if(!byStatusAlone) { ++rxPointerResets; }''', '''        ++rxPointerResets;'''),
    _mutant('a ring that does not parse waits for the addresses to be counted, and is not',
            '''        rxLostUncounted_ = byStatusAlone;
        if(!byStatusAlone) { ++rxPointerResets; }''',
            '''        rxLostUncounted_ = false;
        if(!byStatusAlone) { ++rxPointerResets; }'''),
    _mutant('a report a bus fault cut short is not counted',
            '''        if(rxLostUncounted_) {
            rxLostUncounted_ = false;
            ++rxPointerResets;
        }
        rxRecoveryPending_ = true;
        rxResetTries_      = 0;''',
            '''        rxLostUncounted_   = false;
        rxRecoveryPending_ = true;
        rxResetTries_      = 0;'''),
    # Each bring-up waits the whole link patience: one started over in the middle of a wait does not inherit it.
    _mutant('a bring-up started over keeps what was left of the link wait',
            '''        linkDeadline_.clear();
        // Software reset (DS 5.1).''',
            '''        // Software reset (DS 5.1).'''),
    # The patience itself: 4 s, not less, not more.
    _mutant('the link patience is half a second short',
            '''std::chrono::milliseconds linkPatience{4000};''',
            '''std::chrono::milliseconds linkPatience{3500};'''),
    _mutant('the link patience is half a second long',
            '''std::chrono::milliseconds linkPatience{4000};''',
            '''std::chrono::milliseconds linkPatience{4500};'''),
    # The command-queue watchdog counts in-flight time only: a queue that holds work with nothing on the bus waits for
    # the driver, however long the application stays away from poll().
    _mutant('the queue watchdog counts a queue with nothing in flight',
            '''        if(commandInProgress && !commandQ.empty()
           && now - inFlightSince > timings.commandQueueDeadline)''',
            '''        if(!commandQ.empty()
           && now - inFlightSince > timings.commandQueueDeadline)'''),
    _mutant('the in-flight clock is not started where a request goes out',
            '''        frameOpen_    = true;
        inFlightSince = Clock::now();''',
            '''        frameOpen_    = true;'''),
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
            '''        if(ready_ && commandInProgress && now - inFlightSince > timings.softResync
           && !faults().armed(Kvasir::Net::FaultKind::cmdQStall))''',
            '''        if(ready_ && commandInProgress && now - inFlightSince > timings.softResync)'''),
    _mutant('the injected wedge starts no in-flight clock',
            '''                inFlightSince     = Clock::now();
                commandInProgress = true;
                UC_LOG_W("ch390: FAULT spi_wedge - abandoning the bus");''',
            '''                commandInProgress = true;
                UC_LOG_W("ch390: FAULT spi_wedge - abandoning the bus");'''),
    # A chain whose next steps are still queued is the queue's, not the chain watchdog's.
    _mutant('a chain with its steps queued is a chain stall',
            '''            if(commandQ.empty()
               && ((rxBusy && now - rxStarted > timings.chainDeadline)
                   || (txBusy && now - txStarted > timings.chainDeadline)))''',
            '''            if((rxBusy && now - rxStarted > timings.chainDeadline)
               || (txBusy && now - txStarted > timings.chainDeadline))'''),
    # The bound is past 250 ms of in-flight time, not at it; the stall it counts is answered; and a request in flight
    # through a gap was in flight all the time - the first pass back counts it.
    _mutant('the queue watchdog fires at the deadline, not past it',
            '''           && now - inFlightSince > timings.commandQueueDeadline)''',
            '''           && now - inFlightSince >= timings.commandQueueDeadline)'''),
    _mutant('a command-queue stall is counted, not answered',
            '''            if constexpr(requires { SPI::logLastTimeout(); }) { SPI::logLastTimeout(); }
            restart(now);''',
            '''            if constexpr(requires { SPI::logLastTimeout(); }) { SPI::logLastTimeout(); }'''),
    _mutant('a gap with a request in flight restarts its in-flight clock',
            '''        auto const now = Clock::now();
        if(!started_) {''',
            '''        auto const now = Clock::now();
        if(commandInProgress && now - inFlightSince > std::chrono::seconds{1}) { inFlightSince = now; }
        if(!started_) {'''),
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
    # A continuation judges the read in front of it on when that read went to the bus, not on now: a request the chip
    # cleared in a loop gap is no stopped transmitter, and one that never clears is still one.
    _mutant('a transmit wait is judged on now, not on when its TCR read went to the bus',
            '''        } else if(requestSentAt - txWaitStarted > timings.transmitDeadline) {
            transmitterStopped();
        } else {
            // Still sending''',
            '''        } else if(txStarted - txWaitStarted > timings.transmitDeadline) {
            transmitterStopped();
        } else {
            // Still sending'''),
    _mutant("a transmit recovery's wait is judged on now, not on when its TCR read went to the bus",
            '''        } else if(requestSentAt - txWaitStarted > timings.transmitDeadline) {
            // judged on when the read went to the bus''',
            '''        } else if(txStarted - txWaitStarted > timings.transmitDeadline) {
            // judged on when the read went to the bus'''),
    _mutant('the time the last request went to the bus is not kept',
            '''        requestSentAt = inFlightSince;
''',
            ''''''),
    # The transmit write address, read back at the housekeeping turn against the lengths written since the last reset
    # of the transmit addresses: a memory write the chip took short is found and ended by that reset, and a write
    # address where the frames put it - through the memory's end, after a resync, after a re-initialisation - is not.
    _mutant('the write address read back is never compared',
            '''        if(housekeepingRead_ && txAddressChecked_) { checkTransmitAddress(); }''',
            ''''''),
    _mutant('a write address astray is not counted',
            '''        if(writeAddress == txWriteAt_) { return; }
        ++txAddressResets;''',
            '''        if(writeAddress == txWriteAt_) { return; }'''),
    _mutant('a write address astray is counted and left as it is',
            '''          txWriteAt_);
        txPointerDirty_ = true;''',
            '''          txWriteAt_);'''),
    _mutant('a written frame does not move the account on',
            '''        txWriteAt_    = static_cast<std::uint16_t>((txWriteAt_ + txLength_) % transmitBufferBytes);
''',
            ''''''),
    _mutant('the account does not return to 0 at the end of the transmit memory',
            '''(txWriteAt_ + txLength_) % transmitBufferBytes)''',
            '''(txWriteAt_ + txLength_) % 0x4000)'''),
    _mutant('the reset of the transmit addresses leaves the account where it was',
            '''            txPointerDirty_ = false;
            txWriteAt_      = 0;''',
            '''            txPointerDirty_ = false;'''),
    _mutant('a re-initialisation leaves the account where it was',
            '''        txWriteAt_            = 0;   // the configuration resets the transmit addresses
''',
            ''''''),
    _mutant('the write address is compared while its reset is already due',
            '''            txAddressChecked_ = !txPointerDirty_;''',
            '''            txAddressChecked_ = true;'''),
    # Late completions (P32): a request that ends `ok` late is waited for, inside the soft-resync bound.
    _mutant('a request goes out while the previous one is in flight',
            'if(commandInProgress) { continue; }', 'if(commandInProgress && false) { continue; }'),
    _mutant('a late completion is taken for a wedged transfer',
            'if(ready_ && commandInProgress && now - inFlightSince > timings.softResync',
            'if(ready_ && commandInProgress && now - inFlightSince > timings.softResync / 5'),
    # The command queue's budget (processCommandQ): a call that ends on it with the chain not over is counted
    # (chain_cuts, testAChainCutAtTheQueuesBudgetIsCounted), one that empties the queue is not.
    _mutant('a chain cut at the budget is not counted',
            '''
        ++chainCuts;
    }''', '''
    }'''),
    _mutant('a call that empties the queue counts a cut',
            '''            if(commandQ.empty()) { return; }''',
            '''            if(commandQ.empty()) {
                ++chainCuts;
                return;
            }'''),
    # A failed request and a yield end a call too, and neither is the budget's cut (chain_cuts stays 0 through the
    # link wait and its failed request, testABringUpStartedOverWaitsTheWholePatienceForTheLink; the TXREQ waits of
    # testTheNextRequestWaitsForThePreviousOneToClear).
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
    # Flow control: FCR and FCTR in the configuration, the pause advertisement and the negotiation restart in the PHY
    # (testBringUpAdvertisesPauseFrames, testEveryBringUpAdvertisesPauseFramesAgain,
    # testAPhyWriteThatNeverEndsIsGivenUpAndTheLinkComes, testWithoutPauseFramesThePhyIsLeftAlone).
    _mutant('no pause frames sent (TXPEN off)',
            '''pauseFrames ? FlowControl::transmitPauses | FlowControl::enable : std::byte{0});''',
            '''pauseFrames ? FlowControl::enable : std::byte{0});'''),
    _mutant('the partner\'s pause frames ignored (FLCE off)',
            '''pauseFrames ? FlowControl::transmitPauses | FlowControl::enable : std::byte{0});''',
            '''pauseFrames ? FlowControl::transmitPauses : std::byte{0});'''),
    _mutant('flow control on whatever the traits say',
            '''pauseFrames ? FlowControl::transmitPauses | FlowControl::enable : std::byte{0});''',
            '''FlowControl::transmitPauses | FlowControl::enable);'''),
    _mutant('the PHY written whatever the traits say',
            '''                 pauseFrames ? &Ch390Raw::initPhyWrite : &Ch390Raw::initConfigure);''',
            '''                 &Ch390Raw::initPhyWrite);'''),
    _mutant('pause not advertised',
            '''                                               .value = PhyAdvertisement::defaults
                                                      | PhyAdvertisement::pause};''',
            '''                                               .value = PhyAdvertisement::defaults};'''),
    _mutant('the negotiation not restarted',
            '''                                                   .value = PhyBasicControl::defaults
                                                          | PhyBasicControl::restartNegotiation};''',
            '''                                                   .value = PhyBasicControl::defaults};'''),
    _mutant('the negotiation restarted before the advertisement is written',
            '''phyConfiguration{advertisePause, restartNegotiation};''',
            '''phyConfiguration{restartNegotiation, advertisePause};'''),
    _mutant('only the first PHY write',
            '''        then(++phyWriteIndex_ < phyConfiguration.size() ? &Ch390Raw::initPhyWrite''',
            '''        then(++phyWriteIndex_ < 1 ? &Ch390Raw::initPhyWrite'''),
    _mutant('the PHY writes start where the last bring-up ended',
            '''        configIndex_   = 0;
        phyWriteIndex_ = 0;''',
            '''        configIndex_   = 0;'''),
    _mutant('a PHY write without the PHY\'s address',
            '''                   PhyAddress::internalPhy
                     | (static_cast<std::byte>(write.reg) & PhyAddress::registerNumber));''',
            '''                   (static_cast<std::byte>(write.reg) & PhyAddress::registerNumber));'''),
    _mutant('a PHY write not waited for (ERRE)',
            '''        if((phyControlRead_ & PhyControl::busy) != std::byte{0}) {
            if(++phyBusyReads_ < phyBusyReadLimit) {
                queueRead(0, Register::phyControl, phyControlRead_);
                then(&Ch390Raw::initPhyWriteDone);''',
            '''        if((phyControlRead_ & PhyControl::busy) != std::byte{0} && phyBusyReads_ < 0) {
            if(++phyBusyReads_ < phyBusyReadLimit) {
                queueRead(0, Register::phyControl, phyControlRead_);
                then(&Ch390Raw::initPhyWriteDone);'''),
    _mutant('a PHY write given up after one busy read',
            '''            if(++phyBusyReads_ < phyBusyReadLimit) {
                queueRead(0, Register::phyControl, phyControlRead_);
                then(&Ch390Raw::initPhyWriteDone);''',
            '''            if(++phyBusyReads_ < 1) {
                queueRead(0, Register::phyControl, phyControlRead_);
                then(&Ch390Raw::initPhyWriteDone);'''),
    _mutant('EPCR\'s write command left set',
            '''        queueWrite(0, Register::phyControl, std::byte{0});
        then(++phyWriteIndex_''',
            '''        then(++phyWriteIndex_'''),
    _mutant('a PHY write given up is not counted',
            '''        ++phyWatch.accessTimeouts;
        UC_LOG_W(''',
            '''        UC_LOG_W('''),
    _mutant('a PHY write given up stops bring-up',
            '''            initPhyWriteGivenUp();
        }''',
            '''            initPhyWriteGivenUp();
            return;
        }'''),
    _mutant('the log names the wrong PHY register',
            '''std::to_underlying(phyConfiguration[phyWriteIndex_].reg),''',
            '''std::to_underlying(phyConfiguration[0].reg),'''),
    _mutant('the thresholds left at the reset values (HWOT 3 KiB)',
            '''add(Register::flowControlThreshold, FlowControlThreshold::pauseBelow4KiBResumeAbove8KiB);''',
            '''add(Register::flowControlThreshold, std::byte{0x38});'''),
    _mutant('HWOT 5 KiB',
            '''add(Register::flowControlThreshold, FlowControlThreshold::pauseBelow4KiBResumeAbove8KiB);''',
            '''add(Register::flowControlThreshold, std::byte{0x58});'''),
    # The model's NCR.RST ends what a fault left in the chip: a case that ends the fault itself says nothing of it.
    {'name': 'NCR.RST leaves the transmitter stopped', 'file': 'test/net/Ch390Harness.hpp',
     'old': '        transmitterStopped = false;\n        deaf               = false;\n',
     'new': '        deaf               = false;\n',
     'target': 'test_ch390_raw', 'command': ['{build}/net/test_ch390_raw']},
    {'name': 'NCR.RST leaves the chip deaf', 'file': 'test/net/Ch390Harness.hpp',
     'old': '        deaf               = false;\n        resetsDuringAFrame = 0;\n',
     'new': '        resetsDuringAFrame = 0;\n',
     'target': 'test_ch390_raw', 'command': ['{build}/net/test_ch390_raw']},
    {'name': 'NCR.RST leaves the receive addresses stuck', 'file': 'test/net/Ch390Harness.hpp',
     'old': '        deaf               = false;\n        resetsDuringAFrame = 0;\n',
     'new': '        deaf               = false;\n',
     'target': 'test_ch390_raw', 'command': ['{build}/net/test_ch390_raw']},
    # Sending goes first while a frame is staged; a receive turn is due rxTurnInterval after the last one began, reads
    # what the memory held then, and the pass goes on with what is staged.
    _mutant('the receive turn is due after a second',
            '''rxTurnInterval = std::chrono::milliseconds{20};''',
            '''rxTurnInterval = std::chrono::milliseconds{1000};'''),
    _mutant('no receive turn is due but the status turn',
            '''                    bool const rxDue     = Clock::now() >= rxTurnAt_;''',
            '''                    bool const rxDue     = false;'''),
    _mutant('the receive turn is counted from the last frame sent',
            '''        txBusy        = true;
        txStarted     = Clock::now();
        txChainFrames = 0;''',
            '''        txBusy        = true;
        txStarted     = Clock::now();
        rxTurnAt_     = txStarted + rxTurnInterval;
        txChainFrames = 0;'''),
    _mutant('a receive turn with nothing staged does not count',
            '''        if(host.countsAsTurn(rxTurnWasDue_)) { rxTurnAt_ = rxStarted + rxTurnInterval; }''',
            '''        if(host.countsAsTurn(rxTurnWasDue_) && txStage.front() != nullptr) {
            rxTurnAt_ = rxStarted + rxTurnInterval;
        }'''),
    _mutant('the receive turn stays due until the memory is empty',
            '''        if(host.countsAsTurn(rxTurnWasDue_)) { rxTurnAt_ = rxStarted + rxTurnInterval; }''',
            '''        if(host.countsAsTurn(rxTurnWasDue_)
           && (statusByte_ & NetworkStatus::receiveReady) == std::byte{0})
        {
            rxTurnAt_ = rxStarted + rxTurnInterval;
        }'''),
    _mutant('a receive turn that was due reads one batch',
            '''        if(++rxBatchCount < receiveBatchFrames || rxTurnLeft_ != 0) {''',
            '''        if(++rxBatchCount < receiveBatchFrames) {'''),
    _mutant('a receive turn that was due reads as much as the memory can hold',
            '''            if(rxTurnWasDue_) { rxTurnLeft_ = unreadOctets(); }''',
            '''            if(rxTurnWasDue_) { rxTurnLeft_ = receiveRingBytes; }'''),
    _mutant('a receive turn that was due takes an old write address',
            '''        if(housekeeping || rxTurnWasDue_) {''',
            '''        if(housekeeping) {'''),
    _mutant("what the memory holds past its end is not counted",
            '''        std::size_t const past         = writeAddress > rxRecordStart_ ? 0 : receiveRingBytes;''',
            '''        std::size_t const past         = 0;'''),
    _mutant('a receive turn is due the moment the link is up',
            '''            rxTurnAt_ = Clock::now() + rxTurnInterval;
            ready_    = true;''',
            '''            rxTurnAt_ = Clock::now();
            ready_    = true;'''),
    _mutant('a batch beside a source puts the next turn off',
            '''        if(host.countsAsTurn(rxTurnWasDue_)) { rxTurnAt_ = rxStarted + rxTurnInterval; }''',
            '''        if(host.countsAsTurn(rxTurnWasDue_) || !rxTurnWasDue_) {
            rxTurnAt_ = rxStarted + rxTurnInterval;
        }'''),
    _mutant('a batch that is not due never puts the next turn off',
            '''        if(host.countsAsTurn(rxTurnWasDue_)) { rxTurnAt_ = rxStarted + rxTurnInterval; }''',
            '''        if(host.countsAsTurn(rxTurnWasDue_) && rxTurnWasDue_) {
            rxTurnAt_ = rxStarted + rxTurnInterval;
        }'''),
]

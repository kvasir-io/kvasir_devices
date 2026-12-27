"""Mutants the test `test_sim_tcp` has to notice (tools/net_mutate.py)."""


# The arena rings of a connection (TcpConnection.hpp), both: they start without a reservation.
_RINGS = '''                           ArenaRing<Arena, Traits::tcpTxBytes, 0, Traits::tcpArenaFloor>,
                           ByteRing<Traits::tcpTxBytes>>;
    using RxStorage = std::conditional_t<
      Traits::tcpSharedArena,
      ArenaRing<Arena, Traits::tcpRxBytes, 0, Traits::tcpArenaFloor, Traits::tcpArenaRxFirst>,'''

MUTANTS = [
    {
        'name': 'exact: an overlapping retransmission is taken whole',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''auto                fresh = segment.data.subspan(skip);''',
        'new': '''auto                fresh = segment.data.subspan(skip - skip);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'accounted: a segment with a bad checksum is dropped without a counter',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            // every drop counter at zero, and TCP simply not working.
            ++host().stats.framesDroppedChecksum;''',
        'new': '''            // every drop counter at zero, and TCP simply not working.''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'closed: the linger never ends',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.state == TcpState::timeWait) {
                if(connection.timeWaitDeadline.reached(now)) {''',
        'new': '''            if(connection.state == TcpState::timeWait) {
                if(false && connection.timeWaitDeadline.reached(now)) {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'in time: a retransmission timeout is never under five seconds',
        'file': 'src/kvasir/Net/NetTraits.hpp',
        'old': '''static constexpr std::chrono::milliseconds tcpRtoMin{200};''',
        'new': '''static constexpr std::chrono::milliseconds tcpRtoMin{5000};''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'well-formed: a reserved bit is set in every segment',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''buf[12] = static_cast<std::byte>((hdr / 4) << 4);''',
        'new': '''buf[12] = static_cast<std::byte>(((hdr / 4) << 4) | 1U);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'the zero-window probe is not counted as sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''connection.sndMax = connection.sndUna + static_cast<std::uint32_t>(seglen);''',
        'new': '''connection.sndMax = connection.sndMax;''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'a lingering connection never gives its slot up',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''{ taken = lingering; }''',
        'new': '''{ taken = nullptr; }''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'churn'],
    },
    {
        'name': 'quiet wire: every pure acknowledgement is sent twice',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        return handedOn(emit(connection,
                             tcp_flag::ack,''',
        'new': '''        emit(connection,
             tcp_flag::ack,
             persisting(connection) ? connection.sndNxt : highestSent(connection),
             {},
             now);
        return handedOn(emit(connection,
                             tcp_flag::ack,''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--seeds', '1', '2'],
    },
    {
        'name': 'strides: the loop stays in strides when frames move',
        'file': 'test/net/SimNet.hpp',
        'old': '''        step            = idle ? std::min(stride, step * 2) : std::chrono::milliseconds{1};''',
        'new': '''        step            = idle ? std::min(stride, step * 2) : stride;''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'strides: the last step goes past the limit',
        'file': 'test/net/SimNet.hpp',
        'old': '''        Clock::advance(std::min<std::chrono::milliseconds>(step, end - Clock::now()));''',
        'new': '''        Clock::advance(step);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'strides: the default is two milliseconds a pass',
        'file': 'test/net/SimNet.hpp',
        'old': '''stride = std::chrono::milliseconds{1}) {''',
        'new': '''stride = std::chrono::milliseconds{2}) {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'memory wire: a queue of two frames',
        'file': 'test/net/MemoryFrames.hpp',
        'old': '''    static constexpr std::size_t queueFrames = 256;''',
        'new': '''    static constexpr std::size_t queueFrames = 2;''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    # The scarce scenarios (Size::scarce): what a SACK block reported stays (Station::checkReported, OptionCheck).
    {
        'name': 'kept: a reported block may be given up',
        'file': 'src/kvasir/Net/TcpOutOfOrder.hpp',
        'old': '''                if(block.told) { continue; }
''',
        'new': '''''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'scarce'],
    },
    # test_arena's mutant of the first take, seen by two nodes: ten clients, two more than the eight connections that
    # keep a block each, so rings holding nothing and rings holding one block of a segment's two both come to it.
    {
        'name': 'kept: a ring holding less than its first take is promised it on top',
        'file': 'src/kvasir/Net/ArenaRing.hpp',
        'old': '''            return std::max({grown, one, std::min(firstBlocks - held, left)});''',
        'new': '''            return std::max(one, grown + std::min(firstBlocks - held, left));''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'scarce, ten clients'],
    },
    # A hold that never ends: connections give up where a client reads only once the others have their bytes, 9 of the
    # seeds 1 to 60; the other scarce cells show none. All 60 run, here and below: one seed pinned went silent with
    # every change of the traffic. test_tcp_no_renege kills all three mutants of the hold as well, and the third, a hold
    # the drain made taken for none, alone: no scarce cell of either family shows it within 60 seeds.
    {
        'name': 'scarce: a held-back acknowledgement waits for room for ever',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(holdEnds(connection, now)) {''',
        'new': '''                if(false && holdEnds(connection, now)) {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'scarce, late reader', '--profile',
                    'reorder 20 % by 3 ms', '--family', '4', '--seeds', '1', '60'],
    },
    # A hold the drain resolved, left standing, lets a later segment end a new hold before the peer heard of it: an
    # acknowledgement stops inside reported data with no holding one before it (OptionCheck: reneging). 11 of the 60.
    {
        'name': 'scarce: what the drain took in still counts as held back',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            bool const held = drained.heldBack || (heldBack && connection.rcvNxt == beforeDrain);''',
        'new': '''            bool const held = drained.heldBack || (heldBack && connection.rcvNxt == connection.rcvNxt);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'scarce, ten clients', '--profile', 'loss 5 %',
                    '--family', '4', '--seeds', '1', '60'],
    },
    # What counts as reported is what left in a SACK option, not only the stack's own marks (Station::checkReported):
    # the newest block reported, never marked, is the one eviction gives up.
    {
        'name': 'reported: the newest block a SACK option carries is not marked as reported',
        'file': 'src/kvasir/Net/TcpOutOfOrder.hpp',
        'old': '''                for(std::size_t index = 0; index < reporting; ++index) {
                    if(seqLeq(into[index].left, block.seq) && seqLeq(end, into[index].right)) {''',
        'new': '''                for(std::size_t index = 1; index < reporting; ++index) {
                    if(seqLeq(into[index].left, block.seq) && seqLeq(end, into[index].right)) {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'scarce'],
    },
    {
        'name': 'the end of a connection has a minute on a wire without a limit too',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''setup.limit ? 60s : closeTakes<ClientSizing>,''',
        'new': '''60s,''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    # The late reader reads once every other client is done - back, or ended without its bytes (Crowd::service in
    # SimTransfer.hpp). Waiting for "back" alone, it waited for ever when another client failed: seed 98 of
    # 'scarce, late reader' at 5 % loss neither finished nor failed (aFailedClientDoesNotHoldUpTheLateReader; the
    # seed left onceFailed when round four's merge moved the draws).
    {
        'name': 'late reader: a client that failed is not done',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''return job->allBackAt().has_value() || job->ended();''',
        'new': '''return job->allBackAt().has_value() || (job->ended() && false);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'late reader: waits for the others to end, not for their bytes',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''return job->allBackAt().has_value() || job->ended();''',
        'new': '''return job->ended();''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'late reader: waits for itself as well',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''std::all_of(jobs_.begin(), jobs_.end() - 1, [](auto const& job) {''',
        'new': '''std::all_of(jobs_.begin(), jobs_.end(), [](auto const& job) {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'late reader: reads from the start',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''job->service(tick, job != jobs_.back() || othersDone);''',
        'new': '''job->service(tick, job != jobs_.back() || othersDone || lateReader_);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    # ... and a client with its bytes back is done while its connection still lingers: waiting for the others' ends
    # (the mutant above) survived every check until aFailedClientDoesNotHoldUpTheLateReader's third client and
    # theLateReaderStartsOnceTheOthersHaveTheirBytes (the clean cell's limit has room for it).
    {
        'name': 'late reader: waits for the bytes and the end',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''return job->allBackAt().has_value() || job->ended();''',
        'new': '''return job->allBackAt().has_value() && job->ended();''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    # A slot's rings start with a reservation again, so an open in SYN-SENT and the connection asking at its third leg
    # count among the reserving (Tcp::mayReserve). Since RFC 6298 (5.7) the bug's three sizes of
    # tenClientsFinishAtOtherSizes pass with it; IPv6 at 220 000 octets and IPv4 at 100 000 did not until a ring of a
    # direction that has ended came to give its reservation back (TcpConnection::finishReservations): then no size of
    # that cell from 60 000 to 300 000 does. test_tcp_reserving holds each ring's half by itself.
    {
        'name': "a slot's rings start with a reservation",
        'file': 'src/kvasir/Net/TcpConnection.hpp',
        'old': _RINGS,
        'new': _RINGS.replace(', 0,', ', Traits::tcpArenaReserved,'),
        'target': 'test_tcp_reserving',
        'command': ['{build}/net/test_tcp_reserving'],
    },
    # Data in the window offered before is taken though the queue reports less room now (RFC 9293 section 3.8.6,
    # SHLD-14): judged by the room alone, the tail of a flight the peer was allowed is dropped and repaired.
    {
        'name': 'a segment inside the promised window is judged by the room alone',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '            return std::max<std::size_t>(room, connection.rcvAdv - connection.rcvNxt);\n',
        'new': '            return room;\n',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    # FlowCheck (P08), on every frame of the simulation: each rule against a stack that breaks it.
    {
        'name': 'FlowCheck pastTheWindow: the sender takes a segment more than the peer offered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''          = connection.sndWnd > inFlight ? (connection.sndWnd - inFlight) : 0U;''',
        'new': '''          = connection.sndWnd + 1448U > inFlight ? (connection.sndWnd + 1448U - inFlight) : 0U;''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'FlowCheck shrunkWindow: the window offered is the room alone, not what was promised',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        return std::max(offerableRoom(connection), promised);''',
        'new': '''        return promised != 0 ? offerableRoom(connection) : offerableRoom(connection);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'FlowCheck repeatedAck: a delayed acknowledgement come due goes out twice',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpDelayedAcksSent;''',
        'new': '''                ++host().stats.tcpDelayedAcksSent;
                sendAck(connection, now);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'FlowCheck ackNotInTime: the delayed acknowledgement waits fifteen times as long',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!connection.ackDueAt.set()) { connection.ackDueAt = now + Traits::tcpDelayedAck; }''',
        'new': '''            if(!connection.ackDueAt.set()) {
                connection.ackDueAt = now + 15 * Traits::tcpDelayedAck;
            }''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'FlowCheck ackNotAtOnce: data ahead of a hole waits for the delay',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            // the peer's fast retransmit. Delaying it costs an RTO.
            connection.ackImmediately = true;''',
        'new': '''            // the peer's fast retransmit. Delaying it costs an RTO.''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'RtoAudit: the repair after a timeout stalls below what was acknowledged (FlowCheck sees no frame)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.rtoRecovery) {
            if(seqGt(connection.sndUna, connection.repairNext)) {
                connection.repairNext = connection.sndUna;
            }''',
        'new': '''        if(connection.rtoRecovery) {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        # Killed by FlowCheck's resentBelowAck: the repair goes out from a SND.UNA the peer's piggybacked
        # acknowledgements never moved.
        'name': 'FlowCheck resentBelowAck: an acknowledgement that rides on data is not taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        bool const advances  = ackAdvancesWindow(connection, segment);''',
        'new': '''        bool const advances  = ackAdvancesWindow(connection, segment) && segment.data.empty();''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'FlowCheck ackBeyondData: the acknowledgement field one past RCV.NXT',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        storeBigEndian<std::uint32_t>(buf, 8, connection.rcvNxt.value());''',
        'new': '''        storeBigEndian<std::uint32_t>(buf, 8, connection.rcvNxt.value() + 1U);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        # FlowCheck's finding in every run it fails (an RtoAudit one beside it in a few).
        'name': 'FlowCheck ackBeyondData: a SACK block reports an octet more than was given',
        'file': 'src/kvasir/Net/TcpOptions.hpp',
        'old': '''                    put32(b.right.value());''',
        'new': '''                    put32(b.right.value() + 1U);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    # RtoAudit (P10): every retransmission timeout follows a loss the ledger shows.
    {
        'name': 'RtoAudit: the repair of a SACK recovery sets the timer to a millisecond (a spurious timeout)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            // Keep the timer armed: if the repair is itself lost, the timeout
            // path is the only thing left.
            connection.rtoDeadline = now + connection.rto;''',
        'new': '''            // Keep the timer armed: if the repair is itself lost, the timeout
            // path is the only thing left.
            connection.rtoDeadline = now + std::chrono::milliseconds{1};''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        # Only the audit kills this one: the other checks of the table miss a timer a quarter as long.
        'name': 'RtoAudit: the repair of a SACK recovery sets the timer to a quarter of the RTO',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            // Keep the timer armed: if the repair is itself lost, the timeout
            // path is the only thing left.
            connection.rtoDeadline = now + connection.rto;''',
        'new': '''            // Keep the timer armed: if the repair is itself lost, the timeout
            // path is the only thing left.
            connection.rtoDeadline = now + connection.rto / 4;''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'RtoAudit: the timer is not set again by an acknowledgement of new data',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        } else {
            armRtoFresh(connection, now);
        }
        // Section 7.2: "upon receiving an ACK that cumulatively acknowledges new data".''',
        'new': '''        }
        // Section 7.2: "upon receiving an ACK that cumulatively acknowledges new data".''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    # RtoAudit: an acknowledgement only in a segment the station refused as old explains its timeout. The cells
    # found the rule (onceFailed: 'board, loss 20 %' seed 107, 'roomy, reorder 20 % by 3 ms' seed 77, then 'small
    # writes, burst, scarce, reorder 20 % by 3 ms' IPv6 seed 78), and every change of the draws took the seed away
    # again; since a ring of a direction that has ended gives its reservation back no seed is known (of 1 to 850 over
    # IPv6 and 1 to 350 over IPv4 of that cell, 1 to 200 of 'roomy, reorder 20 % by 3 ms' and 1 to 150 of 'board,
    # loss 20 %'). Its mutants are test_rto_audit's (test_rto_audit.py), on the stack's own frames there.
]

# The log gate per case (test/net/shims/uc_log/uc_log.hpp): only the scenario that provokes a line may say it - the
# full pool belongs to churn. Allowed for the whole program, it passed in every scenario.
MUTANTS += [
    {
        'name': 'every completed handshake says the pool is full',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        half.active           = false;
        connection->used      = true;
        connection->isServer  = true;''',
        'new': '''        reportPoolFull();
        half.active           = false;
        connection->used      = true;
        connection->isServer  = true;''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'board'],
    },
    # Round six: the oracles' excuses and the burst cells. (The held-back excuse of RtoAudit, a pinned seed until a
    # receive ring came to take a segment's blocks from the arena's floor, is test_rto_audit's.)
    {
        'name': 'an acknowledgement refused at a probe octet the station took is a sign of repair',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''if(name == "tcp_rx_empty_out_of_window") { value -= std::min(value, crossed); }''',
        'new': '''if(name == "tcp_rx_empty_out_of_window") { value -= std::min(value, crossed - crossed); }''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'SYNs over the backlog in a burst are a sign of repair',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''value -= std::min(value, setup.synsPastBacklog);''',
        'new': '''value -= std::min(value, setup.synsPastBacklog - setup.synsPastBacklog);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'small writes, burst', '--profile', 'clean',
                    '--family', '4', '--seed', '1'],
    },
    {
        'name': 'one SYN fewer over the backlog than the burst cell measured',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''value -= std::min(value, setup.synsPastBacklog);''',
        'new': '''value -= std::min(value, setup.synsPastBacklog - 1U);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'small writes, burst', '--profile', 'clean',
                    '--family', '4', '--seed', '1'],
    },
    {
        'name': 'a burst cell: the backlog chooses and ages a half-open by its SYN',
        'file': 'src/kvasir/Net/TcpBacklog.hpp',
        'old': '''                   && entry.lastSynAckAt() < oldest->lastSynAckAt()))
            {
                oldest = &entry;
            }
        }
        if(oldest == nullptr || (!oldest->synAckUnsent && now - oldest->lastSynAckAt() < kept)) {''',
        'new': '''                   && entry.openedAt < oldest->openedAt))
            {
                oldest = &entry;
            }
        }
        if(oldest == nullptr || (!oldest->synAckUnsent && now - oldest->openedAt < kept)) {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'small writes, burst', '--profile', 'loss 5 %',
                    '--family', '4', '--seed', '50', '--seed', '55', '--seed', '66'],
    },
    {
        'name': 'small writes leave as bulk writes',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''while(!smallWrites_ && sent_ < total_)''',
        'new': '''while(sent_ < total_)''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'small writes, burst', '--profile', 'clean',
                    '--family', '4', '--seed', '1'],
    },
    {
        'name': 'small writes with Nagle on',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''            stream.setNodelay(true);''',
        'new': '''            stream.setNodelay(false);''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp', '--scenario', 'small writes, burst', '--profile', 'clean',
                    '--family', '4', '--seed', '1'],
    },
]

# Black-hole detection on the board's cell at 20 % loss and on a path that drops every frame over 1000 octets
# (randomLossHalvesNothing, aBlackHoleIsStillFound; Tcp::suspectBlackHole).
MUTANTS += [
    {
        'name': 'black hole: three timeouts in a row halve the size at once',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection.mssProbeAt = now;\n        ++host().stats.tcpMssTrials;\n''',
        'new': '''        connection.mssProbeAt = now + Traits::tcpMssProbeInterval;\n'''
               '''        connection.mssFull    = connection.mssOnTrial;\n        connection.mssOnTrial = 0;\n'''
               '''        ++host().stats.tcpPathMtuReductions;\n''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'black hole: the size never put on trial',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                suspectBlackHole(connection, now);\n''',
        'new': '''''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'black hole: the first lost try keeps the halving',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(++connection.mssTrialFails < blackHoleRetries) {''',
        'new': '''        if(++connection.mssTrialFails < 1U) {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'quiet wire: an answer held back to an acknowledgement at a probe octet is a finding',
        'file': 'test/net/SimTransfer.hpp',
        'old': '''                if(name == "tcp_out_of_window_limited") {''',
        'new': '''                if(false && name == "tcp_out_of_window_limited") {''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'quiet wire: the answer to a segment without data is never held back',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(carries || !answeredLately(answeredAt, now)) { return false; }''',
        'new': '''        if(carries || !answeredLately(answeredAt, now) || true) { return false; }''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    # ProbeCrossings (RtoAudit.hpp) decides each crossing by the station's RCV.WUP as its stack reads it: counted
    # from the acknowledgements on the wire, 388 000 octets over IPv6 had four refusable for two refusals.
    {
        'name': 'quiet wire: every crossing of a probe octet is refusable',
        'file': 'test/net/RtoAudit.hpp',
        'old': '''        if(behindRcvWup(stack, *segment)) { ++refusable_; }''',
        'new': '''        if(behindRcvWup(stack, *segment) || true) { ++refusable_; }''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'quiet wire: the station tells nobody what it reads',
        'file': 'test/net/SimNet.hpp',
        'old': '''        if(!sent && received_) { received_(bytes); }''',
        'new': '''        if(!sent && received_ && false) { received_(bytes); }''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
    {
        'name': 'flows: what a station is given is not shown to FlowCheck',
        'file': 'test/net/SimNet.hpp',
        'old': '''        flow_.onWire(bytes, sent);''',
        'new': '''        if(sent) { flow_.onWire(bytes, sent); }''',
        'target': 'test_sim_tcp',
        'command': ['{build}/net/test_sim_tcp'],
    },
]

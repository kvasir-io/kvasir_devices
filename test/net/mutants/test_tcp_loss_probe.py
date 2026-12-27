"""Mutants the test `test_tcp_loss_probe` has to notice (tools/net_mutate.py): RFC 8985 section 7, rule by rule."""

MUTANTS = [
    {
        'name': '7.2: the timeout is one round trip, not two',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''timeout = std::max<std::chrono::milliseconds>(2 * connection.rtt.smoothed(),''',
        'new': '''timeout = std::max<std::chrono::milliseconds>(1 * connection.rtt.smoothed(),''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.2: a lone segment gets no allowance for a delayed acknowledgement',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    timeout += Traits::tcpLossProbeAckDelay;''',
        'new': '''                    timeout += Traits::tcpLossProbeAckDelay * 0;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.2: the probe may come later than the retransmission timer',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''connection.probe.at = std::min(now + timeout, connection.rtoDeadline);''',
        'new': '''connection.probe.at = now + timeout;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # No mutant for "a probe is scheduled while segments are SACKed" (mayProbeForLoss, `sack.count == 0`): since
    # loss detection by time, SACKed data begins a recovery within a round trip at the latest - sooner than a probe
    # is due (two round trips) - and a recovery forbids the probe by itself. The condition says what the RFC says;
    # taking it out changes nothing a test could see.
    {
        'name': '7.3: a second probe while the first is out',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(connection.probe.out || !connection.probe.rttSince || !mayProbeForLoss(connection)) {''',
        'new': '''if(!connection.probe.rttSince || !mayProbeForLoss(connection)) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.3: a probe without a round trip measured since the last',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(connection.probe.out || !connection.probe.rttSince || !mayProbeForLoss(connection)) {''',
        'new': '''if(connection.probe.out || !mayProbeForLoss(connection)) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.3: the probe is the first segment in flight, not the last',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                std::size_t const offset = data - seglen;''',
        'new': '''                std::size_t const offset = data - data;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.3: the retransmission timer is not started afresh behind the probe',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            connection.rttTiming            = false;   // Karn: no sample across a retransmission
            armRtoFresh(connection, now);''',
        'new': '''            connection.rttTiming            = false;   // Karn: no sample across a retransmission''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '4: a probe to a peer without SACK',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            return sackActive(connection) && !connection.fastRecovery && !connection.rtoRecovery''',
        'new': '''            return !connection.fastRecovery && !connection.rtoRecovery''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.4.2: a loss the probe repaired costs the window nothing',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    connection.cwnd = connection.ssthresh;
                }
                return;''',
        'new': '''                }
                return;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.4.2: a window halved behind a probe is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    ++host().stats.tcpLossProbeRepairs;
''',
        'new': '',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.4.2: a DSACK of the probe is not taken as "both arrived"',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''&& segment.sack[0].right == probe.end;''',
        'new': '''&& segment.sack[0].right != probe.end;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.4.2: a duplicate ACK without SACK is not taken as "both arrived"',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                bool const plainDuplicate = repeats && segment.sackN == 0;''',
        'new': '''                bool const plainDuplicate = repeats && segment.sackN == 0 && false;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.4.1: a SACK of the probe with older data missing begins no recovery',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(block.right == probe.end && seqGt(block.left, connection.sndUna)) {''',
        'new': '''                if(false && block.right == probe.end && seqGt(block.left, connection.sndUna)) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.1: fast recovery leaves the probe\'s episode open',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    probe.close();
                    enterSackRecovery(connection, now);''',
        'new': '''                    enterSackRecovery(connection, now);''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '7.2: no probe is scheduled when new data is sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.sndNxt != nextBefore) { scheduleLossProbe(connection, now); }''',
        'new': '''            if(connection.sndNxt != nextBefore) { (void)nextBefore; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'the probe is counted as a retransmission timeout too',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpLossProbes;''',
        'new': '''            ++host().stats.tcpLossProbes;
            ++host().stats.tcpRetransmitTimeouts;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 5: a hole is taken as lost at once, whatever the window',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!rack.reorderAt.reached(now)) { return false; }''',
        'new': '''            if(!rack.reorderAt.set()) { return false; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 5: a hole is never taken as lost by time',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!rack.reorderAt.reached(now)) { return false; }''',
        'new': '''            if(!rack.reorderAt.reached(now) || rack.reorderAt.set()) { return false; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 4: the window is half the round trip, not a quarter',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''= std::min<std::chrono::milliseconds>(rack.reorderMultiplier * roundTrip / 4,''',
        'new': '''= std::min<std::chrono::milliseconds>(rack.reorderMultiplier * roundTrip / 2,''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 4: three SACKed segments still wait for the window',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!rack.reorderingSeen
               && Sack::sackedBytes(connection)''',
        'new': '''            if(rack.reorderingSeen
               && Sack::sackedBytes(connection)''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 3: a hole that fills by itself is not taken as reordering',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    rack.reorderingSeen = true;''',
        'new': '''                    rack.reorderingSeen = false;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 4: three duplicates start a recovery although reordering was seen',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            return sackActive(connection) && connection.probe.reorderingSeen;''',
        'new': '''            return sackActive(connection) && connection.probe.reorderingSeen && false;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 4: a DSACK does not widen the window',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(rack.reorderMultiplier < 255) { ++rack.reorderMultiplier; }''',
        'new': '''                if(rack.reorderMultiplier > 254) { ++rack.reorderMultiplier; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 5: a later report cannot bring the moment forward',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!rack.reorderAt.set() || at < rack.reorderAt.at()) { rack.reorderAt = at; }''',
        'new': '''            if(!rack.reorderAt.set()) { rack.reorderAt = at; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'the reordering timer is not looked at between acknowledgements',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(connection.probe.reorderAt.reached(now) && detectLossByTime(connection, now)) {''',
        'new': '''if(false) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # A retransmission that is lost in its turn (figure 1, events 5c-7b), and the recovery inside a recovery.
    {
        'name': '6.2 / figure 1: a report is never looked at for a lost retransmission',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        (void)detectLossByTime(connection, now);
        (void)detectLostRetransmission(connection, now);
''',
        'new': '''        (void)detectLossByTime(connection, now);
''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: the timer of a lost retransmission is not served',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(connection.probe.holeLostAt.reached(now)
                   && detectLostRetransmission(connection, now))
                {
                    continue;
                }
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # What a repair overtook (steps 2 and 5, noteRepairArrived).
    {
        'name': '6.2 step 5: what a repair overtook stays in the network',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                noteRepairArrived(connection, now);
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '... `pipe` does not leave it out',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''if(!lost && overtaken(connection) && seqGt(connection.recover, from)) {''',
        'new': '''if(false) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '... new data of the recovery counts as lost with it',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''octets -= std::min<std::uint32_t>(length, connection.recover - from);''',
        'new': '''octets = 0;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '... it is no hole where a block is reported',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''if(connection.sack.count != 0 && !overtaken(connection)) { return std::nullopt; }''',
        'new': '''if(connection.sack.count != 0) { return std::nullopt; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '... only the rescue goes where no block is left',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(connection.sack.count == 0 && !Sack::overtaken(connection)) {''',
        'new': '''if(connection.sack.count == 0) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '... the rescue goes behind it once more',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(Sack::overtaken(connection)) { return 0; }
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 2: a late original counts as the repair',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(now - rack.holeSentAt.at() >= (rack.reorderingSeen ? roundTrip : roundTrip / 2)) {''',
        'new': '''if(now >= rack.holeSentAt.at()) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 2: half a round trip is enough where reordering was seen',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''(rack.reorderingSeen ? roundTrip : roundTrip / 2)) {''',
        'new': '''(roundTrip / 2)) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'the next recovery begins with what the last one knew',
        'file': 'src/kvasir/Net/TcpConnection.hpp',
        'old': '''        overtaken = false;
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # A partial acknowledgement takes the verdict along with the hole.
    {
        'name': 'a verdict outlives the hole a partial acknowledgement passed',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!holeStands) {
                rack.forgetVerdict();
''',
        'new': '''            if(!holeStands) {
''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # A pass in which nothing left for either goes on.
    {
        'name': 'the time to take data for lost ends the pass, sent or not',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(connection.probe.reorderAt.reached(now) && detectLossByTime(connection, now)) {''',
        'new': '''if(connection.probe.reorderAt.reached(now) && (detectLossByTime(connection, now) || true)) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'the time to take a retransmission for lost ends the pass, sent or not',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                   && detectLostRetransmission(connection, now))
''',
        'new': '''                   && (detectLostRetransmission(connection, now) || true))
''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: a report counts however soon it comes',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(now - rack.holeSentAt.at() < earliest) {''',
        'new': '''                if(now - rack.holeSentAt.at() < earliest && false) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: a whole round trip is asked for on every path',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                auto const earliest = rack.reorderingSeen ? roundTrip : roundTrip / 2;''',
        'new': '''                auto const earliest = roundTrip;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: half a round trip is enough on a path that reorders',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                auto const earliest = rack.reorderingSeen ? roundTrip : roundTrip / 2;''',
        'new': '''                auto const earliest = roundTrip / 2;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: the second loss does not halve the window again',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                connection.ssthresh
                  = std::max<std::uint32_t>(connection.cwnd / 2, 2U * effectiveMss(connection));
                connection.cwnd = connection.ssthresh;
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: the holes above are up for sending again',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(seqGt(sentSoFar, connection.sack.retxPtr)) { connection.sack.retxPtr = sentSoFar; }
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 2: the rest of the original flight is taken as proof (what sent holes a third time live)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                rack.lastSentAfter = highestSent(connection);''',
        'new': '''                rack.lastSentAfter = connection.sndUna;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 2: data reaching exactly where the repair found SND.MAX is taken for data sent after it',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            bool                delivered = seqGt(top.right, rack.sentAfter);''',
        'new': '''            bool                delivered = !seqLt(top.right, rack.sentAfter);''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 2: new data is proof only when it left after the LAST repair of any hole',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            bool                delivered = seqGt(top.right, rack.sentAfter);''',
        'new': '''            bool                delivered = seqGt(top.right, rack.lastSentAfter);''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 2: after a partial acknowledgement new data that left before the new first repair is proof',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                rack.laterHoles = connection.sndUna;
                rack.sentAfter  = rack.lastSentAfter;
''',
        'new': '''                rack.laterHoles = connection.sndUna;
''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 step 2: new data is looked for in the lowest block, not in the highest',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            auto const&         top       = connection.sack.blocks[connection.sack.count - 1U];
            bool                delivered = seqGt(top.right, rack.sentAfter);''',
        'new': '''            auto const&         top       = connection.sack.blocks[0];
            bool                delivered = seqGt(top.right, rack.sentAfter);''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: a partial acknowledgement does not move the base of the later holes',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(seqLt(rack.laterHoles, connection.sndUna)) {''',
        'new': '''            if(seqLt(rack.laterHoles, connection.sndUna) && false) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: a partial acknowledgement leaves a waiting verdict standing',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                  = Sack::notHeld(connection, rack.laterHoles, connection.sack.retxPtr);
                rack.forgetVerdict();''',
        'new': '''                  = Sack::notHeld(connection, rack.laterHoles, connection.sack.retxPtr);''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: an early report of a later hole is counted when it is repeated',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    rack.laterHolesOut = out;
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: the holes sent again after the first are not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    rack.laterHolesOut += static_cast<std::uint32_t>(seglen);''',
        'new': '''                    rack.laterHolesOut += 0;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: after a third sending the holes before it still count as later',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                // The holes up to retxPtr left before this sending: only those sent from here on are later.
                rack.laterHoles = connection.sack.retxPtr;
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: what the peer holds of the later holes is not taken off',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''                if(seqGt(right, left)) { octets -= right - left; }''',
        'new': '''                if(seqGt(right, left)) { octets -= 0; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: a third sending the driver refused is counted and halves the window again on every pass',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!rack.lostTaken) {''',
        'new': '''            if(true) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: a verdict forgotten stays taken: the next lost retransmission is not counted',
        'file': 'src/kvasir/Net/TcpConnection.hpp',
        'old': '''        holeLostAt.clear();
        lostTaken = false;
''',
        'new': '''        holeLostAt.clear();
''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: a hole sent a second time is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpRackRetransmitsLost;
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: when a hole left is not remembered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                rack.holeSentAt    = now;
''',
        'new': '''''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2 / figure 1: the hole has no reordering window',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                rack.holeLostAt = now + reorderingWindow(connection);''',
        'new': '''                rack.holeLostAt = now;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': '6.2, step 5: the third duplicate starts a recovery inside a recovery',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.dupAcks == Traits::tcpDupAckThreshold && !connection.fastRecovery
           && !connection.rtoRecovery''',
        'new': '''        if(connection.dupAcks == Traits::tcpDupAckThreshold && !connection.rtoRecovery''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # RFC 6675: what is lost is not in the network (TcpSack.hpp, pipe / holeIsLost / nextHole).
    {
        'name': 'RFC 6675 SetPipe: a hole that is lost still counts as in the network',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''                std::uint32_t octets = lost ? 0U : length;   // (a)''',
        'new': '''                std::uint32_t octets = lost && false ? 0U : length;   // (a)''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 SetPipe: what was sent again is not counted',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''                if(seqGt(connection.sack.retxPtr, from)) {   // (b)''',
        'new': '''                if(false && seqGt(connection.sack.retxPtr, from)) {   // (b)''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 IsLost: two segments held above are enough',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''                || held > (Traits::tcpDupAckThreshold - 1U)
''',
        'new': '''                || held >= (Traits::tcpDupAckThreshold - 1U)
''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 IsLost: three blocks above do not make a hole lost',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''            return connection.sack.count - firstAbove >= Traits::tcpDupAckThreshold
                || held >''',
        'new': '''            return held >''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 NextSeg: what lies above every block is sent again as a hole',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''            if(connection.sack.count != 0 && !overtaken(connection)) { return std::nullopt; }
            Seq const end''',
        'new': '''            if(connection.sack.count != 0) { return Hole{from, connection.sndNxt - from}; }
            Seq const end''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 NextSeg: with no block left, new data of the recovery (above recover) is a hole',
        'file': 'src/kvasir/Net/TcpSack.hpp',
        'old': '''            Seq const end = seqLt(connection.recover, connection.sndNxt) ? connection.recover
                                                                         : connection.sndNxt;''',
        'new': '''            Seq const end = connection.sndNxt;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 NextSeg (4): no rescue retransmission',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!seqGt(connection.sndUna, sack.rescueAfter)) { return 0; }''',
        'new': '''            if(seqGt(connection.sndUna, sack.rescueAfter) || true) { return 0; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 NextSeg (2): the rescue goes although new data waits',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.tx.size() > flight) { return 0; }''',
        'new': '''            if(connection.tx.size() > flight && false) { return 0; }''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 NextSeg (4): the rescue repeats new data sent in the recovery',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''Seq const tail = seqLt(connection.recover, connection.sndNxt) ? connection.recover''',
        'new': '''Seq const tail = seqLt(connection.recover, connection.sndNxt) ? connection.sndNxt''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'RFC 6675 NextSeg (4): the rescue is the first segment above the block, not the last in flight',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            Seq const         start  = tail - static_cast<std::uint32_t>(seglen);
            std::size_t const offset = start - connection.sndUna;
            // A FIN in flight''',
        'new': '''            Seq const         start  = top;
            std::size_t const offset = start - connection.sndUna;
            // A FIN in flight''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # What waits for the neighbour (Dispatch::parked) is sent, at each sender on its own.
    {
        'name': 'a parked SACK retransmission is not sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(seglen == 0) { return false; }
            if(!handedOn(emit(connection,''',
        'new': '''            if(seglen == 0) { return false; }
            if(Dispatch::sent != (emit(connection,''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'a parked rescue retransmission is not sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(offset + seglen > connection.tx.size()) { return 0; }
            if(!handedOn(emit(connection,''',
        'new': '''            if(offset + seglen > connection.tx.size()) { return 0; }
            if(Dispatch::sent != (emit(connection,''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'a parked loss probe of data is not sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                sent = handedOn(emit(connection,''',
        'new': '''                sent = Dispatch::sent == (emit(connection,''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'a parked loss probe of the FIN is not sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                sent = handedOn(
                  emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now));''',
        'new': '''                sent = Dispatch::sent == (
                  emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now));''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the loss board's peer answers while forgotten",
        'file': 'test/net/TcpLossBoard.hpp',
        'old': '''        if(neighbourKnown) { neighbors.look(std::span<std::byte const>{copy}); }''',
        'new': '''        neighbors.look(std::span<std::byte const>{copy});''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # SendAccount (HostEnvironment.hpp) in the board's sink: tcp_segments_sent against the data segments it took.
    {
        'name': 'a retransmitted hole not counted as sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpSackRetransmits;
            ++host().stats.tcpSegmentsSent;
            noteResent(connection, start, seglen, /*ofRecovery=*/true);''',
        'new': '''            ++host().stats.tcpSackRetransmits;
            noteResent(connection, start, seglen, /*ofRecovery=*/true);''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # SendAccount (HostEnvironment.hpp) in the board's sink: tcp_segments_sent against the data segments it took.
    {
        'name': 'a retransmitted hole counted twice as sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpSackRetransmits;
            ++host().stats.tcpSegmentsSent;
            noteResent(connection, start, seglen, /*ofRecovery=*/true);''',
        'new': '''            ++host().stats.tcpSackRetransmits;
            host().stats.tcpSegmentsSent += 2;
            noteResent(connection, start, seglen, /*ofRecovery=*/true);''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # SendAccount (HostEnvironment.hpp) in the board's sink: tcp_segments_sent against the data segments it took.
    {
        'name': 'the rescue retransmission not counted as sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpSegmentsSent;
            ++host().stats.tcpSackRetransmits;''',
        'new': '''            ++host().stats.tcpSackRetransmits;''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # RFC 6675 NextSeg rule (4): "If HighACK is greater than RescueRxt" - beyond it, not up to it.
    {
        'name': 'the rescue goes once the acknowledgement reaches RescueRxt',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': 'if(!seqGt(connection.sndUna, sack.rescueAfter)) { return 0; }',
        'new': 'if(seqLt(connection.sndUna, sack.rescueAfter)) { return 0; }',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    {
        'name': 'the rescue does not use up RescueRxt',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '            sack.rescueAfter     = connection.recover;\n',
        'new': '',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # A lost retransmission halves to two segments as they are sent (RFC 5681 equation (4)).
    {
        'name': 'the second halving stops at two segments of the offered size',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '= std::max<std::uint32_t>(connection.cwnd / 2, 2U * effectiveMss(connection));',
        'new': '= std::max<std::uint32_t>(connection.cwnd / 2, 2U * connection.mss);',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
    # The window's last fraction buys the next hole (three blocks above a hole): step (C) rounded up, the engine's
    # departure from RFC 6675.
    {
        'name': 'step (C) as written: the next hole waits for a whole segment\'s room',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''while(inTheNetwork(connection) + rescued < connection.cwnd) {''',
        'new': '''while(inTheNetwork(connection) + rescued + effectiveMss(connection) <= connection.cwnd) {''',
        'target': 'test_tcp_loss_probe',
        'command': ['{build}/net/test_tcp_loss_probe'],
    },
]

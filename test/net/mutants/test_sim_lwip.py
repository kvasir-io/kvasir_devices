"""Mutants the simulation against lwIP (`test_sim_lwip`, LwipStation.hpp) has to notice (tools/net_mutate.py): past
bugs of our stack that only a peer unlike our own shows, and the stack's answer to lwIP's reneging."""


def _mutant(name, file, old, new, cell, profile='clean'):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_sim_lwip',
            'command': ['{build}/net/test_sim_lwip', '--cell', cell, '--profile', profile]}


def _found(name, file, old, new):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_sim_lwip',
            'command': ['{build}/net/test_sim_lwip', '--found']}


MUTANTS = [
    # B009: the FIN waited until all data was acknowledged; lwIP holds the acknowledgement of an odd last segment up
    # to 250 ms (tcp_fasttmr), longer than our 200 ms floor: the close repeats data on a wire that lost nothing.
    _mutant('the FIN waits for the acknowledgement of the data again', 'src/kvasir/Net/Tcp.hpp',
            '''        if(static_cast<std::size_t>(connection.sndNxt - connection.sndUna) != connection.tx.size())
        {
            return;
        }
''',
            '''        if(connection.tx.size() != 0) { return; }
''', 'lwIP reads, closes'),
    # B032: lwIP's keepalive is a segment without data at SND.NXT - 1 (tcp_keepalive); unanswered, lwIP gives the
    # connection up after keep_cnt of them.
    _mutant('a probe behind RCV.NXT is not answered', 'src/kvasir/Net/Tcp.hpp',
            '            ++host().stats.tcpRxEmptyOutOfWindow;\n'
            '        }\n        answerUnacceptable(connection, segment, now);\n',
            '            ++host().stats.tcpRxEmptyOutOfWindow;\n            return;\n'
            '        }\n        answerUnacceptable(connection, segment, now);\n', 'lwIP keeps alive'),
    # The oracles: lwIP's own discards are what explains the timeouts its reneging causes (RtoAudit::passBeside).
    _mutant("lwIP's drops are no stall", 'test/net/LwipStation.hpp',
            '        return std::uint64_t{counted.tcpDropped} + counted.tcpMemoryErrors + counted.noPbuf\n'
            '             + counted.ooseqDiscards;\n',
            '        return std::uint64_t{counted.tcpDropped} + counted.tcpMemoryErrors + counted.noPbuf;\n',
            'lwIP reneges', 'loss 5 %'),
    # The runs that found lwIP's own faults (test_sim_lwip's `found`, run when no cell is named): a damaged ARP answer
    # lwIP keeps, keepalives beside its own data in flight, and the ACK it drops behind a segment Nagle holds back.
    _found('a frame to nobody is no lost run', 'test/net/LwipStation.hpp',
           '            strayed_ = true;\n', '            strayed_ = false;\n'),
    _found('keepalives beside data in flight lose no run', 'test/net/LwipStation.hpp',
           '            if(pcb->unacked != nullptr && pcb->keep_cnt_sent != 0) { probedBesideData_ = true; }\n',
           '            if(pcb->unacked != nullptr && pcb->keep_cnt_sent != 0) { probedBesideData_ = false; }\n'),
    # A run lost to lwIP's keepalives is one lwIP itself gave up (ERR_ABRT): a fault of ours that ends the same
    # connection another way is ours. Here a segment without data past RCV.NXT after a second of the peer's silence
    # (lwIP's keepalive beside its own data in flight) resets the connection.
    _found('a probe past RCV.NXT resets the connection', 'src/kvasir/Net/Tcp.hpp',
           '            return;\n        }\n        heard(connection, now);\n',
           '            return;\n        }\n'
           '        if(segment.data.empty() && seqGt(segment.seq, connection.rcvNxt)\n'
           '           && now - connection.lastHeard >= std::chrono::seconds{1}) {\n'
           '            abort(connection, now, /*tellPeer=*/true, TcpCloseReason::userAbort);\n'
           '            return;\n'
           '        }\n'
           '        heard(connection, now);\n'),
    # lwIP counts up from 65535 to port 0 and connects to nobody.
    _found('lwIP may start its local ports at the last one', 'test/net/lwip/kvasir_lwip_port.c',
           '(port == span ? 0 : port)', '(port == span ? span : port)'),
    _found('a dropped delayed ACK explains no timeout', 'test/net/LwipStation.hpp',
           '                ++counts_.acksSwallowed;\n                swallowed_.push_back(key);\n',
           '                ++counts_.acksSwallowed;\n'),
    # lwIP's persist timer stuck behind a retransmission bigger than our window (seed 265, both families): such a run
    # is lost to lwIP, and the stall is seen in no other found run - not data in flight, not a persist at SND.UNA.
    _found('a persist stall past SND.UNA loses no run', 'test/net/LwipStation.hpp',
           '                persistPastUna_ = true;\n', '                persistPastUna_ = false;\n'),
    _found('data in flight is a persist stall', 'test/net/LwipStation.hpp',
           '            if(pcb->persist_backoff != 0 && pcb->unsent != nullptr\n',
           '            if(pcb->unsent != nullptr\n'),
    _found('a persist at SND.UNA is the stall', 'test/net/LwipStation.hpp',
           '               && lwip_ntohl(pcb->unsent->tcphdr->seqno) != pcb->lastack)\n',
           '               && lwip_ntohl(pcb->unsent->tcphdr->seqno) == pcb->lastack)\n'),
    # test_sim_lwip's onceFailed (run with the found runs): lwIP's acknowledgements refused past our right edge
    # (seeds 485, 20) explain timeouts.
    _found('a segment refused past the right edge explains no timeout', 'test/net/RtoAudit.hpp',
           '''            beyond_.waiting.push_back({
              .connection = connection,
              .refused    = {.segment = segment, .at = at}
            });
            return;
''',
           '''            return;
'''),
    _found('a dropped delayed ACK sent at last is on the wire no longer', 'test/net/LwipStation.hpp',
           '''        if(segment->ackFlag && std::erase(swallowed_, key) != 0) {
            heldAt_[key] = FuzzClock::now();
        }
''',
           '''        if(segment->ackFlag) { std::erase(swallowed_, key); }
'''),
    # A run kept late (onceFailed's `lateBound`, seed 2292): every byte after the limit, and RtoAudit explains every
    # timeout of ours - a damaged frame in the ledger explains nothing here, and some of its timeouts go unexplained.
    _found('a damaged frame explains no timeout', 'test/net/RtoAudit.hpp',
           '            if(entry.fate == Fate::duplicated || entry.fate == Fate::reordered) { continue; }\n',
           '            if(entry.fate == Fate::duplicated || entry.fate == Fate::reordered\n'
           '               || entry.fate == Fate::corrupted) { continue; }\n'),
    _found('a late run is not kept', 'test/net/test_sim_lwip.cpp',
           '    return run.lateBound && result.onlyLate && result.audited == result.timeouts && result.allBack\n'
           '        && *result.allBack <= *run.lateBound;\n',
           '    (void)run;\n    (void)result;\n    return false;\n'),
    # Its bound (Failed::lateBound): a run later than it fails, and the last byte is timed where it came, after the
    # limit - not where the limit stopped the transfer's loop.
    _found('a late run has no bound', 'test/net/test_sim_lwip.cpp',
           '    return run.lateBound && result.onlyLate && result.audited == result.timeouts && result.allBack\n'
           '        && *result.allBack <= *run.lateBound;\n',
           '    return run.lateBound && result.onlyLate && result.audited == result.timeouts && result.allBack;\n'),
    _found('the last byte is timed when the limit stopped the transfer', 'test/net/test_sim_lwip.cpp',
           '    if(auto const lastBack = client ? client->allBackAt()\n'
           '                           : crowd  ? crowd->allBackAt()\n'
           '                                    : std::nullopt)\n',
           '    if(auto const lastBack = backAt)\n'),
    # lwIP keeps TS.Recent over a repeated SYN-ACK (found: seed 18 of 'lwIP reads, loss 5 %'), seen in no other found
    # run: not every segment whose TSval lwIP does not take.
    _found('TS.Recent kept over a SYN is never seen', 'test/net/LwipStation.hpp',
           '            if(repeat) { tsRecentKept_ = tsRecentKept_ || keptTsRecent(*repeat); }\n',
           '            (void)repeat;\n'),
    _found('any segment whose TSval lwIP keeps out counts', 'test/net/LwipStation.hpp',
           '        if(!segment || !segment->syn || !segment->tsVal || !WireCheck::FlowCheck::intact(bytes)\n',
           '        if(!segment || !segment->tsVal || !WireCheck::FlowCheck::intact(bytes)\n'),
]

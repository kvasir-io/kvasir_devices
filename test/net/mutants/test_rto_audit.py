"""Mutants the test `test_rto_audit` has to notice (tools/net_mutate.py): which acknowledgement in a segment the
station refused as old explains a retransmission timeout (RtoAudit::arrived)."""


def _audit(name, old, new):
    return {
        'name': name,
        'file': 'test/net/RtoAudit.hpp',
        'old': old,
        'new': new,
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    }


_SHAPES = '''        if(segment.span() == 0 && segment.seq + 1U != edge->second.seq) {
            auto const& alone = peers_[connection].alone;
            if(std::ranges::find(alone, segment) == alone.end()) { return; }
        }
'''


def _shapes(guard):
    return _SHAPES.replace('segment.span() == 0 && segment.seq + 1U != edge->second.seq', guard)


MUTANTS = [
    # The rule as round four had it: every refused segment that acknowledges past SND.UNA explains the timeout.
    _audit('an acknowledgement alone anywhere behind RCV.WUP explains the timeout', _SHAPES, ''),
    _audit('a repeat with octets explains nothing',
           _SHAPES,
           _shapes('segment.seq + 1U != edge->second.seq')),
    _audit('an acknowledgement alone at RCV.WUP - 1 explains nothing',
           _SHAPES,
           _shapes('segment.span() == 0')),
    _audit('an acknowledgement alone at RCV.WUP - 2 explains the timeout',
           _SHAPES,
           _shapes('segment.span() == 0 && segment.seq + 2U < edge->second.seq')),
    # An acknowledgement alone that the peer's later data overtook (overtakenByLaterData).
    _audit("an acknowledgement alone the peer's later data overtook explains nothing",
           _SHAPES,
           '''        if(segment.span() == 0 && segment.seq + 1U != edge->second.seq) { return; }
'''),
    _audit('one numbered behind what the peer had sent counts as overtaken',
           'if(segment.ackFlag && !segment.rst && segment.span() == 0 && end == *peer.end) {',
           'if(segment.ackFlag && !segment.rst && segment.span() == 0) {'),
    _audit('any other one of the same number that left in time will do',
           'if(std::ranges::find(alone, segment) == alone.end()) { return; }',
           '''if(std::ranges::find(alone, segment.seq, &WireCheck::FlowCheck::Segment::seq) == alone.end()) {
                return;
            }'''),
    _audit('how far an earlier connection on the ports had sent is kept',
           '        if(segment.syn) { peer = {}; }   // a new connection on the ports\n', ''),
    # Both also on the stack's own frames (stackRefusesAsOld): the simulation's cells that found the rule no longer
    # reach it with any seed (test_sim_tcp.py).
    _audit('a refused segment explains nothing',
           '''&& acknowledgesPast(one.segment, waiting.una);''',
           '''&& acknowledgesPast(one.segment, waiting.una) && false;'''),
    _audit("a segment of the peer's that ends before RCV.WUP is not kept as refused",
           '''        refused_[connection].push_back({.segment = segment, .at = at});''',
           '''        (void)at;'''),
    _audit('a segment of the peer\'s that starts before RCV.WUP is kept as refused, not one that ends there',
           '''!after(edge->second.seq, segment.seq + segment.span())) {''',
           '''!after(edge->second.seq, segment.seq)) {'''),
    _audit('a refused segment from before the last timeout explains the next one',
           '''return one.at >= since
''',
           '''return true
'''),
    _audit('a refused segment that acknowledges nothing past SND.UNA explains the timeout',
           '''&& acknowledgesPast(one.segment, waiting.una);''',
           '''&& one.segment.ackFlag;'''),
    # ProbeCrossings: the peer's acknowledgements alone at its one-octet probe.
    _audit('ProbeCrossings: any segment with data is a probe',
           '''if(segment->length == 1 && !segment->syn && !segment->fin && !segment->rst) {''',
           '''if(!segment->syn && !segment->fin && !segment->rst) {'''),
    _audit('ProbeCrossings: an octet with a FIN is a probe',
           '''if(segment->length == 1 && !segment->syn && !segment->fin && !segment->rst) {''',
           '''if(segment->length == 1 && !segment->syn && !segment->rst) {'''),
    _audit('ProbeCrossings: data after the probe leaves it standing',
           '''                probeAt_.erase(connection);''',
           '''                (void)connection;'''),
    _audit('ProbeCrossings: an acknowledgement anywhere behind a probe counts',
           '''if(probe == probeAt_.end() || probe->second != segment->seq) { return; }''',
           '''if(probe == probeAt_.end()) { return; }'''),
    _audit('ProbeCrossings: a FIN or a reset at the octet counts',
           '''if(!segment->ackFlag || segment->syn || segment->fin || segment->rst) { return; }''',
           '''if(!segment->ackFlag || segment->syn) { return; }'''),
    _audit('ProbeCrossings: a segment without the ACK bit counts',
           '''if(!segment->ackFlag || segment->syn || segment->fin || segment->rst) { return; }''',
           '''if(segment->syn || segment->fin || segment->rst) { return; }'''),
    # ProbeCrossings::refusable: the crossings the station refuses, by its RCV.WUP as it reads them.
    _audit('ProbeCrossings: every crossing is refusable',
           '''        if(behindRcvWup(stack, *segment)) { ++refusable_; }''',
           '''        if(behindRcvWup(stack, *segment) || true) { ++refusable_; }'''),
    _audit('ProbeCrossings: a crossing at RCV.WUP is refusable',
           '''                return after(connection.rcvWup.value(), segment.seq);''',
           '''                return !after(segment.seq, connection.rcvWup.value());'''),
    _audit("ProbeCrossings: a closed connection's RCV.WUP refuses",
           '''            if(connection.state != Kvasir::Net::TcpState::closed
               && connection.localPort == segment.destinationPort''',
           '''            if(connection.localPort == segment.destinationPort'''),
    _audit("ProbeCrossings: another peer's connection refuses",
           '''               && connection.remotePort == segment.sourcePort)''',
           '''               && true)'''),
]

# An acknowledgement in a segment refused past the right edge (RtoAudit::arrived, beyondEdge; Linux's tcp_sequence).
MUTANTS += [
    _audit('a segment past the right edge explains nothing',
           '''            beyond_.waiting.push_back({
              .connection = connection,
              .refused    = {.segment = segment, .at = at}
            });
            return;
''',
           '''            return;
'''),
    _audit('an octet or a FIN from the right edge on is taken',
           '''           && (after(segment.seq, window->second.farthest)
               || (segment.seq == window->second.farthest && segment.span() != 0)))
''',
           '''           && after(segment.seq, window->second.farthest))
'''),
    _audit('one at the right edge counts as past it',
           '&& (after(segment.seq, window->second.farthest)\n',
           '&& (!after(window->second.farthest, segment.seq)\n'),
    _audit('the station is not asked whether it refused one',
           '        bool const refusedOne = count != unsettled.counted;\n',
           '        bool const refusedOne = true;\n'),
    _audit('a count in the step after its own confirms it',
           '            if(one.takenBy && *one.takenBy != at) { return true; }   // its step is over: taken\n',
           ''),
    _audit('only the first pass of its step may confirm it',
           '            one.takenBy = at;\n            return false;\n',
           '            return true;\n'),
    _audit('the edge last offered, not the farthest',
           '            if(!window.edgeKnown || after(right, window.farthest)) { window.farthest = right; }\n',
           '            window.farthest = right;\n'),
    _audit('a new handshake keeps the edge an earlier connection was offered',
           '            window.edgeKnown = false;\n',
           ''),
    _audit('the window is never scaled',
           '          = !segment.syn && window.ourScale && window.theirScale ? *window.ourScale : 0U;\n',
           '          = 0U;\n'),
    _audit('scaled though the peer offered no scale',
           '          = !segment.syn && window.ourScale && window.theirScale ? *window.ourScale : 0U;\n',
           '          = !segment.syn && window.ourScale ? *window.ourScale : 0U;\n'),
    _audit("a SYN-ACK's window is scaled",
           '          = !segment.syn && window.ourScale && window.theirScale ? *window.ourScale : 0U;\n',
           '          = window.ourScale && window.theirScale ? *window.ourScale : 0U;\n'),
    _audit("the peer's offer of a scale is not read",
           '            own.theirScale = segment.windowScale;\n',
           ''),
    # A segment to a hardware address an ARP packet named and no other port sends from is taken by nobody: the
    # wire's ledger has it as lost (SimWire.hpp, Fate::misaddressed; fuzz_sim's rule_syn_to_a_flipped_arp_address);
    # to one nothing named, the station's own wrong address, it explains nothing.
    {
        'name': 'a frame to nobody is not in the ledger',
        'file': 'test/net/SimWire.hpp',
        'old': '        if(nobodys && !gone) { note(frame, port, now, Fate::misaddressed); }\n',
        'new': '        if(nobodys && !gone && false) { note(frame, port, now, Fate::misaddressed); }\n',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    {
        'name': "a frame to a group address is nobody's",
        'file': 'test/net/SimWire.hpp',
        'old': '        if(frame.size() < 14 || (frame[0] & std::byte{1}) != std::byte{0}) { return false; }\n',
        'new': '        if(frame.size() < 14) { return false; }\n',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    {
        'name': "the sender's own address is somebody's",
        'file': 'test/net/SimWire.hpp',
        'old': '            if(port != sender\n',
        'new': '            if(port != sender + 1000\n',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    {
        'name': 'an address nothing named is nobody\'s',
        'file': 'test/net/SimWire.hpp',
        'old': '        if(std::ranges::find(named_, destination) == named_.end()) { return false; }\n',
        'new': '',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    {
        'name': 'an ARP packet names nothing',
        'file': 'test/net/SimWire.hpp',
        'old': '        if(std::ranges::find(named_, sender) == named_.end()) { named_.push_back(sender); }\n',
        'new': '        if(std::ranges::find(named_, sender) == named_.end()) { (void)sender; }\n',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    {
        'name': 'an ARP packet names its target, not its sender',
        'file': 'test/net/SimWire.hpp',
        'old': '        std::ranges::copy(frame.subspan(arp + 8, 6), sender.begin());\n',
        'new': '        std::ranges::copy(frame.subspan(arp + 18, 6), sender.begin());\n',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    {
        'name': 'a port learns no address of its own',
        'file': 'test/net/SimWire.hpp',
        'old': '        if(std::ranges::find(sources, source) == sources.end()) { sources.push_back(source); }\n',
        'new': '        if(std::ranges::find(sources, source) == sources.end()) { (void)sources; }\n',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
]

# The stack: the hole at SND.UNA sent again in a SACK recovery restarts the retransmission timer
# (Tcp::retransmitNextHole; Linux v6.12 tcp_xmit_retransmit_queue, rtx_head). Left running, it runs out a
# millisecond after the repair, which the audit calls a timeout with nothing lost that it waited for
# (stackRestartsTheTimerAtTheRepair; the simulation's witness, 'small writes, burst, scarce' at 5 % loss IPv4 seed
# 43, no longer needs it).
MUTANTS += [
    {
        'name': 'the hole at SND.UNA sent again leaves the timer running',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '            if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto; }\n',
        'new': '',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    # The timer restarted for a quarter RTO runs out before the lost repair could be answered; restarted far away,
    # it does not run out an RTO after the repair left (Linux re-arms it at icsk_rto).
    {
        'name': 'the hole at SND.UNA sent again restarts the timer for a quarter RTO',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '            if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto; }\n',
        'new': '            if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto / 4; }\n',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    {
        'name': 'the hole at SND.UNA sent again restarts the timer for 64 RTOs',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '            if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto; }\n',
        'new': '            if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto * 64; }\n',
        'target': 'test_rto_audit',
        'command': ['{build}/net/test_rto_audit'],
    },
    # What a station dropped or held back (stalledAtAnEnd): no seed of the simulation reaches each counter.
    _audit('the receiver holding its acknowledgement back explains nothing',
           '+ stats.tcpPawsDropped + stats.tcpRxHeldBack;', '+ stats.tcpPawsDropped;'),
    _audit('a stall at the peer explains nothing',
           '        auto const stalls = stallsOf(stack) + peerStalls;',
           '        auto const stalls = stallsOf(stack) + 0 * peerStalls;'),
    _audit('a stall at any time explains the timeout',
           '            bool const stalled = stalledAt_ && *stalledAt_ >= since;',
           '            bool const stalled = stalledAt_.has_value();'),
]

# Octets the peer discarded for their acknowledgement (RtoAudit::reached, settle; RFC 5961 section 5.2).
_BEHIND = '''after(*window.reached - std::max(window.largest, 1U), segment.ack)'''
_DISCARDED = '''                    return one.at >= since && waiting.una - one.segment.seq < one.segment.span()
                        && lastAck == one.segment.ack;
'''

MUTANTS += [
    _audit('octets the peer discarded explain nothing',
           '            bool const unexplained = !stalled && !threwAway && !met && !silenced\n',
           '            bool const unexplained = !stalled && !(threwAway && false) && !met && !silenced\n'),
    _audit('any octets behind the furthest acknowledgement read are discarded',
           _BEHIND, '''after(*window.reached, segment.ack)'''),
    _audit('one window behind is discarded', _BEHIND,
           '''!after(segment.ack, *window.reached - std::max(window.largest, 1U))'''),
    _audit('other octets than those at SND.UNA discarded explain the timeout', _DISCARDED,
           '''                    return one.at >= since;
'''),
    _audit('an earlier sending discarded explains the timeout of a later one', _DISCARDED,
           '''                    return waiting.una - one.segment.seq < one.segment.span();
'''),
    # A SYN that meets the connection before it on the ports (RtoAudit::metTheOld; RFC 9293 section 3.5.1).
    _audit('a SYN that met the connection before explains nothing',
           '            bool const unexplained = !stalled && !threwAway && !met && !silenced\n',
           '            bool const unexplained = !stalled && !threwAway && !(met && false) && !silenced\n'),
    _audit('the loss of the last acknowledgement before explains every timeout of the SYN',
           '''          = std::ranges::none_of(old.heard, [&](Refused const& one) { return one.at < since; });''',
           '''          = true || std::ranges::none_of(old.heard, [&](Refused const& one) {
                return one.at < since;
            });'''),
    _audit("any acknowledgement lost before is the last one",
           '''lost.ack == last && at <= answer.at''', '''at <= answer.at'''),
    _audit("an acknowledgement the SYN overtook explains nothing",
           '''return late.segment.ack == last && late.at >= from;''',
           '''return false && late.segment.ack == last && late.at >= from;'''),
    _audit("an acknowledgement the SYN overtook explains every timeout after it",
           '''return late.segment.ack == last && late.at >= from;''',
           '''return late.segment.ack == last && (late.at >= from || true);'''),
    _audit("any acknowledgement the SYN overtook is the last one",
           '''return late.segment.ack == last && late.at >= from;''',
           '''return late.at >= from;'''),
    _audit("an answer the limit held back explains nothing",
           '''|| std::ranges::any_of(old.silenced, silencedNow)''',
           '''|| (false && std::ranges::any_of(old.silenced, silencedNow))'''),
    _audit("a peer may hold its answers back for ever",
           '''one.refused.at - last->second
                             >= Peer::Traits::tcpOutOfWindowAckInterval''',
           '''(false && one.refused.at - last->second
                             >= Peer::Traits::tcpOutOfWindowAckInterval)'''),
    _audit("a peer may hold back the first answer there is",
           '''                    && (last == limitedAt_.end()
                        || one''', '''                    && (last != limitedAt_.end()
                        && one'''),
    _audit("a SYN no answer came to was held back, counted or not",
           '''        settle(met_, peer.host.stats.tcpChallengeAcksSkipped, silenced_, at);
''', '''        settle(met_, met_.counted + 1, silenced_, at);
'''),
    _audit("a segment that arrived before the SYN counts as overtaken by it",
           '''if(window.begun && after(*window.begun, segment.seq)) {''',
           '''if(!window.begun || after(*window.begun, segment.seq)) {'''),
    _audit('the reset lost explains nothing',
           '''return lost.rst && at >= std::max(previous, answer.at)''',
           '''return lost.rst && false && at >= std::max(previous, answer.at)'''),
    _audit('an answer the station did not reset explains the timeout',
           '''                && std::ranges::any_of(old.resetsSent, [&](Refused const& one) {
                       return one.at >= answer.at && one.segment.seq == answer.segment.ack;
                   });''',
           '''                && old.resetsSent.size() < 1000;'''),
    _audit('a reset of any number answers the answer',
           '''return one.at >= answer.at && one.segment.seq == answer.segment.ack;''',
           '''return one.at >= answer.at;'''),
    _audit('a reset that arrived does not void the loss of another copy',
           '''return !arrived && lostOnce(''', '''return (!arrived || true) && lostOnce('''),
    _audit('a reset that arrived behind the SYN voids the loss of the one before',
           '''one.at < old.window.synAt''', '''(one.at < old.window.synAt || true)'''),
    _audit('the last acknowledgement arrived before the SYN, and the loss of a copy explains',
           '''if(old.window.ended && !after(last, *old.window.ended)) { return false; }''',
           '''if(false && old.window.ended) { return false; }'''),
    _audit('any acknowledgement that arrived before the SYN was the last one',
           '''if(old.window.ended && !after(last, *old.window.ended)) { return false; }''',
           '''if(old.window.ended) { return false; }'''),
    _audit('the number of the connection before goes with its connection',
           '''                windows_[connection].before = edge->second.seq;
''', ''),
    _audit('a peer may count its limit from an answer that never left it',
           '''left->second < last''', '''(false && left->second < last)'''),
    _audit('an answer that waits for an address has to be on the wire all the same',
           '''if(peer.l3.waitsForNeighbour(connection.remoteIp)) {''',
           '''if(false && peer.l3.waitsForNeighbour(connection.remoteIp)) {'''),
    _audit('an answer that waited for an address once excuses every later one',
           '''(parked == parkedAt_.end() || parked->second != last)''', '''parked == parkedAt_.end()'''),
    _audit('a peer has to have its answer on the wire at once',
           '''at - last >= WireCheck::FlowCheck::Bounds{}.immediateAck''', '''at - last >= Time{0}'''),
    _audit('a peer may hold an answer back with none given lately',
           '''(!limitAt_ || lastPass_ - *limitAt_ >= Peer::Traits::tcpOutOfWindowAckInterval)''',
           '''!limitAt_'''),
    _audit('a peer may hold an answer back with none given ever',
           '''(!limitAt_ || lastPass_ - *limitAt_ >= Peer::Traits::tcpOutOfWindowAckInterval)''',
           '''limitAt_ && lastPass_ - *limitAt_ >= Peer::Traits::tcpOutOfWindowAckInterval'''),
    _audit("a handshake's answer is none the limit counts from",
           '''if(half.answeredAt.set()) { (void)given(half.answeredAt); }''', ''),
    _audit("an answer of the connection before is not one",
           '        if(own.opening && segment.ack != *own.opening + 1U) {\n',
           '        if(false) {\n'),
    # A SYN-ACK come again whose answer the peer's limit held back (RtoAudit::answerSilenced).
    _audit('an answer to a SYN-ACK held back explains nothing', '&& !met && !silenced\n',
           '&& !met && !(silenced && false)\n'),
    _audit('a SYN-ACK no answer came to was held back, counted or not',
           'settle(repeated_, peer.host.stats.tcpChallengeAcksSkipped, unanswered_, at);',
           'settle(repeated_, repeated_.counted + 1, unanswered_, at);'),
    _audit('a peer may hold its answer to a SYN-ACK back for ever',
           'for(auto* waiting : {&met_.waiting, &repeated_.waiting}) {',
           'for(auto* waiting : {&met_.waiting}) {'),
    _audit('an answer held back explains the timeout of a later sending',
           'return one.at >= since && one.segment.seq == waiting.una',
           'return one.segment.seq == waiting.una'),
    _audit("an answer to a SYN-ACK held back explains a timeout of the octets behind it",
           'return one.at >= since && one.segment.seq == waiting.una', 'return one.at >= since'),
    _audit('any answer lost before is the one the limit counts from',
           '&& acknowledgesPast(*entry.segment, waiting.una) && at >= last->second;',
           '&& acknowledgesPast(*entry.segment, waiting.una) && at <= one.at;'),
    _audit('any segment of the peer lost explains the silence',
           '&& acknowledgesPast(*entry.segment, waiting.una) && at >= last->second;',
           '&& at >= last->second;'),
    # A sending, or the peer's answer, parked behind a resolution with a loss (RtoAudit::parkedBehindLoss).
    _audit('a wait behind a resolution with a loss explains nothing',
           '&& !parkedBehindLoss(waiting, wire, since)\n', '\n'),
    _audit('a wait behind a resolution explains the timeout, lost or not',
           '''return !entry.segment && entry.fate != Fate::duplicated
                    && entry.fate != Fate::reordered && at >= began;''',
           'return at >= began - began;'),
    _audit('any frame without TCP lost before explains a wait',
           '&& entry.fate != Fate::reordered && at >= began;',
           '&& entry.fate != Fate::reordered && at >= began - began;'),
    _audit('the first question of a resolution is not its own',
           'known.since = lastPass_;', 'known.since = lastPass_ + Time{1001};'),
    _audit('a resolution goes on through a pass nobody waited in',
           '            known.since.reset();\n', ''),
    _audit('a wait that ended long before explains the sending',
           '&& since <= ours->second.left && lostSince', '&& lostSince'),
    _audit("the peer's answer that waits for an address explains nothing",
           'return theirs != peerResolutions_.waited.end() && theirs->second.until >= since',
           'return false && theirs->second.until >= since'),
    _audit("an answer of the peer's that waited before the octets went again explains the timeout",
           'return theirs != peerResolutions_.waited.end() && theirs->second.until >= since',
           'return theirs != peerResolutions_.waited.end()'),
]

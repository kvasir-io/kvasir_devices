"""Mutants the test `test_flow_check` has to notice (tools/net_mutate.py): each rule of FlowCheck, switched off or
loosened, against the conversations the test builds."""


def _flow(name, old, new):
    return {
        'name': name,
        'file': 'test/net/FlowCheck.hpp',
        'old': old,
        'new': new,
        'target': 'test_flow_check',
        'command': ['{build}/net/test_flow_check'],
    }


def _made(name, old, new):
    return _flow('MadeFrames: ' + name, old, new) | {'file': 'test/net/MadeFrames.hpp'}


MUTANTS = [
    _flow('resentBelowAck: never found',
          '''            if(before(segment.seq, known.una) && !keepalive) { found = resentBelowAck; }''',
          '''            if(before(segment.seq, known.una) && !keepalive) { found = std::nullopt; }'''),
    _flow('takesAtEdge: an acknowledgement from the right edge never counts',
          '''        bool const takenAtEdge = bounds_.takesAtEdge && !before(end, highest)''',
          '''        bool const takenAtEdge = false && !before(end, highest)'''),
    _flow('takesAtEdge: it counts for a station that goes by the RFC too',
          '''        bool const takenAtEdge = bounds_.takesAtEdge && !before(end, highest)''',
          '''        bool const takenAtEdge = !before(end, highest)'''),
    _flow('takesAtEdge: behind octets the station may have taken it counts too',
          '''        bool const takenAtEdge = bounds_.takesAtEdge && !before(end, highest)''',
          '''        bool const takenAtEdge = bounds_.takesAtEdge'''),
    _flow('takesAtEdge: past the edge it counts too',
          '''                              && (span == 0 ? !before(connection.ourEdge, segment.seq)''',
          '''                              && (span == 0 ? true'''),
    _flow('takesAtEdge: octets that begin at the edge are inside',
          '''                                            : before(segment.seq, connection.ourEdge));''',
          '''                                            : !before(connection.ourEdge, segment.seq));'''),
    _flow('asMade: a segment is excused by the last run of segments given all the same',
          '''            RunStart const known
              = bounds_.asMade && !connection.waited ? knownNow(connection) : connection.runStart;''',
          '''            RunStart const known = connection.runStart;'''),
    _flow('on the wire: a segment made before the last run of segments given is not excused',
          '''            RunStart const known
              = bounds_.asMade && !connection.waited ? knownNow(connection) : connection.runStart;''',
          '''            RunStart const known = knownNow(connection);'''),
    _flow('asMade: a segment that waited for the address is judged by what was given meanwhile',
          '''            connection.waited = true;''',
          '''            connection.waited = false;'''),
    _flow('asMade: every segment behind a question for the address is excused',
          '''        connection.waited           = false;''',
          ''''''),
    _flow('judged: a segment behind no handshake counts as judged',
          '''            if(sent) { ++unjudged_; }''',
          '''            if(sent) { ++judged_; }'''),
    _flow('blind: with the peer\'s SYN shown too',
          '''return unjudged_ != 0 && !peerSynShown_;''',
          '''return unjudged_ != 0 && judged_ == 0;'''),
    _flow('judged: never counted',
          '''        if(sent) { ++judged_; }''',
          ''''''),
    _flow('pastTheWindow: never found',
          '''                if(!found && before(edge, end) && !probe) { found = pastTheWindow; }''',
          '''                if(!found && before(edge, end) && !probe) { found = std::nullopt; }'''),
    _flow('pastTheWindow: a whole segment more than offered',
          '''                if(!found && before(edge, end) && !probe) { found = pastTheWindow; }''',
          '''                if(!found && before(edge + 1500U, end) && !probe) { found = pastTheWindow; }'''),
    _flow('ackBeyondData: a cumulative acknowledgement past the data not found',
          '''                if(before(givenTo(connection), segment.ack)) { found = ackBeyondData; }''',
          '''                if(before(givenTo(connection) + 1U, segment.ack)) { found = ackBeyondData; }'''),
    _flow('shrunkWindow: never found',
          '''                found = shrunkWindow;''',
          '''                found = std::nullopt;'''),
    _flow('repeatedAck: never found',
          '''                found = repeatedAck;''',
          '''                found = std::nullopt;'''),
    _flow('repeatedAck: a segment of the peer is never owed an answer',
          '''        } else if(!onlyAcknowledges) {
            ++connection.answersOwed;
''',
          '''        } else if(!onlyAcknowledges) {
'''),
    _flow('an answer owed at once is judged by the delay',
          '''                    found = connection.owed->atOnce ? ackNotAtOnce : ackNotInTime;''',
          '''                    found = ackNotInTime;'''),
    _flow('only old data is owed an answer at once',
          '''connection.windowShut;''',
          '''(connection.windowShut && false);'''),
    _flow('a station that sent nothing but its SYN-ACK owes answers',
          '''                if(!found && connection.established) {''',
          '''                if(!found) {'''),
    _flow('a frame with a bad checksum is evidence',
          '''        if(!sent && !intact(frame)) { return std::nullopt; }''',
          ''''''),
    _flow('a segment older than TS.Recent updates the window',
          '''        if(segment.ackFlag && !stale) {''',
          '''        if(segment.ackFlag) {'''),
    _flow('a gap counts as filled in front of any data given, reported or not',
          '''&& std::ranges::any_of(connection.reported, [&](Range const& range) {''',
          '''&& std::ranges::any_of(connection.given, [&](Range const& range) {'''),
    _flow('a frame to another hardware address is evidence',
          '''            macKnown_ = true;''',
          '''            macKnown_ = false;'''),
    _flow('excuse forgets what was owed before the checkpoint too',
          '''            connection.owed = connection.owedAtCheckpoint;''',
          '''            connection.owed.reset();'''),
    _flow('excuse forgives nothing',
          '''            connection.owed = connection.owedAtCheckpoint;''',
          '''            connection.owedAtCheckpoint = connection.owed;'''),
    _flow('a copy of a SYN starts the handshake over',
          '''            bool const copy = connection.synchronized''',
          '''            bool const copy = connection.synchronized && segment->fin'''),
    _flow('a segment without the ACK bit is owed an answer',
          '''        if(span != 0 && segment.ackFlag && !pastTheirFin) {''',
          '''        if(span != 0 && !pastTheirFin) {'''),
    _flow('a later SYN in SYN-RECEIVED replaces the handshake at once',
          '''            if(later) {
                connection.laterSyn = *segment;''',
          '''            if(later && false) {
                connection.laterSyn = *segment;'''),
    _flow('a later SYN in SYN-RECEIVED is never taken, even when a new SYN-ACK acknowledges it',
          '''                    handshake(connection, *connection.laterSyn, false);''',
          '''                    (void)connection.laterSyn;'''),
]

# An address the station gave up (FlowCheck::forget): its connections go, others stay.
MUTANTS += [
    _flow('forget: nothing is forgotten',
          '''            return std::ranges::equal(address, std::span{entry.first}.first(address.size()));''',
          '''            return address.empty() && entry.first.empty();'''),
    _flow('forget: every connection is forgotten',
          '''            return std::ranges::equal(address, std::span{entry.first}.first(address.size()));''',
          '''            return !address.empty() || entry.first.empty();'''),
]
MUTANTS += [
    _flow('forget: what the others owe is dropped with it',
          '''            return std::ranges::equal(address, std::span{entry.first}.first(address.size()));
        });
        findNextDeadline();''',
          '''            return std::ranges::equal(address, std::span{entry.first}.first(address.size()));
        });
        for(auto& [key, connection] : connections_) { connection.owed.reset(); }
        findNextDeadline();'''),
    # Past the peer's FIN (RFC 9293 section 3.10.7.4, seventh and eighth).
    _flow("past the peer's FIN an answer is owed as before",
          '''                               && before(*connection.theirFin, end) && (taken || takenByKernel);''',
          '                               && before(*connection.theirFin, end) && (taken || takenByKernel)'
          ' && false;'),
    _flow("past the peer's FIN nothing is owed before the station acknowledged it",
          '''        bool const pastTheirFin = connection.theirFin
                               && !before(connection.ourAck, *connection.theirFin)''',
          '''        bool const pastTheirFin = connection.theirFin.has_value()'''),
    _flow("past the peer's FIN nothing is owed outside the window either",
          '''                               && before(*connection.theirFin, end) && (taken || takenByKernel);''',
          '''                               && before(*connection.theirFin, end);'''),
    _flow("past the peer's FIN only RFC 9293's acceptability counts",
          '''                               && before(*connection.theirFin, end) && (taken || takenByKernel);''',
          '''                               && before(*connection.theirFin, end) && taken;'''),
    _flow('the FIN sent again counts as past the FIN',
          '''                               && before(*connection.theirFin, end) && (taken || takenByKernel);''',
          '''                               && !before(end, *connection.theirFin) && (taken || takenByKernel);'''),
]
# repeatedAck: an answer owed for data out of order stays owed across the next run of segments.
MUTANTS += [
    _flow('repeatedAck: what is owed is dropped once the in-order data is acknowledged',
          '''        if(!before(connection.ourAck, givenEnd(connection))) {''',
          '''        if(!before(connection.ourAck, givenTo(connection))) {'''),
    _flow('repeatedAck: what is owed is never dropped',
          '''            connection.answersOwed = 0;
''',
          ''''''),
    # RFC 7323 section 4.3 (2) as written: a repeat refused as old moves TS.Recent (tsRecentAsWritten).
    _flow('tsRecentAsWritten: an acknowledgement behind a refused repeat counts all the same',
          '''            if(valid && (taken || takenAtEdge) && !staleAsWritten) {''',
          '''            if(valid && (taken || takenAtEdge)) {'''),
    _flow('tsRecentAsWritten: never moved past the SYN',
          '''        if(segment.tsVal && !staleAsWritten && segment.ackFlag''',
          '''        if(false && segment.tsVal && !staleAsWritten && segment.ackFlag'''),
    _flow('tsRecentAsWritten: moved by data out of order too',
          '''&& !before(highest, segment.seq)''',
          ''''''),
    _flow('tsRecentAsWritten: only by a segment at or after the last acknowledgement seen',
          '''           && before(connection.ourAck - 0x10000U, segment.seq))''',
          '''           && before(connection.ourAck - 1U, segment.seq))'''),
    # Last.ACK.sent is the station's: in a run, ahead of its last acknowledgement on the wire (up to `highest`).
    _flow('tsRecentAsWritten: Last.ACK.sent only as the wire showed it',
          '''&& !before(highest, segment.seq)''',
          '''&& !before(connection.ourAck, segment.seq)'''),
    # And a segment the reading drops (R1) moves no window but forward, by either rule (updateWindows).
    _flow('tsRecentAsWritten: a window behind a refused repeat counts all the same',
          '''                          taken && !staleAsWritten,
                          takenByKernel && !staleAsWritten);''',
          '''                          taken,
                          takenByKernel);'''),
    _flow('tsRecentAsWritten: a window behind a refused repeat counts by RFC 9293\'s rule',
          '''                          taken && !staleAsWritten,''',
          '''                          taken,'''),
    _flow('tsRecentAsWritten: a window behind a refused repeat counts by Linux\'s rule',
          '''                          takenByKernel && !staleAsWritten);''',
          '''                          takenByKernel);'''),
    # Out of order is past Last.ACK.sent however far the data held out of order reaches, from one octet on.
    _flow('tsRecentAsWritten: Last.ACK.sent up to the end of all data given, out of order too',
          '''&& !before(highest, segment.seq)''',
          '''&& !before(givenEnd(connection), segment.seq)'''),
    _flow('tsRecentAsWritten: Last.ACK.sent one octet past `highest`',
          '''&& !before(highest, segment.seq)''',
          '''&& !before(highest + 1U, segment.seq)'''),
    _flow('tsRecentAsWritten: a repeat from any distance behind the last acknowledgement',
          '''           && before(connection.ourAck - 0x10000U, segment.seq))''',
          '''           && true)'''),
    # A segment that may have been taken (Linux records no repeat it refused) moves the right edge on.
    _flow('tsRecentAsWritten: a window behind a refused repeat never counts',
          '''            updateWindows(connection,
                          segment,
                          taken && !staleAsWritten,
                          takenByKernel && !staleAsWritten);''',
          '''            if(!staleAsWritten) { updateWindows(connection, segment, taken, takenByKernel); }'''),
]
# A station that refused what it may have refused has a window of its own (refusing).
MUTANTS += [
    _flow('refusing: the window of a station that refused does not count',
          '''        return later(later(connection.byRfc.edge(), connection.byKernel.edge()),
                     connection.refusing.edge());''',
          '''        return later(connection.byRfc.edge(), connection.byKernel.edge());'''),
    _flow('refusing: it takes what may have been refused',
          '''        if(kernelTook) {
            auto unread''',
          '''        {
            auto unread'''),
    _flow('refusing: it takes nothing',
          '''        if(kernelTook) {
            auto unread''',
          '''        if(false && kernelTook) {
            auto unread'''),
]
# An answer that waits for the peer's hardware address (RFC 1122 section 2.3.2.2; FlowCheck::Resolving).
MUTANTS += [
    _flow('resolution: an answer owed to an address being resolved is judged all the same',
          '''            if(!connection.owed || resolving(key)) { continue; }''',
          '''            if(!connection.owed) { continue; }'''),
    _flow('resolution: a question to the peer alone (a probe) starts one',
          '''        if((bytes.u8(0) & 1U) == 0) { return std::nullopt; }''',
          ''''''),
    _flow('resolution: never started by a Neighbor Solicitation',
          '''        auto const icmp = neighborDiscovery(bytes, 135);''',
          '''        auto const icmp = neighborDiscovery(bytes, 134);'''),
    _flow('resolution: an ARP reply to another of the addresses ends it',
          '''                return question.theirs == answer->theirs
                    && (anyone || question.ours == answer->ours);''',
          '''                return question.theirs == answer->theirs;'''),
    _flow('resolution: the answer never ends it',
          '''            if(asked != resolving_.end()) { resolved(answer->theirs, at); }''',
          '''            if(asked == resolving_.end()) { resolved(answer->theirs, at); }'''),
    _flow('resolution: its end owes the answer within the delay, not at once',
          '''                connection.owed->by = std::max(connection.owed->by, at + bounds_.immediateAck);''',
          '''                connection.owed->by = std::max(connection.owed->by, at + bounds_.delayedAck);'''),
    _flow('resolution: its end leaves a deadline that passed meanwhile',
          '''                connection.owed->by = std::max(connection.owed->by, at + bounds_.immediateAck);''',
          '''                connection.owed->by = std::max(connection.owed->by, at - bounds_.immediateAck);'''),
    _flow('resolution: a segment the station sends to the peer does not end it',
          '''        if(sent) { resolved(segment->destination, at); }''',
          ''''''),
    _flow('resolution: an ARP reply naming a group hardware address ends it',
          '''            if(!unicastHardware(bytes, ethernet + 8)) { return std::nullopt; }''',
          ''''''),
    _flow('resolution: an Advertisement Solicited to a group ends it',
          '''        if(toGroup && (bytes.u8(icmp + 4) & 0x40U) != 0) { return std::nullopt; }''',
          '''        if(toGroup && (bytes.u8(icmp + 4) & 0x40U) != 0 && false) { return std::nullopt; }'''),
    _flow('resolution: an Advertisement not Solicited does not end it',
          '''        if(toGroup && (bytes.u8(icmp + 4) & 0x40U) != 0) { return std::nullopt; }''',
          '''        if(toGroup || (bytes.u8(icmp + 4) & 0x40U) == 0) { return std::nullopt; }'''),
    _flow('resolution: an Advertisement to all nodes does not end it',
          '''        bool const toAllNodes = std::ranges::equal(destination, allNodesMac);''',
          '''        bool const toAllNodes = false;'''),
    _flow('resolution: an Advertisement to all nodes ends a question only when addressed as the station asked',
          '''                return question.theirs == answer->theirs
                    && (anyone || question.ours == answer->ours);''',
          '''                return question.theirs == answer->theirs
                    && question.ours == answer->ours;'''),
    _flow('resolution: an answer to another hardware address ends it',
          '''        if(!toUs && !toAllNodes) { return; }''',
          '''        if(!toUs && !toAllNodes && false) { return; }'''),
    _flow('resolution: an ARP reply to the hardware address of all nodes ends it',
          '''            if(!toUs && !anyone) { return; }''',
          ''''''),
    _flow('resolution: an ARP reply naming 00:00:00:00:00:00 ends it',
          '''        return (bytes.u8(at) & 1U) == 0 && !zero;''',
          '''        return (bytes.u8(at) & 1U) == 0;'''),
    _flow('resolution: a segment to the peer moves its deadlines with no question asked',
          '''                         [&](Resolving const& question) { return question.theirs == address; })
           == 0)''',
          '''                         [&](Resolving const& question) { return question.theirs == address; })
           == 99)'''),
    _flow('resolution: an Advertisement with its checksum wrong ends it',
          '''           || !Detail::sumsToOnes(bytes.from(icmp).first(length).sum(pseudo)))''',
          '''           || (Detail::sumsToOnes(bytes.from(icmp).first(length).sum(pseudo)) && false))'''),
    _flow('resolution: an Advertisement with any hop limit counts',
          '''|| bytes.u8(ethernet + 7) != 255''',
          '''|| bytes.u8(ethernet + 7) == 0'''),
    _flow('resolution: an Advertisement without the target link-layer address ends it',
          '''             || (bytes.u8(at) == 2 && bytes.u8(at + 1) == 1 && unicastHardware(bytes, at + 2));''',
          '''             || (bytes.u8(at + 1) == 1 && unicastHardware(bytes, at + 2));'''),
]
# repeatedAck: a copy of the peer's SYN is one of the run of segments given (FlowCheck::beginRun) - a doubled SYN-ACK
# read with data out of order and its copy is owed three answers (fuzz_sim regression rule_syn_ack_copy_begins_the_run).
MUTANTS += [
    _flow("repeatedAck: a copy of the peer's SYN begins no run",
          '''                    beginRun(connection, at);
                    refused(connection, at);''',
          '''                    refused(connection, at);'''),
    _flow("repeatedAck: a copy of the peer's SYN is owed no answer",
          '''                    beginRun(connection, at);
                    refused(connection, at);''',
          '''                    beginRun(connection, at);'''),
]
# repeatedAck: the answer to a segment the station refuses - older than TS.Recent, outside the window, a SYN again
# (RFC 7323 section 5.3, R1; RFC 9293 section 3.10.7.4) - stays owed into the next run for Bounds::immediateAck
# (refusalsOwed; test_sim_ring_radio `theRadiosStagingRing`, seed 3), and an acknowledgement that says something new
# is not taken for it; an acknowledgement alone, taken, is owed none (onlyAcknowledges).
_REFUSED = '''        if(segment.ackFlag && refusable) {'''
_PAYS = '''            if(!probe && nothingNew && connection.refusalsOwed != 0) {'''
MUTANTS += [
    _flow('repeatedAck: the next run forgives the refusals',
          '''            if(at > connection.refusalsBy) { connection.refusalsOwed = 0; }''',
          '''            if(at > Time{0}) { connection.refusalsOwed = 0; }'''),
    _flow('repeatedAck: refusals never run out',
          '''            if(at > connection.refusalsBy) { connection.refusalsOwed = 0; }''',
          '''            if(at < Time{0}) { connection.refusalsOwed = 0; }'''),
    _flow('repeatedAck: a refusal is owed for as long as a delayed acknowledgement may wait',
          '''        connection.refusalsBy = at + bounds_.immediateAck;''',
          '''        connection.refusalsBy = at + bounds_.delayedAck;'''),
    _flow('repeatedAck: refusals excuse nothing',
          '''connection.answersOwed == 0 && connection.refusalsOwed == 0)''',
          '''connection.answersOwed == 0)'''),
    _flow('repeatedAck: no acknowledgement pays a refusal',
          _PAYS, '''            if(false && !probe && nothingNew && connection.refusalsOwed != 0) {'''),
    _flow('repeatedAck: a window update pays the refusal behind it', _PAYS,
          '''            if((nothingNew || segment.ackFlag) && connection.refusalsOwed != 0) {'''),
    _flow("repeatedAck: the answer beside another segment's pays that one first", _PAYS,
          '''            if(!probe && nothingNew && connection.answersOwed == 0
                && connection.refusalsOwed != 0) {'''),
    _flow('repeatedAck: every segment counts as refused', _REFUSED,
          '''        if(segment.ackFlag) {'''),
    _flow('repeatedAck: a segment outside the window is no refusal', _REFUSED,
          '''        if(segment.ackFlag && (stale || staleAsWritten)) {'''),
    _flow('repeatedAck: a segment older than TS.Recent is no refusal', _REFUSED,
          '''        if(segment.ackFlag && !(taken || takenByKernel)) {'''),
    _flow('repeatedAck: an acknowledgement alone is owed an answer (the old rule)',
          '''        } else if(!onlyAcknowledges) {''',
          '''        } else if(!onlyAcknowledges || segment.ackFlag) {'''),
    _flow('repeatedAck: one of something not yet sent is owed none',
          '''&& !before(segment.ack, connection.unaTaken)
         && !before(connection.sndMax, segment.ack);''',
          '''&& !before(segment.ack, connection.unaTaken);'''),
    _flow('repeatedAck: one from behind SND.UNA is owed none',
          '''&& connection.ourAck == highest && !before(segment.ack, connection.unaTaken)
''',
          '''&& connection.ourAck == highest
'''),
    _flow('repeatedAck: one behind data the station did not acknowledge is owed none',
          '''          = segment.ackFlag && span == 0 && taken && segment.seq == connection.ourAck
         && connection.ourAck == highest &&''',
          '''          = segment.ackFlag && span == 0 && taken && segment.seq == highest &&'''),
    _flow('repeatedAck: data is an acknowledgement alone',
          '''          = segment.ackFlag && span == 0 && taken && segment.seq == connection.ourAck
''',
          '''          = segment.ackFlag && taken && segment.seq == connection.ourAck
'''),
]

# TS.Recent behind a segment the station may have refused; the IPv6 version; the answers a limit holds back.
_RECENT = '''if(segment.tsVal && !stale && taken && !tooOld && !before(connection.ourAck, segment.seq)) {'''
_TOO_OLD = '''before(segment.ack, connection.farthestAck - std::max(connection.largestWindow, 1U));'''
_HELD_BACK = '''at - *connection.limitedAnswerAt < bounds_.limitedAnswers;'''

MUTANTS += [
    _flow('tsRecent: moved by a repeat the acknowledgement on the wire takes', _RECENT,
          '''if(segment.tsVal && !stale && (taken || takenByKernel) && !tooOld
           && !before(connection.ourAck, segment.seq)) {'''),
    _flow('tsRecent: moved by a segment whose acknowledgement is too old', _RECENT,
          '''if(segment.tsVal && !stale && taken && !before(connection.ourAck, segment.seq)) {'''),
    _flow('tsRecent: never moved', _RECENT, '''if(false) {'''),
    _flow('an IPv6 packet of another version counts',
          '''return bytes.u16(12) == 0x86dd && (bytes.u8(14) >> 4) == 6;''',
          '''return bytes.u16(12) == 0x86dd;'''),
    _flow('limitedAnswers: nothing is ever held back', _HELD_BACK, '''false;'''),
    _flow('limitedAnswers: held back for ever', _HELD_BACK, '''true;'''),
    _flow('limitedAnswers: an acknowledgement a window behind is too old', _TOO_OLD,
          '''!before(connection.farthestAck - std::max(connection.largestWindow, 1U), segment.ack);'''),
    _flow('limitedAnswers: every acknowledgement alone is an answer under the limit',
          '''            if(connection.limitedBy && at <= *connection.limitedBy) {''',
          '''            if(at.count() != 0) {'''),
    _flow('limitedAnswers: the answer to a repeat of data is one',
          '''if(tooOld || (span == 0 && refusable)) {''', '''if(tooOld || refusable) {'''),
    _made('a frame passed over by a later one is not lost',
          '''        return next ? std::nullopt : std::optional{lost};''',
          '''        return next || !next ? std::nullopt : std::optional{lost};'''),
    _made('an empty ring with frames that never left is as it should be',
          '''            frames_.clear();
            return lost;''',
          '''            frames_.clear();
            return std::nullopt;'''),
    _made('an acknowledgement takes the place of anything',
          '''            if(newest && older && standsFor(*newest, *older)) {''',
          '''            if(newest && (older || !older)) {'''),
    _made('an acknowledgement takes the place of the front',
          '''        for(std::size_t i = frames_.size() - 1; i-- > 1;) {''',
          '''        for(std::size_t i = frames_.size() - 1; i-- > 0;) {'''),
    _made('an acknowledgement takes an older one\'s place in a ring as full as before',
          '''        if(frames_.size() != count + 1) { return; }''',
          '''        if(frames_.size() < count || frames_.empty()) { return; }'''),
    _made('an acknowledgement takes the place of another connection\'s',
          '''        return newer.keyFor(true) == older.keyFor(true)
            && static_cast''',
          '''        return static_cast'''),
    _made('an acknowledgement takes the place of a newer one',
          '''            && static_cast<std::int32_t>(newer.ack - older.ack) >= 0
''',
          ''''''),
    _made('an acknowledgement with SACK blocks may be replaced',
          '''           || segment->blockCount != 0)
''',
          '''           || segment->blockCount > 4)
'''),
    _made('a frame is never kept too long',
          '''        return kept;''',
          '''        return std::nullopt;'''),
    _made('a frame is kept a pass too short',
          '''passes <= passes_ + 1)''',
          '''passes <= passes_)'''),
    _made('a link that takes nothing makes a frame one kept',
          '''        if(held || frames_.empty()) { return std::nullopt; }''',
          '''        if(frames_.empty()) { return std::nullopt; }'''),
    _made('a frame dropped and counted is expected on the wire',
          '''            if(!frame.bytes.empty() && which(''',
          '''            if(false && !frame.bytes.empty() && which('''),
    _made('the place of a dropped frame counts as one that never left',
          '''        frames_.erase(frames_.begin(), std::next(found));
        passDropped();''',
          '''        frames_.erase(frames_.begin(), std::next(found));'''),
    _flow('resolution: an answer given up with it is owed still',
          '''            if(!resolving(key)) { continue; }
            connection.owed.reset();''',
          '''            if(!resolving(key)) { continue; }'''),
    _flow('resolution: one given up excuses what is owed to every address',
          '''            if(!resolving(key)) { continue; }
            connection.owed.reset();''',
          '''            connection.owed.reset();'''),
    _flow('repeatedAck: a keepalive counts as one of the answers owed',
          '''            } else if(!probe && connection.answersOwed != 0) {''',
          '''            } else if(connection.answersOwed != 0) {'''),
    _flow('repeatedAck: a keepalive counts as the answer to a refused segment',
          '''            if(!probe && nothingNew && connection.refusalsOwed != 0) {''',
          '''            if(nothingNew && connection.refusalsOwed != 0) {'''),
]

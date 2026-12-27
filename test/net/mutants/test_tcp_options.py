"""Mutants the test `test_tcp_options` has to notice (tools/net_mutate.py)."""

_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_options',
            'command': ['{build}/net/test_tcp_options']}


MUTANTS = [
    # RFC 7323 section 5.5: TS.Recent is invalid after more than 24 days without a segment.
    _mutant('TS.Recent never goes out of date',
            '            if(now - heardBefore > tsRecentIdleLimit) {',
            '            if(now - heardBefore > tsRecentIdleLimit * 1000) {'),
    _mutant('exactly 24 days idle already invalidates TS.Recent',
            '            if(now - heardBefore > tsRecentIdleLimit) {',
            '            if(now - heardBefore >= tsRecentIdleLimit) {'),
    _mutant('an invalid TS.Recent is not replaced by the segment that found it so',
            '                connection.ts.haveRecent = false;\n                return false;',
            '                return false;'),
    _mutant('an invalid TS.Recent is replaced at once, before the acknowledgement is judged (the old code)',
            '                connection.ts.haveRecent = false;\n                return false;',
            '                connection.ts.recent = segment.tsVal;\n                return false;'),
    # RFC 7323 section 5.3 R2 and RFC 5961 section 5.2 before R3; Linux's
    # tcp_replace_ts_recent after tcp_ack.
    _mutant('TS.Recent is recorded before the acknowledgement is judged (the old order)',
            '''        if(acknowledgesTheUnacceptable(connection, segment)) {
            ++host().stats.tcpBadAckDropped;''',
            '''        if(acknowledgesTheUnacceptable(connection, segment)) {
            recordTimestamp(connection, segment);
            ++host().stats.tcpBadAckDropped;'''),
    # RFC 9293 section 3.10.7.4, fifth: a segment without the ACK bit is
    # dropped, its TSval with it.
    _mutant('a segment without the ACK bit sets TS.Recent (the old code)',
            '''        if((segment.flags & tcp_flag::ack) == 0) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }
''',
            ''),
    # With RCV.WUP the first step's left edge, what it refuses never
    # reaches Last.ACK.sent but a probe into a shut window without the ACK
    # bit (the shut-window test: the probe without it).
    _mutant('TS.Recent is recorded before the first step (the old order)',
            '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);''',
            '''        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            recordTimestamp(connection, segment);
            refuse(connection, segment, now);'''),
    _mutant('idle is measured from the segment being judged',
            '        time_point const heardBefore = connection.lastHeard;',
            '        time_point const heardBefore = now;'),
    # RFC 7323 section 5.3: R2 (the window) before R3 records TS.Recent - the
    # segment has to reach Last.ACK.sent. SEG.SEQ =< Last.ACK.sent alone is no
    # mutant since the first step of RFC 9293 section 3.10.7.4 runs before
    # recordTimestamp: a segment it lets through ends at RCV.NXT or past it, or
    # begins at it, so the two forms agree but for a FIN sent again (SEG.LEN
    # here without the FIN), which records nothing either way once our
    # acknowledgement of it is out (run against test_tcp_options: survived; it
    # is the old code's form behind the first step).
    _mutant('a pure ACK at Last.ACK.sent does not set TS.Recent',
            '               && connection.rcvWup - segment.seq <= segment.data.size())',
            '               && connection.rcvWup - segment.seq < segment.data.size())'),
    _mutant('a segment that reaches over Last.ACK.sent from behind it does not set TS.Recent',
            '               && connection.rcvWup - segment.seq <= segment.data.size())',
            '               && connection.rcvWup - segment.seq == 0U)'),
    # RFC 9293 section 3.10.7.4, a zero window: a probe at RCV.NXT is taken for
    # its timestamp too.
    _mutant('a probe into a shut window records no TS.Recent',
            '''        recordTimestamp(connection, segment);

        bool const shutBefore = connection.sndWnd == 0;''',
            '''        if(acceptance == Acceptance::taken) { recordTimestamp(connection, segment); }

        bool const shutBefore = connection.sndWnd == 0;'''),
    # RFC 7323 section 4.3, rule 2, of a repeat the first step takes for its
    # acknowledgement (it ends at RCV.NXT).
    _mutant('a repeat that ends at RCV.NXT records no TS.Recent'
            ' (trimmed first, as BSD)',
            '               && connection.rcvWup - segment.seq <= segment.data.size())',
            '               && connection.rcvWup - segment.seq <= segment.data.size()\n'
            '               && (segment.data.empty()\n'
            '                   || seqGt(segment.seq + static_cast<std::uint32_t>(segment.data.size()),'
            ' connection.rcvNxt)))'),
    # RFC 7323 section 4.3: Last.ACK.sent is RCV.WUP, the acknowledgement last
    # sent - not RCV.NXT, which runs ahead of it while an acknowledgement is
    # delayed (the RCV.WUP fold).
    _mutant('Last.ACK.sent is RCV.NXT',
            '               && connection.rcvWup - segment.seq <= segment.data.size())',
            '               && connection.rcvNxt - segment.seq <= segment.data.size())'),
    # RFC 7323 section 4.3 rule (2) and appendix H (f)(1): a repeat sent because our
    # acknowledgement was lost records its TSval, also one cut shorter than the
    # original, which ends behind Last.ACK.sent (Tcp::recordRepeat) - within
    # the band where a segment that reaches Last.ACK.sent records already.
    _mutant('a repeat cut short behind Last.ACK.sent records nothing (Linux, RFC 1323)',
            '            recordRepeat(connection, segment);\n            refuse(connection, segment, now);',
            '            refuse(connection, segment, now);'),
    _mutant('a repeat is recorded after its acknowledgement left, which echoes the original',
            '            recordRepeat(connection, segment);\n            refuse(connection, segment, now);',
            '            refuse(connection, segment, now);\n            recordRepeat(connection, segment);'),
    _mutant('an acknowledgement alone from behind Last.ACK.sent records TS.Recent',
            '            if(segment.data.empty() || (segment.flags & tcp_flag::ack) == 0) { return; }',
            '            if((segment.data.empty() && false) || (segment.flags & tcp_flag::ack) == 0) { return; }'),
    _mutant('a repeat without the ACK bit records TS.Recent',
            '            if(segment.data.empty() || (segment.flags & tcp_flag::ack) == 0) { return; }',
            '            if(segment.data.empty() || ((segment.flags & tcp_flag::ack) == 0 && false)) { return; }'),
    _mutant('a repeat from anywhere behind Last.ACK.sent records TS.Recent',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp)) { return; }',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp) && false) { return; }'),
    _mutant('a repeat exactly a segment behind Last.ACK.sent records nothing',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp)) { return; }',
            '            if(connection.rcvWup - segment.seq >= linkMss(connection.remoteIp)) { return; }'),
    _mutant('the band of a repeat is measured from RCV.NXT, not Last.ACK.sent',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp)) { return; }',
            '            if(connection.rcvNxt - segment.seq > linkMss(connection.remoteIp)) { return; }'),
    _mutant('a repeat one octet more than a segment behind Last.ACK.sent records TS.Recent',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp)) { return; }',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp) + 1U) { return; }'),
    _mutant('a repeat whose acknowledgement nobody sent records TS.Recent',
            '            if(acknowledgesTheUnacceptable(connection, segment)) { return; }',
            '            if(acknowledgesTheUnacceptable(connection, segment) && false) { return; }'),
    _mutant('a repeat older than TS.Recent records its TSval where no PAWS stands in front',
            '            if(connection.ts.haveRecent && olderThan(segment.tsVal, connection.ts.recent)) {',
            '            if(connection.ts.haveRecent && olderThan(segment.tsVal, connection.ts.recent) && false) {'),
    _mutant('only an established connection records a repeat cut short',
            '            if(segment.data.empty() || (segment.flags & tcp_flag::ack) == 0) { return; }',
            '            if(segment.data.empty() || (segment.flags & tcp_flag::ack) == 0) { return; }\n'
            '            if(connection.state != TcpState::established) { return; }'),
    # A segment without the option carries no TSval: the zero it reads as is
    # newer than a TS.Recent just short of the wrap.
    _mutant('a repeat without a timestamp records the zero it reads as',
            '            if(!connection.ts.ok || !segment.tsPresent) { return; }\n'
            '            if(connection.ts.haveRecent && olderThan(segment.tsVal, connection.ts.recent)) {',
            '            if(!connection.ts.ok || (!segment.tsPresent && false)) { return; }\n'
            '            if(connection.ts.haveRecent && olderThan(segment.tsVal, connection.ts.recent)) {'),
    _mutant('a segment at Last.ACK.sent without a timestamp records the zero it reads as',
            '            if(!connection.ts.ok || !segment.tsPresent) { return; }\n'
            '            if((!connection.ts.haveRecent || !olderThan(segment.tsVal, connection.ts.recent))',
            '            if(!connection.ts.ok || (!segment.tsPresent && false)) { return; }\n'
            '            if((!connection.ts.haveRecent || !olderThan(segment.tsVal, connection.ts.recent))'),
    # PAWS for a segment to a handshake in the backlog only where PAWS is on (Tcp::olderThanTheSyn).
    _mutant('a segment to a handshake is judged by PAWS with features.paws off',
            '        if constexpr(!Traits::tcpPaws) {\n'
            '            return false;\n'
            '        } else {\n'
            '            return half.tsOk',
            '        if constexpr(false) {\n'
            '            return false;\n'
            '        } else {\n'
            '            return half.tsOk'),
    _mutant('a segment to a handshake is never judged by PAWS',
            '            return half.tsOk && segment.tsPresent && olderThan(segment.tsVal, half.tsRecent);',
            '            return half.tsOk && segment.tsPresent && olderThan(segment.tsVal, half.tsRecent) && false;'),
    # A TS.Recent of 0 judges nothing (Tcp::olderThan, Linux's tcp_paws_check), at each place that asks.
    _mutant('a TS.Recent of 0 judges as any other (the old code)',
            '        return recent.value() != 0 && seqLt(tsVal, recent);',
            '        return seqLt(tsVal, recent);'),
    _mutant('a TS.Recent of 1 judges nothing, as one of 0',
            '        return recent.value() != 0 && seqLt(tsVal, recent);',
            '        return recent.value() > 1 && seqLt(tsVal, recent);'),
    _mutant('a TSval of 0 is never old, instead of a TS.Recent of 0',
            '        return recent.value() != 0 && seqLt(tsVal, recent);',
            '        return tsVal.value() != 0 && seqLt(tsVal, recent);'),
    _mutant('PAWS of a connection judges by a TS.Recent of 0',
            '            if(!olderThan(segment.tsVal, connection.ts.recent)) { return false; }',
            '            if(!seqLt(segment.tsVal, connection.ts.recent)) { return false; }'),
    _mutant('a segment after a TS.Recent of 0 does not record its TSval',
            '            if((!connection.ts.haveRecent || !olderThan(segment.tsVal, connection.ts.recent))',
            '            if((!connection.ts.haveRecent || !seqLt(segment.tsVal, connection.ts.recent))'),
    _mutant('a repeat cut short after a TS.Recent of 0 does not record its TSval',
            '            if(connection.ts.haveRecent && olderThan(segment.tsVal, connection.ts.recent)) {',
            '            if(connection.ts.haveRecent && seqLt(segment.tsVal, connection.ts.recent)) {'),
    _mutant('a handshake whose SYN said TSval 0 judges its third step',
            '            return half.tsOk && segment.tsPresent && olderThan(segment.tsVal, half.tsRecent);',
            '            return half.tsOk && segment.tsPresent && seqLt(segment.tsVal, half.tsRecent);'),
    _mutant("the third step's TSval is TS.Recent wherever the segment lies",
            '                connection->ts.recent     = half.tsRecent;',
            '                connection->ts.recent     = segment.tsPresent ? segment.tsVal : half.tsRecent;'),
    _mutant('only a SYN to a handshake is judged by PAWS (the old code)',
            '''        if(olderThanTheSyn(half, segment)) {
            ++host().stats.tcpPawsDropped;
            if(!outOfWindowAnswerHeldBack''',
            '''        if(olderThanTheSyn(half, segment) && false) {
            ++host().stats.tcpPawsDropped;
            if(!outOfWindowAnswerHeldBack'''),
]

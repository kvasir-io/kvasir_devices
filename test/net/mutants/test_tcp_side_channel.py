"""Mutants the test `test_tcp_side_channel` has to notice (tools/net_mutate.py).

RFC 5961 section 7's limit is one answer a connection each
tcpOutOfWindowAckInterval, shared by the challenge ACKs and the answer to a
segment that is not acceptable, as Linux's last_oow_ack_time - never a budget
the connections share, which an attacker with connections of its own reads
(CVE-2016-5696). And what PAWS answers (RFC 7323 section 5.3, R1), as Linux's
tcp_validate_incoming, and the band in which a repeat behind Last.ACK.sent sets
TS.Recent (section 4.3 rule (2), Tcp::recordRepeat): a sender off the path
guesses within it too.
"""

_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new,
            'target': 'test_tcp_side_channel',
            'command': ['{build}/net/test_tcp_side_channel']}


_CHALLENGE = '''        if(answeredLately(connection.outOfWindowAckAt, now)) {
            ++host().stats.tcpChallengeAcksSkipped;
            return;
        }
        ++host().stats.tcpChallengeAcks;
        sendAck(connection, now);
    }

    TokenBucket<Clock> resetBudget_{Traits::tcpResetRate};'''

_PAWS_OLD_ACK = '''            if(!carries && (segment.flags & tcp_flag::ack) != 0
               && seqLt(segment.seq, connection.rcvNxt))
            {
                return true;
            }
            answerUnacceptable(connection, segment, now);
            return true;'''

MUTANTS = [
    # The forms of a limit the connections share: the side channel.
    _mutant('the challenge ACKs of all connections share one time (a stack-wide limit)',
            _CHALLENGE,
            _CHALLENGE.replace(
                '        if(answeredLately(connection.outOfWindowAckAt, now)) {',
                '        static Instant<Clock> stackWide{};\n'
                '        if(answeredLately(stackWide, now)) {')),
    _mutant('the answers to segments without the ACK bit share one time of all connections',
            '        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }',
            '        static Instant<Clock> stackWide{};\n'
            '        bool const            bare = (segment.flags & tcp_flag::ack) == 0;\n'
            '        auto& at = bare ? stackWide : connection.outOfWindowAckAt;\n'
            '        if(outOfWindowAnswerHeldBack(at, segment, now)) { return; }'),
    # Linux's tcp_challenge_ack_limit, switched on: a budget behind each
    # connection's own limit, which three connections of the attacker's
    # spend.
    _mutant('a stack-wide budget of two a second behind each connection\'s limit',
            _CHALLENGE,
            _CHALLENGE.replace(
                '        ++host().stats.tcpChallengeAcks;\n',
                '        if(!stackWide_.allow(now)) { return; }\n'
                '        ++host().stats.tcpChallengeAcks;\n').replace(
                '    TokenBucket<Clock> resetBudget_',
                '    TokenBucket<Clock> stackWide_{Rate<std::chrono::seconds>{.count = 2}};\n'
                '    TokenBucket<Clock> resetBudget_')),
    # FreeBSD's tcp_challenge_ack_check: each challenge charged to the
    # reset budget (badport_bandlim) - which then says whether a forged
    # reset landed in the window.
    _mutant('a challenge ACK is charged to the reset budget (FreeBSD)',
            _CHALLENGE,
            _CHALLENGE.replace(
                '        ++host().stats.tcpChallengeAcks;\n',
                '        (void)resetBudget_.allow(now);\n'
                '        ++host().stats.tcpChallengeAcks;\n')),
    # One time a connection for both kinds of answer, as Linux shares
    # last_oow_ack_time.
    _mutant('a challenge ACK keeps a time of its own, apart from the answer to a segment outside the window',
            _CHALLENGE,
            _CHALLENGE.replace(
                'answeredLately(connection.outOfWindowAckAt, now)',
                'answeredLately(challengedAt_[static_cast<std::size_t>(&connection - conns.data())], now)')
            .replace('    TokenBucket<Clock> resetBudget_',
                     '    std::array<Instant<Clock>, Traits::tcpConnections> challengedAt_{};\n'
                     '    TokenBucket<Clock> resetBudget_')),
    _mutant('a challenge ACK is not limited',
            _CHALLENGE,
            _CHALLENGE.replace('        if(answeredLately(connection.outOfWindowAckAt, now)) {',
                               '        if(false && answeredLately(connection.outOfWindowAckAt, now)) {')),
    # Linux's tcp_send_challenge_ack asks __tcp_oow_rate_limited itself:
    # octets buy a challenge nothing (tcp_oow_rate_limited's exception is
    # for the answer to a segment outside the window).
    _mutant('octets on an unacceptable acknowledgement buy a challenge ACK past the limit',
            '''            ++host().stats.tcpBadAckDropped;
            sendChallengeAck(connection, now);
            return;
        }
        heard(connection, now);''',
            '''            ++host().stats.tcpBadAckDropped;
            if(!segment.data.empty()) {
                ++host().stats.tcpChallengeAcks;
                sendAck(connection, now);
            } else {
                sendChallengeAck(connection, now);
            }
            return;
        }
        heard(connection, now);'''),
    # What PAWS answers.
    _mutant('an old acknowledgement from behind RCV.NXT that PAWS refuses is answered',
            _PAWS_OLD_ACK,
            _PAWS_OLD_ACK.replace('if(!carries && (segment.flags & tcp_flag::ack) != 0',
                                  'if(!carries && false && (segment.flags & tcp_flag::ack) != 0')),
    _mutant('an acknowledgement at RCV.NXT that PAWS refuses goes unanswered too',
            _PAWS_OLD_ACK,
            _PAWS_OLD_ACK.replace('seqLt(segment.seq, connection.rcvNxt)',
                                  'seqLeq(segment.seq, connection.rcvNxt)')),
    _mutant('octets PAWS refuses are answered only within the limit',
            _PAWS_OLD_ACK,
            _PAWS_OLD_ACK.replace(
                '            answerUnacceptable(connection, segment, now);\n',
                '            if(answeredLately(connection.outOfWindowAckAt, now)) {\n'
                '                ++host().stats.tcpOutOfWindowLimited;\n'
                '                return true;\n'
                '            }\n'
                '            sendAck(connection, now);\n')),
    _mutant('an empty segment PAWS refuses is answered every time',
            _PAWS_OLD_ACK,
            _PAWS_OLD_ACK.replace('            answerUnacceptable(connection, segment, now);\n',
                                  '            sendAck(connection, now);\n')),
    _mutant('a segment PAWS refuses is challenged (the old answer)',
            _PAWS_OLD_ACK,
            _PAWS_OLD_ACK.replace('            answerUnacceptable(connection, segment, now);\n',
                                  '            sendChallengeAck(connection, now);\n')),
    _mutant('a SYN PAWS refuses is answered as a segment outside the window',
            '''            if((segment.flags & tcp_flag::syn) != 0) {
                sendChallengeAck(connection, now);
                return true;
            }
            bool const carries''',
            '''            bool const carries'''),
    # Behind RCV.NXT only an acknowledgement alone goes unanswered
    # (tcp_disordered_ack_check's PAWS_ACK is for a pure ACK).
    _mutant('octets or a FIN from behind RCV.NXT that PAWS refuses go unanswered',
            _PAWS_OLD_ACK,
            _PAWS_OLD_ACK.replace(
                'if(!carries && (segment.flags & tcp_flag::ack) != 0',
                'if((carries || seqLt(segment.seq, connection.rcvNxt))'
                ' && (segment.flags & tcp_flag::ack) != 0')),
    _mutant('a FIN alone from behind RCV.NXT that PAWS refuses goes unanswered',
            '''            bool const carries = !segment.data.empty() || (segment.flags & tcp_flag::fin) != 0;
            if(!carries && (segment.flags & tcp_flag::ack) != 0''',
            '''            bool const carries = !segment.data.empty();
            if(!carries && (segment.flags & tcp_flag::ack) != 0'''),
    # "Behind" is Linux's before(seq, rcv_nxt), not RCV.WUP.
    _mutant('an old acknowledgement between RCV.WUP and RCV.NXT that PAWS refuses is answered',
            _PAWS_OLD_ACK,
            _PAWS_OLD_ACK.replace('seqLt(segment.seq, connection.rcvNxt)',
                                  'seqLt(segment.seq, connection.rcvWup)')),
    # tcp_oow_rate_limited returns before __tcp_oow_rate_limited for data
    # without a SYN: answering octets leaves last_oow_ack_time alone.
    _mutant('the answer to octets that are not acceptable spends the connection\'s time',
            '        if(carries || !answeredLately(answeredAt, now)) { return false; }',
            '        if(!answeredLately(answeredAt, now) || carries) { return false; }'),
    # Tcp::recordRepeat takes a repeat's TSval only within one segment of the
    # link behind Last.ACK.sent - the band where a segment that reaches it
    # records already, so a sender off the path gains nothing.
    _mutant('a repeat records its TSval within the traits\' segment, twenty octets more over IPv6',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp)) { return; }',
            '            if(connection.rcvWup - segment.seq > Traits::tcpMss) { return; }'),
    _mutant('a repeat records its TSval one octet more than a segment behind',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp)) { return; }',
            '            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp) + 1U) { return; }'),
    _mutant('a repeat without the timestamp option records the TSval zero',
            '            if(!connection.ts.ok || !segment.tsPresent) { return; }\n'
            '            if(connection.ts.haveRecent',
            '            if(!connection.ts.ok || (!segment.tsPresent && false)) { return; }\n'
            '            if(connection.ts.haveRecent'),
    # RFC 7323 section 5.3, R1: one acknowledgement in reply, to an older
    # acknowledgement a newer one overtook too.
    _mutant('an acknowledgement behind SND.UNA that PAWS refuses goes unanswered',
            '''            answerUnacceptable(connection, segment, now);
            return true;
''',
            '''            if(carries || !seqLt(segment.ack, connection.sndUna)) {
                answerUnacceptable(connection, segment, now);
            }
            return true;
'''),
    _mutant('an acknowledgement behind SND.UNA that PAWS refuses is answered twice',
            '''            answerUnacceptable(connection, segment, now);
            return true;
''',
            '''            answerUnacceptable(connection, segment, now);
            if(!carries && seqLt(segment.ack, connection.sndUna)) { sendAck(connection, now); }
            return true;
'''),
]

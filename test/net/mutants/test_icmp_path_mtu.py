"""Mutants the test `test_icmp_path_mtu` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'icmpPathMtuIgnored is not counted (Icmp.hpp:147)',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''        if(mtu == 0 || !ip.replyBudget.allow(now)) {
            ++ip.host().stats.icmpPathMtuIgnored;''',
        'new': '''        if(mtu == 0 || !ip.replyBudget.allow(now)) {
            ''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'icmpPathMtuIgnored is not counted (Icmp.hpp:156)',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''    if(quoted.transport.size() < 8) {
        ++ip.host().stats.icmpPathMtuIgnored;''',
        'new': '''    if(quoted.transport.size() < 8) {
        ''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'icmpPathMtuIgnored is not counted (Icmp.hpp:166)',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''    if(!ip.replyBudget.allow(now)) {
        ++ip.host().stats.icmpPathMtuIgnored;''',
        'new': '''    if(!ip.replyBudget.allow(now)) {
        ''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'icmpPathMtuIgnored is not counted (Icmp.hpp:221)',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''        if(!ip.destinationWasUnicast() || quoted->src != ip.host().ip) {
            ++ip.host().stats.icmpPathMtuIgnored;''',
        'new': '''        if(!ip.destinationWasUnicast() || quoted->src != ip.host().ip) {
            ''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'every Destination Unreachable is read as a path-MTU report (MUST-56)',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''std::to_integer<std::uint8_t>(msg[1]) == IcmpHeader::codeFragNeeded''',
        'new': '''true''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'every ICMP error with code 4 is read as a path-MTU report (MUST-55)',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''std::to_integer<std::uint8_t>(msg[0]) == IcmpHeader::typeDestUnreach
       && std::to_integer<std::uint8_t>(msg[1]) == IcmpHeader::codeFragNeeded)''',
        'new': '''std::to_integer<std::uint8_t>(msg[0]) != IcmpHeader::typeEchoRequest
       && std::to_integer<std::uint8_t>(msg[1]) == IcmpHeader::codeFragNeeded)''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    # CLOSING after a report (testClosingSendsWhatARewindTookBack): what it took back goes again at once, FIN too.
    {
        'name': 'CLOSING and LAST-ACK send what a rewind took back only after a timeout',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if((connection.rtoRecovery || seqGt(connection.sndMax, connection.sndNxt))''',
        'new': '''            if(connection.rtoRecovery''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'CLOSING does not send its FIN again after a rewind',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''               || (connection.state != TcpState::finWait1 && connection.state != TcpState::closing
                   && connection.state != TcpState::lastAck))''',
        'new': '''               || (connection.state != TcpState::finWait1
                   && connection.state != TcpState::lastAck))''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    # RFC 6298 (5.2) after a rewind (testAnAckInsideWhatARewindTookBackLeavesTheTimerOn). The replay of fuzz_tcp_board,
    # whose regression no_timer_after_a_path_mtu_rewind found it, does not see it any more: the next pass sends what
    # the rewind took back in every state, and that starts the timer again.
    {
        'name': 'the retransmission timer stops at SND.NXT, with octets past it unacknowledged',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.sndUna == highestSent(connection)) {
            stopRto(connection);''',
        'new': '''        if(connection.sndUna == connection.sndNxt) {
            stopRto(connection);''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    # SYN-SENT and a report (testAReportInTheHandshakeTakesNothingBack): a rewind put the first data on the SYN.
    {
        'name': 'a report in the handshake rewinds SND.NXT onto the SYN',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection->state == TcpState::synSent || connection->state == TcpState::synReceived) {
            return true;
        }''',
        'new': '''''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a report in SYN-RECEIVED (a simultaneous open) rewinds SND.NXT onto the SYN',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection->state == TcpState::synSent || connection->state == TcpState::synReceived) {''',
        'new': '''        if(connection->state == TcpState::synSent) {''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    # A TCP quote teaches the IP layer only if TCP takes it (RFC 5927 section 4.1; Linux v6.12 tcp_v4_err /
    # tcp_v6_err): testATcpQuoteTheConnectionRefusesTeachesTheIpLayerNothing and its v6 twin.
    {
        'name': 'the IP layer learns from a TCP quote whatever TCP made of it',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': ('    if(tcp.onPathMtu(IpAddr{quoted.dst}, sport, dport, mtu, tcpHeaderOverhead, qseq)'
                ' && mtu != 0) {'),
        'new': '''    (void)tcp.onPathMtu(IpAddr{quoted.dst}, sport, dport, mtu, tcpHeaderOverhead, qseq);
    if(mtu != 0) {''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'the IP layer never learns from a TCP quote',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''qseq) && mtu != 0) {''',
        'new': '''qseq) && mtu != 0 && false) {''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a quote of no connection counts as taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection == nullptr) {
            ++host().stats.tcpPathMtuIgnored;
            return false;
        }''',
        'new': '''        if(connection == nullptr) {
            ++host().stats.tcpPathMtuIgnored;
            return true;
        }''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a quote of no connection is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection == nullptr) {
            ++host().stats.tcpPathMtuIgnored;''',
        'new': '''        if(connection == nullptr) {
            ''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a quote outside what is in flight counts as taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {
            ++host().stats.tcpPathMtuIgnored;
            return false;''',
        'new': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {
            ++host().stats.tcpPathMtuIgnored;
            return true;''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a quote past SND.NXT is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {''',
        'new': '''        if(!seqGeq(quotedSeq, connection->sndUna)) {''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a quote of a segment acknowledged already is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {''',
        'new': '''        if(!seqLt(quotedSeq, connection->sndNxt)) {''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a quote in flight that asks no smaller segment teaches the IP layer nothing',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(candidate >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;
            return true;''',
        'new': '''        if(candidate >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;
            return false;''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a quote of our SYN teaches the IP layer nothing',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection->state == TcpState::synSent || connection->state == TcpState::synReceived) {
            return true;''',
        'new': '''        if(connection->state == TcpState::synSent || connection->state == TcpState::synReceived) {
            return false;''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a quote at the floor again teaches the IP layer nothing',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(newMss >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;
            return true;''',
        'new': '''        if(newMss >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;
            return false;''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'a TCP quote with no MTU teaches the IP layer the floor',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''qseq) && mtu != 0) {''',
        'new': '''qseq)) {''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    # A timeout behind a rewind (testTheUserTimeoutCountsOverARewind): SND.NXT at SND.UNA with octets out.
    {
        'name': 'the user timeout takes SND.NXT for the end of what is in flight',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            bool const inFlight = highestSent(connection) != connection.sndUna;''',
        'new': '''            bool const inFlight = connection.sndNxt != connection.sndUna;''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
    {
        'name': 'the keepalive takes SND.NXT for the end of what is in flight',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''
               || (!persisting(connection) && highestSent(connection) != connection.sndUna))''',
        'new': ''')''',
        'target': 'test_icmp_path_mtu',
        'command': ['{build}/net/test_icmp_path_mtu'],
    },
]

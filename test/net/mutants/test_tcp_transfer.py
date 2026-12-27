"""Mutants the test `test_tcp_transfer` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'any segment with the ACK flag owes one (the old rule)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(payload == 0
           && (flags & (tcp_flag::ack | tcp_flag::syn | tcp_flag::fin | tcp_flag::rst))
                == tcp_flag::ack)
        {''',
        'new': '''        (void)payload;
        if((flags & tcp_flag::ack) != 0) {''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'only when no delay was running (the old condition)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(payload == 0
           && (flags & (tcp_flag::ack | tcp_flag::syn | tcp_flag::fin | tcp_flag::rst))
                == tcp_flag::ack)
        {''',
        'new': '''        if(payload == 0
           && (flags & (tcp_flag::ack | tcp_flag::syn | tcp_flag::fin | tcp_flag::rst)) == tcp_flag::ack
           && connection.ackDueAt == time_point{})
        {''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'never retried',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(payload == 0
           && (flags & (tcp_flag::ack | tcp_flag::syn | tcp_flag::fin | tcp_flag::rst))
                == tcp_flag::ack)
        {''',
        'new': '''        (void)flags;
        if(false && payload == 0) {''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'data segments too, when short',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(payload == 0
           && (flags & (tcp_flag::ack | tcp_flag::syn | tcp_flag::fin | tcp_flag::rst))
                == tcp_flag::ack)
        {''',
        'new': '''        (void)payload;
        if((flags & (tcp_flag::ack | tcp_flag::syn | tcp_flag::fin | tcp_flag::rst)) == tcp_flag::ack) {''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'an old duplicate goes through the delay (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        sendAck(connection, now);
    }

    // RFC 2883 section 4 (1)''',
        'new': '''        if(segment.data.empty()) {
            sendAck(connection, now);
        } else if(!connection.ackDueAt.set()) {
            connection.ackDueAt = now + Traits::tcpDelayedAck;
        }
    }

    // RFC 2883 section 4 (1)''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': '"not set" is the clock\'s epoch again (the old convention)',
        'file': 'src/kvasir/Net/Instant.hpp',
        'old': '''static constexpr time_point never = time_point::max();''',
        'new': '''static constexpr time_point never = time_point{};''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': "the link's responder sees no frame (the zero-window probe test loses its peer)",
        'file': 'test/net/HostEnvironment.hpp',
        'old': '''        neighbors.look(d);''',
        'new': '''''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'the link hands no answer to the stack (the zero-window probe test loses its peer)',
        'file': 'test/net/HostEnvironment.hpp',
        'old': '''        neighbors.answer(stack);
        FuzzClock::advance(by);''',
        'new': '''        FuzzClock::advance(by);''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'meetAnswering() names no address to the responder',
        'file': 'test/net/TcpTestHelpers.hpp',
        'old': '''    link.neighbors.answerFor(inFamily(who), mac);''',
        'new': '''''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'meetAnswering() names the address in the other family',
        'file': 'test/net/TcpTestHelpers.hpp',
        'old': '''    link.neighbors.answerFor(inFamily(who), mac);''',
        'new': '''    link.neighbors.answerFor(peerOverIpv6 ? IpAddr{who} : inFamily(who), mac);''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    # Send-side accounting (HostEnvironment.hpp SendAccount): a counter that claims a frame went out moves with the
    # frames of its kind the link was handed - a bump forgotten or doubled stops the test.
    {
        'name': 'a data segment sent and not counted (Tcp.hpp, the send loop)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpSegmentsSent;
            connection.sndNxt += static_cast<std::uint32_t>(seglen);''',
        'new': '''            connection.sndNxt += static_cast<std::uint32_t>(seglen);''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'a data segment counted twice (Tcp.hpp, the send loop)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpSegmentsSent;
            connection.sndNxt += static_cast<std::uint32_t>(seglen);''',
        'new': '''            host().stats.tcpSegmentsSent += 2;
            connection.sndNxt += static_cast<std::uint32_t>(seglen);''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'a timeout retransmission counted twice (Tcp.hpp onRetransmitTimeout)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    ++host().stats.tcpSegmentsSent;   // "retransmits included"''',
        'new': '''                    host().stats.tcpSegmentsSent += 2;''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    # Our own sequence numbers across the wrap (testOurSequenceNumbersCrossTheWrap): an acknowledgement compared as a
    # plain integer is "no advance" once SND.UNA lies below 2^32 and the acknowledgement past it.
    {
        'name': 'an acknowledgement advances only if it is larger as a plain number',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        return seqGt(segment.ack, connection.sndUna)
            && seqLeq(segment.ack, highestSent(connection));''',
        'new': '''        return segment.ack.value() > connection.sndUna.value()
            && seqLeq(segment.ack, highestSent(connection));''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    # B018 (testAFractionalWindowStillSendsItsSegment): the window's last fraction buys a partial segment again,
    # which Nagle holds.
    {
        'name': 'the congestion window is granted in octets, not in whole segments (B018)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(pathRoom > 0 && pathRoom < mss) { pathRoom = mss; }''',
        'new': '''        (void)mss;''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    # A flight across the wrap (testOurSequenceNumbersCrossTheWrap, a segment acknowledged at a time).
    {
        'name': 'the highest sequence number sent is chosen as a plain number',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': ('        return seqGt(connection.sndMax, connection.sndNxt)'
                ' ? connection.sndMax : connection.sndNxt;'),
        'new': ('        return connection.sndMax.value() > connection.sndNxt.value()'
                ' ? connection.sndMax : connection.sndNxt;'),
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'a refused window update is owed as an acknowledgement',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!owed) { connection.ackDueAt.clear(); }''',
        'new': '''        (void)owed;''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
    {
        'name': 'data into a window the peer knows shut waits for the delay',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': ''' || (!sharesLinkRing && connection.lastAdvWnd == 0))''',
        'new': ''')''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
]

# The log gate per case (test/net/shims/uc_log/uc_log.hpp): the refusal said once, in its case.
MUTANTS += [
    {
        'name': 'a refused SYN-ACK is said twice',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        ++host().stats.tcpSynAckDropped;
        NET_LOG_W("tcp: SYN-ACK could not be sent (link backpressure)");''',
        'new': '''        ++host().stats.tcpSynAckDropped;
        NET_LOG_W("tcp: SYN-ACK could not be sent (link backpressure)");
        NET_LOG_W("tcp: SYN-ACK could not be sent (again)");''',
        'target': 'test_tcp_transfer',
        'command': ['{build}/net/test_tcp_transfer'],
    },
]


def _owed(name, old, new):
    """Our SYN or FIN for which the staging ring had no room (Tcp::stillOwed, Tcp::sendOwedControl)."""
    return {'name': name, 'file': 'src/kvasir/Net/Tcp.hpp', 'old': old, 'new': new, 'target': 'test_tcp_transfer',
            'command': ['{build}/net/test_tcp_transfer']}


MUTANTS += [
    _owed('a SYN or FIN the full ring refused waits for its timer (the old code)',
          'if((flags & (tcp_flag::syn | tcp_flag::fin)) != 0 && host().stagingFull()) {',
          'if(false && (flags & (tcp_flag::syn | tcp_flag::fin)) != 0) {'),
    _owed('one refused for another reason is offered on every pass',
          'if((flags & (tcp_flag::syn | tcp_flag::fin)) != 0 && host().stagingFull()) {',
          'if((flags & (tcp_flag::syn | tcp_flag::fin)) != 0) {'),
    _owed('while the ring is full it is built on every pass',
          'if(connection.controlOwed && !host().stagingFull() && sendOwedControl(connection, now))',
          'if(connection.controlOwed && sendOwedControl(connection, now))'),
    _owed('it goes again and again',
          'connection.controlOwed = false;   // refused once more: owed once more',
          ''),
    _owed('the timer does not start as it leaves',
          """            connection.rtoDeadline = now + connection.rto;
            connection.rtoRunning  = true;
        }
        return true;
    }

    // Resend the oldest""",
          """        }
        return true;
    }

    // Resend the oldest"""),
    _owed('the timer of the data before the FIN starts again',
          """        // With data in flight before the FIN the timer is the data's.
        if(connection.tx.size() == 0) {""",
          """        {"""),
    _owed("the SYN's round trip holds its wait for the ring",
          'if(connection.rttTiming && opening) { connection.rttSentAt = now; }',
          ''),
    _owed('the FIN behind repaired data goes twice',
          """         && seqLeq(connection.sndUna, connection.finSeq)
         && !(connection.rtoRecovery && seqGt(connection.recover, connection.finSeq)
              && seqLeq(connection.repairNext, connection.finSeq));""",
          """         && seqLeq(connection.sndUna, connection.finSeq);"""),
    _owed('a FIN made while data is repaired is left to the repair, which ends below it',
          '''&& !(connection.rtoRecovery && seqGt(connection.recover, connection.finSeq)
              && seqLeq(connection.repairNext, connection.finSeq));''',
          '&& !connection.rtoRecovery;'),
    _owed('the FIN leaves ahead of the data that goes again',
          'connection.finSent && connection.sndNxt == connection.finSeq + 1U',
          'connection.finSent'),
    _owed('a FIN acknowledged meanwhile goes again',
          """         && seqLeq(connection.sndUna, connection.finSeq)
         && !(connection.rtoRecovery && seqGt(connection.recover, connection.finSeq)
              && seqLeq(connection.repairNext, connection.finSeq));""",
          """         && !(connection.rtoRecovery && seqGt(connection.recover, connection.finSeq)
              && seqLeq(connection.repairNext, connection.finSeq));"""),
    _owed('the SYN of a simultaneous open goes without its acknowledgement',
          """? static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack)
                                   : static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack);
        if(!handedOn(""",
          """? tcp_flag::syn
                                   : static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack);
        if(!handedOn("""),
]
